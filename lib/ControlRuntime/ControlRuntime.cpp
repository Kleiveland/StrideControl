#include "ControlRuntime.h"
#include <cmath>
#include <atomic>
#include <Arduino.h>
#include "../SettingsService/SettingsService.h"
#include "../DiagnosticsLog/DiagnosticsLog.h"
#include "../FtmsService/FtmsService.h"

namespace stridecontrol {

ControlRuntime::ControlRuntime(
    ConsoleInterface& console,
    SpeedCalibration& calibration,
    DiagnosticsService& diagnostics
)
    : diagnostics_(&diagnostics),
      console_(console),
      calibration_(calibration),
      controller_(console, calibration, diagnostics),
      adapter_(controller_),
      session_(),
      dispatcher_(),
      coordinator_() {}

ControlRuntime::~ControlRuntime() {
    end();
}

bool ControlRuntime::begin(const WorkoutSessionConfig& sessionConfig) {
    if (initialized_) {
        return true;
    }

    if (commandQueue_ == nullptr) {
        commandQueue_ = xQueueCreate(kCommandQueueDepth, sizeof(ControlCommand));
    }

    controller_.begin();
    session_.begin(sessionConfig);
    dispatcher_.begin();
    rampTestTracker_.reset();
    inclineTracker_.reset();
    portENTER_CRITICAL(&speedLearningMux_);
    speedLearningTracker_.setActiveSpeedConfig(calibration_.getConfiguration());
    speedLearningTracker_.resetSession();
    portEXIT_CRITICAL(&speedLearningMux_);

    onHoldConfigUpdated(SettingsService::instance().getHoldCalibrationConfig());

    initialized_ = true;
    lastAuthoritativeTimestampMs_ = 0;
    lostAuthorityCount_ = 0;
    authorityLostReported_ = false;
    connectionWarningActive_ = false;
    wasAuthoritative_ = false;
    previousCsafeQualifiedState_ = CsafeMachineState::Unknown;
    portENTER_CRITICAL(&snapshotMux_);
    publishedSessionSnapshot_ = WorkoutSessionSnapshot{};
    publishedControllerSnapshot_ = TreadmillControllerSnapshot{};
    portEXIT_CRITICAL(&snapshotMux_);

    portENTER_CRITICAL(&inclineCommandContextMux_);
    publishedInclineCommandContext_ = InclineVerificationCommandInput{};
    portEXIT_CRITICAL(&inclineCommandContextMux_);

    portENTER_CRITICAL(&commandExecutionStatusMux_);
    publishedCommandExecutionStatus_ = CommandExecutionStatus{};
    portEXIT_CRITICAL(&commandExecutionStatusMux_);
    lastReportedAbortedRequestId_ = 0;

    publishSnapshots();

    return true;
}

void ControlRuntime::end() {
    stopControlTask(1000);

    if (commandQueue_ != nullptr) {
        vQueueDelete(commandQueue_);
        commandQueue_ = nullptr;
    }

    if (initialized_) {
        dispatcher_.clearAllTargets();
        session_.end();
        controller_.end();
        initialized_ = false;
        previousCsafeQualifiedState_ = CsafeMachineState::Unknown;
        csafeStateInitialized_ = false;

        portENTER_CRITICAL(&snapshotMux_);
        publishedSessionSnapshot_ = WorkoutSessionSnapshot{};
        publishedControllerSnapshot_ = TreadmillControllerSnapshot{};
        portEXIT_CRITICAL(&snapshotMux_);

        portENTER_CRITICAL(&inclineCommandContextMux_);
        publishedInclineCommandContext_ = InclineVerificationCommandInput{};
        portEXIT_CRITICAL(&inclineCommandContextMux_);

        portENTER_CRITICAL(&commandExecutionStatusMux_);
        publishedCommandExecutionStatus_ = CommandExecutionStatus{};
        portEXIT_CRITICAL(&commandExecutionStatusMux_);
        lastReportedAbortedRequestId_ = 0;

        rampTestTracker_.reset();
        inclineTracker_.reset();
    }
}

bool ControlRuntime::isSnapshotAuthoritative(
    const ApplicationSnapshot& snapshot,
    uint32_t nowMs,
    bool* wasAuthoritative
) {
    const char* dropReason = nullptr;
    char reasonBuf[96]{};

    // 1. Initialized state check: Reject default or unpopulated snapshots
    if (snapshot.timestampMs == 0 && snapshot.sequenceNumber == 0) {
        dropReason = "Unpopulated (timestamp=0, seq=0)";
    }
    // 2. Rollover-safe snapshot age calculation
    else if ((nowMs - snapshot.timestampMs) > kMaxSnapshotAgeMs) {
        const uint32_t ageMs = nowMs - snapshot.timestampMs;
        snprintf(reasonBuf, sizeof(reasonBuf), "Age: %lu ms (limit %u ms)",
                 static_cast<unsigned long>(ageMs), static_cast<unsigned int>(kMaxSnapshotAgeMs));
        dropReason = reasonBuf;
    }
    // 3. System health check: Reject critical or fatal fault severities
    else if (snapshot.health.highestSeverity == FaultSeverity::Critical ||
             snapshot.health.highestSeverity == FaultSeverity::Fatal) {
        snprintf(reasonBuf, sizeof(reasonBuf), "Severity: %d",
                 static_cast<int>(snapshot.health.highestSeverity));
        dropReason = reasonBuf;
    }
    // 4. Speed sensor check with operational stopped-speed exemption
    else if (!snapshot.speed.initialized) {
        dropReason = "SpeedNotInit";
    } else if (snapshot.speed.status == SpeedSensorStatus::HardwareError ||
               snapshot.speed.status == SpeedSensorStatus::Uninitialized) {
        snprintf(reasonBuf, sizeof(reasonBuf), "SpeedStatus: %d",
                 static_cast<int>(snapshot.speed.status));
        dropReason = reasonBuf;
    } else if (snapshot.speed.speedKmh > 0.1f &&
               (!snapshot.speed.measurementValid ||
                snapshot.speed.status != SpeedSensorStatus::Measuring)) {
        snprintf(reasonBuf, sizeof(reasonBuf), "SpeedInvalid (valid=%d, status=%d, spd=%.2f km/h)",
                 static_cast<int>(snapshot.speed.measurementValid),
                 static_cast<int>(snapshot.speed.status),
                 snapshot.speed.speedKmh);
        dropReason = reasonBuf;
    }
    // 5. Incline sensor basic health
    else if (!snapshot.incline.initialized ||
             snapshot.incline.status == InclineStatus::HardwareError) {
        snprintf(reasonBuf, sizeof(reasonBuf), "InclineStatus: init=%d, stat=%d",
                 static_cast<int>(snapshot.incline.initialized),
                 static_cast<int>(snapshot.incline.status));
        dropReason = reasonBuf;
    }
    // 6. Runner dynamics check when moving
    else if (snapshot.runner.initialized && snapshot.speed.speedKmh > 0.1f &&
             (snapshot.runner.distancePauseReason == RunnerDistancePauseReason::SpeedInvalid ||
              snapshot.runner.distancePauseReason == RunnerDistancePauseReason::ImuInvalid)) {
        snprintf(reasonBuf, sizeof(reasonBuf), "PauseReason: %d",
                 static_cast<int>(snapshot.runner.distancePauseReason));
        dropReason = reasonBuf;
    }

    const bool authoritative = (dropReason == nullptr);

    if (wasAuthoritative != nullptr) {
        if (*wasAuthoritative && !authoritative) {
            Serial.printf("[Authority] DROPPED: Reason: %s | Time: %lu ms | Seq: %lu | Now: %lu ms\n",
                          dropReason ? dropReason : "Unknown",
                          static_cast<unsigned long>(snapshot.timestampMs),
                          static_cast<unsigned long>(snapshot.sequenceNumber),
                          static_cast<unsigned long>(nowMs));
            DiagnosticsLog::instance().addEntryf("[Authority] DROPPED: Reason: %s | Time: %lu ms | Seq: %lu | Now: %lu ms",
                                                 dropReason ? dropReason : "Unknown",
                                                 static_cast<unsigned long>(snapshot.timestampMs),
                                                 static_cast<unsigned long>(snapshot.sequenceNumber),
                                                 static_cast<unsigned long>(nowMs));
        }
        *wasAuthoritative = authoritative;
    }

    return authoritative;
}

void ControlRuntime::update(const ApplicationSnapshot& snapshot, uint32_t nowMs) {
    if (!initialized_) {
        return;
    }

    // 1. Always update the physical controller so active hardware execution can complete or report failure
    controller_.update(nowMs);

    rampTestTracker_.update(
        snapshot.speed.speedKmh,
        snapshot.speed.measurementValid,
        nowMs
    );

    portENTER_CRITICAL(&deadTimeMux_);
    deadTimeTracker_.update(
        snapshot.speed.speedKmh,
        snapshot.speed.measurementValid,
        snapshot.csafe.qualifiedState,
        console_.isEmergencyStopActive(),
        nowMs
    );
    portEXIT_CRITICAL(&deadTimeMux_);

    if (rampTestTracker_.targetDispatchRequested()) {
        TargetContext ctx;
        ctx.origin = TargetOrigin::Commissioning;
        ctx.timestampMs = nowMs;
        dispatcher_.stageSpeedTarget(rampTestTracker_.targetSpeedKmh(), ctx);
        rampTestTracker_.acknowledgeTargetDispatched();
    }

    inclineTracker_.update(
        snapshot.incline.estimatedInclinePct,
        snapshot.imu.relativeDeckAngleDeg,
        snapshot.imu.dataValid,
        nowMs
    );

    if (inclineTracker_.isHomedSettled() && !session_.isActive()) {
        requestInclineCommissioningAction(true, true);
        inclineTracker_.onHomedConfirmed(nowMs);
    }

    // Safe automatic 0% homing when treadmill is READY and incline motor has been stationary for 2.0 s.
    // Respects Test A/C: never fires during active sessions, pending commands, or interrupted descents.
    // IMU level guard prevents falsely zeroing a tilted deck (e.g. after E6/power-cycle at 14.4%).
    const bool imuLevelForZeroHome =
        !snapshot.imu.deckAngleValid ||
        (snapshot.imu.filteredDeckAngleDeg >= -3.5f && snapshot.imu.filteredDeckAngleDeg <= 1.5f);
    const bool readyHomingEligible =
        snapshot.csafe.initialized &&
        snapshot.csafe.online &&
        snapshot.csafe.machineStateFresh &&
        snapshot.csafe.qualifiedState == CsafeMachineState::Ready &&
        snapshot.incline.initialized &&
        !snapshot.incline.moving &&
        !snapshot.incline.signalPresent &&
        snapshot.incline.status != InclineStatus::QualifyingMovement &&
        imuLevelForZeroHome &&
        !session_.isActive() &&
        !controller_.isBusy() &&
        !dispatcher_.getStagedTargets().pendingIncline &&
        !console_.isEmergencyStopActive() &&
        (!snapshot.incline.homed ||
         !snapshot.incline.positionTrusted ||
         std::fabs(snapshot.incline.estimatedInclinePct) > 0.05f);

    if (readyHomingEligible) {
        if (!readyHomingSettleActive_) {
            readyHomingSettleActive_ = true;
            readyHomingSettleStartMs_ = nowMs;
        } else if (static_cast<uint32_t>(nowMs - readyHomingSettleStartMs_) >= kReadyHomingSettleMs) {
            requestInclineCommissioningAction(true, true);
            readyHomingSettleActive_ = false;
            DiagnosticsLog::instance().addEntryf(
                "[Homing] READY + stationary %lums -> confirmed 0.0%% home",
                static_cast<unsigned long>(kReadyHomingSettleMs));
        }
    } else {
        readyHomingSettleActive_ = false;
    }

    const auto ctrlSnap = controller_.getSnapshot();
    const bool learningCommandTrusted =
        ctrlSnap.speedCommandTrustedForLearning && ctrlSnap.correctedConsoleSpeedValid;
    const float commandedSpeed = learningCommandTrusted ? ctrlSnap.correctedConsoleSpeedKmh : 0.0f;
    const auto sessSnap = session_.getSnapshot();

    portENTER_CRITICAL(&speedLearningMux_);
    if (ctrlSnap.speedLearningTrustRevision != lastSpeedLearningTrustRevision_) {
        lastSpeedLearningTrustRevision_ = ctrlSnap.speedLearningTrustRevision;
        speedLearningTracker_.resetSettling(nowMs);
    }
    speedLearningTracker_.update(
        snapshot.speed.speedKmh,
        snapshot.speed.measurementValid,
        commandedSpeed,
        snapshot.csafe.qualifiedState,
        controller_.isBusy(),
        console_.isEmergencyStopActive(),
        sessSnap.rampPreFireActive,
        nowMs
    );
    portEXIT_CRITICAL(&speedLearningMux_);

    bool learningCommitReady = false;
    portENTER_CRITICAL(&speedLearningMux_);
    learningCommitReady = speedLearningTracker_.isBeltStoppedCommitReady(
        snapshot.speed.speedKmh, snapshot.csafe.qualifiedState, nowMs);
    portEXIT_CRITICAL(&speedLearningMux_);

    SpeedConfig savedCfg{};
    bool speedLearningSaved = false;
    if (learningCommitReady) {
        speedLearningSaved = SettingsService::instance().updateSpeedConfigAtomic(
            [&](SpeedConfig& latestCfg) -> bool {
                bool triggered = false;
                portENTER_CRITICAL(&speedLearningMux_);
                triggered = speedLearningTracker_.checkBeltStoppedTrigger(
                    snapshot.speed.speedKmh, snapshot.csafe.qualifiedState, latestCfg, nowMs);
                portEXIT_CRITICAL(&speedLearningMux_);
                if (!triggered) {
                    return false;
                }
                char errBuf[64]{0};
                return SpeedCalibration::validateCandidate(latestCfg, errBuf, sizeof(errBuf));
            },
            &savedCfg
        );
    }

    if (speedLearningSaved) {
        calibration_.setConfiguration(savedCfg);
        portENTER_CRITICAL(&speedLearningMux_);
        speedLearningTracker_.setActiveSpeedConfig(savedCfg);
        portEXIT_CRITICAL(&speedLearningMux_);
        Serial.printf("[SpeedLearningTracker] Auto-learned calibration updated and saved to NVS (%u points)!\n", savedCfg.pointCount);
        DiagnosticsLog::instance().addEntryf("[SpeedLearning] Auto-learned calibration updated and saved to NVS (%u points)", savedCfg.pointCount);
    }

    // E-Stop Detection (authoritative hardware GPIO 18, independent of snapshot authority)
    const bool currentEstop = console_.isEmergencyStopActive();
    if (currentEstop != previousEstopActive_) {
        previousEstopActive_ = currentEstop;
        if (currentEstop) {
            csafeGoInUseRetriesRemaining_ = 0;
            speedHold_.reset();
            inclineHold_.reset();
            inclineTracker_.abort(nowMs);
            dispatcher_.clearAllTargets();
            controller_.resetAcceptedSpeedTarget();
            controller_.resetAcceptedInclineTarget(nowMs);
            session_.registerEmergencyStop(nowMs);
            DiagnosticsLog::instance().addEntryf("[Safety] Emergency Stop engaged at %lu ms", static_cast<unsigned long>(nowMs));
            Serial.printf("[Safety] Emergency Stop engaged at %lu ms\n", static_cast<unsigned long>(nowMs));
        } else {
            session_.registerEmergencyStopCleared();
            DiagnosticsLog::instance().addEntryf("[Safety] Emergency Stop cleared at %lu ms", static_cast<unsigned long>(nowMs));
            Serial.printf("[Safety] Emergency Stop cleared at %lu ms\n", static_cast<unsigned long>(nowMs));
        }
    }

    const bool authoritative = isSnapshotAuthoritative(snapshot, nowMs, &wasAuthoritative_);

    if (authoritative) {
        lastAuthoritativeTimestampMs_ = nowMs;
        authorityLostReported_ = false;
        authorityLostSinceMs_ = 0; // Reset the loss streak - authority has recovered
        connectionWarningActive_ = false;

        // CSAFE Stop Hierarchy Detection
        const bool csafeValid = snapshot.csafe.initialized &&
                                snapshot.csafe.online &&
                                snapshot.csafe.machineStateFresh &&
                                snapshot.csafe.qualifiedState != CsafeMachineState::Unknown;
        if (csafeValid) {
            if (!csafeStateInitialized_) {
                // Re-baseline without firing transitions (initial connect or reconnect)
                previousCsafeQualifiedState_ = snapshot.csafe.qualifiedState;
                csafeStateInitialized_ = true;
            } else if (snapshot.csafe.qualifiedState != previousCsafeQualifiedState_) {
                const bool estopEngaged = currentEstop || session_.getSnapshot().isEmergencyStopped;
                // Physical Stop 1: InUse -> Paused
                if (previousCsafeQualifiedState_ == CsafeMachineState::InUse &&
                    snapshot.csafe.qualifiedState == CsafeMachineState::Paused) {
                    speedHold_.reset();
                    inclineHold_.reset();
                    if (!estopEngaged) {
                        session_.registerPhysicalStop(nowMs);
                    }
                }
                // Physical Stop 2: Paused -> Ready
                else if (previousCsafeQualifiedState_ == CsafeMachineState::Paused &&
                         snapshot.csafe.qualifiedState == CsafeMachineState::Ready) {
                    speedHold_.reset();
                    inclineHold_.reset();
                    controller_.resetAcceptedInclineTarget(nowMs);
                    if (!estopEngaged) {
                        session_.registerPhysicalStop(nowMs);
                    }
                }
                // Physical Stop 3: InUse -> Ready (Direct reset / rapid 2x Stop between CSAFE polls)
                else if (previousCsafeQualifiedState_ == CsafeMachineState::InUse &&
                         snapshot.csafe.qualifiedState == CsafeMachineState::Ready) {
                    speedHold_.reset();
                    inclineHold_.reset();
                    controller_.resetAcceptedInclineTarget(nowMs);
                    if (!estopEngaged) {
                        session_.registerDirectResetStop(nowMs);
                    }
                }
                previousCsafeQualifiedState_ = snapshot.csafe.qualifiedState;
            }
        } else {
            // Communication loss or stale telemetry: mark uninitialized so reconnect re-baselines
            csafeStateInitialized_ = false;
        }

        // 3rd Physical Stop Detection and Keypad Routing
        const bool estopEngagedNow = currentEstop || session_.getSnapshot().isEmergencyStopped;
        PhysicalButtonEvent btnEvent{};
        while (console_.receivePhysicalButtonEvent(btnEvent)) {
            const uint32_t eventTs = (btnEvent.timestampMs != 0) ? btnEvent.timestampMs : nowMs;

            // Capture last macro-button event (both Pressed and Released, including durationMs) for telemetry.
            portENTER_CRITICAL(&physicalButtonMux_);
            lastPhysicalButtonName_   = buttonName(btnEvent.button);
            lastPhysicalButtonAction_ = (btnEvent.action == PhysicalButtonAction::Pressed) ? "Pressed" : "Released";
            lastPhysicalButtonTimestampMs_ = eventTs;
            lastPhysicalButtonDurationMs_  = btnEvent.durationMs;
            physicalButtonCount_++;
            portEXIT_CRITICAL(&physicalButtonMux_);

            if (btnEvent.action == PhysicalButtonAction::Released) {
                if (btnEvent.button == ButtonId::QuickStart &&
                    csafeValid &&
                    snapshot.csafe.qualifiedState == CsafeMachineState::Paused) {
                    // On T610, QuickStart from PAUSED (0x06) does not emit 0x08 (STARTING).
                    // Arm GoInUse (0x85) on release (after key is settled) with bounded retry.
                    csafeGoInUseRetriesRemaining_ = 3;
                    csafeNextGoInUseTxMs_ = nowMs;
                    continue;
                }
                if (btnEvent.button == ButtonId::SpeedPlus || btnEvent.button == ButtonId::SpeedMinus) {
                    const bool isPlus = (btnEvent.button == ButtonId::SpeedPlus);
                    if (!estopEngagedNow && !rampTestTracker_.active() && speedHold_.isPlus == isPlus) {
                        if (speedHold_.phase == ManualAdjustPhase::Pressed) {
                            const uint32_t heldMs = (btnEvent.durationMs != 0)
                                ? btnEvent.durationMs
                                : static_cast<uint32_t>(eventTs - speedHold_.pressedMs);
                            speedHold_.hasLastReleased = true;
                            speedHold_.lastReleasedIsPlus = isPlus;
                            speedHold_.lastReleasedMs = eventTs;
                            if (heldMs < kHoldThresholdMs) {
                                const bool isChatter = (speedHold_.burstDirectionIsPlus == isPlus) &&
                                                       (speedHold_.lastGapMs < kSpeedChatterGapMs) &&
                                                       (static_cast<uint32_t>(eventTs - speedHold_.burstWindowStartMs) <= kSpeedBurstWindowMs);
                                if (!isChatter) {
                                    speedHold_.burstWindowStartMs = eventTs;
                                    speedHold_.burstCount = 1;
                                    speedHold_.burstDirectionIsPlus = isPlus;
                                } else {
                                    speedHold_.burstCount++;
                                }
                                if (speedHold_.burstCount >= kSpeedBurstThreshold) {
                                    enterSpeedHold(isPlus, eventTs);
                                    speedHold_.phase = ManualAdjustPhase::Settling;
                                    speedHold_.settlingStartedMs = eventTs;
                                    speedHold_.stabilityWindowActive = false;
                                } else {
                                    // Short step was already applied immediately on Pressed for instant GUI feedback.
                                    speedHold_.reset();
                                }
                            } else {
                                enterSpeedHold(isPlus, eventTs);
                                speedHold_.phase = ManualAdjustPhase::Settling;
                                speedHold_.settlingStartedMs = eventTs;
                                speedHold_.stabilityWindowActive = false;
                            }
                        } else if (speedHold_.phase == ManualAdjustPhase::Holding) {
                            speedHold_.hasLastReleased = true;
                            speedHold_.lastReleasedIsPlus = isPlus;
                            speedHold_.lastReleasedMs = eventTs;
                            speedHold_.phase = ManualAdjustPhase::Settling;
                            speedHold_.settlingStartedMs = eventTs;
                            speedHold_.stabilityWindowActive = false;
                        } else if (speedHold_.phase == ManualAdjustPhase::Settling) {
                            speedHold_.hasLastReleased = true;
                            speedHold_.lastReleasedIsPlus = isPlus;
                            speedHold_.lastReleasedMs = eventTs;
                            speedHold_.settlingStartedMs = eventTs;
                            speedHold_.stabilityWindowActive = false;
                        }
                    }
                    continue;
                }
                if (btnEvent.button == ButtonId::InclinePlus || btnEvent.button == ButtonId::InclineMinus) {
                    const bool isPlus = (btnEvent.button == ButtonId::InclinePlus);
                    if (!estopEngagedNow) {
                        onLocalInclineInput();
                    }
                    if (!estopEngagedNow && inclineHold_.isPlus == isPlus) {
                        if (inclineHold_.phase == ManualAdjustPhase::Pressed) {
                            const uint32_t heldMs = (btnEvent.durationMs != 0)
                                ? btnEvent.durationMs
                                : static_cast<uint32_t>(eventTs - inclineHold_.pressedMs);
                            inclineHold_.hasLastReleased = true;
                            inclineHold_.lastReleasedIsPlus = isPlus;
                            inclineHold_.lastReleasedMs = eventTs;
                            if (heldMs < kInclineHoldThresholdMs) {
                                const bool isChatter = (inclineHold_.burstDirectionIsPlus == isPlus) &&
                                                       (inclineHold_.lastGapMs < kInclineChatterGapMs) &&
                                                       (static_cast<uint32_t>(eventTs - inclineHold_.burstWindowStartMs) <= kInclineBurstWindowMs);
                                if (!isChatter) {
                                    inclineHold_.burstWindowStartMs = eventTs;
                                    inclineHold_.burstCount = 1;
                                    inclineHold_.burstDirectionIsPlus = isPlus;
                                } else {
                                    inclineHold_.burstCount++;
                                }
                                if (inclineHold_.burstCount >= kInclineBurstThreshold) {
                                    enterInclineHold(isPlus, eventTs);
                                    inclineHold_.phase = ManualAdjustPhase::Settling;
                                    inclineHold_.settlingStartedMs = eventTs;
                                    inclineHold_.stabilityWindowActive = false;
                                    DiagnosticsLog::instance().addEntryf(
                                        "[ManualAdjust] Incline%s chatter(%u) -> Settling",
                                        isPlus ? "+" : "-", static_cast<unsigned>(inclineHold_.burstCount));
                                } else {
                                    const bool suppress = inclineHold_.suppressShortStep;
                                    inclineHold_.reset();
                                    if (!suppress) {
                                        applyShortPhysicalInclineStep(isPlus, snapshot, eventTs);
                                    }
                                }
                            } else {
                                enterInclineHold(isPlus, eventTs);
                                inclineHold_.phase = ManualAdjustPhase::Settling;
                                inclineHold_.settlingStartedMs = eventTs;
                                inclineHold_.stabilityWindowActive = false;
                                DiagnosticsLog::instance().addEntryf(
                                    "[ManualAdjust] Incline%s release (%lums) -> Settling",
                                    isPlus ? "+" : "-", static_cast<unsigned long>(heldMs));
                            }
                        } else if (inclineHold_.phase == ManualAdjustPhase::Holding) {
                            inclineHold_.hasLastReleased = true;
                            inclineHold_.lastReleasedIsPlus = isPlus;
                            inclineHold_.lastReleasedMs = eventTs;
                            inclineHold_.phase = ManualAdjustPhase::Settling;
                            inclineHold_.settlingStartedMs = eventTs;
                            inclineHold_.stabilityWindowActive = false;
                            DiagnosticsLog::instance().addEntryf(
                                "[ManualAdjust] Incline%s Holding release -> Settling",
                                isPlus ? "+" : "-");
                        } else if (inclineHold_.phase == ManualAdjustPhase::Settling) {
                            inclineHold_.hasLastReleased = true;
                            inclineHold_.lastReleasedIsPlus = isPlus;
                            inclineHold_.lastReleasedMs = eventTs;
                            inclineHold_.settlingStartedMs = eventTs;
                        }
                    }
                    continue;
                }
                continue;
            }
            if (btnEvent.action != PhysicalButtonAction::Pressed) {
                continue;
            }

            if (btnEvent.button == ButtonId::Stop) {
                csafeGoInUseRetriesRemaining_ = 0;
                speedHold_.reset();
                inclineHold_.reset();
                const bool estopEngaged = currentEstop || session_.getSnapshot().isEmergencyStopped;
                if (!estopEngaged &&
                    session_.getSnapshot().continuationWindowActive &&
                    csafeValid &&
                    snapshot.csafe.qualifiedState == CsafeMachineState::Ready) {
                    session_.registerPhysicalStop(eventTs);
                }
            } else if (btnEvent.button == ButtonId::QuickStart) {
                // Physical QuickStart is handled by treadmill hardware independently.
                // Only when starting from READY/STARTING (belt reset) does T610 restart at 1.0 km/h
                // and drive incline toward 0% (Down). From PAUSED (1x Stop), T610 preserves both
                // speed and incline, so do not overwrite speed target or emit a false Down hint.
                const bool isBeltResetStart = csafeValid &&
                    (snapshot.csafe.qualifiedState == CsafeMachineState::Ready ||
                     snapshot.csafe.qualifiedState == CsafeMachineState::Starting);
                if (isBeltResetStart) {
                    controller_.observePhysicalSpeedAdjustment(1.0f, eventTs);
                    controller_.observePhysicalInclineAdjustment(
                        0.0f,
                        static_cast<uint8_t>(InclineDirection::Down),
                        InclineDirectionHintSource::PhysicalQuickStart,
                        eventTs
                    );
                }
            } else if (btnEvent.button == ButtonId::SpeedPlus || btnEvent.button == ButtonId::SpeedMinus) {
                if (rampTestTracker_.active() || estopEngagedNow) continue;
                speedVerify_.clear();
                const bool isPlus = (btnEvent.button == ButtonId::SpeedPlus);
                const uint32_t gapMs = (speedHold_.hasLastReleased && speedHold_.lastReleasedIsPlus == isPlus)
                    ? static_cast<uint32_t>(eventTs - speedHold_.lastReleasedMs)
                    : UINT32_MAX;
                const bool isBounce = (gapMs < kSameButtonRefractoryMs);
                if (speedHold_.phase == ManualAdjustPhase::Settling) {
                    if (gapMs < kHoldChatterResumeGapMs && speedHold_.isPlus == isPlus) {
                        // Brief (<220 ms) switch chatter dropout mid-hold:
                        // resume Holding seamlessly WITHOUT resetting lastRepeatStepMs,
                        // otherwise rapid 36-106 ms chatter pulses starve the 113 ms repeat timer!
                        speedHold_.phase = ManualAdjustPhase::Holding;
                        speedHold_.lastBuzzerCount = console_.getBuzzerStartCount();
                    } else {
                        // Fine-tune tap while Settling: apply immediate +/-0.1 dead-reckoning step
                        // and extend Settling so MLR reconciles to the final steady belt speed.
                        speedHold_.isPlus = isPlus;
                        speedHold_.settlingStartedMs = eventTs;
                        speedHold_.stabilityWindowActive = false;
                        if (!isBounce) {
                            applyShortPhysicalSpeedStep(isPlus, snapshot, eventTs);
                        }
                    }
                } else if (speedHold_.phase == ManualAdjustPhase::Idle) {
                    speedHold_.reset();
                    speedHold_.phase = ManualAdjustPhase::Pressed;
                    speedHold_.isPlus = isPlus;
                    speedHold_.pressedMs = eventTs;
                    speedHold_.holdAnchorMs = eventTs;
                    speedHold_.lastBuzzerCount = console_.getBuzzerStartCount();
                    speedHold_.lastGapMs = gapMs;
                    speedHold_.suppressShortStep = isBounce;
                    // Apply immediate +/-0.1 km/h on Pressed (instead of waiting for Released)
                    // so GUI updates with near-zero latency.
                    if (!isBounce) {
                        applyShortPhysicalSpeedStep(isPlus, snapshot, eventTs);
                    }
                }
            } else if (btnEvent.button == ButtonId::InclinePlus || btnEvent.button == ButtonId::InclineMinus) {
                if (estopEngagedNow) continue;
                const bool isPlus = (btnEvent.button == ButtonId::InclinePlus);
                const uint32_t gapMs = (inclineHold_.hasLastReleased && inclineHold_.lastReleasedIsPlus == isPlus)
                    ? static_cast<uint32_t>(eventTs - inclineHold_.lastReleasedMs)
                    : UINT32_MAX;
                const bool isBounce = (gapMs < kSameButtonRefractoryMs);
                if (inclineHold_.phase == ManualAdjustPhase::Settling &&
                    inclineHold_.isPlus == isPlus &&
                    gapMs < kHoldChatterResumeGapMs) {
                    // Brief (<220 ms) switch chatter dropout mid-hold:
                    // resume Holding seamlessly WITHOUT resetting lastRepeatStepMs,
                    // matching Speed +/- so dead-reckoning continues ticking instead of freezing.
                    inclineHold_.phase = ManualAdjustPhase::Holding;
                    inclineHold_.lastBuzzerCount = console_.getBuzzerStartCount();
                } else if (inclineHold_.phase == ManualAdjustPhase::Idle || inclineHold_.phase == ManualAdjustPhase::Settling) {
                    // Publish direction hint immediately on Pressed (before motor pulses start)
                    // so InclineSensor always attributes movement direction and keeps positionTrusted.
                    const uint8_t dirHint = static_cast<uint8_t>(isPlus ? InclineDirection::Up : InclineDirection::Down);
                    const InclineDirectionHintSource source = isPlus
                        ? InclineDirectionHintSource::PhysicalInclinePlus
                        : InclineDirectionHintSource::PhysicalInclineMinus;
                    controller_.publishInclineDirectionHint(dirHint, source, eventTs);

                    inclineHold_.reset();
                    inclineHold_.phase = ManualAdjustPhase::Pressed;
                    inclineHold_.isPlus = isPlus;
                    inclineHold_.pressedMs = eventTs;
                    inclineHold_.holdAnchorMs = eventTs;
                    inclineHold_.lastBuzzerCount = console_.getBuzzerStartCount();
                    inclineHold_.lastGapMs = gapMs;
                    // Still track bounce presses so a >=500ms hold or chatter burst is never dropped,
                    // while preventing a single short bounce from double-stepping +/-0.1%.
                    inclineHold_.suppressShortStep = isBounce;
                }
            }
        }

        // Advance per-axis ManualAdjusting timers, settling windows, and watchdogs.
        if (estopEngagedNow) {
            speedHold_.reset();
            inclineHold_.reset();
            controller_.resetAcceptedSpeedTarget();
            speedVerify_.clear();
        } else {
            updateManualAdjusting(snapshot, nowMs);
        }

        // Bounded GoInUse (0x85) retry while T610 stays in PAUSED (0x06) after QuickStart release.
        if (OtaManager::instance().isOtaInProgress()) {
            speedVerify_.clear();
            csafeGoInUseRetriesRemaining_ = 0;
        } else {
            if (csafeGoInUseRetriesRemaining_ > 0) {
                if (!csafeValid || currentEstop || snapshot.csafe.qualifiedState != CsafeMachineState::Paused) {
                    csafeGoInUseRetriesRemaining_ = 0;
                } else if (static_cast<int32_t>(nowMs - csafeNextGoInUseTxMs_) >= 0) {
                    const bool sent = CsafeInterface::sendShortCommandActive(0x85);
                    DiagnosticsLog::instance().addEntryf(
                        "[CSAFE] QuickStart release -> TX GoInUse (0x85) rem=%u sent=%d",
                        static_cast<unsigned>(csafeGoInUseRetriesRemaining_), sent ? 1 : 0);
                    csafeGoInUseRetriesRemaining_--;
                    csafeNextGoInUseTxMs_ = nowMs + 1000U;
                }
            }

            // 2. Execute sequenced coordinator tick (session.update followed by dispatcher.update)
            const auto preCtrlSnap = controller_.getSnapshot();
            const bool knownSpeedTrusted = preCtrlSnap.physicalSpeedTargetValid &&
                                           preCtrlSnap.speedCommandTrustedForLearning &&
                                           !isSpeedManualAdjusting();
            coordinator_.tick(
                session_,
                dispatcher_,
                adapter_,
                snapshot,
                nowMs,
                knownSpeedTrusted,
                preCtrlSnap.acceptedPhysicalSpeedTargetKmh
            );
        }

        // 2b. Closed-loop speed command verification (2.5 s check):
        // If a completed outbound speed command fails to move the belt at all (e.g. T610 console
        // ignored 1-0-Enter on cooldown), retry once automatically after 2.5 s.
        {
            const auto ctrlSnap = controller_.getSnapshot();
            const bool canVerify = !estopEngagedNow &&
                                   !OtaManager::instance().isOtaInProgress() &&
                                   !rampTestTracker_.active() &&
                                   !isSpeedManualAdjusting() &&
                                   csafeValid &&
                                   snapshot.csafe.qualifiedState == CsafeMachineState::InUse;
            if (!canVerify || ctrlSnap.busy) {
                if (!canVerify) speedVerify_.clear();
            } else {
                if (ctrlSnap.state == TreadmillControllerState::Completed &&
                    ctrlSnap.physicalSpeedTargetValid &&
                    ctrlSnap.speedCommandTrustedForLearning &&
                    ctrlSnap.speedLearningTrustRevision != speedVerify_.lastTrustRev) {
                    const float prevTarget = speedVerify_.targetKmh;
                    speedVerify_.lastTrustRev = ctrlSnap.speedLearningTrustRevision;
                    speedVerify_.active = true;
                    speedVerify_.completedMs = nowMs;
                    speedVerify_.targetKmh = ctrlSnap.acceptedPhysicalSpeedTargetKmh;
                    speedVerify_.startMeasuredKmh = snapshot.speed.measurementValid ? snapshot.speed.speedKmh : 0.0f;
                    // Reset retry allowance only when target changes meaningfully
                    if (std::abs(ctrlSnap.acceptedPhysicalSpeedTargetKmh - prevTarget) > 0.2f) {
                        speedVerify_.retried = false;
                    }
                }
                const bool isDecel = (speedVerify_.targetKmh < speedVerify_.startMeasuredKmh);
                const uint32_t verifyDelayMs = (speedVerify_.startMeasuredKmh < kSpeedVerifyLowSpeedThresholdKmh)
                    ? kSpeedVerifyLowSpeedDelayMs
                    : (isDecel ? kSpeedVerifyDecelDelayMs : kSpeedVerifyDelayMs);
                if (speedVerify_.active &&
                    static_cast<uint32_t>(nowMs - speedVerify_.completedMs) >= verifyDelayMs) {
                    speedVerify_.active = false;
                    if (snapshot.speed.measurementValid && std::isfinite(snapshot.speed.speedKmh)) {
                        const float meas = snapshot.speed.speedKmh;
                        const float tgt = speedVerify_.targetKmh;
                        const float err = std::abs(meas - tgt);
                        const float dir = (tgt > speedVerify_.startMeasuredKmh) ? 1.0f : -1.0f;
                        const float progress = (meas - speedVerify_.startMeasuredKmh) * dir;
                        if (err > kSpeedVerifyErrorKmh && progress < kSpeedVerifyMinProgressKmh && !speedVerify_.retried) {
                            speedVerify_.retried = true;
                            DiagnosticsLog::instance().addEntryf(
                                "[SpeedVerify] Belt did not respond after %.1fs (meas=%.1f tgt=%.1f), retrying",
                                static_cast<float>(verifyDelayMs) / 1000.0f, meas, tgt);
                            controller_.resetAcceptedSpeedTarget();
                            controller_.submitSpeedTarget(tgt, nowMs);
                        } else if (err <= kSpeedVerifyErrorKmh || progress >= kSpeedVerifyMinProgressKmh) {
                            speedVerify_.retried = false;
                        }
                    }
                }
            }
        }

        // On a fresh start from READY/STARTING (manual or interval with unset/FREE warmup),
        // ControlCoordinator intentionally sends no outbound default commands because T610
        // natively starts at 1.0 km/h and 0.0%. Passively record those known setpoints for
        // any axis without a configured/pending target so the UI displays targets (not raw
        // sensor drift) and physical +/- presses step from 1.0 km/h and 0.0%.
        const auto postSessSnap = session_.getSnapshot();
        if (postSessSnap.freshSessionStarted &&
            !coordinator_.lastFreshStartWasFromPaused()) {
            const auto st = dispatcher_.getStagedTargets();
            const auto ctrlSnap = controller_.getSnapshot();
            const bool alreadyRunningWithTarget =
                ctrlSnap.physicalSpeedTargetValid &&
                ctrlSnap.acceptedPhysicalSpeedTargetKmh >= 0.5f &&
                snapshot.speed.speedKmh >= 1.5f;
            if (!st.pendingSpeed && !postSessSnap.hasSpeedTarget && !alreadyRunningWithTarget) {
                controller_.observePhysicalSpeedAdjustment(1.0f, nowMs);
            }
            if (!st.pendingIncline && !postSessSnap.hasInclineTarget && !alreadyRunningWithTarget) {
                controller_.observePhysicalInclineAdjustment(0.0f, 0, InclineDirectionHintSource::PhysicalQuickStart, nowMs);
            }
        }
    } else {
        lostAuthorityCount_++;
        if (authorityLostSinceMs_ == 0) {
            authorityLostSinceMs_ = nowMs;
        }
        connectionWarningActive_ = (nowMs - authorityLostSinceMs_) >= kAuthorityLossWarningThresholdMs;
        if (connectionWarningActive_ && !authorityLostReported_) {
            DiagnosticsLog::instance().addEntryf(
                "Authority lost for >= %lums, showing reconnect indicator",
                static_cast<unsigned long>(nowMs - authorityLostSinceMs_));
            authorityLostReported_ = true;
        }

        csafeStateInitialized_ = false;

        // Unconditionally drain physical button queue even when authority is lost, but do not trigger Stop.
        // Physical button observations are still recorded for diagnostic display in Service Console.
        PhysicalButtonEvent btnEvent{};
        while (console_.receivePhysicalButtonEvent(btnEvent)) {
            if (btnEvent.action == PhysicalButtonAction::Pressed) {
                portENTER_CRITICAL(&physicalButtonMux_);
                lastPhysicalButtonName_   = buttonName(btnEvent.button);
                lastPhysicalButtonAction_ = "Pressed";
                lastPhysicalButtonTimestampMs_ = (btnEvent.timestampMs != 0) ? btnEvent.timestampMs : nowMs;
                lastPhysicalButtonDurationMs_  = btnEvent.durationMs;
                physicalButtonCount_++;
                portEXIT_CRITICAL(&physicalButtonMux_);
            }
        }

        // 3. LOST SNAPSHOT POLICY:
        // - Do NOT call coordinator_.tick()
        // - Do NOT call dispatcher_.update() (prevents target ingestion & delivery)
        // - Do NOT clear session intent or dispatcher staging
        // - Do NOT issue physical speed or incline commands
        // - Do NOT suspend session_: telemetry jitter must freeze data integration,
        //   but must never freeze the athlete's workout session state while the belt moves.
    }

    // 4. Publish latest incline verification command input and command execution status for cross-core consumers
    publishInclineVerificationCommandInput();
    publishCommandExecutionStatus();
    publishSnapshots();
}

bool ControlRuntime::armWorkout(const ExpandedWorkout* workout, uint32_t nowMs) {
    if (!initialized_ || workout == nullptr || workout->totalSteps == 0) {
        return false;
    }
    const WorkoutSessionSnapshot currentSnap = session_.getSnapshot();
    const bool isManualActive = session_.isActive() &&
        (currentSnap.workoutId == WorkoutSession::kFreeRunWorkoutId);
    const bool isArmed = (currentSnap.state == WorkoutSessionState::Armed);
    // Prevent workout loading or rebinding while session or ramp test is active (allow manual transition or re-arming while merely armed)
    if ((session_.isActive() && !isManualActive && !isArmed) || rampTestTracker_.active()) {
        return false;
    }
    dispatcher_.clearForNewSession();
    const bool armed = session_.armWorkout(workout, nowMs);
    if (armed) {
        publishSnapshots();
    }
    return armed;
}

bool ControlRuntime::abortWorkout(uint32_t nowMs) {
    if (!initialized_) {
        return false;
    }
    dispatcher_.clearWorkoutTargets();
    const bool aborted = session_.abortSession(nowMs);
    if (aborted) {
        publishSnapshots();
    }
    return aborted;
}

bool ControlRuntime::finalizeWorkout(uint32_t nowMs) {
    if (!initialized_) {
        return false;
    }
    dispatcher_.clearWorkoutTargets();
    const bool finalized = session_.finalizeSession(nowMs);
    if (finalized) {
        publishSnapshots();
    }
    return finalized;
}

bool ControlRuntime::canSafelyModifyWorkoutEngine() const {
    return !session_.isActive();
}

bool ControlRuntime::startControlTask(ApplicationOrchestrator* orchestrator) {
    if (taskRunning_ || taskHandle_ != nullptr) {
        return true;
    }
    if (orchestrator == nullptr) {
        return false;
    }

    orchestrator_ = orchestrator;
    stopRequested_ = false;
    taskRunning_ = false;

    exitSem_ = xSemaphoreCreateBinary();
    if (exitSem_ == nullptr) {
        return false;
    }

    BaseType_t result = xTaskCreatePinnedToCore(
        taskEntry,
        "ControlRuntime",
        kTaskStackSize,
        this,
        kTaskPriority,
        &taskHandle_,
        kTaskCore // Pinned strictly to Core 0 (PRO_CPU)
    );

    if (result != pdPASS) {
        vSemaphoreDelete(exitSem_);
        exitSem_ = nullptr;
        taskHandle_ = nullptr;
        return false;
    }

    return true;
}

bool ControlRuntime::stopControlTask(uint32_t timeoutMs) {
    if (!taskRunning_ && taskHandle_ == nullptr) {
        return true;
    }

    stopRequested_ = true;

    bool cleanExit = false;
    if (exitSem_ != nullptr) {
        cleanExit = (xSemaphoreTake(exitSem_, pdMS_TO_TICKS(timeoutMs)) == pdTRUE);
    }

    if (cleanExit) {
        taskHandle_ = nullptr;
        if (exitSem_ != nullptr) {
            vSemaphoreDelete(exitSem_);
            exitSem_ = nullptr;
        }
    } else {
        if (taskHandle_ != nullptr) {
            // Task must be removed either way to avoid a permanently stuck reference, but a
            // forced (non-clean) deletion means the task may still have been mid-execution and
            // could reference exitSem_ - do not delete it in that case.
            vTaskDelete(taskHandle_);
            taskHandle_ = nullptr;
        }
        if (diagnostics_ != nullptr) {
            // Forced termination: report it, and deliberately leak exitSem_ rather than risk a
            // use-after-free on a task that may not have actually stopped touching it yet.
            diagnostics_->reportFault(FaultCode::SystemWatchdogWarning, millis());
        }
    }
    taskRunning_ = false;
    stopRequested_ = false;

    return cleanExit;
}

bool ControlRuntime::isTaskRunning() const {
    return taskRunning_;
}

void ControlRuntime::taskEntry(void* param) {
    auto* self = static_cast<ControlRuntime*>(param);
    if (self != nullptr) {
        self->runTaskLoop();
    }
}

void ControlRuntime::runTaskLoop() {
    taskRunning_ = true;
    TickType_t lastWakeTime = xTaskGetTickCount();
    const TickType_t periodTicks = pdMS_TO_TICKS(kPeriodMs);

    while (!stopRequested_) {
        const uint32_t nowMs = millis();

        // 0. Drain staged external commands up to batch limit (8)
        processQueuedCommands(nowMs);

        ApplicationSnapshot snap{};
        if (orchestrator_ != nullptr) {
            snap = orchestrator_->getSnapshot();
        }

        // Latch release: check if requested targets have been reached
        {
            const bool beltActive = (snap.csafe.qualifiedState == CsafeMachineState::InUse ||
                                     snap.csafe.qualifiedState == CsafeMachineState::Starting);
            const bool estopActive = console_.isEmergencyStopActive();
            portENTER_CRITICAL(&requestedTargetMux_);
            if (requestedSpeedActive_ &&
                (fabsf(requestedSpeedKmh_ - snap.speed.speedKmh) < kRequestedReachedTolerance ||
                 !beltActive || estopActive || (nowMs - requestedSpeedSinceMs_) > kRequestedMaxAgeMs)) {
                requestedSpeedActive_ = false;
            }
            if (requestedInclineActive_ &&
                (fabsf(requestedInclinePct_ - snap.incline.estimatedInclinePct) < kRequestedReachedTolerance ||
                 !beltActive || estopActive || (nowMs - requestedInclineSinceMs_) > kRequestedMaxAgeMs)) {
                requestedInclineActive_ = false;
            }
            portEXIT_CRITICAL(&requestedTargetMux_);
        }

        this->update(snap, nowMs);
        // Process BLE FTMS incline requests/pending slot AFTER all local inputs in the same iteration
        // so physical T610 buttons and tablet SetIncline always win deterministically.
        processBleInclineControl(snap, nowMs);

        const uint32_t executionDurationMs = millis() - nowMs;
        loopCount_++;
        if (executionDurationMs > kPeriodMs) {
            overrunCount_++;
        }

        const BaseType_t delaySuccess = xTaskDelayUntil(&lastWakeTime, periodTicks);
        if (delaySuccess != pdTRUE) {
            deadlineMissCount_++;
        }
    }

    taskRunning_ = false;
    TaskHandle_t localHandle = taskHandle_;
    taskHandle_ = nullptr;
    if (exitSem_ != nullptr) {
        xSemaphoreGive(exitSem_);
    }
    vTaskDelete(localHandle);
}

void ControlRuntime::processQueuedCommands(uint32_t nowMs) {
    ControlCommand cmd{};
    size_t processed = 0;
    bool hasStagedSpeedInBatch = false;
    float stagedSpeedInBatch = 0.0f;
    bool hasStagedInclineInBatch = false;
    float stagedInclineInBatch = 0.0f;
    const float maxSpeed = calibration_.getMaxAchievableSpeedKmh();
    while (commandQueue_ != nullptr && xQueueReceive(commandQueue_, &cmd, 0) == pdTRUE && processed < 8) {
        const uint32_t cmdNowMs = (cmd.timestampMs != 0) ? cmd.timestampMs : nowMs;
        switch (cmd.type) {
            case ControlCommandType::QuickStart:
                if (!rampTestTracker_.active()) {
                    if (controller_.submitSpeedTarget(1.0f, cmdNowMs)) {
                        stagedSpeedInBatch = 1.0f;
                        hasStagedSpeedInBatch = true;
                    }
                }
                break;
            case ControlCommandType::Stop:
                speedHold_.reset();
                inclineHold_.reset();
                rampTestTracker_.abort(cmdNowMs);
                inclineTracker_.abort(cmdNowMs);
                dispatcher_.clearAllTargets();
                controller_.submitStop(cmdNowMs);
                hasStagedSpeedInBatch = false;
                stagedSpeedInBatch = 0.0f;
                break;
            case ControlCommandType::Pause:
                speedHold_.reset();
                inclineHold_.reset();
                dispatcher_.clearWorkoutTargets();
                session_.suspend(cmdNowMs);
                hasStagedSpeedInBatch = false;
                stagedSpeedInBatch = 0.0f;
                break;
            case ControlCommandType::Resume:
                inclineTracker_.abort(cmdNowMs);
                if (session_.getSnapshot().continuationWindowActive) {
                    session_.dismissContinuationWindow();
                } else if (!session_.isActive() && !rampTestTracker_.active()) {
                    controller_.submitSpeedTarget(1.0f, cmdNowMs);
                }
                break;
            case ControlCommandType::SetSpeed: {
                if (rampTestTracker_.active()) {
                    break;
                }
                // Explicit tablet override cancels any active physical Speed hold/settling.
                speedHold_.reset();
                speedVerify_.clear();
                TargetContext ctx;
                if (session_.isActive()) {
                    ctx.origin = TargetOrigin::SessionManualAdjustment;
                    ctx.sessionGeneration = session_.getSessionGeneration();
                    ctx.stepIndex = session_.getCurrentStepIndex();
                } else {
                    ctx.origin = TargetOrigin::StandaloneManual;
                }
                ctx.timestampMs = cmdNowMs;
                dispatcher_.stageSpeedTarget(cmd.data.target.speedKmh, ctx);
                session_.reportWorkSpeedAdjustment(cmd.data.target.speedKmh);
                if (std::isfinite(cmd.data.target.speedKmh)) {
                    float staged = cmd.data.target.speedKmh;
                    if (staged > 0.0f) {
                        if (staged < 0.8f) staged = 0.8f;
                        if (staged > maxSpeed) staged = maxSpeed;
                    } else {
                        staged = 0.0f;
                    }
                    stagedSpeedInBatch = staged;
                    hasStagedSpeedInBatch = true;
                }
                portENTER_CRITICAL(&requestedTargetMux_);
                requestedSpeedKmh_ = cmd.data.target.speedKmh; requestedSpeedActive_ = true; requestedSpeedSinceMs_ = cmdNowMs;
                portEXIT_CRITICAL(&requestedTargetMux_);
                break;
            }
            case ControlCommandType::SetIncline: {
                onLocalInclineInput();
                // Explicit tablet override cancels any active physical Incline hold/settling.
                inclineHold_.reset();
                TargetContext ctx;
                if (session_.isActive()) {
                    ctx.origin = TargetOrigin::SessionManualAdjustment;
                    ctx.sessionGeneration = session_.getSessionGeneration();
                    ctx.stepIndex = session_.getCurrentStepIndex();
                } else {
                    ctx.origin = TargetOrigin::StandaloneManual;
                }
                ctx.timestampMs = cmdNowMs;
                inclineTracker_.abort(cmdNowMs);
                dispatcher_.stageInclineTarget(cmd.data.target.inclinePct, ctx);
                session_.reportStepInclineAdjustment(cmd.data.target.inclinePct);
                if (std::isfinite(cmd.data.target.inclinePct)) {
                    float inc = std::round(cmd.data.target.inclinePct * 10.0f) / 10.0f;
                    if (inc < 0.0f) inc = 0.0f;
                    if (inc > 15.0f) inc = 15.0f;
                    stagedInclineInBatch = inc;
                    hasStagedInclineInBatch = true;
                }
                portENTER_CRITICAL(&requestedTargetMux_);
                requestedInclinePct_ = cmd.data.target.inclinePct; requestedInclineActive_ = true; requestedInclineSinceMs_ = cmdNowMs;
                portEXIT_CRITICAL(&requestedTargetMux_);
                break;
            }
            case ControlCommandType::StepSpeed: {
                if (rampTestTracker_.active()) {
                    break;
                }
                speedHold_.reset();
                speedVerify_.clear();
                const float acceptedTarget = controller_.getSnapshot().acceptedPhysicalSpeedTargetKmh;
                // Anchor on the staged batch target when multiple StepSpeed commands arrive in one tick;
                // otherwise prefer accepted target or fall back to observed belt speed.
                const float observedSpd = (orchestrator_ != nullptr) ? orchestrator_->getSnapshot().speed.speedKmh : 0.0f;
                const StagedTargets stagedBefore = dispatcher_.getStagedTargets();
                const float beltMovingThreshold = session_.getConfig().beltMovingThresholdKmh;
                const bool usedDispatcherStaged = (!hasStagedSpeedInBatch && stagedBefore.pendingSpeed);
                const bool usedObserved = (!hasStagedSpeedInBatch && !usedDispatcherStaged && acceptedTarget <= beltMovingThreshold);
                const float currentSpd = hasStagedSpeedInBatch
                    ? stagedSpeedInBatch
                    : (usedDispatcherStaged ? stagedBefore.speedKmh : (usedObserved ? observedSpd : acceptedTarget));

                DiagnosticsLog::instance().addEntryf(
                    "[StepSpeed] delta=%.2f: accepted=%.2f, observed=%.2f, threshold=%.2f, staged=%d -> baseline=%.2f (%s)",
                    cmd.data.stepSpeed.deltaSpeedKmh, acceptedTarget, observedSpd, beltMovingThreshold,
                    hasStagedSpeedInBatch ? 1 : 0, currentSpd,
                    hasStagedSpeedInBatch ? "used batchStaged" : (usedObserved ? "FALLBACK to observedSpd" : "used acceptedTarget"));
                Serial.printf(
                    "[StepSpeed] delta=%.2f: accepted=%.2f, observed=%.2f, threshold=%.2f, staged=%d -> baseline=%.2f (%s)\n",
                    cmd.data.stepSpeed.deltaSpeedKmh, acceptedTarget, observedSpd, beltMovingThreshold,
                    hasStagedSpeedInBatch ? 1 : 0, currentSpd,
                    hasStagedSpeedInBatch ? "used batchStaged" : (usedObserved ? "FALLBACK to observedSpd" : "used acceptedTarget"));
                TargetContext ctx;
                if (session_.isActive()) {
                    ctx.origin = TargetOrigin::SessionManualAdjustment;
                    ctx.sessionGeneration = session_.getSessionGeneration();
                    ctx.stepIndex = session_.getCurrentStepIndex();
                } else {
                    ctx.origin = TargetOrigin::StandaloneManual;
                }
                ctx.timestampMs = cmdNowMs;
                float nextSpeed = currentSpd + cmd.data.stepSpeed.deltaSpeedKmh;
                if (nextSpeed <= 0.0f) {
                    nextSpeed = 0.0f;
                } else {
                    if (nextSpeed < 0.8f) nextSpeed = 0.8f;
                    if (nextSpeed > maxSpeed) nextSpeed = maxSpeed;
                }
                stagedSpeedInBatch = nextSpeed;
                hasStagedSpeedInBatch = true;
                dispatcher_.stepSpeedTarget(cmd.data.stepSpeed.deltaSpeedKmh, currentSpd, ctx);
                session_.reportWorkSpeedAdjustment(nextSpeed);
                portENTER_CRITICAL(&requestedTargetMux_);
                requestedSpeedKmh_ = nextSpeed; requestedSpeedActive_ = true; requestedSpeedSinceMs_ = cmdNowMs;
                portEXIT_CRITICAL(&requestedTargetMux_);
                break;
            }
            case ControlCommandType::StepIncline: {
                onLocalInclineInput();
                inclineHold_.reset();
                const StagedTargets stagedIncBefore = dispatcher_.getStagedTargets();
                const float currentInc = hasStagedInclineInBatch
                    ? stagedInclineInBatch
                    : (stagedIncBefore.pendingIncline ? stagedIncBefore.inclinePct : controller_.getSnapshot().acceptedInclineTargetPct);
                TargetContext ctx;
                if (session_.isActive()) {
                    ctx.origin = TargetOrigin::SessionManualAdjustment;
                    ctx.sessionGeneration = session_.getSessionGeneration();
                    ctx.stepIndex = session_.getCurrentStepIndex();
                } else {
                    ctx.origin = TargetOrigin::StandaloneManual;
                }
                ctx.timestampMs = cmdNowMs;
                float nextInc = std::round((currentInc + cmd.data.stepIncline.deltaInclinePct) * 10.0f) / 10.0f;
                if (nextInc < 0.0f) nextInc = 0.0f;
                if (nextInc > 15.0f) nextInc = 15.0f;
                stagedInclineInBatch = nextInc;
                hasStagedInclineInBatch = true;
                dispatcher_.stepInclineTarget(cmd.data.stepIncline.deltaInclinePct, currentInc, ctx);
                session_.reportStepInclineAdjustment(nextInc);
                portENTER_CRITICAL(&requestedTargetMux_);
                requestedInclinePct_ = nextInc; requestedInclineActive_ = true; requestedInclineSinceMs_ = cmdNowMs;
                portEXIT_CRITICAL(&requestedTargetMux_);
                break;
            }
            case ControlCommandType::ArmWorkout: {
                const WorkoutSessionSnapshot currentSnap = session_.getSnapshot();
                const bool isManualActive = session_.isActive() &&
                    (currentSnap.workoutId == WorkoutSession::kFreeRunWorkoutId);
                const bool isArmed = (currentSnap.state == WorkoutSessionState::Armed);
                if ((session_.isActive() && !isManualActive && !isArmed) || rampTestTracker_.active()) {
                    Serial.println("[ControlRuntime] Cannot arm workout: structured session or ramp test already active");
                    break;
                }
                const WorkoutDefinition* def = SettingsService::instance().findWorkout(
                    cmd.data.arm.userId, cmd.data.arm.workoutId);
                if (def != nullptr && workoutEngine_.loadWorkout(*def)) {
                    dispatcher_.clearForNewSession();
                    session_.armWorkout(&workoutEngine_.getExpandedWorkout(), cmdNowMs, cmd.data.arm.userId);
                    Serial.printf("[ControlRuntime] Armed workout id=%u for user=%u (transitionedFromManual=%d, rearmed=%d)\n",
                        cmd.data.arm.workoutId, cmd.data.arm.userId, isManualActive ? 1 : 0, isArmed ? 1 : 0);
                } else {
                    Serial.printf("[ControlRuntime] FAILED to arm workout id=%u for user=%u (def=%p)\n", cmd.data.arm.workoutId, cmd.data.arm.userId, def);
                }
                break;
            }
            case ControlCommandType::CancelWorkout:
                dispatcher_.clearWorkoutTargets();
                session_.abortSession(cmdNowMs);
                break;
            case ControlCommandType::FinalizeWorkout:
                dispatcher_.clearWorkoutTargets();
                session_.finalizeSession(cmdNowMs);
                break;
            case ControlCommandType::CutDrag:
                session_.cutDrag(cmdNowMs);
                break;
            case ControlCommandType::SkipToNextDrag:
                session_.skipToNextDrag(cmdNowMs);
                break;
            case ControlCommandType::CancelRamp: {
                const WorkoutSessionSnapshot beforeSnap = session_.getSnapshot();
                if (session_.cancelRamp()) {
                    dispatcher_.clearWorkoutTargets();
                    if (beforeSnap.currentStep.speedMode == SpeedMode::FREE) {
                        const float currentSpd = (orchestrator_ != nullptr) ? orchestrator_->getSnapshot().speed.speedKmh : 0.0f;
                        TargetContext ctx;
                        ctx.origin = TargetOrigin::SessionManualAdjustment;
                        ctx.sessionGeneration = session_.getSessionGeneration();
                        ctx.stepIndex = session_.getCurrentStepIndex();
                        ctx.timestampMs = cmdNowMs;
                        dispatcher_.stageSpeedTarget(currentSpd, ctx);
                    }
                }
                break;
            }
            case ControlCommandType::ExtendRest:
                session_.extendRest();
                break;
            case ControlCommandType::ExtendCooldown:
                session_.extendCooldown();
                break;
            case ControlCommandType::ContinueAsManual: {
                const WorkoutSessionSnapshot beforeSnap = session_.getSnapshot();
                const auto ctrlSnap = controller_.getSnapshot();
                float preservedSpeed = 0.0f;
                if (beforeSnap.hasSpeedTarget && beforeSnap.targetSpeedKmh >= 0.5f) {
                    preservedSpeed = beforeSnap.targetSpeedKmh;
                } else if (ctrlSnap.physicalSpeedTargetValid && ctrlSnap.acceptedPhysicalSpeedTargetKmh >= 0.5f) {
                    preservedSpeed = ctrlSnap.acceptedPhysicalSpeedTargetKmh;
                }
                if (session_.continueAsManual(cmdNowMs) && preservedSpeed >= 0.5f) {
                    controller_.observePhysicalSpeedAdjustment(preservedSpeed, cmdNowMs);
                }
                break;
            }
            case ControlCommandType::AcceptSpeedShift:
                session_.acceptSpeedAdjustmentShift();
                break;
            case ControlCommandType::RejectSpeedShift:
                session_.rejectSpeedAdjustmentShift();
                break;
            case ControlCommandType::StartRampCalibrationTest:
                if (session_.isActive()) {
                    const WorkoutSessionSnapshot sSnap = session_.getSnapshot();
                    if (!sSnap.hasActiveUser && sSnap.workoutId == WorkoutSession::kFreeRunWorkoutId) {
                        session_.abortSession(cmdNowMs);
                    } else {
                        Serial.println("[ControlRuntime] Cannot start ramp test: session already active");
                        break;
                    }
                }
                if (rampTestTracker_.active()) {
                    Serial.println("[ControlRuntime] Cannot start ramp test: ramp test already active");
                    break;
                }
                rampTestTracker_.beginTest(
                    cmd.data.rampTest.startSpeedKmh,
                    cmd.data.rampTest.targetSpeedKmh,
                    cmdNowMs
                );
                break;
            case ControlCommandType::SetGuiMode:
                session_.setDesiredGuiMode(cmd.data.guiMode.userId, cmd.data.guiMode.isManual, cmdNowMs);
                break;
            case ControlCommandType::SelectUser: {
                const uint8_t selectedId = cmd.data.selectUser.userId;
                session_.selectUser(selectedId);
                publishSnapshots();

                if (orchestrator_ != nullptr) {
                    HeartRateClient* hrClient = orchestrator_->getHeartRateClient();
                    if (hrClient != nullptr) {
                        const auto* settings = SettingsService::instance().getActiveSettings();
                        if (settings != nullptr) {
                            for (size_t i = 0; i < MAX_USERS; ++i) {
                                if (settings->users[i].id == selectedId) {
                                    BleConfig bleCfg = orchestrator_->getBleConfig();
                                    const char* mac = settings->users[i].preferredHrMac;
                                    strncpy(bleCfg.preferredHrMac, mac, sizeof(bleCfg.preferredHrMac) - 1);
                                    bleCfg.preferredHrMac[sizeof(bleCfg.preferredHrMac) - 1] = '\0';
                                    bleCfg.autoConnectHr = (mac[0] != '\0');
                                    orchestrator_->updateBleConfig(bleCfg);
                                    break;
                                }
                            }
                        }
                    }
                }
                break;
            }
            case ControlCommandType::StartInclineHoming: {
                if (session_.isActive()) {
                    Serial.println("[ControlRuntime] Cannot start incline homing: session already active");
                    break;
                }
                if (rampTestTracker_.active()) {
                    Serial.println("[ControlRuntime] Cannot start incline homing: ramp test already active");
                    break;
                }
                const auto phase = inclineTracker_.phase();
                if (phase != InclineCommissioningPhase::Idle &&
                    phase != InclineCommissioningPhase::Aborted &&
                    phase != InclineCommissioningPhase::TimedOut &&
                    phase != InclineCommissioningPhase::Failed &&
                    phase != InclineCommissioningPhase::Complete) {
                    Serial.println("[ControlRuntime] Cannot start incline homing: incline commissioning already active");
                    break;
                }
                inclineTracker_.beginHoming(cmdNowMs);
                TargetContext ctx;
                ctx.origin = TargetOrigin::Commissioning;
                ctx.timestampMs = cmdNowMs;
                dispatcher_.stageInclineTarget(0.0f, ctx);
                break;
            }
            case ControlCommandType::StartInclineMeasurePoint: {
                if (session_.isActive()) {
                    Serial.println("[ControlRuntime] Cannot start incline measurement: session already active");
                    break;
                }
                if (rampTestTracker_.active()) {
                    Serial.println("[ControlRuntime] Cannot start incline measurement: ramp test already active");
                    break;
                }
                if (inclineTracker_.pointCount() == 0) {
                    Serial.println("[ControlRuntime] Cannot start incline measurement: homing not confirmed");
                    break;
                }
                const auto phase = inclineTracker_.phase();
                if (phase != InclineCommissioningPhase::Idle &&
                    phase != InclineCommissioningPhase::Complete) {
                    Serial.println("[ControlRuntime] Cannot start incline measurement: incline commissioning already active");
                    break;
                }
                const float cmdPct = cmd.data.inclineMeasurePoint.commandedPct;
                const auto dir = static_cast<InclineDirection>(cmd.data.inclineMeasurePoint.expectedDirection);
                inclineTracker_.beginMeasurePoint(cmdPct, dir, cmdNowMs);
                TargetContext ctx;
                ctx.origin = TargetOrigin::Commissioning;
                ctx.timestampMs = cmdNowMs;
                dispatcher_.stageInclineTarget(cmdPct, ctx);
                break;
            }
            case ControlCommandType::SaveInclineCalibration: {
                InclineConfig candidate = inclineTracker_.buildCandidateConfig();
                if (candidate.commandMapValid) {
                    SettingsService::instance().saveInclineConfig(candidate);
                }
                break;
            }
            case ControlCommandType::AbortInclineCommissioning: {
                inclineTracker_.abort(cmdNowMs);
                break;
            }
            case ControlCommandType::ArmDeadTimeMeasurement: {
                const auto snap = orchestrator_ ? orchestrator_->getSnapshot() : ApplicationSnapshot{};
                portENTER_CRITICAL(&deadTimeMux_);
                deadTimeTracker_.arm(cmdNowMs, snap.speed.speedKmh, snap.csafe.qualifiedState);
                portEXIT_CRITICAL(&deadTimeMux_);
                break;
            }
            case ControlCommandType::AbortDeadTimeMeasurement: {
                portENTER_CRITICAL(&deadTimeMux_);
                deadTimeTracker_.abort();
                portEXIT_CRITICAL(&deadTimeMux_);
                break;
            }
            case ControlCommandType::PressButton: {
                // Single-key injection via Service Console virtual keyboard.
                // Submits directly through ConsoleInterface so it joins the existing command
                // queue and respects controller busy/idle state the same way any other command.
                if (!rampTestTracker_.active()) {
                    controller_.invalidateSpeedLearningTrust(cmdNowMs);
                    TreadmillCommand tCmd{};
                    tCmd.type = CommandType::PressButton;
                    tCmd.button = cmd.data.pressButton.button;
                    console_.submit(tCmd, 0);
                }
                break;
            }
            case ControlCommandType::None:
            default:
                break;
        }
        processed++;
    }
}

WorkoutSessionSnapshot ControlRuntime::getSessionSnapshot() const {
    WorkoutSessionSnapshot snap{};
    portENTER_CRITICAL(&snapshotMux_);
    snap = publishedSessionSnapshot_;
    portEXIT_CRITICAL(&snapshotMux_);
    return snap;
}

TreadmillControllerSnapshot ControlRuntime::getControllerSnapshot() const {
    TreadmillControllerSnapshot snap{};
    portENTER_CRITICAL(&snapshotMux_);
    snap = publishedControllerSnapshot_;
    portEXIT_CRITICAL(&snapshotMux_);
    return snap;
}

void ControlRuntime::publishSnapshots() {
    const WorkoutSessionSnapshot sessSnap = session_.getSnapshot();
    const TreadmillControllerSnapshot ctrlSnap = controller_.getSnapshot();
    portENTER_CRITICAL(&snapshotMux_);
    publishedSessionSnapshot_ = sessSnap;
    publishedControllerSnapshot_ = ctrlSnap;
    portEXIT_CRITICAL(&snapshotMux_);
}

StagedTargets ControlRuntime::getStagedTargets() const {
    return dispatcher_.getStagedTargets();
}

bool ControlRuntime::isSessionActive() const {
    return session_.isActive();
}

bool ControlRuntime::isSessionSuspended() const {
    return session_.isSuspended();
}

bool ControlRuntime::isControllerReady() const {
    return controller_.isReady();
}

bool ControlRuntime::isControllerBusy() const {
    return controller_.isBusy();
}

uint32_t ControlRuntime::getLostAuthorityCount() const {
    return lostAuthorityCount_;
}

uint32_t ControlRuntime::getLoopCount() const {
    return loopCount_;
}

uint32_t ControlRuntime::getDeadlineMissCount() const {
    return deadlineMissCount_;
}

uint32_t ControlRuntime::getOverrunCount() const {
    return overrunCount_;
}

InclineVerificationCommandInput ControlRuntime::getInclineVerificationCommandInput() const {
    InclineVerificationCommandInput input{};
    portENTER_CRITICAL(&inclineCommandContextMux_);
    input = publishedInclineCommandContext_;
    portEXIT_CRITICAL(&inclineCommandContextMux_);
    return input;
}

void ControlRuntime::publishInclineVerificationCommandInput() {
    const TreadmillControllerSnapshot ctrlSnap = controller_.getSnapshot();
    InclineVerificationCommandInput input{};
    input.targetInclinePct = ctrlSnap.acceptedInclineTargetPct;
    input.targetInclineValid = ctrlSnap.inclineTargetValid;
    input.commandSequence = ctrlSnap.acceptedInclineTargetSequence;
    input.commandTimestampMs = ctrlSnap.acceptedInclineTargetTimestampMs;
    input.commandTimestampValid = ctrlSnap.inclineTargetValid && ctrlSnap.acceptedInclineTargetTimestampMs != 0;
    input.directionHint = ctrlSnap.inclineDirectionHint;
    input.directionHintSequence = ctrlSnap.inclineDirectionHintSequence;
    input.directionHintTimestampMs = ctrlSnap.inclineDirectionHintTimestampMs;
    input.directionHintSource = ctrlSnap.inclineDirectionHintSource;

    portENTER_CRITICAL(&inclineCommandContextMux_);
    publishedInclineCommandContext_ = input;
    portEXIT_CRITICAL(&inclineCommandContextMux_);
}

void ControlRuntime::publishCommandExecutionStatus() {
    const TreadmillControllerSnapshot ctrlSnap = controller_.getSnapshot();
    CommandExecutionStatus status{};
    if (ctrlSnap.interruptedRequestValid && ctrlSnap.interruptedRequestId != 0 &&
        ctrlSnap.interruptedRequestId != lastReportedAbortedRequestId_) {
        status.lastCommandAborted = true;
        status.abortedRequestId = ctrlSnap.interruptedRequestId;
        lastReportedAbortedRequestId_ = ctrlSnap.interruptedRequestId;
    }
    portENTER_CRITICAL(&commandExecutionStatusMux_);
    publishedCommandExecutionStatus_ = status;
    portEXIT_CRITICAL(&commandExecutionStatusMux_);
}

CommandExecutionStatus ControlRuntime::getCommandExecutionStatus() const {
    CommandExecutionStatus status{};
    portENTER_CRITICAL(&commandExecutionStatusMux_);
    status = publishedCommandExecutionStatus_;
    portEXIT_CRITICAL(&commandExecutionStatusMux_);
    return status;
}

void ControlRuntime::requestInclineCommissioningAction(bool confirmHomed, bool zeroImu) {
    if (orchestrator_ != nullptr) {
        orchestrator_->requestInclineCommissioningAction(confirmHomed, zeroImu);
    }
}

float ControlRuntime::getMaxAchievableSpeedKmh() const {
    return calibration_.getMaxAchievableSpeedKmh();
}

bool ControlRuntime::isMaxAchievableSpeedVerified() const {
    return calibration_.isMaxAchievableSpeedVerified();
}

void ControlRuntime::applyShortPhysicalSpeedStep(
    bool isPlus,
    const ApplicationSnapshot& snapshot,
    uint32_t eventTs
) {
    speedVerify_.clear();
    const float delta = isPlus ? 0.1f : -0.1f;
    const auto curCtrl = controller_.getSnapshot();
    const float beltMovingThreshold = session_.getConfig().beltMovingThresholdKmh;
    bool hasValidBase = false;
    float currentSpd = 0.0f;
    if (curCtrl.physicalSpeedTargetValid && curCtrl.acceptedPhysicalSpeedTargetKmh > beltMovingThreshold) {
        currentSpd = curCtrl.acceptedPhysicalSpeedTargetKmh;
        hasValidBase = true;
    } else if (snapshot.speed.measurementValid && snapshot.speed.speedKmh > beltMovingThreshold) {
        currentSpd = snapshot.speed.speedKmh;
        hasValidBase = true;
    }
    if (hasValidBase) {
        const float maxSpeed = calibration_.getMaxAchievableSpeedKmh();
        float newSpeed = currentSpd + delta;
        if (newSpeed <= 0.0f) {
            newSpeed = 0.0f;
        } else {
            if (newSpeed < 0.8f) newSpeed = 0.8f;
            if (newSpeed > maxSpeed) newSpeed = maxSpeed;
        }
        // Passive observation only: never sends command back to treadmill,
        // and marks speed as untrusted for automatic NVS calibration learning.
        controller_.observePhysicalSpeedAdjustment(newSpeed, eventTs);
        session_.reportWorkSpeedAdjustment(newSpeed);
    }
}

void ControlRuntime::applyShortPhysicalInclineStep(
    bool isPlus,
    const ApplicationSnapshot& snapshot,
    uint32_t eventTs
) {
    const float delta = isPlus ? 0.1f : -0.1f;
    const uint8_t dirHint = static_cast<uint8_t>(isPlus ? InclineDirection::Up : InclineDirection::Down);
    const InclineDirectionHintSource source = isPlus
        ? InclineDirectionHintSource::PhysicalInclinePlus
        : InclineDirectionHintSource::PhysicalInclineMinus;
    const auto curCtrl = controller_.getSnapshot();
    if (curCtrl.inclineTargetValid) {
        const float newInc = curCtrl.acceptedInclineTargetPct + delta;
        controller_.observePhysicalInclineAdjustment(newInc, dirHint, source, eventTs);
        session_.reportStepInclineAdjustment(newInc);
    } else if (snapshot.incline.initialized &&
               snapshot.incline.positionTrusted &&
               std::isfinite(snapshot.incline.estimatedInclinePct)) {
        const float newInc = snapshot.incline.estimatedInclinePct + delta;
        controller_.observePhysicalInclineAdjustment(newInc, dirHint, source, eventTs);
        session_.reportStepInclineAdjustment(newInc);
    } else {
        // Do not invent an authoritative target from invalid sensor data; publish hint only.
        controller_.publishInclineDirectionHint(dirHint, source, eventTs);
    }
}

void ControlRuntime::enterSpeedHold(bool isPlus, uint32_t nowMs) {
    speedHold_.phase = ManualAdjustPhase::Holding;
    speedHold_.isPlus = isPlus;
    speedHold_.lastRepeatStepMs = 0; // First autorepeat step fires at pressedMs + kSpeedHoldRepeatDelayMs
    speedHold_.stabilityWindowActive = false;
    // Immediately prevent NVS speed learning from using stale commanded target during physical hold.
    controller_.invalidateSpeedLearningTrust(nowMs);
    DiagnosticsLog::instance().addEntryf("[ManualAdjust] Speed%s -> Holding", isPlus ? "+" : "-");
}

void ControlRuntime::enterInclineHold(bool isPlus, uint32_t nowMs) {
    inclineHold_.phase = ManualAdjustPhase::Holding;
    inclineHold_.isPlus = isPlus;
    inclineHold_.lastRepeatStepMs = 0;
    inclineHold_.stabilityWindowActive = false;
    const uint8_t dirHint = static_cast<uint8_t>(isPlus ? InclineDirection::Up : InclineDirection::Down);
    const InclineDirectionHintSource source = isPlus
        ? InclineDirectionHintSource::PhysicalInclinePlus
        : InclineDirectionHintSource::PhysicalInclineMinus;
    controller_.publishInclineDirectionHint(dirHint, source, nowMs);
    DiagnosticsLog::instance().addEntryf("[ManualAdjust] Incline%s -> Holding", isPlus ? "+" : "-");
}

void ControlRuntime::updateManualAdjusting(const ApplicationSnapshot& snapshot, uint32_t nowMs) {
    HoldCalibrationConfig hcal{};
    portENTER_CRITICAL(&holdCalMux_);
    hcal = holdCal_;
    portEXIT_CRITICAL(&holdCalMux_);

    // --- Continuous 8-point Moving Linear Regression Steady-State Detector (5 Hz) ---
    const bool beltSpeedValid = snapshot.speed.measurementValid &&
                                std::isfinite(snapshot.speed.speedKmh) &&
                                snapshot.speed.speedKmh >= session_.getConfig().beltMovingThresholdKmh;
    if (beltSpeedValid) {
        speedSteady_.update(snapshot.speed.speedKmh, nowMs);
    } else {
        speedSteady_.reset();
    }

    // --- Independent Speed Axis ---
    const uint32_t curBuzzerCount = console_.getBuzzerStartCount();
    const bool outboundBusy = controller_.isBusy();
    const bool inclineActive = (inclineHold_.phase != ManualAdjustPhase::Idle);
    const bool speedActive = (speedHold_.phase != ManualAdjustPhase::Idle);
    if (speedHold_.phase == ManualAdjustPhase::Pressed || speedHold_.phase == ManualAdjustPhase::Holding) {
        if (curBuzzerCount != speedHold_.lastBuzzerCount) {
            speedHold_.lastBuzzerCount = curBuzzerCount;
            // Ignore buzzer beeps caused by concurrent incline hold or outbound tablet/workout commands
            // so unrelated beeps never freeze Speed dead-reckoning for 1100 ms.
            if (!inclineActive && !outboundBusy &&
                static_cast<uint32_t>(nowMs - speedHold_.holdAnchorMs) >= kHoldMidBeepIgnoreMs) {
                speedHold_.holdAnchorMs = nowMs;
                speedHold_.lastRepeatStepMs = 0;
                DiagnosticsLog::instance().addEntryf(
                    "[ManualAdjust] Speed%s mid-hold beep -> reset %ums delay",
                    speedHold_.isPlus ? "+" : "-",
                    static_cast<unsigned>(speedHold_.isPlus ? hcal.speedUp.initialDelayMs : hcal.speedDown.initialDelayMs));
            }
        }
    }
    if (speedHold_.phase == ManualAdjustPhase::Pressed) {
        if (static_cast<uint32_t>(nowMs - speedHold_.pressedMs) >= kHoldThresholdMs) {
            enterSpeedHold(speedHold_.isPlus, nowMs);
        }
    } else if (speedHold_.phase == ManualAdjustPhase::Holding) {
        const uint32_t heldMs = static_cast<uint32_t>(nowMs - speedHold_.pressedMs);
        const uint32_t sinceAnchorMs = static_cast<uint32_t>(nowMs - speedHold_.holdAnchorMs);
        const HoldAxisCalibration& ax = speedHold_.isPlus ? hcal.speedUp : hcal.speedDown;
        if (heldMs >= kMaxHoldDurationMs) {
            // Watchdog: Released never arrived (e.g. outbound command interrupted hold).
            DiagnosticsLog::instance().addEntry("[ManualAdjust] Speed Holding watchdog timeout -> Idle");
            speedHold_.reset();
        } else if (speedHold_.lastRepeatStepMs == 0) {
            if (sinceAnchorMs >= ax.initialDelayMs) {
                speedHold_.lastRepeatStepMs = nowMs;
                applyShortPhysicalSpeedStep(speedHold_.isPlus, snapshot, nowMs);
            }
        } else if (static_cast<uint32_t>(nowMs - speedHold_.lastRepeatStepMs) >= ax.repeatStepMs) {
            // Dead-reckoning optimistic estimate while holding (calibrated ms/step, drift-free accumulation)
            speedHold_.lastRepeatStepMs += ax.repeatStepMs;
            applyShortPhysicalSpeedStep(speedHold_.isPlus, snapshot, nowMs);
        }
    } else if (speedHold_.phase == ManualAdjustPhase::Settling) {
        const uint32_t elapsedSinceRelease = static_cast<uint32_t>(nowMs - speedHold_.settlingStartedMs);
        if (elapsedSinceRelease >= kSpeedSettlingTimeoutMs) {
            // Watchdog: belt speed never stabilized; reconcile to current filtered speed if valid.
            if (beltSpeedValid && speedSteady_.initialized) {
                const float maxSpeed = calibration_.getMaxAchievableSpeedKmh();
                float synced = std::round(speedSteady_.xFiltered * 10.0f) / 10.0f;
                if (synced < 0.8f) synced = 0.8f;
                if (synced > maxSpeed) synced = maxSpeed;
                controller_.observePhysicalSpeedAdjustment(synced, nowMs);
                session_.reportWorkSpeedAdjustment(synced);
                DiagnosticsLog::instance().addEntryf(
                    "[ManualAdjust] Speed Settling timeout -> reconciled=%.1f (xf=%.2f slope=%.2f)",
                    synced, speedSteady_.xFiltered, speedSteady_.slopeKmhPerSec);
            } else {
                DiagnosticsLog::instance().addEntryf(
                    "[ManualAdjust] Speed Settling watchdog timeout (last=%.2f)", snapshot.speed.speedKmh);
            }
            speedHold_.reset();
        } else if (elapsedSinceRelease >= kSpeedSettlingDelayMs &&
                   beltSpeedValid &&
                   speedSteady_.steadySinceMs != 0 &&
                   static_cast<uint32_t>(nowMs - speedSteady_.steadySinceMs) >= kSpeedSettlingWindowMs) {
            const float maxSpeed = calibration_.getMaxAchievableSpeedKmh();
            float synced = std::round(speedSteady_.xFiltered * 10.0f) / 10.0f;
            if (synced < 0.8f) synced = 0.8f;
            if (synced > maxSpeed) synced = maxSpeed;
            controller_.observePhysicalSpeedAdjustment(synced, nowMs);
            session_.reportWorkSpeedAdjustment(synced);
            DiagnosticsLog::instance().addEntryf(
                "[ManualAdjust] Speed synced=%.1f (xf=%.2f slope=%.2f)",
                synced, speedSteady_.xFiltered, speedSteady_.slopeKmhPerSec);
            speedHold_.reset();
        }
    } else if (speedHold_.phase == ManualAdjustPhase::Idle) {
        // Safety-net reconciliation: after any physical adjustment (untrusted for learning),
        // if belt has been steady (Cao-Rhinehart R <= 2.0) for >= 2.0 s and still diverges
        // from displayed target by >= 0.35 km/h, reconcile automatically.
        const auto curCtrl = controller_.getSnapshot();
        if (beltSpeedValid &&
            !curCtrl.busy &&
            !dispatcher_.getStagedTargets().pendingSpeed &&
            !curCtrl.speedCommandTrustedForLearning &&
            curCtrl.physicalSpeedTargetValid &&
            snapshot.csafe.qualifiedState == CsafeMachineState::InUse &&
            speedSteady_.steadySinceMs != 0 &&
            static_cast<uint32_t>(nowMs - speedSteady_.steadySinceMs) >= kIdleReconcileSteadyMs) {
            const float diff = std::fabs(speedSteady_.xFiltered - curCtrl.acceptedPhysicalSpeedTargetKmh);
            if (diff >= kIdleReconcileThresholdKmh) {
                const float maxSpeed = calibration_.getMaxAchievableSpeedKmh();
                float synced = std::round(speedSteady_.xFiltered * 10.0f) / 10.0f;
                if (synced < 0.8f) synced = 0.8f;
                if (synced > maxSpeed) synced = maxSpeed;
                controller_.observePhysicalSpeedAdjustment(synced, nowMs);
                session_.reportWorkSpeedAdjustment(synced);
                DiagnosticsLog::instance().addEntryf(
                    "[ManualAdjust] Idle reconcile=%.1f (was=%.1f xf=%.2f slope=%.2f)",
                    synced, curCtrl.acceptedPhysicalSpeedTargetKmh, speedSteady_.xFiltered, speedSteady_.slopeKmhPerSec);
            }
        }
    }

    // --- Independent Incline Axis ---
    if (inclineHold_.phase == ManualAdjustPhase::Pressed || inclineHold_.phase == ManualAdjustPhase::Holding) {
        if (curBuzzerCount != inclineHold_.lastBuzzerCount) {
            inclineHold_.lastBuzzerCount = curBuzzerCount;
            // Ignore buzzer beeps caused by concurrent speed hold or outbound commands.
            if (!speedActive && !outboundBusy &&
                static_cast<uint32_t>(nowMs - inclineHold_.holdAnchorMs) >= kHoldMidBeepIgnoreMs) {
                inclineHold_.holdAnchorMs = nowMs;
                inclineHold_.lastRepeatStepMs = 0;
                DiagnosticsLog::instance().addEntryf(
                    "[ManualAdjust] Incline%s mid-hold beep -> reset %ums delay",
                    inclineHold_.isPlus ? "+" : "-",
                    static_cast<unsigned>(inclineHold_.isPlus ? hcal.inclineUp.initialDelayMs : hcal.inclineDown.initialDelayMs));
            }
        }
    }
    if (inclineHold_.phase == ManualAdjustPhase::Pressed) {
        if (static_cast<uint32_t>(nowMs - inclineHold_.pressedMs) >= kInclineHoldThresholdMs) {
            enterInclineHold(inclineHold_.isPlus, nowMs);
        }
    } else if (inclineHold_.phase == ManualAdjustPhase::Holding) {
        const uint32_t heldMs = static_cast<uint32_t>(nowMs - inclineHold_.pressedMs);
        const uint32_t sinceAnchorMs = static_cast<uint32_t>(nowMs - inclineHold_.holdAnchorMs);
        const HoldAxisCalibration& ax = inclineHold_.isPlus ? hcal.inclineUp : hcal.inclineDown;
        if (heldMs >= kMaxHoldDurationMs) {
            // Watchdog: Released never arrived. Transition to Settling so Incline reconciles
            // against InclineSensor instead of staying stuck at 0.0% / 15.0%.
            DiagnosticsLog::instance().addEntry("[ManualAdjust] Incline Holding watchdog timeout -> Settling reconcile");
            inclineHold_.phase = ManualAdjustPhase::Settling;
            inclineHold_.settlingStartedMs = nowMs;
            inclineHold_.stabilityWindowActive = false;
        } else if (inclineHold_.lastRepeatStepMs == 0) {
            if (sinceAnchorMs >= ax.initialDelayMs) {
                inclineHold_.lastRepeatStepMs = nowMs;
                applyShortPhysicalInclineStep(inclineHold_.isPlus, snapshot, nowMs);
            }
        } else if (static_cast<uint32_t>(nowMs - inclineHold_.lastRepeatStepMs) >= ax.repeatStepMs) {
            inclineHold_.lastRepeatStepMs += ax.repeatStepMs;
            applyShortPhysicalInclineStep(inclineHold_.isPlus, snapshot, nowMs);
        }
    } else if (inclineHold_.phase == ManualAdjustPhase::Settling) {
        const uint32_t elapsedSinceRelease = static_cast<uint32_t>(nowMs - inclineHold_.settlingStartedMs);
        if (elapsedSinceRelease >= kInclineSettlingTimeoutMs) {
            // Watchdog: incline never finished settling; reconcile to trusted sensor reading if available.
            if (snapshot.incline.initialized &&
                snapshot.incline.positionTrusted &&
                std::isfinite(snapshot.incline.estimatedInclinePct)) {
                float rounded = std::round(snapshot.incline.estimatedInclinePct * 10.0f) / 10.0f;
                if (rounded < 0.0f) rounded = 0.0f;
                if (rounded > 15.0f) rounded = 15.0f;
                const InclineDirectionHintSource source = inclineHold_.isPlus
                    ? InclineDirectionHintSource::PhysicalInclinePlus
                    : InclineDirectionHintSource::PhysicalInclineMinus;
                controller_.observePhysicalInclineAdjustment(rounded, 0, source, nowMs);
                session_.reportStepInclineAdjustment(rounded);
                DiagnosticsLog::instance().addEntryf(
                    "[ManualAdjust] Incline Settling timeout -> reconciled=%.1f%% (est=%.2f)",
                    rounded, snapshot.incline.estimatedInclinePct);
            } else {
                DiagnosticsLog::instance().addEntryf(
                    "[ManualAdjust] Incline Settling watchdog timeout (est=%.2f)", snapshot.incline.estimatedInclinePct);
            }
            inclineHold_.reset();
            inclineHold_.burstCount = 0;
        } else if (elapsedSinceRelease >= kInclineSettlingDelayMs) {
            const bool settled = !snapshot.incline.moving &&
                                 !snapshot.incline.signalPresent &&
                                 snapshot.incline.status != InclineStatus::QualifyingMovement;
            if (settled &&
                snapshot.incline.initialized &&
                snapshot.incline.positionTrusted &&
                std::isfinite(snapshot.incline.estimatedInclinePct)) {
                float rounded = std::round(snapshot.incline.estimatedInclinePct * 10.0f) / 10.0f;
                if (rounded < 0.0f) rounded = 0.0f;
                if (rounded > 15.0f) rounded = 15.0f;
                const InclineDirectionHintSource source = inclineHold_.isPlus
                    ? InclineDirectionHintSource::PhysicalInclinePlus
                    : InclineDirectionHintSource::PhysicalInclineMinus;
                controller_.observePhysicalInclineAdjustment(rounded, 0, source, nowMs);
                session_.reportStepInclineAdjustment(rounded);
                DiagnosticsLog::instance().addEntryf(
                    "[ManualAdjust] Incline synced=%.1f%% (est=%.2f)",
                    rounded, snapshot.incline.estimatedInclinePct);
                inclineHold_.reset();
                inclineHold_.burstCount = 0;
            }
        }
    }
}

void ControlRuntime::onLocalInclineInput() {
    portENTER_CRITICAL(&bleInclineMux_);
    const bool hadOwner = (ftmsService_ != nullptr && ftmsService_->hasControlOwner());
    const bool changed = !bleInclineOverridden_;
    bleInclineOverridden_ = true;
    bleInclineTargetActive_ = false;
    pendingBleIncline_.valid = false;
    portEXIT_CRITICAL(&bleInclineMux_);
    // Physical or tablet incline input invalidated the last BLE-dispatched motor reference.
    hasLastDispatchedMotorIncline_ = false;

    if (changed && hadOwner && ftmsService_ != nullptr) {
        ftmsService_->notifyStatusControlLost();
    }
}

void ControlRuntime::setBleInclineOverride(bool overridden) {
    portENTER_CRITICAL(&bleInclineMux_);
    bleInclineOverridden_ = overridden;
    if (overridden) {
        pendingBleIncline_.valid = false;
        bleInclineTargetActive_ = false;
    }
    portEXIT_CRITICAL(&bleInclineMux_);
}

void ControlRuntime::getBleInclineTelemetry(BleInclineUiState& stateOut, float& targetOut, bool& hasTargetOut) const {
    const bool hasOwner = (ftmsService_ != nullptr && ftmsService_->hasControlOwner());
    const auto sessSnap = getSessionSnapshot();
    const bool manualRunning = sessSnap.active &&
                               (sessSnap.state == WorkoutSessionState::Running) &&
                               (sessSnap.workoutId == WorkoutSession::kFreeRunWorkoutId);

    portENTER_CRITICAL(&bleInclineMux_);
    const bool overridden = bleInclineOverridden_;
    const bool targetActive = bleInclineTargetActive_;
    const float targetPct = bleInclineTargetPct_;
    portEXIT_CRITICAL(&bleInclineMux_);

    if (!hasOwner || !manualRunning) {
        stateOut = BleInclineUiState::Off;
        targetOut = 0.0f;
        hasTargetOut = false;
    } else if (overridden) {
        stateOut = BleInclineUiState::Overridden;
        targetOut = 0.0f;
        hasTargetOut = false;
    } else {
        stateOut = BleInclineUiState::Active;
        targetOut = targetPct;
        hasTargetOut = targetActive;
    }
}

void ControlRuntime::processBleInclineControl(const ApplicationSnapshot& snapshot, uint32_t nowMs) {
    if (ftmsService_ == nullptr) {
        return;
    }

    static constexpr uint8_t kResSuccess = 0x01;
    static constexpr uint8_t kResControlNotPermitted = 0x05;

    const auto sessSnap = session_.getSnapshot();
    const bool manualRunning = sessSnap.active &&
                               (sessSnap.state == WorkoutSessionState::Running) &&
                               (sessSnap.workoutId == WorkoutSession::kFreeRunWorkoutId);
    const bool commissioning = (inclineTracker_.phase() != InclineCommissioningPhase::Idle &&
                                inclineTracker_.phase() != InclineCommissioningPhase::Complete &&
                                inclineTracker_.phase() != InclineCommissioningPhase::Failed &&
                                inclineTracker_.phase() != InclineCommissioningPhase::TimedOut &&
                                inclineTracker_.phase() != InclineCommissioningPhase::Aborted) ||
                               rampTestTracker_.active();
    const bool estop = console_.isEmergencyStopActive();
    const bool faulted = (controller_.getSnapshot().state == TreadmillControllerState::Faulted);
    const uint32_t currentSessionId = ftmsService_->getControlSessionId();
    const bool hasOwner = ftmsService_->hasControlOwner();

    auto isEligible = [&]() -> bool {
        if (!hasOwner || !manualRunning || commissioning || estop || faulted) {
            return false;
        }
        portENTER_CRITICAL(&bleInclineMux_);
        const bool ov = bleInclineOverridden_;
        portEXIT_CRITICAL(&bleInclineMux_);
        return !ov;
    };

    // If owner dropped, session paused/stopped/changed, or overridden -> clear pending target (HOLD physical incline!)
    if (!isEligible()) {
        portENTER_CRITICAL(&bleInclineMux_);
        pendingBleIncline_.valid = false;
        bleInclineTargetActive_ = false;
        portEXIT_CRITICAL(&bleInclineMux_);
        if (!manualRunning || commissioning || estop || faulted) {
            // Session stopped/paused/restarted (treadmill may have homed to 0.0%);
            // clear deadband reference so the next BLE command after resume always dispatches.
            // Note: lastMotorInclineDispatchMs_ is NOT reset (2.0 s motor cooldown still holds).
            hasLastDispatchedMotorIncline_ = false;
        }
    }

    // 1. Drain incoming FTMS 0x03 requests from Core 0
    FtmsInclineRequest req{};
    while (ftmsService_->dequeueControlRequest(req)) {
        FtmsControlResponse resp{};
        resp.requestId = req.requestId;
        resp.connHandle = req.connHandle;
        resp.controlSessionId = req.controlSessionId;
        resp.opcode = req.opcode;

        if (!isEligible() || req.controlSessionId != currentSessionId) {
            resp.result = kResControlNotPermitted;
            ftmsService_->postControlResponse(resp);
            continue;
        }

        // Clamp negative grades (< 0.0%) to 0.0% and > 15.0% to 15.0% (still reply 0x01 Success)
        float clampedPct = static_cast<float>(req.rawInclineTenths) / 10.0f;
        if (!std::isfinite(clampedPct) || clampedPct < kBleInclineMinPct) clampedPct = kBleInclineMinPct;
        if (clampedPct > kBleInclineMaxPct) clampedPct = kBleInclineMaxPct;
        clampedPct = std::round(clampedPct * 10.0f) / 10.0f;

        // Deadband check (0.5%) against LAST ACTUALLY DISPATCHED motor target
        // Exception: 0.0% always passes deadband if last dispatched motor target > 0.0%
        bool passDeadband = true;
        if (hasLastDispatchedMotorIncline_) {
            const float diff = fabsf(clampedPct - lastDispatchedMotorInclinePct_);
            const bool returnToZero = (clampedPct <= 0.001f && lastDispatchedMotorInclinePct_ > 0.001f);
            if (!returnToZero && diff < kBleInclineDeadbandPct) {
                passDeadband = false;
            }
        }

        resp.result = kResSuccess;
        ftmsService_->postControlResponse(resp);

        if (!passDeadband) {
            // Do NOT update lastDispatchedMotorInclinePct_ (prevents gradual drift!)
            continue;
        }

        // Store in 1-slot latest-wins queue; dispatched below if motor is free & past 2.0 s cooldown
        portENTER_CRITICAL(&bleInclineMux_);
        pendingBleIncline_.valid = true;
        pendingBleIncline_.controlSessionId = req.controlSessionId;
        pendingBleIncline_.targetPct = clampedPct;
        pendingBleIncline_.timestampMs = nowMs;
        portEXIT_CRITICAL(&bleInclineMux_);
    }

    // 2. Revalidate & dispatch pendingBleIncline_ if motor is ready and past 2.0 s motor cooldown
    if (!isEligible()) {
        return;
    }

    PendingBleIncline pending{};
    portENTER_CRITICAL(&bleInclineMux_);
    pending = pendingBleIncline_;
    portEXIT_CRITICAL(&bleInclineMux_);

    if (!pending.valid) {
        // Clear moving-toward badge once actual incline reaches last dispatched target
        portENTER_CRITICAL(&bleInclineMux_);
        if (bleInclineTargetActive_ && snapshot.incline.positionTrusted &&
            fabsf(snapshot.incline.estimatedInclinePct - bleInclineTargetPct_) <= 0.25f) {
            bleInclineTargetActive_ = false;
        }
        portEXIT_CRITICAL(&bleInclineMux_);
        return;
    }

    if (pending.controlSessionId != currentSessionId) {
        portENTER_CRITICAL(&bleInclineMux_);
        pendingBleIncline_.valid = false;
        portEXIT_CRITICAL(&bleInclineMux_);
        return;
    }

    const bool motorBusy = controller_.getSnapshot().busy || inclineHold_.phase != ManualAdjustPhase::Idle;
    const bool cooldownActive = (lastMotorInclineDispatchMs_ != 0) &&
                                (static_cast<uint32_t>(nowMs - lastMotorInclineDispatchMs_) < kBleInclineCooldownMs);
    if (motorBusy || cooldownActive) {
        portENTER_CRITICAL(&bleInclineMux_);
        bleInclineTargetActive_ = true;
        bleInclineTargetPct_ = pending.targetPct;
        portEXIT_CRITICAL(&bleInclineMux_);
        return;
    }

    // Final deadband re-check before physical lift motor dispatch
    if (hasLastDispatchedMotorIncline_) {
        const float diff = fabsf(pending.targetPct - lastDispatchedMotorInclinePct_);
        const bool returnToZero = (pending.targetPct <= 0.001f && lastDispatchedMotorInclinePct_ > 0.001f);
        if (!returnToZero && diff < kBleInclineDeadbandPct) {
            portENTER_CRITICAL(&bleInclineMux_);
            pendingBleIncline_.valid = false;
            bleInclineTargetActive_ = false;
            portEXIT_CRITICAL(&bleInclineMux_);
            return;
        }
    }

    TargetContext ctx{};
    ctx.origin = TargetOrigin::SessionManualAdjustment;
    ctx.sessionGeneration = session_.getSessionGeneration();
    ctx.stepIndex = session_.getCurrentStepIndex();
    ctx.timestampMs = nowMs;
    inclineTracker_.abort(nowMs);
    dispatcher_.stageInclineTarget(pending.targetPct, ctx);
    session_.reportStepInclineAdjustment(pending.targetPct);

    hasLastDispatchedMotorIncline_ = true;
    lastDispatchedMotorInclinePct_ = pending.targetPct;
    lastMotorInclineDispatchMs_ = nowMs;

    portENTER_CRITICAL(&bleInclineMux_);
    pendingBleIncline_.valid = false;
    bleInclineTargetActive_ = true;
    bleInclineTargetPct_ = pending.targetPct;
    portEXIT_CRITICAL(&bleInclineMux_);

    // Emit FTMS 0x2ADA opcode 0x06 ONLY when a physical motor command is actually dispatched
    ftmsService_->notifyStatusTargetInclinationChanged(pending.targetPct);

    portENTER_CRITICAL(&requestedTargetMux_);
    requestedInclinePct_ = pending.targetPct;
    requestedInclineActive_ = true;
    requestedInclineSinceMs_ = nowMs;
    portEXIT_CRITICAL(&requestedTargetMux_);
}

const char* ControlRuntime::version() {
    return "ControlRuntime/1.0.0";
}

} // namespace stridecontrol

