#include "ApplicationOrchestrator.h"
#include <Arduino.h>
#include <cmath>
#include "../BleManager/BleManager.h"
#include "../HeartRateClient/HeartRateClient.h"
#include "../DiagnosticsLog/DiagnosticsLog.h"

namespace stridecontrol {

ApplicationOrchestrator::ApplicationOrchestrator() = default;

ApplicationOrchestrator::~ApplicationOrchestrator() {
    end(1000);
    if (exitSem_ != nullptr) {
        vSemaphoreDelete(exitSem_);
        exitSem_ = nullptr;
    }
    if (bleExitSem_ != nullptr) {
        vSemaphoreDelete(bleExitSem_);
        bleExitSem_ = nullptr;
    }
}

void ApplicationOrchestrator::hardwareSpeedStrategy(SpeedSensor& sensor, const ApplicationTickContext& context) {
    (void)context;
    sensor.update();
}

void ApplicationOrchestrator::softwareSpeedStrategy(SpeedSensor& sensor, const ApplicationTickContext& context) {
    sensor.evaluate(context.nowUs32);
}

bool ApplicationOrchestrator::hardwareInclineStrategy(InclineSensor& sensor, const ApplicationTickContext& context) {
    (void)context;
    sensor.update();
    return true;
}

bool ApplicationOrchestrator::softwareInclineStrategy(InclineSensor& sensor, const ApplicationTickContext& context) {
    return sensor.evaluate(context.nowMs);
}

CsafeState ApplicationOrchestrator::readCsafeState() const {
    if (deps_.csafeStateProvider != nullptr) {
        return deps_.csafeStateProvider(
            deps_.csafeStateProviderContext
        );
    }

    if (deps_.csafeInterface != nullptr) {
        return deps_.csafeInterface->getState();
    }

    return CsafeState{};
}

InclineVerificationCommandInput ApplicationOrchestrator::readInclineCommandContext() const {
    if (deps_.inclineCommandContextProvider != nullptr) {
        return deps_.inclineCommandContextProvider(
            deps_.inclineCommandContextProviderContext
        );
    }

    return InclineVerificationCommandInput{};
}

CommandExecutionStatus ApplicationOrchestrator::readCommandExecutionStatus() const {
    if (deps_.commandExecutionStatusProvider != nullptr) {
        return deps_.commandExecutionStatusProvider(
            deps_.commandExecutionStatusProviderContext
        );
    }

    return CommandExecutionStatus{};
}

SessionTelemetryInput ApplicationOrchestrator::readSessionTelemetry() const {
    if (deps_.sessionTelemetryProvider != nullptr) {
        return deps_.sessionTelemetryProvider(
            deps_.sessionTelemetryProviderContext
        );
    }

    return SessionTelemetryInput{};
}

bool ApplicationOrchestrator::begin(const ApplicationOrchestratorDependencies& deps,
                                   OrchestratorExecutionMode mode) {
    portENTER_CRITICAL(&metricsMux_);
    if (running_ || initialized_ || taskHandle_ != nullptr || bleTaskHandle_ != nullptr) {
        portEXIT_CRITICAL(&metricsMux_);
        return false;
    }
    deps_ = deps;
    executionMode_ = mode;
    stopRequested_ = false;
    running_ = true;
    initialized_ = true;
    hasAcceptedFirstTick_ = false;
    lastAcceptedTickIndex_ = 0;
    lastAcceptedScenarioTimeUs_ = 0;
    loopCount_ = 0;
    deadlineMissCount_ = 0;
    overrunCount_ = 0;
    pipelineErrorCount_ = 0;
    sequenceNumber_ = 0;
    portEXIT_CRITICAL(&metricsMux_);

    // Bind speed sensor update strategy once at composition time
    if (deps_.speedSensor != nullptr) {
        if (deps_.speedSensor->getObservationMode() == SpeedObservationMode::HardwareInterrupt) {
            speedUpdateStrategy_ = &hardwareSpeedStrategy;
        } else {
            speedUpdateStrategy_ = &softwareSpeedStrategy;
        }
    } else {
        speedUpdateStrategy_ = nullptr;
    }

    // Bind incline sensor update strategy once at composition time
    if (deps_.inclineSensor != nullptr) {
        if (deps_.inclineSensor->getObservationMode() == InclineObservationMode::HardwareInterrupt) {
            inclineUpdateStrategy_ = &hardwareInclineStrategy;
        } else {
            inclineUpdateStrategy_ = &softwareInclineStrategy;
        }
    } else {
        inclineUpdateStrategy_ = nullptr;
    }

    // In ExternalStep mode, no background tasks or semaphores are needed
    if (mode == OrchestratorExecutionMode::ExternalStep) {
        return true;
    }

    if (exitSem_ == nullptr) {
        exitSem_ = xSemaphoreCreateBinary();
    } else {
        xSemaphoreTake(exitSem_, 0);
    }

    if (exitSem_ == nullptr) {
        portENTER_CRITICAL(&metricsMux_);
        running_ = false;
        initialized_ = false;
        portEXIT_CRITICAL(&metricsMux_);
        return false;
    }

    // Allocate BLE exit semaphore if BLE manager is provided
    if (deps_.bleManager != nullptr) {
        if (bleExitSem_ == nullptr) {
            bleExitSem_ = xSemaphoreCreateBinary();
        } else {
            xSemaphoreTake(bleExitSem_, 0);
        }
        if (bleExitSem_ == nullptr) {
            portENTER_CRITICAL(&metricsMux_);
            running_ = false;
            initialized_ = false;
            portEXIT_CRITICAL(&metricsMux_);
            return false;
        }
    }

    // 1. Spawn Core 1 Real-Time Sensor / Dynamics Task
    BaseType_t rtResult = xTaskCreatePinnedToCore(
        taskEntry,
        "AppOrchestrator",
        kTaskStackSize,
        this,
        kTaskPriority,
        &taskHandle_,
        kTaskCore
    );

    if (rtResult != pdPASS) {
        portENTER_CRITICAL(&metricsMux_);
        running_ = false;
        initialized_ = false;
        taskHandle_ = nullptr;
        portEXIT_CRITICAL(&metricsMux_);
        if (bleExitSem_ != nullptr) {
            vSemaphoreDelete(bleExitSem_);
            bleExitSem_ = nullptr;
        }
        return false;
    }

    // 2. Spawn Core 0 Dedicated BLE Lifecycle Task
    if (deps_.bleManager != nullptr) {
        BaseType_t bleResult = xTaskCreatePinnedToCore(
            bleTaskEntry,
            "BleLifecycle",
            kBleTaskStackSize,
            this,
            kBleTaskPriority,
            &bleTaskHandle_,
            kBleTaskCore
        );

        if (bleResult != pdPASS) {
            // Rollback Core 1 real-time task
            end(1000);
            if (bleExitSem_ != nullptr) {
                vSemaphoreDelete(bleExitSem_);
                bleExitSem_ = nullptr;
            }
            return false;
        }
    }

    return true;
}

bool ApplicationOrchestrator::end(uint32_t timeoutMs) {
    portENTER_CRITICAL(&metricsMux_);
    if (!running_ && !initialized_ && taskHandle_ == nullptr && bleTaskHandle_ == nullptr) {
        portEXIT_CRITICAL(&metricsMux_);
        return true;
    }
    stopRequested_ = true;
    const bool isExternal = (executionMode_ == OrchestratorExecutionMode::ExternalStep);
    portEXIT_CRITICAL(&metricsMux_);

    if (isExternal) {
        portENTER_CRITICAL(&metricsMux_);
        running_ = false;
        initialized_ = false;
        portEXIT_CRITICAL(&metricsMux_);
        return true;
    }

    // Step 1 & 2: Wait for confirmed Core 1 task exit
    bool cleanRtExit = false;
    if (exitSem_ != nullptr) {
        cleanRtExit = (xSemaphoreTake(exitSem_, pdMS_TO_TICKS(timeoutMs)) == pdTRUE);
    } else {
        const uint32_t startMs = millis();
        while (millis() - startMs < timeoutMs) {
            portENTER_CRITICAL(&metricsMux_);
            const bool stillRunning = running_;
            portEXIT_CRITICAL(&metricsMux_);
            if (!stillRunning) {
                cleanRtExit = true;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }

    // Step 3: If Core 1 exit times out, do NOT signal BLE task, delete semaphores, or reset storage
    if (!cleanRtExit) {
        TaskHandle_t taskToDelete = nullptr;
        portENTER_CRITICAL(&metricsMux_);
        if (taskHandle_ != nullptr) {
            taskToDelete = taskHandle_;
            taskHandle_ = nullptr;
        }
        running_ = false;
        initialized_ = false;
        portEXIT_CRITICAL(&metricsMux_);

        // Perform scheduler and external service calls OUTSIDE the spinlock
        if (taskToDelete != nullptr) {
            // Forcefully delete timed out Core 1 task to avoid dangling memory access
            vTaskDelete(taskToDelete);
            if (deps_.diagnosticsService != nullptr) {
                deps_.diagnosticsService->reportFault(FaultCode::SystemWatchdogWarning, millis());
            }
        }
        return false;
    }

    portENTER_CRITICAL(&metricsMux_);
    taskHandle_ = nullptr;
    running_ = false;
    initialized_ = false;
    portEXIT_CRITICAL(&metricsMux_);

    // Step 4: Signal Core 0 BLE Lifecycle Task to terminate cleanly
    bool cleanBleExit = true;
    if (bleTaskHandle_ != nullptr) {
        xTaskNotifyGive(bleTaskHandle_);

        // Step 5: Wait for bleExitSem_ with bounded timeout
        cleanBleExit = (bleExitSem_ != nullptr &&
                        xSemaphoreTake(bleExitSem_, pdMS_TO_TICKS(kBleTaskExitTimeoutMs)) == pdTRUE);

        // Step 6 & 7: Handshake resolution
        if (cleanBleExit) {
            bleTaskHandle_ = nullptr;
            vSemaphoreDelete(bleExitSem_);
            bleExitSem_ = nullptr;
        } else {
            // BLE exit timed out: Preserve bleTaskHandle_ and bleExitSem_ to prevent use-after-free
            return false;
        }
    }

    // Allow scheduler brief tick to cleanup task control block
    vTaskDelay(pdMS_TO_TICKS(10));

    return true;
}

bool ApplicationOrchestrator::isRunning() const {
    portENTER_CRITICAL(&metricsMux_);
    const bool r = running_;
    portEXIT_CRITICAL(&metricsMux_);
    return r;
}

bool ApplicationOrchestrator::isInitialized() const {
    portENTER_CRITICAL(&metricsMux_);
    const bool init = initialized_;
    portEXIT_CRITICAL(&metricsMux_);
    return init;
}

bool ApplicationOrchestrator::isWorkerTaskRunning() const {
    portENTER_CRITICAL(&metricsMux_);
    const bool wt = (taskHandle_ != nullptr && running_);
    portEXIT_CRITICAL(&metricsMux_);
    return wt;
}

bool ApplicationOrchestrator::acceptsExternalSteps() const {
    portENTER_CRITICAL(&metricsMux_);
    const bool acc = (initialized_ && running_ && executionMode_ == OrchestratorExecutionMode::ExternalStep);
    portEXIT_CRITICAL(&metricsMux_);
    return acc;
}

OrchestratorExecutionMode ApplicationOrchestrator::executionMode() const {
    portENTER_CRITICAL(&metricsMux_);
    const auto mode = executionMode_;
    portEXIT_CRITICAL(&metricsMux_);
    return mode;
}

ApplicationSnapshot ApplicationOrchestrator::getSnapshot() const {
    ApplicationSnapshot snap;
    portENTER_CRITICAL(&snapshotMux_);
    snap = publishedSnapshot_;
    portEXIT_CRITICAL(&snapshotMux_);
    return snap;
}

uint32_t ApplicationOrchestrator::getLoopCount() const {
    portENTER_CRITICAL(&metricsMux_);
    const uint32_t val = loopCount_;
    portEXIT_CRITICAL(&metricsMux_);
    return val;
}

uint32_t ApplicationOrchestrator::getDeadlineMissCount() const {
    portENTER_CRITICAL(&metricsMux_);
    const uint32_t val = deadlineMissCount_;
    portEXIT_CRITICAL(&metricsMux_);
    return val;
}

uint32_t ApplicationOrchestrator::getOverrunCount() const {
    portENTER_CRITICAL(&metricsMux_);
    const uint32_t val = overrunCount_;
    portEXIT_CRITICAL(&metricsMux_);
    return val;
}

uint32_t ApplicationOrchestrator::getPipelineErrorCount() const {
    portENTER_CRITICAL(&metricsMux_);
    const uint32_t val = pipelineErrorCount_;
    portEXIT_CRITICAL(&metricsMux_);
    return val;
}

uint32_t ApplicationOrchestrator::getMinFreeStackBytes() const {
    portENTER_CRITICAL(&metricsMux_);
    const uint32_t val = minFreeStackBytes_;
    portEXIT_CRITICAL(&metricsMux_);
    return val;
}

const char* ApplicationOrchestrator::version() {
    return "1.3.0";
}

void ApplicationOrchestrator::requestInclineCommissioningAction(bool confirmHomed, bool zeroImu) {
    portENTER_CRITICAL(&inclineCommissioningActionMux_);
    if (confirmHomed) {
        pendingConfirmInclineHomed_ = true;
    }
    if (zeroImu) {
        pendingZeroImuAngle_ = true;
    }
    portEXIT_CRITICAL(&inclineCommissioningActionMux_);
}

void ApplicationOrchestrator::taskEntry(void* param) {
    auto* self = static_cast<ApplicationOrchestrator*>(param);
    if (self != nullptr) {
        self->runLoop();
    }
}

void ApplicationOrchestrator::bleTaskEntry(void* param) {
    auto* self = static_cast<ApplicationOrchestrator*>(param);
    if (self != nullptr) {
        self->runBleTask();
    }
}

void ApplicationOrchestrator::runBleTask() {
    BleManager* bleMgr = deps_.bleManager;
    HeartRateClient* hrCli = deps_.hrClient;
    const BleConfig& bleCfg = deps_.bleConfig;

    bool bleOk = false;
    bool hrOk = false;

    // Initialization Phase (Core 0 context)
    if (bleMgr != nullptr) {
        bleOk = bleMgr->begin(bleCfg);
        if (bleOk && hrCli != nullptr) {
            hrOk = hrCli->begin(bleCfg, bleMgr);
        }
    }

    // Periodic Execution Loop (Cadence ~20ms, non-deterministic)
    while (ulTaskNotifyTake(pdTRUE, 0) == 0) {
        const uint32_t nowMs = millis();
        if (bleOk) {
            bleMgr->update(nowMs);
            ApplicationSnapshot snap = getSnapshot();
            bleMgr->updateServices(nowMs, snap);
        }
        if (hrOk) {
            hrCli->update(nowMs);
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    // Teardown Phase (Strict ordering: HeartRateClient -> BleManager)
    if (hrOk && hrCli != nullptr) {
        hrCli->end();
    }
    if (bleOk && bleMgr != nullptr) {
        bleMgr->end();
    }

    // Signal confirmation semaphore and self-delete
    TaskHandle_t localHandle = bleTaskHandle_;
    bleTaskHandle_ = nullptr;
    SemaphoreHandle_t sem = bleExitSem_;
    if (sem != nullptr) {
        xSemaphoreGive(sem);
    }

    vTaskDelete(localHandle);
}

bool ApplicationOrchestrator::executePipelineStep(const ApplicationTickContext& context) {
    // Reset private staging snapshot at the start of step
    stagingSnapshot_ = ApplicationSnapshot{};

    // 1. Update Speed Sensor via configured strategy
    if (deps_.speedSensor != nullptr && speedUpdateStrategy_ != nullptr) {
        speedUpdateStrategy_(*deps_.speedSensor, context);
    }

    // 2. Update Incline Sensor via configured strategy
    if (deps_.inclineSensor != nullptr && inclineUpdateStrategy_ != nullptr) {
        if (!inclineUpdateStrategy_(*deps_.inclineSensor, context)) {
            return false;
        }
    }
    if (deps_.csafeInterface != nullptr) {
        deps_.csafeInterface->update();
    }
    if (deps_.imuInterface != nullptr) {
        deps_.imuInterface->update();
    }

    // Incline direction authority:
    // 1. Prefer valid, non-stale command direction hints over IMU inference.
    // 2. Use IMU direction only when authoritative command direction is Unknown.
    // 3. Never clear a newer pending command hint when an earlier movement stops.
    const InclineVerificationCommandInput inclineHintCtx = readInclineCommandContext();
    bool newCommandHintArrived = false;
    if (inclineHintCtx.directionHintSequence != 0) {
        const bool isNewer = !hasAppliedDirectionHintSeq_ ||
            (static_cast<int32_t>(inclineHintCtx.directionHintSequence - lastAppliedDirectionHintSeq_) > 0);
        const uint32_t hintAgeMs = context.nowMs - inclineHintCtx.directionHintTimestampMs;
        constexpr uint32_t kMaxDirectionHintAgeMs = 10000U;
        if (isNewer && hintAgeMs <= kMaxDirectionHintAgeMs) {
            hasAppliedDirectionHintSeq_ = true;
            lastAppliedDirectionHintSeq_ = inclineHintCtx.directionHintSequence;
            const auto hintDir = (inclineHintCtx.directionHint <= static_cast<uint8_t>(InclineDirection::Down))
                ? static_cast<InclineDirection>(inclineHintCtx.directionHint)
                : InclineDirection::Unknown;
            if (hintDir != InclineDirection::Unknown) {
                activeCommandDirectionHint_ = hintDir;
                activeCommandDirectionHintMs_ = context.nowMs;
                inclineDirectionDisagreement_ = false;
                newCommandHintArrived = true;
                if (deps_.inclineSensor != nullptr &&
                    deps_.inclineSensor->getObservationMode() == InclineObservationMode::HardwareInterrupt) {
                    deps_.inclineSensor->setExpectedDirection(hintDir);
                }
            }
        }
    }

    // Physical incline direction detection from IMU (fallback when command direction is Unknown)
    if (deps_.inclineSensor != nullptr &&
        deps_.imuInterface != nullptr &&
        deps_.inclineSensor->getObservationMode() == InclineObservationMode::HardwareInterrupt) {
        const InclineState incNow = deps_.inclineSensor->getState();
        const ImuState imuNow = deps_.imuInterface->getState();
        if (incNow.moving) {
            if (!imuInclineMoveTracking_) {
                imuInclineMoveTracking_ = true;
                imuInclineMoveStartValid_ = imuNow.deckAngleValid;
                if (imuNow.deckAngleValid) {
                    imuInclineMoveStartDeg_ = imuNow.filteredDeckAngleDeg;
                }
                imuDetectedInclineDir_ = InclineDirection::Unknown;
                inclineDirectionDisagreement_ = false;
            } else if (imuNow.deckAngleValid) {
                if (!imuInclineMoveStartValid_) {
                    // Establish movement reference from the first valid IMU angle sample.
                    imuInclineMoveStartDeg_ = imuNow.filteredDeckAngleDeg;
                    imuInclineMoveStartValid_ = true;
                } else {
                    const float deltaDeg = imuNow.filteredDeckAngleDeg - imuInclineMoveStartDeg_;
                    const float dirThresholdDeg = (imuNow.angleVarianceDeg2 > 0.05f) ? 0.35f : 0.18f;
                    InclineDirection imuDir = InclineDirection::Unknown;
                    if (deltaDeg >= dirThresholdDeg) {
                        imuDir = InclineDirection::Up;
                    } else if (deltaDeg <= -dirThresholdDeg) {
                        imuDir = InclineDirection::Down;
                    }
                    if (imuDir != InclineDirection::Unknown) {
                        if (activeCommandDirectionHint_ != InclineDirection::Unknown) {
                            inclineDirectionDisagreement_ = (imuDir != activeCommandDirectionHint_);
                            // Guard against stale DOWN hint at 0% (e.g. QuickStart) when physical keypad drives UP
                            if (activeCommandDirectionHint_ == InclineDirection::Down &&
                                imuDir == InclineDirection::Up &&
                                incNow.estimatedInclinePct <= 0.1f &&
                                deltaDeg >= 0.45f) {
                                activeCommandDirectionHint_ = InclineDirection::Unknown;
                                imuDetectedInclineDir_ = InclineDirection::Up;
                                inclineDirectionDisagreement_ = false;
                                deps_.inclineSensor->setExpectedDirection(InclineDirection::Up);
                            }
                        } else if (imuDetectedInclineDir_ != imuDir) {
                            imuDetectedInclineDir_ = imuDir;
                            deps_.inclineSensor->setExpectedDirection(imuDir);
                        }
                    }
                }
            }
        } else {
            if (imuInclineMoveTracking_) {
                imuInclineMoveTracking_ = false;
                imuInclineMoveStartValid_ = false;
                imuDetectedInclineDir_ = InclineDirection::Unknown;
                inclineDirectionDisagreement_ = false;
                if (!newCommandHintArrived) {
                    activeCommandDirectionHint_ = InclineDirection::Unknown;
                    deps_.inclineSensor->setExpectedDirection(InclineDirection::Unknown);
                }
            } else if (!newCommandHintArrived &&
                       activeCommandDirectionHint_ != InclineDirection::Unknown &&
                       static_cast<uint32_t>(context.nowMs - activeCommandDirectionHintMs_) >= 3000U) {
                // Expire unconsumed command hint after 3.0s stationary (e.g. QuickStart when already at 0%)
                activeCommandDirectionHint_ = InclineDirection::Unknown;
                deps_.inclineSensor->setExpectedDirection(InclineDirection::Unknown);
            }
        }

        // Stationary IMU Incline Recovery Fusion (ZUPT / gravity-vector tilt correction):
        // When motor is stationary and IMU is calm (low vibration) with a valid flat zero reference,
        // recover trusted incline position if pulses lost trust or drifted >= 1.2%.
        const bool motorStationary =
            !incNow.moving &&
            !incNow.signalPresent &&
            incNow.status != InclineStatus::QualifyingMovement;
        const bool imuCalmAndCalibrated =
            imuNow.dataValid &&
            imuNow.deckAngleValid &&
            imuNow.angleVarianceDeg2 <= 0.02f &&
            imuNow.zeroAngleDeg != 0.0f &&
            imuNow.zeroAngleDeg >= -3.5f &&
            imuNow.zeroAngleDeg <= 1.5f;

        if (motorStationary && imuCalmAndCalibrated && !newCommandHintArrived) {
            constexpr float kDegToRad = 0.01745329252f;
            float imuPct = std::tan(imuNow.relativeDeckAngleDeg * kDegToRad) * 100.0f;
            if (!std::isfinite(imuPct) || imuPct < 0.0f) imuPct = 0.0f;
            if (imuPct > 15.0f) imuPct = 15.0f;
            imuPct = std::round(imuPct * 10.0f) / 10.0f;

            const bool needsRecovery =
                !incNow.positionTrusted ||
                (std::fabs(imuPct - incNow.estimatedInclinePct) >= 1.2f);
            if (needsRecovery) {
                if (!imuFusionSettleActive_) {
                    imuFusionSettleActive_ = true;
                    imuFusionSettleStartMs_ = context.nowMs;
                } else if (static_cast<uint32_t>(context.nowMs - imuFusionSettleStartMs_) >= 1500U) {
                    if (deps_.inclineSensor->restorePosition(imuPct, true)) {
                        stridecontrol::DiagnosticsLog::instance().addEntryf(
                            "[InclineFusion] Stationary IMU recovery: est=%.1f%% -> imu=%.1f%% (rel=%.2f deg, var=%.4f)",
                            incNow.estimatedInclinePct, imuPct, imuNow.relativeDeckAngleDeg, imuNow.angleVarianceDeg2);
                    }
                    imuFusionSettleActive_ = false;
                }
            } else {
                imuFusionSettleActive_ = false;
            }
        } else {
            imuFusionSettleActive_ = false;
        }
    }

    bool localConfirmHomed = false;
    bool localZeroImu = false;
    portENTER_CRITICAL(&inclineCommissioningActionMux_);
    localConfirmHomed = pendingConfirmInclineHomed_;
    localZeroImu = pendingZeroImuAngle_;
    pendingConfirmInclineHomed_ = false;
    pendingZeroImuAngle_ = false;
    portEXIT_CRITICAL(&inclineCommissioningActionMux_);

    if (localConfirmHomed && deps_.inclineSensor != nullptr) {
        // Test A/C (T610): Never auto-confirm homed at 0% if a new SetIncline / resume command
        // interrupted an active descent before reaching physical 0%.
        if (!newCommandHintArrived) {
            deps_.inclineSensor->confirmHomedAtZero();
        }
    }
    if (localZeroImu && deps_.imuInterface != nullptr) {
        deps_.imuInterface->setCurrentAngleAsZero();
    }

    // 3. Obtain Immutable Interface States directly into stagingSnapshot_
    stagingSnapshot_.timestampMs = context.nowMs;

    stagingSnapshot_.speed = deps_.speedSensor ? deps_.speedSensor->getState() : SpeedSensorState{};
    stagingSnapshot_.incline = deps_.inclineSensor ? deps_.inclineSensor->getState() : InclineState{};
    const CsafeState csafeState = readCsafeState();
    stagingSnapshot_.csafe = csafeState;
    stagingSnapshot_.imu = deps_.imuInterface ? deps_.imuInterface->getState() : ImuState{};

    // 4. Drain and Buffer IMU Samples using member buffer
    size_t sampleCount = 0;
    if (deps_.imuInterface != nullptr) {
        sampleCount = deps_.imuInterface->readSamples(imuSamples_, kMaxImuBatchSize);
    }

    // 5. Update Signal Processing & Analysis Engines
    if (deps_.runnerDynamics != nullptr) {
        deps_.runnerDynamics->update(imuSamples_, sampleCount, stagingSnapshot_.speed, csafeState, context.nowMs);
        stagingSnapshot_.runner = deps_.runnerDynamics->getState();
    } else {
        stagingSnapshot_.runner = RunnerDynamicsState{};
    }

    if (deps_.inclineVerifier != nullptr) {
        deps_.inclineVerifier->update(inclineHintCtx, stagingSnapshot_.incline, stagingSnapshot_.imu, context.nowMs);
        stagingSnapshot_.inclineVerifier = deps_.inclineVerifier->getState();
    } else {
        stagingSnapshot_.inclineVerifier = InclineVerifierState{};
    }

    stagingSnapshot_.commandExecutionStatus = readCommandExecutionStatus();

    const SessionTelemetryInput sessInput = readSessionTelemetry();
    stagingSnapshot_.sessionActive = sessInput.sessionActive;
    stagingSnapshot_.sessionState = sessInput.sessionState;
    stagingSnapshot_.currentRole = sessInput.currentRole;
    stagingSnapshot_.sessionValidatedDistanceKm = sessInput.totalValidatedDistanceKm;
    stagingSnapshot_.sessionElevationMeters = sessInput.totalElevationMeters;
    stagingSnapshot_.sessionElapsedTimeMs = sessInput.totalElapsedTimeMs;

    // 6. Update Maintenance Odometer (Wear-Leveled RAM Accumulation)
    if (deps_.maintenanceService != nullptr) {
        deps_.maintenanceService->update(stagingSnapshot_.speed.speedKmh,
                                        context.loopDeltaMs > 0 ? context.loopDeltaMs : kPeriodMs);
    }
    if (deps_.maintenanceService != nullptr) {
        stagingSnapshot_.maintenance.totalDistanceMeters = deps_.maintenanceService->getTotalDistanceMeters();
        stagingSnapshot_.maintenance.totalTimeSeconds = deps_.maintenanceService->getTotalTimeSeconds();
        stagingSnapshot_.maintenance.savePending = deps_.maintenanceService->isSavePending();
    }

    // 7. Obtain Current Health Snapshot
    if (deps_.diagnosticsService != nullptr) {
        stagingSnapshot_.health = deps_.diagnosticsService->getSnapshot(context.nowMs);
    } else {
        stagingSnapshot_.health = SystemHealthSnapshot{};
    }

    if (deps_.hrClient != nullptr) {
        stagingSnapshot_.heartRate = deps_.hrClient->getState();
    }
    if (deps_.bleManager != nullptr) {
        stagingSnapshot_.ble = deps_.bleManager->getState();
    }

    return true;
}

bool ApplicationOrchestrator::step(const ApplicationTickContext& context) {
    portENTER_CRITICAL(&metricsMux_);
    if (!initialized_ || !running_ || executionMode_ != OrchestratorExecutionMode::ExternalStep) {
        portEXIT_CRITICAL(&metricsMux_);
        return false;
    }
    if (hasAcceptedFirstTick_) {
        if (context.tickIndex <= lastAcceptedTickIndex_ || context.scenarioTimeUs <= lastAcceptedScenarioTimeUs_) {
            portEXIT_CRITICAL(&metricsMux_);
            return false;
        }
    }
    portEXIT_CRITICAL(&metricsMux_);

    // Execute pipeline into stagingSnapshot_
    if (!executePipelineStep(context)) {
        // Atomic rollback: no state committed
        portENTER_CRITICAL(&metricsMux_);
        pipelineErrorCount_++;
        portEXIT_CRITICAL(&metricsMux_);
        return false;
    }

    // Atomic commit
    portENTER_CRITICAL(&snapshotMux_);
    sequenceNumber_++;
    stagingSnapshot_.sequenceNumber = sequenceNumber_;
    publishedSnapshot_ = stagingSnapshot_;
    portEXIT_CRITICAL(&snapshotMux_);

    portENTER_CRITICAL(&metricsMux_);
    hasAcceptedFirstTick_ = true;
    lastAcceptedTickIndex_ = context.tickIndex;
    lastAcceptedScenarioTimeUs_ = context.scenarioTimeUs;
    loopCount_++;
    portEXIT_CRITICAL(&metricsMux_);

    return true;
}

void ApplicationOrchestrator::runLoop() {
    TickType_t lastWakeTime = xTaskGetTickCount();
    const TickType_t periodTicks = pdMS_TO_TICKS(kPeriodMs);
    uint32_t lastLoopTimestampMs = millis();
    uint32_t lastHeadroomCheckMs = millis();

    while (!stopRequested_) {
        const uint32_t nowMs = millis();
        const uint32_t loopDeltaMs = nowMs - lastLoopTimestampMs;
        lastLoopTimestampMs = nowMs;

        ApplicationTickContext context;
        context.tickIndex = loopCount_ + 1;
        context.scenarioTimeUs = static_cast<uint64_t>(nowMs) * 1000ULL;
        context.nowUs32 = micros();
        context.nowMs = nowMs;
        context.loopDeltaMs = loopDeltaMs;

        if (executePipelineStep(context)) {
            portENTER_CRITICAL(&snapshotMux_);
            sequenceNumber_++;
            stagingSnapshot_.sequenceNumber = sequenceNumber_;
            publishedSnapshot_ = stagingSnapshot_;
            portEXIT_CRITICAL(&snapshotMux_);
        } else {
            // Pipeline step failed this cycle - keep the last known-good publishedSnapshot_ instead of
            // overwriting it with a partial/zeroed one. Track this for diagnostics.
            portENTER_CRITICAL(&metricsMux_);
            pipelineErrorCount_++;
            portEXIT_CRITICAL(&metricsMux_);
        }

        const uint32_t executionDurationMs = millis() - nowMs;
        portENTER_CRITICAL(&metricsMux_);
        loopCount_++;
        if (executionDurationMs > kPeriodMs) {
            overrunCount_++;
        }
        portEXIT_CRITICAL(&metricsMux_);

        if (nowMs - lastHeadroomCheckMs >= 1000) {
            lastHeadroomCheckMs = nowMs;
            UBaseType_t highWater = uxTaskGetStackHighWaterMark(NULL);
            portENTER_CRITICAL(&metricsMux_);
            minFreeStackBytes_ = static_cast<uint32_t>(highWater);
            portEXIT_CRITICAL(&metricsMux_);
        }

        const BaseType_t delaySuccess = xTaskDelayUntil(&lastWakeTime, periodTicks);
        if (delaySuccess != pdTRUE) {
            portENTER_CRITICAL(&metricsMux_);
            deadlineMissCount_++;
            portEXIT_CRITICAL(&metricsMux_);
        }
    }

    portENTER_CRITICAL(&metricsMux_);
    running_ = false;
    TaskHandle_t localHandle = taskHandle_;
    taskHandle_ = nullptr;
    portEXIT_CRITICAL(&metricsMux_);

    if (exitSem_ != nullptr) {
        xSemaphoreGive(exitSem_);
    }

    vTaskDelete(localHandle);
}

void ApplicationOrchestrator::updateBleConfig(const BleConfig& cfg) {
    deps_.bleConfig = cfg;
    if (deps_.hrClient != nullptr) {
        deps_.hrClient->updateConfig(cfg);
    }
}

} // namespace stridecontrol
