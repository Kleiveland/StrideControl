#include "TreadmillController.h"
#include <cmath>

namespace stridecontrol {

TreadmillController::TreadmillController(
    ConsoleInterface& console,
    SpeedCalibration& calibration,
    DiagnosticsService& diagnostics
)
    : console_(console),
      calibration_(calibration),
      diagnostics_(diagnostics) {}

bool TreadmillController::begin() {
    if (initialized_) {
        return true;
    }

    if (!console_.isReady()) {
        snapshot_ = TreadmillControllerSnapshot{};
        snapshot_.state = TreadmillControllerState::Faulted;
        snapshot_.ready = false;
        snapshot_.busy = false;
        if (!consoleFaultReported_) {
            diagnostics_.reportFault(FaultCode::ConsoleCommandError, 0);
            consoleFaultReported_ = true;
        }
        return false;
    }

    initialized_ = true;
    snapshot_ = TreadmillControllerSnapshot{};
    snapshot_.state = TreadmillControllerState::Idle;
    snapshot_.ready = true;
    snapshot_.busy = false;

    if (consoleFaultReported_) {
        diagnostics_.clearFault(FaultCode::ConsoleCommandError, 0);
        consoleFaultReported_ = false;
    }

    return true;
}

void TreadmillController::end() {
    if (initialized_ && snapshot_.busy) {
        console_.abortActiveCommand();
    }

    initialized_ = false;
    if (consoleFaultReported_) {
        diagnostics_.clearFault(FaultCode::ConsoleCommandError, 0);
        consoleFaultReported_ = false;
    }

    snapshot_ = TreadmillControllerSnapshot{};
    snapshot_.state = TreadmillControllerState::Uninitialized;
    snapshot_.ready = false;
    snapshot_.busy = false;
}

bool TreadmillController::submitSpeedTarget(
    float desiredPhysicalSpeedKmh,
    uint32_t requestTimestampMs
) {
    if (!initialized_ || snapshot_.state == TreadmillControllerState::Faulted) {
        return false;
    }

    if (snapshot_.busy) {
        return false;
    }

    if (!console_.isReady()) {
        snapshot_.state = TreadmillControllerState::Faulted;
        snapshot_.ready = false;
        snapshot_.busy = false;
        if (!consoleFaultReported_) {
            diagnostics_.reportFault(FaultCode::ConsoleCommandError, requestTimestampMs);
            consoleFaultReported_ = true;
        }
        return false;
    }

    if (!std::isfinite(desiredPhysicalSpeedKmh)) {
        return false;
    }

    if (desiredPhysicalSpeedKmh <= 0.0f) {
        return submitStop(requestTimestampMs);
    }

    // Apply physical speed bounds [0.8, maxAchievableSpeedKmh] for positive targets
    constexpr float kMinPhysicalSpeedKmh = 0.8f;
    const float maxSpeed = calibration_.getMaxAchievableSpeedKmh();
    float targetSpeed = desiredPhysicalSpeedKmh;
    if (targetSpeed < kMinPhysicalSpeedKmh) {
        targetSpeed = kMinPhysicalSpeedKmh;
    }
    if (targetSpeed > maxSpeed) {
        targetSpeed = maxSpeed;
    }

    const SpeedCalibrationResult calResult = calibration_.calculateCommand(targetSpeed);

    if (calResult.status == SpeedCalibrationResultStatus::InvalidInput) {
        return false;
    }

    if (calResult.status == SpeedCalibrationResultStatus::Stopped) {
        return submitStop(requestTimestampMs);
    }

    uint32_t reqId = ++nextRequestId_;
    if (reqId == 0) {
        reqId = ++nextRequestId_;
    }

    float currentConsoleSpeedKmh = 0.0f;
    if (snapshot_.correctedConsoleSpeedValid) {
        currentConsoleSpeedKmh = snapshot_.correctedConsoleSpeedKmh;
    } else if (snapshot_.physicalSpeedTargetValid) {
        const SpeedCalibrationResult curCal = calibration_.calculateCommand(snapshot_.acceptedPhysicalSpeedTargetKmh);
        currentConsoleSpeedKmh = (curCal.status != SpeedCalibrationResultStatus::InvalidInput)
            ? curCal.treadmillCommandKmh
            : snapshot_.acceptedPhysicalSpeedTargetKmh;
    }

    TreadmillCommand cmd{};
    cmd.requestId = reqId;
    cmd.type = CommandType::SetSpeed;
    cmd.value = calResult.treadmillCommandKmh;
    cmd.currentValue = currentConsoleSpeedKmh;
    cmd.button = ButtonId::Unknown;

    if (!console_.submit(cmd, 0)) {
        return false;
    }

    snapshot_.acceptedPhysicalSpeedTargetKmh = targetSpeed;
    snapshot_.physicalSpeedTargetValid = true;
    snapshot_.correctedConsoleSpeedKmh = calResult.treadmillCommandKmh;
    snapshot_.correctedConsoleSpeedValid = true;
    snapshot_.speedCommandTrustedForLearning = false;
    snapshot_.lastCalibrationStatus = calResult.status;

    snapshot_.activeRequestId = reqId;
    snapshot_.activeRequestValid = true;
    snapshot_.activeCommandType = CommandType::SetSpeed;
    snapshot_.interruptedRequestId = 0;
    snapshot_.interruptedRequestValid = false;

    snapshot_.state = TreadmillControllerState::WaitingForResult;
    snapshot_.busy = true;
    snapshot_.lastUpdateTimestampMs = requestTimestampMs;

    return true;
}

bool TreadmillController::submitInclineTarget(
    float targetInclinePct,
    uint32_t requestTimestampMs
) {
    if (!initialized_ || snapshot_.state == TreadmillControllerState::Faulted) {
        return false;
    }

    if (snapshot_.busy) {
        return false;
    }

    if (!console_.isReady()) {
        snapshot_.state = TreadmillControllerState::Faulted;
        snapshot_.ready = false;
        snapshot_.busy = false;
        if (!consoleFaultReported_) {
            diagnostics_.reportFault(FaultCode::ConsoleCommandError, requestTimestampMs);
            consoleFaultReported_ = true;
        }
        return false;
    }

    if (!std::isfinite(targetInclinePct)) {
        return false;
    }

    // 0.1% incline rule [0.0f, 15.0f] (via InstantIncline + X4 InclinePlus/InclineMinus)
    const float normalizedIncline = std::round(targetInclinePct * 10.0f) / 10.0f;
    if (normalizedIncline < 0.0f || normalizedIncline > 15.0f) {
        return false;
    }
    targetInclinePct = normalizedIncline;

    uint32_t reqId = ++nextRequestId_;
    if (reqId == 0) {
        reqId = ++nextRequestId_;
    }

    TreadmillCommand cmd{};
    cmd.requestId = reqId;
    cmd.type = CommandType::SetIncline;
    cmd.value = targetInclinePct;
    cmd.button = ButtonId::Unknown;

    if (!console_.submit(cmd, 0)) {
        return false;
    }

    // Derive direction hint strictly from actual nonzero delta against previous target
    uint8_t derivedDir = 0; // InclineDirection::Unknown
    if (snapshot_.inclineTargetValid) {
        const float deltaPct = targetInclinePct - snapshot_.acceptedInclineTargetPct;
        if (deltaPct > 0.001f) {
            derivedDir = 1; // InclineDirection::Up
        } else if (deltaPct < -0.001f) {
            derivedDir = 2; // InclineDirection::Down
        }
    }

    snapshot_.acceptedInclineTargetPct = targetInclinePct;
    snapshot_.inclineTargetValid = true;
    snapshot_.acceptedInclineTargetSequence++;
    if (snapshot_.acceptedInclineTargetSequence == 0) {
        snapshot_.acceptedInclineTargetSequence++;
    }
    snapshot_.acceptedInclineTargetTimestampMs = requestTimestampMs;
    if (derivedDir != 0) {
        snapshot_.inclineDirectionHint = derivedDir;
        snapshot_.inclineDirectionHintSequence++;
        if (snapshot_.inclineDirectionHintSequence == 0) {
            snapshot_.inclineDirectionHintSequence++;
        }
        snapshot_.inclineDirectionHintTimestampMs = requestTimestampMs;
        snapshot_.inclineDirectionHintSource = InclineDirectionHintSource::SetIncline;
    }

    snapshot_.activeRequestId = reqId;
    snapshot_.activeRequestValid = true;
    snapshot_.activeCommandType = CommandType::SetIncline;
    snapshot_.interruptedRequestId = 0;
    snapshot_.interruptedRequestValid = false;

    snapshot_.state = TreadmillControllerState::WaitingForResult;
    snapshot_.busy = true;
    snapshot_.lastUpdateTimestampMs = requestTimestampMs;

    return true;
}

bool TreadmillController::submitStop(uint32_t requestTimestampMs) {
    if (!initialized_ || snapshot_.state == TreadmillControllerState::Faulted) {
        return false;
    }

    if (!console_.isReady()) {
        snapshot_.state = TreadmillControllerState::Faulted;
        snapshot_.ready = false;
        snapshot_.busy = false;
        if (!consoleFaultReported_) {
            diagnostics_.reportFault(FaultCode::ConsoleCommandError, requestTimestampMs);
            consoleFaultReported_ = true;
        }
        return false;
    }

    // Stop has explicit priority: abort any active in-flight macro before submission
    if (snapshot_.busy || console_.isActive()) {
        if (snapshot_.activeRequestValid && snapshot_.activeCommandType != CommandType::PressButton) {
            snapshot_.interruptedRequestId = snapshot_.activeRequestId;
            snapshot_.interruptedRequestValid = true;
        }
        console_.abortActiveCommand();
    }

    uint32_t reqId = ++nextRequestId_;
    if (reqId == 0) {
        reqId = ++nextRequestId_;
    }

    TreadmillCommand cmd{};
    cmd.requestId = reqId;
    cmd.type = CommandType::PressButton;
    cmd.value = 0.0f;
    cmd.button = ButtonId::Stop;

    if (!console_.submit(cmd, 0)) {
        return false;
    }

    snapshot_.acceptedPhysicalSpeedTargetKmh = 0.0f;
    snapshot_.acceptedInclineTargetPct = 0.0f;
    snapshot_.physicalSpeedTargetValid = true;
    snapshot_.correctedConsoleSpeedKmh = 0.0f;
    snapshot_.correctedConsoleSpeedValid = true;
    snapshot_.lastCalibrationStatus = SpeedCalibrationResultStatus::Stopped;

    snapshot_.activeRequestId = reqId;
    snapshot_.activeRequestValid = true;
    snapshot_.activeCommandType = CommandType::PressButton;

    snapshot_.state = TreadmillControllerState::WaitingForResult;
    snapshot_.busy = true;
    snapshot_.lastUpdateTimestampMs = requestTimestampMs;

    return true;
}

void TreadmillController::observePhysicalSpeedAdjustment(float newTargetKmh, uint32_t timestampMs) {
    if (!initialized_ || !std::isfinite(newTargetKmh)) {
        return;
    }
    constexpr float kMinPhysicalSpeedKmh = 0.8f;
    const float maxSpeed = calibration_.getMaxAchievableSpeedKmh();
    float target = newTargetKmh;
    if (target <= 0.0f) {
        target = 0.0f;
    } else {
        if (target < kMinPhysicalSpeedKmh) target = kMinPhysicalSpeedKmh;
        if (target > maxSpeed) target = maxSpeed;
    }
    snapshot_.acceptedPhysicalSpeedTargetKmh = target;
    snapshot_.physicalSpeedTargetValid = true;
    snapshot_.correctedConsoleSpeedValid = false;
    snapshot_.speedCommandTrustedForLearning = false;
    snapshot_.lastUpdateTimestampMs = timestampMs;
}

void TreadmillController::resetAcceptedSpeedTarget() {
    snapshot_.acceptedPhysicalSpeedTargetKmh = 0.0f;
    snapshot_.physicalSpeedTargetValid = false;
    snapshot_.correctedConsoleSpeedKmh = 0.0f;
    snapshot_.correctedConsoleSpeedValid = false;
    snapshot_.speedCommandTrustedForLearning = false;
}

void TreadmillController::resetAcceptedInclineTarget(uint32_t timestampMs) {
    if (!initialized_) {
        return;
    }
    snapshot_.acceptedInclineTargetPct = 0.0f;
    snapshot_.inclineTargetValid = true;
    snapshot_.acceptedInclineTargetSequence++;
    if (snapshot_.acceptedInclineTargetSequence == 0) {
        snapshot_.acceptedInclineTargetSequence++;
    }
    snapshot_.acceptedInclineTargetTimestampMs = timestampMs;
    snapshot_.lastUpdateTimestampMs = timestampMs;
}

void TreadmillController::invalidateSpeedLearningTrust(uint32_t timestampMs) {
    if (!initialized_) {
        return;
    }
    snapshot_.correctedConsoleSpeedValid = false;
    snapshot_.speedCommandTrustedForLearning = false;
    snapshot_.speedLearningTrustRevision++;
    if (snapshot_.speedLearningTrustRevision == 0) {
        snapshot_.speedLearningTrustRevision++;
    }
    snapshot_.lastUpdateTimestampMs = timestampMs;
}

void TreadmillController::observePhysicalInclineAdjustment(
    float newTargetPct,
    uint8_t directionHint,
    InclineDirectionHintSource source,
    uint32_t timestampMs
) {
    if (!initialized_ || !std::isfinite(newTargetPct)) {
        return;
    }
    float rounded = std::round(newTargetPct * 10.0f) / 10.0f;
    if (rounded < 0.0f) rounded = 0.0f;
    if (rounded > 15.0f) rounded = 15.0f;

    snapshot_.acceptedInclineTargetPct = rounded;
    snapshot_.inclineTargetValid = true;
    snapshot_.acceptedInclineTargetSequence++;
    if (snapshot_.acceptedInclineTargetSequence == 0) {
        snapshot_.acceptedInclineTargetSequence++;
    }
    snapshot_.acceptedInclineTargetTimestampMs = timestampMs;
    if (directionHint != 0) {
        snapshot_.inclineDirectionHint = directionHint;
        snapshot_.inclineDirectionHintSequence++;
        if (snapshot_.inclineDirectionHintSequence == 0) {
            snapshot_.inclineDirectionHintSequence++;
        }
        snapshot_.inclineDirectionHintTimestampMs = timestampMs;
        snapshot_.inclineDirectionHintSource = source;
    }
    snapshot_.lastUpdateTimestampMs = timestampMs;
}

void TreadmillController::publishInclineDirectionHint(
    uint8_t directionHint,
    InclineDirectionHintSource source,
    uint32_t timestampMs
) {
    if (!initialized_ || directionHint == 0) {
        return;
    }
    snapshot_.inclineDirectionHint = directionHint;
    snapshot_.inclineDirectionHintSequence++;
    if (snapshot_.inclineDirectionHintSequence == 0) {
        snapshot_.inclineDirectionHintSequence++;
    }
    snapshot_.inclineDirectionHintTimestampMs = timestampMs;
    snapshot_.inclineDirectionHintSource = source;
    snapshot_.lastUpdateTimestampMs = timestampMs;
}

void TreadmillController::update(uint32_t nowMs) {
    if (!initialized_) {
        return;
    }

    snapshot_.lastUpdateTimestampMs = nowMs;

    if (!console_.isReady()) {
        if (snapshot_.state != TreadmillControllerState::Faulted) {
            snapshot_.state = TreadmillControllerState::Faulted;
            snapshot_.ready = false;
            snapshot_.busy = false;
            snapshot_.activeRequestValid = false;
            if (!consoleFaultReported_) {
                diagnostics_.reportFault(FaultCode::ConsoleCommandError, nowMs);
                consoleFaultReported_ = true;
            }
        }
        return;
    } else if (snapshot_.state == TreadmillControllerState::Faulted) {
        // Automatic recovery on healthy readiness
        snapshot_.state = TreadmillControllerState::Idle;
        snapshot_.ready = true;
        if (consoleFaultReported_) {
            diagnostics_.clearFault(FaultCode::ConsoleCommandError, nowMs);
            consoleFaultReported_ = false;
        }
    }

    CommandEvent event{};
    while (console_.receiveCommandEvent(event, 0)) {
        // Correlate against active request ID
        if (snapshot_.activeRequestValid && event.requestId == snapshot_.activeRequestId) {
            switch (event.status) {
                case CommandStatus::Completed:
                    snapshot_.latestOutcome = event.outcome;
                    snapshot_.latestOutcomeValid = true;
                    snapshot_.latestCommandStatus = event.status;
                    snapshot_.latestCommandStatusValid = true;
                    snapshot_.state = TreadmillControllerState::Completed;
                    snapshot_.busy = false;
                    snapshot_.activeRequestValid = false;
                    if (snapshot_.activeCommandType == CommandType::SetSpeed &&
                        snapshot_.correctedConsoleSpeedValid) {
                        snapshot_.speedCommandTrustedForLearning = true;
                        snapshot_.speedLearningTrustRevision++;
                        if (snapshot_.speedLearningTrustRevision == 0) {
                            snapshot_.speedLearningTrustRevision++;
                        }
                    }
                    break;

                case CommandStatus::Failed:
                case CommandStatus::Rejected:
                case CommandStatus::Aborted:
                    snapshot_.latestOutcome = event.outcome;
                    snapshot_.latestOutcomeValid = true;
                    snapshot_.latestCommandStatus = event.status;
                    snapshot_.latestCommandStatusValid = true;
                    snapshot_.state = TreadmillControllerState::CommandFailed;
                    snapshot_.busy = false;
                    snapshot_.activeRequestValid = false;
                    if (snapshot_.activeCommandType == CommandType::SetSpeed) {
                        snapshot_.correctedConsoleSpeedValid = false;
                        snapshot_.speedCommandTrustedForLearning = false;
                    }

                    if (event.outcome == ConsoleOutcome::WatchdogTimeout ||
                        event.outcome == ConsoleOutcome::PhaseTimeout ||
                        event.outcome == ConsoleOutcome::IdleTimeout) {
                        diagnostics_.reportFault(FaultCode::ConsoleTimeout, nowMs);
                    } else if (event.outcome == ConsoleOutcome::HardwareError ||
                               event.outcome == ConsoleOutcome::SyncFailure) {
                        diagnostics_.reportFault(FaultCode::ConsoleCommandError, nowMs);
                    }
                    break;

                case CommandStatus::Queued:
                case CommandStatus::Started:
                case CommandStatus::StepStarted:
                case CommandStatus::StepConfirmed:
                case CommandStatus::Retrying:
                case CommandStatus::RecoveryRequired:
                    snapshot_.state = TreadmillControllerState::WaitingForResult;
                    snapshot_.busy = true;
                    break;
            }
        }
    }
}

TreadmillControllerSnapshot TreadmillController::getSnapshot() const {
    return snapshot_;
}

bool TreadmillController::isReady() const {
    return initialized_ && snapshot_.ready && snapshot_.state != TreadmillControllerState::Faulted && console_.isReady();
}

bool TreadmillController::isBusy() const {
    return snapshot_.busy;
}

const char* TreadmillController::version() {
    return "TreadmillController/1.1.0";
}

} // namespace stridecontrol
