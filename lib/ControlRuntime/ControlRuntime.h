#pragma once

#include <cstdint>
#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <freertos/queue.h>

#include "ControlCommand.h"
#include "../OtaManager/OtaManager.h"
#include "../ConsoleInterface/ConsoleInterface.h"
#include "../SpeedCalibration/SpeedCalibration.h"
#include "../DiagnosticsService/DiagnosticsService.h"
#include "../TreadmillController/TreadmillController.h"
#include "../TreadmillController/TreadmillControllerAdapter.h"
#include "../WorkoutSession/WorkoutSession.h"
#include "../WorkoutEngine/WorkoutEngine.h"
#include "../WorkoutDispatcher/WorkoutDispatcher.h"
#include "../ControlCoordinator/ControlCoordinator.h"
#include "../ApplicationSnapshot/ApplicationSnapshot.h"
#include "../ApplicationOrchestrator/ApplicationOrchestrator.h"
#include "../InclineVerifier/InclineVerifierTypes.h"
#include "../RampTestTracker/RampTestTracker.h"
#include "../MaintenanceService/MaintenanceService.h"

namespace stridecontrol {

class FtmsService;

/**
 * @brief Production runtime coordinating the workout execution and treadmill command chain on Core 0.
 *
 * Encapsulates TreadmillController, TreadmillControllerAdapter, WorkoutSession,
 * WorkoutDispatcher, and ControlCoordinator with strict dependency-safe lifetimes.
 * Enforces snapshot authority gating, lost-telemetry session freezing, and Core 0 serialization.
 */
class ControlRuntime : public IControlCommandStager {
public:
    ControlRuntime(
        ConsoleInterface& console,
        SpeedCalibration& calibration,
        DiagnosticsService& diagnostics
    );

    ~ControlRuntime();

    ControlRuntime(const ControlRuntime&) = delete;
    ControlRuntime& operator=(const ControlRuntime&) = delete;

    bool begin(const WorkoutSessionConfig& sessionConfig = WorkoutSessionConfig{});
    void end();

    /**
     * @brief Synchronous single-tick update. Must be called exclusively from Core 0.
     */
    void update(const ApplicationSnapshot& snapshot, uint32_t nowMs);

    /**
     * @brief Snapshot authority evaluation predicate.
     * @param snapshot The application snapshot to evaluate.
     * @param nowMs Current monotonic millisecond timestamp.
     * @param wasAuthoritative Optional pointer to transition-tracking state.
     */
    static bool isSnapshotAuthoritative(
        const ApplicationSnapshot& snapshot,
        uint32_t nowMs,
        bool* wasAuthoritative = nullptr
    );

    // Workout session lifecycle and rebinding safety guards
    bool armWorkout(const ExpandedWorkout* workout, uint32_t nowMs);
    bool abortWorkout(uint32_t nowMs);
    bool finalizeWorkout(uint32_t nowMs);
    bool canSafelyModifyWorkoutEngine() const;

    // Dedicated Core 0 FreeRTOS task management
    bool startControlTask(ApplicationOrchestrator* orchestrator);
    bool stopControlTask(uint32_t timeoutMs = 1000);
    bool isTaskRunning() const;

    // Read-only snapshots and queries
    WorkoutSessionSnapshot getSessionSnapshot() const;
    TreadmillControllerSnapshot getControllerSnapshot() const;
    StagedTargets getStagedTargets() const;
    void getRequestedTargets(float& spd, bool& spdActive, float& inc, bool& incActive) const {
        portENTER_CRITICAL(&requestedTargetMux_);
        spd = requestedSpeedKmh_;   spdActive = requestedSpeedActive_;
        inc = requestedInclinePct_; incActive = requestedInclineActive_;
        portEXIT_CRITICAL(&requestedTargetMux_);
    }
    bool isSessionActive() const;
    bool isSessionSuspended() const;
    bool isControllerReady() const;
    bool isControllerBusy() const;
    uint32_t getLostAuthorityCount() const;
    uint32_t getLoopCount() const;
    uint32_t getDeadlineMissCount() const;
    uint32_t getOverrunCount() const;
    InclineVerificationCommandInput getInclineVerificationCommandInput() const;
    CommandExecutionStatus getCommandExecutionStatus() const;
    void publishCommandExecutionStatus();
    void requestInclineCommissioningAction(bool confirmHomed, bool zeroImu);

    bool isRampCancelable() const override { return session_.isRampCancelable(); }
    bool isRampTestActive() const override { return rampTestTracker_.active(); }
    bool isRampTestComplete() const override { return rampTestTracker_.complete(); }
    bool didRampTestTimeOut() const override { return rampTestTracker_.timedOut(); }
    uint32_t getRampTestDeadTimeMs() const override { return rampTestTracker_.deadTimeMs(); }
    uint32_t getRampTestTotalMs() const override { return rampTestTracker_.totalTimeMs(); }
    float getMaxAchievableSpeedKmh() const override;
    bool isMaxAchievableSpeedVerified() const override;
    RampTestPhase getRampTestPhase() const { return rampTestTracker_.phase(); }
    InclineCommissioningPhase getInclineCommissioningPhase() const override { return inclineTracker_.phase(); }
    uint8_t getInclineCommissioningPointCount() const override { return inclineTracker_.pointCount(); }
    bool didInclineCommissioningTimeOut() const override { return inclineTracker_.timedOut(); }
    void setMaintenanceService(MaintenanceService* maint) { maintenanceService_ = maint; }
    void onSpeedConfigUpdated(const SpeedConfig& config) override {
        calibration_.setConfiguration(config);
        dispatcher_.setMaxAchievableSpeedKmh(calibration_.getMaxAchievableSpeedKmh());
        portENTER_CRITICAL(&speedLearningMux_);
        speedLearningTracker_.setActiveSpeedConfig(config);
        portEXIT_CRITICAL(&speedLearningMux_);
    }
    void onHoldConfigUpdated(const HoldCalibrationConfig& config) {
        portENTER_CRITICAL(&holdCalMux_);
        holdCal_ = config;
        portEXIT_CRITICAL(&holdCalMux_);
    }
    void onMaintenanceConfigUpdated(const MaintenanceConfig& config) override {
        if (maintenanceService_ != nullptr) {
            maintenanceService_->setTotals(config.totalDistanceMeters, config.totalTimeSeconds);
        }
    }
    SpeedCalibrationResult calculateSpeedCommand(float physicalSpeedKmh) const override {
        return calibration_.calculateCommand(physicalSpeedKmh);
    }
    uint8_t getSpeedAdaptationLog(SpeedAdaptationLogEntry* outEntries, uint8_t maxEntries) const override {
        portENTER_CRITICAL(&speedLearningMux_);
        const uint8_t count = speedLearningTracker_.getAuditLog(outEntries, maxEntries);
        portEXIT_CRITICAL(&speedLearningMux_);
        return count;
    }
    DeadTimePhase getDeadTimeTrackerPhase() const override {
        portENTER_CRITICAL(&deadTimeMux_);
        const DeadTimePhase p = deadTimeTracker_.phase();
        portEXIT_CRITICAL(&deadTimeMux_);
        return p;
    }
    uint32_t getMeasuredDeadTimeMs() const override {
        portENTER_CRITICAL(&deadTimeMux_);
        const uint32_t v = deadTimeTracker_.measuredDeadTimeMs();
        portEXIT_CRITICAL(&deadTimeMux_);
        return v;
    }
    uint32_t getDeadTimeCountdownDurationMs() const override {
        portENTER_CRITICAL(&deadTimeMux_);
        const uint32_t v = deadTimeTracker_.countdownDurationMs();
        portEXIT_CRITICAL(&deadTimeMux_);
        return v;
    }
    uint32_t getDeadTimeMotorLagMs() const override {
        portENTER_CRITICAL(&deadTimeMux_);
        const uint32_t v = deadTimeTracker_.motorDeadTimeMs();
        portEXIT_CRITICAL(&deadTimeMux_);
        return v;
    }
    void attachFtmsService(FtmsService* ftmsService) { ftmsService_ = ftmsService; }
    void setBleInclineOverride(bool overridden) override;
    void getBleInclineTelemetry(BleInclineUiState& stateOut, float& targetOut, bool& hasTargetOut) const override;

    bool isConnectionWarningActive() const { return connectionWarningActive_; }
    bool isEmergencyStopActive() const { return console_.isEmergencyStopActive(); }

    static const char* version();

    // Command Staging Producer Interface
    static constexpr size_t kCommandQueueDepth = 16;
    bool stageCommand(const ControlCommand& cmd) override {
        if (OtaManager::instance().isOtaInProgress() || !commandQueue_) return false;
        return (xQueueSend(commandQueue_, &cmd, 0) == pdTRUE);
    }

    // Per-axis physical hold-button synchronization (Task 5: ManualAdjusting)
    enum class ManualAdjustPhase : uint8_t {
        Idle,
        Pressed,
        Holding,
        Settling
    };

    static constexpr uint32_t kHoldThresholdMs = 450;           // Speed hold threshold (~450 ms)
    static constexpr uint32_t kInclineHoldThresholdMs = 500;    // Incline hold threshold (~500 ms repeat start)
    static constexpr uint32_t kHoldUiFeedbackMs = 120;          // Early UI feedback while holding (> normal tap)
    static constexpr uint32_t kSameButtonRefractoryMs = 80;     // Debounce gap for split O1/O2 presses (30-58 ms observed)
    static constexpr uint32_t kSpeedChatterGapMs = 100;         // Only tight <100 ms gaps count as hold-chatter (taps are >=120 ms)
    static constexpr uint32_t kSpeedBurstWindowMs = 1000;       // Detect chattering T610 speed hold
    static constexpr uint8_t  kSpeedBurstThreshold = 4;         // >= 4 presses in 1.0 s -> Settling sync
    static constexpr uint32_t kInclineChatterGapMs = 100;       // Only tight <100 ms gaps count as hold-chatter (taps are >=120 ms)
    static constexpr uint32_t kMaxHoldDurationMs = 30000;       // Watchdog if Released is lost (allows 1->25 km/h hold)
    static constexpr uint32_t kSpeedSettlingDelayMs = 1100;     // Wait for T610 motor dead-time before steady-state check
    static constexpr uint32_t kSpeedSettlingWindowMs = 600;     // Continuous steady duration (on top of 1.6 s MLR window)
    static constexpr uint32_t kSpeedHoldRepeatDelayMs = 1100;   // T610 initial hold delay before autorepeat starts (verified)
    static constexpr uint32_t kSpeedHoldRepeatMs = 112;         // Dead-reckoning autorepeat rate (0.893 km/h/s verified)
    static constexpr uint32_t kSteadySamplePeriodMs = 200;      // 5 Hz sampling for 8-point Moving Linear Regression (1.6 s)
    static constexpr float    kSteadyMaxSlopeKmhPerSec = 0.08f; // Rejects T610 0.21+ km/h/s ramp, accepts flat + footstrikes
    static constexpr float    kSteadyMaxResidualKmh = 0.25f;    // Max deviation from regression line
    static constexpr uint32_t kIdleReconcileSteadyMs = 2000;    // Continuous steady duration before idle safety-net reconcile
    static constexpr float    kIdleReconcileThresholdKmh = 0.35f; // Min mismatch to trigger idle physical reconcile
    static constexpr uint32_t kHoldMidBeepIgnoreMs = 250;       // Ignore initial Press ACK beep within 250 ms of anchor
    static constexpr uint32_t kHoldChatterResumeGapMs = 220;    // Resume Holding seamlessly across switch chatter gaps (<220 ms)
    static constexpr uint32_t kSpeedSettlingTimeoutMs = 40000;  // Watchdog if belt never stabilizes (covers 25->1 km/h decel)
    static constexpr uint32_t kSpeedVerifyDelayMs = 2500;       // Closed-loop check after Completed speed command (accel >= 3 km/h)
    static constexpr uint32_t kSpeedVerifyDecelDelayMs = 3500;  // Extra margin when decelerating (T610 measured 1.6-2.0 s decel dead-time)
    static constexpr uint32_t kSpeedVerifyLowSpeedDelayMs = 4000; // Extra margin when starting from < 3 km/h (long pulse period + motor dead-time)
    static constexpr float    kSpeedVerifyLowSpeedThresholdKmh = 3.0f;
    static constexpr float    kSpeedVerifyErrorKmh = 0.8f;      // Min mismatch to trigger closed-loop retry
    static constexpr float    kSpeedVerifyMinProgressKmh = 0.3f;// Min belt response expected within 2.5 s
    static constexpr uint32_t kInclineSettlingDelayMs = 1000;   // Wait for incline motor start before checking !moving
    static constexpr uint32_t kInclineSettlingTimeoutMs = 15000;// Watchdog if incline never settles
    static constexpr uint32_t kInclineBurstWindowMs = 1000;     // Detect chattering T610 incline hold
    static constexpr uint8_t  kInclineBurstThreshold = 4;       // >= 4 presses in 1.0 s -> Settling sync
    static constexpr uint32_t kReadyHomingSettleMs = 2000;       // Safe auto-home at READY when stationary

    ManualAdjustPhase getSpeedManualAdjustPhase() const { return speedHold_.phase; }
    ManualAdjustPhase getInclineManualAdjustPhase() const { return inclineHold_.phase; }
    bool isSpeedManualAdjusting() const {
        return speedHold_.phase == ManualAdjustPhase::Holding ||
               speedHold_.phase == ManualAdjustPhase::Settling;
    }
    bool isInclineManualAdjusting() const {
        return inclineHold_.phase == ManualAdjustPhase::Holding ||
               inclineHold_.phase == ManualAdjustPhase::Settling;
    }
    const char* getSpeedManualAdjustState(uint32_t nowMs) const {
        if (speedHold_.phase == ManualAdjustPhase::Holding ||
            (speedHold_.phase == ManualAdjustPhase::Pressed &&
             static_cast<uint32_t>(nowMs - speedHold_.pressedMs) >= kHoldUiFeedbackMs)) {
            return speedHold_.isPlus ? "holding_up" : "holding_down";
        }
        if (speedHold_.phase == ManualAdjustPhase::Settling) {
            return "settling";
        }
        return "idle";
    }
    const char* getInclineManualAdjustState(uint32_t nowMs) const {
        if (inclineHold_.phase == ManualAdjustPhase::Holding ||
            (inclineHold_.phase == ManualAdjustPhase::Pressed &&
             static_cast<uint32_t>(nowMs - inclineHold_.pressedMs) >= kHoldUiFeedbackMs)) {
            return inclineHold_.isPlus ? "holding_up" : "holding_down";
        }
        if (inclineHold_.phase == ManualAdjustPhase::Settling) {
            return "settling";
        }
        return "idle";
    }

    // Timing and task constants
    static constexpr uint32_t kPeriodMs = 20;            // 50 Hz control cadence
    static constexpr uint32_t kMaxSnapshotAgeMs = 200;   // 10 frames @ 50 Hz
    static constexpr uint32_t kTaskStackSize = 16384;
    static constexpr UBaseType_t kTaskPriority = 4;      // Above background BLE (3)
    static constexpr BaseType_t kTaskCore = 0;           // Dedicated Core 0 (PRO_CPU)

private:
    struct AxisManualAdjustState {
        ManualAdjustPhase phase = ManualAdjustPhase::Idle;
        bool isPlus = false;
        uint32_t pressedMs = 0;
        uint32_t holdAnchorMs = 0;
        uint32_t lastBuzzerCount = 0;
        uint32_t lastRepeatStepMs = 0;
        uint32_t settlingStartedMs = 0;
        bool stabilityWindowActive = false;
        uint32_t stabilityWindowStartMs = 0;
        float stabilityMinVal = 0.0f;
        float stabilityMaxVal = 0.0f;
        bool hasLastReleased = false;
        bool lastReleasedIsPlus = false;
        uint32_t lastReleasedMs = 0;
        uint32_t burstWindowStartMs = 0;
        uint8_t burstCount = 0;
        bool burstDirectionIsPlus = false;
        uint32_t lastGapMs = UINT32_MAX;
        bool suppressShortStep = false;

        void reset() {
            phase = ManualAdjustPhase::Idle;
            isPlus = false;
            pressedMs = 0;
            holdAnchorMs = 0;
            lastBuzzerCount = 0;
            lastRepeatStepMs = 0;
            settlingStartedMs = 0;
            stabilityWindowActive = false;
            stabilityWindowStartMs = 0;
            stabilityMinVal = 0.0f;
            stabilityMaxVal = 0.0f;
            suppressShortStep = false;
        }
    };

    // 8-point Moving Linear Regression (MLR) steady-state detector at 5 Hz (1.6 s window).
    // Immune to SpeedSensor low-pass autocorrelation (unlike variance-ratio R-statistic).
    struct SteadyStateDetector {
        static constexpr uint8_t kWindowN = 8; // 8 * 0.2 s = 1.6 s
        // For x_i = 0..7: meanX = 3.5, sum((x_i - meanX)^2) = 42.0
        static constexpr float kMeanX = 3.5f;
        static constexpr float kDenomX = 42.0f;
        static constexpr float kDtSec = 0.2f;

        bool initialized = false;
        uint32_t lastSampleMs = 0;
        float buf[kWindowN]{};
        uint8_t head = 0;
        uint8_t count = 0;
        float xFiltered = 0.0f;
        float slopeKmhPerSec = 99.0f;
        float maxResidualKmh = 99.0f;
        uint32_t steadySinceMs = 0;

        void reset() {
            initialized = false;
            lastSampleMs = 0;
            head = 0;
            count = 0;
            xFiltered = 0.0f;
            slopeKmhPerSec = 99.0f;
            maxResidualKmh = 99.0f;
            steadySinceMs = 0;
        }

        void update(float x, uint32_t nowMs) {
            if (initialized && static_cast<uint32_t>(nowMs - lastSampleMs) < kSteadySamplePeriodMs) {
                return;
            }
            initialized = true;
            lastSampleMs = nowMs;
            buf[head] = x;
            head = (head + 1U) % kWindowN;
            if (count < kWindowN) {
                count++;
                xFiltered = x;
                steadySinceMs = 0;
                return;
            }

            float sumY = 0.0f;
            for (uint8_t i = 0; i < kWindowN; ++i) {
                const uint8_t idx = (head + i) % kWindowN;
                sumY += buf[idx];
            }
            const float meanY = sumY / static_cast<float>(kWindowN);
            xFiltered = meanY;

            float covXY = 0.0f;
            for (uint8_t i = 0; i < kWindowN; ++i) {
                const uint8_t idx = (head + i) % kWindowN;
                covXY += (static_cast<float>(i) - kMeanX) * (buf[idx] - meanY);
            }
            const float slopePerStep = covXY / kDenomX;
            slopeKmhPerSec = slopePerStep / kDtSec;

            float maxRes = 0.0f;
            for (uint8_t i = 0; i < kWindowN; ++i) {
                const uint8_t idx = (head + i) % kWindowN;
                const float pred = meanY + slopePerStep * (static_cast<float>(i) - kMeanX);
                const float res = std::fabs(buf[idx] - pred);
                if (res > maxRes) maxRes = res;
            }
            maxResidualKmh = maxRes;

            const bool isSteadyNow =
                (std::fabs(slopeKmhPerSec) <= kSteadyMaxSlopeKmhPerSec) &&
                (maxResidualKmh <= kSteadyMaxResidualKmh);
            if (isSteadyNow) {
                if (steadySinceMs == 0) steadySinceMs = nowMs;
            } else {
                steadySinceMs = 0;
            }
        }
    };
    SteadyStateDetector speedSteady_{};

    struct SpeedVerifyState {
        bool active = false;
        bool retried = false;
        uint32_t lastTrustRev = 0;
        uint32_t completedMs = 0;
        float targetKmh = 0.0f;
        float startMeasuredKmh = 0.0f;

        void clear() {
            active = false;
            retried = false;
            targetKmh = 0.0f;
        }
    };
    SpeedVerifyState speedVerify_{};

    AxisManualAdjustState speedHold_{};
    AxisManualAdjustState inclineHold_{};
    bool readyHomingSettleActive_ = false;
    uint32_t readyHomingSettleStartMs_ = 0;

    void applyShortPhysicalSpeedStep(bool isPlus, const ApplicationSnapshot& snapshot, uint32_t eventTs);
    void applyShortPhysicalInclineStep(bool isPlus, const ApplicationSnapshot& snapshot, uint32_t eventTs);
    void updateManualAdjusting(const ApplicationSnapshot& snapshot, uint32_t nowMs);
    void enterSpeedHold(bool isPlus, uint32_t nowMs);
    void enterInclineHold(bool isPlus, uint32_t nowMs);

    static void taskEntry(void* param);
    void runTaskLoop();
    void processQueuedCommands(uint32_t nowMs);
    void processBleInclineControl(const ApplicationSnapshot& snapshot, uint32_t nowMs);
    void onLocalInclineInput();
    void publishInclineVerificationCommandInput();
    void publishSnapshots();

    mutable portMUX_TYPE snapshotMux_ = portMUX_INITIALIZER_UNLOCKED;
    WorkoutSessionSnapshot publishedSessionSnapshot_{};
    TreadmillControllerSnapshot publishedControllerSnapshot_{};

    mutable portMUX_TYPE inclineCommandContextMux_ = portMUX_INITIALIZER_UNLOCKED;
    InclineVerificationCommandInput publishedInclineCommandContext_{};

    mutable portMUX_TYPE commandExecutionStatusMux_ = portMUX_INITIALIZER_UNLOCKED;
    CommandExecutionStatus publishedCommandExecutionStatus_{};
    uint32_t lastReportedAbortedRequestId_ = 0;

    mutable portMUX_TYPE speedLearningMux_ = portMUX_INITIALIZER_UNLOCKED;
    mutable portMUX_TYPE deadTimeMux_ = portMUX_INITIALIZER_UNLOCKED;
    mutable portMUX_TYPE holdCalMux_ = portMUX_INITIALIZER_UNLOCKED;
    HoldCalibrationConfig holdCal_{};

    mutable portMUX_TYPE requestedTargetMux_ = portMUX_INITIALIZER_UNLOCKED;
    bool     requestedSpeedActive_    = false;
    float    requestedSpeedKmh_       = 0.0f;
    uint32_t requestedSpeedSinceMs_   = 0;
    bool     requestedInclineActive_  = false;
    float    requestedInclinePct_     = 0.0f;
    uint32_t requestedInclineSinceMs_ = 0;
    static constexpr float    kRequestedReachedTolerance = 0.2f;
    static constexpr uint32_t kRequestedMaxAgeMs         = 120000;

    QueueHandle_t commandQueue_ = nullptr;

    DiagnosticsService* diagnostics_ = nullptr;
    MaintenanceService* maintenanceService_ = nullptr;
    FtmsService* ftmsService_ = nullptr;

    struct PendingBleIncline {
        bool valid{false};
        uint32_t controlSessionId{0};
        float targetPct{0.0f};
        uint32_t timestampMs{0};
    };
    mutable portMUX_TYPE bleInclineMux_ = portMUX_INITIALIZER_UNLOCKED;
    bool bleInclineOverridden_{false};
    bool bleInclineTargetActive_{false};
    float bleInclineTargetPct_{0.0f};
    PendingBleIncline pendingBleIncline_{};
    bool hasLastDispatchedMotorIncline_{false};
    float lastDispatchedMotorInclinePct_{0.0f};
    uint32_t lastMotorInclineDispatchMs_{0};
    static constexpr float kBleInclineDeadbandPct = 0.5f;
    static constexpr uint32_t kBleInclineCooldownMs = 2000;
    static constexpr float kBleInclineMinPct = 0.0f;
    static constexpr float kBleInclineMaxPct = 15.0f;
    ConsoleInterface& console_;
    SpeedCalibration& calibration_;

    // STRICT MEMBER DECLARATION ORDER:
    // controller_ MUST precede adapter_ so adapter_ never outlives controller_
    TreadmillController controller_;
    TreadmillControllerAdapter adapter_;
    WorkoutSession session_;
    WorkoutEngine workoutEngine_;
    WorkoutDispatcher dispatcher_;
    ControlCoordinator coordinator_;

    CsafeMachineState previousCsafeQualifiedState_ = CsafeMachineState::Unknown;
    bool csafeStateInitialized_ = false;
    bool previousEstopActive_ = false;
    uint32_t lastSpeedLearningTrustRevision_ = 0;
    uint8_t csafeGoInUseRetriesRemaining_ = 0;
    uint32_t csafeNextGoInUseTxMs_ = 0;

    RampTestTracker rampTestTracker_;
    InclineCommissioningTracker inclineTracker_;
    SpeedLearningTracker speedLearningTracker_;
    DeadTimeTracker deadTimeTracker_;

    bool initialized_ = false;
    uint32_t lastAuthoritativeTimestampMs_ = 0;
    uint32_t authorityLostSinceMs_ = 0; // 0 means "not currently in a lost-authority streak"
    static constexpr uint32_t kAuthorityLossWarningThresholdMs = 5000;
    uint32_t lostAuthorityCount_ = 0;
    bool authorityLostReported_ = false;
    bool connectionWarningActive_ = false;
    bool wasAuthoritative_ = false;

    ApplicationOrchestrator* orchestrator_ = nullptr;
    TaskHandle_t taskHandle_ = nullptr;
    SemaphoreHandle_t exitSem_ = nullptr;
    std::atomic<bool> stopRequested_{false};
    std::atomic<bool> taskRunning_{false};

    uint32_t loopCount_ = 0;
    uint32_t deadlineMissCount_ = 0;
    uint32_t overrunCount_ = 0;

    // Last observed physical macro-button (published cross-core under snapshotMux_)
    mutable portMUX_TYPE physicalButtonMux_ = portMUX_INITIALIZER_UNLOCKED;
    const char* lastPhysicalButtonName_ = nullptr;
    const char* lastPhysicalButtonAction_ = nullptr;
    uint32_t lastPhysicalButtonTimestampMs_ = 0;
    uint32_t lastPhysicalButtonDurationMs_ = 0;
    uint32_t physicalButtonCount_ = 0;

public:
    void getLastPhysicalButton(const char*& name, const char*& action,
                               uint32_t& tsMs, uint32_t& durMs, uint32_t& count) const {
        portENTER_CRITICAL(&physicalButtonMux_);
        name   = lastPhysicalButtonName_;
        action = lastPhysicalButtonAction_;
        tsMs   = lastPhysicalButtonTimestampMs_;
        durMs  = lastPhysicalButtonDurationMs_;
        count  = physicalButtonCount_;
        portEXIT_CRITICAL(&physicalButtonMux_);
    }
};

} // namespace stridecontrol

