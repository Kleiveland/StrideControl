#pragma once

#include <cstdint>
#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <freertos/queue.h>

#include "ControlCommand.h"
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

    bool isConnectionWarningActive() const { return connectionWarningActive_; }
    bool isEmergencyStopActive() const { return console_.isEmergencyStopActive(); }

    static const char* version();

    // Command Staging Producer Interface
    static constexpr size_t kCommandQueueDepth = 16;
    bool stageCommand(const ControlCommand& cmd) override {
        if (!commandQueue_) return false;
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
    static constexpr uint32_t kSpeedChatterGapMs = 160;         // Chatter gaps observed when holding Speed+/- (20-130 ms)
    static constexpr uint32_t kSpeedBurstWindowMs = 1000;       // Detect chattering T610 speed hold
    static constexpr uint8_t  kSpeedBurstThreshold = 3;         // >= 3 presses in 1.0 s -> Settling sync
    static constexpr uint32_t kInclineChatterGapMs = 100;       // Only tight <100 ms gaps count as hold-chatter (taps are >=120 ms)
    static constexpr uint32_t kMaxHoldDurationMs = 15000;       // Watchdog if Released is lost
    static constexpr uint32_t kSpeedSettlingDelayMs = 1500;     // Wait for T610 motor dead-time before stability window
    static constexpr uint32_t kSpeedSettlingWindowMs = 1400;    // Must stay flat for 1.4 s (rejects slow ramp)
    static constexpr float    kSpeedSettlingSpreadKmh = 0.15f;  // Max allowed p-p spread in flat window
    static constexpr uint32_t kSpeedSettlingTimeoutMs = 15000;  // Watchdog if belt never stabilizes
    static constexpr uint32_t kSpeedVerifyDelayMs = 2500;       // Closed-loop check after Completed speed command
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
            settlingStartedMs = 0;
            stabilityWindowActive = false;
            stabilityWindowStartMs = 0;
            stabilityMinVal = 0.0f;
            stabilityMaxVal = 0.0f;
            suppressShortStep = false;
        }
    };

    struct SpeedVerifyState {
        bool active = false;
        bool retried = false;
        uint32_t lastTrustRev = 0;
        uint32_t completedMs = 0;
        float targetKmh = 0.0f;
        float startMeasuredKmh = 0.0f;

        void clear() { active = false; }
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

