#pragma once

#include <cstdint>
#include <cstddef>
#include "../ApplicationSnapshot/ApplicationSnapshot.h"
#include "../WorkoutEngine/WorkoutExecutionTypes.h"
#include "../SettingsService/SettingsServiceTypes.h"
#include "WorkoutSessionTypes.h"

namespace stridecontrol {

/**
 * @brief Deterministic, non-allocating workout and interval runtime execution engine.
 *
 * Consumes an immutable ExpandedWorkout (owned with persistent lifetime by WorkoutEngine)
 * and executes the workout state machine against monotonic time and authoritative
 * RunnerDynamics distance.
 *
 * Produces command intents for speed and incline targets without direct hardware dispatch.
 * WorkoutSession never requests physical treadmill stops (physical stop is console-only).
 */
class WorkoutSession {
public:
    WorkoutSession() = default;
    ~WorkoutSession() = default;

    WorkoutSession(const WorkoutSession&) = delete;
    WorkoutSession& operator=(const WorkoutSession&) = delete;

    bool begin(const WorkoutSessionConfig& config = WorkoutSessionConfig{});
    void end();

    /**
     * @brief Arm a workout session from an immutable ExpandedWorkout reference.
     * @note The caller must ensure the ExpandedWorkout pointer points to the persistent
     *       ExpandedWorkout member owned by WorkoutEngine.
     */
    bool armWorkout(const ExpandedWorkout* workout, uint32_t nowMs, uint8_t userId = 0);
    bool startFreeRun(uint32_t nowMs, uint8_t userId);
    void setDesiredGuiMode(uint8_t userId, bool isManual, uint32_t nowMs);

    void update(
        const ApplicationSnapshot& applicationSnapshot,
        uint32_t nowMs
    );

    bool suspend(uint32_t nowMs);
    bool resume(uint32_t nowMs);

    // Stop hierarchy handlers
    void registerPhysicalStop(uint32_t nowMs);
    void registerDirectResetStop(uint32_t nowMs);
    bool dismissContinuationWindow();
    void registerEmergencyStop(uint32_t nowMs);
    void registerEmergencyStopCleared();

    // Speed & incline adjustment handlers
    void reportWorkSpeedAdjustment(float actualSpeedKmh);
    void reportStepInclineAdjustment(float actualInclinePct);
    void acceptSpeedAdjustmentShift();
    void rejectSpeedAdjustmentShift();

    bool cutDrag(uint32_t nowMs);
    bool extendRest(uint32_t extensionSeconds = 30);
    bool extendCooldown(uint32_t extensionSeconds = 120);
    bool continueAsManual(uint32_t nowMs);
    bool skipToNextDrag(uint32_t nowMs);
    bool cancelRamp();
    bool isRampCancelable() const {
        return userSkipActive_ && (snapshot_.state == WorkoutSessionState::Running) && (stepElapsedMs_ < savedTargetDurationMs_);
    }
    bool hasUpcomingDragStep() const;
    bool advanceToNextStep(uint32_t nowMs);
    bool abortSession(uint32_t nowMs);
    bool finalizeSession(uint32_t nowMs);
    void selectUser(uint8_t userId);

    WorkoutSessionSnapshot getSnapshot() const;
    WorkoutCommandIntent getPendingCommandIntent() const;
    void clearPendingCommandIntent();

    bool isActive() const;
    bool isSuspended() const;
    uint32_t getSessionGeneration() const { return sessionGeneration_; }
    uint8_t getPreFireTargetStepIndex() const { return preFireTargetStepIndex_; }
    bool isPreFireActive() const { return snapshot_.rampPreFireActive; }
    uint8_t getCurrentStepIndex() const { return snapshot_.currentStepIndex; }
    const WorkoutSessionConfig& getConfig() const { return config_; }

    static constexpr uint16_t kFreeRunWorkoutId = 65535;
    static constexpr float kSpeedZoneBoundsKmh[4] = {0.8f, 6.0f, 14.0f, 20.0f}; // 3 zones: [0]-[1], [1]-[2], [2]-[3]
    static const char* version();

private:
    void startStep(uint8_t stepIndex, uint32_t nowMs, double currentRunnerDistanceKm);
    void advanceStep(uint32_t nowMs, double currentRunnerDistanceKm);
    void emitStepCommandIntent(const ExpandedStep& step, bool forceReissue = false);
    void recordSpeedSample(float currentSpeedKmh, uint32_t nowMs);
    void finalizeActiveStepProfile();
    void finalizeManualProfile();

    WorkoutSessionConfig config_{};
    const ExpandedWorkout* workout_ = nullptr;
    WorkoutSessionSnapshot snapshot_{};
    WorkoutCommandIntent pendingIntent_{};

    uint8_t activeUserId_ = 0;
    bool hasActiveUser_ = false;

    bool initialized_ = false;
    uint32_t sessionGeneration_ = 0;
    uint32_t intentSequence_ = 0;
    uint32_t lastUpdateTimestampMs_ = 0;

    // Step state tracking
    uint32_t stepStartTimestampMs_ = 0;
    uint32_t stepElapsedMs_ = 0;
    uint32_t runtimeStepTargetDurationMs_ = 0;
    double distanceAtStepEntryKm_ = 0.0;
    double stepElapsedValidatedDistanceKm_ = 0.0;
    double lastRunnerDistanceKm_ = -1.0;

    // Total workout metrics
    uint32_t totalElapsedTimeMs_ = 0;
    uint32_t activeRunningTimeMs_ = 0;
    double totalValidatedDistanceKm_ = 0.0;
    double totalElevationMeters_ = 0.0;
    uint32_t heartRateSampleSum_ = 0;
    uint32_t heartRateSampleCount_ = 0;
    uint8_t heartRateMaxBpm_ = 0;
    float maxSpeedKmh_ = 0.0f;
    bool heartRateEverValid_ = false;

    // Runtime modifiers
    uint8_t partialDragCount_ = 0;
    bool isPartialDragCurrent_ = false;
    bool isRestExtendedCurrent_ = false;
    uint32_t restExtensionSecondsTotal_ = 0;

    // Stop hierarchy tracking
    uint8_t physicalStopCount_ = 0;
    uint32_t continuationWindowStartedMs_ = 0;
    bool isEmergencyStopped_ = false;
    bool wasEmergencyStopped_ = false;
    bool eStopRestartPending_ = false;
    bool awaitingRestartSpeed_ = false;
    uint32_t restartSpeedWaitStartMs_ = 0;
    static constexpr uint32_t kRestartSpeedWaitTimeoutMs = 25000;

    // Remaining-drag speed adjustment
    bool pendingShiftPrompt_ = false;
    float netWorkSpeedDeltaKmh_ = 0.0f;
    float speedAdjustmentShiftAppliedKmh_ = 0.0f;
    uint16_t speedAdjustmentShiftSegmentId_ = UINT16_MAX; // Sentinel: no segment tracked yet
    uint8_t preFireTargetStepIndex_ = UINT8_MAX; // Sentinel: no pre-fire pending
    bool preFireSent_ = false;
    uint32_t preFireLeadMs_ = 0; // Calculated per-transition, not fixed
    uint32_t preFireReissueNotBeforeMs_ = 0;
    uint8_t preFireReissueCount_ = 0;
    bool preFireUserAdjustedDown_ = false;
    uint8_t arrivalGateReissueCount_ = 0;
    uint32_t lastArrivalGateReissueMs_ = 0;
    bool userSkipActive_ = false;
    uint32_t savedTargetDurationMs_ = 0;
    static constexpr float kArrivalSpeedToleranceKmh = 0.5f;
    static constexpr float kArrivalInclineTolerancePct = 0.5f;
    static constexpr uint32_t kArrivalTimeoutMs = 45000; // Safety net only (covers full 6->16 ramp + margin); runner can press stop
    static constexpr bool kArrivalGateEnabled = true;
    static constexpr float kInclineMsPerPct = 3233.0f; // (49000+48000)/2/15, from DESIGN_GUIDE.md's measured full-range incline travel

    uint32_t estimateSpeedRampMs(float fromKmh, float toKmh) const;
    void restoreNaturalPreFireTarget();

    uint32_t actualStepDurationsMs_[MAX_EXPANDED_WORKOUT_STEPS] = {};
    bool hasPriorStep_ = false; // False only before the very first step of a fresh session
    uint32_t speedAdjustmentPromptExpiresMs_ = 0;

    // Intent latching & de-duplication
    bool acknowledgedHasSpeed_ = false;
    float acknowledgedSpeedTargetKmh_ = 0.0f;
    bool acknowledgedHasIncline_ = false;
    float acknowledgedInclineTargetPct_ = 0.0f;
    bool restartReissuePending_ = false;
    uint32_t lastHandledAbortedRequestId_ = 0;

    // Temporary per-step runtime overrides (preserved across 1x/2x Stop & E-Stop, cleared on step advance)
    bool hasRuntimeSpeedOverride_ = false;
    float runtimeSpeedOverrideKmh_ = 0.0f;
    bool hasRuntimeInclineOverride_ = false;
    float runtimeInclineOverridePct_ = 0.0f;

    // Low-speed sensor debounce
    bool lowSpeedDebounceActive_ = false;
    uint32_t lowSpeedStartMs_ = 0;

    // CompletionPending stopped-belt auto-finalize timer (60 s)
    uint32_t completionStoppedSinceMs_ = 0;
    static constexpr uint32_t kCompletionAutoFinalizeStoppedMs = 60000;

    // Distance overshoot rollover
    double distanceOvershootCarryKm_ = 0.0;

    // Manual "free run" support
    ExpandedWorkout freeRunWorkout_{};
    bool beltHasStoppedSinceSuspend_ = false;
    bool csafeLeftInUseSinceSuspend_ = false;
    bool beltSeenMovingSinceStart_ = false;
    bool autoSuspendedOnLowSpeed_ = false;
    bool quickStartCountdownGuardActive_ = false;
    uint32_t quickStartCountdownGuardStartMs_ = 0;
    CsafeMachineState lastCsafeQualifiedState_ = CsafeMachineState::Unknown;
    static constexpr uint32_t kQuickStartCountdownGuardMs = 4500;
    uint8_t desiredGuiUserId_ = 0;
    bool desiredGuiIsManual_ = false;
    static constexpr uint32_t kFreeRunDurationSeconds = 36000; // 10 hours - effectively indefinite

    // Speed profile buffers & sampling
    uint8_t activeStepSpeedProfile_[SPEED_PROFILE_SAMPLES_PER_STEP] = {};
    uint8_t completedStepProfiles_[MAX_COMPLETED_STEP_PROFILES][SPEED_PROFILE_SAMPLES_PER_STEP] = {};
    uint8_t completedStepProfilesCount_ = 0;
    bool hasManualPrefix_ = false;
    uint32_t manualDurationMs_ = 0;
    uint8_t manualSpeedProfile_[SPEED_PROFILE_SAMPLES_PER_STEP] = {};
    uint32_t manualSlotDurationMs_ = 1000; // 1s initial slot duration, doubles dyadically on overflow
    uint32_t lastSpeedSampleTimestampMs_ = 0;
    uint8_t lastRecordedBin_ = 0;
};

} // namespace stridecontrol


