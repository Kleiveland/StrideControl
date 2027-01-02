#include "WorkoutSession.h"
#include "../SettingsService/SettingsService.h"
#include "../DiagnosticsLog/DiagnosticsLog.h"
#include <cmath>
#include <algorithm>
#include <cstring>

namespace stridecontrol {

constexpr float WorkoutSession::kSpeedZoneBoundsKmh[4];

const char* workoutSessionStateName(WorkoutSessionState state) {
    switch (state) {
        case WorkoutSessionState::Uninitialized: return "Uninitialized";
        case WorkoutSessionState::Idle: return "Idle";
        case WorkoutSessionState::Armed: return "Armed";
        case WorkoutSessionState::Running: return "Running";
        case WorkoutSessionState::Suspended: return "Suspended";
        case WorkoutSessionState::CompletionPending: return "CompletionPending";
        case WorkoutSessionState::Completed: return "Completed";
        case WorkoutSessionState::Aborted: return "Aborted";
        default: return "Unknown";
    }
}

bool WorkoutSession::begin(const WorkoutSessionConfig& config) {
    config_ = config;
    initialized_ = true;
    workout_ = nullptr;

    snapshot_ = WorkoutSessionSnapshot{};
    snapshot_.state = WorkoutSessionState::Idle;
    snapshot_.initialized = true;

    pendingIntent_ = WorkoutCommandIntent{};

    lastUpdateTimestampMs_ = 0;
    totalElapsedTimeMs_ = 0;
    activeRunningTimeMs_ = 0;
    totalValidatedDistanceKm_ = 0.0;
    totalElevationMeters_ = 0.0;
    heartRateSampleSum_ = 0;
    heartRateSampleCount_ = 0;
    heartRateMaxBpm_ = 0;
    maxSpeedKmh_ = 0.0f;
    heartRateEverValid_ = false;
    stepElapsedMs_ = 0;
    stepElapsedValidatedDistanceKm_ = 0.0;
    runtimeStepTargetDurationMs_ = 0;
    distanceAtStepEntryKm_ = 0.0;
    lastRunnerDistanceKm_ = -1.0;
    partialDragCount_ = 0;
    isPartialDragCurrent_ = false;
    isRestExtendedCurrent_ = false;
    restExtensionSecondsTotal_ = 0;

    physicalStopCount_ = 0;
    continuationWindowStartedMs_ = 0;
    isEmergencyStopped_ = false;
    eStopRestartPending_ = false;
    awaitingRestartSpeed_ = false;
    snapshot_.awaitingRestartSpeed = false;
    restartSpeedWaitStartMs_ = 0;

    pendingShiftPrompt_ = false;
    netWorkSpeedDeltaKmh_ = 0.0f;
    speedAdjustmentShiftAppliedKmh_ = 0.0f;
    speedAdjustmentShiftSegmentId_ = UINT16_MAX;
    hasPriorStep_ = false;
    speedAdjustmentPromptExpiresMs_ = 0;
    preFireTargetStepIndex_ = UINT8_MAX;
    preFireSent_ = false;
    preFireLeadMs_ = 0;

    acknowledgedHasSpeed_ = false;
    acknowledgedSpeedTargetKmh_ = 0.0f;
    acknowledgedHasIncline_ = false;
    acknowledgedInclineTargetPct_ = 0.0f;
    hasRuntimeSpeedOverride_ = false;
    runtimeSpeedOverrideKmh_ = 0.0f;
    hasRuntimeInclineOverride_ = false;
    runtimeInclineOverridePct_ = 0.0f;
    restartReissuePending_ = false;
    lastHandledAbortedRequestId_ = 0;
    lowSpeedDebounceActive_ = false;
    lowSpeedStartMs_ = 0;
    distanceOvershootCarryKm_ = 0.0;

    beltHasStoppedSinceSuspend_ = false;
    csafeLeftInUseSinceSuspend_ = false;
    beltSeenMovingSinceStart_ = false;
    autoSuspendedOnLowSpeed_ = false;
    quickStartCountdownGuardActive_ = false;
    quickStartCountdownGuardStartMs_ = 0;
    lastCsafeQualifiedState_ = CsafeMachineState::Unknown;
    desiredGuiUserId_ = 0;
    desiredGuiIsManual_ = false;
    sessionGeneration_ = 0;
    intentSequence_ = 0;

    // Populate persistent synthetic 1-step workout for Manual mode
    freeRunWorkout_ = ExpandedWorkout{};
    freeRunWorkout_.workoutId = kFreeRunWorkoutId;
    freeRunWorkout_.totalEstimatedDurationSeconds = kFreeRunDurationSeconds;
    strncpy(freeRunWorkout_.workoutName, "Manual Run", sizeof(freeRunWorkout_.workoutName) - 1);
    freeRunWorkout_.totalSteps = 1;

    ExpandedStep step{};
    step.stepIndex = 0;
    step.role = StepRole::WORK;
    step.speedMode = SpeedMode::FREE;
    step.targetSpeedKmh = 0.0f;
    step.setIncline = false;
    step.targetInclinePct = 0;
    step.durationType = DurationType::TIME_SECONDS;
    step.durationValue = kFreeRunDurationSeconds;
    step.repNumber = 1;
    step.totalRepsInGroup = 1;
    freeRunWorkout_.steps[0] = step;

    return true;
}

void WorkoutSession::end() {
    initialized_ = false;
    workout_ = nullptr;
    snapshot_ = WorkoutSessionSnapshot{};
    snapshot_.state = WorkoutSessionState::Uninitialized;
    pendingIntent_ = WorkoutCommandIntent{};
    beltHasStoppedSinceSuspend_ = false;
    csafeLeftInUseSinceSuspend_ = false;
    beltSeenMovingSinceStart_ = false;
    autoSuspendedOnLowSpeed_ = false;
    quickStartCountdownGuardActive_ = false;
    quickStartCountdownGuardStartMs_ = 0;
    lastCsafeQualifiedState_ = CsafeMachineState::Unknown;
    desiredGuiUserId_ = 0;
    desiredGuiIsManual_ = false;
}

bool WorkoutSession::armWorkout(const ExpandedWorkout* workout, uint32_t nowMs, uint8_t userId) {
    if (!initialized_ || workout == nullptr || workout->totalSteps == 0) {
        return false;
    }

    workout_ = workout;

    const bool transitioningFromManual = (snapshot_.state == WorkoutSessionState::Running ||
                                          snapshot_.state == WorkoutSessionState::Suspended) &&
                                         (snapshot_.workoutId == kFreeRunWorkoutId);

    const bool rearmingKeepingManual =
        (snapshot_.state == WorkoutSessionState::Armed) && hasManualPrefix_ &&
        (userId == 0 || snapshot_.armedUserId == 0 || snapshot_.armedUserId == userId);

    if (transitioningFromManual) {
        finalizeManualProfile();
    } else if (rearmingKeepingManual) {
        // Keep the frozen manual prefix
    } else {
        hasManualPrefix_ = false;
        manualDurationMs_ = 0;
        memset(manualSpeedProfile_, 0, sizeof(manualSpeedProfile_));
    }
    completedStepProfilesCount_ = 0;
    memset(completedStepProfiles_, 0, sizeof(completedStepProfiles_));
    memset(activeStepSpeedProfile_, 0, sizeof(activeStepSpeedProfile_));
    lastSpeedSampleTimestampMs_ = nowMs;
    lastRecordedBin_ = 0;

    snapshot_ = WorkoutSessionSnapshot{};
    snapshot_.hasManualPrefix = hasManualPrefix_;
    snapshot_.manualDurationMs = manualDurationMs_;
    memcpy(snapshot_.manualSpeedProfile, manualSpeedProfile_, sizeof(snapshot_.manualSpeedProfile));
    snapshot_.completedStepProfilesCount = 0;
    snapshot_.state = WorkoutSessionState::Armed;
    snapshot_.initialized = true;
    snapshot_.active = true;
    snapshot_.suspended = false;
    snapshot_.completionPending = false;
    snapshot_.workoutId = workout->workoutId;
    snapshot_.armedUserId = userId;
    snapshot_.sessionGeneration = ++sessionGeneration_;
    intentSequence_ = 0;
    snapshot_.currentStepIndex = 0;
    snapshot_.totalStepCount = workout->totalSteps;
    snapshot_.currentStep = workout->steps[0];
    snapshot_.currentRole = workout->steps[0].role;
    snapshot_.currentRep = workout->steps[0].repNumber;
    snapshot_.totalRepsInGroup = workout->steps[0].totalRepsInGroup;

    totalElapsedTimeMs_ = 0;
    activeRunningTimeMs_ = 0;
    totalValidatedDistanceKm_ = 0.0;
    totalElevationMeters_ = 0.0;
    heartRateSampleSum_ = 0;
    heartRateSampleCount_ = 0;
    heartRateMaxBpm_ = 0;
    maxSpeedKmh_ = 0.0f;
    heartRateEverValid_ = false;
    stepElapsedMs_ = 0;
    stepElapsedValidatedDistanceKm_ = 0.0;
    distanceAtStepEntryKm_ = 0.0;
    lastRunnerDistanceKm_ = -1.0;
    partialDragCount_ = 0;
    isPartialDragCurrent_ = false;
    isRestExtendedCurrent_ = false;
    restExtensionSecondsTotal_ = 0;

    physicalStopCount_ = 0;
    continuationWindowStartedMs_ = 0;
    isEmergencyStopped_ = false;
    wasEmergencyStopped_ = false;
    snapshot_.wasEmergencyStopped = false;
    eStopRestartPending_ = false;
    awaitingRestartSpeed_ = false;
    snapshot_.awaitingRestartSpeed = false;
    restartSpeedWaitStartMs_ = 0;
    beltHasStoppedSinceSuspend_ = false;
    csafeLeftInUseSinceSuspend_ = false;
    beltSeenMovingSinceStart_ = false;
    autoSuspendedOnLowSpeed_ = false;
    quickStartCountdownGuardActive_ = false;
    quickStartCountdownGuardStartMs_ = 0;
    lastCsafeQualifiedState_ = CsafeMachineState::Unknown;

    pendingShiftPrompt_ = false;
    netWorkSpeedDeltaKmh_ = 0.0f;
    speedAdjustmentShiftAppliedKmh_ = 0.0f;
    speedAdjustmentShiftSegmentId_ = UINT16_MAX;
    hasPriorStep_ = false;
    speedAdjustmentPromptExpiresMs_ = 0;

    acknowledgedHasSpeed_ = false;
    acknowledgedSpeedTargetKmh_ = 0.0f;
    acknowledgedHasIncline_ = false;
    acknowledgedInclineTargetPct_ = 0.0f;
    hasRuntimeSpeedOverride_ = false;
    runtimeSpeedOverrideKmh_ = 0.0f;
    hasRuntimeInclineOverride_ = false;
    runtimeInclineOverridePct_ = 0.0f;
    restartReissuePending_ = false;
    lastHandledAbortedRequestId_ = 0;
    preFireTargetStepIndex_ = UINT8_MAX;
    preFireSent_ = false;
    preFireLeadMs_ = 0;
    lowSpeedDebounceActive_ = false;
    lowSpeedStartMs_ = 0;
    distanceOvershootCarryKm_ = 0.0;

    snapshot_.totalElapsedTimeMs = 0;
    snapshot_.activeRunningTimeMs = 0;
    snapshot_.totalValidatedDistanceKm = 0.0;
    snapshot_.stepElapsedMs = 0;
    snapshot_.stepRemainingMs = (workout->steps[0].durationType == DurationType::TIME_SECONDS)
        ? (workout->steps[0].durationValue * 1000U)
        : 0U;
    snapshot_.stepElapsedValidatedDistanceKm = 0.0;
    snapshot_.stepProgressFraction = 0.0f;
    snapshot_.stepRemainingFraction = 1.0f;

    snapshot_.snapshotTimestampMs = nowMs;
    lastUpdateTimestampMs_ = nowMs;

    pendingIntent_ = WorkoutCommandIntent{};

    return true;
}

bool WorkoutSession::startFreeRun(uint32_t nowMs, uint8_t userId) {
    if (!initialized_) {
        return false;
    }

    const bool continuingPausedSession =
        (snapshot_.state == WorkoutSessionState::Suspended) &&
        (snapshot_.armedUserId == userId);

    const double preservedLastRunnerDistanceKm = lastRunnerDistanceKm_;

    workout_ = &freeRunWorkout_;

    if (continuingPausedSession) {
        // Same user resuming into Manual: preserve all accumulated totals. Only clear
        // stop/continuation bookkeeping, exactly as a normal resume() would.
        physicalStopCount_ = 0;
        continuationWindowStartedMs_ = 0;
        isEmergencyStopped_ = false;
        wasEmergencyStopped_ = false;
        snapshot_.wasEmergencyStopped = false;
        eStopRestartPending_ = false;
    awaitingRestartSpeed_ = false;
    snapshot_.awaitingRestartSpeed = false;
    restartSpeedWaitStartMs_ = 0;
        restartReissuePending_ = false;
        lowSpeedDebounceActive_ = false;
        snapshot_.physicalStopCount = 0;
        snapshot_.continuationWindowActive = false;
        snapshot_.continuationWindowRemainingMs = 0;
        snapshot_.isEmergencyStopped = false;
        clearPendingCommandIntent();
        lastRunnerDistanceKm_ = preservedLastRunnerDistanceKm;
    } else {
        // Fresh start (from Idle, or a different user than the one who paused) - full reset,
        // mirroring armWorkout()'s reset block exactly.
        snapshot_ = WorkoutSessionSnapshot{};
        hasManualPrefix_ = false;
        manualDurationMs_ = 0;
        manualSlotDurationMs_ = 1000;
        lastSpeedSampleTimestampMs_ = nowMs;
        lastRecordedBin_ = 0;
        memset(manualSpeedProfile_, 0, sizeof(manualSpeedProfile_));
        completedStepProfilesCount_ = 0;
        memset(completedStepProfiles_, 0, sizeof(completedStepProfiles_));
        memset(activeStepSpeedProfile_, 0, sizeof(activeStepSpeedProfile_));
        snapshot_.sessionGeneration = ++sessionGeneration_;
        intentSequence_ = 0;
        totalElapsedTimeMs_ = 0;
        activeRunningTimeMs_ = 0;
        totalValidatedDistanceKm_ = 0.0;
        totalElevationMeters_ = 0.0;
        heartRateSampleSum_ = 0;
        heartRateSampleCount_ = 0;
        heartRateMaxBpm_ = 0;
        maxSpeedKmh_ = 0.0f;
        heartRateEverValid_ = false;
        stepElapsedMs_ = 0;
        stepElapsedValidatedDistanceKm_ = 0.0;
        distanceAtStepEntryKm_ = 0.0;
        lastRunnerDistanceKm_ = -1.0;
        partialDragCount_ = 0;
        isPartialDragCurrent_ = false;
        isRestExtendedCurrent_ = false;
        restExtensionSecondsTotal_ = 0;
        physicalStopCount_ = 0;
        continuationWindowStartedMs_ = 0;
        isEmergencyStopped_ = false;
        wasEmergencyStopped_ = false;
        snapshot_.wasEmergencyStopped = false;
        eStopRestartPending_ = false;
    awaitingRestartSpeed_ = false;
    snapshot_.awaitingRestartSpeed = false;
    restartSpeedWaitStartMs_ = 0;
        pendingShiftPrompt_ = false;
        netWorkSpeedDeltaKmh_ = 0.0f;
        speedAdjustmentShiftAppliedKmh_ = 0.0f;
        speedAdjustmentShiftSegmentId_ = UINT16_MAX;
        hasPriorStep_ = false;
        speedAdjustmentPromptExpiresMs_ = 0;
        acknowledgedHasSpeed_ = false;
        acknowledgedSpeedTargetKmh_ = 0.0f;
        acknowledgedHasIncline_ = false;
        acknowledgedInclineTargetPct_ = 0.0f;
        hasRuntimeSpeedOverride_ = false;
        runtimeSpeedOverrideKmh_ = 0.0f;
        hasRuntimeInclineOverride_ = false;
        runtimeInclineOverridePct_ = 0.0f;
        restartReissuePending_ = false;
        lastHandledAbortedRequestId_ = 0;
        preFireTargetStepIndex_ = UINT8_MAX;
        preFireSent_ = false;
        preFireLeadMs_ = 0;
        lowSpeedDebounceActive_ = false;
        lowSpeedStartMs_ = 0;
        distanceOvershootCarryKm_ = 0.0;
    }

    beltHasStoppedSinceSuspend_ = false;
    csafeLeftInUseSinceSuspend_ = false;
    beltSeenMovingSinceStart_ = false;
    autoSuspendedOnLowSpeed_ = false;
    quickStartCountdownGuardActive_ = false;
    quickStartCountdownGuardStartMs_ = 0;
    lastCsafeQualifiedState_ = CsafeMachineState::Unknown;

    snapshot_.armedUserId = userId;
    snapshot_.sessionGeneration = sessionGeneration_;
    snapshot_.state = WorkoutSessionState::Running;
    snapshot_.initialized = true;
    snapshot_.active = true;
    snapshot_.suspended = false;
    snapshot_.completionPending = false;
    snapshot_.workoutId = freeRunWorkout_.workoutId;
    snapshot_.totalStepCount = freeRunWorkout_.totalSteps;
    snapshot_.freshSessionStarted = !continuingPausedSession;

    const double distanceForStepStart = (lastRunnerDistanceKm_ >= 0.0) ? lastRunnerDistanceKm_ : 0.0;
    startStep(0, nowMs, distanceForStepStart);

    return true;
}

void WorkoutSession::setDesiredGuiMode(uint8_t userId, bool isManual, uint32_t nowMs) {
    (void)nowMs;
    desiredGuiUserId_ = userId;
    desiredGuiIsManual_ = isManual;

    // If the user explicitly chose Manual mode while a structured workout is Armed (but
    // never actually started), cancel it - otherwise the Armed state persists and the view
    // sync logic keeps forcing the user back to the interval screen. Falls through to the
    // existing Aborted -> Idle reset immediately below.
    if (isManual && snapshot_.state == WorkoutSessionState::Armed) {
        abortSession(nowMs);
    }

    // If an existing session was completed or aborted, leaving the summary screen must
    // always transition the session back to Idle, regardless of manual or interval mode.
    if (snapshot_.state == WorkoutSessionState::Completed ||
        snapshot_.state == WorkoutSessionState::Aborted) {
        workout_ = nullptr;
        snapshot_ = WorkoutSessionSnapshot{};
        snapshot_.state = WorkoutSessionState::Idle;
        snapshot_.initialized = true;
        pendingIntent_ = WorkoutCommandIntent{};
        stepElapsedMs_ = 0;
        runtimeStepTargetDurationMs_ = 0;
        distanceAtStepEntryKm_ = 0.0;
        stepElapsedValidatedDistanceKm_ = 0.0;
        totalElapsedTimeMs_ = 0;
        activeRunningTimeMs_ = 0;
        totalValidatedDistanceKm_ = 0.0;
        totalElevationMeters_ = 0.0;
        physicalStopCount_ = 0;
        continuationWindowStartedMs_ = 0;
        isEmergencyStopped_ = false;
        eStopRestartPending_ = false;
    awaitingRestartSpeed_ = false;
    snapshot_.awaitingRestartSpeed = false;
    restartSpeedWaitStartMs_ = 0;
        pendingShiftPrompt_ = false;
        netWorkSpeedDeltaKmh_ = 0.0f;
        speedAdjustmentShiftAppliedKmh_ = 0.0f;
        speedAdjustmentShiftSegmentId_ = UINT16_MAX;
        hasPriorStep_ = false;
        speedAdjustmentPromptExpiresMs_ = 0;
        hasRuntimeSpeedOverride_ = false;
        runtimeSpeedOverrideKmh_ = 0.0f;
        hasRuntimeInclineOverride_ = false;
        runtimeInclineOverridePct_ = 0.0f;
        preFireTargetStepIndex_ = UINT8_MAX;
        preFireSent_ = false;
        preFireLeadMs_ = 0;
        beltHasStoppedSinceSuspend_ = false;
    }
}

void WorkoutSession::startStep(uint8_t stepIndex, uint32_t nowMs, double currentRunnerDistanceKm) {
    if (workout_ == nullptr || stepIndex >= workout_->totalSteps) {
        snapshot_.state = WorkoutSessionState::Completed;
        snapshot_.active = false;
        snapshot_.completionPending = false;
        snapshot_.suspended = false;
        clearPendingCommandIntent();
        return;
    }

    // Force prompt closure if active when exiting REST
    if (snapshot_.speedAdjustmentPromptActive) {
        rejectSpeedAdjustmentShift();
    }

    if (hasPriorStep_ && snapshot_.currentStepIndex < MAX_EXPANDED_WORKOUT_STEPS) {
        actualStepDurationsMs_[snapshot_.currentStepIndex] = stepElapsedMs_;
        finalizeActiveStepProfile();
    }
    hasPriorStep_ = true;

    // Clear temporary per-step runtime overrides on step entry so they never leak to the next step.
    hasRuntimeSpeedOverride_ = false;
    runtimeSpeedOverrideKmh_ = 0.0f;
    hasRuntimeInclineOverride_ = false;
    runtimeInclineOverridePct_ = 0.0f;

    snapshot_.currentStepIndex = stepIndex;
    snapshot_.currentStep = workout_->steps[stepIndex];

    const float initSpd = (workout_->steps[stepIndex].targetSpeedKmh > 0.0f)
        ? workout_->steps[stepIndex].targetSpeedKmh
        : 1.0f;
    const uint8_t initSpdByte = static_cast<uint8_t>(constrain(static_cast<int>(roundf(initSpd * 10.0f)), 0, 255));
    for (size_t i = 0; i < SPEED_PROFILE_SAMPLES_PER_STEP; ++i) {
        activeStepSpeedProfile_[i] = initSpdByte;
    }
    memcpy(snapshot_.activeStepSpeedProfile, activeStepSpeedProfile_, sizeof(snapshot_.activeStepSpeedProfile));
    lastRecordedBin_ = 0;
    lastSpeedSampleTimestampMs_ = nowMs;

    if (workout_->steps[stepIndex].segmentId != speedAdjustmentShiftSegmentId_) {
        speedAdjustmentShiftAppliedKmh_ = 0.0f;
        speedAdjustmentShiftSegmentId_ = workout_->steps[stepIndex].segmentId;
        snapshot_.appliedWorkSpeedShiftKmh = 0.0f;
    }
    preFireSent_ = false;
    preFireReissueNotBeforeMs_ = 0;
    preFireReissueCount_ = 0;
    preFireUserAdjustedDown_ = false;
    arrivalGateReissueCount_ = 0;
    lastArrivalGateReissueMs_ = 0;
    awaitingRestartSpeed_ = false;
    snapshot_.awaitingRestartSpeed = false;
    restartSpeedWaitStartMs_ = 0;
    snapshot_.rampPreFireActive = false;
    snapshot_.rampPreFireTargetStepIndex = UINT8_MAX;
    snapshot_.rampPreFireSpeedChanging = false;
    snapshot_.rampPreFireInclineChanging = false;
    snapshot_.rampCancelable = false;
    userSkipActive_ = false;
    savedTargetDurationMs_ = 0;
    preFireLeadMs_ = 0;
    restoreNaturalPreFireTarget();
    snapshot_.currentRole = workout_->steps[stepIndex].role;
    snapshot_.currentRep = workout_->steps[stepIndex].repNumber;
    snapshot_.totalRepsInGroup = workout_->steps[stepIndex].totalRepsInGroup;

    stepStartTimestampMs_ = nowMs;
    stepElapsedMs_ = 0;
    isPartialDragCurrent_ = false;
    isRestExtendedCurrent_ = false;

    // Check speed adjustment prompt on entering a REST step
    if (snapshot_.currentRole == StepRole::REST && pendingShiftPrompt_) {
        snapshot_.speedAdjustmentPromptActive = true;
        snapshot_.suggestedSpeedDeltaKmh = netWorkSpeedDeltaKmh_;
        snapshot_.speedAdjustmentPromptExpiresMs = nowMs + config_.speedAdjustmentPromptDurationMs;
        speedAdjustmentPromptExpiresMs_ = snapshot_.speedAdjustmentPromptExpiresMs;
    } else if (snapshot_.currentRole != StepRole::REST) {
        snapshot_.speedAdjustmentPromptActive = false;
    }

    if (snapshot_.currentStep.durationType == DurationType::TIME_SECONDS) {
        runtimeStepTargetDurationMs_ = snapshot_.currentStep.durationValue * 1000;
        snapshot_.stepRemainingMs = runtimeStepTargetDurationMs_;
        snapshot_.stepRemainingValidatedDistanceKm = 0.0;
        distanceAtStepEntryKm_ = currentRunnerDistanceKm;
        snapshot_.stepElapsedValidatedDistanceKm = 0.0;
        snapshot_.stepElapsedMs = 0;
        snapshot_.stepProgressFraction = 0.0f;
        snapshot_.stepRemainingFraction = 1.0f;
    } else {
        runtimeStepTargetDurationMs_ = 0;
        snapshot_.stepRemainingMs = 0;
        double targetKm = static_cast<double>(snapshot_.currentStep.durationValue) / 1000.0;
        distanceAtStepEntryKm_ = currentRunnerDistanceKm - distanceOvershootCarryKm_;
        distanceOvershootCarryKm_ = 0.0;
        double initialElapsed = (currentRunnerDistanceKm >= distanceAtStepEntryKm_)
                                    ? (currentRunnerDistanceKm - distanceAtStepEntryKm_)
                                    : 0.0;
        snapshot_.stepElapsedValidatedDistanceKm = initialElapsed;
        snapshot_.stepRemainingValidatedDistanceKm = (initialElapsed < targetKm) ? (targetKm - initialElapsed) : 0.0;
        snapshot_.stepElapsedMs = 0;
        snapshot_.stepProgressFraction = (targetKm > 0.0) ? static_cast<float>(initialElapsed / targetKm) : 0.0f;
        if (snapshot_.stepProgressFraction > 1.0f) snapshot_.stepProgressFraction = 1.0f;
        snapshot_.stepRemainingFraction = 1.0f - snapshot_.stepProgressFraction;
    }

    emitStepCommandIntent(snapshot_.currentStep, false);
}

static constexpr uint32_t kMaxCommandEntryMs = 2000; // Worst-case time to key in a 2-digit
    // target + up to 5 tenths pulses via ConsoleInterface's Instant Speed + digit entry +
    // Enter + relay-pulse sequence, computed from actual timing constants (see design notes).

uint32_t WorkoutSession::estimateSpeedRampMs(float fromKmh, float toKmh) const {
    if (std::abs(toKmh - fromKmh) < 0.01f) return 0;
    const stridecontrol::RampCalibrationConfig cfg = stridecontrol::SettingsService::instance().getRampCalibrationConfig();
#if !defined(STRIDECONTROL_TESTBENCH)
    stridecontrol::RampCalibrationConfig safeCfg = cfg;
    if (safeCfg.source == stridecontrol::CalibrationSource::Simulated) {
        safeCfg = stridecontrol::RampCalibrationConfig{}; // Fall back to conservative factory defaults
    }
#else
    const stridecontrol::RampCalibrationConfig& safeCfg = cfg;
#endif
    const bool accelerating = toKmh > fromKmh;
    const float lo = std::min(fromKmh, toKmh);
    const float hi = std::max(fromKmh, toKmh);
    float totalMs = 0.0f;
    for (int zone = 0; zone < 3; ++zone) {
        const float zoneLo = kSpeedZoneBoundsKmh[zone];
        const float zoneHi = kSpeedZoneBoundsKmh[zone + 1];
        const float overlapLo = std::max(lo, zoneLo);
        const float overlapHi = std::min(hi, zoneHi);
        if (overlapHi > overlapLo) {
            const float spanKmh = overlapHi - overlapLo;
            const float rate = accelerating ? safeCfg.accelMsPerKmh[zone] : safeCfg.decelMsPerKmh[zone];
            totalMs += spanKmh * rate;
        }
    }
    totalMs += static_cast<float>(kMaxCommandEntryMs);
    totalMs *= safeCfg.loadMultiplier;
    return static_cast<uint32_t>(totalMs);
}

void WorkoutSession::emitStepCommandIntent(const ExpandedStep& step, bool forceReissue) {
    const bool isPreFireCandidate = (preFireTargetStepIndex_ != UINT8_MAX &&
                                     step.stepIndex == preFireTargetStepIndex_ &&
                                     step.stepIndex != snapshot_.currentStepIndex);

    bool shouldHaveSpeed = (step.speedMode == SpeedMode::FIXED);
    float effectiveSpeed = 0.0f;
    if (!isPreFireCandidate && hasRuntimeSpeedOverride_) {
        shouldHaveSpeed = true;
        effectiveSpeed = runtimeSpeedOverrideKmh_;
    } else if (shouldHaveSpeed) {
        effectiveSpeed = step.targetSpeedKmh;
        if (step.role == StepRole::WORK) {
            effectiveSpeed += speedAdjustmentShiftAppliedKmh_;
            if (effectiveSpeed < 0.8f) effectiveSpeed = 0.8f;
            if (effectiveSpeed > 25.0f) effectiveSpeed = 25.0f;
        }
    }

    if (forceReissue || (shouldHaveSpeed != acknowledgedHasSpeed_) ||
        (shouldHaveSpeed && std::abs(effectiveSpeed - acknowledgedSpeedTargetKmh_) >= 0.01f)) {
        pendingIntent_.hasSpeedTarget = shouldHaveSpeed;
        pendingIntent_.targetSpeedKmh = shouldHaveSpeed ? effectiveSpeed : 0.0f;
        acknowledgedHasSpeed_ = shouldHaveSpeed;
        acknowledgedSpeedTargetKmh_ = effectiveSpeed;
    }

    bool shouldHaveIncline = step.setIncline;
    float effectiveIncline = 0.0f;
    if (!isPreFireCandidate && hasRuntimeInclineOverride_) {
        shouldHaveIncline = true;
        effectiveIncline = runtimeInclineOverridePct_;
    } else if (shouldHaveIncline) {
        effectiveIncline = static_cast<float>(step.targetInclinePct);
    }
    effectiveIncline = std::round(effectiveIncline * 10.0f) / 10.0f;
    if (effectiveIncline < 0.0f) effectiveIncline = 0.0f;
    if (effectiveIncline > 15.0f) effectiveIncline = 15.0f;

    if (forceReissue || (shouldHaveIncline != acknowledgedHasIncline_) ||
        (shouldHaveIncline && std::abs(effectiveIncline - acknowledgedInclineTargetPct_) >= 0.05f)) {
        pendingIntent_.hasInclineTarget = shouldHaveIncline;
        pendingIntent_.targetInclinePct = effectiveIncline;
        acknowledgedHasIncline_ = shouldHaveIncline;
        acknowledgedInclineTargetPct_ = effectiveIncline;
    }

    snapshot_.hasSpeedTarget = shouldHaveSpeed;
    snapshot_.targetSpeedKmh = shouldHaveSpeed ? effectiveSpeed : 0.0f;
    snapshot_.hasInclineTarget = shouldHaveIncline;
    snapshot_.targetInclinePct = effectiveIncline;

    if (pendingIntent_.hasSpeedTarget || pendingIntent_.hasInclineTarget) {
        pendingIntent_.sessionGeneration = sessionGeneration_;
        pendingIntent_.intentSequence = ++intentSequence_;
        pendingIntent_.stepIndex = step.stepIndex;
        pendingIntent_.isPreFire = isPreFireCandidate;
        pendingIntent_.timestampMs = lastUpdateTimestampMs_;
    }
}

void WorkoutSession::advanceStep(uint32_t nowMs, double currentRunnerDistanceKm) {
    if (workout_ == nullptr) return;

    // Force prompt closure if active when exiting step
    if (snapshot_.speedAdjustmentPromptActive) {
        rejectSpeedAdjustmentShift();
    }

    if (snapshot_.currentStepIndex + 1 >= workout_->totalSteps) {
        if (hasPriorStep_ && snapshot_.currentStepIndex < MAX_EXPANDED_WORKOUT_STEPS) {
            actualStepDurationsMs_[snapshot_.currentStepIndex] = stepElapsedMs_;
            finalizeActiveStepProfile();
        }
        if (snapshot_.currentStep.role == StepRole::COOLDOWN) {
            // Nedjogg completion: enter CompletionPending, do NOT stop or auto-complete while moving
            snapshot_.state = WorkoutSessionState::CompletionPending;
            snapshot_.completionPending = true;
            completionStoppedSinceMs_ = 0;
            snapshot_.completionAutoFinalizeRemainingMs = 0;
            snapshot_.stepRemainingMs = 0;
            snapshot_.stepRemainingValidatedDistanceKm = 0.0;
            snapshot_.stepProgressFraction = 1.0f;
            snapshot_.stepRemainingFraction = 0.0f;
            return;
        } else {
            snapshot_.state = WorkoutSessionState::Completed;
            snapshot_.active = false;
            snapshot_.completionPending = false;
            snapshot_.suspended = false;
            clearPendingCommandIntent();
            return;
        }
    }

    startStep(snapshot_.currentStepIndex + 1, nowMs, currentRunnerDistanceKm);
}

void WorkoutSession::registerPhysicalStop(uint32_t nowMs) {
    if (!initialized_ || !snapshot_.active) {
        return;
    }
    physicalStopCount_++;
    snapshot_.physicalStopCount = physicalStopCount_;

    if (physicalStopCount_ == 1) {
        // 1x Stop: Suspends session (Pause)
        suspend(nowMs);
        continuationWindowStartedMs_ = 0;
        snapshot_.continuationWindowActive = false;
    } else if (physicalStopCount_ == 2) {
        // 2x Stop: Resets machine targets, preserves continuation window
        suspend(nowMs);
        clearPendingCommandIntent();
        restartReissuePending_ = true;
        continuationWindowStartedMs_ = nowMs;
        snapshot_.continuationWindowActive = true;
        snapshot_.continuationWindowRemainingMs = config_.continuationWindowDurationMs;
    } else if (physicalStopCount_ >= 3) {
        // 3x Stop: Finalizes workout and triggers summary
        finalizeSession(nowMs);
    }
}

void WorkoutSession::registerDirectResetStop(uint32_t nowMs) {
    if (!initialized_ || !snapshot_.active) {
        return;
    }
    if (physicalStopCount_ >= 2) {
        registerPhysicalStop(nowMs);
        return;
    }
    // Rapid double-Stop caused CSAFE to jump directly InUse -> Ready between polls.
    // Treat as full 2x Stop reset so resume() forces target reissue (not stuck at 1.0 km/h / 0%).
    physicalStopCount_ = 2;
    snapshot_.physicalStopCount = 2;
    suspend(nowMs);
    clearPendingCommandIntent();
    restartReissuePending_ = true;
    continuationWindowStartedMs_ = nowMs;
    snapshot_.continuationWindowActive = true;
    snapshot_.continuationWindowRemainingMs = config_.continuationWindowDurationMs;
}

bool WorkoutSession::dismissContinuationWindow() {
    if (!initialized_ || !snapshot_.continuationWindowActive) {
        return false;
    }
    continuationWindowStartedMs_ = 0;
    snapshot_.continuationWindowActive = false;
    snapshot_.continuationWindowRemainingMs = 0;
    // Match 1x Stop state in GUI and stop count, while keeping restartReissuePending_
    // so the next physical Quick Start still reissues the step's target speed/incline.
    if (physicalStopCount_ >= 2) {
        physicalStopCount_ = 1;
        snapshot_.physicalStopCount = 1;
    }
    return true;
}

void WorkoutSession::registerEmergencyStop(uint32_t nowMs) {
    isEmergencyStopped_ = true;
    wasEmergencyStopped_ = true;
    eStopRestartPending_ = true;
    restartReissuePending_ = true;
    snapshot_.isEmergencyStopped = true;
    snapshot_.wasEmergencyStopped = true;
    suspend(nowMs);
    clearPendingCommandIntent();
}

void WorkoutSession::registerEmergencyStopCleared() {
    isEmergencyStopped_ = false;
    snapshot_.isEmergencyStopped = false;
}

void WorkoutSession::reportWorkSpeedAdjustment(float actualSpeedKmh) {
    if (snapshot_.state != WorkoutSessionState::Running || !std::isfinite(actualSpeedKmh)) {
        return;
    }
    if (actualSpeedKmh > 0.0f) {
        const float prevSpeedKmh = snapshot_.targetSpeedKmh;
        float clamped = actualSpeedKmh;
        if (clamped < 0.8f) clamped = 0.8f;
        if (clamped > 25.0f) clamped = 25.0f;
        hasRuntimeSpeedOverride_ = true;
        runtimeSpeedOverrideKmh_ = clamped;
        acknowledgedHasSpeed_ = true;
        acknowledgedSpeedTargetKmh_ = clamped;
        snapshot_.hasSpeedTarget = true;
        snapshot_.targetSpeedKmh = clamped;
        // If user manually adjusted speed on the console after pre-fire already fired for an
        // upcoming WORK step, allow at most one re-pre-fire (with a 1.5 s debounce). Never
        // re-fire or re-issue via ArrivalGate if the user adjusted speed down after pre-fire.
        if ((preFireSent_ || preFireReissueNotBeforeMs_ != 0) &&
            snapshot_.currentStep.role != StepRole::WORK &&
            preFireTargetStepIndex_ != UINT8_MAX &&
            workout_ != nullptr &&
            preFireTargetStepIndex_ < workout_->totalSteps) {
            if (clamped < prevSpeedKmh - 0.05f) {
                preFireUserAdjustedDown_ = true;
                preFireReissueNotBeforeMs_ = 0;
            } else if (!preFireUserAdjustedDown_ && preFireReissueCount_ < 1 && preFireSent_) {
                preFireSent_ = false;
                preFireReissueNotBeforeMs_ = lastUpdateTimestampMs_ + 1500U;
                preFireReissueCount_++;
            }
        }
    }
    if (snapshot_.currentStep.role == StepRole::WORK) {
        float plannedSpeed = snapshot_.currentStep.targetSpeedKmh + speedAdjustmentShiftAppliedKmh_;
        netWorkSpeedDeltaKmh_ = actualSpeedKmh - plannedSpeed;
        if (std::abs(netWorkSpeedDeltaKmh_) >= 0.05f) {
            pendingShiftPrompt_ = true;
        } else {
            pendingShiftPrompt_ = false;
            snapshot_.speedAdjustmentPromptActive = false;
        }
    }
}

void WorkoutSession::reportStepInclineAdjustment(float actualInclinePct) {
    if (snapshot_.state != WorkoutSessionState::Running || !std::isfinite(actualInclinePct)) {
        return;
    }
    float rounded = std::round(actualInclinePct * 10.0f) / 10.0f;
    if (rounded < 0.0f) rounded = 0.0f;
    if (rounded > 15.0f) rounded = 15.0f;
    hasRuntimeInclineOverride_ = true;
    runtimeInclineOverridePct_ = rounded;
    acknowledgedHasIncline_ = true;
    acknowledgedInclineTargetPct_ = rounded;
    snapshot_.hasInclineTarget = true;
    snapshot_.targetInclinePct = rounded;
}

void WorkoutSession::restoreNaturalPreFireTarget() {
    if (workout_ != nullptr &&
        (snapshot_.currentStep.role == StepRole::REST ||
         snapshot_.currentStep.role == StepRole::WARMUP) &&
        snapshot_.currentStepIndex + 1 < workout_->totalSteps &&
        workout_->steps[snapshot_.currentStepIndex + 1].role == StepRole::WORK) {
        preFireTargetStepIndex_ = snapshot_.currentStepIndex + 1;
        const ExpandedStep& nextStep = workout_->steps[preFireTargetStepIndex_];
        snapshot_.rampPreFireSpeedChanging = (nextStep.speedMode == SpeedMode::FIXED &&
            std::abs(nextStep.targetSpeedKmh - snapshot_.currentStep.targetSpeedKmh) > 0.05f);
        snapshot_.rampPreFireInclineChanging = (nextStep.setIncline &&
            nextStep.targetInclinePct != snapshot_.currentStep.targetInclinePct);
    } else {
        preFireTargetStepIndex_ = UINT8_MAX;
        snapshot_.rampPreFireSpeedChanging = false;
        snapshot_.rampPreFireInclineChanging = false;
    }
    snapshot_.rampPreFireTargetStepIndex = preFireTargetStepIndex_;
}

void WorkoutSession::acceptSpeedAdjustmentShift() {
    if (!snapshot_.speedAdjustmentPromptActive) {
        return;
    }
    speedAdjustmentShiftAppliedKmh_ += netWorkSpeedDeltaKmh_;
    snapshot_.appliedWorkSpeedShiftKmh = speedAdjustmentShiftAppliedKmh_;
    snapshot_.speedAdjustmentPromptActive = false;
    pendingShiftPrompt_ = false;
    netWorkSpeedDeltaKmh_ = 0.0f;

    // If pre-fire for the upcoming WORK step has already been emitted, re-emit with the
    // newly shifted target speed so Arrival Gate does not stall waiting for the shifted speed.
    if (preFireSent_ && workout_ != nullptr &&
        preFireTargetStepIndex_ != UINT8_MAX &&
        preFireTargetStepIndex_ < workout_->totalSteps &&
        workout_->steps[preFireTargetStepIndex_].role == StepRole::WORK) {
        emitStepCommandIntent(workout_->steps[preFireTargetStepIndex_], true);
    }
}

void WorkoutSession::rejectSpeedAdjustmentShift() {
    snapshot_.speedAdjustmentPromptActive = false;
    pendingShiftPrompt_ = false;
    netWorkSpeedDeltaKmh_ = 0.0f;
}

void WorkoutSession::update(
    const ApplicationSnapshot& applicationSnapshot,
    uint32_t nowMs
) {
    if (!initialized_) {
        return;
    }

    if (applicationSnapshot.commandExecutionStatus.lastCommandAborted &&
        applicationSnapshot.commandExecutionStatus.abortedRequestId != 0 &&
        applicationSnapshot.commandExecutionStatus.abortedRequestId != lastHandledAbortedRequestId_) {
        restartReissuePending_ = true;
        lastHandledAbortedRequestId_ = applicationSnapshot.commandExecutionStatus.abortedRequestId;
    }

    // Check continuation-window timeout (uint32_t wraparound-safe)
    if (snapshot_.continuationWindowActive) {
        if (isEmergencyStopped_) {
            // Freeze continuation window while E-Stop is engaged so the session
            // cannot auto-finalize while the user is recovering from an E-Stop.
            const uint32_t remaining = std::min(snapshot_.continuationWindowRemainingMs, config_.continuationWindowDurationMs);
            continuationWindowStartedMs_ = nowMs - (config_.continuationWindowDurationMs - remaining);
        } else {
            const uint32_t elapsedMs = static_cast<uint32_t>(nowMs - continuationWindowStartedMs_);
            if (elapsedMs >= config_.continuationWindowDurationMs) {
                snapshot_.continuationWindowActive = false;
                snapshot_.continuationWindowRemainingMs = 0;
                finalizeSession(nowMs);
                return;
            } else {
                snapshot_.continuationWindowRemainingMs = config_.continuationWindowDurationMs - elapsedMs;
            }
        }
    }

    // Check speed adjustment prompt timeout - frozen while Suspended, matching the step clock's
    // own pause behavior, so the prompt cannot silently expire while the user can't interact
    // with it.
    if (snapshot_.speedAdjustmentPromptActive && snapshot_.state == WorkoutSessionState::Running) {
        if (nowMs >= speedAdjustmentPromptExpiresMs_) {
            rejectSpeedAdjustmentShift();
        }
    }

    // Monotonic time elapsed calculation with unsigned rollover safety
    const uint32_t dtMs = (lastUpdateTimestampMs_ > 0)
                              ? (nowMs - lastUpdateTimestampMs_)
                              : 0;
    lastUpdateTimestampMs_ = nowMs;

    snapshot_.snapshotTimestampMs = nowMs;
    snapshot_.snapshotSequence++;
    snapshot_.freshSessionStarted = false;

    const bool csafeValid = applicationSnapshot.csafe.initialized &&
                            applicationSnapshot.csafe.online &&
                            applicationSnapshot.csafe.machineStateFresh &&
                            applicationSnapshot.csafe.qualifiedState != CsafeMachineState::Unknown;
    const bool csafeInUse = csafeValid && (applicationSnapshot.csafe.qualifiedState == CsafeMachineState::InUse);

    const bool speedValid = applicationSnapshot.speed.initialized &&
                            applicationSnapshot.speed.measurementValid &&
                            applicationSnapshot.speed.status != SpeedSensorStatus::HardwareError &&
                            applicationSnapshot.speed.status != SpeedSensorStatus::Uninitialized;
    const bool beltMoving = speedValid && (applicationSnapshot.speed.speedKmh >= config_.beltMovingThresholdKmh);
    const bool signalDetected = applicationSnapshot.speed.initialized &&
                                applicationSnapshot.speed.signalPresent &&
                                applicationSnapshot.speed.status != SpeedSensorStatus::HardwareError &&
                                applicationSnapshot.speed.status != SpeedSensorStatus::Uninitialized;
    const CsafeMachineState csafeState = csafeValid
        ? applicationSnapshot.csafe.qualifiedState
        : CsafeMachineState::Unknown;

    // Guard against T610's 3-2-1 Quick Start countdown when the belt is still coasting
    // from a recent stop: residual signalPresent/beltMoving would otherwise fire startTrigger
    // immediately after IN_USE and inject commands directly into the 3-2-1 countdown beeps.
    if (!csafeValid ||
        csafeState == CsafeMachineState::Ready ||
        csafeState == CsafeMachineState::Paused) {
        quickStartCountdownGuardActive_ = false;
        quickStartCountdownGuardStartMs_ = 0;
    } else if (csafeState == CsafeMachineState::Starting) {
        if (lastCsafeQualifiedState_ != CsafeMachineState::Starting) {
            if (beltMoving || signalDetected) {
                quickStartCountdownGuardActive_ = true;
                quickStartCountdownGuardStartMs_ = nowMs;
            } else {
                quickStartCountdownGuardActive_ = false;
                quickStartCountdownGuardStartMs_ = 0;
            }
        }
    } else if (csafeState == CsafeMachineState::InUse &&
               lastCsafeQualifiedState_ == CsafeMachineState::Ready) {
        if (beltMoving || signalDetected) {
            quickStartCountdownGuardActive_ = true;
            quickStartCountdownGuardStartMs_ = nowMs;
        }
    }
    lastCsafeQualifiedState_ = csafeState;

    if (quickStartCountdownGuardActive_ &&
        static_cast<uint32_t>(nowMs - quickStartCountdownGuardStartMs_) >= kQuickStartCountdownGuardMs) {
        quickStartCountdownGuardActive_ = false;
        quickStartCountdownGuardStartMs_ = 0;
    }

    // Start/resume trigger: CSAFE IN_USE + first real tachometer pulse (past T610's 3-2-1 countdown,
    // without waiting 10-11 s for 3 full intervals of measurementValid).
    const bool startTrigger = !quickStartCountdownGuardActive_ &&
                              csafeInUse &&
                              (beltMoving || signalDetected);

    const double currentRunnerDist = applicationSnapshot.runner.validatedDistanceKm;
    double distDelta = 0.0;
    if (lastRunnerDistanceKm_ >= 0.0) {
        if (currentRunnerDist >= lastRunnerDistanceKm_) {
            distDelta = currentRunnerDist - lastRunnerDistanceKm_;
        }
    }
    lastRunnerDistanceKm_ = currentRunnerDist;

    // 0. Idle / Completed / Aborted state -> Auto-start free run on CSAFE IN_USE + first belt pulse.
    //    If no user/mode is selected yet (e.g. Quick Start from profile screen or post-reboot while
    //    belt is moving), start an anonymous FreeRun (userId=0) from Idle/Completed so time & distance
    //    are counted from second 0 (and preserved if the user then picks Manual or stops for Interval).
    if (snapshot_.state == WorkoutSessionState::Idle ||
        snapshot_.state == WorkoutSessionState::Completed ||
        snapshot_.state == WorkoutSessionState::Aborted) {
        if (startTrigger) {
            if (desiredGuiIsManual_) {
                startFreeRun(nowMs, desiredGuiUserId_);
            } else if (snapshot_.state != WorkoutSessionState::Aborted) {
                startFreeRun(nowMs, 0);
            }
        }
        return;
    }

    if (workout_ == nullptr) {
        return;
    }

    // 1. Armed -> Transition to Running on CSAFE IN_USE + first belt pulse
    if (snapshot_.state == WorkoutSessionState::Armed) {
        if (startTrigger) {
            snapshot_.state = WorkoutSessionState::Running;
            snapshot_.suspended = false;
            snapshot_.freshSessionStarted = true;
            beltSeenMovingSinceStart_ = beltMoving;
            startStep(0, nowMs, currentRunnerDist);
        }
        return;
    }

    // 2. Suspended state -> Resume on CSAFE IN_USE + first belt pulse (after leaving IN_USE),
    //    or immediately on qualified beltMoving if auto-suspended due to low speed while IN_USE.
    if (snapshot_.state == WorkoutSessionState::Suspended) {
        if (!beltMoving) {
            beltHasStoppedSinceSuspend_ = true;
        }
        if (!csafeInUse) {
            csafeLeftInUseSinceSuspend_ = true;
            autoSuspendedOnLowSpeed_ = false;
        }
        const bool canResume = !isEmergencyStopped_ && (
            (startTrigger && csafeLeftInUseSinceSuspend_) ||
            (autoSuspendedOnLowSpeed_ && !quickStartCountdownGuardActive_ && csafeInUse && beltMoving)
        );
        if (canResume) {
            const bool switchFreeRunUser =
                desiredGuiIsManual_ &&
                snapshot_.workoutId == kFreeRunWorkoutId &&
                snapshot_.armedUserId != desiredGuiUserId_;
            if (switchFreeRunUser) {
                startFreeRun(nowMs, desiredGuiUserId_);
            } else {
                // Resume existing paused session (FreeRun for same user, or structured workout
                // which manual mode must never silently overwrite).
                physicalStopCount_ = 0;
                snapshot_.physicalStopCount = 0;
                snapshot_.continuationWindowActive = false;
                snapshot_.continuationWindowRemainingMs = 0;
                autoSuspendedOnLowSpeed_ = false;
                resume(nowMs);
            }
        }
        return;
    }

    // 3. CompletionPending -> Training activity preserved while waiting for physical stop or finalization.
    //    If the belt is stopped, auto-finalize cleanly after 60 s so the session is never left dangling.
    if (snapshot_.state == WorkoutSessionState::CompletionPending) {
        if (!beltMoving) {
            if (completionStoppedSinceMs_ == 0) {
                completionStoppedSinceMs_ = nowMs;
            }
            const uint32_t stoppedMs = nowMs - completionStoppedSinceMs_;
            if (stoppedMs >= kCompletionAutoFinalizeStoppedMs) {
                completionStoppedSinceMs_ = 0;
                snapshot_.completionAutoFinalizeRemainingMs = 0;
                finalizeSession(nowMs);
                return;
            }
            snapshot_.completionAutoFinalizeRemainingMs = kCompletionAutoFinalizeStoppedMs - stoppedMs;
        } else {
            completionStoppedSinceMs_ = 0;
            snapshot_.completionAutoFinalizeRemainingMs = 0;
        }
        snapshot_.totalElapsedTimeMs = totalElapsedTimeMs_;
        snapshot_.activeRunningTimeMs = activeRunningTimeMs_;
        snapshot_.totalValidatedDistanceKm = totalValidatedDistanceKm_;
        snapshot_.totalElevationMeters = totalElevationMeters_;
        snapshot_.avgHeartRateBpm = (heartRateSampleCount_ > 0) ? (heartRateSampleSum_ / heartRateSampleCount_) : 0;
        snapshot_.maxHeartRateBpm = heartRateMaxBpm_;
        snapshot_.maxSpeedKmh = maxSpeedKmh_;
        snapshot_.heartRateEverValid = heartRateEverValid_;
        memcpy(snapshot_.actualStepDurationsMs, actualStepDurationsMs_, sizeof(snapshot_.actualStepDurationsMs));
        snapshot_.hasManualPrefix = hasManualPrefix_;
        snapshot_.manualDurationMs = manualDurationMs_;
        memcpy(snapshot_.manualSpeedProfile, manualSpeedProfile_, sizeof(snapshot_.manualSpeedProfile));
        memcpy(snapshot_.activeStepSpeedProfile, activeStepSpeedProfile_, sizeof(snapshot_.activeStepSpeedProfile));
        snapshot_.completedStepProfilesCount = completedStepProfilesCount_;
        memcpy(snapshot_.completedStepProfiles, completedStepProfiles_, sizeof(snapshot_.completedStepProfiles));
        return;
    }

    // 4. Running state
    if (snapshot_.state == WorkoutSessionState::Running) {
        // Physical belt stop -> automatic suspension with 1000ms debounce.
        // While SpeedSensor has live signalPresent and is awaiting its 3-interval qualification
        // (e.g. rearming at 0.8-2.0 km/h where 3 intervals take 1.7-4.2s), defer suspension
        // up to a bounded 5000ms ceiling so stale signalPresent can never mask a genuine stop.
        const bool awaitingQualifiedSpeed = applicationSnapshot.speed.initialized &&
                                            applicationSnapshot.speed.signalPresent &&
                                            applicationSnapshot.speed.status == SpeedSensorStatus::AwaitingInterval;
        if (!beltMoving) {
            if (!beltSeenMovingSinceStart_ && csafeInUse) {
                // Initial ramp-up after CSAFE IN_USE: wait for first qualified belt speed
                // before arming the low-speed auto-suspend debounce.
                lowSpeedDebounceActive_ = false;
            } else if (!lowSpeedDebounceActive_) {
                lowSpeedDebounceActive_ = true;
                lowSpeedStartMs_ = nowMs;
            } else {
                const uint32_t suspendDebounceMs = awaitingQualifiedSpeed ? 5000U : 1000U;
                if ((nowMs - lowSpeedStartMs_) >= suspendDebounceMs) {
                    lowSpeedDebounceActive_ = false;
                    suspend(nowMs);
                    autoSuspendedOnLowSpeed_ = true;
                    return;
                }
            }
        } else {
            beltSeenMovingSinceStart_ = true;
            lowSpeedDebounceActive_ = false;
        }

        // Accumulate active workout totals
        totalElapsedTimeMs_ += dtMs;
        if (applicationSnapshot.runner.speedCreditEnabled) {
            activeRunningTimeMs_ += dtMs;
        }
        if (distDelta > 0.0) {
            totalValidatedDistanceKm_ += distDelta;
            const float physicalInclinePct = applicationSnapshot.incline.estimatedInclinePct;
            if (physicalInclinePct >= 0.1f) {
                totalElevationMeters_ += distDelta * 10.0 * static_cast<double>(physicalInclinePct);
            }
        }
        if (applicationSnapshot.heartRate.heartRateValid && applicationSnapshot.heartRate.heartRateBpm > 0) {
            heartRateEverValid_ = true;
            heartRateSampleSum_ += applicationSnapshot.heartRate.heartRateBpm;
            heartRateSampleCount_++;
            if (applicationSnapshot.heartRate.heartRateBpm > heartRateMaxBpm_) {
                heartRateMaxBpm_ = applicationSnapshot.heartRate.heartRateBpm;
            }
        }
        if (applicationSnapshot.runner.runnerSpeedKmh > maxSpeedKmh_) {
            maxSpeedKmh_ = applicationSnapshot.runner.runnerSpeedKmh;
        }

        // Sample speed every 1000ms
        if (nowMs - lastSpeedSampleTimestampMs_ >= 1000) {
            lastSpeedSampleTimestampMs_ = nowMs;
            recordSpeedSample(applicationSnapshot.speed.speedKmh, nowMs);
        }

        // Active step progression (hold step countdown after E-stop / 2x-stop restart
        // until the belt actually reaches target speed, with a 25 s safety ceiling).
        if (awaitingRestartSpeed_) {
            float tgtSpd = 0.0f;
            if (hasRuntimeSpeedOverride_ && runtimeSpeedOverrideKmh_ > 0.0f) {
                tgtSpd = runtimeSpeedOverrideKmh_;
            } else if (snapshot_.currentStep.speedMode == SpeedMode::FIXED) {
                tgtSpd = snapshot_.currentStep.targetSpeedKmh;
                if (snapshot_.currentStep.role == StepRole::WORK) {
                    tgtSpd += speedAdjustmentShiftAppliedKmh_;
                    if (tgtSpd < 0.8f) tgtSpd = 0.8f;
                    if (tgtSpd > 25.0f) tgtSpd = 25.0f;
                }
            }
            const bool speedReached =
                tgtSpd < 2.0f ||
                (applicationSnapshot.speed.measurementValid &&
                 applicationSnapshot.speed.speedKmh >= (tgtSpd - kArrivalSpeedToleranceKmh));
            const bool timedOut = (nowMs - restartSpeedWaitStartMs_) >= kRestartSpeedWaitTimeoutMs;
            if (speedReached || timedOut) {
                awaitingRestartSpeed_ = false;
            }
        }
        if (!awaitingRestartSpeed_) {
            stepElapsedMs_ += dtMs;
        }
        snapshot_.awaitingRestartSpeed = awaitingRestartSpeed_;
        if (currentRunnerDist >= distanceAtStepEntryKm_) {
            stepElapsedValidatedDistanceKm_ = currentRunnerDist - distanceAtStepEntryKm_;
        } else {
            stepElapsedValidatedDistanceKm_ = 0.0;
        }

        const ExpandedStep& curStep = snapshot_.currentStep;

        if (curStep.durationType == DurationType::TIME_SECONDS) {
            uint32_t targetMs = runtimeStepTargetDurationMs_;
            if (targetMs > 0) {
                snapshot_.stepElapsedMs = stepElapsedMs_;
                snapshot_.stepRemainingMs = (stepElapsedMs_ < targetMs) ? (targetMs - stepElapsedMs_) : 0;
                snapshot_.stepProgressFraction = static_cast<float>(stepElapsedMs_) / static_cast<float>(targetMs);
                if (snapshot_.stepProgressFraction > 1.0f) snapshot_.stepProgressFraction = 1.0f;
                snapshot_.stepRemainingFraction = 1.0f - snapshot_.stepProgressFraction;

                if (preFireTargetStepIndex_ != UINT8_MAX && !preFireSent_ && !preFireUserAdjustedDown_ &&
                    (preFireReissueNotBeforeMs_ == 0 ||
                     static_cast<int32_t>(nowMs - preFireReissueNotBeforeMs_) >= 0)) {
                    const ExpandedStep& nextStep = workout_->steps[preFireTargetStepIndex_];
                    uint32_t speedRampMs = 0;
                    if (nextStep.speedMode == SpeedMode::FIXED) {
                        float targetSpd = nextStep.targetSpeedKmh;
                        if (nextStep.role == StepRole::WORK) {
                            targetSpd += speedAdjustmentShiftAppliedKmh_;
                            if (targetSpd < 0.5f) targetSpd = 0.5f;
                            if (targetSpd > 25.0f) targetSpd = 25.0f;
                        }
                        speedRampMs = estimateSpeedRampMs(applicationSnapshot.speed.speedKmh, targetSpd);
                    }
                    uint32_t inclineRampMs = 0;
                    if (nextStep.setIncline) {
                        const float inclineDelta = std::abs(static_cast<float>(nextStep.targetInclinePct) - applicationSnapshot.incline.estimatedInclinePct);
                        inclineRampMs = static_cast<uint32_t>(inclineDelta * kInclineMsPerPct);
                    }
                    preFireLeadMs_ = std::max(speedRampMs, inclineRampMs);
                    if (snapshot_.stepRemainingMs <= preFireLeadMs_) {
                        emitStepCommandIntent(nextStep, true);
                        snapshot_.rampPreFireActive = true;
                        snapshot_.rampPreFireTargetStepIndex = preFireTargetStepIndex_;
                        preFireSent_ = true;
                        preFireReissueNotBeforeMs_ = 0;
                    }
                }

                if (stepElapsedMs_ >= targetMs) {
                    bool canAdvance = true;
                    if (kArrivalGateEnabled && preFireTargetStepIndex_ != UINT8_MAX && preFireTargetStepIndex_ < workout_->totalSteps) {
                        const ExpandedStep& nextStep = workout_->steps[preFireTargetStepIndex_];
                        if (nextStep.speedMode == SpeedMode::FIXED) {
                            float expectedSpd = nextStep.targetSpeedKmh;
                            if (nextStep.role == StepRole::WORK) {
                                expectedSpd += speedAdjustmentShiftAppliedKmh_;
                                if (expectedSpd < 0.8f) expectedSpd = 0.8f;
                                if (expectedSpd > 25.0f) expectedSpd = 25.0f;
                            }
                            const float speedDelta = std::abs(applicationSnapshot.speed.speedKmh - expectedSpd);
                            if (speedDelta > kArrivalSpeedToleranceKmh) {
                                canAdvance = false;
                            }
                        }
                        if (nextStep.setIncline) {
                            const float inclineDelta = std::abs(applicationSnapshot.incline.estimatedInclinePct - static_cast<float>(nextStep.targetInclinePct));
                            if (inclineDelta > kArrivalInclineTolerancePct) {
                                canAdvance = false;
                            }
                        }
                        if (!canAdvance) {
                            const uint32_t waitMs = stepElapsedMs_ - targetMs;
                            if (waitMs >= kArrivalTimeoutMs) {
                                DiagnosticsLog::instance().addEntryf(
                                    "ArrivalGate timeout: step %u never confirmed speed/incline arrival after %lums, proceeding anyway",
                                    static_cast<unsigned>(preFireTargetStepIndex_),
                                    static_cast<unsigned long>(waitMs));
                                canAdvance = true;
                            } else if (preFireSent_ &&
                                       !preFireUserAdjustedDown_ &&
                                       arrivalGateReissueCount_ < 2 &&
                                       waitMs >= 8000U &&
                                       (lastArrivalGateReissueMs_ == 0 || (nowMs - lastArrivalGateReissueMs_) >= 10000U)) {
                                emitStepCommandIntent(nextStep, true);
                                arrivalGateReissueCount_++;
                                lastArrivalGateReissueMs_ = nowMs;
                                DiagnosticsLog::instance().addEntryf(
                                    "[ArrivalGate] Re-issuing target for step %u (attempt %u, meas=%.1f)",
                                    static_cast<unsigned>(preFireTargetStepIndex_),
                                    static_cast<unsigned>(arrivalGateReissueCount_),
                                    applicationSnapshot.speed.speedKmh);
                            }
                        }
                    }
                    if (canAdvance) {
                        if (preFireTargetStepIndex_ != UINT8_MAX && preFireTargetStepIndex_ < workout_->totalSteps) {
                            startStep(preFireTargetStepIndex_, nowMs, currentRunnerDist);
                        } else {
                            advanceStep(nowMs, currentRunnerDist);
                        }
                    }
                }
            }
        } else if (curStep.durationType == DurationType::METERS) {
            while (snapshot_.state == WorkoutSessionState::Running &&
                   snapshot_.currentStep.durationType == DurationType::METERS) {
                double stepTargetKm = static_cast<double>(snapshot_.currentStep.durationValue) / 1000.0;
                if (stepTargetKm <= 0.0) break;
                double elapsedKm = (currentRunnerDist >= distanceAtStepEntryKm_)
                                       ? (currentRunnerDist - distanceAtStepEntryKm_)
                                       : 0.0;
                if (elapsedKm >= stepTargetKm) {
                    double overshootKm = elapsedKm - stepTargetKm;
                    distanceOvershootCarryKm_ = overshootKm;
                    advanceStep(nowMs, currentRunnerDist);
                } else {
                    snapshot_.stepElapsedValidatedDistanceKm = elapsedKm;
                    snapshot_.stepRemainingValidatedDistanceKm = stepTargetKm - elapsedKm;
                    snapshot_.stepProgressFraction = static_cast<float>(elapsedKm / stepTargetKm);
                    if (snapshot_.stepProgressFraction > 1.0f) snapshot_.stepProgressFraction = 1.0f;
                    snapshot_.stepRemainingFraction = 1.0f - snapshot_.stepProgressFraction;
                    break;
                }
            }
        }

        snapshot_.totalElapsedTimeMs = totalElapsedTimeMs_;
        snapshot_.activeRunningTimeMs = activeRunningTimeMs_;
        snapshot_.totalValidatedDistanceKm = totalValidatedDistanceKm_;
        snapshot_.totalElevationMeters = totalElevationMeters_;
        snapshot_.avgHeartRateBpm = (heartRateSampleCount_ > 0) ? (heartRateSampleSum_ / heartRateSampleCount_) : 0;
        snapshot_.maxHeartRateBpm = heartRateMaxBpm_;
        snapshot_.maxSpeedKmh = maxSpeedKmh_;
        snapshot_.heartRateEverValid = heartRateEverValid_;
        snapshot_.isPartialDrag = isPartialDragCurrent_;
        snapshot_.partialDragCount = partialDragCount_;
        snapshot_.isRestExtended = isRestExtendedCurrent_;
        snapshot_.restExtensionSeconds = restExtensionSecondsTotal_;
        snapshot_.appliedWorkSpeedShiftKmh = speedAdjustmentShiftAppliedKmh_;
        memcpy(snapshot_.actualStepDurationsMs, actualStepDurationsMs_, sizeof(snapshot_.actualStepDurationsMs));
        snapshot_.hasManualPrefix = hasManualPrefix_;
        snapshot_.manualDurationMs = manualDurationMs_;
        memcpy(snapshot_.manualSpeedProfile, manualSpeedProfile_, sizeof(snapshot_.manualSpeedProfile));
        memcpy(snapshot_.activeStepSpeedProfile, activeStepSpeedProfile_, sizeof(snapshot_.activeStepSpeedProfile));
        snapshot_.completedStepProfilesCount = completedStepProfilesCount_;
        memcpy(snapshot_.completedStepProfiles, completedStepProfiles_, sizeof(snapshot_.completedStepProfiles));
        snapshot_.rampCancelable = userSkipActive_ && (snapshot_.state == WorkoutSessionState::Running) && (stepElapsedMs_ < savedTargetDurationMs_);
        return;
    }
}

bool WorkoutSession::suspend(uint32_t nowMs) {
    if (!initialized_ || !snapshot_.active || snapshot_.state != WorkoutSessionState::Running) {
        return false;
    }
    snapshot_.state = WorkoutSessionState::Suspended;
    snapshot_.suspended = true;
    if (userSkipActive_) {
        if (savedTargetDurationMs_ > runtimeStepTargetDurationMs_) {
            runtimeStepTargetDurationMs_ = savedTargetDurationMs_;
            snapshot_.stepRemainingMs = (savedTargetDurationMs_ > stepElapsedMs_)
                ? (savedTargetDurationMs_ - stepElapsedMs_) : 0;
        }
        userSkipActive_ = false;
        savedTargetDurationMs_ = 0;
    }
    preFireSent_ = false;
    preFireReissueNotBeforeMs_ = 0;
    preFireReissueCount_ = 0;
    preFireUserAdjustedDown_ = false;
    preFireLeadMs_ = 0;
    snapshot_.rampPreFireActive = false;
    snapshot_.rampCancelable = false;
    restoreNaturalPreFireTarget();
    beltHasStoppedSinceSuspend_ = false;
    csafeLeftInUseSinceSuspend_ = false;
    beltSeenMovingSinceStart_ = false;
    autoSuspendedOnLowSpeed_ = false;
    lastUpdateTimestampMs_ = nowMs;
    lowSpeedDebounceActive_ = false;
    clearPendingCommandIntent();
    return true;
}

bool WorkoutSession::resume(uint32_t nowMs) {
    if (!initialized_ || snapshot_.state != WorkoutSessionState::Suspended) {
        return false;
    }
    snapshot_.state = WorkoutSessionState::Running;
    snapshot_.suspended = false;
    snapshot_.rampCancelable = userSkipActive_ && (stepElapsedMs_ < savedTargetDurationMs_);
    lastUpdateTimestampMs_ = nowMs; // Freezes out paused time
    lowSpeedDebounceActive_ = false;
    beltSeenMovingSinceStart_ = false;
    autoSuspendedOnLowSpeed_ = false;

    float effTarget = 0.0f;
    if (hasRuntimeSpeedOverride_ && runtimeSpeedOverrideKmh_ > 0.0f) {
        effTarget = runtimeSpeedOverrideKmh_;
    } else if (snapshot_.currentStep.speedMode == SpeedMode::FIXED) {
        effTarget = snapshot_.currentStep.targetSpeedKmh;
        if (snapshot_.currentStep.role == StepRole::WORK) {
            effTarget += speedAdjustmentShiftAppliedKmh_;
            if (effTarget < 0.8f) effTarget = 0.8f;
            if (effTarget > 25.0f) effTarget = 25.0f;
        }
    }

    // Confirmed T610 Test A/B/C (applies to both FreeRun and structured workouts):
    // - 1x Stop (Test B): T610 preserves speed and incline during pause (forceReissue = false).
    // - 2x Stop (Test A) & E-Stop (Test C): Reissue effective speed/incline immediately with
    //   forceReissue = true (using active per-step overrides if present) without waiting for 0% homing.
    const bool forceReissue = wasEmergencyStopped_ || restartReissuePending_;
    if (forceReissue &&
        workout_ != &freeRunWorkout_ &&
        snapshot_.currentStep.durationType == DurationType::TIME_SECONDS) {
        if (effTarget >= 2.0f) {
            awaitingRestartSpeed_ = true;
            restartSpeedWaitStartMs_ = nowMs;
        }
    }

    if (!awaitingRestartSpeed_ && workout_ != &freeRunWorkout_ &&
        snapshot_.currentStep.role == StepRole::WORK && effTarget >= 2.0f) {
        // On 1x Stop pause (where awaitingRestartSpeed_ is not holding stepElapsedMs_),
        // extend this drag's target duration by the estimated ramp time from a stopped belt
        // so the pause doesn't shorten full-pace running time. Skip when awaitingRestartSpeed_
        // is active (2x Stop / E-Stop) to avoid double ramp compensation.
        const uint32_t rampMs = estimateSpeedRampMs(0.0f, effTarget);
        runtimeStepTargetDurationMs_ += rampMs;
    }

    if (forceReissue) {
        // Only reissue speed/incline commands on 2x Stop / direct InUse->Ready / E-Stop.
        // On 1x Stop (PAUSED), T610 preserves both speed and incline physically.
        emitStepCommandIntent(snapshot_.currentStep, true);
    }
    wasEmergencyStopped_ = false;
    snapshot_.wasEmergencyStopped = false;
    restartReissuePending_ = false;
    return true;
}

bool WorkoutSession::cutDrag(uint32_t nowMs) {
    if (!initialized_ || !snapshot_.active || snapshot_.state != WorkoutSessionState::Running ||
        snapshot_.currentStep.role != StepRole::WORK || workout_ == nullptr ||
        workout_ == &freeRunWorkout_) {
        return false;
    }

    isPartialDragCurrent_ = true;
    partialDragCount_++;
    snapshot_.isPartialDrag = true;
    snapshot_.partialDragCount = partialDragCount_;
    userSkipActive_ = false;
    savedTargetDurationMs_ = 0;
    snapshot_.rampCancelable = false;

    // Advance to the next REST (Hvile) step within the same segment, or immediate next step
    uint8_t targetStepIndex = snapshot_.currentStepIndex + 1;
    for (uint8_t i = snapshot_.currentStepIndex + 1; i < workout_->totalSteps; ++i) {
        if (workout_->steps[i].segmentId != snapshot_.currentStep.segmentId) {
            break;
        }
        if (workout_->steps[i].role == StepRole::REST) {
            targetStepIndex = i;
            break;
        }
    }

    if (targetStepIndex >= workout_->totalSteps) {
        advanceStep(nowMs, lastRunnerDistanceKm_);
    } else {
        startStep(targetStepIndex, nowMs, lastRunnerDistanceKm_);
    }

    return true;
}

bool WorkoutSession::skipToNextDrag(uint32_t nowMs) {
    if (!initialized_ || !snapshot_.active || snapshot_.state != WorkoutSessionState::Running ||
        snapshot_.currentStep.role == StepRole::WORK || workout_ == nullptr ||
        workout_ == &freeRunWorkout_ || userSkipActive_) {
        return false;
    }

    // Search forward for the next WORK (Drag) step - mirrors cutDrag()'s forward search for REST.
    uint8_t targetStepIndex = snapshot_.currentStepIndex + 1;
    bool found = false;
    for (uint8_t i = snapshot_.currentStepIndex + 1; i < workout_->totalSteps; ++i) {
        if (workout_->steps[i].role == StepRole::WORK) {
            targetStepIndex = i;
            found = true;
            break;
        }
    }

    if (!found) {
        return false; // No upcoming drag step to skip to
    }

    // Distance-based steps do not use runtimeStepTargetDurationMs_ / Arrival Gate; advance directly.
    if (snapshot_.currentStep.durationType == DurationType::METERS) {
        startStep(targetStepIndex, nowMs, lastRunnerDistanceKm_);
        return true;
    }

    savedTargetDurationMs_ = runtimeStepTargetDurationMs_;
    userSkipActive_ = true;

    preFireTargetStepIndex_ = targetStepIndex;
    snapshot_.rampPreFireTargetStepIndex = targetStepIndex;
    emitStepCommandIntent(workout_->steps[targetStepIndex], true);
    snapshot_.rampPreFireActive = true;
    preFireSent_ = true;
    runtimeStepTargetDurationMs_ = stepElapsedMs_;
    snapshot_.stepRemainingMs = 0;
    snapshot_.rampCancelable = (stepElapsedMs_ < savedTargetDurationMs_);
    return true;
}

bool WorkoutSession::cancelRamp() {
    if (!initialized_ || !snapshot_.active || !userSkipActive_ ||
        snapshot_.state != WorkoutSessionState::Running ||
        stepElapsedMs_ >= savedTargetDurationMs_) {
        return false;
    }

    runtimeStepTargetDurationMs_ = savedTargetDurationMs_;
    snapshot_.stepRemainingMs = (savedTargetDurationMs_ > stepElapsedMs_) ? (savedTargetDurationMs_ - stepElapsedMs_) : 0;

    preFireSent_ = false;
    preFireLeadMs_ = 0;
    snapshot_.rampPreFireActive = false;
    userSkipActive_ = false;
    savedTargetDurationMs_ = 0;
    snapshot_.rampCancelable = false;
    restoreNaturalPreFireTarget();

    clearPendingCommandIntent();

    const ExpandedStep& curStep = snapshot_.currentStep;
    if (curStep.speedMode != SpeedMode::FREE || curStep.setIncline) {
        emitStepCommandIntent(curStep, true);
    } else {
        snapshot_.hasSpeedTarget = false;
        snapshot_.targetSpeedKmh = 0.0f;
        acknowledgedHasSpeed_ = false;
        acknowledgedSpeedTargetKmh_ = 0.0f;
    }

    return true;
}

bool WorkoutSession::hasUpcomingDragStep() const {
    if (!initialized_ || !snapshot_.active || workout_ == nullptr) {
        return false;
    }
    for (uint8_t i = snapshot_.currentStepIndex + 1; i < workout_->totalSteps; ++i) {
        if (workout_->steps[i].role == StepRole::WORK) {
            return true;
        }
    }
    return false;
}

bool WorkoutSession::extendRest(uint32_t extensionSeconds) {
    if (!initialized_ || !snapshot_.active || snapshot_.state != WorkoutSessionState::Running ||
        snapshot_.currentStep.role != StepRole::REST || extensionSeconds == 0) {
        return false;
    }

    // If a user-initiated skip or automatic pre-fire already sent the next drag's speed,
    // revert to REST speed so the runner does not spend the extra rest at drag speed.
    if (userSkipActive_) {
        cancelRamp();
    } else if (preFireSent_) {
        preFireSent_ = false;
        preFireReissueNotBeforeMs_ = 0;
        preFireReissueCount_ = 0;
        preFireUserAdjustedDown_ = false;
        preFireLeadMs_ = 0;
        snapshot_.rampPreFireActive = false;
        clearPendingCommandIntent();
        if (snapshot_.currentStep.speedMode != SpeedMode::FREE || snapshot_.currentStep.setIncline) {
            emitStepCommandIntent(snapshot_.currentStep, true);
        }
    }

    runtimeStepTargetDurationMs_ += (extensionSeconds * 1000);
    snapshot_.stepRemainingMs += (extensionSeconds * 1000);
    isRestExtendedCurrent_ = true;
    restExtensionSecondsTotal_ += extensionSeconds;
    snapshot_.isRestExtended = true;
    snapshot_.restExtensionSeconds = restExtensionSecondsTotal_;

    return true;
}

bool WorkoutSession::extendCooldown(uint32_t extensionSeconds) {
    if (!initialized_ || !snapshot_.active || snapshot_.state != WorkoutSessionState::Running ||
        snapshot_.currentStep.role != StepRole::COOLDOWN ||
        snapshot_.currentStep.durationType != DurationType::TIME_SECONDS || extensionSeconds == 0) {
        return false;
    }

    runtimeStepTargetDurationMs_ += (extensionSeconds * 1000);
    snapshot_.stepRemainingMs += (extensionSeconds * 1000);
    return true;
}

bool WorkoutSession::continueAsManual(uint32_t nowMs) {
    if (!initialized_) {
        return false;
    }
    const bool fromCooldown = (snapshot_.state == WorkoutSessionState::Running &&
                               snapshot_.currentStep.role == StepRole::COOLDOWN);
    const bool fromPending = (snapshot_.state == WorkoutSessionState::CompletionPending);
    if (!fromCooldown && !fromPending) {
        return false;
    }

    if (fromCooldown) {
        finalizeActiveStepProfile();
        if (snapshot_.currentStepIndex < MAX_EXPANDED_WORKOUT_STEPS) {
            actualStepDurationsMs_[snapshot_.currentStepIndex] = stepElapsedMs_;
        }
    }

    workout_ = &freeRunWorkout_;
    snapshot_.workoutId = freeRunWorkout_.workoutId;
    snapshot_.totalStepCount = freeRunWorkout_.totalSteps;
    snapshot_.currentStepIndex = 0;
    snapshot_.currentStep = freeRunWorkout_.steps[0];
    snapshot_.currentRole = freeRunWorkout_.steps[0].role;

    snapshot_.state = WorkoutSessionState::Running;
    snapshot_.active = true;
    snapshot_.suspended = false;
    snapshot_.completionPending = false;
    snapshot_.freshSessionStarted = false;
    snapshot_.hasSpeedTarget = false;
    snapshot_.targetSpeedKmh = 0.0f;
    snapshot_.hasInclineTarget = false;
    snapshot_.completionAutoFinalizeRemainingMs = 0;
    completionStoppedSinceMs_ = 0;

    snapshot_.stepRemainingMs = 0;
    snapshot_.stepProgressFraction = 0.0f;
    snapshot_.hasUpcomingDragStep = false;
    snapshot_.rampPreFireActive = false;
    snapshot_.rampPreFireSpeedChanging = false;
    snapshot_.rampPreFireInclineChanging = false;
    snapshot_.rampCancelable = false;
    snapshot_.speedAdjustmentPromptActive = false;
    snapshot_.awaitingRestartSpeed = false;
    snapshot_.continuationWindowActive = false;
    snapshot_.continuationWindowRemainingMs = 0;

    userSkipActive_ = false;
    savedTargetDurationMs_ = 0;
    preFireTargetStepIndex_ = UINT8_MAX;
    preFireSent_ = false;
    pendingShiftPrompt_ = false;
    lowSpeedDebounceActive_ = false;
    desiredGuiIsManual_ = true;
    desiredGuiUserId_ = snapshot_.armedUserId;
    lastUpdateTimestampMs_ = nowMs;
    clearPendingCommandIntent();
    return true;
}

bool WorkoutSession::advanceToNextStep(uint32_t nowMs) {
    if (!initialized_ || !snapshot_.active) {
        return false;
    }
    advanceStep(nowMs, lastRunnerDistanceKm_);
    return true;
}

bool WorkoutSession::abortSession(uint32_t nowMs) {
    if (!initialized_ || !snapshot_.active) {
        return false;
    }
    snapshot_.state = WorkoutSessionState::Aborted;
    snapshot_.active = false;
    snapshot_.suspended = false;
    snapshot_.completionPending = false;
    snapshot_.speedAdjustmentPromptActive = false;
    snapshot_.rampPreFireActive = false;
    snapshot_.rampCancelable = false;
    userSkipActive_ = false;
    savedTargetDurationMs_ = 0;
    preFireTargetStepIndex_ = UINT8_MAX;
    preFireSent_ = false;
    pendingShiftPrompt_ = false;
    netWorkSpeedDeltaKmh_ = 0.0f;
    hasRuntimeSpeedOverride_ = false;
    runtimeSpeedOverrideKmh_ = 0.0f;
    hasRuntimeInclineOverride_ = false;
    runtimeInclineOverridePct_ = 0.0f;
    lowSpeedDebounceActive_ = false;
    clearPendingCommandIntent();
    return true;
}

bool WorkoutSession::finalizeSession(uint32_t nowMs) {
    if (!initialized_) {
        return false;
    }
    finalizeActiveStepProfile();
    snapshot_.hasManualPrefix = hasManualPrefix_;
    snapshot_.manualDurationMs = manualDurationMs_;
    memcpy(snapshot_.manualSpeedProfile, manualSpeedProfile_, sizeof(snapshot_.manualSpeedProfile));
    memcpy(snapshot_.activeStepSpeedProfile, activeStepSpeedProfile_, sizeof(snapshot_.activeStepSpeedProfile));
    snapshot_.completedStepProfilesCount = completedStepProfilesCount_;
    memcpy(snapshot_.completedStepProfiles, completedStepProfiles_, sizeof(snapshot_.completedStepProfiles));

    snapshot_.state = WorkoutSessionState::Completed;
    snapshot_.active = false;
    snapshot_.suspended = false;
    snapshot_.completionPending = false;
    snapshot_.completionAutoFinalizeRemainingMs = 0;
    completionStoppedSinceMs_ = 0;
    snapshot_.speedAdjustmentPromptActive = false;
    snapshot_.rampPreFireActive = false;
    snapshot_.rampCancelable = false;
    userSkipActive_ = false;
    savedTargetDurationMs_ = 0;
    preFireTargetStepIndex_ = UINT8_MAX;
    preFireSent_ = false;
    pendingShiftPrompt_ = false;
    netWorkSpeedDeltaKmh_ = 0.0f;
    hasRuntimeSpeedOverride_ = false;
    runtimeSpeedOverrideKmh_ = 0.0f;
    hasRuntimeInclineOverride_ = false;
    runtimeInclineOverridePct_ = 0.0f;
    lowSpeedDebounceActive_ = false;
    clearPendingCommandIntent();
    return true;
}

void WorkoutSession::selectUser(uint8_t userId) {
    activeUserId_ = userId;
    hasActiveUser_ = true;
    snapshot_.activeUserId = userId;
    snapshot_.hasActiveUser = true;
}

WorkoutSessionSnapshot WorkoutSession::getSnapshot() const {
    WorkoutSessionSnapshot snap = snapshot_;
    snap.activeUserId = activeUserId_;
    snap.hasActiveUser = hasActiveUser_;
    snap.hasUpcomingDragStep = hasUpcomingDragStep();
    return snap;
}

WorkoutCommandIntent WorkoutSession::getPendingCommandIntent() const {
    return pendingIntent_;
}

void WorkoutSession::clearPendingCommandIntent() {
    pendingIntent_ = WorkoutCommandIntent{};
}

bool WorkoutSession::isActive() const {
    return snapshot_.active;
}

bool WorkoutSession::isSuspended() const {
    return snapshot_.suspended;
}

void WorkoutSession::recordSpeedSample(float currentSpeedKmh, uint32_t nowMs) {
    (void)nowMs;
    const uint8_t spdByte = static_cast<uint8_t>(constrain(static_cast<int>(roundf(currentSpeedKmh * 10.0f)), 0, 255));

    if (snapshot_.workoutId == kFreeRunWorkoutId) {
        // FreeRun / Manual mode: dynamic hierarchical downsampling into 16 bins
        manualDurationMs_ = stepElapsedMs_;
        uint32_t slot = stepElapsedMs_ / manualSlotDurationMs_;

        while (slot >= SPEED_PROFILE_SAMPLES_PER_STEP) {
            // Compress existing 16 slots into first 8 slots
            for (size_t i = 0; i < SPEED_PROFILE_SAMPLES_PER_STEP / 2; ++i) {
                manualSpeedProfile_[i] = static_cast<uint8_t>(
                    (static_cast<uint16_t>(manualSpeedProfile_[2 * i]) + manualSpeedProfile_[2 * i + 1]) / 2);
            }
            for (size_t i = SPEED_PROFILE_SAMPLES_PER_STEP / 2; i < SPEED_PROFILE_SAMPLES_PER_STEP; ++i) {
                manualSpeedProfile_[i] = spdByte;
            }
            manualSlotDurationMs_ *= 2;
            slot = stepElapsedMs_ / manualSlotDurationMs_;
        }
        if (slot >= SPEED_PROFILE_SAMPLES_PER_STEP) {
            slot = SPEED_PROFILE_SAMPLES_PER_STEP - 1;
        }

        if (slot > lastRecordedBin_) {
            for (size_t b = lastRecordedBin_ + 1; b <= slot; ++b) {
                manualSpeedProfile_[b] = spdByte;
            }
        }
        manualSpeedProfile_[slot] = spdByte;
        for (size_t b = slot + 1; b < SPEED_PROFILE_SAMPLES_PER_STEP; ++b) {
            manualSpeedProfile_[b] = spdByte;
        }
        lastRecordedBin_ = static_cast<uint8_t>(slot);
        memcpy(activeStepSpeedProfile_, manualSpeedProfile_, sizeof(activeStepSpeedProfile_));
    } else {
        // Structured Interval Step: map stepElapsedMs_ / targetDurationMs to 0..15
        uint32_t targetMs = runtimeStepTargetDurationMs_;
        if (targetMs == 0) {
            targetMs = 60000; // fallback to 60s for distance or unmeasured steps
        }
        const float frac = static_cast<float>(stepElapsedMs_) / static_cast<float>(targetMs);
        const uint8_t bin = static_cast<uint8_t>(
            constrain(static_cast<int>(frac * SPEED_PROFILE_SAMPLES_PER_STEP), 0, static_cast<int>(SPEED_PROFILE_SAMPLES_PER_STEP - 1)));

        if (bin > lastRecordedBin_) {
            for (size_t b = lastRecordedBin_ + 1; b <= bin; ++b) {
                activeStepSpeedProfile_[b] = spdByte;
            }
        }
        activeStepSpeedProfile_[bin] = spdByte;
        for (size_t b = bin + 1; b < SPEED_PROFILE_SAMPLES_PER_STEP; ++b) {
            activeStepSpeedProfile_[b] = spdByte;
        }
        lastRecordedBin_ = bin;
    }
    memcpy(snapshot_.activeStepSpeedProfile, activeStepSpeedProfile_, sizeof(snapshot_.activeStepSpeedProfile));
}

void WorkoutSession::finalizeActiveStepProfile() {
    if (snapshot_.workoutId == kFreeRunWorkoutId) {
        finalizeManualProfile();
        return;
    }
    // Fill any unreached bins at step end with last recorded speed
    const uint8_t lastSpd = activeStepSpeedProfile_[lastRecordedBin_];
    for (size_t b = lastRecordedBin_ + 1; b < SPEED_PROFILE_SAMPLES_PER_STEP; ++b) {
        activeStepSpeedProfile_[b] = lastSpd;
    }
    if (snapshot_.currentStepIndex < MAX_COMPLETED_STEP_PROFILES) {
        memcpy(completedStepProfiles_[snapshot_.currentStepIndex], activeStepSpeedProfile_, sizeof(activeStepSpeedProfile_));
        if (snapshot_.currentStepIndex >= completedStepProfilesCount_) {
            completedStepProfilesCount_ = snapshot_.currentStepIndex + 1;
        }
        snapshot_.completedStepProfilesCount = completedStepProfilesCount_;
        memcpy(snapshot_.completedStepProfiles, completedStepProfiles_, sizeof(snapshot_.completedStepProfiles));
    }
}

void WorkoutSession::finalizeManualProfile() {
    hasManualPrefix_ = true;
    manualDurationMs_ = stepElapsedMs_;
    // Stretch filled slots across all 16 slots if fewer than 16 slots were populated
    const uint8_t filledCount = (lastRecordedBin_ < (SPEED_PROFILE_SAMPLES_PER_STEP - 1))
        ? (lastRecordedBin_ + 1)
        : static_cast<uint8_t>(SPEED_PROFILE_SAMPLES_PER_STEP);
    if (filledCount > 0 && filledCount < SPEED_PROFILE_SAMPLES_PER_STEP) {
        uint8_t temp[SPEED_PROFILE_SAMPLES_PER_STEP];
        memcpy(temp, manualSpeedProfile_, sizeof(temp));
        for (size_t i = 0; i < SPEED_PROFILE_SAMPLES_PER_STEP; ++i) {
            size_t src = (i * filledCount) / SPEED_PROFILE_SAMPLES_PER_STEP;
            if (src >= filledCount) src = filledCount - 1;
            manualSpeedProfile_[i] = temp[src];
        }
    }
    snapshot_.hasManualPrefix = hasManualPrefix_;
    snapshot_.manualDurationMs = manualDurationMs_;
    memcpy(snapshot_.manualSpeedProfile, manualSpeedProfile_, sizeof(snapshot_.manualSpeedProfile));
}

const char* WorkoutSession::version() {
    return "WorkoutSession/2.0.0";
}

} // namespace stridecontrol


