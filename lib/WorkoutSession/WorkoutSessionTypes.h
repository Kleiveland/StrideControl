#pragma once

#include <cstdint>
#include <cstddef>
#include <array>
#include "../WorkoutEngine/WorkoutExecutionTypes.h"
#include "../RunnerDynamics/RunnerDynamicsTypes.h"

namespace stridecontrol {

/**
 * @brief State machine operational states for WorkoutSession.
 */
enum class WorkoutSessionState : uint8_t {
    Uninitialized = 0,      ///< begin() not yet called or end() completed
    Idle = 1,               ///< Initialized, no plan loaded or armed
    Armed = 2,              ///< Plan loaded, waiting for belt movement to activate
    Running = 3,            ///< Actively executing workout steps with belt movement
    Suspended = 4,          ///< Interrupted / belt stopped, progression frozen
    CompletionPending = 5,  ///< Nedjogg/cooldown finished, awaiting physical stop or finalize
    Completed = 6,          ///< Workout finished and finalized
    Aborted = 7             ///< Explicitly cancelled by user
};

/**
 * @brief Provenance and identity origin for physical targets.
 */
enum class TargetOrigin : uint8_t {
    None = 0,
    WorkoutGenerated = 1,
    SessionManualAdjustment = 2,
    StandaloneManual = 3,
    Commissioning = 4,
    // Aliases for compatibility
    Workout = 1,
    Manual = 3
};

/**
 * @brief Command intent emitted by WorkoutSession on step entries or state transitions.
 * Forwarded to TreadmillController by the owning application layer.
 *
 * @note WorkoutSession NEVER requests physical treadmill stop (stop is console-only).
 */
struct WorkoutCommandIntent {
    bool hasSpeedTarget = false;
    float targetSpeedKmh = 0.0f;
    bool hasInclineTarget = false;
    float targetInclinePct = 0.0f;

    // Provenance & Identity
    uint32_t sessionGeneration = 0;
    uint32_t intentSequence = 0;
    uint8_t stepIndex = 0;
    bool isPreFire = false;
    uint32_t timestampMs = 0;
};

/**
 * @brief Tunable session policy configuration.
 */
struct WorkoutSessionConfig {
    float beltMovingThresholdKmh = 0.5f;                 // Minimum speed to qualify belt motion
    uint32_t defaultRestExtensionSeconds = 30;          // Standard Hvile extension in seconds
    uint32_t continuationWindowDurationMs = 300000;     // 5-minute continuation window after 2x stop
    uint32_t speedAdjustmentPromptDurationMs = 15000;   // 15-second prompt duration during REST step
};

static constexpr size_t SPEED_PROFILE_SAMPLES_PER_STEP = 16;
static constexpr size_t MAX_COMPLETED_STEP_PROFILES = 24;

/**
 * @brief Copy-safe, immutable snapshot of the active workout session state.
 */
struct WorkoutSessionSnapshot {
    WorkoutSessionState state = WorkoutSessionState::Uninitialized;
    bool initialized = false;
    bool active = false;
    bool suspended = false;
    bool completionPending = false;

    // Plan & Step progress
    uint16_t workoutId = 0;
    uint8_t armedUserId = 0;
    uint8_t activeUserId = 0;
    bool hasActiveUser = false;
    uint32_t sessionGeneration = 0;
    uint8_t currentStepIndex = 0;
    uint8_t totalStepCount = 0;

    ExpandedStep currentStep{};
    StepRole currentRole = StepRole::WORK;
    bool hasUpcomingDragStep = false;
    uint16_t currentRep = 0;
    uint16_t totalRepsInGroup = 0;

    // Metrics for active step
    uint32_t stepElapsedMs = 0;
    uint32_t stepRemainingMs = 0;
    double stepElapsedValidatedDistanceKm = 0.0;
    double stepRemainingValidatedDistanceKm = 0.0;
    float stepProgressFraction = 0.0f;
    float stepRemainingFraction = 1.0f;

    // Total workout metrics
    uint32_t totalElapsedTimeMs = 0;         // Wall-clock active workout time
    uint32_t activeRunningTimeMs = 0;        // Accumulated strictly when runner dynamics speed credit enabled
    double totalValidatedDistanceKm = 0.0;   // Accumulated strictly via RunnerDynamics
    double totalElevationMeters = 0.0;
    uint32_t avgHeartRateBpm = 0;
    uint8_t maxHeartRateBpm = 0;
    float maxSpeedKmh = 0.0f;
    bool heartRateEverValid = false;

    // Target command intent
    bool hasSpeedTarget = false;
    float targetSpeedKmh = 0.0f;
    bool hasInclineTarget = false;
    float targetInclinePct = 0.0f;

    // Special runtime modifiers
    bool isPartialDrag = false;
    uint8_t partialDragCount = 0;
    bool isRestExtended = false;
    uint32_t restExtensionSeconds = 0;

    // Stop hierarchy & continuation
    uint8_t physicalStopCount = 0;
    bool continuationWindowActive = false;
    uint32_t continuationWindowRemainingMs = 0;
    uint32_t completionAutoFinalizeRemainingMs = 0;
    bool isEmergencyStopped = false;
    bool wasEmergencyStopped = false;

    // Remaining-drag speed adjustment
    bool speedAdjustmentPromptActive = false;
    bool rampPreFireActive = false;
    bool awaitingRestartSpeed = false;
    uint8_t rampPreFireTargetStepIndex = UINT8_MAX;
    bool rampPreFireSpeedChanging = false;
    bool rampPreFireInclineChanging = false;
    bool rampCancelable = false;
    float suggestedSpeedDeltaKmh = 0.0f;
    float appliedWorkSpeedShiftKmh = 0.0f;
    uint32_t speedAdjustmentPromptExpiresMs = 0;
    uint32_t actualStepDurationsMs[MAX_EXPANDED_WORKOUT_STEPS] = {};

    // Speed profile history & manual prefix visualization
    bool hasManualPrefix = false;
    uint32_t manualDurationMs = 0;
    uint8_t manualSpeedProfile[SPEED_PROFILE_SAMPLES_PER_STEP] = {};
    uint8_t activeStepSpeedProfile[SPEED_PROFILE_SAMPLES_PER_STEP] = {};
    uint8_t completedStepProfilesCount = 0;
    uint8_t completedStepProfiles[MAX_COMPLETED_STEP_PROFILES][SPEED_PROFILE_SAMPLES_PER_STEP] = {};

    // Diagnostics & Sequence
    uint32_t snapshotTimestampMs = 0;
    uint32_t snapshotSequence = 0;
    bool freshSessionStarted = false;
};

const char* workoutSessionStateName(WorkoutSessionState state);

} // namespace stridecontrol


