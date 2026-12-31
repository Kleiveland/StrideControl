#pragma once

#include <cstdint>
#include "../WorkoutEngine/WorkoutExecutionTypes.h"
#include "../WorkoutSession/WorkoutSessionTypes.h"
#include "../CsafeInterface/CsafeTypes.h"

namespace stridecontrol {

/**
 * @brief Thread-safe, copy-based telemetry payload consumed by WebServerManager.
 */
struct TelemetryReport {
    uint32_t timestampMs = 0;
    bool authority = false;
    bool connectionWarningActive = false;
    bool estopActive = false;
    bool isEmergencyStopped = false;
    float actualSpeedKmh = 0.0f;
    float actualInclinePct = 0.0f;
    bool inclineMoving = false;
    bool inclinePositionTrusted = false;
    CsafeState csafe{};
    double runnerDistanceKm = 0.0;
    const char* sessionState = "Idle";
    uint8_t stepIndex = 0;
    uint32_t stepRemainingMs = 0;
    uint32_t stepElapsedMs = 0;
    float targetSpeedKmh = 0.0f;
    float targetInclinePct = 0.0f;
    bool hasSpeedTarget = false;
    bool hasInclineTarget = false;
    const char* speedAdjustState = "idle";
    const char* inclineAdjustState = "idle";
    float runnerSpeedKmh = 0.0f;
    float runnerCadenceSpm = 0.0f;
    bool runnerCadenceValid = false;
    double beltDistanceKm = 0.0;
    const char* runnerPresence = "UNKNOWN";
    uint8_t runnerDistancePauseReason = 0;
    float imuRelativeAngleDeg = 0.0f;
    bool imuDeckAngleValid = false;
    bool imuDataValid = false;
    uint32_t droppedEventsCount = 0;
    uint8_t heartRateBpm = 0;
    bool heartRateValid = false;
    bool heartRateConnected = false;
    uint32_t totalElapsedTimeMs = 0;
    double totalElevationMeters = 0.0;
    double totalValidatedDistanceKm = 0.0;
    uint8_t activeUserId = 0;
    bool hasActiveUser = false;
    StepRole currentRole = StepRole::WARMUP;
    bool hasUpcomingDragStep = false;
    float stepTargetSpeedKmh = 0.0f;
    bool stepSetIncline = false;
    uint32_t avgHeartRateBpm = 0;
    uint8_t maxHeartRateBpm = 0;
    float maxSpeedKmh = 0.0f;
    bool heartRateEverValid = false;
    uint16_t workoutId = 0;
    uint8_t totalStepCount = 0;
    float stepProgressFraction = 0.0f;
    bool speedAdjustmentPromptActive = false;
    float suggestedSpeedDeltaKmh = 0.0f;
    uint32_t speedAdjustmentPromptExpiresMs = 0;
    bool rampPreFireActive = false;
    bool awaitingRestartSpeed = false;
    bool rampPreFireSpeedChanging = false;
    bool rampPreFireInclineChanging = false;
    bool rampCancelable = false;
    bool continuationWindowActive = false;
    uint32_t continuationWindowRemainingMs = 0;
    uint32_t completionAutoFinalizeRemainingMs = 0;
    uint32_t actualStepDurationsMs[MAX_EXPANDED_WORKOUT_STEPS] = {};
    bool hasManualPrefix = false;
    uint32_t manualDurationMs = 0;
    uint8_t manualSpeedProfile[SPEED_PROFILE_SAMPLES_PER_STEP] = {};
    uint8_t activeStepSpeedProfile[SPEED_PROFILE_SAMPLES_PER_STEP] = {};
    uint8_t completedStepProfilesCount = 0;
    uint8_t completedStepProfiles[MAX_COMPLETED_STEP_PROFILES][SPEED_PROFILE_SAMPLES_PER_STEP] = {};
    uint64_t maintenanceDistanceMeters = 0;
    uint64_t maintenanceTimeSeconds = 0;
    bool maintenanceSavePending = false;

    // Passive physical macro-button observation (QuickStart/Stop/Speed+/-/Incline+/-)
    const char* lastPhysicalButtonName = nullptr;  ///< nullptr = no event received yet
    const char* lastPhysicalButtonAction = nullptr;
    uint32_t lastPhysicalButtonTimestampMs = 0;
    uint32_t lastPhysicalButtonDurationMs = 0;
    uint32_t physicalButtonCount = 0;
};

/**
 * @brief Agnostic provider interface for real-time telemetry feeding REST & WebSockets.
 */
class ITelemetryProvider {
public:
    virtual ~ITelemetryProvider() = default;
    virtual bool getTelemetry(TelemetryReport& report) const = 0;
};

} // namespace stridecontrol
