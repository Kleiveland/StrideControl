#pragma once

#include <cstdint>
#include "../SpeedSensor/SpeedSensorTypes.h"
#include "../InclineSensor/InclineSensorTypes.h"
#include "../ImuInterface/ImuTypes.h"
#include "../RunnerDynamics/RunnerDynamicsTypes.h"
#include "../InclineVerifier/InclineVerifierTypes.h"
#include "../DiagnosticsService/DiagnosticsServiceTypes.h"
#include "../BluetoothTypes/BluetoothTypes.h"
#include "../CsafeInterface/CsafeTypes.h"
#include "../SettingsService/SettingsTypes.h"
#include "../WorkoutSession/WorkoutSessionTypes.h"

namespace stridecontrol {

/**
 * @brief Cross-core status of the most recent console command execution.
 */
struct CommandExecutionStatus {
    bool lastCommandAborted = false;
    uint32_t abortedRequestId = 0; // requestId of the aborted command, for de-duplication
};

struct MaintenanceSnapshot {
    uint64_t totalDistanceMeters = 0;
    uint64_t totalTimeSeconds = 0;
    bool savePending = false;
};

/**
 * @brief Pure passive Data Transfer Object (DTO) capturing the physical
 *        hardware sensor state, verification state, system health, and BLE telemetry.
 *
 * Designed with pure value semantics, zero dynamic heap allocation,
 * and zero runtime logic for safe, fast cross-core duplication.
 */
struct ApplicationSnapshot {
    uint32_t timestampMs = 0;
    uint32_t sequenceNumber = 0;

    SpeedSensorState speed{};
    InclineState incline{};
    CsafeState csafe{};
    ImuState imu{};
    RunnerDynamicsState runner{};
    InclineVerifierState inclineVerifier{};
    SystemHealthSnapshot health{};

    HeartRateState heartRate{};
    BleState ble{};
    CommandExecutionStatus commandExecutionStatus{};
    MaintenanceSnapshot maintenance{};

    // Session Telemetry (e.g. for FTMS Training Status & Treadmill Data)
    bool sessionActive = false;
    WorkoutSessionState sessionState = WorkoutSessionState::Idle;
    StepRole currentRole = StepRole::WARMUP;
    double sessionValidatedDistanceKm = 0.0;
    double sessionElevationMeters = 0.0;
    uint32_t sessionElapsedTimeMs = 0;
};

} // namespace stridecontrol
