#pragma once
#ifndef STRIDECONTROL_SETTINGSSERVICETYPES_H
#define STRIDECONTROL_SETTINGSSERVICETYPES_H

#include <cstdint>
#include <cstddef>
#include <array>
#include "../InclineCalibration/InclineCalibrationTypes.h"

namespace stridecontrol {

constexpr size_t kMaxSpeedCalibrationPoints = 10;

/**
 * @brief Individual physical-to-command speed calibration point.
 *
 * Represents an empirical observation: When commanding 'treadmillCommandKmh'
 * to the console, the physical belt tachometer measured 'measuredPhysicalSpeedKmh'.
 */
struct SpeedCalibrationPoint {
    float measuredPhysicalSpeedKmh = 0.0f; // Physical belt speed measured by SpeedSensor (X-axis)
    float treadmillCommandKmh = 0.0f;      // Treadmill console command injected to O2 (Y-axis)
};

/**
 * @brief Speed subsystem persistent calibration and configuration.
 */
struct SpeedConfig {
    std::array<SpeedCalibrationPoint, kMaxSpeedCalibrationPoints> points{};
    uint8_t pointCount = 0;
    bool commandMapValid = false;
    float maxAchievableSpeedKmh = 25.0f;
    bool maxAchievableSpeedVerified = false;
    float sensorCalibrationFactor = 1.02475f;
    float kmhPerHz = 1.1148f;
};

/**
 * @brief Hardware utilization and odometer maintenance counters.
 */
struct MaintenanceConfig {
    uint64_t totalDistanceMeters = 0;
    uint64_t totalTimeSeconds = 0;
    char lastLubricationDate[16] = "";
    uint64_t lastLubricationTimeSeconds = 0;
    uint32_t lubricationIntervalHours = 50;
    uint32_t lubricationIntervalDays = 60;
};

/**
 * @brief Belt acceleration and deceleration ramp calibration configuration.
 */
struct RampCalibrationConfig {
    uint32_t deadTimeMs = 500;
    float accelMsPerKmh[3] = {2046.0f, 1880.0f, 1917.0f}; // Measured on Sportsmaster T610
    float decelMsPerKmh[3] = {3350.0f, 2355.0f, 2753.0f}; // Measured on Sportsmaster T610
    float loadMultiplier = 1.15f;
    bool calibrated = false;
    CalibrationSource source = CalibrationSource::Unknown;
    uint32_t calibratedAtMs = 0; // millis() timestamp of the save that produced this data
};

/**
 * @brief Physical hold-button autorepeat calibration for one axis/direction.
 *
 * Models T610 keypad hold behavior:
 *   steps = 1 (on Pressed) + floor((heldMs - initialDelayMs) / repeatStepMs)
 */
struct HoldAxisCalibration {
    uint16_t initialDelayMs = 1100;
    uint16_t repeatStepMs   = 112;
    constexpr HoldAxisCalibration() = default;
    constexpr HoldAxisCalibration(uint16_t d, uint16_t r) : initialDelayMs(d), repeatStepMs(r) {}
};

/**
 * @brief Persistent hold-button calibration for Speed +/- and Incline +/-.
 */
struct HoldCalibrationConfig {
    HoldAxisCalibration speedUp     = HoldAxisCalibration(1100, 112); // Verified T610 defaults (7 holds)
    HoldAxisCalibration speedDown   = HoldAxisCalibration(1100, 113); // Verified T610 defaults (3 holds)
    HoldAxisCalibration inclineUp   = HoldAxisCalibration(1038, 112); // Verified T610 defaults (3 holds)
    HoldAxisCalibration inclineDown = HoldAxisCalibration(1100, 113); // Verified T610 defaults (3 holds)
    bool calibrated = false;
};

/**
 * @brief Persistent Bluetooth subsystem configuration.
 */
struct BleConfig {
    char preferredHrMac[18] = "";                          // Target HR sensor MAC ("AA:BB:CC:DD:EE:FF" or empty)
    bool autoConnectHr = true;                             // Auto-connect to preferred HR sensor
    char advertisedDeviceName[32] = "Sportsmaster T610";   // Advertised peripheral name
    bool enableFtms = true;                                // Enable FTMS Treadmill Service (0x1826)
    bool enableRscFootpod = false;                         // Enable RSC Footpod Service (0x1814, default disabled)
    uint8_t ftmsNotifyRateHz = 2;                          // FTMS notification frequency (1-4 Hz)
    uint8_t rscNotifyRateHz = 2;                           // RSC notification frequency (1-4 Hz)
};

/**
 * @brief Aggregate system configuration holding all subsystem settings.
 */
struct SystemConfig {
    InclineConfig incline{};
    SpeedConfig speed{};
    MaintenanceConfig maintenance{};
    BleConfig ble{};
};

} // namespace stridecontrol

#endif // STRIDECONTROL_SETTINGSSERVICETYPES_H
