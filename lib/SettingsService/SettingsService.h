#pragma once
#ifndef STRIDECONTROL_SETTINGSSERVICE_H
#define STRIDECONTROL_SETTINGSSERVICE_H

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "SettingsServiceTypes.h"
#include "SettingsTypes.h"
#include <ArduinoJson.h>

namespace stridecontrol {

struct SystemSettingsDeleter {
    void operator()(SystemSettings* p) const;
};

using SystemSettingsPtr = std::unique_ptr<SystemSettings, SystemSettingsDeleter>;

SystemSettingsPtr makeSystemSettings();

class SettingsService {
public:
    static SettingsService& instance();

    SettingsService();
    ~SettingsService();

    SettingsService(const SettingsService&) = delete;
    SettingsService& operator=(const SettingsService&) = delete;

    void begin();

    // =======================================================================
    // HARDWARE NVS CONFIGURATION (Backwards-Compatible API)
    // =======================================================================
    SystemConfig loadAll();
    InclineConfig getInclineConfig();
    SpeedConfig getSpeedConfig();
    MaintenanceConfig getMaintenanceConfig();
    MaintenanceConfig getCachedMaintenanceConfig() const;
    RampCalibrationConfig getRampCalibrationConfig();
    HoldCalibrationConfig getHoldCalibrationConfig();
    bool saveInclineConfig(const InclineConfig& config);
    bool saveSpeedConfig(const SpeedConfig& config);
    bool updateSpeedConfigAtomic(const std::function<bool(SpeedConfig&)>& mutator, SpeedConfig* outSaved = nullptr);
    bool saveSpeedSensorCalibrationFactor(float factor);
    bool saveSpeedSensorKmhPerHz(float value);
    bool saveMaintenanceConfig(const MaintenanceConfig& config);
    bool saveMaintenanceTotals(uint64_t totalDistanceMeters, uint64_t totalTimeSeconds);
    bool saveRampCalibrationConfig(const RampCalibrationConfig& config);
    bool saveHoldCalibrationConfig(const HoldCalibrationConfig& config);
    bool getBleStackEnabled();
    bool saveBleStackEnabled(bool enabled);
    bool getBleKickrRunName();
    bool saveBleKickrRunName(bool enabled);
    void factoryReset();

    uint32_t getSettingsRevision() const;
    void bumpSettingsRevision();

    // =======================================================================
    // POWER-FAIL-SAFE ATOMIC USER & WORKOUT SETTINGS (Phase D API)
    // =======================================================================
    bool loadSystemSettings();
    const SystemSettings* getActiveSettings() const;
    const WorkoutDefinition* findWorkout(uint8_t userId, uint16_t workoutId) const;
    bool updateSystemSettings(const SystemSettings& candidate, char* errBuf = nullptr, size_t errBufLen = 0);
    bool commitUsersJson();

    static bool validateSystemSettings(const SystemSettings& candidate, char* errBuf = nullptr, size_t errBufLen = 0);
    static bool validateInclineConfig(const InclineConfig& config, char* errBuf = nullptr, size_t errBufLen = 0);
    static bool validateMaintenanceConfig(const MaintenanceConfig& config, char* errBuf = nullptr, size_t errBufLen = 0);
    static bool validateRampCalibrationConfig(const RampCalibrationConfig& config, char* errBuf = nullptr, size_t errBufLen = 0);
    static bool validateHoldCalibrationConfig(const HoldCalibrationConfig& config, char* errBuf = nullptr, size_t errBufLen = 0);
    static bool validateBleConfig(const BleConfig& config, char* errBuf = nullptr, size_t errBufLen = 0);
    static void populateFactoryDefaults(SystemSettings& target);

    static void serializeSettingsJson(const SystemSettings& settings, Print& output);
    static void serializeSettingsJson(const SystemSettings& settings, String& output);
    static bool deserializeSettingsJson(const uint8_t* jsonBytes, size_t length, SystemSettings& outCandidate, char* errBuf = nullptr, size_t errBufLen = 0);

    static const char* version();

private:
    bool saveSystemSettingsAtomic(const SystemSettings& settings);
    bool recoverAndLoadSettings();
    bool loadFactorySeedFromUsersJson(SystemSettings& target);

    SemaphoreHandle_t mutex_ = nullptr;
    bool initialized_ = false;
    bool rampConfigCached_ = false;
    RampCalibrationConfig cachedRampConfig_{};
    bool holdConfigCached_ = false;
    HoldCalibrationConfig cachedHoldConfig_{};
    bool maintenanceConfigCached_ = false;
    MaintenanceConfig cachedMaintenanceConfig_{};
    mutable portMUX_TYPE maintenanceCacheMux_ = portMUX_INITIALIZER_UNLOCKED;
    std::atomic<uint32_t> settingsRevision_{0};
    SystemSettingsPtr activeSettings_;
    SystemSettingsPtr candidateSettings_;

    static constexpr const char* kNvsNamespace = "stride_cfg";
    static constexpr const char* kConfigDir = "/config";
    static constexpr const char* kSettingsFile = "/config/settings.json";
    static constexpr const char* kSettingsTmpFile = "/config/settings.json.tmp";
    static constexpr const char* kSettingsBakFile = "/config/settings.json.bak";
    static constexpr const char* kUsersSeedFile = "/config/users.json";
};

} // namespace stridecontrol

#endif // STRIDECONTROL_SETTINGSSERVICE_H
