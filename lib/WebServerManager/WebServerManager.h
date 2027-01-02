#pragma once

#include <Arduino.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <esp_system.h>
#include "NetworkManager.h"
#include "ITelemetryProvider.h"
#include "ControlCommand.h"
#include "SettingsService.h"

namespace stridecontrol {

const char* resetReasonToString(esp_reset_reason_t reason);
esp_reset_reason_t getBootResetReason();
int getBootResetCode();
const char* getBootResetReasonName();
void updatePanicBreadcrumb(uint32_t uptimeSec, uint32_t freeHeap, uint32_t maxAllocHeap,
                           uint8_t csafeState, uint8_t sessionState, const char* tag);

#if defined(STRIDECONTROL_TESTBENCH)
class TestbenchControlRuntime;
#endif
class SystemManager;
class HeartRateClient;
class SpeedSensor;
class SessionSeriesRecorder;

class WebServerManager {
public:
    struct BackupSnapshot {
        bool valid{false};
        uint32_t capturedAtMs{0};
        SpeedConfig speed{};
        InclineConfig incline{};
        MaintenanceConfig maintenance{};
        RampCalibrationConfig ramp{};
        HoldCalibrationConfig hold{};
        bool bleStackEnabled{true};
        SystemSettingsPtr settings{nullptr};
    };

    explicit WebServerManager(uint16_t port = 80);
    ~WebServerManager();

    // Non-copyable
    WebServerManager(const WebServerManager&) = delete;
    WebServerManager& operator=(const WebServerManager&) = delete;

    bool begin(const ITelemetryProvider* telemetryProvider = nullptr, IControlCommandStager* commandStager = nullptr);
    void attachCommandStager(IControlCommandStager* commandStager);
    void attachSystemManager(SystemManager* systemManager);
    void attachHeartRateClient(HeartRateClient* hrClient);
    void attachSpeedSensor(SpeedSensor* speedSensor);
    void attachSeriesRecorder(SessionSeriesRecorder* seriesRecorder);
#if defined(STRIDECONTROL_TESTBENCH)
    void attachSimulatorRuntime(TestbenchControlRuntime* simRuntime);
#endif
    void end();
    bool isRunning() const { return running_; }

    void captureLastKnownGoodSnapshot();
    bool rollbackToLastKnownGood(char* errBuf = nullptr, size_t errBufLen = 0);
    const BackupSnapshot& getLastKnownGoodSnapshot() const { return lastKnownGoodSnapshot_; }

private:
    void registerRoutes();

    AsyncWebServer server_;
    const ITelemetryProvider* telemetryProvider_{nullptr};
    IControlCommandStager* commandStager_{nullptr};
    SystemManager* systemManager_{nullptr};
    HeartRateClient* hrClient_{nullptr};
    SpeedSensor* speedSensor_{nullptr};
    SessionSeriesRecorder* seriesRecorder_{nullptr};
#if defined(STRIDECONTROL_TESTBENCH)
    TestbenchControlRuntime* simRuntime_{nullptr};
#endif
    BackupSnapshot lastKnownGoodSnapshot_{};
    bool running_{false};
};

} // namespace stridecontrol
