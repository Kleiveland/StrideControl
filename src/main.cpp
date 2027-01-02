#include <Arduino.h>
#include "FileSystemManager.h"
#include "SettingsService.h"
#include "DiagnosticsLog.h"
#include "NetworkManager.h"
#include "WebServerManager.h"
#include "OtaManager.h"
#include "SessionSeriesRecorder.h"

#if defined(STRIDECONTROL_TESTBENCH)
#include "TestbenchControlRuntime.h"
#else
// Core Control & Domain Dependencies
#include "ConsoleInterface.h"
#include "SpeedCalibration.h"
#include "DiagnosticsService.h"
#include "SpeedSensor.h"
#include "InclineSensor.h"
#include "ApplicationOrchestrator.h"
#include "SystemManager.h"

// Additional Production Sensor Dependencies
#include "ImuInterface.h"
#include "CsafeInterface.h"
#include "RunnerDynamics.h"
#include "InclineVerifier.h"
#include "MaintenanceService.h"
#include "BleManager.h"
#include "HeartRateClient.h"
#include "RscService.h"
#include "FtmsService.h"
#include "HeartRateService.h"
#endif

static stridecontrol::NetworkManager s_networkManager;
static stridecontrol::WebServerManager s_webServerManager;
static stridecontrol::SessionSeriesRecorder s_sessionSeriesRecorder;

#if defined(STRIDECONTROL_TESTBENCH)
static stridecontrol::TestbenchControlRuntime s_testbenchRuntime;

class TestbenchTelemetryProvider : public stridecontrol::ITelemetryProvider {
public:
    explicit TestbenchTelemetryProvider(stridecontrol::TestbenchControlRuntime& runtime)
        : runtime_(runtime) {}

    bool getTelemetry(stridecontrol::TelemetryReport& report) const override {
        const uint32_t nowMs = millis();
        const stridecontrol::TestbenchTelemetry telem = runtime_.getTelemetry(nowMs);
        report.timestampMs = telem.snapshot.timestampMs;
        report.authority = telem.authoritative;
        report.connectionWarningActive = runtime_.isConnectionWarningActive();
        report.estopActive = runtime_.isEmergencyStopActive();
        report.isEmergencyStopped = telem.sessionSnapshot.isEmergencyStopped;
        report.actualSpeedKmh = telem.snapshot.speed.speedKmh;
        report.actualInclinePct = telem.snapshot.incline.estimatedInclinePct;
        report.inclineMoving = telem.snapshot.incline.moving;
        report.inclinePositionTrusted = telem.snapshot.incline.positionTrusted;
        report.csafe = telem.snapshot.csafe;
        report.runnerDistanceKm = telem.snapshot.runner.validatedDistanceKm;
        report.sessionState = stridecontrol::workoutSessionStateName(telem.sessionSnapshot.state);
        report.stepIndex = telem.sessionSnapshot.currentStepIndex;
        report.stepRemainingMs = telem.sessionSnapshot.stepRemainingMs;
        report.stepElapsedMs = telem.sessionSnapshot.stepElapsedMs;
        const stridecontrol::StagedTargets staged = runtime_.getStagedTargets();
        report.targetSpeedKmh = telem.sessionSnapshot.hasSpeedTarget ? telem.sessionSnapshot.targetSpeedKmh : staged.speedKmh;
        report.targetInclinePct = telem.sessionSnapshot.hasInclineTarget ? static_cast<float>(telem.sessionSnapshot.targetInclinePct) : staged.inclinePct;
        report.hasSpeedTarget = telem.sessionSnapshot.hasSpeedTarget;
        report.hasInclineTarget = telem.sessionSnapshot.hasInclineTarget;
        {
            float reqSpd = 0.0f, reqInc = 0.0f; bool reqSpdActive = false, reqIncActive = false;
            runtime_.getRequestedTargets(reqSpd, reqSpdActive, reqInc, reqIncActive);
            if (!report.hasSpeedTarget) {
                if (staged.pendingSpeed)  { report.targetSpeedKmh = staged.speedKmh; report.hasSpeedTarget = true; }
                else if (reqSpdActive)    { report.targetSpeedKmh = reqSpd;          report.hasSpeedTarget = true; }
            }
            if (!report.hasInclineTarget) {
                if (staged.pendingIncline) { report.targetInclinePct = staged.inclinePct; report.hasInclineTarget = true; }
                else if (reqIncActive)     { report.targetInclinePct = reqInc;            report.hasInclineTarget = true; }
            }
        }
        report.runnerSpeedKmh = telem.snapshot.runner.runnerSpeedKmh;
        report.runnerCadenceSpm = telem.snapshot.runner.smoothedCadenceSpm;
        report.runnerCadenceValid = telem.snapshot.runner.cadenceValid;
        report.imuRelativeAngleDeg = telem.snapshot.imu.relativeDeckAngleDeg;
        report.imuDeckAngleValid = telem.snapshot.imu.deckAngleValid;
        report.imuDataValid = telem.snapshot.imu.dataValid;
        report.beltDistanceKm = runtime_.getComposite().getVirtualTreadmill().getOdometerKm();
        const auto runnerLoc = runtime_.getComposite().getVirtualTreadmill().getRunnerLocation();
        const auto runnerPresence = telem.snapshot.runner.presence;
        if (runnerPresence == stridecontrol::RunnerPresence::Active) {
            report.runnerPresence = "ACTIVE";
        } else if (runnerLoc == stridecontrol::VirtualRunnerLocation::OnBelt) {
            report.runnerPresence = "Present / OnBelt";
        } else if (runnerLoc == stridecontrol::VirtualRunnerLocation::OnSideRails) {
            report.runnerPresence = "SIDE_RAILS";
        } else {
            report.runnerPresence = stridecontrol::runnerPresenceName(runnerPresence);
        }
        report.runnerDistancePauseReason = static_cast<uint8_t>(telem.snapshot.runner.distancePauseReason);
        report.droppedEventsCount = runtime_.getComposite().getDroppedEventsCount();
        report.heartRateBpm = telem.snapshot.heartRate.heartRateBpm;
        report.heartRateValid = telem.snapshot.heartRate.heartRateValid;
        report.heartRateConnected = (telem.snapshot.heartRate.connectionState == stridecontrol::HeartRateConnectionState::Connected);
        report.totalElapsedTimeMs = telem.sessionSnapshot.totalElapsedTimeMs;
        report.totalElevationMeters = telem.sessionSnapshot.totalElevationMeters;
        report.totalValidatedDistanceKm = telem.sessionSnapshot.totalValidatedDistanceKm;
        report.activeUserId = telem.sessionSnapshot.activeUserId;
        report.hasActiveUser = telem.sessionSnapshot.hasActiveUser;
        report.currentRole = telem.sessionSnapshot.currentRole;
        report.hasUpcomingDragStep = telem.sessionSnapshot.hasUpcomingDragStep;
        report.stepTargetSpeedKmh = (telem.sessionSnapshot.currentStep.speedMode == stridecontrol::SpeedMode::FIXED)
            ? telem.sessionSnapshot.currentStep.targetSpeedKmh
            : 0.0f;
        report.stepSetIncline = telem.sessionSnapshot.currentStep.setIncline;
        report.avgHeartRateBpm = telem.sessionSnapshot.avgHeartRateBpm;
        report.maxHeartRateBpm = telem.sessionSnapshot.maxHeartRateBpm;
        report.maxSpeedKmh = telem.sessionSnapshot.maxSpeedKmh;
        report.heartRateEverValid = telem.sessionSnapshot.heartRateEverValid;
        report.workoutId = telem.sessionSnapshot.workoutId;
        report.totalStepCount = telem.sessionSnapshot.totalStepCount;
        report.stepProgressFraction = telem.sessionSnapshot.stepProgressFraction;
        report.speedAdjustmentPromptActive = telem.sessionSnapshot.speedAdjustmentPromptActive;
        report.suggestedSpeedDeltaKmh = telem.sessionSnapshot.suggestedSpeedDeltaKmh;
        report.speedAdjustmentPromptExpiresMs = telem.sessionSnapshot.speedAdjustmentPromptExpiresMs;
        report.rampPreFireActive = telem.sessionSnapshot.rampPreFireActive;
        report.awaitingRestartSpeed = telem.sessionSnapshot.awaitingRestartSpeed;
        report.rampPreFireSpeedChanging = telem.sessionSnapshot.rampPreFireSpeedChanging;
        report.rampPreFireInclineChanging = telem.sessionSnapshot.rampPreFireInclineChanging;
        report.rampCancelable = telem.sessionSnapshot.rampCancelable;
        report.continuationWindowActive = telem.sessionSnapshot.continuationWindowActive;
        report.continuationWindowRemainingMs = telem.sessionSnapshot.continuationWindowRemainingMs;
        report.completionAutoFinalizeRemainingMs = telem.sessionSnapshot.completionAutoFinalizeRemainingMs;
        memcpy(report.actualStepDurationsMs, telem.sessionSnapshot.actualStepDurationsMs, sizeof(report.actualStepDurationsMs));
        report.hasManualPrefix = telem.sessionSnapshot.hasManualPrefix;
        report.manualDurationMs = telem.sessionSnapshot.manualDurationMs;
        memcpy(report.manualSpeedProfile, telem.sessionSnapshot.manualSpeedProfile, sizeof(report.manualSpeedProfile));
        memcpy(report.activeStepSpeedProfile, telem.sessionSnapshot.activeStepSpeedProfile, sizeof(report.activeStepSpeedProfile));
        report.completedStepProfilesCount = telem.sessionSnapshot.completedStepProfilesCount;
        memcpy(report.completedStepProfiles, telem.sessionSnapshot.completedStepProfiles, sizeof(report.completedStepProfiles));
        report.maintenanceDistanceMeters = telem.snapshot.maintenance.totalDistanceMeters;
        report.maintenanceTimeSeconds = telem.snapshot.maintenance.totalTimeSeconds;
        report.maintenanceSavePending = telem.snapshot.maintenance.savePending;
        report.speedAdjustState = "idle";
        report.inclineAdjustState = "idle";
        runtime_.getLastPhysicalButton(
            report.lastPhysicalButtonName, report.lastPhysicalButtonAction,
            report.lastPhysicalButtonTimestampMs, report.lastPhysicalButtonDurationMs,
            report.physicalButtonCount);
        return true;
    }

private:
    stridecontrol::TestbenchControlRuntime& runtime_;
};
static TestbenchTelemetryProvider s_telemetryProvider(s_testbenchRuntime);

#else
// Global Hardware & Control Instances
static stridecontrol::ConsoleInterface s_console;
static stridecontrol::SpeedCalibration s_speedCalibration;
static stridecontrol::DiagnosticsService s_diagnosticsService;
static stridecontrol::SpeedSensor s_speedSensor;
static stridecontrol::InclineSensor s_inclineSensor;
static stridecontrol::ApplicationOrchestrator s_orchestrator;
static stridecontrol::SystemManager s_systemManager(s_console, s_speedCalibration, s_diagnosticsService);

#if !defined(STRIDECONTROL_TESTBENCH)
static stridecontrol::ImuInterface s_imuInterface;
static stridecontrol::CsafeInterface s_csafeInterface;
static stridecontrol::RunnerDynamics s_runnerDynamics;
static stridecontrol::InclineVerifier s_inclineVerifier;
static stridecontrol::MaintenanceService s_maintenanceService;
static stridecontrol::BleManager s_bleManager;
static stridecontrol::HeartRateClient s_heartRateClient;
static stridecontrol::RscService s_rscService;
static stridecontrol::FtmsService s_ftmsService;
static stridecontrol::HeartRateService s_heartRateService;

static stridecontrol::InclineVerificationCommandInput provideProductionInclineCommandContext(void* context) {
    if (context == nullptr) {
        return stridecontrol::InclineVerificationCommandInput{};
    }
    const auto* mgr = static_cast<const stridecontrol::SystemManager*>(context);
    return mgr->getInclineVerificationCommandInput();
}

static stridecontrol::CommandExecutionStatus provideProductionCommandExecutionStatus(void* context) {
    if (context == nullptr) {
        return stridecontrol::CommandExecutionStatus{};
    }
    const auto* mgr = static_cast<const stridecontrol::SystemManager*>(context);
    return mgr->getCommandExecutionStatus();
}

static stridecontrol::SessionTelemetryInput provideProductionSessionTelemetry(void* context) {
    if (context == nullptr) {
        return stridecontrol::SessionTelemetryInput{};
    }
    const auto* mgr = static_cast<const stridecontrol::SystemManager*>(context);
    const stridecontrol::WorkoutSessionSnapshot sessSnap = mgr->getControlRuntime().getSessionSnapshot();
    stridecontrol::SessionTelemetryInput input{};
    input.sessionActive = sessSnap.active;
    input.sessionState = sessSnap.state;
    input.currentRole = sessSnap.currentRole;
    input.totalValidatedDistanceKm = sessSnap.totalValidatedDistanceKm;
    input.totalElevationMeters = sessSnap.totalElevationMeters;
    input.totalElapsedTimeMs = sessSnap.totalElapsedTimeMs;
    return input;
}
#endif

class ProductionTelemetryProvider : public stridecontrol::ITelemetryProvider {
public:
    ProductionTelemetryProvider(
        stridecontrol::ApplicationOrchestrator& orchestrator,
        stridecontrol::SystemManager& systemManager
    ) : orchestrator_(orchestrator), systemManager_(systemManager) {}

    bool getTelemetry(stridecontrol::TelemetryReport& report) const override {
        const uint32_t nowMs = millis();
        const stridecontrol::ApplicationSnapshot snap = orchestrator_.getSnapshot();
        const stridecontrol::WorkoutSessionSnapshot sessSnap =
            systemManager_.getControlRuntime().getSessionSnapshot();
        const stridecontrol::StagedTargets staged =
            systemManager_.getControlRuntime().getStagedTargets();

        report.timestampMs = snap.timestampMs;
        report.authority = stridecontrol::ControlRuntime::isSnapshotAuthoritative(snap, nowMs);
        report.connectionWarningActive = systemManager_.getControlRuntime().isConnectionWarningActive();
        report.estopActive = systemManager_.getControlRuntime().isEmergencyStopActive();
        report.isEmergencyStopped = sessSnap.isEmergencyStopped;
        report.actualSpeedKmh = snap.speed.speedKmh;
        report.actualInclinePct = snap.incline.estimatedInclinePct;
        report.inclineMoving = snap.incline.moving;
        report.inclinePositionTrusted = snap.incline.positionTrusted;
        report.csafe = snap.csafe;
        report.runnerDistanceKm = snap.runner.validatedDistanceKm;
        report.sessionState = stridecontrol::workoutSessionStateName(sessSnap.state);
        report.stepIndex = sessSnap.currentStepIndex;
        report.stepRemainingMs = sessSnap.stepRemainingMs;
        report.stepElapsedMs = sessSnap.stepElapsedMs;
        report.targetSpeedKmh = sessSnap.hasSpeedTarget ? sessSnap.targetSpeedKmh : staged.speedKmh;
        report.targetInclinePct = sessSnap.hasInclineTarget ? static_cast<float>(sessSnap.targetInclinePct) : staged.inclinePct;
        report.hasSpeedTarget = sessSnap.hasSpeedTarget;
        report.hasInclineTarget = sessSnap.hasInclineTarget;
        report.speedAdjustState = systemManager_.getControlRuntime().getSpeedManualAdjustState(snap.timestampMs);
        report.inclineAdjustState = systemManager_.getControlRuntime().getInclineManualAdjustState(snap.timestampMs);
        {
            float reqSpd = 0.0f, reqInc = 0.0f; bool reqSpdActive = false, reqIncActive = false;
            systemManager_.getControlRuntime().getRequestedTargets(reqSpd, reqSpdActive, reqInc, reqIncActive);
            const auto ctrlSnap = systemManager_.getControlRuntime().getControllerSnapshot();
            if (!report.hasSpeedTarget) {
                if (staged.pendingSpeed)  { report.targetSpeedKmh = staged.speedKmh; report.hasSpeedTarget = true; }
                else if (reqSpdActive)    { report.targetSpeedKmh = reqSpd;          report.hasSpeedTarget = true; }
                else if (ctrlSnap.physicalSpeedTargetValid && ctrlSnap.acceptedPhysicalSpeedTargetKmh >= 0.5f) {
                    report.targetSpeedKmh = ctrlSnap.acceptedPhysicalSpeedTargetKmh;
                    report.hasSpeedTarget = true;
                }
            }
            if (!report.hasInclineTarget) {
                if (staged.pendingIncline) { report.targetInclinePct = staged.inclinePct; report.hasInclineTarget = true; }
                else if (reqIncActive)     { report.targetInclinePct = reqInc;            report.hasInclineTarget = true; }
                else if (ctrlSnap.inclineTargetValid) {
                    report.targetInclinePct = ctrlSnap.acceptedInclineTargetPct;
                    report.hasInclineTarget = true;
                }
            }
        }
        report.runnerSpeedKmh = snap.runner.runnerSpeedKmh;
        report.runnerCadenceSpm = snap.runner.smoothedCadenceSpm;
        report.runnerCadenceValid = snap.runner.cadenceValid;
        report.imuRelativeAngleDeg = snap.imu.relativeDeckAngleDeg;
        report.imuDeckAngleValid = snap.imu.deckAngleValid;
        report.imuDataValid = snap.imu.dataValid;
        report.beltDistanceKm = snap.runner.validatedDistanceKm;
        report.runnerPresence = stridecontrol::runnerPresenceName(snap.runner.presence);
        report.runnerDistancePauseReason = static_cast<uint8_t>(snap.runner.distancePauseReason);
        report.droppedEventsCount = 0;
        report.heartRateBpm = snap.heartRate.heartRateBpm;
        report.heartRateValid = snap.heartRate.heartRateValid;
        report.heartRateConnected = (snap.heartRate.connectionState == stridecontrol::HeartRateConnectionState::Connected);
        report.totalElapsedTimeMs = sessSnap.totalElapsedTimeMs;
        report.totalElevationMeters = sessSnap.totalElevationMeters;
        report.totalValidatedDistanceKm = sessSnap.totalValidatedDistanceKm;
        report.activeUserId = sessSnap.activeUserId;
        report.hasActiveUser = sessSnap.hasActiveUser;
        report.currentRole = sessSnap.currentRole;
        report.hasUpcomingDragStep = sessSnap.hasUpcomingDragStep;
        report.stepTargetSpeedKmh = (sessSnap.currentStep.speedMode == stridecontrol::SpeedMode::FIXED)
            ? sessSnap.currentStep.targetSpeedKmh
            : 0.0f;
        report.stepSetIncline = sessSnap.currentStep.setIncline;
        report.avgHeartRateBpm = sessSnap.avgHeartRateBpm;
        report.maxHeartRateBpm = sessSnap.maxHeartRateBpm;
        report.maxSpeedKmh = sessSnap.maxSpeedKmh;
        report.heartRateEverValid = sessSnap.heartRateEverValid;
        report.workoutId = sessSnap.workoutId;
        report.totalStepCount = sessSnap.totalStepCount;
        report.stepProgressFraction = sessSnap.stepProgressFraction;
        report.speedAdjustmentPromptActive = sessSnap.speedAdjustmentPromptActive;
        report.suggestedSpeedDeltaKmh = sessSnap.suggestedSpeedDeltaKmh;
        report.speedAdjustmentPromptExpiresMs = sessSnap.speedAdjustmentPromptExpiresMs;
        report.rampPreFireActive = sessSnap.rampPreFireActive;
        report.awaitingRestartSpeed = sessSnap.awaitingRestartSpeed;
        report.rampPreFireSpeedChanging = sessSnap.rampPreFireSpeedChanging;
        report.rampPreFireInclineChanging = sessSnap.rampPreFireInclineChanging;
        report.rampCancelable = sessSnap.rampCancelable;
        report.continuationWindowActive = sessSnap.continuationWindowActive;
        report.continuationWindowRemainingMs = sessSnap.continuationWindowRemainingMs;
        report.completionAutoFinalizeRemainingMs = sessSnap.completionAutoFinalizeRemainingMs;
        memcpy(report.actualStepDurationsMs, sessSnap.actualStepDurationsMs, sizeof(report.actualStepDurationsMs));
        report.hasManualPrefix = sessSnap.hasManualPrefix;
        report.manualDurationMs = sessSnap.manualDurationMs;
        memcpy(report.manualSpeedProfile, sessSnap.manualSpeedProfile, sizeof(report.manualSpeedProfile));
        memcpy(report.activeStepSpeedProfile, sessSnap.activeStepSpeedProfile, sizeof(report.activeStepSpeedProfile));
        report.completedStepProfilesCount = sessSnap.completedStepProfilesCount;
        memcpy(report.completedStepProfiles, sessSnap.completedStepProfiles, sizeof(report.completedStepProfiles));
        report.maintenanceDistanceMeters = snap.maintenance.totalDistanceMeters;
        report.maintenanceTimeSeconds = snap.maintenance.totalTimeSeconds;
        report.maintenanceSavePending = snap.maintenance.savePending;
        systemManager_.getControlRuntime().getLastPhysicalButton(
            report.lastPhysicalButtonName, report.lastPhysicalButtonAction,
            report.lastPhysicalButtonTimestampMs, report.lastPhysicalButtonDurationMs,
            report.physicalButtonCount);
        return true;
    }

private:
    stridecontrol::ApplicationOrchestrator& orchestrator_;
    stridecontrol::SystemManager& systemManager_;
};
static ProductionTelemetryProvider s_telemetryProvider(s_orchestrator, s_systemManager);
#endif

void setup() {
#if !defined(STRIDECONTROL_TESTBENCH)
    // Pre-initialize X4 active-low relay/switch pins HIGH before OUTPUT to avoid a LOW glitch
    // and shrink the boot open-loop window from ~4 s to < 10 ms.
    {
        const stridecontrol::ConsoleConfig preConsoleCfg{};
        digitalWrite(preConsoleCfg.pins.speedPlusRelay, HIGH);
        pinMode(preConsoleCfg.pins.speedPlusRelay, OUTPUT);
        digitalWrite(preConsoleCfg.pins.speedMinusRelay, HIGH);
        pinMode(preConsoleCfg.pins.speedMinusRelay, OUTPUT);
        digitalWrite(preConsoleCfg.pins.inclinePlusSwitch, HIGH);
        pinMode(preConsoleCfg.pins.inclinePlusSwitch, OUTPUT);
        digitalWrite(preConsoleCfg.pins.inclineMinusSwitch, HIGH);
        pinMode(preConsoleCfg.pins.inclineMinusSwitch, OUTPUT);
    }
#endif

    Serial.begin(115200);
    delay(1000);

    // Arm OTA rollback hang guard (120 s esp_timer if booted in ESP_OTA_IMG_PENDING_VERIFY)
    stridecontrol::OtaManager::instance().beginBootGuard();

    Serial.println("==================================================");
    Serial.println("         StrideControl Firmware Initializing      ");
#if defined(STRIDECONTROL_TESTBENCH)
    Serial.println("   Profile: SEEED_XIAO_ESP32S3 (Testbench Mode)   ");
#else
    Serial.println("   Profile: ESP32-S3-DEVKITC-1-N16R8 (Production) ");
#endif
    Serial.printf("   Reset reason: %s (%d)\n", stridecontrol::getBootResetReasonName(), stridecontrol::getBootResetCode());
    stridecontrol::DiagnosticsLog::instance().addEntryf("[Boot] Reset reason: %s (%d)",
        stridecontrol::getBootResetReasonName(), stridecontrol::getBootResetCode());
    Serial.println("==================================================");

    // 1. Mount LittleFS Filesystem for UI Hosting & Configuration
    stridecontrol::FileSystemManager::instance().begin();

    // 2. Initialize Atomic Settings Service
    stridecontrol::SettingsService::instance().begin();

#if defined(STRIDECONTROL_TESTBENCH)
    // 4. Initialize Testbench Control Runtime & BLE stack before WiFi connects (Coex order)
    s_testbenchRuntime.begin();
#endif

#if !defined(STRIDECONTROL_TESTBENCH)
    // Initialize BLE stack before WiFi connects (Coex order - matches testbench fix)
    stridecontrol::BleConfig bleConfig{};
    if (stridecontrol::SettingsService::instance().getBleKickrRunName()) {
        strncpy(bleConfig.advertisedDeviceName, "KICKR RUN", sizeof(bleConfig.advertisedDeviceName) - 1);
        bleConfig.advertisedDeviceName[sizeof(bleConfig.advertisedDeviceName) - 1] = '\0';
    }
    bool bleOk = false;
    bool hrOk = false;
    if (stridecontrol::SettingsService::instance().getBleStackEnabled()) {
        s_ftmsService.setMaxSupportedSpeedKmh(
            stridecontrol::SettingsService::instance().getSpeedConfig().maxAchievableSpeedKmh);
        s_systemManager.getControlRuntime().attachFtmsService(&s_ftmsService);
        s_bleManager.attachServices(&s_rscService, &s_ftmsService, &s_heartRateService);
        bleOk = s_bleManager.begin(bleConfig);
        hrOk = s_heartRateClient.begin(bleConfig, &s_bleManager);
    } else {
        Serial.println("[BLE] Stack disabled via commissioning setting - skipping init");
    }
    Serial.printf("[BLE] BleManager begin: %s\n", bleOk ? "SUCCESS" : "FAILED");
    stridecontrol::DiagnosticsLog::instance().addEntryf("[BLE] BleManager begin: %s", bleOk ? "SUCCESS" : "FAILED");
    Serial.printf("[BLE] HeartRateClient begin: %s\n", hrOk ? "SUCCESS" : "FAILED");
    stridecontrol::DiagnosticsLog::instance().addEntryf("[BLE] HeartRateClient begin: %s", hrOk ? "SUCCESS" : "FAILED");
#endif

    // 3. Initialize Network, Series Recorder & Web Subsystems
    s_sessionSeriesRecorder.begin();
    s_webServerManager.attachSeriesRecorder(&s_sessionSeriesRecorder);
    s_networkManager.begin();
    s_webServerManager.begin(&s_telemetryProvider);

#if defined(STRIDECONTROL_TESTBENCH)
    s_webServerManager.attachSimulatorRuntime(&s_testbenchRuntime);
    s_webServerManager.attachHeartRateClient(&s_testbenchRuntime.getHeartRateClient());
    s_webServerManager.attachSpeedSensor(&s_testbenchRuntime.getSpeedSensor());

    // 5. Start Dedicated Core 0 Testbench Control Task
    const bool taskOk = s_testbenchRuntime.startControlTask();
    Serial.printf("[Testbench] TestbenchControlRuntime task start: %s\n", taskOk ? "SUCCESS" : "FAILED");
    Serial.println("[Testbench] Testbench mode active: TreadmillSimulator closed-loop host running on Core 0.");

    stridecontrol::OtaManager::instance().setEligibilityProvider([](stridecontrol::OtaEligibilityInput& out) {
        const uint32_t nowMs = millis();
        const auto telem = s_testbenchRuntime.getTelemetry(nowMs);
        out.nowMs = nowMs;
        out.speedKmh = telem.snapshot.speed.speedKmh;
        out.beltMoving = (telem.snapshot.speed.speedKmh >= 0.2f);
        out.speedValid = telem.snapshot.speed.initialized && telem.snapshot.speed.measurementValid;
        out.hasSpeedPulses = (telem.snapshot.speed.acceptedPulseCount > 0);
        out.lastSpeedPulseAgeMs = telem.snapshot.speed.lastPulseAgeMs;
        out.inclineMoving = telem.snapshot.incline.moving;
        out.controllerBusy = false;
        out.sessionActive = telem.sessionSnapshot.active;
        const auto incPhase = s_testbenchRuntime.getInclineCommissioningPhase();
        out.commissioningActive = s_testbenchRuntime.isRampTestActive() ||
                                  (incPhase != stridecontrol::InclineCommissioningPhase::Idle &&
                                   incPhase != stridecontrol::InclineCommissioningPhase::Complete &&
                                   incPhase != stridecontrol::InclineCommissioningPhase::Failed &&
                                   incPhase != stridecontrol::InclineCommissioningPhase::TimedOut &&
                                   incPhase != stridecontrol::InclineCommissioningPhase::Aborted);
        out.csafeOnline = telem.snapshot.csafe.online;
        out.csafeFresh = telem.snapshot.csafe.machineStateFresh;
        out.csafeState = static_cast<uint8_t>(telem.snapshot.csafe.qualifiedState);
        return true;
    });
    stridecontrol::OtaManager::instance().setBlePauseCallback([](bool paused) {
        s_testbenchRuntime.getHeartRateClient().setPausedForOta(paused);
        s_testbenchRuntime.getBleManager().setPausedForOta(paused);
    });
#else
    // 4. Initialize Sensors & Subsystem Orchestration
    s_console.begin();

    // Configure SpeedSensor per DESIGN_GUIDE.md §4.3 (integrated GPIO allocation): GPIO 46
    const stridecontrol::SpeedConfig spdCfg = stridecontrol::SettingsService::instance().getSpeedConfig();
    s_speedCalibration.setConfiguration(spdCfg);

    stridecontrol::SpeedSensorConfig speedConfig;
    speedConfig.inputPin = GPIO_NUM_46;
    speedConfig.useInternalPullup = false;
    speedConfig.kmhPerHz = spdCfg.kmhPerHz;
    speedConfig.calibrationFactor = spdCfg.sensorCalibrationFactor;
    const bool speedOk = s_speedSensor.begin(speedConfig);

    // Configure InclineSensor per DESIGN_GUIDE.md §4.3: GPIO 14
    // NOTE: GPIO 2 is reserved exclusively for TXS0108E OE per §4.3 - must never be reused.
    stridecontrol::InclineSensorConfig inclineConfig;
    inclineConfig.inputPin = GPIO_NUM_14;
    inclineConfig.useInternalPullup = true;
    const bool inclineOk = s_inclineSensor.begin(inclineConfig, stridecontrol::InclineCalibration{});

    Serial.printf("[Sensors] SpeedSensor begin: %s (Pin %d, %s, %.4f kmh/Hz, factor %.5f)\n",
                  speedOk ? "SUCCESS" : "FAILED", speedConfig.inputPin,
                  speedConfig.useInternalPullup ? "Pullup" : "ExtPullup",
                  speedConfig.kmhPerHz, speedConfig.calibrationFactor);
    Serial.printf("[Sensors] InclineSensor begin: %s (Pin %d, Pullup)\n", inclineOk ? "SUCCESS" : "FAILED", inclineConfig.inputPin);

    bool imuOk = false;
    for (int attempt = 0; attempt < 3 && !imuOk; ++attempt) {
        if (attempt > 0) delay(50);
        imuOk = s_imuInterface.begin();
    }
    if (imuOk) {
        const float savedImuZero = stridecontrol::SettingsService::instance().getInclineConfig().imuZeroAngleDeg;
        if (std::isfinite(savedImuZero) && savedImuZero >= -45.0f && savedImuZero <= 45.0f) {
            s_imuInterface.applyZeroAngleDeg(savedImuZero);
        }
    }
    const bool csafeOk = s_csafeInterface.begin();

    stridecontrol::RunnerDynamicsConfig runnerConfig;
    runnerConfig.speedSensorKmhPerHz = spdCfg.kmhPerHz;
    const bool runnerDynamicsOk = s_runnerDynamics.begin(runnerConfig);
    const bool inclineVerifierOk = s_inclineVerifier.begin();
    s_maintenanceService.begin(&stridecontrol::SettingsService::instance());

    Serial.printf("[Sensors] ImuInterface begin: %s\n", imuOk ? "SUCCESS" : "FAILED");
    Serial.printf("[Sensors] CsafeInterface begin: %s\n", csafeOk ? "SUCCESS" : "FAILED");
    Serial.printf("[Sensors] RunnerDynamics begin: %s\n", runnerDynamicsOk ? "SUCCESS" : "FAILED");
    Serial.printf("[Sensors] InclineVerifier begin: %s\n", inclineVerifierOk ? "SUCCESS" : "FAILED");

    stridecontrol::ApplicationOrchestratorDependencies orchestratorDeps{};
    orchestratorDeps.speedSensor = &s_speedSensor;
    orchestratorDeps.inclineSensor = &s_inclineSensor;
    orchestratorDeps.diagnosticsService = &s_diagnosticsService;
    orchestratorDeps.imuInterface = &s_imuInterface;
    orchestratorDeps.csafeInterface = &s_csafeInterface;
    orchestratorDeps.runnerDynamics = &s_runnerDynamics;
    orchestratorDeps.inclineVerifier = &s_inclineVerifier;
    orchestratorDeps.inclineCommandContextProvider = &provideProductionInclineCommandContext;
    orchestratorDeps.inclineCommandContextProviderContext = &s_systemManager;
    orchestratorDeps.commandExecutionStatusProvider = &provideProductionCommandExecutionStatus;
    orchestratorDeps.commandExecutionStatusProviderContext = &s_systemManager;
    orchestratorDeps.sessionTelemetryProvider = &provideProductionSessionTelemetry;
    orchestratorDeps.sessionTelemetryProviderContext = &s_systemManager;
    orchestratorDeps.maintenanceService = &s_maintenanceService;
    orchestratorDeps.bleManager = bleOk ? &s_bleManager : nullptr;
    orchestratorDeps.hrClient = hrOk ? &s_heartRateClient : nullptr;
    orchestratorDeps.bleConfig = bleConfig;
    s_orchestrator.begin(orchestratorDeps);

    // 5. Initialize System Manager and Start Dedicated Core 0 Control Task
    s_systemManager.getControlRuntime().setMaintenanceService(&s_maintenanceService);
    s_systemManager.begin(millis());
    s_systemManager.startControlTask(&s_orchestrator);
    s_webServerManager.attachCommandStager(&s_systemManager.getControlRuntime());
    s_webServerManager.attachSystemManager(&s_systemManager);
    s_webServerManager.attachHeartRateClient(&s_heartRateClient);
    s_webServerManager.attachSpeedSensor(&s_speedSensor);

    stridecontrol::OtaManager::instance().setEligibilityProvider([](stridecontrol::OtaEligibilityInput& out) {
        const uint32_t nowMs = millis();
        const auto snap = s_orchestrator.getSnapshot();
        const auto sessSnap = s_systemManager.getControlRuntime().getSessionSnapshot();
        const auto& ctrlRt = s_systemManager.getControlRuntime();
        out.nowMs = nowMs;
        out.speedKmh = snap.speed.speedKmh;
        out.beltMoving = (snap.speed.speedKmh >= 0.2f);
        out.speedValid = snap.speed.initialized && snap.speed.measurementValid;
        out.hasSpeedPulses = (snap.speed.acceptedPulseCount > 0);
        out.lastSpeedPulseAgeMs = snap.speed.lastPulseAgeMs;
        out.inclineMoving = snap.incline.moving;
        out.controllerBusy = ctrlRt.isControllerBusy();
        out.sessionActive = sessSnap.active;
        const auto incPhase = ctrlRt.getInclineCommissioningPhase();
        out.commissioningActive = ctrlRt.isRampTestActive() ||
                                  (incPhase != stridecontrol::InclineCommissioningPhase::Idle &&
                                   incPhase != stridecontrol::InclineCommissioningPhase::Complete &&
                                   incPhase != stridecontrol::InclineCommissioningPhase::Failed &&
                                   incPhase != stridecontrol::InclineCommissioningPhase::TimedOut &&
                                   incPhase != stridecontrol::InclineCommissioningPhase::Aborted);
        out.csafeOnline = snap.csafe.online;
        out.csafeFresh = snap.csafe.machineStateFresh;
        out.csafeState = static_cast<uint8_t>(snap.csafe.qualifiedState);
        return true;
    });
    stridecontrol::OtaManager::instance().setBlePauseCallback([](bool paused) {
        s_heartRateClient.setPausedForOta(paused);
        s_bleManager.setPausedForOta(paused);
    });

    Serial.println("[System] Production hardware profile active.");
#endif
}

void loop() {
    s_networkManager.update();

#if defined(STRIDECONTROL_TESTBENCH)
    s_testbenchRuntime.getMaintenanceService().processSave();

    const uint32_t nowMs = millis();

    while (Serial.available() > 0) {
        char c = Serial.read();
        if (c == 'q' || c == 'Q') {
            Serial.println("[SerialCmd] QuickStart triggered");
            s_testbenchRuntime.triggerQuickStart(nowMs);
        } else if (c == 's' || c == 'S') {
            Serial.println("[SerialCmd] Stop triggered");
            s_testbenchRuntime.triggerStop(nowMs);
            s_testbenchRuntime.setSimRunner(stridecontrol::VirtualRunnerMode::RunningOnBelt, 0, 0.0f, true);
        } else if (c == '+') {
            Serial.println("[SerialCmd] SpeedPlus triggered");
            s_testbenchRuntime.stepSimSpeed(true, nowMs);
        } else if (c == '-') {
            Serial.println("[SerialCmd] SpeedMinus triggered");
            s_testbenchRuntime.stepSimSpeed(false, nowMs);
        }
    }

    static uint32_t s_lastDiagMs = 0;
    if (nowMs - s_lastDiagMs >= 500) {
        s_lastDiagMs = nowMs;
        const stridecontrol::TestbenchTelemetry telem = s_testbenchRuntime.getTelemetry(nowMs);
        const char* stateStr = stridecontrol::workoutSessionStateName(telem.sessionSnapshot.state);
        const char* roleStr = stridecontrol::stepRoleName(telem.sessionSnapshot.currentRole);
        const uint32_t remSeconds = telem.sessionSnapshot.stepRemainingMs / 1000;
        const double distMeters = telem.snapshot.runner.validatedDistanceKm * 1000.0;
        const auto runnerLoc = s_testbenchRuntime.getComposite().getVirtualTreadmill().getRunnerLocation();
        const char* presenceStr = (telem.snapshot.runner.presence == stridecontrol::RunnerPresence::Active) ? "ACTIVE" :
            (runnerLoc == stridecontrol::VirtualRunnerLocation::OnBelt ? "Present / OnBelt" :
            (runnerLoc == stridecontrol::VirtualRunnerLocation::OnSideRails ? "SIDE_RAILS" : stridecontrol::runnerPresenceName(telem.snapshot.runner.presence)));
        const uint16_t cadence = s_testbenchRuntime.getComposite().getVirtualTreadmill().getCadenceSpm();

        Serial.printf("[Telemetry] Time:%u | State:%s | Presence:%s | Cadence:%u | Step:%u (%s) | Rem:%us | TargetSpd:%.1f km/h | SimSpd:%.2f km/h | TargetInc:%.0f%% | SimInc:%.0f%% | Dist:%.1f m | Auth:%s\n",
            telem.snapshot.timestampMs,
            stateStr,
            presenceStr,
            cadence,
            telem.sessionSnapshot.currentStepIndex,
            roleStr,
            remSeconds,
            telem.simTargetSpeedKmh,
            telem.snapshot.speed.speedKmh,
            telem.simTargetInclinePct,
            telem.snapshot.incline.estimatedInclinePct,
            distMeters,
            telem.authoritative ? "TRUE" : "FALSE"
        );
    }
#else
    s_maintenanceService.processSave();
    s_systemManager.update();

    static uint32_t s_lastDiagMs = 0;
    const uint32_t nowMs = millis();
    if (nowMs - s_lastDiagMs >= 2000) {
        s_lastDiagMs = nowMs;
        const stridecontrol::ApplicationSnapshot snap = s_orchestrator.getSnapshot();
        const auto sessSnap = s_systemManager.getControlRuntime().getSessionSnapshot();
        stridecontrol::updatePanicBreadcrumb(
            static_cast<uint32_t>(nowMs / 1000UL),
            ESP.getFreeHeap(),
            static_cast<uint32_t>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
            static_cast<uint8_t>(snap.csafe.qualifiedState),
            static_cast<uint8_t>(sessSnap.state),
            stridecontrol::csafeMachineStateName(snap.csafe.qualifiedState)
        );
        const bool authoritative = stridecontrol::ControlRuntime::isSnapshotAuthoritative(snap, nowMs);
        const uint32_t lostAuthCount = s_systemManager.getControlRuntime().getLostAuthorityCount();
        const uint32_t minFreeStack = s_orchestrator.getMinFreeStackBytes();

        Serial.printf("[Telemetry] Seq:%u Time:%u ms | Speed: init=%d, stat=%s, val=%.2f km/h | Incline: init=%d, stat=%s, val=%.1f%% | Auth:%s | LostAuthCount:%u | StackHeadroom:%u B\n",
            snap.sequenceNumber,
            snap.timestampMs,
            snap.speed.initialized ? 1 : 0,
            stridecontrol::speedSensorStatusName(snap.speed.status),
            snap.speed.speedKmh,
            snap.incline.initialized ? 1 : 0,
            stridecontrol::inclineStatusName(snap.incline.status),
            snap.incline.estimatedInclinePct,
            authoritative ? "TRUE" : "FALSE",
            lostAuthCount,
            minFreeStack
        );
    }
#endif

    static uint32_t s_lastSeriesPollMs = 0;
    const uint32_t seriesNowMs = millis();
    if (seriesNowMs - s_lastSeriesPollMs >= 200) {
        s_lastSeriesPollMs = seriesNowMs;
        stridecontrol::TelemetryReport seriesRep{};
        if (s_telemetryProvider.getTelemetry(seriesRep)) {
            s_sessionSeriesRecorder.sample(seriesRep);
        }
    }

    const bool otaHealthGateOk =
        (s_networkManager.isConnected() || s_networkManager.isAP()) &&
        s_webServerManager.isRunning() &&
        stridecontrol::FileSystemManager::instance().isMounted() &&
#if defined(STRIDECONTROL_TESTBENCH)
        s_testbenchRuntime.isTaskRunning();
#else
        s_systemManager.getControlRuntime().isTaskRunning();
#endif
    stridecontrol::OtaManager::instance().update(millis(), otaHealthGateOk);

    delay(10);
}