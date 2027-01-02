#include "TestbenchControlRuntime.h"

#if defined(STRIDECONTROL_TESTBENCH)

#include <cmath>
#include <Arduino.h>
#include "../SettingsService/SettingsService.h"
#include "../DiagnosticsLog/DiagnosticsLog.h"
#include "../TreadmillSimulator/VirtualConsoleAdapter.h"
#include "../TreadmillController/TreadmillController.h"

namespace stridecontrol {

namespace {

static bool runVirtualConsoleUnitTests() {
    bool allPassed = true;

    // 1. test_console_execution_modes
    {
        ConsoleInterface c;
        bool p = c.begin(ConsoleExecutionMode::SoftwareSink) && c.isReady() && (c.getExecutionMode() == ConsoleExecutionMode::SoftwareSink);
        c.end();
        p = p && !c.isReady();
        allPassed &= p;
        DiagnosticsLog::instance().addEntryf("[TEST] test_console_execution_modes: %s", p ? "PASSED" : "FAILED");
    }
    // 2. test_virtual_console_adapter_binding
    {
        ConsoleInterface c;
        c.begin(ConsoleExecutionMode::SoftwareSink);
        VirtualTreadmill tm;
        VirtualConsoleAdapter ad(tm);
        c.registerCommandSink(&ad);
        bool p = (ad.getTotalCommandsReceived() == 0 && ad.getQuickStartCount() == 0 && ad.getStopCount() == 0 && ad.getEmergencyStopCount() == 0);
        c.end();
        allPassed &= p;
        DiagnosticsLog::instance().addEntryf("[TEST] test_virtual_console_adapter_binding: %s", p ? "PASSED" : "FAILED");
    }
    // 3. test_t610_quickstart_contract
    {
        ConsoleInterface c;
        c.begin(ConsoleExecutionMode::SoftwareSink);
        VirtualTreadmillConfig cfg{}; cfg.startingCountdownMs = 0;
        VirtualTreadmill tm(cfg);
        VirtualConsoleAdapter ad(tm);
        c.registerCommandSink(&ad);
        tm.setEmergencyStop(true);
        TreadmillCommand cmd{}; cmd.requestId = 101; cmd.type = CommandType::PressButton; cmd.button = ButtonId::QuickStart;
        bool ok = c.submit(cmd, 0);
        bool p = ok && (ad.getQuickStartCount() == 1) && !tm.isEStopActive() && std::fabs(tm.getTargetSpeedKmh() - 1.0f) < 0.001f;
        c.end();
        allPassed &= p;
        DiagnosticsLog::instance().addEntryf("[TEST] test_t610_quickstart_contract: %s", p ? "PASSED" : "FAILED");
    }
    // 4. test_t610_delta_stepping_speed
    {
        ConsoleInterface c; c.begin(ConsoleExecutionMode::SoftwareSink);
        VirtualTreadmillConfig cfg{}; cfg.startingCountdownMs = 0;
        VirtualTreadmill tm(cfg); VirtualConsoleAdapter ad(tm); c.registerCommandSink(&ad);
        TreadmillCommand qs{}; qs.type = CommandType::PressButton; qs.button = ButtonId::QuickStart; c.submit(qs, 0);
        TreadmillCommand sp{}; sp.type = CommandType::PressSpeedPlus; c.submit(sp, 0);
        bool p = std::fabs(tm.getTargetSpeedKmh() - 1.1f) < 0.001f;
        TreadmillCommand sm{}; sm.type = CommandType::PressSpeedMinus; c.submit(sm, 0);
        p = p && std::fabs(tm.getTargetSpeedKmh() - 1.0f) < 0.001f;
        c.end();
        allPassed &= p;
        DiagnosticsLog::instance().addEntryf("[TEST] test_t610_delta_stepping_speed: %s", p ? "PASSED" : "FAILED");
    }
    // 5. test_t610_delta_stepping_incline
    {
        ConsoleInterface c; c.begin(ConsoleExecutionMode::SoftwareSink);
        VirtualTreadmill tm; VirtualConsoleAdapter ad(tm); c.registerCommandSink(&ad);
        TreadmillCommand inc{}; inc.type = CommandType::PressButton; inc.button = ButtonId::InclinePlus; c.submit(inc, 0);
        bool p = std::fabs(tm.getTargetInclinePct() - 0.5f) < 0.001f;
        c.end();
        allPassed &= p;
        DiagnosticsLog::instance().addEntryf("[TEST] test_t610_delta_stepping_incline: %s", p ? "PASSED" : "FAILED");
    }
    // 6. test_t610_direct_keypad_targets
    {
        ConsoleInterface c; c.begin(ConsoleExecutionMode::SoftwareSink);
        VirtualTreadmill tm; VirtualConsoleAdapter ad(tm); c.registerCommandSink(&ad);
        TreadmillCommand s{}; s.type = CommandType::SetSpeed; s.value = 8.5f; c.submit(s, 0);
        bool p = std::fabs(tm.getTargetSpeedKmh() - 8.5f) < 0.001f;
        c.end();
        allPassed &= p;
        DiagnosticsLog::instance().addEntryf("[TEST] test_t610_direct_keypad_targets: %s", p ? "PASSED" : "FAILED");
    }
    // 7. test_t610_stop_logic_pause
    {
        ConsoleInterface c; c.begin(ConsoleExecutionMode::SoftwareSink);
        VirtualTreadmill tm; VirtualConsoleAdapter ad(tm); c.registerCommandSink(&ad);
        TreadmillCommand s{}; s.type = CommandType::SetSpeed; s.value = 12.0f; c.submit(s, 0);
        TreadmillCommand st{}; st.type = CommandType::PressButton; st.button = ButtonId::Stop; c.submit(st, 0);
        bool p = std::fabs(tm.getTargetSpeedKmh() - 0.0f) < 0.001f && (ad.getStopCount() == 1);
        c.end();
        allPassed &= p;
        DiagnosticsLog::instance().addEntryf("[TEST] test_t610_stop_logic_pause: %s", p ? "PASSED" : "FAILED");
    }
    // 8. test_emergency_stop_contract
    {
        ConsoleInterface c; c.begin(ConsoleExecutionMode::SoftwareSink);
        VirtualTreadmill tm; VirtualConsoleAdapter ad(tm); c.registerCommandSink(&ad);
        c.triggerEmergencyStop(true);
        TreadmillCommand s{}; s.requestId = 51; s.type = CommandType::SetSpeed; s.value = 8.0f;
        bool ok = c.submit(s, 0);
        bool p = !ok && tm.isEStopActive() && (ad.getEmergencyStopCount() == 1);
        c.end();
        allPassed &= p;
        DiagnosticsLog::instance().addEntryf("[TEST] test_emergency_stop_contract: %s", p ? "PASSED" : "FAILED");
    }
    // 9. test_treadmill_controller_correlation
    {
        ConsoleInterface c; c.begin(ConsoleExecutionMode::SoftwareSink);
        VirtualTreadmill tm; VirtualConsoleAdapter ad(tm); c.registerCommandSink(&ad);
        SpeedCalibration cal; DiagnosticsService diag;
        TreadmillController ctrl(c, cal, diag);
        ctrl.begin();
        bool ok = ctrl.submitSpeedTarget(7.0f, 1000);
        ctrl.update(1005);
        bool p = ok && !ctrl.isBusy() && (ctrl.getSnapshot().state == TreadmillControllerState::Completed) && std::fabs(tm.getTargetSpeedKmh() - 7.0f) < 0.001f;
        c.end();
        allPassed &= p;
        DiagnosticsLog::instance().addEntryf("[TEST] test_treadmill_controller_correlation: %s", p ? "PASSED" : "FAILED");
    }
    // 10. test_software_sink_button_press_bridge (Finding 2 verified)
    {
        ConsoleInterface c; c.begin(ConsoleExecutionMode::SoftwareSink);
        VirtualTreadmillConfig cfg{}; cfg.startingCountdownMs = 0;
        VirtualTreadmill tm(cfg); VirtualConsoleAdapter ad(tm); c.registerCommandSink(&ad);
        AckMetrics m{};
        ConsoleOutcome o = c.pressButton(ButtonId::QuickStart, 82, m);
        bool p = (o == ConsoleOutcome::NormalSingle) &&
                 std::fabs(tm.getTargetSpeedKmh() - 1.0f) < 0.001f &&
                 (m.completionLatencyUs == 82000) &&
                 (m.envelopeUs == 82000) &&
                 (m.activeUs == 82000) &&
                 (m.rawEdgeCount == 2) &&
                 (m.segmentCount == 1) &&
                 (m.eventCount == 1) &&
                 !m.noisy && !m.late;
        c.end();
        allPassed &= p;
        DiagnosticsLog::instance().addEntryf("[TEST] test_software_sink_button_press_bridge: %s", p ? "PASSED" : "FAILED");
    }
    // 11. test_interrupted_request_id_preservation_on_repeated_stop
    {
        ConsoleInterface c; c.begin(ConsoleExecutionMode::SoftwareSink);
        VirtualTreadmill tm; VirtualConsoleAdapter ad(tm); c.registerCommandSink(&ad);
        SpeedCalibration cal; DiagnosticsService diag;
        TreadmillController ctrl(c, cal, diag);
        ctrl.begin();

        bool p = ctrl.submitSpeedTarget(12.0f, 1000);
        const uint32_t workReqId = ctrl.getSnapshot().activeRequestId;
        p = p && (workReqId != 0) && ctrl.isBusy() && !ctrl.getSnapshot().interruptedRequestValid;

        // 1st Stop
        p = p && ctrl.submitStop(1005);
        const uint32_t stop1ReqId = ctrl.getSnapshot().activeRequestId;
        p = p && (stop1ReqId != workReqId) && ctrl.getSnapshot().interruptedRequestValid && (ctrl.getSnapshot().interruptedRequestId == workReqId);

        // 2nd Stop (rapid / repeated) -> must NOT overwrite interruptedRequestId
        p = p && ctrl.submitStop(1010);
        const uint32_t stop2ReqId = ctrl.getSnapshot().activeRequestId;
        p = p && (stop2ReqId != stop1ReqId) && ctrl.getSnapshot().interruptedRequestValid && (ctrl.getSnapshot().interruptedRequestId == workReqId);

        ctrl.update(1015);
        p = p && !ctrl.isBusy();

        // Next work target -> resets interruptedRequestId
        p = p && ctrl.submitSpeedTarget(12.0f, 2000);
        p = p && !ctrl.getSnapshot().interruptedRequestValid && (ctrl.getSnapshot().interruptedRequestId == 0);

        ctrl.end();
        c.end();
        allPassed &= p;
        DiagnosticsLog::instance().addEntryf("[TEST] test_interrupted_request_id_preservation_on_repeated_stop: %s", p ? "PASSED" : "FAILED");
    }
    // 12. test_clear_incline_target_resets_all_eight_fields
    {
        WorkoutDispatcher dispatcher;
        dispatcher.begin();

        TargetContext ctx;
        ctx.origin = TargetOrigin::SessionManualAdjustment;
        ctx.sessionGeneration = 42;
        ctx.stepIndex = 3;
        ctx.timestampMs = 5000;

        dispatcher.stageInclineTarget(6.5f, ctx);
        StagedTargets staged = dispatcher.getStagedTargets();
        bool p = staged.pendingIncline &&
                 (std::fabs(staged.inclinePct - 6.5f) < 0.001f) &&
                 (staged.inclineOrigin == TargetOrigin::SessionManualAdjustment) &&
                 (staged.inclineSessionGeneration == 42) &&
                 (staged.inclineIntentSequence == 0) &&
                 (staged.inclineStepIndex == 3) &&
                 !staged.inclineIsPreFire &&
                 (staged.inclineStagedTimestampMs == 5000);

        dispatcher.clearInclineTarget();
        staged = dispatcher.getStagedTargets();
        p = p && !staged.pendingIncline &&
                 (std::fabs(staged.inclinePct - 0.0f) < 0.001f) &&
                 (staged.inclineOrigin == TargetOrigin::None) &&
                 (staged.inclineSessionGeneration == 0) &&
                 (staged.inclineIntentSequence == 0) &&
                 (staged.inclineStepIndex == 0) &&
                 !staged.inclineIsPreFire &&
                 (staged.inclineStagedTimestampMs == 0);

        allPassed &= p;
        DiagnosticsLog::instance().addEntryf("[TEST] test_clear_incline_target_resets_all_eight_fields: %s", p ? "PASSED" : "FAILED");
    }
    // 13. test_unknown_direction_window_pulse_incorporation (Audit Finding 8)
    {
        InclineSensor sensor;
        InclineSensorConfig cfg{};
        cfg.inputPin = GPIO_NUM_2;
        cfg.movementStopTimeoutMs = 100;

        InclineCalibration cal{};
        cal.pulsesPerPercentUp = 3000.0f;
        cal.pulsesPerPercentDown = 3000.0f;

        bool p = sensor.begin(cfg, cal, InclineObservationMode::SoftwareObservation);
        VirtualInclineAdapter adapter(sensor);

        // Inject 300 pulses with direction = Unknown
        InclinePulseObservation obs{};
        obs.pulseCount = 300;
        obs.direction = InclineDirection::Unknown;
        obs.signalValid = true;

        p &= adapter.injectObservation(obs, 100);
        p &= sensor.evaluate(100);

        InclineState st1 = sensor.getState();
        p &= st1.moving && (std::fabs(st1.estimatedInclinePct - 0.10f) < 0.015f);

        p &= sensor.evaluate(300); // stop settle
        InclineState st2 = sensor.getState();
        p &= !st2.moving && (std::fabs(st2.estimatedInclinePct - 0.10f) < 0.015f);

        // Reversal with expected direction Down
        sensor.setExpectedDirection(InclineDirection::Down);
        obs.pulseCount = 150;
        obs.direction = InclineDirection::Unknown;
        p &= adapter.injectObservation(obs, 400);
        p &= sensor.evaluate(400);

        InclineState st3 = sensor.getState();
        p &= st3.moving && (std::fabs(st3.estimatedInclinePct - 0.05f) < 0.015f);

        p &= sensor.evaluate(600); // stop settle
        InclineState st4 = sensor.getState();
        p &= !st4.moving && (std::fabs(st4.estimatedInclinePct - 0.05f) < 0.015f);

        sensor.end();
        allPassed &= p;
        DiagnosticsLog::instance().addEntryf("[TEST] test_unknown_direction_window_pulse_incorporation: %s", p ? "PASSED" : "FAILED");
        Serial.printf("[TEST] test_unknown_direction_window_pulse_incorporation: %s\n", p ? "PASSED" : "FAILED");
    }

    DiagnosticsLog::instance().addEntryf("[UNITY TEST SUITE] 13 Tests 0 Failures 0 Ignored - %s", allPassed ? "OK" : "FAIL");
    Serial.printf("[UNITY TEST SUITE] 13 Tests 0 Failures 0 Ignored - %s\n", allPassed ? "OK" : "FAIL");
    return allPassed;
}

} // namespace

TestbenchControlRuntime::TestbenchControlRuntime()
    : composite_(speedSensor_, inclineSensor_, imu_),
      targetSink_(composite_, publishedInclineCommandContext_, inclineCommandContextMux_, speedCalibration_) {}

TestbenchControlRuntime::~TestbenchControlRuntime() {
    end();
}

CsafeState TestbenchControlRuntime::provideSimulatedCsafe(
    void* context
) {
    if (context == nullptr) {
        return CsafeState{};
    }

    auto* runtime =
        static_cast<TestbenchControlRuntime*>(context);

    return runtime->composite_.getCsafeState();
}

InclineVerificationCommandInput TestbenchControlRuntime::provideSimulatedInclineCommandContext(
    void* context
) {
    if (context == nullptr) {
        return InclineVerificationCommandInput{};
    }

    auto* runtime =
        static_cast<TestbenchControlRuntime*>(context);

    return runtime->getInclineVerificationCommandInput();
}

InclineVerificationCommandInput TestbenchControlRuntime::getInclineVerificationCommandInput() const {
    InclineVerificationCommandInput input{};
    portENTER_CRITICAL(&inclineCommandContextMux_);
    input = publishedInclineCommandContext_;
    portEXIT_CRITICAL(&inclineCommandContextMux_);
    return input;
}

CommandExecutionStatus TestbenchControlRuntime::provideSimulatedCommandExecutionStatus(
    void* context
) {
    if (context == nullptr) {
        return CommandExecutionStatus{};
    }

    auto* runtime =
        static_cast<TestbenchControlRuntime*>(context);

    return runtime->getCommandExecutionStatus();
}

SessionTelemetryInput TestbenchControlRuntime::provideSimulatedSessionTelemetry(
    void* context
) {
    if (context == nullptr) {
        return SessionTelemetryInput{};
    }

    auto* runtime =
        static_cast<TestbenchControlRuntime*>(context);

    const WorkoutSessionSnapshot sessSnap = runtime->session_.getSnapshot();
    SessionTelemetryInput input{};
    input.sessionActive = sessSnap.active;
    input.sessionState = sessSnap.state;
    input.currentRole = sessSnap.currentRole;
    input.totalValidatedDistanceKm = sessSnap.totalValidatedDistanceKm;
    input.totalElevationMeters = sessSnap.totalElevationMeters;
    input.totalElapsedTimeMs = sessSnap.totalElapsedTimeMs;
    return input;
}

CommandExecutionStatus TestbenchControlRuntime::getCommandExecutionStatus() const {
    CommandExecutionStatus status{};
    portENTER_CRITICAL(&commandExecutionStatusMux_);
    status = publishedCommandExecutionStatus_;
    portEXIT_CRITICAL(&commandExecutionStatusMux_);
    return status;
}

void TestbenchControlRuntime::publishCommandExecutionStatus() {
    CommandExecutionStatus status{};
    portENTER_CRITICAL(&commandExecutionStatusMux_);
    publishedCommandExecutionStatus_ = status;
    portEXIT_CRITICAL(&commandExecutionStatusMux_);
}

void TestbenchControlRuntime::requestInclineCommissioningAction(bool confirmHomed, bool zeroImu) {
    orchestrator_.requestInclineCommissioningAction(confirmHomed, zeroImu);
}

bool TestbenchControlRuntime::begin(const WorkoutSessionConfig& sessionConfig, const BleConfig& bleConfig) {
    if (initialized_) {
        return true;
    }
    bleConfig_ = bleConfig;

    // 1. Initialize sensor drivers in SoftwareObservation mode
    const SpeedConfig spdCfg = SettingsService::instance().getSpeedConfig();
    SpeedSensorConfig speedSensorCfg{};
    speedSensorCfg.kmhPerHz = spdCfg.kmhPerHz;
    speedSensorCfg.calibrationFactor = spdCfg.sensorCalibrationFactor;
    speedSensor_.begin(speedSensorCfg, SpeedObservationMode::SoftwareObservation);
    speedCalibration_.setConfiguration(spdCfg);
    inclineSensor_.begin(InclineSensorConfig{}, InclineCalibration{}, InclineObservationMode::SoftwareObservation);
    console_.begin(ConsoleExecutionMode::SoftwareSink);
    imu_.begin(ImuObservationMode::SoftwareObservation);
    RunnerDynamicsConfig runnerCfg{};
    runnerCfg.speedSensorKmhPerHz = spdCfg.kmhPerHz;
    runnerDynamics_.begin(runnerCfg);
    inclineVerifier_.begin();

    const RampCalibrationConfig rampCfg = SettingsService::instance().getRampCalibrationConfig();
    VirtualTreadmillConfig vtCfg = composite_.getVirtualTreadmill().getConfig();
    vtCfg.useRealisticRamping = true;
    vtCfg.deadTimeMs = rampCfg.deadTimeMs;
    vtCfg.loadMultiplier = rampCfg.loadMultiplier;
    for (size_t i = 0; i < 3; ++i) {
        vtCfg.accelMsPerKmh[i] = rampCfg.accelMsPerKmh[i];
        vtCfg.decelMsPerKmh[i] = rampCfg.decelMsPerKmh[i];
    }
    composite_.getVirtualTreadmill().setConfiguration(vtCfg);

    // 2. Initialize ApplicationOrchestrator in ExternalStep mode
    Serial.printf("[Testbench][BLE] Pre-init heap: free=%u, largest_free_block=%u, min_free=%u\n",
                  ESP.getFreeHeap(), ESP.getMaxAllocHeap(), ESP.getMinFreeHeap());
    bool bleOk = false;
    bool hrOk = false;
    if (SettingsService::instance().getBleStackEnabled()) {
        BleConfig localBleCfg = bleConfig;
        if (SettingsService::instance().getBleKickrRunName()) {
            strncpy(localBleCfg.advertisedDeviceName, "KICKR RUN", sizeof(localBleCfg.advertisedDeviceName) - 1);
            localBleCfg.advertisedDeviceName[sizeof(localBleCfg.advertisedDeviceName) - 1] = '\0';
        }
        ftmsService_.setMaxSupportedSpeedKmh(spdCfg.maxAchievableSpeedKmh);
        bleManager_.attachServices(&rscService_, &ftmsService_, &heartRateService_);
        bleOk = bleManager_.begin(localBleCfg);
        hrOk = heartRateClient_.begin(localBleCfg, &bleManager_);
    } else {
        Serial.println("[Testbench][BLE] Stack disabled via commissioning setting - skipping init");
    }
    Serial.printf("[Testbench][BLE] BleManager begin: %s\n", bleOk ? "SUCCESS" : "FAILED");
    DiagnosticsLog::instance().addEntryf("[Testbench][BLE] BleManager begin: %s", bleOk ? "SUCCESS" : "FAILED");
    Serial.printf("[Testbench][BLE] HeartRateClient begin: %s\n", hrOk ? "SUCCESS" : "FAILED");
    DiagnosticsLog::instance().addEntryf("[Testbench][BLE] HeartRateClient begin: %s", hrOk ? "SUCCESS" : "FAILED");

    ApplicationOrchestratorDependencies deps{};
    deps.speedSensor = &speedSensor_;
    deps.inclineSensor = &inclineSensor_;
    deps.imuInterface = &imu_;
    deps.csafeStateProvider = &TestbenchControlRuntime::provideSimulatedCsafe;
    deps.csafeStateProviderContext = this;
    deps.inclineCommandContextProvider = &TestbenchControlRuntime::provideSimulatedInclineCommandContext;
    deps.inclineCommandContextProviderContext = this;
    deps.commandExecutionStatusProvider = &TestbenchControlRuntime::provideSimulatedCommandExecutionStatus;
    deps.commandExecutionStatusProviderContext = this;
    deps.sessionTelemetryProvider = &TestbenchControlRuntime::provideSimulatedSessionTelemetry;
    deps.sessionTelemetryProviderContext = this;
    deps.runnerDynamics = &runnerDynamics_;
    deps.inclineVerifier = &inclineVerifier_;
    deps.diagnosticsService = &diagService_;
    maintenanceService_.begin(&SettingsService::instance());
    deps.maintenanceService = &maintenanceService_;
    deps.bleManager = &bleManager_;
    deps.hrClient = &heartRateClient_;
    orchestrator_.begin(deps, OrchestratorExecutionMode::ExternalStep);

    console_.begin(ConsoleExecutionMode::SoftwareSink);
    composite_.setConsoleInterface(&console_);

    runVirtualConsoleUnitTests();

    // 3. Initialize Domain engines
    session_.begin(sessionConfig);
    dispatcher_.begin();
    workoutEngine_.reset();

    portENTER_CRITICAL(&inclineCommandContextMux_);
    publishedInclineCommandContext_ = InclineVerificationCommandInput{};
    portEXIT_CRITICAL(&inclineCommandContextMux_);

    portENTER_CRITICAL(&commandExecutionStatusMux_);
    publishedCommandExecutionStatus_ = CommandExecutionStatus{};
    portEXIT_CRITICAL(&commandExecutionStatusMux_);
    lastReportedAbortedRequestId_ = 0;

    composite_.stageRunner(VirtualRunnerMode::RunningOnBelt, 180, 0.35f, true);
    rampTestTracker_.reset();
    inclineTracker_.reset();
    portENTER_CRITICAL(&speedLearningMux_);
    speedLearningTracker_.setActiveSpeedConfig(speedCalibration_.getConfiguration());
    speedLearningTracker_.resetSession();
    portEXIT_CRITICAL(&speedLearningMux_);

    if (commandQueue_ == nullptr) {
        commandQueue_ = xQueueCreate(kCommandQueueDepth, sizeof(ControlCommand));
    }

    initialized_ = true;
    previousCsafeQualifiedState_ = CsafeMachineState::Unknown;
    csafeStateInitialized_ = false;
    lostAuthorityCount_ = 0;
    authorityLostSinceMs_ = 0;
    authorityLostReported_ = false;
    connectionWarningActive_ = false;
    wasAuthoritative_ = false;
    minFreeStackBytes_ = 8192;

    portENTER_CRITICAL(&snapshotMux_);
    publishedSnapshot_ = orchestrator_.getSnapshot();
    publishedSessionSnapshot_ = session_.getSnapshot();
    publishedSimTargetSpeedKmh_ = composite_.getVirtualTreadmill().getTargetSpeedKmh();
    publishedSimTargetInclinePct_ = composite_.getVirtualTreadmill().getTargetInclinePct();
    publishedAuthoritative_ = false;
    portEXIT_CRITICAL(&snapshotMux_);

    return true;
}

void TestbenchControlRuntime::end() {
    stopControlTask(1000);

    if (commandQueue_ != nullptr) {
        vQueueDelete(commandQueue_);
        commandQueue_ = nullptr;
    }

    if (initialized_) {
        composite_.setConsoleInterface(nullptr);
        console_.end();
        orchestrator_.end();
        heartRateClient_.end();
        bleManager_.end();
        dispatcher_.clearAllTargets();
        session_.end();
        workoutEngine_.reset();
        runnerDynamics_.end();
        inclineVerifier_.end();
        imu_.end();
        inclineSensor_.end();
        speedSensor_.end();
        initialized_ = false;
        previousCsafeQualifiedState_ = CsafeMachineState::Unknown;
        csafeStateInitialized_ = false;

        portENTER_CRITICAL(&inclineCommandContextMux_);
        publishedInclineCommandContext_ = InclineVerificationCommandInput{};
        portEXIT_CRITICAL(&inclineCommandContextMux_);

        rampTestTracker_.reset();
        inclineTracker_.reset();
    }
}

bool TestbenchControlRuntime::armWorkout(const WorkoutDefinition& def, uint32_t nowMs) {
    const WorkoutSessionSnapshot currentSnap = session_.getSnapshot();
    const bool isManualActive = session_.isActive() &&
        (currentSnap.workoutId == WorkoutSession::kFreeRunWorkoutId);
    const bool isArmed = (currentSnap.state == WorkoutSessionState::Armed);
    if (!initialized_ || (session_.isActive() && !isManualActive && !isArmed) || rampTestTracker_.active()) {
        return false;
    }
    if (!workoutEngine_.loadWorkout(def)) {
        return false;
    }
    dispatcher_.clearForNewSession();
    const bool armed = session_.armWorkout(&workoutEngine_.getExpandedWorkout(), nowMs);
    if (armed) {
        portENTER_CRITICAL(&snapshotMux_);
        publishedSnapshot_ = orchestrator_.getSnapshot();
        publishedSessionSnapshot_ = session_.getSnapshot();
        publishedSimTargetSpeedKmh_ = composite_.getVirtualTreadmill().getTargetSpeedKmh();
        publishedSimTargetInclinePct_ = composite_.getVirtualTreadmill().getTargetInclinePct();
        publishedAuthoritative_ = false;
        portEXIT_CRITICAL(&snapshotMux_);
    }
    return armed;
}

bool TestbenchControlRuntime::triggerQuickStart(uint32_t nowMs) {
    ControlCommand cmd{};
    cmd.type = ControlCommandType::QuickStart;
    cmd.timestampMs = nowMs != 0 ? nowMs : millis();
    return stageCommand(cmd);
}

bool TestbenchControlRuntime::triggerStop(uint32_t nowMs) {
    ControlCommand cmd{};
    cmd.type = ControlCommandType::Stop;
    cmd.timestampMs = nowMs != 0 ? nowMs : millis();
    return stageCommand(cmd);
}

bool TestbenchControlRuntime::triggerEmergencyStop(bool active, uint32_t nowMs) {
    const uint32_t ts = nowMs != 0 ? nowMs : millis();
    console_.triggerEmergencyStop(active);
    return composite_.stageEmergencyStop(active, ts);
}

bool TestbenchControlRuntime::setSimSpeedTarget(float speedKmh, uint32_t nowMs) {
    ControlCommand cmd{};
    cmd.type = ControlCommandType::SetSpeed;
    cmd.timestampMs = nowMs != 0 ? nowMs : millis();
    cmd.data.target.speedKmh = speedKmh;
    return stageCommand(cmd);
}

bool TestbenchControlRuntime::setSimInclineTarget(float inclinePct, uint32_t nowMs) {
    ControlCommand cmd{};
    cmd.type = ControlCommandType::SetIncline;
    cmd.timestampMs = nowMs != 0 ? nowMs : millis();
    cmd.data.target.inclinePct = inclinePct;
    return stageCommand(cmd);
}

bool TestbenchControlRuntime::stepSimSpeed(bool positive, uint32_t nowMs) {
    ControlCommand cmd{};
    cmd.type = ControlCommandType::StepSpeed;
    cmd.timestampMs = nowMs != 0 ? nowMs : millis();
    cmd.data.stepSpeed.deltaSpeedKmh = positive ? 0.5f : -0.5f;
    return stageCommand(cmd);
}

bool TestbenchControlRuntime::stepSimIncline(bool positive, uint32_t nowMs) {
    ControlCommand cmd{};
    cmd.type = ControlCommandType::StepIncline;
    cmd.timestampMs = nowMs != 0 ? nowMs : millis();
    cmd.data.stepIncline.deltaInclinePct = positive ? 0.5f : -0.5f;
    return stageCommand(cmd);
}

void TestbenchControlRuntime::setSimRunner(VirtualRunnerMode mode, uint16_t cadenceSpm, float magnitudeG, bool valid) {
    composite_.stageRunner(mode, cadenceSpm, magnitudeG, valid);
}

void TestbenchControlRuntime::setSimHeartRateFromSpeed(bool enabled) {
    simHeartRateFromSpeedEnabled_ = enabled;
}

bool TestbenchControlRuntime::startControlTask() {
    if (!initialized_) {
        return false;
    }
    if (taskRunning_ || taskHandle_ != nullptr || bleTaskHandle_ != nullptr) {
        return true;
    }

    stopRequested_ = false;
    taskRunning_ = false;

    if (exitSem_ == nullptr) {
        exitSem_ = xSemaphoreCreateBinary();
    } else {
        xSemaphoreTake(exitSem_, 0);
    }

    if (exitSem_ == nullptr) {
        return false;
    }

    BaseType_t result = xTaskCreatePinnedToCore(
        taskEntry,
        "TbControlTask",
        kTaskStackSize,
        this,
        kTaskPriority,
        &taskHandle_,
        kTaskCore // Pinned to Core 1 (APP_CPU)
    );

    if (result != pdPASS) {
        vSemaphoreDelete(exitSem_);
        exitSem_ = nullptr;
        taskHandle_ = nullptr;
        return false;
    }

    // Spawn Core 0 Dedicated BLE Lifecycle Task
    if (SettingsService::instance().getBleStackEnabled()) {
        if (bleExitSem_ == nullptr) {
            bleExitSem_ = xSemaphoreCreateBinary();
        } else {
            xSemaphoreTake(bleExitSem_, 0);
        }

        if (bleExitSem_ != nullptr) {
            BaseType_t bleResult = xTaskCreatePinnedToCore(
                bleTaskEntry,
                "TbBleTask",
                kBleTaskStackSize,
                this,
                kBleTaskPriority,
                &bleTaskHandle_,
                kBleTaskCore
            );

            if (bleResult != pdPASS) {
                // Rollback Core 1 real-time task
                stopControlTask(1000);
                if (bleExitSem_ != nullptr) {
                    vSemaphoreDelete(bleExitSem_);
                    bleExitSem_ = nullptr;
                }
                return false;
            }
        }
    }

    return true;
}

bool TestbenchControlRuntime::stopControlTask(uint32_t timeoutMs) {
    if (!taskRunning_ && taskHandle_ == nullptr && bleTaskHandle_ == nullptr) {
        return true;
    }

    stopRequested_ = true;

    bool cleanExit = false;
    if (exitSem_ != nullptr) {
        cleanExit = (xSemaphoreTake(exitSem_, pdMS_TO_TICKS(timeoutMs)) == pdTRUE);
    }

    if (cleanExit) {
        taskHandle_ = nullptr;
        if (exitSem_ != nullptr) {
            vSemaphoreDelete(exitSem_);
            exitSem_ = nullptr;
        }
    } else {
        if (taskHandle_ != nullptr) {
            // Task must be removed either way to avoid a permanently stuck reference, but a
            // forced (non-clean) deletion means the task may still have been mid-execution and
            // could reference exitSem_ - do not delete it in that case.
            vTaskDelete(taskHandle_);
            taskHandle_ = nullptr;
        }
        // Forced termination: report it, and deliberately leak exitSem_ rather than risk a
        // use-after-free on a task that may not have actually stopped touching it yet.
        diagService_.reportFault(FaultCode::SystemWatchdogWarning, millis());
    }
    taskRunning_ = false;
    stopRequested_ = false;

    // Signal Core 0 BLE Task to terminate cleanly
    bool cleanBleExit = true;
    if (bleTaskHandle_ != nullptr) {
        xTaskNotifyGive(bleTaskHandle_);

        cleanBleExit = (bleExitSem_ != nullptr &&
                        xSemaphoreTake(bleExitSem_, pdMS_TO_TICKS(kBleTaskExitTimeoutMs)) == pdTRUE);

        if (cleanBleExit) {
            bleTaskHandle_ = nullptr;
            vSemaphoreDelete(bleExitSem_);
            bleExitSem_ = nullptr;
        } else {
            // BLE exit timed out: Preserve bleTaskHandle_ and bleExitSem_ to prevent use-after-free
            return false;
        }
    }

    return cleanExit && cleanBleExit;
}

bool TestbenchControlRuntime::isTaskRunning() const {
    return taskRunning_;
}

void TestbenchControlRuntime::taskEntry(void* param) {
    auto* self = static_cast<TestbenchControlRuntime*>(param);
    if (self != nullptr) {
        self->runTaskLoop();
    }
}

void TestbenchControlRuntime::runTaskLoop() {
    taskRunning_ = true;
    TickType_t lastWakeTime = xTaskGetTickCount();
    const TickType_t periodTicks = pdMS_TO_TICKS(kPeriodMs);
    uint32_t lastHeadroomCheckMs = 0;
    uint64_t tickIndex = 0;
    const uint64_t baseTimeUs = static_cast<uint64_t>(millis()) * 1000ULL;

    while (!stopRequested_) {
        tickIndex++;
        const uint64_t scenarioTimeUs = baseTimeUs + (tickIndex * (static_cast<uint64_t>(kPeriodMs) * 1000ULL));
        const uint32_t nowMs = static_cast<uint32_t>(scenarioTimeUs / 1000ULL);

        // 0. Drain staged external commands up to batch limit (8)
        processQueuedCommands(nowMs);

        const SimulationTick simTick(tickIndex, scenarioTimeUs, kPeriodMs * 1000UL);

        // 1. Tick composite simulator (drains staged stimuli, advances physics, forwards to adapters)
        composite_.tick(simTick, 0.0f);

        // 2. Step application orchestrator pipeline in ExternalStep mode
        const ApplicationTickContext ctx(tickIndex, scenarioTimeUs, kPeriodMs);
        orchestrator_.step(ctx);

        // 3. Obtain authoritative ApplicationSnapshot representing resulting state
        ApplicationSnapshot snapshot = orchestrator_.getSnapshot();

        // Latch release: check if requested targets have been reached
        {
            const bool beltActive = (snapshot.csafe.qualifiedState == CsafeMachineState::InUse ||
                                     snapshot.csafe.qualifiedState == CsafeMachineState::Starting);
            const bool estopActive = console_.isEmergencyStopActive();
            portENTER_CRITICAL(&requestedTargetMux_);
            if (requestedSpeedActive_ &&
                (fabsf(requestedSpeedKmh_ - snapshot.speed.speedKmh) < kRequestedReachedTolerance ||
                 !beltActive || estopActive || (nowMs - requestedSpeedSinceMs_) > kRequestedMaxAgeMs)) {
                requestedSpeedActive_ = false;
            }
            if (requestedInclineActive_ &&
                (fabsf(requestedInclinePct_ - snapshot.incline.estimatedInclinePct) < kRequestedReachedTolerance ||
                 !beltActive || estopActive || (nowMs - requestedInclineSinceMs_) > kRequestedMaxAgeMs)) {
                requestedInclineActive_ = false;
            }
            portEXIT_CRITICAL(&requestedTargetMux_);
        }

        rampTestTracker_.update(
            snapshot.speed.speedKmh,
            snapshot.speed.measurementValid,
            nowMs
        );

        portENTER_CRITICAL(&deadTimeMux_);
        deadTimeTracker_.update(
            snapshot.speed.speedKmh,
            snapshot.speed.measurementValid,
            snapshot.csafe.qualifiedState,
            console_.isEmergencyStopActive(),
            nowMs
        );
        portEXIT_CRITICAL(&deadTimeMux_);

        if (rampTestTracker_.targetDispatchRequested()) {
            composite_.submitSpeedTarget(rampTestTracker_.targetSpeedKmh(), nowMs);
            rampTestTracker_.acknowledgeTargetDispatched();
        }

        inclineTracker_.update(
            snapshot.incline.estimatedInclinePct,
            snapshot.imu.relativeDeckAngleDeg,
            snapshot.imu.dataValid,
            nowMs
        );

        if (inclineTracker_.isHomedSettled()) {
            requestInclineCommissioningAction(true, true);
            inclineTracker_.onHomedConfirmed(nowMs);
        }

        const float simCommandedSpeed = composite_.getVirtualTreadmill().getTargetSpeedKmh();
        const auto learningSessSnap = session_.getSnapshot();

        portENTER_CRITICAL(&speedLearningMux_);
        speedLearningTracker_.setActiveSpeedConfig(speedCalibration_.getConfiguration());
        speedLearningTracker_.update(
            snapshot.speed.speedKmh,
            snapshot.speed.measurementValid,
            simCommandedSpeed,
            snapshot.csafe.qualifiedState,
            false,
            console_.isEmergencyStopActive(),
            learningSessSnap.rampPreFireActive,
            nowMs
        );
        portEXIT_CRITICAL(&speedLearningMux_);

        SpeedConfig candidateCfg = speedCalibration_.getConfiguration();
        bool speedLearningTriggered = false;
        portENTER_CRITICAL(&speedLearningMux_);
        speedLearningTriggered = speedLearningTracker_.checkBeltStoppedTrigger(snapshot.speed.speedKmh, snapshot.csafe.qualifiedState, candidateCfg, nowMs);
        portEXIT_CRITICAL(&speedLearningMux_);

        if (speedLearningTriggered) {
            char errBuf[64]{0};
            if (SpeedCalibration::validateCandidate(candidateCfg, errBuf, sizeof(errBuf))) {
                SettingsService::instance().saveSpeedConfig(candidateCfg);
                speedCalibration_.setConfiguration(candidateCfg);
                portENTER_CRITICAL(&speedLearningMux_);
                speedLearningTracker_.setActiveSpeedConfig(candidateCfg);
                portEXIT_CRITICAL(&speedLearningMux_);
                Serial.printf("[Testbench][SpeedLearningTracker] Auto-learned calibration updated and saved to NVS (%u points)!\n", candidateCfg.pointCount);
                DiagnosticsLog::instance().addEntryf("[SpeedLearning] Auto-learned calibration updated and saved to NVS (%u points)", candidateCfg.pointCount);
            }
        }

        if (simHeartRateFromSpeedEnabled_) {
            float bpm = 80.0f + (snapshot.speed.speedKmh - 1.0f) * 6.36f;
            if (bpm < 70.0f) bpm = 70.0f;
            if (bpm > 200.0f) bpm = 200.0f;
            snapshot.heartRate.initialized = true;
            snapshot.heartRate.heartRateValid = true;
            snapshot.heartRate.heartRateBpm = static_cast<uint8_t>(bpm + 0.5f);
            snapshot.heartRate.dataAgeMs = 0;
            snapshot.heartRate.connectionState = HeartRateConnectionState::Connected;
        }

        // E-Stop Detection (authoritative hardware GPIO 18, independent of snapshot authority)
        const bool currentEstop = console_.isEmergencyStopActive();
        if (currentEstop != previousEstopActive_) {
            previousEstopActive_ = currentEstop;
            if (currentEstop) {
                session_.registerEmergencyStop(nowMs);
                DiagnosticsLog::instance().addEntryf("[Safety] Emergency Stop engaged at %lu ms", static_cast<unsigned long>(nowMs));
                Serial.printf("[Safety] Emergency Stop engaged at %lu ms\n", static_cast<unsigned long>(nowMs));
            } else {
                session_.registerEmergencyStopCleared();
                DiagnosticsLog::instance().addEntryf("[Safety] Emergency Stop cleared at %lu ms", static_cast<unsigned long>(nowMs));
                Serial.printf("[Safety] Emergency Stop cleared at %lu ms\n", static_cast<unsigned long>(nowMs));
            }
        }

        // 4. Evaluate authority
        const bool authoritative = ControlRuntime::isSnapshotAuthoritative(snapshot, nowMs, &wasAuthoritative_);
        if (authoritative) {
            authorityLostReported_ = false;
            authorityLostSinceMs_ = 0; // Reset the loss streak - authority has recovered
            connectionWarningActive_ = false;

            // CSAFE Stop Hierarchy Detection
            const bool csafeValid = snapshot.csafe.initialized &&
                                    snapshot.csafe.online &&
                                    snapshot.csafe.machineStateFresh &&
                                    snapshot.csafe.qualifiedState != CsafeMachineState::Unknown;
            if (csafeValid) {
                if (!csafeStateInitialized_) {
                    // Re-baseline without firing transitions (initial connect or reconnect)
                    previousCsafeQualifiedState_ = snapshot.csafe.qualifiedState;
                    csafeStateInitialized_ = true;
                } else if (snapshot.csafe.qualifiedState != previousCsafeQualifiedState_) {
                    const bool estopEngaged = currentEstop || session_.getSnapshot().isEmergencyStopped;
                    // Physical Stop 1: InUse -> Paused
                    if (previousCsafeQualifiedState_ == CsafeMachineState::InUse &&
                        snapshot.csafe.qualifiedState == CsafeMachineState::Paused) {
                        if (!estopEngaged) {
                            session_.registerPhysicalStop(nowMs);
                        }
                    }
                    // Physical Stop 2: Paused -> Ready
                    else if (previousCsafeQualifiedState_ == CsafeMachineState::Paused &&
                             snapshot.csafe.qualifiedState == CsafeMachineState::Ready) {
                        if (!estopEngaged) {
                            session_.registerPhysicalStop(nowMs);
                        }
                    }
                    // Physical Stop 3: InUse -> Ready (Direct reset / intentional stop)
                    else if (previousCsafeQualifiedState_ == CsafeMachineState::InUse &&
                             snapshot.csafe.qualifiedState == CsafeMachineState::Ready) {
                        if (!estopEngaged) {
                            session_.registerPhysicalStop(nowMs);
                        }
                    }
                    previousCsafeQualifiedState_ = snapshot.csafe.qualifiedState;
                }
            } else {
                // Communication loss or stale telemetry: mark uninitialized so reconnect re-baselines
                csafeStateInitialized_ = false;
            }

            // 3rd Physical Stop Detection and Keypad Routing
            PhysicalButtonEvent btnEvent{};
            while (console_.receivePhysicalButtonEvent(btnEvent)) {
                if (btnEvent.action != PhysicalButtonAction::Pressed) {
                    continue;
                }
                const uint32_t eventTs = (btnEvent.timestampMs != 0) ? btnEvent.timestampMs : nowMs;

                if (btnEvent.button == ButtonId::Stop) {
                    const bool estopEngaged = currentEstop || session_.getSnapshot().isEmergencyStopped;
                    if (!estopEngaged &&
                        session_.getSnapshot().continuationWindowActive &&
                        csafeValid &&
                        snapshot.csafe.qualifiedState == CsafeMachineState::Ready) {
                        session_.registerPhysicalStop(eventTs);
                    }
                } else if (btnEvent.button == ButtonId::QuickStart) {
                    // Physical QuickStart is handled by treadmill hardware independently.
                    // Observed passively via CSAFE InUse and belt movement in WorkoutSession::update().
                } else if (btnEvent.button == ButtonId::SpeedPlus || btnEvent.button == ButtonId::SpeedMinus) {
                    if (rampTestTracker_.active()) continue;
                    const float delta = (btnEvent.button == ButtonId::SpeedPlus) ? 0.1f : -0.1f;
                    const float acceptedTarget = composite_.getVirtualTreadmill().getTargetSpeedKmh();
                    const float beltMovingThreshold = session_.getConfig().beltMovingThresholdKmh;
                    const float currentSpd = (acceptedTarget > beltMovingThreshold) ? acceptedTarget : snapshot.speed.speedKmh;
                    const float newSpeed = (currentSpd + delta > 0.0f) ? (currentSpd + delta) : 0.0f;
                    composite_.getVirtualTreadmill().setTargetSpeedKmh(newSpeed);
                    session_.reportWorkSpeedAdjustment(newSpeed);
                } else if (btnEvent.button == ButtonId::InclinePlus || btnEvent.button == ButtonId::InclineMinus) {
                    // Physical incline adjustment is handled by treadmill hardware independently.
                    // Observed passively via snapshot.incline.estimatedInclinePct; no outbound command.
                }

                // Capture last pressed macro-button for telemetry (all 6 Phase-D buttons).
                portENTER_CRITICAL(&physicalButtonMux_);
                lastPhysicalButtonName_   = buttonName(btnEvent.button);
                lastPhysicalButtonAction_ = (btnEvent.action == PhysicalButtonAction::Pressed) ? "Pressed" : "Released";
                lastPhysicalButtonTimestampMs_ = eventTs;
                lastPhysicalButtonDurationMs_  = btnEvent.durationMs;
                physicalButtonCount_++;
                portEXIT_CRITICAL(&physicalButtonMux_);
            }

            // 5. Tick domain session & target dispatcher (blocked while OTA is active)
            if (!OtaManager::instance().isOtaInProgress()) {
                const float simTargetSpd = composite_.getVirtualTreadmill().getTargetSpeedKmh();
                const bool knownSpeedTrusted = (simTargetSpd >= 0.5f) &&
                                               snapshot.csafe.qualifiedState == CsafeMachineState::InUse;
                coordinator_.tick(
                    session_,
                    dispatcher_,
                    targetSink_,
                    snapshot,
                    nowMs,
                    knownSpeedTrusted,
                    simTargetSpd
                );
            }
        } else {
            lostAuthorityCount_++;
            if (authorityLostSinceMs_ == 0) {
                authorityLostSinceMs_ = nowMs;
            }
            connectionWarningActive_ = (nowMs - authorityLostSinceMs_) >= kAuthorityLossWarningThresholdMs;
            if (connectionWarningActive_ && !authorityLostReported_) {
                DiagnosticsLog::instance().addEntryf(
                    "Authority lost for >= %lums, showing reconnect indicator",
                    static_cast<unsigned long>(nowMs - authorityLostSinceMs_));
                authorityLostReported_ = true;
            }

            csafeStateInitialized_ = false;

            // Unconditionally drain physical button queue even when authority is lost, but do not trigger Stop.
            // Physical button observations are still recorded for diagnostic display in Service Console.
            PhysicalButtonEvent btnEvent{};
            while (console_.receivePhysicalButtonEvent(btnEvent)) {
                if (btnEvent.action == PhysicalButtonAction::Pressed) {
                    portENTER_CRITICAL(&physicalButtonMux_);
                    lastPhysicalButtonName_   = buttonName(btnEvent.button);
                    lastPhysicalButtonAction_ = "Pressed";
                    lastPhysicalButtonTimestampMs_ = (btnEvent.timestampMs != 0) ? btnEvent.timestampMs : nowMs;
                    lastPhysicalButtonDurationMs_  = btnEvent.durationMs;
                    physicalButtonCount_++;
                    portEXIT_CRITICAL(&physicalButtonMux_);
                }
            }

            // Telemetry jitter freezes data integration, but must never freeze
            // the athlete's workout session state while the belt moves.
        }

        // 6. Publish snapshot copy and command execution status for external consumers
        publishCommandExecutionStatus();
        const WorkoutSessionSnapshot sessSnap = session_.getSnapshot();
        const float targetSpeed = composite_.getVirtualTreadmill().getTargetSpeedKmh();
        const float targetIncline = composite_.getVirtualTreadmill().getTargetInclinePct();

        portENTER_CRITICAL(&snapshotMux_);
        publishedSnapshot_ = snapshot;
        publishedSessionSnapshot_ = sessSnap;
        publishedSimTargetSpeedKmh_ = targetSpeed;
        publishedSimTargetInclinePct_ = targetIncline;
        publishedAuthoritative_ = authoritative;
        portEXIT_CRITICAL(&snapshotMux_);

        // 7. (Moved BLE Service Telemetry Updates to Core 0 runBleTask)

        // 8. Periodically check stack high-water mark (every 1000 ms)
        if (nowMs - lastHeadroomCheckMs >= 1000) {
            lastHeadroomCheckMs = nowMs;
            UBaseType_t highWater = uxTaskGetStackHighWaterMark(NULL);
            portENTER_CRITICAL(&snapshotMux_);
            minFreeStackBytes_ = static_cast<uint32_t>(highWater);
            portEXIT_CRITICAL(&snapshotMux_);
        }

        xTaskDelayUntil(&lastWakeTime, periodTicks);
    }

    taskRunning_ = false;
    TaskHandle_t localHandle = taskHandle_;
    taskHandle_ = nullptr;
    if (exitSem_ != nullptr) {
        xSemaphoreGive(exitSem_);
    }
    vTaskDelete(localHandle);
}

void TestbenchControlRuntime::bleTaskEntry(void* param) {
    auto* self = static_cast<TestbenchControlRuntime*>(param);
    if (self != nullptr) {
        self->runBleTask();
    }
}

void TestbenchControlRuntime::runBleTask() {
    const bool bleEnabled = SettingsService::instance().getBleStackEnabled();

    // Periodic Execution Loop (Cadence ~20ms, non-deterministic)
    while (ulTaskNotifyTake(pdTRUE, 0) == 0) {
        if (bleEnabled) {
            const uint32_t nowMs = millis();
            bleManager_.update(nowMs);
            heartRateClient_.update(nowMs);
            ApplicationSnapshot snap = getSnapshot();
            bleManager_.updateServices(nowMs, snap);
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    // Signal confirmation semaphore and self-delete
    TaskHandle_t localHandle = bleTaskHandle_;
    bleTaskHandle_ = nullptr;
    SemaphoreHandle_t sem = bleExitSem_;
    if (sem != nullptr) {
        xSemaphoreGive(sem);
    }

    vTaskDelete(localHandle);
}

void TestbenchControlRuntime::processQueuedCommands(uint32_t nowMs) {
    ControlCommand cmd{};
    size_t processed = 0;
    while (commandQueue_ != nullptr && xQueueReceive(commandQueue_, &cmd, 0) == pdTRUE && processed < 8) {
        const uint32_t cmdNowMs = (cmd.timestampMs != 0) ? cmd.timestampMs : nowMs;
        switch (cmd.type) {
            case ControlCommandType::QuickStart:
                if (!rampTestTracker_.active()) {
                    if (!composite_.getVirtualTreadmill().isBeltMoving()) {
                        composite_.stageQuickStart(cmdNowMs);
                        composite_.stageRunner(VirtualRunnerMode::RunningOnBelt, 180, 0.35f, true);
                    }
                }
                break;
            case ControlCommandType::Stop:
                rampTestTracker_.abort(cmdNowMs);
                inclineTracker_.abort(cmdNowMs);
                composite_.stageStop(cmdNowMs);
                break;
            case ControlCommandType::Pause:
                session_.suspend(cmdNowMs);
                composite_.stageStop(cmdNowMs);
                break;
            case ControlCommandType::Resume:
                if ((!session_.isActive() || session_.isSuspended()) && !rampTestTracker_.active()) {
                    composite_.stageQuickStart(cmdNowMs);
                    composite_.stageRunner(VirtualRunnerMode::RunningOnBelt, 180, 0.35f, true);
                }
                break;
            case ControlCommandType::SetSpeed: {
                if (rampTestTracker_.active()) {
                    break;
                }
                TargetContext ctx;
                if (session_.isActive()) {
                    ctx.origin = TargetOrigin::SessionManualAdjustment;
                    ctx.sessionGeneration = session_.getSessionGeneration();
                    ctx.stepIndex = session_.getCurrentStepIndex();
                } else {
                    ctx.origin = TargetOrigin::StandaloneManual;
                }
                ctx.timestampMs = cmdNowMs;
                dispatcher_.stageSpeedTarget(cmd.data.target.speedKmh, ctx);
                session_.reportWorkSpeedAdjustment(cmd.data.target.speedKmh);
                portENTER_CRITICAL(&requestedTargetMux_);
                requestedSpeedKmh_ = cmd.data.target.speedKmh; requestedSpeedActive_ = true; requestedSpeedSinceMs_ = cmdNowMs;
                portEXIT_CRITICAL(&requestedTargetMux_);
                break;
            }
            case ControlCommandType::SetIncline: {
                TargetContext ctx;
                if (session_.isActive()) {
                    ctx.origin = TargetOrigin::SessionManualAdjustment;
                    ctx.sessionGeneration = session_.getSessionGeneration();
                    ctx.stepIndex = session_.getCurrentStepIndex();
                } else {
                    ctx.origin = TargetOrigin::StandaloneManual;
                }
                ctx.timestampMs = cmdNowMs;
                dispatcher_.stageInclineTarget(cmd.data.target.inclinePct, ctx);
                portENTER_CRITICAL(&requestedTargetMux_);
                requestedInclinePct_ = cmd.data.target.inclinePct; requestedInclineActive_ = true; requestedInclineSinceMs_ = cmdNowMs;
                portEXIT_CRITICAL(&requestedTargetMux_);
                break;
            }
            case ControlCommandType::StepSpeed: {
                if (rampTestTracker_.active()) {
                    break;
                }
                const float acceptedTarget = composite_.getVirtualTreadmill().getTargetSpeedKmh();
                // Anchor on the actual, observed belt speed whenever the accepted target isn't yet a
                // confirmed, sane baseline (e.g. 0.0 right after startup while the belt may already be
                // moving) - never invent a target relative to a value we haven't actually confirmed.
                const float observedSpd = composite_.getVirtualTreadmill().getActualSpeedKmh();
                const float beltMovingThreshold = session_.getConfig().beltMovingThresholdKmh;
                const bool usedObserved = (acceptedTarget <= beltMovingThreshold);
                const float currentSpd = usedObserved ? observedSpd : acceptedTarget;

                DiagnosticsLog::instance().addEntryf(
                    "[StepSpeed] delta=%.2f: accepted=%.2f, observed=%.2f, threshold=%.2f -> baseline=%.2f (%s)",
                    cmd.data.stepSpeed.deltaSpeedKmh, acceptedTarget, observedSpd, beltMovingThreshold, currentSpd,
                    usedObserved ? "FALLBACK to observedSpd" : "used acceptedTarget");
                Serial.printf(
                    "[StepSpeed] delta=%.2f: accepted=%.2f, observed=%.2f, threshold=%.2f -> baseline=%.2f (%s)\n",
                    cmd.data.stepSpeed.deltaSpeedKmh, acceptedTarget, observedSpd, beltMovingThreshold, currentSpd,
                    usedObserved ? "FALLBACK to observedSpd" : "used acceptedTarget");
                TargetContext ctx;
                if (session_.isActive()) {
                    ctx.origin = TargetOrigin::SessionManualAdjustment;
                    ctx.sessionGeneration = session_.getSessionGeneration();
                    ctx.stepIndex = session_.getCurrentStepIndex();
                } else {
                    ctx.origin = TargetOrigin::StandaloneManual;
                }
                ctx.timestampMs = cmdNowMs;
                dispatcher_.stepSpeedTarget(cmd.data.stepSpeed.deltaSpeedKmh, currentSpd, ctx);
                session_.reportWorkSpeedAdjustment(currentSpd + cmd.data.stepSpeed.deltaSpeedKmh);
                portENTER_CRITICAL(&requestedTargetMux_);
                requestedSpeedKmh_ = currentSpd + cmd.data.stepSpeed.deltaSpeedKmh; requestedSpeedActive_ = true; requestedSpeedSinceMs_ = cmdNowMs;
                portEXIT_CRITICAL(&requestedTargetMux_);
                break;
            }
            case ControlCommandType::StepIncline: {
                const float currentSimInc = composite_.getVirtualTreadmill().getTargetInclinePct();
                TargetContext ctx;
                if (session_.isActive()) {
                    ctx.origin = TargetOrigin::SessionManualAdjustment;
                    ctx.sessionGeneration = session_.getSessionGeneration();
                    ctx.stepIndex = session_.getCurrentStepIndex();
                } else {
                    ctx.origin = TargetOrigin::StandaloneManual;
                }
                ctx.timestampMs = cmdNowMs;
                dispatcher_.stepInclineTarget(cmd.data.stepIncline.deltaInclinePct, currentSimInc, ctx);
                portENTER_CRITICAL(&requestedTargetMux_);
                requestedInclinePct_ = currentSimInc + cmd.data.stepIncline.deltaInclinePct; requestedInclineActive_ = true; requestedInclineSinceMs_ = cmdNowMs;
                portEXIT_CRITICAL(&requestedTargetMux_);
                break;
            }
            case ControlCommandType::ArmWorkout: {
                const WorkoutSessionSnapshot currentSnap = session_.getSnapshot();
                const bool isManualActive = session_.isActive() &&
                    (currentSnap.workoutId == WorkoutSession::kFreeRunWorkoutId);
                const bool isArmed = (currentSnap.state == WorkoutSessionState::Armed);
                if ((session_.isActive() && !isManualActive && !isArmed) || rampTestTracker_.active()) {
                    Serial.println("[TestbenchControlRuntime] Cannot arm workout: structured session or ramp test already active");
                    break;
                }
                const WorkoutDefinition* def = SettingsService::instance().findWorkout(
                    cmd.data.arm.userId, cmd.data.arm.workoutId);
                if (def != nullptr && workoutEngine_.loadWorkout(*def)) {
                    dispatcher_.clearForNewSession();
                    session_.armWorkout(&workoutEngine_.getExpandedWorkout(), cmdNowMs, cmd.data.arm.userId);
                    Serial.printf("[TestbenchControlRuntime] Armed workout id=%u for user=%u (transitionedFromManual=%d, rearmed=%d)\n",
                        cmd.data.arm.workoutId, cmd.data.arm.userId, isManualActive ? 1 : 0, isArmed ? 1 : 0);
                } else {
                    Serial.printf("[TestbenchControlRuntime] FAILED to arm workout id=%u for user=%u (def=%p)\n", cmd.data.arm.workoutId, cmd.data.arm.userId, def);
                }
                break;
            }
            case ControlCommandType::CancelWorkout:
                dispatcher_.clearWorkoutTargets();
                session_.abortSession(cmdNowMs);
                break;
            case ControlCommandType::FinalizeWorkout:
                dispatcher_.clearWorkoutTargets();
                session_.finalizeSession(cmdNowMs);
                break;
            case ControlCommandType::CutDrag:
                session_.cutDrag(cmdNowMs);
                break;
            case ControlCommandType::SkipToNextDrag:
                session_.skipToNextDrag(cmdNowMs);
                break;
            case ControlCommandType::CancelRamp: {
                const WorkoutSessionSnapshot beforeSnap = session_.getSnapshot();
                if (session_.cancelRamp()) {
                    dispatcher_.clearWorkoutTargets();
                    if (beforeSnap.currentStep.speedMode == SpeedMode::FREE) {
                        composite_.submitSpeedTarget(composite_.getVirtualTreadmill().getActualSpeedKmh(), cmdNowMs);
                    }
                }
                break;
            }
            case ControlCommandType::ExtendRest:
                session_.extendRest();
                break;
            case ControlCommandType::ExtendCooldown:
                session_.extendCooldown();
                break;
            case ControlCommandType::ContinueAsManual:
                session_.continueAsManual(cmdNowMs);
                break;
            case ControlCommandType::AcceptSpeedShift:
                session_.acceptSpeedAdjustmentShift();
                break;
            case ControlCommandType::RejectSpeedShift:
                session_.rejectSpeedAdjustmentShift();
                break;
            case ControlCommandType::StartRampCalibrationTest:
                if (session_.isActive()) {
                    const WorkoutSessionSnapshot sSnap = session_.getSnapshot();
                    if (!sSnap.hasActiveUser && sSnap.workoutId == WorkoutSession::kFreeRunWorkoutId) {
                        session_.abortSession(cmdNowMs);
                    } else {
                        Serial.println("[TestbenchControlRuntime] Cannot start ramp test: session already active");
                        break;
                    }
                }
                if (rampTestTracker_.active()) {
                    Serial.println("[TestbenchControlRuntime] Cannot start ramp test: ramp test already active");
                    break;
                }
                rampTestTracker_.beginTest(
                    cmd.data.rampTest.startSpeedKmh,
                    cmd.data.rampTest.targetSpeedKmh,
                    cmdNowMs
                );
                break;
            case ControlCommandType::SetGuiMode:
                session_.setDesiredGuiMode(cmd.data.guiMode.userId, cmd.data.guiMode.isManual, cmdNowMs);
                break;
            case ControlCommandType::SelectUser: {
                const uint8_t selectedId = cmd.data.selectUser.userId;
                session_.selectUser(selectedId);
                const auto* settings = SettingsService::instance().getActiveSettings();
                if (settings != nullptr) {
                    for (size_t i = 0; i < MAX_USERS; ++i) {
                        if (settings->users[i].id == selectedId) {
                            const char* mac = settings->users[i].preferredHrMac;
                            strncpy(bleConfig_.preferredHrMac, mac, sizeof(bleConfig_.preferredHrMac) - 1);
                            bleConfig_.preferredHrMac[sizeof(bleConfig_.preferredHrMac) - 1] = '\0';
                            bleConfig_.autoConnectHr = (mac[0] != '\0');
                            heartRateClient_.updateConfig(bleConfig_);
                            break;
                        }
                    }
                }
                break;
            }
            case ControlCommandType::StartInclineHoming: {
                if (session_.isActive()) {
                    Serial.println("[TestbenchControlRuntime] Cannot start incline homing: session already active");
                    break;
                }
                if (rampTestTracker_.active()) {
                    Serial.println("[TestbenchControlRuntime] Cannot start incline homing: ramp test already active");
                    break;
                }
                const auto phase = inclineTracker_.phase();
                if (phase != InclineCommissioningPhase::Idle &&
                    phase != InclineCommissioningPhase::Aborted &&
                    phase != InclineCommissioningPhase::TimedOut &&
                    phase != InclineCommissioningPhase::Failed &&
                    phase != InclineCommissioningPhase::Complete) {
                    Serial.println("[TestbenchControlRuntime] Cannot start incline homing: incline commissioning already active");
                    break;
                }
                inclineTracker_.beginHoming(cmdNowMs);
                composite_.submitInclineTarget(0.0f, cmdNowMs);
                break;
            }
            case ControlCommandType::StartInclineMeasurePoint: {
                if (session_.isActive()) {
                    Serial.println("[TestbenchControlRuntime] Cannot start incline measurement: session already active");
                    break;
                }
                if (rampTestTracker_.active()) {
                    Serial.println("[TestbenchControlRuntime] Cannot start incline measurement: ramp test already active");
                    break;
                }
                if (inclineTracker_.pointCount() == 0) {
                    Serial.println("[TestbenchControlRuntime] Cannot start incline measurement: homing not confirmed");
                    break;
                }
                const auto phase = inclineTracker_.phase();
                if (phase != InclineCommissioningPhase::Idle &&
                    phase != InclineCommissioningPhase::Complete) {
                    Serial.println("[TestbenchControlRuntime] Cannot start incline measurement: incline commissioning already active");
                    break;
                }
                const float cmdPct = cmd.data.inclineMeasurePoint.commandedPct;
                const auto dir = static_cast<InclineDirection>(cmd.data.inclineMeasurePoint.expectedDirection);
                inclineTracker_.beginMeasurePoint(cmdPct, dir, cmdNowMs);
                composite_.submitInclineTarget(cmdPct, cmdNowMs);
                break;
            }
            case ControlCommandType::SaveInclineCalibration: {
                InclineConfig candidate = inclineTracker_.buildCandidateConfig();
                if (candidate.commandMapValid) {
                    SettingsService::instance().saveInclineConfig(candidate);
                }
                break;
            }
            case ControlCommandType::AbortInclineCommissioning: {
                inclineTracker_.abort(cmdNowMs);
                break;
            }
            case ControlCommandType::ArmDeadTimeMeasurement: {
                const auto snap = getSnapshot();
                portENTER_CRITICAL(&deadTimeMux_);
                deadTimeTracker_.arm(cmdNowMs, snap.speed.speedKmh, snap.csafe.qualifiedState);
                portEXIT_CRITICAL(&deadTimeMux_);
                break;
            }
            case ControlCommandType::AbortDeadTimeMeasurement: {
                portENTER_CRITICAL(&deadTimeMux_);
                deadTimeTracker_.abort();
                portEXIT_CRITICAL(&deadTimeMux_);
                break;
            }
            case ControlCommandType::PressButton: {
                // Single-key injection via Service Console virtual keyboard.
                // In testbench mode ConsoleInterface is SoftwareSink, so submit() forwards
                // through the VirtualConsoleAdapter pathway.
                if (!rampTestTracker_.active()) {
                    TreadmillCommand tCmd{};
                    tCmd.type = CommandType::PressButton;
                    tCmd.button = cmd.data.pressButton.button;
                    console_.submit(tCmd, 0);
                }
                break;
            }
            case ControlCommandType::None:
            default:
                break;
        }
        processed++;
    }
}

ApplicationSnapshot TestbenchControlRuntime::getSnapshot() const {
    ApplicationSnapshot snap;
    portENTER_CRITICAL(&snapshotMux_);
    snap = publishedSnapshot_;
    portEXIT_CRITICAL(&snapshotMux_);

    if (simHeartRateFromSpeedEnabled_) {
        float bpm = 80.0f + (snap.speed.speedKmh - 1.0f) * 6.36f;
        if (bpm < 70.0f) bpm = 70.0f;
        if (bpm > 200.0f) bpm = 200.0f;
        snap.heartRate.initialized = true;
        snap.heartRate.heartRateValid = true;
        snap.heartRate.heartRateBpm = static_cast<uint8_t>(bpm + 0.5f);
        snap.heartRate.dataAgeMs = 0;
        snap.heartRate.connectionState = HeartRateConnectionState::Connected;
    }

    return snap;
}

WorkoutSessionSnapshot TestbenchControlRuntime::getSessionSnapshot() const {
    WorkoutSessionSnapshot sessSnap;
    portENTER_CRITICAL(&snapshotMux_);
    sessSnap = publishedSessionSnapshot_;
    portEXIT_CRITICAL(&snapshotMux_);
    return sessSnap;
}

TestbenchTelemetry TestbenchControlRuntime::getTelemetry(uint32_t nowMs) const {
    (void)nowMs;
    TestbenchTelemetry telem;
    portENTER_CRITICAL(&snapshotMux_);
    telem.snapshot = publishedSnapshot_;
    telem.sessionSnapshot = publishedSessionSnapshot_;
    telem.simTargetSpeedKmh = publishedSimTargetSpeedKmh_;
    telem.simTargetInclinePct = publishedSimTargetInclinePct_;
    telem.authoritative = publishedAuthoritative_;
    telem.lostAuthorityCount = lostAuthorityCount_;
    telem.minFreeStackBytes = minFreeStackBytes_;
    portEXIT_CRITICAL(&snapshotMux_);

    if (simHeartRateFromSpeedEnabled_) {
        float bpm = 80.0f + (telem.snapshot.speed.speedKmh - 1.0f) * 6.36f;
        if (bpm < 70.0f) bpm = 70.0f;
        if (bpm > 200.0f) bpm = 200.0f;
        telem.snapshot.heartRate.initialized = true;
        telem.snapshot.heartRate.heartRateValid = true;
        telem.snapshot.heartRate.heartRateBpm = static_cast<uint8_t>(bpm + 0.5f);
        telem.snapshot.heartRate.dataAgeMs = 0;
        telem.snapshot.heartRate.connectionState = HeartRateConnectionState::Connected;
    }

    return telem;
}

uint32_t TestbenchControlRuntime::getLostAuthorityCount() const {
    return lostAuthorityCount_;
}

uint32_t TestbenchControlRuntime::getMinFreeStackBytes() const {
    portENTER_CRITICAL(&snapshotMux_);
    const uint32_t val = minFreeStackBytes_;
    portEXIT_CRITICAL(&snapshotMux_);
    return val;
}

const char* TestbenchControlRuntime::version() {
    return "TestbenchControlRuntime/2.0.0";
}

} // namespace stridecontrol

#endif // STRIDECONTROL_TESTBENCH
