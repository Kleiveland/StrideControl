#include <unity.h>
#ifdef ARDUINO
#include <Arduino.h>
#endif
#include <cmath>
#include <cstring>
#include "WorkoutSession.h"
#include "WorkoutExpander.h"
#include "WorkoutDispatcher.h"
#include "TreadmillSimulator.h"
#include "TreadmillController.h"
#include "TreadmillControllerAdapter.h"
#include "ControlCoordinator.h"
#include "ControlRuntime.h"
#if defined(STRIDECONTROL_TESTBENCH)
#include "TestbenchControlRuntime.h"
#include "SettingsService.h"
#endif
#include "ConsoleInterface.h"
#include "SpeedCalibration.h"
#include "DiagnosticsService.h"
#include "InclineVerifier.h"
#include "RampTestTracker.h"

using namespace stridecontrol;

static ConsoleInterface s_console;
static SpeedCalibration s_calibration;
static DiagnosticsService s_diagnostics;
static ExpandedWorkout s_testWorkout;
static ExpandedWorkout s_testWorkout2;

class MockOrchestrator : public ApplicationOrchestrator {
public:
    void setSnapshot(const ApplicationSnapshot& snap) {
        portENTER_CRITICAL(&mux_);
        snap_ = snap;
        portEXIT_CRITICAL(&mux_);
    }

    ApplicationSnapshot getSnapshot() const override {
        portENTER_CRITICAL(&mux_);
        ApplicationSnapshot s = snap_;
        portEXIT_CRITICAL(&mux_);
        return s;
    }

private:
    mutable portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
    ApplicationSnapshot snap_{};
};

static MockOrchestrator s_mockOrchestrator;

static void initTestWorkout(ExpandedWorkout& ew) {
    memset(&ew, 0, sizeof(ExpandedWorkout));
    ew.workoutId = 303;
    strncpy(ew.workoutName, "RUNTIME TEST", sizeof(ew.workoutName) - 1);
    ew.totalSteps = 2;

    // Step 0: Warmup, FIXED 10.0 km/h, 2% incline
    ew.steps[0].stepIndex = 0;
    ew.steps[0].role = StepRole::WARMUP;
    ew.steps[0].durationType = DurationType::TIME_SECONDS;
    ew.steps[0].durationValue = 60;
    ew.steps[0].speedMode = SpeedMode::FIXED;
    ew.steps[0].targetSpeedKmh = 10.0f;
    ew.steps[0].setIncline = true;
    ew.steps[0].targetInclinePct = 2;

    // Step 1: Work, FIXED 14.0 km/h, 4% incline
    ew.steps[1].stepIndex = 1;
    ew.steps[1].role = StepRole::WORK;
    ew.steps[1].durationType = DurationType::TIME_SECONDS;
    ew.steps[1].durationValue = 120;
    ew.steps[1].speedMode = SpeedMode::FIXED;
    ew.steps[1].targetSpeedKmh = 14.0f;
    ew.steps[1].setIncline = true;
    ew.steps[1].targetInclinePct = 4;
}

void setUp() {
    initTestWorkout(s_testWorkout);
    initTestWorkout(s_testWorkout2);
}

void tearDown() {
    s_console.end();
}

static void setCsafeSnapshotState(ApplicationSnapshot& snap, CsafeMachineState state, bool online = true, bool fresh = true) {
    snap.csafe.initialized = true;
    snap.csafe.online = online;
    snap.csafe.linkStatus = online ? CsafeLinkStatus::Online : CsafeLinkStatus::TimedOut;
    snap.csafe.qualifiedState = state;
    snap.csafe.reportedState = state;
    snap.csafe.machineStateFresh = fresh;
    snap.csafe.rawStateByte = static_cast<uint8_t>(state);
    snap.csafe.stateNibble = static_cast<uint8_t>(state) & 0x0F;
}

static ApplicationSnapshot makeAuthoritativeSnapshot(uint32_t nowMs, float speedKmh, double distanceKm) {
    ApplicationSnapshot snap{};
    snap.timestampMs = nowMs;
    snap.sequenceNumber = 10;

    snap.speed.initialized = true;
    snap.speed.speedKmh = speedKmh;
    if (speedKmh > 0.1f) {
        snap.speed.signalPresent = true;
        snap.speed.measurementValid = true;
        snap.speed.status = SpeedSensorStatus::Measuring;
    } else {
        snap.speed.signalPresent = false;
        snap.speed.measurementValid = false;
        snap.speed.status = SpeedSensorStatus::TimedOut; // Standstill exemption
    }

    snap.incline.initialized = true;
    snap.incline.status = InclineStatus::Ready;
    snap.incline.estimatedInclinePct = 2.0f;

    snap.runner.initialized = true;
    snap.runner.status = (speedKmh > 0.1f) ? RunnerDynamicsStatus::Tracking : RunnerDynamicsStatus::Ready;
    snap.runner.validatedDistanceKm = distanceKm;
    snap.runner.speedCreditEnabled = true;
    snap.runner.distanceValid = true;
    snap.runner.distancePauseReason = (speedKmh > 0.1f) ? RunnerDistancePauseReason::None : RunnerDistancePauseReason::BeltStopped;

    snap.health.isHealthy = true;
    snap.health.highestSeverity = FaultSeverity::None;

    if (speedKmh > 0.1f) {
        setCsafeSnapshotState(snap, CsafeMachineState::InUse, true, true);
    } else {
        setCsafeSnapshotState(snap, CsafeMachineState::Ready, true, true);
    }

    return snap;
}

// 1. Exactly one ControlRuntime owner path
void test_control_runtime_single_owner_path() {
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);

    TEST_ASSERT_TRUE(runtime.begin());
    TEST_ASSERT_FALSE(runtime.isSessionActive());
    TEST_ASSERT_FALSE(runtime.isSessionSuspended());

    // Accessors reflect single internal instance
    WorkoutSessionSnapshot sSnap = runtime.getSessionSnapshot();
    TEST_ASSERT_EQUAL(WorkoutSessionState::Idle, sSnap.state);

    StagedTargets targets = runtime.getStagedTargets();
    TEST_ASSERT_FALSE(targets.pendingSpeed);
    TEST_ASSERT_FALSE(targets.pendingIncline);

    runtime.end();
}

// 2. Snapshot age rollover safety
void test_snapshot_age_rollover_safety() {
    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1000, 0.0f, 0.0);

    // Fresh snapshot
    TEST_ASSERT_TRUE(ControlRuntime::isSnapshotAuthoritative(snap, 1100)); // age 100ms <= 200ms

    // Stale snapshot
    TEST_ASSERT_FALSE(ControlRuntime::isSnapshotAuthoritative(snap, 1250)); // age 250ms > 200ms

    // Rollover near UINT32_MAX
    const uint32_t rolloverTimestamp = 0xFFFFFFF0; // 4294967280
    snap.timestampMs = rolloverTimestamp;

    // 26ms later across rollover (wraps to 10)
    TEST_ASSERT_TRUE(ControlRuntime::isSnapshotAuthoritative(snap, 10)); // age 26ms <= 200ms

    // 250ms later across rollover (wraps to 234)
    TEST_ASSERT_FALSE(ControlRuntime::isSnapshotAuthoritative(snap, 234)); // age 250ms > 200ms
}

// 3. Operational stopped snapshot acceptance (Standstill Exemption)
void test_operational_stopped_snapshot_acceptance() {
    // Belt stopped: measurementValid is false, status is TimedOut
    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1000, 0.0f, 0.0);
    snap.speed.measurementValid = false;
    snap.speed.status = SpeedSensorStatus::TimedOut;

    TEST_ASSERT_TRUE(ControlRuntime::isSnapshotAuthoritative(snap, 1050));

    // Also valid with AwaitingFirstPulse at initial startup
    snap.speed.status = SpeedSensorStatus::AwaitingFirstPulse;
    TEST_ASSERT_TRUE(ControlRuntime::isSnapshotAuthoritative(snap, 1050));

    // But HardwareError must be rejected
    snap.speed.status = SpeedSensorStatus::HardwareError;
    TEST_ASSERT_FALSE(ControlRuntime::isSnapshotAuthoritative(snap, 1050));
}

// 4. Stale moving snapshot rejection
void test_stale_moving_snapshot_rejection() {
    // Belt moving at 10 km/h with valid measuring status
    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1000, 10.0f, 0.5);
    TEST_ASSERT_TRUE(ControlRuntime::isSnapshotAuthoritative(snap, 1050));

    // Moving belt with lost pulses (status transitioned to TimedOut)
    snap.speed.status = SpeedSensorStatus::TimedOut;
    snap.speed.measurementValid = false;
    TEST_ASSERT_FALSE(ControlRuntime::isSnapshotAuthoritative(snap, 1050));
}

// 5. Critical and fatal system health rejection
void test_critical_fatal_health_rejection() {
    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1000, 5.0f, 0.1);
    TEST_ASSERT_TRUE(ControlRuntime::isSnapshotAuthoritative(snap, 1050));

    // Warning severity allowed
    snap.health.highestSeverity = FaultSeverity::Warning;
    TEST_ASSERT_TRUE(ControlRuntime::isSnapshotAuthoritative(snap, 1050));

    // Critical rejected
    snap.health.highestSeverity = FaultSeverity::Critical;
    TEST_ASSERT_FALSE(ControlRuntime::isSnapshotAuthoritative(snap, 1050));

    // Fatal rejected
    snap.health.highestSeverity = FaultSeverity::Fatal;
    TEST_ASSERT_FALSE(ControlRuntime::isSnapshotAuthoritative(snap, 1050));
}

// 6. No session tick when snapshot is unauthorized
void test_no_session_tick_when_unauthorized() {
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    runtime.begin();

    TEST_ASSERT_TRUE(runtime.armWorkout(&s_testWorkout, 1000));
    TEST_ASSERT_EQUAL(WorkoutSessionState::Armed, runtime.getSessionSnapshot().state);

    // Pass default unpopulated snapshot
    ApplicationSnapshot emptySnap{};
    runtime.update(emptySnap, 1050);

    // Session remains in Armed, did not advance
    TEST_ASSERT_EQUAL(WorkoutSessionState::Armed, runtime.getSessionSnapshot().state);
    TEST_ASSERT_EQUAL_UINT32(1, runtime.getLostAuthorityCount());

    runtime.end();
}

// 7. No dispatcher delivery when snapshot is unauthorized
void test_no_dispatcher_delivery_when_unauthorized() {
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    runtime.begin();

    runtime.armWorkout(&s_testWorkout, 1000);

    // Provide valid snapshot to activate session and emit intent
    ApplicationSnapshot validSnap = makeAuthoritativeSnapshot(1000, 1.0f, 0.0);
    runtime.update(validSnap, 1000);

    // Targets were staged
    TEST_ASSERT_TRUE(runtime.isSessionActive());
    StagedTargets targets = runtime.getStagedTargets();
    TEST_ASSERT_TRUE(targets.pendingSpeed || targets.pendingIncline);

    // Now send unauthorized snapshot
    ApplicationSnapshot staleSnap = validSnap;
    staleSnap.timestampMs = 500; // 600ms old at nowMs=1100 -> unauthorized!
    runtime.update(staleSnap, 1100);

    // Dispatcher was not ticked for delivery, staged targets preserved
    StagedTargets targetsAfter = runtime.getStagedTargets();
    TEST_ASSERT_EQUAL(targets.pendingSpeed, targetsAfter.pendingSpeed);
    TEST_ASSERT_EQUAL(targets.pendingIncline, targetsAfter.pendingIncline);

    runtime.end();
}

// 8. Existing staged targets survive authority loss without being delivered
void test_staged_targets_survive_authority_loss() {
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    runtime.begin();

    runtime.armWorkout(&s_testWorkout, 1000);

    // Valid tick stages targets
    ApplicationSnapshot validSnap = makeAuthoritativeSnapshot(1000, 1.0f, 0.0);
    runtime.update(validSnap, 1000);
    TEST_ASSERT_TRUE(runtime.getStagedTargets().pendingSpeed);

    // 5 consecutive unauthorized ticks
    for (uint32_t t = 1100; t <= 1500; t += 100) {
        ApplicationSnapshot badSnap{};
        runtime.update(badSnap, t);
        // Staged speed target survives!
        TEST_ASSERT_TRUE(runtime.getStagedTargets().pendingSpeed);
        TEST_ASSERT_EQUAL_FLOAT(10.0f, runtime.getStagedTargets().speedKmh);
    }

    runtime.end();
}

// 9. Session time does not jump after authority recovery
void test_session_time_freeze_after_authority_loss() {
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    runtime.begin();

    runtime.armWorkout(&s_testWorkout, 1000);

    // Run session normally for 5 seconds (1000 -> 6000)
    for (uint32_t t = 1000; t <= 6000; t += 1000) {
        ApplicationSnapshot snap = makeAuthoritativeSnapshot(t, 10.0f, 0.01 * (t - 1000));
        runtime.update(snap, t);
    }
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, runtime.getSessionSnapshot().state);
    uint32_t elapsedBefore = runtime.getSessionSnapshot().totalElapsedTimeMs;
    TEST_ASSERT_EQUAL_UINT32(5000, elapsedBefore);

    // 10 seconds of telemetry blackout (6000 -> 16000)
    for (uint32_t t = 7000; t <= 16000; t += 1000) {
        ApplicationSnapshot badSnap{}; // Unauthorized
        runtime.update(badSnap, t);
    }
    // Lost snapshot policy suspended the session to freeze time
    TEST_ASSERT_TRUE(runtime.isSessionSuspended());

    // Authority recovers at t = 17000 with moving belt
    ApplicationSnapshot recoveredSnap = makeAuthoritativeSnapshot(17000, 10.0f, 0.05);
    runtime.update(recoveredSnap, 17000);

    // Run for 1 more second (17000 -> 18000)
    ApplicationSnapshot nextSnap = makeAuthoritativeSnapshot(18000, 10.0f, 0.06);
    runtime.update(nextSnap, 18000);

    // Total elapsed time must be 6000 ms, NOT 17000 ms!
    uint32_t elapsedAfter = runtime.getSessionSnapshot().totalElapsedTimeMs;
    TEST_ASSERT_EQUAL_UINT32(6000, elapsedAfter);

    runtime.end();
}

// 10. WorkoutEngine cannot be rebound or reset while session is active
void test_workout_engine_rebinding_guards() {
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    runtime.begin();

    TEST_ASSERT_TRUE(runtime.armWorkout(&s_testWorkout, 1000));

    // Activate session
    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1000, 1.0f, 0.0);
    runtime.update(snap, 1000);
    TEST_ASSERT_TRUE(runtime.isSessionActive());
    TEST_ASSERT_FALSE(runtime.canSafelyModifyWorkoutEngine());

    // Rebinding while active must be rejected
    TEST_ASSERT_FALSE(runtime.armWorkout(&s_testWorkout2, 1050));

    // Abort session
    TEST_ASSERT_TRUE(runtime.abortWorkout(1100));
    TEST_ASSERT_FALSE(runtime.isSessionActive());
    TEST_ASSERT_TRUE(runtime.canSafelyModifyWorkoutEngine());

    // Rebinding now allowed
    TEST_ASSERT_TRUE(runtime.armWorkout(&s_testWorkout2, 1200));

    runtime.end();
}

// 11. Controller, session, and dispatcher tick ordering
void test_controller_session_dispatcher_ordering() {
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    runtime.begin();

    runtime.armWorkout(&s_testWorkout, 1000);

    // Valid tick
    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1000, 1.0f, 0.0);
    runtime.update(snap, 1000);

    // Controller updated, session transitioned to Running, dispatcher staged targets
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, runtime.getSessionSnapshot().state);
    TEST_ASSERT_TRUE(runtime.getStagedTargets().pendingIncline || runtime.getStagedTargets().pendingSpeed);

    runtime.end();
}

// 12. No physical stop submission is introduced
void test_no_physical_stop_submission() {
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    runtime.begin();

    runtime.armWorkout(&s_testWorkout, 1000);

    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1000, 1.0f, 0.0);
    runtime.update(snap, 1000);

    // Finalize workout
    runtime.finalizeWorkout(2000);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Completed, runtime.getSessionSnapshot().state);

    // Controller snapshot must not show a forced physical stop command from session
    TreadmillControllerSnapshot cSnap = runtime.getControllerSnapshot();
    TEST_ASSERT_FALSE(cSnap.activeRequestValid);

    runtime.end();
}

// 13. Real controller delivery path when controller.isReady() == true
void test_real_controller_ready_delivery_path() {
    // Initialize ConsoleInterface so controller.isReady() returns true
    s_console.begin();
    TEST_ASSERT_TRUE(s_console.isReady());

    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());
    TEST_ASSERT_TRUE(runtime.isControllerReady());
    TEST_ASSERT_FALSE(runtime.isControllerBusy());

    // Arm workout with moving belt to start step 0 (2% incline, 10 km/h)
    TEST_ASSERT_TRUE(runtime.armWorkout(&s_testWorkout, 1000));
    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1000, 1.0f, 0.0);

    // Initial update: session enters Running and emits intent
    // Dispatcher stages both, sees controller ready & unbusy, delivers Incline first
    runtime.update(snap, 1000);

    // Verify incline was accepted and controller became busy
    TEST_ASSERT_TRUE(runtime.isControllerBusy());
    StagedTargets targetsAfterIncline = runtime.getStagedTargets();
    TEST_ASSERT_FALSE(targetsAfterIncline.pendingIncline); // Incline delivered!
    TEST_ASSERT_TRUE(targetsAfterIncline.pendingSpeed);    // Speed waiting for controller to clear busy

    // Wait for console background command to finish / fail, clearing busy and allowing speed delivery
    uint32_t t = 1020;
    while (t < 2000) {
        StagedTargets cur = runtime.getStagedTargets();
        if (!cur.pendingIncline && !cur.pendingSpeed) {
            break; // Both delivered!
        }
        delay(20);
        t += 20;
        snap.timestampMs = t;
        runtime.update(snap, t);
    }

    // Confirm both targets were delivered and staged targets are completely empty
    StagedTargets finalTargets = runtime.getStagedTargets();
    TEST_ASSERT_FALSE(finalTargets.pendingIncline);
    TEST_ASSERT_FALSE(finalTargets.pendingSpeed);

    runtime.end();
    s_console.end();
}

// 14. Real FreeRTOS task lifecycle pinned to Core 0
void test_control_task_freertos_lifecycle_core0() {
    uint32_t nowMs = millis();
    s_mockOrchestrator.setSnapshot(makeAuthoritativeSnapshot(nowMs, 0.0f, 0.0));

    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());

    TEST_ASSERT_FALSE(runtime.isTaskRunning());
    TEST_ASSERT_TRUE(runtime.startControlTask(&s_mockOrchestrator));
    delay(10);
    TEST_ASSERT_TRUE(runtime.isTaskRunning());

    // Allow multiple 20ms ticks to run on Core 0
    delay(140);

    uint32_t loops = runtime.getLoopCount();
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(5, loops);
    TEST_ASSERT_EQUAL_UINT32(0, runtime.getOverrunCount());
    TEST_ASSERT_EQUAL_UINT32(0, runtime.getDeadlineMissCount());

    // Clean teardown and verify task is no longer running
    TEST_ASSERT_TRUE(runtime.stopControlTask(1000));
    TEST_ASSERT_FALSE(runtime.isTaskRunning());

    runtime.end();
}

// 15. Asynchronous orchestrator snapshot ingestion driving session without caching
void test_control_task_orchestrator_snapshot_ingestion() {
    uint32_t t0 = millis();
    ApplicationSnapshot snap0 = makeAuthoritativeSnapshot(t0, 0.0f, 0.0);
    snap0.sequenceNumber = 100;
    s_mockOrchestrator.setSnapshot(snap0);

    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());
    TEST_ASSERT_TRUE(runtime.armWorkout(&s_testWorkout, t0));

    // Session starts in Armed
    TEST_ASSERT_EQUAL(WorkoutSessionState::Armed, runtime.getSessionSnapshot().state);

    // Start background task on Core 0
    TEST_ASSERT_TRUE(runtime.startControlTask(&s_mockOrchestrator));

    // Let task tick a few times while belt is stopped (standstill)
    delay(60);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Armed, runtime.getSessionSnapshot().state);

    // Asynchronously update mock orchestrator with moving belt and advancing sequenceNumber
    uint32_t t1 = millis();
    ApplicationSnapshot snap1 = makeAuthoritativeSnapshot(t1, 10.0f, 0.05);
    snap1.sequenceNumber = 101;
    s_mockOrchestrator.setSnapshot(snap1);

    // Wait for Core 0 task to asynchronously observe snap1 and advance session
    delay(80);

    // Session was actively transitioned from Armed to Running by Core 0 task!
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, runtime.getSessionSnapshot().state);
    TEST_ASSERT_TRUE(runtime.isSessionActive());

    // Next, asynchronously publish an expired/stale snapshot (300ms old > 200ms max age)
    uint32_t t2 = millis();
    ApplicationSnapshot snapStale = snap1;
    snapStale.sequenceNumber = 102;
    snapStale.timestampMs = t2 - 300; // 300ms old -> unauthorized!
    s_mockOrchestrator.setSnapshot(snapStale);

    // Wait for Core 0 task to process stale snapshot
    delay(80);

    // Task must have detected authority loss and suspended the session to freeze time
    TEST_ASSERT_TRUE(runtime.isSessionSuspended());
    TEST_ASSERT_GREATER_THAN_UINT32(0, runtime.getLostAuthorityCount());

    // Clean stop
    TEST_ASSERT_TRUE(runtime.stopControlTask(1000));
    runtime.end();
}

// CSAFE Stop Hierarchy Test 1: InUse -> Paused triggers 1st physical stop (session suspended)
void test_csafe_first_stop_inuse_to_paused_suspends_session() {
    s_console.begin(ConsoleExecutionMode::SoftwareSink);
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());
    TEST_ASSERT_TRUE(runtime.armWorkout(&s_testWorkout, 1000));

    // First snapshot: Moving belt, InUse state -> session transitions to Running
    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1020, 10.0f, 0.05);
    setCsafeSnapshotState(snap, CsafeMachineState::InUse);
    runtime.update(snap, 1020);

    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, runtime.getSessionSnapshot().state);
    TEST_ASSERT_EQUAL(0, runtime.getSessionSnapshot().physicalStopCount);

    // Stop 1 transition: CSAFE InUse -> Paused, belt decelerates
    snap = makeAuthoritativeSnapshot(1040, 0.0f, 0.05);
    setCsafeSnapshotState(snap, CsafeMachineState::Paused);
    runtime.update(snap, 1040);

    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, runtime.getSessionSnapshot().state);
    TEST_ASSERT_EQUAL(1, runtime.getSessionSnapshot().physicalStopCount);
    TEST_ASSERT_FALSE(runtime.getSessionSnapshot().continuationWindowActive);

    runtime.end();
}

// CSAFE Stop Hierarchy Test 2: Paused -> Ready triggers 2nd physical stop (continuation window active, 300s)
void test_csafe_second_stop_paused_to_ready_enters_continuation() {
    s_console.begin(ConsoleExecutionMode::SoftwareSink);
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());
    TEST_ASSERT_TRUE(runtime.armWorkout(&s_testWorkout, 1000));

    // Move belt -> Running
    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1020, 10.0f, 0.05);
    setCsafeSnapshotState(snap, CsafeMachineState::InUse);
    runtime.update(snap, 1020);

    // 1st stop: InUse -> Paused
    snap = makeAuthoritativeSnapshot(1040, 0.0f, 0.05);
    setCsafeSnapshotState(snap, CsafeMachineState::Paused);
    runtime.update(snap, 1040);
    TEST_ASSERT_EQUAL(1, runtime.getSessionSnapshot().physicalStopCount);

    // 2nd stop: Paused -> Ready
    snap = makeAuthoritativeSnapshot(1060, 0.0f, 0.05);
    setCsafeSnapshotState(snap, CsafeMachineState::Ready);
    runtime.update(snap, 1060);

    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, runtime.getSessionSnapshot().state);
    TEST_ASSERT_EQUAL(2, runtime.getSessionSnapshot().physicalStopCount);
    TEST_ASSERT_TRUE(runtime.getSessionSnapshot().continuationWindowActive);
    TEST_ASSERT_EQUAL_UINT32(300000, runtime.getSessionSnapshot().continuationWindowRemainingMs);

    runtime.end();
}

// CSAFE Stop Hierarchy Test 3: 3rd stop button press when in continuation and CSAFE Ready finalizes session
void test_third_stop_physical_button_event_finalizes_session() {
    s_console.begin(ConsoleExecutionMode::SoftwareSink);
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());
    TEST_ASSERT_TRUE(runtime.armWorkout(&s_testWorkout, 1000));

    // Run -> Stop 1 -> Stop 2
    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1020, 10.0f, 0.05);
    setCsafeSnapshotState(snap, CsafeMachineState::InUse);
    runtime.update(snap, 1020);

    snap = makeAuthoritativeSnapshot(1040, 0.0f, 0.05);
    setCsafeSnapshotState(snap, CsafeMachineState::Paused);
    runtime.update(snap, 1040);

    snap = makeAuthoritativeSnapshot(1060, 0.0f, 0.05);
    setCsafeSnapshotState(snap, CsafeMachineState::Ready);
    runtime.update(snap, 1060);
    TEST_ASSERT_TRUE(runtime.getSessionSnapshot().continuationWindowActive);

    // Inject 3rd physical stop button press into console
    PhysicalButtonEvent stopEv{ButtonId::Stop, PhysicalButtonAction::Pressed, 1080, 0, 0xFF, 0xFF};
    TEST_ASSERT_TRUE(s_console.injectPhysicalButtonEvent(stopEv));

    // Update with CSAFE still Ready
    snap = makeAuthoritativeSnapshot(1080, 0.0f, 0.05);
    setCsafeSnapshotState(snap, CsafeMachineState::Ready);
    runtime.update(snap, 1080);

    TEST_ASSERT_EQUAL(3, runtime.getSessionSnapshot().physicalStopCount);
    TEST_ASSERT_TRUE(runtime.getSessionSnapshot().state == WorkoutSessionState::Completed ||
                     runtime.getSessionSnapshot().state == WorkoutSessionState::Aborted);

    runtime.end();
}

// CSAFE Stop Hierarchy Test 4: Generic API stop does NOT increment physicalStopCount or register physical stop
void test_generic_api_stop_does_not_call_register_physical_stop() {
    s_console.begin(ConsoleExecutionMode::SoftwareSink);
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());
    TEST_ASSERT_TRUE(runtime.armWorkout(&s_testWorkout, 1000));

    // Running state
    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1020, 10.0f, 0.05);
    setCsafeSnapshotState(snap, CsafeMachineState::InUse);
    runtime.update(snap, 1020);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, runtime.getSessionSnapshot().state);

    // Stage generic API stop command
    ControlCommand stopCmd{};
    stopCmd.type = ControlCommandType::Stop;
    stopCmd.timestampMs = 1040;
    TEST_ASSERT_TRUE(runtime.stageCommand(stopCmd));

    // When the control task drains the command while CSAFE is still InUse (before hardware decels),
    // session must NOT register a physical stop
    runtime.update(snap, 1040);
    TEST_ASSERT_EQUAL(0, runtime.getSessionSnapshot().physicalStopCount);

    runtime.end();
}

// CSAFE Stop Hierarchy Test 5: Initial connection and reconnection baselining doesn't cause spurious transitions
void test_csafe_initial_and_reconnection_baselining_no_spurious_stop() {
    s_console.begin(ConsoleExecutionMode::SoftwareSink);
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());
    TEST_ASSERT_TRUE(runtime.armWorkout(&s_testWorkout, 1000));

    // Initial snapshot: Ready state (fresh connection baseline, no transition)
    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1020, 0.0f, 0.0);
    setCsafeSnapshotState(snap, CsafeMachineState::Ready);
    runtime.update(snap, 1020);
    TEST_ASSERT_EQUAL(0, runtime.getSessionSnapshot().physicalStopCount);

    // Move to InUse
    snap = makeAuthoritativeSnapshot(1040, 10.0f, 0.05);
    setCsafeSnapshotState(snap, CsafeMachineState::InUse);
    runtime.update(snap, 1040);
    TEST_ASSERT_EQUAL(0, runtime.getSessionSnapshot().physicalStopCount);

    // Drop connection (safety key pull or UART silence: online = false)
    snap = makeAuthoritativeSnapshot(1060, 0.0f, 0.05);
    setCsafeSnapshotState(snap, CsafeMachineState::Unknown, false, false);
    runtime.update(snap, 1060);
    TEST_ASSERT_EQUAL(0, runtime.getSessionSnapshot().physicalStopCount);

    // Reconnect in Ready state -> must re-baseline, NOT trigger Paused->Ready transition
    snap = makeAuthoritativeSnapshot(1080, 0.0f, 0.05);
    setCsafeSnapshotState(snap, CsafeMachineState::Ready, true, true);
    runtime.update(snap, 1080);
    TEST_ASSERT_EQUAL(0, runtime.getSessionSnapshot().physicalStopCount);

    runtime.end();
}

// CSAFE Stop Hierarchy Test 6: Continuation window countdown and expiration after 30 seconds
void test_continuation_window_expires_after_30s() {
    s_console.begin(ConsoleExecutionMode::SoftwareSink);
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    WorkoutSessionConfig cfg;
    cfg.continuationWindowDurationMs = 30000;
    TEST_ASSERT_TRUE(runtime.begin(cfg));
    TEST_ASSERT_TRUE(runtime.armWorkout(&s_testWorkout, 1000));

    // Run -> Stop 1 -> Stop 2
    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1020, 10.0f, 0.05);
    setCsafeSnapshotState(snap, CsafeMachineState::InUse);
    runtime.update(snap, 1020);

    snap = makeAuthoritativeSnapshot(1040, 0.0f, 0.05);
    setCsafeSnapshotState(snap, CsafeMachineState::Paused);
    runtime.update(snap, 1040);

    snap = makeAuthoritativeSnapshot(1060, 0.0f, 0.05);
    setCsafeSnapshotState(snap, CsafeMachineState::Ready);
    runtime.update(snap, 1060);
    TEST_ASSERT_TRUE(runtime.getSessionSnapshot().continuationWindowActive);
    TEST_ASSERT_EQUAL_UINT32(30000, runtime.getSessionSnapshot().continuationWindowRemainingMs);

    // Advance 15 seconds: continuation window still active with ~15000ms remaining
    snap = makeAuthoritativeSnapshot(16060, 0.0f, 0.05);
    setCsafeSnapshotState(snap, CsafeMachineState::Ready);
    runtime.update(snap, 16060);
    TEST_ASSERT_TRUE(runtime.getSessionSnapshot().continuationWindowActive);
    TEST_ASSERT_EQUAL_UINT32(15000, runtime.getSessionSnapshot().continuationWindowRemainingMs);

    // Advance past 30 seconds total (30001 ms elapsed): continuation window expires
    snap = makeAuthoritativeSnapshot(31061, 0.0f, 0.05);
    setCsafeSnapshotState(snap, CsafeMachineState::Ready);
    runtime.update(snap, 31061);
    TEST_ASSERT_FALSE(runtime.getSessionSnapshot().continuationWindowActive);
    TEST_ASSERT_EQUAL_UINT32(0, runtime.getSessionSnapshot().continuationWindowRemainingMs);

    runtime.end();
}

// 22. ControlCommandType::Resume stages physical speed target and does NOT bypass WorkoutSession confirmation
void test_control_command_resume_stages_speed_not_bypass_session() {
    s_console.begin(ConsoleExecutionMode::SoftwareSink);
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());
    TEST_ASSERT_TRUE(runtime.armWorkout(&s_testWorkout, 1000));

    // First snapshot: Moving belt, InUse state -> session transitions to Running
    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1020, 10.0f, 0.05);
    setCsafeSnapshotState(snap, CsafeMachineState::InUse);
    runtime.update(snap, 1020);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, runtime.getSessionSnapshot().state);

    // Stop 1: InUse -> Paused -> Suspended
    snap = makeAuthoritativeSnapshot(1040, 0.0f, 0.05);
    setCsafeSnapshotState(snap, CsafeMachineState::Paused);
    runtime.update(snap, 1040);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, runtime.getSessionSnapshot().state);

    // Issue Resume API command
    ControlCommand resumeCmd{};
    resumeCmd.type = ControlCommandType::Resume;
    resumeCmd.timestampMs = 1060;
    TEST_ASSERT_TRUE(runtime.stageCommand(resumeCmd));

    // Update with CSAFE Starting, belt 0.0 km/h (audible countdown phase)
    snap = makeAuthoritativeSnapshot(1060, 0.0f, 0.05);
    setCsafeSnapshotState(snap, CsafeMachineState::Starting);
    runtime.update(snap, 1060);

    // Session MUST remain Suspended - resume command must not bypass confirmation!
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, runtime.getSessionSnapshot().state);

    // Treadmill finishes countdown: transitions to InUse with moving belt
    snap = makeAuthoritativeSnapshot(1100, 5.0f, 0.05);
    setCsafeSnapshotState(snap, CsafeMachineState::InUse);
    runtime.update(snap, 1100);

    // Now session confirms resume and enters Running
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, runtime.getSessionSnapshot().state);

    runtime.end();
}

// 23. Valid retained target delivers after authority recovery
void test_authority_recovery_delivers_valid_retained_target() {
    s_console.begin(ConsoleExecutionMode::SoftwareSink);
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());
    TEST_ASSERT_TRUE(runtime.armWorkout(&s_testWorkout, 1000));

    // Valid tick stages targets and delivers incline first
    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1000, 1.0f, 0.0);
    runtime.update(snap, 1000);
    TEST_ASSERT_TRUE(runtime.isSessionActive());
    TEST_ASSERT_TRUE(runtime.getStagedTargets().pendingSpeed);

    // Authority is lost for 100ms
    ApplicationSnapshot badSnap{};
    runtime.update(badSnap, 1020);
    runtime.update(badSnap, 1040);
    TEST_ASSERT_TRUE(runtime.getStagedTargets().pendingSpeed);

    // Allow SoftwareSink command to complete and unbusy controller
    delay(50);
    runtime.update(badSnap, 1060);

    // Authority recovers
    ApplicationSnapshot recovSnap = makeAuthoritativeSnapshot(1080, 1.0f, 0.0);
    runtime.update(recovSnap, 1080);

    // Target was valid, session still active on step 0 -> delivered!
    TEST_ASSERT_FALSE(runtime.getStagedTargets().pendingSpeed);

    runtime.end();
}

// 24. Target from aborted session is discarded upon recovery
void test_authority_recovery_discards_target_from_aborted_session() {
    s_console.begin(ConsoleExecutionMode::SoftwareSink);
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());
    TEST_ASSERT_TRUE(runtime.armWorkout(&s_testWorkout, 1000));

    // Valid tick stages targets
    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1000, 1.0f, 0.0);
    runtime.update(snap, 1000);
    TEST_ASSERT_TRUE(runtime.getStagedTargets().pendingSpeed);

    // Authority lost
    ApplicationSnapshot badSnap{};
    runtime.update(badSnap, 1020);

    // Workout aborted
    TEST_ASSERT_TRUE(runtime.abortWorkout(1040));
    TEST_ASSERT_FALSE(runtime.isSessionActive());

    // Authority recovers
    ApplicationSnapshot recovSnap = makeAuthoritativeSnapshot(1060, 0.0f, 0.0);
    runtime.update(recovSnap, 1060);

    // Obsolete target must be discarded!
    TEST_ASSERT_FALSE(runtime.getStagedTargets().pendingSpeed);
    TEST_ASSERT_FALSE(runtime.getStagedTargets().pendingIncline);

    runtime.end();
}

// 25. Target from finalized session is discarded upon recovery
void test_authority_recovery_discards_target_from_finalized_session() {
    s_console.begin(ConsoleExecutionMode::SoftwareSink);
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());
    TEST_ASSERT_TRUE(runtime.armWorkout(&s_testWorkout, 1000));

    // Valid tick stages targets
    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1000, 1.0f, 0.0);
    runtime.update(snap, 1000);
    TEST_ASSERT_TRUE(runtime.getStagedTargets().pendingSpeed);

    // Authority lost
    ApplicationSnapshot badSnap{};
    runtime.update(badSnap, 1020);

    // Workout finalized
    TEST_ASSERT_TRUE(runtime.finalizeWorkout(1040));
    TEST_ASSERT_FALSE(runtime.isSessionActive());

    // Authority recovers
    ApplicationSnapshot recovSnap = makeAuthoritativeSnapshot(1060, 0.0f, 0.0);
    runtime.update(recovSnap, 1060);

    // Staged targets discarded!
    TEST_ASSERT_FALSE(runtime.getStagedTargets().pendingSpeed);
    TEST_ASSERT_FALSE(runtime.getStagedTargets().pendingIncline);

    runtime.end();
}

// 26. Manual target staged via command queue is held in dispatcher during authority loss and delivered upon authority recovery
void test_manual_target_not_delivered_during_authority_loss() {
    s_console.begin(ConsoleExecutionMode::SoftwareSink);
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());

    // Send SetSpeed command
    ControlCommand cmd{};
    cmd.type = ControlCommandType::SetSpeed;
    cmd.timestampMs = 1000;
    cmd.data.target.speedKmh = 11.0f;
    TEST_ASSERT_TRUE(runtime.stageCommand(cmd));

    // Update with unauthoritative snapshot (e.g. stale or empty)
    ApplicationSnapshot badSnap{};
    runtime.update(badSnap, 1000);

    // Target must be staged in dispatcher, but NOT delivered to controller
    TEST_ASSERT_TRUE(runtime.getStagedTargets().pendingSpeed);
    TEST_ASSERT_EQUAL_FLOAT(11.0f, runtime.getStagedTargets().speedKmh);
    TEST_ASSERT_FALSE(runtime.getControllerSnapshot().activeRequestValid);

    // Recover authority
    ApplicationSnapshot goodSnap = makeAuthoritativeSnapshot(1020, 0.0f, 0.0);
    runtime.update(goodSnap, 1020);

    // Now delivered through dispatcher to controller!
    TEST_ASSERT_FALSE(runtime.getStagedTargets().pendingSpeed);

    runtime.end();
}

// 27. Mutual exclusion: ArmWorkout blocked while RampCalibrationTest is active
void test_arm_workout_blocked_while_ramp_calibration_test_active() {
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());

    // Stage StartRampCalibrationTest command
    ControlCommand rampCmd{};
    rampCmd.type = ControlCommandType::StartRampCalibrationTest;
    rampCmd.timestampMs = 1000;
    rampCmd.data.rampTest.startSpeedKmh = 5.0f;
    rampCmd.data.rampTest.targetSpeedKmh = 10.0f;
    TEST_ASSERT_TRUE(runtime.stageCommand(rampCmd));

    // Update to process queue
    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1000, 5.0f, 0.0);
    runtime.update(snap, 1000);
    TEST_ASSERT_TRUE(runtime.isRampTestActive());

    // Attempt to arm workout while ramp test is active -> must fail!
    TEST_ASSERT_FALSE(runtime.armWorkout(&s_testWorkout, 1020));
    TEST_ASSERT_EQUAL(WorkoutSessionState::Idle, runtime.getSessionSnapshot().state);

    runtime.end();
}

// 28. Mutual exclusion: StartRampCalibrationTest blocked while workout session is active
void test_start_ramp_calibration_test_blocked_while_session_active() {
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());

    // Arm and activate workout
    TEST_ASSERT_TRUE(runtime.armWorkout(&s_testWorkout, 1000));
    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1000, 1.0f, 0.0);
    runtime.update(snap, 1000);
    TEST_ASSERT_TRUE(runtime.isSessionActive());

    // Stage StartRampCalibrationTest command
    ControlCommand rampCmd{};
    rampCmd.type = ControlCommandType::StartRampCalibrationTest;
    rampCmd.timestampMs = 1020;
    rampCmd.data.rampTest.startSpeedKmh = 5.0f;
    rampCmd.data.rampTest.targetSpeedKmh = 10.0f;
    TEST_ASSERT_TRUE(runtime.stageCommand(rampCmd));

    // Update to process queue
    snap = makeAuthoritativeSnapshot(1020, 1.0f, 0.0);
    runtime.update(snap, 1020);

    // Ramp test must NOT have started
    TEST_ASSERT_FALSE(runtime.isRampTestActive());

    runtime.end();
}

#if defined(STRIDECONTROL_TESTBENCH)
// 29. Testbench command path parity: commands route via WorkoutDispatcher without bypass staging
void test_testbench_command_path_parity_no_bypass() {
    SettingsService::instance().saveBleStackEnabled(false);
    TestbenchControlRuntime tbRuntime;
    WorkoutSessionConfig sCfg{};
    BleConfig bCfg{};
    TEST_ASSERT_TRUE(tbRuntime.begin(sCfg, bCfg));

    // Stage a SetSpeed command into the runtime's commandQueue_
    ControlCommand cmd{};
    cmd.type = ControlCommandType::SetSpeed;
    cmd.data.target.speedKmh = 12.5f;
    cmd.timestampMs = 1000;
    TEST_ASSERT_TRUE(tbRuntime.stageCommand(cmd));

    // Target must NOT have bypassed dispatcher to VirtualTreadmill directly
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, tbRuntime.getComposite().getVirtualTreadmill().getTargetSpeedKmh());

    tbRuntime.end();
    TEST_ASSERT_FALSE(tbRuntime.getStagedTargets().pendingSpeed);
}
#endif

static void test_incline_command_provider_readout_in_snapshot() {
    ApplicationOrchestrator orchestrator;
    InclineVerifier inclineVerifier;
    inclineVerifier.begin();

    InclineVerificationCommandInput expectedCtx{};
    expectedCtx.targetInclinePct = 4.0f;
    expectedCtx.targetInclineValid = true;
    expectedCtx.commandSequence = 12;
    expectedCtx.commandTimestampMs = 15000;
    expectedCtx.commandTimestampValid = true;

    ApplicationOrchestratorDependencies deps{};
    deps.inclineVerifier = &inclineVerifier;
    deps.inclineCommandContextProvider = [](void* ctx) -> InclineVerificationCommandInput {
        return *static_cast<InclineVerificationCommandInput*>(ctx);
    };
    deps.inclineCommandContextProviderContext = &expectedCtx;

    TEST_ASSERT_TRUE(orchestrator.begin(deps, OrchestratorExecutionMode::ExternalStep));
    TEST_ASSERT_TRUE(orchestrator.step(ApplicationTickContext(1, 20000ULL, 20)));

    ApplicationSnapshot snap = orchestrator.getSnapshot();
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 4.0f, snap.inclineVerifier.targetInclinePct);
    TEST_ASSERT_TRUE(snap.inclineVerifier.targetInclineValid);
    TEST_ASSERT_EQUAL_UINT32(12, snap.inclineVerifier.commandSequence);
    TEST_ASSERT_EQUAL_UINT32(15000, snap.inclineVerifier.commandTimestampMs);
    TEST_ASSERT_TRUE(snap.inclineVerifier.commandTimestampValid);

    orchestrator.end();
    inclineVerifier.end();
}

static void test_incline_command_provider_single_read_per_accepted_tick() {
    ApplicationOrchestrator orchestrator;
    InclineVerifier inclineVerifier;
    inclineVerifier.begin();

    uint32_t callCount = 0;
    ApplicationOrchestratorDependencies deps{};
    deps.inclineVerifier = &inclineVerifier;
    deps.inclineCommandContextProvider = [](void* ctx) -> InclineVerificationCommandInput {
        (*static_cast<uint32_t*>(ctx))++;
        return InclineVerificationCommandInput{};
    };
    deps.inclineCommandContextProviderContext = &callCount;

    TEST_ASSERT_TRUE(orchestrator.begin(deps, OrchestratorExecutionMode::ExternalStep));
    TEST_ASSERT_EQUAL_UINT32(0, callCount);

    for (uint64_t i = 1; i <= 5; ++i) {
        TEST_ASSERT_TRUE(orchestrator.step(ApplicationTickContext(i, i * 20000ULL, 20)));
        TEST_ASSERT_EQUAL_UINT32(i, callCount);
    }

    // Step with non-monotonic timestamp (duplicate) -> rejected
    ApplicationTickContext duplicateCtx(6, 5 * 20000ULL, 20);
    const bool accepted = orchestrator.step(duplicateCtx);
    TEST_ASSERT_FALSE(accepted);
    TEST_ASSERT_EQUAL_UINT32(5, callCount);

    orchestrator.end();
    inclineVerifier.end();
}

static void test_treadmill_controller_incline_sequence_increments_only_on_incline_target() {
    ConsoleInterface console;
    console.begin(ConsoleExecutionMode::SoftwareSink);
    SpeedCalibration cal;
    DiagnosticsService diag;
    TreadmillController controller(console, cal, diag);
    TEST_ASSERT_TRUE(controller.begin());

    TreadmillControllerSnapshot snap = controller.getSnapshot();
    TEST_ASSERT_EQUAL_UINT32(0, snap.acceptedInclineTargetSequence);
    TEST_ASSERT_EQUAL_UINT32(0, snap.acceptedInclineTargetTimestampMs);
    TEST_ASSERT_FALSE(snap.inclineTargetValid);

    // Speed target submission must NOT alter incline sequence or timestamp
    TEST_ASSERT_TRUE(controller.submitSpeedTarget(5.0f, 1000));
    controller.update(1000);
    snap = controller.getSnapshot();
    TEST_ASSERT_EQUAL_UINT32(0, snap.acceptedInclineTargetSequence);
    TEST_ASSERT_EQUAL_UINT32(0, snap.acceptedInclineTargetTimestampMs);
    TEST_ASSERT_FALSE(snap.inclineTargetValid);

    // Stop submission must NOT alter incline sequence or timestamp
    TEST_ASSERT_TRUE(controller.submitStop(2000));
    controller.update(2000);
    snap = controller.getSnapshot();
    TEST_ASSERT_EQUAL_UINT32(0, snap.acceptedInclineTargetSequence);
    TEST_ASSERT_EQUAL_UINT32(0, snap.acceptedInclineTargetTimestampMs);
    TEST_ASSERT_FALSE(snap.inclineTargetValid);

    // Valid incline target submission increments sequence and records timestamp
    TEST_ASSERT_TRUE(controller.submitInclineTarget(3.0f, 3000));
    snap = controller.getSnapshot();
    TEST_ASSERT_TRUE(snap.inclineTargetValid);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 3.0f, snap.acceptedInclineTargetPct);
    TEST_ASSERT_EQUAL_UINT32(1, snap.acceptedInclineTargetSequence);
    TEST_ASSERT_EQUAL_UINT32(3000, snap.acceptedInclineTargetTimestampMs);

    controller.update(3000);

    // Second valid incline target
    TEST_ASSERT_TRUE(controller.submitInclineTarget(5.0f, 4000));
    snap = controller.getSnapshot();
    TEST_ASSERT_TRUE(snap.inclineTargetValid);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 5.0f, snap.acceptedInclineTargetPct);
    TEST_ASSERT_EQUAL_UINT32(2, snap.acceptedInclineTargetSequence);
    TEST_ASSERT_EQUAL_UINT32(4000, snap.acceptedInclineTargetTimestampMs);

    controller.update(4000);

    // Speed target again -> sequence remains 2
    TEST_ASSERT_TRUE(controller.submitSpeedTarget(8.0f, 5000));
    snap = controller.getSnapshot();
    TEST_ASSERT_EQUAL_UINT32(2, snap.acceptedInclineTargetSequence);
    TEST_ASSERT_EQUAL_UINT32(4000, snap.acceptedInclineTargetTimestampMs);

    // Lifecycle reset on end()
    controller.end();
    snap = controller.getSnapshot();
    TEST_ASSERT_EQUAL_UINT32(0, snap.acceptedInclineTargetSequence);
    TEST_ASSERT_EQUAL_UINT32(0, snap.acceptedInclineTargetTimestampMs);
    TEST_ASSERT_FALSE(snap.inclineTargetValid);
}

static void test_control_runtime_incline_command_context_lifecycle_reset() {
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());

    InclineVerificationCommandInput inCtx = runtime.getInclineVerificationCommandInput();
    TEST_ASSERT_EQUAL_UINT32(0, inCtx.commandSequence);
    TEST_ASSERT_EQUAL_UINT32(0, inCtx.commandTimestampMs);
    TEST_ASSERT_FALSE(inCtx.targetInclineValid);
    TEST_ASSERT_FALSE(inCtx.commandTimestampValid);

    runtime.end();
    inCtx = runtime.getInclineVerificationCommandInput();
    TEST_ASSERT_EQUAL_UINT32(0, inCtx.commandSequence);
    TEST_ASSERT_EQUAL_UINT32(0, inCtx.commandTimestampMs);
    TEST_ASSERT_FALSE(inCtx.targetInclineValid);
    TEST_ASSERT_FALSE(inCtx.commandTimestampValid);
}

#if defined(STRIDECONTROL_TESTBENCH)
static void test_testbench_simulated_incline_command_context_tracking() {
    TestbenchControlRuntime tbRuntime;
    TEST_ASSERT_TRUE(tbRuntime.begin());

    InclineVerificationCommandInput inCtx = tbRuntime.getInclineVerificationCommandInput();
    TEST_ASSERT_EQUAL_UINT32(0, inCtx.commandSequence);
    TEST_ASSERT_EQUAL_UINT32(0, inCtx.commandTimestampMs);
    TEST_ASSERT_FALSE(inCtx.targetInclineValid);

    tbRuntime.end();
    inCtx = tbRuntime.getInclineVerificationCommandInput();
    TEST_ASSERT_EQUAL_UINT32(0, inCtx.commandSequence);
    TEST_ASSERT_EQUAL_UINT32(0, inCtx.commandTimestampMs);
    TEST_ASSERT_FALSE(inCtx.targetInclineValid);
}
#endif

// ============================================================================
// RampTestTracker and ControlRuntime Ramp Calibration Tests
// ============================================================================

// 1. One sample within start tolerance does not trigger stable start.
static void test_ramp_tracker_one_sample_does_not_trigger_stable_start() {
    RampTestTracker tracker;
    TEST_ASSERT_TRUE(tracker.beginTest(5.0f, 10.0f, 1000));
    TEST_ASSERT_EQUAL(RampTestPhase::WaitingForStableStart, tracker.phase());
    TEST_ASSERT_FALSE(tracker.targetDispatchRequested());

    // Single sample within +/- 0.25 km/h
    tracker.update(5.05f, true, 1000);
    TEST_ASSERT_EQUAL(RampTestPhase::WaitingForStableStart, tracker.phase());
    TEST_ASSERT_FALSE(tracker.targetDispatchRequested());
    TEST_ASSERT_EQUAL_UINT32(0, tracker.stableDurationMs(1000));
}

// 2. 1000 ms continuous stability qualifies stable start and requests target dispatch.
static void test_ramp_tracker_1000ms_continuous_stability_qualifies_start() {
    RampTestTracker tracker;
    TEST_ASSERT_TRUE(tracker.beginTest(5.0f, 10.0f, 1000));

    tracker.update(5.1f, true, 1000);
    TEST_ASSERT_EQUAL(RampTestPhase::WaitingForStableStart, tracker.phase());

    // Progress to 999 ms
    tracker.update(5.15f, true, 1999);
    TEST_ASSERT_EQUAL(RampTestPhase::WaitingForStableStart, tracker.phase());
    TEST_ASSERT_FALSE(tracker.targetDispatchRequested());

    // 1000 ms reached
    tracker.update(5.12f, true, 2000);
    TEST_ASSERT_EQUAL(RampTestPhase::MeasuringDeadTime, tracker.phase());
    TEST_ASSERT_TRUE(tracker.targetDispatchRequested());

    tracker.acknowledgeTargetDispatched();
    TEST_ASSERT_FALSE(tracker.targetDispatchRequested());
}

// 3. Leaving the start band resets stability timer.
static void test_ramp_tracker_leaving_start_band_resets_timer() {
    RampTestTracker tracker;
    TEST_ASSERT_TRUE(tracker.beginTest(5.0f, 10.0f, 1000));

    // Stable for 600 ms (1000 -> 1600)
    tracker.update(5.0f, true, 1000);
    tracker.update(5.1f, true, 1600);
    TEST_ASSERT_EQUAL_UINT32(600, tracker.stableDurationMs(1600));

    // Exits band (5.0 +/- 0.25 => 5.35f is out)
    tracker.update(5.35f, true, 1700);
    TEST_ASSERT_EQUAL(RampTestPhase::WaitingForStableStart, tracker.phase());
    TEST_ASSERT_EQUAL_UINT32(0, tracker.stableDurationMs(1700));

    // Re-enters band at 1800 ms
    tracker.update(5.05f, true, 1800);
    // Needs 1000 ms from 1800 -> 2800 ms
    tracker.update(5.05f, true, 2700);
    TEST_ASSERT_EQUAL(RampTestPhase::WaitingForStableStart, tracker.phase());
    TEST_ASSERT_FALSE(tracker.targetDispatchRequested());

    tracker.update(5.05f, true, 2800);
    TEST_ASSERT_EQUAL(RampTestPhase::MeasuringDeadTime, tracker.phase());
    TEST_ASSERT_TRUE(tracker.targetDispatchRequested());
}

// 4. Stability timeout triggers after 20000 ms if start speed is never stabilized.
static void test_ramp_tracker_stability_timeout_after_20000ms() {
    RampTestTracker tracker;
    TEST_ASSERT_TRUE(tracker.beginTest(5.0f, 10.0f, 1000));

    // Speed remains outside tolerance (e.g. 4.5 km/h)
    tracker.update(4.5f, true, 1000);
    tracker.update(4.5f, true, 15000);
    TEST_ASSERT_EQUAL(RampTestPhase::WaitingForStableStart, tracker.phase());
    TEST_ASSERT_FALSE(tracker.timedOut());

    // 20000 ms elapsed from 1000 -> 21000 ms
    tracker.update(4.5f, true, 21000);
    TEST_ASSERT_EQUAL(RampTestPhase::TimedOut, tracker.phase());
    TEST_ASSERT_TRUE(tracker.timedOut());
    TEST_ASSERT_FALSE(tracker.active());
}

// 5. Wrong-direction movement does not register as dead-time movement.
static void test_ramp_tracker_wrong_direction_movement_ignored() {
    RampTestTracker tracker;
    TEST_ASSERT_TRUE(tracker.beginTest(5.0f, 10.0f, 1000));
    // Stabilize
    tracker.update(5.0f, true, 1000);
    tracker.update(5.0f, true, 2000);
    TEST_ASSERT_EQUAL(RampTestPhase::MeasuringDeadTime, tracker.phase());

    // Command is 5.0 -> 10.0 (accel). Wrong direction: speed decreases to 4.8 km/h
    tracker.update(4.8f, true, 2100);
    tracker.update(4.7f, true, 2400);
    TEST_ASSERT_EQUAL(RampTestPhase::MeasuringDeadTime, tracker.phase());
    TEST_ASSERT_EQUAL_UINT32(0, tracker.deadTimeMs());
}

// 6. Transient noise (< 200 ms) in correct direction is rejected.
static void test_ramp_tracker_transient_noise_in_correct_direction_rejected() {
    RampTestTracker tracker;
    TEST_ASSERT_TRUE(tracker.beginTest(5.0f, 10.0f, 1000));
    tracker.update(5.0f, true, 1000);
    tracker.update(5.0f, true, 2000); // Measurement begins at 2000 ms

    // Movement starts at 2200 ms (delta = +0.15 >= 0.10)
    tracker.update(5.15f, true, 2200);
    // At 2350 ms (150 ms < 200 ms), drops back to 5.05 (delta = 0.05 < 0.10)
    tracker.update(5.05f, true, 2350);
    TEST_ASSERT_EQUAL(RampTestPhase::MeasuringDeadTime, tracker.phase());

    // Another 150 ms at 5.15
    tracker.update(5.15f, true, 2400);
    tracker.update(5.15f, true, 2550);
    TEST_ASSERT_EQUAL(RampTestPhase::MeasuringDeadTime, tracker.phase());
    TEST_ASSERT_EQUAL_UINT32(0, tracker.deadTimeMs());
}

// 7. 200 ms continuous correct-direction movement confirms dead time (latched to candidate start sample).
static void test_ramp_tracker_200ms_movement_confirms_dead_time_candidate_start() {
    RampTestTracker tracker;
    TEST_ASSERT_TRUE(tracker.beginTest(5.0f, 10.0f, 1000));
    tracker.update(5.0f, true, 1000);
    tracker.update(5.0f, true, 2000); // measurementStartMs = 2000

    // First movement sample at 2300 ms (dead time candidate = 2300 - 2000 = 300 ms)
    tracker.update(5.15f, true, 2300);
    tracker.update(5.20f, true, 2400);
    TEST_ASSERT_EQUAL(RampTestPhase::MeasuringDeadTime, tracker.phase());

    // 200 ms elapsed at 2500 ms
    tracker.update(5.25f, true, 2500);
    TEST_ASSERT_EQUAL(RampTestPhase::MeasuringRamp, tracker.phase());
    // Latched to candidate start sample (2300 - 2000 = 300 ms, NOT 2500 - 2000 = 500 ms)
    TEST_ASSERT_EQUAL_UINT32(300, tracker.deadTimeMs());
}

// 8. Transient noise (< 300 ms) around target speed is rejected.
static void test_ramp_tracker_transient_noise_around_target_rejected() {
    RampTestTracker tracker;
    TEST_ASSERT_TRUE(tracker.beginTest(5.0f, 10.0f, 1000));
    tracker.update(5.0f, true, 1000);
    tracker.update(5.0f, true, 2000); // measurementStartMs = 2000
    tracker.update(5.2f, true, 2200);
    tracker.update(5.2f, true, 2400); // Enters MeasuringRamp

    // Enter target band at 3000 ms (10.0 +/- 0.30 => 9.75f)
    tracker.update(9.75f, true, 3000);
    // After 200 ms (< 300 ms), dips to 9.60f
    tracker.update(9.60f, true, 3200);
    TEST_ASSERT_EQUAL(RampTestPhase::MeasuringRamp, tracker.phase());
    TEST_ASSERT_FALSE(tracker.complete());
}

// 9. 300 ms continuous target band arrival confirms completion (latched to candidate start sample).
static void test_ramp_tracker_300ms_arrival_confirms_completion_candidate_start() {
    RampTestTracker tracker;
    TEST_ASSERT_TRUE(tracker.beginTest(5.0f, 10.0f, 1000));
    tracker.update(5.0f, true, 1000);
    tracker.update(5.0f, true, 2000); // measurementStartMs = 2000
    tracker.update(5.2f, true, 2200);
    tracker.update(5.2f, true, 2400); // Enters MeasuringRamp

    // First arrival sample at 3500 ms (total candidate = 3500 - 2000 = 1500 ms)
    tracker.update(9.8f, true, 3500);
    tracker.update(9.9f, true, 3650);
    TEST_ASSERT_EQUAL(RampTestPhase::MeasuringRamp, tracker.phase());
    TEST_ASSERT_FALSE(tracker.complete());

    // 300 ms continuous at 3800 ms
    tracker.update(10.0f, true, 3800);
    TEST_ASSERT_EQUAL(RampTestPhase::Complete, tracker.phase());
    TEST_ASSERT_TRUE(tracker.complete());
    // Latched to first sample: 3500 - 2000 = 1500 ms (NOT 3800 - 2000 = 1800 ms)
    TEST_ASSERT_EQUAL_UINT32(1500, tracker.totalTimeMs());
}

// 10. Manual speed command (SetSpeed/StepSpeed) is rejected while tracker is active in ControlRuntime.
static void test_control_runtime_rejects_manual_speed_while_ramp_active() {
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());

    ControlCommand rampCmd{};
    rampCmd.type = ControlCommandType::StartRampCalibrationTest;
    rampCmd.timestampMs = 1000;
    rampCmd.data.rampTest.startSpeedKmh = 5.0f;
    rampCmd.data.rampTest.targetSpeedKmh = 10.0f;
    TEST_ASSERT_TRUE(runtime.stageCommand(rampCmd));

    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1000, 5.0f, 0.0);
    runtime.update(snap, 1000);
    TEST_ASSERT_TRUE(runtime.isRampTestActive());

    // Dispatch a manual SetSpeed command
    ControlCommand speedCmd{};
    speedCmd.type = ControlCommandType::SetSpeed;
    speedCmd.timestampMs = 1020;
    speedCmd.data.target.speedKmh = 12.0f;
    TEST_ASSERT_TRUE(runtime.stageCommand(speedCmd));

    snap = makeAuthoritativeSnapshot(1020, 5.0f, 0.0);
    runtime.update(snap, 1020);

    // Staged speed in dispatcher must NOT be 12.0f
    TEST_ASSERT_FALSE(runtime.getStagedTargets().pendingSpeed);

    // Dispatch a manual StepSpeed command
    ControlCommand stepCmd{};
    stepCmd.type = ControlCommandType::StepSpeed;
    stepCmd.timestampMs = 1040;
    stepCmd.data.stepSpeed.deltaSpeedKmh = 1.0f;
    TEST_ASSERT_TRUE(runtime.stageCommand(stepCmd));

    snap = makeAuthoritativeSnapshot(1040, 5.0f, 0.0);
    runtime.update(snap, 1040);
    TEST_ASSERT_FALSE(runtime.getStagedTargets().pendingSpeed);

    runtime.end();
}

// 11. Stop command aborts active tracker immediately.
static void test_control_runtime_stop_aborts_ramp_tracker() {
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());

    ControlCommand rampCmd{};
    rampCmd.type = ControlCommandType::StartRampCalibrationTest;
    rampCmd.timestampMs = 1000;
    rampCmd.data.rampTest.startSpeedKmh = 5.0f;
    rampCmd.data.rampTest.targetSpeedKmh = 10.0f;
    TEST_ASSERT_TRUE(runtime.stageCommand(rampCmd));

    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1000, 5.0f, 0.0);
    runtime.update(snap, 1000);
    TEST_ASSERT_TRUE(runtime.isRampTestActive());
    TEST_ASSERT_EQUAL(RampTestPhase::WaitingForStableStart, runtime.getRampTestPhase());

    // Submit Stop command
    ControlCommand stopCmd{};
    stopCmd.type = ControlCommandType::Stop;
    stopCmd.timestampMs = 1020;
    TEST_ASSERT_TRUE(runtime.stageCommand(stopCmd));

    snap = makeAuthoritativeSnapshot(1020, 5.0f, 0.0);
    runtime.update(snap, 1020);

    TEST_ASSERT_FALSE(runtime.isRampTestActive());
    TEST_ASSERT_EQUAL(RampTestPhase::Aborted, runtime.getRampTestPhase());

    runtime.end();
}

// 12. Consecutive tests reset cleanly without stale state.
static void test_ramp_tracker_consecutive_runs_reset_cleanly() {
    RampTestTracker tracker;

    // Run 1: Full completion
    TEST_ASSERT_TRUE(tracker.beginTest(5.0f, 10.0f, 1000));
    tracker.update(5.0f, true, 1000);
    tracker.update(5.0f, true, 2000);
    tracker.update(5.2f, true, 2200);
    tracker.update(5.2f, true, 2400);
    tracker.update(10.0f, true, 3000);
    tracker.update(10.0f, true, 3300);
    TEST_ASSERT_TRUE(tracker.complete());
    TEST_ASSERT_EQUAL_UINT32(200, tracker.deadTimeMs());
    TEST_ASSERT_EQUAL_UINT32(1000, tracker.totalTimeMs());

    // Reset
    tracker.reset();
    TEST_ASSERT_EQUAL(RampTestPhase::Idle, tracker.phase());
    TEST_ASSERT_EQUAL_UINT32(0, tracker.deadTimeMs());
    TEST_ASSERT_EQUAL_UINT32(0, tracker.totalTimeMs());

    // Run 2: Fresh test starting at 6.0 -> 12.0 km/h
    TEST_ASSERT_TRUE(tracker.beginTest(6.0f, 12.0f, 4000));
    TEST_ASSERT_EQUAL(RampTestPhase::WaitingForStableStart, tracker.phase());
    TEST_ASSERT_EQUAL_FLOAT(6.0f, tracker.startSpeedKmh());
    TEST_ASSERT_EQUAL_FLOAT(12.0f, tracker.targetSpeedKmh());
    TEST_ASSERT_EQUAL_UINT32(0, tracker.deadTimeMs());
    TEST_ASSERT_EQUAL_UINT32(0, tracker.totalTimeMs());
}

static void test_speed_calibration_rejects_below_min_speed();
static void test_controller_min_speed_clamp_and_zero_stop();
static void test_controller_passive_physical_adjustments_and_hints();
static void test_step_speed_batch_uses_staged_target();
static void test_hold_short_press_vs_hold_entry();
static void test_incline_hold_waits_for_settled_before_sync();
static void test_speed_hold_waits_for_stable_window_and_clamps();
static void test_hold_watchdog_timeout_exits_safely();
static void test_tablet_override_cancels_manual_adjusting_ignores_late_release();
static void test_stop_and_axes_independent_during_manual_adjusting();

void run_all_control_runtime_tests() {
    UNITY_BEGIN();
    RUN_TEST(test_control_runtime_single_owner_path);
    RUN_TEST(test_snapshot_age_rollover_safety);
    RUN_TEST(test_operational_stopped_snapshot_acceptance);
    RUN_TEST(test_stale_moving_snapshot_rejection);
    RUN_TEST(test_critical_fatal_health_rejection);
    RUN_TEST(test_no_session_tick_when_unauthorized);
    RUN_TEST(test_no_dispatcher_delivery_when_unauthorized);
    RUN_TEST(test_staged_targets_survive_authority_loss);
    RUN_TEST(test_session_time_freeze_after_authority_loss);
    RUN_TEST(test_workout_engine_rebinding_guards);
    RUN_TEST(test_controller_session_dispatcher_ordering);
    RUN_TEST(test_no_physical_stop_submission);
    RUN_TEST(test_real_controller_ready_delivery_path);
    RUN_TEST(test_control_task_freertos_lifecycle_core0);
    RUN_TEST(test_control_task_orchestrator_snapshot_ingestion);
    RUN_TEST(test_csafe_first_stop_inuse_to_paused_suspends_session);
    RUN_TEST(test_csafe_second_stop_paused_to_ready_enters_continuation);
    RUN_TEST(test_third_stop_physical_button_event_finalizes_session);
    RUN_TEST(test_generic_api_stop_does_not_call_register_physical_stop);
    RUN_TEST(test_csafe_initial_and_reconnection_baselining_no_spurious_stop);
    RUN_TEST(test_continuation_window_expires_after_30s);
    RUN_TEST(test_control_command_resume_stages_speed_not_bypass_session);
    RUN_TEST(test_authority_recovery_delivers_valid_retained_target);
    RUN_TEST(test_authority_recovery_discards_target_from_aborted_session);
    RUN_TEST(test_authority_recovery_discards_target_from_finalized_session);
    RUN_TEST(test_manual_target_not_delivered_during_authority_loss);
    RUN_TEST(test_arm_workout_blocked_while_ramp_calibration_test_active);
    RUN_TEST(test_start_ramp_calibration_test_blocked_while_session_active);
#if defined(STRIDECONTROL_TESTBENCH)
    RUN_TEST(test_testbench_command_path_parity_no_bypass);
#endif
    RUN_TEST(test_incline_command_provider_readout_in_snapshot);
    RUN_TEST(test_incline_command_provider_single_read_per_accepted_tick);
    RUN_TEST(test_treadmill_controller_incline_sequence_increments_only_on_incline_target);
    RUN_TEST(test_control_runtime_incline_command_context_lifecycle_reset);
#if defined(STRIDECONTROL_TESTBENCH)
    RUN_TEST(test_testbench_simulated_incline_command_context_tracking);
#endif
    RUN_TEST(test_ramp_tracker_one_sample_does_not_trigger_stable_start);
    RUN_TEST(test_ramp_tracker_1000ms_continuous_stability_qualifies_start);
    RUN_TEST(test_ramp_tracker_leaving_start_band_resets_timer);
    RUN_TEST(test_ramp_tracker_stability_timeout_after_20000ms);
    RUN_TEST(test_ramp_tracker_wrong_direction_movement_ignored);
    RUN_TEST(test_ramp_tracker_transient_noise_in_correct_direction_rejected);
    RUN_TEST(test_ramp_tracker_200ms_movement_confirms_dead_time_candidate_start);
    RUN_TEST(test_ramp_tracker_transient_noise_around_target_rejected);
    RUN_TEST(test_ramp_tracker_300ms_arrival_confirms_completion_candidate_start);
    RUN_TEST(test_control_runtime_rejects_manual_speed_while_ramp_active);
    RUN_TEST(test_control_runtime_stop_aborts_ramp_tracker);
    RUN_TEST(test_ramp_tracker_consecutive_runs_reset_cleanly);
    RUN_TEST(test_speed_calibration_rejects_below_min_speed);
    RUN_TEST(test_controller_min_speed_clamp_and_zero_stop);
    RUN_TEST(test_controller_passive_physical_adjustments_and_hints);
    RUN_TEST(test_step_speed_batch_uses_staged_target);
    RUN_TEST(test_hold_short_press_vs_hold_entry);
    RUN_TEST(test_incline_hold_waits_for_settled_before_sync);
    RUN_TEST(test_speed_hold_waits_for_stable_window_and_clamps);
    RUN_TEST(test_hold_watchdog_timeout_exits_safely);
    RUN_TEST(test_tablet_override_cancels_manual_adjusting_ignores_late_release);
    RUN_TEST(test_stop_and_axes_independent_during_manual_adjusting);
    UNITY_END();
}

// ============================================================================
// Task 2: Incline Direction, Physical Button Sync & Speed Learning Integrity
// ============================================================================

static void test_speed_calibration_rejects_below_min_speed() {
    SpeedConfig cfg{};
    cfg.maxAchievableSpeedKmh = 0.5f;
    char err[64]{0};
    TEST_ASSERT_FALSE(SpeedCalibration::validateCandidate(cfg, err, sizeof(err)));

    cfg.maxAchievableSpeedKmh = 0.8f;
    TEST_ASSERT_TRUE(SpeedCalibration::validateCandidate(cfg, err, sizeof(err)));
}

static void test_controller_min_speed_clamp_and_zero_stop() {
    TreadmillController ctrl(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(ctrl.begin());

    // Positive sub-minimum speed must clamp to 0.8 km/h
    TEST_ASSERT_TRUE(ctrl.submitSpeedTarget(0.3f, 1000));
    auto snap = ctrl.getSnapshot();
    TEST_ASSERT_TRUE(snap.physicalSpeedTargetValid);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.8f, snap.acceptedPhysicalSpeedTargetKmh);
    TEST_ASSERT_FALSE(snap.speedCommandTrustedForLearning);

    // Wait/drain any event
    ctrl.update(1010);

    // Zero speed must route to Stop, not clamp to 0.8 km/h
    // Force idle by ending & restarting cleanly for isolated check
    ctrl.end();
    TEST_ASSERT_TRUE(ctrl.begin());
    TEST_ASSERT_TRUE(ctrl.submitSpeedTarget(0.0f, 2000));
    snap = ctrl.getSnapshot();
    TEST_ASSERT_EQUAL(CommandType::PressButton, snap.activeCommandType);

    // Non-finite must be rejected
    ctrl.end();
    TEST_ASSERT_TRUE(ctrl.begin());
    TEST_ASSERT_FALSE(ctrl.submitSpeedTarget(NAN, 3000));
    ctrl.end();
}

static void test_controller_passive_physical_adjustments_and_hints() {
    TreadmillController ctrl(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(ctrl.begin());

    // Passive speed adjustment clamps [0.8, maxSpeed] and invalidates learning trust
    ctrl.observePhysicalSpeedAdjustment(0.4f, 1000);
    auto snap = ctrl.getSnapshot();
    TEST_ASSERT_TRUE(snap.physicalSpeedTargetValid);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.8f, snap.acceptedPhysicalSpeedTargetKmh);
    TEST_ASSERT_FALSE(snap.correctedConsoleSpeedValid);
    TEST_ASSERT_FALSE(snap.speedCommandTrustedForLearning);
    TEST_ASSERT_FALSE(ctrl.isBusy());

    // Passive incline adjustment rounds to 0.1%, clamps [0.0, 15.0], publishes hint
    ctrl.observePhysicalInclineAdjustment(1.24f, static_cast<uint8_t>(InclineDirection::Up),
                                          InclineDirectionHintSource::PhysicalInclinePlus, 1100);
    snap = ctrl.getSnapshot();
    TEST_ASSERT_TRUE(snap.inclineTargetValid);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.2f, snap.acceptedInclineTargetPct);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(InclineDirection::Up), snap.inclineDirectionHint);
    TEST_ASSERT_EQUAL_UINT32(1, snap.inclineDirectionHintSequence);
    TEST_ASSERT_EQUAL(InclineDirectionHintSource::PhysicalInclinePlus, snap.inclineDirectionHintSource);

    // Physical QuickStart publishes Down hint without changing accepted incline target
    ctrl.publishInclineDirectionHint(static_cast<uint8_t>(InclineDirection::Down),
                                     InclineDirectionHintSource::PhysicalQuickStart, 1200);
    snap = ctrl.getSnapshot();
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.2f, snap.acceptedInclineTargetPct);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(InclineDirection::Down), snap.inclineDirectionHint);
    TEST_ASSERT_EQUAL_UINT32(2, snap.inclineDirectionHintSequence);
    TEST_ASSERT_EQUAL(InclineDirectionHintSource::PhysicalQuickStart, snap.inclineDirectionHintSource);

    ctrl.end();
}

static void test_step_speed_batch_uses_staged_target() {
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());

    ControlCommand setCmd{};
    setCmd.type = ControlCommandType::SetSpeed;
    setCmd.data.target.speedKmh = 10.0f;
    setCmd.timestampMs = 1000;
    TEST_ASSERT_TRUE(runtime.stageCommand(setCmd));

    ControlCommand stepUp1{};
    stepUp1.type = ControlCommandType::StepSpeed;
    stepUp1.data.stepSpeed.deltaSpeedKmh = 0.1f;
    stepUp1.timestampMs = 1001;
    TEST_ASSERT_TRUE(runtime.stageCommand(stepUp1));

    ControlCommand stepUp2{};
    stepUp2.type = ControlCommandType::StepSpeed;
    stepUp2.data.stepSpeed.deltaSpeedKmh = 0.1f;
    stepUp2.timestampMs = 1002;
    TEST_ASSERT_TRUE(runtime.stageCommand(stepUp2));

    // Processing batch should advance 10.0 -> 10.1 -> 10.2
    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1005, 10.0f, 0.0);
    runtime.update(snap, 1005);
    float reqSpd = 0.0f, reqInc = 0.0f;
    bool spdAct = false, incAct = false;
    runtime.getRequestedTargets(reqSpd, spdAct, reqInc, incAct);
    TEST_ASSERT_TRUE(spdAct);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.2f, reqSpd);

    runtime.end();
}

// ============================================================================
// Task 5: Physical Hold-Button Synchronization (ManualAdjusting)
// ============================================================================

static void test_hold_short_press_vs_hold_entry() {
    s_console.begin();
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());

    // Baseline authoritative snapshot at 10.0 km/h
    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1000, 10.0f, 0.0);
    setCsafeSnapshotState(snap, CsafeMachineState::InUse);
    runtime.update(snap, 1000);

    // 1. Short Speed+ press (150 ms < 400 ms) -> single +0.1 passive adjustment
    PhysicalButtonEvent p1{ButtonId::SpeedPlus, PhysicalButtonAction::Pressed, 1020, 0, 0xFF, 0xFF};
    PhysicalButtonEvent r1{ButtonId::SpeedPlus, PhysicalButtonAction::Released, 1170, 150, 0xFF, 0xFF};
    TEST_ASSERT_TRUE(s_console.injectPhysicalButtonEvent(p1));
    TEST_ASSERT_TRUE(s_console.injectPhysicalButtonEvent(r1));
    snap.timestampMs = 1180;
    runtime.update(snap, 1180);

    auto ctrlSnap = runtime.getControllerSnapshot();
    TEST_ASSERT_TRUE(ctrlSnap.physicalSpeedTargetValid);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.1f, ctrlSnap.acceptedPhysicalSpeedTargetKmh);
    TEST_ASSERT_FALSE(ctrlSnap.speedCommandTrustedForLearning);
    TEST_ASSERT_FALSE(runtime.isSpeedManualAdjusting());
    TEST_ASSERT_FALSE(runtime.isControllerBusy());

    // 2. Hold Speed+ (>= 400 ms without Released) -> enters Holding without blind +0.1
    PhysicalButtonEvent p2{ButtonId::SpeedPlus, PhysicalButtonAction::Pressed, 2000, 0, 0xFF, 0xFF};
    TEST_ASSERT_TRUE(s_console.injectPhysicalButtonEvent(p2));
    snap.timestampMs = 2020;
    runtime.update(snap, 2020);
    TEST_ASSERT_EQUAL(ControlRuntime::ManualAdjustPhase::Pressed, runtime.getSpeedManualAdjustPhase());

    snap.timestampMs = 2400;
    runtime.update(snap, 2400);
    TEST_ASSERT_EQUAL(ControlRuntime::ManualAdjustPhase::Holding, runtime.getSpeedManualAdjustPhase());
    TEST_ASSERT_TRUE(runtime.isSpeedManualAdjusting());

    // Target must NOT have stepped blindly to 10.2 during hold
    ctrlSnap = runtime.getControllerSnapshot();
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.1f, ctrlSnap.acceptedPhysicalSpeedTargetKmh);
    TEST_ASSERT_FALSE(ctrlSnap.speedCommandTrustedForLearning);
    TEST_ASSERT_FALSE(runtime.isControllerBusy());

    runtime.end();
}

static void test_incline_hold_waits_for_settled_before_sync() {
    s_console.begin();
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());

    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1000, 8.0f, 0.0);
    setCsafeSnapshotState(snap, CsafeMachineState::InUse);
    snap.incline.initialized = true;
    snap.incline.positionTrusted = true;
    snap.incline.estimatedInclinePct = 1.0f;
    snap.incline.moving = false;
    snap.incline.signalPresent = false;
    snap.incline.status = InclineStatus::Stationary;
    runtime.update(snap, 1000);

    // Hold Incline+ for 500 ms
    PhysicalButtonEvent p{ButtonId::InclinePlus, PhysicalButtonAction::Pressed, 1100, 0, 0xFF, 0xFF};
    TEST_ASSERT_TRUE(s_console.injectPhysicalButtonEvent(p));
    snap.timestampMs = 1520;
    runtime.update(snap, 1520);
    TEST_ASSERT_EQUAL(ControlRuntime::ManualAdjustPhase::Holding, runtime.getInclineManualAdjustPhase());

    // Direction hint should be published on hold entry
    auto ctrlSnap = runtime.getControllerSnapshot();
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(InclineDirection::Up), ctrlSnap.inclineDirectionHint);
    TEST_ASSERT_EQUAL(InclineDirectionHintSource::PhysicalInclinePlus, ctrlSnap.inclineDirectionHintSource);

    // Release while motor is still moving -> enters Settling, must NOT commit yet
    PhysicalButtonEvent r{ButtonId::InclinePlus, PhysicalButtonAction::Released, 1600, 500, 0xFF, 0xFF};
    TEST_ASSERT_TRUE(s_console.injectPhysicalButtonEvent(r));
    snap.timestampMs = 1620;
    snap.incline.moving = true;
    snap.incline.signalPresent = true;
    snap.incline.status = InclineStatus::MovingUp;
    snap.incline.estimatedInclinePct = 2.4f;
    runtime.update(snap, 1620);
    TEST_ASSERT_EQUAL(ControlRuntime::ManualAdjustPhase::Settling, runtime.getInclineManualAdjustPhase());
    TEST_ASSERT_FALSE(runtime.getControllerSnapshot().inclineTargetValid);

    // Still qualifying -> must wait
    snap.timestampMs = 2000;
    snap.incline.moving = false;
    snap.incline.signalPresent = false;
    snap.incline.status = InclineStatus::QualifyingMovement;
    snap.incline.estimatedInclinePct = 3.1f;
    runtime.update(snap, 2000);
    TEST_ASSERT_EQUAL(ControlRuntime::ManualAdjustPhase::Settling, runtime.getInclineManualAdjustPhase());
    TEST_ASSERT_FALSE(runtime.getControllerSnapshot().inclineTargetValid);

    // Fully settled at 3.24% -> rounds to 3.2% and syncs passively
    snap.timestampMs = 2200;
    snap.incline.moving = false;
    snap.incline.signalPresent = false;
    snap.incline.status = InclineStatus::Stationary;
    snap.incline.estimatedInclinePct = 3.24f;
    runtime.update(snap, 2200);
    TEST_ASSERT_EQUAL(ControlRuntime::ManualAdjustPhase::Idle, runtime.getInclineManualAdjustPhase());
    ctrlSnap = runtime.getControllerSnapshot();
    TEST_ASSERT_TRUE(ctrlSnap.inclineTargetValid);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 3.2f, ctrlSnap.acceptedInclineTargetPct);
    TEST_ASSERT_FALSE(runtime.isControllerBusy());

    runtime.end();
}

static void test_speed_hold_waits_for_stable_window_and_clamps() {
    s_console.begin();
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());

    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1000, 10.0f, 0.0);
    setCsafeSnapshotState(snap, CsafeMachineState::InUse);
    runtime.update(snap, 1000);

    // Hold Speed+ for 600 ms and release -> enters Settling
    PhysicalButtonEvent p{ButtonId::SpeedPlus, PhysicalButtonAction::Pressed, 1100, 0, 0xFF, 0xFF};
    PhysicalButtonEvent r{ButtonId::SpeedPlus, PhysicalButtonAction::Released, 1700, 600, 0xFF, 0xFF};
    TEST_ASSERT_TRUE(s_console.injectPhysicalButtonEvent(p));
    TEST_ASSERT_TRUE(s_console.injectPhysicalButtonEvent(r));
    snap.timestampMs = 1720;
    snap.speed.speedKmh = 12.0f;
    runtime.update(snap, 1720);
    TEST_ASSERT_EQUAL(ControlRuntime::ManualAdjustPhase::Settling, runtime.getSpeedManualAdjustPhase());

    // Start window at 12.0 km/h (t=1740), still ramping (12.4 km/h at t=2400 -> resets window)
    snap.timestampMs = 1740;
    snap.speed.speedKmh = 12.0f;
    runtime.update(snap, 1740);
    snap.timestampMs = 2400;
    snap.speed.speedKmh = 12.4f;
    runtime.update(snap, 2400);
    TEST_ASSERT_EQUAL(ControlRuntime::ManualAdjustPhase::Settling, runtime.getSpeedManualAdjustPhase());

    // Stable within <= 0.15 km/h for < 1200 ms -> not committed yet
    snap.timestampMs = 3500;
    snap.speed.speedKmh = 12.5f;
    runtime.update(snap, 3500);
    TEST_ASSERT_EQUAL(ControlRuntime::ManualAdjustPhase::Settling, runtime.getSpeedManualAdjustPhase());

    // Reaches 1200 ms stability window (t=3620) -> commits 12.5 km/h passively, trust stays false
    snap.timestampMs = 3620;
    snap.speed.speedKmh = 12.5f;
    runtime.update(snap, 3620);
    TEST_ASSERT_EQUAL(ControlRuntime::ManualAdjustPhase::Idle, runtime.getSpeedManualAdjustPhase());
    auto ctrlSnap = runtime.getControllerSnapshot();
    TEST_ASSERT_TRUE(ctrlSnap.physicalSpeedTargetValid);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 12.5f, ctrlSnap.acceptedPhysicalSpeedTargetKmh);
    TEST_ASSERT_FALSE(ctrlSnap.speedCommandTrustedForLearning);
    TEST_ASSERT_FALSE(runtime.isControllerBusy());

    // Clamp check near lower bound (0.6 km/h measured during settling -> clamps to 0.8 km/h)
    PhysicalButtonEvent p2{ButtonId::SpeedMinus, PhysicalButtonAction::Pressed, 4000, 0, 0xFF, 0xFF};
    PhysicalButtonEvent r2{ButtonId::SpeedMinus, PhysicalButtonAction::Released, 4600, 600, 0xFF, 0xFF};
    TEST_ASSERT_TRUE(s_console.injectPhysicalButtonEvent(p2));
    TEST_ASSERT_TRUE(s_console.injectPhysicalButtonEvent(r2));
    snap.timestampMs = 4620;
    snap.speed.speedKmh = 0.6f;
    snap.speed.measurementValid = true;
    runtime.update(snap, 4620);
    snap.timestampMs = 4640;
    runtime.update(snap, 4640);
    snap.timestampMs = 5900;
    runtime.update(snap, 5900);
    TEST_ASSERT_EQUAL(ControlRuntime::ManualAdjustPhase::Idle, runtime.getSpeedManualAdjustPhase());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.8f, runtime.getControllerSnapshot().acceptedPhysicalSpeedTargetKmh);

    runtime.end();
}

static void test_hold_watchdog_timeout_exits_safely() {
    s_console.begin();
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());

    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1000, 10.0f, 0.0);
    setCsafeSnapshotState(snap, CsafeMachineState::InUse);
    runtime.update(snap, 1000);

    // Pressed without Released ever arriving
    PhysicalButtonEvent p{ButtonId::SpeedPlus, PhysicalButtonAction::Pressed, 1100, 0, 0xFF, 0xFF};
    TEST_ASSERT_TRUE(s_console.injectPhysicalButtonEvent(p));
    snap.timestampMs = 1600;
    runtime.update(snap, 1600);
    TEST_ASSERT_EQUAL(ControlRuntime::ManualAdjustPhase::Holding, runtime.getSpeedManualAdjustPhase());

    // Advance past kMaxHoldDurationMs (15000 ms)
    snap.timestampMs = 1100 + ControlRuntime::kMaxHoldDurationMs + 20;
    snap.speed.speedKmh = 14.0f;
    runtime.update(snap, snap.timestampMs);
    TEST_ASSERT_EQUAL(ControlRuntime::ManualAdjustPhase::Idle, runtime.getSpeedManualAdjustPhase());
    // Must NOT have committed 14.0 km/h
    TEST_ASSERT_FALSE(runtime.getControllerSnapshot().physicalSpeedTargetValid);

    runtime.end();
}

static void test_tablet_override_cancels_manual_adjusting_ignores_late_release() {
    s_console.begin();
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());

    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1000, 10.0f, 0.0);
    setCsafeSnapshotState(snap, CsafeMachineState::InUse);
    runtime.update(snap, 1000);

    // Enter Holding on Speed+
    PhysicalButtonEvent p{ButtonId::SpeedPlus, PhysicalButtonAction::Pressed, 1100, 0, 0xFF, 0xFF};
    TEST_ASSERT_TRUE(s_console.injectPhysicalButtonEvent(p));
    snap.timestampMs = 1600;
    runtime.update(snap, 1600);
    TEST_ASSERT_EQUAL(ControlRuntime::ManualAdjustPhase::Holding, runtime.getSpeedManualAdjustPhase());

    // Explicit tablet SetSpeed cancels Holding immediately
    ControlCommand setCmd{};
    setCmd.type = ControlCommandType::SetSpeed;
    setCmd.data.target.speedKmh = 15.0f;
    setCmd.timestampMs = 1700;
    TEST_ASSERT_TRUE(runtime.stageCommand(setCmd));
    snap.timestampMs = 1700;
    runtime.update(snap, 1700);
    TEST_ASSERT_EQUAL(ControlRuntime::ManualAdjustPhase::Idle, runtime.getSpeedManualAdjustPhase());

    // Late Released event must be ignored (must NOT re-enter Settling or overwrite tablet target)
    PhysicalButtonEvent r{ButtonId::SpeedPlus, PhysicalButtonAction::Released, 1800, 700, 0xFF, 0xFF};
    TEST_ASSERT_TRUE(s_console.injectPhysicalButtonEvent(r));
    snap.timestampMs = 1820;
    runtime.update(snap, 1820);
    TEST_ASSERT_EQUAL(ControlRuntime::ManualAdjustPhase::Idle, runtime.getSpeedManualAdjustPhase());

    float reqSpd = 0.0f, reqInc = 0.0f;
    bool spdAct = false, incAct = false;
    runtime.getRequestedTargets(reqSpd, spdAct, reqInc, incAct);
    TEST_ASSERT_TRUE(spdAct);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 15.0f, reqSpd);

    runtime.end();
}

static void test_stop_and_axes_independent_during_manual_adjusting() {
    s_console.begin();
    ControlRuntime runtime(s_console, s_calibration, s_diagnostics);
    TEST_ASSERT_TRUE(runtime.begin());

    ApplicationSnapshot snap = makeAuthoritativeSnapshot(1000, 10.0f, 0.0);
    setCsafeSnapshotState(snap, CsafeMachineState::InUse);
    snap.incline.initialized = true;
    snap.incline.positionTrusted = true;
    snap.incline.estimatedInclinePct = 2.0f;
    snap.incline.moving = false;
    snap.incline.signalPresent = false;
    snap.incline.status = InclineStatus::Stationary;
    runtime.update(snap, 1000);

    // Hold Speed+ while short-pressing Incline+ -> axes must stay independent
    PhysicalButtonEvent sp{ButtonId::SpeedPlus, PhysicalButtonAction::Pressed, 1100, 0, 0xFF, 0xFF};
    TEST_ASSERT_TRUE(s_console.injectPhysicalButtonEvent(sp));
    snap.timestampMs = 1520;
    runtime.update(snap, 1520);
    TEST_ASSERT_EQUAL(ControlRuntime::ManualAdjustPhase::Holding, runtime.getSpeedManualAdjustPhase());

    PhysicalButtonEvent ip{ButtonId::InclinePlus, PhysicalButtonAction::Pressed, 1540, 0, 0xFF, 0xFF};
    PhysicalButtonEvent ir{ButtonId::InclinePlus, PhysicalButtonAction::Released, 1660, 120, 0xFF, 0xFF};
    TEST_ASSERT_TRUE(s_console.injectPhysicalButtonEvent(ip));
    TEST_ASSERT_TRUE(s_console.injectPhysicalButtonEvent(ir));
    snap.timestampMs = 1680;
    runtime.update(snap, 1680);

    // Speed must still be Holding; Incline must have stepped passively to 2.1%
    TEST_ASSERT_EQUAL(ControlRuntime::ManualAdjustPhase::Holding, runtime.getSpeedManualAdjustPhase());
    TEST_ASSERT_EQUAL(ControlRuntime::ManualAdjustPhase::Idle, runtime.getInclineManualAdjustPhase());
    TEST_ASSERT_TRUE(runtime.getControllerSnapshot().inclineTargetValid);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.1f, runtime.getControllerSnapshot().acceptedInclineTargetPct);

    // Release Speed+ into Settling, then press Stop -> must cancel Settling without committing braking speed
    PhysicalButtonEvent sr{ButtonId::SpeedPlus, PhysicalButtonAction::Released, 1700, 600, 0xFF, 0xFF};
    TEST_ASSERT_TRUE(s_console.injectPhysicalButtonEvent(sr));
    snap.timestampMs = 1720;
    runtime.update(snap, 1720);
    TEST_ASSERT_EQUAL(ControlRuntime::ManualAdjustPhase::Settling, runtime.getSpeedManualAdjustPhase());

    PhysicalButtonEvent stopEv{ButtonId::Stop, PhysicalButtonAction::Pressed, 1740, 0, 0xFF, 0xFF};
    TEST_ASSERT_TRUE(s_console.injectPhysicalButtonEvent(stopEv));
    snap.timestampMs = 1760;
    snap.speed.speedKmh = 3.0f; // Braking speed
    runtime.update(snap, 1760);
    TEST_ASSERT_EQUAL(ControlRuntime::ManualAdjustPhase::Idle, runtime.getSpeedManualAdjustPhase());
    TEST_ASSERT_FALSE(runtime.getControllerSnapshot().physicalSpeedTargetValid);

    runtime.end();
}

#if defined(ARDUINO)
void setup() {
    Serial.begin(115200);
    uint32_t startMs = millis();
    while (!Serial && (millis() - startMs) < 6000) {
        delay(50);
    }
    delay(1000);
    run_all_control_runtime_tests();
}
void loop() {}
#else
int main(int argc, char** argv) {
    run_all_control_runtime_tests();
    return 0;
}
#endif

