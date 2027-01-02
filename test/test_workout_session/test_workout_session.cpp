#include <unity.h>
#ifdef ARDUINO
#include <Arduino.h>
#include <WiFi.h>
#endif
#include <cmath>
#include <cstring>
#include "WorkoutSession.h"
#include "WorkoutExpander.h"

using namespace stridecontrol;

// Helper to create a multi-step expanded workout for testing
static ExpandedWorkout createTestExpandedWorkout() {
    ExpandedWorkout ew{};
    ew.workoutId = 42;
    strncpy(ew.workoutName, "SESSION TEST", sizeof(ew.workoutName) - 1);
    ew.totalSteps = 5;

    // Step 0: Warmup (Time, 300s, FIXED 9.0 km/h, 1% incline)
    ew.steps[0].stepIndex = 0;
    ew.steps[0].role = StepRole::WARMUP;
    ew.steps[0].durationType = DurationType::TIME_SECONDS;
    ew.steps[0].durationValue = 300;
    ew.steps[0].speedMode = SpeedMode::FIXED;
    ew.steps[0].targetSpeedKmh = 9.0f;
    ew.steps[0].setIncline = true;
    ew.steps[0].targetInclinePct = 1;
    ew.steps[0].repNumber = 1;
    ew.steps[0].totalRepsInGroup = 1;

    // Step 1: Work Rep 1 (Distance, 1000m, FIXED 14.0 km/h, 2% incline)
    ew.steps[1].stepIndex = 1;
    ew.steps[1].role = StepRole::WORK;
    ew.steps[1].durationType = DurationType::METERS;
    ew.steps[1].durationValue = 1000;
    ew.steps[1].speedMode = SpeedMode::FIXED;
    ew.steps[1].targetSpeedKmh = 14.0f;
    ew.steps[1].setIncline = true;
    ew.steps[1].targetInclinePct = 2;
    ew.steps[1].repNumber = 1;
    ew.steps[1].totalRepsInGroup = 2;

    // Step 2: Rest Rep 1 (Time, 60s, FREE, 6.0 km/h fallback)
    ew.steps[2].stepIndex = 2;
    ew.steps[2].role = StepRole::REST;
    ew.steps[2].durationType = DurationType::TIME_SECONDS;
    ew.steps[2].durationValue = 60;
    ew.steps[2].speedMode = SpeedMode::FREE;
    ew.steps[2].targetSpeedKmh = 6.0f;
    ew.steps[2].setIncline = false;
    ew.steps[2].targetInclinePct = 0;
    ew.steps[2].repNumber = 1;
    ew.steps[2].totalRepsInGroup = 2;

    // Step 3: Work Rep 2 (Distance, 1000m, FIXED 14.0 km/h, 2% incline)
    ew.steps[3].stepIndex = 3;
    ew.steps[3].role = StepRole::WORK;
    ew.steps[3].durationType = DurationType::METERS;
    ew.steps[3].durationValue = 1000;
    ew.steps[3].speedMode = SpeedMode::FIXED;
    ew.steps[3].targetSpeedKmh = 14.0f;
    ew.steps[3].setIncline = true;
    ew.steps[3].targetInclinePct = 2;
    ew.steps[3].repNumber = 2;
    ew.steps[3].totalRepsInGroup = 2;

    // Step 4: Cooldown (Time, 120s, FREE, 8.0 km/h fallback)
    ew.steps[4].stepIndex = 4;
    ew.steps[4].role = StepRole::COOLDOWN;
    ew.steps[4].durationType = DurationType::TIME_SECONDS;
    ew.steps[4].durationValue = 120;
    ew.steps[4].speedMode = SpeedMode::FREE;
    ew.steps[4].targetSpeedKmh = 8.0f;
    ew.steps[4].setIncline = false;
    ew.steps[4].targetInclinePct = 0;
    ew.steps[4].repNumber = 1;
    ew.steps[4].totalRepsInGroup = 1;

    return ew;
}

static ApplicationSnapshot makeAppSnapshot(
    float beltSpeedKmh,
    double distanceKm,
    bool speedCredit = true,
    CsafeMachineState csafeState = CsafeMachineState::InUse,
    bool csafeFresh = true,
    bool csafeOnline = true,
    bool speedValid = true) {
    ApplicationSnapshot snap{};
    snap.speed.initialized = true;
    snap.speed.speedKmh = beltSpeedKmh;
    snap.speed.measurementValid = speedValid && (beltSpeedKmh > 0.0f);
    snap.speed.status = (snap.speed.measurementValid) ? SpeedSensorStatus::Measuring : SpeedSensorStatus::TimedOut;
    snap.runner.validatedDistanceKm = distanceKm;
    snap.runner.speedCreditEnabled = speedCredit;
    snap.csafe.initialized = true;
    snap.csafe.online = csafeOnline;
    snap.csafe.machineStateFresh = csafeFresh;
    snap.csafe.linkStatus = csafeOnline ? CsafeLinkStatus::Online : CsafeLinkStatus::TimedOut;
    snap.csafe.qualifiedState = csafeState;
    snap.csafe.reportedState = csafeState;
    snap.csafe.rawStateByte = static_cast<uint8_t>(csafeState);
    snap.csafe.stateNibble = static_cast<uint8_t>(csafeState) & 0x0F;
    return snap;
}

// 1. Reject null or empty workout
void test_session_reject_null_or_empty() {
    WorkoutSession session;
    session.begin();

    TEST_ASSERT_FALSE(session.armWorkout(nullptr, 1000));

    ExpandedWorkout emptyWk{};
    emptyWk.totalSteps = 0;
    TEST_ASSERT_FALSE(session.armWorkout(&emptyWk, 1000));
}

// 2. Arm workout without declaring belt running
void test_session_arm_workout_state() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();

    TEST_ASSERT_TRUE(session.armWorkout(&ew, 1000));
    WorkoutSessionSnapshot snap = session.getSnapshot();

    TEST_ASSERT_EQUAL(WorkoutSessionState::Armed, snap.state);
    TEST_ASSERT_TRUE(snap.active);
    TEST_ASSERT_FALSE(snap.suspended);
    TEST_ASSERT_EQUAL_UINT16(42, snap.workoutId);
    TEST_ASSERT_EQUAL_UINT8(0, snap.currentStepIndex);
    TEST_ASSERT_EQUAL_UINT8(5, snap.totalStepCount);
    TEST_ASSERT_EQUAL_UINT32(0, snap.totalElapsedTimeMs);
}

// 3. Enter first step after validated physical start
void test_session_activate_on_belt_start() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    // Belt still stopped (< 0.5 km/h)
    ApplicationSnapshot stoppedSnap = makeAppSnapshot(0.0f, 0.0);
    session.update(stoppedSnap, 1100);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Armed, session.getSnapshot().state);

    // Belt starts moving (1.0 km/h >= 0.5 km/h)
    ApplicationSnapshot movingSnap = makeAppSnapshot(1.0f, 0.0);
    session.update(movingSnap, 1200);

    WorkoutSessionSnapshot snap = session.getSnapshot();
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, snap.state);
    TEST_ASSERT_EQUAL_UINT8(0, snap.currentStepIndex);
    TEST_ASSERT_EQUAL(StepRole::WARMUP, snap.currentRole);

    WorkoutCommandIntent intent = session.getPendingCommandIntent();
    TEST_ASSERT_TRUE(intent.hasSpeedTarget);
    TEST_ASSERT_TRUE(std::abs(intent.targetSpeedKmh - 9.0f) < 0.001f);
    TEST_ASSERT_TRUE(intent.hasInclineTarget);
    TEST_ASSERT_EQUAL_UINT8(1, intent.targetInclinePct);
}

// 4. FREE speed mode must never emit speed target
void test_session_free_speed_mode_no_target() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    // Start belt & advance to Step 2 (REST, FREE mode)
    session.update(makeAppSnapshot(9.0f, 0.0), 1000);
    session.advanceToNextStep(1000 + 1000); // to Step 1 (WORK)
    session.advanceToNextStep(1000 + 2000); // to Step 2 (REST, SpeedMode::FREE)

    WorkoutSessionSnapshot snap = session.getSnapshot();
    TEST_ASSERT_EQUAL_UINT8(2, snap.currentStepIndex);
    TEST_ASSERT_EQUAL(StepRole::REST, snap.currentRole);
    TEST_ASSERT_EQUAL(SpeedMode::FREE, snap.currentStep.speedMode);

    // Assert that intent and snapshot do NOT emit speed target
    TEST_ASSERT_FALSE(snap.hasSpeedTarget);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, snap.targetSpeedKmh);

    WorkoutCommandIntent intent = session.getPendingCommandIntent();
    TEST_ASSERT_FALSE(intent.hasSpeedTarget);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, intent.targetSpeedKmh);
}

// 5. Time-step completion
void test_session_time_step_completion() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    // Start belt
    session.update(makeAppSnapshot(9.0f, 0.0), 1000);

    // Step 0 duration is 300s (300,000 ms)
    // Advance 299 seconds (299,000 ms) -> still on Step 0
    session.update(makeAppSnapshot(9.0f, 0.5), 1000 + 299000);
    TEST_ASSERT_EQUAL_UINT8(0, session.getSnapshot().currentStepIndex);
    TEST_ASSERT_EQUAL_UINT32(299000, session.getSnapshot().stepElapsedMs);
    TEST_ASSERT_EQUAL_UINT32(1000, session.getSnapshot().stepRemainingMs);

    // Advance 1 more second -> Step 0 completes, Step 1 begins!
    session.update(makeAppSnapshot(9.0f, 0.51), 1000 + 300000);
    WorkoutSessionSnapshot snap = session.getSnapshot();
    TEST_ASSERT_EQUAL_UINT8(1, snap.currentStepIndex);
    TEST_ASSERT_EQUAL(StepRole::WORK, snap.currentRole);
    TEST_ASSERT_EQUAL_UINT32(0, snap.stepElapsedMs);
}

// 6. Distance-step completion from authoritative distance input
void test_session_distance_step_completion() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    // Start belt & complete warmup (Step 0)
    session.update(makeAppSnapshot(9.0f, 10.0), 1000);
    session.update(makeAppSnapshot(9.0f, 10.5), 1000 + 300000);

    // Now on Step 1: Distance step (1000m = 1.0 km)
    // Entry distance was 10.5 km.
    TEST_ASSERT_EQUAL_UINT8(1, session.getSnapshot().currentStepIndex);

    // Distance advances to 11.0 km (0.5 km completed)
    session.update(makeAppSnapshot(14.0f, 11.0), 1000 + 330000);
    TEST_ASSERT_EQUAL_UINT8(1, session.getSnapshot().currentStepIndex);
    TEST_ASSERT_TRUE(std::abs(session.getSnapshot().stepElapsedValidatedDistanceKm - 0.5) < 0.001);
    TEST_ASSERT_TRUE(std::abs(session.getSnapshot().stepRemainingValidatedDistanceKm - 0.5) < 0.001);

    // Distance reaches 11.5 km (1.0 km completed) -> Step 1 completes, Step 2 begins!
    session.update(makeAppSnapshot(14.0f, 11.5), 1000 + 360000);
    TEST_ASSERT_EQUAL_UINT8(2, session.getSnapshot().currentStepIndex);
    TEST_ASSERT_EQUAL(StepRole::REST, session.getSnapshot().currentRole);
}

// 7. Pause freezes time and distance baseline
void test_session_pause_freezes_time_and_distance() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    session.update(makeAppSnapshot(9.0f, 0.0), 1000);
    session.update(makeAppSnapshot(9.0f, 0.1), 1000 + 50000); // 50s in
    TEST_ASSERT_EQUAL_UINT32(50000, session.getSnapshot().stepElapsedMs);

    // Explicit suspend
    TEST_ASSERT_TRUE(session.suspend(1000 + 50000));
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session.getSnapshot().state);
    TEST_ASSERT_TRUE(session.getSnapshot().suspended);

    // Updates while suspended (e.g. 60 seconds passing with belt stopped)
    session.update(makeAppSnapshot(0.0f, 0.1), 1000 + 110000);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session.getSnapshot().state);
    // Time must remain strictly frozen at 50,000 ms!
    TEST_ASSERT_EQUAL_UINT32(50000, session.getSnapshot().stepElapsedMs);
    TEST_ASSERT_EQUAL_UINT32(50000, session.getSnapshot().totalElapsedTimeMs);
}

// 8. Resume preserves exact progress and resumes countdown
void test_session_resume_preserves_progress() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    session.update(makeAppSnapshot(9.0f, 0.0), 1000);
    session.update(makeAppSnapshot(9.0f, 0.1), 1000 + 50000);
    session.suspend(1000 + 50000);

    // Pause elapsed 60s
    uint32_t resumeTime = 1000 + 110000;
    TEST_ASSERT_TRUE(session.resume(resumeTime));
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);
    TEST_ASSERT_FALSE(session.getSnapshot().suspended);

    // 10s after resume (timestamp resumeTime + 10000)
    session.update(makeAppSnapshot(9.0f, 0.12), resumeTime + 10000);
    // Elapsed should be exactly 50s + 10s = 60s (60,000 ms)
    TEST_ASSERT_EQUAL_UINT32(60000, session.getSnapshot().stepElapsedMs);
    TEST_ASSERT_EQUAL_UINT32(60000, session.getSnapshot().totalElapsedTimeMs);
}

// 9. Delayed update handles multiple elapsed seconds
void test_session_delayed_update() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);
    session.update(makeAppSnapshot(9.0f, 0.0), 1000);

    // Call update after 5000ms in a single tick
    session.update(makeAppSnapshot(9.0f, 0.05), 6000);
    TEST_ASSERT_EQUAL_UINT32(5000, session.getSnapshot().stepElapsedMs);
    TEST_ASSERT_EQUAL_UINT32(5000, session.getSnapshot().totalElapsedTimeMs);
}

// 10. uint32_t rollover handling
void test_session_uint32_rollover() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();

    uint32_t startMs = 0xFFFFFFF0; // 16 ms before rollover
    session.armWorkout(&ew, startMs);
    session.update(makeAppSnapshot(9.0f, 0.0), startMs);

    uint32_t afterRolloverMs = 0x00000020; // 32 ms after rollover -> total dt = 48 ms
    session.update(makeAppSnapshot(9.0f, 0.0), afterRolloverMs);

    TEST_ASSERT_EQUAL_UINT32(48, session.getSnapshot().stepElapsedMs);
    TEST_ASSERT_EQUAL_UINT32(48, session.getSnapshot().totalElapsedTimeMs);
}

// 11. Cut drag enters Hvile (REST) and records partial completion
void test_session_cut_drag() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    // Start workout and advance to Step 1 (WORK / Drag)
    session.update(makeAppSnapshot(9.0f, 0.0), 1000);
    session.update(makeAppSnapshot(9.0f, 0.5), 1000 + 300000);
    TEST_ASSERT_EQUAL_UINT8(1, session.getSnapshot().currentStepIndex);
    TEST_ASSERT_EQUAL(StepRole::WORK, session.getSnapshot().currentRole);

    // Runner cuts drag at 1000 + 320000
    TEST_ASSERT_TRUE(session.cutDrag(1000 + 320000));

    WorkoutSessionSnapshot snap = session.getSnapshot();
    // Must advance to Step 2 (REST / Hvile)
    TEST_ASSERT_EQUAL_UINT8(2, snap.currentStepIndex);
    TEST_ASSERT_EQUAL(StepRole::REST, snap.currentRole);
    TEST_ASSERT_TRUE(snap.isPartialDrag);
    TEST_ASSERT_EQUAL_UINT8(1, snap.partialDragCount);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, snap.state); // Does NOT enter physical Pause
}

// 12. Extend Hvile (REST) by 30 seconds
void test_session_extend_rest() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    // Advance to Step 2 (REST, original duration 60s)
    session.update(makeAppSnapshot(9.0f, 0.0), 1000);
    session.advanceToNextStep(1000 + 10000); // to step 1
    session.advanceToNextStep(1000 + 20000); // to step 2 (REST)
    TEST_ASSERT_EQUAL_UINT8(2, session.getSnapshot().currentStepIndex);
    TEST_ASSERT_EQUAL(StepRole::REST, session.getSnapshot().currentRole);

    // Extend rest by 30s
    TEST_ASSERT_TRUE(session.extendRest(30));
    WorkoutSessionSnapshot snap = session.getSnapshot();
    TEST_ASSERT_TRUE(snap.isRestExtended);
    TEST_ASSERT_EQUAL_UINT32(30, snap.restExtensionSeconds);

    // Step remaining should now reflect 60s + 30s = 90s (90,000 ms)
    TEST_ASSERT_EQUAL_UINT32(90000, snap.stepRemainingMs);

    // Original ExpandedWorkout struct must be completely unchanged!
    TEST_ASSERT_EQUAL_UINT32(60, ew.steps[2].durationValue);
}

// 13. Nedjogg expiry enters CompletionPending without stopping or completing
void test_session_nedjogg_completion_pending() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    // Advance to Step 4 (COOLDOWN / Nedjogg, 120s)
    session.update(makeAppSnapshot(8.0f, 0.0), 1000);
    session.advanceToNextStep(1000 + 1000); // step 1
    session.advanceToNextStep(1000 + 2000); // step 2
    session.advanceToNextStep(1000 + 3000); // step 3
    session.advanceToNextStep(1000 + 4000); // step 4 (COOLDOWN)
    TEST_ASSERT_EQUAL_UINT8(4, session.getSnapshot().currentStepIndex);
    TEST_ASSERT_EQUAL(StepRole::COOLDOWN, session.getSnapshot().currentRole);

    // Complete Nedjogg 120s
    session.update(makeAppSnapshot(8.0f, 2.0), 1000 + 4000 + 120000);

    WorkoutSessionSnapshot snap = session.getSnapshot();
    TEST_ASSERT_EQUAL(WorkoutSessionState::CompletionPending, snap.state);
    TEST_ASSERT_TRUE(snap.completionPending);
    TEST_ASSERT_TRUE(snap.active);
    TEST_ASSERT_FALSE(snap.suspended);
}

// 14. Finalization after physical stop
void test_session_finalize_session() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);
    session.update(makeAppSnapshot(8.0f, 0.0), 1000);

    // Finalize session
    TEST_ASSERT_TRUE(session.finalizeSession(2000));
    WorkoutSessionSnapshot snap = session.getSnapshot();
    TEST_ASSERT_EQUAL(WorkoutSessionState::Completed, snap.state);
    TEST_ASSERT_FALSE(snap.active);
    TEST_ASSERT_FALSE(session.getPendingCommandIntent().hasSpeedTarget);
}

// 15. Abort session
void test_session_abort() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);
    session.update(makeAppSnapshot(8.0f, 0.0), 1000);

    TEST_ASSERT_TRUE(session.abortSession(2000));
    WorkoutSessionSnapshot snap = session.getSnapshot();
    TEST_ASSERT_EQUAL(WorkoutSessionState::Aborted, snap.state);
    TEST_ASSERT_FALSE(snap.active);
    TEST_ASSERT_FALSE(session.getPendingCommandIntent().hasSpeedTarget);
}

// 16. Repeated pause/resume calls are idempotent
void test_session_pause_resume_idempotent() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);
    session.update(makeAppSnapshot(9.0f, 0.0), 1000);

    TEST_ASSERT_TRUE(session.suspend(1100));
    TEST_ASSERT_FALSE(session.suspend(1200)); // already suspended

    TEST_ASSERT_TRUE(session.resume(1300));
    TEST_ASSERT_FALSE(session.resume(1400)); // already running
}

// 17. Stop hierarchy: 1x Stop (Pause), 2x Stop (10s continuation), 3x Stop (Finalize)
void test_session_stop_hierarchy_1x_2x_3x() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);
    session.update(makeAppSnapshot(9.0f, 0.0), 1000);

    // 1x Stop: Suspends session (Pause)
    session.registerPhysicalStop(2000);
    WorkoutSessionSnapshot snap = session.getSnapshot();
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, snap.state);
    TEST_ASSERT_EQUAL_UINT8(1, snap.physicalStopCount);
    TEST_ASSERT_FALSE(snap.continuationWindowActive);

    // Belt restarts -> resumes and clears stop count
    session.update(makeAppSnapshot(9.0f, 0.0), 2500);
    snap = session.getSnapshot();
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, snap.state);
    TEST_ASSERT_EQUAL_UINT8(0, snap.physicalStopCount);

    // 1st stop again
    session.registerPhysicalStop(3000);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session.getSnapshot().state);
    TEST_ASSERT_EQUAL_UINT8(1, session.getSnapshot().physicalStopCount);

    // 2nd stop within pause -> 5-min continuation window opened, targets reset
    session.registerPhysicalStop(4000);
    snap = session.getSnapshot();
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, snap.state);
    TEST_ASSERT_EQUAL_UINT8(2, snap.physicalStopCount);
    TEST_ASSERT_TRUE(snap.continuationWindowActive);
    TEST_ASSERT_EQUAL_UINT32(300000, snap.continuationWindowRemainingMs);
    TEST_ASSERT_FALSE(session.getPendingCommandIntent().hasSpeedTarget);

    // 3rd stop -> Immediately finalizes session
    session.registerPhysicalStop(5000);
    snap = session.getSnapshot();
    TEST_ASSERT_EQUAL(WorkoutSessionState::Completed, snap.state);
    TEST_ASSERT_FALSE(snap.active);
}

// 18. Stop hierarchy: 2x Stop continuation window expiry
void test_session_continuation_window_expiry() {
    WorkoutSession session;
    WorkoutSessionConfig cfg;
    cfg.continuationWindowDurationMs = 30000;
    session.begin(cfg);
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);
    session.update(makeAppSnapshot(9.0f, 0.0), 1000);

    // 1x Stop then 2x Stop
    session.registerPhysicalStop(2000);
    session.registerPhysicalStop(3000);
    TEST_ASSERT_TRUE(session.getSnapshot().continuationWindowActive);

    // Time advances by 15 seconds (15,000 ms) -> still active
    session.update(makeAppSnapshot(0.0f, 0.0), 3000 + 15000);
    TEST_ASSERT_TRUE(session.getSnapshot().continuationWindowActive);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session.getSnapshot().state);

    // Time advances past 30 seconds (30,001 ms) -> auto-finalizes
    session.update(makeAppSnapshot(0.0f, 0.0), 3000 + 30001);
    WorkoutSessionSnapshot snap = session.getSnapshot();
    TEST_ASSERT_FALSE(snap.continuationWindowActive);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Completed, snap.state);
    TEST_ASSERT_FALSE(snap.active);
}

// 19. Emergency stop handling
void test_session_emergency_stop() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);
    session.update(makeAppSnapshot(9.0f, 0.0), 1000);

    // E-stop occurs
    session.registerEmergencyStop(2000);
    WorkoutSessionSnapshot snap = session.getSnapshot();
    TEST_ASSERT_TRUE(snap.isEmergencyStopped);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, snap.state);
    TEST_ASSERT_FALSE(session.getPendingCommandIntent().hasSpeedTarget);

    // If belt spins / moves while E-stop is active, session does NOT resume
    session.update(makeAppSnapshot(5.0f, 0.0), 3000);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session.getSnapshot().state);

    // E-stop cleared
    session.registerEmergencyStopCleared();
    TEST_ASSERT_FALSE(session.getSnapshot().isEmergencyStopped);

    // Belt starts moving -> now resumes!
    session.update(makeAppSnapshot(5.0f, 0.0), 4000);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);
}

// 20. Interval to Manual mode state preservation
void test_session_interval_to_manual_state_preservation() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    // Run for 60s and 0.2 km
    session.update(makeAppSnapshot(9.0f, 0.0), 1000);
    session.update(makeAppSnapshot(9.0f, 0.2), 1000 + 60000);

    WorkoutSessionSnapshot snap = session.getSnapshot();
    TEST_ASSERT_EQUAL_UINT32(60000, snap.totalElapsedTimeMs);
    TEST_ASSERT_EQUAL_UINT32(60000, snap.activeRunningTimeMs);
    TEST_ASSERT_TRUE(std::abs(snap.totalValidatedDistanceKm - 0.2) < 0.001);

    // User aborts interval mode to switch to manual running
    session.abortSession(1000 + 60000);
    WorkoutSessionSnapshot postAbortSnap = session.getSnapshot();

    TEST_ASSERT_EQUAL(WorkoutSessionState::Aborted, postAbortSnap.state);
    // Cumulative metrics must be preserved for training session continuity
    TEST_ASSERT_EQUAL_UINT32(60000, postAbortSnap.totalElapsedTimeMs);
    TEST_ASSERT_EQUAL_UINT32(60000, postAbortSnap.activeRunningTimeMs);
    TEST_ASSERT_TRUE(std::abs(postAbortSnap.totalValidatedDistanceKm - 0.2) < 0.001);
}

// 21. Remaining-drag speed adjustment: Accept shift
void test_session_remaining_drag_speed_adjustment_accept() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    // Start belt & advance to Step 1 (WORK Rep 1, planned 14.0 km/h)
    session.update(makeAppSnapshot(9.0f, 0.0), 1000);
    session.advanceToNextStep(1000 + 1000); // step 1 (WORK)

    TEST_ASSERT_EQUAL_UINT8(1, session.getSnapshot().currentStepIndex);
    TEST_ASSERT_EQUAL(StepRole::WORK, session.getSnapshot().currentRole);

    // Runner changes speed to 15.0 km/h (+1.0 km/h delta)
    session.reportWorkSpeedAdjustment(15.0f);

    // Advance to Step 2 (REST Rep 1)
    session.advanceToNextStep(1000 + 2000);
    WorkoutSessionSnapshot snap = session.getSnapshot();
    TEST_ASSERT_EQUAL_UINT8(2, snap.currentStepIndex);
    TEST_ASSERT_EQUAL(StepRole::REST, snap.currentRole);

    // Prompt must be active with suggested delta +1.0 km/h
    TEST_ASSERT_TRUE(snap.speedAdjustmentPromptActive);
    TEST_ASSERT_TRUE(std::abs(snap.suggestedSpeedDeltaKmh - 1.0f) < 0.01f);

    // REST step is FREE mode -> no speed target emitted
    TEST_ASSERT_FALSE(snap.hasSpeedTarget);

    // Runner accepts the prompt
    session.acceptSpeedAdjustmentShift();
    TEST_ASSERT_FALSE(session.getSnapshot().speedAdjustmentPromptActive);
    TEST_ASSERT_TRUE(std::abs(session.getSnapshot().appliedWorkSpeedShiftKmh - 1.0f) < 0.01f);

    // Advance to Step 3 (WORK Rep 2, planned 14.0 km/h)
    session.advanceToNextStep(1000 + 3000);
    snap = session.getSnapshot();
    TEST_ASSERT_EQUAL_UINT8(3, snap.currentStepIndex);
    TEST_ASSERT_EQUAL(StepRole::WORK, snap.currentRole);

    // Shift of +1.0 km/h must be applied to this WORK step -> 15.0 km/h
    TEST_ASSERT_TRUE(snap.hasSpeedTarget);
    TEST_ASSERT_TRUE(std::abs(snap.targetSpeedKmh - 15.0f) < 0.01f);
    TEST_ASSERT_TRUE(std::abs(session.getPendingCommandIntent().targetSpeedKmh - 15.0f) < 0.01f);
}

// 22. Remaining-drag speed adjustment: Reject or Timeout
void test_session_remaining_drag_speed_adjustment_reject_and_timeout() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    // Step 0 -> Step 1 (WORK)
    session.update(makeAppSnapshot(9.0f, 0.0), 1000);
    session.advanceToNextStep(1000 + 1000);

    // Speed adjustment +1.5 km/h
    session.reportWorkSpeedAdjustment(15.5f);

    // Step 2 (REST) -> Prompt active
    session.advanceToNextStep(1000 + 2000);
    TEST_ASSERT_TRUE(session.getSnapshot().speedAdjustmentPromptActive);

    // Reject shift
    session.rejectSpeedAdjustmentShift();
    TEST_ASSERT_FALSE(session.getSnapshot().speedAdjustmentPromptActive);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, session.getSnapshot().appliedWorkSpeedShiftKmh);

    // Next WORK step stays at planned 14.0 km/h
    session.advanceToNextStep(1000 + 3000);
    TEST_ASSERT_TRUE(std::abs(session.getSnapshot().targetSpeedKmh - 14.0f) < 0.01f);

    // Test prompt timeout during another session
    WorkoutSession session2;
    session2.begin();
    session2.armWorkout(&ew, 1000);
    session2.update(makeAppSnapshot(9.0f, 0.0), 1000);
    session2.advanceToNextStep(1000 + 1000); // Step 1 (WORK)
    session2.reportWorkSpeedAdjustment(16.0f); // +2.0 km/h
    session2.advanceToNextStep(1000 + 2000); // Step 2 (REST)

    TEST_ASSERT_TRUE(session2.getSnapshot().speedAdjustmentPromptActive);

    // 15 seconds elapse without runner interaction -> prompt expires
    session2.update(makeAppSnapshot(6.0f, 1.0), 1000 + 2000 + 15001);
    TEST_ASSERT_FALSE(session2.getSnapshot().speedAdjustmentPromptActive);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, session2.getSnapshot().appliedWorkSpeedShiftKmh);
}

// 23. Immutability: Zero mutation of ExpandedWorkout
void test_session_immutability() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    ExpandedWorkout ewCopy = ew;

    session.armWorkout(&ew, 1000);
    session.update(makeAppSnapshot(9.0f, 0.0), 1000);
    session.advanceToNextStep(2000);
    session.reportWorkSpeedAdjustment(16.0f);
    session.cutDrag(3000);
    session.acceptSpeedAdjustmentShift();
    session.extendRest(30);
    session.finalizeSession(4000);

    // Byte-by-byte comparison to verify immutability
    TEST_ASSERT_EQUAL_UINT8_ARRAY(reinterpret_cast<const uint8_t*>(&ewCopy),
                                  reinterpret_cast<const uint8_t*>(&ew),
                                  sizeof(ExpandedWorkout));
}

// 24. Distance step overshoot rollover
void test_session_distance_step_overshoot_rollover() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew{};
    ew.workoutId = 201;
    ew.totalSteps = 2;

    // Step 0: Distance 1000m (1.000 km), FIXED 12.0 km/h
    ew.steps[0].stepIndex = 0;
    ew.steps[0].role = StepRole::WORK;
    ew.steps[0].durationType = DurationType::METERS;
    ew.steps[0].durationValue = 1000;
    ew.steps[0].speedMode = SpeedMode::FIXED;
    ew.steps[0].targetSpeedKmh = 12.0f;

    // Step 1: Distance 1000m (1.000 km), FIXED 12.0 km/h
    ew.steps[1].stepIndex = 1;
    ew.steps[1].role = StepRole::WORK;
    ew.steps[1].durationType = DurationType::METERS;
    ew.steps[1].durationValue = 1000;
    ew.steps[1].speedMode = SpeedMode::FIXED;
    ew.steps[1].targetSpeedKmh = 12.0f;

    ExpandedWorkout ewCopy = ew;

    session.armWorkout(&ew, 1000);
    // Start step 0 at distance 10.000 km
    session.update(makeAppSnapshot(12.0f, 10.000), 1000);
    TEST_ASSERT_EQUAL_UINT8(0, session.getSnapshot().currentStepIndex);

    // Sensor distance jumps to 11.018 km (target 1.000 km reached + 0.018 km overshoot)
    session.update(makeAppSnapshot(12.0f, 11.018), 1000 + 300000);

    // Must advance to Step 1
    WorkoutSessionSnapshot snap = session.getSnapshot();
    TEST_ASSERT_EQUAL_UINT8(1, snap.currentStepIndex);
    // Step 1 must show 0.018 km elapsed (or remaining 0.982 km)
    TEST_ASSERT_TRUE(std::abs(snap.stepElapsedValidatedDistanceKm - 0.018) < 0.001);
    TEST_ASSERT_TRUE(std::abs(snap.stepRemainingValidatedDistanceKm - 0.982) < 0.001);

    // ExpandedWorkout must remain completely unchanged
    TEST_ASSERT_EQUAL_UINT8_ARRAY(reinterpret_cast<const uint8_t*>(&ewCopy),
                                  reinterpret_cast<const uint8_t*>(&ew),
                                  sizeof(ExpandedWorkout));
}

// 25. Intent latching and clear
void test_session_intent_latching_and_clear() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew{};
    ew.workoutId = 202;
    ew.totalSteps = 1;
    ew.steps[0].stepIndex = 0;
    ew.steps[0].role = StepRole::WORK;
    ew.steps[0].durationType = DurationType::TIME_SECONDS;
    ew.steps[0].durationValue = 300;
    ew.steps[0].speedMode = SpeedMode::FIXED;
    ew.steps[0].targetSpeedKmh = 12.0f;
    ew.steps[0].setIncline = true;
    ew.steps[0].targetInclinePct = 3;

    session.armWorkout(&ew, 1000);
    session.update(makeAppSnapshot(12.0f, 0.0), 1000);

    // Initial step entry produces hasSpeedTarget == true and hasInclineTarget == true
    WorkoutCommandIntent intent = session.getPendingCommandIntent();
    TEST_ASSERT_TRUE(intent.hasSpeedTarget);
    TEST_ASSERT_TRUE(std::abs(intent.targetSpeedKmh - 12.0f) < 0.01f);
    TEST_ASSERT_TRUE(intent.hasInclineTarget);
    TEST_ASSERT_EQUAL_UINT8(3, intent.targetInclinePct);

    // Clear intent
    session.clearPendingCommandIntent();
    intent = session.getPendingCommandIntent();
    TEST_ASSERT_FALSE(intent.hasSpeedTarget);
    TEST_ASSERT_FALSE(intent.hasInclineTarget);

    // Unchanged update() in the same step
    session.update(makeAppSnapshot(12.0f, 0.02), 2000);
    intent = session.getPendingCommandIntent();
    TEST_ASSERT_FALSE(intent.hasSpeedTarget);
    TEST_ASSERT_FALSE(intent.hasInclineTarget);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);
}

// 26. Speed adjustment prompt forced close on step exit
void test_session_speed_adjustment_prompt_forced_close_on_step_exit() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew{};
    ew.workoutId = 203;
    ew.totalSteps = 3;

    // Step 0: WORK 60s, 12.0 km/h
    ew.steps[0].stepIndex = 0;
    ew.steps[0].role = StepRole::WORK;
    ew.steps[0].durationType = DurationType::TIME_SECONDS;
    ew.steps[0].durationValue = 60;
    ew.steps[0].speedMode = SpeedMode::FIXED;
    ew.steps[0].targetSpeedKmh = 12.0f;

    // Step 1: REST 10s, FREE mode
    ew.steps[1].stepIndex = 1;
    ew.steps[1].role = StepRole::REST;
    ew.steps[1].durationType = DurationType::TIME_SECONDS;
    ew.steps[1].durationValue = 10;
    ew.steps[1].speedMode = SpeedMode::FREE;
    ew.steps[1].targetSpeedKmh = 6.0f;

    // Step 2: WORK 60s, 12.0 km/h
    ew.steps[2].stepIndex = 2;
    ew.steps[2].role = StepRole::WORK;
    ew.steps[2].durationType = DurationType::TIME_SECONDS;
    ew.steps[2].durationValue = 60;
    ew.steps[2].speedMode = SpeedMode::FIXED;
    ew.steps[2].targetSpeedKmh = 12.0f;

    ExpandedWorkout ewCopy = ew;

    session.armWorkout(&ew, 1000);
    session.update(makeAppSnapshot(12.0f, 0.0), 1000);

    // Report valid speed adjustment during WORK (+1.0 km/h)
    session.reportWorkSpeedAdjustment(13.0f);

    // Advance into REST (Step 1)
    session.advanceToNextStep(1000 + 1000);
    TEST_ASSERT_EQUAL_UINT8(1, session.getSnapshot().currentStepIndex);
    TEST_ASSERT_TRUE(session.getSnapshot().speedAdjustmentPromptActive);

    // Advance REST to completion (10s duration completes before 15s prompt timeout)
    session.update(makeAppSnapshot(6.0f, 0.0), 1000 + 1000 + 10000);

    // Step 2 is now active
    WorkoutSessionSnapshot snap = session.getSnapshot();
    TEST_ASSERT_EQUAL_UINT8(2, snap.currentStepIndex);
    TEST_ASSERT_EQUAL(StepRole::WORK, snap.currentRole);

    // Prompt forced closed
    TEST_ASSERT_FALSE(snap.speedAdjustmentPromptActive);
    // No speed shift applied
    TEST_ASSERT_EQUAL_FLOAT(0.0f, snap.appliedWorkSpeedShiftKmh);
    TEST_ASSERT_TRUE(std::abs(snap.targetSpeedKmh - 12.0f) < 0.01f);

    // A later accept call must NOT apply the closed prompt
    session.acceptSpeedAdjustmentShift();
    TEST_ASSERT_EQUAL_FLOAT(0.0f, session.getSnapshot().appliedWorkSpeedShiftKmh);
    TEST_ASSERT_TRUE(std::abs(session.getSnapshot().targetSpeedKmh - 12.0f) < 0.01f);

    // Immutability
    TEST_ASSERT_EQUAL_UINT8_ARRAY(reinterpret_cast<const uint8_t*>(&ewCopy),
                                  reinterpret_cast<const uint8_t*>(&ew),
                                  sizeof(ExpandedWorkout));
}

// 27. Motion gating jitter debounce
void test_session_motion_gating_jitter_debounce() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    // Start running
    session.update(makeAppSnapshot(9.0f, 0.0), 1000);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);

    // Jitter 1: 0.4 km/h for 200 ms
    session.update(makeAppSnapshot(0.4f, 0.0), 1200);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);

    // Speed recovers to 0.6 km/h before 1000 ms
    session.update(makeAppSnapshot(0.6f, 0.0), 1500);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);

    // Jitter 2: 0.4 km/h again for 200 ms (< 1000 ms continuous)
    session.update(makeAppSnapshot(0.4f, 0.0), 2100);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);
    // Recovers to 0.6 km/h before 1000 ms
    session.update(makeAppSnapshot(0.6f, 0.0), 2300);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);
    TEST_ASSERT_EQUAL_UINT8(0, session.getSnapshot().physicalStopCount);

    // Sustained low speed: 0.2 km/h continuously
    session.update(makeAppSnapshot(0.2f, 0.0), 3000); // start of continuous low speed window
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);

    // 999 ms later -> still Running!
    session.update(makeAppSnapshot(0.2f, 0.0), 3999);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);

    // At 1000 ms -> Suspended!
    session.update(makeAppSnapshot(0.2f, 0.0), 4000);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session.getSnapshot().state);
    // Low-speed suspension does not increment stop count
    TEST_ASSERT_EQUAL_UINT8(0, session.getSnapshot().physicalStopCount);

    // Explicit stop remains immediate (no debounce)
    session.resume(5000);
    session.update(makeAppSnapshot(9.0f, 0.0), 5100);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);

    session.registerPhysicalStop(5150);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session.getSnapshot().state);
    TEST_ASSERT_EQUAL_UINT8(1, session.getSnapshot().physicalStopCount);
}

// 28. Multiple speed adjustments in one WORK step: net delta
void test_session_multiple_speed_adjustments_net_delta() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew{};
    ew.workoutId = 205;
    ew.totalSteps = 3;

    // Step 0: WORK 12.0 km/h
    ew.steps[0].stepIndex = 0;
    ew.steps[0].role = StepRole::WORK;
    ew.steps[0].durationType = DurationType::TIME_SECONDS;
    ew.steps[0].durationValue = 60;
    ew.steps[0].speedMode = SpeedMode::FIXED;
    ew.steps[0].targetSpeedKmh = 12.0f;

    // Step 1: REST 6.0 km/h FREE
    ew.steps[1].stepIndex = 1;
    ew.steps[1].role = StepRole::REST;
    ew.steps[1].durationType = DurationType::TIME_SECONDS;
    ew.steps[1].durationValue = 60;
    ew.steps[1].speedMode = SpeedMode::FREE;
    ew.steps[1].targetSpeedKmh = 6.0f;

    // Step 2: WORK 12.0 km/h
    ew.steps[2].stepIndex = 2;
    ew.steps[2].role = StepRole::WORK;
    ew.steps[2].durationType = DurationType::TIME_SECONDS;
    ew.steps[2].durationValue = 60;
    ew.steps[2].speedMode = SpeedMode::FIXED;
    ew.steps[2].targetSpeedKmh = 12.0f;

    ExpandedWorkout ewCopy = ew;

    session.armWorkout(&ew, 1000);
    session.update(makeAppSnapshot(12.0f, 0.0), 1000);

    // Multiple adjustments in same WORK step: 12.5 then 13.0
    session.reportWorkSpeedAdjustment(12.5f);
    session.reportWorkSpeedAdjustment(13.0f);

    // Advance to REST
    session.advanceToNextStep(1000 + 1000);
    TEST_ASSERT_TRUE(session.getSnapshot().speedAdjustmentPromptActive);

    // Accept shift
    session.acceptSpeedAdjustmentShift();
    TEST_ASSERT_TRUE(std::abs(session.getSnapshot().appliedWorkSpeedShiftKmh - 1.0f) < 0.01f);

    // Advance to next WORK step
    session.advanceToNextStep(1000 + 2000);
    WorkoutSessionSnapshot snap = session.getSnapshot();
    TEST_ASSERT_EQUAL_UINT8(2, snap.currentStepIndex);
    // Must be exactly 13.0 km/h (planned 12.0 + net delta 1.0, not +1.5)
    TEST_ASSERT_TRUE(std::abs(snap.targetSpeedKmh - 13.0f) < 0.01f);
    TEST_ASSERT_TRUE(std::abs(session.getPendingCommandIntent().targetSpeedKmh - 13.0f) < 0.01f);

    // Immutability
    TEST_ASSERT_EQUAL_UINT8_ARRAY(reinterpret_cast<const uint8_t*>(&ewCopy),
                                  reinterpret_cast<const uint8_t*>(&ew),
                                  sizeof(ExpandedWorkout));
}

// 29. Target reissue after 2x stop and E-stop
void test_session_target_reissue_after_2x_stop_and_estop() {
    ExpandedWorkout ew{};
    ew.workoutId = 206;
    ew.totalSteps = 1;
    ew.steps[0].stepIndex = 0;
    ew.steps[0].role = StepRole::WORK;
    ew.steps[0].durationType = DurationType::TIME_SECONDS;
    ew.steps[0].durationValue = 300;
    ew.steps[0].speedMode = SpeedMode::FIXED;
    ew.steps[0].targetSpeedKmh = 14.0f;
    ew.steps[0].setIncline = true;
    ew.steps[0].targetInclinePct = 2;

    // --- Scenario A: 2x Stop continuation restart ---
    {
        WorkoutSession sessionA;
        sessionA.begin();
        sessionA.armWorkout(&ew, 1000);

        // Enter Running
        sessionA.update(makeAppSnapshot(14.0f, 0.0), 1000);
        TEST_ASSERT_EQUAL(WorkoutSessionState::Running, sessionA.getSnapshot().state);

        // Consume and clear initial intent
        sessionA.clearPendingCommandIntent();
        TEST_ASSERT_FALSE(sessionA.getPendingCommandIntent().hasSpeedTarget);
        TEST_ASSERT_FALSE(sessionA.getPendingCommandIntent().hasInclineTarget);

        // Trigger 2x Stop sequence
        sessionA.registerPhysicalStop(2000);
        sessionA.registerPhysicalStop(2500);
        TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, sessionA.getSnapshot().state);
        TEST_ASSERT_TRUE(sessionA.getSnapshot().continuationWindowActive);

        // Clear transport intent
        sessionA.clearPendingCommandIntent();
        TEST_ASSERT_FALSE(sessionA.getPendingCommandIntent().hasSpeedTarget);

        // Restart physical belt motion within continuation window (e.g. at 3500 ms, window expires at 12500 ms)
        sessionA.update(makeAppSnapshot(14.0f, 0.0), 3500);

        // Session resumes and reissues targets
        TEST_ASSERT_EQUAL(WorkoutSessionState::Running, sessionA.getSnapshot().state);
        WorkoutCommandIntent reissuedIntent = sessionA.getPendingCommandIntent();
        TEST_ASSERT_TRUE(reissuedIntent.hasSpeedTarget);
        TEST_ASSERT_TRUE(std::abs(reissuedIntent.targetSpeedKmh - 14.0f) < 0.01f);
        TEST_ASSERT_TRUE(reissuedIntent.hasInclineTarget);
        TEST_ASSERT_EQUAL_UINT8(2, reissuedIntent.targetInclinePct);
    }

    // --- Scenario B: E-stop assertion, explicit clear, and physical restart ---
    {
        WorkoutSession sessionB;
        sessionB.begin();
        sessionB.armWorkout(&ew, 1000);

        // Enter Running
        sessionB.update(makeAppSnapshot(14.0f, 0.0), 1000);
        TEST_ASSERT_EQUAL(WorkoutSessionState::Running, sessionB.getSnapshot().state);

        // Consume and clear initial intent
        sessionB.clearPendingCommandIntent();
        TEST_ASSERT_FALSE(sessionB.getPendingCommandIntent().hasSpeedTarget);

        // Assert E-stop
        sessionB.registerEmergencyStop(2000);
        TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, sessionB.getSnapshot().state);
        TEST_ASSERT_TRUE(sessionB.getSnapshot().isEmergencyStopped);

        // Verify no automatic restart while E-stop asserted
        sessionB.update(makeAppSnapshot(5.0f, 0.0), 2500);
        TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, sessionB.getSnapshot().state);

        // Explicitly clear E-stop
        sessionB.registerEmergencyStopCleared();
        TEST_ASSERT_FALSE(sessionB.getSnapshot().isEmergencyStopped);

        // Clear transport intent
        sessionB.clearPendingCommandIntent();
        TEST_ASSERT_FALSE(sessionB.getPendingCommandIntent().hasSpeedTarget);

        // Restart physical belt motion
        sessionB.update(makeAppSnapshot(14.0f, 0.0), 3500);

        // Session resumes and reissues targets
        TEST_ASSERT_EQUAL(WorkoutSessionState::Running, sessionB.getSnapshot().state);
        WorkoutCommandIntent reissuedIntent = sessionB.getPendingCommandIntent();
        TEST_ASSERT_TRUE(reissuedIntent.hasSpeedTarget);
        TEST_ASSERT_TRUE(std::abs(reissuedIntent.targetSpeedKmh - 14.0f) < 0.01f);
        TEST_ASSERT_TRUE(reissuedIntent.hasInclineTarget);
        TEST_ASSERT_EQUAL_UINT8(2, reissuedIntent.targetInclinePct);
    }
}

void test_armed_ready_speed0_remains_armed() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    ApplicationSnapshot snap = makeAppSnapshot(0.0f, 0.0, true, CsafeMachineState::Ready);
    session.update(snap, 1100);

    TEST_ASSERT_EQUAL(WorkoutSessionState::Armed, session.getSnapshot().state);
    TEST_ASSERT_EQUAL_UINT32(0, session.getSnapshot().totalElapsedTimeMs);
}

void test_armed_starting_speed0_remains_armed() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    ApplicationSnapshot snap = makeAppSnapshot(0.0f, 0.0, true, CsafeMachineState::Starting);
    session.update(snap, 1100);

    TEST_ASSERT_EQUAL(WorkoutSessionState::Armed, session.getSnapshot().state);
    TEST_ASSERT_EQUAL_UINT32(0, session.getSnapshot().totalElapsedTimeMs);
    TEST_ASSERT_TRUE(std::abs(session.getSnapshot().stepElapsedValidatedDistanceKm) < 0.001);
}

void test_armed_inuse_speed0_remains_armed() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    ApplicationSnapshot snap = makeAppSnapshot(0.0f, 0.0, true, CsafeMachineState::InUse);
    session.update(snap, 1100);

    TEST_ASSERT_EQUAL(WorkoutSessionState::Armed, session.getSnapshot().state);
    TEST_ASSERT_EQUAL_UINT32(0, session.getSnapshot().totalElapsedTimeMs);
}

void test_armed_inuse_invalidspeed_remains_armed() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    ApplicationSnapshot snap = makeAppSnapshot(10.0f, 0.0, true, CsafeMachineState::InUse, true, true, false);
    session.update(snap, 1100);

    TEST_ASSERT_EQUAL(WorkoutSessionState::Armed, session.getSnapshot().state);
    TEST_ASSERT_EQUAL_UINT32(0, session.getSnapshot().totalElapsedTimeMs);
}

void test_armed_inuse_validspeed_starts_running_once() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    ApplicationSnapshot snap = makeAppSnapshot(5.0f, 0.0, true, CsafeMachineState::InUse);
    session.update(snap, 1100);

    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);
    WorkoutCommandIntent intent = session.getPendingCommandIntent();
    TEST_ASSERT_TRUE(intent.hasSpeedTarget);
    session.clearPendingCommandIntent();

    // Next update advances elapsed time
    session.update(snap, 1200);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);
    TEST_ASSERT_EQUAL_UINT32(100, session.getSnapshot().totalElapsedTimeMs);
    // Did not re-latch initial step intent
    TEST_ASSERT_FALSE(session.getPendingCommandIntent().hasSpeedTarget);
}

void test_suspended_paused_speed0_remains_suspended() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    session.update(makeAppSnapshot(10.0f, 0.0, true, CsafeMachineState::InUse), 1000);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);

    session.registerPhysicalStop(1500);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session.getSnapshot().state);

    ApplicationSnapshot snap = makeAppSnapshot(0.0f, 0.0, true, CsafeMachineState::Paused);
    session.update(snap, 1600);

    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session.getSnapshot().state);
}

void test_suspended_starting_speed0_remains_suspended() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    session.update(makeAppSnapshot(10.0f, 0.0, true, CsafeMachineState::InUse), 1000);
    session.registerPhysicalStop(1500);
    uint32_t frozenTime = session.getSnapshot().totalElapsedTimeMs;

    ApplicationSnapshot snap = makeAppSnapshot(0.0f, 0.0, true, CsafeMachineState::Starting);
    session.update(snap, 2000);

    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session.getSnapshot().state);
    TEST_ASSERT_EQUAL_UINT32(frozenTime, session.getSnapshot().totalElapsedTimeMs);
}

void test_suspended_inuse_speed0_remains_suspended() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    session.update(makeAppSnapshot(10.0f, 0.0, true, CsafeMachineState::InUse), 1000);
    session.registerPhysicalStop(1500);

    // Belt comes to stop first
    session.update(makeAppSnapshot(0.0f, 0.0, true, CsafeMachineState::Paused), 1600);

    // Now CSAFE enters InUse but belt is still 0
    ApplicationSnapshot snap = makeAppSnapshot(0.0f, 0.0, true, CsafeMachineState::InUse);
    session.update(snap, 2000);

    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session.getSnapshot().state);
}

void test_suspended_inuse_validspeed_resumes_once() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    session.update(makeAppSnapshot(10.0f, 0.0, true, CsafeMachineState::InUse), 1000);
    session.registerPhysicalStop(1500);

    // Belt stops
    session.update(makeAppSnapshot(0.0f, 0.0, true, CsafeMachineState::Paused), 1600);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session.getSnapshot().state);

    // Treadmill starts: Starting with 0 speed
    session.update(makeAppSnapshot(0.0f, 0.0, true, CsafeMachineState::Starting), 2000);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session.getSnapshot().state);

    // InUse with valid speed > 0.5 km/h
    session.update(makeAppSnapshot(5.0f, 0.0, true, CsafeMachineState::InUse), 2500);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);
}

void test_normal_paused_resume_does_not_reissue_targets() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    session.update(makeAppSnapshot(9.0f, 0.0, true, CsafeMachineState::InUse), 1000);
    session.clearPendingCommandIntent();

    // 1st stop (Paused)
    session.registerPhysicalStop(1500);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session.getSnapshot().state);
    TEST_ASSERT_EQUAL(1, session.getSnapshot().physicalStopCount);
    TEST_ASSERT_FALSE(session.getSnapshot().continuationWindowActive);

    // Belt stops
    session.update(makeAppSnapshot(0.0f, 0.0, true, CsafeMachineState::Paused), 1600);

    // Clear any intent
    session.clearPendingCommandIntent();

    // Treadmill resumes: InUse + moving belt
    session.update(makeAppSnapshot(9.0f, 0.0, true, CsafeMachineState::InUse), 2500);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);

    // Verify NO target reissue (physical treadmill preserved targets!)
    WorkoutCommandIntent intent = session.getPendingCommandIntent();
    TEST_ASSERT_FALSE(intent.hasSpeedTarget);
    TEST_ASSERT_FALSE(intent.hasInclineTarget);
}

void test_continuation_resume_reissues_targets_once() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    session.update(makeAppSnapshot(9.0f, 0.0, true, CsafeMachineState::InUse), 1000);
    session.clearPendingCommandIntent();

    // 1st stop (Paused) -> 2nd stop (Ready)
    session.registerPhysicalStop(1500);
    session.registerPhysicalStop(1800);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session.getSnapshot().state);
    TEST_ASSERT_EQUAL(2, session.getSnapshot().physicalStopCount);
    TEST_ASSERT_TRUE(session.getSnapshot().continuationWindowActive);

    // Belt stops
    session.update(makeAppSnapshot(0.0f, 0.0, true, CsafeMachineState::Ready), 2000);
    session.clearPendingCommandIntent();

    // Starting phase (belt 0)
    session.update(makeAppSnapshot(0.0f, 0.0, true, CsafeMachineState::Starting), 2500);
    TEST_ASSERT_FALSE(session.getPendingCommandIntent().hasSpeedTarget);

    // Physical resume: InUse + moving belt
    session.update(makeAppSnapshot(5.0f, 0.0, true, CsafeMachineState::InUse), 3000);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);

    // Verify target reissue happened exactly once
    WorkoutCommandIntent reissued = session.getPendingCommandIntent();
    TEST_ASSERT_TRUE(reissued.hasSpeedTarget);
    TEST_ASSERT_TRUE(std::abs(reissued.targetSpeedKmh - 9.0f) < 0.01f);
    TEST_ASSERT_TRUE(reissued.hasInclineTarget);
    TEST_ASSERT_EQUAL_UINT8(1, reissued.targetInclinePct);

    // Clear intent and update again - verify not reissued again
    session.clearPendingCommandIntent();
    session.update(makeAppSnapshot(9.0f, 0.0, true, CsafeMachineState::InUse), 3100);
    TEST_ASSERT_FALSE(session.getPendingCommandIntent().hasSpeedTarget);
    TEST_ASSERT_FALSE(session.getPendingCommandIntent().hasInclineTarget);
}

void test_csafe_timedout_prevents_start_and_resume() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    // Belt moving at 10 km/h, but CSAFE is offline
    ApplicationSnapshot snap = makeAppSnapshot(10.0f, 0.0, true, CsafeMachineState::InUse, true, false);
    session.update(snap, 1100);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Armed, session.getSnapshot().state);

    // Now CSAFE online but machineStateFresh = false
    snap = makeAppSnapshot(10.0f, 0.0, true, CsafeMachineState::InUse, false, true);
    session.update(snap, 1200);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Armed, session.getSnapshot().state);

    // Now properly online and fresh -> starts
    snap = makeAppSnapshot(10.0f, 0.0, true, CsafeMachineState::InUse, true, true);
    session.update(snap, 1300);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);

    // Suspend
    session.registerPhysicalStop(1500);
    session.update(makeAppSnapshot(0.0f, 0.0, true, CsafeMachineState::Paused), 1600);

    // Resume attempt while CSAFE timed out -> rejected
    snap = makeAppSnapshot(10.0f, 0.0, true, CsafeMachineState::InUse, true, false);
    session.update(snap, 2000);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session.getSnapshot().state);
}

void test_belt_movement_without_csafe_inuse_prevents_start() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    // Belt moved by hand (1.5 km/h) while CSAFE is Ready
    ApplicationSnapshot snapReady = makeAppSnapshot(1.5f, 0.0, true, CsafeMachineState::Ready);
    session.update(snapReady, 1100);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Armed, session.getSnapshot().state);

    // Belt moved during Starting
    ApplicationSnapshot snapStarting = makeAppSnapshot(1.5f, 0.0, true, CsafeMachineState::Starting);
    session.update(snapStarting, 1200);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Armed, session.getSnapshot().state);
}

void test_manual_history_survives_interval_rearm_and_negative_cases() {
    WorkoutSession session;
    session.begin();

    // 1. Negative case: arm from Idle -> no prefix
    ExpandedWorkout ewA = createTestExpandedWorkout();
    ewA.workoutId = 1;
    ExpandedWorkout ewB = createTestExpandedWorkout();
    ewB.workoutId = 2;

    session.armWorkout(&ewA, 1000, 4);
    TEST_ASSERT_FALSE(session.getSnapshot().hasManualPrefix);
    TEST_ASSERT_EQUAL_UINT32(0, session.getSnapshot().manualDurationMs);

    // 2. Start FreeRun, run with non-flat speed for 40 seconds
    session.startFreeRun(2000, 4);
    ApplicationSnapshot snap8 = makeAppSnapshot(8.0f, 0.0, true, CsafeMachineState::InUse);
    for (uint32_t t = 2000; t <= 12000; t += 1000) {
        session.update(snap8, t);
    }
    ApplicationSnapshot snap12 = makeAppSnapshot(12.0f, 0.05, true, CsafeMachineState::InUse);
    for (uint32_t t = 13000; t <= 27000; t += 1000) {
        session.update(snap12, t);
    }
    ApplicationSnapshot snap10 = makeAppSnapshot(10.0f, 0.10, true, CsafeMachineState::InUse);
    for (uint32_t t = 28000; t <= 42000; t += 1000) {
        session.update(snap10, t);
    }

    // 3. Arm Workout A: FreeRun -> Armed (transitioningFromManual)
    TEST_ASSERT_TRUE(session.armWorkout(&ewA, 42000, 4));
    WorkoutSessionSnapshot snapA1 = session.getSnapshot();
    TEST_ASSERT_EQUAL(WorkoutSessionState::Armed, snapA1.state);
    TEST_ASSERT_TRUE(snapA1.hasManualPrefix);
    TEST_ASSERT_GREATER_THAN_UINT32(0, snapA1.manualDurationMs);

    const uint32_t savedManualDurationMs = snapA1.manualDurationMs;
    uint8_t savedProfile[SPEED_PROFILE_SAMPLES_PER_STEP];
    memcpy(savedProfile, snapA1.manualSpeedProfile, sizeof(savedProfile));

    // 4. Re-arm Workout B: Armed -> Armed (rearmingKeepingManual)
    TEST_ASSERT_TRUE(session.armWorkout(&ewB, 45000, 4));
    WorkoutSessionSnapshot snapB = session.getSnapshot();
    TEST_ASSERT_EQUAL(WorkoutSessionState::Armed, snapB.state);
    TEST_ASSERT_TRUE(snapB.hasManualPrefix);
    TEST_ASSERT_EQUAL_UINT32(savedManualDurationMs, snapB.manualDurationMs);
    TEST_ASSERT_EQUAL_MEMORY(savedProfile, snapB.manualSpeedProfile, sizeof(savedProfile));

    // 5. Re-arm Workout A again: Armed -> Armed
    TEST_ASSERT_TRUE(session.armWorkout(&ewA, 50000, 4));
    WorkoutSessionSnapshot snapA2 = session.getSnapshot();
    TEST_ASSERT_EQUAL(WorkoutSessionState::Armed, snapA2.state);
    TEST_ASSERT_TRUE(snapA2.hasManualPrefix);
    TEST_ASSERT_EQUAL_UINT32(savedManualDurationMs, snapA2.manualDurationMs);
    TEST_ASSERT_EQUAL_MEMORY(savedProfile, snapA2.manualSpeedProfile, sizeof(savedProfile));

    // 6. Negative case: Different user arms -> prefix cleared
    TEST_ASSERT_TRUE(session.armWorkout(&ewA, 55000, 5));
    TEST_ASSERT_FALSE(session.getSnapshot().hasManualPrefix);
    TEST_ASSERT_EQUAL_UINT32(0, session.getSnapshot().manualDurationMs);

    // 7. Negative case: abortSession -> arm -> prefix cleared
    session.startFreeRun(60000, 4);
    session.update(snap8, 65000);
    session.armWorkout(&ewA, 65000, 4);
    TEST_ASSERT_TRUE(session.getSnapshot().hasManualPrefix);
    session.abortSession(66000);
    session.armWorkout(&ewB, 67000, 4);
    TEST_ASSERT_FALSE(session.getSnapshot().hasManualPrefix);

    // 8. Negative case: finalizeSession -> arm -> prefix cleared
    session.startFreeRun(70000, 4);
    session.update(snap8, 75000);
    session.armWorkout(&ewA, 75000, 4);
    TEST_ASSERT_TRUE(session.getSnapshot().hasManualPrefix);
    session.finalizeSession(76000);
    session.armWorkout(&ewB, 77000, 4);
    TEST_ASSERT_FALSE(session.getSnapshot().hasManualPrefix);
}

void test_repeated_inuse_snapshots_no_repeated_transition() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    ApplicationSnapshot snap = makeAppSnapshot(10.0f, 0.0, true, CsafeMachineState::InUse);
    session.update(snap, 1000);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);
    session.clearPendingCommandIntent();

    // 10 continuous updates in InUse
    for (uint32_t t = 1100; t <= 2000; t += 100) {
        session.update(snap, t);
        TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);
        TEST_ASSERT_FALSE(session.getPendingCommandIntent().hasSpeedTarget);
    }
    TEST_ASSERT_EQUAL_UINT32(1000, session.getSnapshot().totalElapsedTimeMs);
}

void test_low_speed_awaiting_interval_defers_suspend() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    TEST_ASSERT_TRUE(session.armWorkout(&ew, 0));

    // Start running at 2.0 km/h
    ApplicationSnapshot runSnap = makeAppSnapshot(2.0f, 0.0, true, CsafeMachineState::InUse, true, true, true);
    session.update(runSnap, 100);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);

    // SpeedSensor rearms at low speed: AwaitingInterval with signalPresent=true, measurementValid=false
    ApplicationSnapshot awaitSnap = makeAppSnapshot(0.0f, 0.0, false, CsafeMachineState::InUse, true, true, false);
    awaitSnap.speed.signalPresent = true;
    awaitSnap.speed.status = SpeedSensorStatus::AwaitingInterval;

    // Must NOT falsely suspend during 4.2s low-speed 3-interval qualification window (0.8 km/h worst case)
    session.update(awaitSnap, 1000);
    session.update(awaitSnap, 2500);
    session.update(awaitSnap, 5200);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);

    // Must STILL suspend once bounded 5000ms hold expires (stale signalPresent cannot mask genuine stop)
    session.update(awaitSnap, 6100);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session.getSnapshot().state);

    // Also verify genuine stop (TimedOut, signalPresent=false) still suspends after 1000ms
    WorkoutSession session2;
    session2.begin();
    TEST_ASSERT_TRUE(session2.armWorkout(&ew, 0));
    session2.update(runSnap, 100);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session2.getSnapshot().state);

    ApplicationSnapshot stopSnap = makeAppSnapshot(0.0f, 0.0, false, CsafeMachineState::InUse, true, true, false);
    stopSnap.speed.signalPresent = false;
    stopSnap.speed.status = SpeedSensorStatus::TimedOut;
    session2.update(stopSnap, 1000);
    session2.update(stopSnap, 1900);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session2.getSnapshot().state);
    session2.update(stopSnap, 2001);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session2.getSnapshot().state);
}

void test_task3_runtime_overrides_survive_2x_stop_and_estop() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);
    session.update(makeAppSnapshot(9.0f, 0.0, true, CsafeMachineState::InUse), 1000);
    session.clearPendingCommandIntent();

    // Adjust speed and incline (0.1% float resolution) during active step
    session.reportWorkSpeedAdjustment(12.3f);
    session.reportStepInclineAdjustment(2.4f);

    // 2x Stop -> Suspend -> belt stop -> Resume
    session.registerPhysicalStop(1500);
    session.registerPhysicalStop(1800);
    session.update(makeAppSnapshot(0.0f, 0.0, true, CsafeMachineState::Ready), 2000);
    session.clearPendingCommandIntent();
    session.update(makeAppSnapshot(5.0f, 0.0, true, CsafeMachineState::InUse), 2500);

    WorkoutCommandIntent intent = session.getPendingCommandIntent();
    TEST_ASSERT_TRUE(intent.hasSpeedTarget);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 12.3f, intent.targetSpeedKmh);
    TEST_ASSERT_TRUE(intent.hasInclineTarget);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.4f, intent.targetInclinePct);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.4f, session.getSnapshot().targetInclinePct);

    // E-Stop -> clear -> belt stop -> Resume must also reissue overrides
    session.clearPendingCommandIntent();
    session.registerEmergencyStop(3000);
    session.registerEmergencyStopCleared();
    session.update(makeAppSnapshot(0.0f, 0.0, true, CsafeMachineState::Ready), 3100);
    session.clearPendingCommandIntent();
    session.update(makeAppSnapshot(5.0f, 0.0, true, CsafeMachineState::InUse), 3500);

    intent = session.getPendingCommandIntent();
    TEST_ASSERT_TRUE(intent.hasSpeedTarget);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 12.3f, intent.targetSpeedKmh);
    TEST_ASSERT_TRUE(intent.hasInclineTarget);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.4f, intent.targetInclinePct);
}

void test_task3_runtime_override_does_not_leak_to_next_step() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);
    session.update(makeAppSnapshot(9.0f, 0.0, true, CsafeMachineState::InUse), 1000);
    session.clearPendingCommandIntent();

    session.reportWorkSpeedAdjustment(13.5f);
    session.reportStepInclineAdjustment(3.7f);

    // Advance to step 1: overrides must be cleared
    TEST_ASSERT_TRUE(session.advanceToNextStep(1500));
    const auto snap = session.getSnapshot();
    if (snap.currentStep.speedMode == SpeedMode::FIXED) {
        TEST_ASSERT_FLOAT_WITHIN(0.01f, snap.currentStep.targetSpeedKmh, snap.targetSpeedKmh);
    }
    if (snap.currentStep.setIncline) {
        TEST_ASSERT_FLOAT_WITHIN(0.01f, static_cast<float>(snap.currentStep.targetInclinePct), snap.targetInclinePct);
    } else {
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, snap.targetInclinePct);
    }
}

void test_task3_freerun_resume_and_no_overwrite_of_structured_workout() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000, 1);
    session.update(makeAppSnapshot(9.0f, 0.0, true, CsafeMachineState::InUse), 1000);
    const uint32_t origGen = session.getSessionGeneration();
    const uint16_t origId = session.getSnapshot().workoutId;

    // Pause structured workout, toggle manual GUI mode, resume
    session.registerPhysicalStop(1500);
    session.setDesiredGuiMode(1, true, 1550);
    session.update(makeAppSnapshot(0.0f, 0.0, true, CsafeMachineState::Paused), 1600);
    session.update(makeAppSnapshot(5.0f, 0.0, true, CsafeMachineState::InUse), 2000);

    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);
    TEST_ASSERT_EQUAL_UINT16(origId, session.getSnapshot().workoutId);
    TEST_ASSERT_EQUAL_UINT32(origGen, session.getSessionGeneration());
}

void test_task3_continuation_window_uint32_wraparound() {
    WorkoutSessionConfig cfg{};
    cfg.continuationWindowDurationMs = 10000;
    WorkoutSession session;
    session.begin(cfg);
    ExpandedWorkout ew = createTestExpandedWorkout();
    const uint32_t startMs = 0xFFFFFF00U;
    session.armWorkout(&ew, startMs);
    session.update(makeAppSnapshot(9.0f, 0.0, true, CsafeMachineState::InUse), startMs);

    session.registerPhysicalStop(startMs + 100U);
    session.registerPhysicalStop(0xFFFFFF90U); // Continuation starts near wraparound
    TEST_ASSERT_TRUE(session.getSnapshot().continuationWindowActive);

    // 5000 ms after 0xFFFFFF90U wraps past 0
    session.update(makeAppSnapshot(0.0f, 0.0, true, CsafeMachineState::Ready), 0xFFFFFF90U + 5000U);
    TEST_ASSERT_TRUE(session.getSnapshot().continuationWindowActive);
    TEST_ASSERT_EQUAL_UINT32(5000U, session.getSnapshot().continuationWindowRemainingMs);

    // 10000 ms elapsed -> expires cleanly
    session.update(makeAppSnapshot(0.0f, 0.0, true, CsafeMachineState::Ready), 0xFFFFFF90U + 10000U);
    TEST_ASSERT_FALSE(session.getSnapshot().continuationWindowActive);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Completed, session.getSnapshot().state);
}

void test_task3_shift_prompt_clears_when_returned_to_planned() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    // Ensure step 0 is WORK with known target speed
    ew.steps[0].role = StepRole::WORK;
    ew.steps[0].speedMode = SpeedMode::FIXED;
    ew.steps[0].targetSpeedKmh = 12.0f;
    session.armWorkout(&ew, 1000);
    session.update(makeAppSnapshot(12.0f, 0.0, true, CsafeMachineState::InUse), 1000);

    session.reportWorkSpeedAdjustment(12.5f); // Sets pendingShiftPrompt_
    session.reportWorkSpeedAdjustment(12.02f); // Within 0.05 -> must clear pendingShiftPrompt_
    session.advanceToNextStep(1500);
    TEST_ASSERT_FALSE(session.getSnapshot().speedAdjustmentPromptActive);
}

void test_coasting_quickstart_waits_for_countdown_guard() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    // Start running
    session.update(makeAppSnapshot(4.0f, 0.0, true, CsafeMachineState::InUse), 1000);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);

    // 2x Stop while belt is still coasting
    session.registerPhysicalStop(2000);
    session.update(makeAppSnapshot(2.0f, 0.0, true, CsafeMachineState::Paused), 2100);
    session.registerPhysicalStop(2500);
    session.update(makeAppSnapshot(1.5f, 0.0, true, CsafeMachineState::Ready), 2600);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session.getSnapshot().state);

    // Quick Start pressed while residual coast-down speed is still present -> STARTING arms 4.5s guard
    session.update(makeAppSnapshot(1.0f, 0.0, true, CsafeMachineState::Starting), 3000);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session.getSnapshot().state);

    // IN_USE during 3-2-1 countdown must NOT resume yet
    session.update(makeAppSnapshot(1.0f, 0.0, true, CsafeMachineState::InUse), 4000);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session.getSnapshot().state);
    session.update(makeAppSnapshot(1.0f, 0.0, true, CsafeMachineState::InUse), 7499);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session.getSnapshot().state);

    // After 4500ms guard expires, session resumes and reissues target
    session.update(makeAppSnapshot(1.0f, 0.0, true, CsafeMachineState::InUse), 7500);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);
    TEST_ASSERT_TRUE(session.getPendingCommandIntent().hasSpeedTarget);
    TEST_ASSERT_TRUE(session.getPendingCommandIntent().intentSequence > 0);
}

void test_auto_suspend_low_speed_resumes_without_leaving_inuse() {
    WorkoutSession session;
    session.begin();
    ExpandedWorkout ew = createTestExpandedWorkout();
    session.armWorkout(&ew, 1000);

    // Running with valid speed >= 0.5 km/h
    session.update(makeAppSnapshot(4.0f, 0.0, true, CsafeMachineState::InUse), 1000);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);

    // Belt speed drops to 0 while CSAFE stays IN_USE -> auto-suspend after 1000ms debounce
    session.update(makeAppSnapshot(0.0f, 0.0, true, CsafeMachineState::InUse), 2000);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);
    session.update(makeAppSnapshot(0.0f, 0.0, true, CsafeMachineState::InUse), 3100);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Suspended, session.getSnapshot().state);

    // Belt resumes moving >= 0.5 km/h without ever leaving IN_USE -> must resume cleanly
    session.update(makeAppSnapshot(1.2f, 0.0, true, CsafeMachineState::InUse), 4000);
    TEST_ASSERT_EQUAL(WorkoutSessionState::Running, session.getSnapshot().state);
}

void test_prefire_reissue_limit_and_down_adjustment_blocks_reissue() {
    auto makeRestToWorkWorkout = []() {
        ExpandedWorkout ew{};
        ew.workoutId = 42;
        ew.totalSteps = 2;
        ew.steps[0].stepIndex = 0;
        ew.steps[0].role = StepRole::REST;
        ew.steps[0].durationType = DurationType::TIME_SECONDS;
        ew.steps[0].durationValue = 20;
        ew.steps[0].speedMode = SpeedMode::FIXED;
        ew.steps[0].targetSpeedKmh = 6.0f;
        ew.steps[0].setIncline = false;

        ew.steps[1].stepIndex = 1;
        ew.steps[1].role = StepRole::WORK;
        ew.steps[1].durationType = DurationType::TIME_SECONDS;
        ew.steps[1].durationValue = 60;
        ew.steps[1].speedMode = SpeedMode::FIXED;
        ew.steps[1].targetSpeedKmh = 15.0f;
        ew.steps[1].setIncline = false;
        return ew;
    };

    // Part A: Up adjustment allows at most ONE re-pre-fire per step
    {
        WorkoutSession session;
        session.begin();
        ExpandedWorkout ew = makeRestToWorkWorkout();
        session.armWorkout(&ew, 1000);
        // Prime stationary InUse to bypass quick-start countdown guard
        ApplicationSnapshot prime = makeAppSnapshot(0.0f, 0.0, true, CsafeMachineState::InUse);
        session.update(prime, 990);
        session.update(makeAppSnapshot(6.0f, 0.0, true, CsafeMachineState::InUse), 1000);
        session.clearPendingCommandIntent();

        // Advance into pre-fire window (remaining <= estimated ramp lead)
        session.update(makeAppSnapshot(6.0f, 0.0, true, CsafeMachineState::InUse), 15000);
        TEST_ASSERT_TRUE(session.isPreFireActive());
        TEST_ASSERT_TRUE(session.getPendingCommandIntent().hasSpeedTarget);
        TEST_ASSERT_EQUAL_FLOAT(15.0f, session.getPendingCommandIntent().targetSpeedKmh);
        session.clearPendingCommandIntent();

        // 1st adjustment UP -> schedules single re-pre-fire after 1.5 s debounce
        session.reportWorkSpeedAdjustment(15.5f);
        session.update(makeAppSnapshot(10.0f, 0.0, true, CsafeMachineState::InUse), 16000);
        TEST_ASSERT_FALSE(session.getPendingCommandIntent().hasSpeedTarget);
        session.update(makeAppSnapshot(10.0f, 0.0, true, CsafeMachineState::InUse), 16600);
        TEST_ASSERT_TRUE(session.getPendingCommandIntent().hasSpeedTarget);
        TEST_ASSERT_EQUAL_FLOAT(15.0f, session.getPendingCommandIntent().targetSpeedKmh);
        session.clearPendingCommandIntent();

        // 2nd adjustment UP -> must NOT trigger a second re-pre-fire
        session.reportWorkSpeedAdjustment(15.5f);
        session.update(makeAppSnapshot(10.0f, 0.0, true, CsafeMachineState::InUse), 18500);
        TEST_ASSERT_FALSE(session.getPendingCommandIntent().hasSpeedTarget);
    }

    // Part B: Down adjustment blocks both re-pre-fire and ArrivalGate re-issue
    {
        WorkoutSession session;
        session.begin();
        ExpandedWorkout ew = makeRestToWorkWorkout();
        session.armWorkout(&ew, 1000);
        ApplicationSnapshot prime = makeAppSnapshot(0.0f, 0.0, true, CsafeMachineState::InUse);
        session.update(prime, 990);
        session.update(makeAppSnapshot(6.0f, 0.0, true, CsafeMachineState::InUse), 1000);
        session.clearPendingCommandIntent();

        // First pre-fire fires at 15.0 km/h
        session.update(makeAppSnapshot(6.0f, 0.0, true, CsafeMachineState::InUse), 15000);
        TEST_ASSERT_TRUE(session.isPreFireActive());
        TEST_ASSERT_TRUE(session.getPendingCommandIntent().hasSpeedTarget);
        TEST_ASSERT_EQUAL_FLOAT(15.0f, session.getPendingCommandIntent().targetSpeedKmh);
        session.clearPendingCommandIntent();

        // User adjusts speed DOWN (15.0 -> 14.0 km/h)
        session.reportWorkSpeedAdjustment(14.0f);

        // No re-pre-fire after debounce expires
        session.update(makeAppSnapshot(14.0f, 0.0, true, CsafeMachineState::InUse), 17000);
        TEST_ASSERT_FALSE(session.getPendingCommandIntent().hasSpeedTarget);

        // Even after a later UP adjustment (14.0 -> 14.5), latched down-flag still blocks re-pre-fire
        session.reportWorkSpeedAdjustment(14.5f);
        session.update(makeAppSnapshot(14.5f, 0.0, true, CsafeMachineState::InUse), 19000);
        TEST_ASSERT_FALSE(session.getPendingCommandIntent().hasSpeedTarget);

        // Past step target duration (20s -> 21000ms) + 8s ArrivalGate wait -> must NOT re-issue
        session.update(makeAppSnapshot(14.0f, 0.0, true, CsafeMachineState::InUse), 21000);
        TEST_ASSERT_FALSE(session.getPendingCommandIntent().hasSpeedTarget);
        session.update(makeAppSnapshot(14.0f, 0.0, true, CsafeMachineState::InUse), 30000);
        TEST_ASSERT_FALSE(session.getPendingCommandIntent().hasSpeedTarget);
        session.update(makeAppSnapshot(14.0f, 0.0, true, CsafeMachineState::InUse), 41000);
        TEST_ASSERT_FALSE(session.getPendingCommandIntent().hasSpeedTarget);
    }
}

void run_all_workout_session_tests() {
    UNITY_BEGIN();
    RUN_TEST(test_session_reject_null_or_empty);
    RUN_TEST(test_session_arm_workout_state);
    RUN_TEST(test_session_activate_on_belt_start);
    RUN_TEST(test_session_free_speed_mode_no_target);
    RUN_TEST(test_session_time_step_completion);
    RUN_TEST(test_session_distance_step_completion);
    RUN_TEST(test_session_pause_freezes_time_and_distance);
    RUN_TEST(test_session_resume_preserves_progress);
    RUN_TEST(test_session_delayed_update);
    RUN_TEST(test_session_uint32_rollover);
    RUN_TEST(test_session_cut_drag);
    RUN_TEST(test_session_extend_rest);
    RUN_TEST(test_session_nedjogg_completion_pending);
    RUN_TEST(test_session_finalize_session);
    RUN_TEST(test_session_abort);
    RUN_TEST(test_session_pause_resume_idempotent);
    RUN_TEST(test_session_stop_hierarchy_1x_2x_3x);
    RUN_TEST(test_session_continuation_window_expiry);
    RUN_TEST(test_session_emergency_stop);
    RUN_TEST(test_session_interval_to_manual_state_preservation);
    RUN_TEST(test_session_remaining_drag_speed_adjustment_accept);
    RUN_TEST(test_session_remaining_drag_speed_adjustment_reject_and_timeout);
    RUN_TEST(test_session_immutability);
    RUN_TEST(test_session_distance_step_overshoot_rollover);
    RUN_TEST(test_session_intent_latching_and_clear);
    RUN_TEST(test_session_speed_adjustment_prompt_forced_close_on_step_exit);
    RUN_TEST(test_session_motion_gating_jitter_debounce);
    RUN_TEST(test_session_multiple_speed_adjustments_net_delta);
    RUN_TEST(test_session_target_reissue_after_2x_stop_and_estop);
    RUN_TEST(test_armed_ready_speed0_remains_armed);
    RUN_TEST(test_armed_starting_speed0_remains_armed);
    RUN_TEST(test_armed_inuse_speed0_remains_armed);
    RUN_TEST(test_armed_inuse_invalidspeed_remains_armed);
    RUN_TEST(test_armed_inuse_validspeed_starts_running_once);
    RUN_TEST(test_suspended_paused_speed0_remains_suspended);
    RUN_TEST(test_suspended_starting_speed0_remains_suspended);
    RUN_TEST(test_suspended_inuse_speed0_remains_suspended);
    RUN_TEST(test_suspended_inuse_validspeed_resumes_once);
    RUN_TEST(test_normal_paused_resume_does_not_reissue_targets);
    RUN_TEST(test_continuation_resume_reissues_targets_once);
    RUN_TEST(test_csafe_timedout_prevents_start_and_resume);
    RUN_TEST(test_belt_movement_without_csafe_inuse_prevents_start);
    RUN_TEST(test_repeated_inuse_snapshots_no_repeated_transition);
    RUN_TEST(test_manual_history_survives_interval_rearm_and_negative_cases);
    RUN_TEST(test_low_speed_awaiting_interval_defers_suspend);
    RUN_TEST(test_task3_runtime_overrides_survive_2x_stop_and_estop);
    RUN_TEST(test_task3_runtime_override_does_not_leak_to_next_step);
    RUN_TEST(test_task3_freerun_resume_and_no_overwrite_of_structured_workout);
    RUN_TEST(test_task3_continuation_window_uint32_wraparound);
    RUN_TEST(test_task3_shift_prompt_clears_when_returned_to_planned);
    RUN_TEST(test_coasting_quickstart_waits_for_countdown_guard);
    RUN_TEST(test_auto_suspend_low_speed_resumes_without_leaving_inuse);
    RUN_TEST(test_prefire_reissue_limit_and_down_adjustment_blocks_reissue);
    UNITY_END();
}

#if defined(ARDUINO)
static void test_task(void*) {
    run_all_workout_session_tests();
    vTaskDelete(nullptr);
}
void setup() {
    Serial.begin(115200);
    delay(2000);
    xTaskCreatePinnedToCore(test_task, "test_ws", 24576, nullptr, 1, nullptr, 1);
}
void loop() {
    delay(1000);
}
#else
int main(int argc, char** argv) {
    run_all_workout_session_tests();
    return 0;
}
#endif
