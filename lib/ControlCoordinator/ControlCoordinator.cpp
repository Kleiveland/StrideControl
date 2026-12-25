#include "ControlCoordinator.h"
#include "../DiagnosticsLog/DiagnosticsLog.h"

namespace stridecontrol {

void ControlCoordinator::tick(
    WorkoutSession& session,
    WorkoutDispatcher& dispatcher,
    IWorkoutTargetSink& sink,
    const ApplicationSnapshot& snapshot,
    uint32_t nowMs
) {
    // Track whether the physical treadmill was left in PAUSED (0x06) before starting IN_USE.
    // On T610, starting from READY emits STARTING (0x08) and natively starts at 1.0 km/h, 0.0%.
    // Starting from PAUSED (e.g. 1x Stop + tablet finalize) skips STARTING and retains old targets.
    const bool csafeValid = snapshot.csafe.initialized &&
                            snapshot.csafe.online &&
                            snapshot.csafe.machineStateFresh &&
                            snapshot.csafe.qualifiedState != CsafeMachineState::Unknown;
    if (csafeValid) {
        if (snapshot.csafe.qualifiedState == CsafeMachineState::Paused) {
            startedFromPaused_ = true;
        } else if (snapshot.csafe.qualifiedState == CsafeMachineState::Ready ||
                   snapshot.csafe.qualifiedState == CsafeMachineState::Starting) {
            startedFromPaused_ = false;
        }
    }

    // 1. Advance session state against latest physical/telemetry snapshot
    session.update(snapshot, nowMs);

    // 2. Safe defaults on fresh session start (only when unset)
    const WorkoutSessionSnapshot sessionSnap = session.getSnapshot();
    if (sessionSnap.freshSessionStarted) {
        lastFreshStartWasFromPaused_ = startedFromPaused_;
        TargetContext ctx;
        ctx.origin = TargetOrigin::WorkoutGenerated;
        ctx.sessionGeneration = sessionSnap.sessionGeneration;
        ctx.stepIndex = sessionSnap.currentStepIndex;
        ctx.timestampMs = nowMs;

        if (sessionSnap.workoutId == WorkoutSession::kFreeRunWorkoutId) {
            if (startedFromPaused_) {
                // Manual mode started from PAUSED (e.g. 1x Stop + tablet finalize): reset to safe defaults when unset
                const StagedTargets staged = dispatcher.getStagedTargets();
                if (!staged.pendingIncline) {
                    dispatcher.stageInclineTarget(0.0f, ctx);
                    DiagnosticsLog::instance().addEntryf(
                        "[FreshStart] Manual mode (from PAUSED): incline unset -> staged default incline=0.0%%");
                }
                if (!staged.pendingSpeed) {
                    dispatcher.stageSpeedTarget(1.0f, ctx);
                    DiagnosticsLog::instance().addEntryf(
                        "[FreshStart] Manual mode (from PAUSED): speed unset -> staged default speed=1.0 km/h");
                }
                startedFromPaused_ = false;
            } else {
                DiagnosticsLog::instance().addEntryf(
                    "[FreshStart] Manual mode (from READY/STARTING): skipping default 0.0%%/1.0 km/h");
            }
        } else {
            // Interval mode, fresh start only, Warmup step specifically:
            // From READY/STARTING, T610 natively starts at 1.0 km/h and 0.0% - do NOT inject
            // redundant default commands that collide with the 3-2-1 startup buzzer.
            // From PAUSED, T610 retains old targets, so stage safe defaults for unset axes.
            if (startedFromPaused_) {
                const StagedTargets staged = dispatcher.getStagedTargets();
                if (!sessionSnap.currentStep.setIncline && !staged.pendingIncline) {
                    dispatcher.stageInclineTarget(0.0f, ctx);
                    DiagnosticsLog::instance().addEntryf(
                        "[FreshStart] Interval mode (from PAUSED): Warmup incline unset -> staged default incline=0.0%%");
                }
                if ((!sessionSnap.hasSpeedTarget || sessionSnap.currentStep.targetSpeedKmh < 0.5f) && !staged.pendingSpeed) {
                    dispatcher.stageSpeedTarget(1.0f, ctx);
                    DiagnosticsLog::instance().addEntryf(
                        "[FreshStart] Interval mode (from PAUSED): Warmup speed unset -> staged default speed=1.0 km/h");
                }
                startedFromPaused_ = false;
            } else {
                DiagnosticsLog::instance().addEntryf(
                    "[FreshStart] Interval mode (from READY/STARTING): skipping unset Warmup defaults");
            }
        }
    }

    // 3. Ingest domain command intent and dispatch/reconcile with target sink
    dispatcher.update(session, sink, nowMs);
}

const char* ControlCoordinator::version() {
    return "ControlCoordinator/1.0.0";
}

} // namespace stridecontrol

