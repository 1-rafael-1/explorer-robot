//! Turns test mode task.
//!
//! Validates in-place rotation accuracy with four 90° left turns and four 90°
//! right turns at speed 80.
//!
//! # Test Sequence
//!
//! 1. Load calibration from flash (if available)
//! 2. Count down five seconds
//! 3. Four separate 90° left (counter-clockwise) turns at speed 80, each followed
//!    by a Brake plus 500 ms Idle settle
//! 4. Pause five seconds
//! 5. Four separate 90° right (clockwise) turns at speed 80, each followed by the
//!    same Brake plus 500 ms Idle settle
//! 6. Settle for one second
//!
//! Each 90° turn is its own queue, so its completion telemetry is the queue's
//! last step, and the settle is a separate queue, so Stop can cancel it. The
//! running screen follows the current 90° step and progress from the panel-only
//! readout leaf. On success the task maps all eight turns into the neutral
//! [`touch_ui::TurnsTestSummary`] and publishes it before completing; the Result
//! Report then holds until Back, like the Basic Motor Test and Straight Drive. A
//! failed turn fails the claim with its reason, which stays on the panel. Each
//! completed turn logs an always-on INFO summary, the final outcome is logged,
//! and test phase transitions stay behind `telemetry_logs`.

use defmt::{error, info, warn};
use embassy_executor::Spawner;
use touch_ui::{
    TurnsTestPhase, TurnsTestReadout, TurnsTestStatus, TurnsTestStepResult, TurnsTestSummary,
    turns_test::TURNS_PER_BLOCK,
};

use super::submit;
use crate::{
    system::{
        event::{Events, raise_event},
        state::{
            calibration,
            drive_test_readout::{self, DriveTestReadout, DriveTestSummary},
        },
    },
    task::{
        drive::{
            CompletionStatus, CompletionTelemetry, DriveAction, DriveCommand, DriveQueueBuilder, DriveQueueCompletion,
            types::{DriveQueueBuildError, RotationDirection, RotationMotion},
        },
        procedure::Claim,
        sensors::imu::{DmpFusionMode, set_dmp_fusion_mode},
    },
};

/// The angle every turn turns, in degrees.
const TARGET_DEG: f32 = 90.0;

/// Speed every turn commands (0-100).
const TURN_SPEED: u8 = 80;

/// Countdown before the first turn, in milliseconds.
const COUNTDOWN_MS: u64 = 5_000;

/// Settle time after each turn's brake, in milliseconds.
const SETTLE_MS: u64 = 500;

/// Pause between the left and right blocks, in milliseconds.
const PAUSE_MS: u64 = 5_000;

/// Final settle after the last turn, in milliseconds.
const FINAL_SETTLE_MS: u64 = 1_000;

/// How the Turns Test run ended.
enum TurnsTestOutcome {
    /// All eight turns, their settles, the pause and the final settle ran.
    Complete(TurnsTestSummary),
    /// The operator stopped during the countdown, a turn, a settle or the pause.
    Stopped,
    /// A turn or settle failed with the reason to show the operator.
    Failed(&'static str),
}

/// Spawn the turns test task via the controller.
///
/// The caller's claim travels with the task. Returns `false` when the spawn failed,
/// so the controller can abandon the claim rather than leave its running screen up
/// with no task behind it.
#[must_use]
pub(super) fn spawn(spawner: Spawner, claim: Claim) -> bool {
    turns_test_task(claim).map_or_else(
        |_| {
            error!("turns: spawn failed");
            false
        },
        |token| {
            spawner.spawn(token);
            true
        },
    )
}

/// Turns test task: runs the eight turns, publishes the held Result Report on
/// success, and reports the claim's terminal outcome.
#[embassy_executor::task]
async fn turns_test_task(claim: Claim) {
    // A new run never shows the previous run's numbers.
    drive_test_readout::clear().await;

    match run_turns_test(&claim).await {
        TurnsTestOutcome::Complete(summary) => {
            // Publish the summary before completing so the finished view has its
            // report on the very first draw. The readout leaf survives for the
            // held Result Report and is cleared when the next run starts.
            drive_test_readout::publish_summary(DriveTestSummary::TurnsTest(summary)).await;
            log_outcome(&summary);
            claim.complete("Turns complete").await;
        }
        TurnsTestOutcome::Stopped => {
            // An operator Stop ends the run with no Result Report, so nothing of
            // this run may linger on the panel.
            drive_test_readout::clear().await;
            info!("turns: outcome=stopped");
            claim.finish().await;
        }
        TurnsTestOutcome::Failed(reason) => {
            drive_test_readout::clear().await;
            info!("turns: outcome=failed reason={=str}", reason);
            claim.fail(reason).await;
        }
    }
}

/// Run the turns test, returning its outcome.
async fn run_turns_test(claim: &Claim) -> TurnsTestOutcome {
    if !calibration::is_initialized().await {
        raise_event(Events::Initialize).await;
    }

    // Force 6-axis fusion (gyro + accel) to avoid magnetometer yaw issues.
    info!("turns: setting IMU DMP fusion mode to Axis6");
    set_dmp_fusion_mode(DmpFusionMode::Axis6);

    enter_phase(claim, TurnsTestPhase::Countdown).await;
    if claim.wait_or_stop(COUNTDOWN_MS).await {
        return TurnsTestOutcome::Stopped;
    }

    let mut summary = TurnsTestSummary::empty();
    for index in 0..TURNS_PER_BLOCK {
        let step = index + 1;
        let result = match run_turn(claim, RotationDirection::CounterClockwise, step).await {
            Ok(result) => result,
            Err(outcome) => return outcome,
        };
        summary = summary.with_left_step(usize::from(index), result);
    }

    enter_phase(claim, TurnsTestPhase::Pause).await;
    if claim.wait_or_stop(PAUSE_MS).await {
        return TurnsTestOutcome::Stopped;
    }

    for index in 0..TURNS_PER_BLOCK {
        let step = TURNS_PER_BLOCK + index + 1;
        let result = match run_turn(claim, RotationDirection::Clockwise, step).await {
            Ok(result) => result,
            Err(outcome) => return outcome,
        };
        summary = summary.with_right_step(usize::from(index), result);
    }

    enter_phase(claim, TurnsTestPhase::FinalSettle).await;
    if claim.wait_or_stop(FINAL_SETTLE_MS).await {
        return TurnsTestOutcome::Stopped;
    }
    TurnsTestOutcome::Complete(summary)
}

/// Run one 90° turn and its brake/settle queue.
///
/// The turn is its own queue so its completion carries that turn's telemetry;
/// the settle is a separate queue so Stop can cancel it. A failed or cancelled
/// completion returns the matching outcome instead of running the settle.
async fn run_turn(
    claim: &Claim,
    direction: RotationDirection,
    step: u8,
) -> Result<TurnsTestStepResult, TurnsTestOutcome> {
    if claim.is_stop_requested() {
        return Err(TurnsTestOutcome::Stopped);
    }
    enter_phase(claim, TurnsTestPhase::turn(step)).await;

    let completion = match submit(build_turn_queue(direction)).await {
        Ok(completion) => completion,
        Err(reason) => return Err(TurnsTestOutcome::Failed(reason)),
    };
    let result = report_turn(step, &completion);
    match completion.status {
        CompletionStatus::Success => {}
        CompletionStatus::Cancelled => return Err(TurnsTestOutcome::Stopped),
        CompletionStatus::Failed(reason) => return Err(TurnsTestOutcome::Failed(reason)),
    }
    if claim.is_stop_requested() {
        return Err(TurnsTestOutcome::Stopped);
    }

    enter_phase(claim, TurnsTestPhase::settle(step)).await;
    let settle = match submit(build_settle()).await {
        Ok(completion) => completion,
        Err(reason) => return Err(TurnsTestOutcome::Failed(reason)),
    };
    match settle.status {
        CompletionStatus::Success => {}
        CompletionStatus::Cancelled => return Err(TurnsTestOutcome::Stopped),
        CompletionStatus::Failed(reason) => return Err(TurnsTestOutcome::Failed(reason)),
    }
    if claim.is_stop_requested() {
        return Err(TurnsTestOutcome::Stopped);
    }

    Ok(result)
}

/// Publish a phase to Activity, the live readout leaf and the optional telemetry
/// log.
async fn enter_phase(claim: &Claim, phase: TurnsTestPhase) {
    claim.phase(phase.label(), Some(phase.progress_percent())).await;
    drive_test_readout::publish_live(DriveTestReadout::TurnsTest(TurnsTestReadout::with_phase(phase))).await;
    #[cfg(feature = "telemetry_logs")]
    info!(
        "turns: phase={=str} percent={=u8}",
        phase.label(),
        phase.progress_percent()
    );
}

/// Build one turn's queue: the 90° rotation alone, so its telemetry is the
/// queue's last step.
fn build_turn_queue(direction: RotationDirection) -> Result<DriveQueueBuilder, DriveQueueBuildError> {
    let mut queue = DriveQueueBuilder::new();
    queue.push_abort_on_fail(DriveCommand::Drive(DriveAction::RotateExact {
        degrees: TARGET_DEG,
        direction,
        motion: RotationMotion::Stationary { speed: TURN_SPEED },
    }))?;
    Ok(queue)
}

/// Build the settle queue: brake, then idle for the settle time.
fn build_settle() -> Result<DriveQueueBuilder, DriveQueueBuildError> {
    let mut queue = DriveQueueBuilder::new();
    queue.push_abort_on_fail(DriveCommand::Drive(DriveAction::Brake))?;
    queue.push_abort_on_fail(DriveCommand::Drive(DriveAction::Idle { duration_ms: SETTLE_MS }))?;
    Ok(queue)
}

/// Map one turn's completion telemetry into the neutral panel step result.
///
/// Missing telemetry leaves the fields unknown so the log line renders its
/// placeholder rather than zero.
const fn turn_step_result(completion: &DriveQueueCompletion) -> TurnsTestStepResult {
    let mut step = TurnsTestStepResult {
        target_deg: Some(TARGET_DEG),
        ..TurnsTestStepResult::empty()
    };
    let Some(step_completion) = completion.last_step_completion.as_ref() else {
        return step;
    };
    step.status = Some(match step_completion.status {
        CompletionStatus::Success => TurnsTestStatus::Success,
        CompletionStatus::Cancelled => TurnsTestStatus::Cancelled,
        CompletionStatus::Failed(_) => TurnsTestStatus::Failed,
    });
    if let CompletionTelemetry::RotateExact {
        start_yaw_deg,
        final_yaw_deg,
        angle_error_deg,
        duration_ms,
        ..
    } = step_completion.telemetry
    {
        step.error_deg = Some(angle_error_deg);
        step.start_yaw_deg = start_yaw_deg;
        step.final_yaw_deg = Some(final_yaw_deg);
        step.duration_ms = Some(duration_ms);
    }
    step
}

/// Log one turn's always-on INFO summary and return the mapped step result.
///
/// The summary carries target, achieved, signed error, duration and status in
/// the neutral log line, plus the turn's anchored start and final yaw. The
/// encoder travel and high-rate control detail stay behind `telemetry_logs`.
fn report_turn(step_index: u8, completion: &DriveQueueCompletion) -> TurnsTestStepResult {
    let result = turn_step_result(completion);
    let summary = result.log_line();
    info!(
        "turns: step={=u8} start_yaw={=?} final_yaw={=?} {=str}",
        step_index,
        result.start_yaw_deg,
        result.final_yaw_deg,
        summary.as_str()
    );
    #[cfg(feature = "telemetry_logs")]
    {
        let (left_counts, right_counts, left_revs, right_revs) =
            completion
                .last_step_completion
                .as_ref()
                .map_or((None, None, None, None), |step| {
                    if let CompletionTelemetry::RotateExact {
                        achieved_left_counts,
                        achieved_right_counts,
                        achieved_left_revs,
                        achieved_right_revs,
                        ..
                    } = step.telemetry
                    {
                        (
                            Some(achieved_left_counts),
                            Some(achieved_right_counts),
                            Some(achieved_left_revs),
                            Some(achieved_right_revs),
                        )
                    } else {
                        (None, None, None, None)
                    }
                });
        info!(
            "turns: step={=u8} left_counts={=?} right_counts={=?} left_revs={=?} right_revs={=?}",
            step_index, left_counts, right_counts, left_revs, right_revs
        );
    }
    if let Some(step_completion) = completion.last_step_completion.as_ref()
        && let CompletionStatus::Failed(reason) = step_completion.status
    {
        warn!("turns: step failed: {=str}", reason);
    }
    result
}

/// Log the final test outcome and the summary values on success.
fn log_outcome(summary: &TurnsTestSummary) {
    info!(
        "turns: outcome=complete target_deg={=f32} left_sum_deg={=?} right_sum_deg={=?} final_heading_deg={=?}",
        TARGET_DEG,
        summary.left_sum_deg(),
        summary.right_sum_deg(),
        summary.final_heading_deg()
    );
}
