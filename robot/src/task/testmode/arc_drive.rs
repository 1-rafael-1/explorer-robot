//! Arc drive test mode task.
//!
//! Validates arc driving with the out-and-back circle at r = 70 cm and speed 80.
//!
//! # Test Sequence
//!
//! 1. Load calibration from flash (if available)
//! 2. Count down five seconds
//! 3. Forward-left 90°, pause 10 s holding Short Brake
//! 4. Forward-left 90°, pause 10 s
//! 5. Reverse-left 90°, pause 10 s
//! 6. Reverse-left 90°, pause 10 s
//! 7. In-place Rotate Exact 180° at speed 80, pause 10 s
//! 8. Forward-right 90°, pause 10 s
//! 9. Forward-right 90°, pause 10 s
//! 10. Reverse-right 90°, pause 10 s
//! 11. Reverse-right 90°, pause 10 s
//!
//! Every arc leg is `CurveArc` at r = 70 cm with the centreline 90° arc length
//! and speed 80; the left and right blocks retrace one physical circle so one
//! 140 cm-diameter footprint carries all four markers.
//!
//! # Marker geometry
//!
//! The left block traces the circle counter-clockwise and the right block
//! retraces it clockwise after the in-place turn. The left block's pauses sit at
//! the east marker after the first forward-left leg, at north after the second,
//! back at east after the first reverse-left leg and at start after the second.
//! The pause after the 180° turn lets the operator record the right block's own
//! reference heading and start position; the right block then pauses at west
//! after its first forward-right leg, at the shared north 180° point after the
//! second, back at west after the first reverse-right leg and at start after the
//! second. The north marker is shared by both blocks.
//!
//! # Pauses and Stop
//!
//! Every leg and the 180° turn are followed by a 10 s pause with Short Brake
//! held for the whole pause, including the final leg, and no leg starts while a
//! pause is running. The pause sends `Brake` and waits in this task without
//! sending `Idle`, because `Idle` coasts and would release the latched Short
//! Brake. The countdown is refreshed in the panel-only readout leaf every second
//! while `wait_or_stop` keeps the operator's Stop cancellable during the
//! countdown, a leg, the turn or a pause.
//!
//! # Readout and logs
//!
//! The running screen and the held Result Report model live in
//! [`touch_ui::arc_drive`]; this task maps completion telemetry only. The task
//! publishes the summary before the claim completes so the finished view draws
//! its report on the first frame, and clears the readout on Stop and failure; a
//! failed leg or turn fails the claim with its reason and stays on the panel.
//! Each completed leg and turn logs an always-on INFO summary, the final outcome
//! is logged, and high-rate control detail stays behind `telemetry_logs`.

use defmt::{error, info, warn};
use embassy_executor::Spawner;
use touch_ui::{
    ArcDriveLegResult, ArcDrivePhase, ArcDriveReadout, ArcDriveStatus, ArcDriveStep, ArcDriveSummary,
    ArcDriveTurnResult,
    arc_drive::{COUNTDOWN_MS, LEG_ARC_LENGTH_CM, PAUSE_SECONDS, RADIUS_CM, SPEED, TURN_ANGLE_DEG},
};

use super::{status_label, submit};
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
            CompletionStatus, CompletionTelemetry, DriveAction, DriveCommand, DriveDirection, DriveDistanceKind,
            DriveQueueBuilder, DriveQueueCompletion, TurnDirection, send_drive_command,
            types::{DriveCalibrationPath, DriveQueueBuildError, RotationDirection, RotationMotion},
        },
        procedure::Claim,
        sensors::imu::{DmpFusionMode, set_dmp_fusion_mode},
    },
};

/// How long each pause countdown tick lasts, in milliseconds.
const PAUSE_TICK_MS: u64 = 1_000;

/// How the Arc Drive run ended.
enum ArcDriveOutcome {
    /// All eight legs, the 180° turn and every pause ran.
    Complete(ArcDriveSummary),
    /// The operator stopped during the countdown, a leg, the turn or a pause.
    Stopped,
    /// A leg or the turn failed with the reason to show the operator.
    Failed(&'static str),
}

/// Why one action or pause stopped before the run completed.
enum RunError {
    /// The operator stopped during the action or pause.
    Stopped,
    /// The action failed with the reason to show the operator.
    Failed(&'static str),
}

impl From<RunError> for ArcDriveOutcome {
    fn from(error: RunError) -> Self {
        match error {
            RunError::Stopped => Self::Stopped,
            RunError::Failed(reason) => Self::Failed(reason),
        }
    }
}

/// Spawn the arc drive test task via the controller.
///
/// The caller's claim travels with the task. Returns `false` when the spawn failed,
/// so the controller can abandon the claim rather than leave its running screen up
/// with no task behind it.
#[must_use]
pub(super) fn spawn(spawner: Spawner, claim: Claim) -> bool {
    arc_drive_test_task(claim).map_or_else(
        |_| {
            error!("arc: spawn failed");
            false
        },
        |token| {
            spawner.spawn(token);
            true
        },
    )
}

/// Arc drive test task: runs the out-and-back circle, publishes the held Result
/// Report on success, and reports the claim's terminal outcome.
#[embassy_executor::task]
async fn arc_drive_test_task(claim: Claim) {
    // A new run never shows the previous run's numbers.
    drive_test_readout::clear().await;

    match run_arc_drive_test(&claim).await {
        ArcDriveOutcome::Complete(summary) => {
            // Publish the summary before completing so the finished view has its
            // report on the very first draw. The readout leaf survives for the
            // held Result Report and is cleared when the next run starts.
            drive_test_readout::publish_summary(DriveTestSummary::ArcDrive(summary)).await;
            log_outcome(&summary);
            claim.complete("Arc drive complete").await;
        }
        ArcDriveOutcome::Stopped => {
            // An operator Stop ends the run with no Result Report, so nothing of
            // this run may linger on the panel.
            drive_test_readout::clear().await;
            info!("arc: outcome=stopped");
            claim.finish().await;
        }
        ArcDriveOutcome::Failed(reason) => {
            drive_test_readout::clear().await;
            info!("arc: outcome=failed reason={=str}", reason);
            claim.fail(reason).await;
        }
    }
}

/// Run Arc Drive, returning its outcome.
async fn run_arc_drive_test(claim: &Claim) -> ArcDriveOutcome {
    if !calibration::is_initialized().await {
        raise_event(Events::Initialize).await;
    }

    // Force 6-axis fusion (gyro + accel).
    info!("arc: setting IMU DMP fusion mode to Axis6");
    set_dmp_fusion_mode(DmpFusionMode::Axis6);

    enter_phase(claim, ArcDrivePhase::Countdown).await;
    if claim.wait_or_stop(COUNTDOWN_MS).await {
        return ArcDriveOutcome::Stopped;
    }

    let mut summary = ArcDriveSummary::empty();
    for leg in 1..=4 {
        let result = match run_leg(claim, leg).await {
            Ok(result) => result,
            Err(error) => return error.into(),
        };
        summary = summary.with_leg(usize::from(leg - 1), result);
        if let Err(error) = pause_after(claim, ArcDriveStep::Leg { leg }).await {
            return error.into();
        }
    }

    let turn = match run_turn(claim).await {
        Ok(result) => result,
        Err(error) => return error.into(),
    };
    summary = summary.with_turn(turn);
    if let Err(error) = pause_after(claim, ArcDriveStep::Turn).await {
        return error.into();
    }

    for leg in 5..=8 {
        let result = match run_leg(claim, leg).await {
            Ok(result) => result,
            Err(error) => return error.into(),
        };
        summary = summary.with_leg(usize::from(leg - 1), result);
        if let Err(error) = pause_after(claim, ArcDriveStep::Leg { leg }).await {
            return error.into();
        }
    }

    ArcDriveOutcome::Complete(summary)
}

/// Run one 90° arc leg and its always-on summary log.
async fn run_leg(claim: &Claim, leg: u8) -> Result<ArcDriveLegResult, RunError> {
    if claim.is_stop_requested() {
        return Err(RunError::Stopped);
    }
    enter_phase(claim, ArcDrivePhase::leg(leg)).await;

    let completion = match submit(build_leg_queue(leg)).await {
        Ok(completion) => completion,
        Err(reason) => return Err(RunError::Failed(reason)),
    };
    let result = report_leg(leg, &completion);
    match completion.status {
        CompletionStatus::Success => {}
        CompletionStatus::Cancelled => return Err(RunError::Stopped),
        CompletionStatus::Failed(reason) => return Err(RunError::Failed(reason)),
    }
    if claim.is_stop_requested() {
        return Err(RunError::Stopped);
    }

    Ok(result)
}

/// Run the in-place 180° Rotate Exact and its always-on summary log.
async fn run_turn(claim: &Claim) -> Result<ArcDriveTurnResult, RunError> {
    if claim.is_stop_requested() {
        return Err(RunError::Stopped);
    }
    enter_phase(claim, ArcDrivePhase::turn()).await;

    let completion = match submit(build_turn_queue()).await {
        Ok(completion) => completion,
        Err(reason) => return Err(RunError::Failed(reason)),
    };
    let result = report_turn(&completion);
    match completion.status {
        CompletionStatus::Success => {}
        CompletionStatus::Cancelled => return Err(RunError::Stopped),
        CompletionStatus::Failed(reason) => return Err(RunError::Failed(reason)),
    }
    if claim.is_stop_requested() {
        return Err(RunError::Stopped);
    }

    Ok(result)
}

/// Hold Short Brake for a 10 s marker pause after `after`.
///
/// The `Brake` action latches Short Brake; the task waits out the pause itself
/// and publishes the remaining whole seconds to the live readout every second,
/// keeping `wait_or_stop` selected so Stop cancels the pause. No `Idle` is sent,
/// because it coasts and would release the brake.
async fn pause_after(claim: &Claim, after: ArcDriveStep) -> Result<(), RunError> {
    if claim.is_stop_requested() {
        return Err(RunError::Stopped);
    }
    send_drive_command(DriveCommand::Drive(DriveAction::Brake)).await;

    let mut remaining = PAUSE_SECONDS;
    enter_phase(claim, ArcDrivePhase::pause(after, remaining)).await;
    while remaining > 0 {
        if claim.wait_or_stop(PAUSE_TICK_MS).await {
            return Err(RunError::Stopped);
        }
        remaining -= 1;
        if remaining > 0 {
            let phase = ArcDrivePhase::pause(after, remaining);
            drive_test_readout::publish_live(DriveTestReadout::ArcDrive(ArcDriveReadout::with_phase(phase))).await;
        }
    }
    Ok(())
}

/// Publish a phase to Activity, the live readout leaf and the optional telemetry
/// log.
async fn enter_phase(claim: &Claim, phase: ArcDrivePhase) {
    claim.phase(phase.label(), Some(phase.progress_percent())).await;
    drive_test_readout::publish_live(DriveTestReadout::ArcDrive(ArcDriveReadout::with_phase(phase))).await;
    #[cfg(feature = "telemetry_logs")]
    info!(
        "arc: phase={=str} percent={=u8} remaining_s={=?}",
        phase.label(),
        phase.progress_percent(),
        phase.remaining_secs()
    );
}

/// The travel direction and inner turn side of arc leg `leg`.
const fn leg_command(leg: u8) -> (DriveDirection, TurnDirection) {
    match leg {
        3 | 4 => (DriveDirection::Reverse, TurnDirection::Left),
        5 | 6 => (DriveDirection::Forward, TurnDirection::Right),
        7 | 8 => (DriveDirection::Reverse, TurnDirection::Right),
        // Legs 1 and 2 are forward-left; the fallback keeps an invalid leg safe.
        _ => (DriveDirection::Forward, TurnDirection::Left),
    }
}

/// Build one arc leg's queue: the arc drive alone, so its telemetry is the
/// queue's last step.
fn build_leg_queue(leg: u8) -> Result<DriveQueueBuilder, DriveQueueBuildError> {
    let (direction, turn_direction) = leg_command(leg);
    let mut queue = DriveQueueBuilder::new();
    queue.push_abort_on_fail(DriveCommand::Drive(DriveAction::DriveDistance {
        kind: DriveDistanceKind::CurveArc {
            radius_cm: RADIUS_CM,
            arc_length_cm: LEG_ARC_LENGTH_CM,
            direction: turn_direction,
        },
        direction,
        speed: SPEED,
        calibration: DriveCalibrationPath::Trimmed,
    }))?;
    Ok(queue)
}

/// Build the in-place 180° turn queue: the rotation alone, so its telemetry is
/// the queue's last step.
fn build_turn_queue() -> Result<DriveQueueBuilder, DriveQueueBuildError> {
    let mut queue = DriveQueueBuilder::new();
    queue.push_abort_on_fail(DriveCommand::Drive(DriveAction::RotateExact {
        degrees: TURN_ANGLE_DEG,
        direction: RotationDirection::CounterClockwise,
        motion: RotationMotion::Stationary { speed: SPEED },
    }))?;
    Ok(queue)
}

/// Map one leg's completion telemetry into the neutral panel leg result.
///
/// Missing telemetry leaves the fields unknown so the panel renders its
/// placeholder rather than zero.
const fn leg_result(completion: &DriveQueueCompletion) -> ArcDriveLegResult {
    let mut leg = ArcDriveLegResult::empty();
    let Some(step) = completion.last_step_completion.as_ref() else {
        return leg;
    };
    leg.status = Some(map_status(&step.status));
    if let CompletionTelemetry::DriveDistance {
        achieved_left_revs,
        achieved_right_revs,
        reference_yaw_deg,
        final_yaw_deg,
        ..
    } = step.telemetry
    {
        leg.achieved_left_revs = Some(achieved_left_revs);
        leg.achieved_right_revs = Some(achieved_right_revs);
        leg.reference_yaw_deg = reference_yaw_deg;
        leg.final_yaw_deg = final_yaw_deg;
    }
    leg
}

/// Map the in-place turn's completion telemetry into the neutral panel turn
/// result.
const fn turn_result(completion: &DriveQueueCompletion) -> ArcDriveTurnResult {
    let mut turn = ArcDriveTurnResult::empty();
    let Some(step) = completion.last_step_completion.as_ref() else {
        return turn;
    };
    turn.status = Some(map_status(&step.status));
    if let CompletionTelemetry::RotateExact {
        start_yaw_deg,
        final_yaw_deg,
        angle_error_deg,
        achieved_left_revs,
        achieved_right_revs,
        ..
    } = step.telemetry
    {
        turn.start_yaw_deg = start_yaw_deg;
        turn.final_yaw_deg = Some(final_yaw_deg);
        turn.angle_error_deg = Some(angle_error_deg);
        turn.achieved_left_revs = achieved_left_revs;
        turn.achieved_right_revs = achieved_right_revs;
    }
    turn
}

/// Map a drive completion status into the neutral panel status.
const fn map_status(status: &CompletionStatus) -> ArcDriveStatus {
    match status {
        CompletionStatus::Success => ArcDriveStatus::Success,
        CompletionStatus::Cancelled => ArcDriveStatus::Cancelled,
        CompletionStatus::Failed(_) => ArcDriveStatus::Failed,
    }
}

/// Log one leg's always-on INFO summary and return the mapped leg result.
///
/// The summary carries the leg tag, completion status, derived heading error,
/// centreline revs, raw left/right revolutions and duration.
fn report_leg(leg: u8, completion: &DriveQueueCompletion) -> ArcDriveLegResult {
    let result = leg_result(completion);
    let status = completion
        .last_step_completion
        .as_ref()
        .map_or("No telemetry", |step| status_label(&step.status));
    let duration_ms = completion.last_step_completion.as_ref().and_then(|step| {
        if let CompletionTelemetry::DriveDistance { duration_ms, .. } = step.telemetry {
            Some(duration_ms)
        } else {
            None
        }
    });
    let step = ArcDriveStep::Leg { leg };
    let heading_deg = step
        .commanded_delta_deg()
        .and_then(|commanded| result.heading_error_deg(commanded));
    info!(
        "arc: leg={=u8} tag={=str} status={=str} heading_deg={=?} revs={=?} duration_ms={=?} left_revs={=?} right_revs={=?}",
        leg,
        step.tag(),
        status,
        heading_deg,
        result.revs(),
        duration_ms,
        result.achieved_left_revs,
        result.achieved_right_revs
    );
    if let Some(step_completion) = completion.last_step_completion.as_ref()
        && let CompletionStatus::Failed(reason) = step_completion.status
    {
        warn!("arc: leg failed: {=str}", reason);
    }
    result
}

/// Log the in-place turn's always-on INFO summary and return the mapped turn
/// result.
fn report_turn(completion: &DriveQueueCompletion) -> ArcDriveTurnResult {
    let result = turn_result(completion);
    let status = completion
        .last_step_completion
        .as_ref()
        .map_or("No telemetry", |step| status_label(&step.status));
    let duration_ms = completion.last_step_completion.as_ref().and_then(|step| {
        if let CompletionTelemetry::RotateExact { duration_ms, .. } = step.telemetry {
            Some(duration_ms)
        } else {
            None
        }
    });
    info!(
        "arc: turn=180 tag={=str} status={=str} heading_deg={=?} revs={=?} duration_ms={=?} left_revs={=?} right_revs={=?}",
        ArcDriveStep::Turn.tag(),
        status,
        result.heading_error_deg(),
        result.revs(),
        duration_ms,
        result.achieved_left_revs,
        result.achieved_right_revs
    );
    if let Some(step_completion) = completion.last_step_completion.as_ref()
        && let CompletionStatus::Failed(reason) = step_completion.status
    {
        warn!("arc: turn failed: {=str}", reason);
    }
    result
}

/// Log the final test outcome and the summary values on success.
fn log_outcome(summary: &ArcDriveSummary) {
    info!(
        "arc: outcome=complete radius_cm={=f32} speed={=u8} final_yaw_deg={=?} turn_heading_deg={=?} turn_revs={=?} status={=str}",
        RADIUS_CM,
        SPEED,
        summary.final_cumulative_yaw_deg(),
        summary.turn_heading_error_deg(),
        summary.turn_revs(),
        summary.overall_status().map_or("--", ArcDriveStatus::label)
    );
}
