//! Straight drive test mode task.
//!
//! Validates encoder-based straight-line distance driving.
//!
//! # Test Sequence
//!
//! 1. Load calibration from flash (if available)
//! 2. Wait five seconds
//! 3. Drive forward 150 cm at speed 80, brake, settle 500 ms
//! 4. Drive in reverse 150 cm at speed 80, brake, settle 500 ms, coast
//!
//! Each direction is its own queue, so the running screen's phase and progress
//! follow the test and each leg's completion telemetry is reported
//! independently. The settle is a separate queue, so the operator's Stop
//! cancels the countdown, a leg or a settle without raising a completion event.
//!
//! The panel-only live readout names the current phase and progress. On success
//! the task maps both legs' completion telemetry into the neutral
//! [`touch_ui::StraightDriveSummary`] and publishes it in the panel-only
//! `drive_test_readout` leaf before completing; the Result Report then holds
//! until Back, like the Basic Motor Test. A failed leg fails the claim with its
//! reason, which stays on the panel. Each completed leg logs an always-on INFO
//! summary, the final outcome is logged, and high-rate detail stays behind
//! `telemetry_logs`.

use defmt::{error, info, warn};
use embassy_executor::Spawner;
use touch_ui::{StraightDriveLegResult, StraightDrivePhase, StraightDriveReadout, StraightDriveSummary};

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
            DriveQueueBuilder, DriveQueueCompletion, send_drive_command,
            types::{DriveQueueBuildError, SPROCKET_CIRCUMFERENCE_CM},
        },
        procedure::Claim,
        sensors::imu::{DmpFusionMode, set_dmp_fusion_mode},
    },
};

/// Distance each leg drives, in centimetres.
const LEG_DISTANCE_CM: f32 = 150.0;

/// Speed each leg drives at (0-100).
const LEG_SPEED: u8 = 80;

/// Countdown before the first leg, in milliseconds.
const COUNTDOWN_MS: u64 = 5_000;

/// Settle time after a brake, in milliseconds.
const SETTLE_MS: u64 = 500;

/// How the Straight Drive run ended.
enum StraightDriveOutcome {
    /// Both legs and their settles ran, and the final coast was sent.
    Complete(StraightDriveSummary),
    /// The operator stopped during the countdown, a leg or a settle.
    Stopped,
    /// A leg or settle failed with the reason to show the operator.
    Failed(&'static str),
}

/// Spawn the straight drive test task via the controller.
///
/// The caller's claim travels with the task. Returns `false` when the spawn failed,
/// so the controller can abandon the claim rather than leave its running screen up
/// with no task behind it.
#[must_use]
pub(super) fn spawn(spawner: Spawner, claim: Claim) -> bool {
    straight_drive_test_task(claim).map_or_else(
        |_| {
            error!("straight: spawn failed");
            false
        },
        |token| {
            spawner.spawn(token);
            true
        },
    )
}

/// Straight drive test task: runs both legs, publishes the held Result Report
/// on success, and reports the claim's terminal outcome.
#[embassy_executor::task]
async fn straight_drive_test_task(claim: Claim) {
    // A new run never shows the previous run's numbers.
    drive_test_readout::clear().await;

    match run_straight_drive_test(&claim).await {
        StraightDriveOutcome::Complete(summary) => {
            // Publish the summary before completing so the finished view has its
            // report on the very first draw. The readout leaf survives for the
            // held Result Report and is cleared when the next run starts.
            drive_test_readout::publish_summary(DriveTestSummary::StraightDrive(summary)).await;
            log_outcome(&summary);
            claim.complete("Straight drive complete").await;
        }
        StraightDriveOutcome::Stopped => {
            // An operator Stop ends the run with no Result Report, so nothing of
            // this run may linger on the panel.
            drive_test_readout::clear().await;
            info!("straight: outcome=stopped");
            claim.finish().await;
        }
        StraightDriveOutcome::Failed(reason) => {
            drive_test_readout::clear().await;
            info!("straight: outcome=failed reason={=str}", reason);
            claim.fail(reason).await;
        }
    }
}

/// Run Straight Drive, returning its outcome.
async fn run_straight_drive_test(claim: &Claim) -> StraightDriveOutcome {
    if !calibration::is_initialized().await {
        raise_event(Events::Initialize).await;
    }

    // Force 6-axis fusion (gyro + accel).
    info!("straight: setting IMU DMP fusion mode to Axis6");
    set_dmp_fusion_mode(DmpFusionMode::Axis6);

    enter_phase(claim, StraightDrivePhase::Countdown).await;
    if claim.wait_or_stop(COUNTDOWN_MS).await {
        return StraightDriveOutcome::Stopped;
    }

    let forward = match run_leg(
        claim,
        DriveDirection::Forward,
        StraightDrivePhase::Forward,
        StraightDrivePhase::SettleForward,
    )
    .await
    {
        Ok(leg) => leg,
        Err(outcome) => return outcome,
    };
    let reverse = match run_leg(
        claim,
        DriveDirection::Reverse,
        StraightDrivePhase::Reverse,
        StraightDrivePhase::SettleReverse,
    )
    .await
    {
        Ok(leg) => leg,
        Err(outcome) => return outcome,
    };
    let summary = StraightDriveSummary::empty()
        .with_forward(forward)
        .with_reverse(reverse);

    enter_phase(claim, StraightDrivePhase::Coast).await;
    send_drive_command(DriveCommand::Drive(DriveAction::Coast)).await;
    if claim.is_stop_requested() {
        return StraightDriveOutcome::Stopped;
    }
    StraightDriveOutcome::Complete(summary)
}

/// Run one direction's leg and its brake/settle queue.
///
/// Each leg is its own queue so its completion carries that leg's telemetry; the
/// settle is a separate queue so Stop can cancel it. A failed or cancelled
/// completion returns the matching outcome instead of running the settle.
async fn run_leg(
    claim: &Claim,
    direction: DriveDirection,
    leg_phase: StraightDrivePhase,
    settle_phase: StraightDrivePhase,
) -> Result<StraightDriveLegResult, StraightDriveOutcome> {
    if claim.is_stop_requested() {
        return Err(StraightDriveOutcome::Stopped);
    }
    enter_phase(claim, leg_phase).await;

    let completion = match submit(build_leg(direction)).await {
        Ok(completion) => completion,
        Err(reason) => return Err(StraightDriveOutcome::Failed(reason)),
    };
    let leg = report_leg(direction, &completion);
    match completion.status {
        CompletionStatus::Success => {}
        CompletionStatus::Cancelled => return Err(StraightDriveOutcome::Stopped),
        CompletionStatus::Failed(reason) => return Err(StraightDriveOutcome::Failed(reason)),
    }
    if claim.is_stop_requested() {
        return Err(StraightDriveOutcome::Stopped);
    }

    enter_phase(claim, settle_phase).await;
    let settle = match submit(build_settle()).await {
        Ok(completion) => completion,
        Err(reason) => return Err(StraightDriveOutcome::Failed(reason)),
    };
    match settle.status {
        CompletionStatus::Success => {}
        CompletionStatus::Cancelled => return Err(StraightDriveOutcome::Stopped),
        CompletionStatus::Failed(reason) => return Err(StraightDriveOutcome::Failed(reason)),
    }
    if claim.is_stop_requested() {
        return Err(StraightDriveOutcome::Stopped);
    }

    Ok(leg)
}

/// Publish a phase to Activity, the live readout leaf and the optional telemetry
/// log.
async fn enter_phase(claim: &Claim, phase: StraightDrivePhase) {
    claim.phase(phase.label(), Some(phase.progress_percent())).await;
    drive_test_readout::publish_live(DriveTestReadout::StraightDrive(StraightDriveReadout::with_phase(phase))).await;
    #[cfg(feature = "telemetry_logs")]
    info!(
        "straight: phase={=str} percent={=u8}",
        phase.label(),
        phase.progress_percent()
    );
}

/// Build one leg's queue: the straight drive alone, so its telemetry is the
/// queue's last step.
fn build_leg(direction: DriveDirection) -> Result<DriveQueueBuilder, DriveQueueBuildError> {
    let mut queue = DriveQueueBuilder::new();
    queue.push_abort_on_fail(DriveCommand::Drive(DriveAction::DriveDistance {
        kind: DriveDistanceKind::Straight {
            distance_cm: LEG_DISTANCE_CM,
        },
        direction,
        speed: LEG_SPEED,
        motor_only: false,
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

/// Map one leg's completion telemetry into the neutral panel leg result.
///
/// Achieved track distances come from the controller's achieved revolutions and
/// the shared sprocket circumference; the target comes from the commanded leg
/// distance. Missing telemetry leaves the fields unknown so the panel renders
/// its placeholder rather than zero.
fn leg_result(completion: &DriveQueueCompletion) -> StraightDriveLegResult {
    let mut leg = StraightDriveLegResult {
        target_cm: Some(LEG_DISTANCE_CM),
        ..StraightDriveLegResult::empty()
    };
    let Some(step) = completion.last_step_completion.as_ref() else {
        return leg;
    };
    if let CompletionTelemetry::DriveDistance {
        achieved_left_revs,
        achieved_right_revs,
        reference_yaw_deg,
        final_yaw_deg,
        duration_ms,
        ..
    } = step.telemetry
    {
        leg.achieved_left_cm = Some(achieved_left_revs * SPROCKET_CIRCUMFERENCE_CM);
        leg.achieved_right_cm = Some(achieved_right_revs * SPROCKET_CIRCUMFERENCE_CM);
        leg.duration_ms = Some(duration_ms);
        leg.reference_yaw_deg = reference_yaw_deg;
        leg.final_yaw_deg = final_yaw_deg;
    }
    leg
}

/// Log one leg's always-on INFO summary and return the mapped leg result.
///
/// The summary carries target, achieved average, signed error, duration,
/// heading error, status and the raw left/right encoder counts. High-rate
/// control detail stays behind `telemetry_logs` in the drive trace.
fn report_leg(direction: DriveDirection, completion: &DriveQueueCompletion) -> StraightDriveLegResult {
    let leg = leg_result(completion);
    let status = completion
        .last_step_completion
        .as_ref()
        .map_or("No telemetry", |step| status_label(&step.status));
    let (left_counts, right_counts) = completion.last_step_completion.as_ref().map_or((None, None), |step| {
        if let CompletionTelemetry::DriveDistance {
            achieved_left_counts,
            achieved_right_counts,
            ..
        } = step.telemetry
        {
            (Some(achieved_left_counts), Some(achieved_right_counts))
        } else {
            (None, None)
        }
    });
    info!(
        "straight: leg={=str} status={=str} target_cm={=?} achieved_cm={=?} error_cm={=?} duration_ms={=?} heading_deg={=?} left_counts={=?} right_counts={=?}",
        leg_name(direction),
        status,
        leg.target_cm,
        leg.achieved_average_cm(),
        leg.signed_error_cm(),
        leg.duration_ms,
        leg.heading_error_deg(),
        left_counts,
        right_counts
    );
    if let Some(step) = completion.last_step_completion.as_ref()
        && let CompletionStatus::Failed(reason) = step.status
    {
        warn!("straight: leg failed: {=str}", reason);
    }
    leg
}

/// Log the final test outcome and the summary lines on success.
fn log_outcome(summary: &StraightDriveSummary) {
    info!(
        "straight: outcome=complete target_cm={=f32} forward_cm={=?} reverse_cm={=?} return_cm={=?} final_heading_deg={=?}",
        LEG_DISTANCE_CM,
        summary.forward().achieved_average_cm(),
        summary.reverse().achieved_average_cm(),
        summary.return_cm(),
        summary.final_heading_deg()
    );
}

/// The operator label for a leg in the log.
const fn leg_name(direction: DriveDirection) -> &'static str {
    match direction {
        DriveDirection::Forward => "Forward",
        DriveDirection::Reverse => "Reverse",
    }
}
