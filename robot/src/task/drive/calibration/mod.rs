//! Calibration procedures for the drive system.
//!
//! Holds the motor (curve), DMP compass, Attitude Zero, distance and Drive
//! Tuning calibration routines. Each procedure publishes its phase, percent and
//! result to [`crate::system::state::activity`]; nothing here formats display
//! text.
//!
//! **Drive Tuning** is the panel-only calibration that measures and stores the
//! robot-intrinsic drive tuning record; it has no wire `ProcedureId` or catalogue
//! entry, like Attitude Zero.
//!
//! The DMP compass routine and the nine-axis calibration branch are provisional
//! and expected to change with the magnetometer/nine-axis work (ADR-0065).
//! **Attitude Zero** is separate from DMP Compass Calibration; integration or
//! deduplication of the shared flat-still capture is deferred.
//!
//! # Ownership
//!
//! Each calibration runs on a task of its own, spawned by
//! [`calibration_controller`]. The caller takes the one Active Claim (ADR-0034)
//! through [`crate::task::procedure::dispatch`] before calling [`start`], so the claim
//! travels with the [`CalibrationCommand`] to the controller and the task reports
//! its phases and terminal outcome through it. The claim is already held and
//! published, so a calibration body's first call is [`Claim::phase`], never a
//! second claim or start.
//!
//! The distance calibration holds its claim across the drive step and the value
//! entry, because the scale is forced to the nominal one for the drive: releasing
//! the slot before the operator's commit or cancel would let another Procedure run
//! on the forced scale. A stop of the drive restores the scale and finishes the
//! claim, and the value entry ends it on the commit or cancel the panel offers
//! there.
//!
//! # Stopping
//!
//! A calibration polls its `Claim` at its wait points; the panel's Stop latches the
//! one Active Claim through [`crate::task::procedure::stop`] and the running task
//! cleans up and records its terminal outcome. The distance calibration also drives
//! through the drive subsystem, whose interrupt the same stop sends, so its
//! fixed-distance leg stops mid-motion rather than at a step boundary. The Drive
//! Tuning calibration checks the same Stop latch between its bounded pulse samples,
//! restores the previous applied tuning and writes nothing when stopped.

pub mod attitude;
pub mod distance;
pub mod dmp;
pub mod drive_tuning;
pub mod motor;

use defmt::{error, warn};
use embassy_executor::Spawner;
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel};
use touch_ui::{Procedure, SummaryStatus};

use self::distance::{DistanceDecision, DriveOutcome};
use crate::{
    system::state::{
        calibration,
        drive_test_readout::{self, DriveTestSummary},
    },
    task::{
        drive::DriveDirection,
        procedure::Claim,
        ui::{UiEvent, send_ui_event},
    },
};

/// A calibration the controller can spawn.
#[derive(Clone, Copy)]
pub enum CalibrationCommand {
    /// The motor calibration curve.
    Motor,
    /// The DMP compass calibration, which guides the operator with the Prompt.
    DmpMag,
    /// The Attitude Zero Calibration, which uses the Prompt's Capture/Save/Redo
    /// actions.
    Attitude,
    /// A distance calibration in one travel direction, which holds its claim
    /// through the value entry.
    Distance(DriveDirection),
    /// The Drive Tuning Calibration, which measures the robot-intrinsic tuning
    /// and auto-saves a versioned record.
    DriveTuning,
}

/// Spawn requests for the controller, each carrying the claim it runs under.
static CALIBRATION_COMMAND: Channel<CriticalSectionRawMutex, (CalibrationCommand, Claim), 4> = Channel::new();

/// Initialize calibration support (spawns the controller task).
#[allow(clippy::unwrap_used)]
pub fn init(spawner: Spawner) {
    spawner.spawn(calibration_controller(spawner).unwrap());
}

/// Start the calibration `procedure`, routing the caller's `claim` to its task.
///
/// The dispatch seam took the claim with [`crate::task::procedure::start`], which
/// already claimed the one slot and published the starting Activity. This maps the
/// Procedure to its [`CalibrationCommand`] and hands `(command, claim)` to the
/// controller. A Procedure that is not a calibration starts nothing and abandons
/// the claim defensively — the panel never routes one here.
pub async fn start(claim: Claim, procedure: Procedure) {
    let command = match procedure {
        Procedure::MotorCalibration => CalibrationCommand::Motor,
        Procedure::DmpCompassCalibration => CalibrationCommand::DmpMag,
        Procedure::Attitude => CalibrationCommand::Attitude,
        Procedure::DistanceCalibration => CalibrationCommand::Distance(DriveDirection::Forward),
        Procedure::DistanceCalibrationReverse => CalibrationCommand::Distance(DriveDirection::Reverse),
        Procedure::DriveTuning => CalibrationCommand::DriveTuning,
        _ => {
            warn!("calibration: {} is not a calibration", procedure.label());
            claim.abandon().await;
            return;
        }
    };

    CALIBRATION_COMMAND.send((command, claim)).await;
}

/// Controller task that spawns a calibration task per request.
///
/// A spawn that fails abandons the claim so a dead task does not leave the slot
/// held or the starting Activity on screen; the task itself releases only through
/// its terminal call.
#[embassy_executor::task]
async fn calibration_controller(spawner: Spawner) {
    loop {
        let (command, claim) = CALIBRATION_COMMAND.receive().await;
        let task_started = match command {
            CalibrationCommand::Motor => motor_calibration_task(claim).map_or_else(
                |_| {
                    error!("calibration: motor spawn failed");
                    false
                },
                |token| {
                    spawner.spawn(token);
                    true
                },
            ),
            CalibrationCommand::DmpMag => dmp_calibration_task(claim).map_or_else(
                |_| {
                    error!("calibration: dmp compass spawn failed");
                    false
                },
                |token| {
                    spawner.spawn(token);
                    true
                },
            ),
            CalibrationCommand::Attitude => attitude_calibration_task(claim).map_or_else(
                |_| {
                    error!("calibration: attitude spawn failed");
                    false
                },
                |token| {
                    spawner.spawn(token);
                    true
                },
            ),
            CalibrationCommand::Distance(direction) => distance_calibration_task(claim, direction).map_or_else(
                |_| {
                    error!("calibration: distance spawn failed");
                    false
                },
                |token| {
                    spawner.spawn(token);
                    true
                },
            ),
            CalibrationCommand::DriveTuning => drive_tuning_calibration_task(claim).map_or_else(
                |_| {
                    error!("calibration: drive tuning spawn failed");
                    false
                },
                |token| {
                    spawner.spawn(token);
                    true
                },
            ),
        };

        if !task_started {
            // A task slot was unavailable: no body will run, so clear the starting
            // Activity and release the claim rather than leave it held.
            claim.abandon().await;
        }
    }
}

/// Motor calibration task.
///
/// The body makes the claim's terminal call itself, so the task holds nothing
/// back after it returns.
#[embassy_executor::task]
async fn motor_calibration_task(claim: Claim) {
    motor::run_motor_calibration(&claim).await;
}

/// DMP compass calibration task.
///
/// The body makes the claim's terminal call itself, so the task holds nothing
/// back after it returns.
#[embassy_executor::task]
async fn dmp_calibration_task(claim: Claim) {
    dmp::run_dmp_compass_calibration(&claim).await;
}

/// Attitude Zero Calibration task.
///
/// The body makes the claim's terminal call itself, so the task holds nothing
/// back after it returns.
#[embassy_executor::task]
async fn attitude_calibration_task(claim: Claim) {
    attitude::run_attitude_zero_calibration(&claim).await;
}

/// Drive Tuning Calibration task.
///
/// The body makes the claim's terminal call itself, so the task holds nothing
/// back after it returns.
#[embassy_executor::task]
async fn drive_tuning_calibration_task(claim: Claim) {
    drive_tuning::run_drive_tuning_calibration(&claim).await;
}

/// Distance calibration task: the fixed-distance drive, then the value entry.
///
/// The one parameterised flow serves both `Distance Fwd` and `Distance Rev`; the
/// caller supplies the travel direction. The task owns the claim across both steps,
/// so the slot stays held while the operator measures and no other Procedure can
/// start with the nominal scale in force for that direction. The distance leg
/// requires a loaded Motor Calibration Curve and fails fast with an
/// operator-visible reason without one. The drive step makes its own terminal
/// call when it stops or fails; on success it returns the leg's raw counts, the
/// task publishes the value screen's phase, tells the UI to show it, and makes the
/// terminal call once the operator's [`DistanceDecision`] arrives. A rejected or
/// unsaved commit restores the previous direction scale and holds its Result
/// Report; cancelling or stopping restores it without a report.
#[embassy_executor::task]
async fn distance_calibration_task(claim: Claim, direction: DriveDirection) {
    // A new run never shows the previous run's Result Report.
    drive_test_readout::clear().await;

    // Distance Calibration measures track physics, so the motor curve must be
    // loaded; refuse before any motion without one.
    if calibration::get_motor_curve().await.is_none() {
        warn!("Distance calibration refused: no motor calibration curve loaded");
        claim.fail("Run Motor Calibration first").await;
        return;
    }

    distance::begin(direction).await;

    let (left_counts, right_counts) = match distance::run_drive_step(&claim, direction).await {
        DriveOutcome::Complete {
            left_counts,
            right_counts,
        } => (left_counts, right_counts),
        // The step already restored the scale and finished the claim, or failed
        // it with the reason on the running screen: a second terminal call here
        // would be a stale no-op, so the task simply ends.
        DriveOutcome::Stopped | DriveOutcome::Failed => {
            drive_test_readout::clear().await;
            return;
        }
    };

    claim.phase("Enter measured distance", None).await;
    send_ui_event(UiEvent::DistanceDriveFinished).await;

    match distance::wait_for_decision_or_stop(&claim).await {
        Some(DistanceDecision::Commit(measured_cm)) => {
            let outcome = distance::commit(direction, measured_cm, left_counts, right_counts).await;
            let result = distance::result_summary(direction, &outcome);
            match outcome.status {
                SummaryStatus::Saved => {
                    drive_test_readout::publish_summary(DriveTestSummary::DistanceCalibration(result)).await;
                    claim.complete("Calibration saved").await;
                }
                SummaryStatus::NotSaved(reason) | SummaryStatus::Unconfirmed(reason) => {
                    // The measurement was rejected or the write was not confirmed:
                    // restore the previous direction scale, hold the Result Report
                    // and fail with the reason the operator needs to see.
                    drive_test_readout::publish_summary(DriveTestSummary::DistanceCalibration(result)).await;
                    distance::abort().await;
                    claim.fail(reason).await;
                }
            }
        }
        // A cancel or a stop both restore the direction scale the run overrode;
        // the cancelled run holds no Result Report.
        Some(DistanceDecision::Cancel) | None => {
            distance::abort().await;
            drive_test_readout::clear().await;
            claim.finish().await;
        }
    }
}
