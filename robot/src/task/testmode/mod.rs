//! Testing task modules.
//!
//! Provides on-demand test mode tasks spawned via a controller task.
//!
//! Tests cover motor, encoder, drive, and IMU subsystems. Each test publishes
//! what it is doing — phase, percent, and its end state — to
//! [`crate::system::state::activity`] instead of formatting display text; the
//! touch UI renders that and offers the Stop action.
//!
//! One test runs at a time because the caller takes the one Active Claim
//! (ADR-0034) before calling [`start`]. The claim travels with the
//! [`TestCommand`] to the controller, which spawns the test task with it; the
//! task reports its phases and terminal outcome through that claim, and the test
//! family keeps no latch or slot of its own.

use embassy_executor::Spawner;
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel};
use touch_ui::Procedure;

use crate::task::{
    drive::{
        CompletionStatus, CompletionTelemetry, DriveAction, DriveCommand, DriveQueueBuilder, DriveQueueCompletion,
        DriveQueueSubmitError, types::DriveQueueBuildError,
    },
    procedure::Claim,
};

pub mod arc_drive;
pub mod basic_motor;
mod drive_test;
pub mod imu_6axis;
pub mod imu_9axis;
pub mod rangefinder_test;
pub mod straight_drive;
pub mod turns;

mod imu_common;
mod turns_observer;

/// Command sent to the testmode controller, paired with the claim it runs under.
#[derive(Clone, Copy)]
pub(super) enum TestCommand {
    /// Spawn the turns test.
    Turns,
    /// Spawn the straight drive test.
    StraightDrive,
    /// Spawn the arc drive test.
    ArcDrive,
    /// Spawn the IMU 9-axis telemetry test.
    Imu,
    /// Spawn the IMU 6-axis telemetry test.
    Imu6,
    /// Spawn the basic motor test.
    BasicMotor,
    /// Spawn the hands-on Rangefinder Test.
    Rangefinder,
}

/// Command channel for testmode spawn requests, each carrying its claim.
static TESTMODE_COMMAND: Channel<CriticalSectionRawMutex, (TestCommand, Claim), 4> = Channel::new();

/// Initialize testmode support (spawns the controller task).
#[allow(clippy::unwrap_used)]
pub fn init_testing(spawner: Spawner) {
    spawner.spawn(testmode_controller(spawner).unwrap());
}

/// Start the test-mode `procedure`, routing the caller's `claim` to its task.
///
/// The dispatch seam took the claim with [`crate::task::procedure::start`], which
/// already claimed the one slot and published the starting Activity. This maps the
/// Procedure to its [`TestCommand`] and hands `(command, claim)` to the controller.
/// A Procedure that is not a test entry starts nothing and abandons the claim
/// defensively — the panel never routes one here.
pub async fn start(claim: Claim, procedure: Procedure) {
    let command = match procedure {
        Procedure::BasicMotor => TestCommand::BasicMotor,
        Procedure::Turns => TestCommand::Turns,
        Procedure::StraightDrive => TestCommand::StraightDrive,
        Procedure::ArcDrive => TestCommand::ArcDrive,
        Procedure::Imu6Axis => TestCommand::Imu6,
        Procedure::Imu9Axis => TestCommand::Imu,
        Procedure::RangefinderTest => TestCommand::Rangefinder,
        Procedure::MotorCalibration
        | Procedure::DmpCompassCalibration
        | Procedure::Attitude
        | Procedure::DistanceCalibration
        | Procedure::DistanceCalibrationReverse
        | Procedure::DriveTuning
        | Procedure::CoastAndAvoid
        | Procedure::AttemptStraight => {
            defmt::warn!("testmode: {} is not a test", procedure.label());
            claim.abandon().await;
            return;
        }
    };

    // A new IMU test clears the previous run's readout, so a panel- or
    // Remote-started test never flashes stale telemetry.
    if matches!(command, TestCommand::Imu | TestCommand::Imu6) {
        crate::system::state::imu_test::clear().await;
    }
    if matches!(command, TestCommand::Rangefinder) {
        crate::system::state::rangefinder_test::clear().await;
    }
    if matches!(command, TestCommand::BasicMotor) {
        crate::system::state::motor_readout::clear().await;
    }
    if matches!(
        command,
        TestCommand::StraightDrive | TestCommand::Turns | TestCommand::ArcDrive
    ) {
        crate::system::state::drive_test_readout::clear().await;
    }

    TESTMODE_COMMAND.send((command, claim)).await;
}

/// Build a brake-and-hold queue: Short Brake, then idle for `duration_ms`.
pub(super) fn build_braked_rest(duration_ms: u64) -> Result<DriveQueueBuilder, DriveQueueBuildError> {
    let mut queue = DriveQueueBuilder::new();
    queue.push_abort_on_fail(DriveCommand::Drive(DriveAction::Brake))?;
    queue.push_abort_on_fail(DriveCommand::Drive(DriveAction::Idle { duration_ms }))?;
    Ok(queue)
}

/// Submit a built queue, mapping a build or submit failure to a short reason.
///
/// The reason is meant for the running screen, so it is short and static; the
/// caller records it through [`crate::task::procedure::Claim::fail`].
pub(super) async fn submit(
    queue: Result<DriveQueueBuilder, DriveQueueBuildError>,
) -> Result<DriveQueueCompletion, &'static str> {
    let queue = queue.map_err(DriveQueueBuildError::label)?;
    queue.submit().await.map_err(DriveQueueSubmitError::label)
}

/// A short label for a drive completion status.
pub(super) const fn status_label(status: &CompletionStatus) -> &'static str {
    match status {
        CompletionStatus::Success => "Success",
        CompletionStatus::Cancelled => "Cancelled",
        CompletionStatus::Failed(_) => "Failed",
    }
}

/// The last drive step's completion details a test task logs.
pub(super) struct StepSummary {
    /// The short completion status label, or `No telemetry`.
    pub status: &'static str,
    /// The step duration in milliseconds when the telemetry carries one.
    pub duration_ms: Option<u64>,
    /// The failure reason when the last step failed.
    pub failed_reason: Option<&'static str>,
}

/// Summarise `completion`'s last step for a test task's always-on log.
pub(super) const fn step_summary(completion: &DriveQueueCompletion) -> StepSummary {
    let Some(step) = completion.last_step_completion.as_ref() else {
        return StepSummary {
            status: "No telemetry",
            duration_ms: None,
            failed_reason: None,
        };
    };
    let failed_reason = match step.status {
        CompletionStatus::Success | CompletionStatus::Cancelled => None,
        CompletionStatus::Failed(reason) => Some(reason),
    };
    let duration_ms = match step.telemetry {
        CompletionTelemetry::DriveDistance { duration_ms, .. }
        | CompletionTelemetry::RotateExact { duration_ms, .. } => Some(duration_ms),
        CompletionTelemetry::None => None,
    };
    StepSummary {
        status: status_label(&step.status),
        duration_ms,
        failed_reason,
    }
}

/// Controller task that spawns test tasks on demand.
#[embassy_executor::task]
async fn testmode_controller(spawner: Spawner) {
    loop {
        let (command, claim) = TESTMODE_COMMAND.receive().await;
        let task_started = match command {
            TestCommand::Turns => turns::spawn(spawner, claim),
            TestCommand::StraightDrive => straight_drive::spawn(spawner, claim),
            TestCommand::ArcDrive => arc_drive::spawn(spawner, claim),
            TestCommand::Imu => imu_9axis::spawn(spawner, claim),
            TestCommand::Imu6 => imu_6axis::spawn(spawner, claim),
            TestCommand::BasicMotor => basic_motor::spawn(spawner, claim),
            TestCommand::Rangefinder => rangefinder_test::spawn(spawner, claim),
        };

        if !task_started {
            // A task slot was unavailable: the test will never run, so clear the
            // starting Activity and release the claim instead of leaving the
            // running screen up with no owner.
            claim.abandon().await;
        }
    }
}
