//! Panel-only drive test readout leaf.
//!
//! Holds the neutral live and finished readout models a drive test or calibration
//! Procedure publishes. Straight Drive, Turns Test and Arc Drive share the leaf
//! and its live/finished pairing, and the Distance and Drive Tuning calibrations
//! publish their held Result Reports through it. It is deliberately not part of Activity
//! State: the `ACTIVITY` stream and the Link Protocol are unchanged, so the
//! per-leg distances, per-turn errors, headings and calibration results never
//! reach the wire.
//!
//! The task owns the readout's rules and maps completion telemetry into typed
//! [`touch_ui`] values; the touch UI formats the rows and is the only thing that
//! draws. The live model carries the current phase and progress while the run is
//! moving, and the finished model carries the Result Report. Both live in one
//! leaf so [`clear`] empties both when a run starts, the summary survives
//! completion for the held Result Report, and a new run never shows the previous
//! run's numbers.
//!
//! # Lock order
//!
//! `DRIVE_TEST_READOUT_STATE` is an independent leaf: it is never taken while
//! another state mutex is held. See [`crate::system::state::activity`] for the
//! full order.

use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, mutex::Mutex};
use touch_ui::{
    ArcDriveReadout, ArcDriveSummary, DistanceCalibrationResult, DriveTuningResult, StraightDriveReadout,
    StraightDriveSummary, TurnsTestReadout, TurnsTestSummary,
};

/// The live panel readout a drive test Procedure publishes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DriveTestReadout {
    /// Straight Drive's live phase and progress.
    StraightDrive(StraightDriveReadout),
    /// Turns Test's live 90° step and progress.
    TurnsTest(TurnsTestReadout),
    /// Arc Drive's live phase, marker pause and pause countdown.
    ArcDrive(ArcDriveReadout),
}

/// The finished Result Report a drive test Procedure publishes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DriveTestSummary {
    /// Straight Drive's held Result Report.
    StraightDrive(StraightDriveSummary),
    /// Turns Test's held Result Report.
    TurnsTest(TurnsTestSummary),
    /// Arc Drive's held Result Report.
    ArcDrive(ArcDriveSummary),
    /// Distance Calibration's held Result Report.
    DistanceCalibration(DistanceCalibrationResult),
    /// Drive Tuning Calibration's held Result Report.
    DriveTuning(DriveTuningResult),
}

/// The panel-only drive test values a Procedure publishes.
#[derive(Clone, Copy, Debug, PartialEq)]
struct DriveTestReadoutSnapshot {
    /// The live readout, present from the first phase until a clear.
    live: Option<DriveTestReadout>,
    /// The Result Report summary, present only after a successful completion.
    summary: Option<DriveTestSummary>,
}

impl DriveTestReadoutSnapshot {
    /// Nothing published yet.
    const EMPTY: Self = Self {
        live: None,
        summary: None,
    };
}

/// The latest panel-only drive test values, or
/// [`DriveTestReadoutSnapshot::EMPTY`] before the first publish and after a
/// clear.
static DRIVE_TEST_READOUT_STATE: Mutex<CriticalSectionRawMutex, DriveTestReadoutSnapshot> =
    Mutex::new(DriveTestReadoutSnapshot::EMPTY);

/// Publish the latest live readout, replacing any previous live snapshot.
///
/// The completed summary is left alone: the running view reads the live
/// readout and the finished view reads the summary, so a late live update
/// cannot erase the Result Report.
pub async fn publish_live(readout: DriveTestReadout) {
    DRIVE_TEST_READOUT_STATE.lock().await.live = Some(readout);
}

/// Publish the completed Result Report summary.
///
/// Called once before the Procedure's claim completes, so the finished view
/// has its report on the very first draw. The live readout is left in place
/// beneath it.
pub async fn publish_summary(summary: DriveTestSummary) {
    DRIVE_TEST_READOUT_STATE.lock().await.summary = Some(summary);
}

/// Read the latest live readout, if the running test has published one.
pub async fn live() -> Option<DriveTestReadout> {
    DRIVE_TEST_READOUT_STATE.lock().await.live
}

/// Read the completed summary, if the run finished successfully.
pub async fn summary() -> Option<DriveTestSummary> {
    DRIVE_TEST_READOUT_STATE.lock().await.summary
}

/// Forget the live readout and the completed summary.
///
/// Called when a drive test starts and when it stops or fails, so a previous
/// run's values never flash on the next screen.
pub async fn clear() {
    *DRIVE_TEST_READOUT_STATE.lock().await = DriveTestReadoutSnapshot::EMPTY;
}
