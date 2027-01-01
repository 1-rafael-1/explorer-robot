//! Calibration state module.
//!
//! Holds calibration status flags, the applied Motor Calibration Curve and the
//! directional distance scales that came with it, the applied Attitude Zero
//! rotation, the stored Drive Tuning record and its resolved applied tuning, and
//! exposes helpers for initialization checks.
//!
//! The curve and the directional scales are stored here once and read by both
//! the motor driver (when it resolves `SetTracks`) and the drive path (when it
//! turns a distance into counts). There is no second copy of "what is applied".
//! A direction's scale is `None` inside the pair until that direction's Distance
//! Calibration has run; overall Distance calibration is Loaded only when both
//! directions are measured. The
//! Attitude Zero rotation is stored here once and read by the IMU orientation
//! conversion on every DMP packet. The Drive Tuning record is resolved against
//! the loaded Motor Calibration run id and floor through the model's
//! `resolve_drive_tuning`, so the drive adapters read one applied `DriveTuning`
//! and a missing, corrupt or stale record falls back to the compiled defaults.
//! All values are `Copy`, so an accessor returns them by value and the lock is
//! never held across another state access.
//!
//! Lock order (when multiple state mutexes are needed):
//! 1) power state mutex (use power module accessors)
//! 2) `CALIBRATION_STATE`
//! 3) perception mutex (use accessor functions, see `perception` module)
//! 4) `MOTION_STATE`
//! 5) `ACTIVITY_STATE` (use accessor functions, see `activity` module)
//! 6) `IMU_TEST_STATE` — independent leaf; never taken while another state mutex is held
//! 7) `MOTOR_ENABLE` — independent lock-free leaf (`AtomicBool`); never taken with another state lock
//!
//! Every accessor here takes only `CALIBRATION_STATE`.

use attitude_cal::AttitudeZero;
use drive_core::{
    DriveTuning,
    drive_tuning::{DriveTuningRecord, DriveTuningSource, ResolvedDriveTuning, resolve_drive_tuning},
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, mutex::Mutex};
use motor_cal::{Curve, DirectionSpeedTrim, DirectionalDistanceScale};
use touch_ui::CalibrationSummary;

use crate::system::state::CalibrationStatus;

/// Global calibration state protected by a mutex.
pub static CALIBRATION_STATE: Mutex<CriticalSectionRawMutex, CalibrationState> = Mutex::new(CalibrationState {
    motor_cal_status: CalibrationStatus::NotLoaded,
    distance_cal_status: CalibrationStatus::NotLoaded,
    dmp_cal_status: CalibrationStatus::NotLoaded,
    attitude_cal_status: CalibrationStatus::NotLoaded,
    drive_tuning_cal_status: CalibrationStatus::NotLoaded,
    motor_curve: None,
    distance_scales: DirectionalDistanceScale::nominal(),
    motor_run_id: 0,
    attitude_zero: AttitudeZero::identity(),
    drive_tuning_record: None,
    drive_tuning: ResolvedDriveTuning {
        tuning: DriveTuning::DEFAULT,
        source: DriveTuningSource::Defaults,
    },
    drive_tuning_override: None,
    calibration_summary: CalibrationSummary::empty(),
});

/// Calibration state shared across the system.
pub struct CalibrationState {
    /// Motor calibration status.
    pub motor_cal_status: CalibrationStatus,
    /// Distance calibration status.
    pub distance_cal_status: CalibrationStatus,
    /// DMP Bias Snapshot status.
    ///
    /// `Loaded` means the snapshot was actually written to the DMP, not merely
    /// found in flash; `NotAvailable` covers an absent, corrupt or rejected
    /// snapshot.
    pub dmp_cal_status: CalibrationStatus,
    /// Attitude Zero calibration status.
    ///
    /// `NotLoaded` means the boot query has not run yet; `NotAvailable` covers
    /// an absent, corrupt or rejected record. A missing or not-yet-loaded zero is
    /// always the identity correction.
    pub attitude_cal_status: CalibrationStatus,
    /// Drive Tuning calibration status.
    ///
    /// `NotLoaded` means the boot query has not run yet; `Loaded` means a valid
    /// stored record matches the loaded Motor Calibration run id and is the
    /// applied tuning; `NotAvailable` covers an absent, corrupt, rejected or
    /// stale record, where the compiled defaults are applied.
    pub drive_tuning_cal_status: CalibrationStatus,
    /// The loaded Motor Calibration Curve.
    ///
    /// `None` is the identity curve: `SetTracks` passes the requested magnitude
    /// through unchanged, so an uncalibrated robot still drives.
    pub motor_curve: Option<Curve>,
    /// The direction-keyed encoder scales carried by the same Motor Calibration
    /// record, each independently measured or nominal.
    ///
    /// Stored beside the curve because the record is one unit. The drive path
    /// reads this leaf for every distance drive and selects the travel
    /// direction's scale; an unmeasured direction falls back to the inferred
    /// nominal scale and never borrows the other direction's measured scale, so a
    /// missing calibration never blocks driving. Overall Distance calibration is
    /// `Loaded` only when both directions are measured.
    pub distance_scales: DirectionalDistanceScale,
    /// The monotonic id of the run that produced the applied motor record.
    ///
    /// `0` means no sweep has produced the record (nothing loaded). A loaded v5
    /// record always carries a non-zero id. A Motor Calibration takes the current
    /// id, adds one (never wrapping to `0`), and stores it in the record; the
    /// flash task publishes the stored id after a successful write so this leaf
    /// names the durable record. The save confirmation itself is the flash task's
    /// reply, not this id.
    pub motor_run_id: u32,
    /// The applied Attitude Zero correction.
    ///
    /// It is the identity rotation before a valid zero is loaded and whenever a
    /// zero is missing, corrupt or rejected, so a missing calibration never
    /// blocks or distorts orientation.
    pub attitude_zero: AttitudeZero,
    /// The stored Drive Tuning record, or `None` when none is loaded or valid.
    ///
    /// The record carries its own Calibration Run Id, source Motor Calibration
    /// Run Id and source floor; it is resolved against the loaded Motor
    /// Calibration identity and floor every time either side changes, so a
    /// motor recalibration makes the record stale without rewriting flash.
    pub drive_tuning_record: Option<DriveTuningRecord>,
    /// The applied drive tuning and where it came from.
    ///
    /// It is the resolved stored record or the compiled-default fallback with
    /// the loaded motor floor's step ladder.
    pub drive_tuning: ResolvedDriveTuning,
    /// A temporary candidate tuning applied by the Drive Tuning Calibration
    /// procedure for its verification run, or `None`.
    ///
    /// It is applied only by the running procedure and cleared on success,
    /// failure or stop; it is never persisted and never changes the summary.
    pub drive_tuning_override: Option<DriveTuning>,
    /// The compact calibration summary the System Info pages read.
    ///
    /// It is published at boot load and on a successful save, so the UI tick
    /// copies a retained leaf rather than reading flash. The motor and distance
    /// parts come from the applied Motor Calibration record, the DMP part from
    /// the DMP Bias Snapshot, the Attitude Zero part from the Attitude Zero
    /// record, and the Drive Tuning part from the stored record resolved
    /// against the loaded Motor Calibration identity and floor.
    pub calibration_summary: CalibrationSummary,
}

impl CalibrationState {
    /// Checks if system initialization is complete.
    ///
    /// Each query must have settled: `NotLoaded` still means Unknown and waits,
    /// while `Loaded` and `NotAvailable` both count as complete. A Missing
    /// Attitude Zero therefore never gates boot or a test-mode gate, and a
    /// missing or stale Drive Tuning record falls back to the compiled defaults.
    pub fn is_initialized(&self) -> bool {
        self.motor_cal_status != CalibrationStatus::NotLoaded
            && self.distance_cal_status != CalibrationStatus::NotLoaded
            && self.dmp_cal_status != CalibrationStatus::NotLoaded
            && self.attitude_cal_status != CalibrationStatus::NotLoaded
            && self.drive_tuning_cal_status != CalibrationStatus::NotLoaded
    }

    /// Re-resolve the applied Drive Tuning from the stored record against the
    /// loaded Motor Calibration identity and floor, and republish the Drive
    /// Tuning part of the retained summary.
    ///
    /// A resolved status is updated to `Loaded` only when the applied tuning
    /// came from a matching record; before the boot query resolves it stays
    /// `NotLoaded`. Returns the resolved source so callers can log the outcome.
    fn refresh_drive_tuning(&mut self) -> DriveTuningSource {
        let motor_run_id = (self.motor_run_id != 0).then_some(self.motor_run_id);
        let motor_floor = self.motor_curve.as_ref().map(Curve::floor_percent);
        let resolved = resolve_drive_tuning(self.drive_tuning_record.as_ref(), motor_run_id, motor_floor);
        self.drive_tuning = resolved;
        if self.drive_tuning_cal_status != CalibrationStatus::NotLoaded {
            self.drive_tuning_cal_status = match resolved.source {
                DriveTuningSource::Record => CalibrationStatus::Loaded,
                DriveTuningSource::Defaults | DriveTuningSource::StaleMotorCalibration => {
                    CalibrationStatus::NotAvailable
                }
            };
        }
        self.calibration_summary =
            self.calibration_summary
                .with_drive_tuning(self.drive_tuning_record.as_ref(), motor_run_id, motor_floor);
        resolved.source
    }
}

/// Publish a loaded Motor Calibration Curve and its directional scales.
///
/// The values travel together because they come from one record. Passing `None`
/// for the curve retires the applied calibration (a missing, corrupt,
/// wrong-version or curve-less record) and clears the motor and distance parts,
/// leaving the identity curve and nominal scales in force. A `Some(curve)`
/// reports the Motor part `Loaded`; the Distance part is `Loaded` only when both
/// direction scales are measured.
pub async fn set_motor_calibration(curve: Option<&Curve>, scales: DirectionalDistanceScale) {
    let mut state = CALIBRATION_STATE.lock().await;
    state.motor_curve = curve.copied();
    state.distance_scales = scales;
    state.motor_cal_status = if curve.is_some() {
        CalibrationStatus::Loaded
    } else {
        CalibrationStatus::NotAvailable
    };
    state.distance_cal_status = distance_status(scales);
    state.refresh_drive_tuning();
}

/// The overall Distance calibration status for a directional scale pair.
///
/// Only a pair with both directions measured reports `Loaded`; one measured
/// direction leaves the other Missing and the overall status `NotAvailable`.
const fn distance_status(scales: DirectionalDistanceScale) -> CalibrationStatus {
    if scales.both_measured() {
        CalibrationStatus::Loaded
    } else {
        CalibrationStatus::NotAvailable
    }
}

/// Read the applied Motor Calibration Curve.
///
/// `None` means the robot is not calibrated and the request must be used
/// unchanged. The returned `Curve` is a copy, so no lock outlives this call.
pub async fn get_motor_curve() -> Option<Curve> {
    CALIBRATION_STATE.lock().await.motor_curve
}

/// Read the directional scales stored with the applied Motor Calibration record.
///
/// An unmeasured direction resolves to
/// [`DistanceScale::nominal`](motor_cal::DistanceScale::nominal) through the
/// pair's `scale` method and never borrows the other direction's scale. The
/// returned value is a copy, so no lock outlives this call.
pub async fn get_directional_distance_scale() -> DirectionalDistanceScale {
    CALIBRATION_STATE.lock().await.distance_scales
}

/// Derive the applied Direction Speed Trim from the current Directional Distance
/// Scale.
///
/// The trim is not stored: it always follows the loaded scales, so publishing a
/// saved distance scale updates it immediately. The returned value is a copy, so
/// no lock outlives this call.
pub async fn get_direction_speed_trim() -> DirectionSpeedTrim {
    DirectionSpeedTrim::from_scales(CALIBRATION_STATE.lock().await.distance_scales)
}

/// Read the run id of the applied Motor Calibration record.
///
/// `0` means no sweep has produced the record (nothing loaded). A calibration
/// adds one to this value before it builds the record; the flash task publishes
/// the stored id once the record is durable, so the leaf names what is applied.
/// It is not the save confirmation — the flash task's reply is. The returned
/// value is a copy, so no lock outlives this call.
pub async fn get_motor_run_id() -> u32 {
    CALIBRATION_STATE.lock().await.motor_run_id
}

/// Publish the run id of the applied Motor Calibration record.
///
/// Boot calls this with the id decoded from flash (`0` for an absent or rejected
/// record), and the flash save arm calls it only after the record is durable.
/// Publishing it after the curve keeps a failed write from inventing a run that
/// the curve leaf does not match.
pub async fn set_motor_run_id(run_id: u32) {
    let mut state = CALIBRATION_STATE.lock().await;
    state.motor_run_id = run_id;
    state.refresh_drive_tuning();
}

/// Replace the retained calibration summary.
///
/// The flash task calls this after a boot load or a successful save. The value
/// is [`Copy`], so the lock is held only for the assignment.
pub async fn set_calibration_summary(summary: &CalibrationSummary) {
    CALIBRATION_STATE.lock().await.calibration_summary = *summary;
}

/// Read the retained calibration summary.
///
/// The UI tick calls this once and copies the leaf into its snapshot, so no
/// flash read and no second lock is involved. The returned value is a copy, so
/// no lock outlives this call.
pub async fn get_calibration_summary() -> CalibrationSummary {
    CALIBRATION_STATE.lock().await.calibration_summary
}

/// Publish the directional scales after a measurement, abort or save.
///
/// The status is derived from the pair so `Loaded` always means both directions
/// are measured. A distance calibration's commit publishes the durable pair
/// here; an abort restores only the direction it overrode.
pub async fn set_distance_scales(scales: DirectionalDistanceScale) {
    let mut state = CALIBRATION_STATE.lock().await;
    state.distance_scales = scales;
    state.distance_cal_status = distance_status(scales);
}

/// Record the DMP Bias Snapshot status after the boot apply attempt.
///
/// The caller must not hold [`CALIBRATION_STATE`] across the DMP write; this
/// helper takes the lock only to store the settled result.
pub async fn set_dmp_cal_status(status: CalibrationStatus) {
    CALIBRATION_STATE.lock().await.dmp_cal_status = status;
}

/// Read the DMP Bias Snapshot status.
///
/// A ceremony reads this once at start, so its first Prompt can say whether the
/// operator is working from a saved calibration.
pub async fn get_dmp_cal_status() -> CalibrationStatus {
    CALIBRATION_STATE.lock().await.dmp_cal_status
}

/// Publish the applied Attitude Zero rotation, or retire it when `zero` is
/// `None`.
///
/// Passing `None` retires the applied correction (a missing, corrupt,
/// wrong-version or truncated record) and reports `NotAvailable`, leaving the
/// identity rotation in force. A `Some(zero)` reports `Loaded`.
pub async fn set_attitude_zero(zero: Option<&AttitudeZero>) {
    let mut state = CALIBRATION_STATE.lock().await;
    state.attitude_zero = zero.copied().unwrap_or_else(AttitudeZero::identity);
    state.attitude_cal_status = if zero.is_some() {
        CalibrationStatus::Loaded
    } else {
        CalibrationStatus::NotAvailable
    };
}

/// Read the applied Attitude Zero correction.
///
/// A missing or not-yet-loaded calibration is the identity rotation, so the IMU
/// orientation conversion can always apply the returned value. The returned
/// value is a copy, so no lock outlives this call.
pub async fn get_attitude_zero() -> AttitudeZero {
    CALIBRATION_STATE.lock().await.attitude_zero
}

/// Read the Attitude Zero calibration status.
///
/// The boot flow and the System Info calibration pages read this without
/// touching flash.
pub async fn get_attitude_cal_status() -> CalibrationStatus {
    CALIBRATION_STATE.lock().await.attitude_cal_status
}

/// Publish the stored Drive Tuning record, or retire it when `record` is
/// `None`.
///
/// Passing `None` retires the record (an absent, corrupt, wrong-version or
/// truncated record) and reports `NotAvailable`, leaving the compiled defaults
/// applied. A `Some(record)` resolves against the currently loaded Motor
/// Calibration run id and floor: a matching record reports `Loaded`, while a
/// record calibrated against another motor run reports `NotAvailable` and the
/// defaults apply until a motor recalibration and Drive Tuning re-run. The
/// retained summary is republished with the applied tuning and its source.
pub async fn set_drive_tuning(record: Option<&DriveTuningRecord>) {
    let mut state = CALIBRATION_STATE.lock().await;
    state.drive_tuning_record = record.copied();
    let source = state.refresh_drive_tuning();
    state.drive_tuning_cal_status = match source {
        DriveTuningSource::Record => CalibrationStatus::Loaded,
        DriveTuningSource::Defaults | DriveTuningSource::StaleMotorCalibration => CalibrationStatus::NotAvailable,
    };
}

/// Read the applied Drive Tuning the drive intents consume.
///
/// It is the resolved stored record when it matches the loaded Motor
/// Calibration, otherwise the compiled defaults with the loaded motor floor's
/// step ladder. A verification override set by a running Drive Tuning
/// Calibration is applied here without changing the retained summary. The
/// returned value is a copy, so no lock outlives this call.
pub async fn get_drive_tuning() -> DriveTuning {
    let state = CALIBRATION_STATE.lock().await;
    state.drive_tuning_override.unwrap_or(state.drive_tuning.tuning)
}

/// Apply or clear a temporary candidate tuning for a Drive Tuning
/// Calibration's verification run.
///
/// The override changes only what the drive intents read; it never changes the
/// stored record, the status or the retained summary. Passing `None` restores
/// the previously applied tuning.
pub async fn set_drive_tuning_override(tuning: Option<DriveTuning>) {
    CALIBRATION_STATE.lock().await.drive_tuning_override = tuning;
}

/// Read the stored Drive Tuning record, if one is loaded.
pub async fn get_drive_tuning_record() -> Option<DriveTuningRecord> {
    CALIBRATION_STATE.lock().await.drive_tuning_record
}

/// Read the Drive Tuning calibration status.
///
/// The boot flow and the System Info calibration pages read this without
/// touching flash.
pub async fn get_drive_tuning_cal_status() -> CalibrationStatus {
    CALIBRATION_STATE.lock().await.drive_tuning_cal_status
}

/// Checks if system initialization is complete (async helper).
pub async fn is_initialized() -> bool {
    let state = CALIBRATION_STATE.lock().await;
    state.is_initialized()
}

/// Map the firmware's calibration status onto the UI's neutral one.
///
/// A never-queried status is *unknown*, not missing: only flash reporting that
/// no calibration exists is *missing*.
#[must_use]
pub const fn ui_status(status: CalibrationStatus) -> touch_ui::CalibrationStatus {
    match status {
        CalibrationStatus::Loaded => touch_ui::CalibrationStatus::Loaded,
        CalibrationStatus::NotLoaded => touch_ui::CalibrationStatus::Unknown,
        CalibrationStatus::NotAvailable => touch_ui::CalibrationStatus::Missing,
    }
}
