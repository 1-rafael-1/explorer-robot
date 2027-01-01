//! The compact calibration summary the System Info calibration pages read.
//!
//! [`CalibrationSummary`] is a neutral, [`Copy`] leaf. The firmware builds it
//! once when a record is loaded from flash and again when a save lands, keeps it
//! in **Calibration State**, and copies it into
//! [`SystemInfo`](crate::system_info::SystemInfo) on the UI tick, so the UI never
//! reads flash. The mapping from the decoded record lives here, so it is
//! host-testable without a robot.
//!
//! The motor and distance parts come from the one **Motor Calibration record**;
//! the DMP part comes from the **DMP Bias Snapshot**; the Attitude Zero part
//! comes from the **Attitude Zero** record; the Drive Tuning part comes from the
//! per-robot **Drive Tuning record** resolved against the loaded Motor
//! Calibration identity and floor. Each part has its own updater so a boot query
//! or a save can replace one part without disturbing the others.

use attitude_cal::AttitudeZero;
use dmp_cal::DmpBiasSnapshot;
use drive_core::{
    DriveTuning,
    drive_tuning::{DRIVE_TUNING_RECORD_VERSION, DriveTuningRecord, DriveTuningSource, resolve_drive_tuning},
};
use motor_cal::{
    Direction, DirectionSpeedTrim, MotorCalibrationRecord, POWER_STEPS, RECORD_FORMAT_VERSION,
    SPROCKET_CIRCUMFERENCE_CM, StepMeasurement,
};

use crate::basic_motor::{Correction, SUMMARY_POWERS};

/// The number of **Test Legs** the summary holds, in cycle order.
pub const CALIBRATION_LEGS: usize = 4;

/// The number of tabulated Power Steps: 40, 60, 80 and 100 %.
pub const CALIBRATION_POINTS: usize = SUMMARY_POWERS.len();

/// The applied **Motor Calibration** values.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MotorCalibrationSummary {
    /// The record format version, or `None` when no record is loaded.
    pub record_version: Option<u8>,
    /// The id of the run that produced the applied curve, or `None` when no
    /// record is loaded.
    pub run_id: Option<u32>,
    /// The Calibration Floor, or `None` when no record is loaded.
    pub floor_percent: Option<u8>,
    /// Each Test Leg's Breakaway, in cycle order, or `None` when no record is
    /// loaded or the leg never moved.
    pub breakaways: [Option<u8>; CALIBRATION_LEGS],
    /// Each Test Leg's encoder count at 40, 60, 80 and 100 %, in cycle order.
    pub counts: [[Option<u16>; CALIBRATION_POINTS]; CALIBRATION_LEGS],
    /// Each Test Leg's applied correction at 40, 60, 80 and 100 %, in cycle
    /// order, or `None` below the floor or with no record loaded.
    pub corrections: [[Option<Correction>; CALIBRATION_POINTS]; CALIBRATION_LEGS],
}

impl MotorCalibrationSummary {
    /// A motor part with no record loaded.
    const EMPTY: Self = Self {
        record_version: None,
        run_id: None,
        floor_percent: None,
        breakaways: [None; CALIBRATION_LEGS],
        counts: [[None; CALIBRATION_POINTS]; CALIBRATION_LEGS],
        corrections: [[None; CALIBRATION_POINTS]; CALIBRATION_LEGS],
    };
}

/// One direction's applied **Distance Calibration** values.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DirectionCalibrationSummary {
    /// The scale in force, in counts per centimetre: the measured scale when
    /// measured, or the nominal fallback when unmeasured, or `None` when no
    /// record is loaded.
    pub counts_per_cm: Option<f32>,
    /// The counts per sprocket revolution implied by the scale in force, or
    /// `None` when no record is loaded.
    pub counts_per_rev: Option<f32>,
    /// Whether this direction's scale came from Distance Calibration rather than
    /// the nominal fallback.
    pub measured: bool,
    /// The applied Direction Speed Trim factor for this direction, in `0..=1`,
    /// or `None` when no record is loaded. It is derived from both direction
    /// scales, so an unmeasured direction still carries its nominal-fallback
    /// trim when any record is present.
    pub speed_trim: Option<f32>,
}

impl DirectionCalibrationSummary {
    /// A direction with no record loaded: no values in force to report.
    const EMPTY: Self = Self {
        counts_per_cm: None,
        counts_per_rev: None,
        measured: false,
        speed_trim: None,
    };
}

/// The applied **Distance Calibration** values, one part per direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DistanceCalibrationSummary {
    /// The Forward direction's values.
    pub forward: DirectionCalibrationSummary,
    /// The Reverse direction's values.
    pub reverse: DirectionCalibrationSummary,
    /// The record format version, or `None` when no record is loaded.
    pub record_version: Option<u8>,
}

impl DistanceCalibrationSummary {
    /// A distance part with no record loaded.
    const EMPTY: Self = Self {
        forward: DirectionCalibrationSummary::EMPTY,
        reverse: DirectionCalibrationSummary::EMPTY,
        record_version: None,
    };

    /// Whether both directions are measured.
    #[must_use]
    pub const fn is_loaded(&self) -> bool {
        self.forward.measured && self.reverse.measured
    }
}

/// The applied **DMP Bias Snapshot** values.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DmpBiasSummary {
    /// The snapshot format version, or `None` when no snapshot is loaded.
    pub snapshot_version: Option<u8>,
    /// The nine raw bias words: gyroscope, accelerometer, then compass.
    pub bias: Option<[i32; 9]>,
}

impl DmpBiasSummary {
    /// A DMP part with no snapshot loaded.
    const EMPTY: Self = Self {
        snapshot_version: None,
        bias: None,
    };
}

/// The applied **Attitude Zero** values.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AttitudeZeroSummary {
    /// The record format version, or `None` when no Attitude Zero is loaded.
    pub record_version: Option<u8>,
    /// The stored zero's pitch, in degrees, or `None` when no zero is loaded.
    pub pitch_deg: Option<f32>,
    /// The stored zero's roll, in degrees, or `None` when no zero is loaded.
    pub roll_deg: Option<f32>,
}

impl AttitudeZeroSummary {
    /// An Attitude Zero part with no record loaded.
    const EMPTY: Self = Self {
        record_version: None,
        pitch_deg: None,
        roll_deg: None,
    };
}

/// The applied **Drive Tuning** values.
///
/// It carries the record identity, the applied robot-intrinsic tuning (the
/// resolved record or the compiled-default fallback with the loaded motor
/// floor) and where the applied tuning came from, so the Drive Tuning page can
/// show a stale or missing record beside the values the drive is actually
/// using.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DriveTuningSummary {
    /// The record format version, or `None` when no record is loaded.
    pub record_version: Option<u8>,
    /// The id of the run that produced the stored record, or `None` when no
    /// record is loaded.
    pub run_id: Option<u32>,
    /// The source Motor Calibration Run Id the record was calibrated against.
    pub source_motor_run_id: Option<u32>,
    /// The source Calibration Floor, in whole percent.
    pub source_motor_floor_percent: Option<u8>,
    /// The applied robot-intrinsic tuning, or `None` before any resolution.
    pub tuning: Option<DriveTuning>,
    /// Where the applied tuning came from.
    pub source: Option<DriveTuningSource>,
}

impl DriveTuningSummary {
    /// A Drive Tuning part with no record loaded and no resolution yet.
    const EMPTY: Self = Self {
        record_version: None,
        run_id: None,
        source_motor_run_id: None,
        source_motor_floor_percent: None,
        tuning: None,
        source: None,
    };
}

/// The applied calibration the calibration pages show.
///
/// It is a compact, [`Copy`] snapshot of the five calibration domains. Every
/// value is `None` until a record or snapshot is loaded, so a page renders `—`
/// rather than inventing a calibration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CalibrationSummary {
    /// The applied Motor Calibration values.
    pub motor: MotorCalibrationSummary,
    /// The applied Distance Calibration values.
    pub distance: DistanceCalibrationSummary,
    /// The applied DMP Bias Snapshot values.
    pub dmp: DmpBiasSummary,
    /// The applied Attitude Zero values.
    pub attitude_zero: AttitudeZeroSummary,
    /// The applied Drive Tuning values.
    pub drive_tuning: DriveTuningSummary,
}

impl CalibrationSummary {
    /// A summary with no calibration loaded.
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            motor: MotorCalibrationSummary::EMPTY,
            distance: DistanceCalibrationSummary::EMPTY,
            dmp: DmpBiasSummary::EMPTY,
            attitude_zero: AttitudeZeroSummary::EMPTY,
            drive_tuning: DriveTuningSummary::EMPTY,
        }
    }

    /// Build the motor and distance parts from a decoded record.
    ///
    /// The DMP and Attitude Zero parts are left empty; call
    /// [`with_dmp_snapshot`](Self::with_dmp_snapshot) and
    /// [`with_attitude_zero`](Self::with_attitude_zero) to add them.
    #[must_use]
    pub fn from_record(record: &MotorCalibrationRecord) -> Self {
        Self::empty().with_motor_record(Some(record))
    }

    /// Replace the motor and distance parts from `record`, or clear them when it
    /// is `None`, preserving the DMP and Attitude Zero parts.
    ///
    /// The record is the one applied calibration unit: its scale, measurements
    /// and curve travel together, so both parts are replaced in one step.
    #[must_use]
    pub fn with_motor_record(mut self, record: Option<&MotorCalibrationRecord>) -> Self {
        if let Some(record) = record {
            self.motor = motor_summary(record);
            self.distance = distance_summary(record);
        } else {
            self.motor = MotorCalibrationSummary::EMPTY;
            self.distance = DistanceCalibrationSummary::EMPTY;
        }
        self
    }

    /// Replace only the distance part from `record`, or clear it when it is
    /// `None`, preserving the applied motor, DMP and Attitude Zero parts.
    ///
    /// A Distance read or save applies the record's scale without touching the
    /// motor curve, so only the distance rows may change. Replacing the motor part
    /// here would show a curve the driver did not apply.
    #[must_use]
    pub fn with_distance_record(mut self, record: Option<&MotorCalibrationRecord>) -> Self {
        self.distance = record.map_or(DistanceCalibrationSummary::EMPTY, distance_summary);
        self
    }

    /// Replace the DMP part from `snapshot`, or clear it when it is `None`,
    /// preserving the motor, distance and Attitude Zero parts.
    #[must_use]
    pub fn with_dmp_snapshot(mut self, snapshot: Option<&DmpBiasSnapshot>) -> Self {
        self.dmp = snapshot.map_or(DmpBiasSummary::EMPTY, dmp_summary);
        self
    }

    /// Replace the Attitude Zero part from `zero`, or clear it when it is
    /// `None`, preserving the motor, distance and DMP parts.
    #[must_use]
    pub fn with_attitude_zero(mut self, zero: Option<&AttitudeZero>) -> Self {
        self.attitude_zero = zero.map_or(AttitudeZeroSummary::EMPTY, attitude_zero_summary);
        self
    }

    /// Replace the Drive Tuning part from `record` and the loaded Motor
    /// Calibration identity and floor, preserving the other four parts.
    ///
    /// The applied tuning is resolved through the model's
    /// [`resolve_drive_tuning`], so an absent or stale record carries the
    /// compiled-default fallback (with the loaded motor floor's step ladder)
    /// and the page can show that it did not come from a record. Passing
    /// `None` for `record` clears the record identity but still publishes the
    /// resolved defaults.
    #[must_use]
    pub const fn with_drive_tuning(
        mut self,
        record: Option<&DriveTuningRecord>,
        loaded_motor_run_id: Option<u32>,
        loaded_motor_floor_percent: Option<u8>,
    ) -> Self {
        self.drive_tuning = drive_tuning_summary(record, loaded_motor_run_id, loaded_motor_floor_percent);
        self
    }
}

impl Default for CalibrationSummary {
    /// Equivalent to [`CalibrationSummary::empty`].
    fn default() -> Self {
        Self::empty()
    }
}

/// Build the Motor Calibration part from a decoded record.
fn motor_summary(record: &MotorCalibrationRecord) -> MotorCalibrationSummary {
    let mut summary = MotorCalibrationSummary::EMPTY;
    summary.record_version = Some(RECORD_FORMAT_VERSION);
    // A loaded v5 record always carries a non-zero run id, so it names a real
    // sweep; zero still reads as unknown defensively.
    summary.run_id = (record.run_id() != 0).then_some(record.run_id());

    let curve = record.curve();
    summary.floor_percent = Some(curve.floor_percent());

    for (index, leg) in motor_cal::LEG_ORDER.iter().enumerate() {
        summary.breakaways[index] = Some(record.breakaway(*leg));
        let steps = record.leg(*leg);
        for (point, &power) in SUMMARY_POWERS.iter().enumerate() {
            summary.counts[index][point] = step_count(steps, power);
            summary.corrections[index][point] = curve
                .correction(leg.track, leg.direction, power)
                .map(correction_from_factor);
        }
    }
    summary
}

/// Build the Distance Calibration part from a decoded record.
fn distance_summary(record: &MotorCalibrationRecord) -> DistanceCalibrationSummary {
    let scales = record.scales();
    let trim = DirectionSpeedTrim::from_scales(scales);
    DistanceCalibrationSummary {
        forward: direction_summary(&scales, &trim, Direction::Forward),
        reverse: direction_summary(&scales, &trim, Direction::Reverse),
        record_version: Some(RECORD_FORMAT_VERSION),
    }
}

/// Build one direction's Distance Calibration part.
fn direction_summary(
    scales: &motor_cal::DirectionalDistanceScale,
    trim: &DirectionSpeedTrim,
    direction: Direction,
) -> DirectionCalibrationSummary {
    let scale = scales.scale(direction);
    DirectionCalibrationSummary {
        counts_per_cm: Some(scale.counts_per_cm()),
        counts_per_rev: scale.counts_per_rev(SPROCKET_CIRCUMFERENCE_CM),
        measured: scales.is_measured(direction),
        speed_trim: Some(trim.trim(direction)),
    }
}

/// Build the Attitude Zero part from an applied correction.
fn attitude_zero_summary(zero: &AttitudeZero) -> AttitudeZeroSummary {
    AttitudeZeroSummary {
        record_version: Some(zero.version()),
        pitch_deg: Some(zero.pitch_deg()),
        roll_deg: Some(zero.roll_deg()),
    }
}

/// Build the Drive Tuning part from an optional record and the loaded motor
/// calibration identity and floor.
const fn drive_tuning_summary(
    record: Option<&DriveTuningRecord>,
    loaded_motor_run_id: Option<u32>,
    loaded_motor_floor_percent: Option<u8>,
) -> DriveTuningSummary {
    let resolved = resolve_drive_tuning(record, loaded_motor_run_id, loaded_motor_floor_percent);
    #[allow(clippy::option_if_let_else)]
    match record {
        Some(record) => DriveTuningSummary {
            record_version: Some(DRIVE_TUNING_RECORD_VERSION),
            run_id: Some(record.run_id()),
            source_motor_run_id: Some(record.source_motor_run_id()),
            source_motor_floor_percent: Some(record.source_motor_floor_percent()),
            tuning: Some(resolved.tuning),
            source: Some(resolved.source),
        },
        None => DriveTuningSummary {
            record_version: None,
            run_id: None,
            source_motor_run_id: None,
            source_motor_floor_percent: None,
            tuning: Some(resolved.tuning),
            source: Some(resolved.source),
        },
    }
}

/// Build the DMP Bias Snapshot part from a decoded snapshot.
fn dmp_summary(snapshot: &DmpBiasSnapshot) -> DmpBiasSummary {
    let mut bias = [0_i32; 9];
    bias[0..3].copy_from_slice(&snapshot.gyro_bias());
    bias[3..6].copy_from_slice(&snapshot.accel_bias());
    bias[6..9].copy_from_slice(&snapshot.compass_bias());
    DmpBiasSummary {
        snapshot_version: Some(snapshot.version()),
        bias: Some(bias),
    }
}

/// The count of the step commanded at `power`, or `None` when the leg has no
/// such step.
fn step_count(steps: &[StepMeasurement; POWER_STEPS], power: u8) -> Option<u16> {
    steps
        .iter()
        .find(|step| step.command_percent() == power)
        .map(|step| step.count())
}

/// Convert a curve factor to the Basic Motor Test's per-mille correction.
///
/// The curve bounds the factor to `0.0..=1.0`, so the rounded per-mille is in
/// `0..=1000`.
fn correction_from_factor(factor: f32) -> Correction {
    Correction::Factor((factor * 1000.0 + 0.5) as u16)
}
