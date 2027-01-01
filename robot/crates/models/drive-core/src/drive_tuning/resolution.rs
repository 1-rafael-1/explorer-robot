//! Applied Drive Tuning resolution against the loaded Motor Calibration
//! identity and floor.

use super::record::DriveTuningRecord;
use crate::tuning::DriveTuning;

/// Where a resolved [`DriveTuning`] came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DriveTuningSource {
    /// A valid calibrated record that matches the loaded motor calibration.
    Record,
    /// No valid record is loaded; compiled defaults are applied.
    Defaults,
    /// The record's source Motor Calibration run id differs from the loaded one;
    /// compiled defaults are applied.
    StaleMotorCalibration,
}

/// The applied tuning and its provenance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ResolvedDriveTuning {
    /// The resolved tuning for the intents.
    pub tuning: DriveTuning,
    /// Where the tuning came from.
    pub source: DriveTuningSource,
}

/// Resolve the applied drive tuning from an optional loaded record and the
/// loaded Motor Calibration identity/floor.
///
/// A valid record whose source Motor Calibration run id matches the loaded run
/// id is used, with its step effort ladder re-derived from the loaded floor (or
/// the record's source floor when no floor is supplied). A missing record or a
/// stale record falls back to [`DriveTuning::DEFAULT`] with the loaded floor's
/// step ladder.
#[must_use]
pub const fn resolve_drive_tuning(
    record: Option<&DriveTuningRecord>,
    loaded_motor_run_id: Option<u32>,
    loaded_motor_floor_percent: Option<u8>,
) -> ResolvedDriveTuning {
    let defaults = DriveTuning::DEFAULT.with_motor_floor(loaded_motor_floor_percent);
    match record {
        None => ResolvedDriveTuning {
            tuning: defaults,
            source: DriveTuningSource::Defaults,
        },
        Some(record) => match record.resolve(loaded_motor_run_id, loaded_motor_floor_percent) {
            Some(tuning) => ResolvedDriveTuning {
                tuning,
                source: DriveTuningSource::Record,
            },
            None => ResolvedDriveTuning {
                tuning: defaults,
                source: DriveTuningSource::StaleMotorCalibration,
            },
        },
    }
}
