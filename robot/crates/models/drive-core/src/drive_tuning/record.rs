//! Versioned, checksummed record codec and field-table validation for the
//! Drive Tuning record.

use super::{
    constants::{
        MAX_DEFAULT_STOP_TIME_MS, MAX_STOP_TIME_PLAUSIBLE_MS, MIN_DEFAULT_STOP_TIME_MS, MIN_STOP_TIME_PLAUSIBLE_MS,
        PLAUSIBLE_MAX_MOTION_ONSET_RATE_DEG_PER_MS, PLAUSIBLE_MAX_MOTION_ONSET_RATE_REVS_PER_MS,
        PLAUSIBLE_MAX_REST_DELTA_DEG, PLAUSIBLE_MAX_STILL_ACCEL_RESIDUAL_G, PLAUSIBLE_MAX_STILL_GYRO_DPS,
        PLAUSIBLE_MAX_STOP_OBSERVE_RATE_DEG_PER_MS, PLAUSIBLE_MAX_STOP_OBSERVE_RATE_REVS_PER_MS,
        PLAUSIBLE_MAX_STRAIGHT_IMU_KD, PLAUSIBLE_MAX_STRAIGHT_IMU_KI, PLAUSIBLE_MAX_STRAIGHT_IMU_KP,
        PLAUSIBLE_MIN_FINE_STOP_OBSERVE_RATE_DEG_PER_MS, PLAUSIBLE_MIN_MOTION_ONSET_RATE_DEG_PER_MS,
        PLAUSIBLE_MIN_MOTION_ONSET_RATE_REVS_PER_MS, PLAUSIBLE_MIN_REST_DELTA_DEG,
        PLAUSIBLE_MIN_STILL_ACCEL_RESIDUAL_G, PLAUSIBLE_MIN_STILL_GYRO_DPS, PLAUSIBLE_MIN_STOP_OBSERVE_RATE_DEG_PER_MS,
        PLAUSIBLE_MIN_STOP_OBSERVE_RATE_REVS_PER_MS, PLAUSIBLE_MIN_STRAIGHT_IMU_KD, PLAUSIBLE_MIN_STRAIGHT_IMU_KI,
        PLAUSIBLE_MIN_STRAIGHT_IMU_KP,
    },
    vocabulary::{EncodeError, RecordError, TuningField},
};
use crate::tuning::DriveTuning;

// ── Record format constants ──────────────────────────────────────────────────

/// Format version this module writes.
///
/// Version 2 keeps the 70-byte layout and fields unchanged but changes the
/// meaning and provenance of the stillness thresholds and heading gains: the
/// thresholds are derived from the static rest lower bound covered by measured
/// post-motion **Braked Rest** samples, and the heading gains are identified at
/// the operating speed and validated by a forward-then-reverse verification
/// drive. A version 1 record was derived from the static-only method, so those
/// values must not load silently; any other version is rejected rather than
/// guessed at. A later record section (for example arc tuning) bumps this
/// version and the encoded length.
pub const DRIVE_TUNING_RECORD_VERSION: u8 = 2;

/// The fixed encoded length of a [`DriveTuningRecord`], in bytes.
pub const DRIVE_TUNING_RECORD_ENCODED_LEN: usize = CHECKSUM_OFFSET + CHECKSUM_ENCODED_LEN;

/// Offset of the format version byte.
const VERSION_OFFSET: usize = 0;

/// Offset of the encoded length header (`u16`).
const LENGTH_OFFSET: usize = 1;

/// Offset of the Calibration Run Id (`u32`).
const RUN_ID_OFFSET: usize = 3;

/// Offset of the source Motor Calibration Run Id (`u32`).
const SOURCE_MOTOR_RUN_ID_OFFSET: usize = 7;

/// Offset of the source Calibration Floor byte.
const SOURCE_MOTOR_FLOOR_OFFSET: usize = 11;

/// Offset of the first calibrated field.
const FIELDS_OFFSET: usize = 12;

/// Encoded length of one calibrated `f32` field, in bytes.
const FIELD_ENCODED_LEN: usize = 4;

/// Number of calibrated fields stored in the record.
const CALIBRATED_FIELD_COUNT: usize = 14;

/// Offset of the integrity checksum.
const CHECKSUM_OFFSET: usize = FIELDS_OFFSET + CALIBRATED_FIELD_COUNT * FIELD_ENCODED_LEN;

/// Encoded length of the integrity checksum, in bytes.
const CHECKSUM_ENCODED_LEN: usize = 2;

/// The encoded length header value written by this version.
const RECORD_ENCODED_LEN_U16: u16 = 70;

// ── Record ───────────────────────────────────────────────────────────────────

/// A versioned, checksummed per-robot drive tuning record.
///
/// Built with [`Self::new`], which validates the non-zero ids, the source floor
/// and every calibrated field's plausibility band, and normalises the step
/// effort ladder to the source floor. [`Self::encode`] writes the fixed
/// [`DRIVE_TUNING_RECORD_ENCODED_LEN`] bytes and [`Self::decode`] rejects every
/// malformed, unsupported, corrupt or implausible record.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DriveTuningRecord {
    /// Non-zero Calibration Run Id that produced this record.
    run_id: u32,
    /// Non-zero Motor Calibration Run Id whose floor the calibration consumed.
    source_motor_run_id: u32,
    /// Calibration Floor recorded from the source Motor Calibration Curve.
    source_motor_floor_percent: u8,
    /// Calibrated tuning normalised to the source motor floor.
    tuning: DriveTuning,
}

impl DriveTuningRecord {
    /// Build a record from the calibration run id, the source Motor Calibration
    /// run id/floor and the calibrated tuning.
    ///
    /// The input tuning's step effort ladder is ignored and re-derived from
    /// `source_motor_floor_percent` through
    /// [`DriveTuning::with_motor_floor`]; every other calibrated field is
    /// validated against its plausibility band.
    ///
    /// # Errors
    ///
    /// Returns [`RecordError::MissingRunId`] or
    /// [`RecordError::MissingSourceMotorRunId`] for a zero id,
    /// [`RecordError::SourceMotorFloorOutOfRange`] for a floor above 100, and
    /// the typed field errors for a non-finite or out-of-band calibrated value
    /// or inconsistent stop bounds/gates.
    pub fn new(
        run_id: u32,
        source_motor_run_id: u32,
        source_motor_floor_percent: u8,
        tuning: DriveTuning,
    ) -> Result<Self, RecordError> {
        if run_id == 0 {
            return Err(RecordError::MissingRunId);
        }
        if source_motor_run_id == 0 {
            return Err(RecordError::MissingSourceMotorRunId);
        }
        if source_motor_floor_percent > 100 {
            return Err(RecordError::SourceMotorFloorOutOfRange {
                found: source_motor_floor_percent,
            });
        }
        let tuning = tuning.with_motor_floor(Some(source_motor_floor_percent));
        validate_calibrated_tuning(tuning)?;
        Ok(Self {
            run_id,
            source_motor_run_id,
            source_motor_floor_percent,
            tuning,
        })
    }

    /// The Calibration Run Id of this record.
    #[must_use]
    pub const fn run_id(&self) -> u32 {
        self.run_id
    }

    /// The source Motor Calibration Run Id this record was calibrated against.
    #[must_use]
    pub const fn source_motor_run_id(&self) -> u32 {
        self.source_motor_run_id
    }

    /// The source Calibration Floor this record was calibrated against (whole
    /// percent).
    #[must_use]
    pub const fn source_motor_floor_percent(&self) -> u8 {
        self.source_motor_floor_percent
    }

    /// The calibrated tuning normalised to the source motor floor.
    #[must_use]
    pub const fn tuning(&self) -> DriveTuning {
        self.tuning
    }

    /// Whether the record is stale for a loaded Motor Calibration run id.
    ///
    /// A missing motor calibration (`None`) or a different run id is stale.
    #[must_use]
    pub const fn is_stale_for(&self, loaded_motor_run_id: Option<u32>) -> bool {
        match loaded_motor_run_id {
            Some(run_id) => run_id != self.source_motor_run_id,
            None => true,
        }
    }

    /// Resolve the tuning for the loaded motor calibration, or `None` when the
    /// record is stale.
    ///
    /// The step effort ladder is re-derived from the loaded floor when it is
    /// supplied, otherwise from the record's source floor.
    #[must_use]
    pub const fn resolve(
        &self,
        loaded_motor_run_id: Option<u32>,
        loaded_motor_floor_percent: Option<u8>,
    ) -> Option<DriveTuning> {
        if self.is_stale_for(loaded_motor_run_id) {
            return None;
        }
        let floor = match loaded_motor_floor_percent {
            Some(floor) => floor,
            None => self.source_motor_floor_percent,
        };
        Some(self.tuning.with_motor_floor(Some(floor)))
    }

    /// Encode the record into `out`, returning the bytes written.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] when `out` is shorter than
    /// [`DRIVE_TUNING_RECORD_ENCODED_LEN`]. On success exactly that many bytes
    /// are written.
    pub fn encode(&self, out: &mut [u8]) -> Result<usize, EncodeError> {
        if out.len() < DRIVE_TUNING_RECORD_ENCODED_LEN {
            return Err(EncodeError::BufferTooSmall {
                needed: DRIVE_TUNING_RECORD_ENCODED_LEN,
            });
        }
        out[VERSION_OFFSET] = DRIVE_TUNING_RECORD_VERSION;
        out[LENGTH_OFFSET..LENGTH_OFFSET + 2].copy_from_slice(&RECORD_ENCODED_LEN_U16.to_le_bytes());
        out[RUN_ID_OFFSET..RUN_ID_OFFSET + 4].copy_from_slice(&self.run_id.to_le_bytes());
        out[SOURCE_MOTOR_RUN_ID_OFFSET..SOURCE_MOTOR_RUN_ID_OFFSET + 4]
            .copy_from_slice(&self.source_motor_run_id.to_le_bytes());
        out[SOURCE_MOTOR_FLOOR_OFFSET] = self.source_motor_floor_percent;

        for field in &CALIBRATED_FIELDS {
            let value = (field.get)(&self.tuning);
            let offset = field.offset;
            out[offset..offset + FIELD_ENCODED_LEN].copy_from_slice(&value.to_bits().to_le_bytes());
        }
        let checksum = crc16(&out[..CHECKSUM_OFFSET]);
        out[CHECKSUM_OFFSET..DRIVE_TUNING_RECORD_ENCODED_LEN].copy_from_slice(&checksum.to_le_bytes());
        Ok(DRIVE_TUNING_RECORD_ENCODED_LEN)
    }

    /// Decode a record from exactly [`DRIVE_TUNING_RECORD_ENCODED_LEN`] bytes.
    ///
    /// # Errors
    ///
    /// Returns [`RecordError::Length`] for a wrong length,
    /// [`RecordError::UnsupportedVersion`] for an unknown format version,
    /// [`RecordError::LengthHeaderMismatch`] for a mismatched length header,
    /// [`RecordError::ChecksumMismatch`] for a corrupt payload,
    /// [`RecordError::MissingRunId`] / [`RecordError::MissingSourceMotorRunId`]
    /// for a zero id, [`RecordError::SourceMotorFloorOutOfRange`] for a floor
    /// above 100, and the typed field errors for a non-finite or out-of-band
    /// stored value or inconsistent stop bounds/gates. A rejected record is
    /// never partially decoded.
    pub fn decode(bytes: &[u8]) -> Result<Self, RecordError> {
        if bytes.len() != DRIVE_TUNING_RECORD_ENCODED_LEN {
            return Err(RecordError::Length { actual: bytes.len() });
        }
        let version = bytes[VERSION_OFFSET];
        if version != DRIVE_TUNING_RECORD_VERSION {
            return Err(RecordError::UnsupportedVersion { found: version });
        }
        let declared = u16_at(bytes, LENGTH_OFFSET);
        if declared != RECORD_ENCODED_LEN_U16 {
            return Err(RecordError::LengthHeaderMismatch {
                declared,
                expected: DRIVE_TUNING_RECORD_ENCODED_LEN,
            });
        }
        let expected = crc16(&bytes[..CHECKSUM_OFFSET]);
        let found = u16_at(bytes, CHECKSUM_OFFSET);
        if expected != found {
            return Err(RecordError::ChecksumMismatch { expected, found });
        }
        let run_id = u32_at(bytes, RUN_ID_OFFSET);
        if run_id == 0 {
            return Err(RecordError::MissingRunId);
        }
        let source_motor_run_id = u32_at(bytes, SOURCE_MOTOR_RUN_ID_OFFSET);
        if source_motor_run_id == 0 {
            return Err(RecordError::MissingSourceMotorRunId);
        }
        let source_motor_floor_percent = bytes[SOURCE_MOTOR_FLOOR_OFFSET];
        if source_motor_floor_percent > 100 {
            return Err(RecordError::SourceMotorFloorOutOfRange {
                found: source_motor_floor_percent,
            });
        }

        let mut tuning = DriveTuning::DEFAULT;
        for field in &CALIBRATED_FIELDS {
            let value = f32_at(bytes, field.offset);
            (field.set)(&mut tuning, value);
        }
        validate_calibrated_tuning(tuning)?;
        tuning = tuning.with_motor_floor(Some(source_motor_floor_percent));
        Ok(Self {
            run_id,
            source_motor_run_id,
            source_motor_floor_percent,
            tuning,
        })
    }
}

/// One calibrated `f32` field in the stored record: its typed identity, byte
/// offset, plausibility band, accessors and optional cross-field invariant.
struct CalibratedField {
    /// Typed field identity used by validation errors.
    field: TuningField,
    /// Byte offset of the little-endian `f32` in the encoded record.
    offset: usize,
    /// Smallest plausible value, inclusive.
    min: f32,
    /// Largest plausible value, inclusive.
    max: f32,
    /// Read the field from a tuning value.
    get: fn(&DriveTuning) -> f32,
    /// Write the field into a tuning value.
    set: fn(&mut DriveTuning, f32),
    /// Cross-field invariant checked after this field's band.
    invariant: Option<fn(DriveTuning) -> Result<(), RecordError>>,
}

/// The calibrated fields in record order, shared by encode, decode and
/// validation.
const CALIBRATED_FIELDS: [CalibratedField; CALIBRATED_FIELD_COUNT] = [
    CalibratedField {
        field: TuningField::StillAccelResidualG,
        offset: FIELDS_OFFSET,
        min: PLAUSIBLE_MIN_STILL_ACCEL_RESIDUAL_G,
        max: PLAUSIBLE_MAX_STILL_ACCEL_RESIDUAL_G,
        get: |tuning| tuning.still_accel_residual_g,
        set: |tuning, value| tuning.still_accel_residual_g = value,
        invariant: None,
    },
    CalibratedField {
        field: TuningField::StillGyroDps,
        offset: FIELDS_OFFSET + FIELD_ENCODED_LEN,
        min: PLAUSIBLE_MIN_STILL_GYRO_DPS,
        max: PLAUSIBLE_MAX_STILL_GYRO_DPS,
        get: |tuning| tuning.still_gyro_dps,
        set: |tuning, value| tuning.still_gyro_dps = value,
        invariant: None,
    },
    CalibratedField {
        field: TuningField::RestDeltaDeg,
        offset: FIELDS_OFFSET + 2 * FIELD_ENCODED_LEN,
        min: PLAUSIBLE_MIN_REST_DELTA_DEG,
        max: PLAUSIBLE_MAX_REST_DELTA_DEG,
        get: |tuning| tuning.rest_delta_deg,
        set: |tuning, value| tuning.rest_delta_deg = value,
        invariant: None,
    },
    CalibratedField {
        field: TuningField::DefaultStopTimeMs,
        offset: FIELDS_OFFSET + 3 * FIELD_ENCODED_LEN,
        min: MIN_DEFAULT_STOP_TIME_MS,
        max: MAX_DEFAULT_STOP_TIME_MS,
        get: |tuning| tuning.default_stop_time_ms,
        set: |tuning, value| tuning.default_stop_time_ms = value,
        invariant: None,
    },
    CalibratedField {
        field: TuningField::MinStopTimeMs,
        offset: FIELDS_OFFSET + 4 * FIELD_ENCODED_LEN,
        min: MIN_STOP_TIME_PLAUSIBLE_MS,
        max: MAX_STOP_TIME_PLAUSIBLE_MS,
        get: |tuning| tuning.min_stop_time_ms,
        set: |tuning, value| tuning.min_stop_time_ms = value,
        invariant: None,
    },
    CalibratedField {
        field: TuningField::MaxStopTimeMs,
        offset: FIELDS_OFFSET + 5 * FIELD_ENCODED_LEN,
        min: MIN_STOP_TIME_PLAUSIBLE_MS,
        max: MAX_STOP_TIME_PLAUSIBLE_MS,
        get: |tuning| tuning.max_stop_time_ms,
        set: |tuning, value| tuning.max_stop_time_ms = value,
        invariant: Some(check_stop_time_order),
    },
    CalibratedField {
        field: TuningField::MinStopObserveRateDegPerMs,
        offset: FIELDS_OFFSET + 6 * FIELD_ENCODED_LEN,
        min: PLAUSIBLE_MIN_STOP_OBSERVE_RATE_DEG_PER_MS,
        max: PLAUSIBLE_MAX_STOP_OBSERVE_RATE_DEG_PER_MS,
        get: |tuning| tuning.min_stop_observe_rate_deg_per_ms,
        set: |tuning, value| tuning.min_stop_observe_rate_deg_per_ms = value,
        invariant: None,
    },
    CalibratedField {
        field: TuningField::MinStopObserveRateRevsPerMs,
        offset: FIELDS_OFFSET + 7 * FIELD_ENCODED_LEN,
        min: PLAUSIBLE_MIN_STOP_OBSERVE_RATE_REVS_PER_MS,
        max: PLAUSIBLE_MAX_STOP_OBSERVE_RATE_REVS_PER_MS,
        get: |tuning| tuning.min_stop_observe_rate_revs_per_ms,
        set: |tuning, value| tuning.min_stop_observe_rate_revs_per_ms = value,
        invariant: None,
    },
    CalibratedField {
        field: TuningField::FineStopObserveRateDegPerMs,
        offset: FIELDS_OFFSET + 8 * FIELD_ENCODED_LEN,
        min: PLAUSIBLE_MIN_FINE_STOP_OBSERVE_RATE_DEG_PER_MS,
        max: PLAUSIBLE_MAX_STOP_OBSERVE_RATE_DEG_PER_MS,
        get: |tuning| tuning.fine_stop_observe_rate_deg_per_ms,
        set: |tuning, value| tuning.fine_stop_observe_rate_deg_per_ms = value,
        invariant: Some(check_fine_stop_gate),
    },
    CalibratedField {
        field: TuningField::MotionOnsetRateDegPerMs,
        offset: FIELDS_OFFSET + 9 * FIELD_ENCODED_LEN,
        min: PLAUSIBLE_MIN_MOTION_ONSET_RATE_DEG_PER_MS,
        max: PLAUSIBLE_MAX_MOTION_ONSET_RATE_DEG_PER_MS,
        get: |tuning| tuning.motion_onset_rate_deg_per_ms,
        set: |tuning, value| tuning.motion_onset_rate_deg_per_ms = value,
        invariant: None,
    },
    CalibratedField {
        field: TuningField::MotionOnsetRateRevsPerMs,
        offset: FIELDS_OFFSET + 10 * FIELD_ENCODED_LEN,
        min: PLAUSIBLE_MIN_MOTION_ONSET_RATE_REVS_PER_MS,
        max: PLAUSIBLE_MAX_MOTION_ONSET_RATE_REVS_PER_MS,
        get: |tuning| tuning.motion_onset_rate_revs_per_ms,
        set: |tuning, value| tuning.motion_onset_rate_revs_per_ms = value,
        invariant: None,
    },
    CalibratedField {
        field: TuningField::StraightImuKp,
        offset: FIELDS_OFFSET + 11 * FIELD_ENCODED_LEN,
        min: PLAUSIBLE_MIN_STRAIGHT_IMU_KP,
        max: PLAUSIBLE_MAX_STRAIGHT_IMU_KP,
        get: |tuning| tuning.straight_imu_kp,
        set: |tuning, value| tuning.straight_imu_kp = value,
        invariant: None,
    },
    CalibratedField {
        field: TuningField::StraightImuKi,
        offset: FIELDS_OFFSET + 12 * FIELD_ENCODED_LEN,
        min: PLAUSIBLE_MIN_STRAIGHT_IMU_KI,
        max: PLAUSIBLE_MAX_STRAIGHT_IMU_KI,
        get: |tuning| tuning.straight_imu_ki,
        set: |tuning, value| tuning.straight_imu_ki = value,
        invariant: None,
    },
    CalibratedField {
        field: TuningField::StraightImuKd,
        offset: FIELDS_OFFSET + 13 * FIELD_ENCODED_LEN,
        min: PLAUSIBLE_MIN_STRAIGHT_IMU_KD,
        max: PLAUSIBLE_MAX_STRAIGHT_IMU_KD,
        get: |tuning| tuning.straight_imu_kd,
        set: |tuning, value| tuning.straight_imu_kd = value,
        invariant: None,
    },
];

/// Check the stored stop-time bounds keep `min <= default <= max`.
fn check_stop_time_order(tuning: DriveTuning) -> Result<(), RecordError> {
    if tuning.min_stop_time_ms > tuning.default_stop_time_ms || tuning.default_stop_time_ms > tuning.max_stop_time_ms {
        return Err(RecordError::InconsistentStopTimes);
    }
    Ok(())
}

/// Check the fine stop-observation gate does not exceed the rotation gate.
fn check_fine_stop_gate(tuning: DriveTuning) -> Result<(), RecordError> {
    if tuning.fine_stop_observe_rate_deg_per_ms > tuning.min_stop_observe_rate_deg_per_ms {
        return Err(RecordError::FineStopGateAboveRotationGate);
    }
    Ok(())
}

/// Check a derived `DriveTuning` field against a plausibility band for the
/// record.
fn check_record_field(field: TuningField, value: f32, min: f32, max: f32) -> Result<(), RecordError> {
    if !value.is_finite() {
        return Err(RecordError::NonFinite { field });
    }
    if !(min..=max).contains(&value) {
        return Err(RecordError::OutOfRange { field });
    }
    Ok(())
}

/// Validate every calibrated field of a tuning for the record.
fn validate_calibrated_tuning(tuning: DriveTuning) -> Result<(), RecordError> {
    for field in &CALIBRATED_FIELDS {
        let value = (field.get)(&tuning);
        check_record_field(field.field, value, field.min, field.max)?;
        if let Some(check) = field.invariant {
            check(tuning)?;
        }
    }
    Ok(())
}

/// Read a little-endian `u16` at `offset`.
const fn u16_at(bytes: &[u8], offset: usize) -> u16 {
    u16::from_le_bytes([bytes[offset], bytes[offset + 1]])
}

/// Read a little-endian `u32` at `offset`.
const fn u32_at(bytes: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes([bytes[offset], bytes[offset + 1], bytes[offset + 2], bytes[offset + 3]])
}

/// Read a little-endian `f32` bit pattern at `offset`.
const fn f32_at(bytes: &[u8], offset: usize) -> f32 {
    f32::from_bits(u32_at(bytes, offset))
}

/// CRC-16/CCITT-FALSE checksum over `bytes`.
fn crc16(bytes: &[u8]) -> u16 {
    let mut crc = 0xFFFF_u16;
    for &byte in bytes {
        crc ^= u16::from(byte) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}
