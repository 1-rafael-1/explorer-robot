//! Host tests for resolved per-robot drive tuning, the versioned tuning record
//! and the bounded commissioning derivation functions.
//!
//! Every assertion checks a literal worked example or a typed rejection; the
//! default tuning is compared against the compiled constants and the default
//! intents are checked to stay unchanged.

use drive_core::{
    BodyMotion, BodyMotionSample, DirectionalDistanceScale, DistanceScale, DriveDirection, DriveDistanceKind,
    DriveTuning, EncoderSample, Intent, IntentAction, IntentParams, Observation, RotationDirection, RotationMotion,
    StopModel, YawSample,
    drive_tuning::{
        BrakeStopSample, DRIVE_TUNING_RECORD_ENCODED_LEN, DRIVE_TUNING_RECORD_VERSION, DerivationError,
        DriveTuningPhases, DriveTuningRecord, DriveTuningSource, EncodeError, HeadingGainTuning, HeadingPlantSample,
        MAX_REST_CAPTURE_SAMPLES, MIN_POST_MOTION_REST_WINDOWS, MIN_REST_CAPTURE_SAMPLES, MotionOnsetTuning,
        PLAUSIBLE_MIN_STILL_ACCEL_RESIDUAL_G, PLAUSIBLE_MIN_STILL_GYRO_DPS, POST_MOTION_REST_PEAK_HEADROOM,
        POST_MOTION_REST_START_MS, POST_MOTION_REST_WINDOW_MS, POST_MOTION_WINDOW_MAX_REST_ACCEL_RESIDUAL_G,
        POST_MOTION_WINDOW_MAX_REST_GYRO_DPS, PostMotionRestSample, RecordError, RestCaptureSample, StepBurstSample,
        StillTuning, StopTuning, TuningField, covering_post_motion_still_tuning, covering_still_tuning,
        derive_combined_still_tuning, derive_heading_gains, derive_heading_plant_gain,
        derive_landing_stop_still_tuning, derive_motion_onset_tuning, derive_post_motion_still_tuning,
        derive_still_tuning, derive_stop_tuning, heading_gains_for_plant, identify_heading_plant,
        is_post_motion_rest_sample, landing_stop_still_tuning, post_motion_still_tuning, resolve_drive_tuning,
        verify_heading_gains,
    },
    tuning::{
        DEFAULT_STOP_TIME_MS, FINE_STOP_OBSERVE_RATE_DEG_PER_MS, MAX_STOP_TIME_MS, MIN_STOP_OBSERVE_RATE_DEG_PER_MS,
        MIN_STOP_OBSERVE_RATE_REVS_PER_MS, MIN_STOP_TIME_MS, MOTION_ONSET_RATE_DEG_PER_MS,
        MOTION_ONSET_RATE_REVS_PER_MS, REST_DELTA_DEG, STEP_SPEED_MAX, STEP_SPEED_MIN, STEP_SPEED_START,
        STILL_ACCEL_RESIDUAL_G, STILL_GYRO_DPS, STRAIGHT_IMU_KD, STRAIGHT_IMU_KI, STRAIGHT_IMU_KP,
    },
};

/// Every scenario starts at this instant.
const START_MS: u64 = 1_000;
/// Forward motion.
const FORWARD: DriveDirection = DriveDirection::Forward;
/// Clockwise rotation.
const CW: RotationDirection = RotationDirection::Clockwise;
/// A stationary turn at 60 % rotation speed.
const SPEED_60: RotationMotion = RotationMotion::Stationary { speed: 60 };

/// Offset of the checksum in an encoded record.
const CHECKSUM_OFFSET: usize = DRIVE_TUNING_RECORD_ENCODED_LEN - 2;
/// Offset of the first calibrated field in an encoded record.
const FIELDS_OFFSET: usize = 12;

/// Assert two floats are the worked-example value.
fn assert_close(actual: f32, expected: f32) {
    assert!((actual - expected).abs() < 1e-4, "expected {expected}, got {actual}");
}

/// Ten counts per centimetre, enough for the straight tests.
fn scale() -> DirectionalDistanceScale {
    let scale = match DistanceScale::from_counts_per_cm(10.0) {
        Ok(scale) => scale,
        Err(error) => panic!("10 counts/cm must be inside the plausibility band: {error:?}"),
    };
    DirectionalDistanceScale::new(Some(scale), Some(scale))
}

/// A straight distance parameter set.
fn straight(distance_cm: f32, speed: u8) -> IntentParams {
    IntentParams::DriveDistance {
        kind: DriveDistanceKind::Straight { distance_cm },
        direction: FORWARD,
        speed,
        scale: scale(),
        approach_floor: 0,
    }
}

/// A stationary rotation parameter set.
const fn rotate(degrees: f32, direction: RotationDirection) -> IntentParams {
    IntentParams::RotateExact {
        degrees,
        direction,
        motion: SPEED_60,
        directional_distance_scale: DirectionalDistanceScale::nominal(),
    }
}

/// An encoder sample.
const fn encoder(left: u16, right: u16, timestamp_ms: u64) -> Option<EncoderSample> {
    Some(EncoderSample {
        left,
        right,
        timestamp_ms,
    })
}

/// A yaw sample.
const fn yaw_sample(yaw_deg: f32, timestamp_ms: u64) -> YawSample {
    YawSample { yaw_deg, timestamp_ms }
}

/// One observation with optional encoder, yaw and body motion.
const fn observation(
    now_ms: u64,
    encoder: Option<EncoderSample>,
    yaw: Option<YawSample>,
    body_motion: Option<BodyMotionSample>,
) -> Observation {
    Observation {
        now_ms,
        encoder,
        yaw,
        body_motion,
    }
}

/// A yaw table feed sampled at the 20 ms IMU cadence, holding the newest value.
fn sampled_yaw(entries: &[(u64, f32)]) -> impl FnMut(u64) -> Option<YawSample> + '_ {
    let mut next_sample_ms = 0_u64;
    move |now_ms| {
        if now_ms < next_sample_ms {
            return None;
        }
        let (_, yaw_deg) = entries.iter().take_while(|(entry_ms, _)| *entry_ms <= now_ms).last()?;
        next_sample_ms = now_ms.saturating_add(20);
        Some(YawSample {
            yaw_deg: *yaw_deg,
            timestamp_ms: now_ms,
        })
    }
}

/// Run an intent until `Finished`, returning the actions and finish time.
fn run_intent(
    intent: &mut Intent,
    start_ms: u64,
    mut sample_at: impl FnMut(u64) -> Option<YawSample>,
) -> (Vec<IntentAction>, u64) {
    let mut now_ms = start_ms;
    let mut actions = Vec::new();
    loop {
        let step = intent.step(&observation(now_ms, None, sample_at(now_ms), None));
        actions.push(step.action);
        match step.action {
            IntentAction::WaitUntil { deadline_ms } => now_ms = deadline_ms,
            IntentAction::Finished => return (actions, now_ms),
            IntentAction::SetTracks { .. }
            | IntentAction::CorrectionStep { .. }
            | IntentAction::BrakeAll
            | IntentAction::CoastAll => {}
        }
        assert!(actions.len() < 5_000, "intent did not reach Finished");
    }
}

/// The Correction Steps in emission order.
fn correction_steps(actions: &[IntentAction]) -> Vec<(i8, i8)> {
    actions
        .iter()
        .filter_map(|action| match action {
            IntentAction::CorrectionStep { left, right } => Some((*left, *right)),
            _ => None,
        })
        .collect()
}

// ── DriveTuning defaults and motor-floor derivation ──────────────────────────

#[test]
fn default_tuning_equals_the_compiled_constants() {
    let tuning = DriveTuning::DEFAULT;
    assert_close(tuning.still_accel_residual_g, STILL_ACCEL_RESIDUAL_G);
    assert_close(tuning.still_gyro_dps, STILL_GYRO_DPS);
    assert_close(tuning.rest_delta_deg, REST_DELTA_DEG);
    assert_close(tuning.default_stop_time_ms, DEFAULT_STOP_TIME_MS);
    assert_close(tuning.min_stop_time_ms, MIN_STOP_TIME_MS);
    assert_close(tuning.max_stop_time_ms, MAX_STOP_TIME_MS);
    assert_close(
        tuning.min_stop_observe_rate_deg_per_ms,
        MIN_STOP_OBSERVE_RATE_DEG_PER_MS,
    );
    assert_close(
        tuning.min_stop_observe_rate_revs_per_ms,
        MIN_STOP_OBSERVE_RATE_REVS_PER_MS,
    );
    assert_close(
        tuning.fine_stop_observe_rate_deg_per_ms,
        FINE_STOP_OBSERVE_RATE_DEG_PER_MS,
    );
    assert_close(tuning.motion_onset_rate_deg_per_ms, MOTION_ONSET_RATE_DEG_PER_MS);
    assert_close(tuning.motion_onset_rate_revs_per_ms, MOTION_ONSET_RATE_REVS_PER_MS);
    assert_eq!(tuning.step_speed_start, STEP_SPEED_START);
    assert_eq!(tuning.step_speed_min, STEP_SPEED_MIN);
    assert_eq!(tuning.step_speed_max, STEP_SPEED_MAX);
    assert_close(tuning.straight_imu_kp, STRAIGHT_IMU_KP);
    assert_close(tuning.straight_imu_ki, STRAIGHT_IMU_KI);
    assert_close(tuning.straight_imu_kd, STRAIGHT_IMU_KD);
    assert_eq!(tuning, DriveTuning::default());
}

#[test]
#[allow(clippy::similar_names)]
fn with_motor_floor_derives_the_step_ladder_and_clamps() {
    let floor_50 = DriveTuning::DEFAULT.with_motor_floor(Some(50));
    assert_eq!(floor_50.step_speed_start, 55);
    assert_eq!(floor_50.step_speed_min, 45);
    assert_eq!(floor_50.step_speed_max, 80);
    assert_eq!(floor_50.straight_imu_kp, DriveTuning::DEFAULT.straight_imu_kp);

    let floor_0 = DriveTuning::DEFAULT.with_motor_floor(Some(0));
    assert_eq!(floor_0.step_speed_start, 5);
    assert_eq!(floor_0.step_speed_min, 0);
    assert_eq!(floor_0.step_speed_max, 30);

    let floor_100 = DriveTuning::DEFAULT.with_motor_floor(Some(100));
    assert_eq!(floor_100.step_speed_start, 100);
    assert_eq!(floor_100.step_speed_min, 95);
    assert_eq!(floor_100.step_speed_max, 100);

    let floor_over = DriveTuning::DEFAULT.with_motor_floor(Some(250));
    assert_eq!(floor_over, floor_100);

    assert_eq!(DriveTuning::DEFAULT.with_motor_floor(None), DriveTuning::DEFAULT);
}

#[test]
fn step_effort_response_uses_the_tuned_ladder() {
    assert_eq!(DriveTuning::DEFAULT.start_effort_for_step_response(1.0), 55);
    assert_eq!(DriveTuning::DEFAULT.start_effort_for_step_response(1.25), 55);
    assert_eq!(DriveTuning::DEFAULT.start_effort_for_step_response(1.5), 45);
    assert_eq!(DriveTuning::DEFAULT.start_effort_for_step_response(2.0), 45);
    assert_eq!(DriveTuning::DEFAULT.start_effort_for_step_response(1.375), 50);

    let tuned = DriveTuning::DEFAULT.with_motor_floor(Some(60));
    assert_eq!(tuned.start_effort_for_step_response(1.0), 65);
    assert_eq!(tuned.start_effort_for_step_response(1.375), 60);
    assert_eq!(tuned.start_effort_for_step_response(1.5), 55);
}

// ── Record codec and validation ──────────────────────────────────────────────

/// A calibrated tuning different from the compiled defaults but inside every
/// plausibility band.
fn calibrated_tuning() -> DriveTuning {
    DriveTuning {
        rest_delta_deg: 0.3,
        default_stop_time_ms: 90.0,
        min_stop_time_ms: 25.0,
        max_stop_time_ms: 260.0,
        straight_imu_kp: 2.4,
        straight_imu_ki: 0.8,
        straight_imu_kd: 0.6,
        ..DriveTuning::DEFAULT
    }
}

/// A valid encoded record for the sample tuning.
fn sample_record() -> DriveTuningRecord {
    match DriveTuningRecord::new(7, 11, 50, calibrated_tuning()) {
        Ok(record) => record,
        Err(error) => panic!("sample record must be valid: {error:?}"),
    }
}

/// CRC-16/CCITT-FALSE used by the record format, duplicated in the test to
/// re-sign deliberately malformed records.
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

/// Recompute the checksum after a test mutates record bytes.
fn resign(bytes: &mut [u8]) {
    let checksum = crc16(&bytes[..CHECKSUM_OFFSET]);
    bytes[CHECKSUM_OFFSET..].copy_from_slice(&checksum.to_le_bytes());
}

/// Overwrite one little-endian `f32` field in a test record buffer.
fn write_f32(bytes: &mut [u8], field_index: usize, value: f32) {
    let offset = FIELDS_OFFSET + field_index * 4;
    bytes[offset..offset + 4].copy_from_slice(&value.to_bits().to_le_bytes());
}

/// Encode the sample record into a fixed buffer.
fn encoded_sample() -> [u8; DRIVE_TUNING_RECORD_ENCODED_LEN] {
    let record = sample_record();
    let mut bytes = [0_u8; DRIVE_TUNING_RECORD_ENCODED_LEN];
    match record.encode(&mut bytes) {
        Ok(written) if written == DRIVE_TUNING_RECORD_ENCODED_LEN => bytes,
        other => panic!("sample record encoding must write {DRIVE_TUNING_RECORD_ENCODED_LEN} bytes: {other:?}"),
    }
}

#[test]
fn record_round_trips_and_resolves_against_the_motor_calibration() {
    let record = sample_record();
    assert_eq!(record.run_id(), 7);
    assert_eq!(record.source_motor_run_id(), 11);
    assert_eq!(record.source_motor_floor_percent(), 50);
    assert_eq!(record.tuning().step_speed_start, 55);
    assert_eq!(record.tuning().step_speed_min, 45);
    assert_eq!(record.tuning().step_speed_max, 80);
    assert_close(record.tuning().rest_delta_deg, 0.3);

    let bytes = encoded_sample();
    let decoded = match DriveTuningRecord::decode(&bytes) {
        Ok(decoded) => decoded,
        Err(error) => panic!("valid record must decode: {error:?}"),
    };
    assert_eq!(decoded, record);

    let resolved = match record.resolve(Some(11), Some(50)) {
        Some(tuning) => tuning,
        None => panic!("matching motor run id must resolve"),
    };
    assert_eq!(resolved, record.tuning());

    let refloored = match record.resolve(Some(11), Some(60)) {
        Some(tuning) => tuning,
        None => panic!("matching motor run id must resolve with a new floor"),
    };
    assert_eq!(refloored.step_speed_start, 65);
    assert_eq!(refloored.step_speed_min, 55);
    assert_eq!(refloored.step_speed_max, 90);
    assert_close(refloored.rest_delta_deg, 0.3);

    assert!(record.resolve(Some(12), Some(50)).is_none());
    assert!(record.resolve(None, Some(50)).is_none());
    assert!(record.is_stale_for(None));
    assert!(!record.is_stale_for(Some(11)));

    let resolved_record = resolve_drive_tuning(Some(&record), Some(11), Some(50));
    assert_eq!(resolved_record.source, DriveTuningSource::Record);
    assert_eq!(resolved_record.tuning, record.tuning());

    let resolved_defaults = resolve_drive_tuning(None, Some(11), Some(50));
    assert_eq!(resolved_defaults.source, DriveTuningSource::Defaults);
    assert_eq!(
        resolved_defaults.tuning,
        DriveTuning::DEFAULT.with_motor_floor(Some(50))
    );

    let resolved_stale = resolve_drive_tuning(Some(&record), Some(12), Some(50));
    assert_eq!(resolved_stale.source, DriveTuningSource::StaleMotorCalibration);
    assert_eq!(resolved_stale.tuning, DriveTuning::DEFAULT.with_motor_floor(Some(50)));

    let resolved_source_floor = resolve_drive_tuning(Some(&record), Some(11), None);
    assert_eq!(resolved_source_floor.source, DriveTuningSource::Record);
    assert_eq!(resolved_source_floor.tuning, record.tuning());
}

#[test]
fn record_build_rejects_invalid_ids_floor_and_fields() {
    assert_eq!(
        DriveTuningRecord::new(0, 11, 50, calibrated_tuning()),
        Err(RecordError::MissingRunId)
    );
    assert_eq!(
        DriveTuningRecord::new(7, 0, 50, calibrated_tuning()),
        Err(RecordError::MissingSourceMotorRunId)
    );
    assert_eq!(
        DriveTuningRecord::new(7, 11, 101, calibrated_tuning()),
        Err(RecordError::SourceMotorFloorOutOfRange { found: 101 })
    );

    let mut bad = calibrated_tuning();
    bad.straight_imu_kp = 100.0;
    assert_eq!(
        DriveTuningRecord::new(7, 11, 50, bad),
        Err(RecordError::OutOfRange {
            field: TuningField::StraightImuKp
        })
    );

    let mut non_finite = calibrated_tuning();
    non_finite.rest_delta_deg = f32::NAN;
    assert_eq!(
        DriveTuningRecord::new(7, 11, 50, non_finite),
        Err(RecordError::NonFinite {
            field: TuningField::RestDeltaDeg
        })
    );

    let mut inconsistent = calibrated_tuning();
    inconsistent.default_stop_time_ms = 10.0;
    assert_eq!(
        DriveTuningRecord::new(7, 11, 50, inconsistent),
        Err(RecordError::InconsistentStopTimes)
    );

    let mut fine_above_rotation = calibrated_tuning();
    fine_above_rotation.fine_stop_observe_rate_deg_per_ms = 0.05;
    assert_eq!(
        DriveTuningRecord::new(7, 11, 50, fine_above_rotation),
        Err(RecordError::FineStopGateAboveRotationGate)
    );
}

#[test]
fn record_rejects_every_malformed_encoding() {
    let mut bytes = encoded_sample();

    assert_eq!(
        DriveTuningRecord::decode(&bytes[..DRIVE_TUNING_RECORD_ENCODED_LEN - 1]),
        Err(RecordError::Length {
            actual: DRIVE_TUNING_RECORD_ENCODED_LEN - 1
        })
    );

    bytes[0] = 1;
    assert_eq!(
        DriveTuningRecord::decode(&bytes),
        Err(RecordError::UnsupportedVersion { found: 1 })
    );

    let mut bytes = encoded_sample();
    assert_eq!(bytes[0], DRIVE_TUNING_RECORD_VERSION);
    bytes[0] = 3;
    assert_eq!(
        DriveTuningRecord::decode(&bytes),
        Err(RecordError::UnsupportedVersion { found: 3 })
    );
    let mut bytes = encoded_sample();
    bytes[1..3].copy_from_slice(&69_u16.to_le_bytes());
    assert_eq!(
        DriveTuningRecord::decode(&bytes),
        Err(RecordError::LengthHeaderMismatch {
            declared: 69,
            expected: DRIVE_TUNING_RECORD_ENCODED_LEN
        })
    );

    let mut bytes = encoded_sample();
    bytes[FIELDS_OFFSET] ^= 0x01;
    match DriveTuningRecord::decode(&bytes) {
        Err(RecordError::ChecksumMismatch { .. }) => {}
        other => panic!("corrupt payload must fail checksum: {other:?}"),
    }

    let mut bytes = encoded_sample();
    bytes[3..7].copy_from_slice(&0_u32.to_le_bytes());
    resign(&mut bytes);
    assert_eq!(DriveTuningRecord::decode(&bytes), Err(RecordError::MissingRunId));

    let mut bytes = encoded_sample();
    bytes[7..11].copy_from_slice(&0_u32.to_le_bytes());
    resign(&mut bytes);
    assert_eq!(
        DriveTuningRecord::decode(&bytes),
        Err(RecordError::MissingSourceMotorRunId)
    );

    let mut bytes = encoded_sample();
    bytes[11] = 101;
    resign(&mut bytes);
    assert_eq!(
        DriveTuningRecord::decode(&bytes),
        Err(RecordError::SourceMotorFloorOutOfRange { found: 101 })
    );

    let mut bytes = encoded_sample();
    write_f32(&mut bytes, 0, 0.0);
    resign(&mut bytes);
    assert_eq!(
        DriveTuningRecord::decode(&bytes),
        Err(RecordError::OutOfRange {
            field: TuningField::StillAccelResidualG
        })
    );

    let mut bytes = encoded_sample();
    write_f32(&mut bytes, 2, f32::NAN);
    resign(&mut bytes);
    assert_eq!(
        DriveTuningRecord::decode(&bytes),
        Err(RecordError::NonFinite {
            field: TuningField::RestDeltaDeg
        })
    );

    let mut bytes = encoded_sample();
    write_f32(&mut bytes, 3, 10.0);
    resign(&mut bytes);
    assert_eq!(
        DriveTuningRecord::decode(&bytes),
        Err(RecordError::InconsistentStopTimes)
    );

    let mut bytes = encoded_sample();
    write_f32(&mut bytes, 8, 0.05);
    resign(&mut bytes);
    assert_eq!(
        DriveTuningRecord::decode(&bytes),
        Err(RecordError::FineStopGateAboveRotationGate)
    );

    let mut short = [0_u8; DRIVE_TUNING_RECORD_ENCODED_LEN - 1];
    assert_eq!(
        sample_record().encode(&mut short),
        Err(EncodeError::BufferTooSmall {
            needed: DRIVE_TUNING_RECORD_ENCODED_LEN
        })
    );
}

// ── Bounded derivation functions ─────────────────────────────────────────────

#[test]
fn still_derivation_uses_robust_statistics_and_clamps_bounds() {
    let samples = [
        RestCaptureSample {
            accel_residual_g: 0.02,
            gyro_rate_dps: 0.5,
            yaw_deg: 10.0,
        },
        RestCaptureSample {
            accel_residual_g: 0.03,
            gyro_rate_dps: 0.6,
            yaw_deg: 10.01,
        },
        RestCaptureSample {
            accel_residual_g: 0.03,
            gyro_rate_dps: 0.6,
            yaw_deg: 10.0,
        },
        RestCaptureSample {
            accel_residual_g: 0.04,
            gyro_rate_dps: 0.7,
            yaw_deg: 10.01,
        },
    ];
    let still = match derive_still_tuning(&samples) {
        Ok(still) => still,
        Err(error) => panic!("nominal rest capture must derive: {error:?}"),
    };
    assert_close(still.still_accel_residual_g, 0.075);
    assert_close(still.still_gyro_dps, 1.2);
    assert_close(still.rest_delta_deg, 0.03);

    let quiet = [RestCaptureSample {
        accel_residual_g: 0.0,
        gyro_rate_dps: 0.0,
        yaw_deg: 1.0,
    }; 4];
    let lower = match derive_still_tuning(&quiet) {
        Ok(still) => still,
        Err(error) => panic!("quiet capture must derive: {error:?}"),
    };
    assert_close(lower.still_accel_residual_g, PLAUSIBLE_MIN_STILL_ACCEL_RESIDUAL_G);
    assert_close(lower.still_gyro_dps, PLAUSIBLE_MIN_STILL_GYRO_DPS);
    assert_close(lower.rest_delta_deg, 0.02);

    let noisy = [
        RestCaptureSample {
            accel_residual_g: 1.9,
            gyro_rate_dps: 400.0,
            yaw_deg: -300.0,
        },
        RestCaptureSample {
            accel_residual_g: 1.9,
            gyro_rate_dps: 400.0,
            yaw_deg: 300.0,
        },
        RestCaptureSample {
            accel_residual_g: 1.9,
            gyro_rate_dps: 400.0,
            yaw_deg: -300.0,
        },
        RestCaptureSample {
            accel_residual_g: 1.9,
            gyro_rate_dps: 400.0,
            yaw_deg: 300.0,
        },
    ];
    let upper = match derive_still_tuning(&noisy) {
        Ok(still) => still,
        Err(error) => panic!("noisy capture must clamp: {error:?}"),
    };
    assert_close(upper.still_accel_residual_g, 0.5);
    assert_close(upper.still_gyro_dps, 20.0);
    assert_close(upper.rest_delta_deg, 2.0);

    assert_eq!(
        derive_still_tuning(&samples[..3]),
        Err(DerivationError::InsufficientSamples {
            required: MIN_REST_CAPTURE_SAMPLES,
            found: 3
        })
    );
    let too_many = vec![samples[0]; MAX_REST_CAPTURE_SAMPLES + 1];
    assert_eq!(
        derive_still_tuning(&too_many),
        Err(DerivationError::TooManySamples {
            maximum: MAX_REST_CAPTURE_SAMPLES,
            found: MAX_REST_CAPTURE_SAMPLES + 1
        })
    );

    let mut non_finite = samples;
    non_finite[0].accel_residual_g = f32::NAN;
    assert_eq!(
        derive_still_tuning(&non_finite),
        Err(DerivationError::NonFinite {
            field: TuningField::AccelResidualG
        })
    );
    let mut out_of_range = samples;
    out_of_range[1].gyro_rate_dps = 600.0;
    assert_eq!(
        derive_still_tuning(&out_of_range),
        Err(DerivationError::OutOfRange {
            field: TuningField::GyroRateDps
        })
    );
    let mut bad_yaw = samples;
    bad_yaw[2].yaw_deg = 400.0;
    assert_eq!(
        derive_still_tuning(&bad_yaw),
        Err(DerivationError::OutOfRange {
            field: TuningField::YawDeg
        })
    );
}

#[test]
fn post_motion_rest_raises_thresholds_above_the_static_only_value() {
    let static_samples = [
        RestCaptureSample {
            accel_residual_g: 0.02,
            gyro_rate_dps: 0.5,
            yaw_deg: 10.0,
        },
        RestCaptureSample {
            accel_residual_g: 0.03,
            gyro_rate_dps: 0.6,
            yaw_deg: 10.01,
        },
        RestCaptureSample {
            accel_residual_g: 0.03,
            gyro_rate_dps: 0.6,
            yaw_deg: 10.0,
        },
        RestCaptureSample {
            accel_residual_g: 0.04,
            gyro_rate_dps: 0.7,
            yaw_deg: 10.01,
        },
    ];
    let static_still = match derive_still_tuning(&static_samples) {
        Ok(still) => still,
        Err(error) => panic!("static rest must derive: {error:?}"),
    };
    assert_close(static_still.still_accel_residual_g, 0.075);
    assert_close(static_still.still_gyro_dps, 1.2);
    assert_close(static_still.rest_delta_deg, 0.03);

    // Two realistic post-brake windows at the drive's 50 ms Braked Rest poll
    // cadence: the first 250 ms are the braking transient (ignored, not rest) and
    // the rest 250-500 ms portion has a decay spike above the quiet tail.
    let mut post_motion_samples = [PostMotionRestSample {
        window_id: 0,
        since_brake_ms: 0,
        accel_residual_g: 0.0,
        gyro_rate_dps: 0.0,
        yaw_deg: 0.0,
    }; 20];
    let rest_accel = [0.12_f32, 0.05, 0.05, 0.05, 0.04, 0.04];
    let rest_gyro = [1.5_f32, 0.5, 0.5, 0.5, 0.45, 0.45];
    let rest_yaw = [0.0_f32, 0.01, 0.02, 0.03, 0.04, 0.05];
    let mut index = 0usize;
    for window_id in 0_u8..2 {
        let base_yaw = if window_id == 0 { 0.0_f32 } else { 10.0 };
        let braking_accel = [0.5_f32, 0.4, 0.3, 0.2];
        let braking_gyro = [25.0_f32, 20.0, 12.0, 6.0];
        let braking_yaw = [0.5_f32, 1.5, 3.0, 3.8];
        for (step, since_brake_ms) in (50_u64..=500).step_by(50).enumerate() {
            let (accel_residual_g, gyro_rate_dps, yaw_deg) = if since_brake_ms < POST_MOTION_REST_START_MS {
                (braking_accel[step], braking_gyro[step], base_yaw + braking_yaw[step])
            } else {
                let rest_step = step - 4;
                (
                    rest_accel[rest_step],
                    rest_gyro[rest_step],
                    base_yaw + 4.0 + rest_yaw[rest_step],
                )
            };
            post_motion_samples[index] = PostMotionRestSample {
                window_id,
                since_brake_ms,
                accel_residual_g,
                gyro_rate_dps,
                yaw_deg,
            };
            index += 1;
        }
    }
    let post_still = match derive_post_motion_still_tuning(&post_motion_samples) {
        Ok(still) => still,
        Err(error) => panic!("post-motion rest must derive: {error:?}"),
    };
    assert_close(post_still.still_accel_residual_g, 0.15);
    assert_close(post_still.still_gyro_dps, 1.875);
    assert_close(post_still.rest_delta_deg, 0.09);

    // The rest peak raises the threshold above what the quiet tail alone
    // would derive: the last four rest samples of each window are quiet.
    let mut quiet_tail = [RestCaptureSample {
        accel_residual_g: 0.0,
        gyro_rate_dps: 0.0,
        yaw_deg: 0.0,
    }; 8];
    let mut tail_index = 0usize;
    for _window_id in 0_u8..2 {
        for step in 2..6 {
            quiet_tail[tail_index] = RestCaptureSample {
                accel_residual_g: rest_accel[step],
                gyro_rate_dps: rest_gyro[step],
                yaw_deg: rest_yaw[step],
            };
            tail_index += 1;
        }
    }
    let tail_still = match derive_still_tuning(&quiet_tail) {
        Ok(still) => still,
        Err(error) => panic!("quiet tail must derive: {error:?}"),
    };
    assert!(post_still.still_gyro_dps > tail_still.still_gyro_dps);
    assert!(post_still.still_accel_residual_g > tail_still.still_accel_residual_g);
    // The ignored braking transient (25 dps) is not the threshold: the rest
    // peak with its documented headroom is.
    assert_close(post_still.still_gyro_dps, rest_gyro[0] * POST_MOTION_REST_PEAK_HEADROOM);

    let combined = match derive_combined_still_tuning(&static_samples, &post_motion_samples) {
        Ok(still) => still,
        Err(error) => panic!("combined rest must derive: {error:?}"),
    };
    assert_close(combined.still_accel_residual_g, 0.15);
    assert_close(combined.still_gyro_dps, 1.875);
    assert_close(combined.rest_delta_deg, 0.09);
    assert!(combined.still_accel_residual_g > static_still.still_accel_residual_g);
    assert!(combined.still_gyro_dps > static_still.still_gyro_dps);
    assert!(combined.rest_delta_deg > static_still.rest_delta_deg);

    // Per-field covering keeps the wider value of each field independently.
    let covered = StillTuning {
        still_accel_residual_g: 0.08,
        still_gyro_dps: 4.0,
        rest_delta_deg: 0.25,
    }
    .covering(StillTuning {
        still_accel_residual_g: 0.03,
        still_gyro_dps: 6.0,
        rest_delta_deg: 0.10,
    });
    assert_close(covered.still_accel_residual_g, 0.08);
    assert_close(covered.still_gyro_dps, 6.0);
    assert_close(covered.rest_delta_deg, 0.25);

    // A window that never leaves the braking transient has no rest samples.
    assert_eq!(
        derive_post_motion_still_tuning(&post_motion_samples[..4]),
        Err(DerivationError::InsufficientSamples {
            required: MIN_REST_CAPTURE_SAMPLES,
            found: 0
        })
    );
    assert_eq!(
        derive_combined_still_tuning(&static_samples, &post_motion_samples[..4]),
        Err(DerivationError::InsufficientSamples {
            required: MIN_REST_CAPTURE_SAMPLES,
            found: 0
        })
    );

    // A motion-dominated rest window is rejected as contaminated instead of
    // being clamped into a threshold that would accept a moving robot.
    let motion_dominated = [PostMotionRestSample {
        window_id: 0,
        since_brake_ms: 300,
        accel_residual_g: 0.1,
        gyro_rate_dps: 30.0,
        yaw_deg: 0.0,
    }; 4];
    assert_eq!(
        derive_post_motion_still_tuning(&motion_dominated),
        Err(DerivationError::ContaminatedRestWindow {
            field: TuningField::StillGyroDps
        })
    );
    let mut accel_dominated = motion_dominated;
    for sample in &mut accel_dominated {
        sample.accel_residual_g = 0.45;
        sample.gyro_rate_dps = 0.5;
    }
    assert_eq!(
        derive_post_motion_still_tuning(&accel_dominated),
        Err(DerivationError::ContaminatedRestWindow {
            field: TuningField::StillAccelResidualG
        })
    );
}

/// Build rest post-brake samples for one window (250-500 ms cadence) from a
/// per-window peak gyro rate and accelerometer residual, with quiet yaw jitter.
fn post_motion_window(window_id: u8, accel_peak_g: f32, gyro_peak_dps: f32) -> [PostMotionRestSample; 6] {
    let accel = [accel_peak_g, 0.05, 0.05, 0.05, 0.04, 0.04];
    let gyro = [gyro_peak_dps, 0.5, 0.5, 0.5, 0.45, 0.45];
    let yaw = [0.0_f32, 0.01, 0.02, 0.03, 0.04, 0.05];
    let mut samples = [PostMotionRestSample {
        window_id,
        since_brake_ms: 0,
        accel_residual_g: 0.0,
        gyro_rate_dps: 0.0,
        yaw_deg: 0.0,
    }; 6];
    for (index, slot) in samples.iter_mut().enumerate() {
        *slot = PostMotionRestSample {
            window_id,
            since_brake_ms: 250 + 50 * u64::try_from(index).unwrap_or(0),
            accel_residual_g: accel[index],
            gyro_rate_dps: gyro[index],
            yaw_deg: yaw[index],
        };
    }
    samples
}

#[test]
fn post_motion_uses_the_median_window_peak_so_one_noisy_window_does_not_dominate() {
    // Four moderate-stop windows: three realistic brake/step rest peaks
    // (1.5 dps gyro, 0.12 g accel) and one noisy-but-accepted window near the
    // contamination ceiling (6 dps gyro, 0.2 g accel). The median window peak
    // keeps the threshold at the typical rest, not the noisiest window.
    let windows = [
        post_motion_window(0, 0.12, 1.5),
        post_motion_window(1, 0.12, 1.5),
        post_motion_window(2, 0.20, 6.0),
        post_motion_window(3, 0.12, 1.5),
    ];
    let mut samples = [PostMotionRestSample {
        window_id: 0,
        since_brake_ms: 0,
        accel_residual_g: 0.0,
        gyro_rate_dps: 0.0,
        yaw_deg: 0.0,
    }; 24];
    for (window_index, window) in windows.iter().enumerate() {
        samples[window_index * 6..(window_index + 1) * 6].copy_from_slice(window);
    }
    let still = match derive_post_motion_still_tuning(&samples) {
        Ok(still) => still,
        Err(error) => panic!("median post-motion rest must derive: {error:?}"),
    };
    assert_close(still.still_gyro_dps, 1.5 * POST_MOTION_REST_PEAK_HEADROOM);
    assert_close(still.still_accel_residual_g, 0.12 * POST_MOTION_REST_PEAK_HEADROOM);
    // The noisiest window's peak is not the applied threshold.
    assert!(still.still_gyro_dps < 6.0 * POST_MOTION_REST_PEAK_HEADROOM);
}

#[test]
fn post_motion_rejects_a_contaminated_window_and_needs_enough_windows() {
    // A single hand-nudged window (about 9.4 dps rest peak, the capture-05
    // contamination) is rejected as motion instead of inflating the record,
    // even when the other three windows are quiet.
    let quiet = post_motion_window(0, 0.12, 1.5);
    let contaminated = post_motion_window(1, 0.12, POST_MOTION_WINDOW_MAX_REST_GYRO_DPS + 1.4);
    let mut samples = [PostMotionRestSample {
        window_id: 0,
        since_brake_ms: 0,
        accel_residual_g: 0.0,
        gyro_rate_dps: 0.0,
        yaw_deg: 0.0,
    }; 18];
    samples[0..6].copy_from_slice(&quiet);
    samples[6..12].copy_from_slice(&contaminated);
    samples[12..18].copy_from_slice(&post_motion_window(2, 0.12, 1.5));
    assert_eq!(
        derive_post_motion_still_tuning(&samples),
        Err(DerivationError::ContaminatedRestWindow {
            field: TuningField::StillGyroDps
        })
    );

    let contaminated_accel = post_motion_window(1, POST_MOTION_WINDOW_MAX_REST_ACCEL_RESIDUAL_G + 0.01, 1.5);
    samples[6..12].copy_from_slice(&contaminated_accel);
    assert_eq!(
        derive_post_motion_still_tuning(&samples),
        Err(DerivationError::ContaminatedRestWindow {
            field: TuningField::StillAccelResidualG
        })
    );

    // One window alone (four or more rest samples) is not enough.
    let single_window = post_motion_window(0, 0.12, 1.5);
    assert_eq!(
        derive_post_motion_still_tuning(&single_window),
        Err(DerivationError::InsufficientRestWindows {
            required: MIN_POST_MOTION_REST_WINDOWS,
            found: 1
        })
    );

    // The operator-visible reasons name the problem.
    assert_eq!(
        DerivationError::ContaminatedRestWindow {
            field: TuningField::StillGyroDps
        }
        .label(),
        "rest window gyro too high"
    );
    assert_eq!(
        DerivationError::InsufficientRestWindows { required: 2, found: 1 }.label(),
        "not enough rest windows"
    );
}

#[test]
fn landing_stop_single_window_drives_thresholds_above_the_capture_four_record() {
    // The landing-like forward stop window alone (one window is enough for the
    // primary landing input) has a rest peak above the moderate brake/step windows. Its
    // rest peak 0.10 g / 1.2 dps with 25 % headroom derives 0.125 g / 1.5 dps,
    // above the capture-04 working record thresholds (0.0735 g / 0.844 dps) with
    // margin; the moderate windows (0.06 g / 0.8 dps -> 0.075 g / 1.0 dps) stay
    // supplementary through the per-field covering maximum.
    let landing = post_motion_window(0, 0.10, 1.2);
    let landing_still = match derive_landing_stop_still_tuning(&landing) {
        Ok(still) => still,
        Err(error) => panic!("single landing window must derive: {error:?}"),
    };
    assert_close(
        landing_still.still_accel_residual_g,
        0.10 * POST_MOTION_REST_PEAK_HEADROOM,
    );
    assert_close(landing_still.still_gyro_dps, 1.2 * POST_MOTION_REST_PEAK_HEADROOM);
    assert!(landing_still.still_accel_residual_g > 0.0735);
    assert!(landing_still.still_gyro_dps > 0.844);

    // The same single window is not enough for the supplementary moderate-stop
    // derivation, which keeps its two-window minimum.
    assert_eq!(
        derive_post_motion_still_tuning(&landing),
        Err(DerivationError::InsufficientRestWindows {
            required: MIN_POST_MOTION_REST_WINDOWS,
            found: 1
        })
    );

    let moderate_windows = [
        post_motion_window(0, 0.06, 0.8),
        post_motion_window(1, 0.06, 0.8),
        post_motion_window(2, 0.06, 0.8),
        post_motion_window(3, 0.06, 0.8),
    ];
    let mut moderate = [PostMotionRestSample {
        window_id: 0,
        since_brake_ms: 0,
        accel_residual_g: 0.0,
        gyro_rate_dps: 0.0,
        yaw_deg: 0.0,
    }; 24];
    for (index, window) in moderate_windows.iter().enumerate() {
        moderate[index * 6..(index + 1) * 6].copy_from_slice(window);
    }
    let moderate_still = match derive_post_motion_still_tuning(&moderate) {
        Ok(still) => still,
        Err(error) => panic!("moderate windows must derive: {error:?}"),
    };
    let post_still = landing_still.covering(moderate_still);
    assert_close(post_still.still_accel_residual_g, landing_still.still_accel_residual_g);
    assert_close(post_still.still_gyro_dps, landing_still.still_gyro_dps);
    assert!(post_still.still_accel_residual_g > 0.0735);
    assert!(post_still.still_gyro_dps > 0.844);
}

#[test]
fn landing_stop_window_applies_contamination_and_rest_rules() {
    // A motion-dominated landing window is rejected instead of loosening the
    // record, for either field, as with the supplementary windows.
    let mut contaminated = post_motion_window(0, 0.10, POST_MOTION_WINDOW_MAX_REST_GYRO_DPS + 0.5);
    assert_eq!(
        derive_landing_stop_still_tuning(&contaminated),
        Err(DerivationError::ContaminatedRestWindow {
            field: TuningField::StillGyroDps
        })
    );
    contaminated = post_motion_window(0, POST_MOTION_WINDOW_MAX_REST_ACCEL_RESIDUAL_G + 0.05, 1.2);
    assert_eq!(
        derive_landing_stop_still_tuning(&contaminated),
        Err(DerivationError::ContaminatedRestWindow {
            field: TuningField::StillAccelResidualG
        })
    );

    // A landing window that never leaves the braking transient has no rest
    // samples and is rejected before the window count is checked.
    let braking_only = [PostMotionRestSample {
        window_id: 0,
        since_brake_ms: 100,
        accel_residual_g: 0.3,
        gyro_rate_dps: 12.0,
        yaw_deg: 0.0,
    }; 4];
    assert_eq!(
        derive_landing_stop_still_tuning(&braking_only),
        Err(DerivationError::InsufficientSamples {
            required: MIN_REST_CAPTURE_SAMPLES,
            found: 0
        })
    );

    // Fewer than four rest samples in the one window is too few.
    let short = post_motion_window(0, 0.10, 1.2);
    assert_eq!(
        derive_landing_stop_still_tuning(&short[..3]),
        Err(DerivationError::InsufficientSamples {
            required: MIN_REST_CAPTURE_SAMPLES,
            found: 3
        })
    );
}

#[test]
fn derivation_errors_name_the_offending_field_in_operator_reasons() {
    assert_eq!(
        DerivationError::OutOfRange {
            field: TuningField::BrakeRateDegPerMs
        }
        .label(),
        "brake rate out of range"
    );
    assert_eq!(
        DerivationError::OutOfRange {
            field: TuningField::StillGyroDps
        }
        .label(),
        "stillness gyro threshold out of range"
    );
    assert_eq!(
        DerivationError::NonFinite {
            field: TuningField::BrakeRestDeltaDeg
        }
        .label(),
        "brake rest delta not finite"
    );
    assert_eq!(
        DerivationError::OutOfRange {
            field: TuningField::HeadingPlantGain
        }
        .label(),
        "heading plant gain out of range"
    );
    assert_eq!(
        DerivationError::HeadingPlantNotOpposite.label(),
        "heading bursts not opposite"
    );

    // Every field has a distinct operator phrase that fits the held Result
    // Report footer (`Not saved: ` plus the reason fits the 48-byte row).
    const FIELDS: [TuningField; 30] = [
        TuningField::StillAccelResidualG,
        TuningField::StillGyroDps,
        TuningField::RestDeltaDeg,
        TuningField::DefaultStopTimeMs,
        TuningField::MinStopTimeMs,
        TuningField::MaxStopTimeMs,
        TuningField::MinStopObserveRateDegPerMs,
        TuningField::MinStopObserveRateRevsPerMs,
        TuningField::FineStopObserveRateDegPerMs,
        TuningField::MotionOnsetRateDegPerMs,
        TuningField::MotionOnsetRateRevsPerMs,
        TuningField::StepSpeedStart,
        TuningField::StepSpeedMin,
        TuningField::StepSpeedMax,
        TuningField::StraightImuKp,
        TuningField::StraightImuKi,
        TuningField::StraightImuKd,
        TuningField::AccelResidualG,
        TuningField::GyroRateDps,
        TuningField::YawDeg,
        TuningField::BrakeRateDegPerMs,
        TuningField::BrakeRestDeltaDeg,
        TuningField::BrakeStopTimeMs,
        TuningField::StepEffortPercent,
        TuningField::StepOnsetDelayMs,
        TuningField::StepOnsetRateDegPerMs,
        TuningField::StepRestDeltaDeg,
        TuningField::HeadingDifferentialCommand,
        TuningField::HeadingYawRateDegPerS,
        TuningField::HeadingPlantGain,
    ];
    const MAX_REASON_LEN: usize = 37;
    for (index, field) in FIELDS.into_iter().enumerate() {
        let out_of_range = DerivationError::OutOfRange { field }.label();
        let non_finite = DerivationError::NonFinite { field }.label();
        assert!(
            out_of_range.len() <= MAX_REASON_LEN,
            "{out_of_range:?} must fit the Result Report footer"
        );
        assert!(
            non_finite.len() <= MAX_REASON_LEN,
            "{non_finite:?} must fit the Result Report footer"
        );
        assert!(!out_of_range.is_empty(), "field {field:?} at {index} has a reason");
        assert!(!non_finite.is_empty(), "field {field:?} at {index} has a reason");
        for other in FIELDS.into_iter().skip(index + 1) {
            assert_ne!(out_of_range, DerivationError::OutOfRange { field: other }.label());
            assert_ne!(non_finite, DerivationError::NonFinite { field: other }.label());
        }
    }
}

#[test]
fn stop_derivation_uses_medians_ratios_and_floors() {
    let samples = [
        BrakeStopSample {
            brake_rate_deg_per_ms: 0.05,
            rest_delta_deg: 3.0,
            stop_time_ms: 60.0,
        },
        BrakeStopSample {
            brake_rate_deg_per_ms: 0.1,
            rest_delta_deg: 9.0,
            stop_time_ms: 90.0,
        },
        BrakeStopSample {
            brake_rate_deg_per_ms: 0.2,
            rest_delta_deg: 60.0,
            stop_time_ms: 300.0,
        },
    ];
    let stop = match derive_stop_tuning(&samples) {
        Ok(stop) => stop,
        Err(error) => panic!("nominal brake samples must derive: {error:?}"),
    };
    assert_close(stop.default_stop_time_ms, 90.0);
    assert_close(stop.min_stop_time_ms, 22.5);
    assert_close(stop.max_stop_time_ms, 281.25);
    assert_close(stop.min_stop_observe_rate_deg_per_ms, 0.01);
    assert_close(stop.fine_stop_observe_rate_deg_per_ms, 0.001);
    assert_close(stop.min_stop_observe_rate_revs_per_ms, 0.000_05);

    let slow = [BrakeStopSample {
        brake_rate_deg_per_ms: 0.000_1,
        rest_delta_deg: 0.01,
        stop_time_ms: 100.0,
    }];
    let slow_stop = match derive_stop_tuning(&slow) {
        Ok(stop) => stop,
        Err(error) => panic!("slow brake sample must clamp gates: {error:?}"),
    };
    assert_close(slow_stop.min_stop_observe_rate_deg_per_ms, 0.000_1);
    assert_close(slow_stop.fine_stop_observe_rate_deg_per_ms, 0.000_01);
    assert_close(slow_stop.min_stop_observe_rate_revs_per_ms, 0.000_001);

    let fast = [BrakeStopSample {
        brake_rate_deg_per_ms: 1.0,
        rest_delta_deg: 100.0,
        stop_time_ms: 100.0,
    }];
    let fast_stop = match derive_stop_tuning(&fast) {
        Ok(stop) => stop,
        Err(error) => panic!("fast brake sample must clamp gates: {error:?}"),
    };
    assert_close(fast_stop.min_stop_observe_rate_deg_per_ms, 0.1);
    assert_close(fast_stop.fine_stop_observe_rate_deg_per_ms, 0.01);
    assert_close(fast_stop.min_stop_observe_rate_revs_per_ms, 0.000_5);

    let short = [BrakeStopSample {
        brake_rate_deg_per_ms: 0.1,
        rest_delta_deg: 0.5,
        stop_time_ms: 5.0,
    }];
    let short_stop = match derive_stop_tuning(&short) {
        Ok(stop) => stop,
        Err(error) => panic!("short brake sample must clamp default: {error:?}"),
    };
    assert_close(short_stop.default_stop_time_ms, 10.0);
    assert_close(short_stop.min_stop_time_ms, 5.0);
    assert_close(short_stop.max_stop_time_ms, 31.25);

    let long = [BrakeStopSample {
        brake_rate_deg_per_ms: 0.1,
        rest_delta_deg: 100.0,
        stop_time_ms: 1_000.0,
    }];
    let long_stop = match derive_stop_tuning(&long) {
        Ok(stop) => stop,
        Err(error) => panic!("long brake sample must clamp default: {error:?}"),
    };
    assert_close(long_stop.default_stop_time_ms, 500.0);
    assert_close(long_stop.min_stop_time_ms, 125.0);
    assert_close(long_stop.max_stop_time_ms, 1_000.0);

    assert_eq!(
        derive_stop_tuning(&[]),
        Err(DerivationError::InsufficientSamples { required: 1, found: 0 })
    );
    assert_eq!(
        derive_stop_tuning(&vec![samples[0]; 33]),
        Err(DerivationError::TooManySamples { maximum: 32, found: 33 })
    );
    let bad_rate = [BrakeStopSample {
        brake_rate_deg_per_ms: f32::NAN,
        rest_delta_deg: 9.0,
        stop_time_ms: 90.0,
    }];
    assert_eq!(
        derive_stop_tuning(&bad_rate),
        Err(DerivationError::NonFinite {
            field: TuningField::BrakeRateDegPerMs
        })
    );
    let bad_rest = [BrakeStopSample {
        brake_rate_deg_per_ms: 0.1,
        rest_delta_deg: 0.0,
        stop_time_ms: 90.0,
    }];
    assert_eq!(
        derive_stop_tuning(&bad_rest),
        Err(DerivationError::OutOfRange {
            field: TuningField::BrakeRestDeltaDeg
        })
    );
    let inconsistent = [BrakeStopSample {
        brake_rate_deg_per_ms: 0.1,
        rest_delta_deg: 9.0,
        stop_time_ms: 200.0,
    }];
    assert_eq!(
        derive_stop_tuning(&inconsistent),
        Err(DerivationError::OutOfRange {
            field: TuningField::BrakeStopTimeMs
        })
    );
    let opposite = [BrakeStopSample {
        brake_rate_deg_per_ms: 0.1,
        rest_delta_deg: -9.0,
        stop_time_ms: 90.0,
    }];
    assert_eq!(
        derive_stop_tuning(&opposite),
        Err(DerivationError::OutOfRange {
            field: TuningField::BrakeStopTimeMs
        })
    );
}

#[test]
fn motion_onset_derivation_uses_median_rate_with_bounds() {
    let samples = [
        StepBurstSample {
            effort_percent: 55,
            onset_delay_ms: 80.0,
            onset_rate_deg_per_ms: 0.01,
            rest_delta_deg: 0.8,
        },
        StepBurstSample {
            effort_percent: 55,
            onset_delay_ms: 100.0,
            onset_rate_deg_per_ms: 0.02,
            rest_delta_deg: 1.0,
        },
        StepBurstSample {
            effort_percent: 60,
            onset_delay_ms: 120.0,
            onset_rate_deg_per_ms: 0.03,
            rest_delta_deg: 1.2,
        },
    ];
    let onset = match derive_motion_onset_tuning(&samples) {
        Ok(onset) => onset,
        Err(error) => panic!("nominal step samples must derive: {error:?}"),
    };
    assert_close(onset.motion_onset_rate_deg_per_ms, 0.002);
    assert_close(onset.motion_onset_rate_revs_per_ms, 0.000_2);

    let slow = [StepBurstSample {
        effort_percent: 55,
        onset_delay_ms: 100.0,
        onset_rate_deg_per_ms: 0.000_01,
        rest_delta_deg: 0.5,
    }];
    let slow_onset = match derive_motion_onset_tuning(&slow) {
        Ok(onset) => onset,
        Err(error) => panic!("slow onset sample must clamp: {error:?}"),
    };
    assert_close(slow_onset.motion_onset_rate_deg_per_ms, 0.000_1);
    assert_close(slow_onset.motion_onset_rate_revs_per_ms, 0.000_01);

    let fast = [StepBurstSample {
        effort_percent: 80,
        onset_delay_ms: 20.0,
        onset_rate_deg_per_ms: 10.0,
        rest_delta_deg: 3.0,
    }];
    let fast_onset = match derive_motion_onset_tuning(&fast) {
        Ok(onset) => onset,
        Err(error) => panic!("fast onset sample must clamp: {error:?}"),
    };
    assert_close(fast_onset.motion_onset_rate_deg_per_ms, 0.1);
    assert_close(fast_onset.motion_onset_rate_revs_per_ms, 0.01);

    assert_eq!(
        derive_motion_onset_tuning(&[]),
        Err(DerivationError::InsufficientSamples { required: 1, found: 0 })
    );
    let mut zero_effort = samples[0];
    zero_effort.effort_percent = 0;
    assert_eq!(
        derive_motion_onset_tuning(&[zero_effort]),
        Err(DerivationError::OutOfRange {
            field: TuningField::StepEffortPercent
        })
    );
    let mut non_finite = samples[0];
    non_finite.onset_delay_ms = f32::NAN;
    assert_eq!(
        derive_motion_onset_tuning(&[non_finite]),
        Err(DerivationError::NonFinite {
            field: TuningField::StepOnsetDelayMs
        })
    );
    let mut no_onset_rate = samples[0];
    no_onset_rate.onset_rate_deg_per_ms = 0.0;
    assert_eq!(
        derive_motion_onset_tuning(&[no_onset_rate]),
        Err(DerivationError::OutOfRange {
            field: TuningField::StepOnsetRateDegPerMs
        })
    );
    let mut no_rest_delta = samples[0];
    no_rest_delta.rest_delta_deg = 0.0;
    assert_eq!(
        derive_motion_onset_tuning(&[no_rest_delta]),
        Err(DerivationError::OutOfRange {
            field: TuningField::StepRestDeltaDeg
        })
    );
}

#[test]
fn heading_derivation_identifies_the_plant_and_verifies_the_loop() {
    let samples = [
        HeadingPlantSample {
            differential_command: 10.0,
            yaw_rate_deg_per_s: -4.0,
        },
        HeadingPlantSample {
            differential_command: -10.0,
            yaw_rate_deg_per_s: 5.0,
        },
        HeadingPlantSample {
            differential_command: 10.0,
            yaw_rate_deg_per_s: -9.0,
        },
    ];
    // Both command signs: the plant is the signed slope between the median
    // responses, not the ratio of magnitudes. +10 samples (rates -4 and -9)
    // give r+ = -6.5 deg/s, the -10 sample gives r- = +5 deg/s, so the slope is
    // |−6.5 − 5| / |10 − (−10)| = 0.575 deg/s/unit and the implied bias is
    // (−6.5 + 5) / 2 = −0.75 deg/s.
    let identification = match identify_heading_plant(&samples) {
        Ok(identification) => identification,
        Err(error) => panic!("nominal plant samples must derive: {error:?}"),
    };
    assert_close(identification.gain, 0.575);
    assert_close(identification.bias_deg_per_s, -0.75);
    let gain = match derive_heading_plant_gain(&samples) {
        Ok(gain) => gain,
        Err(error) => panic!("nominal plant samples must derive: {error:?}"),
    };
    assert_close(gain, 0.575);

    let gains = match derive_heading_gains(&samples) {
        Ok(gains) => gains,
        Err(error) => panic!("nominal heading gains must derive: {error:?}"),
    };
    assert_close(gains.straight_imu_kp, 1.956_522);
    assert_close(gains.straight_imu_ki, 0.543_478);
    assert_close(gains.straight_imu_kd, 0.434_783);

    let estimate = match verify_heading_gains(gains, gain) {
        Ok(estimate) => estimate,
        Err(error) => panic!("derived gains must verify: {error:?}"),
    };
    assert_close(estimate.plant_gain_deg_per_s_per_unit, 0.575);
    assert_close(estimate.damping_ratio, 0.9);
    assert_close(estimate.natural_freq_rad_per_s, 0.5);

    // The 2027-01-01 reference-surface capture's operating-speed-style plant
    // gain 0.408 deg/s/unit derives and verifies inside every band.
    let capture_gains = match heading_gains_for_plant(0.408) {
        Ok(gains) => gains,
        Err(error) => panic!("capture plant gain must derive: {error:?}"),
    };
    assert_close(capture_gains.straight_imu_kp, 2.757_353);
    assert_close(capture_gains.straight_imu_ki, 0.765_931);
    assert_close(capture_gains.straight_imu_kd, 0.612_745);
    assert!(verify_heading_gains(capture_gains, 0.408).is_ok());

    let gains_at_floor = match heading_gains_for_plant(0.02) {
        Ok(gains) => gains,
        Err(error) => panic!("floor plant gain must derive clamped gains: {error:?}"),
    };
    assert_close(gains_at_floor.straight_imu_kp, 8.0);
    assert_close(gains_at_floor.straight_imu_ki, 4.0);
    assert_close(gains_at_floor.straight_imu_kd, 2.0);
    match verify_heading_gains(gains_at_floor, 0.02) {
        Err(DerivationError::DampingBelowMinimum { .. }) => {}
        other => panic!("floor plant gains must fail damping verification: {other:?}"),
    }

    let gains_at_ceiling = match heading_gains_for_plant(5.0) {
        Ok(gains) => gains,
        Err(error) => panic!("ceiling plant gain must derive clamped gains: {error:?}"),
    };
    assert_close(gains_at_ceiling.straight_imu_kp, 0.25);
    assert_close(gains_at_ceiling.straight_imu_ki, 0.0625);
    assert_close(gains_at_ceiling.straight_imu_kd, 0.05);
    assert!(verify_heading_gains(gains_at_ceiling, 5.0).is_ok());

    let fast_gains = HeadingGainTuning {
        straight_imu_kp: 2.0,
        straight_imu_ki: 4.0,
        straight_imu_kd: 0.0,
    };
    match verify_heading_gains(fast_gains, 5.0) {
        Err(DerivationError::ResponseOutsideBounds { .. }) => {}
        other => panic!("fast gains must fail response verification: {other:?}"),
    }

    assert_eq!(
        derive_heading_gains(&[]),
        Err(DerivationError::InsufficientSamples { required: 1, found: 0 })
    );
    let mut zero_command = samples[0];
    zero_command.differential_command = 0.0;
    assert_eq!(
        derive_heading_plant_gain(&[zero_command]),
        Err(DerivationError::OutOfRange {
            field: TuningField::HeadingDifferentialCommand
        })
    );
    let mut zero_yaw_rate = samples[0];
    zero_yaw_rate.yaw_rate_deg_per_s = 0.0;
    assert_eq!(
        derive_heading_plant_gain(&[zero_yaw_rate]),
        Err(DerivationError::OutOfRange {
            field: TuningField::HeadingYawRateDegPerS
        })
    );
    let mut tiny_gain = samples[0];
    tiny_gain.differential_command = 100.0;
    tiny_gain.yaw_rate_deg_per_s = 0.1;
    assert_eq!(
        derive_heading_plant_gain(&[tiny_gain]),
        Err(DerivationError::OutOfRange {
            field: TuningField::HeadingPlantGain
        })
    );
    let mut huge_gain = samples[0];
    huge_gain.differential_command = 0.5;
    huge_gain.yaw_rate_deg_per_s = 200.0;
    assert_eq!(
        derive_heading_plant_gain(&[huge_gain]),
        Err(DerivationError::OutOfRange {
            field: TuningField::HeadingPlantGain
        })
    );
    // Capture 04's three operating-speed +/-8 pairs: this robot has a standing
    // yaw bias, so the magnitudes differ by a ratio of 1.44, 1.70 and 2.14. All
    // three now pass with the signed-slope plant (the old magnitude-ratio
    // rejection is gone), and the gen-2 slope is identical to the mean of the
    // magnitudes that was saved before.
    let capture_gen2 = [
        HeadingPlantSample {
            differential_command: 8.0,
            yaw_rate_deg_per_s: -11.207_885,
        },
        HeadingPlantSample {
            differential_command: -8.0,
            yaw_rate_deg_per_s: 7.792_870_5,
        },
    ];
    let gen2 = match identify_heading_plant(&capture_gen2) {
        Ok(identification) => identification,
        Err(error) => panic!("capture 04 gen-2 pair must derive: {error:?}"),
    };
    assert_close(gen2.gain, 1.187_547_2);
    assert_close(gen2.bias_deg_per_s, -1.707_507_3);
    let gen2_mean_of_magnitudes = (11.207_885 + 7.792_870_5) / 16.0;
    assert_close(gen2.gain, gen2_mean_of_magnitudes);

    let capture_gen3 = [
        HeadingPlantSample {
            differential_command: 8.0,
            yaw_rate_deg_per_s: -9.126_609,
        },
        HeadingPlantSample {
            differential_command: -8.0,
            yaw_rate_deg_per_s: 5.360_743_5,
        },
    ];
    let gen3 = match identify_heading_plant(&capture_gen3) {
        Ok(identification) => identification,
        Err(error) => panic!("capture 04 gen-3 biased pair must derive: {error:?}"),
    };
    assert_close(gen3.gain, 0.905_459_5);
    assert_close(gen3.bias_deg_per_s, -1.882_932_8);
    let gen3_gains = match heading_gains_for_plant(gen3.gain) {
        Ok(gains) => gains,
        Err(error) => panic!("gen-3 plant gain must derive gains: {error:?}"),
    };
    assert!(verify_heading_gains(gen3_gains, gen3.gain).is_ok());

    let capture_gen5 = [
        HeadingPlantSample {
            differential_command: 8.0,
            yaw_rate_deg_per_s: -8.781_667,
        },
        HeadingPlantSample {
            differential_command: -8.0,
            yaw_rate_deg_per_s: 4.108_057_5,
        },
    ];
    let gen5 = match identify_heading_plant(&capture_gen5) {
        Ok(identification) => identification,
        Err(error) => panic!("capture 04 gen-5 biased pair must derive: {error:?}"),
    };
    assert_close(gen5.gain, 0.805_607_8);
    assert_close(gen5.bias_deg_per_s, -2.336_804_7);

    // A pair whose signed responses do not straddle zero (one burst did not
    // respond in the opposite direction) is still rejected.
    let same_response_direction = [
        HeadingPlantSample {
            differential_command: 8.0,
            yaw_rate_deg_per_s: -2.0,
        },
        HeadingPlantSample {
            differential_command: -8.0,
            yaw_rate_deg_per_s: -3.0,
        },
    ];
    assert_eq!(
        derive_heading_plant_gain(&same_response_direction),
        Err(DerivationError::HeadingPlantNotOpposite)
    );
    let symmetric_operating_pair = [
        HeadingPlantSample {
            differential_command: 8.0,
            yaw_rate_deg_per_s: -3.2,
        },
        HeadingPlantSample {
            differential_command: -8.0,
            yaw_rate_deg_per_s: 3.2,
        },
    ];
    let symmetric = match identify_heading_plant(&symmetric_operating_pair) {
        Ok(identification) => identification,
        Err(error) => panic!("symmetric operating pair must derive: {error:?}"),
    };
    assert_close(symmetric.gain, 0.4);
    assert_close(symmetric.bias_deg_per_s, 0.0);

    // Single-sign fallback keeps the median of |rate| / |command| and reports
    // no identifiable bias.
    let single_sign = [HeadingPlantSample {
        differential_command: 8.0,
        yaw_rate_deg_per_s: -3.2,
    }];
    let single = match identify_heading_plant(&single_sign) {
        Ok(identification) => identification,
        Err(error) => panic!("single-sign sample must derive: {error:?}"),
    };
    assert_close(single.gain, 0.4);
    assert_close(single.bias_deg_per_s, 0.0);

    let mut non_finite = samples[0];
    non_finite.differential_command = f32::NAN;
    assert_eq!(
        derive_heading_plant_gain(&[non_finite]),
        Err(DerivationError::NonFinite {
            field: TuningField::HeadingDifferentialCommand
        })
    );
    assert_eq!(
        heading_gains_for_plant(f32::NAN),
        Err(DerivationError::NonFinite {
            field: TuningField::HeadingPlantGain
        })
    );
    assert_eq!(
        heading_gains_for_plant(0.0),
        Err(DerivationError::OutOfRange {
            field: TuningField::HeadingPlantGain
        })
    );
    let invalid_gains = HeadingGainTuning {
        straight_imu_kp: 100.0,
        straight_imu_ki: 1.0,
        straight_imu_kd: 0.5,
    };
    assert_eq!(
        invalid_gains.validate(),
        Err(DerivationError::OutOfRange {
            field: TuningField::StraightImuKp
        })
    );
}

#[test]
fn partial_tuning_builders_apply_each_derived_group() {
    let still = StillTuning {
        still_accel_residual_g: 0.08,
        still_gyro_dps: 4.0,
        rest_delta_deg: 0.25,
    };
    let stop = StopTuning {
        default_stop_time_ms: 95.0,
        min_stop_time_ms: 24.0,
        max_stop_time_ms: 280.0,
        min_stop_observe_rate_deg_per_ms: 0.012,
        min_stop_observe_rate_revs_per_ms: 0.000_06,
        fine_stop_observe_rate_deg_per_ms: 0.0012,
    };
    let onset = MotionOnsetTuning {
        motion_onset_rate_deg_per_ms: 0.003,
        motion_onset_rate_revs_per_ms: 0.000_3,
    };
    let heading = HeadingGainTuning {
        straight_imu_kp: 2.2,
        straight_imu_ki: 0.7,
        straight_imu_kd: 0.55,
    };
    let tuning = DriveTuning::DEFAULT
        .with_still_tuning(still)
        .with_stop_tuning(stop)
        .with_motion_onset_tuning(onset)
        .with_heading_gain_tuning(heading)
        .with_motor_floor(Some(60));
    assert_close(tuning.still_accel_residual_g, 0.08);
    assert_close(tuning.rest_delta_deg, 0.25);
    assert_close(tuning.default_stop_time_ms, 95.0);
    assert_close(tuning.motion_onset_rate_deg_per_ms, 0.003);
    assert_close(tuning.straight_imu_kd, 0.55);
    assert_eq!(tuning.step_speed_start, 65);
    assert_eq!(tuning.step_speed_min, 55);
    assert_eq!(tuning.step_speed_max, 90);
}

// ── Intent plumbing ──────────────────────────────────────────────────────────

#[test]
fn default_intent_matches_new_with_default_tuning() {
    let params = straight(100.0, 60);
    let mut plain = Intent::new(params, START_MS);
    let mut tuned = Intent::new_with_tuning(params, DriveTuning::DEFAULT, START_MS);
    let start = observation(START_MS, None, Some(yaw_sample(0.0, START_MS)), None);
    assert_eq!(plain.step(&start).action, tuned.step(&start).action);
    for tick in 0..30_u64 {
        let now_ms = START_MS + 20 * (tick + 1);
        let counts = 500 + u16::try_from(tick).unwrap_or(u16::MAX);
        let sample = observation(
            now_ms,
            encoder(counts, counts, now_ms),
            Some(yaw_sample(0.5, now_ms)),
            None,
        );
        assert_eq!(plain.step(&sample).action, tuned.step(&sample).action);
    }
}

#[test]
fn custom_heading_gains_change_the_straight_heading_correction() {
    let params = straight(100.0, 60);
    let custom = DriveTuning {
        straight_imu_kp: 1.0,
        straight_imu_ki: 0.0,
        straight_imu_kd: 0.0,
        ..DriveTuning::DEFAULT
    };
    let mut default_intent = Intent::new(params, START_MS);
    let mut custom_intent = Intent::new_with_tuning(params, custom, START_MS);
    let start = observation(START_MS, None, Some(yaw_sample(0.0, START_MS)), None);
    assert_eq!(
        default_intent.step(&start).action,
        IntentAction::SetTracks { left: 60, right: 60 }
    );
    assert_eq!(
        custom_intent.step(&start).action,
        IntentAction::SetTracks { left: 60, right: 60 }
    );

    let baseline = observation(
        START_MS + 20,
        encoder(500, 500, START_MS + 20),
        Some(yaw_sample(0.0, START_MS + 20)),
        None,
    );
    assert_eq!(
        default_intent.step(&baseline).action,
        IntentAction::WaitUntil {
            deadline_ms: START_MS + 40
        }
    );
    assert_eq!(
        custom_intent.step(&baseline).action,
        IntentAction::WaitUntil {
            deadline_ms: START_MS + 40
        }
    );

    let mut default_action = IntentAction::Finished;
    let mut custom_action = IntentAction::Finished;
    for tick in 0..30_u32 {
        let now_ms = START_MS + 40 + 20 * u64::from(tick);
        let counts = 1_000 + u16::try_from(tick).unwrap_or(u16::MAX);
        let observation = observation(
            now_ms,
            encoder(counts, counts, now_ms),
            Some(yaw_sample(5.0, now_ms)),
            None,
        );
        default_action = default_intent.step(&observation).action;
        custom_action = custom_intent.step(&observation).action;
    }
    assert_eq!(default_action, IntentAction::SetTracks { left: 68, right: 52 });
    assert_eq!(custom_action, IntentAction::SetTracks { left: 65, right: 55 });
}

#[test]
fn custom_stop_time_and_rest_delta_change_the_rotation_landing() {
    let default_params = rotate(30.0, CW);
    let slow_stop = DriveTuning {
        default_stop_time_ms: 200.0,
        min_stop_time_ms: 20.0,
        max_stop_time_ms: 250.0,
        ..DriveTuning::DEFAULT
    };
    let samples = [
        (1_020, 0.0),
        (1_040, -2.0),
        (1_060, -4.0),
        (1_080, -6.0),
        (1_100, -8.0),
        (1_120, -10.0),
        (1_140, -12.0),
        (1_160, -14.0),
        (1_180, -16.0),
        (1_200, -18.0),
        (1_220, -20.0),
    ];
    let mut default_intent = Intent::new(default_params, START_MS);
    let mut slow_intent = Intent::new_with_tuning(default_params, slow_stop, START_MS);
    let mut default_feed = sampled_yaw(&samples);
    let mut slow_feed = sampled_yaw(&samples);
    let mut default_handoff_ms = 0;
    let mut slow_handoff_ms = 0;
    let mut now_ms = START_MS;
    for _ in 0..40 {
        let default_action = default_intent
            .step(&observation(now_ms, None, default_feed(now_ms), None))
            .action;
        let slow_action = slow_intent
            .step(&observation(now_ms, None, slow_feed(now_ms), None))
            .action;
        if default_action == IntentAction::BrakeAll && default_handoff_ms == 0 {
            default_handoff_ms = now_ms;
        }
        if slow_action == IntentAction::BrakeAll && slow_handoff_ms == 0 {
            slow_handoff_ms = now_ms;
        }
        match default_action {
            IntentAction::WaitUntil { deadline_ms } => now_ms = deadline_ms,
            IntentAction::SetTracks { .. } | IntentAction::BrakeAll => now_ms += 20,
            _ => break,
        }
    }
    assert_eq!(default_handoff_ms, 1_220);
    assert_eq!(slow_handoff_ms, 1_100);

    let rest_samples = [(1_020, 0.0), (1_040, -2.0), (1_060, -9.5), (1_180, -9.8)];
    let default_params = rotate(10.0, CW);
    let wide_rest = DriveTuning {
        rest_delta_deg: 0.5,
        ..DriveTuning::DEFAULT
    };
    let mut default_intent = Intent::new(default_params, START_MS);
    let mut custom_intent = Intent::new_with_tuning(default_params, wide_rest, START_MS);
    let (_, default_finished) = run_intent(&mut default_intent, START_MS, sampled_yaw(&rest_samples));
    let (_, custom_finished) = run_intent(&mut custom_intent, START_MS, sampled_yaw(&rest_samples));
    assert_eq!(default_finished, 1_340);
    assert_eq!(custom_finished, 1_240);
}

#[test]
fn custom_step_ladder_changes_the_rotation_correction_step_effort() {
    let params = rotate(10.0, CW);
    let custom = DriveTuning {
        step_speed_start: 70,
        step_speed_max: 90,
        ..DriveTuning::DEFAULT
    };
    let samples = [(1_020, 0.0), (1_040, -2.0), (1_060, -8.0)];
    let mut feed = sampled_yaw(&samples);
    let mut intent = Intent::new_with_tuning(params, custom, START_MS);
    let mut now_ms = START_MS;
    let mut actions = Vec::new();
    for _ in 0..200 {
        let action = intent.step(&observation(now_ms, None, feed(now_ms), None)).action;
        actions.push(action);
        match action {
            IntentAction::WaitUntil { deadline_ms } => now_ms = deadline_ms,
            IntentAction::Finished => break,
            IntentAction::SetTracks { .. }
            | IntentAction::CorrectionStep { .. }
            | IntentAction::BrakeAll
            | IntentAction::CoastAll => {}
        }
        if actions
            .iter()
            .any(|action| matches!(action, IntentAction::CorrectionStep { .. }))
        {
            break;
        }
    }
    assert_eq!(correction_steps(&actions), vec![(70, -70)]);
}

#[test]
fn custom_still_threshold_changes_the_travel_braked_rest() {
    let params = straight(2.08, 60);
    let custom = DriveTuning {
        still_accel_residual_g: 0.5,
        ..DriveTuning::DEFAULT
    };
    let body_motion = BodyMotionSample {
        accel_g: [0.2, 0.0, 1.0],
        gyro_dps: [0.0, 0.0, 0.0],
        roll_deg: 0.0,
        pitch_deg: 0.0,
        timestamp_ms: 0,
    };
    let encoder_table = [
        (1_020_u64, 0_u16, 0_u16),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ];
    let encoder_feed = |now_ms: u64| -> Option<EncoderSample> {
        encoder_table
            .iter()
            .take_while(|(entry_ms, _, _)| *entry_ms <= now_ms)
            .last()
            .map(|&(_, left, right)| EncoderSample {
                left,
                right,
                timestamp_ms: now_ms,
            })
    };
    let mut default_intent = Intent::new(params, START_MS);
    let mut custom_intent = Intent::new_with_tuning(params, custom, START_MS);
    let mut now_ms = START_MS;
    let mut default_finished = false;
    let mut custom_finished = false;
    let mut default_result = None;
    let mut custom_result = None;
    for _ in 0..300 {
        let encoder_sample = encoder_feed(now_ms);
        let yaw = Some(yaw_sample(0.0, now_ms));
        let body = Some(BodyMotionSample {
            timestamp_ms: now_ms,
            ..body_motion
        });
        let default_action = default_intent
            .step(&observation(now_ms, encoder_sample, yaw, body))
            .action;
        let custom_action = custom_intent
            .step(&observation(now_ms, encoder_sample, yaw, body))
            .action;
        if default_action == IntentAction::Finished {
            default_finished = true;
            default_result = Some(now_ms);
        }
        if custom_action == IntentAction::Finished {
            custom_finished = true;
            custom_result = Some(now_ms);
        }
        match custom_action {
            IntentAction::WaitUntil { deadline_ms } => now_ms = deadline_ms,
            IntentAction::SetTracks { .. }
            | IntentAction::CorrectionStep { .. }
            | IntentAction::BrakeAll
            | IntentAction::CoastAll => {}
            IntentAction::Finished => break,
        }
        if now_ms > 2_000 {
            break;
        }
    }
    assert!(!default_finished);
    assert!(custom_finished);
    assert_eq!(custom_result, Some(1_450));
    assert_eq!(default_result, None);
}

#[test]
fn body_motion_stillness_reads_the_tuned_thresholds() {
    let sample = Observation {
        now_ms: START_MS,
        encoder: None,
        yaw: None,
        body_motion: Some(BodyMotionSample {
            accel_g: [0.2, 0.0, 1.0],
            gyro_dps: [0.0, 0.0, 0.0],
            roll_deg: 0.0,
            pitch_deg: 0.0,
            timestamp_ms: START_MS,
        }),
    };
    let motion = match BodyMotion::from_observation(&sample) {
        Some(motion) => motion,
        None => panic!("fresh sample must yield body motion"),
    };
    assert!(!motion.is_still_with_tuning(DriveTuning::DEFAULT));
    let custom = DriveTuning {
        still_accel_residual_g: 0.25,
        ..DriveTuning::DEFAULT
    };
    assert!(motion.is_still_with_tuning(custom));
}

#[test]
fn stop_model_uses_the_tuned_default_gate_and_clamps() {
    let tuning = DriveTuning {
        default_stop_time_ms: 120.0,
        min_stop_time_ms: 30.0,
        max_stop_time_ms: 300.0,
        min_stop_observe_rate_deg_per_ms: 0.02,
        ..DriveTuning::DEFAULT
    };
    let mut model = StopModel::new_with_tuning(tuning);
    assert_close(model.stop_time_ms(), 120.0);
    assert_close(model.predicted_rest_position(0.0, Some(0.1)), 12.0);

    // Below the tuned 0.02 °/ms gate the stop is ignored.
    model.observe_stop(0.0, Some(0.015), 1.5);
    assert_close(model.stop_time_ms(), 120.0);

    // At 0.1 °/ms a 9° rest delta observed 90 ms, blended halfway from 120 ms.
    model.observe_stop(0.0, Some(0.1), 9.0);
    assert_close(model.stop_time_ms(), 105.0);

    // A 1000 ms measurement clamps to the tuned 300 ms maximum.
    model.observe_stop(0.0, Some(0.1), 100.0);
    assert_close(model.stop_time_ms(), 202.5);
}

// ── Field-table codec seam and pure phase policy ─────────────────────────────

#[test]
fn every_calibrated_record_field_is_validated_in_record_order() {
    let fields = [
        TuningField::StillAccelResidualG,
        TuningField::StillGyroDps,
        TuningField::RestDeltaDeg,
        TuningField::DefaultStopTimeMs,
        TuningField::MinStopTimeMs,
        TuningField::MaxStopTimeMs,
        TuningField::MinStopObserveRateDegPerMs,
        TuningField::MinStopObserveRateRevsPerMs,
        TuningField::FineStopObserveRateDegPerMs,
        TuningField::MotionOnsetRateDegPerMs,
        TuningField::MotionOnsetRateRevsPerMs,
        TuningField::StraightImuKp,
        TuningField::StraightImuKi,
        TuningField::StraightImuKd,
    ];
    for (index, field) in fields.into_iter().enumerate() {
        let mut bytes = encoded_sample();
        write_f32(&mut bytes, index, f32::NAN);
        resign(&mut bytes);
        assert_eq!(
            DriveTuningRecord::decode(&bytes),
            Err(RecordError::NonFinite { field }),
            "field index {index} must validate as {field:?}"
        );
    }
}

#[test]
fn post_motion_rest_predicate_matches_the_window_bounds() {
    assert!(!is_post_motion_rest_sample(POST_MOTION_REST_START_MS - 1));
    assert!(is_post_motion_rest_sample(POST_MOTION_REST_START_MS));
    assert!(is_post_motion_rest_sample(POST_MOTION_REST_WINDOW_MS));
    assert!(!is_post_motion_rest_sample(POST_MOTION_REST_WINDOW_MS + 1));
}

#[test]
fn phase_ledger_resolves_partial_and_full_tuning() {
    let ladder = DriveTuning::DEFAULT.with_motor_floor(Some(30));
    assert_eq!(DriveTuningPhases::EMPTY.resolve(ladder), ladder);

    let still = StillTuning {
        still_accel_residual_g: 0.08,
        still_gyro_dps: 4.0,
        rest_delta_deg: 0.25,
    };
    let stop = StopTuning {
        default_stop_time_ms: 120.0,
        min_stop_time_ms: 30.0,
        max_stop_time_ms: 300.0,
        min_stop_observe_rate_deg_per_ms: 0.03,
        min_stop_observe_rate_revs_per_ms: 0.003,
        fine_stop_observe_rate_deg_per_ms: 0.003,
    };
    let onset = MotionOnsetTuning {
        motion_onset_rate_deg_per_ms: 0.02,
        motion_onset_rate_revs_per_ms: 0.002,
    };
    let gains = HeadingGainTuning {
        straight_imu_kp: 2.0,
        straight_imu_ki: 0.8,
        straight_imu_kd: 0.4,
    };

    let partial = DriveTuningPhases::EMPTY.with_still(still).with_stop(stop);
    let resolved_partial = partial.resolve(ladder);
    assert_eq!(resolved_partial.step_speed_start, ladder.step_speed_start);
    assert_close(resolved_partial.still_accel_residual_g, 0.08);
    assert_close(resolved_partial.default_stop_time_ms, 120.0);
    assert_close(
        resolved_partial.motion_onset_rate_deg_per_ms,
        ladder.motion_onset_rate_deg_per_ms,
    );
    assert_close(resolved_partial.straight_imu_kp, ladder.straight_imu_kp);

    let full = partial.with_motion_onset(onset).with_heading_gains(gains);
    let resolved = full.resolve(ladder);
    assert_close(resolved.motion_onset_rate_deg_per_ms, 0.02);
    assert_close(resolved.motion_onset_rate_revs_per_ms, 0.002);
    assert_close(resolved.straight_imu_kp, 2.0);
    assert_close(resolved.straight_imu_ki, 0.8);
    assert_close(resolved.straight_imu_kd, 0.4);
    assert_close(resolved.still_gyro_dps, 4.0);
    assert_close(resolved.rest_delta_deg, 0.25);
    assert_close(resolved.min_stop_observe_rate_revs_per_ms, 0.003);
    assert_eq!(resolved.step_speed_max, ladder.step_speed_max);
}

#[test]
fn covering_still_policy_combines_sources_and_handles_partial_windows() {
    let static_still = StillTuning {
        still_accel_residual_g: 0.08,
        still_gyro_dps: 4.0,
        rest_delta_deg: 0.25,
    };
    let landing = StillTuning {
        still_accel_residual_g: 0.10,
        still_gyro_dps: 2.0,
        rest_delta_deg: 0.12,
    };
    let moderate = StillTuning {
        still_accel_residual_g: 0.04,
        still_gyro_dps: 6.0,
        rest_delta_deg: 0.10,
    };
    let applied = covering_still_tuning(static_still, landing, moderate);
    assert_close(applied.still_accel_residual_g, 0.10);
    assert_close(applied.still_gyro_dps, 6.0);
    assert_close(applied.rest_delta_deg, 0.25);

    // Too few samples yields None instead of an error.
    assert!(post_motion_still_tuning(&[]).is_ok_and(|still| still.is_none()));
    assert!(landing_stop_still_tuning(&[]).is_ok_and(|still| still.is_none()));
    let short = [PostMotionRestSample {
        window_id: 0,
        since_brake_ms: POST_MOTION_REST_START_MS,
        accel_residual_g: 0.05,
        gyro_rate_dps: 0.5,
        yaw_deg: 0.0,
    }];
    assert!(post_motion_still_tuning(&short).is_ok_and(|still| still.is_none()));
    assert!(covering_post_motion_still_tuning(static_still, &short).is_ok_and(|still| still.is_none()));

    // Enough rest samples derive and cover the static lower bound per field.
    let window0 = post_motion_window(0, 0.12, 1.5);
    let window1 = post_motion_window(1, 0.12, 1.5);
    let mut samples = [PostMotionRestSample {
        window_id: 0,
        since_brake_ms: 0,
        accel_residual_g: 0.0,
        gyro_rate_dps: 0.0,
        yaw_deg: 0.0,
    }; 12];
    samples[..6].copy_from_slice(&window0);
    samples[6..].copy_from_slice(&window1);
    let post = match post_motion_still_tuning(&samples) {
        Ok(Some(still)) => still,
        other => panic!("two rest windows must derive: {other:?}"),
    };
    assert_close(post.still_accel_residual_g, 0.15);
    assert_close(post.still_gyro_dps, 1.875);
    let covered = match covering_post_motion_still_tuning(static_still, &samples) {
        Ok(Some(still)) => still,
        other => panic!("post-motion covering must derive: {other:?}"),
    };
    assert_close(covered.still_accel_residual_g, 0.15);
    assert_close(covered.still_gyro_dps, 4.0);
    assert_close(covered.rest_delta_deg, 0.25);

    let landing_window = post_motion_window(0, 0.10, 2.0);
    let landing_still = match landing_stop_still_tuning(&landing_window) {
        Ok(Some(still)) => still,
        other => panic!("one landing rest window must derive: {other:?}"),
    };
    assert_close(landing_still.still_accel_residual_g, 0.125);
    assert_close(landing_still.still_gyro_dps, 2.5);
}
