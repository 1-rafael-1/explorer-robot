//! Host tests for the gravity-referenced body-motion conversion.
//!
//! The observation carries a raw body-motion sample: the IMU's raw
//! accelerometer and gyro plus the DMP roll and pitch for attitude
//! compensation. The conversion subtracts the expected gravity vector from the
//! accelerometer reading, checks the gyro for quiet, and rejects missing or
//! stale samples so a stalled IMU can never read as still.
//!
//! Every assertion uses literal worked-example numbers, never a re-run of the
//! model's arithmetic.

use drive_core::{
    BodyMotion, BodyMotionSample, DirectionalDistanceScale, DistanceScale, DriveDirection, DriveDistanceKind,
    DriveTuning, Intent, IntentAction, IntentParams, Observation,
};

/// Every scenario starts at this instant.
const START_MS: u64 = 1_000;

/// A plain raw body-motion sample.
const fn sample(
    accel_g: [f32; 3],
    gyro_dps: [f32; 3],
    roll_deg: f32,
    pitch_deg: f32,
    timestamp_ms: u64,
) -> BodyMotionSample {
    BodyMotionSample {
        accel_g,
        gyro_dps,
        roll_deg,
        pitch_deg,
        timestamp_ms,
    }
}

/// An observation carrying only the clock and an optional body-motion sample.
const fn observation(now_ms: u64, body_motion: Option<BodyMotionSample>) -> Observation {
    Observation {
        now_ms,
        encoder: None,
        yaw: None,
        body_motion,
    }
}

/// Assert two floats are the same worked-example value.
fn assert_close(actual: f32, expected: f32) {
    assert!((actual - expected).abs() < 1e-4, "expected {expected}, got {actual}");
}

/// The body-motion result of a fresh observation, or a failed assertion.
fn motion(obs: &Observation) -> BodyMotion {
    match BodyMotion::from_observation(obs) {
        Some(motion) => motion,
        None => panic!("a fresh body-motion sample must yield a result"),
    }
}

// ── Static poses ─────────────────────────────────────────────────────────────

#[test]
fn a_static_level_pose_is_still() {
    let obs = observation(
        START_MS,
        Some(sample([0.0, 0.0, 1.0], [0.0, 0.0, 0.0], 0.0, 0.0, START_MS)),
    );

    let motion = motion(&obs);
    assert_close(motion.accel_residual_g, 0.0);
    assert_close(motion.gyro_rate_dps, 0.0);
    assert!(
        motion.is_still_with_tuning(DriveTuning::DEFAULT),
        "a level resting body is still: {motion:?}"
    );
}

#[test]
fn a_static_tilted_pose_is_still() {
    // DMP Z-Y-X Euler orientation R = Rz(yaw)·Ry(pitch)·Rx(roll): at roll 20°
    // and pitch 15° the expected accelerometer reading is
    // (-sin 15°, sin 20°·cos 15°, cos 20°·cos 15°) g.
    let obs = observation(
        START_MS,
        Some(sample(
            [-0.258_819, 0.330_366, 0.907_673],
            [0.0, 0.0, 0.0],
            20.0,
            15.0,
            START_MS,
        )),
    );

    let motion = motion(&obs);
    assert_close(motion.accel_residual_g, 0.0);
    assert!(
        motion.is_still_with_tuning(DriveTuning::DEFAULT),
        "a tilted resting body is still: {motion:?}"
    );
}

// ── Moving samples ───────────────────────────────────────────────────────────

#[test]
fn a_translating_body_is_moving() {
    // 0.2 g along the forward axis above the 1 g gravity reference.
    let obs = observation(
        START_MS,
        Some(sample([0.2, 0.0, 1.0], [0.0, 0.0, 0.0], 0.0, 0.0, START_MS)),
    );

    let motion = motion(&obs);
    assert_close(motion.accel_residual_g, 0.2);
    assert!(
        !motion.is_still_with_tuning(DriveTuning::DEFAULT),
        "an accelerating body is moving: {motion:?}"
    );
}

#[test]
fn a_rotating_body_is_moving() {
    // A quiet accelerometer does not mask a 10 deg/s yaw rate.
    let obs = observation(
        START_MS,
        Some(sample([0.0, 0.0, 1.0], [0.0, 0.0, 10.0], 0.0, 0.0, START_MS)),
    );

    let motion = motion(&obs);
    assert_close(motion.accel_residual_g, 0.0);
    assert_close(motion.gyro_rate_dps, 10.0);
    assert!(
        !motion.is_still_with_tuning(DriveTuning::DEFAULT),
        "a rotating body is moving: {motion:?}"
    );
}

// ── Stale and missing samples ────────────────────────────────────────────────

#[test]
fn a_stale_sample_has_no_body_motion_result() {
    // The sample is fresh through an age of 500 ms and stale one millisecond
    // later.
    let at_limit = observation(
        START_MS + 500,
        Some(sample([0.0, 0.0, 1.0], [0.0, 0.0, 0.0], 0.0, 0.0, START_MS)),
    );
    assert!(BodyMotion::from_observation(&at_limit).is_some());

    let stale = observation(
        START_MS + 501,
        Some(sample([0.0, 0.0, 1.0], [0.0, 0.0, 0.0], 0.0, 0.0, START_MS)),
    );
    assert_eq!(BodyMotion::from_observation(&stale), None);
}

#[test]
fn a_missing_sample_has_no_body_motion_result() {
    assert_eq!(BodyMotion::from_observation(&observation(START_MS, None)), None);
}

// ── The straight approach does not consume the sample yet ─────────────────────

#[test]
fn the_straight_approach_does_not_read_the_body_motion_sample() {
    let scale = match DistanceScale::from_counts_per_cm(10.0) {
        Ok(scale) => scale,
        Err(error) => panic!("10 counts/cm must be inside the plausibility band: {error:?}"),
    };
    let params = IntentParams::DriveDistance {
        kind: DriveDistanceKind::Straight { distance_cm: 100.0 },
        direction: DriveDirection::Forward,
        speed: 60,
        scale: DirectionalDistanceScale::new(Some(scale), Some(scale)),
        approach_floor: 0,
    };
    let with_motion = observation(
        START_MS,
        Some(sample([0.2, 0.0, 1.0], [0.0, 0.0, 10.0], 0.0, 0.0, START_MS)),
    );
    let without_motion = observation(START_MS, None);

    let mut with_intent = Intent::new(params, START_MS);
    let mut without_intent = Intent::new(params, START_MS);
    for _ in 0..4 {
        let with_action = with_intent.step(&with_motion).action;
        let without_action = without_intent.step(&without_motion).action;
        assert_eq!(with_action, without_action);
        assert_ne!(with_action, IntentAction::Finished);
    }
}
