//! Host-side integration tests for the Attitude Zero proper rotation.
//!
//! Every assertion is made through the crate's public API. Expected results are
//! worked examples from the rotation contract in
//! `.scratch/attitude-zero-calibration/spec.md`, never a re-implementation of
//! the crate's conversion.

use attitude_cal::{AttitudeZero, MAX_TOTAL_TILT_DEG, Orientation, SanityError, apply_attitude_zero};

/// Tolerance for comparing angles in degrees.
const EPS_DEG: f32 = 1e-3;

/// Assert `actual` is within [`EPS_DEG`] of `expected`.
fn assert_angle(actual: f32, expected: f32) {
    assert!(
        (actual - expected).abs() <= EPS_DEG,
        "expected {expected} deg, got {actual} deg"
    );
}

/// An Uncorrected Orientation built from its three Euler angles in degrees.
fn orientation(yaw_deg: f32, pitch_deg: f32, roll_deg: f32) -> Orientation {
    Orientation::new(yaw_deg, pitch_deg, roll_deg)
}

#[test]
fn identity_leaves_uncorrected_orientation_unchanged() {
    let uncorrected = orientation(123.45, 6.75, -4.25);
    let identity = AttitudeZero::identity();

    assert_eq!(identity.apply(uncorrected), uncorrected);
    assert_eq!(apply_attitude_zero(uncorrected, &identity), uncorrected);
    assert_eq!(AttitudeZero::default(), identity);
    assert_angle(identity.total_tilt_deg(), 0.0);
    assert_angle(identity.pitch_deg(), 0.0);
    assert_angle(identity.roll_deg(), 0.0);
}

#[test]
fn captured_flat_offset_is_removed_while_heading_is_preserved() {
    let captured = orientation(42.5, 3.25, -2.5);
    let zero = AttitudeZero::from_orientation(captured);

    let corrected = zero.apply(captured);
    assert_angle(corrected.yaw_deg, 42.5);
    assert_angle(corrected.pitch_deg, 0.0);
    assert_angle(corrected.roll_deg, 0.0);
    assert_angle(zero.pitch_deg(), 3.25);
    assert_angle(zero.roll_deg(), -2.5);

    let other_heading = orientation(-117.0, 3.25, -2.5);
    let corrected_other = zero.apply(other_heading);
    assert_angle(corrected_other.yaw_deg, -117.0);
    assert_angle(corrected_other.pitch_deg, 0.0);
    assert_angle(corrected_other.roll_deg, 0.0);
}

#[test]
fn nontrivial_mounting_tilt_is_a_proper_rotation_not_euler_subtraction() {
    // A flat capture with an 8 deg pitch and -6 deg roll mounting tilt.
    let zero = AttitudeZero::from_tilt(8.0, -6.0);

    // Applying the correction to an orientation whose tilt differs from the
    // captured tilt composes proper rotations. Subtracting Euler offsets would
    // wrongly produce (yaw 0, pitch 0, roll 6); the worked quaternion result is
    // (-0.833543, 0.043257, 5.941399) degrees.
    let corrected = zero.apply(orientation(0.0, 8.0, 0.0));
    assert_angle(corrected.yaw_deg, -0.833_542_9);
    assert_angle(corrected.pitch_deg, 0.043_257_47);
    assert_angle(corrected.roll_deg, 5.941_399);
}

#[test]
fn same_rotation_corrects_six_axis_and_nine_axis_heading_modes() {
    let zero = AttitudeZero::from_tilt(4.0, -3.0);
    let six_axis = orientation(15.0, 4.0, -3.0);
    let nine_axis = orientation(120.0, 4.0, -3.0);

    let corrected_six = zero.apply(six_axis);
    let corrected_nine = zero.apply(nine_axis);

    assert_angle(corrected_six.yaw_deg, 15.0);
    assert_angle(corrected_nine.yaw_deg, 120.0);
    assert_angle(corrected_six.pitch_deg, 0.0);
    assert_angle(corrected_six.roll_deg, 0.0);
    assert_angle(corrected_nine.pitch_deg, 0.0);
    assert_angle(corrected_nine.roll_deg, 0.0);
}

#[test]
fn total_tilt_limit_uses_combined_tilt_at_ten_degrees() {
    assert!(AttitudeZero::from_tilt(10.0, 0.0).validate().is_ok());
    assert!(AttitudeZero::from_tilt(0.0, -10.0).validate().is_ok());
    assert!(AttitudeZero::from_tilt(7.0, 7.0).validate().is_ok());

    // Each axis is below 10 deg, but the combined tilt is about 11.3 deg.
    match AttitudeZero::from_tilt(8.0, 8.0).validate() {
        Err(SanityError::TotalTiltTooLarge { total_tilt_deg }) => {
            assert!(total_tilt_deg > MAX_TOTAL_TILT_DEG);
            assert_angle(total_tilt_deg, 11.309_109);
        }
        other => unreachable!("combined 8 deg pitch and roll must be rejected, got {other:?}"),
    }
    assert!(AttitudeZero::from_tilt(10.1, 0.0).validate().is_err());
}
