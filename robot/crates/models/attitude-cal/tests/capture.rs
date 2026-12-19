//! Host-side integration tests for the Attitude Zero still-window capture.
//!
//! Every assertion is made through the crate's public API. Worked sample
//! timelines use the model's documented constants and timestamps supplied by the
//! test, so the state machine is exercised exactly as the firmware will drive
//! it.

use attitude_cal::{
    CAPTURE_SAMPLE_GAP_MS, CAPTURE_TIMEOUT_MS, Capture, CaptureFailure, CaptureSample, CaptureState,
    MAX_TOTAL_TILT_DEG, Orientation, STILL_SPAN_LIMIT_DEG, STILL_WINDOW_MS,
};

/// Tolerance for comparing angles in degrees.
const EPS_DEG: f32 = 1e-3;

/// Assert `actual` is within [`EPS_DEG`] of `expected`.
fn assert_angle(actual: f32, expected: f32) {
    assert!(
        (actual - expected).abs() <= EPS_DEG,
        "expected {expected} deg, got {actual} deg"
    );
}

/// A capture sample at `timestamp_ms` with zero yaw and the given pitch/roll.
fn sample(timestamp_ms: u64, pitch_deg: f32, roll_deg: f32) -> CaptureSample {
    CaptureSample::new(timestamp_ms, Orientation::new(0.0, pitch_deg, roll_deg))
}

/// One sample per 100 ms from `start_ms` to `end_ms` inclusive, all identical.
fn feed_constant(capture: &mut Capture, start_ms: u64, end_ms: u64, pitch_deg: f32, roll_deg: f32) {
    let mut timestamp_ms = start_ms;
    while timestamp_ms <= end_ms {
        capture.observe(sample(timestamp_ms, pitch_deg, roll_deg));
        timestamp_ms += 100;
    }
}

#[test]
fn capture_starts_only_on_explicit_start() {
    let mut capture = Capture::new();
    assert_eq!(capture.state(), CaptureState::Idle);
    assert_eq!(capture.result(), None);
    assert_eq!(capture.failure(), None);

    // Entering the screen and receiving still readings starts nothing.
    feed_constant(&mut capture, 0, 3_000, 1.0, -0.5);
    assert_eq!(capture.state(), CaptureState::Idle);
    assert_eq!(capture.result(), None);

    capture.start(10_000);
    assert_eq!(capture.state(), CaptureState::Capturing);
    feed_constant(&mut capture, 10_000, 12_000, 1.0, -0.5);
    assert_eq!(capture.state(), CaptureState::Captured);
    assert!(capture.result().is_some());
}

#[test]
fn still_window_requires_the_full_continuous_duration() {
    let mut capture = Capture::new();
    capture.start(0);

    // Samples at 0..=1900 ms are one sample short of the 2 s window.
    feed_constant(&mut capture, 0, STILL_WINDOW_MS - 100, 0.25, -0.25);
    assert_eq!(capture.state(), CaptureState::Capturing);
    assert_eq!(capture.result(), None);

    assert_eq!(
        capture.observe(sample(STILL_WINDOW_MS, 0.25, -0.25)),
        CaptureState::Captured
    );
    assert!(capture.result().is_some());
}

#[test]
fn still_window_span_boundary_is_inclusive_at_half_a_degree() {
    // Exactly 0.5 deg span on both axes qualifies.
    let mut capture = Capture::new();
    capture.start(0);
    for index in 0..=20_u64 {
        let high = index % 2 == 1;
        let pitch_deg = if high { STILL_SPAN_LIMIT_DEG } else { 0.0 };
        let roll_deg = if high {
            STILL_SPAN_LIMIT_DEG / 2.0
        } else {
            -STILL_SPAN_LIMIT_DEG / 2.0
        };
        capture.observe(sample(index * 100, pitch_deg, roll_deg));
    }
    assert_eq!(capture.state(), CaptureState::Captured);

    // A span above 0.5 deg keeps the window from qualifying.
    let mut moving = Capture::new();
    moving.start(0);
    for index in 0..=20_u64 {
        let pitch_deg = if index % 2 == 1 { 0.51 } else { 0.0 };
        moving.observe(sample(index * 100, pitch_deg, 0.0));
    }
    assert_eq!(moving.state(), CaptureState::Capturing);
    assert_eq!(moving.result(), None);
}

#[test]
fn a_reading_gap_resets_the_still_window() {
    let mut capture = Capture::new();
    capture.start(0);
    feed_constant(&mut capture, 0, 1_000, 0.4, 0.0);
    assert_eq!(capture.state(), CaptureState::Capturing);

    // The next reading is older than the gap limit, so the samples before it
    // are not evidence for the new window.
    let resume_ms = 1_000 + CAPTURE_SAMPLE_GAP_MS + 1;
    capture.observe(sample(resume_ms, 0.0, 0.0));
    feed_constant(
        &mut capture,
        resume_ms + 100,
        resume_ms + STILL_WINDOW_MS - 100,
        0.0,
        0.0,
    );
    assert_eq!(capture.state(), CaptureState::Capturing);
    assert_eq!(capture.result(), None);

    capture.observe(sample(resume_ms + STILL_WINDOW_MS, 0.0, 0.0));
    assert_eq!(capture.state(), CaptureState::Captured);
    if let Some(zero) = capture.result() {
        // Only the post-gap values are averaged; the old 0.4 deg samples are gone.
        assert_angle(zero.pitch_deg(), 0.0);
        assert_angle(zero.roll_deg(), 0.0);
    }
}

#[test]
fn capture_averages_the_samples_in_the_qualifying_window() {
    let mut capture = Capture::new();
    capture.start(0);

    // Pitch ramps 0..0.4 deg and roll ramps -0.2..0.2 deg over 21 samples.
    // Both spans stay within 0.5 deg; averages are 0.2 and 0.0 deg.
    for index in 0..=20_u64 {
        let fraction = f32::from(u8::try_from(index).unwrap_or(0)) / 20.0;
        let pitch_deg = 0.4 * fraction;
        let roll_deg = -0.2 + 0.4 * fraction;
        capture.observe(sample(index * 100, pitch_deg, roll_deg));
    }

    assert_eq!(capture.state(), CaptureState::Captured);
    if let Some(zero) = capture.result() {
        assert_angle(zero.pitch_deg(), 0.2);
        assert_angle(zero.roll_deg(), 0.0);
    }
}

#[test]
fn capture_ignores_heading_and_only_captures_tilt() {
    let mut capture = Capture::new();
    capture.start(0);

    for index in 0..=20_u64 {
        let timestamp_ms = index * 100;
        let yaw_deg = f32::from(u16::try_from(timestamp_ms % 360).unwrap_or(0));
        capture.observe(CaptureSample::new(timestamp_ms, Orientation::new(yaw_deg, -1.5, 2.0)));
    }

    assert_eq!(capture.state(), CaptureState::Captured);
    if let Some(zero) = capture.result() {
        assert_angle(zero.pitch_deg(), -1.5);
        assert_angle(zero.roll_deg(), 2.0);
    }
}

#[test]
fn capture_times_out_as_not_still_without_a_result() {
    let mut capture = Capture::new();
    capture.start(0);

    // Alternating 0 and 2 deg keeps the span above 0.5 deg for the whole 15 s.
    for index in 0..=150_u64 {
        let pitch_deg = if index % 2 == 1 { 2.0 } else { 0.0 };
        capture.observe(sample(index * 100, pitch_deg, 0.0));
    }
    assert_eq!(capture.state(), CaptureState::Failed(CaptureFailure::NotStill));
    assert_eq!(capture.failure(), Some(CaptureFailure::NotStill));
    assert_eq!(capture.result(), None);
    assert_eq!(capture.rejected_result(), None);

    // No automatic relaxation: still readings after the timeout do not revive it.
    for index in 151..=200_u64 {
        capture.observe(sample(index * 100, 0.0, 0.0));
    }
    assert_eq!(capture.state(), CaptureState::Failed(CaptureFailure::NotStill));
    assert_eq!(capture.result(), None);
}

#[test]
fn capture_times_out_when_readings_stop_arriving() {
    let mut capture = Capture::new();
    capture.start(0);
    capture.observe(sample(0, 0.0, 0.0));

    assert_eq!(capture.tick(CAPTURE_TIMEOUT_MS - 1), CaptureState::Capturing);
    assert_eq!(
        capture.tick(CAPTURE_TIMEOUT_MS),
        CaptureState::Failed(CaptureFailure::NotStill)
    );
    assert_eq!(capture.result(), None);
}

#[test]
fn capture_rejects_total_tilt_over_ten_degrees_with_a_reason() {
    let mut capture = Capture::new();
    capture.start(0);

    // 8 deg pitch plus 8 deg roll: each axis is below 10 deg, the combined tilt
    // is about 11.3 deg and must be rejected.
    feed_constant(&mut capture, 0, STILL_WINDOW_MS, 8.0, 8.0);

    match capture.state() {
        CaptureState::Failed(CaptureFailure::TiltTooLarge { total_tilt_deg }) => {
            assert!(total_tilt_deg > MAX_TOTAL_TILT_DEG);
            assert_angle(total_tilt_deg, 11.309_109);
        }
        other => unreachable!("expected total-tilt rejection, got {other:?}"),
    }
    assert_eq!(capture.result(), None);
    assert!(matches!(capture.failure(), Some(CaptureFailure::TiltTooLarge { .. })));
    if let Some(rejected) = capture.rejected_result() {
        assert_angle(rejected.pitch_deg(), 8.0);
        assert_angle(rejected.roll_deg(), 8.0);
    } else {
        unreachable!("a total-tilt rejection retains the rejected correction for display");
    }
}

#[test]
fn capture_accepts_total_tilt_at_or_below_ten_degrees() {
    let mut combined = Capture::new();
    combined.start(0);
    feed_constant(&mut combined, 0, STILL_WINDOW_MS, 7.0, 7.0);
    assert_eq!(combined.state(), CaptureState::Captured);
    assert!(combined.result().is_some());

    let mut boundary = Capture::new();
    boundary.start(0);
    feed_constant(&mut boundary, 0, STILL_WINDOW_MS, 10.0, 0.0);
    assert_eq!(boundary.state(), CaptureState::Captured);
    assert!(boundary.result().is_some());
}
