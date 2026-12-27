//! Host tests for the pure yaw-step bench schedule and measurement aggregators.
//!
//! These exercise the public `yaw_bench` seam directly: the scripted sweep
//! schedule and track mapping, steady-state rate across the ±180° seam,
//! motion-onset delay, and the stop distance/time rest confirmation.

use drive_core::{
    RotationDirection, YawSample,
    yaw_bench::{
        MotionOnsetTracker, SAMPLE_INTERVAL_MS, STEP_DUTY, STOP_DUTY, SWEEP_DUTIES, SWEEP_POINT_COUNT, SWEEP_POINTS,
        SteadyStateTracker, StopMode, StopTracker, direction_label, rotation_tracks, yaw_delta_deg,
    },
};

/// A timestamped yaw sample.
const fn yaw(yaw_deg: f32, timestamp_ms: u64) -> YawSample {
    YawSample { yaw_deg, timestamp_ms }
}

/// Assert two floats are the worked-example value.
fn assert_close(actual: f32, expected: f32) {
    assert!((actual - expected).abs() < 1e-4, "expected {expected}, got {actual}");
}

#[test]
fn sweep_schedule_interleaves_directions_at_ascending_duties() {
    assert_eq!(SWEEP_POINT_COUNT, SWEEP_DUTIES.len() * 2);
    assert_eq!(SWEEP_POINTS.len(), SWEEP_POINT_COUNT);
    for (duty_index, duty) in SWEEP_DUTIES.into_iter().enumerate() {
        let clockwise = SWEEP_POINTS[duty_index * 2];
        let counter_clockwise = SWEEP_POINTS[duty_index * 2 + 1];
        assert_eq!(clockwise.direction, RotationDirection::Clockwise);
        assert_eq!(clockwise.duty, duty);
        assert_eq!(counter_clockwise.direction, RotationDirection::CounterClockwise);
        assert_eq!(counter_clockwise.duty, duty);
    }
    assert!(SWEEP_DUTIES.windows(2).all(|pair| pair[0] < pair[1]));
    assert_eq!(direction_label(RotationDirection::Clockwise), "CW");
    assert_eq!(direction_label(RotationDirection::CounterClockwise), "CCW");
    assert_eq!(StopMode::ALL.map(StopMode::label), ["brake", "coast"]);
    assert_eq!((STEP_DUTY, STOP_DUTY), (60, 60));
    assert_eq!(SAMPLE_INTERVAL_MS, 10);
}

#[test]
fn rotation_tracks_drive_opposite_tracks_and_clamp_duty() {
    assert_eq!(rotation_tracks(RotationDirection::Clockwise, 60), (60, -60));
    assert_eq!(rotation_tracks(RotationDirection::CounterClockwise, 60), (-60, 60));
    assert_eq!(rotation_tracks(RotationDirection::Clockwise, 150), (100, -100));
    assert_eq!(rotation_tracks(RotationDirection::CounterClockwise, 0), (0, 0));
}

#[test]
fn steady_state_tracker_averages_the_window_and_handles_the_seam() {
    let mut tracker = SteadyStateTracker::new();
    tracker.observe(yaw(0.0, 1_000));
    tracker.observe(yaw(10.0, 1_100));
    tracker.observe(yaw(20.0, 1_200));
    let rate = tracker.finish().expect("two samples give a rate");
    assert_eq!(rate.samples, 3);
    assert_eq!(rate.elapsed_ms, 200);
    assert_close(rate.rate_deg_per_s, 100.0);
    assert_eq!(rate.samples, tracker.samples());

    // Crossing +170° to −170° is a +20° change, not −340°.
    let mut wrapped = SteadyStateTracker::new();
    wrapped.observe(yaw(170.0, 1_000));
    wrapped.observe(yaw(-170.0, 1_100));
    let rate = wrapped.finish().expect("a wrapped window gives a rate");
    assert_close(rate.rate_deg_per_s, 200.0);
    assert_close(yaw_delta_deg(170.0, -170.0), 20.0);
}

#[test]
fn steady_state_tracker_ignores_duplicates_stale_and_non_finite_samples() {
    let mut tracker = SteadyStateTracker::new();
    tracker.observe(yaw(0.0, 1_000));
    tracker.observe(yaw(0.0, 1_000));
    tracker.observe(yaw(5.0, 990));
    tracker.observe(yaw(f32::NAN, 1_010));
    assert_eq!(tracker.samples(), 1);
    assert!(tracker.finish().is_none());

    tracker.observe(yaw(5.0, 1_500));
    let rate = tracker.finish().expect("a fresh second sample gives a rate");
    assert_eq!(rate.samples, 2);
    assert_eq!(rate.elapsed_ms, 500);
    assert_close(rate.rate_deg_per_s, 10.0);
}

#[test]
fn motion_onset_reports_the_first_delay_and_ignores_pre_command_samples() {
    let mut tracker = MotionOnsetTracker::new(1_000, 0.0, 0.2);
    assert!(!tracker.observe(yaw(5.0, 990)));
    assert!(!tracker.observe(yaw(0.1, 1_050)));
    assert!(tracker.observe(yaw(0.2, 1_080)));
    assert!(!tracker.observe(yaw(5.0, 1_120)));
    let onset = tracker.onset().expect("onset was recorded");
    assert_eq!(onset.onset_ms, 1_080);
    assert_eq!(onset.delay_ms, 80);
}

#[test]
fn motion_onset_handles_the_seam_and_negative_displacement() {
    let mut tracker = MotionOnsetTracker::new(2_000, 179.0, 0.2);
    assert!(!tracker.observe(yaw(179.1, 2_010)));
    assert!(tracker.observe(yaw(-179.0, 2_030)));
    assert_eq!(tracker.onset().map(|onset| onset.delay_ms), Some(30));
}

#[test]
fn stop_tracker_confirms_rest_after_the_hold_and_reports_distance_and_time() {
    let mut tracker = StopTracker::new(1_000, 0.0, 0.2, 200);
    assert!(!tracker.observe(yaw(10.0, 1_010)));
    assert!(!tracker.observe(yaw(20.0, 1_020)));
    // Still inside the hold: last movement was at 1 020, hold ends at 1 220.
    assert!(!tracker.observe(yaw(20.0, 1_200)));
    assert!(tracker.observe(yaw(20.0, 1_220)));
    assert!(tracker.stopped());
    assert_eq!(tracker.stop_time_ms(), 20);
    assert_close(tracker.stop_distance_deg(), 20.0);
    assert_close(tracker.rest_yaw_deg(), 20.0);
    assert_eq!(tracker.samples(), 4);

    // Further samples cannot move a confirmed stop.
    assert!(!tracker.observe(yaw(40.0, 1_300)));
    assert_close(tracker.rest_yaw_deg(), 20.0);
}

#[test]
fn stop_tracker_wraps_the_stop_distance_across_the_seam() {
    let mut tracker = StopTracker::new(1_000, 175.0, 0.2, 200);
    assert!(!tracker.observe(yaw(-175.0, 1_020)));
    assert!(tracker.observe(yaw(-175.0, 1_220)));
    assert_close(tracker.stop_distance_deg(), 10.0);
    assert_eq!(tracker.stop_time_ms(), 20);
}

#[test]
fn stop_tracker_reports_zero_motion_when_already_still() {
    let mut tracker = StopTracker::new(1_000, 5.0, 0.2, 200);
    assert!(!tracker.observe(yaw(5.0, 1_100)));
    assert!(tracker.observe(yaw(5.1, 1_200)));
    assert_eq!(tracker.stop_time_ms(), 0);
    assert_close(tracker.stop_distance_deg(), 0.0);
}
