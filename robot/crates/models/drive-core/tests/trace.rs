//! Host tests for the feature-gated `Step::trace` decision snapshot.
//!
//! These run only with the `trace` feature on. The `std`-only rotation tests
//! assert the other half of the contract: `Step::trace` is `None`.

use drive_core::{
    DirectionalDistanceScale, DistanceScale, DriveDirection, DriveDistanceKind, EncoderSample, Intent, IntentAction,
    IntentParams, Observation, RotationDirection, RotationMotion, Trace, YawSample,
};

/// An observation carrying only the clock and an optional yaw sample.
const fn observation(now_ms: u64, yaw: Option<YawSample>) -> Observation {
    Observation {
        now_ms,
        encoder: None,
        yaw,
    }
}

/// A yaw sample stamped at `now_ms`.
const fn yaw(now_ms: u64, yaw_deg: f32) -> Option<YawSample> {
    Some(YawSample {
        yaw_deg,
        timestamp_ms: now_ms,
    })
}

/// The snapshot carried by `step`, or a failed assertion.
fn trace_of(step: drive_core::Step) -> Trace {
    match step.trace {
        Some(trace) => trace,
        None => {
            assert!(step.trace.is_some(), "the trace feature is on, so trace must be Some");
            Trace {
                yaw_deg: None,
                target_yaw_deg: None,
                remaining_deg: 0.0,
                remaining_revs: 0.0,
                achieved_left_revs: 0.0,
                achieved_right_revs: 0.0,
                heading_error_deg: None,
                left: None,
                right: None,
                deadline_ms: None,
            }
        }
    }
}

/// Assert two floats are the same worked-example value.
fn assert_close(actual: f32, expected: f32) {
    assert!((actual - expected).abs() < 1e-3, "expected {expected}, got {actual}");
}

/// A straight distance intent with the ten-counts-per-centimetre scale.
fn straight_intent(start_ms: u64) -> Intent {
    let scale = match DistanceScale::from_counts_per_cm(10.0) {
        Ok(scale) => scale,
        Err(error) => panic!("10 counts/cm must be inside the plausibility band: {error:?}"),
    };
    Intent::new(
        IntentParams::DriveDistance {
            kind: DriveDistanceKind::Straight { distance_cm: 100.0 },
            direction: DriveDirection::Forward,
            speed: 60,
            scale: DirectionalDistanceScale::new(Some(scale), Some(scale)),
        },
        start_ms,
    )
}

/// An observation carrying an optional encoder and yaw sample.
const fn distance_observation(now_ms: u64, encoder: Option<EncoderSample>, yaw: Option<YawSample>) -> Observation {
    Observation { now_ms, encoder, yaw }
}

#[test]
fn a_wait_step_traces_its_deadline_and_no_speeds() {
    let mut intent = Intent::new(
        IntentParams::RotateExact {
            degrees: 90.0,
            direction: RotationDirection::Clockwise,
            motion: RotationMotion::Stationary { speed: 60 },
            directional_distance_scale: DirectionalDistanceScale::nominal(),
        },
        1_000,
    );

    let start = intent.step(&observation(1_000, None));
    assert_eq!(start.action, IntentAction::SetTracks { left: 0, right: 0 });
    let start_trace = trace_of(start);
    assert_eq!(start_trace.yaw_deg, None);
    assert_eq!(start_trace.target_yaw_deg, None);
    assert_eq!(start_trace.remaining_revs, 0.0);
    assert_eq!(start_trace.achieved_left_revs, 0.0);
    assert_eq!(start_trace.achieved_right_revs, 0.0);
    assert_eq!(start_trace.heading_error_deg, None);
    assert_eq!(start_trace.left, Some(0));
    assert_eq!(start_trace.right, Some(0));
    assert_eq!(start_trace.deadline_ms, None);

    let wait = trace_of(intent.step(&observation(1_000, None)));
    assert_eq!(wait.deadline_ms, Some(1_020));
    assert_eq!(wait.left, None);
    assert_eq!(wait.right, None);
}

#[test]
fn a_set_tracks_step_traces_the_anchored_decision() {
    let mut intent = Intent::new(
        IntentParams::RotateExact {
            degrees: 90.0,
            direction: RotationDirection::Clockwise,
            motion: RotationMotion::Stationary { speed: 60 },
            directional_distance_scale: DirectionalDistanceScale::nominal(),
        },
        1_000,
    );
    let _ = intent.step(&observation(1_000, None));
    let _ = intent.step(&observation(1_000, None));

    let step = intent.step(&observation(
        1_020,
        Some(YawSample {
            yaw_deg: 0.0,
            timestamp_ms: 1_020,
        }),
    ));
    assert_eq!(step.action, IntentAction::SetTracks { left: 60, right: -60 });

    let trace = trace_of(step);
    assert_eq!(trace.yaw_deg, Some(0.0));
    assert_eq!(trace.target_yaw_deg, Some(-90.0));
    assert!((trace.remaining_deg - 90.0).abs() < 1e-3);
    assert_eq!(trace.remaining_revs, 0.0);
    assert_eq!(trace.achieved_left_revs, 0.0);
    assert_eq!(trace.achieved_right_revs, 0.0);
    assert_eq!(trace.heading_error_deg, None);
    assert_eq!(trace.left, Some(60));
    assert_eq!(trace.right, Some(-60));
    assert_eq!(trace.deadline_ms, None);
}

#[test]
fn a_distance_trace_carries_progress_heading_and_command() {
    let mut intent = straight_intent(1_000);

    let start = intent.step(&distance_observation(
        1_000,
        None,
        Some(YawSample {
            yaw_deg: 10.0,
            timestamp_ms: 1_000,
        }),
    ));
    assert_eq!(start.action, IntentAction::SetTracks { left: 60, right: 60 });
    let start_trace = trace_of(start);
    assert_eq!(start_trace.yaw_deg, Some(10.0));
    assert_eq!(start_trace.target_yaw_deg, Some(10.0));
    assert_close(start_trace.remaining_revs, 5.2604);
    assert_close(start_trace.achieved_left_revs, 0.0);
    assert_close(start_trace.achieved_right_revs, 0.0);
    assert_eq!(start_trace.heading_error_deg, Some(0.0));
    assert_eq!(start_trace.left, Some(60));
    assert_eq!(start_trace.right, Some(60));
    assert_eq!(start_trace.deadline_ms, None);

    let wait = trace_of(intent.step(&distance_observation(1_000, None, None)));
    assert_eq!(wait.deadline_ms, Some(1_020));
    assert_eq!(wait.left, None);
    assert_eq!(wait.right, None);

    // The first encoder sample only sets the delta baseline.
    let _ = intent.step(&distance_observation(
        1_020,
        Some(EncoderSample {
            left: 100,
            right: 100,
            timestamp_ms: 1_020,
        }),
        Some(YawSample {
            yaw_deg: 10.0,
            timestamp_ms: 1_020,
        }),
    ));

    // 100 counts is 0.5260 revolutions per track; the 15° sample is 5° off the
    // 10° reference, clamped to an 8 speed-unit correction: 68 / 52.
    let progress = intent.step(&distance_observation(
        1_040,
        Some(EncoderSample {
            left: 200,
            right: 200,
            timestamp_ms: 1_040,
        }),
        Some(YawSample {
            yaw_deg: 15.0,
            timestamp_ms: 1_040,
        }),
    ));
    assert_eq!(progress.action, IntentAction::SetTracks { left: 68, right: 52 });
    let progress_trace = trace_of(progress);
    assert_eq!(progress_trace.yaw_deg, Some(15.0));
    assert_eq!(progress_trace.target_yaw_deg, Some(10.0));
    assert_close(progress_trace.remaining_revs, 4.7344);
    assert_close(progress_trace.achieved_left_revs, 0.5260);
    assert_close(progress_trace.achieved_right_revs, 0.5260);
    assert_eq!(progress_trace.heading_error_deg, Some(5.0));
    assert_eq!(progress_trace.left, Some(68));
    assert_eq!(progress_trace.right, Some(52));
    assert_eq!(progress_trace.deadline_ms, None);

    let wait_after = trace_of(intent.step(&distance_observation(
        1_040,
        Some(EncoderSample {
            left: 200,
            right: 200,
            timestamp_ms: 1_040,
        }),
        Some(YawSample {
            yaw_deg: 15.0,
            timestamp_ms: 1_040,
        }),
    )));
    assert_eq!(wait_after.deadline_ms, Some(1_060));
}

#[test]
fn a_distance_trace_normalises_heading_error_across_the_seam() {
    let mut plus = straight_intent(1_000);
    let start = plus.step(&distance_observation(
        1_000,
        None,
        Some(YawSample {
            yaw_deg: 170.0,
            timestamp_ms: 1_000,
        }),
    ));
    assert_eq!(trace_of(start).heading_error_deg, Some(0.0));
    let _ = plus.step(&distance_observation(1_000, None, None));
    let _ = plus.step(&distance_observation(
        1_020,
        Some(EncoderSample {
            left: 100,
            right: 100,
            timestamp_ms: 1_020,
        }),
        Some(YawSample {
            yaw_deg: 170.0,
            timestamp_ms: 1_020,
        }),
    ));
    let across = plus.step(&distance_observation(
        1_040,
        Some(EncoderSample {
            left: 200,
            right: 200,
            timestamp_ms: 1_040,
        }),
        Some(YawSample {
            yaw_deg: -170.0,
            timestamp_ms: 1_040,
        }),
    ));
    assert_eq!(trace_of(across).heading_error_deg, Some(20.0));

    let mut minus = straight_intent(1_000);
    let start = minus.step(&distance_observation(
        1_000,
        None,
        Some(YawSample {
            yaw_deg: -170.0,
            timestamp_ms: 1_000,
        }),
    ));
    assert_eq!(trace_of(start).heading_error_deg, Some(0.0));
    let _ = minus.step(&distance_observation(1_000, None, None));
    let _ = minus.step(&distance_observation(
        1_020,
        Some(EncoderSample {
            left: 100,
            right: 100,
            timestamp_ms: 1_020,
        }),
        Some(YawSample {
            yaw_deg: -170.0,
            timestamp_ms: 1_020,
        }),
    ));
    let across = minus.step(&distance_observation(
        1_040,
        Some(EncoderSample {
            left: 200,
            right: 200,
            timestamp_ms: 1_040,
        }),
        Some(YawSample {
            yaw_deg: 170.0,
            timestamp_ms: 1_040,
        }),
    ));
    assert_eq!(trace_of(across).heading_error_deg, Some(-20.0));
}

#[test]
fn a_correction_step_trace_carries_its_track_speeds() {
    let mut intent = Intent::new(
        IntentParams::RotateExact {
            degrees: 90.0,
            direction: RotationDirection::Clockwise,
            motion: RotationMotion::Stationary { speed: 60 },
            directional_distance_scale: DirectionalDistanceScale::nominal(),
        },
        1_000,
    );

    let _ = intent.step(&observation(1_000, None));
    let _ = intent.step(&observation(1_000, None));
    let _ = intent.step(&observation(1_020, yaw(1_020, 0.0)));
    // The turn hands over at −90°; the braked rest check leaves 10° of error.
    assert_eq!(
        intent.step(&observation(1_040, yaw(1_040, -90.0))).action,
        IntentAction::BrakeAll
    );
    let _ = intent.step(&observation(1_040, None));
    let _ = intent.step(&observation(1_090, yaw(1_090, -80.0)));
    let _ = intent.step(&observation(1_140, yaw(1_140, -80.0)));
    let _ = intent.step(&observation(1_190, yaw(1_190, -80.0)));

    let step = intent.step(&observation(1_240, yaw(1_240, -80.0)));
    assert_eq!(step.action, IntentAction::CorrectionStep { left: 60, right: -60 });
    let trace = trace_of(step);
    assert_eq!(trace.left, Some(60));
    assert_eq!(trace.right, Some(-60));
}
