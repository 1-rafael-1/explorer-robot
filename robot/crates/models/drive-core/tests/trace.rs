//! Host tests for the feature-gated `Step::trace` decision snapshot.
//!
//! These run only with the `trace` feature on. The `std`-only rotation tests
//! assert the other half of the contract: `Step::trace` is `None`.

use drive_core::{
    DirectionalDistanceScale, DistanceScale, DriveDirection, DriveDistanceKind, EncoderSample, HandoffState, Intent,
    IntentAction, IntentParams, Observation, RotationDirection, RotationMotion, StepOutcome, Trace, TurnDirection,
    YawSample,
};

/// An observation carrying only the clock and an optional yaw sample.
const fn observation(now_ms: u64, yaw: Option<YawSample>) -> Observation {
    Observation {
        now_ms,
        encoder: None,
        yaw,
        body_motion: None,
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
                yaw_rate_deg_per_ms: None,
                predicted_rest_yaw_deg: None,
                travel_rate_revs_per_ms: None,
                predicted_rest_revs: None,
                travel_slip: None,
                travel_stop_encoder_revs: None,
                travel_imu_displacement_cm: None,
                travel_step_response: None,
                handoff_state: None,
                correction_step: None,
                step_outcome: None,
                correction_rest_delta_deg: None,
                correction_step_target_yaw_deg: None,
                correction_effort: None,
                correction_retry: None,
                correction_stalled: None,
                arc_curvature_bias: None,
                arc_integral_bias: None,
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
            approach_floor: 0,
        },
        start_ms,
    )
}

/// An observation carrying an optional encoder and yaw sample.
const fn distance_observation(now_ms: u64, encoder: Option<EncoderSample>, yaw: Option<YawSample>) -> Observation {
    Observation {
        now_ms,
        encoder,
        yaw,
        body_motion: None,
    }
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
    assert_eq!(start_trace.yaw_rate_deg_per_ms, None);
    assert_eq!(start_trace.predicted_rest_yaw_deg, None);
    assert_eq!(start_trace.handoff_state, Some(drive_core::HandoffState::Main));
    assert_eq!(start_trace.correction_step, None);
    assert_eq!(start_trace.step_outcome, None);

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
    assert_eq!(trace.yaw_rate_deg_per_ms, None);
    assert_eq!(trace.predicted_rest_yaw_deg, Some(0.0));
    assert_eq!(trace.handoff_state, Some(HandoffState::Main));
    assert_eq!(trace.correction_step, None);
    assert_eq!(trace.step_outcome, None);
}

#[test]
fn a_main_phase_trace_carries_yaw_rate_and_predicted_rest() {
    let mut intent = Intent::new(
        IntentParams::RotateExact {
            degrees: 30.0,
            direction: RotationDirection::Clockwise,
            motion: RotationMotion::Stationary { speed: 60 },
            directional_distance_scale: DirectionalDistanceScale::nominal(),
        },
        1_000,
    );
    let _ = intent.step(&observation(1_000, None));
    let _ = intent.step(&observation(1_000, None));
    let _ = intent.step(&observation(1_020, yaw(1_020, 0.0)));

    // -2° over 20 ms is -0.1°/ms; the 80 ms default predicts rest at
    // -2 + (-0.1 × 80) = -10°.
    let step = intent.step(&observation(1_040, yaw(1_040, -2.0)));
    assert_eq!(step.action, IntentAction::SetTracks { left: 60, right: -60 });
    let trace = trace_of(step);
    assert_eq!(trace.handoff_state, Some(HandoffState::Main));
    assert_eq!(trace.yaw_rate_deg_per_ms, Some(-0.1));
    assert!((trace.predicted_rest_yaw_deg.expect("a Predicted Rest") + 10.0).abs() < 1e-3);
    assert_eq!(trace.correction_step, None);
    assert_eq!(trace.step_outcome, None);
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
    // 10° reference. The quieted straight law filters the error and rate-limits
    // the correction, so this first 40 ms tick moves at most 0.8 speed units:
    // 61 / 59, while the trace still reports the raw 5.0° heading error.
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
    assert_eq!(progress.action, IntentAction::SetTracks { left: 61, right: 59 });
    let progress_trace = trace_of(progress);
    assert_eq!(progress_trace.yaw_deg, Some(15.0));
    assert_eq!(progress_trace.target_yaw_deg, Some(10.0));
    assert_close(progress_trace.remaining_revs, 4.7344);
    assert_close(progress_trace.achieved_left_revs, 0.5260);
    assert_close(progress_trace.achieved_right_revs, 0.5260);
    assert_eq!(progress_trace.heading_error_deg, Some(5.0));
    assert_eq!(progress_trace.left, Some(61));
    assert_eq!(progress_trace.right, Some(59));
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
    assert_eq!(step.action, IntentAction::CorrectionStep { left: 55, right: -55 });
    let trace = trace_of(step);
    assert_eq!(trace.left, Some(55));
    assert_eq!(trace.right, Some(-55));
    assert_eq!(trace.handoff_state, Some(HandoffState::FineCorrection));
    assert_eq!(trace.correction_step, Some(0));
    assert_eq!(trace.step_outcome, Some(StepOutcome::Running));
    assert_eq!(trace.yaw_rate_deg_per_ms, Some(0.0));
    assert!((trace.predicted_rest_yaw_deg.expect("a Predicted Rest") + 80.0).abs() < 1e-3);
}

/// A table feed sampled at the 20 ms IMU cadence.
fn sampled(entries: &[(u64, f32)]) -> impl FnMut(u64) -> Option<YawSample> + '_ {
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

/// Run until `Finished`, collecting each action with its trace.
fn trace_run(
    intent: &mut Intent,
    start_ms: u64,
    mut sample_at: impl FnMut(u64) -> Option<YawSample>,
) -> (Vec<(IntentAction, Trace)>, u64) {
    let mut now_ms = start_ms;
    let mut steps = Vec::new();
    loop {
        let step = intent.step(&observation(now_ms, sample_at(now_ms)));
        let trace = trace_of(step);
        steps.push((step.action, trace));
        match step.action {
            IntentAction::WaitUntil { deadline_ms } => now_ms = deadline_ms,
            IntentAction::Finished => return (steps, now_ms),
            _ => {}
        }
        assert!(steps.len() < 5_000, "intent did not reach Finished");
    }
}

#[test]
fn a_fine_correction_trace_carries_step_outcomes_and_resting_state() {
    let samples = &[
        (1_020, 0.0),
        (1_040, -2.0),
        (1_060, -8.0),
        (1_260, -8.42),
        (1_280, -8.84),
        (1_320, -10.0),
    ];
    let mut intent = Intent::new(
        IntentParams::RotateExact {
            degrees: 10.0,
            direction: RotationDirection::Clockwise,
            motion: RotationMotion::Stationary { speed: 60 },
            directional_distance_scale: DirectionalDistanceScale::nominal(),
        },
        1_000,
    );
    let (steps, finished_at) = trace_run(&mut intent, 1_000, sampled(samples));
    assert_eq!(finished_at, 1_480);

    let running = steps
        .iter()
        .find(|(action, _)| matches!(action, IntentAction::CorrectionStep { .. }))
        .expect("a Correction Step is issued");
    assert_eq!(running.1.handoff_state, Some(HandoffState::FineCorrection));
    assert_eq!(running.1.correction_step, Some(0));
    assert_eq!(running.1.step_outcome, Some(StepOutcome::Running));
    assert_eq!(running.1.left, Some(55));
    assert_eq!(running.1.right, Some(-55));

    let step_brake = steps
        .iter()
        .find(|(action, trace)| {
            *action == IntentAction::BrakeAll && trace.step_outcome == Some(StepOutcome::PredictedRestReached)
        })
        .expect("the step ends on Predicted Rest");
    assert_eq!(step_brake.1.handoff_state, Some(HandoffState::FineCorrection));
    assert_eq!(step_brake.1.correction_step, Some(0));
    assert!((step_brake.1.yaw_rate_deg_per_ms.expect("a rate") + 0.021).abs() < 1e-4);
    assert!((step_brake.1.predicted_rest_yaw_deg.expect("a Predicted Rest") + 10.31).abs() < 1e-3);

    let (last_action, last_trace) = steps.last().expect("a terminal step");
    assert_eq!(*last_action, IntentAction::Finished);
    assert_eq!(last_trace.step_outcome, Some(StepOutcome::Converged));
    assert_eq!(last_trace.yaw_rate_deg_per_ms, Some(0.0));
    assert!((last_trace.predicted_rest_yaw_deg.expect("a Predicted Rest") + 10.0).abs() < 1e-3);
    assert_eq!(last_trace.correction_rest_delta_deg, Some(2.0));
    assert_eq!(last_trace.correction_effort, Some(55));
    assert_eq!(last_trace.correction_retry, Some(0));
    assert_eq!(last_trace.correction_stalled, Some(false));
}

/// Step a 10° clockwise turn through the first step and its Braked Rest to the
/// next Correction Step, returning that step's trace.
fn next_correction_step_trace(rest_yaw: f32) -> Trace {
    let samples = [
        (1_020, 0.0),
        (1_040, -2.0),
        (1_060, -8.0),
        (1_260, -8.42),
        (1_280, -8.84),
        (1_330, rest_yaw),
    ];
    let mut sample_at = sampled(&samples);
    let mut intent = Intent::new(
        IntentParams::RotateExact {
            degrees: 10.0,
            direction: RotationDirection::Clockwise,
            motion: RotationMotion::Stationary { speed: 60 },
            directional_distance_scale: DirectionalDistanceScale::nominal(),
        },
        1_000,
    );
    let mut now_ms = 1_000;
    let mut steps = 0;
    loop {
        let step = intent.step(&observation(now_ms, sample_at(now_ms)));
        if matches!(step.action, IntentAction::CorrectionStep { .. }) {
            steps += 1;
            if steps == 2 {
                return trace_of(step);
            }
        }
        match step.action {
            IntentAction::WaitUntil { deadline_ms } => now_ms = deadline_ms,
            IntentAction::Finished => panic!("finished before the next Correction Step"),
            _ => {}
        }
        assert!(steps < 2, "the second Correction Step was never issued");
    }
}

#[test]
fn a_rest_delta_adaptation_moves_the_next_step_target() {
    // The first step ends at −8.84° on Predicted Rest with a 2.31° predicted
    // delta. A −14° rest is a 6° rest delta: the ratio 6/2.31 = 2.597 blends
    // the gain to 1.799, leaving a 1.776° shortfall, so the reversed step
    // targets −11.776° instead of the −10° final target; the same ratio is in
    // the step-response band and lowers the next step effort to 45%.
    let far = next_correction_step_trace(-14.0);
    assert_eq!(far.correction_step, Some(1));
    assert_eq!(far.step_outcome, Some(StepOutcome::Running));
    assert_close(far.correction_rest_delta_deg.expect("a rest delta"), 6.0);
    assert_eq!(far.correction_effort, Some(45));
    assert_eq!(far.correction_retry, Some(0));
    assert_eq!(far.correction_stalled, Some(false));
    assert_close(far.target_yaw_deg.expect("the final target"), -10.0);
    assert_close(far.correction_step_target_yaw_deg.expect("a step target"), -11.776_173);

    // A −10.8° rest is a 2.8° rest delta: the ratio is 1.212 and the gain blends
    // to 1.106, leaving an 0.077° shortfall and a −10.077° step target.
    let near = next_correction_step_trace(-10.8);
    assert_close(near.correction_rest_delta_deg.expect("a rest delta"), 2.8);
    assert_eq!(near.correction_step, Some(1));
    assert_eq!(near.correction_effort, Some(55));
    assert_close(near.correction_step_target_yaw_deg.expect("a step target"), -10.076_712);

    // A −11° rest is a 3.0° rest delta: the ratio 1.299 sits inside the
    // step-response band, giving a rounded 53% effort between the 55% start and
    // 45% floor.
    let middle = next_correction_step_trace(-11.0);
    assert_close(middle.correction_rest_delta_deg.expect("a rest delta"), 3.0);
    assert_eq!(middle.correction_effort, Some(53));
}

#[test]
fn a_stalled_step_trace_carries_retry_effort_and_stall_state() {
    let samples = &[
        (1_020, 0.0),
        (1_040, -2.0),
        (1_060, -9.0),
        (1_260, -9.02),
        (1_280, -9.04),
        (1_600, -9.36),
        (1_620, -10.0),
    ];
    let mut intent = Intent::new(
        IntentParams::RotateExact {
            degrees: 10.0,
            direction: RotationDirection::Clockwise,
            motion: RotationMotion::Stationary { speed: 60 },
            directional_distance_scale: DirectionalDistanceScale::nominal(),
        },
        1_000,
    );
    let (steps, finished_at) = trace_run(&mut intent, 1_000, sampled(samples));
    assert_eq!(finished_at, 1_810);

    let first = steps
        .iter()
        .find(|(action, _)| matches!(action, IntentAction::CorrectionStep { .. }))
        .expect("the first Correction Step");
    assert_eq!(first.1.correction_step, Some(0));
    assert_eq!(first.1.step_outcome, Some(StepOutcome::Running));
    assert_eq!(first.1.correction_effort, Some(55));
    assert_eq!(first.1.correction_retry, Some(0));
    assert_eq!(first.1.correction_stalled, Some(false));
    assert_eq!(first.1.correction_rest_delta_deg, None);
    assert_close(first.1.correction_step_target_yaw_deg.expect("a step target"), -10.0);

    let stalled = steps
        .iter()
        .find(|(action, trace)| *action == IntentAction::BrakeAll && trace.step_outcome == Some(StepOutcome::Stalled))
        .expect("the stalled step brakes");
    assert_eq!(stalled.1.correction_step, Some(0));
    assert_eq!(stalled.1.correction_effort, Some(55));
    assert_eq!(stalled.1.correction_retry, Some(0));
    assert_eq!(stalled.1.correction_stalled, Some(true));

    let second = steps
        .iter()
        .filter(|(action, _)| matches!(action, IntentAction::CorrectionStep { .. }))
        .nth(1)
        .expect("the retry Correction Step");
    assert_eq!(second.1.correction_step, Some(0));
    assert_eq!(second.1.step_outcome, Some(StepOutcome::Running));
    assert_eq!(second.1.correction_effort, Some(65));
    assert_eq!(second.1.correction_retry, Some(1));
    assert_eq!(second.1.correction_stalled, Some(true));
    // The low-rate samples moved the yaw 0.04° before the stall window braked.
    assert_close(second.1.correction_rest_delta_deg.expect("a rest delta"), 0.04);

    let reached = steps
        .iter()
        .find(|(action, trace)| {
            *action == IntentAction::BrakeAll && trace.step_outcome == Some(StepOutcome::PredictedRestReached)
        })
        .expect("the retry ends on Predicted Rest");
    assert_eq!(reached.1.correction_effort, Some(65));
    assert_eq!(reached.1.correction_retry, Some(1));
    assert_eq!(reached.1.correction_stalled, Some(false));

    let (last_action, last_trace) = steps.last().expect("a terminal step");
    assert_eq!(*last_action, IntentAction::Finished);
    assert_eq!(last_trace.step_outcome, Some(StepOutcome::Converged));
    assert_close(last_trace.correction_rest_delta_deg.expect("a rest delta"), 0.96);
}

#[test]
fn an_arc_trace_carries_progress_target_heading_error_and_bias() {
    let scale = match DistanceScale::from_counts_per_cm(10.0) {
        Ok(scale) => scale,
        Err(error) => panic!("10 counts/cm must be inside the plausibility band: {error:?}"),
    };
    let scale = DirectionalDistanceScale::new(Some(scale), Some(scale));
    let mut intent = Intent::new(
        IntentParams::DriveDistance {
            kind: DriveDistanceKind::CurveArc {
                radius_cm: 20.0,
                arc_length_cm: 50.0,
                direction: TurnDirection::Left,
            },
            direction: DriveDirection::Forward,
            speed: 60,
            scale,
            approach_floor: 0,
        },
        1_000,
    );
    let start = trace_of(intent.step(&distance_observation(1_000, None, yaw(1_000, 0.0))));
    assert_eq!(start.target_yaw_deg, Some(0.0));
    assert_eq!(start.heading_error_deg, Some(0.0));
    assert_eq!(start.arc_curvature_bias, Some(0.0));
    assert_eq!(start.arc_integral_bias, Some(0.0));
    assert_eq!(start.yaw_rate_deg_per_ms, None);

    let _ = trace_of(intent.step(&distance_observation(
        1_020,
        Some(EncoderSample {
            left: 0,
            right: 0,
            timestamp_ms: 1_020,
        }),
        yaw(1_020, 0.0),
    )));

    // 1 cm of centreline progress at radius 20: target 2.8648°, fed yaw 1.0° short
    // so the error is +1.0°. The first fresh sample is 40 ms after the reference,
    // so the integral starts at 0.0002 and the bias is 0.01 + 0.0002 = 0.0102;
    // the estimator sees 1.8648° over 40 ms = 0.04662 °/ms.
    let first_step = intent.step(&distance_observation(
        1_040,
        Some(EncoderSample {
            left: 10,
            right: 10,
            timestamp_ms: 1_040,
        }),
        yaw(1_040, 1.864789),
    ));
    assert_eq!(first_step.action, IntentAction::SetTracks { left: 27, right: 60 });
    let first = trace_of(first_step);
    assert_close(first.target_yaw_deg.expect("an arc target"), 2.8648);
    assert_close(first.heading_error_deg.expect("an arc error"), 1.0);
    assert_close(first.arc_curvature_bias.expect("an arc bias"), 0.0102);
    assert_close(first.arc_integral_bias.expect("an arc integral"), 0.0002);
    assert_close(first.yaw_rate_deg_per_ms.expect("a fed yaw rate"), 0.04662);

    // 2 cm progress: target 5.7296°, error still +1.0°, integral 0.0003, bias
    // 0.0103, and the 60 ms yaw-rate filter blends the 0.14324 °/ms fresh rate
    // to 0.07077 °/ms.
    let second_step = intent.step(&distance_observation(
        1_060,
        Some(EncoderSample {
            left: 20,
            right: 20,
            timestamp_ms: 1_060,
        }),
        yaw(1_060, 4.729578),
    ));
    assert_eq!(second_step.action, IntentAction::SetTracks { left: 27, right: 60 });
    let second = trace_of(second_step);
    assert_close(second.target_yaw_deg.expect("an arc target"), 5.7296);
    assert_close(second.heading_error_deg.expect("an arc error"), 1.0);
    assert_close(second.arc_curvature_bias.expect("an arc bias"), 0.0103);
    assert_close(second.arc_integral_bias.expect("an arc integral"), 0.0003);
    assert_close(second.yaw_rate_deg_per_ms.expect("a fed yaw rate"), 0.07077);
}
