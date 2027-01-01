//! Host-side tests for Fine Correction and the stationary Undershoot Handoff.
//!
//! Every assertion goes through the public `Intent` surface: the action
//! sequence, the terminal outcome and the telemetry. The expected actions are
//! literal worked examples (the main-phase ramp and handoff, the braked rest
//! polls, the Correction Steps and the resting convergence), never a re-run of
//! the model's arithmetic.
//!
//! The synthetic yaw feed samples at a 20 ms cadence and holds the last table
//! value with a fresh sample timestamp every 20 ms. Correction steps poll every
//! 5 ms, so a fresh sample arrives every 20 ms while the rest window advances in
//! 50 ms polls. A braked rest check starts at the brake, confirms rest after
//! 150 ms inside 0.2°, and times out at +500 ms; a step runs until Predicted
//! Rest reaches the target, crosses it, or times out strictly after `S + 400`.
//!
//! The tests drive the model the way the drive task does: execute a
//! non-blocking action and step again immediately, and sleep to the absolute
//! deadline of a `WaitUntil` before the next observation.

use drive_core::{
    CompletionTelemetry, DirectionalDistanceScale, DriveFault, DriveOutcome, Intent, IntentAction, IntentParams,
    Observation, RotationDirection, RotationMotion, YawSample,
};

/// Clockwise rotation.
const CW: RotationDirection = RotationDirection::Clockwise;
/// A stationary turn at 60 % rotation speed.
const SPEED: RotationMotion = RotationMotion::Stationary { speed: 60 };
/// A turn while moving forward at 50 %; it never enters Fine Correction.
const FORWARD: RotationMotion = RotationMotion::WhileMoving(50);
/// The turn starts at this instant in every scenario.
const START_MS: u64 = 1_000;
/// Synthetic IMU sample cadence (ms).
const SAMPLE_INTERVAL_MS: u64 = 20;

/// An observation carrying only the clock and an optional yaw sample.
const fn observation(now_ms: u64, yaw: Option<YawSample>) -> Observation {
    Observation {
        now_ms,
        encoder: None,
        yaw,
        body_motion: None,
    }
}

/// Rotation parameters.
const fn rotate(degrees: f32, direction: RotationDirection, motion: RotationMotion) -> IntentParams {
    IntentParams::RotateExact {
        degrees,
        direction,
        motion,
        directional_distance_scale: DirectionalDistanceScale::nominal(),
    }
}

/// Samples that exist only at exactly these timestamps.
fn samples_at(entries: &[(u64, f32)]) -> impl FnMut(u64) -> Option<YawSample> + '_ {
    move |now_ms| {
        entries
            .iter()
            .find(|(timestamp_ms, _)| *timestamp_ms == now_ms)
            .map(|&(timestamp_ms, yaw_deg)| YawSample { yaw_deg, timestamp_ms })
    }
}

/// A table feed sampled at the 20 ms IMU cadence.
///
/// The feed emits at most one fresh sample per 20 ms, stamped at the observation
/// time, holding the newest table value. Rapid step polls between samples see
/// `None`; rest polls spaced 50 ms always see fresh samples, so the 150 ms rest
/// window closes after three polls.
fn sampled(entries: &[(u64, f32)]) -> impl FnMut(u64) -> Option<YawSample> + '_ {
    let mut next_sample_ms = 0_u64;
    move |now_ms| {
        if now_ms < next_sample_ms {
            return None;
        }
        let (_, yaw_deg) = entries.iter().take_while(|(entry_ms, _)| *entry_ms <= now_ms).last()?;
        next_sample_ms = now_ms.saturating_add(SAMPLE_INTERVAL_MS);
        Some(YawSample {
            yaw_deg: *yaw_deg,
            timestamp_ms: now_ms,
        })
    }
}

/// Run the adapter contract until `Finished`, returning the actions and the
/// clock value at which the intent finished.
fn run(
    intent: &mut Intent,
    start_ms: u64,
    mut sample_at: impl FnMut(u64) -> Option<YawSample>,
) -> (Vec<IntentAction>, u64) {
    let mut now_ms = start_ms;
    let mut actions = Vec::new();
    loop {
        let step = intent.step(&observation(now_ms, sample_at(now_ms)));
        #[cfg(not(feature = "trace"))]
        assert!(step.trace.is_none(), "trace must be off in a `std`-only build");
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

/// Assert two floats are the same worked-example value.
fn assert_close(actual: f32, expected: f32) {
    assert!((actual - expected).abs() < 1e-3, "expected {expected}, got {actual}");
}

/// Assert the rotate telemetry is the worked example.
fn assert_rotate_telemetry(
    telemetry: CompletionTelemetry,
    start_yaw_deg: Option<f32>,
    final_yaw_deg: f32,
    angle_error_deg: f32,
    duration_ms: u64,
) {
    match telemetry {
        CompletionTelemetry::RotateExact {
            start_yaw_deg: actual_start,
            final_yaw_deg: actual_yaw,
            angle_error_deg: actual_error,
            duration_ms: actual_duration,
            ..
        } => {
            match (actual_start, start_yaw_deg) {
                (Some(actual), Some(expected)) => assert_close(actual, expected),
                (None, None) => {}
                _ => panic!("expected start yaw {start_yaw_deg:?}, got {actual_start:?}"),
            }
            assert_close(actual_yaw, final_yaw_deg);
            assert_close(actual_error, angle_error_deg);
            assert_eq!(actual_duration, duration_ms);
        }
        other => assert!(
            matches!(other, CompletionTelemetry::RotateExact { .. }),
            "expected RotateExact telemetry, got {other:?}"
        ),
    }
}

/// Assert the intent completed with the worked-example telemetry.
fn assert_completed(
    intent: &Intent,
    start_yaw_deg: Option<f32>,
    final_yaw_deg: f32,
    angle_error_deg: f32,
    duration_ms: u64,
) {
    match intent.outcome() {
        Some(DriveOutcome::Completed { telemetry }) => {
            assert_rotate_telemetry(telemetry, start_yaw_deg, final_yaw_deg, angle_error_deg, duration_ms);
        }
        other => assert!(
            matches!(other, Some(DriveOutcome::Completed { .. })),
            "expected Completed, got {other:?}"
        ),
    }
}

/// Assert the intent failed with `fault` and the worked-example telemetry.
fn assert_failed(
    intent: &Intent,
    fault: DriveFault,
    start_yaw_deg: Option<f32>,
    final_yaw_deg: f32,
    angle_error_deg: f32,
    duration_ms: u64,
) {
    match intent.outcome() {
        Some(DriveOutcome::Failed {
            fault: actual_fault,
            telemetry,
        }) => {
            assert_eq!(actual_fault, fault);
            assert_rotate_telemetry(telemetry, start_yaw_deg, final_yaw_deg, angle_error_deg, duration_ms);
        }
        other => assert!(
            matches!(other, Some(DriveOutcome::Failed { .. })),
            "expected Failed {fault:?}, got {other:?}"
        ),
    }
}

/// The non-zero track commands: the turn ramps (`SetTracks`) and the Correction
/// Steps (`CorrectionStep`).
fn track_commands(actions: &[IntentAction]) -> Vec<(i8, i8)> {
    actions
        .iter()
        .filter_map(|action| match action {
            IntentAction::SetTracks { left, right } | IntentAction::CorrectionStep { left, right }
                if *left != 0 || *right != 0 =>
            {
                Some((*left, *right))
            }
            _ => None,
        })
        .collect()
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

/// An ordinary calibrated track command.
const fn tracks(left: i8, right: i8) -> IntentAction {
    IntentAction::SetTracks { left, right }
}

/// The guard-bypassing correction action Fine Correction emits.
const fn correction_step(left: i8, right: i8) -> IntentAction {
    IntentAction::CorrectionStep { left, right }
}

/// A `WaitUntil` action.
const fn wait(deadline_ms: u64) -> IntentAction {
    IntentAction::WaitUntil { deadline_ms }
}

/// The terminal `Finished` action.
const FINISHED: IntentAction = IntentAction::Finished;

/// The active brake stop.
const BRAKE: IntentAction = IntentAction::BrakeAll;

/// The four rest-poll waits after a brake at `brake_ms`.
fn rest_waits(brake_ms: u64) -> [IntentAction; 4] {
    [
        wait(brake_ms + 50),
        wait(brake_ms + 100),
        wait(brake_ms + 150),
        wait(brake_ms + 200),
    ]
}

/// The rest-check waits up to the timeout after a brake at `brake_ms`.
fn rest_timeout_waits(brake_ms: u64) -> [IntentAction; 10] {
    [
        wait(brake_ms + 50),
        wait(brake_ms + 100),
        wait(brake_ms + 150),
        wait(brake_ms + 200),
        wait(brake_ms + 250),
        wait(brake_ms + 300),
        wait(brake_ms + 350),
        wait(brake_ms + 400),
        wait(brake_ms + 450),
        wait(brake_ms + 500),
    ]
}

// ── Convergence at Braked Rest ────────────────────────────────────────────────

#[test]
fn convergence_at_braked_rest_finishes_without_a_step() {
    // The 10° CW turn ramps once, hands off at −2° (8° short), and brakes at
    // 1 040. The stop rests at −9.8°, inside the 0.5° tolerance, so the braked
    // rest check finishes at 1 240 without a Correction Step.
    let samples = &[(1_020, 0.0), (1_040, -2.0), (1_060, -9.8)];
    let mut intent = Intent::new(rotate(10.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, sampled(samples));

    let mut expected = vec![tracks(0, 0), wait(1_020), tracks(60, -60), wait(1_040), BRAKE];
    expected.extend(rest_waits(1_040));
    expected.push(FINISHED);
    assert_eq!(actions, expected);
    assert_eq!(finished_at, 1_240);
    assert_completed(&intent, Some(0.0), -9.8, -0.2, 240);
}

#[test]
fn a_move_during_the_braked_rest_window_restarts_the_rest() {
    // The rest anchor starts at −9.5° at 1 080, but the 1 180 sample moves to
    // −9.8° and restarts the window. Only 1 340 confirms 150 ms at that yaw,
    // where the intent finishes at the resting yaw.
    let samples = &[(1_020, 0.0), (1_040, -2.0), (1_060, -9.5), (1_180, -9.8)];
    let mut intent = Intent::new(rotate(10.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, sampled(samples));

    let mut expected = vec![tracks(0, 0), wait(1_020), tracks(60, -60), wait(1_040), BRAKE];
    expected.extend([
        wait(1_090),
        wait(1_140),
        wait(1_190),
        wait(1_240),
        wait(1_290),
        wait(1_340),
    ]);
    expected.push(FINISHED);
    assert_eq!(actions, expected);
    assert_eq!(finished_at, 1_340);
    assert_completed(&intent, Some(0.0), -9.8, -0.2, 340);
}

#[test]
fn a_missing_rest_sample_fails_with_correction_timeout() {
    // No fresh sample arrives after the handoff brake. Rest cannot be confirmed,
    // so the bounded rest check fails at 1 540 instead of completing on the
    // stop yaw.
    let samples = &[(1_020, 0.0), (1_040, -2.0)];
    let mut intent = Intent::new(rotate(10.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, samples_at(samples));

    let mut expected = vec![tracks(0, 0), wait(1_020), tracks(60, -60), wait(1_040), BRAKE];
    expected.extend(rest_timeout_waits(1_040));
    expected.push(FINISHED);
    assert_eq!(actions, expected);
    assert_eq!(finished_at, 1_540);
    assert_failed(&intent, DriveFault::CorrectionTimeout, Some(0.0), -2.0, -8.0, 540);
}

// ── Correction Step termination and observed stop behaviour ────────────────────

#[test]
fn a_correction_step_ends_on_predicted_rest_using_the_observed_stop() {
    // The handoff brakes at −2° and rests at −8°, so the observed stop is
    // 60 ms and the blended stop model is 70 ms (the default is 80 ms).
    // The step's −8.42° sample would satisfy Predicted Rest with the 80 ms
    // default but not with the observed 70 ms model, so the step keeps running
    // and ends on the next −8.84° sample at 1 280. The post-step rest at −10°
    // then converges.
    let samples = &[
        (1_020, 0.0),
        (1_040, -2.0),
        (1_060, -8.0),
        (1_260, -8.42),
        (1_280, -8.84),
        (1_320, -10.0),
    ];
    let mut intent = Intent::new(rotate(10.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, sampled(samples));

    let mut expected = vec![
        tracks(0, 0),
        wait(1_020),
        tracks(60, -60),
        wait(1_040),
        BRAKE,
        wait(1_090),
        wait(1_140),
        wait(1_190),
        wait(1_240),
        correction_step(55, -55),
        wait(1_245),
        wait(1_250),
        wait(1_255),
        wait(1_260),
        wait(1_265),
        wait(1_270),
        wait(1_275),
        wait(1_280),
        BRAKE,
        wait(1_330),
        wait(1_380),
        wait(1_430),
        wait(1_480),
    ];
    expected.push(FINISHED);
    assert_eq!(actions, expected);
    assert_eq!(finished_at, 1_480);
    assert_completed(&intent, Some(0.0), -10.0, 0.0, 480);
}

#[test]
fn fine_correction_emits_correction_steps_not_set_tracks() {
    // The turn itself uses ordinary SetTracks commands; the correction step is
    // the dedicated CorrectionStep action.
    let samples = &[
        (1_020, 0.0),
        (1_040, -2.0),
        (1_060, -8.0),
        (1_260, -8.42),
        (1_280, -8.84),
        (1_320, -10.0),
    ];
    let mut intent = Intent::new(rotate(10.0, CW, SPEED), START_MS);
    let (actions, _finished_at) = run(&mut intent, START_MS, sampled(samples));

    assert_eq!(correction_steps(&actions), vec![(55, -55)]);
    assert!(actions.contains(&tracks(60, -60)));
}

#[test]
fn a_sign_flip_after_rest_reverses_the_next_correction_step() {
    // The handoff rests at −11°, a 1° overshoot of the −10° target. The next
    // Correction Step reverses direction (CCW, −55 / +55) and Predicted Rest
    // reaches the target at 1 260; the post-step rest at −10.1° converges.
    let samples = &[
        (1_020, 0.0),
        (1_040, -2.0),
        (1_060, -11.0),
        (1_260, -10.5),
        (1_300, -10.1),
    ];
    let mut intent = Intent::new(rotate(10.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, sampled(samples));

    assert_eq!(correction_steps(&actions), vec![(-55, 55)]);
    assert_eq!(finished_at, 1_460);
    assert_completed(&intent, Some(0.0), -10.1, 0.1, 460);
}

#[test]
fn motion_onset_is_the_minimum_trigger_for_a_step() {
    // After the handoff rests at −9° (1° short), the step sees a −9.02° sample
    // at 1 260 and a −9.04° sample at 1 280 (rate 0.001°/ms, below the
    // 0.002°/ms threshold), so motion onset is not seen and the step does not
    // end on Predicted Rest; it stalls at its 1 390 stall deadline, brakes, and
    // retries at 65 %. The retry sees a −9.36° sample at 1 610 (rate
    // 0.016°/ms, above the threshold), reaches Predicted Rest, brakes, and rests
    // at −10° to converge at 1 810.
    let samples = &[
        (1_020, 0.0),
        (1_040, -2.0),
        (1_060, -9.0),
        (1_260, -9.02),
        (1_280, -9.04),
        (1_600, -9.36),
        (1_620, -10.0),
    ];
    let mut intent = Intent::new(rotate(10.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, sampled(samples));

    let step_index = actions
        .iter()
        .position(|action| *action == correction_step(55, -55))
        .expect("a Correction Step is issued");
    let next_brake_offset = actions[step_index + 1..]
        .iter()
        .position(|action| *action == BRAKE)
        .expect("the step ends with a brake");
    // 30 5 ms polls from 1 245 through 1 390, then the stall brake at 1 390.
    assert_eq!(next_brake_offset + 1, 31);
    assert_eq!(correction_steps(&actions), vec![(55, -55), (65, -65)]);
    assert_eq!(finished_at, 1_810);
    assert_completed(&intent, Some(0.0), -10.0, 0.0, 810);
}

#[test]
fn a_low_rate_motion_onset_ends_the_step_before_it_overshoots() {
    // After the handoff rests at −9° (1° short), the step sees steady motion at
    // −0.003°/ms from 1 260. That is above the 0.002°/ms onset threshold (but
    // was below the old 0.005°/ms one), so onset is recognised on the first
    // moving sample and the step ends on Predicted Rest at 1 500 instead of
    // stalling and retrying. The post-step rest at −10° converges at 1 700.
    let mut samples = vec![(1_020, 0.0), (1_040, -2.0), (1_060, -9.0)];
    for step in 1..=13_u64 {
        samples.push((1_260 + 20 * (step - 1), -9.06 - 0.06 * (step - 1) as f32));
    }
    samples.push((1_520, -10.0));
    let mut intent = Intent::new(rotate(10.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, sampled(&samples));

    assert_eq!(correction_steps(&actions), vec![(55, -55)]);
    assert_eq!(finished_at, 1_700);
    assert_completed(&intent, Some(0.0), -10.0, 0.0, 700);
}

#[test]
fn a_stalled_step_retries_at_a_higher_effort_and_converges() {
    // The handoff rests at −8° (2° short). The first 55 % step sees no motion
    // onset, stalls at 1 390, brakes and rests; the 65 % retry starts at 1 590,
    // breaks away on the 1 610 sample and rests at −10°.
    let samples = &[
        (1_020, 0.0),
        (1_040, -2.0),
        (1_060, -8.0),
        (1_600, -8.5),
        (1_620, -10.0),
    ];
    let mut intent = Intent::new(rotate(10.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, sampled(samples));

    assert_eq!(correction_steps(&actions), vec![(55, -55), (65, -65)]);
    assert_eq!(finished_at, 1_810);
    assert_completed(&intent, Some(0.0), -10.0, 0.0, 810);
}

#[test]
fn a_stalled_step_fails_at_the_effort_bound() {
    // The handoff rests at −80° (10° short) and no step ever breaks away. The
    // bounded ladder runs 55 %, 65 %, 75 % and 80 %, stalling and braking each
    // time, then fails the correction after the 80 % rest check confirms.
    let samples = &[(1_020, 0.0), (1_040, -90.0), (1_060, -80.0)];
    let mut intent = Intent::new(rotate(90.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, sampled(samples));

    assert_eq!(
        track_commands(&actions),
        vec![(60, -60), (55, -55), (65, -65), (75, -75), (80, -80)]
    );
    assert_eq!(finished_at, 2_640);
    assert_failed(&intent, DriveFault::CorrectionExhausted, Some(0.0), -80.0, -10.0, 1_640);
}

#[test]
fn a_stalled_step_whose_braked_rest_is_inside_tolerance_completes_without_a_retry() {
    // The handoff rests at −8° (2° short). The 55 % step sees no motion onset,
    // stalls at 1 390, brakes, and its rest lands at −9.7° (0.3° short, inside
    // the ±0.5° tolerance) at 1 490. Converging at Braked Rest finishes at 1 640
    // instead of retrying at a higher effort.
    let samples = &[(1_020, 0.0), (1_040, -2.0), (1_060, -8.0), (1_490, -9.7)];
    let mut intent = Intent::new(rotate(10.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, sampled(samples));

    assert_eq!(correction_steps(&actions), vec![(55, -55)]);
    assert_eq!(finished_at, 1_640);
    assert_completed(&intent, Some(0.0), -9.7, -0.3, 640);
}

#[test]
fn a_stalled_step_at_the_effort_bound_completes_when_rest_is_inside_tolerance() {
    // The handoff rests at −80° (10° short) and the bounded ladder runs 55 %,
    // 65 %, 75 % and 80 %. The 80 % step braked at 2 440 rests at −89.7°
    // (0.3° short, inside tolerance) from 2 540, so the braked rest check
    // completes at 2 690 instead of failing CorrectionExhausted.
    let samples = &[(1_020, 0.0), (1_040, -90.0), (1_060, -80.0), (2_540, -89.7)];
    let mut intent = Intent::new(rotate(90.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, sampled(samples));

    assert_eq!(
        correction_steps(&actions),
        vec![(55, -55), (65, -65), (75, -75), (80, -80)]
    );
    assert_eq!(finished_at, 2_690);
    assert_completed(&intent, Some(0.0), -89.7, -0.3, 1_690);
}

#[test]
fn a_correction_step_times_out_after_motion_onset() {
    // The handoff rests at −80° (10° short). The step breaks away at 0.0205°/ms
    // and moves 0.41° every 20 ms; after 400 ms it is still 1.8° short and its
    // Predicted Rest has not reached the target, so the 1 640 ms deadline brakes
    // it at 1 645. The rest at −89.8° then converges at 1 845.
    let mut samples: Vec<(u64, f32)> = vec![(1_020, 0.0), (1_040, -90.0), (1_060, -80.0)];
    for step in 1..=20_u64 {
        let yaw_deg = -80.0 - 0.41 * step as f32;
        samples.push((1_260 + 20 * (step - 1), yaw_deg));
    }
    samples.push((1_660, -89.8));
    let mut intent = Intent::new(rotate(90.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, sampled(&samples));

    let step_index = actions
        .iter()
        .position(|action| *action == correction_step(55, -55))
        .expect("a Correction Step is issued");
    let next_brake_offset = actions[step_index + 1..]
        .iter()
        .position(|action| *action == BRAKE)
        .expect("the step ends with a brake");
    // 81 5 ms polls from 1 245 through 1 645, then the timeout brake.
    assert_eq!(next_brake_offset + 1, 82);
    assert_eq!(correction_steps(&actions), vec![(55, -55)]);
    assert_eq!(finished_at, 1_845);
    assert_completed(&intent, Some(0.0), -89.8, -0.2, 845);
}

#[test]
fn an_overshoot_ending_inside_tolerance_still_completes() {
    // The handoff rests at −8° (2° short). The step jumps to −10.3° (an
    // overshoot of 0.3°, inside the ±0.5° tolerance), brakes, and converges at
    // that resting yaw.
    let samples = &[(1_020, 0.0), (1_040, -2.0), (1_060, -8.0), (1_260, -10.3)];
    let mut intent = Intent::new(rotate(10.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, sampled(samples));

    assert_eq!(correction_steps(&actions), vec![(55, -55)]);
    assert_eq!(finished_at, 1_460);
    assert_completed(&intent, Some(0.0), -10.3, 0.3, 460);
}

#[test]
fn the_correction_exhausts_after_fifteen_overshoot_iterations() {
    // The handoff rests at −8° (2° short). Each step jumps 1° past the target
    // and rests there, so the next step reverses direction; every cycle takes
    // 220 ms. The fifteenth rest exhausts the correction at 4 540.
    let mut samples: Vec<(u64, f32)> = vec![(1_020, 0.0), (1_040, -2.0), (1_060, -8.0)];
    for index in 0..15_u64 {
        let yaw_deg = if index % 2 == 0 { -11.0 } else { -9.0 };
        samples.push((1_260 + 220 * index, yaw_deg));
    }
    let mut intent = Intent::new(rotate(10.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, sampled(&samples));

    let expected_steps: Vec<(i8, i8)> = (0..15)
        .map(|index| if index % 2 == 0 { (55, -55) } else { (-55, 55) })
        .collect();
    assert_eq!(correction_steps(&actions), expected_steps);
    assert_eq!(finished_at, 4_540);
    assert_failed(&intent, DriveFault::CorrectionExhausted, Some(0.0), -11.0, 1.0, 3_540);
}

#[test]
fn the_overall_turn_timeout_bounds_the_correction_phase() {
    // The handoff rests at −80° (10° short). Every step breaks away, moves 0.5°
    // and times out; each timeout and rest cycle takes 605 ms. The overall 8 s
    // turn deadline is crossed during the rest after the thirteenth step at
    // 9 005, failing with RotationTimeout on the −86.5° rest.
    let mut samples: Vec<(u64, f32)> = vec![(1_020, 0.0), (1_040, -90.0), (1_060, -80.0)];
    for index in 0..14_u64 {
        let yaw_deg = -80.0 - 0.5 * (index + 1) as f32;
        samples.push((1_260 + 605 * index, yaw_deg));
    }
    let mut intent = Intent::new(rotate(90.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, sampled(&samples));

    assert_eq!(
        track_commands(&actions),
        vec![
            (60, -60),
            (55, -55),
            (55, -55),
            (55, -55),
            (55, -55),
            (55, -55),
            (55, -55),
            (55, -55),
            (55, -55),
            (55, -55),
            (55, -55),
            (55, -55),
            (55, -55),
            (55, -55)
        ]
    );
    assert_eq!(finished_at, 9_005);
    assert_failed(&intent, DriveFault::RotationTimeout, Some(0.0), -86.5, -3.5, 8_005);
}

#[test]
fn steps_approach_from_one_side_and_reverse_only_after_overshoot() {
    // The handoff rests at −8° (2° short). Step 1 rests at −9° (still short), so
    // step 2 repeats the clockwise direction. Step 2 rests at −11° (1° past the
    // target), and only then does step 3 reverse to counter-clockwise.
    let samples = &[
        (1_020, 0.0),
        (1_040, -2.0),
        (1_060, -8.0),
        (1_260, -8.6),
        (1_300, -9.0),
        (1_480, -10.5),
        (1_500, -11.0),
        (1_700, -10.4),
        (1_710, -10.0),
    ];
    let mut intent = Intent::new(rotate(10.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, sampled(samples));

    assert_eq!(correction_steps(&actions), vec![(55, -55), (55, -55), (-55, 55)]);
    assert_eq!(finished_at, 1_900);
    assert_completed(&intent, Some(0.0), -10.0, 0.0, 900);
}

#[test]
fn rest_delta_adaptation_changes_the_next_step_trigger() {
    // Both runs take the same first step and end it at −8.84° on Predicted Rest.
    // Run A rests at −14° (6° rest delta): the gain blends to 1.799 with a
    // 1.776° shortfall, and the Step Response ratio 2.597 drops the next step
    // effort to 45%. Run B rests at −16° (8° rest delta): ratio 3.463 blends
    // the gain to 2.232 with a 3.311° shortfall, also dropping to 45%. Both
    // reversed steps end on their first 1 500 sample and rest at −10°.
    let run_rest = |rest_yaw: f32, second_sample: Option<(u64, f32)>, rest_after: u64| {
        let mut samples: Vec<(u64, f32)> = vec![
            (1_020, 0.0),
            (1_040, -2.0),
            (1_060, -8.0),
            (1_260, -8.42),
            (1_280, -8.84),
            (1_330, rest_yaw),
            (1_500, rest_yaw + 0.41),
        ];
        if let Some(sample) = second_sample {
            samples.push(sample);
        }
        samples.push((rest_after, -10.0));
        samples.sort_by_key(|&(timestamp_ms, _)| timestamp_ms);
        let mut intent = Intent::new(rotate(10.0, CW, SPEED), START_MS);
        let (actions, finished_at) = run(&mut intent, START_MS, sampled(&samples));
        (intent, actions, finished_at)
    };

    let (run_a, actions_a, finished_a) = run_rest(-14.0, None, 1_510);
    assert_eq!(correction_steps(&actions_a), vec![(55, -55), (-45, 45)]);
    let brake_offset_a = {
        let step = actions_a
            .iter()
            .rposition(|action| *action == correction_step(-45, 45))
            .expect("the reversed step is issued");
        actions_a[step + 1..]
            .iter()
            .position(|action| *action == BRAKE)
            .expect("the reversed step brakes")
            + 1
    };
    assert_eq!(brake_offset_a, 5);
    assert_eq!(finished_a, 1_700);
    assert_completed(&run_a, Some(0.0), -10.0, 0.0, 700);

    let (run_b, actions_b, finished_b) = run_rest(-16.0, Some((1_520, -15.18)), 1_530);
    assert_eq!(correction_steps(&actions_b), vec![(55, -55), (-45, 45)]);
    let brake_offset_b = {
        let step = actions_b
            .iter()
            .rposition(|action| *action == correction_step(-45, 45))
            .expect("the reversed step is issued");
        actions_b[step + 1..]
            .iter()
            .position(|action| *action == BRAKE)
            .expect("the reversed step brakes")
            + 1
    };
    assert_eq!(brake_offset_b, 5);
    assert_eq!(finished_b, 1_700);
    assert_completed(&run_b, Some(0.0), -10.0, 0.0, 700);
}

#[test]
fn a_skidding_step_lowers_the_effort_and_a_stall_retries_upward_from_it() {
    // The first step skids to −14° (ratio 2.597), lowering the next step's
    // start effort to 45%. That reversed step sees no motion, stalls, and its
    // retry adds the usual 10 points from 45% instead of restarting at 55%.
    let samples = &[
        (1_020, 0.0),
        (1_040, -2.0),
        (1_060, -8.0),
        (1_260, -8.42),
        (1_280, -8.84),
        (1_330, -14.0),
        (1_850, -13.5),
        (1_870, -10.0),
    ];
    let mut intent = Intent::new(rotate(10.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, sampled(samples));

    assert_eq!(correction_steps(&actions), vec![(55, -55), (-45, 45), (-55, 55)]);
    assert_eq!(finished_at, 2_050);
    assert_completed(&intent, Some(0.0), -10.0, 0.0, 1_050);
}

#[test]
fn a_sticky_step_recovers_the_effort_by_half_steps() {
    // The first step skids to −14° (ratio 2.597) so the reversed step starts
    // at 45%. That reversed step rests at −11.8°, close to its predicted
    // −11.776° target (ratio ~0.99), so the effort recovers halfway toward
    // 55%: the next step starts at 50%.
    let samples = &[
        (1_020, 0.0),
        (1_040, -2.0),
        (1_060, -8.0),
        (1_260, -8.42),
        (1_280, -8.84),
        (1_330, -14.0),
        (1_500, -13.59),
        (1_510, -11.8),
        (1_720, -10.5),
        (1_740, -10.0),
    ];
    let mut intent = Intent::new(rotate(10.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, sampled(samples));

    assert_eq!(correction_steps(&actions), vec![(55, -55), (-45, 45), (-50, 50)]);
    assert_eq!(finished_at, 1_920);
    assert_completed(&intent, Some(0.0), -10.0, 0.0, 920);
}

// ── While-moving separation ───────────────────────────────────────────────────

#[test]
fn a_while_moving_turn_never_enters_the_correction_phase() {
    // Same completion sample as a stationary turn, but the while-moving path
    // stops and finishes at once: no rest check, no Correction Step.
    let samples = &[
        (1_020, 0.0),
        (1_040, -30.0),
        (1_060, -70.0),
        (1_080, -89.0),
        (1_100, -90.0),
    ];
    let mut intent = Intent::new(rotate(90.0, CW, FORWARD), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, samples_at(samples));

    assert_eq!(
        actions,
        vec![
            tracks(0, 0),
            wait(1_020),
            tracks(50, 20),
            wait(1_040),
            tracks(50, 20),
            wait(1_060),
            tracks(50, 20),
            wait(1_080),
            tracks(50, 20),
            wait(1_100),
            tracks(0, 0),
            FINISHED,
        ]
    );
    assert_eq!(finished_at, 1_100);
    assert_completed(&intent, Some(0.0), -90.0, 0.0, 100);
}
