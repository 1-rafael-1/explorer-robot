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
fn pulses(actions: &[IntentAction]) -> Vec<(i8, i8)> {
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

    let mut expected = vec![tracks(0, 0), wait(1_020), tracks(47, -47), wait(1_040), BRAKE];
    expected.extend(rest_waits(1_040));
    expected.push(FINISHED);
    assert_eq!(actions, expected);
    assert_eq!(finished_at, 1_240);
    assert_completed(&intent, Some(0.0), -9.8, -0.2, 240);
}

#[test]
fn a_move_during_the_braked_rest_window_restarts_the_settle() {
    // The rest anchor starts at −9.5° at 1 080, but the 1 180 sample moves to
    // −9.8° and restarts the window. Only 1 340 confirms 150 ms at that yaw,
    // where the intent finishes at the resting yaw.
    let samples = &[(1_020, 0.0), (1_040, -2.0), (1_060, -9.5), (1_180, -9.8)];
    let mut intent = Intent::new(rotate(10.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, sampled(samples));

    let mut expected = vec![tracks(0, 0), wait(1_020), tracks(47, -47), wait(1_040), BRAKE];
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

    let mut expected = vec![tracks(0, 0), wait(1_020), tracks(47, -47), wait(1_040), BRAKE];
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
        tracks(47, -47),
        wait(1_040),
        BRAKE,
        wait(1_090),
        wait(1_140),
        wait(1_190),
        wait(1_240),
        correction_step(60, -60),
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

    assert_eq!(correction_steps(&actions), vec![(60, -60)]);
    assert!(actions.contains(&tracks(47, -47)));
}

#[test]
fn a_sign_flip_after_rest_reverses_the_next_correction_step() {
    // The handoff rests at −11°, a 1° overshoot of the −10° target. The next
    // Correction Step reverses direction (CCW, −60 / +60) and Predicted Rest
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

    assert_eq!(correction_steps(&actions), vec![(-60, 60)]);
    assert_eq!(finished_at, 1_460);
    assert_completed(&intent, Some(0.0), -10.1, 0.1, 460);
}

#[test]
fn motion_onset_is_the_minimum_trigger_for_a_step() {
    // After the handoff rests at −9° (1° short), the step sees a −9.3° sample
    // at 1 260 (rate 0.015°/ms) and a −9.55° sample at 1 280 (inside tolerance).
    // Predicted Rest would already cross the target, but motion onset is below
    // the 0.02°/ms threshold, so the step must not end on Predicted Rest alone;
    // it runs to its 1 640 deadline and brakes at 1 645. The resting sample at
    // −9.8° then converges at 1 845.
    let samples = &[
        (1_020, 0.0),
        (1_040, -2.0),
        (1_060, -9.0),
        (1_260, -9.3),
        (1_280, -9.55),
        (1_660, -9.8),
    ];
    let mut intent = Intent::new(rotate(10.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, sampled(samples));

    let step_index = actions
        .iter()
        .position(|action| *action == correction_step(60, -60))
        .expect("a Correction Step is issued");
    let next_brake_offset = actions[step_index + 1..]
        .iter()
        .position(|action| *action == BRAKE)
        .expect("the step ends with a brake");
    // 81 5 ms polls from 1 245 through 1 645, then the timeout brake.
    assert_eq!(next_brake_offset + 1, 82);
    assert_eq!(correction_steps(&actions), vec![(60, -60)]);
    assert_eq!(finished_at, 1_845);
    assert_completed(&intent, Some(0.0), -9.8, -0.2, 845);
}

// ── Fixed effort, exhaustion and while-moving separation ──────────────────────

#[test]
fn the_correction_exhausts_after_fifteen_fixed_effort_steps() {
    // The handoff brakes at −90° and the rest is −80° (10° short). Every step
    // sees no motion and times out at `S + 405`; its braked rest confirms at
    // `S + 605`. The fifteenth rest exhausts the correction at 10 315.
    let samples = &[(1_020, 0.0), (1_040, -90.0), (1_060, -80.0)];
    let mut intent = Intent::new(rotate(90.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, sampled(samples));

    // The turn ramp plus fifteen fixed 60 % Correction Steps.
    let expected_pulses = vec![(60, -60); 16];
    assert_eq!(pulses(&actions), expected_pulses);
    assert_eq!(finished_at, 10_315);
    assert_failed(&intent, DriveFault::CorrectionExhausted, Some(0.0), -80.0, -10.0, 9_315);
}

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
