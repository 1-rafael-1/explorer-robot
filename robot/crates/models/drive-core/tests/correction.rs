//! Host-side tests for the provisional post-stop rotation correction phase.
//!
//! Every assertion goes through the public `Intent` surface: the action
//! sequence, the terminal outcome and the telemetry. The expected actions are
//! literal worked examples (the turn, the braked rest polls and the
//! torque-ladder pulses), never a re-run of the model's arithmetic.
//!
//! The `samples_at` feed reports samples only at the exact timestamps listed in
//! a scenario (every other observation carries no yaw); [`holding`] reports a
//! fresh sample every observation using the last listed yaw. That keeps both the
//! sparse-sample and continuous-sample timing explicit:
//!
//! - a pulse starts at `S`, polls every 5 ms, and times out strictly after
//!   `S + 400`;
//! - a braked rest check starts at the stop, polls every 50 ms, confirms rest
//!   after 150 ms inside 0.2°, and times out at `+500` ms.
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
/// A turn while moving forward at 50 %; it never enters the correction phase.
const FORWARD: RotationMotion = RotationMotion::WhileMoving(50);
/// The turn starts at this instant in every scenario.
const START_MS: u64 = 1_000;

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

/// A continuous feed: the yaw holds at the last entry at or before `now_ms`,
/// stamped at `now_ms`, so every poll sees a fresh sample.
fn holding(entries: &[(u64, f32)]) -> impl FnMut(u64) -> Option<YawSample> + '_ {
    move |now_ms| {
        entries
            .iter()
            .take_while(|(start_ms, _)| *start_ms <= now_ms)
            .last()
            .map(|&(_, yaw_deg)| YawSample {
                yaw_deg,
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

/// The non-zero track commands: the turn ramps (`SetTracks`) and the correction
/// steps (`CorrectionStep`).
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

// ── Convergence ───────────────────────────────────────────────────────────────

#[test]
fn convergence_at_entry_finishes_without_a_pulse() {
    // The turn stops at 1 040 (yaw −90) and brakes. The rest check confirms
    // rest at 1 240, and the loop-entry check finishes before any pulse.
    let samples = &[(1_020, 0.0), (1_040, -90.0)];
    let mut intent = Intent::new(rotate(90.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, holding(samples));

    let mut expected = vec![tracks(0, 0), wait(1_020), tracks(60, -60), wait(1_040), BRAKE];
    expected.extend(rest_waits(1_040));
    expected.push(FINISHED);
    assert_eq!(actions, expected);
    assert_eq!(finished_at, 1_240);
    // Correction-inclusive telemetry: the resting final yaw, zero error, the
    // duration through the rest check.
    assert_completed(&intent, Some(0.0), -90.0, 0.0, 240);
}

#[test]
fn a_move_during_the_rest_window_restarts_the_settle() {
    // The rest anchor starts at 1 090 (−90.0°), but the 1 140 sample moves to
    // −90.4° and restarts the window. Only 1 290 confirms 150 ms at that yaw,
    // where the intent finishes at the resting yaw.
    let samples = &[(1_020, 0.0), (1_040, -90.0), (1_090, -90.0), (1_140, -90.4)];
    let mut intent = Intent::new(rotate(90.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, holding(samples));

    let mut expected = vec![tracks(0, 0), wait(1_020), tracks(60, -60), wait(1_040), BRAKE];
    expected.extend([wait(1_090), wait(1_140), wait(1_190), wait(1_240), wait(1_290)]);
    expected.push(FINISHED);
    assert_eq!(actions, expected);
    assert_eq!(finished_at, 1_290);
    assert_completed(&intent, Some(0.0), -90.4, 0.4, 290);
}

#[test]
fn convergence_mid_pulse_stops_settles_and_finishes() {
    // The initial rest check at 1 240 rests 10° short. The first pulse runs;
    // the sample at 1 260 lands inside tolerance (−90.1°), so the pulse brakes
    // and the robot rests at −90.3°. The intent finishes at that resting yaw,
    // not the while-moving sample.
    let samples = &[
        (1_020, 0.0),
        (1_040, -90.0),
        (1_090, -80.0),
        (1_260, -90.1),
        (1_310, -90.3),
    ];
    let mut intent = Intent::new(rotate(90.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, holding(samples));

    let mut expected = vec![tracks(0, 0), wait(1_020), tracks(60, -60), wait(1_040), BRAKE];
    expected.extend(rest_waits(1_040));
    // 10° of error: round(10 × 6) = 60, clamped to the 60 start speed.
    expected.extend([
        correction_step(60, -60),
        wait(1_245),
        wait(1_250),
        wait(1_255),
        wait(1_260),
        BRAKE,
    ]);
    expected.extend(rest_waits(1_260));
    expected.push(FINISHED);
    assert_eq!(actions, expected);
    assert_eq!(finished_at, 1_460);
    assert_completed(&intent, Some(0.0), -90.3, 0.3, 460);
}

#[test]
fn mid_pulse_convergence_that_leaves_tolerance_continues_correction() {
    // Reproduces the observed failure pattern: the first pulse converges while
    // moving at 1 260 (−90.2°), brakes, and the rest check at 1 460 finds a 1°
    // overshoot (−91.0°). The correction increments its iteration, reverses at
    // the 50 speed floor and re-pulses;
    // that pulse converges while moving at 1 480 and rests at 1 680, where the
    // intent finishes with the resting yaw −90.1°.
    let samples = &[
        (1_020, 0.0),
        (1_040, -90.0),
        (1_090, -80.0),
        (1_260, -90.2),
        (1_310, -91.0),
        (1_480, -90.1),
    ];
    let mut intent = Intent::new(rotate(90.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, holding(samples));

    let mut expected = vec![tracks(0, 0), wait(1_020), tracks(60, -60), wait(1_040), BRAKE];
    expected.extend(rest_waits(1_040));
    expected.extend([
        correction_step(60, -60),
        wait(1_245),
        wait(1_250),
        wait(1_255),
        wait(1_260),
        BRAKE,
    ]);
    expected.extend(rest_waits(1_260));
    // 1° reversal at iteration 1: 60 − 2 = 58 from the ladder, clamped to the
    // 50 floor, and the error sign flips the direction.
    expected.extend([
        correction_step(-50, 50),
        wait(1_465),
        wait(1_470),
        wait(1_475),
        wait(1_480),
        BRAKE,
    ]);
    expected.extend(rest_waits(1_480));
    expected.push(FINISHED);
    assert_eq!(actions, expected);
    assert_eq!(finished_at, 1_680);
    assert_completed(&intent, Some(0.0), -90.1, 0.1, 680);
}

#[test]
fn convergence_after_the_post_pulse_rest_check_finishes_without_another_brake() {
    // The pulse overshoots at 1 250 (−90.6°), so it brakes. The rest checks
    // settle at −90.2° inside tolerance, so the correction finishes at 1 450
    // without a second brake command.
    let samples = &[
        (1_020, 0.0),
        (1_040, -90.0),
        (1_090, -80.0),
        (1_250, -90.6),
        (1_300, -90.2),
    ];
    let mut intent = Intent::new(rotate(90.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, holding(samples));

    let mut expected = vec![tracks(0, 0), wait(1_020), tracks(60, -60), wait(1_040), BRAKE];
    expected.extend(rest_waits(1_040));
    expected.extend([
        correction_step(60, -60),
        wait(1_245),
        // −90.6° is a sign flip: the overshoot brakes the pulse.
        wait(1_250),
        BRAKE,
    ]);
    expected.extend(rest_waits(1_250));
    expected.push(FINISHED);
    assert_eq!(actions, expected);
    assert_eq!(finished_at, 1_450);
    assert_completed(&intent, Some(0.0), -90.2, 0.2, 450);
}

#[test]
fn a_missing_rest_sample_fails_with_correction_timeout() {
    // No fresh sample arrives after the brake. Rest cannot be confirmed, so the
    // bounded rest check fails at 1 540 instead of completing on the stop yaw.
    let samples = &[(1_020, 0.0), (1_040, -90.0)];
    let mut intent = Intent::new(rotate(90.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, samples_at(samples));

    let mut expected = vec![tracks(0, 0), wait(1_020), tracks(60, -60), wait(1_040), BRAKE];
    expected.extend(rest_timeout_waits(1_040));
    expected.push(FINISHED);
    assert_eq!(actions, expected);
    assert_eq!(finished_at, 1_540);
    assert_failed(&intent, DriveFault::CorrectionTimeout, Some(0.0), -90.0, 0.0, 540);
}

// ── Torque ladder, timeout and overshoot ──────────────────────────────────────

#[test]
fn fine_correction_emits_correction_steps_not_set_tracks() {
    // The turn itself uses ordinary SetTracks commands; the correction pulse is
    // the dedicated CorrectionStep action.
    let samples = &[(1_020, 0.0), (1_040, -90.0), (1_090, -80.0), (1_260, -90.1)];
    let mut intent = Intent::new(rotate(90.0, CW, SPEED), START_MS);
    let (actions, _finished_at) = run(&mut intent, START_MS, holding(samples));

    let correction_actions: Vec<IntentAction> = actions
        .iter()
        .copied()
        .filter(|action| matches!(action, IntentAction::CorrectionStep { .. }))
        .collect();
    assert_eq!(correction_actions, vec![correction_step(60, -60)]);
    assert!(actions.contains(&tracks(60, -60)));
}

#[test]
fn the_torque_ladder_steps_down_each_iteration() {
    // Ten degrees of error: the 60 start speed steps down by two per iteration.
    // Each pulse times out at `S + 405`, its braked rest confirms at `S + 605`,
    // so the next iteration starts there. The fourth pulse converges at 3 060
    // and rests at 3 260.
    let samples = &[(1_020, 0.0), (1_040, -90.0), (1_090, -80.0), (3_060, -90.0)];
    let mut intent = Intent::new(rotate(90.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, holding(samples));

    assert_eq!(
        pulses(&actions),
        vec![(60, -60), (60, -60), (58, -58), (56, -56), (54, -54)]
    );
    // The turn ramp is the first pulse; the correction ladder follows it.
    assert_eq!(
        &actions[actions.len() - 6..],
        &[BRAKE, wait(3_110), wait(3_160), wait(3_210), wait(3_260), FINISHED]
    );
    assert_eq!(finished_at, 3_260);
    assert_completed(&intent, Some(0.0), -90.0, 0.0, 2_260);
}

#[test]
fn a_sign_flip_after_the_rest_check_reverses_the_next_pulse() {
    // The first pulse is an undershoot (+10°). Its per-iteration timeout brakes
    // it, and the rest check at 1 845 has flipped to −5°: the second pulse
    // reverses direction and sits at the 50 floor. It converges while moving at
    // 1 850 and finishes after resting at 2 050.
    let samples = &[
        (1_020, 0.0),
        (1_040, -90.0),
        (1_090, -80.0),
        (1_695, -95.0),
        (1_850, -90.0),
    ];
    let mut intent = Intent::new(rotate(90.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, holding(samples));

    assert_eq!(pulses(&actions), vec![(60, -60), (60, -60), (-50, 50)]);
    assert_eq!(finished_at, 2_050);
    assert_completed(&intent, Some(0.0), -90.0, 0.0, 1_050);
}

#[test]
fn the_correction_exhausts_after_fifteen_pulses() {
    // The error never returns to tolerance. Every pulse times out at `S + 405`
    // and its braked rest confirms at `S + 605`; the fifteenth rest exhausts it.
    let samples = &[(1_020, 0.0), (1_040, -90.0), (1_090, -80.0)];
    let mut intent = Intent::new(rotate(90.0, CW, SPEED), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, holding(samples));

    // Pulses land at 1 240, 1 845, 2 450, … and step down to the 50 floor.
    assert_eq!(
        pulses(&actions),
        vec![
            (60, -60),
            (60, -60),
            (58, -58),
            (56, -56),
            (54, -54),
            (52, -52),
            (50, -50),
            (50, -50),
            (50, -50),
            (50, -50),
            (50, -50),
            (50, -50),
            (50, -50),
            (50, -50),
            (50, -50),
            (50, -50),
        ]
    );
    // 1 240 + 14 × 605 + 405 + 200 = 10 315.
    assert_eq!(finished_at, 10_315);
    assert_failed(&intent, DriveFault::CorrectionExhausted, Some(0.0), -80.0, -10.0, 9_315);
}

// ── No correction for a while-moving turn ─────────────────────────────────────

#[test]
fn a_while_moving_turn_never_enters_the_correction_phase() {
    // Same completion sample as the stationary turn, but the while-moving path
    // stops and finishes at once: no settle, no pulse.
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
