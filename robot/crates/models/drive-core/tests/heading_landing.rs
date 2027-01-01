//! Host-side tests for the shared heading-target landing (**Fine Correction**).
//!
//! Every assertion goes through the phase's public observation/action seam:
//! seed it with a handoff carrying the target, the current yaw, the yaw-rate
//! estimator and the stop model, then step scripted `Observation`s and assert
//! the action sequence and terminal result. The expected actions and values are
//! literal worked examples, never a re-run of the model's arithmetic.
//!
//! The synthetic yaw feed samples at a 20 ms cadence and holds the last table
//! value with a fresh sample timestamp every 20 ms. Correction steps poll every
//! 5 ms, so a fresh sample arrives every 20 ms while the rest window advances in
//! 50 ms polls. A braked rest check starts at the brake, confirms rest after
//! 150 ms inside 0.2°, and times out at +500 ms; a step runs until Predicted
//! Rest reaches the target, crosses it, or times out strictly after `S + 400`.

use drive_core::{
    Correction, CorrectionTerminal, DriveFault, DriveTuning, FineLandingPolicy, Handoff, HandoffTimes, IntentAction,
    Observation, RotationDirection, StopModel, YawRateEstimator, YawSample,
};

/// The rotation landing's shared tolerance (degrees).
const TOLERANCE_DEG: f32 = 0.5;

/// The straight rest heading landing's target tolerance (degrees).
const STRAIGHT_TOLERANCE_DEG: f32 = 0.2;

/// The straight rest heading landing's bounded fallback tolerance (degrees).
const STRAIGHT_FALLBACK_TOLERANCE_DEG: f32 = 0.5;

/// Clockwise yaw sense.
const CW: RotationDirection = RotationDirection::Clockwise;
/// The owning phase starts at this instant.
const START_MS: u64 = 1_000;
/// The handoff brake occurs at this instant.
const HANDOFF_MS: u64 = 1_040;
/// The owning phase's overall deadline in the default scenarios.
const DEADLINE_MS: u64 = 9_000;

/// An observation carrying only the clock and an optional yaw sample.
const fn observation(now_ms: u64, yaw: Option<YawSample>) -> Observation {
    Observation {
        now_ms,
        encoder: None,
        yaw,
        body_motion: None,
    }
}

/// A fresh table feed sampled every `period_ms`, holding the newest value.
fn sampled_every(period_ms: u64, entries: &[(u64, f32)]) -> impl FnMut(u64) -> Option<YawSample> + '_ {
    let mut next_sample_ms = 0_u64;
    move |now_ms| {
        if now_ms < next_sample_ms {
            return None;
        }
        let (_, yaw_deg) = entries.iter().take_while(|(entry_ms, _)| *entry_ms <= now_ms).last()?;
        next_sample_ms = now_ms.saturating_add(period_ms);
        Some(YawSample {
            yaw_deg: *yaw_deg,
            timestamp_ms: now_ms,
        })
    }
}

/// A fresh table feed sampled at the 20 ms IMU cadence, holding the newest value.
fn sampled(entries: &[(u64, f32)]) -> impl FnMut(u64) -> Option<YawSample> + '_ {
    sampled_every(20, entries)
}

/// The straight rest heading landing policy with the bounded fallback, using
/// either the responsive short-step stopping or the rotation rate/stop gate.
const fn straight_policy(responsive_short_steps: bool) -> FineLandingPolicy {
    FineLandingPolicy {
        fallback_tolerance_deg: Some(STRAIGHT_FALLBACK_TOLERANCE_DEG),
        responsive_short_steps,
    }
}

/// An estimator pre-fed with the owning phase's samples up to the handoff.
fn estimator(samples: &[(u64, f32)]) -> YawRateEstimator {
    let mut estimator = YawRateEstimator::new();
    for &(timestamp_ms, yaw_deg) in samples {
        estimator.update(YawSample { yaw_deg, timestamp_ms });
    }
    estimator
}

/// A handoff at the default timestamps, deadline and rotation tolerance.
fn handoff(target_yaw_deg: f32, yaw_deg: f32, direction: RotationDirection, estimator: YawRateEstimator) -> Handoff {
    handoff_with_tolerance(target_yaw_deg, yaw_deg, direction, TOLERANCE_DEG, estimator)
}

/// A handoff at the default timestamps and deadline with an explicit tolerance.
fn handoff_with_tolerance(
    target_yaw_deg: f32,
    yaw_deg: f32,
    direction: RotationDirection,
    tolerance_deg: f32,
    estimator: YawRateEstimator,
) -> Handoff {
    handoff_with_policy_and_stop(
        target_yaw_deg,
        yaw_deg,
        direction,
        tolerance_deg,
        FineLandingPolicy::strict(),
        estimator,
        StopModel::new(),
    )
}

/// A handoff with an explicit landing policy and stop model.
fn handoff_with_policy_and_stop(
    target_yaw_deg: f32,
    yaw_deg: f32,
    direction: RotationDirection,
    tolerance_deg: f32,
    policy: FineLandingPolicy,
    estimator: YawRateEstimator,
    stop_model: StopModel,
) -> Handoff {
    Handoff {
        target_yaw_deg,
        yaw_deg,
        direction,
        tolerance_deg,
        policy,
        times: HandoffTimes {
            sample_ms: HANDOFF_MS,
            started_at_ms: START_MS,
            deadline_ms: DEADLINE_MS,
            deadline_fault: DriveFault::RotationTimeout,
            now_ms: HANDOFF_MS,
        },
        estimator,
        stop_model,
        tuning: DriveTuning::DEFAULT,
    }
}

/// A stop model blended near the 250 ms clamp so a short-step sample can reach
/// its Predicted Rest target.
fn raised_stop_model() -> StopModel {
    let mut model = StopModel::new();
    for _ in 0..8 {
        model.observe_stop(0.0, Some(0.1), 25.0);
    }
    model
}

/// Run the correction phase until `Finished`.
fn run(
    correction: &mut Correction,
    start_ms: u64,
    mut sample_at: impl FnMut(u64) -> Option<YawSample>,
) -> (Vec<IntentAction>, u64, Option<CorrectionTerminal>) {
    let mut now_ms = start_ms;
    let mut actions = Vec::new();
    loop {
        let action = correction.step(&observation(now_ms, sample_at(now_ms)));
        actions.push(action);
        match action {
            IntentAction::WaitUntil { deadline_ms } => now_ms = deadline_ms,
            IntentAction::Finished => return (actions, now_ms, correction.take_terminal()),
            IntentAction::SetTracks { .. }
            | IntentAction::CorrectionStep { .. }
            | IntentAction::BrakeAll
            | IntentAction::CoastAll => {}
        }
        assert!(actions.len() < 5_000, "correction did not reach Finished");
    }
}

/// Assert two floats are the same worked-example value.
fn assert_close(actual: f32, expected: f32) {
    assert!((actual - expected).abs() < 1e-3, "expected {expected}, got {actual}");
}

/// Assert the terminal result is the worked example.
fn assert_terminal(
    terminal: Option<CorrectionTerminal>,
    fault: Option<DriveFault>,
    final_yaw_deg: f32,
    angle_error_deg: f32,
    duration_ms: u64,
) {
    let terminal = terminal.expect("the correction finished with a terminal result");
    assert_eq!(terminal.fault, fault);
    assert_close(terminal.final_yaw_deg, final_yaw_deg);
    assert_close(terminal.angle_error_deg, angle_error_deg);
    assert_eq!(terminal.duration_ms, duration_ms);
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

/// A `WaitUntil` action.
const fn wait(deadline_ms: u64) -> IntentAction {
    IntentAction::WaitUntil { deadline_ms }
}

/// The terminal `Finished` action.
const FINISHED: IntentAction = IntentAction::Finished;

/// The rest-poll waits after a brake at `brake_ms`.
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
fn shared_landing_converges_at_braked_rest_without_a_step() {
    // The handoff brakes at −2° for the −10° target and rests at −9.8°, inside
    // the 0.5° tolerance, so the braked rest check finishes at 1 240 without a
    // Correction Step.
    let mut correction = Correction::new(handoff(-10.0, -2.0, CW, estimator(&[(1_020, 0.0), (1_040, -2.0)])));
    let (actions, finished_at, terminal) = run(&mut correction, HANDOFF_MS, sampled(&[(1_060, -9.8)]));

    let mut expected = rest_waits(HANDOFF_MS).to_vec();
    expected.push(FINISHED);
    assert_eq!(actions, expected);
    assert_eq!(finished_at, 1_240);
    assert_terminal(terminal, None, -9.8, -0.2, 240);
}

#[test]
fn shared_landing_rotation_tolerance_accepts_a_residual_that_a_tighter_landing_rejects() {
    // The same −0.4° rest residual (resting at −9.6° for the −10° target)
    // converges without a step under the rotation tolerance of 0.5°, while a
    // 0.2° tolerance requires a Correction Step from that same handoff and then
    // converges at −10.1°.
    let mut rotation = Correction::new(handoff(-10.0, -2.0, CW, estimator(&[(1_020, 0.0), (1_040, -2.0)])));
    let (actions, finished_at, terminal) = run(&mut rotation, HANDOFF_MS, sampled(&[(1_060, -9.6)]));
    let mut expected = rest_waits(HANDOFF_MS).to_vec();
    expected.push(FINISHED);
    assert_eq!(actions, expected);
    assert_eq!(finished_at, 1_240);
    assert_terminal(terminal, None, -9.6, -0.4, 240);

    let mut tight = Correction::new(handoff_with_tolerance(
        -10.0,
        -2.0,
        CW,
        0.2,
        estimator(&[(1_020, 0.0), (1_040, -2.0)]),
    ));
    let (actions, finished_at, terminal) = run(&mut tight, HANDOFF_MS, sampled(&[(1_060, -9.6), (1_260, -10.1)]));
    assert_eq!(correction_steps(&actions), vec![(55, -55)]);
    assert_eq!(finished_at, 1_460);
    assert_terminal(terminal, None, -10.1, 0.1, 460);
}

#[test]
fn shared_landing_tight_tolerance_converges_inside_0_2_deg_and_steps_from_0_3_deg() {
    // At a 0.2° tolerance a −0.15° rest residual converges without a step.
    let mut accepts = Correction::new(handoff_with_tolerance(
        -10.0,
        -2.0,
        CW,
        0.2,
        estimator(&[(1_020, 0.0), (1_040, -2.0)]),
    ));
    let (actions, finished_at, terminal) = run(&mut accepts, HANDOFF_MS, sampled(&[(1_060, -9.85)]));
    let mut expected = rest_waits(HANDOFF_MS).to_vec();
    expected.push(FINISHED);
    assert_eq!(actions, expected);
    assert_eq!(finished_at, 1_240);
    assert_terminal(terminal, None, -9.85, -0.15, 240);

    // A −0.3° overshoot (resting at −10.3°) is outside 0.2°, so the landing
    // reverses with one counter-clockwise step and converges at −10.1°.
    let mut steps = Correction::new(handoff_with_tolerance(
        -10.0,
        -2.0,
        CW,
        0.2,
        estimator(&[(1_020, 0.0), (1_040, -2.0)]),
    ));
    let (actions, finished_at, terminal) = run(
        &mut steps,
        HANDOFF_MS,
        sampled(&[(1_060, -10.3), (1_260, -10.1), (1_300, -10.1)]),
    );
    assert_eq!(correction_steps(&actions), vec![(-55, 55)]);
    assert_eq!(finished_at, 1_460);
    assert_terminal(terminal, None, -10.1, 0.1, 460);
}

// ── Correction Step effort and stall-retry ladder ─────────────────────────────

#[test]
fn shared_landing_stalled_step_retries_at_a_higher_effort_and_converges() {
    // The handoff brakes at −2° and rests at −8° (2° short). The 55 % step sees
    // no motion onset, stalls at 1 390, brakes and rests; the 65 % retry starts
    // at 1 590, breaks away and rests at −10° at 1 810.
    let mut correction = Correction::new(handoff(-10.0, -2.0, CW, estimator(&[(1_020, 0.0), (1_040, -2.0)])));
    let samples = &[(1_060, -8.0), (1_600, -8.5), (1_620, -10.0)];
    let (actions, finished_at, terminal) = run(&mut correction, HANDOFF_MS, sampled(samples));

    assert_eq!(correction_steps(&actions), vec![(55, -55), (65, -65)]);
    assert_eq!(finished_at, 1_810);
    assert_terminal(terminal, None, -10.0, 0.0, 810);
}

#[test]
fn shared_landing_stalled_step_exhausts_the_retry_ladder() {
    // The handoff brakes on the −90° target and rests at −80° (10° short). No
    // step ever breaks away, so the bounded ladder runs 55 %, 65 %, 75 % and
    // 80 % and fails the correction on the 80 % rest check at 2 640.
    let mut correction = Correction::new(handoff(-90.0, -90.0, CW, estimator(&[(1_020, 0.0), (1_040, -90.0)])));
    let (actions, finished_at, terminal) = run(&mut correction, HANDOFF_MS, sampled(&[(1_060, -80.0)]));

    assert_eq!(
        correction_steps(&actions),
        vec![(55, -55), (65, -65), (75, -75), (80, -80)]
    );
    assert_eq!(finished_at, 2_640);
    assert_terminal(terminal, Some(DriveFault::CorrectionExhausted), -80.0, -10.0, 1_640);
}

#[test]
fn shared_landing_skidding_step_lowers_the_effort_and_a_stall_retries_upward_from_it() {
    // The first step skids to −14° (ratio 2.597), lowering the next step's
    // start effort to 45%. That reversed step stalls and retries at 55% (45 + 10)
    // instead of restarting at the default effort; it then converges at −10°.
    let mut correction = Correction::new(handoff(-10.0, -2.0, CW, estimator(&[(1_020, 0.0), (1_040, -2.0)])));
    let samples = &[
        (1_060, -8.0),
        (1_260, -8.42),
        (1_280, -8.84),
        (1_330, -14.0),
        (1_850, -13.5),
        (1_870, -10.0),
    ];
    let (actions, finished_at, terminal) = run(&mut correction, HANDOFF_MS, sampled(samples));

    assert_eq!(correction_steps(&actions), vec![(55, -55), (-45, 45), (-55, 55)]);
    assert_eq!(finished_at, 2_050);
    assert_terminal(terminal, None, -10.0, 0.0, 1_050);
}

// ── Iteration bound ───────────────────────────────────────────────────────────

#[test]
fn shared_landing_exhausts_after_fifteen_overshoot_iterations() {
    // The handoff rests at −8° (2° short). Each step jumps 1° past the target
    // and rests there, so the next step reverses direction; every cycle takes
    // 220 ms. The fifteenth rest exhausts the correction at 4 540.
    let mut samples: Vec<(u64, f32)> = vec![(1_060, -8.0)];
    for index in 0..15_u64 {
        let yaw_deg = if index % 2 == 0 { -11.0 } else { -9.0 };
        samples.push((1_260 + 220 * index, yaw_deg));
    }
    let mut correction = Correction::new(handoff(-10.0, -2.0, CW, estimator(&[(1_020, 0.0), (1_040, -2.0)])));
    let (actions, finished_at, terminal) = run(&mut correction, HANDOFF_MS, sampled(&samples));

    let expected_steps: Vec<(i8, i8)> = (0..15)
        .map(|index| if index % 2 == 0 { (55, -55) } else { (-55, 55) })
        .collect();
    assert_eq!(correction_steps(&actions), expected_steps);
    assert_eq!(finished_at, 4_540);
    assert_terminal(terminal, Some(DriveFault::CorrectionExhausted), -11.0, 1.0, 3_540);
}

// ── Overshoot reversal rules ──────────────────────────────────────────────────

#[test]
fn shared_landing_reverses_after_a_handoff_overshoot() {
    // The handoff rests at −11°, a 1° overshoot of the −10° target. The next
    // Correction Step therefore reverses direction (CCW, −55 / +55) and lands
    // the rest at −10.1° to converge.
    let mut correction = Correction::new(handoff(-10.0, -2.0, CW, estimator(&[(1_020, 0.0), (1_040, -2.0)])));
    let samples = &[(1_060, -11.0), (1_260, -10.5), (1_300, -10.1)];
    let (actions, finished_at, terminal) = run(&mut correction, HANDOFF_MS, sampled(samples));

    assert_eq!(correction_steps(&actions), vec![(-55, 55)]);
    assert_eq!(finished_at, 1_460);
    assert_terminal(terminal, None, -10.1, 0.1, 460);
}

#[test]
fn shared_landing_approaches_from_one_side_and_reverses_only_after_overshoot() {
    // The handoff rests at −8° (2° short). Step 1 rests at −9° (still short), so
    // step 2 repeats the clockwise direction. Step 2 rests at −11° (1° past the
    // target), and only then does step 3 reverse to counter-clockwise.
    let mut correction = Correction::new(handoff(-10.0, -2.0, CW, estimator(&[(1_020, 0.0), (1_040, -2.0)])));
    let samples = &[
        (1_060, -8.0),
        (1_260, -8.6),
        (1_300, -9.0),
        (1_480, -10.5),
        (1_500, -11.0),
        (1_700, -10.4),
        (1_710, -10.0),
    ];
    let (actions, finished_at, terminal) = run(&mut correction, HANDOFF_MS, sampled(samples));

    assert_eq!(correction_steps(&actions), vec![(55, -55), (55, -55), (-55, 55)]);
    assert_eq!(finished_at, 1_900);
    assert_terminal(terminal, None, -10.0, 0.0, 900);
}

// ── Existing correction faults ────────────────────────────────────────────────

#[test]
fn shared_landing_fails_with_correction_timeout_when_rest_never_confirms() {
    // No fresh sample arrives after the handoff brake, so Braked Rest cannot be
    // confirmed and the bounded rest check fails at 1 540.
    let mut correction = Correction::new(handoff(-10.0, -2.0, CW, estimator(&[(1_020, 0.0), (1_040, -2.0)])));
    let (actions, finished_at, terminal) = run(&mut correction, HANDOFF_MS, sampled(&[]));

    let mut expected = rest_timeout_waits(HANDOFF_MS).to_vec();
    expected.push(FINISHED);
    assert_eq!(actions, expected);
    assert_eq!(finished_at, 1_540);
    assert_terminal(terminal, Some(DriveFault::CorrectionTimeout), -2.0, -8.0, 540);
}

#[test]
fn shared_landing_fails_with_rotation_timeout_past_the_owning_deadline() {
    // The handoff's overall deadline at 1 100 is crossed during the Rest phase
    // at 1 140, after the braked rest check has seen −9.8° at 1 090 but before
    // its window closes.
    let mut correction = Correction::new(Handoff {
        target_yaw_deg: -10.0,
        yaw_deg: -2.0,
        direction: CW,
        tolerance_deg: TOLERANCE_DEG,
        policy: FineLandingPolicy::strict(),
        times: HandoffTimes {
            sample_ms: HANDOFF_MS,
            started_at_ms: START_MS,
            deadline_ms: 1_100,
            deadline_fault: DriveFault::RotationTimeout,
            now_ms: HANDOFF_MS,
        },
        estimator: estimator(&[(1_020, 0.0), (1_040, -2.0)]),
        stop_model: StopModel::new(),
        tuning: DriveTuning::DEFAULT,
    });
    let (actions, finished_at, terminal) = run(&mut correction, HANDOFF_MS, sampled(&[(1_060, -9.8)]));

    assert_eq!(actions, vec![wait(1_090), wait(1_140), FINISHED]);
    assert_eq!(finished_at, 1_140);
    assert_terminal(terminal, Some(DriveFault::RotationTimeout), -9.8, -0.2, 140);
}

// ── Straight fine landing resolution and fallback ─────────────────────────────

#[test]
fn shared_landing_straight_resolution_early_stop_completes_a_carpet_quantum() {
    // The 0.2° straight landing breaks away at roughly 1° of yaw on carpet.
    // The handoff rests at −9.4° (0.6° short of the −10° target); the first
    // 55 % step moves 1.0° and rests at −10.4° (0.4° past the target). Another
    // full step would only swing back, so the resolution-aware early stop
    // completes at the resting yaw inside the 0.5° fallback at 1 460.
    let mut correction = Correction::new(handoff_with_policy_and_stop(
        -10.0,
        -2.0,
        CW,
        STRAIGHT_TOLERANCE_DEG,
        straight_policy(true),
        estimator(&[(1_020, 0.0), (1_040, -2.0)]),
        StopModel::new(),
    ));
    let (actions, finished_at, terminal) = run(&mut correction, HANDOFF_MS, sampled(&[(1_060, -9.4), (1_260, -10.4)]));

    let mut expected = rest_waits(HANDOFF_MS).to_vec();
    expected.push(IntentAction::CorrectionStep { left: 55, right: -55 });
    expected.extend([wait(1_245), wait(1_250), wait(1_255), wait(1_260)]);
    expected.push(IntentAction::BrakeAll);
    expected.extend(rest_waits(1_260));
    expected.push(FINISHED);
    assert_eq!(actions, expected);
    assert_eq!(correction_steps(&actions), vec![(55, -55)]);
    assert_eq!(finished_at, 1_460);
    assert_terminal(terminal, None, -10.4, 0.4, 460);
}

#[test]
fn shared_landing_straight_fallback_rejects_a_resting_error_beyond_it() {
    // The handoff rests 0.6° short (outside the 0.5° fallback). Each 1.2° step
    // swings 0.6° past the target and back, so the fallback never applies and
    // the fifteenth rest still misses by 0.6°, exhausting the correction.
    let mut samples: Vec<(u64, f32)> = vec![(1_060, -9.4)];
    for index in 0..15_u64 {
        let yaw_deg = if index % 2 == 0 { -10.6 } else { -9.4 };
        samples.push((1_260 + 220 * index, yaw_deg));
    }
    let mut correction = Correction::new(handoff_with_policy_and_stop(
        -10.0,
        -2.0,
        CW,
        STRAIGHT_TOLERANCE_DEG,
        straight_policy(true),
        estimator(&[(1_020, 0.0), (1_040, -2.0)]),
        StopModel::new(),
    ));
    let (actions, finished_at, terminal) = run(&mut correction, HANDOFF_MS, sampled(&samples));

    let expected_steps: Vec<(i8, i8)> = (0..15)
        .map(|index| if index % 2 == 0 { (55, -55) } else { (-55, 55) })
        .collect();
    assert_eq!(correction_steps(&actions), expected_steps);
    assert_eq!(finished_at, 4_540);
    assert_terminal(terminal, Some(DriveFault::CorrectionExhausted), -10.6, 0.6, 3_540);
}

#[test]
fn shared_landing_straight_does_not_early_stop_while_another_step_can_improve() {
    // The handoff rests 0.6° short and the first step moves only 0.2° to a
    // 0.4° short rest. That is inside the 0.5° fallback, but not inside half
    // the 0.2° rest delta (0.1°), so the landing must take another clockwise
    // step rather than early-stop or reverse; the next 0.5° step rests at
    // −10.1°, inside the 0.2° target tolerance, and converges at 1 680.
    let mut correction = Correction::new(handoff_with_policy_and_stop(
        -10.0,
        -2.0,
        CW,
        STRAIGHT_TOLERANCE_DEG,
        straight_policy(true),
        estimator(&[(1_020, 0.0), (1_040, -2.0)]),
        StopModel::new(),
    ));
    let (actions, finished_at, terminal) = run(
        &mut correction,
        HANDOFF_MS,
        sampled(&[(1_060, -9.4), (1_260, -9.6), (1_480, -10.1)]),
    );

    assert_eq!(correction_steps(&actions), vec![(55, -55), (55, -55)]);
    assert_eq!(finished_at, 1_680);
    assert_terminal(terminal, None, -10.1, 0.1, 680);
}

#[test]
fn shared_landing_straight_observes_a_low_rate_short_step_stop() {
    // The handoff brakes at −9° with a −0.005°/ms rate and rests at −9.6°
    // (0.4° short). The rotation stop-observation gate (0.01°/ms) rejects the
    // short-step rate and keeps the 80 ms default, while the responsive fine
    // policy observes a 120 ms stop and blends the model to 100 ms. The next
    // 0.0035°/ms short step therefore reaches Predicted Rest at 1 260 under the
    // learned 100 ms model, while the 80 ms model keeps the step running to
    // the 1 300 target sample.
    let handoff_estimator = estimator(&[(1_020, -8.9), (1_040, -9.0)]);
    let samples = &[(1_060, -9.6), (1_260, -9.67), (1_300, -10.0)];

    let mut responsive = Correction::new(handoff_with_policy_and_stop(
        -10.0,
        -9.0,
        CW,
        STRAIGHT_TOLERANCE_DEG,
        straight_policy(true),
        handoff_estimator,
        StopModel::new(),
    ));
    let (responsive_actions, responsive_finished_at, responsive_terminal) =
        run(&mut responsive, HANDOFF_MS, sampled(samples));
    let mut expected = rest_waits(HANDOFF_MS).to_vec();
    expected.push(IntentAction::CorrectionStep { left: 55, right: -55 });
    expected.extend([wait(1_245), wait(1_250), wait(1_255), wait(1_260)]);
    expected.push(IntentAction::BrakeAll);
    expected.extend(rest_waits(1_260));
    expected.push(FINISHED);
    assert_eq!(responsive_actions, expected);
    assert_eq!(responsive_finished_at, 1_460);
    assert_terminal(responsive_terminal, None, -10.0, 0.0, 460);

    let mut unchanged = Correction::new(handoff_with_policy_and_stop(
        -10.0,
        -9.0,
        CW,
        STRAIGHT_TOLERANCE_DEG,
        straight_policy(false),
        handoff_estimator,
        StopModel::new(),
    ));
    let (unchanged_actions, unchanged_finished_at, unchanged_terminal) =
        run(&mut unchanged, HANDOFF_MS, sampled(samples));
    let mut expected = rest_waits(HANDOFF_MS).to_vec();
    expected.push(IntentAction::CorrectionStep { left: 55, right: -55 });
    for poll in 0..12_u64 {
        expected.push(wait(1_245 + 5 * poll));
    }
    expected.push(IntentAction::BrakeAll);
    expected.extend(rest_waits(1_300));
    expected.push(FINISHED);
    assert_eq!(unchanged_actions, expected);
    assert_eq!(unchanged_finished_at, 1_500);
    assert_terminal(unchanged_terminal, None, -10.0, 0.0, 500);
}

#[test]
fn shared_landing_straight_predicts_rest_from_the_more_responsive_rate() {
    // The handoff rests at −9.4° (0.6° short) and both policies carry the same
    // 80 ms stop model. During the 55 % step the rate rises from 0.0025°/ms to
    // 0.008°/ms on the 1 280 sample: the 20 ms fine filter reaches 0.00525°/ms
    // and predicts rest past the −10° target (0.39° remaining − 0.42° coast),
    // while the 60 ms rotation filter lags at 0.003875°/ms (0.39° − 0.31° coast)
    // and keeps stepping to the 1 300 sample. The responsive run brakes at
    // 1 280 and converges at 1 480; the unchanged run brakes at 1 300 and
    // converges at 1 500.
    let handoff_estimator = estimator(&[(1_020, -8.9), (1_040, -9.0)]);
    let samples = &[(1_060, -9.4), (1_260, -9.45), (1_280, -9.61), (1_300, -10.0)];

    let mut responsive = Correction::new(handoff_with_policy_and_stop(
        -10.0,
        -9.0,
        CW,
        STRAIGHT_TOLERANCE_DEG,
        straight_policy(true),
        handoff_estimator,
        StopModel::new(),
    ));
    let (responsive_actions, responsive_finished_at, responsive_terminal) =
        run(&mut responsive, HANDOFF_MS, sampled(samples));
    let mut expected = rest_waits(HANDOFF_MS).to_vec();
    expected.push(IntentAction::CorrectionStep { left: 55, right: -55 });
    for poll in 0..8_u64 {
        expected.push(wait(1_245 + 5 * poll));
    }
    expected.push(IntentAction::BrakeAll);
    expected.extend(rest_waits(1_280));
    expected.push(FINISHED);
    assert_eq!(responsive_actions, expected);
    assert_eq!(responsive_finished_at, 1_480);
    assert_terminal(responsive_terminal, None, -10.0, 0.0, 480);

    let mut unchanged = Correction::new(handoff_with_policy_and_stop(
        -10.0,
        -9.0,
        CW,
        STRAIGHT_TOLERANCE_DEG,
        straight_policy(false),
        handoff_estimator,
        StopModel::new(),
    ));
    let (unchanged_actions, unchanged_finished_at, unchanged_terminal) =
        run(&mut unchanged, HANDOFF_MS, sampled(samples));
    let mut expected = rest_waits(HANDOFF_MS).to_vec();
    expected.push(IntentAction::CorrectionStep { left: 55, right: -55 });
    for poll in 0..12_u64 {
        expected.push(wait(1_245 + 5 * poll));
    }
    expected.push(IntentAction::BrakeAll);
    expected.extend(rest_waits(1_300));
    expected.push(FINISHED);
    assert_eq!(unchanged_actions, expected);
    assert_eq!(unchanged_finished_at, 1_500);
    assert_terminal(unchanged_terminal, None, -10.0, 0.0, 500);
}

#[test]
fn shared_landing_straight_fallback_completes_at_the_iteration_bound() {
    // The handoff rests 0.53° short (outside the fallback at the handoff). Each
    // step creeps 0.021° toward the target on a 10 ms sample and leaves its
    // rest error above the 0.2° target but inside the 0.5° fallback; the rest
    // delta is far below twice the remaining error, so the early stop never
    // fires. At the fifteenth rest the error is 0.215° short and the iteration
    // bound completes inside the fallback instead of exhausting.
    let stop_model = raised_stop_model();
    let mut samples: Vec<(u64, f32)> = vec![(1_000, -9.47)];
    for index in 0..15_u64 {
        samples.push((1_250 + 210 * index, -10.0 + 0.53 - 0.021 * (index + 1) as f32));
    }
    let mut correction = Correction::new(handoff_with_policy_and_stop(
        -10.0,
        -9.47,
        CW,
        STRAIGHT_TOLERANCE_DEG,
        straight_policy(false),
        estimator(&[(1_020, -9.47), (1_040, -9.47)]),
        stop_model,
    ));
    let mut feed = sampled_every(10, &samples);
    let (actions, finished_at, terminal) = run(&mut correction, HANDOFF_MS, &mut feed);

    let expected_steps = vec![(55, -55); 15];
    assert_eq!(correction_steps(&actions), expected_steps);
    assert_eq!(finished_at, 4_390);
    assert_terminal(terminal, None, -9.785, -0.215, 3_390);
}
