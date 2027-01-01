//! Host-side tests for the shared **Travel Landing** behind `Intent::step`.
//!
//! Every assertion goes through the public observation/action seam with literal
//! worked-example numbers: the approach ramp, Undershoot Handoff, body-motion
//! Braked Rest, stop measurement and slip, travel Correction Steps, completion
//! gate and failures. The synthetic encoder and body-motion feeds sample at a
//! 20 ms cadence and hold the newest value with a fresh timestamp every 20 ms;
//! the rest poll runs every 50 ms and the Correction Step poll every 5 ms.

use drive_core::{
    BodyMotionSample, CompletionTelemetry, DirectionalDistanceScale, DistanceScale, DriveDirection, DriveDistanceKind,
    DriveFault, DriveOutcome, EncoderSample, Intent, IntentAction, IntentParams, Observation, Trace, TurnDirection,
    YawSample,
};

/// Every scenario starts at this instant.
const START_MS: u64 = 1_000;
/// Forward motion.
const FORWARD: DriveDirection = DriveDirection::Forward;
/// Reverse motion.
const REVERSE: DriveDirection = DriveDirection::Reverse;

/// Ten counts per centimetre: one centimetre is ten counts, one revolution is
/// 190.1 counts, so 2.08 cm is 20.8 counts and 0.1094 revolutions.
fn scale() -> DirectionalDistanceScale {
    let scale = match DistanceScale::from_counts_per_cm(10.0) {
        Ok(scale) => scale,
        Err(error) => panic!("10 counts/cm must be inside the plausibility band: {error:?}"),
    };
    DirectionalDistanceScale::new(Some(scale), Some(scale))
}

/// A straight distance parameter set.
fn straight(distance_cm: f32, direction: DriveDirection, speed: u8) -> IntentParams {
    straight_with_floor(distance_cm, direction, speed, 0)
}

/// A straight distance parameter set with an explicit calibration floor.
fn straight_with_floor(distance_cm: f32, direction: DriveDirection, speed: u8, approach_floor: u8) -> IntentParams {
    IntentParams::DriveDistance {
        kind: DriveDistanceKind::Straight { distance_cm },
        direction,
        speed,
        scale: scale(),
        approach_floor,
    }
}

/// An arc distance parameter set.
fn curve(
    radius_cm: f32,
    arc_length_cm: f32,
    turn: TurnDirection,
    direction: DriveDirection,
    speed: u8,
) -> IntentParams {
    IntentParams::DriveDistance {
        kind: DriveDistanceKind::CurveArc {
            radius_cm,
            arc_length_cm,
            direction: turn,
        },
        direction,
        speed,
        scale: scale(),
        approach_floor: 0,
    }
}

/// Whether a synthetic body-motion sample reads as still or moving.
#[derive(Clone, Copy)]
enum Body {
    /// Level, motionless body.
    Still,
    /// 0.2 g forward acceleration above gravity.
    Moving,
}

/// One body-motion sample at `timestamp_ms`.
fn body_sample(state: Body, timestamp_ms: u64) -> BodyMotionSample {
    match state {
        Body::Still => BodyMotionSample {
            accel_g: [0.0, 0.0, 1.0],
            gyro_dps: [0.0, 0.0, 0.0],
            roll_deg: 0.0,
            pitch_deg: 0.0,
            timestamp_ms,
        },
        Body::Moving => BodyMotionSample {
            accel_g: [0.2, 0.0, 1.0],
            gyro_dps: [0.0, 0.0, 0.0],
            roll_deg: 0.0,
            pitch_deg: 0.0,
            timestamp_ms,
        },
    }
}

/// A table encoder feed sampled at the 20 ms cadence.
fn sampled_encoder(entries: &[(u64, u16, u16)]) -> impl FnMut(u64) -> Option<EncoderSample> + '_ {
    let mut next_sample_ms = 0_u64;
    move |now_ms| {
        if now_ms < next_sample_ms {
            return None;
        }
        let (_, left, right) = entries
            .iter()
            .take_while(|(entry_ms, _, _)| *entry_ms <= now_ms)
            .last()?;
        next_sample_ms = now_ms.saturating_add(20);
        Some(EncoderSample {
            left: *left,
            right: *right,
            timestamp_ms: now_ms,
        })
    }
}

/// A table body-motion feed sampled at the 20 ms cadence.
fn sampled_body(entries: &[(u64, Body)]) -> impl FnMut(u64) -> Option<BodyMotionSample> + '_ {
    let mut next_sample_ms = 0_u64;
    move |now_ms| {
        if now_ms < next_sample_ms {
            return None;
        }
        let (_, state) = entries.iter().take_while(|(entry_ms, _)| *entry_ms <= now_ms).last()?;
        next_sample_ms = now_ms.saturating_add(20);
        Some(body_sample(*state, now_ms))
    }
}

/// One observation carrying the feed samples and a level yaw.
fn observation(now_ms: u64, encoder: Option<EncoderSample>, body_motion: Option<BodyMotionSample>) -> Observation {
    observation_yaw(now_ms, encoder, body_motion, Some(0.0))
}

/// One observation carrying the feed samples and an optional yaw value.
fn observation_yaw(
    now_ms: u64,
    encoder: Option<EncoderSample>,
    body_motion: Option<BodyMotionSample>,
    yaw_deg: Option<f32>,
) -> Observation {
    Observation {
        now_ms,
        encoder,
        yaw: yaw_deg.map(|yaw_deg| YawSample {
            yaw_deg,
            timestamp_ms: now_ms,
        }),
        body_motion,
    }
}

/// A table yaw feed sampled at the 20 ms IMU cadence, holding the newest value.
fn sampled_yaw(entries: &[(u64, f32)]) -> impl FnMut(u64) -> Option<f32> + '_ {
    let mut next_sample_ms = 0_u64;
    move |now_ms| {
        if now_ms < next_sample_ms {
            return None;
        }
        let (_, yaw_deg) = entries.iter().take_while(|(entry_ms, _)| *entry_ms <= now_ms).last()?;
        next_sample_ms = now_ms.saturating_add(20);
        Some(*yaw_deg)
    }
}

/// Run the adapter contract until `Finished`, collecting actions and traces.
fn run_recording(
    intent: &mut Intent,
    start_ms: u64,
    mut observe: impl FnMut(u64) -> Observation,
) -> (Vec<(IntentAction, Option<Trace>)>, u64) {
    let mut now_ms = start_ms;
    let mut steps = Vec::new();
    loop {
        let step = intent.step(&observe(now_ms));
        #[cfg(not(feature = "trace"))]
        assert!(step.trace.is_none(), "trace must be off in a `std`-only build");
        steps.push((step.action, step.trace));
        match step.action {
            IntentAction::WaitUntil { deadline_ms } => now_ms = deadline_ms,
            IntentAction::Finished => return (steps, now_ms),
            IntentAction::SetTracks { .. }
            | IntentAction::CorrectionStep { .. }
            | IntentAction::BrakeAll
            | IntentAction::CoastAll => {}
        }
        assert!(steps.len() < 5_000, "intent did not reach Finished");
    }
}

/// Run the adapter contract until `Finished`, returning the actions and finish
/// time.
fn run(intent: &mut Intent, start_ms: u64, observe: impl FnMut(u64) -> Observation) -> (Vec<IntentAction>, u64) {
    let (steps, finished_at) = run_recording(intent, start_ms, observe);
    (steps.into_iter().map(|(action, _)| action).collect(), finished_at)
}

/// Assert two floats are the same worked-example value.
fn assert_close(actual: f32, expected: f32) {
    assert!((actual - expected).abs() < 1e-3, "expected {expected}, got {actual}");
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

/// A `SetTracks` action.
const fn tracks(left: i8, right: i8) -> IntentAction {
    IntentAction::SetTracks { left, right }
}

/// A `WaitUntil` action.
const fn wait(deadline_ms: u64) -> IntentAction {
    IntentAction::WaitUntil { deadline_ms }
}

/// The terminal `Finished` action.
const FINISHED: IntentAction = IntentAction::Finished;

/// The active brake stop.
const BRAKE: IntentAction = IntentAction::BrakeAll;

/// The rest-timeout waits after a brake at `brake_ms`.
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

/// Assert distance telemetry is the worked example.
fn assert_distance_telemetry(
    telemetry: CompletionTelemetry,
    achieved: (f32, f32),
    counts: (u32, u32),
    targets: (f32, f32),
    duration_ms: u64,
) {
    match telemetry {
        CompletionTelemetry::DriveDistance {
            achieved_left_revs,
            achieved_right_revs,
            achieved_left_counts,
            achieved_right_counts,
            target_left_revs,
            target_right_revs,
            duration_ms: actual_duration,
            ..
        } => {
            assert_close(achieved_left_revs, achieved.0);
            assert_close(achieved_right_revs, achieved.1);
            assert_eq!(achieved_left_counts, counts.0);
            assert_eq!(achieved_right_counts, counts.1);
            assert_close(target_left_revs, targets.0);
            assert_close(target_right_revs, targets.1);
            assert_eq!(actual_duration, duration_ms);
        }
        other => panic!("expected DriveDistance telemetry, got {other:?}"),
    }
}

/// The completed telemetry of a run, or a failed assertion.
fn completed(outcome: Option<DriveOutcome>) -> CompletionTelemetry {
    match outcome {
        Some(DriveOutcome::Completed { telemetry }) => telemetry,
        other => panic!("expected Completed, got {other:?}"),
    }
}

/// The fault and telemetry of a failed run, or a failed assertion.
fn failed(outcome: Option<DriveOutcome>) -> (DriveFault, CompletionTelemetry) {
    match outcome {
        Some(DriveOutcome::Failed { fault, telemetry }) => (fault, telemetry),
        other => panic!("expected Failed, got {other:?}"),
    }
}

// ── Approach ramp, Undershoot Handoff and Braked Rest ─────────────────────────

#[test]
fn a_straight_drive_ramps_down_and_handoffs_on_predicted_rest() {
    // 2.08 cm is 20.8 counts (0.1094 rev). A 2-count per 20 ms feed is
    // 0.000526 rev/ms, so the 80 ms default Predicted Rest is 0.0421 rev
    // (8 counts). The drive hands off at 1 100 when progress is 8 counts and the
    // predicted remaining 0.3 count is inside the 0.03 rev (5.7 count) margin.
    // The brake coasts to 19 counts; the body moves at 1 150 and is still from
    // 1 200, confirming Braked Rest at 1 350 inside the 0.01 rev tolerance.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ];
    let body_table = &[(1_150, Body::Moving), (1_200, Body::Still)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, |now| observation(now, encoder(now), body(now)));

    let mut expected = vec![
        tracks(60, 60),
        wait(1_020),
        wait(1_040),
        tracks(15, 15),
        wait(1_060),
        tracks(15, 15),
        wait(1_080),
        tracks(15, 15),
        wait(1_100),
        BRAKE,
    ];
    expected.extend([wait(1_150), wait(1_200), wait(1_250), wait(1_300), wait(1_350)]);
    // The already-aligned heading confirms Braked Rest without a step.
    expected.extend([wait(1_400), wait(1_450), wait(1_500), wait(1_550)]);
    expected.push(FINISHED);
    assert_eq!(actions, expected);
    assert_eq!(finished_at, 1_550);
    assert_distance_telemetry(
        completed(intent.outcome()),
        (0.0999, 0.0999),
        (19, 19),
        (0.1094, 0.1094),
        550,
    );
}

#[test]
fn a_straight_drive_uses_the_centreline_mean_of_both_tracks() {
    // The tracks split 3:1 while advancing 2 centreline counts per 20 ms. At
    // 1 100 the centreline is 8 counts (0.0421 rev) with rate 0.000526 rev/ms,
    // so Predicted Rest puts the remaining 0.0252 rev inside the 0.03 rev
    // margin and the drive brakes. The limiting track would only be at 4 counts
    // (0.0210 rev) with half the rate and would not hand off there. The brake
    // coasts to L=24, R=18: the centreline 21 counts (0.1105 rev) is inside the
    // 0.01 rev tolerance of the 0.1094 rev target, while the limiting track
    // would still be 0.0147 rev short.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 3, 1),
        (1_060, 6, 2),
        (1_080, 9, 3),
        (1_100, 12, 4),
        (1_150, 24, 18),
    ];
    let body_table = &[(1_150, Body::Moving), (1_200, Body::Still)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, |now| observation(now, encoder(now), body(now)));

    assert_eq!(
        actions,
        vec![
            tracks(60, 60),
            wait(1_020),
            wait(1_040),
            tracks(15, 15),
            wait(1_060),
            tracks(15, 15),
            wait(1_080),
            tracks(15, 15),
            wait(1_100),
            BRAKE,
            wait(1_150),
            wait(1_200),
            wait(1_250),
            wait(1_300),
            wait(1_350),
            wait(1_400),
            wait(1_450),
            wait(1_500),
            wait(1_550),
            FINISHED,
        ]
    );
    assert_eq!(finished_at, 1_550);
    assert_distance_telemetry(
        completed(intent.outcome()),
        (0.1262, 0.0947),
        (24, 18),
        (0.1094, 0.1094),
        550,
    );
}

#[test]
fn the_approach_ramps_to_end_speed_before_the_handoff() {
    // 20 cm is 200 counts (1.0521 rev) and the base speed is 80 %. The first
    // progress sample jumps to 162 counts (0.8522 rev), leaving 0.1999 rev, so
    // the 0.75 rev ramp starts at round(80 × 0.1999 / 0.75) = 21 %. The feed
    // then advances 2 counts per 20 ms (0.000526 rev/ms), so the 80 ms default
    // Predicted Rest is 0.0421 rev and the handoff margin is 0.03 rev.
    // The ramp reaches the 15 % floor at 174 counts (0.1368 rev remaining) and
    // holds it for seven ticks before 188 counts (0.0631 rev remaining), where
    // the predicted remaining 0.0210 rev triggers the Undershoot Handoff;
    // 186 counts would still be 0.0316 rev, just outside the margin.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 162, 162),
        (1_060, 164, 164),
        (1_080, 166, 166),
        (1_100, 168, 168),
        (1_120, 170, 170),
        (1_140, 172, 172),
        (1_160, 174, 174),
        (1_180, 176, 176),
        (1_200, 178, 178),
        (1_220, 180, 180),
        (1_240, 182, 182),
        (1_260, 184, 184),
        (1_280, 186, 186),
        (1_300, 188, 188),
    ];
    let mut encoder = sampled_encoder(encoder_table);
    let mut intent = Intent::new(straight(20.0, FORWARD, 80), START_MS);
    let mut now_ms = START_MS;
    let mut actions = Vec::new();
    loop {
        let action = intent.step(&observation(now_ms, encoder(now_ms), None)).action;
        actions.push(action);
        match action {
            IntentAction::WaitUntil { deadline_ms } => now_ms = deadline_ms,
            IntentAction::BrakeAll => break,
            IntentAction::Finished => panic!("finished before the handoff"),
            _ => {}
        }
        assert!(actions.len() < 200, "the approach never handed off");
    }
    assert_eq!(now_ms, 1_300);
    let speeds: Vec<(i8, i8)> = actions
        .iter()
        .filter_map(|action| match action {
            IntentAction::SetTracks { left, right } => Some((*left, *right)),
            _ => None,
        })
        .collect();
    assert_eq!(
        speeds,
        vec![
            (80, 80),
            (21, 21),
            (20, 20),
            (19, 19),
            (18, 18),
            (17, 17),
            (16, 16),
            (15, 15),
            (15, 15),
            (15, 15),
            (15, 15),
            (15, 15),
            (15, 15),
            (15, 15),
        ]
    );
}

#[test]
fn the_travel_landing_refreshes_yaw_to_the_braked_rest_heading() {
    // The heading reference is 10.0°; braking adds 0.1° of yaw after the
    // handoff, inside the straight rest heading landing's 0.2° tolerance. The
    // landing refreshes the straight intent's yaw every step, so completion
    // telemetry, the trace and the held Result Report report the Braked Rest
    // heading of 10.1° and a +0.1° error rather than freezing at the 10.0°
    // handoff yaw.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ];
    let body_table = &[(1_150, Body::Moving), (1_200, Body::Still)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let (steps, finished_at) = run_recording(&mut intent, START_MS, |now| {
        let yaw_deg = if now >= 1_150 { 10.1 } else { 10.0 };
        Observation {
            now_ms: now,
            encoder: encoder(now),
            yaw: Some(YawSample {
                yaw_deg,
                timestamp_ms: now,
            }),
            body_motion: body(now),
        }
    });

    assert_eq!(finished_at, 1_550);
    assert!(!steps.is_empty(), "the drive emits actions");
    match completed(intent.outcome()) {
        CompletionTelemetry::DriveDistance {
            reference_yaw_deg,
            final_yaw_deg,
            ..
        } => {
            assert_close(reference_yaw_deg.expect("a reference yaw"), 10.0);
            assert_close(final_yaw_deg.expect("a final yaw"), 10.1);
        }
        other => panic!("expected DriveDistance telemetry, got {other:?}"),
    }
    #[cfg(feature = "trace")]
    {
        let (action, trace) = steps.last().expect("a terminal step");
        assert_eq!(*action, FINISHED);
        let trace = trace.expect("the trace feature is on");
        assert_close(trace.yaw_deg.expect("a yaw trace"), 10.1);
        assert_close(trace.heading_error_deg.expect("a heading error trace"), 0.1);
    }
}

#[test]
fn a_moving_sample_inside_tolerance_brakes_instead_of_completing() {
    // 22 counts passes the 20.8-count target while still moving. The old
    // controller completed on this moving sample and coasted with SetTracks 0;
    // the Travel Landing brakes instead, never reverses at speed, and accepts
    // completion only at Braked Rest inside tolerance.
    let encoder_table = &[(1_020, 0, 0), (1_040, 22, 22)];
    let body_table = &[(1_090, Body::Still)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, |now| observation(now, encoder(now), body(now)));

    assert_eq!(
        actions,
        vec![
            tracks(60, 60),
            wait(1_020),
            wait(1_040),
            BRAKE,
            wait(1_090),
            wait(1_140),
            wait(1_190),
            wait(1_240),
            wait(1_290),
            wait(1_340),
            wait(1_390),
            wait(1_440),
            FINISHED,
        ]
    );
    assert_eq!(finished_at, 1_440);
    assert_distance_telemetry(
        completed(intent.outcome()),
        (0.1157, 0.1157),
        (22, 22),
        (0.1094, 0.1094),
        440,
    );
}

#[test]
fn braked_rest_requires_body_stillness_not_encoder_silence() {
    // At the handoff brake the encoder reports 19 counts, inside the progress
    // tolerance, and then stays unchanged (fresh samples with zero deltas). The
    // body keeps reading as moving, so Braked Rest is never confirmed and the
    // drive fails with TravelTimeout at the 500 ms rest bound rather than
    // completing at the encoder position.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ];
    let body_table = &[(1_150, Body::Moving)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, |now| observation(now, encoder(now), body(now)));

    let mut expected = vec![
        tracks(60, 60),
        wait(1_020),
        wait(1_040),
        tracks(15, 15),
        wait(1_060),
        tracks(15, 15),
        wait(1_080),
        tracks(15, 15),
        wait(1_100),
        BRAKE,
    ];
    expected.extend(rest_timeout_waits(1_100));
    expected.push(FINISHED);
    assert_eq!(actions, expected);
    assert_eq!(finished_at, 1_600);

    let (fault, telemetry) = failed(intent.outcome());
    assert_eq!(fault, DriveFault::TravelTimeout);
    assert_eq!(fault.label(), "TravelTimeout");
    assert_distance_telemetry(telemetry, (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 600);
}

// ── Travel Correction Steps ───────────────────────────────────────────────────

#[test]
fn a_travel_correction_step_ends_on_predicted_rest_and_converges() {
    // The handoff rests at 10 counts (0.0526 rev), 10.8 counts short. One 55 %
    // Correction Step feeds 1 count per 20 ms (0.000263 rev/ms); with the 50 ms
    // observed stop time its Predicted Rest is 2.5 counts, so it brakes at 19
    // counts at 1 530. The post-step Braked Rest is inside tolerance at 1 730.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 10, 10),
        (1_370, 11, 11),
        (1_390, 12, 12),
        (1_410, 13, 13),
        (1_430, 14, 14),
        (1_450, 15, 15),
        (1_470, 16, 16),
        (1_490, 17, 17),
        (1_510, 18, 18),
        (1_530, 19, 19),
    ];
    let body_table = &[(1_150, Body::Moving), (1_200, Body::Still)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, |now| observation(now, encoder(now), body(now)));

    assert_eq!(correction_steps(&actions), vec![(55, 55)]);
    assert_eq!(finished_at, 1_930);
    assert_distance_telemetry(
        completed(intent.outcome()),
        (0.0999, 0.0999),
        (19, 19),
        (0.1094, 0.1094),
        930,
    );
}

#[test]
fn a_travel_correction_step_reverses_only_after_a_genuine_overshoot() {
    // The first 55 % step feeds 2 counts per 20 ms (0.000526 rev/ms), so its
    // predicted rest is 5 counts; it brakes at 16 counts and coasts to 23, which
    // is 2.2 counts (0.0116 rev) past the 20.8-count target and outside the
    // 0.01 rev tolerance. Only then does the next step reverse direction
    // (-55 / -55) and rest at 22 counts, inside tolerance.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 10, 10),
        (1_370, 12, 12),
        (1_390, 14, 14),
        (1_410, 16, 16),
        (1_460, 23, 23),
        (1_680, 24, 24),
    ];
    let body_table = &[
        (1_150, Body::Moving),
        (1_200, Body::Still),
        (1_460, Body::Moving),
        (1_510, Body::Still),
    ];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, |now| observation(now, encoder(now), body(now)));

    assert_eq!(correction_steps(&actions), vec![(55, 55), (-55, -55)]);
    assert_eq!(finished_at, 2_080);
    assert_distance_telemetry(
        completed(intent.outcome()),
        (0.1157, 0.1157),
        (22, 22),
        (0.1094, 0.1094),
        1_080,
    );
}

#[test]
fn a_travel_correction_stall_exhausts_the_effort_ladder() {
    // The handoff rests at 10 counts, 10.8 counts short. No Correction Step ever
    // breaks away, so the bounded ladder runs 55 %, 65 %, 75 % and 80 % and the
    // 80 % rest fails with CorrectionExhausted at 2 750.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 10, 10),
    ];
    let body_table = &[(1_150, Body::Moving), (1_200, Body::Still)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, |now| observation(now, encoder(now), body(now)));

    assert_eq!(correction_steps(&actions), vec![(55, 55), (65, 65), (75, 75), (80, 80)]);
    assert_eq!(finished_at, 2_750);
    let (fault, telemetry) = failed(intent.outcome());
    assert_eq!(fault, DriveFault::CorrectionExhausted);
    assert_eq!(fault.label(), "CorrectionExhausted");
    assert_distance_telemetry(telemetry, (0.0526, 0.0526), (10, 10), (0.1094, 0.1094), 1_750);
}

#[test]
fn the_travel_landing_overall_timeout_fails_deterministically() {
    // Hand off at 1 100, then jump past the 8 000 ms landing deadline: the
    // landing fails with TravelTimeout rather than accepting the still sample.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
    ];
    let mut encoder = sampled_encoder(encoder_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let mut now_ms = START_MS;
    loop {
        let action = intent.step(&observation(now_ms, encoder(now_ms), None)).action;
        match action {
            IntentAction::WaitUntil { deadline_ms } => now_ms = deadline_ms,
            IntentAction::SetTracks { .. } => {}
            IntentAction::BrakeAll => break,
            other => panic!("unexpected action {other:?}"),
        }
    }
    assert_eq!(now_ms, 1_100);

    let action = intent.step(&observation(9_101, None, None)).action;
    assert_eq!(action, FINISHED);
    let (fault, telemetry) = failed(intent.outcome());
    assert_eq!(fault, DriveFault::TravelTimeout);
    assert_distance_telemetry(telemetry, (0.0421, 0.0421), (8, 8), (0.1094, 0.1094), 8_101);
}

#[test]
fn a_skidding_travel_step_lowers_the_next_step_effort() {
    // The first 55 % step predicts an 11-count rest delta but skids to 13
    // counts (rest delta 17 counts, ratio 1.545), so the reversed second step
    // starts at the 45 % effort floor instead of 55 %.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 10, 10),
        (1_370, 12, 12),
        (1_390, 14, 14),
        (1_410, 16, 16),
        (1_460, 27, 27),
    ];
    let body_table = &[
        (1_150, Body::Moving),
        (1_200, Body::Still),
        (1_460, Body::Moving),
        (1_510, Body::Still),
    ];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let mut now_ms = START_MS;
    let mut steps = Vec::new();
    loop {
        let action = intent.step(&observation(now_ms, encoder(now_ms), body(now_ms))).action;
        steps.push(action);
        if action == (IntentAction::CorrectionStep { left: -45, right: -45 }) {
            break;
        }
        match action {
            IntentAction::WaitUntil { deadline_ms } => now_ms = deadline_ms,
            IntentAction::Finished => panic!("finished before the adapted step"),
            _ => {}
        }
        assert!(steps.len() < 2_000, "adapted Correction Step never arrived");
    }

    assert_eq!(correction_steps(&steps), vec![(55, 55), (-45, -45)]);
}

// ── Stop measurement, slip and logged accelerometer displacement ──────────────

#[cfg(feature = "trace")]
#[test]
fn a_slipping_travel_stop_raises_a_slip_flag_and_logs_imu_displacement() {
    // The brake coasts from 8 to 19 counts (0.0579 rev) while the body reads
    // still throughout: encoder movement and IMU motion disagree, so the stop
    // raises the slip flag and logs the accelerometer displacement (0 cm here).
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ];
    let body_table = &[(1_150, Body::Still)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let (steps, finished_at) = run_recording(&mut intent, START_MS, |now| observation(now, encoder(now), body(now)));
    assert_eq!(finished_at, 1_500);
    let (action, trace) = steps.last().expect("a terminal step");
    assert_eq!(*action, FINISHED);
    let trace = trace.expect("the trace feature is on");
    assert_eq!(trace.travel_slip, Some(true));
    assert_close(trace.travel_stop_encoder_revs.expect("a stop measurement"), 0.0579);
    assert_close(trace.travel_imu_displacement_cm.expect("a logged displacement"), 0.0);
}

#[cfg(feature = "trace")]
#[test]
fn a_braking_travel_stop_logs_accelerometer_displacement_without_slip() {
    // The brake coasts from 8 to 19 counts while the body moves for two 50 ms
    // intervals (0.2 g along travel) and is still from 1 250. Encoder travel and
    // body motion agree, so there is no slip; the logged-only double integration
    // is 0.735 cm and never affects the completion.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ];
    let body_table = &[(1_150, Body::Moving), (1_200, Body::Moving), (1_250, Body::Still)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let (steps, finished_at) = run_recording(&mut intent, START_MS, |now| observation(now, encoder(now), body(now)));
    assert_eq!(finished_at, 1_600);
    let (action, trace) = steps.last().expect("a terminal step");
    assert_eq!(*action, FINISHED);
    let trace = trace.expect("the trace feature is on");
    assert_eq!(trace.travel_slip, Some(false));
    assert_close(trace.travel_stop_encoder_revs.expect("a stop measurement"), 0.0579);
    assert_close(trace.travel_imu_displacement_cm.expect("a logged displacement"), 0.7355);
}

#[test]
fn a_wrapping_counter_delta_is_counted_through_the_landing() {
    // The same handoff worked example with raw 16-bit counters wrapping from
    // 65 535 through 0: the wrapped deltas are 2, 2, 2, 2 and 11 counts.
    let encoder_table = &[
        (1_020, 65_535, 65_535),
        (1_040, 1, 1),
        (1_060, 3, 3),
        (1_080, 5, 5),
        (1_100, 7, 7),
        (1_150, 18, 18),
    ];
    let body_table = &[(1_150, Body::Moving), (1_200, Body::Still)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let (_, finished_at) = run(&mut intent, START_MS, |now| observation(now, encoder(now), body(now)));

    assert_eq!(finished_at, 1_550);
    assert_distance_telemetry(
        completed(intent.outcome()),
        (0.0999, 0.0999),
        (19, 19),
        (0.1094, 0.1094),
        550,
    );
}

// ── Reverse travel ────────────────────────────────────────────────────────────

#[test]
fn a_reverse_straight_drive_lands_with_negative_track_commands() {
    // The reverse mirror of the handoff worked example: negative approach
    // tracks, a brake, and Braked Rest inside tolerance.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ];
    let body_table = &[(1_150, Body::Moving), (1_200, Body::Still)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut intent = Intent::new(straight(2.08, REVERSE, 60), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, |now| observation(now, encoder(now), body(now)));

    assert_eq!(
        actions,
        vec![
            tracks(-60, -60),
            wait(1_020),
            wait(1_040),
            tracks(-15, -15),
            wait(1_060),
            tracks(-15, -15),
            wait(1_080),
            tracks(-15, -15),
            wait(1_100),
            BRAKE,
            wait(1_150),
            wait(1_200),
            wait(1_250),
            wait(1_300),
            wait(1_350),
            wait(1_400),
            wait(1_450),
            wait(1_500),
            wait(1_550),
            FINISHED,
        ]
    );
    assert_eq!(finished_at, 1_550);
    assert_distance_telemetry(
        completed(intent.outcome()),
        (0.0999, 0.0999),
        (19, 19),
        (0.1094, 0.1094),
        550,
    );
}

// ── Straight rest heading landing ─────────────────────────────────────────────

/// Match the completed distance telemetry's heading fields.
fn assert_distance_yaws(telemetry: CompletionTelemetry, reference: Option<f32>, final_yaw: Option<f32>) {
    match telemetry {
        CompletionTelemetry::DriveDistance {
            reference_yaw_deg,
            final_yaw_deg,
            ..
        } => {
            assert_optional_close(reference_yaw_deg, reference, "reference yaw");
            assert_optional_close(final_yaw_deg, final_yaw, "final yaw");
        }
        other => panic!("expected DriveDistance telemetry, got {other:?}"),
    }
}

/// Assert an optional heading value is the worked-example value.
fn assert_optional_close(actual: Option<f32>, expected: Option<f32>, label: &str) {
    match (actual, expected) {
        (Some(actual), Some(expected)) => assert_close(actual, expected),
        (None, None) => {}
        _ => panic!("expected {label} {expected:?}, got {actual:?}"),
    }
}

#[test]
fn a_straight_rest_heading_closes_clockwise_with_a_correction_step() {
    // The reference is 10.0° and braking leaves the rest at 12.0°: a +2° residual
    // that needs a clockwise Correction Step (55, -55). The step moves the yaw to
    // 11.4° at 1 570, where its Predicted Rest reaches the target and brakes; the
    // post-step Braked Rest lands at 10.1° inside the 0.2° straight tolerance.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ];
    let body_table = &[(1_150, Body::Moving), (1_200, Body::Still)];
    let yaw_table = &[(1_000, 10.0), (1_150, 12.0), (1_570, 11.4), (1_600, 10.1)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut yaw = sampled_yaw(yaw_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let (steps, finished_at) = run_recording(&mut intent, START_MS, |now| {
        observation_yaw(now, encoder(now), body(now), yaw(now))
    });
    let actions: Vec<IntentAction> = steps.iter().map(|(action, _)| *action).collect();

    assert_eq!(
        actions,
        vec![
            tracks(60, 60),
            wait(1_020),
            wait(1_040),
            tracks(15, 15),
            wait(1_060),
            tracks(15, 15),
            wait(1_080),
            tracks(15, 15),
            wait(1_100),
            BRAKE,
            wait(1_150),
            wait(1_200),
            wait(1_250),
            wait(1_300),
            wait(1_350),
            wait(1_400),
            wait(1_450),
            wait(1_500),
            wait(1_550),
            IntentAction::CorrectionStep { left: 55, right: -55 },
            wait(1_555),
            wait(1_560),
            wait(1_565),
            wait(1_570),
            BRAKE,
            wait(1_620),
            wait(1_670),
            wait(1_720),
            wait(1_770),
            FINISHED,
        ]
    );
    assert_eq!(finished_at, 1_770);
    assert_eq!(correction_steps(&actions), vec![(55, -55)]);
    // The heading steps are in place: the travel telemetry stays the Travel
    // Landing's 19 counts per track, while the yaws are the rest heading.
    let telemetry = completed(intent.outcome());
    assert_distance_telemetry(telemetry.clone(), (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 770);
    assert_distance_yaws(telemetry, Some(10.0), Some(10.1));

    #[cfg(feature = "trace")]
    {
        let (_, running) = steps
            .iter()
            .find(|(action, _)| matches!(action, IntentAction::CorrectionStep { .. }))
            .expect("the heading Correction Step is issued");
        let running = running.expect("the trace feature is on");
        assert_eq!(running.step_outcome, Some(drive_core::StepOutcome::Running));
        assert_eq!(running.correction_step, Some(0));
        assert_eq!(running.correction_effort, Some(55));
        assert_eq!(running.correction_retry, Some(0));
        assert_eq!(running.correction_stalled, Some(false));
        assert_eq!(running.left, Some(55));
        assert_eq!(running.right, Some(-55));
        assert_close(running.yaw_deg.expect("a running yaw"), 12.0);
        assert_close(running.heading_error_deg.expect("a running heading error"), 2.0);
        assert_close(running.remaining_deg, 2.0);
        assert_eq!(running.target_yaw_deg, Some(10.0));
        assert_eq!(running.yaw_rate_deg_per_ms, Some(0.0));
        assert_close(running.predicted_rest_yaw_deg.expect("a Predicted Rest"), 12.0);
        assert_eq!(running.correction_rest_delta_deg, None);
        assert_close(running.correction_step_target_yaw_deg.expect("a step target"), 10.0);

        let (last_action, last) = steps.last().expect("a terminal step");
        assert_eq!(*last_action, FINISHED);
        let last = last.expect("the trace feature is on");
        assert_eq!(last.step_outcome, Some(drive_core::StepOutcome::Converged));
        assert_eq!(last.correction_step, Some(0));
        assert_eq!(last.correction_effort, Some(55));
        assert_eq!(last.correction_retry, Some(0));
        assert_eq!(last.correction_stalled, Some(false));
        assert_close(last.yaw_deg.expect("a terminal yaw"), 10.1);
        assert_close(last.heading_error_deg.expect("a terminal heading error"), 0.1);
        assert_close(last.remaining_deg, 0.1);
        assert_eq!(last.yaw_rate_deg_per_ms, Some(0.0));
        assert_close(last.predicted_rest_yaw_deg.expect("a Predicted Rest"), 10.1);
        assert_close(last.correction_rest_delta_deg.expect("a rest delta"), 1.9);
        assert_close(last.correction_step_target_yaw_deg.expect("a step target"), 10.0);
        assert_close(last.achieved_left_revs, 0.0999);
        assert_close(last.achieved_right_revs, 0.0999);
        assert_close(last.remaining_revs, 0.0095);
    }
}

#[test]
fn a_straight_rest_heading_inside_the_rotation_tolerance_takes_a_step() {
    // The reference is 10.0° and braking leaves the rest at 10.3°: a +0.3°
    // residual that the shared rotation tolerance of 0.5° used to accept, but
    // which is now outside the straight landing's tighter 0.2° tolerance. It
    // therefore takes a clockwise Correction Step (55, -55) and rests at 10.1°
    // inside tolerance.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ];
    let body_table = &[(1_150, Body::Moving), (1_200, Body::Still)];
    let yaw_table = &[(1_000, 10.0), (1_150, 10.3), (1_570, 10.15), (1_600, 10.1)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut yaw = sampled_yaw(yaw_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, |now| {
        observation_yaw(now, encoder(now), body(now), yaw(now))
    });

    assert_eq!(
        actions,
        vec![
            tracks(60, 60),
            wait(1_020),
            wait(1_040),
            tracks(15, 15),
            wait(1_060),
            tracks(15, 15),
            wait(1_080),
            tracks(15, 15),
            wait(1_100),
            BRAKE,
            wait(1_150),
            wait(1_200),
            wait(1_250),
            wait(1_300),
            wait(1_350),
            wait(1_400),
            wait(1_450),
            wait(1_500),
            wait(1_550),
            IntentAction::CorrectionStep { left: 55, right: -55 },
            wait(1_555),
            wait(1_560),
            wait(1_565),
            wait(1_570),
            BRAKE,
            wait(1_620),
            wait(1_670),
            wait(1_720),
            wait(1_770),
            FINISHED,
        ]
    );
    assert_eq!(finished_at, 1_770);
    assert_eq!(correction_steps(&actions), vec![(55, -55)]);
    let telemetry = completed(intent.outcome());
    assert_distance_telemetry(telemetry.clone(), (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 770);
    assert_distance_yaws(telemetry, Some(10.0), Some(10.1));
}

#[test]
fn a_straight_rest_heading_closes_counter_clockwise_with_a_correction_step() {
    // The mirror of the clockwise worked example: the reference is 10.0° and the
    // rest is 8.0°, so the -2° residual needs a counter-clockwise step (-55, 55).
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ];
    let body_table = &[(1_150, Body::Moving), (1_200, Body::Still)];
    let yaw_table = &[(1_000, 10.0), (1_150, 8.0), (1_570, 8.6), (1_600, 9.9)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut yaw = sampled_yaw(yaw_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, |now| {
        observation_yaw(now, encoder(now), body(now), yaw(now))
    });

    assert_eq!(correction_steps(&actions), vec![(-55, 55)]);
    assert_eq!(finished_at, 1_770);
    let telemetry = completed(intent.outcome());
    assert_distance_telemetry(telemetry.clone(), (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 770);
    assert_distance_yaws(telemetry, Some(10.0), Some(9.9));
}

#[test]
fn a_straight_rest_heading_closes_across_the_plus_minus_180_seam() {
    // The reference is 179.0° and braking leaves the rest at −179.0° (181.0°),
    // a +2° residual across the seam. The clockwise step (55, -55) moves the yaw
    // across the seam to 179.6° and rests at 179.1°, inside tolerance.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ];
    let body_table = &[(1_150, Body::Moving), (1_200, Body::Still)];
    let yaw_table = &[(1_000, 179.0), (1_150, -179.0), (1_570, 179.6), (1_600, 179.1)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut yaw = sampled_yaw(yaw_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, |now| {
        observation_yaw(now, encoder(now), body(now), yaw(now))
    });

    assert_eq!(correction_steps(&actions), vec![(55, -55)]);
    assert_eq!(finished_at, 1_770);
    let telemetry = completed(intent.outcome());
    assert_distance_telemetry(telemetry.clone(), (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 770);
    assert_distance_yaws(telemetry, Some(179.0), Some(179.1));
}

#[test]
fn a_straight_rest_heading_exhausts_the_stall_retry_ladder() {
    // The reference is 10.0° and the rest is 20.0°, 10° short. No heading step
    // ever breaks away, so the bounded ladder runs 55 %, 65 %, 75 % and 80 % and
    // the 80 % rest fails with CorrectionExhausted at 2 950.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ];
    let body_table = &[(1_150, Body::Moving), (1_200, Body::Still)];
    let yaw_table = &[(1_000, 10.0), (1_150, 20.0)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut yaw = sampled_yaw(yaw_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, |now| {
        observation_yaw(now, encoder(now), body(now), yaw(now))
    });

    assert_eq!(
        correction_steps(&actions),
        vec![(55, -55), (65, -65), (75, -75), (80, -80)]
    );
    assert_eq!(finished_at, 2_950);
    let (fault, telemetry) = failed(intent.outcome());
    assert_eq!(fault, DriveFault::CorrectionExhausted);
    assert_eq!(fault.label(), "CorrectionExhausted");
    assert_distance_telemetry(telemetry.clone(), (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 1_950);
    assert_distance_yaws(telemetry, Some(10.0), Some(20.0));
}

#[test]
fn a_straight_rest_heading_fails_with_correction_timeout_when_rest_never_confirms() {
    // Yaw samples stop after the travel landing completes at 1 350, so the
    // heading landing's initial Braked Rest window never anchors and the bounded
    // rest check fails at 1 850 with CorrectionTimeout.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ];
    let body_table = &[(1_150, Body::Moving), (1_200, Body::Still)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, |now| {
        let yaw_deg = if now <= 1_350 { Some(0.0) } else { None };
        observation_yaw(now, encoder(now), body(now), yaw_deg)
    });

    assert_eq!(correction_steps(&actions), Vec::new());
    assert_eq!(finished_at, 1_850);
    let (fault, telemetry) = failed(intent.outcome());
    assert_eq!(fault, DriveFault::CorrectionTimeout);
    assert_eq!(fault.label(), "RotateCorrectionTimeout");
    assert_distance_telemetry(telemetry.clone(), (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 850);
    assert_distance_yaws(telemetry, Some(0.0), Some(0.0));
}

#[test]
fn a_straight_rest_heading_fails_with_heading_timeout_past_the_landing_deadline() {
    // Travel completes at 1 350, so the heading landing's 8 000 ms deadline is
    // 9 350. Jumping to 9 351 fails the drive with the owning phase's deadline
    // fault rather than a rotation-specific timeout.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ];
    let body_table = &[(1_150, Body::Moving), (1_200, Body::Still)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let mut now_ms = START_MS;
    loop {
        let action = intent.step(&observation(now_ms, encoder(now_ms), body(now_ms))).action;
        match action {
            IntentAction::WaitUntil { deadline_ms } => {
                now_ms = deadline_ms;
                if now_ms == 1_400 {
                    break;
                }
            }
            IntentAction::SetTracks { .. } | IntentAction::BrakeAll => {}
            other => panic!("unexpected action {other:?}"),
        }
        assert!(now_ms <= 1_400, "travel landing never completed");
    }

    let action = intent.step(&observation_yaw(9_351, None, None, Some(0.0))).action;
    assert_eq!(action, FINISHED);
    let (fault, telemetry) = failed(intent.outcome());
    assert_eq!(fault, DriveFault::HeadingTimeout);
    assert_eq!(fault.label(), "HeadingTimeout");
    assert_distance_telemetry(telemetry.clone(), (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 8_351);
    assert_distance_yaws(telemetry, Some(0.0), Some(0.0));
}

#[test]
fn a_straight_drive_without_yaw_completes_at_braked_rest_without_a_heading_landing() {
    // No yaw sample ever arrives: the drive waits its 50 ms heading-reference
    // bound, runs open loop on the encoders, lands its travel at 1 400 and
    // completes immediately at Braked Rest with no heading landing.
    let encoder_table = &[
        (1_070, 0, 0),
        (1_090, 2, 2),
        (1_110, 4, 4),
        (1_130, 6, 6),
        (1_150, 8, 8),
        (1_200, 19, 19),
    ];
    let body_table = &[(1_200, Body::Moving), (1_250, Body::Still)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, |now| {
        observation_yaw(now, encoder(now), body(now), None)
    });

    assert_eq!(
        actions,
        vec![
            wait(1_010),
            wait(1_020),
            wait(1_030),
            wait(1_040),
            wait(1_050),
            tracks(60, 60),
            wait(1_070),
            wait(1_090),
            tracks(15, 15),
            wait(1_110),
            tracks(15, 15),
            wait(1_130),
            tracks(15, 15),
            wait(1_150),
            BRAKE,
            wait(1_200),
            wait(1_250),
            wait(1_300),
            wait(1_350),
            wait(1_400),
            FINISHED,
        ]
    );
    assert_eq!(finished_at, 1_400);
    let telemetry = completed(intent.outcome());
    assert_distance_telemetry(telemetry.clone(), (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 400);
    assert_distance_yaws(telemetry, None, None);
}

#[test]
fn a_straight_rest_heading_with_a_carpet_step_quantum_completes_within_fallback() {
    // The reference is 10.0° and braking leaves the rest at 10.6°: a +0.6°
    // residual that needs a clockwise step. The 55 % step moves 1.0° to 9.6°,
    // a 0.4° overshoot: another full 1° step would only swing back. The
    // resolution-aware early stop completes at the 9.6° rest inside the 0.5°
    // fallback at 1 770 instead of reversing into the carpet limit cycle.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ];
    let body_table = &[(1_150, Body::Moving), (1_200, Body::Still)];
    let yaw_table = &[(1_000, 10.0), (1_150, 10.6), (1_570, 9.6)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut yaw = sampled_yaw(yaw_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, |now| {
        observation_yaw(now, encoder(now), body(now), yaw(now))
    });

    assert_eq!(correction_steps(&actions), vec![(55, -55)]);
    assert_eq!(finished_at, 1_770);
    let telemetry = completed(intent.outcome());
    assert_distance_telemetry(telemetry.clone(), (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 770);
    assert_distance_yaws(telemetry, Some(10.0), Some(9.6));
}

#[test]
fn a_straight_rest_heading_does_not_early_stop_while_a_step_can_improve() {
    // The +0.6° rest at 10.6° takes a 55 % step that moves only 0.2° to 10.4°
    // (0.4° short, inside the 0.5° fallback but larger than half the 0.2° step
    // delta). The landing therefore takes a second clockwise step rather than
    // early-stopping or reversing; it rests at 9.9°, inside the 0.2° tolerance,
    // and completes at 1 990.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ];
    let body_table = &[(1_150, Body::Moving), (1_200, Body::Still)];
    let yaw_table = &[(1_000, 10.0), (1_150, 10.6), (1_570, 10.4), (1_790, 9.9)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut yaw = sampled_yaw(yaw_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, |now| {
        observation_yaw(now, encoder(now), body(now), yaw(now))
    });

    assert_eq!(correction_steps(&actions), vec![(55, -55), (55, -55)]);
    assert_eq!(finished_at, 1_990);
    let telemetry = completed(intent.outcome());
    assert_distance_telemetry(telemetry.clone(), (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 990);
    assert_distance_yaws(telemetry, Some(10.0), Some(9.9));
}

#[test]
fn a_straight_rest_heading_predicts_rest_from_the_fine_responsive_rate() {
    // The +0.6° rest at 10.6° takes a 55 % step whose rate rises from
    // 0.0025°/ms to 0.008°/ms on the 1 590 sample. The 20 ms fine filter
    // reaches 0.00525°/ms and predicts rest past the 10° target (0.39°
    // remaining − 0.42° coast), so it brakes at 1 590 and rests at 10.0° at
    // 1 790. The 60 ms rotation filter would lag at 0.003875°/ms and keep
    // stepping to the 1 610 overshoot sample instead.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ];
    let body_table = &[(1_150, Body::Moving), (1_200, Body::Still)];
    let yaw_table = &[
        (1_000, 10.0),
        (1_150, 10.6),
        (1_570, 10.55),
        (1_590, 10.39),
        (1_610, 10.0),
    ];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut yaw = sampled_yaw(yaw_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, |now| {
        observation_yaw(now, encoder(now), body(now), yaw(now))
    });

    assert_eq!(correction_steps(&actions), vec![(55, -55)]);
    assert_eq!(finished_at, 1_790);
    let telemetry = completed(intent.outcome());
    assert_distance_telemetry(telemetry.clone(), (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 790);
    assert_distance_yaws(telemetry, Some(10.0), Some(10.0));
}

#[test]
fn a_straight_rest_heading_beyond_the_fallback_still_exhausts() {
    // The reference is 10.0° and the rest is 10.6° (0.6° short, outside the
    // 0.5° fallback). Each 1.2° step swings 0.6° past the target and back, so
    // the fallback never applies and every step rests beyond it. The fifteenth
    // rest at 9.4° exhausts the landing with CorrectionExhausted at 4 850.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ];
    let body_table = &[(1_150, Body::Moving), (1_200, Body::Still)];
    let mut yaw_table: Vec<(u64, f32)> = vec![(1_000, 10.0), (1_150, 10.6)];
    for index in 0..15_u64 {
        let yaw_deg = if index % 2 == 0 { 9.4 } else { 10.6 };
        yaw_table.push((1_570 + 220 * index, yaw_deg));
    }
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut yaw = sampled_yaw(&yaw_table);
    let mut intent = Intent::new(straight(2.08, FORWARD, 60), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, |now| {
        observation_yaw(now, encoder(now), body(now), yaw(now))
    });

    let expected_steps: Vec<(i8, i8)> = (0..15)
        .map(|index| if index % 2 == 0 { (55, -55) } else { (-55, 55) })
        .collect();
    assert_eq!(correction_steps(&actions), expected_steps);
    assert_eq!(finished_at, 4_850);
    let (fault, telemetry) = failed(intent.outcome());
    assert_eq!(fault, DriveFault::CorrectionExhausted);
    assert_distance_telemetry(telemetry.clone(), (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 3_850);
    assert_distance_yaws(telemetry, Some(10.0), Some(9.4));
}

// ── Arc landing and completion gates ──────────────────────────────────────────

#[test]
fn an_arc_lands_travel_then_heading_and_completes_at_braked_rest() {
    // 20 cm radius, 5 cm arc, forward-left at 60 %: nominal inner/outer ratio
    // 12.75 / 27.25 = 0.4679, initial 28 / 60, and the commanded final heading is
    // 5 / 20 rad = 14.3239°. Four counts per track per 20 ms is 0.4 cm progress
    // per tick (0.001052 rev/ms); the 80 ms default Predicted Rest is 16 counts,
    // so the 50-count target hands off at 32 counts (3.2 cm) and brakes to 48
    // counts (4.8 cm), inside the ±2 cm (0.1052 rev) arc progress tolerance. The
    // yaw tracks the progress target while in flight, so the curvature bias stays
    // near zero and the nominal ramp commands follow. The 5 cm arc is entirely
    // inside the ramp-down window, so the shared approach clamps at the 15 %
    // APPROACH_END_SPEED: the last four ticks hold the 15 % outer speed and
    // round(15 × 0.4679) = 7 on the inner left. Braking leaves the rest
    // heading at 15.0°, 0.676° above the 14.3239° commanded target: the strict
    // ±0.5° shared heading landing issues one clockwise step (55, -55) and rests
    // at 14.2°, inside tolerance.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 4, 4),
        (1_060, 8, 8),
        (1_080, 12, 12),
        (1_100, 16, 16),
        (1_120, 20, 20),
        (1_140, 24, 24),
        (1_160, 28, 28),
        (1_180, 32, 32),
        (1_230, 48, 48),
    ];
    let body_table = &[(1_230, Body::Moving), (1_280, Body::Still)];
    let yaw_table = &[
        (1_000, 0.0),
        (1_040, 1.145916),
        (1_060, 2.291831),
        (1_080, 3.437747),
        (1_100, 4.583662),
        (1_120, 5.729578),
        (1_140, 6.875494),
        (1_160, 8.021409),
        (1_180, 9.167325),
        (1_230, 15.0),
        (1_650, 14.4),
        (1_670, 14.2),
    ];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut yaw = sampled_yaw(yaw_table);
    let mut intent = Intent::new(curve(20.0, 5.0, TurnDirection::Left, FORWARD, 60), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, |now| {
        observation_yaw(now, encoder(now), body(now), yaw(now))
    });

    assert_eq!(
        actions,
        vec![
            tracks(28, 60),
            wait(1_020),
            wait(1_040),
            tracks(9, 19),
            wait(1_060),
            tracks(8, 18),
            wait(1_080),
            tracks(7, 16),
            wait(1_100),
            tracks(7, 15),
            wait(1_120),
            tracks(7, 15),
            wait(1_140),
            tracks(7, 15),
            wait(1_160),
            tracks(7, 15),
            wait(1_180),
            BRAKE,
            wait(1_230),
            wait(1_280),
            wait(1_330),
            wait(1_380),
            wait(1_430),
            wait(1_480),
            wait(1_530),
            wait(1_580),
            wait(1_630),
            IntentAction::CorrectionStep { left: 55, right: -55 },
            wait(1_635),
            wait(1_640),
            wait(1_645),
            wait(1_650),
            BRAKE,
            wait(1_700),
            wait(1_750),
            wait(1_800),
            wait(1_850),
            FINISHED,
        ]
    );
    assert_eq!(finished_at, 1_850);
    assert_eq!(correction_steps(&actions), vec![(55, -55)]);
    let telemetry = completed(intent.outcome());
    assert_distance_telemetry(telemetry.clone(), (0.2525, 0.2525), (48, 48), (0.1677, 0.3584), 850);
    assert_distance_yaws(telemetry, Some(0.0), Some(14.2));
}

#[test]
fn an_arc_heading_landing_fails_beyond_the_heading_tolerance() {
    // The same arc rests at 15.0°, 0.676° above the 14.3239° commanded final
    // heading, so the strict ±0.5° heading gate will not accept it. No heading
    // Correction Step breaks away: the bounded 55/65/75/80 % ladder stalls and
    // the drive fails with CorrectionExhausted rather than completing outside
    // the heading gate.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 4, 4),
        (1_060, 8, 8),
        (1_080, 12, 12),
        (1_100, 16, 16),
        (1_120, 20, 20),
        (1_140, 24, 24),
        (1_160, 28, 28),
        (1_180, 32, 32),
        (1_230, 48, 48),
    ];
    let body_table = &[(1_230, Body::Moving), (1_280, Body::Still)];
    let yaw_table = &[
        (1_000, 0.0),
        (1_040, 1.145916),
        (1_060, 2.291831),
        (1_080, 3.437747),
        (1_100, 4.583662),
        (1_120, 5.729578),
        (1_140, 6.875494),
        (1_160, 8.021409),
        (1_180, 9.167325),
        (1_230, 15.0),
    ];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut yaw = sampled_yaw(yaw_table);
    let mut intent = Intent::new(curve(20.0, 5.0, TurnDirection::Left, FORWARD, 60), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, |now| {
        observation_yaw(now, encoder(now), body(now), yaw(now))
    });

    assert_eq!(
        correction_steps(&actions),
        vec![(55, -55), (65, -65), (75, -75), (80, -80)]
    );
    assert_eq!(finished_at, 3_030);
    let (fault, telemetry) = failed(intent.outcome());
    assert_eq!(fault, DriveFault::CorrectionExhausted);
    assert_eq!(fault.label(), "CorrectionExhausted");
    assert_distance_telemetry(telemetry.clone(), (0.2525, 0.2525), (48, 48), (0.1677, 0.3584), 2_030);
    assert_distance_yaws(telemetry, Some(0.0), Some(15.0));
}

#[test]
fn an_arc_progress_mismatch_fails_the_travel_gate() {
    // 20 cm radius, 10 cm arc (100-count centreline target), forward-left at
    // 60 %. Ten counts per tick is 1 cm progress per 20 ms: the 80 ms Predicted
    // Rest is 40 counts, so the drive hands off at 60 counts and brakes to 70
    // counts (7 cm), leaving 30 counts (0.1578 rev) short — outside the ±2 cm
    // (0.1052 rev) arc progress tolerance. With the encoders stuck at 70 counts,
    // every travel Correction Step stalls through the 55/65/75/80 % ladder and
    // the drive fails with CorrectionExhausted before any heading landing.
    let encoder_table = &[
        (1_020, 0, 0),
        (1_040, 10, 10),
        (1_060, 20, 20),
        (1_080, 30, 30),
        (1_100, 40, 40),
        (1_120, 50, 50),
        (1_140, 60, 60),
        (1_190, 70, 70),
    ];
    let body_table = &[(1_190, Body::Moving), (1_240, Body::Still)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut yaw = sampled_yaw(&[(1_000, 0.0)]);
    let mut intent = Intent::new(curve(20.0, 10.0, TurnDirection::Left, FORWARD, 60), START_MS);
    let (_actions, finished_at) = run(&mut intent, START_MS, |now| {
        observation_yaw(now, encoder(now), body(now), yaw(now))
    });

    assert_eq!(finished_at, 2_790);
    let (fault, telemetry) = failed(intent.outcome());
    assert_eq!(fault, DriveFault::CorrectionExhausted);
    assert_eq!(fault.label(), "CorrectionExhausted");
    assert_distance_telemetry(telemetry.clone(), (0.3682, 0.3682), (70, 70), (0.3354, 0.7167), 1_790);
    assert_distance_yaws(telemetry, Some(0.0), Some(0.0));
}

#[test]
fn an_arc_without_yaw_lands_open_loop_at_braked_rest() {
    // No yaw sample ever arrives: the drive waits its 50 ms heading-reference
    // bound, runs open loop on the nominal 0.4679 inner ratio with the shared
    // 15 % ramp end speed (7 / 15 for the last four ticks), lands its travel at
    // 1 480 inside the arc tolerance and completes immediately at Braked Rest
    // with no heading landing and no yaw telemetry.
    let encoder_table = &[
        (1_070, 0, 0),
        (1_090, 4, 4),
        (1_110, 8, 8),
        (1_130, 12, 12),
        (1_150, 16, 16),
        (1_170, 20, 20),
        (1_190, 24, 24),
        (1_210, 28, 28),
        (1_230, 32, 32),
        (1_280, 48, 48),
    ];
    let body_table = &[(1_280, Body::Moving), (1_330, Body::Still)];
    let mut encoder = sampled_encoder(encoder_table);
    let mut body = sampled_body(body_table);
    let mut intent = Intent::new(curve(20.0, 5.0, TurnDirection::Left, FORWARD, 60), START_MS);
    let (actions, finished_at) = run(&mut intent, START_MS, |now| {
        observation_yaw(now, encoder(now), body(now), None)
    });

    assert_eq!(
        actions,
        vec![
            wait(1_010),
            wait(1_020),
            wait(1_030),
            wait(1_040),
            wait(1_050),
            tracks(28, 60),
            wait(1_070),
            wait(1_090),
            tracks(9, 19),
            wait(1_110),
            tracks(8, 18),
            wait(1_130),
            tracks(7, 16),
            wait(1_150),
            tracks(7, 15),
            wait(1_170),
            tracks(7, 15),
            wait(1_190),
            tracks(7, 15),
            wait(1_210),
            tracks(7, 15),
            wait(1_230),
            BRAKE,
            wait(1_280),
            wait(1_330),
            wait(1_380),
            wait(1_430),
            wait(1_480),
            FINISHED,
        ]
    );
    assert_eq!(finished_at, 1_480);
    let telemetry = completed(intent.outcome());
    assert_distance_telemetry(telemetry.clone(), (0.2525, 0.2525), (48, 48), (0.1677, 0.3584), 480);
    assert_distance_yaws(telemetry, None, None);
}
