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
    DriveFault, DriveOutcome, EncoderSample, Intent, IntentAction, IntentParams, Observation, Trace, YawSample,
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
    IntentParams::DriveDistance {
        kind: DriveDistanceKind::Straight { distance_cm },
        direction,
        speed,
        scale: scale(),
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
    Observation {
        now_ms,
        encoder,
        yaw: Some(YawSample {
            yaw_deg: 0.0,
            timestamp_ms: now_ms,
        }),
        body_motion,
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
    expected.push(FINISHED);
    assert_eq!(actions, expected);
    assert_eq!(finished_at, 1_350);
    assert_distance_telemetry(
        completed(intent.outcome()),
        (0.0999, 0.0999),
        (19, 19),
        (0.1094, 0.1094),
        350,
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
            FINISHED,
        ]
    );
    assert_eq!(finished_at, 1_350);
    assert_distance_telemetry(
        completed(intent.outcome()),
        (0.1262, 0.0947),
        (24, 18),
        (0.1094, 0.1094),
        350,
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
    // The heading reference is 10.0°; braking adds 0.4° of yaw after the
    // handoff. The landing refreshes the straight intent's yaw every step, so
    // completion telemetry, the trace and the held Result Report report the
    // Braked Rest heading of 10.4° and a +0.4° error rather than freezing at
    // the 10.0° handoff yaw.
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
        let yaw_deg = if now >= 1_150 { 10.4 } else { 10.0 };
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

    assert_eq!(finished_at, 1_350);
    match completed(intent.outcome()) {
        CompletionTelemetry::DriveDistance {
            reference_yaw_deg,
            final_yaw_deg,
            ..
        } => {
            assert_close(reference_yaw_deg.expect("a reference yaw"), 10.0);
            assert_close(final_yaw_deg.expect("a final yaw"), 10.4);
        }
        other => panic!("expected DriveDistance telemetry, got {other:?}"),
    }
    #[cfg(feature = "trace")]
    {
        let (action, trace) = steps.last().expect("a terminal step");
        assert_eq!(*action, FINISHED);
        let trace = trace.expect("the trace feature is on");
        assert_close(trace.yaw_deg.expect("a yaw trace"), 10.4);
        assert_close(trace.heading_error_deg.expect("a heading error trace"), 0.4);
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
            FINISHED,
        ]
    );
    assert_eq!(finished_at, 1_240);
    assert_distance_telemetry(
        completed(intent.outcome()),
        (0.1157, 0.1157),
        (22, 22),
        (0.1094, 0.1094),
        240,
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
    assert_eq!(finished_at, 1_730);
    assert_distance_telemetry(
        completed(intent.outcome()),
        (0.0999, 0.0999),
        (19, 19),
        (0.1094, 0.1094),
        730,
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
    assert_eq!(finished_at, 1_880);
    assert_distance_telemetry(
        completed(intent.outcome()),
        (0.1157, 0.1157),
        (22, 22),
        (0.1094, 0.1094),
        880,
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
    assert_eq!(finished_at, 1_300);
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
    assert_eq!(finished_at, 1_400);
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

    assert_eq!(finished_at, 1_350);
    assert_distance_telemetry(
        completed(intent.outcome()),
        (0.0999, 0.0999),
        (19, 19),
        (0.1094, 0.1094),
        350,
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
            FINISHED,
        ]
    );
    assert_eq!(finished_at, 1_350);
    assert_distance_telemetry(
        completed(intent.outcome()),
        (0.0999, 0.0999),
        (19, 19),
        (0.1094, 0.1094),
        350,
    );
}
