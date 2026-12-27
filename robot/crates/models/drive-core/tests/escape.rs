//! Host-side tests for the dedicated Floor-Drop Escape intent behind
//! `Intent::step`.
//!
//! The escape is a bounded straight 5 cm move away from a drop at a fixed 80 %
//! requested speed. Unlike a normal distance drive it never ramps down to the
//! 40 % floor near the target; it completes inside the same encoder tolerance,
//! brakes on completion and on a terminal fault, and reports partial progress
//! if the adapter cancels it on an interrupt.
//!
//! Every assertion goes through the public `Intent` surface. The test scale is
//! ten counts per centimetre, so one centimetre is ten counts and one sprocket
//! revolution (19.01 cm) is 190.1 counts: the 5 cm target is 50 counts or
//! 0.2630 revolutions.

use drive_core::{
    CompletionTelemetry, DirectionalDistanceScale, DistanceScale, DriveDirection, DriveFault, DriveOutcome,
    EncoderSample, Intent, IntentAction, IntentParams, Observation, YawSample,
};

/// Every scenario starts at this instant.
const START_MS: u64 = 1_000;
/// Forward motion.
const FORWARD: DriveDirection = DriveDirection::Forward;
/// Reverse motion.
const REVERSE: DriveDirection = DriveDirection::Reverse;

/// Ten counts per centimetre on both tracks.
fn scale() -> DirectionalDistanceScale {
    directional_scale()
}

/// A directional pair with different Forward and Reverse scales.
fn directional_scale() -> DirectionalDistanceScale {
    DirectionalDistanceScale::new(Some(single_scale(10.0)), Some(single_scale(20.0)))
}

/// One plausible counts-per-centimetre scale.
fn single_scale(counts_per_cm: f32) -> DistanceScale {
    match DistanceScale::from_counts_per_cm(counts_per_cm) {
        Ok(scale) => scale,
        Err(error) => panic!("{counts_per_cm} counts/cm must be inside the plausibility band: {error:?}"),
    }
}

/// A fixed-scale escape parameter set.
fn escape_with_scale(direction: DriveDirection, scale: DirectionalDistanceScale) -> IntentParams {
    IntentParams::FloorDropEscape { direction, scale }
}

/// An escape parameter set with identical Forward and Reverse scales.
fn escape(direction: DriveDirection) -> IntentParams {
    escape_with_scale(direction, scale())
}

/// An absolute encoder sample.
const fn enc(left: u16, right: u16, timestamp_ms: u64) -> Option<EncoderSample> {
    Some(EncoderSample {
        left,
        right,
        timestamp_ms,
    })
}

/// A yaw sample.
const fn yaw(yaw_deg: f32, timestamp_ms: u64) -> Option<YawSample> {
    Some(YawSample { yaw_deg, timestamp_ms })
}

/// One step of the adapter contract.
fn step(intent: &mut Intent, now_ms: u64, encoder: Option<EncoderSample>, yaw: Option<YawSample>) -> IntentAction {
    intent.step(&Observation { now_ms, encoder, yaw }).action
}

/// The deadline of a `WaitUntil`, or a failed assertion.
fn wait_deadline(action: IntentAction) -> u64 {
    match action {
        IntentAction::WaitUntil { deadline_ms } => deadline_ms,
        other => panic!("expected WaitUntil, got {other:?}"),
    }
}

/// Start an escape whose first observation already carries a yaw sample.
fn start(intent: &mut Intent, yaw_deg: f32) -> IntentAction {
    let first = step(intent, START_MS, None, yaw(yaw_deg, START_MS));
    assert_eq!(wait_deadline(step(intent, START_MS, None, None)), START_MS + 20);
    first
}

/// Assert two floats are the same worked-example value.
fn assert_close(actual: f32, expected: f32) {
    assert!((actual - expected).abs() < 1e-3, "expected {expected}, got {actual}");
}

/// Assert an optional heading value is the worked-example value.
fn assert_optional_close(actual: Option<f32>, expected: Option<f32>, label: &str) {
    match (actual, expected) {
        (Some(actual), Some(expected)) => assert_close(actual, expected),
        (None, None) => {}
        _ => panic!("expected {label} {expected:?}, got {actual:?}"),
    }
}

/// Assert the distance telemetry is the worked example.
fn assert_distance_telemetry(
    telemetry: CompletionTelemetry,
    achieved: (f32, f32),
    counts: (u32, u32),
    targets: (f32, f32),
    yaws: (Option<f32>, Option<f32>),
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
            reference_yaw_deg,
            final_yaw_deg,
            duration_ms: actual_duration,
        } => {
            assert_close(achieved_left_revs, achieved.0);
            assert_close(achieved_right_revs, achieved.1);
            assert_eq!(achieved_left_counts, counts.0);
            assert_eq!(achieved_right_counts, counts.1);
            assert_close(target_left_revs, targets.0);
            assert_close(target_right_revs, targets.1);
            assert_optional_close(reference_yaw_deg, yaws.0, "reference yaw");
            assert_optional_close(final_yaw_deg, yaws.1, "final yaw");
            assert_eq!(actual_duration, duration_ms);
        }
        other => panic!("expected distance telemetry, got {other:?}"),
    }
}

/// The telemetry of a completed intent, or a failed assertion.
fn completed(outcome: Option<DriveOutcome>) -> CompletionTelemetry {
    match outcome {
        Some(DriveOutcome::Completed { telemetry }) => telemetry,
        other => panic!("expected a completed intent, got {other:?}"),
    }
}

/// The fault and telemetry of a failed intent, or a failed assertion.
fn failed(outcome: Option<DriveOutcome>) -> (DriveFault, CompletionTelemetry) {
    match outcome {
        Some(DriveOutcome::Failed { fault, telemetry }) => (fault, telemetry),
        other => panic!("expected a failed intent, got {other:?}"),
    }
}

// ── Fixed 80 % profile, 5 cm target and braking completion ───────────────────

#[test]
fn an_escape_holds_eighty_percent_until_the_five_centimetre_target_and_brakes() {
    // 5 cm is 50 counts (0.2630 revolutions) at ten counts/cm.
    let mut intent = Intent::new(escape(FORWARD), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 80, right: 80 });

    // The first fresh sample only seeds the delta baseline.
    assert_eq!(
        step(&mut intent, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    // 44 counts leave 0.0316 revolutions: a normal distance drive would ramp
    // down to its 40 % floor here, but the escape holds 80 %.
    assert_eq!(
        step(&mut intent, 1_040, enc(544, 544, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: 80, right: 80 }
    );

    // 48 counts leave 0.0105 revolutions, still outside the 0.01 tolerance and
    // inside the ramp-down window: the escape still holds 80 %.
    assert_eq!(
        step(&mut intent, 1_060, enc(548, 548, 1_060), yaw(0.0, 1_060)),
        IntentAction::SetTracks { left: 80, right: 80 }
    );

    // 49 counts leave 0.0053 revolutions: the target is reached and the intent
    // brakes before finishing.
    assert_eq!(
        step(&mut intent, 1_080, enc(549, 549, 1_080), yaw(0.0, 1_080)),
        IntentAction::BrakeAll
    );
    assert_eq!(
        step(&mut intent, 1_080, enc(549, 549, 1_080), yaw(0.0, 1_080)),
        IntentAction::Finished
    );

    let telemetry = completed(intent.outcome());
    assert_distance_telemetry(
        telemetry,
        (0.2578, 0.2578),
        (49, 49),
        (0.2630, 0.2630),
        (Some(0.0), Some(0.0)),
        80,
    );
}

#[test]
fn an_escape_reverse_commands_negative_tracks() {
    let mut intent = Intent::new(escape(REVERSE), START_MS);
    assert_eq!(
        start(&mut intent, 0.0),
        IntentAction::SetTracks { left: -80, right: -80 }
    );

    assert_eq!(
        step(&mut intent, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    assert_eq!(
        step(&mut intent, 1_040, enc(544, 544, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: -80, right: -80 }
    );
}

#[test]
fn an_escape_uses_the_travel_directions_scale() {
    // Forward is 10 counts/cm and Reverse is 20 counts/cm, so the same 50
    // counts is the full 5 cm escape in Forward but only half of it in Reverse.
    let mut forward = Intent::new(escape_with_scale(FORWARD, directional_scale()), START_MS);
    assert_eq!(
        start(&mut forward, 0.0),
        IntentAction::SetTracks { left: 80, right: 80 }
    );
    assert_eq!(
        step(&mut forward, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    assert_eq!(
        step(&mut forward, 1_040, enc(550, 550, 1_040), yaw(0.0, 1_040)),
        IntentAction::BrakeAll
    );

    let mut reverse = Intent::new(escape_with_scale(REVERSE, directional_scale()), START_MS);
    assert_eq!(
        start(&mut reverse, 0.0),
        IntentAction::SetTracks { left: -80, right: -80 }
    );
    assert_eq!(
        step(&mut reverse, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    assert_eq!(
        step(&mut reverse, 1_040, enc(550, 550, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: -80, right: -80 }
    );
    assert_distance_telemetry(
        reverse.cancellation_telemetry(1_040),
        (0.1315, 0.1315),
        (50, 50),
        (0.2630, 0.2630),
        (Some(0.0), Some(0.0)),
        40,
    );

    // A second 50 counts reaches the 100-count reverse target and brakes.
    assert_eq!(
        step(&mut reverse, 1_060, enc(600, 600, 1_060), yaw(0.0, 1_060)),
        IntentAction::BrakeAll
    );
    assert_eq!(
        step(&mut reverse, 1_060, enc(600, 600, 1_060), yaw(0.0, 1_060)),
        IntentAction::Finished
    );
    assert_distance_telemetry(
        completed(reverse.outcome()),
        (0.2630, 0.2630),
        (100, 100),
        (0.2630, 0.2630),
        (Some(0.0), Some(0.0)),
        60,
    );
}

// ── Faults and cancellation ───────────────────────────────────────────────────

#[test]
fn an_escape_fails_on_a_stall_and_brakes() {
    let mut intent = Intent::new(escape(FORWARD), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 80, right: 80 });
    assert_eq!(
        step(&mut intent, 1_020, enc(100, 100, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    // Fresh timestamps with unchanged counts: zero deltas until the 1 500 ms
    // stall window that started at 1 000 runs out.
    let mut now_ms = 1_040;
    while now_ms <= 2_480 {
        assert_eq!(
            step(&mut intent, now_ms, enc(100, 100, now_ms), yaw(0.0, now_ms)),
            IntentAction::WaitUntil {
                deadline_ms: now_ms + 20
            }
        );
        now_ms += 20;
    }

    assert_eq!(
        step(&mut intent, 2_500, enc(100, 100, 2_500), yaw(0.0, 2_500)),
        IntentAction::BrakeAll
    );
    assert_eq!(
        step(&mut intent, 2_500, enc(100, 100, 2_500), yaw(0.0, 2_500)),
        IntentAction::Finished
    );

    let (fault, _) = failed(intent.outcome());
    assert_eq!(fault, DriveFault::Stall);
    assert_eq!(fault.label(), "StallTimeout");
}

#[test]
fn an_escape_fails_on_encoder_timeout_and_brakes() {
    let mut intent = Intent::new(escape(FORWARD), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 80, right: 80 });
    assert_eq!(
        step(&mut intent, 1_020, enc(100, 100, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    // Five counts is 0.5 cm, well short of the 5 cm target.
    assert_eq!(
        step(&mut intent, 1_040, enc(105, 105, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: 80, right: 80 }
    );

    // The last fresh sample was seen at 1 040; 300 ms later is 1 340.
    let mut now_ms = 1_060;
    while now_ms <= 1_320 {
        assert_eq!(
            step(&mut intent, now_ms, enc(105, 105, 1_040), yaw(0.0, 1_040)),
            IntentAction::WaitUntil {
                deadline_ms: now_ms + 20
            }
        );
        now_ms += 20;
    }

    assert_eq!(
        step(&mut intent, 1_340, enc(105, 105, 1_040), yaw(0.0, 1_040)),
        IntentAction::BrakeAll
    );
    assert_eq!(
        step(&mut intent, 1_340, enc(105, 105, 1_040), yaw(0.0, 1_040)),
        IntentAction::Finished
    );

    let (fault, _) = failed(intent.outcome());
    assert_eq!(fault, DriveFault::EncoderTimeout);
    assert_eq!(fault.label(), "EncoderTimeout");
}

#[test]
fn cancelling_an_escape_reports_its_progress() {
    let mut intent = Intent::new(escape(FORWARD), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 80, right: 80 });
    assert_eq!(
        step(&mut intent, 1_020, enc(100, 100, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    assert_eq!(
        step(&mut intent, 1_040, enc(105, 105, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: 80, right: 80 }
    );

    // The adapter cancels the intent on any drive interrupt; the model has no
    // terminal outcome and reports the progress so far.
    assert_eq!(intent.outcome(), None);
    assert_distance_telemetry(
        intent.cancellation_telemetry(2_500),
        (0.0263, 0.0263),
        (5, 5),
        (0.2630, 0.2630),
        (Some(0.0), Some(0.0)),
        1_500,
    );
}
