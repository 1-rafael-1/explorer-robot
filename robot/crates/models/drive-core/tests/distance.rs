//! Host-side tests for the distance control law behind `Intent::step`.
//!
//! Every assertion goes through the public `Intent` surface: the action
//! sequence, the terminal outcome and the telemetry. The expected speeds,
//! revolutions and counts are literal worked examples, never a re-run of the
//! model's arithmetic.
//!
//! Every scenario uses a ten-counts-per-centimetre scale, so one centimetre is
//! ten counts and one sprocket revolution (19.01 cm) is 190.1 counts.
//!
//! These tests drive the model the way the drive task does: execute a
//! non-blocking action and step again immediately, and sleep to the absolute
//! deadline of a `WaitUntil` before the next observation.

use drive_core::{
    CompletionTelemetry, DirectionalDistanceScale, DistanceScale, DriveDirection, DriveDistanceKind, DriveFault,
    DriveOutcome, EncoderSample, Intent, IntentAction, IntentParams, Observation, TurnDirection, YawSample,
};

/// Every scenario starts at this instant.
const START_MS: u64 = 1_000;
/// Forward motion.
const FORWARD: DriveDirection = DriveDirection::Forward;
/// Reverse motion.
const REVERSE: DriveDirection = DriveDirection::Reverse;

/// Ten counts per centimetre: one centimetre is ten counts, one revolution is
/// 190.1 counts, so 100 cm is 5.2604 revolutions and 1000 counts.
fn scale() -> DirectionalDistanceScale {
    DirectionalDistanceScale::new(Some(single_scale(10.0)), Some(single_scale(10.0)))
}

/// One plausible counts-per-centimetre scale.
fn single_scale(counts_per_cm: f32) -> DistanceScale {
    match DistanceScale::from_counts_per_cm(counts_per_cm) {
        Ok(scale) => scale,
        Err(error) => panic!("{counts_per_cm} counts/cm must be inside the plausibility band: {error:?}"),
    }
}

/// A directional pair with different Forward and Reverse scales.
fn directional_scale() -> DirectionalDistanceScale {
    DirectionalDistanceScale::new(Some(single_scale(10.0)), Some(single_scale(20.0)))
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

/// A straight distance parameter set with the shared ten-counts-per-cm pair.
fn straight(distance_cm: f32, direction: DriveDirection, speed: u8) -> IntentParams {
    straight_with_scale(distance_cm, direction, speed, scale())
}

/// A straight distance parameter set with an explicit directional pair.
fn straight_with_scale(
    distance_cm: f32,
    direction: DriveDirection,
    speed: u8,
    scale: DirectionalDistanceScale,
) -> IntentParams {
    straight_with_scale_and_floor(distance_cm, direction, speed, scale, 0)
}

/// A straight distance parameter set with an explicit directional pair and
/// calibration floor.
fn straight_with_scale_and_floor(
    distance_cm: f32,
    direction: DriveDirection,
    speed: u8,
    scale: DirectionalDistanceScale,
    approach_floor: u8,
) -> IntentParams {
    IntentParams::DriveDistance {
        kind: DriveDistanceKind::Straight { distance_cm },
        direction,
        speed,
        scale,
        approach_floor,
    }
}

/// A straight distance parameter set with an explicit calibration floor.
fn straight_with_floor(distance_cm: f32, direction: DriveDirection, speed: u8, approach_floor: u8) -> IntentParams {
    straight_with_scale_and_floor(distance_cm, direction, speed, scale(), approach_floor)
}

/// A curve-arc parameter set with the shared ten-counts-per-cm pair.
fn curve(
    radius_cm: f32,
    arc_length_cm: f32,
    turn: TurnDirection,
    direction: DriveDirection,
    speed: u8,
) -> IntentParams {
    curve_with_scale(radius_cm, arc_length_cm, turn, direction, speed, scale())
}

/// A curve-arc parameter set with an explicit directional pair.
fn curve_with_scale(
    radius_cm: f32,
    arc_length_cm: f32,
    turn: TurnDirection,
    direction: DriveDirection,
    speed: u8,
    scale: DirectionalDistanceScale,
) -> IntentParams {
    curve_with_scale_and_floor(radius_cm, arc_length_cm, turn, direction, speed, scale, 0)
}

/// A curve-arc parameter set with an explicit directional pair and calibration
/// floor.
fn curve_with_scale_and_floor(
    radius_cm: f32,
    arc_length_cm: f32,
    turn: TurnDirection,
    direction: DriveDirection,
    speed: u8,
    scale: DirectionalDistanceScale,
    approach_floor: u8,
) -> IntentParams {
    IntentParams::DriveDistance {
        kind: DriveDistanceKind::CurveArc {
            radius_cm,
            arc_length_cm,
            direction: turn,
        },
        direction,
        speed,
        scale,
        approach_floor,
    }
}

/// One step of the adapter contract.
fn step(intent: &mut Intent, now_ms: u64, encoder: Option<EncoderSample>, yaw: Option<YawSample>) -> IntentAction {
    intent
        .step(&Observation {
            now_ms,
            encoder,
            yaw,
            body_motion: None,
        })
        .action
}

/// The deadline of a `WaitUntil`, or a failed assertion.
fn wait_deadline(action: IntentAction) -> u64 {
    match action {
        IntentAction::WaitUntil { deadline_ms } => deadline_ms,
        other => {
            assert!(
                matches!(other, IntentAction::WaitUntil { .. }),
                "expected WaitUntil, got {other:?}"
            );
            0
        }
    }
}

/// Start a drive whose first observation already carries a yaw sample.
///
/// Returns the initial track command and checks that the next step waits one
/// control interval (`START_MS + 20`).
fn start(intent: &mut Intent, yaw_deg: f32) -> IntentAction {
    let first = step(intent, START_MS, None, yaw(yaw_deg, START_MS));
    assert_eq!(wait_deadline(step(intent, START_MS, None, None)), START_MS + 20);
    first
}

/// Feed fresh 20 ms encoder and yaw samples from `first_ms` for `ticks` control
/// ticks with the encoders advancing one count per track per tick so the drive
/// stays in flight. Returns the last action.
fn hold_heading(intent: &mut Intent, first_ms: u64, ticks: u32, yaw_deg: f32, counts_before: u16) -> IntentAction {
    let mut counts = counts_before;
    let mut action = IntentAction::Finished;
    for tick in 0..ticks {
        counts = counts.wrapping_add(1);
        let now_ms = first_ms + 20 * u64::from(tick);
        action = step(intent, now_ms, enc(counts, counts, now_ms), yaw(yaw_deg, now_ms));
    }
    action
}

/// Assert two floats are the same worked-example value.
fn assert_close(actual: f32, expected: f32) {
    assert!((actual - expected).abs() < 1e-3, "expected {expected}, got {actual}");
}

/// The telemetry of a completed drive, or a failed assertion.
fn completed(outcome: Option<DriveOutcome>) -> CompletionTelemetry {
    match outcome {
        Some(DriveOutcome::Completed { telemetry }) => telemetry,
        other => panic!("expected a completed drive, got {other:?}"),
    }
}

/// The fault and telemetry of a failed drive, or a failed assertion.
fn failed(outcome: Option<DriveOutcome>) -> (DriveFault, CompletionTelemetry) {
    match outcome {
        Some(DriveOutcome::Failed { fault, telemetry }) => (fault, telemetry),
        other => panic!("expected a failed drive, got {other:?}"),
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

// ── Target drives: progress, ramp, tolerance and telemetry ────────────────────

#[test]
fn a_straight_drive_selects_the_travel_directions_scale() {
    // Forward is 10 counts/cm and Reverse is 20 counts/cm. Target revolutions
    // cancel the scale, but the same 1 000 counts is 5.2604 revs forward and
    // 2.6302 revs reverse.
    let mut forward = Intent::new(straight_with_scale(100.0, FORWARD, 60, directional_scale()), START_MS);
    assert_eq!(
        start(&mut forward, 0.0),
        IntentAction::SetTracks { left: 60, right: 60 }
    );
    assert_eq!(
        step(&mut forward, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    // 1 000 forward counts reaches the target: the straight drive brakes for the
    // Travel Landing instead of completing on the moving sample.
    assert_eq!(
        step(&mut forward, 1_040, enc(1_500, 1_500, 1_040), yaw(0.0, 1_040)),
        IntentAction::BrakeAll
    );
    assert_distance_telemetry(
        forward.cancellation_telemetry(1_040),
        (5.2604, 5.2604),
        (1_000, 1_000),
        (5.2604, 5.2604),
        (Some(0.0), Some(0.0)),
        40,
    );

    let mut reverse = Intent::new(straight_with_scale(100.0, REVERSE, 60, directional_scale()), START_MS);
    assert_eq!(
        start(&mut reverse, 0.0),
        IntentAction::SetTracks { left: -60, right: -60 }
    );
    assert_eq!(
        step(&mut reverse, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    // The same 1 000 counts is only 2.6302 reverse revs at 20 counts/cm, so the
    // reverse leg keeps driving and reports the distance under its own scale.
    assert_eq!(
        step(&mut reverse, 1_040, enc(1_500, 1_500, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: -60, right: -60 }
    );
    assert_distance_telemetry(
        reverse.cancellation_telemetry(1_040),
        (2.6302, 2.6302),
        (1_000, 1_000),
        (5.2604, 5.2604),
        (Some(0.0), Some(0.0)),
        40,
    );
}

#[test]
fn an_unmeasured_direction_uses_the_nominal_scale_not_the_other_direction() {
    // Forward is measured at 10 counts/cm; Reverse is unmeasured, so it uses the
    // nominal 330 counts per sprocket revolution rather than mirroring Forward.
    let scales = DirectionalDistanceScale::new(Some(single_scale(10.0)), None);
    let mut reverse = Intent::new(straight_with_scale(100.0, REVERSE, 60, scales), START_MS);
    assert_eq!(
        start(&mut reverse, 0.0),
        IntentAction::SetTracks { left: -60, right: -60 }
    );
    assert_eq!(
        step(&mut reverse, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    // 1 000 counts over the nominal 330 counts/rev is 3.0303 revs, not the
    // 5.2604 revs a mirrored 10 counts/cm scale would have reported.
    assert_eq!(
        step(&mut reverse, 1_040, enc(1_500, 1_500, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: -60, right: -60 }
    );
    assert_distance_telemetry(
        reverse.cancellation_telemetry(1_040),
        (3.0303, 3.0303),
        (1_000, 1_000),
        (5.2604, 5.2604),
        (Some(0.0), Some(0.0)),
        40,
    );
}

#[test]
fn the_speed_ramps_down_over_the_lengthened_window() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut intent, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    // The 0.75 rev window starts well before the old quarter-revolution one:
    // 960 counts leave 0.2104 rev, round(60 × 0.2104 / 0.75) = 17.
    assert_eq!(
        step(&mut intent, 1_040, enc(1_460, 1_460, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: 17, right: 17 }
    );
    // Two more counts leave 0.1999 rev: round(60 × 0.1999 / 0.75) = 16.
    assert_eq!(
        step(&mut intent, 1_060, enc(1_462, 1_462, 1_060), yaw(0.0, 1_060)),
        IntentAction::SetTracks { left: 16, right: 16 }
    );
    // Two more leave 0.1894 rev: round(60 × 0.1894 / 0.75) = 15.
    assert_eq!(
        step(&mut intent, 1_080, enc(1_464, 1_464, 1_080), yaw(0.0, 1_080)),
        IntentAction::SetTracks { left: 15, right: 15 }
    );
}

#[test]
fn the_ramp_holds_the_approach_end_speed_floor() {
    // 2.1 cm is 21 counts. After 15 counts, 6 counts (0.0316 rev) remain: the
    // scale term round(100 × 0.0316 / 0.75) = 4 is floored to the low rolling
    // approach speed of 15 %, not the retired 40 % floor.
    let mut intent = Intent::new(straight(2.1, FORWARD, 100), START_MS);
    assert_eq!(
        start(&mut intent, 0.0),
        IntentAction::SetTracks { left: 100, right: 100 }
    );
    assert_eq!(
        step(&mut intent, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    assert_eq!(
        step(&mut intent, 1_040, enc(515, 515, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: 15, right: 15 }
    );
}

#[test]
fn the_ramp_holds_the_calibration_floor_above_the_approach_end_speed() {
    // The same 6-count remainder with a loaded 50 % Calibration Floor: the
    // scaled 4 % is raised to the 50 % floor plus the 5-point stall margin
    // instead of the 15 % approach floor.
    let mut intent = Intent::new(straight_with_floor(2.1, FORWARD, 100, 50), START_MS);
    assert_eq!(
        start(&mut intent, 0.0),
        IntentAction::SetTracks { left: 100, right: 100 }
    );
    assert_eq!(
        step(&mut intent, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    assert_eq!(
        step(&mut intent, 1_040, enc(515, 515, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: 55, right: 55 }
    );
}

#[test]
fn the_ramp_holds_the_stall_margin_above_the_calibration_floor() {
    // A 30 % Calibration Floor like the captured motor curve: the same 6-count
    // remainder ramps to floor + margin = 35 %, not the breakaway threshold
    // itself, so a rolling track keeps stall headroom during the approach.
    let mut intent = Intent::new(straight_with_floor(2.1, FORWARD, 80, 30), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 80, right: 80 });
    assert_eq!(
        step(&mut intent, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    assert_eq!(
        step(&mut intent, 1_040, enc(515, 515, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: 35, right: 35 }
    );
}

#[test]
fn the_ramp_of_a_sub_floor_drive_ends_at_the_approach_end_speed() {
    // Base 40 % is below the 50 % Calibration Floor, so the floor does not lift
    // the drive. After 15 counts of the 21-count target, 6 counts (0.0316 rev)
    // remain: the scale term round(40 × 0.0316 / 0.75) = 2 is floored to the low
    // rolling approach speed of 15 %, not raised to the 50 % floor.
    let mut intent = Intent::new(straight_with_floor(2.1, FORWARD, 40, 50), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 40, right: 40 });
    assert_eq!(
        step(&mut intent, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    assert_eq!(
        step(&mut intent, 1_040, enc(515, 515, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: 15, right: 15 }
    );
}

#[test]
fn a_low_calibration_floor_keeps_the_approach_end_speed() {
    // A 10 % Calibration Floor is below the 15 % approach floor, so the end
    // speed stays 15 %.
    let mut intent = Intent::new(straight_with_floor(2.1, FORWARD, 100, 10), START_MS);
    assert_eq!(
        start(&mut intent, 0.0),
        IntentAction::SetTracks { left: 100, right: 100 }
    );
    assert_eq!(
        step(&mut intent, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    assert_eq!(
        step(&mut intent, 1_040, enc(515, 515, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: 15, right: 15 }
    );
}

#[test]
fn a_distance_inside_the_tolerance_finishes_on_the_first_step() {
    // 0.1 cm is 0.0053 revolutions, inside the 0.01 tolerance: no motor command.
    let mut intent = Intent::new(straight(0.1, FORWARD, 60), START_MS);
    assert_eq!(step(&mut intent, START_MS, None, None), IntentAction::Finished);

    let telemetry = completed(intent.outcome());
    assert_distance_telemetry(telemetry, (0.0, 0.0), (0, 0), (0.0053, 0.0053), (None, None), 0);
}

#[test]
fn cancelling_a_distance_drive_reports_its_progress() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut intent, 1_020, enc(100, 100, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    assert_eq!(
        step(&mut intent, 1_040, enc(600, 600, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );

    assert_distance_telemetry(
        intent.cancellation_telemetry(2_500),
        (2.6302, 2.6302),
        (500, 500),
        (5.2604, 5.2604),
        (Some(0.0), Some(0.0)),
        1_500,
    );
}

// ── Encoder deltas, freshness, timeouts and anomalies ────────────────────────

#[test]
fn a_wrapping_counter_delta_is_counted() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut intent, 1_020, enc(65_500, 65_500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    // 65 500 → 100 wraps the 16-bit counter: the delta is 136 counts (0.7154 rev).
    assert_eq!(
        step(&mut intent, 1_040, enc(100, 100, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );

    assert_distance_telemetry(
        intent.cancellation_telemetry(1_040),
        (0.7154, 0.7154),
        (136, 136),
        (5.2604, 5.2604),
        (Some(0.0), Some(0.0)),
        40,
    );
}

#[test]
fn a_stale_sample_does_not_command_the_tracks() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut intent, 1_020, enc(100, 100, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    assert_eq!(
        step(&mut intent, 1_040, enc(200, 200, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );

    // The same timestamp as the last processed sample is ignored: no motor
    // command this tick, and no additional progress.
    assert_eq!(
        step(&mut intent, 1_060, enc(200, 200, 1_040), yaw(0.0, 1_060)),
        IntentAction::WaitUntil { deadline_ms: 1_080 }
    );

    assert_distance_telemetry(
        intent.cancellation_telemetry(1_060),
        (0.5260, 0.5260),
        (100, 100),
        (5.2604, 5.2604),
        (Some(0.0), Some(0.0)),
        60,
    );
}

#[test]
fn encoder_timeout_fails_after_three_hundred_milliseconds() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut intent, 1_020, enc(100, 100, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    assert_eq!(
        step(&mut intent, 1_040, enc(200, 200, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );

    // The last fresh sample was seen at 1 040; 300 ms later is 1 340.
    let mut now_ms = 1_060;
    while now_ms <= 1_320 {
        assert_eq!(
            step(&mut intent, now_ms, enc(200, 200, 1_040), None),
            IntentAction::WaitUntil {
                deadline_ms: now_ms + 20
            }
        );
        now_ms += 20;
    }

    assert_eq!(
        step(&mut intent, 1_340, enc(200, 200, 1_040), None),
        IntentAction::Finished
    );

    let (fault, telemetry) = failed(intent.outcome());
    assert_eq!(fault, DriveFault::EncoderTimeout);
    assert_eq!(fault.label(), "EncoderTimeout");
    assert_distance_telemetry(
        telemetry,
        (0.5260, 0.5260),
        (100, 100),
        (5.2604, 5.2604),
        (Some(0.0), Some(0.0)),
        340,
    );
}

#[test]
fn a_stalled_encoder_fails_after_the_stall_timeout() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });

    // The first fresh sample sets the baseline; every later sample is a fresh
    // timestamp with unchanged counts, so the deltas are all zero.
    assert_eq!(
        step(&mut intent, 1_020, enc(100, 100, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    // The stall window starts at the intent start: 1 500 ms later is 2 500.
    let mut now_ms = 1_040;
    while now_ms <= 2_480 {
        assert_eq!(
            step(&mut intent, now_ms, enc(100, 100, now_ms), None),
            IntentAction::WaitUntil {
                deadline_ms: now_ms + 20
            }
        );
        now_ms += 20;
    }

    assert_eq!(
        step(&mut intent, 2_500, enc(100, 100, 2_500), None),
        IntentAction::Finished
    );

    let (fault, telemetry) = failed(intent.outcome());
    assert_eq!(fault, DriveFault::Stall);
    assert_eq!(fault.label(), "StallTimeout");
    assert_distance_telemetry(
        telemetry,
        (0.0, 0.0),
        (0, 0),
        (5.2604, 5.2604),
        (Some(0.0), Some(0.0)),
        1_500,
    );
}

#[test]
fn an_asymmetric_start_within_the_grace_is_not_a_fault() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut intent, 1_020, enc(100, 100, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    // The right track breaks away a sample before the left. Inside the startup
    // grace this is progress, not an Encoder Anomaly.
    assert_eq!(
        step(&mut intent, 1_040, enc(100, 200, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );

    // Both tracks have now moved. The accepted sample kept the right track's
    // 100 counts.
    assert_eq!(
        step(&mut intent, 1_060, enc(200, 260, 1_060), yaw(0.0, 1_060)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );
    assert_distance_telemetry(
        intent.cancellation_telemetry(1_060),
        (0.5260, 0.8417),
        (100, 160),
        (5.2604, 5.2604),
        (Some(0.0), Some(0.0)),
        60,
    );
}

#[test]
fn a_single_motor_zero_after_both_tracks_started_is_accepted_as_progress() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut intent, 1_020, enc(100, 100, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    // Both tracks move once, closing the startup grace.
    assert_eq!(
        step(&mut intent, 1_040, enc(200, 200, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );

    // A single zero delta on one track is normal quantisation at low rolling
    // speed: accept the sample and accumulate the moving track's counts.
    assert_eq!(
        step(&mut intent, 1_060, enc(200, 300, 1_060), yaw(0.0, 1_060)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );
    assert_eq!(
        step(&mut intent, 1_080, enc(300, 300, 1_080), yaw(0.0, 1_080)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );

    assert_eq!(intent.outcome(), None);
    assert_distance_telemetry(
        intent.cancellation_telemetry(1_080),
        (1.0521, 1.0521),
        (200, 200),
        (5.2604, 5.2604),
        (Some(0.0), Some(0.0)),
        80,
    );
}

#[test]
fn a_sustained_single_motor_zero_faults_after_the_window() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut intent, 1_020, enc(100, 100, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    // Both tracks move once, closing the startup grace.
    assert_eq!(
        step(&mut intent, 1_040, enc(200, 200, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );

    // The left track stands still from 1 060 while the right advances 10 counts
    // every sample. The moving samples through 1 240 are accepted as progress.
    let mut now_ms = 1_060;
    let mut right = 200_u16;
    while now_ms < 1_260 {
        right += 10;
        assert_eq!(
            step(&mut intent, now_ms, enc(200, right, now_ms), yaw(0.0, now_ms)),
            IntentAction::SetTracks { left: 60, right: 60 }
        );
        now_ms += 20;
    }

    // At 1 260 the zero stamp held for 200 ms: the sustained window faults
    // before the sample is accumulated.
    right += 10;
    assert_eq!(
        step(&mut intent, 1_260, enc(200, right, 1_260), None),
        IntentAction::Finished
    );

    let (fault, telemetry) = failed(intent.outcome());
    assert_eq!(fault, DriveFault::EncoderAnomaly);
    assert_eq!(fault.label(), "EncoderAnomaly");
    assert_distance_telemetry(
        telemetry,
        (0.5260, 1.0521),
        (100, 200),
        (5.2604, 5.2604),
        (Some(0.0), Some(0.0)),
        260,
    );
}

#[test]
fn a_both_zero_sample_does_not_reset_the_still_window() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut intent, 1_020, enc(100, 100, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    assert_eq!(
        step(&mut intent, 1_040, enc(200, 200, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );

    // The left track stops at 1 060; the right advances once, then a both-zero
    // sample arrives at 1 080. That sample must not clear the left still stamp.
    assert_eq!(
        step(&mut intent, 1_060, enc(200, 210, 1_060), yaw(0.0, 1_060)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );
    assert_eq!(
        step(&mut intent, 1_080, enc(200, 210, 1_080), yaw(0.0, 1_080)),
        IntentAction::WaitUntil { deadline_ms: 1_100 }
    );

    let mut now_ms = 1_100;
    let mut right = 210_u16;
    while now_ms < 1_260 {
        right += 10;
        assert_eq!(
            step(&mut intent, now_ms, enc(200, right, now_ms), yaw(0.0, now_ms)),
            IntentAction::SetTracks { left: 60, right: 60 }
        );
        now_ms += 20;
    }

    // 200 ms after the first zero at 1 060, not 200 ms after the both-zero
    // sample at 1 080: the window was not reset.
    right += 10;
    assert_eq!(
        step(&mut intent, 1_260, enc(200, right, 1_260), None),
        IntentAction::Finished
    );

    let (fault, telemetry) = failed(intent.outcome());
    assert_eq!(fault, DriveFault::EncoderAnomaly);
    assert_distance_telemetry(
        telemetry,
        (0.5260, 0.9995),
        (100, 190),
        (5.2604, 5.2604),
        (Some(0.0), Some(0.0)),
        260,
    );
}

#[test]
fn a_duplicate_or_missing_sample_does_not_advance_the_still_window() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut intent, 1_020, enc(100, 100, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    assert_eq!(
        step(&mut intent, 1_040, enc(200, 200, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );

    // The left track stops at 1 060; the right advances once.
    assert_eq!(
        step(&mut intent, 1_060, enc(200, 300, 1_060), yaw(0.0, 1_060)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );

    // Duplicate sample timestamps and a missing sample do not advance the
    // sample-timestamp window even as the control clock passes 1 260.
    assert_eq!(
        step(&mut intent, 1_080, enc(200, 300, 1_060), yaw(0.0, 1_080)),
        IntentAction::WaitUntil { deadline_ms: 1_100 }
    );
    assert_eq!(
        step(&mut intent, 1_100, enc(200, 300, 1_060), yaw(0.0, 1_100)),
        IntentAction::WaitUntil { deadline_ms: 1_120 }
    );
    assert_eq!(
        step(&mut intent, 1_120, None, yaw(0.0, 1_120)),
        IntentAction::WaitUntil { deadline_ms: 1_140 }
    );
    let mut now_ms = 1_140;
    while now_ms <= 1_280 {
        assert_eq!(
            step(&mut intent, now_ms, enc(200, 300, 1_060), yaw(0.0, now_ms)),
            IntentAction::WaitUntil {
                deadline_ms: now_ms + 20
            }
        );
        now_ms += 20;
    }

    // A new sample timestamp 200 ms after the zero stamp faults promptly.
    assert_eq!(
        step(&mut intent, 1_300, enc(200, 400, 1_260), None),
        IntentAction::Finished
    );

    let (fault, telemetry) = failed(intent.outcome());
    assert_eq!(fault, DriveFault::EncoderAnomaly);
    assert_distance_telemetry(
        telemetry,
        (0.5260, 1.0521),
        (100, 200),
        (5.2604, 5.2604),
        (Some(0.0), Some(0.0)),
        300,
    );
}

#[test]
fn the_catch_up_sample_that_swaps_the_still_track_is_not_a_fault() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut intent, 1_020, enc(100, 100, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    // The right track moves first, the left stands still.
    assert_eq!(
        step(&mut intent, 1_040, enc(100, 200, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );

    // On the catch-up sample the left moves and the right stands still. The
    // grace must still be open: checking the flags after this sample would
    // close it and fault on the swap.
    assert_eq!(
        step(&mut intent, 1_060, enc(200, 200, 1_060), yaw(0.0, 1_060)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );
    assert_eq!(
        step(&mut intent, 1_080, enc(300, 300, 1_080), yaw(0.0, 1_080)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );

    assert_distance_telemetry(
        intent.cancellation_telemetry(1_080),
        (1.0521, 1.0521),
        (200, 200),
        (5.2604, 5.2604),
        (Some(0.0), Some(0.0)),
        80,
    );
}

#[test]
fn one_track_never_starting_faults_after_the_grace() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut intent, 1_020, enc(100, 100, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    // The left track never moves. Every single-zero sample inside the 500 ms
    // grace is accepted and keeps the right track's counts.
    let mut now_ms = 1_040;
    let mut right = 110;
    while now_ms < 1_500 {
        assert_eq!(
            step(&mut intent, now_ms, enc(100, right, now_ms), yaw(0.0, now_ms)),
            IntentAction::SetTracks { left: 60, right: 60 }
        );
        now_ms += 20;
        right += 10;
    }

    // The command was issued at 1 000, so 1 500 is the first sample outside the
    // grace: a dead encoder must still fault.
    assert_eq!(
        step(&mut intent, 1_500, enc(100, right, 1_500), None),
        IntentAction::Finished
    );

    let (fault, telemetry) = failed(intent.outcome());
    assert_eq!(fault, DriveFault::EncoderAnomaly);
    assert_eq!(fault.label(), "EncoderAnomaly");
    assert_distance_telemetry(
        telemetry,
        (0.0, 1.210),
        (0, 230),
        (5.2604, 5.2604),
        (Some(0.0), Some(0.0)),
        500,
    );
}

#[test]
fn a_mid_leg_single_motor_zero_is_accepted_as_progress() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut intent, 1_020, enc(100, 100, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    assert_eq!(
        step(&mut intent, 1_040, enc(110, 110, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );

    // Paired progress for well over the grace.
    let mut now_ms = 1_060;
    let mut counts = 110;
    while now_ms <= 2_000 {
        counts += 10;
        assert_eq!(
            step(&mut intent, now_ms, enc(counts, counts, now_ms), yaw(0.0, now_ms)),
            IntentAction::SetTracks { left: 60, right: 60 }
        );
        now_ms += 20;
    }

    // A single-track zero mid-leg is accepted as progress, then both move again.
    assert_eq!(
        step(&mut intent, 2_020, enc(counts, counts + 10, 2_020), yaw(0.0, 2_020)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );
    assert_eq!(
        step(
            &mut intent,
            2_040,
            enc(counts + 10, counts + 20, 2_040),
            yaw(0.0, 2_040)
        ),
        IntentAction::SetTracks { left: 60, right: 60 }
    );

    assert_eq!(intent.outcome(), None);
    assert_distance_telemetry(
        intent.cancellation_telemetry(2_040),
        (2.6302, 2.6828),
        (500, 510),
        (5.2604, 5.2604),
        (Some(0.0), Some(0.0)),
        1_040,
    );
}

#[test]
fn a_mid_leg_dead_track_faults_before_stall_and_encoder_timeout() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut intent, 1_020, enc(100, 100, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    assert_eq!(
        step(&mut intent, 1_040, enc(110, 110, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );

    let mut now_ms = 1_060;
    let mut counts = 110;
    while now_ms <= 2_000 {
        counts += 10;
        assert_eq!(
            step(&mut intent, now_ms, enc(counts, counts, now_ms), yaw(0.0, now_ms)),
            IntentAction::SetTracks { left: 60, right: 60 }
        );
        now_ms += 20;
    }

    // The left track dies mid-leg while fresh samples keep arriving and the
    // right track keeps moving; the sustained window fails at 2 220 (200 ms),
    // far before the 1 500 ms Stall and with no 300 ms EncoderTimeout.
    let mut now_ms = 2_020;
    let mut right = counts;
    while now_ms < 2_220 {
        right += 10;
        assert_eq!(
            step(&mut intent, now_ms, enc(590, right, now_ms), yaw(0.0, now_ms)),
            IntentAction::SetTracks { left: 60, right: 60 }
        );
        now_ms += 20;
    }

    right += 10;
    assert_eq!(
        step(&mut intent, 2_220, enc(590, right, 2_220), None),
        IntentAction::Finished
    );

    let (fault, telemetry) = failed(intent.outcome());
    assert_eq!(fault, DriveFault::EncoderAnomaly);
    assert_eq!(fault.label(), "EncoderAnomaly");
    assert_distance_telemetry(
        telemetry,
        (2.5776, 3.1036),
        (490, 590),
        (5.2604, 5.2604),
        (Some(0.0), Some(0.0)),
        1_220,
    );
}

#[test]
fn progress_restarts_the_stall_window() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut intent, 1_020, enc(100, 100, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    // Real progress at 1 040 moves the stall window from 1 000 to 1 040, so it
    // now ends at 2 540, not 2 500.
    assert_eq!(
        step(&mut intent, 1_040, enc(200, 200, 1_040), yaw(0.0, 1_040)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );

    let mut now_ms = 1_060;
    while now_ms <= 2_520 {
        assert_eq!(
            step(&mut intent, now_ms, enc(200, 200, now_ms), None),
            IntentAction::WaitUntil {
                deadline_ms: now_ms + 20
            }
        );
        now_ms += 20;
    }

    assert_eq!(
        step(&mut intent, 2_540, enc(200, 200, 2_540), None),
        IntentAction::Finished
    );

    let (fault, _) = failed(intent.outcome());
    assert_eq!(fault, DriveFault::Stall);
}

// ── Arc heading law: geometry, progress target, PI and turn side ──────────────

#[test]
fn an_arc_heading_target_follows_centreline_progress() {
    // 20 cm radius, 50 cm arc, forward-left at 60 %: the nominal inner left ratio
    // is 12.75 / 27.25 = 0.4679, so the initial command is 28 / 60 and the inner
    // track is the slower side. Progress is the centreline mean of both tracks:
    // 10 counts each at 10 counts/cm is 1 cm, so the target yaw is 1 / 20 rad =
    // 2.8648°. Feeding 1.0° short of the target makes the proportional term
    // 0.01 and the 40 ms first fresh-sample integral 0.0002, biasing the inner
    // ratio down by 0.0102: round(60 × (0.4679 − 0.0102)) = 27 while the outer
    // ratio clamps at 1.0 (60).
    let mut intent = Intent::new(curve(20.0, 50.0, TurnDirection::Left, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 28, right: 60 });
    assert_eq!(
        step(&mut intent, 1_020, enc(0, 0, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    assert_eq!(
        step(&mut intent, 1_040, enc(10, 10, 1_040), yaw(1.864789, 1_040)),
        IntentAction::SetTracks { left: 27, right: 60 }
    );
    // Next tick: 2 cm progress, target 5.7296°, error still +1.0°, and the 20 ms
    // integral adds 0.0001 (0.0003 total, bias 0.0103); the command stays 27 / 60.
    assert_eq!(
        step(&mut intent, 1_060, enc(20, 20, 1_060), yaw(4.729578, 1_060)),
        IntentAction::SetTracks { left: 27, right: 60 }
    );
    assert_distance_telemetry(
        intent.cancellation_telemetry(1_060),
        (0.1052, 0.1052),
        (20, 20),
        (1.6767, 3.5836),
        (Some(0.0), Some(4.7296)),
        60,
    );

    #[cfg(feature = "trace")]
    {
        let mut traced = Intent::new(curve(20.0, 50.0, TurnDirection::Left, FORWARD, 60), START_MS);
        let start = traced.step(&Observation {
            now_ms: START_MS,
            encoder: None,
            yaw: yaw(0.0, START_MS),
            body_motion: None,
        });
        assert_eq!(start.action, IntentAction::SetTracks { left: 28, right: 60 });
        let _ = traced.step(&Observation {
            now_ms: 1_020,
            encoder: enc(0, 0, 1_020),
            yaw: yaw(0.0, 1_020),
            body_motion: None,
        });
        let first = traced.step(&Observation {
            now_ms: 1_040,
            encoder: enc(10, 10, 1_040),
            yaw: yaw(1.864789, 1_040),
            body_motion: None,
        });
        let first = first.trace.expect("trace feature on");
        assert_close(first.target_yaw_deg.expect("a target"), 2.8648);
        assert_close(first.heading_error_deg.expect("an error"), 1.0);
        assert_close(first.arc_curvature_bias.expect("an arc bias"), 0.0102);
        assert_close(first.arc_integral_bias.expect("an arc integral"), 0.0002);
        assert_close(first.yaw_rate_deg_per_ms.expect("a fed yaw rate"), 0.046620);
    }
}

#[test]
fn the_arc_turn_side_sets_the_heading_sign_and_inner_track() {
    // 10 cm radius, 50 cm arc at 60 %: the nominal inner ratio is 2.75 / 17.25 =
    // 0.1594, so 10 / 60 forward-left (left inner) and 60 / 10 forward-right
    // (right inner). 100 counts each at 10 counts/cm is 10 cm progress, a target
    // delta of 10 / 10 rad = 57.2958°. Turn Side is the inner-track side in both
    // travel directions: forward-left and reverse-right increase DMP yaw, while
    // forward-right and reverse-left decrease it. A 57.3° error saturates the
    // 0.25 curvature clamp and drives the inner ratio to zero.
    let cases = [
        (TurnDirection::Left, FORWARD, (10_i8, 60_i8), (0_i8, 60_i8)),
        (TurnDirection::Right, FORWARD, (60_i8, 10_i8), (60_i8, 0_i8)),
        (TurnDirection::Left, REVERSE, (-10_i8, -60_i8), (0_i8, -60_i8)),
        (TurnDirection::Right, REVERSE, (-60_i8, -10_i8), (-60_i8, 0_i8)),
    ];
    for (turn, direction, initial, expected) in cases {
        let mut intent = Intent::new(curve(10.0, 50.0, turn, direction, 60), START_MS);
        assert_eq!(
            start(&mut intent, 0.0),
            IntentAction::SetTracks {
                left: initial.0,
                right: initial.1
            }
        );
        assert_eq!(
            step(&mut intent, 1_020, enc(0, 0, 1_020), yaw(0.0, 1_020)),
            IntentAction::WaitUntil { deadline_ms: 1_040 }
        );
        let progressed = intent.step(&Observation {
            now_ms: 1_040,
            encoder: enc(100, 100, 1_040),
            yaw: yaw(0.0, 1_040),
            body_motion: None,
        });
        assert_eq!(
            progressed.action,
            IntentAction::SetTracks {
                left: expected.0,
                right: expected.1
            }
        );
        #[cfg(feature = "trace")]
        {
            let trace = progressed.trace.expect("trace feature on");
            let expected_target = match (direction, turn) {
                (FORWARD, TurnDirection::Left) | (REVERSE, TurnDirection::Right) => 57.2958,
                _ => -57.2958,
            };
            assert_close(trace.target_yaw_deg.expect("an arc target"), expected_target);
            assert_close(trace.heading_error_deg.expect("an arc error"), 57.2958);
        }
    }
}

#[test]
fn a_reverse_arc_uses_the_reverse_distance_scale() {
    // Reverse is 20 counts/cm while Forward is 10. Both tracks in the reverse arc
    // share the Reverse scale, so 100 counts on each is 0.2630 rev (5 cm), not
    // the forward 0.5260 rev (10 cm). The reverse-left heading target is the
    // clockwise 5 / 10 rad = 28.6479° (negative in the DMP yaw sense), and the
    // inner left command is zero while the outer right drives backwards.
    let mut reverse = Intent::new(
        curve_with_scale(10.0, 50.0, TurnDirection::Left, REVERSE, 60, directional_scale()),
        START_MS,
    );
    assert_eq!(
        start(&mut reverse, 0.0),
        IntentAction::SetTracks { left: -10, right: -60 }
    );
    assert_eq!(
        step(&mut reverse, 1_020, enc(0, 0, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    let progressed = reverse.step(&Observation {
        now_ms: 1_040,
        encoder: enc(100, 100, 1_040),
        yaw: yaw(0.0, 1_040),
        body_motion: None,
    });
    assert_eq!(progressed.action, IntentAction::SetTracks { left: 0, right: -60 });
    assert_distance_telemetry(
        reverse.cancellation_telemetry(1_040),
        (0.2630, 0.2630),
        (100, 100),
        (0.7233, 4.5371),
        (Some(0.0), Some(0.0)),
        40,
    );
    #[cfg(feature = "trace")]
    {
        let trace = progressed.trace.expect("trace feature on");
        assert_close(trace.target_yaw_deg.expect("an arc target"), -28.6479);
        assert_close(trace.heading_error_deg.expect("an arc error"), 28.6479);
    }
}

#[test]
fn the_arc_heading_loop_applies_proportional_integral_bias() {
    // 20 cm radius, 50 cm arc, forward-left at 60 %: nominal inner ratio 0.4679.
    // Each 20 ms tick advances 1 cm (10 counts each track) so the target yaw
    // grows 2.8648°; feeding 20° short of it holds an error of +20°. The first
    // fresh sample is 40 ms after the reference, so the integral starts at
    // 0.004 and adds 0.002 per 20 ms tick: the bias is 0.204, 0.206, 0.208,
    // 0.210, 0.212. The inner command is round(60 × (0.4679 − bias)) and drops
    // from 16 to 15 on the fourth tick as the integral accumulates.
    let mut intent = Intent::new(curve(20.0, 50.0, TurnDirection::Left, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 28, right: 60 });
    assert_eq!(
        step(&mut intent, 1_020, enc(0, 0, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    let table = [
        (1_040_u64, 10_u16, -17.135211_f32, 16_i8),
        (1_060, 20, -14.270422, 16),
        (1_080, 30, -11.405633, 16),
        (1_100, 40, -8.540844, 15),
        (1_120, 50, -5.676055, 15),
    ];
    for (now_ms, counts, yaw_deg, expected_left) in table {
        assert_eq!(
            step(&mut intent, now_ms, enc(counts, counts, now_ms), yaw(yaw_deg, now_ms)),
            IntentAction::SetTracks {
                left: expected_left,
                right: 60
            }
        );
    }
}

#[test]
fn the_arc_heading_loop_clamps_the_bias_and_stops_winding_up() {
    // 20 cm radius, 50 cm arc, forward-left at 60 %: a +60° error saturates the
    // +0.25 clamp and the integrator does not advance behind it (integral stays
    // zero), so the inner ratio is 0.4679 − 0.25 = 0.2179 → 13 while the outer
    // clamps at 1.0 → 60. Flipping to a −60° error releases the clamp promptly:
    // the inner ratio rises to (0.4679 + 0.25) = 0.7179 → 43 while the outer
    // keeps its nominal ratio 1.0 → 60, with the integral still zero rather
    // than wound up behind the positive clamp.
    let mut intent = Intent::new(curve(20.0, 50.0, TurnDirection::Left, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 28, right: 60 });
    assert_eq!(
        step(&mut intent, 1_020, enc(0, 0, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    let high = intent.step(&Observation {
        now_ms: 1_040,
        encoder: enc(10, 10, 1_040),
        yaw: yaw(-57.135211, 1_040),
        body_motion: None,
    });
    assert_eq!(high.action, IntentAction::SetTracks { left: 13, right: 60 });
    let low = intent.step(&Observation {
        now_ms: 1_060,
        encoder: enc(20, 20, 1_060),
        yaw: yaw(65.729578, 1_060),
        body_motion: None,
    });
    assert_eq!(low.action, IntentAction::SetTracks { left: 43, right: 60 });
    #[cfg(feature = "trace")]
    {
        let high = high.trace.expect("trace feature on");
        assert_close(high.arc_curvature_bias.expect("an arc bias"), 0.25);
        assert_close(high.arc_integral_bias.expect("an arc integral"), 0.0);
        let low = low.trace.expect("trace feature on");
        assert_close(low.arc_curvature_bias.expect("an arc bias"), -0.25);
        assert_close(low.arc_integral_bias.expect("an arc integral"), 0.0);
    }
}

#[test]
fn a_large_negative_arc_bias_cannot_invert_the_turn_at_radius_70_cm() {
    // 70 cm radius, 100 cm arc at 60 %: the nominal inner/outer ratio is
    // 62.75 / 77.25 = 0.8123. A 60° error ahead of the target drives the PI bias
    // to the −0.25 clamp. The outer track keeps its nominal ratio (1.0 → 60)
    // and the effective inner ratio is clamped to the outer ratio, so the inner
    // track can never outrun the outer: 60 / 60 forward-left and forward-right
    // and −60 / −60 reverse-left and reverse-right. The old symmetric bias
    // moved the outer ratio down to 0.75 and the inner up to 1.0, reversing the
    // commanded arc direction.
    let cases = [
        (TurnDirection::Left, FORWARD, 1.0_f32, (49_i8, 60_i8)),
        (TurnDirection::Right, FORWARD, -1.0, (60, 49)),
        (TurnDirection::Left, REVERSE, -1.0, (-49, -60)),
        (TurnDirection::Right, REVERSE, 1.0, (-60, -49)),
    ];
    for (turn, direction, turn_sign, initial) in cases {
        let mut intent = Intent::new(curve(70.0, 100.0, turn, direction, 60), START_MS);
        assert_eq!(
            start(&mut intent, 0.0),
            IntentAction::SetTracks {
                left: initial.0,
                right: initial.1
            }
        );
        assert_eq!(
            step(&mut intent, 1_020, enc(0, 0, 1_020), yaw(0.0, 1_020)),
            IntentAction::WaitUntil { deadline_ms: 1_040 }
        );
        // 10 cm of centreline progress gives a 10 / 70 rad = 8.1854° target;
        // feeding the yaw 60° further in the commanded direction makes the
        // heading error −60° and saturates the negative bias clamp.
        let target_deg = 8.185_357 * turn_sign;
        let progressed = intent.step(&Observation {
            now_ms: 1_040,
            encoder: enc(100, 100, 1_040),
            yaw: yaw(target_deg + 60.0 * turn_sign, 1_040),
            body_motion: None,
        });
        let expected = if direction == FORWARD {
            IntentAction::SetTracks { left: 60, right: 60 }
        } else {
            IntentAction::SetTracks { left: -60, right: -60 }
        };
        assert_eq!(progressed.action, expected);
        let IntentAction::SetTracks { left, right } = progressed.action else {
            panic!("an in-flight arc must command tracks");
        };
        let (inner, outer) = if turn == TurnDirection::Left {
            (left, right)
        } else {
            (right, left)
        };
        assert!(inner.unsigned_abs() <= outer.unsigned_abs());
        if direction == FORWARD {
            assert!(inner >= 0 && outer > 0);
        } else {
            assert!(inner <= 0 && outer < 0);
        }
        #[cfg(feature = "trace")]
        {
            let trace = progressed.trace.expect("trace feature on");
            assert_close(trace.arc_curvature_bias.expect("an arc bias"), -0.25);
        }
    }
}

#[test]
fn arc_heading_progress_wraps_across_the_seam() {
    // 100 cm radius, 100 cm arc, forward-left from 175°: the inner ratio is
    // 92.75 / 107.25 = 0.8648 so the initial command is 52 / 60. 100 counts each
    // at 10 counts/cm is 10 cm progress and a 0.1 rad = 5.7296° heading delta:
    // the target crosses the seam to −179.2704° and the +1.7296° error (fed at
    // 179.0°) biases the inner ratio to 0.8648 − (0.0173 + 0.00035) = 0.8472 →
    // 51. A second 10 cm tick target is −173.5408°; the −179.0° yaw is +5.4592°
    // behind, and the integral has grown to 0.00089, biasing the inner to 49.
    // The synthetic 10 cm per 20 ms progress predicts a 40 cm (80 ms default)
    // Predicted Rest, so after 20 cm the 100 cm arc still has a remaining
    // predicted rest well outside the handoff margin and stays in flight.
    let mut intent = Intent::new(curve(100.0, 100.0, TurnDirection::Left, FORWARD, 60), START_MS);
    assert_eq!(
        start(&mut intent, 175.0),
        IntentAction::SetTracks { left: 52, right: 60 }
    );
    assert_eq!(
        step(&mut intent, 1_020, enc(0, 0, 1_020), yaw(175.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    assert_eq!(
        step(&mut intent, 1_040, enc(100, 100, 1_040), yaw(179.0, 1_040)),
        IntentAction::SetTracks { left: 51, right: 60 }
    );
    let second = intent.step(&Observation {
        now_ms: 1_060,
        encoder: enc(200, 200, 1_060),
        yaw: yaw(-179.0, 1_060),
        body_motion: None,
    });
    assert_eq!(second.action, IntentAction::SetTracks { left: 49, right: 60 });
    assert_distance_telemetry(
        intent.cancellation_telemetry(1_060),
        (1.0521, 1.0521),
        (200, 200),
        (4.8790, 5.6418),
        (Some(175.0), Some(-179.0)),
        60,
    );
    #[cfg(feature = "trace")]
    {
        let trace = second.trace.expect("trace feature on");
        assert_close(trace.target_yaw_deg.expect("an arc target"), -173.5408);
        assert_close(trace.heading_error_deg.expect("an arc error"), 5.4592);
        assert_close(trace.arc_curvature_bias.expect("an arc bias"), 0.05548);
        assert_close(trace.arc_integral_bias.expect("an arc integral"), 0.00089);
    }
}

// ── Straight-line IMU heading hold ──────────────────────────────────────────

#[test]
fn the_heading_correction_holds_the_calibration_floor_at_base_speed() {
    // A sustained 3° at the 50 % base winds the controller into the speed-scaled
    // 7.5 clamp: round(50 + 7.5) = 58 and round(50 − 7.5) = 43. The slower track
    // is raised to the 50 % floor and the outer track rises by the same 7-unit
    // shortfall, keeping the 15-unit differential: 65 / 50.
    let mut intent = Intent::new(straight_with_floor(100.0, FORWARD, 50, 50), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 50, right: 50 });
    assert_eq!(
        step(&mut intent, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    assert_eq!(
        hold_heading(&mut intent, 1_040, 80, 3.0, 999),
        IntentAction::SetTracks { left: 65, right: 50 }
    );
}

#[test]
fn the_heading_correction_holds_the_calibration_floor_above_base_speed() {
    // A sustained 3° at 55 % winds the controller into the 8-unit clamp:
    // min(8, 0.15 × 55) = 8 gives 63 / 47; the 8-unit shortfall to the 50 %
    // floor plus the 5-point stall margin (55 %, capped at the 55 % command)
    // raises both to 71 / 55.
    let mut intent = Intent::new(straight_with_floor(100.0, FORWARD, 55, 50), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 55, right: 55 });
    assert_eq!(
        step(&mut intent, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    assert_eq!(
        hold_heading(&mut intent, 1_040, 80, 3.0, 999),
        IntentAction::SetTracks { left: 71, right: 55 }
    );
}

#[test]
fn the_heading_correction_holds_the_stall_margin_above_the_calibration_floor() {
    // A sustained 3° at a 40 % base with a 30 % floor (like the captured motor
    // curve) winds into min(8, 0.15 × 40) = 6: 46 / 34. The 35 % floor (floor +
    // 5-point stall margin) raises the slower track and outer track by the
    // 1-unit shortfall to 47 / 35, keeping the track above the breakaway
    // threshold while the other moves.
    let mut intent = Intent::new(straight_with_floor(100.0, FORWARD, 40, 30), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 40, right: 40 });
    assert_eq!(
        step(&mut intent, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    assert_eq!(
        hold_heading(&mut intent, 1_040, 80, 3.0, 999),
        IntentAction::SetTracks { left: 47, right: 35 }
    );
}

#[test]
fn the_heading_correction_does_not_lift_a_base_below_the_floor() {
    // A sustained 5° at a 40 % base with a 50 % floor converges to the 6-unit
    // clamp, giving 46 / 34. The effective floor is min(40, 50) = 40, so the
    // 6-unit shortfall raises both to 52 / 40 rather than lifting both to the
    // 50 % floor.
    let mut intent = Intent::new(straight_with_floor(100.0, FORWARD, 40, 50), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 40, right: 40 });
    assert_eq!(
        step(&mut intent, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    assert_eq!(
        hold_heading(&mut intent, 1_040, 80, 5.0, 999),
        IntentAction::SetTracks { left: 52, right: 40 }
    );
}

#[test]
fn the_heading_correction_does_not_lift_a_sub_floor_approach_ramp() {
    // Base 40 % below the 50 % floor; the 20 cm target leaves 38 counts
    // (0.1999 rev) after the first encoder sample, so the ramp speed is the
    // 15 % low rolling approach speed rather than the floor. A first 3° heading
    // error gives the rate-limited 0.8 correction: round(15 + 0.8) = 16 and
    // round(15 − 0.8) = 14. The floor is capped by the current pre-correction
    // ramp speed (15), so the 1-unit shortfall raises both to 17 / 15 rather
    // than lifting the drive back to the 40 % base or 50 % floor.
    let mut intent = Intent::new(straight_with_floor(20.0, FORWARD, 40, 50), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 40, right: 40 });
    assert_eq!(
        step(&mut intent, 1_020, enc(0, 0, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    assert_eq!(
        step(&mut intent, 1_040, enc(162, 162, 1_040), yaw(3.0, 1_040)),
        IntentAction::SetTracks { left: 17, right: 15 }
    );
}

#[test]
fn the_heading_correction_has_no_floor_without_a_loaded_curve() {
    // With no curve loaded (floor 0) a sustained 3° at 50 % winds P and the
    // integral into the 7.5 speed-scaled clamp: round(50 + 7.5) = 58 and
    // round(50 − 7.5) = 43.
    let mut intent = Intent::new(straight(100.0, FORWARD, 50), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 50, right: 50 });
    assert_eq!(
        step(&mut intent, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    assert_eq!(
        hold_heading(&mut intent, 1_040, 80, 3.0, 999),
        IntentAction::SetTracks { left: 58, right: 43 }
    );
}

#[test]
fn the_heading_correction_holds_the_calibration_floor_in_reverse() {
    // The reverse mirror: a sustained 3° at −50 % winds into the 7.5 clamp,
    // round(−50 + 7.5) = −43 and round(−50 − 7.5) = −58, raised by the 7-unit
    // shortfall to −50 / −65 with the same 15-unit differential.
    let mut intent = Intent::new(straight_with_floor(100.0, REVERSE, 50, 50), START_MS);
    assert_eq!(
        start(&mut intent, 0.0),
        IntentAction::SetTracks { left: -50, right: -50 }
    );
    assert_eq!(
        step(&mut intent, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    assert_eq!(
        hold_heading(&mut intent, 1_040, 80, 3.0, 999),
        IntentAction::SetTracks { left: -50, right: -65 }
    );
}

#[test]
fn a_straight_drive_holds_the_captured_heading() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    // The first observation carries the reference heading of 10°.
    assert_eq!(
        start(&mut intent, 10.0),
        IntentAction::SetTracks { left: 60, right: 60 }
    );
    assert_eq!(
        step(&mut intent, 1_020, enc(500, 500, 1_020), yaw(10.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    // A sustained 5° off the captured 10° converges through the filter and rate
    // limit to the 8 speed-unit clamp: 68 / 52.
    assert_eq!(
        hold_heading(&mut intent, 1_040, 80, 15.0, 999),
        IntentAction::SetTracks { left: 68, right: 52 }
    );
}

#[test]
fn heading_error_wraps_across_the_seam() {
    // 179° → −179° is +2° off the reference, not −358°. A sustained +2° across
    // the seam builds P and the integral to a +7.4 correction: 67 / 53, while
    // the unmirrored seam would command the opposite sign.
    let mut plus = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut plus, 179.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut plus, 1_020, enc(500, 500, 1_020), yaw(179.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    assert_eq!(
        hold_heading(&mut plus, 1_040, 80, -179.0, 999),
        IntentAction::SetTracks { left: 67, right: 53 }
    );

    // −179° → +179° is −2°, the mirrored correction.
    let mut minus = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(
        start(&mut minus, -179.0),
        IntentAction::SetTracks { left: 60, right: 60 }
    );
    assert_eq!(
        step(&mut minus, 1_020, enc(500, 500, 1_020), yaw(-179.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    assert_eq!(
        hold_heading(&mut minus, 1_040, 80, 179.0, 999),
        IntentAction::SetTracks { left: 53, right: 67 }
    );
}

#[test]
fn the_heading_correction_clamps_with_the_current_speed() {
    // A sustained 5° at 60 % converges to min(2 × 5, min(60 × 0.15, 8)) = 8 → 68 / 52.
    let mut fast = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut fast, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut fast, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    assert_eq!(
        hold_heading(&mut fast, 1_040, 80, 5.0, 999),
        IntentAction::SetTracks { left: 68, right: 52 }
    );

    // A sustained 5° at 40 %: the clamp scales down to 6 → 46 / 34.
    let mut slow = Intent::new(straight(100.0, FORWARD, 40), START_MS);
    assert_eq!(start(&mut slow, 0.0), IntentAction::SetTracks { left: 40, right: 40 });
    assert_eq!(
        step(&mut slow, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    assert_eq!(
        hold_heading(&mut slow, 1_040, 80, 5.0, 999),
        IntentAction::SetTracks { left: 46, right: 34 }
    );

    // A sustained 5° at 90 %: the clamp is the absolute maximum of 8 → 98 / 82.
    let mut full = Intent::new(straight(100.0, FORWARD, 90), START_MS);
    assert_eq!(start(&mut full, 0.0), IntentAction::SetTracks { left: 90, right: 90 });
    assert_eq!(
        step(&mut full, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    assert_eq!(
        hold_heading(&mut full, 1_040, 80, 5.0, 999),
        IntentAction::SetTracks { left: 98, right: 82 }
    );
}

#[test]
fn a_reverse_straight_drive_keeps_the_heading_sign() {
    let mut intent = Intent::new(straight(100.0, REVERSE, 60), START_MS);
    assert_eq!(
        start(&mut intent, 0.0),
        IntentAction::SetTracks { left: -60, right: -60 }
    );
    assert_eq!(
        step(&mut intent, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    // The same sustained +5° error as the forward case, added to the negative
    // base: round(−60 + 8) = −52 and round(−60 − 8) = −68.
    assert_eq!(
        hold_heading(&mut intent, 1_040, 80, 5.0, 999),
        IntentAction::SetTracks { left: -52, right: -68 }
    );
}

#[test]
fn noisy_yaw_does_not_command_differential_chatter() {
    // Raw DMP yaw noise of ±0.16° per sample plus a 0.6° burst over 100 ms stays
    // inside the low-pass and deadband, so the tracks stay equal.
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut intent, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    let mut counts = 999_u16;
    for tick in 0..300_u32 {
        counts = counts.wrapping_add(1);
        let now_ms = 1_040 + 20 * u64::from(tick);
        let yaw_deg = if (20..25).contains(&tick) {
            0.6
        } else if tick % 2 == 0 {
            0.16
        } else {
            -0.16
        };
        assert_eq!(
            step(&mut intent, now_ms, enc(counts, counts, now_ms), yaw(yaw_deg, now_ms)),
            IntentAction::SetTracks { left: 60, right: 60 }
        );
    }
}

#[test]
fn the_heading_correction_rate_limits_its_change() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut intent, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    // A 5° step does not jump straight to the 8-unit clamp: the first two 20 ms
    // ticks move the correction by at most 0.8 and then 0.4 speed units, so both
    // show only a 1-unit differential instead of 68 / 52.
    assert_eq!(
        step(&mut intent, 1_040, enc(1_000, 1_000, 1_040), yaw(5.0, 1_040)),
        IntentAction::SetTracks { left: 61, right: 59 }
    );
    assert_eq!(
        step(&mut intent, 1_060, enc(1_001, 1_001, 1_060), yaw(5.0, 1_060)),
        IntentAction::SetTracks { left: 61, right: 59 }
    );

    // Holding the same sustained error still converges to the full clamp.
    assert_eq!(
        hold_heading(&mut intent, 1_080, 28, 5.0, 1_001),
        IntentAction::SetTracks { left: 68, right: 52 }
    );
}

#[test]
fn the_straight_heading_deadband_ignores_small_offsets_and_holds_the_integral_correction() {
    // A sustained 0.15° offset stays below the 0.2° deadband entry threshold, so
    // it never commands a differential and the integrator never runs.
    let mut small = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut small, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut small, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    assert_eq!(
        hold_heading(&mut small, 1_040, 80, 0.15, 999),
        IntentAction::SetTracks { left: 60, right: 60 }
    );

    // A large sustained error activates the correction and builds the integral;
    // when the filtered error then falls below the 0.1° exit threshold the P,
    // derivative and integrator inputs are gated off but the held integral still
    // applies, so the loop keeps its ~1 speed-unit differential (61 / 59)
    // instead of returning to neutral. It then holds that value without a limit
    // cycle.
    let mut large = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut large, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut large, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    assert_eq!(
        hold_heading(&mut large, 1_040, 30, 5.0, 999),
        IntentAction::SetTracks { left: 68, right: 52 }
    );
    assert_eq!(
        hold_heading(&mut large, 1_640, 80, 0.05, 1_029),
        IntentAction::SetTracks { left: 61, right: 59 }
    );
    assert_eq!(
        hold_heading(&mut large, 3_240, 80, 0.05, 1_109),
        IntentAction::SetTracks { left: 61, right: 59 }
    );
}

#[test]
fn the_straight_heading_damping_opposes_the_error_rate() {
    // Two drives build the same +2° filtered error for 10 ticks; then the first
    // holds 2.0° while the second returns at 0.1° per 20 ms sample. The filtered
    // yaw rate is negative for the returning drive, so derivative damping lowers
    // its correction: at 1 320 the holding drive commands 64 / 56 and the
    // returning drive 62 / 58.
    let mut holding = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    let mut returning = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    for intent in [&mut holding, &mut returning] {
        assert_eq!(start(intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
        assert_eq!(
            step(intent, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
            IntentAction::WaitUntil { deadline_ms: 1_040 }
        );
    }

    let mut holding_action = IntentAction::Finished;
    let mut returning_action = IntentAction::Finished;
    for tick in 0..=14_u32 {
        let now_ms = 1_040 + 20 * u64::from(tick);
        let counts = 1_000 + u16::try_from(tick).unwrap_or(u16::MAX);
        let returning_yaw = if tick < 10 {
            2.0
        } else {
            2.0 - 0.1 * f32::from(u8::try_from(tick - 9).unwrap_or(u8::MAX))
        };
        holding_action = step(&mut holding, now_ms, enc(counts, counts, now_ms), yaw(2.0, now_ms));
        returning_action = step(
            &mut returning,
            now_ms,
            enc(counts, counts, now_ms),
            yaw(returning_yaw, now_ms),
        );
    }
    assert_eq!(holding_action, IntentAction::SetTracks { left: 64, right: 56 });
    assert_eq!(returning_action, IntentAction::SetTracks { left: 62, right: 58 });
}

#[test]
fn the_straight_heading_damping_keeps_the_reverse_sign() {
    // The reverse mirror of the damping example: at 1 320 the returning +2°
    // error at −2° per 10 ticks (0.1° per 20 ms sample) has a +2.32 speed-unit
    // correction on the negative base, so the tracks are −58 / −62.
    let mut intent = Intent::new(straight(100.0, REVERSE, 60), START_MS);
    assert_eq!(
        start(&mut intent, 0.0),
        IntentAction::SetTracks { left: -60, right: -60 }
    );
    assert_eq!(
        step(&mut intent, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    let mut action = IntentAction::Finished;
    for tick in 0..=14_u32 {
        let now_ms = 1_040 + 20 * u64::from(tick);
        let counts = 1_000 + u16::try_from(tick).unwrap_or(u16::MAX);
        let yaw_deg = if tick < 10 {
            2.0
        } else {
            2.0 - 0.1 * f32::from(u8::try_from(tick - 9).unwrap_or(u8::MAX))
        };
        action = step(&mut intent, now_ms, enc(counts, counts, now_ms), yaw(yaw_deg, now_ms));
    }
    assert_eq!(action, IntentAction::SetTracks { left: -58, right: -62 });
}

#[test]
fn duplicate_yaw_samples_do_not_advance_the_heading_loop() {
    // A sustained +5° error saturates the correction at 8. Then 10 control ticks
    // carry fresh encoders but a stale duplicate yaw timestamp with a -5° value.
    // The filter, integrator, rate estimator and damping do not advance, so the
    // commanded tracks stay 68 / 52.
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut intent, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    let mut last = IntentAction::Finished;
    for tick in 0..30_u32 {
        let now_ms = 1_040 + 20 * u64::from(tick);
        let counts = 1_000 + u16::try_from(tick).unwrap_or(u16::MAX);
        last = step(&mut intent, now_ms, enc(counts, counts, now_ms), yaw(5.0, now_ms));
    }
    assert_eq!(last, IntentAction::SetTracks { left: 68, right: 52 });
    for tick in 30..40_u32 {
        let now_ms = 1_040 + 20 * u64::from(tick);
        let counts = 1_000 + u16::try_from(tick).unwrap_or(u16::MAX);
        assert_eq!(
            step(&mut intent, now_ms, enc(counts, counts, now_ms), yaw(-5.0, 1_620)),
            IntentAction::SetTracks { left: 68, right: 52 }
        );
    }
}

#[test]
fn a_sustained_bias_converges_with_integral_action() {
    // Heading plant: a drivetrain asymmetry adds +1°/s of heading error while a
    // left/right differential of d units counters 0.25°/s per unit. A
    // proportional-only loop would hold a 1° standing error to keep the 2-unit
    // correction (4-unit differential); with the integral the standing error
    // decays inside the deadband while the integrator keeps the differential.
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    let mut error_deg = 0.0_f32;
    let mut peak_error_deg = 0.0_f32;
    let mut counts = 0_u16;
    let mut tracks = (60_i8, 60_i8);
    let mut last = IntentAction::Finished;

    // 350 control ticks is the 7 s 150 cm leg at this cadence.
    for tick in 0..350_u32 {
        let now_ms = 1_020 + 20 * u64::from(tick);
        error_deg += 0.02 * (1.0 - 0.25 * f32::from(tracks.0 - tracks.1));
        peak_error_deg = peak_error_deg.max(error_deg.abs());
        counts = counts.wrapping_add(1);
        last = step(&mut intent, now_ms, enc(counts, counts, now_ms), yaw(error_deg, now_ms));
        if let IntentAction::SetTracks { left, right } = last {
            tracks = (left, right);
        }
    }

    assert!(
        peak_error_deg > 0.4,
        "the bias should drift the heading before the integral catches it"
    );
    assert!(
        error_deg.abs() < 0.2,
        "the standing heading error should decay inside the deadband"
    );
    assert_eq!(last, IntentAction::SetTracks { left: 62, right: 58 });
}

#[test]
fn the_straight_heading_integral_stops_winding_into_saturation() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });
    assert_eq!(
        step(&mut intent, 1_020, enc(500, 500, 1_020), yaw(0.0, 1_020)),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );

    // A sustained 5° error saturates the 8-unit clamp through the P term alone;
    // the integrator stops accumulating into the clamp instead of winding up
    // behind it. Reversing to −5° therefore releases the clamp promptly: the
    // correction has reached −8 (52 / 68) after 40 ticks, whereas an integral
    // wound up behind the clamp would still hold the tracks near neutral.
    assert_eq!(
        hold_heading(&mut intent, 1_040, 80, 5.0, 999),
        IntentAction::SetTracks { left: 68, right: 52 }
    );
    assert_eq!(
        hold_heading(&mut intent, 2_640, 40, -5.0, 1_079),
        IntentAction::SetTracks { left: 52, right: 68 }
    );
}

#[test]
fn the_straight_heading_loop_starts_clean_at_the_reference_capture() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);

    // Wait out the 50 ms heading-reference bound with no yaw sample.
    assert_eq!(
        step(&mut intent, 1_000, None, None),
        IntentAction::WaitUntil { deadline_ms: 1_010 }
    );
    for (now_ms, deadline_ms) in [(1_010, 1_020), (1_020, 1_030), (1_030, 1_040), (1_040, 1_050)] {
        assert_eq!(
            step(&mut intent, now_ms, None, None),
            IntentAction::WaitUntil { deadline_ms }
        );
    }
    assert_eq!(
        step(&mut intent, 1_050, None, None),
        IntentAction::SetTracks { left: 60, right: 60 }
    );

    // The first yaw sample arrives late and becomes the captured reference; the
    // filter, integral and correction reset to zero there, so the 5° error that
    // follows responds only from the rate-limited fresh state (0.4 then 0.8
    // speed units) and no pre-capture time is accumulated.
    assert_eq!(
        step(&mut intent, 1_070, enc(500, 500, 1_070), yaw(5.0, 1_070)),
        IntentAction::WaitUntil { deadline_ms: 1_090 }
    );
    assert_eq!(
        step(&mut intent, 1_090, enc(1_000, 1_000, 1_090), yaw(5.0, 1_090)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );
    assert_eq!(
        step(&mut intent, 1_110, enc(1_001, 1_001, 1_110), yaw(10.0, 1_110)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );
    assert_eq!(
        step(&mut intent, 1_130, enc(1_002, 1_002, 1_130), yaw(10.0, 1_130)),
        IntentAction::SetTracks { left: 61, right: 59 }
    );
}

#[test]
fn a_drive_without_yaw_runs_open_loop() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);

    // No heading sample: poll every 10 ms, up to the 50 ms bound.
    assert_eq!(
        step(&mut intent, 1_000, None, None),
        IntentAction::WaitUntil { deadline_ms: 1_010 }
    );
    assert_eq!(
        step(&mut intent, 1_010, None, None),
        IntentAction::WaitUntil { deadline_ms: 1_020 }
    );
    assert_eq!(
        step(&mut intent, 1_020, None, None),
        IntentAction::WaitUntil { deadline_ms: 1_030 }
    );
    assert_eq!(
        step(&mut intent, 1_030, None, None),
        IntentAction::WaitUntil { deadline_ms: 1_040 }
    );
    assert_eq!(
        step(&mut intent, 1_040, None, None),
        IntentAction::WaitUntil { deadline_ms: 1_050 }
    );
    assert_eq!(
        step(&mut intent, 1_050, None, None),
        IntentAction::SetTracks { left: 60, right: 60 }
    );

    // Encoder samples without yaw keep the drive running, uncorrected.
    assert_eq!(
        step(&mut intent, 1_070, enc(500, 500, 1_070), None),
        IntentAction::WaitUntil { deadline_ms: 1_090 }
    );
    assert_eq!(
        step(&mut intent, 1_090, enc(1_000, 1_000, 1_090), None),
        IntentAction::SetTracks { left: 60, right: 60 }
    );
    assert_eq!(intent.outcome(), None);
}

#[test]
fn a_yaw_sample_older_than_the_drive_is_not_a_heading_reference() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);

    // A queued sample from before the drive started cannot become the heading
    // reference: the drive keeps waiting for a fresh sample instead of commanding
    // tracks against a stale heading.
    assert_eq!(
        step(&mut intent, START_MS, None, yaw(-25.9, START_MS - 1)),
        IntentAction::WaitUntil {
            deadline_ms: START_MS + 10
        }
    );
    assert_eq!(
        step(&mut intent, START_MS + 10, None, yaw(-25.9, START_MS - 1)),
        IntentAction::WaitUntil {
            deadline_ms: START_MS + 20
        }
    );

    // A fresh sample is captured as the reference and starts the drive.
    assert_eq!(
        step(&mut intent, START_MS + 20, None, yaw(-25.8, START_MS + 20)),
        IntentAction::SetTracks { left: 60, right: 60 }
    );
    assert_distance_telemetry(
        intent.cancellation_telemetry(START_MS + 20),
        (0.0, 0.0),
        (0, 0),
        (5.2604, 5.2604),
        (Some(-25.8), Some(-25.8)),
        20,
    );
}

#[test]
fn cancellation_before_a_heading_sample_reports_no_yaw() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);

    // No yaw sample yet: the drive is still waiting for its heading reference.
    assert_eq!(
        step(&mut intent, START_MS, None, None),
        IntentAction::WaitUntil { deadline_ms: 1_010 }
    );

    assert_distance_telemetry(
        intent.cancellation_telemetry(1_005),
        (0.0, 0.0),
        (0, 0),
        (5.2604, 5.2604),
        (None, None),
        5,
    );
}

#[cfg(feature = "trace")]
#[test]
fn the_trace_yaw_keeps_updating_during_a_no_update_wait() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    assert_eq!(start(&mut intent, 0.0), IntentAction::SetTracks { left: 60, right: 60 });

    // The baseline encoder sample leaves the delta unknown, so the control tick
    // returns WaitUntil; the trace carries the newest yaw.
    let baseline = intent.step(&Observation {
        now_ms: 1_020,
        encoder: enc(100, 100, 1_020),
        yaw: yaw(0.0, 1_020),
        body_motion: None,
    });
    assert_eq!(baseline.action, IntentAction::WaitUntil { deadline_ms: 1_040 });
    assert_eq!(baseline.trace.and_then(|trace| trace.yaw_deg), Some(0.0));

    // No encoder progress (unchanged counts, so a zero delta): the drive waits
    // and issues no command, but the trace yaw still follows each fresh yaw
    // sample instead of freezing at the last progress tick.
    let stalled = intent.step(&Observation {
        now_ms: 1_040,
        encoder: enc(100, 100, 1_040),
        yaw: yaw(1.5, 1_040),
        body_motion: None,
    });
    assert_eq!(stalled.action, IntentAction::WaitUntil { deadline_ms: 1_060 });
    assert_eq!(stalled.trace.and_then(|trace| trace.yaw_deg), Some(1.5));

    // A missing encoder sample is the other NoUpdate path and behaves the same.
    let missing_encoder = intent.step(&Observation {
        now_ms: 1_060,
        encoder: None,
        yaw: yaw(2.25, 1_060),
        body_motion: None,
    });
    assert_eq!(missing_encoder.action, IntentAction::WaitUntil { deadline_ms: 1_080 });
    assert_eq!(missing_encoder.trace.and_then(|trace| trace.yaw_deg), Some(2.25));
}

#[test]
fn the_decision_trace_is_present_only_with_the_trace_feature() {
    let mut intent = Intent::new(straight(100.0, FORWARD, 60), START_MS);
    let step = intent.step(&Observation {
        now_ms: START_MS,
        encoder: None,
        yaw: yaw(0.0, START_MS),
        body_motion: None,
    });

    #[cfg(feature = "trace")]
    assert!(step.trace.is_some(), "the trace feature fills Step::trace");
    #[cfg(not(feature = "trace"))]
    assert!(
        step.trace.is_none(),
        "Step::trace must be None without the trace feature"
    );
}
