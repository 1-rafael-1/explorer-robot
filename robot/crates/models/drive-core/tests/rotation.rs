//! Host-side tests for the rotation turn control law behind `Intent::step`.
//!
//! Every assertion goes through the public `Intent` surface: the action
//! sequence, the terminal outcome and the telemetry. The expected speeds are
//! literal worked examples (start yaw, sample yaw and the resulting track
//! speeds), never a re-run of the model's arithmetic.
//!
//! Stationary turns never complete on a moving sample and never reverse at
//! speed: they ramp down, brake early with an Undershoot Handoff, and finish
//! through Fine Correction at Braked Rest. While-moving turns keep their
//! original moving-sample completion and overshoot reversal.
//!
//! The tests drive the model the way the drive task does: execute a
//! non-blocking action and step again immediately, and sleep to the absolute
//! deadline of a `WaitUntil` before the next observation.

use drive_core::{
    CompletionTelemetry, DirectionalDistanceScale, DriveFault, DriveOutcome, EncoderSample, Intent, IntentAction,
    IntentParams, Observation, RotationDirection, RotationMotion, YawSample,
};

/// Clockwise rotation.
const CW: RotationDirection = RotationDirection::Clockwise;
/// Counter-clockwise rotation.
const CCW: RotationDirection = RotationDirection::CounterClockwise;
/// A stationary turn at 60 % rotation speed.
const SPEED: RotationMotion = RotationMotion::Stationary { speed: 60 };
/// A stationary turn at 70 % rotation speed.
const SPEED_70: RotationMotion = RotationMotion::Stationary { speed: 70 };
/// A forward turn while moving at 50 %.
const FORWARD: RotationMotion = RotationMotion::WhileMoving(50);
/// A reverse turn while moving at −50 %.
const REVERSE: RotationMotion = RotationMotion::WhileMoving(-50);

/// An observation carrying only the clock and an optional yaw sample.
const fn observation(now_ms: u64, yaw: Option<YawSample>) -> Observation {
    Observation {
        now_ms,
        encoder: None,
        yaw,
        body_motion: None,
    }
}

/// An observation carrying encoder and yaw samples.
const fn observation_with_encoder(now_ms: u64, encoder: Option<EncoderSample>, yaw: Option<YawSample>) -> Observation {
    Observation {
        now_ms,
        encoder,
        yaw,
        body_motion: None,
    }
}

/// A yaw sample stamped at `timestamp_ms`.
const fn yaw(yaw_deg: f32, timestamp_ms: u64) -> Option<YawSample> {
    Some(YawSample { yaw_deg, timestamp_ms })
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

/// Drive the initial zero command and the wait that follows it.
///
/// Returns the first control-tick deadline, which is `start_ms + 20`.
fn start(intent: &mut Intent, start_ms: u64) -> u64 {
    let first = intent.step(&observation(start_ms, None));
    assert_eq!(first.action, IntentAction::SetTracks { left: 0, right: 0 });
    #[cfg(not(feature = "trace"))]
    assert!(first.trace.is_none(), "trace must be off in a `std`-only build");

    wait_deadline(intent.step(&observation(start_ms, None)).action)
}

/// Feed one control tick at `now_ms` with a yaw sample stamped at `now_ms`.
fn tick(intent: &mut Intent, now_ms: u64, yaw_deg: f32) -> IntentAction {
    intent.step(&observation(now_ms, yaw(yaw_deg, now_ms))).action
}

/// The `WaitUntil` emitted immediately after a non-terminal track command.
fn follow(intent: &mut Intent, now_ms: u64) -> u64 {
    wait_deadline(intent.step(&observation(now_ms, None)).action)
}

/// Run the adapter contract until `Finished`, returning the actions and the
/// clock value at which the intent finished.
fn run(
    intent: &mut Intent,
    mut now_ms: u64,
    mut sample_at: impl FnMut(u64) -> Option<YawSample>,
) -> (Vec<IntentAction>, u64) {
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

#[test]
fn the_turn_zeroes_the_tracks_then_waits_for_the_first_tick() {
    let mut intent = Intent::new(rotate(90.0, CW, SPEED), 1_000);

    let first = intent.step(&observation(1_000, None));
    assert_eq!(first.action, IntentAction::SetTracks { left: 0, right: 0 });
    assert!(intent.outcome().is_none(), "the intent is not finished yet");
    #[cfg(not(feature = "trace"))]
    assert!(first.trace.is_none(), "trace must be off in a `std`-only build");

    let wait = intent.step(&observation(1_000, None));
    assert_eq!(wait.action, IntentAction::WaitUntil { deadline_ms: 1_020 });

    // A processed tick emits the speeds and then the wait for the next tick.
    assert_eq!(
        tick(&mut intent, 1_020, 0.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(follow(&mut intent, 1_020), 1_040);
}

#[test]
fn a_missing_sample_waits_the_sample_bound_then_keeps_the_previous_command() {
    let mut intent = Intent::new(rotate(90.0, CW, SPEED), 1_000);
    let first_deadline = start(&mut intent, 1_000);
    assert_eq!(first_deadline, 1_020);

    // Tick start, no sample: wait the 20 ms IMU bound, then retry the drain.
    let retry = intent.step(&observation(1_020, None));
    assert_eq!(retry.action, IntentAction::WaitUntil { deadline_ms: 1_040 });

    // Retry still empty: the tick ends and the next control tick is 20 ms later.
    let next_tick = intent.step(&observation(1_040, None));
    assert_eq!(next_tick.action, IntentAction::WaitUntil { deadline_ms: 1_060 });

    // The next tick starts and again waits for a sample.
    let again = intent.step(&observation(1_060, None));
    assert_eq!(again.action, IntentAction::WaitUntil { deadline_ms: 1_080 });

    // A sample older than the intent start is ignored by the freshness filter.
    let stale = intent.step(&observation(1_080, yaw(0.0, 999)));
    assert_eq!(stale.action, IntentAction::WaitUntil { deadline_ms: 1_100 });
}

#[test]
fn clockwise_stationary_turn_ramps_down_and_hands_off_short() {
    // A 30° CW turn at 2°/20 ms. The stationary floor holds 60 % through the
    // ramp, and the handoff triggers at −20°: 10° remain, Predicted Rest is 8°
    // (rate 0.1°/ms × 80 ms), so the predicted rest leaves 2° short of the −30°
    // target, inside the 3° margin. The scripted stop rests at −29.8°, inside
    // tolerance, and finishes at Braked Rest.
    let mut intent = Intent::new(rotate(30.0, CW, SPEED), 1_000);
    start(&mut intent, 1_000);

    assert_eq!(
        tick(&mut intent, 1_020, 0.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(
        tick(&mut intent, 1_040, -2.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(
        tick(&mut intent, 1_060, -4.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(
        tick(&mut intent, 1_080, -6.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(
        tick(&mut intent, 1_100, -8.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(
        tick(&mut intent, 1_120, -10.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(
        tick(&mut intent, 1_140, -12.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(
        tick(&mut intent, 1_160, -14.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(
        tick(&mut intent, 1_180, -16.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(
        tick(&mut intent, 1_200, -18.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(tick(&mut intent, 1_220, -20.0), IntentAction::BrakeAll);

    // The handoff brake rests at −29.8°: the rest window confirms at 1 420.
    assert_eq!(
        intent.step(&observation(1_220, None)).action,
        IntentAction::WaitUntil { deadline_ms: 1_270 }
    );
    assert_eq!(
        intent.step(&observation(1_270, yaw(-29.8, 1_270))).action,
        IntentAction::WaitUntil { deadline_ms: 1_320 }
    );
    assert_eq!(
        intent.step(&observation(1_320, yaw(-29.8, 1_320))).action,
        IntentAction::WaitUntil { deadline_ms: 1_370 }
    );
    assert_eq!(
        intent.step(&observation(1_370, yaw(-29.8, 1_370))).action,
        IntentAction::WaitUntil { deadline_ms: 1_420 }
    );
    assert_eq!(
        intent.step(&observation(1_420, yaw(-29.8, 1_420))).action,
        IntentAction::Finished
    );
    assert_completed(&intent, Some(0.0), -29.8, -0.2, 420);
}

#[test]
fn counter_clockwise_stationary_turn_mirrors_the_handoff() {
    // The 10° CCW mirror: one ramp at 60 % and a handoff at +2° (8° short).
    let mut intent = Intent::new(rotate(10.0, CCW, SPEED), 1_000);
    start(&mut intent, 1_000);

    assert_eq!(
        tick(&mut intent, 1_020, 0.0),
        IntentAction::SetTracks { left: -60, right: 60 }
    );
    assert_eq!(tick(&mut intent, 1_040, 2.0), IntentAction::BrakeAll);
    assert_eq!(
        intent.step(&observation(1_040, None)).action,
        IntentAction::WaitUntil { deadline_ms: 1_090 }
    );
    assert_eq!(
        intent.step(&observation(1_090, yaw(9.8, 1_090))).action,
        IntentAction::WaitUntil { deadline_ms: 1_140 }
    );
    assert_eq!(
        intent.step(&observation(1_140, yaw(9.8, 1_140))).action,
        IntentAction::WaitUntil { deadline_ms: 1_190 }
    );
    assert_eq!(
        intent.step(&observation(1_190, yaw(9.8, 1_190))).action,
        IntentAction::WaitUntil { deadline_ms: 1_240 }
    );
    assert_eq!(
        intent.step(&observation(1_240, yaw(9.8, 1_240))).action,
        IntentAction::Finished
    );
    assert_completed(&intent, Some(0.0), 9.8, -0.2, 240);
}

#[test]
fn a_faster_filtered_rate_hands_off_earlier() {
    // Same 30° CW target and handoff margin. The fast 5°/20 ms feed
    // (0.25°/ms) hands off at −10° (20° remaining) on the third tick; the slow
    // 2°/20 ms feed (0.1°/ms) is still ramping at 1 060 because its Predicted
    // Rest leaves 18° instead of 0°.
    let mut fast = Intent::new(rotate(30.0, CW, SPEED), 1_000);
    start(&mut fast, 1_000);
    assert_eq!(
        tick(&mut fast, 1_020, 0.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(
        tick(&mut fast, 1_040, -5.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(tick(&mut fast, 1_060, -10.0), IntentAction::BrakeAll);

    let mut slow = Intent::new(rotate(30.0, CW, SPEED), 1_000);
    start(&mut slow, 1_000);
    assert_eq!(
        tick(&mut slow, 1_020, 0.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(
        tick(&mut slow, 1_040, -2.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(
        tick(&mut slow, 1_060, -4.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
}

#[test]
fn while_moving_forward_turns_on_the_inner_track() {
    let mut forward_cw = Intent::new(rotate(90.0, CW, FORWARD), 1_000);
    start(&mut forward_cw, 1_000);
    // CW while moving: base 50 on the left, 50 − min(speed, 30) on the right.
    assert_eq!(
        tick(&mut forward_cw, 1_020, 0.0),
        IntentAction::SetTracks { left: 50, right: 20 }
    );
    assert_eq!(
        tick(&mut forward_cw, 1_040, -30.0),
        IntentAction::SetTracks { left: 50, right: 20 }
    );
    assert_eq!(
        tick(&mut forward_cw, 1_060, -75.0),
        IntentAction::SetTracks { left: 50, right: 20 }
    );

    let mut forward_ccw = Intent::new(rotate(90.0, CCW, FORWARD), 1_000);
    start(&mut forward_ccw, 1_000);
    // CCW while moving: the differential moves to the left track.
    assert_eq!(
        tick(&mut forward_ccw, 1_020, 0.0),
        IntentAction::SetTracks { left: 20, right: 50 }
    );
    assert_eq!(
        tick(&mut forward_ccw, 1_040, 30.0),
        IntentAction::SetTracks { left: 20, right: 50 }
    );
}

#[test]
fn while_moving_reverse_turns_on_the_inner_track() {
    let mut reverse_cw = Intent::new(rotate(90.0, CW, REVERSE), 1_000);
    start(&mut reverse_cw, 1_000);
    // CW while reversing: base −50 on the left, −50 − 30 on the right.
    assert_eq!(
        tick(&mut reverse_cw, 1_020, 0.0),
        IntentAction::SetTracks { left: -50, right: -80 }
    );
    assert_eq!(
        tick(&mut reverse_cw, 1_040, -30.0),
        IntentAction::SetTracks { left: -50, right: -80 }
    );

    let mut reverse_ccw = Intent::new(rotate(90.0, CCW, REVERSE), 1_000);
    start(&mut reverse_ccw, 1_000);
    assert_eq!(
        tick(&mut reverse_ccw, 1_020, 0.0),
        IntentAction::SetTracks { left: -80, right: -50 }
    );
}

#[test]
fn the_first_sample_anchors_the_absolute_target() {
    // Clockwise 20° from 170°: target 150°, not 20° off zero. At 2°/20 ms the
    // slow ramped approach hands off at 160° (10° remaining) and rests at 150°.
    let mut cw = Intent::new(rotate(20.0, CW, SPEED), 1_000);
    start(&mut cw, 1_000);
    assert_eq!(
        tick(&mut cw, 1_020, 170.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(
        tick(&mut cw, 1_040, 168.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(
        tick(&mut cw, 1_060, 166.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(
        tick(&mut cw, 1_080, 164.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(
        tick(&mut cw, 1_100, 162.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(tick(&mut cw, 1_120, 160.0), IntentAction::BrakeAll);
    assert_eq!(
        cw.step(&observation(1_120, None)).action,
        IntentAction::WaitUntil { deadline_ms: 1_170 }
    );
    assert_eq!(
        cw.step(&observation(1_170, yaw(150.0, 1_170))).action,
        IntentAction::WaitUntil { deadline_ms: 1_220 }
    );
    assert_eq!(
        cw.step(&observation(1_220, yaw(150.0, 1_220))).action,
        IntentAction::WaitUntil { deadline_ms: 1_270 }
    );
    assert_eq!(
        cw.step(&observation(1_270, yaw(150.0, 1_270))).action,
        IntentAction::WaitUntil { deadline_ms: 1_320 }
    );
    assert_eq!(
        cw.step(&observation(1_320, yaw(150.0, 1_320))).action,
        IntentAction::Finished
    );
    assert_completed(&cw, Some(170.0), 150.0, 0.0, 320);

    // Counter-clockwise 20° from 170°: target yaw wraps to −170°.
    let mut ccw = Intent::new(rotate(20.0, CCW, SPEED), 1_000);
    start(&mut ccw, 1_000);
    assert_eq!(
        tick(&mut ccw, 1_020, 170.0),
        IntentAction::SetTracks { left: -60, right: 60 }
    );
    assert_eq!(
        tick(&mut ccw, 1_040, 172.0),
        IntentAction::SetTracks { left: -60, right: 60 }
    );
    assert_eq!(
        tick(&mut ccw, 1_060, 174.0),
        IntentAction::SetTracks { left: -60, right: 60 }
    );
    assert_eq!(
        tick(&mut ccw, 1_080, 176.0),
        IntentAction::SetTracks { left: -60, right: 60 }
    );
    assert_eq!(
        tick(&mut ccw, 1_100, 178.0),
        IntentAction::SetTracks { left: -60, right: 60 }
    );
    assert_eq!(tick(&mut ccw, 1_120, 180.0), IntentAction::BrakeAll);
    assert_eq!(
        ccw.step(&observation(1_120, None)).action,
        IntentAction::WaitUntil { deadline_ms: 1_170 }
    );
    assert_eq!(
        ccw.step(&observation(1_170, yaw(-170.0, 1_170))).action,
        IntentAction::WaitUntil { deadline_ms: 1_220 }
    );
    assert_eq!(
        ccw.step(&observation(1_220, yaw(-170.0, 1_220))).action,
        IntentAction::WaitUntil { deadline_ms: 1_270 }
    );
    assert_eq!(
        ccw.step(&observation(1_270, yaw(-170.0, 1_270))).action,
        IntentAction::WaitUntil { deadline_ms: 1_320 }
    );
    assert_eq!(
        ccw.step(&observation(1_320, yaw(-170.0, 1_320))).action,
        IntentAction::Finished
    );
    assert_completed(&ccw, Some(170.0), -170.0, 0.0, 320);
}

#[test]
fn the_error_wraps_across_the_plus_minus_180_seam() {
    // Clockwise 20° from −170° wraps the target to +170°. The samples step
    // through −172, −174, … and the handoff brakes at −180° (10° remaining);
    // the robot then rests at +170°, which is the same heading beyond the seam.
    let mut intent = Intent::new(rotate(20.0, CW, SPEED), 1_000);
    start(&mut intent, 1_000);

    assert_eq!(
        tick(&mut intent, 1_020, -170.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(
        tick(&mut intent, 1_040, -172.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(
        tick(&mut intent, 1_060, -174.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(
        tick(&mut intent, 1_080, -176.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(
        tick(&mut intent, 1_100, -178.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(tick(&mut intent, 1_120, -180.0), IntentAction::BrakeAll);
    assert_eq!(
        intent.step(&observation(1_120, None)).action,
        IntentAction::WaitUntil { deadline_ms: 1_170 }
    );
    assert_eq!(
        intent.step(&observation(1_170, yaw(170.0, 1_170))).action,
        IntentAction::WaitUntil { deadline_ms: 1_220 }
    );
    assert_eq!(
        intent.step(&observation(1_220, yaw(170.0, 1_220))).action,
        IntentAction::WaitUntil { deadline_ms: 1_270 }
    );
    assert_eq!(
        intent.step(&observation(1_270, yaw(170.0, 1_270))).action,
        IntentAction::WaitUntil { deadline_ms: 1_320 }
    );
    assert_eq!(
        intent.step(&observation(1_320, yaw(170.0, 1_320))).action,
        IntentAction::Finished
    );
    assert_completed(&intent, Some(-170.0), 170.0, 0.0, 320);
}

#[test]
fn ramp_down_above_at_and_below_the_threshold() {
    // The 70 % ramp is literal: up to 60° remaining it holds 70 %, exactly at
    // 60° it has not started, and below it ramps 69, 68, 67, 66, 65, 65, 64.
    // At −70° (20° remaining) the predicted rest is 0°, inside the 3° margin,
    // so the main phase brakes at 1 300 instead of reversing or completing.
    let mut intent = Intent::new(rotate(90.0, CW, SPEED_70), 1_000);
    start(&mut intent, 1_000);

    let ticks = [
        (1_020, 0.0, IntentAction::SetTracks { left: 70, right: -70 }),
        (1_040, -5.0, IntentAction::SetTracks { left: 70, right: -70 }),
        (1_060, -10.0, IntentAction::SetTracks { left: 70, right: -70 }),
        (1_080, -15.0, IntentAction::SetTracks { left: 70, right: -70 }),
        (1_100, -20.0, IntentAction::SetTracks { left: 70, right: -70 }),
        (1_120, -25.0, IntentAction::SetTracks { left: 70, right: -70 }),
        (1_140, -30.0, IntentAction::SetTracks { left: 70, right: -70 }),
        (1_160, -35.0, IntentAction::SetTracks { left: 69, right: -69 }),
        (1_180, -40.0, IntentAction::SetTracks { left: 68, right: -68 }),
        (1_200, -45.0, IntentAction::SetTracks { left: 67, right: -67 }),
        (1_220, -50.0, IntentAction::SetTracks { left: 66, right: -66 }),
        (1_240, -55.0, IntentAction::SetTracks { left: 65, right: -65 }),
        (1_260, -60.0, IntentAction::SetTracks { left: 65, right: -65 }),
        (1_280, -65.0, IntentAction::SetTracks { left: 64, right: -64 }),
        (1_300, -70.0, IntentAction::BrakeAll),
    ];
    for (now_ms, yaw_deg, expected) in ticks {
        assert_eq!(tick(&mut intent, now_ms, yaw_deg), expected);
    }
}

#[test]
fn a_stalled_stationary_main_phase_raises_the_floor_after_the_window() {
    // Target 30° CW at 60 %: the ramp floor starts at 60 %. Yaw stays at 0°, so
    // after 250 ms without movement the stall boost raises the floor to 80 %.
    let mut intent = Intent::new(rotate(30.0, CW, SPEED), 1_000);
    start(&mut intent, 1_000);

    // Anchor the first stationary main-phase sample at 0° (t = 1 020).
    assert_eq!(
        tick(&mut intent, 1_020, 0.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    let mut now = 1_020;
    while now < 1_260 {
        now += 20;
        assert_eq!(
            tick(&mut intent, now, 0.0),
            IntentAction::SetTracks { left: 60, right: -60 }
        );
    }
    // 260 ms after the anchor: the boost is engaged and holds at 80 %.
    let boosted = tick(&mut intent, 1_280, 0.0);
    assert_eq!(boosted, IntentAction::SetTracks { left: 80, right: -80 });
    assert_eq!(
        tick(&mut intent, 1_300, 0.0),
        IntentAction::SetTracks { left: 80, right: -80 }
    );
    // Once the robot moves, the boost clears and the normal ramp floor returns.
    assert_eq!(
        tick(&mut intent, 1_320, -1.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
}

#[test]
fn a_moving_stationary_main_phase_does_not_raise_the_floor() {
    // Moving 2° every 20 ms resets the progress anchor, so the ramp floor stays
    // at 60 % well past the 250 ms stall window.
    let mut intent = Intent::new(rotate(70.0, CW, SPEED), 1_000);
    start(&mut intent, 1_000);

    let mut now = 1_000;
    let mut yaw_deg = 0.0;
    for _ in 0..16 {
        now += 20;
        yaw_deg -= 2.0;
        assert_eq!(
            tick(&mut intent, now, yaw_deg),
            IntentAction::SetTracks { left: 60, right: -60 }
        );
    }
}

#[test]
fn a_moving_sample_inside_tolerance_does_not_complete_until_braked_rest() {
    // −9.9° is 0.1° inside the 10° tolerance while moving. The stationary turn
    // brakes at 1 040 and only finishes after the rest window confirms −9.9° at
    // 1 240.
    let mut intent = Intent::new(rotate(10.0, CW, SPEED), 1_000);
    start(&mut intent, 1_000);
    assert_eq!(
        tick(&mut intent, 1_020, 0.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(tick(&mut intent, 1_040, -9.9), IntentAction::BrakeAll);
    assert!(intent.outcome().is_none(), "a moving sample never completes the turn");

    assert_eq!(
        intent.step(&observation(1_040, None)).action,
        IntentAction::WaitUntil { deadline_ms: 1_090 }
    );
    assert_eq!(
        intent.step(&observation(1_090, yaw(-9.9, 1_090))).action,
        IntentAction::WaitUntil { deadline_ms: 1_140 }
    );
    assert_eq!(
        intent.step(&observation(1_140, yaw(-9.9, 1_140))).action,
        IntentAction::WaitUntil { deadline_ms: 1_190 }
    );
    assert_eq!(
        intent.step(&observation(1_190, yaw(-9.9, 1_190))).action,
        IntentAction::WaitUntil { deadline_ms: 1_240 }
    );
    assert_eq!(
        intent.step(&observation(1_240, yaw(-9.9, 1_240))).action,
        IntentAction::Finished
    );
    assert_completed(&intent, Some(0.0), -9.9, -0.1, 240);
}

#[test]
fn an_overshoot_in_the_main_phase_brakes_without_reversing() {
    // The sample jumps 5° past the 10° target. The main phase never commands a
    // reverse speed: it brakes and leaves the landing to Fine Correction.
    let mut intent = Intent::new(rotate(10.0, CW, SPEED), 1_000);
    start(&mut intent, 1_000);
    assert_eq!(
        tick(&mut intent, 1_020, 0.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(tick(&mut intent, 1_040, -15.0), IntentAction::BrakeAll);

    // The scripted braked rest comes to rest at −10.2°, inside tolerance.
    assert_eq!(
        intent.step(&observation(1_040, None)).action,
        IntentAction::WaitUntil { deadline_ms: 1_090 }
    );
    assert_eq!(
        intent.step(&observation(1_090, yaw(-10.2, 1_090))).action,
        IntentAction::WaitUntil { deadline_ms: 1_140 }
    );
    assert_eq!(
        intent.step(&observation(1_140, yaw(-10.2, 1_140))).action,
        IntentAction::WaitUntil { deadline_ms: 1_190 }
    );
    assert_eq!(
        intent.step(&observation(1_190, yaw(-10.2, 1_190))).action,
        IntentAction::WaitUntil { deadline_ms: 1_240 }
    );
    assert_eq!(
        intent.step(&observation(1_240, yaw(-10.2, 1_240))).action,
        IntentAction::Finished
    );
    assert_completed(&intent, Some(0.0), -10.2, 0.2, 240);
}

#[test]
fn the_turn_fails_after_the_flip_limit() {
    // While-moving reversal still counts flips and fails at the twelfth with its
    // zero-speed stop contract.
    let mut intent = Intent::new(rotate(90.0, CW, FORWARD), 1_000);
    start(&mut intent, 1_000);
    assert_eq!(
        tick(&mut intent, 1_020, 0.0),
        IntentAction::SetTracks { left: 50, right: 20 }
    );

    let mut now = 1_020;
    let mut last = IntentAction::WaitUntil { deadline_ms: 0 };
    for step in 0..12 {
        now += 20;
        let sample = if step % 2 == 0 { -95.0 } else { 0.0 };
        last = tick(&mut intent, now, sample);
    }

    // The twelfth flip fails the turn with the moving stop command.
    assert_eq!(now, 1_260);
    assert_eq!(last, IntentAction::SetTracks { left: 0, right: 0 });
    assert_eq!(intent.step(&observation(now, None)).action, IntentAction::Finished);
    // Start yaw 0°, final yaw 0°, error −90°, duration 260 ms.
    assert_failed(&intent, DriveFault::CorrectionLimit, Some(0.0), 0.0, -90.0, 260);
}

#[test]
fn the_turn_fails_when_the_overshoot_correction_runs_too_long() {
    // While-moving reversal keeps its 4 000 ms overshoot-correction bound.
    let mut intent = Intent::new(rotate(90.0, CW, FORWARD), 1_000);
    start(&mut intent, 1_000);
    assert_eq!(
        tick(&mut intent, 1_020, 0.0),
        IntentAction::SetTracks { left: 50, right: 20 }
    );
    // First flip starts the 4 000 ms correction clock at t = 1 040.
    assert_eq!(
        tick(&mut intent, 1_040, -95.0),
        IntentAction::SetTracks { left: 20, right: 50 }
    );

    let mut now = 1_040;
    let mut last = IntentAction::WaitUntil { deadline_ms: 0 };
    while now < 5_060 {
        now += 20;
        last = tick(&mut intent, now, -95.0);
    }

    // 1 040 + 4 020 ms: the first tick strictly past the 4 000 ms bound.
    assert_eq!(now, 5_060);
    assert_eq!(last, IntentAction::SetTracks { left: 0, right: 0 });
    assert_eq!(intent.step(&observation(now, None)).action, IntentAction::Finished);
    // Start yaw 0°, final yaw −95°, error +5°, duration 4 060 ms.
    assert_failed(&intent, DriveFault::CorrectionTimeout, Some(0.0), -95.0, 5.0, 4_060);
}

#[test]
fn the_turn_times_out_with_samples_present() {
    let mut intent = Intent::new(rotate(90.0, CW, SPEED), 1_000);
    start(&mut intent, 1_000);
    assert_eq!(
        tick(&mut intent, 1_020, 0.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );

    let mut now = 1_020;
    let mut last = IntentAction::WaitUntil { deadline_ms: 0 };
    while now < 9_020 {
        now += 20;
        last = tick(&mut intent, now, 0.0);
    }

    // 8 000 ms is a strict bound: the first tick at 8 020 ms fails.
    assert_eq!(now, 9_020);
    assert_eq!(last, IntentAction::BrakeAll);
    assert_eq!(intent.step(&observation(now, None)).action, IntentAction::Finished);
    // The start anchored at 0°; no sample ever moved the turn, so the final yaw
    // is still 0°.
    assert_failed(&intent, DriveFault::RotationTimeout, Some(0.0), 0.0, -90.0, 8_020);
}

#[test]
fn the_turn_times_out_when_no_sample_ever_arrives() {
    let mut intent = Intent::new(rotate(90.0, CW, SPEED), 1_000);
    let first_deadline = start(&mut intent, 1_000);
    assert_eq!(first_deadline, 1_020);

    let (actions, finished_at) = run(&mut intent, first_deadline, |_| None);

    // The last two actions are always the active brake and Finished.
    assert_eq!(actions[actions.len() - 2], IntentAction::BrakeAll);
    assert_eq!(actions[actions.len() - 1], IntentAction::Finished);
    // The 8 000 ms bound is reached on a 40 ms no-sample tick cadence.
    assert_eq!(finished_at, 9_020);
    // No sample ever anchored the start yaw.
    assert_failed(&intent, DriveFault::RotationTimeout, None, 0.0, -90.0, 8_020);
}

#[test]
fn a_while_moving_turn_completes_with_its_elapsed_duration() {
    let mut intent = Intent::new(rotate(90.0, CW, FORWARD), 1_000);
    start(&mut intent, 1_000);
    assert_eq!(
        tick(&mut intent, 1_020, 0.0),
        IntentAction::SetTracks { left: 50, right: 20 }
    );
    assert_eq!(
        tick(&mut intent, 1_040, -30.0),
        IntentAction::SetTracks { left: 50, right: 20 }
    );
    assert_eq!(
        tick(&mut intent, 1_060, -70.0),
        IntentAction::SetTracks { left: 50, right: 20 }
    );
    assert_eq!(
        tick(&mut intent, 1_080, -89.0),
        IntentAction::SetTracks { left: 50, right: 20 }
    );
    assert_eq!(
        tick(&mut intent, 1_100, -90.0),
        IntentAction::SetTracks { left: 0, right: 0 }
    );
    assert_eq!(intent.step(&observation(1_100, None)).action, IntentAction::Finished);

    // 1 100 − 1 000 = 100 ms.
    assert_completed(&intent, Some(0.0), -90.0, 0.0, 100);
}

#[test]
fn a_stationary_turn_reports_signed_encoder_travel() {
    let mut intent = Intent::new(rotate(90.0, CW, SPEED), 1_000);
    start(&mut intent, 1_000);

    // First control tick anchors yaw and sets the encoder delta baseline.
    let first = intent.step(&observation_with_encoder(
        1_020,
        Some(EncoderSample {
            left: 0,
            right: 0,
            timestamp_ms: 1_020,
        }),
        yaw(0.0, 1_020),
    ));
    assert_eq!(first.action, IntentAction::SetTracks { left: 60, right: -60 });

    // The left track moves forward 100 pulses and the right track reverse 200.
    let progress = intent.step(&observation_with_encoder(
        1_040,
        Some(EncoderSample {
            left: 100,
            right: 200,
            timestamp_ms: 1_040,
        }),
        yaw(-90.5, 1_040),
    ));
    assert_eq!(progress.action, IntentAction::BrakeAll);
    #[cfg(feature = "trace")]
    {
        let trace = progress.trace.expect("the trace feature is on");
        assert_close(trace.achieved_left_revs, 100.0 / 330.0);
        assert_close(trace.achieved_right_revs, -200.0 / 330.0);
    }

    // The braked rest check publishes the outcome at the resting yaw.
    assert_eq!(
        intent.step(&observation(1_040, None)).action,
        IntentAction::WaitUntil { deadline_ms: 1_090 }
    );
    assert_eq!(
        intent.step(&observation(1_090, yaw(-90.5, 1_090))).action,
        IntentAction::WaitUntil { deadline_ms: 1_140 }
    );
    assert_eq!(
        intent.step(&observation(1_140, yaw(-90.5, 1_140))).action,
        IntentAction::WaitUntil { deadline_ms: 1_190 }
    );
    assert_eq!(
        intent.step(&observation(1_190, yaw(-90.5, 1_190))).action,
        IntentAction::WaitUntil { deadline_ms: 1_240 }
    );
    assert_eq!(
        intent.step(&observation(1_240, yaw(-90.5, 1_240))).action,
        IntentAction::Finished
    );
    match intent.outcome() {
        Some(DriveOutcome::Completed { telemetry }) => match telemetry {
            CompletionTelemetry::RotateExact {
                achieved_left_counts,
                achieved_right_counts,
                achieved_left_revs,
                achieved_right_revs,
                ..
            } => {
                assert_eq!(achieved_left_counts, Some(100));
                assert_eq!(achieved_right_counts, Some(-200));
                assert_close(achieved_left_revs.expect("left travel recorded"), 100.0 / 330.0);
                assert_close(achieved_right_revs.expect("right travel recorded"), -200.0 / 330.0);
            }
            other => panic!("expected RotateExact telemetry, got {other:?}"),
        },
        other => panic!("expected Completed, got {other:?}"),
    }
}

#[test]
fn a_turn_without_encoder_samples_reports_unknown_travel() {
    let intent = Intent::new(rotate(90.0, CW, SPEED), 1_000);
    match intent.cancellation_telemetry(1_500) {
        CompletionTelemetry::RotateExact {
            achieved_left_revs,
            achieved_right_revs,
            achieved_left_counts,
            achieved_right_counts,
            ..
        } => {
            assert_eq!(achieved_left_revs, None);
            assert_eq!(achieved_right_revs, None);
            assert_eq!(achieved_left_counts, None);
            assert_eq!(achieved_right_counts, None);
        }
        other => panic!("expected RotateExact telemetry, got {other:?}"),
    }
}

#[test]
fn a_correction_step_reversal_reverses_the_encoder_sign() {
    let mut intent = Intent::new(rotate(10.0, CW, SPEED), 1_000);
    start(&mut intent, 1_000);

    let _ = intent.step(&observation_with_encoder(
        1_020,
        Some(EncoderSample {
            left: 0,
            right: 0,
            timestamp_ms: 1_020,
        }),
        yaw(0.0, 1_020),
    ));
    // The handoff brakes at −2°; the encoder counts the first two track moves.
    let _ = intent.step(&observation_with_encoder(
        1_040,
        Some(EncoderSample {
            left: 60,
            right: 60,
            timestamp_ms: 1_040,
        }),
        yaw(-2.0, 1_040),
    ));
    // The braked rest overshoots at −11° and confirms at 1 240.
    for (now_ms, action) in [
        (1_040, IntentAction::WaitUntil { deadline_ms: 1_090 }),
        (1_090, IntentAction::WaitUntil { deadline_ms: 1_140 }),
        (1_140, IntentAction::WaitUntil { deadline_ms: 1_190 }),
        (1_190, IntentAction::WaitUntil { deadline_ms: 1_240 }),
    ] {
        let sample = if now_ms >= 1_090 { yaw(-11.0, now_ms) } else { None };
        let step = intent.step(&observation(now_ms, sample));
        assert_eq!(step.action, action);
    }
    // The next step reverses direction and updates the track signs.
    assert_eq!(
        intent.step(&observation(1_240, yaw(-11.0, 1_240))).action,
        IntentAction::CorrectionStep { left: -55, right: 55 }
    );
    let _ = intent.step(&observation_with_encoder(
        1_260,
        Some(EncoderSample {
            left: 80,
            right: 90,
            timestamp_ms: 1_260,
        }),
        yaw(-10.5, 1_260),
    ));

    match intent.cancellation_telemetry(1_280) {
        CompletionTelemetry::RotateExact {
            achieved_left_counts,
            achieved_right_counts,
            ..
        } => {
            assert_eq!(achieved_left_counts, Some(40));
            assert_eq!(achieved_right_counts, Some(-30));
        }
        other => panic!("expected RotateExact telemetry, got {other:?}"),
    }
}

#[test]
fn cancellation_telemetry_reports_the_state_at_the_interrupt() {
    // Before the first sample the yaw is 0 and the error is the raw target.
    let intent = Intent::new(rotate(90.0, CW, SPEED), 1_000);
    assert_rotate_telemetry(intent.cancellation_telemetry(1_500), None, 0.0, -90.0, 500);

    // After two slow samples the last yaw and the live remaining error are
    // reported.
    let mut intent = Intent::new(rotate(90.0, CW, SPEED), 1_000);
    start(&mut intent, 1_000);
    assert_eq!(
        tick(&mut intent, 1_020, 0.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_eq!(
        tick(&mut intent, 1_040, -5.0),
        IntentAction::SetTracks { left: 60, right: -60 }
    );
    assert_rotate_telemetry(intent.cancellation_telemetry(1_120), Some(0.0), -5.0, -85.0, 120);
}
