//! Host-side integration tests for the **Motor Output Stage**.
//!
//! Every assertion is made through the stage's public interface. The expected
//! values come from the documented shaping law: a 4 per-mille/ms upward slew, a
//! 120 ms reversal brake hold, immediate decreases and zero, and the stage's
//! 50 ms clamp on one advance step. No test reaches into the guard or the stage.

use motor_inrush_guard::TrackOutput;
use motor_output_stage::{MAX_RAMP_STEP_MS, MotorOutputStage, StopKind};

/// The shaped output of a track at rest, which is a zero duty (coast), not a
/// brake.
const ZERO: (TrackOutput, TrackOutput) = (TrackOutput::Duty(0), TrackOutput::Duty(0));

/// A shaped pair, left then right.
fn pair(left: TrackOutput, right: TrackOutput) -> (TrackOutput, TrackOutput) {
    (left, right)
}

/// A signed logical duty output.
fn duty(per_mille: i16) -> TrackOutput {
    TrackOutput::Duty(per_mille)
}

#[test]
fn fresh_stage_is_zero_on_both_tracks() {
    let mut stage = MotorOutputStage::new();

    // An untouched stage is at rest before any command: advancing it cannot
    // produce duty, so this fails if the constructor starts shaped non-zero.
    assert_eq!(stage.advance(MAX_RAMP_STEP_MS), ZERO);
    assert_eq!(stage.set_targets(0, 0), ZERO);
    assert_eq!(stage.advance(MAX_RAMP_STEP_MS), ZERO);
}

#[test]
fn start_from_zero_ramps_at_the_slew_limit() {
    let mut stage = MotorOutputStage::new();

    assert_eq!(stage.set_targets(100, 100), ZERO);
    // 10 ms at 4 per-mille/ms.
    assert_eq!(stage.advance(10), pair(duty(40), duty(40)));
    // A further 15 ms reaches the target and stops.
    assert_eq!(stage.advance(15), pair(duty(100), duty(100)));
}

#[test]
fn same_sign_increase_continues_from_the_applied_duty() {
    let mut stage = MotorOutputStage::new();

    assert_eq!(stage.set_targets(100, 0), ZERO);
    assert_eq!(stage.advance(10), pair(duty(40), duty(0)));

    // Retargeting upward keeps the applied duty and ramps on from there.
    assert_eq!(stage.set_targets(200, 0), pair(duty(40), duty(0)));
    // 5 ms at 4 per-mille/ms: 40 -> 60.
    assert_eq!(stage.advance(5), pair(duty(60), duty(0)));
    // 35 ms at 4 per-mille/ms is enough to reach 200.
    assert_eq!(stage.advance(35), pair(duty(200), duty(0)));
}

#[test]
fn brake_stop_latches_and_advance_cannot_undo_it() {
    let mut stage = MotorOutputStage::new();
    stage.set_targets(100, 100);
    stage.advance(25);

    assert_eq!(
        stage.stop(StopKind::Brake),
        pair(TrackOutput::Brake, TrackOutput::Brake)
    );
    // A later tick is a no-op and keeps the brake.
    assert_eq!(stage.advance(1_000), pair(TrackOutput::Brake, TrackOutput::Brake));
    assert_eq!(stage.advance(5), pair(TrackOutput::Brake, TrackOutput::Brake));
}

#[test]
fn coast_stop_latches_zero_duty() {
    let mut stage = MotorOutputStage::new();
    stage.set_targets(100, 100);
    stage.advance(25);

    assert_eq!(stage.stop(StopKind::Coast), ZERO);
    // A later tick is a no-op and keeps the coast.
    assert_eq!(stage.advance(1_000), ZERO);
}

#[test]
fn zero_targets_clear_a_latched_stop() {
    // A zero SetTracks clears a brake latch and coasts instead of braking.
    let mut stage = MotorOutputStage::new();
    stage.set_targets(100, 100);
    stage.advance(25);
    assert_eq!(
        stage.stop(StopKind::Brake),
        pair(TrackOutput::Brake, TrackOutput::Brake)
    );

    assert_eq!(stage.set_targets(0, 0), ZERO);
    // If the brake were still latched this would be a brake, not a zero duty.
    assert_eq!(stage.advance(MAX_RAMP_STEP_MS), ZERO);

    // A zero SetTracks clears a coast latch too.
    let mut coasting = MotorOutputStage::new();
    coasting.set_targets(100, 0);
    coasting.advance(25);
    assert_eq!(coasting.stop(StopKind::Coast), ZERO);
    assert_eq!(coasting.set_targets(0, 0), ZERO);
    assert_eq!(coasting.advance(MAX_RAMP_STEP_MS), ZERO);
}

#[test]
fn set_targets_clears_the_latch_and_starts_a_fresh_ramp() {
    let mut stage = MotorOutputStage::new();
    stage.set_targets(100, 100);
    stage.advance(25);
    assert_eq!(
        stage.stop(StopKind::Brake),
        pair(TrackOutput::Brake, TrackOutput::Brake)
    );

    // A command clears the latch and starts from rest, not from stale duty.
    assert_eq!(stage.set_targets(100, 100), ZERO);
    assert_eq!(stage.advance(10), pair(duty(40), duty(40)));
}

#[test]
fn a_delayed_advance_is_clamped_to_the_named_maximum() {
    let mut stage = MotorOutputStage::new();
    assert_eq!(stage.set_targets(1_000, 0), ZERO);

    // 1_000 ms is clamped to the 50 ms maximum: 50 * 4 = 200 per-mille.
    assert_eq!(stage.advance(1_000), pair(duty(200), duty(0)));
    // The next delayed step adds another clamped 200 per-mille.
    assert_eq!(stage.advance(1_000), pair(duty(400), duty(0)));

    assert_eq!(MAX_RAMP_STEP_MS, 50);
}

#[test]
fn a_per_track_reversal_brakes_only_the_reversing_track() {
    let mut stage = MotorOutputStage::new();
    stage.set_targets(100, 100);
    stage.advance(25);
    assert_eq!(stage.set_targets(100, 100), pair(duty(100), duty(100)));

    // The left track reverses; the right track keeps its duty.
    assert_eq!(stage.set_targets(-100, 100), pair(TrackOutput::Brake, duty(100)));

    // Consume the 120 ms hold within the per-step clamp: the last step reaches
    // the end of the hold without producing a ramp step, so the brake is still
    // applied.
    assert_eq!(stage.advance(50), pair(TrackOutput::Brake, duty(100)));
    assert_eq!(stage.advance(50), pair(TrackOutput::Brake, duty(100)));
    assert_eq!(stage.advance(20), pair(TrackOutput::Brake, duty(100)));

    // The first 5 ms of the new direction's ramp releases the brake: 5 * 4 = 20.
    assert_eq!(stage.advance(5), pair(duty(-20), duty(100)));
}

#[test]
fn a_delayed_advance_does_not_overshoot_the_target() {
    let mut stage = MotorOutputStage::new();

    assert_eq!(stage.set_targets(100, 0), ZERO);
    assert_eq!(stage.advance(1_000), pair(duty(100), duty(0)));
}

#[test]
fn correction_step_applies_the_requested_duty_immediately() {
    let mut stage = MotorOutputStage::new();

    // From rest: the requested duty lands on the next returned output with no
    // advance tick, unlike the guarded start.
    assert_eq!(stage.correction_step(60, -60), pair(duty(60), duty(-60)));
    // Later ticks keep the applied duty.
    assert_eq!(stage.advance(5), pair(duty(60), duty(-60)));
    assert_eq!(stage.advance(MAX_RAMP_STEP_MS), pair(duty(60), duty(-60)));

    // The correction duty is the new applied duty: an ordinary same-sign
    // increase ramps on from it, not from zero.
    assert_eq!(stage.set_targets(100, -100), pair(duty(60), duty(-60)));
    assert_eq!(stage.advance(10), pair(duty(100), duty(-100)));
}

#[test]
fn a_zero_correction_step_stops_at_zero_duty() {
    let mut stage = MotorOutputStage::new();
    assert_eq!(stage.correction_step(60, -60), pair(duty(60), duty(-60)));

    assert_eq!(stage.correction_step(0, 0), ZERO);
    assert_eq!(stage.advance(MAX_RAMP_STEP_MS), ZERO);

    // A one-sided zero coasts only that track.
    assert_eq!(stage.correction_step(60, -60), pair(duty(60), duty(-60)));
    assert_eq!(stage.correction_step(0, -60), pair(duty(0), duty(-60)));
}

#[test]
fn a_correction_step_clears_a_latched_stop() {
    for kind in [StopKind::Brake, StopKind::Coast] {
        let mut stage = MotorOutputStage::new();
        stage.set_targets(100, 100);
        stage.advance(25);
        let stopped = stage.stop(kind);
        assert_eq!(stage.advance(5), stopped);

        // The correction step clears the latch and applies its duty at once.
        assert_eq!(stage.correction_step(60, -60), pair(duty(60), duty(-60)));
        assert_eq!(stage.advance(5), pair(duty(60), duty(-60)));
    }
}

#[test]
fn a_stop_after_a_correction_step_latches_and_ordinary_targets_ramp_from_zero() {
    let mut stage = MotorOutputStage::new();
    assert_eq!(stage.correction_step(60, -60), pair(duty(60), duty(-60)));

    let braked = stage.stop(StopKind::Brake);
    assert_eq!(braked, pair(TrackOutput::Brake, TrackOutput::Brake));
    assert_eq!(stage.advance(1_000), braked);

    let coasted = stage.stop(StopKind::Coast);
    assert_eq!(coasted, ZERO);
    assert_eq!(stage.advance(1_000), ZERO);

    // An ordinary command clears the latch and starts a fresh guarded ramp
    // from zero, not from the stale correction duty.
    assert_eq!(stage.set_targets(100, 100), ZERO);
    assert_eq!(stage.advance(10), pair(duty(40), duty(40)));
}

#[test]
fn an_ordinary_reversal_after_a_correction_step_still_brakes_holds_and_ramps() {
    let mut stage = MotorOutputStage::new();
    assert_eq!(stage.correction_step(60, -60), pair(duty(60), duty(-60)));

    // The left track reverses; the right track keeps its duty. The 120 ms hold
    // spans the stage's 50 ms per-step advance clamp.
    assert_eq!(stage.set_targets(-60, -60), pair(TrackOutput::Brake, duty(-60)));
    assert_eq!(stage.advance(50), pair(TrackOutput::Brake, duty(-60)));
    assert_eq!(stage.advance(50), pair(TrackOutput::Brake, duty(-60)));
    assert_eq!(stage.advance(20), pair(TrackOutput::Brake, duty(-60)));
    assert_eq!(stage.advance(5), pair(duty(-20), duty(-60)));
}

#[test]
fn a_correction_step_cancels_a_pending_reversal_hold_and_applies_immediately() {
    let mut stage = MotorOutputStage::new();
    assert_eq!(stage.set_targets(100, 0), ZERO);
    assert_eq!(stage.advance(25), pair(duty(100), duty(0)));
    assert_eq!(stage.set_targets(-100, 0), pair(TrackOutput::Brake, duty(0)));

    // The explicit correction operation is unshaped: it cancels the hold and
    // applies the requested duty at once.
    assert_eq!(stage.correction_step(-60, 0), pair(duty(-60), duty(0)));
    assert_eq!(stage.advance(5), pair(duty(-60), duty(0)));
}
