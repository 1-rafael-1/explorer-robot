//! Host-side integration tests for the Motor Inrush Guard.
//!
//! Every assertion is made through the crate's public API. The expected values
//! come from the shaping contract: a 4 per-mille/ms upward slew, immediate
//! decreases and zero, and a 120 ms reversal brake hold, all driven by
//! caller-supplied elapsed milliseconds.
//!
//! Shaping assertions read the **Shaped Track Output** through
//! [`MotorInrushGuard::outputs`]; the requested target is read through
//! `target_per_mille`.

use motor_inrush_guard::{MAX_DUTY_PER_MILLE, MotorInrushGuard, REVERSAL_HOLD_MS, Track, TrackOutput};

/// A fresh guard with `target` requested on the left track.
const fn left_at(target: i16) -> MotorInrushGuard {
    let mut guard = MotorInrushGuard::new();
    guard.set_target(Track::Left, target);
    guard
}

/// The shaped output for the left track.
fn left_output(guard: &MotorInrushGuard) -> TrackOutput {
    guard.outputs().0
}

/// The shaped output for the right track.
fn right_output(guard: &MotorInrushGuard) -> TrackOutput {
    guard.outputs().1
}

#[test]
fn start_forward_ramps_at_the_duty_slew_limit_and_stops_at_the_target() {
    let mut guard = left_at(100);

    assert_eq!(left_output(&guard), TrackOutput::Duty(0));
    assert_eq!(guard.target_per_mille(Track::Left), 100);

    guard.advance(10);
    assert_eq!(left_output(&guard), TrackOutput::Duty(40));

    guard.advance(15);
    assert_eq!(left_output(&guard), TrackOutput::Duty(100));

    guard.advance(1_000);
    assert_eq!(left_output(&guard), TrackOutput::Duty(100));
}

#[test]
fn start_reverse_ramps_symmetrically() {
    let mut guard = left_at(-100);

    assert_eq!(left_output(&guard), TrackOutput::Duty(0));

    guard.advance(10);
    assert_eq!(left_output(&guard), TrackOutput::Duty(-40));

    guard.advance(15);
    assert_eq!(left_output(&guard), TrackOutput::Duty(-100));

    guard.advance(1_000);
    assert_eq!(left_output(&guard), TrackOutput::Duty(-100));
}

#[test]
fn same_sign_increase_continues_from_the_applied_duty() {
    let mut guard = left_at(100);

    guard.advance(10);
    assert_eq!(left_output(&guard), TrackOutput::Duty(40));

    guard.set_target(Track::Left, 200);
    assert_eq!(guard.target_per_mille(Track::Left), 200);
    assert_eq!(left_output(&guard), TrackOutput::Duty(40));

    guard.advance(5);
    assert_eq!(left_output(&guard), TrackOutput::Duty(60));

    guard.advance(35);
    assert_eq!(left_output(&guard), TrackOutput::Duty(200));
}

#[test]
fn same_sign_decrease_applies_immediately() {
    let mut guard = left_at(100);
    guard.advance(25);
    assert_eq!(left_output(&guard), TrackOutput::Duty(100));

    guard.set_target(Track::Left, 40);
    assert_eq!(left_output(&guard), TrackOutput::Duty(40));

    guard.advance(100);
    assert_eq!(left_output(&guard), TrackOutput::Duty(40));

    let mut ramping = left_at(200);
    ramping.advance(10);
    assert_eq!(left_output(&ramping), TrackOutput::Duty(40));

    ramping.set_target(Track::Left, 30);
    assert_eq!(left_output(&ramping), TrackOutput::Duty(30));
}

#[test]
fn zero_applies_immediately_without_braking() {
    let mut guard = left_at(100);
    guard.advance(25);
    assert_eq!(left_output(&guard), TrackOutput::Duty(100));

    guard.set_target(Track::Left, 0);
    assert_eq!(guard.target_per_mille(Track::Left), 0);
    // A non-braking zero is a zero duty, not a brake.
    assert_eq!(left_output(&guard), TrackOutput::Duty(0));

    guard.advance(100);
    assert_eq!(left_output(&guard), TrackOutput::Duty(0));
}

#[test]
fn reversal_brakes_holds_then_ramps_the_new_direction() {
    let mut guard = left_at(100);
    guard.advance(25);
    assert_eq!(left_output(&guard), TrackOutput::Duty(100));

    guard.set_target(Track::Left, -100);
    assert_eq!(left_output(&guard), TrackOutput::Brake);

    guard.advance(REVERSAL_HOLD_MS - 1);
    assert_eq!(left_output(&guard), TrackOutput::Brake);

    guard.advance(1);
    assert_eq!(left_output(&guard), TrackOutput::Brake);

    guard.advance(5);
    assert_eq!(left_output(&guard), TrackOutput::Duty(-20));

    guard.advance(20);
    assert_eq!(left_output(&guard), TrackOutput::Duty(-100));
}

#[test]
fn reversal_issued_mid_ramp_brakes_immediately() {
    let mut guard = left_at(100);
    guard.advance(5);
    assert_eq!(left_output(&guard), TrackOutput::Duty(20));

    guard.set_target(Track::Left, -50);
    assert_eq!(left_output(&guard), TrackOutput::Brake);

    guard.advance(REVERSAL_HOLD_MS);
    assert_eq!(left_output(&guard), TrackOutput::Brake);

    guard.advance(13);
    assert_eq!(left_output(&guard), TrackOutput::Duty(-50));
}

#[test]
fn retarget_toward_the_new_direction_keeps_the_remaining_hold() {
    let mut guard = left_at(100);
    guard.advance(25);
    guard.set_target(Track::Left, -100);
    assert_eq!(left_output(&guard), TrackOutput::Brake);

    guard.advance(60);
    guard.set_target(Track::Left, -50);
    assert_eq!(guard.target_per_mille(Track::Left), -50);
    assert_eq!(left_output(&guard), TrackOutput::Brake);

    guard.advance(59);
    assert_eq!(left_output(&guard), TrackOutput::Brake);
    guard.advance(1);
    assert_eq!(left_output(&guard), TrackOutput::Brake);

    guard.advance(13);
    assert_eq!(left_output(&guard), TrackOutput::Duty(-50));
}

#[test]
fn retarget_back_to_the_original_direction_cancels_the_hold() {
    let mut guard = left_at(100);
    guard.advance(25);
    guard.set_target(Track::Left, -100);
    guard.advance(60);
    assert_eq!(left_output(&guard), TrackOutput::Brake);

    guard.set_target(Track::Left, 100);
    assert_eq!(left_output(&guard), TrackOutput::Duty(0));

    guard.advance(25);
    assert_eq!(left_output(&guard), TrackOutput::Duty(100));
}

#[test]
fn zero_during_a_reversal_hold_coasts_at_once() {
    let mut guard = left_at(100);
    guard.advance(25);
    guard.set_target(Track::Left, -100);
    assert_eq!(left_output(&guard), TrackOutput::Brake);

    guard.set_target(Track::Left, 0);
    assert_eq!(left_output(&guard), TrackOutput::Duty(0));

    guard.advance(100);
    assert_eq!(left_output(&guard), TrackOutput::Duty(0));
}

#[test]
fn zero_between_opposite_targets_starts_a_fresh_ramp_without_braking() {
    // Only a sign change inside one command is a Reversal Sequence. A zero target
    // coasts at once and erases the direction, so the next opposite command is a
    // start from rest, not a reversal.
    let mut guard = left_at(100);
    guard.advance(25);
    assert_eq!(left_output(&guard), TrackOutput::Duty(100));

    guard.set_target(Track::Left, 0);
    guard.set_target(Track::Left, -100);
    assert_eq!(left_output(&guard), TrackOutput::Duty(0));

    guard.advance(5);
    assert_eq!(left_output(&guard), TrackOutput::Duty(-20));
}

#[test]
fn per_track_state_is_independent() {
    let mut guard = MotorInrushGuard::new();
    guard.set_targets(100, 100);
    guard.advance(25);
    assert_eq!(guard.outputs(), (TrackOutput::Duty(100), TrackOutput::Duty(100)));

    guard.set_target(Track::Left, -100);
    assert_eq!(left_output(&guard), TrackOutput::Brake);
    assert_eq!(right_output(&guard), TrackOutput::Duty(100));

    guard.advance(REVERSAL_HOLD_MS);
    assert_eq!(left_output(&guard), TrackOutput::Brake);
    assert_eq!(right_output(&guard), TrackOutput::Duty(100));

    guard.advance(25);
    assert_eq!(guard.outputs(), (TrackOutput::Duty(-100), TrackOutput::Duty(100)));
}

#[test]
fn reset_returns_both_tracks_to_rest() {
    let mut guard = MotorInrushGuard::new();
    guard.set_targets(100, -200);
    guard.advance(10);
    assert_eq!(guard.outputs(), (TrackOutput::Duty(40), TrackOutput::Duty(-40)));

    guard.set_target(Track::Left, -100);
    assert_eq!(left_output(&guard), TrackOutput::Brake);

    guard.reset();
    assert_eq!(guard.target_per_mille(Track::Left), 0);
    assert_eq!(guard.target_per_mille(Track::Right), 0);
    assert_eq!(guard.outputs(), (TrackOutput::Duty(0), TrackOutput::Duty(0)));

    guard.advance(1_000);
    assert_eq!(guard.outputs(), (TrackOutput::Duty(0), TrackOutput::Duty(0)));
}

#[test]
fn targets_are_clamped_to_the_per_mille_range() {
    let mut forward = left_at(i16::MAX);
    assert_eq!(forward.target_per_mille(Track::Left), MAX_DUTY_PER_MILLE);
    forward.advance(1_000);
    assert_eq!(left_output(&forward), TrackOutput::Duty(MAX_DUTY_PER_MILLE));

    let mut reverse = left_at(i16::MIN);
    assert_eq!(reverse.target_per_mille(Track::Left), -MAX_DUTY_PER_MILLE);
    reverse.advance(1_000);
    assert_eq!(left_output(&reverse), TrackOutput::Duty(-MAX_DUTY_PER_MILLE));

    let mut pair = MotorInrushGuard::new();
    pair.set_targets(i16::MAX, i16::MIN);
    assert_eq!(
        (pair.target_per_mille(Track::Left), pair.target_per_mille(Track::Right)),
        (MAX_DUTY_PER_MILLE, -MAX_DUTY_PER_MILLE)
    );
}

#[test]
fn a_large_elapsed_step_never_overshoots_the_target() {
    let mut guard = left_at(100);
    guard.advance(1_000);
    assert_eq!(left_output(&guard), TrackOutput::Duty(100));

    let mut small = left_at(15);
    small.advance(1_000);
    assert_eq!(left_output(&small), TrackOutput::Duty(15));

    let mut huge = left_at(MAX_DUTY_PER_MILLE);
    huge.advance(u32::MAX);
    assert_eq!(left_output(&huge), TrackOutput::Duty(MAX_DUTY_PER_MILLE));
}

#[test]
fn elapsed_steps_compose_like_one_larger_step() {
    let mut one = left_at(MAX_DUTY_PER_MILLE);
    one.advance(100);

    let mut many = left_at(MAX_DUTY_PER_MILLE);
    for _ in 0..20 {
        many.advance(5);
    }

    assert_eq!(one.outputs(), many.outputs());
    assert_eq!(left_output(&one), TrackOutput::Duty(400));
}

#[test]
fn reversal_hold_consumes_across_steps_like_one_step() {
    let mut one = left_at(100);
    one.advance(25);
    one.set_target(Track::Left, -100);
    one.advance(125);

    let mut many = left_at(100);
    many.advance(25);
    many.set_target(Track::Left, -100);
    for _ in 0..25 {
        many.advance(5);
    }

    assert_eq!(one.outputs(), many.outputs());
    assert_eq!(left_output(&one), TrackOutput::Duty(-20));
}

#[test]
fn output_is_brake_only_while_reversing() {
    // Both tracks driving forward.
    let mut guard = MotorInrushGuard::new();
    guard.set_targets(100, 100);
    guard.advance(25);
    assert_eq!(guard.outputs(), (TrackOutput::Duty(100), TrackOutput::Duty(100)));

    // Only the reversing track brakes; the other track keeps its duty.
    guard.set_target(Track::Left, -100);
    assert_eq!(guard.outputs(), (TrackOutput::Brake, TrackOutput::Duty(100)));

    // The tick that consumes the last of the 120 ms hold but produces no ramp
    // step is still a brake: the brake is not released early.
    guard.advance(REVERSAL_HOLD_MS - 1);
    assert_eq!(guard.outputs(), (TrackOutput::Brake, TrackOutput::Duty(100)));
    guard.advance(1);
    assert_eq!(guard.outputs(), (TrackOutput::Brake, TrackOutput::Duty(100)));

    // The first tick that produces non-zero applied duty releases the brake:
    // 5 ms at 4 per-mille/ms is 20 per-mille in the new direction.
    guard.advance(5);
    assert_eq!(guard.outputs(), (TrackOutput::Duty(-20), TrackOutput::Duty(100)));

    // A zero that is not braking is a zero duty, not a brake.
    guard.set_target(Track::Left, 0);
    assert_eq!(guard.outputs(), (TrackOutput::Duty(0), TrackOutput::Duty(100)));
}

#[test]
fn unshaped_targets_apply_immediately_without_ramping() {
    let mut guard = MotorInrushGuard::new();
    guard.set_targets_unshaped(100, -200);
    assert_eq!(guard.outputs(), (TrackOutput::Duty(100), TrackOutput::Duty(-200)));
    assert_eq!(guard.target_per_mille(Track::Left), 100);
    assert_eq!(guard.target_per_mille(Track::Right), -200);

    guard.advance(5);
    assert_eq!(guard.outputs(), (TrackOutput::Duty(100), TrackOutput::Duty(-200)));

    guard.set_targets_unshaped(0, 0);
    assert_eq!(guard.outputs(), (TrackOutput::Duty(0), TrackOutput::Duty(0)));
}

#[test]
fn unshaped_targets_clamp_and_cancel_a_reversal_hold() {
    let mut guard = left_at(100);
    guard.advance(25);
    guard.set_target(Track::Left, -100);
    assert_eq!(left_output(&guard), TrackOutput::Brake);

    guard.set_targets_unshaped(-50, i16::MAX);
    assert_eq!(
        guard.outputs(),
        (TrackOutput::Duty(-50), TrackOutput::Duty(MAX_DUTY_PER_MILLE))
    );
    guard.advance(5);
    assert_eq!(left_output(&guard), TrackOutput::Duty(-50));
}
