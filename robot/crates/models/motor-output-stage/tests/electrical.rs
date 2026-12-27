//! Host-side integration tests for the pure electrical-output mapping and its
//! contract with the **Motor Output Stage**.
//!
//! Every assertion is made through the crate's public interface. The expected
//! electrical states come from the TB6612FNG pin table: `Forward` is forward pin
//! high and backward pin low, `Reverse` is the opposite, `Coast` is both pins low
//! with zero PWM, and `Short Brake` is both pins high with full 1000 per-mille
//! PWM.

use motor_inrush_guard::TrackOutput;
use motor_output_stage::{
    DirectionState, ElectricalOutput, FULL_DUTY_PER_MILLE, MotorOutputStage, StopKind, Track, electrical_output,
};

/// The expected electrical output for a direction state and PWM duty.
const fn output(direction: DirectionState, duty_per_mille: u16) -> ElectricalOutput {
    ElectricalOutput {
        direction,
        duty_per_mille,
    }
}

#[test]
fn positive_duty_maps_to_forward_with_its_magnitude() {
    assert_eq!(
        electrical_output(TrackOutput::Duty(250), Track::Right, false),
        output(DirectionState::Forward, 250)
    );
    assert_eq!(
        electrical_output(TrackOutput::Duty(250), Track::Left, false),
        output(DirectionState::Forward, 250)
    );
    assert_eq!(
        electrical_output(TrackOutput::Duty(1000), Track::Right, true),
        output(DirectionState::Forward, FULL_DUTY_PER_MILLE)
    );
}

#[test]
fn negative_duty_maps_to_reverse_with_its_magnitude() {
    assert_eq!(
        electrical_output(TrackOutput::Duty(-400), Track::Right, false),
        output(DirectionState::Reverse, 400)
    );
    assert_eq!(
        electrical_output(TrackOutput::Duty(-400), Track::Left, false),
        output(DirectionState::Reverse, 400)
    );
}

#[test]
fn zero_duty_maps_to_coast_with_outputs_off() {
    for (track, inverted) in [
        (Track::Left, false),
        (Track::Left, true),
        (Track::Right, false),
        (Track::Right, true),
    ] {
        assert_eq!(
            electrical_output(TrackOutput::Duty(0), track, inverted),
            output(DirectionState::Coast, 0)
        );
    }
}

#[test]
fn brake_maps_to_short_brake_at_full_duty_and_ignores_inversion() {
    for (track, inverted) in [
        (Track::Left, false),
        (Track::Left, true),
        (Track::Right, false),
        (Track::Right, true),
    ] {
        let mapped = electrical_output(TrackOutput::Brake, track, inverted);
        assert_eq!(mapped, output(DirectionState::ShortBrake, FULL_DUTY_PER_MILLE));
        assert_eq!(mapped.duty_per_mille, 1000);
    }
}

#[test]
fn left_motor_inversion_swaps_direction_after_the_logical_mapping() {
    assert_eq!(
        electrical_output(TrackOutput::Duty(300), Track::Left, true),
        output(DirectionState::Reverse, 300)
    );
    assert_eq!(
        electrical_output(TrackOutput::Duty(-300), Track::Left, true),
        output(DirectionState::Forward, 300)
    );
    // The polarity parameter is the left motor's inversion: the right track keeps
    // the logical direction.
    assert_eq!(
        electrical_output(TrackOutput::Duty(300), Track::Right, true),
        output(DirectionState::Forward, 300)
    );
    assert_eq!(
        electrical_output(TrackOutput::Duty(-300), Track::Right, true),
        output(DirectionState::Reverse, 300)
    );
}

#[test]
fn signed_duty_reports_the_hardware_direction_for_the_log() {
    assert_eq!(output(DirectionState::Forward, 300).signed_duty_per_mille(), 300);
    assert_eq!(output(DirectionState::Reverse, 300).signed_duty_per_mille(), -300);
    assert_eq!(output(DirectionState::Coast, 0).signed_duty_per_mille(), 0);
    assert_eq!(output(DirectionState::ShortBrake, 1_000).signed_duty_per_mille(), 0);
    assert_eq!(
        electrical_output(TrackOutput::Duty(500), Track::Left, true).signed_duty_per_mille(),
        -500
    );
}

#[test]
fn duty_magnitude_is_clamped_to_the_full_pwm_scale() {
    assert_eq!(
        electrical_output(TrackOutput::Duty(i16::MAX), Track::Right, false),
        output(DirectionState::Forward, FULL_DUTY_PER_MILLE)
    );
    assert_eq!(
        electrical_output(TrackOutput::Duty(i16::MIN), Track::Right, false),
        output(DirectionState::Reverse, FULL_DUTY_PER_MILLE)
    );
}

#[test]
fn brake_stop_maps_to_short_brake_at_full_duty() {
    let mut stage = MotorOutputStage::new();
    stage.set_targets(100, 100);
    let _ = stage.advance(25);

    let (left, right) = stage.stop(StopKind::Brake);
    assert_eq!(
        electrical_output(left, Track::Left, true),
        output(DirectionState::ShortBrake, FULL_DUTY_PER_MILLE)
    );
    assert_eq!(
        electrical_output(right, Track::Right, false),
        output(DirectionState::ShortBrake, FULL_DUTY_PER_MILLE)
    );

    // The latched stop keeps mapping to Short Brake on later ticks.
    let (left, right) = stage.advance(1_000);
    assert_eq!(
        electrical_output(left, Track::Left, true),
        output(DirectionState::ShortBrake, FULL_DUTY_PER_MILLE)
    );
    assert_eq!(
        electrical_output(right, Track::Right, false),
        output(DirectionState::ShortBrake, FULL_DUTY_PER_MILLE)
    );
}

#[test]
fn coast_stop_maps_to_coast_with_outputs_off() {
    let mut stage = MotorOutputStage::new();
    stage.set_targets(100, 100);
    let _ = stage.advance(25);

    let (left, right) = stage.stop(StopKind::Coast);
    for (logical, track, inverted) in [(left, Track::Left, true), (right, Track::Right, false)] {
        assert_eq!(
            electrical_output(logical, track, inverted),
            output(DirectionState::Coast, 0)
        );
    }
}

#[test]
fn reversal_hold_maps_to_short_brake_and_ramps_only_after_it() {
    let mut stage = MotorOutputStage::new();
    stage.set_targets(100, 0);
    let _ = stage.advance(25);

    // Reversing the left track starts with a Short Brake hold.
    let (left, _) = stage.set_targets(-100, 0);
    assert_eq!(
        electrical_output(left, Track::Left, false),
        output(DirectionState::ShortBrake, FULL_DUTY_PER_MILLE)
    );

    // The 120 ms hold is consumed across the stage's 50 ms per-step clamp and
    // keeps Short Brake throughout.
    let (left, _) = stage.advance(50);
    assert_eq!(
        electrical_output(left, Track::Left, false),
        output(DirectionState::ShortBrake, FULL_DUTY_PER_MILLE)
    );
    let (left, _) = stage.advance(50);
    assert_eq!(
        electrical_output(left, Track::Left, false),
        output(DirectionState::ShortBrake, FULL_DUTY_PER_MILLE)
    );
    let (left, _) = stage.advance(20);
    assert_eq!(
        electrical_output(left, Track::Left, false),
        output(DirectionState::ShortBrake, FULL_DUTY_PER_MILLE)
    );

    // Only the next ramp tick moves to the new direction: 5 ms at 4 per-mille/ms.
    let (left, _) = stage.advance(5);
    assert_eq!(
        electrical_output(left, Track::Left, false),
        output(DirectionState::Reverse, 20)
    );
}

#[test]
fn a_correction_step_maps_through_the_same_electrical_output_and_left_inversion() {
    let mut stage = MotorOutputStage::new();
    let (left, right) = stage.correction_step(60, -60);

    // Left inversion applies after the logical mapping; the right track keeps
    // its logical direction.
    assert_eq!(
        electrical_output(left, Track::Left, true),
        output(DirectionState::Reverse, 60)
    );
    assert_eq!(
        electrical_output(right, Track::Right, true),
        output(DirectionState::Reverse, 60)
    );
    assert_eq!(
        electrical_output(left, Track::Left, false),
        output(DirectionState::Forward, 60)
    );
    assert_eq!(electrical_output(left, Track::Left, true).signed_duty_per_mille(), -60);

    // A zero correction step maps to outputs-off coast on both tracks.
    let (left, right) = stage.correction_step(0, 0);
    assert_eq!(
        electrical_output(left, Track::Left, true),
        output(DirectionState::Coast, 0)
    );
    assert_eq!(
        electrical_output(right, Track::Right, true),
        output(DirectionState::Coast, 0)
    );
}
