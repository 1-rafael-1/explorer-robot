//! Pure, hardware-free **Motor Output Stage**.
//!
//! The **Motor Output Stage** is the output state of the motor driver, stripped
//! of every adapter concern. It owns the **Motor Inrush Guard** (the shaping law),
//! the **Latched Stop** (a brake or coast that a shaping tick cannot undo) and the
//! caller-supplied elapsed advance. Every mutation returns the shaped pair
//! `(left, right)` of [`TrackOutput`] values, so a caller cannot read a stale
//! output or a duty while the track is braking.
//!
//! It knows no clock, hardware, curve, rail or motion state, performs no
//! allocation and is `#![no_std]`. It depends on the guard crate; the guard does
//! not depend on it. The motor driver task reads the elapsed time, resolves the
//! curve and voltage compensation, and writes the returned pair to the pins.
//!
//! # The electrical-output mapping
//!
//! [`electrical_output`] maps one logical **Shaped Track Output** to the
//! electrical output for a track: a [`DirectionState`] and a PWM duty in
//! per-mille. The adapter supplies the track and its hardware polarity constant,
//! so this mapping stays pure and host-testable while the adapter still owns
//! `LEFT_MOTOR_INVERTED`. Left-motor inversion is applied after the logical
//! mapping and leaves a brake unaffected.
//!
//! A [`TrackOutput::Brake`] maps to [`DirectionState::ShortBrake`] with full
//! 1000 per-mille PWM duty. On the TB6612FNG, PWM low puts the outputs in
//! high-impedance Stop even when both direction pins are high, so a real Short
//! Brake needs both direction pins high and PWM high. That full duty is the
//! H-bridge enable for the short, not a motor-speed command: it is produced
//! here, after the stage, and is never scaled by voltage compensation.
//!
//! # The stop latch
//!
//! [`MotorOutputStage::stop`] resets the guard and latches a [`StopKind`]. While
//! latched, [`MotorOutputStage::advance`] does nothing and keeps returning the
//! latched output, so any later shaping tick cannot undo a stop. Any
//! [`MotorOutputStage::set_targets`] call — including zero — clears the latch and
//! resumes a fresh ramp or coast from rest, and the explicit guard-bypassing
//! [`MotorOutputStage::correction_step`] clears it and applies its request at once.
//!
//! # The elapsed clamp
//!
//! The caller supplies the real elapsed milliseconds between shaping ticks.
//! [`MotorOutputStage::advance`] clamps one step to [`MAX_RAMP_STEP_MS`], so a
//! stalled task cannot jump the applied duty in a single write.
//!
//! This crate is `#![no_std]`, allocation-free and clock-free. The `std` feature
//! exists only to enable the host integration tests under `tests/`; the library
//! never links `std`.

#![no_std]
#![warn(missing_docs)]

use motor_inrush_guard::{MotorInrushGuard, TrackOutput};

/// One physical motor track.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Track {
    /// The left track.
    Left,
    /// The right track.
    Right,
}

/// The electrical direction state written to one track's H-bridge.
///
/// This is the electrical vocabulary, not the operator's drive direction:
/// `Forward` and `Reverse` are the two driving states, `Coast` is outputs-off
/// and `ShortBrake` shorts both motor terminals.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DirectionState {
    /// Drive forward: forward direction pin high, backward pin low.
    Forward,
    /// Drive reverse: forward direction pin low, backward pin high.
    Reverse,
    /// Outputs off: both direction pins low and PWM duty 0.
    Coast,
    /// Short both motor terminals: both direction pins high and PWM full duty.
    ShortBrake,
}

/// The full PWM duty in per-mille, used to enable a **Short Brake**.
pub const FULL_DUTY_PER_MILLE: u16 = 1000;

/// One track's electrical output: an H-bridge direction state and a PWM duty.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ElectricalOutput {
    /// The H-bridge direction state.
    pub direction: DirectionState,
    /// The PWM duty in per-mille, `0..=1000`.
    pub duty_per_mille: u16,
}

impl ElectricalOutput {
    /// The signed hardware duty in per-mille for a driving output.
    ///
    /// [`DirectionState::Forward`] is positive, [`DirectionState::Reverse`] is
    /// negative, and the stopped states report zero. The driver's hardware-duty
    /// log reads this single mapping instead of duplicating the inversion.
    #[must_use]
    pub fn signed_duty_per_mille(self) -> i16 {
        let duty = i16::try_from(self.duty_per_mille).unwrap_or(i16::MAX);
        match self.direction {
            DirectionState::Forward => duty,
            DirectionState::Reverse => -duty,
            DirectionState::Coast | DirectionState::ShortBrake => 0,
        }
    }
}

/// Map a logical **Shaped Track Output** to the electrical output of `track`.
///
/// The logical mapping is applied first as if the track had right-motor
/// polarity: a zero [`TrackOutput::Duty`] is [`DirectionState::Coast`], a
/// positive duty is [`DirectionState::Forward`], a negative duty is
/// [`DirectionState::Reverse`], and [`TrackOutput::Brake`] is
/// [`DirectionState::ShortBrake`] at [`FULL_DUTY_PER_MILLE`]. When
/// `left_motor_inverted` is true and `track` is [`Track::Left`], the direction
/// state is inverted after that logical mapping: `Forward` and `Reverse` swap
/// while the duty magnitude is unchanged, and `Coast` and `ShortBrake` are
/// unaffected.
///
/// A duty magnitude is clamped to the full per-mille PWM scale. The full duty of
/// a **Short Brake** is the H-bridge enable, never a voltage-compensated speed
/// command.
#[must_use]
pub const fn electrical_output(output: TrackOutput, track: Track, left_motor_inverted: bool) -> ElectricalOutput {
    let invert = match track {
        Track::Left => left_motor_inverted,
        Track::Right => false,
    };
    match output {
        TrackOutput::Duty(0) => ElectricalOutput {
            direction: DirectionState::Coast,
            duty_per_mille: 0,
        },
        TrackOutput::Duty(duty) => {
            let logical = if duty > 0 {
                DirectionState::Forward
            } else {
                DirectionState::Reverse
            };
            ElectricalOutput {
                direction: if invert { invert_direction(logical) } else { logical },
                duty_per_mille: magnitude_per_mille(duty),
            }
        }
        TrackOutput::Brake => ElectricalOutput {
            direction: DirectionState::ShortBrake,
            duty_per_mille: FULL_DUTY_PER_MILLE,
        },
    }
}

/// Swap the two driving directions, leaving the stopped states unchanged.
const fn invert_direction(direction: DirectionState) -> DirectionState {
    match direction {
        DirectionState::Forward => DirectionState::Reverse,
        DirectionState::Reverse => DirectionState::Forward,
        DirectionState::Coast => DirectionState::Coast,
        DirectionState::ShortBrake => DirectionState::ShortBrake,
    }
}

/// The magnitude of a logical duty, clamped to the full PWM per-mille scale.
const fn magnitude_per_mille(duty: i16) -> u16 {
    let magnitude = duty.unsigned_abs();
    if magnitude > FULL_DUTY_PER_MILLE {
        FULL_DUTY_PER_MILLE
    } else {
        magnitude
    }
}

/// The maximum elapsed time one [`MotorOutputStage::advance`] step may apply, in
/// milliseconds.
///
/// About ten nominal 5 ms shaping ticks, and 200 per-mille at the guard's
/// [`DUTY_SLEW_PER_MILLE_PER_MS`](motor_inrush_guard::DUTY_SLEW_PER_MILLE_PER_MS)
/// of 4 per-mille/ms. A step larger than this is clamped, so a stalled task
/// cannot jump the applied duty in one write.
pub const MAX_RAMP_STEP_MS: u32 = 50;

/// The kind of **Latched Stop** held by the **Motor Output Stage**.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StopKind {
    /// Brake both tracks.
    Brake,
    /// Coast both tracks.
    Coast,
}

/// The **Motor Output Stage**: the guard, the **Latched Stop** and the shaped
/// pair, with no clock or hardware.
///
/// Create it with [`new`](Self::new), command it with
/// [`set_targets`](Self::set_targets), [`correction_step`](Self::correction_step)
/// or [`stop`](Self::stop), and advance the shaping with
/// [`advance`](Self::advance). Each method returns the shaped pair `(left, right)`;
/// there is no separate output getter.
#[derive(Clone, Copy, Debug)]
pub struct MotorOutputStage {
    /// The shaping law for both tracks.
    guard: MotorInrushGuard,
    /// The latched stop, if any. Cleared by `set_targets` or `correction_step`.
    latched: Option<StopKind>,
}

impl Default for MotorOutputStage {
    fn default() -> Self {
        Self::new()
    }
}

impl MotorOutputStage {
    /// A fresh stage with both tracks at rest and no latched stop.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            guard: MotorInrushGuard::new(),
            latched: None,
        }
    }

    /// Clear any latched stop, set both tracks' requested duties, and return the
    /// shaped pair.
    ///
    /// Any call — including zero targets — clears the latch first, so normal
    /// driving resumes from a fresh ramp or coast.
    pub const fn set_targets(&mut self, left: i16, right: i16) -> (TrackOutput, TrackOutput) {
        self.latched = None;
        self.guard.set_targets(left, right);
        self.guard.outputs()
    }

    /// Clear any latched stop, apply both tracks' requested duties immediately,
    /// and return the unshaped pair.
    ///
    /// This is the explicit guard-bypassing **Correction Step** operation: it
    /// reaches the requested duty with no **Start Ramp** and cancels any pending
    /// **Reversal Sequence** hold. A zero request returns coast (`Duty(0)`). Only
    /// the dedicated correction-step path calls it; ordinary
    /// [`set_targets`](Self::set_targets) stays guard-shaped.
    pub const fn correction_step(&mut self, left: i16, right: i16) -> (TrackOutput, TrackOutput) {
        self.latched = None;
        self.guard.set_targets_unshaped(left, right);
        self.guard.outputs()
    }

    /// Reset the guard, latch a stop of `kind`, and return the stopped pair.
    ///
    /// A [`StopKind::Brake`] returns `(Brake, Brake)`; a [`StopKind::Coast`]
    /// returns `(Duty(0), Duty(0))`. The latch persists until the next
    /// [`set_targets`](Self::set_targets).
    pub const fn stop(&mut self, kind: StopKind) -> (TrackOutput, TrackOutput) {
        self.guard.reset();
        self.latched = Some(kind);
        stopped(kind)
    }

    /// Advance the shaping by `elapsed_ms`, clamped to [`MAX_RAMP_STEP_MS`], and
    /// return the shaped pair.
    ///
    /// While a stop is latched this is a no-op and returns the latched output, so
    /// a tick cannot undo the stop.
    pub fn advance(&mut self, elapsed_ms: u32) -> (TrackOutput, TrackOutput) {
        if let Some(kind) = self.latched {
            return stopped(kind);
        }
        self.guard.advance(elapsed_ms.min(MAX_RAMP_STEP_MS));
        self.guard.outputs()
    }
}

/// The shaped pair a latched stop of `kind` returns.
const fn stopped(kind: StopKind) -> (TrackOutput, TrackOutput) {
    match kind {
        StopKind::Brake => (TrackOutput::Brake, TrackOutput::Brake),
        StopKind::Coast => (TrackOutput::Duty(0), TrackOutput::Duty(0)),
    }
}
