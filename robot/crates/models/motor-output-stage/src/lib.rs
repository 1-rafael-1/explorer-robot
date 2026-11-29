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
//! # The stop latch
//!
//! [`MotorOutputStage::stop`] resets the guard and latches a [`StopKind`]. While
//! latched, [`MotorOutputStage::advance`] does nothing and keeps returning the
//! latched output, so any later shaping tick cannot undo a stop. Any
//! [`MotorOutputStage::set_targets`] call — including zero — clears the latch and
//! resumes a fresh ramp or coast from rest.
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
/// [`set_targets`](Self::set_targets) or [`stop`](Self::stop), and advance the
/// shaping with [`advance`](Self::advance). Each method returns the shaped pair
/// `(left, right)`; there is no separate output getter.
#[derive(Clone, Copy, Debug)]
pub struct MotorOutputStage {
    /// The shaping law for both tracks.
    guard: MotorInrushGuard,
    /// The latched stop, if any. Cleared by `set_targets`.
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
