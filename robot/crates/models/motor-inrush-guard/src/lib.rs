//! Pure, hardware-free **Motor Inrush Guard**.
//!
//! A brushed motor at standstill is resistance-limited, so applying the full
//! resolved duty as a step draws an inrush current several times the steady
//! value. This crate bounds that transient without measuring current: every
//! upward change of applied duty is a **Start Ramp** at the **Duty Slew Limit**,
//! same-sign decreases apply at once, and a direction change is a **Reversal
//! Sequence** — brake, hold, then start-ramp the new direction.
//!
//! The model holds two independent per-track states, each with a target duty, the
//! applied duty and a remaining reversal hold. It never reads a clock: the caller
//! supplies elapsed milliseconds to [`MotorInrushGuard::advance`]. Read the result
//! through [`MotorInrushGuard::outputs`], which yields one **Shaped Track Output**
//! per track — a signed logical duty or a brake — so a caller cannot observe a duty
//! while the track is braking. It is `#![no_std]`, allocation-free and depends on
//! no HAL, motor driver or UI code. The `std` feature exists only to enable the
//! host integration tests under `tests/`; the library never links `std`.
//!
//! # Public interface
//!
//! The guard is commanded and read through [`set_targets`](MotorInrushGuard::set_targets),
//! [`set_target`](MotorInrushGuard::set_target), [`advance`](MotorInrushGuard::advance),
//! [`outputs`](MotorInrushGuard::outputs) and [`reset`](MotorInrushGuard::reset), plus
//! [`target_per_mille`](MotorInrushGuard::target_per_mille) for the requested target.
//! There is no separate applied-duty or braking read: the shaped output is the only
//! way to observe what the track will do.
//!
//! [`set_targets_unshaped`](MotorInrushGuard::set_targets_unshaped) is the explicit
//! exception for a **Correction Step**: it clamps each target to both target and
//! applied duty at once and clears any reversal hold. Ordinary motion never calls
//! it; `set_targets` and `set_target` stay shaped.
//!
//! # Units
//!
//! Duties are signed, logical per-mille in `-1000..=1000`. The left motor's
//! inversion is applied only at the hardware write, after this model, so a
//! positive duty means "drive forward" for both tracks here.
//!
//! # The shaping rules
//!
//! - [`set_target`](MotorInrushGuard::set_target) clamps the target to
//!   [`MAX_DUTY_PER_MILLE`]. A target of zero applies at once.
//! - A same-sign decrease applies at once.
//! - An upward change, including a start from zero and a large same-sign
//!   increase, is ramped by [`advance`](MotorInrushGuard::advance) at
//!   [`DUTY_SLEW_PER_MILLE_PER_MS`] of applied duty per elapsed millisecond,
//!   continuing from the current applied duty and never overshooting the target.
//! - A direction change brakes the track at once and holds it for
//!   [`REVERSAL_HOLD_MS`] of elapsed time before ramping the new direction.

#![no_std]
#![warn(missing_docs)]

/// The **Duty Slew Limit**: the maximum upward change of applied duty, in
/// per-mille per elapsed millisecond.
pub const DUTY_SLEW_PER_MILLE_PER_MS: i32 = 4;

/// The **Reversal Sequence** brake hold, in milliseconds, consumed across
/// [`MotorInrushGuard::advance`] calls before the new direction ramps.
pub const REVERSAL_HOLD_MS: u32 = 120;

/// The full applied-duty range, in per-mille, on either side of zero.
pub const MAX_DUTY_PER_MILLE: i16 = 1000;

/// One motor track.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Track {
    /// The left track.
    Left,
    /// The right track.
    Right,
}

/// One track's **Shaped Track Output**: a signed logical duty per-mille, or a
/// brake.
///
/// A track that is braking as part of a **Reversal Sequence** yields
/// [`Brake`](Self::Brake); every other track yields [`Duty`](Self::Duty) of its
/// applied duty. A zero that is not braking is `Duty(0)`, not `Brake`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrackOutput {
    /// A signed logical duty, in per-mille. Zero means coast.
    Duty(i16),
    /// The track is braking as part of a **Reversal Sequence**.
    Brake,
}

/// The Motor Inrush Guard: two independent per-track shaping states.
///
/// Create it with [`new`](Self::new), command it with
/// [`set_target`](Self::set_target) or [`set_targets`](Self::set_targets),
/// advance the shaping with [`advance`](Self::advance), and read one
/// **Shaped Track Output** per track with [`outputs`](Self::outputs). Use
/// [`reset`](Self::reset) to return both tracks to rest. The requested target
/// remains readable through [`target_per_mille`](Self::target_per_mille).
///
/// The shaped output is the only duty read: there are no separate applied-duty
/// or braking accessors, so a caller cannot observe a duty while the track is
/// braking.
#[derive(Clone, Copy, Debug)]
pub struct MotorInrushGuard {
    /// The left track's shaping state.
    left: TrackState,
    /// The right track's shaping state.
    right: TrackState,
}

impl MotorInrushGuard {
    /// A fresh guard with both tracks at target 0, applied 0 and not braking.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            left: TrackState::IDLE,
            right: TrackState::IDLE,
        }
    }

    /// Return both tracks to target 0, applied 0 and no braking.
    pub const fn reset(&mut self) {
        self.left = TrackState::IDLE;
        self.right = TrackState::IDLE;
    }

    /// Set one track's requested duty, in per-mille.
    ///
    /// The target is clamped to [`MAX_DUTY_PER_MILLE`]. A same-sign decrease and
    /// a target of zero take effect immediately; a direction change brakes the
    /// track and begins a reversal hold; an increase is ramped by
    /// [`advance`](Self::advance).
    pub const fn set_target(&mut self, track: Track, target_per_mille: i16) {
        self.state_mut(track).set_target(target_per_mille);
    }

    /// Set both tracks' requested duties, in per-mille, as two
    /// [`set_target`](Self::set_target) calls.
    pub const fn set_targets(&mut self, left: i16, right: i16) {
        self.set_target(Track::Left, left);
        self.set_target(Track::Right, right);
    }

    /// Apply both tracks' requested duties at once without shaping.
    ///
    /// This is the explicit primitive behind the guard-bypassing **Correction
    /// Step**: each target is clamped to [`MAX_DUTY_PER_MILLE`], becomes both the
    /// target and the applied duty, and clears any pending reversal hold or brake.
    /// A zero target coasts at once. Ordinary motion uses
    /// [`set_targets`](Self::set_targets) and stays shaped.
    pub const fn set_targets_unshaped(&mut self, left: i16, right: i16) {
        self.left.set_target_unshaped(left);
        self.right.set_target_unshaped(right);
    }

    /// The requested duty for one track, in per-mille, after clamping.
    #[must_use]
    pub const fn target_per_mille(&self, track: Track) -> i16 {
        self.state(track).target
    }

    /// The **Shaped Track Output** for both tracks as `(left, right)`.
    ///
    /// A braking track yields [`TrackOutput::Brake`]; every other track yields
    /// [`TrackOutput::Duty`] of its applied duty, including an applied duty of
    /// zero.
    #[must_use]
    pub const fn outputs(&self) -> (TrackOutput, TrackOutput) {
        (self.left.output(), self.right.output())
    }

    /// Advance both tracks by `elapsed_ms` milliseconds.
    ///
    /// A remaining reversal hold is consumed first; any leftover time ramps each
    /// track's applied duty toward its target at [`DUTY_SLEW_PER_MILLE_PER_MS`].
    /// Downward movement is never produced here: decreases and zero are already
    /// immediate in [`set_target`](Self::set_target).
    pub fn advance(&mut self, elapsed_ms: u32) {
        self.left.advance(elapsed_ms);
        self.right.advance(elapsed_ms);
    }

    /// The state of one track.
    const fn state(&self, track: Track) -> &TrackState {
        match track {
            Track::Left => &self.left,
            Track::Right => &self.right,
        }
    }

    /// The mutable state of one track.
    const fn state_mut(&mut self, track: Track) -> &mut TrackState {
        match track {
            Track::Left => &mut self.left,
            Track::Right => &mut self.right,
        }
    }
}

impl Default for MotorInrushGuard {
    fn default() -> Self {
        Self::new()
    }
}

/// One track's target, applied duty and remaining reversal hold.
#[derive(Clone, Copy, Debug)]
struct TrackState {
    /// The clamped requested duty, in per-mille.
    target: i16,
    /// The currently applied duty, in per-mille.
    applied: i16,
    /// The remaining reversal hold, in milliseconds.
    hold_ms: u32,
    /// Whether the track is braking as part of a reversal. It stays true from the
    /// reversal command until the new direction first applies non-zero duty.
    braking: bool,
}

impl TrackState {
    /// A track at target 0, applied 0 and not braking.
    const IDLE: Self = Self {
        target: 0,
        applied: 0,
        hold_ms: 0,
        braking: false,
    };

    /// This track's shaped output: a brake while braking, otherwise its applied
    /// duty.
    const fn output(&self) -> TrackOutput {
        if self.braking {
            TrackOutput::Brake
        } else {
            TrackOutput::Duty(self.applied)
        }
    }

    /// Apply a target to this track at once, bypassing every shaping rule.
    const fn set_target_unshaped(&mut self, target_per_mille: i16) {
        let target = clamp_target(target_per_mille);
        self.target = target;
        self.applied = target;
        self.hold_ms = 0;
        self.braking = false;
    }

    /// Apply a new target to this track.
    const fn set_target(&mut self, target_per_mille: i16) {
        let target = clamp_target(target_per_mille);

        if target == 0 {
            self.target = 0;
            self.applied = 0;
            self.hold_ms = 0;
            self.braking = false;
            return;
        }

        if self.hold_ms > 0 {
            // A retarget toward the direction being reversed toward keeps the
            // remaining hold; a retarget back to the original direction cancels
            // it and ramps from the stationary applied duty of zero.
            if !same_sign(target, self.target) {
                self.hold_ms = 0;
                self.braking = false;
                self.applied = 0;
            }
            self.target = target;
            return;
        }

        if self.applied != 0 && !same_sign(target, self.applied) {
            // A direction change: brake now, hold, then ramp the new direction.
            self.target = target;
            self.applied = 0;
            self.hold_ms = REVERSAL_HOLD_MS;
            self.braking = true;
            return;
        }

        // Same sign, or starting from rest. A decrease takes effect now; an
        // increase stays in the target and is ramped by `advance`.
        if self.applied != 0 && magnitude(target) <= magnitude(self.applied) {
            self.applied = target;
        }
        self.target = target;
        self.braking = false;
    }

    /// Consume this track's hold and ramp its applied duty toward its target.
    fn advance(&mut self, elapsed_ms: u32) {
        let mut remaining = elapsed_ms;

        if self.hold_ms > 0 {
            if remaining < self.hold_ms {
                self.hold_ms -= remaining;
                return;
            }
            remaining -= self.hold_ms;
            self.hold_ms = 0;
        }

        let target = i32::from(self.target);
        let applied = i32::from(self.applied);
        let rise = target.abs() - applied.abs();
        if rise <= 0 {
            return;
        }

        let elapsed = i32::try_from(remaining).unwrap_or(i32::MAX);
        let rise_limit = elapsed.saturating_mul(DUTY_SLEW_PER_MILLE_PER_MS);
        let step = rise_limit.min(rise);
        let magnitude = applied.abs() + step;
        let next = if target < 0 { -magnitude } else { magnitude };
        self.applied = i16::try_from(next).unwrap_or(self.target);
        // The new direction has started to produce duty, so the reversal brake is
        // no longer applied.
        if self.applied != 0 {
            self.braking = false;
        }
    }
}

/// Clamp a duty to `-MAX_DUTY_PER_MILLE..=MAX_DUTY_PER_MILLE`.
const fn clamp_target(value: i16) -> i16 {
    if value > MAX_DUTY_PER_MILLE {
        MAX_DUTY_PER_MILLE
    } else if value < -MAX_DUTY_PER_MILLE {
        -MAX_DUTY_PER_MILLE
    } else {
        value
    }
}

/// Whether two non-zero duties point the same way.
const fn same_sign(first: i16, second: i16) -> bool {
    (first > 0) == (second > 0)
}

/// The magnitude of a duty already bounded by [`MAX_DUTY_PER_MILLE`].
const fn magnitude(value: i16) -> i16 {
    if value < 0 { -value } else { value }
}
