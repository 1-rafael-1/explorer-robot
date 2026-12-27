//! The shared heading frame of one `RotateExact` turn.
//!
//! The stationary turn has two control phases — the main phase in
//! [`crate::rotation`] and the **Fine Correction** phase in
//! [`crate::correction`] — but one heading frame. This module owns the anchored
//! start and target yaw, the direction sign convention, ±180° wrapping, the
//! remaining error and its sign, and the single `RotateExact` telemetry
//! builder, so the two phases cannot carry divergent copies of the same
//! arithmetic.
//!
//! The frame is pure state: it reads no clock, starts no sensor and allocates
//! nothing.

use drive_geometry::angle::normalize_angle_deg;

use crate::{CompletionTelemetry, RotationDirection};

/// How an exactly zero remaining error is signed.
///
/// The main phase's while-moving flip detector reads zero as positive
/// (`remaining >= 0.0`), while Fine Correction reads zero as negative
/// (`remaining > 0.0`) so an on-target sample is never counted as an
/// undershoot. Both conventions are preserved explicitly rather than merged.
#[derive(Debug, Clone, Copy, Eq, PartialEq)]
pub enum ZeroSign {
    /// Exactly zero reads as positive (`remaining >= 0.0`).
    Positive,
    /// Exactly zero reads as negative (`remaining > 0.0`).
    Negative,
}

/// The track travel accumulated over one turn, for `RotateExact` telemetry.
///
/// Every field stays `None` when no encoder sample was observed.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct TrackTravel {
    /// Signed sprocket revolutions accumulated on the left track.
    pub left_revs: Option<f32>,
    /// Signed sprocket revolutions accumulated on the right track.
    pub right_revs: Option<f32>,
    /// Signed encoder pulse counts accumulated on the left track.
    pub left_counts: Option<i32>,
    /// Signed encoder pulse counts accumulated on the right track.
    pub right_counts: Option<i32>,
}

/// The heading frame of one `RotateExact` turn.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TurnFrame {
    /// Target rotation angle in degrees, from the command.
    target_angle: f32,
    /// Direction of rotation.
    direction: RotationDirection,
    /// Absolute yaw at the start of the maneuver, set on the first sample.
    start_yaw: Option<f32>,
    /// Absolute target yaw, anchored on the first sample.
    target_yaw: Option<f32>,
    /// Newest measured yaw in degrees.
    last_yaw: Option<f32>,
}

impl TurnFrame {
    /// Create an unanchored frame for a turn of `target_angle` degrees in
    /// `direction`.
    #[must_use]
    pub const fn new(target_angle: f32, direction: RotationDirection) -> Self {
        Self {
            target_angle,
            direction,
            start_yaw: None,
            target_yaw: None,
            last_yaw: None,
        }
    }

    /// Anchor the frame on the first sample and record `yaw_deg` as the newest
    /// yaw.
    pub const fn observe(&mut self, yaw_deg: f32) {
        if self.start_yaw.is_none() {
            self.start_yaw = Some(yaw_deg);
            self.target_yaw = Some(match self.direction {
                RotationDirection::Clockwise => normalize_angle_deg(yaw_deg - self.target_angle),
                RotationDirection::CounterClockwise => normalize_angle_deg(yaw_deg + self.target_angle),
            });
        }
        self.last_yaw = Some(yaw_deg);
    }

    /// Direction of the original turn.
    #[must_use]
    pub const fn direction(&self) -> RotationDirection {
        self.direction
    }

    /// Absolute target yaw, anchored on the first sample.
    #[cfg(feature = "trace")]
    #[must_use]
    pub const fn target_yaw(&self) -> Option<f32> {
        self.target_yaw
    }

    /// Newest measured yaw, if a sample has been observed.
    #[must_use]
    pub const fn last_yaw(&self) -> Option<f32> {
        self.last_yaw
    }

    /// The signed remaining angle to the target (degrees).
    ///
    /// Positive means the turn still needs to move in the commanded direction
    /// (undershoot); negative means it has gone past the target (overshoot).
    /// Returns `target_angle` until the first sample anchors the frame.
    #[must_use]
    pub const fn remaining(&self) -> f32 {
        match (self.last_yaw, self.target_yaw) {
            (Some(yaw_deg), Some(_)) => self.remaining_at(yaw_deg),
            _ => self.target_angle,
        }
    }

    /// The signed remaining error at `yaw_deg` relative to the anchored target,
    /// in degrees.
    #[must_use]
    pub const fn remaining_at(&self, yaw_deg: f32) -> f32 {
        let Some(target_yaw) = self.target_yaw else {
            return self.target_angle;
        };
        let diff = normalize_angle_deg(yaw_deg - target_yaw);
        match self.direction {
            RotationDirection::Clockwise => diff,
            RotationDirection::CounterClockwise => -diff,
        }
    }

    /// The absolute yaw at which the signed `remaining_deg` error is zero.
    ///
    /// The frame must be anchored; Fine Correction only calls this after the
    /// handoff.
    #[cfg(feature = "trace")]
    #[must_use]
    pub const fn yaw_for_remaining(&self, remaining_deg: f32) -> f32 {
        let target_yaw = match self.target_yaw {
            Some(target_yaw) => target_yaw,
            None => 0.0,
        };
        match self.direction {
            RotationDirection::Clockwise => normalize_angle_deg(target_yaw + remaining_deg),
            RotationDirection::CounterClockwise => normalize_angle_deg(target_yaw - remaining_deg),
        }
    }

    /// The sign of the current remaining error with the requested zero
    /// convention.
    #[must_use]
    pub const fn error_sign(&self, zero_sign: ZeroSign) -> i8 {
        let remaining = self.remaining();
        let positive = match zero_sign {
            ZeroSign::Positive => remaining >= 0.0,
            ZeroSign::Negative => remaining > 0.0,
        };
        if positive { 1 } else { -1 }
    }

    /// Build the `RotateExact` completion telemetry for this turn.
    ///
    /// This is the single place that constructs the telemetry variant; the
    /// final heading values and duration come from the phase that ended the
    /// turn, and the accumulated track travel from the owning rotation state.
    #[must_use]
    pub const fn telemetry(
        &self,
        final_yaw_deg: f32,
        angle_error_deg: f32,
        duration_ms: u64,
        travel: TrackTravel,
    ) -> CompletionTelemetry {
        CompletionTelemetry::RotateExact {
            start_yaw_deg: self.start_yaw,
            final_yaw_deg,
            angle_error_deg,
            duration_ms,
            achieved_left_revs: travel.left_revs,
            achieved_right_revs: travel.right_revs,
            achieved_left_counts: travel.left_counts,
            achieved_right_counts: travel.right_counts,
        }
    }
}
