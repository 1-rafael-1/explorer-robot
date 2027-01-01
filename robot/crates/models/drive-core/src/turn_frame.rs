//! The anchored heading frame of one `RotateExact` main phase.
//!
//! The main phase in [`crate::rotation`] owns this anchored frame: the relative
//! command angle, the start and target yaw, the direction sign convention,
//! ±180° wrapping, the remaining error and the single `RotateExact` telemetry
//! builder. **Fine Correction** does not run over this frame; it is seeded with
//! an absolute heading target by its own handoff and returns a generic terminal
//! result for the owning phase to wrap in its telemetry.
//!
//! The frame is pure state: it reads no clock, starts no sensor and allocates
//! nothing.

use drive_geometry::angle::normalize_angle_deg;

use crate::{CompletionTelemetry, RotationDirection};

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
