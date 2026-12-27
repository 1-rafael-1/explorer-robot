//! Pure Floor-Drop Escape decision policy.
//!
//! After a floor-drop brake, the drive may make one bounded automatic move away
//! from the drop. The direction is keyed to the sensor that sees the drop:
//! reverse away from a front drop, forward away from a rear drop. The decision
//! reads the coherent per-sensor reported [`FloorState`] and the pair state, not
//! a held drop flag, so a sensor in an invalid `Unknown` hold never counts as
//! confirmed [`Floor`](FloorState::Floor).

use crate::{FloorDropStatus, FloorState};

/// The travel direction of a Floor-Drop Escape, in the driving vocabulary.
///
/// Forward travels toward the front; reverse travels toward the rear.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EscapeDirection {
    /// Travel toward the front, away from a rear drop.
    Forward,
    /// Travel toward the rear, away from a front drop.
    Reverse,
}

/// Choose the escape direction for a floor-drop brake, if one is allowed.
///
/// Returns [`Some(EscapeDirection::Reverse)`] when only the front sensor reads
/// [`FloorState::Drop`] and the rear currently reads [`FloorState::Floor`];
/// returns [`Some(EscapeDirection::Forward)`] for the mirrored rear-only drop.
/// Every other combination — both dropped, either sensor [`FloorState::Unknown`]
/// or [`FloorState::Drop`] as the opposite sensor, or a pair that is not
/// [`Armed`](crate::PairState::Armed) — returns `None`.
#[must_use]
pub const fn escape_direction(status: FloorDropStatus) -> Option<EscapeDirection> {
    if !status.armed() {
        return None;
    }
    match (status.front, status.rear) {
        (FloorState::Drop, FloorState::Floor) => Some(EscapeDirection::Reverse),
        (FloorState::Floor, FloorState::Drop) => Some(EscapeDirection::Forward),
        _ => None,
    }
}

/// Whether the ongoing escape interlock still holds.
///
/// The pair must still be armed and the sensor opposite the escape direction
/// must still read [`FloorState::Floor`]: the front for a forward escape away
/// from a rear drop, the rear for a reverse escape away from a front drop.
#[must_use]
pub const fn escape_interlock(status: FloorDropStatus, direction: EscapeDirection) -> bool {
    if !status.armed() {
        return false;
    }
    match direction {
        EscapeDirection::Forward => matches!(status.front, FloorState::Floor),
        EscapeDirection::Reverse => matches!(status.rear, FloorState::Floor),
    }
}
