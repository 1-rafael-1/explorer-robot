//! Pure floor-drop event response policy.
//!
//! The rangefinder task raises `FloorDropDetected` on both transitions of the
//! aggregate flag. The behaviour handler receives the edge after it was queued,
//! so the live flag may have changed again before the handler runs. The brake
//! decision therefore combines the queued edge with the live flag: either a
//! detected edge or a currently set flag is enough to brake, so a rapid
//! drop/recover or a stale clear edge cannot suppress the safety interrupt.

/// The behaviour handler's response to one `FloorDropDetected` event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FloorDropResponse {
    /// Whether to send `FloorDropBrake` (the effective detection decision).
    pub brake: bool,
    /// Whether the indicator should show a floor drop. Tracks the live flag so
    /// a transient detected edge whose flag already cleared does not leave the
    /// indicator stuck on.
    pub indicator: bool,
}

/// Decide how the floor-drop behaviour handler reacts to an event.
///
/// `edge` is the value carried by the queued `FloorDropDetected` event and
/// `live` is the aggregate floor-drop flag read when the handler runs.
///
/// The brake decision is `edge || live`: a detected edge must always brake even
/// if the live flag already cleared, and a stale clear edge must still brake
/// when the live flag has re-set. Only a clear edge with a clear live flag
/// skips the brake. The indicator follows `live` because it should show the
/// sensor's current state, not a transient queued edge.
#[must_use]
pub const fn floor_drop_response(edge: bool, live: bool) -> FloorDropResponse {
    FloorDropResponse {
        brake: edge || live,
        indicator: live,
    }
}
