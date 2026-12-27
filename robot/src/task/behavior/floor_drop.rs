//! Floor-drop detection behavior handlers.

use defmt::info;
use rangefinder::floor_drop_response;

use crate::{
    system::state::perception,
    task::{
        drive::{InterruptKind, send_drive_interrupt},
        indicators::rgb_led_indicate::update_floor_drop_indicator,
    },
};

/// Handle floor-drop detection status changes.
///
/// The rangefinder task is the sole writer of the `FLOOR_DROP` flag. The event is
/// a queued edge, so the live flag may have changed again by the time this
/// handler runs; [`floor_drop_response`] therefore brakes when either the edge
/// reported a drop or the live flag is set, and only skips the brake on a clear
/// edge with a clear live flag. Both values are logged for diagnosis, and the
/// indicator tracks the live flag. A brake sends a `FloorDropBrake` interrupt to
/// the drive task — braking all motors and stopping the robot before it can drive
/// off the edge. A floor drop brakes in every mode; the drive task decides on the
/// bounded **Floor-Drop Escape** from the brake cause and the live floor
/// snapshot.
pub fn handle_floor_drop_detected(detected: bool) {
    let live = perception::is_floor_drop_detected();
    let response = floor_drop_response(detected, live);
    let state_label = if response.brake { "DETECTED" } else { "CLEAR" };
    info!("Floor drop status: {} (edge={}, live={})", state_label, detected, live);

    update_floor_drop_indicator(response.indicator);

    if response.brake {
        send_drive_interrupt(InterruptKind::FloorDropBrake);
    }
}
