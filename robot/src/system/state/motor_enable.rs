//! Motor driver enable state leaf.
//!
//! Publishes the motor driver's applied enable state so every path sees the one
//! hardware truth instead of keeping a private copy. The motor driver task owns
//! the standby pin and is the only writer: it publishes [`DriverEnable::Enabled`]
//! after it sets the pin high at boot, and publishes the applied state after
//! every `SetAllDriversEnable` command. The drive loop, the calibration tasks
//! and the bench routines only read this leaf and send commands through the
//! motor driver; none of them caches or overrides the state.
//!
//! The leaf starts at [`DriverEnable::Standby`], matching the pin's initial low
//! state, so a command that races the boot enable still wakes the drivers. Once
//! the motor driver task has enabled the pin at boot, the published state reads
//! [`DriverEnable::Enabled`].
//!
//! # Lock order
//!
//! `MOTOR_ENABLE` is an independent leaf and is lock-free (an [`AtomicBool`]), so
//! it may be read or written from any context and is never taken with another
//! state lock. See [`crate::system::state::activity`] for the full order.

use core::sync::atomic::{AtomicBool, Ordering};

use drive_core::standby::DriverEnable;

/// Whether the motor driver task has enabled the standby pin.
static MOTOR_ENABLED: AtomicBool = AtomicBool::new(false);

/// Publish the enable state the motor driver task just applied.
///
/// Called only by the motor driver task, after the standby pin write (or the
/// boot pin enable) so the published state never runs ahead of the pin.
pub fn publish(enable: DriverEnable) {
    MOTOR_ENABLED.store(enable.is_enabled(), Ordering::Relaxed);
}

/// Read the motor driver's published enable state.
pub fn get() -> DriverEnable {
    DriverEnable::from_enabled(MOTOR_ENABLED.load(Ordering::Relaxed))
}
