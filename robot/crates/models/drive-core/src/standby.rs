//! Motor-driver enable policy shared by the drive and calibration paths.
//!
//! The motor driver task owns the standby pin and is the only writer of the
//! published [`DriverEnable`] state: it enables the pin at boot after the first
//! motor-rail reading and publishes every applied `SetAllDriversEnable`
//! command. All other paths read that published state instead of keeping a
//! private copy, so a calibration that toggles the drivers cannot leave the
//! drive loop believing the opposite.
//!
//! This module is the pure decision layer over that state: whether a movement
//! action must send enable and wait the wake delay, and whether a Standby action
//! must brake, coast and disable the drivers. The firmware only performs the
//! commands the plan selects.

/// The motor driver's published enable state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DriverEnable {
    /// The standby pin is low and both driver halves are off.
    Standby,
    /// The standby pin is high and the drivers are enabled.
    Enabled,
}

impl DriverEnable {
    /// The state the motor driver task publishes after enabling the pin at boot.
    pub const BOOT_ENABLED: Self = Self::Enabled;

    /// The state after a `SetAllDriversEnable { enabled }` command is applied.
    #[must_use]
    pub const fn after_enable_command(self, enabled: bool) -> Self {
        if enabled { Self::Enabled } else { Self::Standby }
    }

    /// The state for a boolean enable flag.
    #[must_use]
    pub const fn from_enabled(enabled: bool) -> Self {
        if enabled { Self::Enabled } else { Self::Standby }
    }

    /// Whether the drivers are currently enabled.
    #[must_use]
    pub const fn is_enabled(self) -> bool {
        matches!(self, Self::Enabled)
    }
}

/// What a movement action must do to prepare the motor drivers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WakePlan {
    /// The drivers are already enabled: send no enable command and skip the
    /// wake delay.
    AlreadyEnabled,
    /// The drivers are in standby: send enable and wait the wake delay.
    EnableAndWait,
}

/// What a Standby action must do to park the motor drivers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StandbyPlan {
    /// The drivers are already in standby: nothing to send.
    AlreadyStandby,
    /// Brake, coast and disable the drivers.
    BrakeCoastDisable,
}

/// Plan the wake for a movement action from the published enable state.
#[must_use]
pub const fn wake_plan(enable: DriverEnable) -> WakePlan {
    match enable {
        DriverEnable::Standby => WakePlan::EnableAndWait,
        DriverEnable::Enabled => WakePlan::AlreadyEnabled,
    }
}

/// Plan a Standby action from the published enable state.
#[must_use]
pub const fn standby_plan(enable: DriverEnable) -> StandbyPlan {
    match enable {
        DriverEnable::Standby => StandbyPlan::AlreadyStandby,
        DriverEnable::Enabled => StandbyPlan::BrakeCoastDisable,
    }
}
