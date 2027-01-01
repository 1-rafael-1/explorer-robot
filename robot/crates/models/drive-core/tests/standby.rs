//! Host tests for the motor-driver enable policy.

use drive_core::standby::{DriverEnable, StandbyPlan, WakePlan, standby_plan, wake_plan};

#[test]
fn movement_wakes_only_from_standby() {
    assert_eq!(wake_plan(DriverEnable::Standby), WakePlan::EnableAndWait);
    assert_eq!(wake_plan(DriverEnable::Enabled), WakePlan::AlreadyEnabled);
}

#[test]
fn standby_disables_only_when_enabled() {
    assert_eq!(standby_plan(DriverEnable::Enabled), StandbyPlan::BrakeCoastDisable);
    assert_eq!(standby_plan(DriverEnable::Standby), StandbyPlan::AlreadyStandby);
}

#[test]
fn enable_commands_publish_the_applied_state() {
    let boot = DriverEnable::BOOT_ENABLED;
    assert_eq!(boot, DriverEnable::Enabled);
    assert!(boot.is_enabled());

    // The calibration disabling the drivers behind the drive loop's back must
    // make the next movement wake them.
    let disabled = boot.after_enable_command(false);
    assert_eq!(disabled, DriverEnable::Standby);
    assert_eq!(wake_plan(disabled), WakePlan::EnableAndWait);

    // The calibration enabling them must make the next Standby park them.
    let re_enabled = disabled.after_enable_command(true);
    assert_eq!(re_enabled, DriverEnable::Enabled);
    assert_eq!(standby_plan(re_enabled), StandbyPlan::BrakeCoastDisable);

    assert_eq!(DriverEnable::from_enabled(true), DriverEnable::Enabled);
    assert_eq!(DriverEnable::from_enabled(false), DriverEnable::Standby);
}
