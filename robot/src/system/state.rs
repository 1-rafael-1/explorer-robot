//! System State Management
//!
//! Manages the robot's global state including:
//! - Shared enums and cross-cutting state modules
//!
//! State is compartmentalized into domain-specific modules, each with its own
//! synchronization. Shared enums live here; domain state lives in dedicated
//! submodules (e.g. `power`, `motion`, `perception`, `calibration`, `activity`,
//! `link`, `boot`, `imu_test`, `rangefinder`, `rangefinder_test`,
//! `motor_enable`, `motor_readout`, `drive_test_readout`, `dmp_cal`,
//! `attitude_cal`).

use defmt::Format;

pub mod activity;
pub mod attitude_cal;
pub mod boot;
pub mod calibration;
pub mod dmp_cal;
pub mod drive_test_readout;
pub mod imu_test;
pub mod link;
pub mod motion;
pub mod motor_enable;
pub mod motor_readout;
pub mod perception;
pub mod power;
pub mod rangefinder;
pub mod rangefinder_test;

/// Calibration data status.
#[derive(Debug, Clone, Copy, Eq, PartialEq, Format)]
pub enum CalibrationStatus {
    /// Calibration data has not been queried yet.
    NotLoaded,
    /// Calibration data was loaded from flash.
    Loaded,
    /// No calibration data exists in flash (needs calibration run).
    NotAvailable,
}
