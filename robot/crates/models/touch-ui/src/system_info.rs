//! The neutral System Info snapshot the detail pages read.
//!
//! The firmware maps its own sensor, calibration and build state onto
//! [`SystemInfo`] and hands it to the UI; no firmware type crosses this
//! boundary. The snapshot is data-only and [`Copy`]: the rows for a page are
//! built on demand by [`crate::info_page`], never retained here.

pub use link_state::BuildIdentity;

use crate::calibration::CalibrationSummary;

/// The status of one calibration, as shown on the calibration pages.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalibrationStatus {
    /// A calibration is loaded and usable.
    Loaded,
    /// It is not known whether a calibration is loaded.
    Unknown,
    /// No calibration is available.
    Missing,
}

impl CalibrationStatus {
    /// The human-readable label for this status.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Loaded => "Loaded",
            Self::Unknown => "Unknown",
            Self::Missing => "Missing",
        }
    }
}

impl Default for CalibrationStatus {
    /// The conservative default: a calibration whose state is not yet known.
    fn default() -> Self {
        Self::Unknown
    }
}

/// A neutral snapshot of the robot state the System Info pages show.
///
/// Every measurement is `None` until it is read, the build identities start
/// neutral, and the three calibration statuses default to
/// [`CalibrationStatus::Unknown`]. The pages render an unread value as the
/// unknown marker rather than inventing one.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SystemInfo {
    /// Battery level as a percentage, or `None` when unread.
    pub battery_level: Option<u8>,
    /// Pack-terminal voltage in volts, or `None` when unread.
    pub battery_voltage: Option<f32>,
    /// Measured motor rail voltage in volts, or `None` when unread.
    pub rail_voltage: Option<f32>,
    /// The voltage-compensation factor applied to the rail, or `None`.
    pub compensation: Option<f32>,
    /// Age of the rail sample in milliseconds, or `None` when unread.
    pub sample_age_ms: Option<u32>,
    /// The robot's compiled build identity.
    pub robot_identity: BuildIdentity,
    /// The Bridge's latest build identity, or `None` when absent or stale.
    pub bridge_identity: Option<BuildIdentity>,
    /// The link-protocol major version.
    pub protocol_major: u8,
    /// The link-protocol minor version.
    pub protocol_minor: u8,
    /// Motor calibration status.
    pub motor_calibration: CalibrationStatus,
    /// Distance calibration status.
    pub distance_calibration: CalibrationStatus,
    /// DMP compass calibration status.
    pub dmp_calibration: CalibrationStatus,
    /// The applied calibration values the calibration pages show.
    ///
    /// It is retained in Calibration State and published at boot load and on a
    /// successful save, so the UI tick never reads flash.
    pub calibration: CalibrationSummary,
}

impl SystemInfo {
    /// A snapshot with no measurement, neutral identities, protocol `0.0` and
    /// every calibration unknown.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            battery_level: None,
            battery_voltage: None,
            rail_voltage: None,
            compensation: None,
            sample_age_ms: None,
            robot_identity: BuildIdentity {
                version_major: 0,
                version_minor: 0,
                version_patch: 0,
                commit: None,
                dirty: false,
                build_unix: 0,
            },
            bridge_identity: None,
            protocol_major: 0,
            protocol_minor: 0,
            motor_calibration: CalibrationStatus::Unknown,
            distance_calibration: CalibrationStatus::Unknown,
            dmp_calibration: CalibrationStatus::Unknown,
            calibration: CalibrationSummary::empty(),
        }
    }
}

impl Default for SystemInfo {
    /// Equivalent to [`SystemInfo::new`].
    fn default() -> Self {
        Self::new()
    }
}
