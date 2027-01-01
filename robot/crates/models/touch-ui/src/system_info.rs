//! The neutral System Info snapshot the detail pages read.
//!
//! The firmware maps its own sensor, calibration and build state onto
//! [`SystemInfo`] and hands it to the UI; no firmware type crosses this
//! boundary. The snapshot is data-only and [`Copy`]: the rows for a page are
//! built on demand by [`crate::info_page`], never retained here.

pub use link_state::BuildIdentity;

use crate::{
    calibration::CalibrationSummary,
    rangefinder::{ProtectionState, RangeStatusName},
    sensor::SensorState,
};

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

/// Why the previous run ended, as one label chosen by precedence.
///
/// The boot-time `POWMAN` flags can be set together, so [`ResetCause::from_flags`]
/// reduces them to the single most specific cause the operator needs. The order
/// is watchdog, brownout, power-on, debugger/RUN, glitch, rescue, then unknown.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResetCause {
    /// A watchdog reset (any of the `POWMAN` watchdog sources).
    Watchdog,
    /// A brown-out reset: the supply dipped below the detector threshold.
    Brownout,
    /// A power-on reset.
    PowerOn,
    /// A debugger-requested or RUN-pin reset.
    DebugRun,
    /// A detected clock or supply glitch.
    Glitch,
    /// A rescue reset.
    Rescue,
    /// No flag was set, so the cause is not known.
    Unknown,
}

/// The raw boot reset flags, as the firmware read them once at startup.
///
/// A reset-cause register is naturally a set of independent sticky bits, so the
/// struct is a flag bag rather than a state machine.
#[allow(clippy::struct_excessive_bools)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ResetFlags {
    /// A watchdog reset occurred.
    pub watchdog: bool,
    /// A brown-out reset occurred.
    pub brownout: bool,
    /// A power-on reset occurred.
    pub power_on: bool,
    /// A debugger-requested or RUN-pin reset occurred.
    pub debug_run: bool,
    /// A glitch was detected.
    pub glitch: bool,
    /// A rescue reset occurred.
    pub rescue: bool,
}

impl ResetFlags {
    /// Flags with no cause set.
    #[must_use]
    pub const fn none() -> Self {
        Self {
            watchdog: false,
            brownout: false,
            power_on: false,
            debug_run: false,
            glitch: false,
            rescue: false,
        }
    }
}

impl ResetCause {
    /// Choose the single cause from the raw boot flags.
    ///
    /// `debug_run` combines the debugger-request and RUN-pin flags, which the
    /// panel names together. The first matching cause in precedence order wins.
    #[must_use]
    pub const fn from_flags(flags: ResetFlags) -> Self {
        if flags.watchdog {
            Self::Watchdog
        } else if flags.brownout {
            Self::Brownout
        } else if flags.power_on {
            Self::PowerOn
        } else if flags.debug_run {
            Self::DebugRun
        } else if flags.glitch {
            Self::Glitch
        } else if flags.rescue {
            Self::Rescue
        } else {
            Self::Unknown
        }
    }

    /// The human-readable label, or [`Self::Unknown`] when no cause is known.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Watchdog => "Watchdog",
            Self::Brownout => "Brownout",
            Self::PowerOn => "Power-on",
            Self::DebugRun => "Debug/Run",
            Self::Glitch => "Glitch",
            Self::Rescue => "Rescue",
            Self::Unknown => "Unknown",
        }
    }

    /// Whether the cause is known rather than [`Self::Unknown`].
    #[must_use]
    pub const fn is_known(self) -> bool {
        !matches!(self, Self::Unknown)
    }
}

impl Default for ResetCause {
    /// The conservative default: no cause has been decoded yet.
    fn default() -> Self {
        Self::Unknown
    }
}

/// One rangefinder sensor's neutral summary for the Sensors page.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RangefinderSensorSummary {
    /// The sensor's state within the pair.
    pub state: ProtectionState,
    /// The last valid range in millimetres, or `None` before a reading.
    pub range_mm: Option<u16>,
    /// The decoded Range Status name, or `None` before a reading.
    pub status: Option<RangeStatusName>,
}

/// The rangefinder pair's neutral summary for the Sensors page.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RangefinderPairSummary {
    /// The pair's Floor-Drop Protection state.
    pub pair: ProtectionState,
    /// The front sensor's state, range and status.
    pub front: RangefinderSensorSummary,
    /// The rear sensor's state, range and status.
    pub rear: RangefinderSensorSummary,
}

/// A neutral snapshot of the robot state the System Info pages show.
///
/// Every measurement is `None` until it is read, the build identities start
/// neutral, and the five calibration statuses default to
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
    /// Attitude Zero calibration status.
    pub attitude_calibration: CalibrationStatus,
    /// Drive Tuning calibration status.
    pub drive_tuning_calibration: CalibrationStatus,
    /// The applied calibration values the calibration pages show.
    ///
    /// It is retained in Calibration State and published at boot load and on a
    /// successful save, so the UI tick never reads flash.
    pub calibration: CalibrationSummary,
    /// Uptime in milliseconds, saturating at [`u32::MAX`]; `0` means the uptime
    /// has not been read yet.
    pub uptime_ms: u32,
    /// Why the previous run ended, retained once at boot.
    pub reset_cause: ResetCause,
    /// The `LiDAR` lifecycle state.
    pub lidar: SensorState,
    /// The rangefinder pair summary, or `None` before the pair publishes one.
    pub rangefinder: Option<RangefinderPairSummary>,
    /// The IMU lifecycle state, or `None` until a lifecycle accessor exists.
    pub imu: Option<SensorState>,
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
            attitude_calibration: CalibrationStatus::Unknown,
            drive_tuning_calibration: CalibrationStatus::Unknown,
            calibration: CalibrationSummary::empty(),
            uptime_ms: 0,
            reset_cause: ResetCause::Unknown,
            lidar: SensorState::Off,
            rangefinder: None,
            imu: None,
        }
    }
}

impl Default for SystemInfo {
    /// Equivalent to [`SystemInfo::new`].
    fn default() -> Self {
        Self::new()
    }
}
