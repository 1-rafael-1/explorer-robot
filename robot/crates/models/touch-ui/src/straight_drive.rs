//! The neutral Straight Drive readout and Result Report formatting.
//!
//! The Straight Drive task publishes one [`StraightDriveReadout`] while its
//! countdown and two legs run, and one [`StraightDriveSummary`] when the run
//! completes and the panel holds its Result Report. This module owns the
//! labels, units, placeholders, derived values and row formatting; the firmware
//! only maps completion telemetry into these neutral values. No display string
//! crosses the boundary in the other direction.
//!
//! The numbers are robot-estimated and unjudged. A missing or non-finite value
//! renders `--`, never `0`, so unavailable data cannot be mistaken for a perfect
//! result. The report fits the status panel's readout area in one screen; each
//! row is a single full-width line.
//!
//! # Live readout
//!
//! [`StraightDriveReadout`] carries the current [`StraightDrivePhase`], which
//! names the countdown, either leg, its settle and the final coast, and its
//! progress percentage. The running screen draws the same phase and percent in
//! the Activity state and its progress bar.
//!
//! # Result Report
//!
//! [`StraightDriveSummary`] carries the two leg results. Each leg's achieved
//! average is the mean of its left and right track distances, its signed error
//! is achieved minus target, and its heading error is the normalised difference
//! between the leg's reference and final yaw. The Return line is the forward
//! achieved average minus the reverse achieved average, and the final heading
//! line compares the reverse leg's final yaw with the forward leg's reference
//! yaw, normalised into (−180, 180].

use crate::buffer::TextBuf;

/// The number of rows the live Straight Drive readout draws.
pub const LIVE_ROWS: usize = 2;

/// The number of rows the Straight Drive Result Report draws.
///
/// One robot-estimate line, four rows per leg for Forward and Reverse, the
/// Return line and the final heading line. Eleven rows fit the status panel's
/// readout area at the same density as a Basic Motor Test Result Report.
pub const REPORT_ROWS: usize = 11;

/// A phase of the Straight Drive run, as the live running screen names it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StraightDrivePhase {
    /// The five-second countdown before the first leg.
    Countdown,
    /// The forward 150 cm leg.
    Forward,
    /// The brake and settle after the forward leg.
    SettleForward,
    /// The reverse 150 cm leg.
    Reverse,
    /// The brake and settle after the reverse leg.
    SettleReverse,
    /// The final coast that leaves the robot freewheel.
    Coast,
}

impl StraightDrivePhase {
    /// The operator-facing phase label the running screen and Activity state use.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Countdown => "Countdown",
            Self::Forward => "Forward 150 cm",
            Self::SettleForward => "Settle after forward",
            Self::Reverse => "Reverse 150 cm",
            Self::SettleReverse => "Settle after reverse",
            Self::Coast => "Coasting",
        }
    }

    /// The progress through the test this phase reports, in percent.
    #[must_use]
    pub const fn progress_percent(self) -> u8 {
        match self {
            Self::Countdown => 0,
            Self::Forward => 20,
            Self::SettleForward => 40,
            Self::Reverse => 60,
            Self::SettleReverse => 80,
            Self::Coast => 100,
        }
    }
}

/// The neutral live Straight Drive Readout.
///
/// [`StraightDriveReadout::waiting`] is the state before the task publishes its
/// first phase; [`StraightDriveReadout::with_phase`] names the current phase
/// and its progress. The running screen draws the two rows from
/// [`StraightDriveReadout::row`], so the model owns the labels and formatting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct StraightDriveReadout {
    /// The phase currently running, or `None` before the run publishes one.
    phase: Option<StraightDrivePhase>,
}

impl StraightDriveReadout {
    /// A readout with no phase yet: both rows render placeholders.
    #[must_use]
    pub const fn waiting() -> Self {
        Self { phase: None }
    }

    /// A readout naming `phase` as the phase currently running.
    #[must_use]
    pub const fn with_phase(phase: StraightDrivePhase) -> Self {
        Self { phase: Some(phase) }
    }

    /// The phase currently running, if one has been published.
    #[must_use]
    pub const fn phase(&self) -> Option<StraightDrivePhase> {
        self.phase
    }

    /// Formatted live row `index`, in draw order: the current phase and its
    /// progress percentage. Out-of-range indices return an empty row.
    #[must_use]
    pub fn row(&self, index: usize) -> TextBuf {
        let mut row = TextBuf::new();
        match (self.phase, index) {
            (Some(phase), 0) => row.fill(format_args!("Phase  {}", phase.label())),
            (Some(phase), 1) => row.fill(format_args!("Progress  {}%", phase.progress_percent())),
            (None, 0) => row.fill(format_args!("Phase  --")),
            (None, 1) => row.fill(format_args!("Progress  --")),
            _ => {}
        }
        row
    }
}

/// One completed Straight Drive leg, mapped from the completion telemetry.
///
/// Every field is optional so missing telemetry renders the `--` placeholder
/// rather than a zero. The achieved average, signed error and heading error are
/// derived by this model; the firmware only fills the measured values.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StraightDriveLegResult {
    /// The commanded target distance, in centimetres.
    pub target_cm: Option<f32>,
    /// The left track's achieved distance, in centimetres.
    pub achieved_left_cm: Option<f32>,
    /// The right track's achieved distance, in centimetres.
    pub achieved_right_cm: Option<f32>,
    /// The leg's duration, in milliseconds.
    pub duration_ms: Option<u64>,
    /// The controller's heading reference at the start of the leg, in degrees.
    pub reference_yaw_deg: Option<f32>,
    /// The controller's heading at the end of the leg, in degrees.
    pub final_yaw_deg: Option<f32>,
}

impl StraightDriveLegResult {
    /// A leg with no measured values yet.
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            target_cm: None,
            achieved_left_cm: None,
            achieved_right_cm: None,
            duration_ms: None,
            reference_yaw_deg: None,
            final_yaw_deg: None,
        }
    }

    /// The achieved distance averaged across both tracks, in centimetres.
    ///
    /// `None` unless both tracks have a finite achieved distance.
    #[must_use]
    pub fn achieved_average_cm(&self) -> Option<f32> {
        let left = finite(self.achieved_left_cm)?;
        let right = finite(self.achieved_right_cm)?;
        Some(left.midpoint(right))
    }

    /// The signed distance error (achieved minus target), in centimetres.
    #[must_use]
    pub fn signed_error_cm(&self) -> Option<f32> {
        let target = finite(self.target_cm)?;
        let achieved = self.achieved_average_cm()?;
        Some(achieved - target)
    }

    /// The signed heading error (final minus reference yaw), normalised into
    /// (−180, 180].
    #[must_use]
    pub fn heading_error_deg(&self) -> Option<f32> {
        let reference = finite(self.reference_yaw_deg)?;
        let final_yaw = finite(self.final_yaw_deg)?;
        Some(normalize_angle_deg(final_yaw - reference))
    }
}

/// The Result Report of a completed Straight Drive.
///
/// It carries the forward and reverse leg results and derives the Return line,
/// the final-versus-initial heading and every formatted row. The report is
/// unjudged and robot-estimated; no row carries a pass/fail verdict.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StraightDriveSummary {
    /// The forward leg's result.
    forward: StraightDriveLegResult,
    /// The reverse leg's result.
    reverse: StraightDriveLegResult,
}

impl StraightDriveSummary {
    /// A report with no leg results: every measured row renders `--`.
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            forward: StraightDriveLegResult::empty(),
            reverse: StraightDriveLegResult::empty(),
        }
    }

    /// The same report with the forward leg's result.
    #[must_use]
    pub const fn with_forward(mut self, leg: StraightDriveLegResult) -> Self {
        self.forward = leg;
        self
    }

    /// The same report with the reverse leg's result.
    #[must_use]
    pub const fn with_reverse(mut self, leg: StraightDriveLegResult) -> Self {
        self.reverse = leg;
        self
    }

    /// The forward leg's result.
    #[must_use]
    pub const fn forward(&self) -> StraightDriveLegResult {
        self.forward
    }

    /// The reverse leg's result.
    #[must_use]
    pub const fn reverse(&self) -> StraightDriveLegResult {
        self.reverse
    }

    /// The forward-minus-reverse achieved distance, in centimetres.
    ///
    /// `None` unless both legs have a finite achieved average.
    #[must_use]
    pub fn return_cm(&self) -> Option<f32> {
        let forward = self.forward.achieved_average_cm()?;
        let reverse = self.reverse.achieved_average_cm()?;
        Some(forward - reverse)
    }

    /// The final heading compared with the initial heading, in degrees,
    /// normalised into (−180, 180].
    ///
    /// The initial heading is the forward leg's reference yaw and the final
    /// heading is the reverse leg's final yaw.
    #[must_use]
    pub fn final_heading_deg(&self) -> Option<f32> {
        let initial = finite(self.forward.reference_yaw_deg)?;
        let final_yaw = finite(self.reverse.final_yaw_deg)?;
        Some(normalize_angle_deg(final_yaw - initial))
    }

    /// Formatted Result Report row `index`, in draw order. Out-of-range indices
    /// return an empty row.
    #[must_use]
    pub fn row(&self, index: usize) -> TextBuf {
        match index {
            0 => line(format_args!("Robot-estimated; unjudged")),
            1 => Self::target_row("Forward", &self.forward),
            2 => Self::average_row(&self.forward),
            3 => Self::track_row(&self.forward),
            4 => Self::timing_row(&self.forward),
            5 => Self::target_row("Reverse", &self.reverse),
            6 => Self::average_row(&self.reverse),
            7 => Self::track_row(&self.reverse),
            8 => Self::timing_row(&self.reverse),
            9 => {
                let value = signed_cm(self.return_cm());
                line(format_args!("Return {} (fwd - rev)", value.as_str()))
            }
            10 => {
                let value = signed_deg(self.final_heading_deg());
                line(format_args!("Heading vs start {}", value.as_str()))
            }
            _ => TextBuf::new(),
        }
    }

    /// The target line for one leg.
    fn target_row(label: &str, leg: &StraightDriveLegResult) -> TextBuf {
        let target = cm(leg.target_cm);
        line(format_args!("{label} target {}", target.as_str()))
    }

    /// The achieved-average and signed-error line for one leg.
    fn average_row(leg: &StraightDriveLegResult) -> TextBuf {
        let average = cm(leg.achieved_average_cm());
        let error = signed_cm(leg.signed_error_cm());
        line(format_args!("  avg {}  err {}", average.as_str(), error.as_str()))
    }

    /// The left and right track-distance line for one leg.
    fn track_row(leg: &StraightDriveLegResult) -> TextBuf {
        let left = cm(leg.achieved_left_cm);
        let right = cm(leg.achieved_right_cm);
        line(format_args!("  L {}  R {}", left.as_str(), right.as_str()))
    }

    /// The duration and heading-error line for one leg.
    fn timing_row(leg: &StraightDriveLegResult) -> TextBuf {
        let duration = duration(leg.duration_ms);
        let heading = signed_deg(leg.heading_error_deg());
        line(format_args!("  dur {}  hdg {}", duration.as_str(), heading.as_str()))
    }
}

/// A finite value, or `None` when it is absent or not a usable number.
const fn finite(value: Option<f32>) -> Option<f32> {
    match value {
        Some(number) if number.is_finite() => Some(number),
        _ => None,
    }
}

/// Normalise an angle in degrees into (−180, 180].
fn normalize_angle_deg(degrees: f32) -> f32 {
    let mut normalized = degrees % 360.0;
    if normalized > 180.0 {
        normalized -= 360.0;
    } else if normalized <= -180.0 {
        normalized += 360.0;
    }
    if normalized == 0.0 { 0.0 } else { normalized }
}

/// Collapse values that round to zero at one decimal place into positive zero,
/// so a tiny negative residual never prints as `-0.0`.
fn display_zero(value: f32) -> f32 {
    if value.abs() < 0.05 { 0.0 } else { value }
}

/// Format a distance in centimetres with one decimal, or `--` when absent.
fn cm(value: Option<f32>) -> TextBuf {
    finite(value).map(display_zero).map_or_else(placeholder, |value| {
        let mut cell = TextBuf::new();
        cell.fill(format_args!("{value:.1} cm"));
        cell
    })
}

/// Format a signed distance in centimetres, or `--` when absent.
fn signed_cm(value: Option<f32>) -> TextBuf {
    match finite(value).map(display_zero) {
        Some(value) if value > 0.0 => {
            let mut cell = TextBuf::new();
            cell.fill(format_args!("+{value:.1} cm"));
            cell
        }
        Some(value) => {
            let mut cell = TextBuf::new();
            cell.fill(format_args!("{value:.1} cm"));
            cell
        }
        None => placeholder(),
    }
}

/// Format a signed angle in degrees with one decimal, or `--` when absent.
fn signed_deg(value: Option<f32>) -> TextBuf {
    match finite(value).map(display_zero) {
        Some(value) if value > 0.0 => {
            let mut cell = TextBuf::new();
            cell.fill(format_args!("+{value:.1} deg"));
            cell
        }
        Some(value) => {
            let mut cell = TextBuf::new();
            cell.fill(format_args!("{value:.1} deg"));
            cell
        }
        None => placeholder(),
    }
}

/// Format a duration in seconds with one decimal, or `--` when absent.
fn duration(duration_ms: Option<u64>) -> TextBuf {
    duration_ms.map_or_else(placeholder, |milliseconds| {
        let mut cell = TextBuf::new();
        #[allow(clippy::cast_precision_loss)]
        let seconds = milliseconds as f32 / 1000.0;
        cell.fill(format_args!("{seconds:.1} s"));
        cell
    })
}

/// Format `args` into a row cell.
fn line(args: core::fmt::Arguments<'_>) -> TextBuf {
    let mut row = TextBuf::new();
    row.fill(args);
    row
}

/// The placeholder for a value that is not known.
fn placeholder() -> TextBuf {
    line(format_args!("--"))
}
