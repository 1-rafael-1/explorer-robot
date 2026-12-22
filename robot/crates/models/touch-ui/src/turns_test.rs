//! The neutral Turns Test readout and Result Report formatting.
//!
//! The Turns Test task publishes one [`TurnsTestReadout`] while its countdown,
//! eight 90° turns, settles and pause run, and one [`TurnsTestSummary`] when the
//! run completes and the panel holds its Result Report. This module owns the
//! labels, units, placeholders, derived sums and row formatting; the firmware
//! only maps completion telemetry into these neutral values. No display string
//! crosses the boundary in the other direction.
//!
//! The numbers are robot-estimated and unjudged. A missing or non-finite value
//! renders `--`, never `0`, so unavailable data cannot be mistaken for a perfect
//! result. The report fits the status panel's readout area in one screen; each
//! row is a single full-width line. Per-step results are not drawn on the panel:
//! each completed step is formatted by [`TurnsTestStepResult::log_line`] for the
//! always-on INFO summary instead.
//!
//! # Live readout
//!
//! [`TurnsTestReadout`] carries the current [`TurnsTestPhase`] (countdown, one of
//! the eight 90° turns, its settle, the inter-block pause or the final settle)
//! and its progress percentage through all eight turns. Left turns are steps 1–4
//! and right turns are steps 5–8; step numbers in the row are 1-based.
//!
//! # Result Report
//!
//! [`TurnsTestSummary`] carries the left and right four-turn blocks. Each
//! block's summed error is the sum of its four signed controller step errors,
//! and stays unknown unless all four steps are present. The final heading versus
//! initial heading compares the first turn's anchored start yaw with the last
//! turn's final yaw, normalised into (−180, 180].

use crate::buffer::TextBuf;

/// The number of rows the live Turns Test readout draws.
pub const LIVE_ROWS: usize = 2;

/// The number of rows the Turns Test Result Report draws.
///
/// One robot-estimate line, the left and right block sum lines, and the final
/// heading line. Four rows fit the status panel with room to spare.
pub const REPORT_ROWS: usize = 4;

/// The number of 90° turns in each direction block.
pub const TURNS_PER_BLOCK: u8 = 4;

/// The total number of 90° turns in a run (four left then four right).
pub const TOTAL_TURNS: u8 = 8;

/// Which direction a 90° turn block turns.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TurnsTestDirection {
    /// The left block: counter-clockwise turns.
    Left,
    /// The right block: clockwise turns.
    Right,
}

impl TurnsTestDirection {
    /// The operator-facing direction label.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Left => "Left",
            Self::Right => "Right",
        }
    }
}

/// One phase of the Turns Test run, as the live running screen names it.
///
/// `step` is the 1-based turn number across all eight turns: steps 1–4 are the
/// left block and steps 5–8 the right block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TurnsTestPhase {
    /// The five-second countdown before the first turn.
    Countdown,
    /// The `90°` turn for global step `step`.
    Turn {
        /// Global turn number, 1 through 8.
        step: u8,
    },
    /// The brake and settle after global turn `step`.
    Settle {
        /// Global turn number, 1 through 8.
        step: u8,
    },
    /// The five-second pause between the left and right blocks.
    Pause,
    /// The one-second final settle after the last turn.
    FinalSettle,
}

impl TurnsTestPhase {
    /// A turn phase for global step `step` (1 through 8).
    #[must_use]
    pub const fn turn(step: u8) -> Self {
        Self::Turn { step }
    }

    /// A settle phase after global step `step` (1 through 8).
    #[must_use]
    pub const fn settle(step: u8) -> Self {
        Self::Settle { step }
    }

    /// The global turn number this phase names, or `None` for the fixed phases.
    #[must_use]
    pub const fn step(self) -> Option<u8> {
        match self {
            Self::Turn { step } | Self::Settle { step } => Some(step),
            Self::Countdown | Self::Pause | Self::FinalSettle => None,
        }
    }

    /// Which block this phase belongs to, or `None` outside the turn blocks.
    #[must_use]
    pub const fn direction(self) -> Option<TurnsTestDirection> {
        match self {
            Self::Turn { step } | Self::Settle { step } if step >= 1 && step <= TOTAL_TURNS => {
                Some(if step <= TURNS_PER_BLOCK {
                    TurnsTestDirection::Left
                } else {
                    TurnsTestDirection::Right
                })
            }
            _ => None,
        }
    }

    /// The operator-facing phase label the running screen and Activity state use.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Countdown => "Countdown",
            Self::Turn { step } if step <= TURNS_PER_BLOCK => "Left 90 turn",
            Self::Turn { .. } => "Right 90 turn",
            Self::Settle { step } if step <= TURNS_PER_BLOCK => "Left settle",
            Self::Settle { .. } => "Right settle",
            Self::Pause => "Pause",
            Self::FinalSettle => "Final settle",
        }
    }

    /// The progress through the eight turns this phase reports, in percent.
    #[must_use]
    pub const fn progress_percent(self) -> u8 {
        match self {
            Self::Countdown => 0,
            Self::Turn { step } | Self::Settle { step } => {
                let clamped = if step > TOTAL_TURNS { TOTAL_TURNS } else { step };
                ((clamped as u16 * 100) / TOTAL_TURNS as u16) as u8
            }
            Self::Pause => 50,
            Self::FinalSettle => 100,
        }
    }
}

/// The neutral live Turns Test Readout.
///
/// [`TurnsTestReadout::waiting`] is the state before the task publishes its first
/// phase; [`TurnsTestReadout::with_phase`] names the current phase and its
/// progress. The running screen draws the two rows from
/// [`TurnsTestReadout::row`], so the model owns the labels and formatting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TurnsTestReadout {
    /// The phase currently running, or `None` before the run publishes one.
    phase: Option<TurnsTestPhase>,
}

impl TurnsTestReadout {
    /// A readout with no phase yet: both rows render placeholders.
    #[must_use]
    pub const fn waiting() -> Self {
        Self { phase: None }
    }

    /// A readout naming `phase` as the phase currently running.
    #[must_use]
    pub const fn with_phase(phase: TurnsTestPhase) -> Self {
        Self { phase: Some(phase) }
    }

    /// The phase currently running, if one has been published.
    #[must_use]
    pub const fn phase(&self) -> Option<TurnsTestPhase> {
        self.phase
    }

    /// Formatted live row `index`, in draw order: the current 90° step and its
    /// progress percentage. Out-of-range indices return an empty row.
    #[must_use]
    pub fn row(&self, index: usize) -> TextBuf {
        let mut row = TextBuf::new();
        match (self.phase, index) {
            (Some(phase), 0) => match phase {
                TurnsTestPhase::Countdown => row.fill(format_args!("Countdown")),
                TurnsTestPhase::Turn { step } => {
                    let direction = if step <= TURNS_PER_BLOCK { "Left" } else { "Right" };
                    row.fill(format_args!("Step {step}/{TOTAL_TURNS}  {direction} 90 deg"));
                }
                TurnsTestPhase::Settle { step } => {
                    row.fill(format_args!("Settle after step {step}/{TOTAL_TURNS}"));
                }
                TurnsTestPhase::Pause => row.fill(format_args!("Pause 5 s")),
                TurnsTestPhase::FinalSettle => row.fill(format_args!("Final settle")),
            },
            (Some(phase), 1) => row.fill(format_args!("Progress  {}%", phase.progress_percent())),
            (None, 0) => row.fill(format_args!("Step  --")),
            (None, 1) => row.fill(format_args!("Progress  --")),
            _ => {}
        }
        row
    }
}

/// The completion status of one 90° turn, as the neutral readout names it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TurnsTestStatus {
    /// The turn reached its target and stopped.
    Success,
    /// The turn was cancelled by an interrupt or a stop.
    Cancelled,
    /// The turn failed with a drive fault or preemption reason.
    Failed,
}

impl TurnsTestStatus {
    /// The operator-facing status label for the step log and rows.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Success => "Success",
            Self::Cancelled => "Cancelled",
            Self::Failed => "Failed",
        }
    }
}

/// One completed 90° turn, mapped from the rotation completion telemetry.
///
/// Every measured field is optional so missing telemetry renders the `--`
/// placeholder rather than a zero. The achieved angle, block sums and formatted
/// log line are derived by this model; the firmware only fills the measured
/// values.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurnsTestStepResult {
    /// The commanded target angle, in degrees.
    pub target_deg: Option<f32>,
    /// The signed controller error (achieved minus target), in degrees.
    pub error_deg: Option<f32>,
    /// The turn's anchored start yaw, in degrees, if a sample anchored it.
    pub start_yaw_deg: Option<f32>,
    /// The turn's final yaw, in degrees.
    pub final_yaw_deg: Option<f32>,
    /// The turn's duration, in milliseconds.
    pub duration_ms: Option<u64>,
    /// The turn's completion status.
    pub status: Option<TurnsTestStatus>,
}

impl TurnsTestStepResult {
    /// A turn with no measured values yet.
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            target_deg: None,
            error_deg: None,
            start_yaw_deg: None,
            final_yaw_deg: None,
            duration_ms: None,
            status: None,
        }
    }

    /// The achieved angle (target plus the signed controller error), in degrees.
    ///
    /// `None` unless both the target and the error are finite.
    #[must_use]
    pub fn achieved_deg(&self) -> Option<f32> {
        let target = finite(self.target_deg)?;
        let error = finite(self.error_deg)?;
        Some(target + error)
    }

    /// The always-on per-step log summary: target, achieved, error, duration and
    /// status, with `--` for any missing value.
    ///
    /// Angles are in degrees and duration is in seconds, with one decimal place.
    /// The fixed-capacity row is also what keeps the log line bounded.
    #[must_use]
    pub fn log_line(&self) -> TextBuf {
        let target = deg(self.target_deg);
        let achieved = deg(self.achieved_deg());
        let error = signed_deg_value(self.error_deg);
        let duration = seconds(self.duration_ms);
        let status = self.status.map_or("--", TurnsTestStatus::label);
        line(format_args!(
            "tgt {} ach {} err {} dur {} {}",
            target.as_str(),
            achieved.as_str(),
            error.as_str(),
            duration.as_str(),
            status
        ))
    }
}

/// The summary values of the four turns in one direction block.
///
/// Per-step results stay in the logs; the Result Report only needs each step's
/// signed error and the block's heading anchors.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurnsTestBlockResult {
    /// The block's four signed errors in order; `None` for an unrecorded turn.
    errors: [Option<f32>; TURNS_PER_BLOCK as usize],
    /// The first turn's anchored start yaw, in degrees.
    first_start_yaw_deg: Option<f32>,
    /// The last turn's final yaw, in degrees.
    last_final_yaw_deg: Option<f32>,
}

impl TurnsTestBlockResult {
    /// A block with no recorded turns.
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            errors: [None; TURNS_PER_BLOCK as usize],
            first_start_yaw_deg: None,
            last_final_yaw_deg: None,
        }
    }

    /// The same block with `step` recorded at 0-based `index` (out of range is
    /// ignored).
    #[must_use]
    pub fn with_step(mut self, index: usize, step: TurnsTestStepResult) -> Self {
        if let Some(slot) = self.errors.get_mut(index) {
            *slot = step.error_deg;
            if index == 0 {
                self.first_start_yaw_deg = finite(step.start_yaw_deg);
            }
            if index == TURNS_PER_BLOCK as usize - 1 {
                self.last_final_yaw_deg = finite(step.final_yaw_deg);
            }
        }
        self
    }

    /// The sum of the block's four signed controller step errors, in degrees.
    ///
    /// `None` unless every one of the four steps has a finite error, so an
    /// incomplete block is never reported as a partial sum.
    #[must_use]
    pub fn summed_error_deg(&self) -> Option<f32> {
        let mut total = 0.0;
        for error in self.errors {
            total += finite(error)?;
        }
        Some(total)
    }
}

/// The Result Report of a completed Turns Test.
///
/// It carries the four-turn left and right blocks and derives both block error
/// sums, the final heading versus initial heading and every formatted row. The
/// report is unjudged and robot-estimated; no row carries a pass/fail verdict,
/// and per-step results stay in the logs rather than on the panel.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurnsTestSummary {
    /// The four left turns.
    left: TurnsTestBlockResult,
    /// The four right turns.
    right: TurnsTestBlockResult,
}

impl TurnsTestSummary {
    /// A report with no turn results: every measured row renders `--`.
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            left: TurnsTestBlockResult::empty(),
            right: TurnsTestBlockResult::empty(),
        }
    }

    /// The same report with the left block's result.
    #[must_use]
    pub const fn with_left_block(mut self, block: TurnsTestBlockResult) -> Self {
        self.left = block;
        self
    }

    /// The same report with the right block's result.
    #[must_use]
    pub const fn with_right_block(mut self, block: TurnsTestBlockResult) -> Self {
        self.right = block;
        self
    }

    /// The same report with one 0-based left turn recorded.
    #[must_use]
    pub fn with_left_step(self, index: usize, step: TurnsTestStepResult) -> Self {
        let left = self.left.with_step(index, step);
        self.with_left_block(left)
    }

    /// The same report with one 0-based right turn recorded.
    #[must_use]
    pub fn with_right_step(self, index: usize, step: TurnsTestStepResult) -> Self {
        let right = self.right.with_step(index, step);
        self.with_right_block(right)
    }

    /// The left block's result.
    #[must_use]
    pub const fn left(&self) -> TurnsTestBlockResult {
        self.left
    }

    /// The right block's result.
    #[must_use]
    pub const fn right(&self) -> TurnsTestBlockResult {
        self.right
    }

    /// The left four-turn block's summed signed error, in degrees.
    #[must_use]
    pub fn left_sum_deg(&self) -> Option<f32> {
        self.left.summed_error_deg()
    }

    /// The right four-turn block's summed signed error, in degrees.
    #[must_use]
    pub fn right_sum_deg(&self) -> Option<f32> {
        self.right.summed_error_deg()
    }

    /// The final heading compared with the initial heading, in degrees,
    /// normalised into (−180, 180].
    ///
    /// The initial heading is the first left turn's anchored start yaw and the
    /// final heading is the last right turn's final yaw.
    #[must_use]
    pub fn final_heading_deg(&self) -> Option<f32> {
        let initial = self.left.first_start_yaw_deg?;
        let final_yaw = self.right.last_final_yaw_deg?;
        Some(normalize_angle_deg(final_yaw - initial))
    }

    /// Formatted Result Report row `index`, in draw order. Out-of-range indices
    /// return an empty row.
    #[must_use]
    pub fn row(&self, index: usize) -> TextBuf {
        match index {
            0 => line(format_args!("Robot-estimated; unjudged")),
            1 => {
                let value = signed_deg(self.left_sum_deg());
                line(format_args!("Left 4x90 sum {}", value.as_str()))
            }
            2 => {
                let value = signed_deg(self.right_sum_deg());
                line(format_args!("Right 4x90 sum {}", value.as_str()))
            }
            3 => {
                let value = signed_deg(self.final_heading_deg());
                line(format_args!("Heading vs start {}", value.as_str()))
            }
            _ => TextBuf::new(),
        }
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

/// Format an angle in degrees with one decimal, or `--` when absent.
fn deg(value: Option<f32>) -> TextBuf {
    finite(value).map(display_zero).map_or_else(placeholder, |value| {
        let mut cell = TextBuf::new();
        cell.fill(format_args!("{value:.1}"));
        cell
    })
}

/// Format a signed angle in degrees with one decimal and sign, or `--`.
fn signed_deg_value(value: Option<f32>) -> TextBuf {
    match finite(value).map(display_zero) {
        Some(value) if value > 0.0 => {
            let mut cell = TextBuf::new();
            cell.fill(format_args!("+{value:.1}"));
            cell
        }
        Some(value) => {
            let mut cell = TextBuf::new();
            cell.fill(format_args!("{value:.1}"));
            cell
        }
        None => placeholder(),
    }
}

/// Format a signed angle in degrees with one decimal and unit, or `--`.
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
fn seconds(duration_ms: Option<u64>) -> TextBuf {
    duration_ms.map_or_else(placeholder, |milliseconds| {
        let mut cell = TextBuf::new();
        #[allow(clippy::cast_precision_loss)]
        let seconds = milliseconds as f32 / 1000.0;
        cell.fill(format_args!("{seconds:.1}s"));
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
