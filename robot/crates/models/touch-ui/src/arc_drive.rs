//! The neutral Arc Drive readout and Result Report formatting.
//!
//! The Arc Drive task publishes one [`ArcDriveReadout`] while its countdown,
//! eight arc legs, in-place 180° turn and nine marker pauses run, and one
//! [`ArcDriveSummary`] when the run completes and the panel holds its Result
//! Report. This module owns the labels, units, placeholders, derived values and
//! row formatting; the firmware only maps completion telemetry into these
//! neutral values. No display string crosses the boundary in the other
//! direction.
//!
//! The numbers are robot-estimated and unjudged. A missing or non-finite value
//! renders `--`, never `0`, so unavailable data cannot be mistaken for a perfect
//! result. The report fits the status panel's readout area in one screen; each
//! row is a single full-width line.
//!
//! # Sequence and marker geometry
//!
//! One run drives an out-and-back circle at r = 70 cm and speed 80: forward-left
//! 90° twice, reverse-left 90° twice, an in-place 180° turn, forward-right 90°
//! twice and reverse-right 90° twice. The left block traces the circle
//! counter-clockwise and the right block retraces it clockwise after the turn, so
//! one 140 cm-diameter footprint carries the start (south), east, north and west
//! markers. Every one of the nine actions (eight legs and the 180° turn) is
//! followed by a 10 s pause holding Short Brake so the operator can mark the
//! floor:
//!
//! - left block: forward-left 1 pauses at east, forward-left 2 at north,
//!   reverse-left 1 at east and reverse-left 2 back at start;
//! - the 180° turn pauses at the start point so the operator records the right
//!   block's own reference heading and start position;
//! - right block: forward-right 1 pauses at west, forward-right 2 at north (the
//!   shared 180° point of both blocks), reverse-right 1 at west and reverse-right
//!   2 back at start.
//!
//! [`ArcDriveStep::marker_after`] encodes those placements, and
//! [`ArcDrivePhase::marker`] exposes the marker of a pause.
//!
//! # Live readout
//!
//! [`ArcDriveReadout`] carries the current [`ArcDrivePhase`]: the countdown, one
//! of the eight legs, the in-place 180° turn, or a pause after a step with its
//! remaining whole seconds. The running screen names the phase on its first row
//! and shows the pause countdown on its second row, while Activity carries the
//! phase's static label and progress percentage.
//!
//! # Result Report
//!
//! [`ArcDriveSummary`] carries the eight leg results and the turn result. Each
//! 90° leg's heading error is its wrap-safe yaw change compared with the leg's
//! commanded ±90° delta in the DMP yaw sense (forward-left and reverse-right
//! legs turn counter-clockwise, reverse-left and forward-right legs clockwise).
//! A leg's revs are the centreline mean of its achieved left and right
//! revolutions; the in-place turn's revs are the mean of the tracks' absolute
//! revolutions, because a stationary rotation drives the two tracks in opposite
//! directions. The turn's heading error is the controller's signed angle error.
//! The cumulative yaw after each action is the wrap-safe sum of the action yaw
//! deltas from the run start, so the final value is near ±180° because of the
//! in-place turn.

use drive_geometry::angle::{normalize_angle_deg, yaw_delta_deg};

use crate::{
    buffer::TextBuf,
    format::{finite, line, magnitude_one_decimal, placeholder, signed_one_decimal},
};

/// The number of rows the live Arc Drive readout draws.
pub const LIVE_ROWS: usize = 2;

/// The number of rows the Arc Drive Result Report draws.
///
/// One robot-estimate line, one compact row per arc leg (eight), the in-place
/// 180° turn row and the overall status row. Eleven rows fit the status panel's
/// readout area at the same density as the Straight Drive Result Report.
pub const REPORT_ROWS: usize = 11;

/// The number of 90° arc legs in one Arc Drive run.
pub const LEG_COUNT: u8 = 8;

/// The number of marker pauses in one Arc Drive run: one after each leg and
/// one after the 180° turn.
pub const PAUSE_COUNT: u8 = 9;

/// The radius of the Arc Drive circle, in centimetres.
pub const RADIUS_CM: f32 = 70.0;

/// The speed every arc leg and the in-place 180° turn command (0-100).
pub const SPEED: u8 = 80;

/// The commanded heading change of one arc leg, in degrees.
pub const LEG_ANGLE_DEG: f32 = 90.0;

/// The commanded heading change of the in-place turn, in degrees.
pub const TURN_ANGLE_DEG: f32 = 180.0;

/// The centreline arc length of one 90° leg at [`RADIUS_CM`], in centimetres.
pub const LEG_ARC_LENGTH_CM: f32 = RADIUS_CM * core::f32::consts::FRAC_PI_2;

/// The countdown before the first leg, in milliseconds.
pub const COUNTDOWN_MS: u64 = 5_000;

/// The marker pause after each leg and after the 180° turn, in milliseconds.
pub const PAUSE_MS: u64 = 10_000;

/// The marker pause after each leg and after the 180° turn, in whole seconds.
pub const PAUSE_SECONDS: u8 = 10;

/// A floor marker where a pause lets the operator measure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ArcDriveMarker {
    /// The east (90°) marker of the circle.
    East,
    /// The north (180°) marker, shared by both blocks.
    North,
    /// The west (270°) marker.
    West,
    /// The start (south) marker where the circle closes.
    Start,
    /// The right block's own reference start after the 180° turn.
    RightStart,
}

impl ArcDriveMarker {
    /// The operator-facing marker label.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::East => "East",
            Self::North => "North",
            Self::West => "West",
            Self::Start => "Start",
            Self::RightStart => "Right start",
        }
    }
}

/// The travel direction of an Arc Drive leg.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ArcDriveTravelDirection {
    /// The robot drives forward along the arc.
    Forward,
    /// The robot drives in reverse along the arc.
    Reverse,
}

/// The inner-track side of an Arc Drive leg.
///
/// As in the drive vocabulary, the side names the inner track in both travel
/// directions: left means the left track travels the shorter arc.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ArcDriveTurnSide {
    /// The left track is the inner (shorter) track.
    Left,
    /// The right track is the inner (shorter) track.
    Right,
}

/// One action in the Arc Drive sequence.
///
/// A leg owns its full neutral descriptor: travel direction, inner-track Turn
/// Side, commanded yaw delta, marker placement and action index. The firmware
/// maps those neutral values onto its drive vocabulary and loops
/// [`ArcDriveStep::SEQUENCE`]; this model keeps the ordered sequence and the
/// Result Report rows in step with the same table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ArcDriveStep {
    /// Arc leg `leg`, numbered 1 through 8 in run order.
    Leg {
        /// Leg number in run order: 1–2 forward-left, 3–4 reverse-left, 5–6
        /// forward-right, 7–8 reverse-right.
        leg: u8,
    },
    /// The in-place 180° Rotate Exact between the left and right blocks.
    Turn,
}

impl ArcDriveStep {
    /// The nine actions of one run in order: the four left-block legs, the
    /// in-place 180° turn, then the four right-block legs.
    pub const SEQUENCE: [Self; 9] = [
        Self::Leg { leg: 1 },
        Self::Leg { leg: 2 },
        Self::Leg { leg: 3 },
        Self::Leg { leg: 4 },
        Self::Turn,
        Self::Leg { leg: 5 },
        Self::Leg { leg: 6 },
        Self::Leg { leg: 7 },
        Self::Leg { leg: 8 },
    ];

    /// The compact per-leg tag used in the Result Report and logs.
    #[must_use]
    pub const fn tag(self) -> &'static str {
        match self {
            Self::Leg { leg: 1 } => "FL1",
            Self::Leg { leg: 2 } => "FL2",
            Self::Leg { leg: 3 } => "RL1",
            Self::Leg { leg: 4 } => "RL2",
            Self::Leg { leg: 5 } => "FR1",
            Self::Leg { leg: 6 } => "FR2",
            Self::Leg { leg: 7 } => "RR1",
            Self::Leg { leg: 8 } => "RR2",
            Self::Leg { .. } => "--",
            Self::Turn => "TRN",
        }
    }

    /// The motion label of this action: travel direction and inner track side
    /// for a leg, or the turn for the in-place rotation.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Leg { leg: 1 | 2 } => "Forward left",
            Self::Leg { leg: 3 | 4 } => "Reverse left",
            Self::Leg { leg: 5 | 6 } => "Forward right",
            Self::Leg { leg: 7 | 8 } => "Reverse right",
            Self::Leg { .. } => "Arc leg",
            Self::Turn => "Turn 180",
        }
    }

    /// The travel direction of a leg, or `None` for the turn or an
    /// out-of-range leg.
    #[must_use]
    pub const fn travel_direction(self) -> Option<ArcDriveTravelDirection> {
        match self {
            Self::Leg { leg: 1 | 2 | 5 | 6 } => Some(ArcDriveTravelDirection::Forward),
            Self::Leg { leg: 3 | 4 | 7 | 8 } => Some(ArcDriveTravelDirection::Reverse),
            Self::Leg { .. } | Self::Turn => None,
        }
    }

    /// The inner-track Turn Side of a leg, or `None` for the turn or an
    /// out-of-range leg.
    #[must_use]
    pub const fn turn_side(self) -> Option<ArcDriveTurnSide> {
        match self {
            Self::Leg { leg: 1..=4 } => Some(ArcDriveTurnSide::Left),
            Self::Leg { leg: 5..=8 } => Some(ArcDriveTurnSide::Right),
            Self::Leg { .. } | Self::Turn => None,
        }
    }

    /// The commanded heading delta in the DMP yaw sense, in degrees.
    ///
    /// Forward-left and reverse-right arcs turn counter-clockwise and
    /// reverse-left and forward-right arcs turn clockwise; the in-place turn is
    /// commanded counter-clockwise. An out-of-range leg is `None`.
    #[must_use]
    pub const fn commanded_delta_deg(self) -> Option<f32> {
        match self {
            // Forward-left and reverse-right turn counter-clockwise; reverse-left
            // and forward-right turn clockwise.
            Self::Leg { leg: 1 | 2 | 7 | 8 } => Some(LEG_ANGLE_DEG),
            Self::Leg { leg: 3..=6 } => Some(-LEG_ANGLE_DEG),
            Self::Leg { .. } => None,
            Self::Turn => Some(TURN_ANGLE_DEG),
        }
    }

    /// The marker the pause after this action lets the operator place.
    ///
    /// The left block pauses at the east and north markers on its forward legs
    /// and returns over east to start on its reverse legs; the pause after the
    /// 180° turn records the right block's own start; the right block pauses at
    /// west and the shared north marker and returns over west to start.
    #[must_use]
    pub const fn marker_after(self) -> Option<ArcDriveMarker> {
        match self {
            Self::Leg { leg: 1 | 3 } => Some(ArcDriveMarker::East),
            Self::Leg { leg: 2 | 6 } => Some(ArcDriveMarker::North),
            Self::Leg { leg: 4 | 8 } => Some(ArcDriveMarker::Start),
            Self::Leg { leg: 5 | 7 } => Some(ArcDriveMarker::West),
            Self::Turn => Some(ArcDriveMarker::RightStart),
            Self::Leg { .. } => None,
        }
    }

    /// The action's 1-based position in the run, or `None` for an unknown leg.
    #[must_use]
    pub const fn sequence_index(self) -> Option<u8> {
        match self {
            Self::Leg { leg } => match leg {
                1..=4 => Some(leg),
                5..=8 => Some(leg + 1),
                _ => None,
            },
            Self::Turn => Some(5),
        }
    }

    /// The progress through the nine actions this action reports, in percent.
    #[must_use]
    pub const fn progress_percent(self) -> u8 {
        match self.sequence_index() {
            Some(index) => ((index as u16 * 100) / 9) as u8,
            None => 0,
        }
    }
}

/// One phase of the Arc Drive run, as the live running screen names it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ArcDrivePhase {
    /// The five-second countdown before the first leg.
    Countdown,
    /// Arc leg `leg`, numbered 1 through 8 in run order.
    Leg {
        /// Leg number in run order.
        leg: u8,
    },
    /// The in-place 180° turn between the left and right blocks.
    Turn,
    /// A 10 s pause holding Short Brake after `after`, with `remaining_secs`
    /// whole seconds still to run.
    Pause {
        /// The action that just finished.
        after: ArcDriveStep,
        /// Whole seconds still remaining in the pause.
        remaining_secs: u8,
    },
}

impl ArcDrivePhase {
    /// The phase for arc leg `leg` (1 through 8).
    #[must_use]
    pub const fn leg(leg: u8) -> Self {
        Self::Leg { leg }
    }

    /// The phase for the in-place 180° turn.
    #[must_use]
    pub const fn turn() -> Self {
        Self::Turn
    }

    /// The pause phase after `after` with `remaining_secs` still to run.
    #[must_use]
    pub const fn pause(after: ArcDriveStep, remaining_secs: u8) -> Self {
        Self::Pause { after, remaining_secs }
    }

    /// The action this phase runs or follows, or `None` during the countdown.
    #[must_use]
    pub const fn step(self) -> Option<ArcDriveStep> {
        match self {
            Self::Countdown => None,
            Self::Leg { leg } => Some(ArcDriveStep::Leg { leg }),
            Self::Turn => Some(ArcDriveStep::Turn),
            Self::Pause { after, .. } => Some(after),
        }
    }

    /// The marker a pause lets the operator place, or `None` outside a pause.
    #[must_use]
    pub const fn marker(self) -> Option<ArcDriveMarker> {
        match self {
            Self::Pause { after, .. } => after.marker_after(),
            _ => None,
        }
    }

    /// The pause's remaining whole seconds, or `None` outside a pause.
    #[must_use]
    pub const fn remaining_secs(self) -> Option<u8> {
        match self {
            Self::Pause { remaining_secs, .. } => Some(remaining_secs),
            _ => None,
        }
    }

    /// The static phase label the running screen and Activity state use.
    ///
    /// The pause countdown is carried by [`ArcDriveReadout`] instead, because
    /// the Activity detail is a static string.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Countdown => "Countdown",
            Self::Leg { leg: 1 } => "Leg 1/8 Fwd left",
            Self::Leg { leg: 2 } => "Leg 2/8 Fwd left",
            Self::Leg { leg: 3 } => "Leg 3/8 Rev left",
            Self::Leg { leg: 4 } => "Leg 4/8 Rev left",
            Self::Leg { leg: 5 } => "Leg 5/8 Fwd right",
            Self::Leg { leg: 6 } => "Leg 6/8 Fwd right",
            Self::Leg { leg: 7 } => "Leg 7/8 Rev right",
            Self::Leg { leg: 8 } => "Leg 8/8 Rev right",
            Self::Leg { .. } => "Arc leg",
            Self::Turn => "Turn 180",
            Self::Pause { after, .. } => match after.marker_after() {
                Some(ArcDriveMarker::East) => "Pause east",
                Some(ArcDriveMarker::North) => "Pause north",
                Some(ArcDriveMarker::West) => "Pause west",
                Some(ArcDriveMarker::Start) => "Pause start",
                Some(ArcDriveMarker::RightStart) => "Pause right start",
                None => "Pause",
            },
        }
    }

    /// The progress through the test this phase reports, in percent.
    #[must_use]
    pub const fn progress_percent(self) -> u8 {
        match self {
            Self::Countdown => 0,
            Self::Leg { leg } => ArcDriveStep::Leg { leg }.progress_percent(),
            Self::Turn => ArcDriveStep::Turn.progress_percent(),
            Self::Pause { after, .. } => after.progress_percent(),
        }
    }
}

/// The neutral live Arc Drive Readout.
///
/// [`ArcDriveReadout::waiting`] is the state before the task publishes its first
/// phase; [`ArcDriveReadout::with_phase`] names the current phase, and for a
/// pause its remaining whole seconds. The running screen draws the two rows
/// from [`ArcDriveReadout::row`], so the model owns the labels and formatting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ArcDriveReadout {
    /// The phase currently running, or `None` before the run publishes one.
    phase: Option<ArcDrivePhase>,
}

impl ArcDriveReadout {
    /// A readout with no phase yet: both rows render placeholders.
    #[must_use]
    pub const fn waiting() -> Self {
        Self { phase: None }
    }

    /// A readout naming `phase` as the phase currently running.
    #[must_use]
    pub const fn with_phase(phase: ArcDrivePhase) -> Self {
        Self { phase: Some(phase) }
    }

    /// The phase currently running, if one has been published.
    #[must_use]
    pub const fn phase(&self) -> Option<ArcDrivePhase> {
        self.phase
    }

    /// Formatted live row `index`, in draw order: the current phase and its
    /// progress percentage, or the pause countdown during a pause. Out-of-range
    /// indices return an empty row.
    #[must_use]
    pub fn row(&self, index: usize) -> TextBuf {
        let mut row = TextBuf::new();
        match (self.phase, index) {
            (Some(phase), 0) => match phase {
                ArcDrivePhase::Countdown => row.fill(format_args!("Countdown")),
                ArcDrivePhase::Leg { leg } => {
                    let step = ArcDriveStep::Leg { leg };
                    if step.commanded_delta_deg().is_some() {
                        row.fill(format_args!("Leg {leg}/{LEG_COUNT}  {} 90", step.label()));
                    } else {
                        row.fill(format_args!("Leg  --"));
                    }
                }
                ArcDrivePhase::Turn => row.fill(format_args!("Turn 180 deg")),
                ArcDrivePhase::Pause { after, .. } => match after.marker_after() {
                    Some(marker) => row.fill(format_args!("Pause at {} marker", marker.label())),
                    None => row.fill(format_args!("Pause")),
                },
            },
            (Some(phase), 1) => match phase {
                ArcDrivePhase::Pause { remaining_secs, .. } => {
                    row.fill(format_args!("Countdown  {remaining_secs} s"));
                }
                _ => row.fill(format_args!("Progress  {}%", phase.progress_percent())),
            },
            (None, 0) => row.fill(format_args!("Phase  --")),
            (None, 1) => row.fill(format_args!("Progress  --")),
            _ => {}
        }
        row
    }
}

/// The completion status of one Arc Drive action, as the neutral report names
/// it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ArcDriveStatus {
    /// The action reached its target and stopped.
    Success,
    /// The action was cancelled by an interrupt or a stop.
    Cancelled,
    /// The action failed with a drive fault or preemption reason.
    Failed,
}

impl ArcDriveStatus {
    /// The operator-facing status label for the Result Report and logs.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Success => "Success",
            Self::Cancelled => "Cancelled",
            Self::Failed => "Failed",
        }
    }
}

/// One completed 90° arc leg, mapped from the drive completion telemetry.
///
/// Every measured field is optional so missing telemetry renders the `--`
/// placeholder rather than a zero. The heading error, revs and cumulative yaw
/// are derived by this model; the firmware only fills the measured values.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ArcDriveLegResult {
    /// The controller's heading reference at the start of the leg, in degrees.
    pub reference_yaw_deg: Option<f32>,
    /// The controller's heading at the end of the leg, in degrees.
    pub final_yaw_deg: Option<f32>,
    /// The left track's achieved revolutions.
    pub achieved_left_revs: Option<f32>,
    /// The right track's achieved revolutions.
    pub achieved_right_revs: Option<f32>,
    /// The leg's completion status.
    pub status: Option<ArcDriveStatus>,
}

impl ArcDriveLegResult {
    /// A leg with no measured values yet.
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            reference_yaw_deg: None,
            final_yaw_deg: None,
            achieved_left_revs: None,
            achieved_right_revs: None,
            status: None,
        }
    }

    /// The leg's yaw change (final minus reference), normalised into (−180, 180].
    #[must_use]
    pub fn yaw_delta_deg(&self) -> Option<f32> {
        let reference = finite(self.reference_yaw_deg)?;
        let final_yaw = finite(self.final_yaw_deg)?;
        Some(yaw_delta_deg(reference, final_yaw))
    }

    /// The signed leg heading error (achieved yaw delta minus the commanded
    /// delta), normalised into (−180, 180].
    #[must_use]
    pub fn heading_error_deg(&self, commanded_delta_deg: f32) -> Option<f32> {
        let delta = self.yaw_delta_deg()?;
        Some(normalize_angle_deg(delta - commanded_delta_deg))
    }

    /// The centreline mean of the achieved left and right revolutions.
    ///
    /// `None` unless both tracks have a finite achieved revolution count.
    #[must_use]
    pub fn revs(&self) -> Option<f32> {
        let left = finite(self.achieved_left_revs)?;
        let right = finite(self.achieved_right_revs)?;
        Some(left.midpoint(right))
    }
}

/// The completed in-place 180° turn, mapped from the rotation completion
/// telemetry.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ArcDriveTurnResult {
    /// The turn's anchored start yaw, in degrees, if a sample anchored it.
    pub start_yaw_deg: Option<f32>,
    /// The turn's final yaw, in degrees.
    pub final_yaw_deg: Option<f32>,
    /// The controller's signed angle error (achieved minus target), in degrees.
    pub angle_error_deg: Option<f32>,
    /// The left track's signed achieved revolutions.
    pub achieved_left_revs: Option<f32>,
    /// The right track's signed achieved revolutions.
    pub achieved_right_revs: Option<f32>,
    /// The turn's completion status.
    pub status: Option<ArcDriveStatus>,
}

impl ArcDriveTurnResult {
    /// A turn with no measured values yet.
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            start_yaw_deg: None,
            final_yaw_deg: None,
            angle_error_deg: None,
            achieved_left_revs: None,
            achieved_right_revs: None,
            status: None,
        }
    }

    /// The turn's yaw change (final minus start), normalised into (−180, 180].
    #[must_use]
    pub fn yaw_delta_deg(&self) -> Option<f32> {
        let start = finite(self.start_yaw_deg)?;
        let final_yaw = finite(self.final_yaw_deg)?;
        Some(yaw_delta_deg(start, final_yaw))
    }

    /// The signed heading error from the controller's angle error.
    #[must_use]
    pub const fn heading_error_deg(&self) -> Option<f32> {
        finite(self.angle_error_deg)
    }

    /// The mean of the two tracks' absolute achieved revolutions.
    ///
    /// The stationary turn drives the tracks equally and oppositely, so the
    /// centreline mean would cancel; the magnitude mean is the rotation travel.
    /// `None` unless both tracks have a finite achieved revolution count.
    #[must_use]
    pub fn revs(&self) -> Option<f32> {
        let left = finite(self.achieved_left_revs)?;
        let right = finite(self.achieved_right_revs)?;
        Some(left.abs().midpoint(right.abs()))
    }
}

/// Compact storage for one leg's telemetry and status in [`ArcDriveSummary`].
///
/// Non-finite values stand for missing telemetry, keeping the summary small
/// enough for the panel readout enums without losing the `--` placeholder.
#[derive(Clone, Copy, Debug, PartialEq)]
struct LegSlot {
    /// Reference yaw in degrees, or NaN when unknown.
    reference_yaw_deg: f32,
    /// Final yaw in degrees, or NaN when unknown.
    final_yaw_deg: f32,
    /// Left track revolutions, or NaN when unknown.
    achieved_left_revs: f32,
    /// Right track revolutions, or NaN when unknown.
    achieved_right_revs: f32,
    /// Completion status.
    status: Option<ArcDriveStatus>,
}

impl LegSlot {
    /// A slot with no measured telemetry.
    const fn empty() -> Self {
        Self {
            reference_yaw_deg: f32::NAN,
            final_yaw_deg: f32::NAN,
            achieved_left_revs: f32::NAN,
            achieved_right_revs: f32::NAN,
            status: None,
        }
    }

    /// Store a mapped leg result.
    const fn from_result(result: ArcDriveLegResult) -> Self {
        Self {
            reference_yaw_deg: stored(result.reference_yaw_deg),
            final_yaw_deg: stored(result.final_yaw_deg),
            achieved_left_revs: stored(result.achieved_left_revs),
            achieved_right_revs: stored(result.achieved_right_revs),
            status: result.status,
        }
    }

    /// Rebuild the public leg result.
    const fn result(self) -> ArcDriveLegResult {
        ArcDriveLegResult {
            reference_yaw_deg: restored(self.reference_yaw_deg),
            final_yaw_deg: restored(self.final_yaw_deg),
            achieved_left_revs: restored(self.achieved_left_revs),
            achieved_right_revs: restored(self.achieved_right_revs),
            status: self.status,
        }
    }

    /// The leg's yaw change, normalised into (−180, 180].
    fn yaw_delta_deg(self) -> Option<f32> {
        let reference = restored(self.reference_yaw_deg)?;
        let final_yaw = restored(self.final_yaw_deg)?;
        Some(yaw_delta_deg(reference, final_yaw))
    }

    /// The signed leg heading error against `commanded_delta_deg`.
    fn heading_error_deg(self, commanded_delta_deg: f32) -> Option<f32> {
        let delta = self.yaw_delta_deg()?;
        Some(normalize_angle_deg(delta - commanded_delta_deg))
    }

    /// The centreline mean of the achieved revolutions.
    fn revs(self) -> Option<f32> {
        let left = restored(self.achieved_left_revs)?;
        let right = restored(self.achieved_right_revs)?;
        Some(left.midpoint(right))
    }
}

/// Compact storage for the in-place 180° turn in [`ArcDriveSummary`].
#[derive(Clone, Copy, Debug, PartialEq)]
struct TurnSlot {
    /// Anchored start yaw in degrees, or NaN when unknown.
    start_yaw_deg: f32,
    /// Final yaw in degrees, or NaN when unknown.
    final_yaw_deg: f32,
    /// Controller angle error in degrees, or NaN when unknown.
    angle_error_deg: f32,
    /// Left track revolutions, or NaN when unknown.
    achieved_left_revs: f32,
    /// Right track revolutions, or NaN when unknown.
    achieved_right_revs: f32,
    /// Completion status.
    status: Option<ArcDriveStatus>,
}

impl TurnSlot {
    /// A slot with no measured telemetry.
    const fn empty() -> Self {
        Self {
            start_yaw_deg: f32::NAN,
            final_yaw_deg: f32::NAN,
            angle_error_deg: f32::NAN,
            achieved_left_revs: f32::NAN,
            achieved_right_revs: f32::NAN,
            status: None,
        }
    }

    /// Store a mapped turn result.
    const fn from_result(result: ArcDriveTurnResult) -> Self {
        Self {
            start_yaw_deg: stored(result.start_yaw_deg),
            final_yaw_deg: stored(result.final_yaw_deg),
            angle_error_deg: stored(result.angle_error_deg),
            achieved_left_revs: stored(result.achieved_left_revs),
            achieved_right_revs: stored(result.achieved_right_revs),
            status: result.status,
        }
    }

    /// Rebuild the public turn result.
    const fn result(self) -> ArcDriveTurnResult {
        ArcDriveTurnResult {
            start_yaw_deg: restored(self.start_yaw_deg),
            final_yaw_deg: restored(self.final_yaw_deg),
            angle_error_deg: restored(self.angle_error_deg),
            achieved_left_revs: restored(self.achieved_left_revs),
            achieved_right_revs: restored(self.achieved_right_revs),
            status: self.status,
        }
    }

    /// The turn's yaw change, normalised into (−180, 180].
    fn yaw_delta_deg(self) -> Option<f32> {
        let start = restored(self.start_yaw_deg)?;
        let final_yaw = restored(self.final_yaw_deg)?;
        Some(yaw_delta_deg(start, final_yaw))
    }

    /// The controller's signed heading error.
    const fn heading_error_deg(self) -> Option<f32> {
        finite(Some(self.angle_error_deg))
    }

    /// The mean of the tracks' absolute achieved revolutions.
    fn revs(self) -> Option<f32> {
        let left = restored(self.achieved_left_revs)?;
        let right = restored(self.achieved_right_revs)?;
        Some(left.abs().midpoint(right.abs()))
    }
}

/// Store an optional telemetry value, using NaN for unknown.
const fn stored(value: Option<f32>) -> f32 {
    match value {
        Some(value) => value,
        None => f32::NAN,
    }
}

/// Restore a stored telemetry value, treating non-finite data as unknown.
const fn restored(value: f32) -> Option<f32> {
    finite(Some(value))
}

/// The Result Report of a completed Arc Drive.
///
/// It carries the eight leg results and the in-place 180° turn result and
/// derives every leg's heading error, revs and cumulative yaw, the turn's and
/// every formatted row. The report is unjudged and robot-estimated; no row
/// carries a pass/fail verdict.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ArcDriveSummary {
    /// The eight 90° leg results in run order, stored compactly.
    legs: [LegSlot; LEG_COUNT as usize],
    /// The in-place 180° turn result, stored compactly.
    turn: TurnSlot,
}

impl ArcDriveSummary {
    /// A report with no action results: every measured row renders `--`.
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            legs: [LegSlot::empty(); LEG_COUNT as usize],
            turn: TurnSlot::empty(),
        }
    }

    /// The same report with the 0-based arc leg at `index` recorded (out of
    /// range is ignored).
    #[must_use]
    pub fn with_leg(mut self, index: usize, leg: ArcDriveLegResult) -> Self {
        if let Some(slot) = self.legs.get_mut(index) {
            *slot = LegSlot::from_result(leg);
        }
        self
    }

    /// The same report with the in-place 180° turn recorded.
    #[must_use]
    pub const fn with_turn(mut self, turn: ArcDriveTurnResult) -> Self {
        self.turn = TurnSlot::from_result(turn);
        self
    }

    /// The 0-based arc leg result, or `None` when out of range.
    #[must_use]
    pub fn leg(&self, index: usize) -> Option<ArcDriveLegResult> {
        self.legs.get(index).map(|slot| slot.result())
    }

    /// The in-place 180° turn result.
    #[must_use]
    pub const fn turn(&self) -> ArcDriveTurnResult {
        self.turn.result()
    }

    /// The signed heading error of the 0-based arc leg, in degrees.
    #[must_use]
    pub fn leg_heading_error_deg(&self, index: usize) -> Option<f32> {
        let leg = self.legs.get(index)?;
        let commanded = ArcDriveStep::Leg {
            leg: u8::try_from(index + 1).ok()?,
        }
        .commanded_delta_deg()?;
        leg.heading_error_deg(commanded)
    }

    /// The 0-based arc leg's centreline mean achieved revolutions.
    #[must_use]
    pub fn leg_revs(&self, index: usize) -> Option<f32> {
        self.legs.get(index)?.revs()
    }

    /// The in-place turn's signed heading error, in degrees.
    #[must_use]
    pub const fn turn_heading_error_deg(&self) -> Option<f32> {
        self.turn.heading_error_deg()
    }

    /// The in-place turn's mean absolute achieved revolutions.
    #[must_use]
    pub fn turn_revs(&self) -> Option<f32> {
        self.turn.revs()
    }

    /// The cumulative yaw after the 0-based arc leg, in degrees.
    ///
    /// This is the wrap-safe sum of every action's yaw delta from the run start
    /// through that leg.
    #[must_use]
    pub fn leg_cumulative_yaw_deg(&self, index: usize) -> Option<f32> {
        self.action_cumulative_yaw_deg(leg_action_index(index)?)
    }

    /// The cumulative yaw after the in-place 180° turn, in degrees.
    #[must_use]
    pub fn turn_cumulative_yaw_deg(&self) -> Option<f32> {
        self.action_cumulative_yaw_deg(4)
    }

    /// The final cumulative yaw after the last leg, in degrees.
    ///
    /// It is near ±180° because of the in-place turn when every action has
    /// telemetry.
    #[must_use]
    pub fn final_cumulative_yaw_deg(&self) -> Option<f32> {
        self.action_cumulative_yaw_deg(8)
    }

    /// The combined completion status of all nine actions.
    ///
    /// `None` unless every action has a status. A failure outranks a
    /// cancellation, which outranks success.
    #[must_use]
    pub fn overall_status(&self) -> Option<ArcDriveStatus> {
        let mut overall = self.legs[0].status?;
        for leg in &self.legs[1..] {
            overall = merge_status(overall, leg.status?);
        }
        Some(merge_status(overall, self.turn.status?))
    }

    /// Formatted Result Report row `index`, in draw order. Out-of-range indices
    /// return an empty row.
    #[must_use]
    pub fn row(&self, index: usize) -> TextBuf {
        match index {
            0 => line(format_args!("Robot-estimated; unjudged")),
            1..=4 => self.leg_row(index - 1),
            5 => self.turn_row(),
            6..=9 => self.leg_row(index - 2),
            10 => {
                let status = status_text(self.overall_status());
                line(format_args!("Status  {}", status.as_str()))
            }
            _ => TextBuf::new(),
        }
    }

    /// The action's yaw delta, `None` unless its telemetry carries both heading
    /// anchors.
    fn action_yaw_delta_deg(&self, action: usize) -> Option<f32> {
        match action {
            0..=3 => self.legs[action].yaw_delta_deg(),
            4 => self.turn.yaw_delta_deg(),
            5..=8 => self.legs[action - 1].yaw_delta_deg(),
            _ => None,
        }
    }

    /// The cumulative yaw after 0-based action `action` (0–8).
    fn action_cumulative_yaw_deg(&self, action: usize) -> Option<f32> {
        if action > 8 {
            return None;
        }
        let mut total = 0.0;
        for index in 0..=action {
            total += self.action_yaw_delta_deg(index)?;
        }
        Some(normalize_angle_deg(total))
    }

    /// The Result Report row for the 0-based arc leg.
    fn leg_row(&self, index: usize) -> TextBuf {
        let Some(leg) = self.legs.get(index) else {
            return TextBuf::new();
        };
        let Some(leg_number) = u8::try_from(index + 1).ok() else {
            return TextBuf::new();
        };
        let tag = ArcDriveStep::Leg { leg: leg_number }.tag();
        let heading = signed_one_decimal(self.leg_heading_error_deg(index), "");
        let revs = magnitude_one_decimal(self.leg_revs(index), "");
        let yaw = signed_one_decimal(self.leg_cumulative_yaw_deg(index), "");
        let status = status_text(leg.status);
        line(format_args!(
            "{tag} hdg {} rev {} yaw {} {}",
            heading.as_str(),
            revs.as_str(),
            yaw.as_str(),
            status.as_str()
        ))
    }

    /// The Result Report row for the in-place 180° turn.
    fn turn_row(&self) -> TextBuf {
        let tag = ArcDriveStep::Turn.tag();
        let heading = signed_one_decimal(self.turn_heading_error_deg(), "");
        let revs = magnitude_one_decimal(self.turn_revs(), "");
        let yaw = signed_one_decimal(self.turn_cumulative_yaw_deg(), "");
        let status = status_text(self.turn.status);
        line(format_args!(
            "{tag} hdg {} rev {} yaw {} {}",
            heading.as_str(),
            revs.as_str(),
            yaw.as_str(),
            status.as_str()
        ))
    }
}

/// Map a 0-based arc leg to its 0-based action index in the run.
const fn leg_action_index(index: usize) -> Option<usize> {
    match index {
        0..=3 => Some(index),
        4..=7 => Some(index + 1),
        _ => None,
    }
}

/// Combine two action statuses with failure outranking cancellation and
/// success.
const fn merge_status(first: ArcDriveStatus, second: ArcDriveStatus) -> ArcDriveStatus {
    match (first, second) {
        (ArcDriveStatus::Failed, _) | (_, ArcDriveStatus::Failed) => ArcDriveStatus::Failed,
        (ArcDriveStatus::Cancelled, _) | (_, ArcDriveStatus::Cancelled) => ArcDriveStatus::Cancelled,
        (ArcDriveStatus::Success, ArcDriveStatus::Success) => ArcDriveStatus::Success,
    }
}

/// Format a status label, or `--` when absent.
fn status_text(status: Option<ArcDriveStatus>) -> TextBuf {
    status.map_or_else(placeholder, |status| line(format_args!("{}", status.label())))
}
