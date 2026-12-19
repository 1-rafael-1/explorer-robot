//! The neutral Attitude Zero Calibration snapshot and its Prompt surface.
//!
//! The firmware publishes this snapshot at the panel's telemetry rate while an
//! Attitude Zero Calibration runs; the UI is the only formatter. Every value is
//! typed — the prompt state, live Raw pitch and roll, the frozen captured Raw
//! pitch and roll, capture progress and the explicit failure or rejection
//! reason — so the firmware never sends preformatted text.
//!
//! The snapshot owns the dynamic status line, formatted into a fixed-capacity
//! [`TextBuf`] and kept inside the panel's 48-byte row, and builds the
//! [`PromptView`] the running Procedure shows, taking the title and the screen
//! Stop returns to from the Procedure's own identity.
//!
//! This module is panel-only: nothing here reaches Activity State or the Link
//! Protocol.

use core::fmt::Write as _;

use crate::{
    buffer::TextBuf,
    screens::{AttitudePromptActions, Procedure, PromptView},
};

/// Why an Attitude Zero capture failed or was rejected.
///
/// The reason is carried on the snapshot so the panel can name it explicitly;
/// the model owns the threshold and the labels stay short enough for the prompt.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AttitudeFailure {
    /// No qualifying still window appeared before the timeout.
    NotStill,
    /// The captured correction's total tilt exceeded the limit.
    TotalTiltTooLarge {
        /// The captured correction's total tilt in degrees.
        total_tilt_deg: f32,
    },
}

impl AttitudeFailure {
    /// A short, stable phrase naming the reason.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::NotStill => "not still",
            Self::TotalTiltTooLarge { .. } => "total tilt too large",
        }
    }
}

/// The presentation state of an Attitude Zero Calibration prompt.
///
/// `Failed` and `Rejected` are distinct states so the panel can present a
/// timeout or failed capture separately from a captured result refused by the
/// total-tilt sanity check. Neither saves anything.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AttitudeCalibrationState {
    /// The Procedure is waiting for the operator to tap Capture.
    Ready,
    /// The still window is accumulating.
    Capturing,
    /// A qualifying capture is frozen and waiting for Save or Redo.
    Captured,
    /// The capture failed, carrying its explicit reason.
    Failed(AttitudeFailure),
    /// The captured result was rejected, carrying its explicit reason.
    Rejected(AttitudeFailure),
}

/// One panel-only snapshot of a running Attitude Zero Calibration.
///
/// The firmware builds this from the latest Uncorrected Orientation and the
/// model's capture state, then publishes it into the panel-only state module.
/// The UI formats the status line and the Prompt view from it; nothing here is
/// preformatted or allocated.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AttitudeCalibrationSnapshot {
    /// The current prompt state.
    pub state: AttitudeCalibrationState,
    /// The live Raw pitch, in degrees, or `None` before a reading.
    pub raw_pitch_deg: Option<f32>,
    /// The live Raw roll, in degrees, or `None` before a reading.
    pub raw_roll_deg: Option<f32>,
    /// The frozen captured Raw pitch, in degrees, or `None` without a result.
    pub captured_pitch_deg: Option<f32>,
    /// The frozen captured Raw roll, in degrees, or `None` without a result.
    pub captured_roll_deg: Option<f32>,
    /// Capture progress percent (0–100), when the running capture reports one.
    pub progress: Option<u8>,
}

impl AttitudeCalibrationSnapshot {
    /// A neutral snapshot for the procedure's first frame.
    ///
    /// It opens in [`AttitudeCalibrationState::Ready`] with no measured values,
    /// so the panel can show the Prompt from the moment the Procedure starts,
    /// before the runner publishes its first real snapshot.
    #[must_use]
    pub const fn starting() -> Self {
        Self {
            state: AttitudeCalibrationState::Ready,
            raw_pitch_deg: None,
            raw_roll_deg: None,
            captured_pitch_deg: None,
            captured_roll_deg: None,
            progress: None,
        }
    }

    /// The compile-time instruction the Prompt draws for the current state.
    ///
    /// The failure and rejection instructions carry the explicit reason so a
    /// timeout is never mistaken for an implausible captured result.
    #[must_use]
    pub const fn instruction(&self) -> &'static str {
        match self.state {
            AttitudeCalibrationState::Ready => "Place robot flat. Tap Capture.",
            AttitudeCalibrationState::Capturing => "Hold still while capture runs.",
            AttitudeCalibrationState::Captured => "Captured. Save or Redo.",
            AttitudeCalibrationState::Failed(AttitudeFailure::NotStill) => "Capture failed: not still.",
            AttitudeCalibrationState::Failed(AttitudeFailure::TotalTiltTooLarge { .. }) => {
                "Capture failed: total tilt too large."
            }
            AttitudeCalibrationState::Rejected(AttitudeFailure::NotStill) => "Capture rejected: not still.",
            AttitudeCalibrationState::Rejected(AttitudeFailure::TotalTiltTooLarge { .. }) => {
                "Capture rejected: total tilt too large."
            }
        }
    }

    /// The action availability the Prompt draws for the current state.
    ///
    /// Ready offers Capture; Capturing offers no action (the header Stop stays
    /// available); Captured offers Save and Redo; a failure or rejection offers
    /// Redo to return to Ready.
    #[must_use]
    pub const fn actions(&self) -> AttitudePromptActions {
        match self.state {
            AttitudeCalibrationState::Ready => AttitudePromptActions {
                capture: true,
                save: false,
                redo: false,
            },
            AttitudeCalibrationState::Capturing => AttitudePromptActions {
                capture: false,
                save: false,
                redo: false,
            },
            AttitudeCalibrationState::Captured => AttitudePromptActions {
                capture: false,
                save: true,
                redo: true,
            },
            AttitudeCalibrationState::Failed(_) | AttitudeCalibrationState::Rejected(_) => AttitudePromptActions {
                capture: false,
                save: false,
                redo: true,
            },
        }
    }

    /// The pitch and roll the status line displays.
    ///
    /// A captured or rejected state shows the frozen captured Raw result; every
    /// other state shows the live Raw readings.
    const fn displayed_pitch_roll(&self) -> (Option<f32>, Option<f32>) {
        match self.state {
            AttitudeCalibrationState::Captured | AttitudeCalibrationState::Rejected(_) => {
                (self.captured_pitch_deg, self.captured_roll_deg)
            }
            AttitudeCalibrationState::Ready
            | AttitudeCalibrationState::Capturing
            | AttitudeCalibrationState::Failed(_) => (self.raw_pitch_deg, self.raw_roll_deg),
        }
    }

    /// The one dynamic status line the Prompt draws below the instruction.
    ///
    /// The pre-zero values are labelled `Raw` and formatted to two decimals,
    /// with `--` before a reading. While capturing or captured, a reported
    /// progress percentage follows the values.
    #[must_use]
    pub fn status_text(&self) -> TextBuf {
        let (pitch, roll) = self.displayed_pitch_roll();
        let mut line = TextBuf::new();
        let _ = match (pitch, roll) {
            (Some(pitch), Some(roll)) => write!(line, "Raw pitch={pitch:.2} roll={roll:.2}"),
            (Some(pitch), None) => write!(line, "Raw pitch={pitch:.2} roll=--"),
            (None, Some(roll)) => write!(line, "Raw pitch=-- roll={roll:.2}"),
            (None, None) => write!(line, "Raw pitch=-- roll=--"),
        };
        if matches!(
            self.state,
            AttitudeCalibrationState::Capturing | AttitudeCalibrationState::Captured
        ) && let Some(progress) = self.progress
        {
            let _ = write!(line, " {}%", progress.min(100));
        }
        line
    }

    /// Build the Prompt this Procedure shows, taking its title and where Stop
    /// returns from the Procedure's own identity.
    #[must_use]
    pub fn prompt_view(&self) -> PromptView {
        let view = PromptView::for_procedure(Procedure::Attitude, self.instruction())
            .with_attitude_actions(self.actions())
            .with_status(self.status_text());
        self.progress
            .map_or(view, |progress| view.with_progress(progress.min(100)))
    }
}

impl Default for AttitudeCalibrationSnapshot {
    /// The same neutral snapshot as [`AttitudeCalibrationSnapshot::starting`].
    fn default() -> Self {
        Self::starting()
    }
}
