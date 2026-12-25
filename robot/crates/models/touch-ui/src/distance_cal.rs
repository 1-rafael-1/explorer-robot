//! The neutral Distance Calibration Result Report.
//!
//! A completed `Distance Fwd` or `Distance Rev` run holds one
//! [`DistanceCalibrationResult`] until Back. The firmware maps its measured
//! counts, the operator's measured distance, the resulting scale and the
//! saved/not-saved outcome into this value; the model owns the labels, units and
//! placeholders the panel draws. Every missing or non-finite value renders `--`,
//! never `0`, so an unavailable measurement cannot look like a perfect result.

use crate::{
    basic_motor::{Direction, SummaryStatus},
    buffer::TextBuf,
};

/// The number of rows the Distance Calibration Result Report draws.
pub const REPORT_ROWS: usize = 6;

/// The held Result Report of one Distance Calibration run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DistanceCalibrationResult {
    /// The direction this run calibrated.
    pub direction: Direction,
    /// Accumulated centreline encoder counts used for the scale.
    pub counts: Option<u32>,
    /// The distance the operator measured, in centimetres.
    pub measured_cm: Option<i32>,
    /// The resulting scale, in counts per centimetre.
    pub counts_per_cm: Option<f32>,
    /// The counts per sprocket revolution implied by the scale.
    pub counts_per_rev: Option<f32>,
    /// The saved/not-saved status, or `None` before the commit decision.
    pub status: Option<SummaryStatus>,
}

impl DistanceCalibrationResult {
    /// A result for `direction` with no measurement or status yet.
    #[must_use]
    pub const fn empty(direction: Direction) -> Self {
        Self {
            direction,
            counts: None,
            measured_cm: None,
            counts_per_cm: None,
            counts_per_rev: None,
            status: None,
        }
    }

    /// The same result with the run's measurements and computed scale.
    #[must_use]
    pub const fn with_measurement(
        mut self,
        counts: u32,
        measured_cm: i32,
        counts_per_cm: f32,
        counts_per_rev: f32,
    ) -> Self {
        self.counts = Some(counts);
        self.measured_cm = Some(measured_cm);
        self.counts_per_cm = Some(counts_per_cm);
        self.counts_per_rev = Some(counts_per_rev);
        self
    }

    /// The same result with the run's saved/not-saved status.
    #[must_use]
    pub const fn with_status(mut self, status: SummaryStatus) -> Self {
        self.status = Some(status);
        self
    }

    /// Formatted Result Report row `index`, in draw order. Out-of-range indices
    /// return an empty row.
    #[must_use]
    pub fn row(&self, index: usize) -> TextBuf {
        match index {
            0 => line(format_args!("Direction  {}", self.direction.label())),
            1 => {
                let counts = self.counts.map_or_else(placeholder, |counts| {
                    let mut cell = TextBuf::new();
                    cell.fill(format_args!("{counts}"));
                    cell
                });
                line(format_args!("Counts  {}", counts.as_str()))
            }
            2 => {
                let measured = self.measured_cm.map_or_else(placeholder, |cm| {
                    let mut cell = TextBuf::new();
                    cell.fill(format_args!("{cm} cm"));
                    cell
                });
                line(format_args!("Measured  {}", measured.as_str()))
            }
            3 => {
                let scale = self.counts_per_cm.map_or_else(placeholder, |counts| {
                    let mut cell = TextBuf::new();
                    cell.fill(format_args!("{counts:.2}"));
                    cell
                });
                line(format_args!("Counts/cm  {}", scale.as_str()))
            }
            4 => {
                let per_rev = self.counts_per_rev.map_or_else(placeholder, |counts| {
                    let mut cell = TextBuf::new();
                    cell.fill(format_args!("{counts:.0}"));
                    cell
                });
                line(format_args!("Counts/rev  {}", per_rev.as_str()))
            }
            5 => self.status.map_or_else(placeholder, status_line),
            _ => TextBuf::new(),
        }
    }
}

/// The saved/not-saved status line, matching the Motor Calibration footer.
fn status_line(status: SummaryStatus) -> TextBuf {
    match status {
        SummaryStatus::Saved => line(format_args!("Saved")),
        SummaryStatus::NotSaved(reason) => line(format_args!("Not saved: {reason}")),
        SummaryStatus::Unconfirmed(reason) => line(format_args!("Unconfirmed: {reason}")),
    }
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
