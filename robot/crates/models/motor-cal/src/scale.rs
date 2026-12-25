//! The Distance Calibration scale: counts per centimetre, and the counts per
//! sprocket revolution that follow from it.
//!
//! **Distance Calibration** stores one measured number: how many encoder counts
//! one real-world centimetre of travel produces. It is measured, not assumed —
//! the accumulated counts of a driven leg divided by the distance the operator
//! tapes out — so surface friction and track wear are folded into the same
//! figure as the sprocket geometry.
//!
//! Counts per sprocket revolution is then derived from that scale and the
//! sprocket circumference, so the firmware no longer needs a
//! pulses-per-revolution constant: the circumference is the only geometry input,
//! and [`SPROCKET_CIRCUMFERENCE_CM`] re-exports the shared figure from
//! `drive-geometry`.
//!
//! Derivation is fallible. A zero or negative measured distance cannot be
//! divided by, and a scale outside [`MIN_PLAUSIBLE_COUNTS_PER_CM`]..=
//! [`MAX_PLAUSIBLE_COUNTS_PER_CM`] means the run measured something other than
//! the robot's travel, so it is rejected with a re-run reason rather than saved.
//!
//! The robot has one scale per travel direction: the **Directional Distance
//! Scale** is a Forward and a Reverse [`DistanceScale`], each independently
//! measured or nominal. An unmeasured direction falls back to
//! [`DistanceScale::nominal`] and is never filled from the other direction.

use crate::curve_maths::Direction;

/// The smallest plausible encoder scale, in counts per centimetre.
///
/// The band is deliberately generous: the uncertainty is in a tape measure, not
/// in the model. A result below it means the run barely moved.
pub const MIN_PLAUSIBLE_COUNTS_PER_CM: f32 = 5.0;

/// The largest plausible encoder scale, in counts per centimetre.
///
/// A result above it means the robot was held back or the counts came from the
/// wrong track.
pub const MAX_PLAUSIBLE_COUNTS_PER_CM: f32 = 100.0;

// Re-exported so `motor_cal::scale::SPROCKET_CIRCUMFERENCE_CM` and the flat
// `motor_cal::SPROCKET_CIRCUMFERENCE_CM` path keep working; the figure itself
// lives in `drive-geometry`.
pub use drive_geometry::SPROCKET_CIRCUMFERENCE_CM;

/// The inferred encoder counts per sprocket revolution: 11 pulses per motor
/// revolution behind a 30:1 gearbox.
///
/// This is the hardware inference the bench run in ticket 09 confirms. It is an
/// input to [`NOMINAL_COUNTS_PER_CM`], never a pulse constant the drive path
/// applies directly.
pub const INFERRED_COUNTS_PER_SPROCKET_REV: f32 = 330.0;

/// The nominal encoder scale: [`INFERRED_COUNTS_PER_SPROCKET_REV`] spread over
/// [`SPROCKET_CIRCUMFERENCE_CM`], in counts per centimetre.
///
/// **Inferred, not measured.** The drive path falls back to
/// [`DistanceScale::nominal`] when no Distance Calibration record exists, so a
/// fresh robot still drives (roughly) the distance it was asked for instead of
/// the roughly three times too far the retired 960-counts-per-revolution
/// constant produced. Ticket 09's bench run decides whether this figure stays.
pub const NOMINAL_COUNTS_PER_CM: f32 = INFERRED_COUNTS_PER_SPROCKET_REV / SPROCKET_CIRCUMFERENCE_CM;

/// The encoder scale: encoder counts per centimetre of travel.
///
/// Construct it with [`from_measurement`](Self::from_measurement) from a
/// Distance Calibration run, or with
/// [`from_counts_per_cm`](Self::from_counts_per_cm) from a known figure. Both
/// reject an implausible scale; a decoded flash record carries the scale that was
/// validated when it was written.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DistanceScale {
    /// The measured counts per centimetre.
    counts_per_cm: f32,
}

impl DistanceScale {
    /// The scale implied by `counts` accumulated encoder counts over the
    /// operator's `measured_cm`.
    ///
    /// # Errors
    ///
    /// Returns [`ScaleError::NoDistance`] when `measured_cm` is zero, negative or
    /// not finite, and [`ScaleError::Implausible`] when the resulting scale falls
    /// outside the plausibility band.
    // The cast is the `f32` conversion of a count total, which is far below the
    // exact-integer range of `f32`. `f32::from` is unavailable in a `no_std`
    // const context and the caller's value is a measurement, not a literal.
    #[allow(clippy::cast_precision_loss)]
    pub fn from_measurement(counts: u32, measured_cm: f32) -> Result<Self, ScaleError> {
        if !measured_cm.is_finite() || measured_cm <= 0.0 {
            return Err(ScaleError::NoDistance);
        }
        Self::from_counts_per_cm(counts as f32 / measured_cm)
    }

    /// The inferred fallback scale used until Distance Calibration has run.
    ///
    /// It is [`NOMINAL_COUNTS_PER_CM`] by construction, so it is inside the
    /// plausibility band and needs no validation. The drive path uses it when the
    /// calibration state leaf holds no measured scale; a measured scale always
    /// replaces it.
    #[must_use]
    pub const fn nominal() -> Self {
        Self {
            counts_per_cm: NOMINAL_COUNTS_PER_CM,
        }
    }

    /// A scale from a known counts-per-centimetre figure.
    ///
    /// # Errors
    ///
    /// Returns [`ScaleError::Implausible`] when `counts_per_cm` is outside
    /// [`MIN_PLAUSIBLE_COUNTS_PER_CM`]..=[`MAX_PLAUSIBLE_COUNTS_PER_CM`],
    /// including when it is not a finite number.
    pub fn from_counts_per_cm(counts_per_cm: f32) -> Result<Self, ScaleError> {
        if !(MIN_PLAUSIBLE_COUNTS_PER_CM..=MAX_PLAUSIBLE_COUNTS_PER_CM).contains(&counts_per_cm) {
            return Err(ScaleError::Implausible { counts_per_cm });
        }
        Ok(Self { counts_per_cm })
    }

    /// A scale that was validated when it was written to flash.
    ///
    /// Only the payload decoder uses this: a checksummed record was validated by
    /// [`from_counts_per_cm`](Self::from_counts_per_cm) before it was stored, so
    /// re-applying today's band would wrongly reject a record written under an
    /// older one.
    pub(crate) const fn from_stored(counts_per_cm: f32) -> Self {
        Self { counts_per_cm }
    }

    /// The measured scale, in encoder counts per centimetre.
    #[must_use]
    pub const fn counts_per_cm(self) -> f32 {
        self.counts_per_cm
    }

    /// The counts per sprocket revolution implied by `circumference_cm`.
    ///
    /// `None` when the circumference is zero, negative or not finite: such a
    /// sprocket has no meaningful revolution.
    #[must_use]
    pub fn counts_per_rev(self, circumference_cm: f32) -> Option<f32> {
        if !circumference_cm.is_finite() || circumference_cm <= 0.0 {
            return None;
        }
        Some(self.counts_per_cm * circumference_cm)
    }
}

/// The runtime **Direction Speed Trim** derived from a [`DirectionalDistanceScale`].
///
/// The larger direction scale is the reference (the direction with more encoder
/// counts per centimetre, and therefore the slower ground speed for a given
/// motor speed). Each direction's trim is its scale divided by that reference,
/// so every trim is in `0.0..=1.0` and both are `1.0` when the scales are equal
/// or both nominal. An unmeasured direction contributes its nominal fallback to
/// the reference and never borrows the other direction's measured scale.
///
/// The trim scales the common **Target Speed** before the Motor Calibration
/// Curve's leg inversion, so equal requested track speeds produce equal ground
/// speed. The identity trim is the motor-only factor: the curve is applied with
/// no trim.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DirectionSpeedTrim {
    /// The Forward trim factor, in `0.0..=1.0`.
    forward: f32,
    /// The Reverse trim factor, in `0.0..=1.0`.
    reverse: f32,
}

impl DirectionSpeedTrim {
    /// Derive the trim from `scales`.
    ///
    /// The reference is the larger of the Forward and Reverse scales in force,
    /// where an unmeasured direction resolves to [`DistanceScale::nominal`].
    /// Both trims are `1.0` when the scales are equal, including when both are
    /// nominal.
    #[must_use]
    pub fn from_scales(scales: DirectionalDistanceScale) -> Self {
        let forward = scales.scale(Direction::Forward).counts_per_cm();
        let reverse = scales.scale(Direction::Reverse).counts_per_cm();
        let reference = if forward >= reverse { forward } else { reverse };
        if reference.is_finite() && reference > 0.0 {
            Self {
                forward: (forward / reference).clamp(0.0, 1.0),
                reverse: (reverse / reference).clamp(0.0, 1.0),
            }
        } else {
            Self::identity()
        }
    }

    /// The identity trim: `1.0` for both directions.
    ///
    /// This is the motor-only resolution factor: the Motor Calibration Curve is
    /// applied with no Direction Speed Trim.
    #[must_use]
    pub const fn identity() -> Self {
        Self {
            forward: 1.0,
            reverse: 1.0,
        }
    }

    /// The trim factor for `direction`, in `0.0..=1.0`.
    #[must_use]
    pub const fn trim(self, direction: Direction) -> f32 {
        match direction {
            Direction::Forward => self.forward,
            Direction::Reverse => self.reverse,
        }
    }
}

/// Why a Distance Calibration scale was rejected.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ScaleError {
    /// The operator's measured distance was zero, negative or not finite.
    NoDistance,
    /// The resulting scale is outside the plausibility band, so the run must be
    /// repeated.
    Implausible {
        /// The rejected scale, in counts per centimetre.
        counts_per_cm: f32,
    },
}

impl ScaleError {
    /// A short, stable phrase naming the reason for an operator log.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::NoDistance => "no measured distance",
            Self::Implausible { .. } => "implausible counts/cm - re-run",
        }
    }
}

/// The pair of direction-keyed Distance Scales, each independently measured or
/// nominal.
///
/// The Forward and Reverse scales are stored separately and never mirror each
/// other: an unmeasured direction resolves to [`DistanceScale::nominal`] even
/// when the other direction has a measured scale. Overall Distance Calibration
/// is loaded only when both directions are measured.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DirectionalDistanceScale {
    /// The Forward direction's measured scale, or `None` when unmeasured.
    forward: Option<DistanceScale>,
    /// The Reverse direction's measured scale, or `None` when unmeasured.
    reverse: Option<DistanceScale>,
}

impl DirectionalDistanceScale {
    /// A pair with neither direction measured; both resolve to nominal.
    #[must_use]
    pub const fn nominal() -> Self {
        Self {
            forward: None,
            reverse: None,
        }
    }

    /// A pair from the measured scales of each direction.
    ///
    /// `None` marks that direction unmeasured, so it resolves to nominal and is
    /// never replaced by the other direction's scale.
    #[must_use]
    pub const fn new(forward: Option<DistanceScale>, reverse: Option<DistanceScale>) -> Self {
        Self { forward, reverse }
    }

    /// The measured scale for `direction`, or `None` when it is unmeasured.
    #[must_use]
    pub const fn measured(self, direction: Direction) -> Option<DistanceScale> {
        match direction {
            Direction::Forward => self.forward,
            Direction::Reverse => self.reverse,
        }
    }

    /// Whether `direction` has a measured scale.
    #[must_use]
    pub const fn is_measured(self, direction: Direction) -> bool {
        self.measured(direction).is_some()
    }

    /// The scale in force for `direction`: its measured scale, or nominal when it
    /// has not been measured.
    ///
    /// An unmeasured direction never borrows the other direction's scale.
    #[must_use]
    pub const fn scale(self, direction: Direction) -> DistanceScale {
        match self.measured(direction) {
            Some(scale) => scale,
            None => DistanceScale::nominal(),
        }
    }

    /// Whether both directions are measured.
    #[must_use]
    pub const fn both_measured(self) -> bool {
        self.forward.is_some() && self.reverse.is_some()
    }

    /// The same pair with `direction` marked measured at `scale`, preserving the
    /// other direction.
    #[must_use]
    pub const fn with_scale(self, direction: Direction, scale: DistanceScale) -> Self {
        match direction {
            Direction::Forward => Self {
                forward: Some(scale),
                ..self
            },
            Direction::Reverse => Self {
                reverse: Some(scale),
                ..self
            },
        }
    }

    /// The same pair with `direction` unmeasured (nominal fallback), preserving
    /// the other direction.
    #[must_use]
    pub const fn with_unmeasured(self, direction: Direction) -> Self {
        match direction {
            Direction::Forward => Self { forward: None, ..self },
            Direction::Reverse => Self { reverse: None, ..self },
        }
    }
}
