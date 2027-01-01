//! Pure combination of the Drive Tuning calibration phases.
//!
//! The phase ledger holds the derived values of each measurement phase and
//! resolves them onto the loaded motor-floor ladder. The covering policy
//! combines the static rest lower bound with the post-motion Braked Rest
//! windows (the landing-like stop as primary input and the moderate-stop
//! windows as supplementary input) using the per-field maximum.

use super::{
    constants::MIN_REST_CAPTURE_SAMPLES,
    derivation::{derive_landing_stop_still_tuning, derive_post_motion_still_tuning},
    vocabulary::{
        DerivationError, HeadingGainTuning, MotionOnsetTuning, PostMotionRestSample, StillTuning, StopTuning,
    },
};
use crate::tuning::DriveTuning;

/// The derived values from each Drive Tuning Calibration measurement phase.
///
/// A missing phase leaves the corresponding fields of the ladder untouched, so
/// a partially completed run still resolves to the phase values it measured.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DriveTuningPhases {
    /// Stillness thresholds and rest yaw delta, once derived.
    pub still: Option<StillTuning>,
    /// Stop-time default/limits and stop-observation gates, once derived.
    pub stop: Option<StopTuning>,
    /// Motion-onset gates, once derived.
    pub motion_onset: Option<MotionOnsetTuning>,
    /// Straight heading loop gains, once derived.
    pub heading_gains: Option<HeadingGainTuning>,
}

impl DriveTuningPhases {
    /// No phase derived yet.
    pub const EMPTY: Self = Self {
        still: None,
        stop: None,
        motion_onset: None,
        heading_gains: None,
    };

    /// Record the derived stillness tuning.
    #[must_use]
    pub const fn with_still(self, still: StillTuning) -> Self {
        Self {
            still: Some(still),
            ..self
        }
    }

    /// Record the derived stop-time tuning.
    #[must_use]
    pub const fn with_stop(self, stop: StopTuning) -> Self {
        Self {
            stop: Some(stop),
            ..self
        }
    }

    /// Record the derived motion-onset tuning.
    #[must_use]
    pub const fn with_motion_onset(self, motion_onset: MotionOnsetTuning) -> Self {
        Self {
            motion_onset: Some(motion_onset),
            ..self
        }
    }

    /// Record the derived straight heading loop gains.
    #[must_use]
    pub const fn with_heading_gains(self, heading_gains: HeadingGainTuning) -> Self {
        Self {
            heading_gains: Some(heading_gains),
            ..self
        }
    }

    /// Apply every recorded phase onto `tuning`, leaving absent phases at the
    /// values already in `tuning` (the loaded motor-floor ladder).
    #[must_use]
    pub const fn resolve(self, mut tuning: DriveTuning) -> DriveTuning {
        if let Some(still) = self.still {
            tuning = tuning.with_still_tuning(still);
        }
        if let Some(stop) = self.stop {
            tuning = tuning.with_stop_tuning(stop);
        }
        if let Some(motion_onset) = self.motion_onset {
            tuning = tuning.with_motion_onset_tuning(motion_onset);
        }
        if let Some(heading_gains) = self.heading_gains {
            tuning = tuning.with_heading_gain_tuning(heading_gains);
        }
        tuning
    }
}

/// The post-motion stillness tuning derived from the moderate-stop windows
/// measured so far, or `None` while too few rest samples exist to derive it.
///
/// # Errors
///
/// Returns the derivation errors other than insufficient samples from
/// [`derive_post_motion_still_tuning`].
pub fn post_motion_still_tuning(
    post_motion_samples: &[PostMotionRestSample],
) -> Result<Option<StillTuning>, DerivationError> {
    if post_motion_samples.len() < MIN_REST_CAPTURE_SAMPLES {
        return Ok(None);
    }
    match derive_post_motion_still_tuning(post_motion_samples) {
        Ok(still) => Ok(Some(still)),
        Err(DerivationError::InsufficientSamples { .. }) => Ok(None),
        Err(error) => Err(error),
    }
}

/// The post-motion stillness tuning derived from the moderate-stop windows
/// measured so far, covered with the static lower bound, or `None` while too
/// few rest samples exist to derive it.
///
/// # Errors
///
/// Returns the derivation errors other than insufficient samples from
/// [`derive_post_motion_still_tuning`].
pub fn covering_post_motion_still_tuning(
    static_still: StillTuning,
    post_motion_samples: &[PostMotionRestSample],
) -> Result<Option<StillTuning>, DerivationError> {
    Ok(
        post_motion_still_tuning(post_motion_samples)?
            .map(|post_motion_still| static_still.covering(post_motion_still)),
    )
}

/// The landing-like stop's stillness tuning derived from its post-motion
/// samples, or `None` while too few rest samples exist to derive it.
///
/// # Errors
///
/// Returns the derivation errors other than insufficient samples from
/// [`derive_landing_stop_still_tuning`].
pub fn landing_stop_still_tuning(samples: &[PostMotionRestSample]) -> Result<Option<StillTuning>, DerivationError> {
    if samples.len() < MIN_REST_CAPTURE_SAMPLES {
        return Ok(None);
    }
    match derive_landing_stop_still_tuning(samples) {
        Ok(still) => Ok(Some(still)),
        Err(DerivationError::InsufficientSamples { .. }) => Ok(None),
        Err(error) => Err(error),
    }
}

/// Combine the stillness sources into the applied stillness tuning.
///
/// The static lower bound is covered by the primary landing-like stop and the
/// supplementary moderate-stop post-motion windows, taking each field's
/// covering maximum.
#[must_use]
pub const fn covering_still_tuning(
    static_still: StillTuning,
    landing_stop_still: StillTuning,
    moderate_post_motion_still: StillTuning,
) -> StillTuning {
    static_still.covering(landing_stop_still.covering(moderate_post_motion_still))
}

impl DriveTuning {
    /// Return this tuning with the static-rest derived values applied.
    #[must_use]
    pub const fn with_still_tuning(self, still: StillTuning) -> Self {
        let mut tuning = self;
        tuning.still_accel_residual_g = still.still_accel_residual_g;
        tuning.still_gyro_dps = still.still_gyro_dps;
        tuning.rest_delta_deg = still.rest_delta_deg;
        tuning
    }

    /// Return this tuning with the brake/stop derived values applied.
    #[must_use]
    pub const fn with_stop_tuning(self, stop: StopTuning) -> Self {
        let mut tuning = self;
        tuning.default_stop_time_ms = stop.default_stop_time_ms;
        tuning.min_stop_time_ms = stop.min_stop_time_ms;
        tuning.max_stop_time_ms = stop.max_stop_time_ms;
        tuning.min_stop_observe_rate_deg_per_ms = stop.min_stop_observe_rate_deg_per_ms;
        tuning.min_stop_observe_rate_revs_per_ms = stop.min_stop_observe_rate_revs_per_ms;
        tuning.fine_stop_observe_rate_deg_per_ms = stop.fine_stop_observe_rate_deg_per_ms;
        tuning
    }

    /// Return this tuning with the step/breakaway derived values applied.
    #[must_use]
    pub const fn with_motion_onset_tuning(self, onset: MotionOnsetTuning) -> Self {
        let mut tuning = self;
        tuning.motion_onset_rate_deg_per_ms = onset.motion_onset_rate_deg_per_ms;
        tuning.motion_onset_rate_revs_per_ms = onset.motion_onset_rate_revs_per_ms;
        tuning
    }

    /// Return this tuning with the heading plant derived gains applied.
    #[must_use]
    pub const fn with_heading_gain_tuning(self, heading: HeadingGainTuning) -> Self {
        let mut tuning = self;
        tuning.straight_imu_kp = heading.straight_imu_kp;
        tuning.straight_imu_ki = heading.straight_imu_ki;
        tuning.straight_imu_kd = heading.straight_imu_kd;
        tuning
    }
}
