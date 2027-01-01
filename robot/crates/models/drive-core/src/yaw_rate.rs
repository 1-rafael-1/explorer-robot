//! Filtered yaw-rate estimation and the observed stop model.
//!
//! The estimator is fed timestamped yaw samples from [`Observation::yaw`] and
//! filters finite-difference rates with a time-constant exponential average, so
//! noisy and quantised yaw sequences produce a stable rate and a direction
//! reversal crosses zero smoothly. It is pure: the model never reads a clock.
//!
//! The stop model turns the current filtered yaw rate and an observed stop time
//! into **Predicted Rest**. The stopping time starts at a provisional default
//! and is updated from stops observed on the current floor during the turn: a
//! stop's rest delta divided by its brake-time rate is its effective stopping
//! time, clamped to a plausible band and blended into the estimate. There is no
//! per-surface lookup table.

use drive_geometry::angle::normalize_angle_deg;

use crate::{RotationDirection, YawSample};

// ── Estimator and stop-model constants ────────────────────────────────────────

/// Time constant of the exponential yaw-rate filter (ms).
///
/// Provisional: tuned with the measured rotation plant. A sample interval `dt`
/// gets weight `dt / (tau + dt)`, so the filter behaves consistently across
/// sample cadences.
const RATE_FILTER_TAU_MS: f32 = 60.0;
/// Longest sample gap treated as continuous motion (ms). A longer gap resets
/// the filter baseline and clears the rate.
const MAX_SAMPLE_GAP_MS: u64 = 200;
/// Initial effective stopping time before any stop is observed in the turn
/// (ms). Provisional: tuned from the bench stop measurements.
const DEFAULT_STOP_TIME_MS: f32 = 80.0;
/// Smallest stopping time accepted from an observed stop (ms).
const MIN_STOP_TIME_MS: f32 = 20.0;
/// Largest stopping time accepted from an observed stop (ms).
const MAX_STOP_TIME_MS: f32 = 250.0;
/// Minimum brake-time rate magnitude for a stop observation to be trusted
/// (degrees per millisecond).
const MIN_STOP_OBSERVE_RATE_DEG_PER_MS: f32 = 0.01;
/// Minimum brake-time linear rate magnitude for a travel stop observation to be
/// trusted (sprocket revolutions per millisecond).
///
/// Provisional: tuned from the travel captures. Linear rates are much smaller
/// than yaw rates in the same millisecond unit, so the rotation threshold would
/// reject every travel stop.
const MIN_STOP_OBSERVE_RATE_REVS_PER_MS: f32 = 0.000_05;
/// Weight of a new observed stop in the blended stopping-time estimate.
const STOP_OBSERVE_ALPHA: f32 = 0.5;

// ── Filtered yaw-rate estimator ──────────────────────────────────────────────

/// A filtered yaw-rate estimator fed by timestamped yaw samples.
///
/// Angles may wrap across the ±180° seam; the sample delta is normalised before
/// differencing. Duplicate or older timestamps are ignored, non-finite yaw is
/// ignored, and a gap longer than [`MAX_SAMPLE_GAP_MS`] resets the baseline and
/// clears the rate. The first valid difference seeds the filter directly; after
/// [`Self::reset_motion`] the first fresh difference after rest also seeds the
/// filter directly so motion onset is not delayed by filter memory.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct YawRateEstimator {
    /// Last accepted sample as `(yaw_deg, timestamp_ms)`.
    last_sample: Option<(f32, u64)>,
    /// Filtered yaw rate in degrees per millisecond, if a difference exists.
    filtered_rate: Option<f32>,
    /// Whether the next valid difference should seed the filter directly.
    restart_filter: bool,
}

impl YawRateEstimator {
    /// Create an estimator with no samples.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            last_sample: None,
            filtered_rate: None,
            restart_filter: false,
        }
    }

    /// Feed one timestamped yaw sample.
    ///
    /// Stale or duplicate timestamps, non-finite yaw values and a zero time
    /// difference leave the estimator unchanged.
    pub fn update(&mut self, sample: YawSample) {
        if !sample.yaw_deg.is_finite() {
            return;
        }
        let Some((last_yaw, last_ms)) = self.last_sample else {
            self.last_sample = Some((sample.yaw_deg, sample.timestamp_ms));
            return;
        };
        if sample.timestamp_ms <= last_ms {
            return;
        }
        let dt = sample.timestamp_ms - last_ms;
        self.last_sample = Some((sample.yaw_deg, sample.timestamp_ms));
        if dt > MAX_SAMPLE_GAP_MS {
            self.filtered_rate = None;
            self.restart_filter = false;
            return;
        }

        let delta = normalize_angle_deg(sample.yaw_deg - last_yaw);
        #[allow(clippy::cast_precision_loss)]
        let dt_f = dt as f32;
        let raw_rate = delta / dt_f;
        let alpha = dt_f / (RATE_FILTER_TAU_MS + dt_f);
        self.filtered_rate = Some(match self.filtered_rate {
            Some(previous) if !self.restart_filter => previous + alpha * (raw_rate - previous),
            _ => raw_rate,
        });
        self.restart_filter = false;
    }

    /// The filtered yaw rate in degrees per millisecond, if available.
    #[must_use]
    pub const fn rate_deg_per_ms(&self) -> Option<f32> {
        self.filtered_rate
    }

    /// The last accepted yaw angle, if a sample has been seen.
    #[must_use]
    pub const fn last_yaw(&self) -> Option<f32> {
        match self.last_sample {
            Some((yaw, _)) => Some(yaw),
            None => None,
        }
    }

    /// The last accepted sample timestamp, if a sample has been seen.
    #[must_use]
    pub const fn last_timestamp_ms(&self) -> Option<u64> {
        match self.last_sample {
            Some((_, timestamp_ms)) => Some(timestamp_ms),
            None => None,
        }
    }

    /// Mark the robot as confirmed at rest.
    ///
    /// The reported rate becomes zero and the next valid difference seeds the
    /// filter directly, so a Correction Step detects motion onset without
    /// carrying the previous step's filter memory.
    pub const fn reset_motion(&mut self) {
        self.filtered_rate = Some(0.0);
        self.restart_filter = true;
    }
}

impl Default for YawRateEstimator {
    fn default() -> Self {
        Self::new()
    }
}

// ── Linear rate estimator (travel) ───────────────────────────────────────────

/// A filtered linear-rate estimator for travel progress in revolutions.
///
/// It shares the yaw estimator's filter time constant and gap behaviour, but
/// differences positions directly with no angular wrapping. The first valid
/// difference seeds the filter; [`Self::reset_motion`] restarts it at rest so a
/// travel Correction Step detects its own motion onset.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PositionRateEstimator {
    /// Last accepted sample as `(position_revs, timestamp_ms)`.
    last_sample: Option<(f32, u64)>,
    /// Filtered rate in revolutions per millisecond, if a difference exists.
    filtered_rate: Option<f32>,
    /// Whether the next valid difference seeds the filter directly.
    restart_filter: bool,
}

impl PositionRateEstimator {
    /// Create an estimator with no samples.
    pub const fn new() -> Self {
        Self {
            last_sample: None,
            filtered_rate: None,
            restart_filter: false,
        }
    }

    /// Feed one position sample in revolutions.
    pub fn update(&mut self, position_revs: f32, timestamp_ms: u64) {
        if !position_revs.is_finite() {
            return;
        }
        let Some((last_position, last_ms)) = self.last_sample else {
            self.last_sample = Some((position_revs, timestamp_ms));
            return;
        };
        if timestamp_ms <= last_ms {
            return;
        }
        let dt = timestamp_ms - last_ms;
        self.last_sample = Some((position_revs, timestamp_ms));
        if dt > MAX_SAMPLE_GAP_MS {
            self.filtered_rate = None;
            self.restart_filter = false;
            return;
        }
        #[allow(clippy::cast_precision_loss)]
        let dt_f = dt as f32;
        let raw_rate = (position_revs - last_position) / dt_f;
        let alpha = dt_f / (RATE_FILTER_TAU_MS + dt_f);
        self.filtered_rate = Some(match self.filtered_rate {
            Some(previous) if !self.restart_filter => previous + alpha * (raw_rate - previous),
            _ => raw_rate,
        });
        self.restart_filter = false;
    }

    /// The filtered rate in revolutions per millisecond, if available.
    pub const fn rate_per_ms(&self) -> Option<f32> {
        self.filtered_rate
    }

    /// Mark the robot as confirmed at rest.
    pub const fn reset_motion(&mut self) {
        self.filtered_rate = Some(0.0);
        self.restart_filter = true;
    }
}

// ── Observed stop model ───────────────────────────────────────────────────────

/// The observed stopping behaviour used to compute **Predicted Rest**.
///
/// The model holds one effective stopping time in milliseconds: how long the
/// current yaw rate would have to coast to produce the stopping angle seen after
/// a brake. It starts at a provisional default and blends in every trusted stop
/// observed during the turn.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StopModel {
    /// Effective stopping time in milliseconds.
    stop_time_ms: f32,
}

impl StopModel {
    /// Create a stop model with the provisional default stopping time.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            stop_time_ms: DEFAULT_STOP_TIME_MS,
        }
    }

    /// The current effective stopping time in milliseconds.
    #[must_use]
    pub const fn stop_time_ms(&self) -> f32 {
        self.stop_time_ms
    }

    /// The heading the robot is predicted to rest at if it brakes now.
    ///
    /// `yaw_deg` is the current absolute yaw; `rate_deg_per_ms` is the filtered
    /// absolute yaw rate, or `None` for no motion.
    #[must_use]
    pub fn predicted_rest_yaw(&self, yaw_deg: f32, rate_deg_per_ms: Option<f32>) -> f32 {
        self.predicted_rest_position(yaw_deg, rate_deg_per_ms)
    }

    /// The linear position the robot is predicted to rest at if it brakes now.
    ///
    /// `position` and `rate_per_ms` share one position unit (sprocket
    /// revolutions for the travel landing); `None` means no motion.
    #[must_use]
    pub fn predicted_rest_position(&self, position: f32, rate_per_ms: Option<f32>) -> f32 {
        position + rate_per_ms.unwrap_or(0.0) * self.stop_time_ms
    }

    /// Blend one observed stop into the stopping-time estimate.
    ///
    /// The observed stopping time is the signed rest delta from `brake_yaw_deg`
    /// divided by the signed brake-time rate. A missing, tiny, moving-away or
    /// non-finite observation is ignored; a trusted one is clamped to the
    /// plausible band and blended with [`STOP_OBSERVE_ALPHA`].
    pub fn observe_stop(&mut self, brake_yaw_deg: f32, brake_rate_deg_per_ms: Option<f32>, rest_yaw_deg: f32) {
        let delta = normalize_angle_deg(rest_yaw_deg - brake_yaw_deg);
        self.observe_stop_delta(delta, brake_rate_deg_per_ms, MIN_STOP_OBSERVE_RATE_DEG_PER_MS);
    }

    /// Blend one observed linear stop into the stopping-time estimate.
    ///
    /// `brake_position`, `rest_position` and `brake_rate_per_ms` share one
    /// position unit (sprocket revolutions for the travel landing).
    pub fn observe_stop_position(&mut self, brake_position: f32, brake_rate_per_ms: Option<f32>, rest_position: f32) {
        let delta = rest_position - brake_position;
        self.observe_stop_delta(delta, brake_rate_per_ms, MIN_STOP_OBSERVE_RATE_REVS_PER_MS);
    }

    /// Blend one signed stop delta into the stopping-time estimate.
    fn observe_stop_delta(&mut self, delta: f32, brake_rate: Option<f32>, min_rate: f32) {
        let Some(rate) = brake_rate else {
            return;
        };
        if !rate.is_finite() || rate.abs() < min_rate {
            return;
        }
        let measured = delta / rate;
        if !measured.is_finite() || measured <= 0.0 {
            return;
        }
        let clamped = measured.clamp(MIN_STOP_TIME_MS, MAX_STOP_TIME_MS);
        self.stop_time_ms += STOP_OBSERVE_ALPHA * (clamped - self.stop_time_ms);
    }
}

impl Default for StopModel {
    fn default() -> Self {
        Self::new()
    }
}

// ── Direction helper ──────────────────────────────────────────────────────────

/// Project an absolute yaw rate onto the turn's remaining-heading direction.
///
/// Positive means the heading is moving toward the target (reducing the
/// remaining error); negative means it is moving away.
#[must_use]
pub const fn rate_toward_target(rate_deg_per_ms: f32, direction: RotationDirection) -> f32 {
    match direction {
        RotationDirection::Clockwise => -rate_deg_per_ms,
        RotationDirection::CounterClockwise => rate_deg_per_ms,
    }
}
