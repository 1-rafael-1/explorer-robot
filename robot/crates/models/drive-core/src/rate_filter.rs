//! The shared exponential rate filter behind the yaw and travel estimators.
//!
//! [`YawRateEstimator`](crate::YawRateEstimator) and the travel position-rate
//! estimator both turn timestamped position samples into a filtered rate with
//! the same exponential average, sample-gap baseline reset and motion-reset
//! behaviour. The only difference is whether the sample delta wraps across a
//! periodic seam (yaw) or differences positions directly (travel), so that is
//! configuration here rather than two copies of the filter.
//!
//! The filter is pure and allocation-free: time arrives with each sample.

use drive_geometry::angle::normalize_angle_deg;

use crate::tuning::MAX_SAMPLE_GAP_MS;

/// A filtered first-difference rate estimator with configurable wrap handling.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RateFilter {
    /// Last accepted sample as `(value, timestamp_ms)`.
    last_sample: Option<(f32, u64)>,
    /// Filtered rate in value units per millisecond, if a difference exists.
    filtered_rate: Option<f32>,
    /// Time constant of the exponential filter (milliseconds).
    filter_tau_ms: f32,
    /// Whether the next valid difference should seed the filter directly.
    restart_filter: bool,
    /// Whether sample deltas wrap across the ±180 seam.
    wrap_angle: bool,
}

impl RateFilter {
    /// Create a filter with no samples.
    #[must_use]
    pub const fn new(filter_tau_ms: f32, wrap_angle: bool) -> Self {
        Self {
            last_sample: None,
            filtered_rate: None,
            filter_tau_ms,
            restart_filter: false,
            wrap_angle,
        }
    }

    /// Create a filter with a different filter time constant (milliseconds).
    ///
    /// The time constant only affects future samples, so a rate already seeded
    /// from an earlier phase is preserved.
    #[must_use]
    pub const fn with_filter_tau_ms(mut self, filter_tau_ms: f32) -> Self {
        self.filter_tau_ms = filter_tau_ms;
        self
    }

    /// Feed one timestamped sample.
    ///
    /// Stale or duplicate timestamps, non-finite values and a zero time
    /// difference leave the filter unchanged. A gap longer than
    /// [`MAX_SAMPLE_GAP_MS`] resets the baseline and clears the rate.
    pub fn update(&mut self, value: f32, timestamp_ms: u64) {
        if !value.is_finite() {
            return;
        }
        let Some((last_value, last_ms)) = self.last_sample else {
            self.last_sample = Some((value, timestamp_ms));
            return;
        };
        if timestamp_ms <= last_ms {
            return;
        }
        let dt = timestamp_ms - last_ms;
        self.last_sample = Some((value, timestamp_ms));
        if dt > MAX_SAMPLE_GAP_MS {
            self.filtered_rate = None;
            self.restart_filter = false;
            return;
        }

        let delta = if self.wrap_angle {
            normalize_angle_deg(value - last_value)
        } else {
            value - last_value
        };
        #[allow(clippy::cast_precision_loss)]
        let dt_f = dt as f32;
        let raw_rate = delta / dt_f;
        let alpha = dt_f / (self.filter_tau_ms + dt_f);
        self.filtered_rate = Some(match self.filtered_rate {
            Some(previous) if !self.restart_filter => previous + alpha * (raw_rate - previous),
            _ => raw_rate,
        });
        self.restart_filter = false;
    }

    /// The filtered rate in value units per millisecond, if available.
    #[must_use]
    pub const fn rate(&self) -> Option<f32> {
        self.filtered_rate
    }

    /// The last accepted `(value, timestamp_ms)`, if a sample has been seen.
    #[must_use]
    pub const fn last_sample(&self) -> Option<(f32, u64)> {
        self.last_sample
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
