//! Gravity-referenced body-motion conversion.
//!
//! The drive observation carries a raw inertial sample from the IMU: the raw
//! accelerometer and gyro readings plus the DMP roll and pitch at that packet.
//! This module turns the sample into a stillness/motion signal for a drive that
//! translates independently of its wheels: the accelerometer reading is
//! compared with the gravity vector implied by roll and pitch (attitude
//! compensation), and the gyro must be quiet.
//!
//! The attitude convention matches the DMP Z-Y-X Euler orientation
//! `R = Rz(yaw) · Ry(pitch) · Rx(roll)` with the sensor Z axis up at rest, so
//! the expected accelerometer reading is
//! `(-sin(pitch), sin(roll)·cos(pitch), cos(roll)·cos(pitch))` in g.
//!
//! Gravity is cancelled per sample from the DMP attitude. The residual is not
//! bias-corrected: the sample carries the raw accelerometer and gyroscope from
//! the DMP packet, and the DMP Bias Snapshot's bias words only correct the
//! DMP's own calibrated outputs and its fusion. Static sensor offsets and any
//! remaining attitude error are therefore absorbed into the calibrated
//! stillness thresholds, which the Drive Tuning Calibration measures on this
//! same raw signal. No per-stop static accelerometer reference is captured or
//! stored, and the calibrated stillness thresholds are applied to this
//! per-sample residual and the quiet gyro.
//!
//! The conversion is pure: it never reads a clock, starts a sensor or
//! allocates. Timestamps arrive with the observation.

use libm::{cosf, sinf, sqrtf};

use crate::{
    BodyMotionSample, Observation,
    tuning::{BODY_MOTION_STALE_MS, DriveTuning},
};

/// The gravity-referenced body-motion measurements for one observation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BodyMotion {
    /// Norm of the accelerometer residual after subtracting the expected
    /// gravity vector, in g.
    pub accel_residual_g: f32,
    /// Norm of the raw gyro rate, in degrees per second.
    pub gyro_rate_dps: f32,
    /// Gravity-referenced accelerometer residual vector in g, in sensor axes.
    ///
    /// The x component is the sensor's forward axis, used by the travel
    /// landing's logged-only along-travel displacement estimate.
    pub accel_residual_vec_g: [f32; 3],
    /// Timestamp of the evaluated sample in milliseconds.
    pub timestamp_ms: u64,
}

impl BodyMotion {
    /// Evaluate the observation's body-motion sample.
    ///
    /// Returns `None` when the observation has no body-motion sample, when the
    /// sample is stale (older than `BODY_MOTION_STALE_MS` before `obs.now_ms`),
    /// or when any component is non-finite. A stale or missing sample is never
    /// evidence of stillness.
    #[must_use]
    pub fn from_observation(obs: &Observation) -> Option<Self> {
        let sample = obs.body_motion?;
        Self::evaluate(obs.now_ms, sample)
    }

    /// Evaluate the observation's body-motion sample only when it is newer than
    /// `last_timestamp_ms`, advancing that consumption timestamp for every raw
    /// sample seen.
    ///
    /// The travel landing consumes fresh samples at its own cadence; keeping
    /// the duplicate/sample-order check here makes this the single evaluation
    /// of a usable, not-yet-consumed body sample. A stale or invalid sample is
    /// still marked consumed, matching the previous adapter behaviour.
    pub(crate) fn from_observation_after(obs: &Observation, last_timestamp_ms: &mut u64) -> Option<Self> {
        let sample = obs.body_motion?;
        if sample.timestamp_ms == 0 || sample.timestamp_ms <= *last_timestamp_ms {
            return None;
        }
        *last_timestamp_ms = sample.timestamp_ms;
        Self::evaluate(obs.now_ms, sample)
    }

    /// Evaluate one raw sample at `now_ms`.
    fn evaluate(now_ms: u64, sample: BodyMotionSample) -> Option<Self> {
        if now_ms.saturating_sub(sample.timestamp_ms) > BODY_MOTION_STALE_MS {
            return None;
        }
        let residual = gravity_residual_g(sample)?;
        Some(Self {
            accel_residual_g: norm3(residual),
            gyro_rate_dps: norm3(sample.gyro_dps),
            accel_residual_vec_g: residual,
            timestamp_ms: sample.timestamp_ms,
        })
    }

    /// Whether the body is still under the resolved tuning thresholds.
    ///
    /// Both the gravity-referenced accelerometer residual and the raw gyro rate
    /// must be inside `tuning`'s stillness thresholds.
    #[must_use]
    pub fn is_still_with_tuning(self, tuning: DriveTuning) -> bool {
        self.accel_residual_g <= tuning.still_accel_residual_g && self.gyro_rate_dps <= tuning.still_gyro_dps
    }
}

/// The gravity-referenced accelerometer residual vector for one sample, in g.
///
/// Returns `None` when any component is non-finite. The residual's x axis is
/// the sensor's forward axis, used by the travel landing's logged-only
/// displacement estimate.
pub fn gravity_residual_g(sample: BodyMotionSample) -> Option<[f32; 3]> {
    if !sample_is_finite(sample) {
        return None;
    }
    let roll = sample.roll_deg.to_radians();
    let pitch = sample.pitch_deg.to_radians();
    let (sin_roll, cos_roll) = (sinf(roll), cosf(roll));
    let (sin_pitch, cos_pitch) = (sinf(pitch), cosf(pitch));
    let expected_gravity_g = [-sin_pitch, sin_roll * cos_pitch, cos_roll * cos_pitch];
    Some([
        sample.accel_g[0] - expected_gravity_g[0],
        sample.accel_g[1] - expected_gravity_g[1],
        sample.accel_g[2] - expected_gravity_g[2],
    ])
}

/// Whether every component of `sample` is finite.
fn sample_is_finite(sample: BodyMotionSample) -> bool {
    sample.accel_g.iter().all(|component| component.is_finite())
        && sample.gyro_dps.iter().all(|component| component.is_finite())
        && sample.roll_deg.is_finite()
        && sample.pitch_deg.is_finite()
}

/// Euclidean norm of a three-axis vector.
#[allow(clippy::suboptimal_flops)]
fn norm3(vector: [f32; 3]) -> f32 {
    sqrtf((vector[0] * vector[0]) + (vector[1] * vector[1]) + (vector[2] * vector[2]))
}
