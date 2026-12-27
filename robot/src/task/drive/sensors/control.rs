//! Sensor lifecycle helpers for drive intents.
//!
//! This module is the *control plane* of the sensor infrastructure: it issues
//! commands to sensor tasks (start/stop IMU streaming, send encoder commands) to
//! start and stop IMU and encoder sampling as required by each drive intent.
//!
//! # Lifecycle rules
//!
//! - Rotation intents always require IMU streaming.
//! - All distance intents (straight and curve) require IMU streaming for
//!   heading correction.
//! - Encoder sampling is required for distance driving and drift compensation.
//! - When an intent completes or is interrupted, the corresponding sensor
//!   streams must be stopped to prevent stale feedback from leaking into the
//!   next intent.
//! - Restarting encoder sampling waits for an acknowledged counter reset before
//!   clearing cached feedback and starting, so no pre-reset sample can be
//!   consumed as the next control loop's baseline.
//!
//! # Relationship to `data`
//!
//! This module *commands* sensors (start/stop). The [`super::data`] module
//! *receives* their output. Together they form the full sensor infrastructure
//! used by the drive task.

#[cfg(feature = "telemetry_logs")]
use core::sync::atomic::{AtomicBool, Ordering};

use crate::task::{
    drive::types,
    sensors::{
        encoders::{self as encoder_read},
        imu::{self, DEFAULT_FUSION_MODE},
    },
};

/// Whether telemetry holds the rotation IMU stream across rotation teardown.
///
/// Default builds have no hold and always stop the rotation IMU on teardown.
#[cfg(feature = "telemetry_logs")]
static ROTATION_IMU_HELD: AtomicBool = AtomicBool::new(false);

/// Set whether the rotation IMU stays streaming across rotation teardown.
///
/// Used only under `telemetry_logs` by the Turns Test rest-yaw observer so one
/// DMP session spans the turn and its Brake/Idle braked rest.
#[cfg(feature = "telemetry_logs")]
pub fn hold_rotation_imu(hold: bool) {
    ROTATION_IMU_HELD.store(hold, Ordering::Relaxed);
}

/// Whether the rotation IMU is held across rotation teardown.
#[cfg(feature = "telemetry_logs")]
pub fn rotation_imu_held() -> bool {
    ROTATION_IMU_HELD.load(Ordering::Relaxed)
}

/// Start IMU streaming for rotation intents.
pub fn start_rotation_imu() {
    imu::start_imu_readings();
}

/// Stop IMU streaming for rotation intents.
pub fn stop_rotation_imu() {
    imu::stop_imu_readings();
}

/// Start IMU streaming for all distance drive intents.
///
/// IMU feedback is used for heading correction on straight drives and
/// yaw-based curve correction on arc drives. The DMP fusion mode is set
/// to the system default (6-axis gyro + accel) before streaming begins.
pub fn start_distance_imu(_kind: &types::DriveDistanceKind) {
    imu::set_dmp_fusion_mode(DEFAULT_FUSION_MODE);
    imu::start_imu_readings();
}

/// Stop IMU streaming for all distance drive intents.
pub fn stop_distance_imu(_kind: &types::DriveDistanceKind) {
    imu::stop_imu_readings();
}

/// Start encoder sampling for distance intents.
///
/// The restart ordering guarantees that no pre-reset sample can be consumed as
/// a baseline or delivered after the cache is cleared:
///
/// 1. `Stop` is queued; the encoder task leaves its sampling branch and stops
///    publishing.
/// 2. An acknowledged reset is queued and awaited. FIFO command order means the
///    encoder task processes the stop first, resets both hardware counters and
///    only then acknowledges.
/// 3. With sampling stopped and `Start` not yet queued, no producer can write to
///    the cached measurement, so clearing it (when `clear_feedback` is set)
///    cannot race a late pre-reset sample.
/// 4. `Start` is queued; the next published sample is a fresh post-reset sample.
///
/// Passing `clear_feedback = false` preserves the previous cached sample while
/// still resetting the counters and restarting the sampler deterministically.
pub async fn start_encoder_sampling(interval_ms: u64, clear_feedback: bool) {
    encoder_read::send_command(encoder_read::EncoderCommand::Stop).await;
    encoder_read::reset_counters_and_wait().await;
    if clear_feedback {
        super::data::clear_encoder_measurement().await;
    }
    encoder_read::send_command(encoder_read::EncoderCommand::Start { interval_ms }).await;
}

/// Stop encoder sampling.
///
/// One-way: a subsequent [`start_encoder_sampling`] confirms the stop through
/// its acknowledged reset before clearing feedback and starting again.
pub async fn stop_encoder_sampling() {
    encoder_read::send_command(encoder_read::EncoderCommand::Stop).await;
}
