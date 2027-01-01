//! Sensor feedback channels and measurement forwarding for the drive task.
//!
//! This module owns all static sensor data channels and the functions that
//! write into or read from them. It is the *data plane* of the sensor
//! infrastructure: measurements flow in directly from sensor tasks and are
//! stored here so that drive control loops can read them on demand.
//!
//! # Channel design
//!
//! - **Encoder measurements** are stored in a mutex-guarded `Option` so the
//!   drive task always reads the latest value rather than draining a queue.
//! - **IMU measurements** are queued (capacity 16) to buffer bursts during
//!   calibration sequences at 100 Hz sampling.
//!
//! # Visibility
//!
//! All items in this module are `pub` — access is naturally limited because
//! this module itself is private within the `drive` module tree. Items called
//! by the orchestrator or IMU task are re-exported from `drive/mod.rs` where
//! needed; items used only within the drive task remain reachable only through
//! the private module path.

use drive_core::BodyMotionSample;
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel, mutex::Mutex};

use crate::task::sensors::{
    encoders::EncoderMeasurement,
    imu::{self, ImuMeasurement, ImuReadings},
};

// ── Static channels ───────────────────────────────────────────────────────────

/// Latest encoder measurement.
///
/// The encoder task forwards measurements here. Drive control loops
/// read the latest value on demand rather than draining a queue, ensuring
/// they always see fresh data even if they miss intermediate samples.
pub static LATEST_ENCODER_MEASUREMENT: Mutex<CriticalSectionRawMutex, Option<EncoderMeasurement>> = Mutex::new(None);

/// Channel for receiving IMU measurements from the IMU task.
///
/// Capacity of 16 buffers bursts during calibration sequences at 100 Hz
/// sampling. The rotation control loop drains this channel each tick.
const IMU_FEEDBACK_QUEUE_SIZE: usize = 16;

/// IMU feedback channel shared between the orchestrator and drive control loops.
pub static IMU_FEEDBACK_CHANNEL: Channel<CriticalSectionRawMutex, ImuMeasurement, IMU_FEEDBACK_QUEUE_SIZE> =
    Channel::new();

// ── Public write functions (called by encoder / IMU task) ────────────────

/// Try to update the latest encoder measurement without blocking.
///
/// Returns `true` if the update succeeded, `false` if the mutex is currently
/// held by the drive task. Used by the encoder task to avoid blocking when
/// the drive task holds the mutex during calibration.
pub fn try_send_encoder_measurement(measurement: EncoderMeasurement) -> bool {
    LATEST_ENCODER_MEASUREMENT.try_lock().is_ok_and(|mut latest| {
        *latest = Some(measurement);
        true
    })
}

/// Try to send an IMU measurement to the drive task without blocking.
///
/// Returns `true` if sent, `false` if the channel is full. Used by the
/// IMU task to avoid blocking; IMU measurements arrive at 100 Hz so
/// dropping occasional readings during heavy load is acceptable.
pub fn try_send_imu_measurement(measurement: ImuMeasurement) -> bool {
    IMU_FEEDBACK_CHANNEL.sender().try_send(measurement).is_ok()
}

/// Clear any queued IMU measurements.
///
/// Called before starting a new rotation to avoid stale samples.
/// Bounded to the known queue capacity so the loop always terminates even if
/// the IMU producer is active concurrently.
pub fn clear_imu_measurements() {
    for _ in 0..IMU_FEEDBACK_QUEUE_SIZE {
        if IMU_FEEDBACK_CHANNEL.receiver().try_receive().is_err() {
            break;
        }
    }
}

// ── Internal read / clear functions (used by drive submodules) ────────────────

/// Get the latest encoder measurement.
///
/// Returns the most recent encoder measurement, or `None` if no measurement
/// is available yet (e.g., before the encoder task has started sampling).
pub async fn get_latest_encoder_measurement() -> Option<EncoderMeasurement> {
    let latest = LATEST_ENCODER_MEASUREMENT.lock().await;
    *latest
}

/// Clear the latest encoder measurement.
///
/// Called before starting a new distance drive or calibration step to ensure
/// the next read waits for a fresh sample after the encoder counters are reset.
pub async fn clear_encoder_measurement() {
    let mut latest = LATEST_ENCODER_MEASUREMENT.lock().await;
    *latest = None;
}

/// Get the latest raw body-motion sample from the IMU task's readings.
///
/// The sample carries the raw accelerometer and gyro at the same packet as the
/// DMP orientation, whose roll and pitch supply the gravity reference. Returns
/// `None` until all three readings exist; freshness is left to the model, which
/// compares the sample timestamp with the observation clock.
pub async fn get_latest_body_motion_sample() -> Option<BodyMotionSample> {
    map_body_motion(&imu::get_latest_readings().await)
}

/// Map one IMU readings snapshot into the model's raw body-motion sample.
///
/// The timestamp is the oldest acquisition time of the three readings, so a
/// partially updated snapshot cannot look newer than its stalest component.
pub fn map_body_motion(readings: &ImuReadings) -> Option<BodyMotionSample> {
    let orientation = readings.orientation?;
    let accel = readings.raw_accel?;
    let gyro = readings.raw_gyro?;
    Some(BodyMotionSample {
        accel_g: [accel.value.x, accel.value.y, accel.value.z],
        gyro_dps: [gyro.value.x, gyro.value.y, gyro.value.z],
        roll_deg: orientation.value.roll,
        pitch_deg: orientation.value.pitch,
        timestamp_ms: accel.at_ms.min(gyro.at_ms).min(orientation.at_ms),
    })
}
