//! Encoder reading task for motor speed measurement
//!
//! This module provides a dedicated task for reading encoder pulse counts from both motors.
//! It separates sensing (encoder reading) from actuation (motor control), following the same
//! architecture pattern as the IMU sensor task.
//!
//! # Architecture
//!
//! The encoder task operates independently from motor control:
//! - **Sensing**: Reads encoder pulse counts at configurable intervals
//! - **Data channel**: Publishes measurements directly to the drive task via `try_send_encoder_measurement`
//! - **Commands**: Accepts control commands (start/stop/reset)
//! - **Power Management**: Can be stopped when not needed
//!
//! # Usage Patterns
//!
//! ## Basic Sampling
//! ```rust
//! // Start reading at 20Hz (50ms interval)
//! encoder_read::send_command(EncoderCommand::Start { interval_ms: 50 }).await;
//!
//! // Stop when done
//! encoder_read::send_command(EncoderCommand::Stop).await;
//! ```
//!
//! ## Delta Tracking (Measuring Motion)
//! ```rust
//! // Reset counters before a maneuver
//! encoder_read::send_command(EncoderCommand::Reset).await;
//!
//! // Perform the maneuver
//! motor_driver::send_command(SetSpeed { speed: 50 }).await;
//! Timer::after(Duration::from_secs(2)).await;
//!
//! // Read the measurement - absolute counts ARE the delta since reset
//! let measurement = wait_for_encoder_event().await;
//! let pulses = measurement.left;  // This is the delta!
//! ```
//!
//! Callers that must know the reset has been applied before they clear cached
//! feedback or restart sampling use [`reset_counters_and_wait`]. It waits for
//! the encoder task to zero both hardware counters and acknowledge the request;
//! the drive task's restart path then clears its cached measurement while
//! sampling is stopped and only afterwards sends `Start`.
//!
//! # Encoder Hardware
//!
//! - **Type**: Single-channel pulse counting (not quadrature)
//! - **Resolution**: 8 pulses per motor revolution
//! - **Gear Ratio**: 120:1 (960 pulses per output shaft revolution)
//! - **Reading Method**: PWM input mode counting rising edges
//! - **Counter Size**: 16-bit (0-65535, wraps around)
//! - **Pins**: Left encoder GPIO 9, Right encoder GPIO 11
//!
//! # Sampling Rate Guidelines
//!
//! - **20-50 Hz** (20-50ms): Good for most control loops
//! - **10 Hz** (100ms): Power-saving mode, suitable for monitoring
//! - **100 Hz** (10ms): High-frequency feedback for precise control
//!
//! Note: Faster sampling increases CPU load but provides better time resolution

use core::sync::atomic::{AtomicU32, Ordering};

use defmt::info;
use embassy_futures::select::{Either, select};
use embassy_rp::pwm::Pwm;
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel, signal::Signal};
use embassy_time::{Duration, Instant, Timer};

use crate::task::drive;

/// Commands for encoder reading control
#[derive(Debug, Clone, Copy)]
pub enum EncoderCommand {
    /// Start continuous encoder sampling
    ///
    /// # Parameters
    /// - `interval_ms`: Time between samples in milliseconds (e.g., 50 = 20Hz)
    Start {
        /// Sampling interval in milliseconds
        interval_ms: u64,
    },

    /// Stop encoder sampling (power saving)
    Stop,

    /// Reset all encoder counters to zero
    ///
    /// Useful for measuring deltas during maneuvers. After reset, the next
    /// measurement will show how many pulses occurred since the reset. This
    /// command is fire-and-forget; [`EncoderCommand::ResetAcknowledged`] and
    /// [`reset_counters_and_wait`] confirm the reset was applied.
    Reset,

    /// Reset all encoder counters to zero and acknowledge `request` once applied.
    ///
    /// The reset is applied before the acknowledgement is signalled, in both
    /// the sampling and stopped branches, so a waiting caller knows every later
    /// sample is post-reset. The request id lets a waiter ignore stale
    /// acknowledgements from earlier resets.
    ResetAcknowledged {
        /// Monotonic request id echoed back when the reset is applied.
        request: u32,
    },
}

/// Size of the command queue for encoder control
const COMMAND_QUEUE_SIZE: usize = 16;
/// Command channel for encoder control
static ENCODER_COMMAND_CHANNEL: Channel<CriticalSectionRawMutex, EncoderCommand, COMMAND_QUEUE_SIZE> = Channel::new();

/// Next acknowledged-reset request id.
static NEXT_RESET_REQUEST: AtomicU32 = AtomicU32::new(1);
/// Highest acknowledged reset request the encoder task has applied.
static APPLIED_RESET_REQUEST: AtomicU32 = AtomicU32::new(0);
/// Wakes a caller waiting for an acknowledged reset.
static RESET_ACK: Signal<CriticalSectionRawMutex, u32> = Signal::new();

/// Send a command to the encoder task
pub async fn send_command(command: EncoderCommand) {
    ENCODER_COMMAND_CHANNEL.sender().send(command).await;
}

/// Reset both encoder counters and wait until the encoder task has applied the
/// reset.
///
/// The reset is queued with a monotonic request id and the caller waits for the
/// matching acknowledgement, which the encoder task signals only after zeroing
/// both hardware counters. A stale acknowledgement from an earlier reset is
/// ignored. Combine this with a preceding [`EncoderCommand::Stop`] when the
/// caller must clear cached feedback with no producer able to refill it.
pub async fn reset_counters_and_wait() {
    let request = NEXT_RESET_REQUEST.fetch_add(1, Ordering::Relaxed);
    send_command(EncoderCommand::ResetAcknowledged { request }).await;
    loop {
        if APPLIED_RESET_REQUEST.load(Ordering::Acquire) >= request {
            return;
        }
        let acknowledged = RESET_ACK.wait().await;
        if acknowledged >= request {
            return;
        }
    }
}

/// Record that request `request` was applied and wake any waiting caller.
fn acknowledge_reset(request: u32) {
    let applied = APPLIED_RESET_REQUEST.fetch_max(request, Ordering::AcqRel).max(request);
    RESET_ACK.signal(applied);
}

/// Receive a command (internal use by encoder task)
async fn receive_command() -> EncoderCommand {
    ENCODER_COMMAND_CHANNEL.receiver().receive().await
}

/// Encoder measurement data
///
/// Contains pulse counts from both motors and a timestamp.
/// Counts are 16-bit values (0-65535) that wrap around on overflow.
#[derive(Debug, Clone, Copy, defmt::Format)]
pub struct EncoderMeasurement {
    /// Left motor encoder count
    pub left: u16,
    /// Right motor encoder count
    pub right: u16,
    /// Timestamp of measurement in milliseconds since boot
    pub timestamp_ms: u64,
}

/// Encoder channels for both motors
struct EncoderChannels {
    /// Encoder input for left motor
    left: Pwm<'static>,
    /// Encoder input for right motor
    right: Pwm<'static>,
}

impl EncoderChannels {
    /// Reset all encoder counters to zero
    fn reset_all(&self) {
        self.left.set_counter(0);
        self.right.set_counter(0);
    }

    /// Read all encoder counts at once
    fn read_all(&self) -> EncoderMeasurement {
        let timestamp_ms = Instant::now().as_millis();
        EncoderMeasurement {
            left: self.left.counter(),
            right: self.right.counter(),
            timestamp_ms,
        }
    }
}

/// Apply one control command to the sampler state.
///
/// A reset zeroes both hardware counters before any acknowledgement is
/// signalled. The same handler runs in the sampling and stopped branches, so a
/// reset never loses its acknowledgement and a waiting caller cannot deadlock.
fn apply_command(encoders: &EncoderChannels, command: EncoderCommand, sampling: &mut bool, interval_ms: &mut u64) {
    match command {
        EncoderCommand::Start {
            interval_ms: new_interval,
        } => {
            if *sampling {
                info!(
                    "Encoder sampling already active, updating interval to {}ms",
                    new_interval
                );
            } else {
                info!("Starting encoder sampling at {}ms interval", new_interval);
                *sampling = true;
            }
            *interval_ms = new_interval;
        }
        EncoderCommand::Stop => {
            if *sampling {
                info!("Stopping encoder sampling");
                *sampling = false;
            }
        }
        EncoderCommand::Reset => {
            info!("Resetting encoder counters");
            encoders.reset_all();
        }
        EncoderCommand::ResetAcknowledged { request } => {
            info!("Resetting encoder counters (request {})", request);
            encoders.reset_all();
            acknowledge_reset(request);
        }
    }
}

/// Encoder reading task
///
/// Manages encoder sampling and publishes measurements via events.
/// Supports start/stop and manual reset.
///
/// # Parameters
/// - `encoder_left`: PWM channel configured as encoder input for left motor (GPIO 9)
/// - `encoder_right`: PWM channel configured as encoder input for right motor (GPIO 11)
#[embassy_executor::task]
pub async fn encoder_read(encoder_left: Pwm<'static>, encoder_right: Pwm<'static>) {
    info!("Encoder read task started");

    let encoders = EncoderChannels {
        left: encoder_left,
        right: encoder_right,
    };

    // Task state
    let mut sampling = false;
    let mut interval_ms = 50u64; // Default 20Hz

    loop {
        if sampling {
            // Wait for either a command or the sampling interval. Selecting the
            // command channel lets Stop/Reset be applied promptly instead of
            // waiting out the interval, so a restart acknowledgement is fast and
            // a stale pre-reset sample cannot sit in flight behind a timeout.
            match select(receive_command(), Timer::after(Duration::from_millis(interval_ms))).await {
                Either::First(command) => apply_command(&encoders, command, &mut sampling, &mut interval_ms),
                Either::Second(()) => {
                    let measurement = encoders.read_all();
                    // The drive task holds the encoder mutex only during calibration;
                    // dropping a reading then is benign — the drive loop isn't consuming them.
                    let _ = drive::try_send_encoder_measurement(measurement);
                }
            }
        } else {
            // Not sampling, wait for the next command
            let command = receive_command().await;
            apply_command(&encoders, command, &mut sampling, &mut interval_ms);
        }
    }
}
