//! Rotation adapter: drives `drive-core`'s `RotateExact` intent.
//!
//! The control law itself lives in [`drive_core::Intent`], including the
//! provisional post-stop correction phase in [`drive_core`]. This module is the
//! adapter half: it starts and stops the rotation IMU (and, with `telemetry_logs`,
//! encoder sampling), drains the IMU feedback channel and reads the latest
//! encoder sample, builds an [`Observation`], executes the model's
//! [`drive_core::IntentAction`]s, keeps the drive interrupt selected around every
//! `WaitUntil`, and maps the model's terminal outcome onto the drive task's
//! completion.
//!
//! # Telemetry logging
//!
//! Rotation trace fields and encoder sampling are enabled only when the
//! `telemetry_logs` feature is on; that feature also turns on `drive-core`'s
//! `trace` feature. Default builds sample no encoders during rotation and log
//! nothing from the rotation trace. The model never logs and never depends on
//! `defmt`.

use drive_core::{
    DriveFault, EncoderSample, Intent, IntentParams, Observation, RotationDirection, RotationMotion, Step, YawSample,
};
use embassy_time::Instant;

use crate::{
    system::state::{calibration, motion},
    task::{
        drive::{
            adapter::{self, IntentPoll, MAX_ACTIONS_PER_OBSERVATION, ModelRunLabels, ObservationSource, StepTrace},
            clear_imu_measurements,
            sensors::{
                control as lifecycle,
                data::{self as feedback, IMU_FEEDBACK_CHANNEL},
            },
            types::DriveCalibrationPath,
        },
        motor_driver::{self, MotorCommand, TrackPolicy},
        sensors::imu::ImuMeasurement,
    },
};

// ── Model adapter ─────────────────────────────────────────────────────────────

/// Completion detail for the adapter's non-blocking action guard.
///
/// Unreachable with the current model; it exists so a future defect cannot hang
/// the drive task.
const ACTION_LOOP_LABEL: &str = "RotationActionLoop";

/// Encoder sampling interval for a rotation, matching the control cadence.
#[cfg(feature = "telemetry_logs")]
const ENCODER_SAMPLING_INTERVAL_MS: u64 = 20;

/// Interval between periodic rotation trace logs when `telemetry_logs` is on.
#[cfg(feature = "telemetry_logs")]
const TRACE_LOG_INTERVAL_MS: u64 = 100;

/// Initialise a rotation intent: start the IMU (and encoders under
/// `telemetry_logs`), zero the motors and build the model intent.
pub(super) async fn init(
    degrees: f32,
    direction: RotationDirection,
    motion: RotationMotion,
    completion_requested: bool,
) -> super::state::ActiveIntent {
    lifecycle::start_rotation_imu();
    clear_imu_measurements();
    let directional_distance_scale = calibration::get_directional_distance_scale().await;
    let tuning = calibration::get_drive_tuning().await;

    motor_driver::send_motor_command(MotorCommand::SetTracks {
        left_speed: 0,
        right_speed: 0,
        policy: TrackPolicy::TRIMMED,
    })
    .await;
    motion::set_track_speeds(0, 0).await;
    feedback::clear_encoder_measurement().await;
    #[cfg(feature = "telemetry_logs")]
    lifecycle::start_encoder_sampling(ENCODER_SAMPLING_INTERVAL_MS, true).await;

    let started_at_ms = Instant::now().as_millis();
    let model = Intent::new_with_tuning(
        IntentParams::RotateExact {
            degrees,
            direction,
            motion,
            directional_distance_scale,
        },
        tuning,
        started_at_ms,
    );

    super::state::ActiveIntent::RotateExact {
        model,
        completion_requested,
        started_at_ms,
    }
}

/// Run the model until it finishes, fails or an interrupt preempts a wait.
pub(super) async fn run_rotation_poll(model: &mut Intent, started_at_ms: u64) -> IntentPoll {
    // The intent's start action must not consume a sample that arrives before the
    // first control tick; the host contract starts with an empty observation.
    let initial_observation = Observation {
        now_ms: Instant::now().as_millis(),
        encoder: None,
        yaw: None,
        body_motion: None,
    };
    let mut observation_source = RotationObservation { started_at_ms };
    let mut trace = RotationTrace::new();
    adapter::run_model(
        model,
        DriveCalibrationPath::Trimmed,
        initial_observation,
        &mut observation_source,
        &mut trace,
        ModelRunLabels {
            outcome_missing: DriveFault::RotationTimeout.label(),
            action_loop: ACTION_LOOP_LABEL,
        },
    )
    .await
}

/// Observations from the rotation IMU, encoder and adapter clock.
struct RotationObservation {
    /// The turn's start timestamp, so the IMU drain ignores stale samples.
    started_at_ms: u64,
}

impl ObservationSource for RotationObservation {
    async fn observe(&mut self) -> Observation {
        build_observation(self.started_at_ms).await
    }
}

/// The rotation adapter's decision-trace logger.
struct RotationTrace {
    /// Whether the one-time `rotate_exact` start line has been logged.
    #[cfg(feature = "telemetry_logs")]
    first_sample_logged: bool,
    /// Adapter-clock time of the last logged decision trace, for throttling.
    #[cfg(feature = "telemetry_logs")]
    last_trace_logged_ms: Option<u64>,
}

impl RotationTrace {
    /// A trace logger with no first sample or logged interval yet.
    const fn new() -> Self {
        Self {
            #[cfg(feature = "telemetry_logs")]
            first_sample_logged: false,
            #[cfg(feature = "telemetry_logs")]
            last_trace_logged_ms: None,
        }
    }
}

impl StepTrace for RotationTrace {
    fn trace(&mut self, step: &Step, observation: &Observation) {
        #[cfg(feature = "telemetry_logs")]
        if !self.first_sample_logged
            && let Some(target_yaw) = step.trace.and_then(|trace| trace.target_yaw_deg)
        {
            self.first_sample_logged = true;
            defmt::info!(
                "rotate_exact start: yaw={=?} target_yaw={=f32}°",
                observation.yaw.map(|sample| sample.yaw_deg),
                target_yaw,
            );
        }

        #[cfg(feature = "telemetry_logs")]
        if let Some(trace) = step.trace {
            let is_command = matches!(
                step.action,
                drive_core::IntentAction::SetTracks { .. } | drive_core::IntentAction::CorrectionStep { .. }
            );
            let interval_due = self
                .last_trace_logged_ms
                .is_none_or(|last| observation.now_ms.saturating_sub(last) >= TRACE_LOG_INTERVAL_MS);
            if is_command || interval_due {
                self.last_trace_logged_ms = Some(observation.now_ms);
                defmt::info!(
                    "rotate_exact trace: yaw={=?} target={=?} remaining={=f32} left_revs={=f32} right_revs={=f32} l={=?} r={=?} deadline={=?} rate={=?} predicted_rest={=?} handoff={=str} step={=?} outcome={=str} rest_delta={=?} step_target={=?} effort={=?} retry={=?} stalled={=?}",
                    trace.yaw_deg,
                    trace.target_yaw_deg,
                    trace.remaining_deg,
                    trace.achieved_left_revs,
                    trace.achieved_right_revs,
                    trace.left,
                    trace.right,
                    trace.deadline_ms,
                    trace.yaw_rate_deg_per_ms,
                    trace.predicted_rest_yaw_deg,
                    handoff_state_label(trace.handoff_state),
                    trace.correction_step,
                    adapter::step_outcome_label(trace.step_outcome),
                    trace.correction_rest_delta_deg,
                    trace.correction_step_target_yaw_deg,
                    trace.correction_effort,
                    trace.correction_retry,
                    trace.correction_stalled,
                );
            }
        }
        #[cfg(not(feature = "telemetry_logs"))]
        let _ = (step, observation);
    }

    fn action_loop_exceeded(&mut self) {
        defmt::error!(
            "rotate_exact: more than {} non-blocking actions per observation",
            MAX_ACTIONS_PER_OBSERVATION
        );
    }
}

/// Build an observation from the adapter clock and the newest sensor samples.
///
/// Default builds clear the cached encoder sample at turn init and start no
/// encoder sampling, so the encoder stays absent unless `telemetry_logs` is on.
async fn build_observation(started_at_ms: u64) -> Observation {
    let now_ms = Instant::now().as_millis();
    let encoder = feedback::get_latest_encoder_measurement()
        .await
        .map(|measurement| EncoderSample {
            left: measurement.left,
            right: measurement.right,
            timestamp_ms: measurement.timestamp_ms,
        });
    let sample = drain_latest_imu_since(started_at_ms);
    let body_motion = feedback::get_latest_body_motion_sample().await;

    Observation {
        now_ms,
        encoder,
        yaw: sample.map(|measurement| YawSample {
            yaw_deg: measurement.orientation.yaw,
            timestamp_ms: measurement.timestamp_ms,
        }),
        body_motion,
    }
}

/// The `telemetry_logs` label for the stationary rotation's handoff state.
#[cfg(feature = "telemetry_logs")]
const fn handoff_state_label(state: Option<drive_core::HandoffState>) -> &'static str {
    match state {
        Some(drive_core::HandoffState::Main) => "main",
        Some(drive_core::HandoffState::FineCorrection) => "fine_correction",
        None => "-",
    }
}

/// Drain the IMU feedback channel and return the newest sample since rotation start.
fn drain_latest_imu_since(started_at_ms: u64) -> Option<ImuMeasurement> {
    let mut latest: Option<ImuMeasurement> = None;
    while let Ok(m) = IMU_FEEDBACK_CHANNEL.receiver().try_receive() {
        if m.timestamp_ms >= started_at_ms {
            latest = Some(m);
        }
    }
    latest
}
