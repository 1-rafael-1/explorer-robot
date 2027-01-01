//! Distance and continuous adapter: drives `drive-core`'s distance intents.
//!
//! The control law itself lives in [`drive_core::Intent`]: encoder progress,
//! wrap-safe deltas, freshness, the stall and encoder-timeout checks, the
//! single-motor-zero anomaly, the speed ramp, straight heading correction, the
//! closed-loop arc heading loop, the shared **Travel Landing** (ramp down,
//! Undershoot Handoff, IMU-confirmed Braked Rest, stop measurement and travel
//! Correction Steps), and the rest heading landing through the shared heading
//! landing. This module is the adapter half: it resolves the
//! measured-or-nominal encoder scale, starts and stops the distance IMU and
//! encoder sampling, drains their feedback, builds an [`Observation`], executes
//! the model's [`IntentAction`]s, keeps the drive interrupt selected around
//! every `WaitUntil`, and maps the model's terminal outcome onto the drive
//! task's completion.
//!
//! The model decides freshness and timeouts; the adapter only drains and maps.
//!
//! # Telemetry logging
//!
//! `drive-core`'s trace is feature-gated and the firmware turns it on with the
//! `telemetry_logs` feature. The model never logs and never depends on `defmt`.

use defmt::info;
use drive_core::{
    DriveDirection, DriveDistanceKind, EncoderSample, Intent, IntentAction, IntentParams, Observation, Step, YawSample,
};
use embassy_time::Instant;
use motor_cal::{Direction, DirectionalDistanceScale};

use crate::{
    system::state::calibration,
    task::{
        drive::{
            adapter::{self, IntentPoll, IntentStepResult, ModelRunLabels, ObservationSource, StepTrace},
            api,
            sensors::{
                control as lifecycle,
                data::{self as feedback, IMU_FEEDBACK_CHANNEL},
            },
            state::ActiveIntent,
            types::{CompletionStatus, DriveCalibrationPath, DriveCompletion},
        },
        sensors::imu::ImuMeasurement,
    },
};

/// Encoder sampling interval for a distance drive, matching the model's control
/// cadence.
const ENCODER_SAMPLING_INTERVAL_MS: u64 = 20;

/// Interval between high-rate distance trace logs when `telemetry_logs` is on.
#[cfg(feature = "telemetry_logs")]
const TRACE_LOG_INTERVAL_MS: u64 = 100;

/// Completion detail for the adapter's non-blocking action guard.
///
/// Unreachable with the current model; it exists so a future defect cannot hang
/// the drive task.
const ACTION_LOOP_LABEL: &str = "DistanceActionLoop";

/// Completion detail for a `Finished` action without a model outcome.
///
/// Unreachable with the current model; it exists so a model defect still
/// resolves the completion.
const OUTCOME_MISSING_LABEL: &str = "DistanceOutcomeMissing";

/// Initialise a target-distance intent.
///
/// Resolves the encoder scale, constructs the model intent and starts the
/// distance sensors. A target inside the completion tolerance finishes on the
/// model's first step, before any sensor starts or motor command; in that case
/// the completion is sent here and `None` is returned.
pub(super) async fn init(
    kind: DriveDistanceKind,
    direction: DriveDirection,
    speed: u8,
    calibration: DriveCalibrationPath,
    completion_requested: bool,
) -> Option<ActiveIntent> {
    let scales = drive_scales(direction).await;
    let approach_floor = calibration::get_motor_curve()
        .await
        .map_or(0, |curve| curve.floor_percent());
    let tuning = calibration::get_drive_tuning().await;
    let started_at_ms = Instant::now().as_millis();
    let mut model = Intent::new_with_tuning(
        IntentParams::DriveDistance {
            kind,
            direction,
            speed,
            scale: scales,
            approach_floor,
        },
        tuning,
        started_at_ms,
    );

    // Probe the first step: a trivial distance emits `Finished` without
    // touching the sensors or motors. A non-trivial drive is left in its
    // heading-reference wait and re-stepped once the sensors are running.
    let first = model.step(&Observation {
        now_ms: started_at_ms,
        encoder: None,
        yaw: None,
        body_motion: None,
    });
    if first.action == IntentAction::Finished {
        finish_without_controller(&model, completion_requested).await;
        return None;
    }

    start_sensors(&kind).await;

    Some(ActiveIntent::DriveDistance {
        model,
        completion_requested,
        calibration,
    })
}

/// Initialise a continuous drive intent.
///
/// The straight controller with no target: it starts the same sensors as
/// [`init`], but has no trivial-distance early exit because it never completes.
/// Only an interrupt or a fault can end it.
pub(super) async fn init_continuous(direction: DriveDirection, speed: u8, completion_requested: bool) -> ActiveIntent {
    let tuning = calibration::get_drive_tuning().await;
    let started_at_ms = Instant::now().as_millis();
    let model = Intent::new_with_tuning(
        IntentParams::DriveContinuous { direction, speed },
        tuning,
        started_at_ms,
    );

    start_sensors(&DriveDistanceKind::Straight { distance_cm: 0.0 }).await;

    ActiveIntent::DriveContinuous {
        model,
        completion_requested,
    }
}

/// Run the model until it finishes, fails or an interrupt preempts a wait.
///
/// `calibration` selects the calibration path for this intent's track commands;
/// normal distance travel and continuous drive use `Trimmed`.
pub(super) async fn run_distance_poll(model: &mut Intent, calibration: DriveCalibrationPath) -> IntentPoll {
    // A distance drive starts from the first observation the sensors can give;
    // the model captures the heading reference or waits its 50 ms bound.
    let initial_observation = build_observation().await;
    let mut observation_source = LiveObservation;
    let mut trace = DistanceTrace::new();
    adapter::run_model(
        model,
        calibration,
        initial_observation,
        &mut observation_source,
        &mut trace,
        ModelRunLabels {
            outcome_missing: OUTCOME_MISSING_LABEL,
            action_loop: ACTION_LOOP_LABEL,
        },
    )
    .await
}

/// Observations from the distance sensors and the adapter clock.
struct LiveObservation;

impl ObservationSource for LiveObservation {
    async fn observe(&mut self) -> Observation {
        build_observation().await
    }
}

/// The distance adapter's throttled decision-trace logger.
struct DistanceTrace {
    /// Adapter-clock time of the last logged decision trace, for throttling.
    #[cfg(feature = "telemetry_logs")]
    last_trace_logged_ms: Option<u64>,
}

impl DistanceTrace {
    /// A trace logger with no logged interval yet.
    const fn new() -> Self {
        Self {
            #[cfg(feature = "telemetry_logs")]
            last_trace_logged_ms: None,
        }
    }
}

impl StepTrace for DistanceTrace {
    fn trace(&mut self, step: &Step, observation: &Observation) {
        #[cfg(feature = "telemetry_logs")]
        if let Some(trace) = step.trace
            && self
                .last_trace_logged_ms
                .is_none_or(|last| observation.now_ms.saturating_sub(last) >= TRACE_LOG_INTERVAL_MS)
        {
            self.last_trace_logged_ms = Some(observation.now_ms);
            info!(
                "distance trace: yaw={=?} reference_yaw={=?} remaining_revs={=f32} left_revs={=f32} right_revs={=f32} heading_error={=?} left={=?} right={=?} deadline={=?} rate_revs={=?} predicted_rest_revs={=?} slip={=?} stop_encoder_revs={=?} imu_displacement_cm={=?} step_response={=?} step={=?} step_outcome={=?} rest_delta={=?} step_target={=?} effort={=?} retry={=?} stalled={=?} yaw_rate={=?} predicted_rest_yaw={=?} arc_bias={=?} arc_integral={=?}",
                trace.yaw_deg,
                trace.target_yaw_deg,
                trace.remaining_revs,
                trace.achieved_left_revs,
                trace.achieved_right_revs,
                trace.heading_error_deg,
                trace.left,
                trace.right,
                trace.deadline_ms,
                trace.travel_rate_revs_per_ms,
                trace.predicted_rest_revs,
                trace.travel_slip,
                trace.travel_stop_encoder_revs,
                trace.travel_imu_displacement_cm,
                trace.travel_step_response,
                trace.correction_step,
                adapter::step_outcome_label(trace.step_outcome),
                trace.correction_rest_delta_deg,
                trace.correction_step_target_yaw_deg,
                trace.correction_effort,
                trace.correction_retry,
                trace.correction_stalled,
                trace.yaw_rate_deg_per_ms,
                trace.predicted_rest_yaw_deg,
                trace.arc_curvature_bias,
                trace.arc_integral_bias
            );
        }
        #[cfg(not(feature = "telemetry_logs"))]
        let _ = (step, observation);
    }
}

/// Build an observation from the adapter clock and the newest sensor samples.
async fn build_observation() -> Observation {
    let now_ms = Instant::now().as_millis();
    let encoder = feedback::get_latest_encoder_measurement()
        .await
        .map(|measurement| EncoderSample {
            left: measurement.left,
            right: measurement.right,
            timestamp_ms: measurement.timestamp_ms,
        });
    let yaw = drain_latest_imu().map(|measurement| YawSample {
        yaw_deg: measurement.orientation.yaw,
        timestamp_ms: measurement.timestamp_ms,
    });
    let body_motion = feedback::get_latest_body_motion_sample().await;

    Observation {
        now_ms,
        encoder,
        yaw,
        body_motion,
    }
}

/// Drain the IMU feedback channel and return its newest sample.
///
/// The model decides whether a sample is fresh; the adapter only maps the one
/// it has.
fn drain_latest_imu() -> Option<ImuMeasurement> {
    let mut latest: Option<ImuMeasurement> = None;
    while let Ok(measurement) = IMU_FEEDBACK_CHANNEL.receiver().try_receive() {
        latest = Some(measurement);
    }
    latest
}

/// Start the distance IMU stream and encoder sampling.
async fn start_sensors(kind: &DriveDistanceKind) {
    lifecycle::start_distance_imu(kind);
    lifecycle::start_encoder_sampling(ENCODER_SAMPLING_INTERVAL_MS, true).await;
}

/// Send the completion for a drive that finished without a controller.
async fn finish_without_controller(model: &Intent, completion_requested: bool) {
    let (status, telemetry) = match adapter::terminal(model, OUTCOME_MISSING_LABEL) {
        IntentStepResult::Completed { telemetry } => (CompletionStatus::Success, telemetry),
        IntentStepResult::Failed { reason, telemetry } => (CompletionStatus::Failed(reason), telemetry),
    };
    api::send_completion(completion_requested, DriveCompletion { status, telemetry }).await;
}

/// The directional scales a new distance drive uses.
///
/// The travel direction's measured scale wins; without one, that direction uses
/// the inferred nominal scale and never borrows the other direction's measured
/// scale. The log names the scale in force once per drive.
async fn drive_scales(direction: DriveDirection) -> DirectionalDistanceScale {
    let scales = calibration::get_directional_distance_scale().await;
    let travel = match direction {
        DriveDirection::Forward => Direction::Forward,
        DriveDirection::Reverse => Direction::Reverse,
    };
    let scale = scales.scale(travel);
    let direction_label = match direction {
        DriveDirection::Forward => "forward",
        DriveDirection::Reverse => "reverse",
    };
    if scales.is_measured(travel) {
        info!(
            "Distance drive: using measured {=str} scale {=f32} counts/cm",
            direction_label,
            scale.counts_per_cm()
        );
    } else {
        info!(
            "Distance drive: no measured {=str} scale - using nominal {=f32} counts/cm",
            direction_label,
            scale.counts_per_cm()
        );
    }
    scales
}
