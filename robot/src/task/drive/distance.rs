//! Distance and continuous adapter: drives `drive-core`'s distance intents.
//!
//! The control law itself lives in [`drive_core::Intent`]: encoder progress,
//! wrap-safe deltas, freshness, the stall and encoder-timeout checks, the
//! single-motor-zero anomaly, the speed ramp, tolerance completion, straight
//! heading correction and curve-yaw correction. This module is the adapter
//! half: it resolves the measured-or-nominal encoder scale, starts and stops
//! the distance IMU and encoder sampling, drains their feedback, builds an
//! [`Observation`], executes the model's [`IntentAction`]s, keeps the drive
//! interrupt selected around every `WaitUntil`, and maps the model's terminal
//! outcome onto the drive task's completion.
//!
//! The model decides freshness and timeouts; the adapter only drains and maps.
//!
//! # Telemetry logging
//!
//! `drive-core`'s trace is feature-gated and the firmware turns it on with the
//! `telemetry_logs` feature. The model never logs and never depends on `defmt`.

use defmt::info;
use drive_core::{
    DriveDirection, DriveDistanceKind, EncoderSample, Intent, IntentAction, IntentParams, Observation, YawSample,
};
use embassy_time::Instant;
use motor_cal::{Direction, DirectionalDistanceScale};
use rangefinder::{EscapeDirection, escape_interlock};

use crate::{
    system::state::{calibration, perception},
    task::{
        drive::{
            adapter::{self, ActionGuard, IntentPoll, IntentStepResult},
            api,
            sensors::{
                control as lifecycle,
                data::{self as feedback, IMU_FEEDBACK_CHANNEL},
            },
            state::ActiveIntent,
            types::{self, CompletionStatus, DriveCalibrationPath, DriveCompletion},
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

/// Internal detail for a Floor-Drop Escape that lost its interlock mid-move.
///
/// The escape raises no completion event; the label only names the terminal
/// result before its braking teardown stops the tracks.
const ESCAPE_INTERLOCK_LABEL: &str = "FloorDropEscapeInterlock";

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
    let started_at_ms = Instant::now().as_millis();
    let mut model = Intent::new(
        IntentParams::DriveDistance {
            kind,
            direction,
            speed,
            scale: scales,
        },
        started_at_ms,
    );

    // Probe the first step: a trivial distance emits `Finished` without
    // touching the sensors or motors. A non-trivial drive is left in its
    // heading-reference wait and re-stepped once the sensors are running.
    let first = model.step(&Observation {
        now_ms: started_at_ms,
        encoder: None,
        yaw: None,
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
    let started_at_ms = Instant::now().as_millis();
    let model = Intent::new(IntentParams::DriveContinuous { direction, speed }, started_at_ms);

    start_sensors(&DriveDistanceKind::Straight { distance_cm: 0.0 }).await;

    ActiveIntent::DriveContinuous {
        model,
        completion_requested,
    }
}

/// Initialise an internal Floor-Drop Escape move.
///
/// Resolves the travel direction's encoder scale, builds the fixed 80 % 5 cm
/// model intent and starts the normal distance sensor streams. The encoder
/// restart waits for the acknowledged reset before clearing cached feedback, so
/// the escape cannot latch a stale pre-reset sample as its baseline. The caller
/// wakes the drivers and has already checked the escape interlock; this never
/// runs the Floor-Drop Gate pre-flight.
pub(super) async fn init_escape(direction: EscapeDirection) -> ActiveIntent {
    let drive_direction = match direction {
        EscapeDirection::Forward => DriveDirection::Forward,
        EscapeDirection::Reverse => DriveDirection::Reverse,
    };
    let scales = drive_scales(drive_direction).await;
    let started_at_ms = Instant::now().as_millis();
    let model = Intent::new(
        IntentParams::FloorDropEscape {
            direction: drive_direction,
            scale: scales,
        },
        started_at_ms,
    );

    start_sensors(&DriveDistanceKind::Straight { distance_cm: 0.0 }).await;

    ActiveIntent::FloorDropEscape { model, direction }
}

/// Parameters for the shared intent poll loop.
struct PollParams {
    /// Calibration path for the intent's track commands.
    calibration: DriveCalibrationPath,
    /// The Floor-Drop Escape direction whose ongoing interlock is rechecked;
    /// `None` for a normal distance or continuous drive.
    escape_direction: Option<EscapeDirection>,
}

/// Run an internal Floor-Drop Escape until it finishes, faults, loses its
/// interlock or an interrupt preempts a wait.
///
/// Before every model step the opposite-sensor `Floor` and pair `Armed`
/// interlock is rechecked; the escape stops and its braking teardown stops the
/// tracks as soon as either fails, logging the current floor-drop snapshot at
/// the failure point. The escape uses the normal `Trimmed` calibration path and
/// shares the distance controller's stall and encoder-timeout handling.
pub(super) async fn run_escape_poll(model: &mut Intent, direction: EscapeDirection) -> IntentPoll {
    run_poll(
        model,
        PollParams {
            calibration: DriveCalibrationPath::Trimmed,
            escape_direction: Some(direction),
        },
    )
    .await
}

/// Run the model until it finishes, fails or an interrupt preempts a wait.
///
/// `calibration` selects the calibration path for this intent's track commands;
/// normal distance travel and continuous drive use `Trimmed`.
pub(super) async fn run_distance_poll(model: &mut Intent, calibration: DriveCalibrationPath) -> IntentPoll {
    run_poll(
        model,
        PollParams {
            calibration,
            escape_direction: None,
        },
    )
    .await
}

/// Run the model until it finishes, faults, loses the escape interlock or an
/// interrupt preempts a wait.
///
/// The escape rechecks its interlock before every step and does not emit the
/// distance trace; a normal distance or continuous drive uses
/// `params.calibration` and logs the distance trace.
async fn run_poll(model: &mut Intent, params: PollParams) -> IntentPoll {
    // A distance drive starts from the first observation the sensors can give;
    // the model captures the heading reference or waits its 50 ms bound.
    let mut observation = build_observation().await;
    let mut guard = ActionGuard::new();
    #[cfg(feature = "telemetry_logs")]
    let mut last_trace_logged_ms: Option<u64> = None;

    loop {
        if let Some(direction) = params.escape_direction {
            let status = perception::floor_drop_status();
            if !escape_interlock(status, direction) {
                info!(
                    "Floor-drop escape: interlock lost direction={=str} front={=str} rear={=str} pair={=str}",
                    types::escape_direction_label(direction),
                    perception::floor_state_label(status.front),
                    perception::floor_state_label(status.rear),
                    perception::pair_state_label(status.pair),
                );
                return IntentPoll::Step(adapter::adapter_failure(model, ESCAPE_INTERLOCK_LABEL));
            }
        }

        let step = model.step(&observation);

        #[cfg(feature = "telemetry_logs")]
        if params.escape_direction.is_none()
            && let Some(trace) = step.trace
            && last_trace_logged_ms.is_none_or(|last| observation.now_ms.saturating_sub(last) >= TRACE_LOG_INTERVAL_MS)
        {
            last_trace_logged_ms = Some(observation.now_ms);
            info!(
                "distance trace: yaw={=?} reference_yaw={=?} remaining_revs={=f32} left_revs={=f32} right_revs={=f32} heading_error={=?} left={=?} right={=?} deadline={=?}",
                trace.yaw_deg,
                trace.target_yaw_deg,
                trace.remaining_revs,
                trace.achieved_left_revs,
                trace.achieved_right_revs,
                trace.heading_error_deg,
                trace.left,
                trace.right,
                trace.deadline_ms
            );
        }

        match step.action {
            IntentAction::WaitUntil { deadline_ms } => {
                guard.reset();
                match adapter::wait_until(deadline_ms).await {
                    Some(kind) => return IntentPoll::Interrupt(kind),
                    None => observation = build_observation().await,
                }
            }
            IntentAction::Finished => {
                return IntentPoll::Step(adapter::terminal(model, OUTCOME_MISSING_LABEL));
            }
            action => {
                adapter::execute_non_blocking(action, params.calibration).await;
                if !guard.record() {
                    return IntentPoll::Step(adapter::adapter_failure(model, ACTION_LOOP_LABEL));
                }
            }
        }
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

    Observation { now_ms, encoder, yaw }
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
///
/// `start_encoder_sampling` stops the encoder task, waits for its acknowledged
/// counter reset, clears cached feedback, then starts sampling. That ordering
/// keeps a pre-reset sample from becoming the first baseline of a drive or
/// Floor-Drop Escape.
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
