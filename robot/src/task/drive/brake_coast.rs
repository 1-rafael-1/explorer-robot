//! Brake, coast and idle adapter: drives `drive-core`'s settle and idle intents.
//!
//! The control law itself lives in [`drive_core::Intent`]: brake and coast emit
//! their initial motor action, sample encoder deltas at the 100 ms settle
//! cadence, reset the zero-delta count on motion and fail at the two-second
//! deadline; idle coasts and completes on its duration, or immediately at zero.
//!
//! This module is the adapter half. It starts and stops the encoder sensor for
//! brake/coast (idle starts no sensors outside `telemetry_logs`), builds an
//! [`Observation`] from the latest encoder sample and the adapter clock, executes the model's
//! [`IntentAction`]s, keeps the drive interrupt selected around every
//! `WaitUntil`, and maps the model's terminal outcome onto the drive task's
//! completion and `fault.label()`.

use drive_core::{EncoderSample, Intent, IntentParams, Observation, Step};
use embassy_time::Instant;

use crate::{
    system::state::calibration,
    task::drive::{
        adapter::{self, IntentPoll, ModelRunLabels, ObservationSource, StepTrace},
        sensors::{control as lifecycle, data as feedback},
        state::ActiveIntent,
        types::DriveCalibrationPath,
    },
};

/// Encoder sampling interval while a brake/coast settle is in progress.
const ENCODER_SAMPLING_INTERVAL_MS: u64 = 100;

/// Completion detail for the adapter's non-blocking action guard.
///
/// Unreachable with the current model; it exists so a future defect cannot hang
/// the drive task.
const ACTION_LOOP_LABEL: &str = "BrakeCoastActionLoop";

/// Completion detail for a `Finished` action without a model outcome.
///
/// Unreachable with the current model; it exists so a model defect still
/// resolves the completion.
const OUTCOME_MISSING_LABEL: &str = "BrakeCoastOutcomeMissing";

/// Initialise a brake settle intent and start encoder sampling.
pub(super) async fn init_brake(completion_requested: bool) -> ActiveIntent {
    init_settle(IntentParams::Brake, completion_requested).await
}

/// Initialise a coast settle intent and start encoder sampling.
pub(super) async fn init_coast(completion_requested: bool) -> ActiveIntent {
    init_settle(IntentParams::Coast, completion_requested).await
}

/// Initialise an idle intent. Idle starts no sensors; it still reads the
/// resolved tuning so every intent is constructed through the one tuned path.
pub(super) async fn init_idle(duration_ms: u64, completion_requested: bool) -> ActiveIntent {
    let tuning = calibration::get_drive_tuning().await;
    let model = Intent::new_with_tuning(IntentParams::Idle { duration_ms }, tuning, Instant::now().as_millis());
    ActiveIntent::Idle {
        model,
        completion_requested,
    }
}

/// Start encoder sampling and build a brake or coast intent.
async fn init_settle(params: IntentParams, completion_requested: bool) -> ActiveIntent {
    lifecycle::start_encoder_sampling(ENCODER_SAMPLING_INTERVAL_MS, true).await;
    let tuning = calibration::get_drive_tuning().await;
    let model = Intent::new_with_tuning(params, tuning, Instant::now().as_millis());
    ActiveIntent::BrakeCoast {
        model,
        completion_requested,
    }
}

/// Run a brake or coast settle until it finishes, fails or is interrupted.
pub(super) async fn run_brake_coast_poll(model: &mut Intent) -> IntentPoll {
    run_model_poll(model, true, "brake_coast").await
}

/// Run an idle intent until it finishes or is interrupted.
pub(super) async fn run_idle_poll(model: &mut Intent) -> IntentPoll {
    #[cfg(feature = "telemetry_logs")]
    lifecycle::start_encoder_sampling(ENCODER_SAMPLING_INTERVAL_MS, true).await;
    let poll = run_model_poll(model, cfg!(feature = "telemetry_logs"), "idle").await;
    #[cfg(feature = "telemetry_logs")]
    lifecycle::stop_encoder_sampling().await;
    poll
}

/// Run the model until it finishes, fails or is interrupted.
///
/// `watch_encoder` is true for brake/coast, whose model reads settle deltas, and
/// false for idle, which starts and reads no sensors outside `telemetry_logs`.
async fn run_model_poll(model: &mut Intent, watch_encoder: bool, label: &'static str) -> IntentPoll {
    let initial_observation = build_observation(watch_encoder).await;
    let mut observation_source = SettleObservation { watch_encoder };
    let mut trace = SettleTrace { label };
    adapter::run_model(
        model,
        DriveCalibrationPath::Trimmed,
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

/// Observations from the adapter clock and, for brake/coast, the encoder.
struct SettleObservation {
    /// Whether the intent reads settle encoder deltas.
    watch_encoder: bool,
}

impl ObservationSource for SettleObservation {
    async fn observe(&mut self) -> Observation {
        build_observation(self.watch_encoder).await
    }
}

/// The settle adapter's raw encoder trace logger.
struct SettleTrace {
    /// The trace phase label (`brake_coast` or `idle`).
    label: &'static str,
}

impl StepTrace for SettleTrace {
    fn trace(&mut self, _step: &Step, observation: &Observation) {
        log_settle_encoder(observation, self.label);
    }
}

/// Log the settle observation's raw encoder counts under `telemetry_logs`.
#[allow(clippy::missing_const_for_fn)]
fn log_settle_encoder(observation: &Observation, label: &'static str) {
    #[cfg(feature = "telemetry_logs")]
    defmt::info!(
        "settle trace: phase={=str} now_ms={=u64} left={=?} right={=?} sample_ms={=?}",
        label,
        observation.now_ms,
        observation.encoder.map(|sample| sample.left),
        observation.encoder.map(|sample| sample.right),
        observation.encoder.map(|sample| sample.timestamp_ms)
    );
    #[cfg(not(feature = "telemetry_logs"))]
    let _ = (observation, label);
}

/// Build an observation from the adapter clock and, for brake/coast, the newest
/// encoder sample. Idle reads no sensor and always passes `encoder: None`.
async fn build_observation(watch_encoder: bool) -> Observation {
    let now_ms = Instant::now().as_millis();
    let encoder = if watch_encoder {
        feedback::get_latest_encoder_measurement()
            .await
            .map(|measurement| EncoderSample {
                left: measurement.left,
                right: measurement.right,
                timestamp_ms: measurement.timestamp_ms,
            })
    } else {
        None
    };

    Observation {
        now_ms,
        encoder,
        yaw: None,
        body_motion: None,
    }
}
