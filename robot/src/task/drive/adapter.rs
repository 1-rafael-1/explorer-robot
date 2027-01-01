//! Shared action executor for the drive task's `drive-core` model adapters.
//!
//! The rotation and distance adapters run the same executor contract: they call
//! [`Intent::step`](drive_core::Intent::step), execute the returned action, and
//! step again. This module owns the parts that are identical between them — the
//! motor commands, the interrupt-safe absolute wait and the mapping from the
//! model's terminal outcome to the adapter's step result — so there is one
//! implementation of the adapter contract rather than two subtly different
//! copies.
//!
//! The model never commands a motor, reads a clock or starts a sensor; every
//! action here is the adapter's duty.

use drive_core::{CompletionTelemetry, DriveOutcome, Intent, IntentAction, Observation, Step};
use embassy_futures::select::{Either, select};
use embassy_time::{Duration, Instant, Timer};

use crate::{
    system::state::motion,
    task::{
        drive::{api::DRIVE_INTERRUPT, types},
        motor_driver::{self, CalibrationLayers, MotorCommand, StageOperation, TrackPolicy},
    },
};

/// Maximum non-blocking actions the adapter executes against one observation.
///
/// The model never needs more than a handful: a command is always followed by a
/// `WaitUntil` or `Finished`. The guard turns a model defect into a terminal
/// fault instead of a busy loop.
pub(super) const MAX_ACTIONS_PER_OBSERVATION: u8 = 8;

/// The intermediate outcome of polling a model intent.
pub(super) enum IntentPoll {
    /// A drive interrupt arrived while the adapter waited.
    Interrupt(types::InterruptKind),
    /// The intent reached a terminal result.
    Step(IntentStepResult),
}

/// The terminal result of one model intent.
pub(super) enum IntentStepResult {
    /// The intent completed successfully with final telemetry.
    Completed {
        /// Completion telemetry captured at success.
        telemetry: CompletionTelemetry,
    },
    /// The intent failed with a static reason and telemetry snapshot.
    Failed {
        /// Failure reason identifier.
        reason: &'static str,
        /// Completion telemetry captured at failure.
        telemetry: CompletionTelemetry,
    },
}

/// Supplies a fresh observation after a model wait boundary.
pub(super) trait ObservationSource {
    /// Read the adapter clock and the newest sensor samples into an observation.
    async fn observe(&mut self) -> Observation;
}

/// Observes each model step for the adapter's feature-gated trace logging.
pub(super) trait StepTrace {
    /// Called with each step and the observation it was computed from, before
    /// the adapter handles the step's action.
    fn trace(&mut self, step: &Step, observation: &Observation);

    /// Called when the non-blocking action guard exceeds its limit.
    fn action_loop_exceeded(&mut self) {}
}

/// The terminal-detail labels for one adapter run.
pub(super) struct ModelRunLabels {
    /// Completion detail when `Finished` arrives without a model outcome.
    pub outcome_missing: &'static str,
    /// Completion detail when the non-blocking action guard trips.
    pub action_loop: &'static str,
}

/// Run a model intent until it finishes, fails or an interrupt preempts a wait.
///
/// This is the shared adapter contract: step the model, let the trace sink observe
/// the step, execute any non-blocking action under the action guard, sleep to an
/// absolute `WaitUntil` deadline with the drive interrupt selected, and map
/// `Finished` to the model's terminal result. The adapter supplies the initial
/// observation, the observation source that refreshes after each wait, the trace
/// sink and the terminal-detail labels.
pub(super) async fn run_model<O, T>(
    model: &mut Intent,
    calibration: types::DriveCalibrationPath,
    initial_observation: Observation,
    observation_source: &mut O,
    trace: &mut T,
    labels: ModelRunLabels,
) -> IntentPoll
where
    O: ObservationSource,
    T: StepTrace,
{
    let mut observation = initial_observation;
    let mut guard = ActionGuard::new();

    loop {
        let step = model.step(&observation);
        trace.trace(&step, &observation);

        match step.action {
            IntentAction::WaitUntil { deadline_ms } => {
                guard.reset();
                match wait_until(deadline_ms).await {
                    Some(kind) => return IntentPoll::Interrupt(kind),
                    None => observation = observation_source.observe().await,
                }
            }
            IntentAction::Finished => {
                return IntentPoll::Step(terminal(model, labels.outcome_missing));
            }
            action => {
                execute_non_blocking(action, calibration).await;
                if !guard.record() {
                    trace.action_loop_exceeded();
                    return IntentPoll::Step(adapter_failure(model, labels.action_loop));
                }
            }
        }
    }
}

/// Counts consecutive non-blocking actions executed against one observation.
pub(super) struct ActionGuard {
    /// How many non-blocking actions have run since the last wait.
    count: u8,
}

impl ActionGuard {
    /// Create a guard with no recorded actions.
    pub(super) const fn new() -> Self {
        Self { count: 0 }
    }

    /// Reset the count after a `WaitUntil` or `Finished` observation boundary.
    pub(super) const fn reset(&mut self) {
        self.count = 0;
    }

    /// Record one non-blocking action.
    ///
    /// Returns `false` once the guard limit is exceeded, which the caller turns
    /// into a terminal adapter fault.
    pub(super) const fn record(&mut self) -> bool {
        self.count = self.count.saturating_add(1);
        self.count <= MAX_ACTIONS_PER_OBSERVATION
    }
}

/// Execute one non-blocking model action.
///
/// `calibration` selects the calibration path for the track commands this action
/// emits. A `CorrectionStep` always routes to the trimmed guard-bypassing policy,
/// never the motor-only path. `WaitUntil` and `Finished` are observation
/// boundaries the caller handles; if either reaches this function it is ignored.
pub(super) async fn execute_non_blocking(action: IntentAction, calibration: types::DriveCalibrationPath) {
    match action {
        IntentAction::SetTracks { left, right } => send_tracks(left, right, calibration).await,
        IntentAction::CorrectionStep { left, right } => {
            send_track_command(
                MotorCommand::SetTracks {
                    left_speed: left,
                    right_speed: right,
                    policy: TrackPolicy::CORRECTION_STEP,
                },
                left,
                right,
            )
            .await;
        }
        IntentAction::BrakeAll => {
            motor_driver::send_motor_command(MotorCommand::BrakeAll).await;
            motion::set_track_speeds(0, 0).await;
        }
        IntentAction::CoastAll => {
            motor_driver::send_motor_command(MotorCommand::CoastAll).await;
            motion::set_track_speeds(0, 0).await;
        }
        IntentAction::WaitUntil { .. } | IntentAction::Finished => {}
    }
}

/// Sleep to an absolute deadline with the drive interrupt selected.
///
/// Returns the interrupt kind if `Stop` or `EmergencyBrake` preempted the wait, or
/// `None` once the deadline passed.
pub(super) async fn wait_until(deadline_ms: u64) -> Option<types::InterruptKind> {
    let wait_ms = deadline_ms.saturating_sub(Instant::now().as_millis());
    match select(DRIVE_INTERRUPT.wait(), Timer::after(Duration::from_millis(wait_ms))).await {
        Either::First(kind) => Some(kind),
        Either::Second(()) => None,
    }
}

/// Map the model's terminal outcome to an adapter step result.
///
/// A model defect that emits `Finished` without an outcome becomes a terminal
/// failure with `missing_reason` and cancellation telemetry.
pub(super) fn terminal(model: &Intent, missing_reason: &'static str) -> IntentStepResult {
    match model.outcome() {
        Some(DriveOutcome::Completed { telemetry }) => IntentStepResult::Completed { telemetry },
        Some(DriveOutcome::Failed { fault, telemetry }) => IntentStepResult::Failed {
            reason: fault.label(),
            telemetry,
        },
        None => adapter_failure(model, missing_reason),
    }
}

/// A terminal failure for an adapter guard or a missing model outcome.
pub(super) fn adapter_failure(model: &Intent, reason: &'static str) -> IntentStepResult {
    IntentStepResult::Failed {
        reason,
        telemetry: model.cancellation_telemetry(Instant::now().as_millis()),
    }
}

/// The `telemetry_logs` label for a Correction Step outcome.
#[cfg(feature = "telemetry_logs")]
pub(super) const fn step_outcome_label(outcome: Option<drive_core::StepOutcome>) -> &'static str {
    match outcome {
        Some(drive_core::StepOutcome::Running) => "running",
        Some(drive_core::StepOutcome::PredictedRestReached) => "predicted_rest",
        Some(drive_core::StepOutcome::Overshoot) => "overshoot",
        Some(drive_core::StepOutcome::Timeout) => "timeout",
        Some(drive_core::StepOutcome::Stalled) => "stalled",
        Some(drive_core::StepOutcome::Converged) => "converged",
        Some(drive_core::StepOutcome::Unconverged) => "unconverged",
        Some(drive_core::StepOutcome::Exhausted) => "exhausted",
        None => "-",
    }
}

/// Send a calibrated track command and publish the logical speeds.
async fn send_tracks(left: i8, right: i8, calibration: types::DriveCalibrationPath) {
    let command = MotorCommand::SetTracks {
        left_speed: left,
        right_speed: right,
        policy: guarded_policy(calibration),
    };
    send_track_command(command, left, right).await;
}

/// Map the drive-domain calibration choice onto the motor driver's track policy.
///
/// This is the one place [`types::DriveCalibrationPath`] is converted to the
/// motor-driver vocabulary; every distance path passes through here.
const fn guarded_policy(calibration: types::DriveCalibrationPath) -> TrackPolicy {
    TrackPolicy {
        calibration: match calibration {
            types::DriveCalibrationPath::MotorOnly => CalibrationLayers::MotorOnly,
            types::DriveCalibrationPath::Trimmed => CalibrationLayers::Trimmed,
        },
        shaping: StageOperation::Guarded,
    }
}

/// Send a track command and publish its logical speeds to motion state.
async fn send_track_command(command: MotorCommand, left: i8, right: i8) {
    motor_driver::send_motor_command(command).await;
    motion::set_track_speeds(left, right).await;
}
