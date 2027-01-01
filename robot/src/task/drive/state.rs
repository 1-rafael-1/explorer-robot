//! Drive loop data structures.
//!
//! This module defines the core state types owned by the drive task's main loop.
//! It is deliberately free of behaviour — no command handling, no motor commands,
//! no sensor calls. That logic lives in [`super::dispatch`].
//!
//! # Intent lifecycle
//!
//! An intent is a state machine for one motion behaviour. It is created by a
//! control module's async `init()`, which owns sensor setup, polled by the intent
//! loop via the module's `run_step()`, and torn down via its
//! [`teardown()`](ActiveIntent::teardown) descriptor. The dispatch owns teardown
//! (stopping sensors on completion or interrupt); the control modules own the
//! runtime logic.
//!
//! Each intent carries:
//! - A controller half: the `drive-core` model that owns the control law.
//! - A completion flag — whether the caller expects a [`DriveCompletion`]
//! - A teardown descriptor — which sensors to stop on completion or interrupt
//! - Cancellation telemetry — what data to report if interrupted
//!
//! Commands that complete instantly (e.g. `Differential`) are **not** intents;
//! they are fire-and-forget, handled directly by the dispatch.
//!
//! # Types
//!
//! - [`ActiveIntent`]: the currently executing drive intent, together with its
//!   completion flag, teardown descriptor, and runtime state.
//! - [`DriveLoop`]: top-level state struct — holds the active intent (if any).
//!   Motor-driver standby state is not cached here; the motor driver task
//!   publishes it in `system::state::motor_enable` and the dispatch reads that
//!   single authoritative state.

use drive_core::Intent;
use embassy_time::Instant;

use super::types::DriveCalibrationPath;

/// The drive intent currently being executed by the drive task.
pub(super) enum ActiveIntent {
    /// An in-place or while-moving rotation towards a target angle.
    RotateExact {
        /// The `drive-core` model that owns the turn and correction control law.
        model: Intent,
        /// Whether this intent should emit a completion event when finished.
        completion_requested: bool,
        /// Wall-clock start time used for duration telemetry (milliseconds).
        started_at_ms: u64,
    },
    /// A drive to a fixed straight or curved distance.
    DriveDistance {
        /// The `drive-core` model that owns the distance control law.
        model: Intent,
        /// Whether this intent should emit a completion event when finished.
        completion_requested: bool,
        /// Which calibration layers its track commands apply.
        calibration: DriveCalibrationPath,
    },
    /// A continuous drive: a speed and heading held until interrupted.
    DriveContinuous {
        /// The `drive-core` model that owns the continuous control law.
        model: Intent,
        /// Whether this intent should emit a completion event when finished.
        completion_requested: bool,
    },
    /// Active idle intent backed by the `drive-core` model.
    Idle {
        /// The `drive-core` model that owns the coast and duration timing.
        model: Intent,
        /// Whether this intent should emit a completion event when finished.
        completion_requested: bool,
    },
    /// Active brake/coast settle intent backed by the `drive-core` model.
    BrakeCoast {
        /// The `drive-core` model that owns the settle control law.
        model: Intent,
        /// Whether this intent should emit a completion event when finished.
        completion_requested: bool,
    },
}

/// Top-level state for the drive task's main control loop.
///
/// The motor drivers' enable state is not cached here: the motor driver task is
/// the only owner of the standby pin and publishes its applied state in
/// `system::state::motor_enable`, which the dispatch reads for every wake and
/// Standby decision.
pub(super) struct DriveLoop {
    /// The intent currently being executed, if any.
    pub(super) active_intent: Option<ActiveIntent>,
}

impl DriveLoop {
    /// Create a new `DriveLoop` with no active intent.
    pub(super) const fn new() -> Self {
        Self { active_intent: None }
    }
}

impl ActiveIntent {
    /// Return the `IntentTeardown` descriptor for this active intent.
    ///
    /// `completed` is true only for a successful completion. A completed
    /// distance drive stops its sensors without touching the motors so the
    /// Braked Rest Short Brake stays latched; failures and interrupts keep the
    /// safety motor stop.
    pub(super) const fn teardown(&self, completed: bool) -> super::types::IntentTeardown {
        match self {
            Self::RotateExact { .. } => super::types::IntentTeardown::RotationImu,
            Self::DriveDistance { .. } if completed => super::types::IntentTeardown::DistanceImu,
            Self::DriveDistance { .. } | Self::DriveContinuous { .. } => {
                super::types::IntentTeardown::DistanceImuAndMotors
            }
            Self::Idle { .. } => super::types::IntentTeardown::None,
            Self::BrakeCoast { .. } => super::types::IntentTeardown::EncoderSettle,
        }
    }

    /// Returns true if this intent requested a completion event.
    pub(super) const fn completion_requested(&self) -> bool {
        match self {
            Self::RotateExact {
                completion_requested, ..
            }
            | Self::DriveDistance {
                completion_requested, ..
            }
            | Self::DriveContinuous {
                completion_requested, ..
            }
            | Self::Idle {
                completion_requested, ..
            }
            | Self::BrakeCoast {
                completion_requested, ..
            } => *completion_requested,
        }
    }

    /// Returns cancellation telemetry appropriate for this intent type.
    pub(super) fn cancellation_telemetry(&self) -> super::types::CompletionTelemetry {
        match self {
            Self::RotateExact { model, .. }
            | Self::DriveDistance { model, .. }
            | Self::DriveContinuous { model, .. }
            | Self::Idle { model, .. }
            | Self::BrakeCoast { model, .. } => model.cancellation_telemetry(Instant::now().as_millis()),
        }
    }
}
