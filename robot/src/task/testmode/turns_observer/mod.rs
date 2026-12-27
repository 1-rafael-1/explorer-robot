//! Turns Test telemetry observer seam.
//!
//! The Turns Test procedure owns the operator-facing flow and reports its
//! lifecycle through [`Observer`]. Default builds select the no-op adapter; the
//! `telemetry_logs` feature selects the telemetry adapter that runs the temporary
//! DMP A/B experiment without interleaving it with the procedure. Both adapters
//! are allocation-free and keep the default build unchanged.

use touch_ui::TurnsTestPhase;

use crate::task::{
    drive::{DriveQueueBuilder, DriveQueueCompletion, types::DriveQueueBuildError},
    procedure::Claim,
};

#[cfg(not(feature = "telemetry_logs"))]
mod noop;
#[cfg(not(feature = "telemetry_logs"))]
pub(super) use noop::NoopTurnsObserver as TurnsObserver;

#[cfg(feature = "telemetry_logs")]
mod telemetry;
#[cfg(feature = "telemetry_logs")]
pub(super) use telemetry::TelemetryTurnsObserver as TurnsObserver;

/// Lifecycle hooks for the Turns Test procedure.
///
/// The procedure calls these hooks in a single linear flow. The no-op adapter
/// does nothing; the telemetry adapter adds the DMP A/B experiment's logs, IMU
/// hold and yaw polling.
pub(super) trait Observer {
    /// Called once after the IMU fusion mode is set and before the countdown.
    fn begin(&mut self);

    /// Called after a phase is published to the claim and the live readout.
    fn phase(&mut self, phase: TurnsTestPhase);

    /// Called before each turn's queue is submitted.
    fn turn_start(&mut self);

    /// Called after a turn's always-on summary line is logged.
    fn turn_reported(&mut self, step: u8, completion: &DriveQueueCompletion);

    /// Wait out a pause or final braked rest, returning `true` if stopped.
    async fn wait(&mut self, claim: &Claim, duration_ms: u64, phase: &'static str, end_phase: &'static str) -> bool;

    /// Submit a turn's braked rest queue.
    async fn braked_rest(
        &mut self,
        step: u8,
        queue: Result<DriveQueueBuilder, DriveQueueBuildError>,
        final_yaw_deg: Option<f32>,
    ) -> Result<DriveQueueCompletion, &'static str>;

    /// Called after a turn's braked rest completes and before the next turn.
    async fn turn_finished(&mut self, step: u8);

    /// Called once after the run returns and before its outcome is published.
    async fn finish(&mut self);
}
