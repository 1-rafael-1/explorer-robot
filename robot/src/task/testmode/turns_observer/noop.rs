//! No-op Turns Test observer for default builds.
//!
//! Default builds emit no telemetry logs, hold no IMU stream, take no extra
//! samples and keep the per-turn DMP stop/start baseline.

use touch_ui::TurnsTestPhase;

use super::{super::submit, Observer};
use crate::task::{
    drive::{DriveQueueBuilder, DriveQueueCompletion, types::DriveQueueBuildError},
    procedure::Claim,
};

/// No-op observer: the Turns Test procedure runs with no telemetry experiment.
pub(in crate::task::testmode) struct NoopTurnsObserver;

impl Observer for NoopTurnsObserver {
    /// Does nothing; default builds have no A/B metadata.
    fn begin(&mut self) {}

    /// Does nothing; phase logs stay behind `telemetry_logs`.
    fn phase(&mut self, _phase: TurnsTestPhase) {}

    /// Does nothing; default builds do not hold the rotation IMU.
    fn turn_start(&mut self) {}

    /// Does nothing; per-turn encoder detail stays behind `telemetry_logs`.
    fn turn_reported(&mut self, _step: u8, _completion: &DriveQueueCompletion) {}

    /// Wait for the operator stop or the phase duration.
    async fn wait(&mut self, claim: &Claim, duration_ms: u64, _phase: &'static str, _end_phase: &'static str) -> bool {
        claim.wait_or_stop(duration_ms).await
    }

    /// Submit the braked rest queue.
    async fn braked_rest(
        &mut self,
        _step: u8,
        queue: Result<DriveQueueBuilder, DriveQueueBuildError>,
        _final_yaw_deg: Option<f32>,
    ) -> Result<DriveQueueCompletion, &'static str> {
        submit(queue).await
    }

    /// Does nothing; default builds stop the rotation IMU at teardown.
    async fn turn_finished(&mut self, _step: u8) {}

    /// Does nothing; default builds never started a held telemetry stream.
    async fn finish(&mut self) {}
}
