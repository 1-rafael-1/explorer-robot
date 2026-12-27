//! Telemetry Turns Test observer for `telemetry_logs` builds.
//!
//! Runs the temporary DMP A/B experiment: logs the mode and run metadata,
//! holds the rotation IMU across each turn and its braked rest, polls yaw at a
//! fixed cadence during braked rests, the pause and the final braked rest, and
//! stops the stream at the end. `telemetry_logs_dmp_continuous` keeps one stream
//! across all turns; the plain `telemetry_logs` baseline stops between turns.

use core::sync::atomic::Ordering;

use defmt::info;
use embassy_futures::select::{Either, select};
use embassy_time::{Duration, Instant, Timer};
use touch_ui::TurnsTestPhase;

use super::{super::submit, Observer};
use crate::{
    build_identity,
    task::{
        drive::{
            CompletionTelemetry, DriveQueueBuilder, DriveQueueCompletion, hold_rotation_imu,
            types::DriveQueueBuildError,
        },
        procedure::Claim,
        sensors::imu::{self, IMU_READY},
    },
};

/// Interval between rest-yaw observation logs under `telemetry_logs`.
const YAW_LOG_INTERVAL_MS: u64 = 50;

/// Maximum wait for the IMU task to acknowledge a telemetry stop.
const YAW_STOP_WAIT_TIMEOUT_MS: u64 = 100;

/// DMP stream mode label for the A/B telemetry metadata.
#[cfg(feature = "telemetry_logs_dmp_continuous")]
const DMP_STREAM_MODE: &str = "continuous";
/// Baseline per-turn stop/start mode label for the A/B telemetry metadata.
#[cfg(all(feature = "telemetry_logs", not(feature = "telemetry_logs_dmp_continuous")))]
const DMP_STREAM_MODE: &str = "per_turn";

/// Telemetry observer: the Turns Test procedure is unchanged; the DMP A/B
/// experiment observes its turns, braked rests, pause and final braked rest.
pub(in crate::task::testmode) struct TelemetryTurnsObserver;

impl Observer for TelemetryTurnsObserver {
    /// Log the DMP A/B mode, build identity and run metadata.
    fn begin(&mut self) {
        log_dmp_ab_metadata();
    }

    /// Log the phase transition.
    fn phase(&mut self, phase: TurnsTestPhase) {
        info!(
            "turns: phase={=str} percent={=u8}",
            phase.label(),
            phase.progress_percent()
        );
    }

    /// Hold the rotation IMU stream across the turn and its braked rest.
    fn turn_start(&mut self) {
        hold_rotation_imu(true);
    }

    /// Log the turn's encoder counts and revolutions.
    fn turn_reported(&mut self, step: u8, completion: &DriveQueueCompletion) {
        let (left_counts, right_counts, left_revs, right_revs) =
            completion
                .last_step_completion
                .as_ref()
                .map_or((None, None, None, None), |completion| {
                    if let CompletionTelemetry::RotateExact {
                        achieved_left_counts,
                        achieved_right_counts,
                        achieved_left_revs,
                        achieved_right_revs,
                        ..
                    } = completion.telemetry
                    {
                        (
                            achieved_left_counts,
                            achieved_right_counts,
                            achieved_left_revs,
                            achieved_right_revs,
                        )
                    } else {
                        (None, None, None, None)
                    }
                });
        info!(
            "turns: step={=u8} left_counts={=?} right_counts={=?} left_revs={=?} right_revs={=?}",
            step, left_counts, right_counts, left_revs, right_revs
        );
    }

    /// Wait out the pause or final braked rest while polling yaw.
    async fn wait(&mut self, claim: &Claim, duration_ms: u64, phase: &'static str, end_phase: &'static str) -> bool {
        wait_with_yaw_log(claim, duration_ms, phase, end_phase).await
    }

    /// Submit the braked rest while polling yaw at a fixed cadence.
    async fn braked_rest(
        &mut self,
        step: u8,
        queue: Result<DriveQueueBuilder, DriveQueueBuildError>,
        final_yaw_deg: Option<f32>,
    ) -> Result<DriveQueueCompletion, &'static str> {
        submit_braked_rest_with_yaw_log(step, queue, final_yaw_deg).await
    }

    /// Stop the stream between turns for the per-turn baseline; the continuous
    /// arm keeps one stream running through the pause and final braked rest.
    async fn turn_finished(&mut self, step: u8) {
        #[cfg(not(feature = "telemetry_logs_dmp_continuous"))]
        if step < touch_ui::turns_test::TURNS_PER_BLOCK * 2 {
            stop_yaw_stream().await;
        }
        #[cfg(feature = "telemetry_logs_dmp_continuous")]
        let _ = step;
    }

    /// Stop the telemetry yaw stream at the end of the run.
    async fn finish(&mut self) {
        stop_yaw_stream().await;
    }
}

/// Submit the braked rest queue while observing the IMU yaw at a fixed cadence.
async fn submit_braked_rest_with_yaw_log(
    step: u8,
    queue: Result<DriveQueueBuilder, DriveQueueBuildError>,
    final_yaw_deg: Option<f32>,
) -> Result<DriveQueueCompletion, &'static str> {
    log_turn_rest_yaw(step, "braked_rest", Instant::now().as_millis(), latest_yaw().await);
    let mut braked_rest = core::pin::pin!(submit(queue));
    loop {
        match select(
            braked_rest.as_mut(),
            Timer::after(Duration::from_millis(YAW_LOG_INTERVAL_MS)),
        )
        .await
        {
            Either::First(result) => {
                let yaw = latest_yaw().await;
                log_turn_resting_yaw(step, Instant::now().as_millis(), yaw, final_yaw_deg);
                return result;
            }
            Either::Second(()) => {
                let yaw = latest_yaw().await;
                log_turn_rest_yaw(step, "braked_rest", Instant::now().as_millis(), yaw);
            }
        }
    }
}

/// Stop the telemetry yaw stream and wait for the IMU task to acknowledge.
async fn stop_yaw_stream() {
    hold_rotation_imu(false);
    imu::stop_imu_readings();
    let deadline = Instant::now() + Duration::from_millis(YAW_STOP_WAIT_TIMEOUT_MS);
    while IMU_READY.load(Ordering::Relaxed) && Instant::now() < deadline {
        Timer::after(Duration::from_millis(1)).await;
    }
}

/// The newest corrected orientation yaw and its acquisition time when the IMU
/// stream is running.
async fn latest_yaw() -> Option<(f32, u64)> {
    if !IMU_READY.load(Ordering::Relaxed) {
        return None;
    }
    imu::get_latest_readings()
        .await
        .orientation
        .map(|reading| (reading.value.yaw, reading.at_ms))
}

/// Split an optional yaw sample into defmt-friendly optional fields.
const fn yaw_fields(yaw: Option<(f32, u64)>) -> (Option<f32>, Option<u64>) {
    match yaw {
        Some((yaw_deg, sample_ms)) => (Some(yaw_deg), Some(sample_ms)),
        None => (None, None),
    }
}

/// Normalise a yaw delta to (−180, 180] degrees.
fn normalize_yaw_delta(deg: f32) -> f32 {
    let d = deg % 360.0;
    if d > 180.0 {
        d - 360.0
    } else if d < -180.0 {
        d + 360.0
    } else {
        d
    }
}

/// Log one per-turn rest yaw sample.
fn log_turn_rest_yaw(step: u8, phase: &'static str, now_ms: u64, yaw: Option<(f32, u64)>) {
    let (yaw_deg, sample_ms) = yaw_fields(yaw);
    info!(
        "turns: rest_yaw step={=u8} phase={=str} now_ms={=u64} yaw={=?} sample_ms={=?}",
        step, phase, now_ms, yaw_deg, sample_ms
    );
}

/// Log the per-turn resting yaw and its delta from the turn's logged final yaw.
fn log_turn_resting_yaw(step: u8, now_ms: u64, yaw: Option<(f32, u64)>, final_yaw_deg: Option<f32>) {
    let (yaw_deg, sample_ms) = yaw_fields(yaw);
    let delta_deg = match (final_yaw_deg, yaw_deg) {
        (Some(final_yaw), Some(resting_yaw)) => Some(normalize_yaw_delta(resting_yaw - final_yaw)),
        _ => None,
    };
    info!(
        "turns: rest_yaw step={=u8} phase=resting now_ms={=u64} yaw={=?} sample_ms={=?} final_yaw={=?} delta_deg={=?}",
        step, now_ms, yaw_deg, sample_ms, final_yaw_deg, delta_deg
    );
}

/// Log the DMP A/B mode, build identity and run metadata.
fn log_dmp_ab_metadata() {
    info!(
        "turns: dmp_ab mode={=str} version={=str} commit={=str} dirty={=bool} build_unix={=u32} started_ms={=u64} yaw_log_interval_ms={=u64}",
        DMP_STREAM_MODE,
        build_identity::VERSION,
        build_identity::COMMIT_SHORT,
        build_identity::dirty(),
        build_identity::BUILD_UNIX,
        Instant::now().as_millis(),
        YAW_LOG_INTERVAL_MS,
    );
}

/// Wait out a fixed phase while observing the IMU yaw at a fixed cadence.
async fn wait_with_yaw_log(claim: &Claim, duration_ms: u64, phase: &'static str, end_phase: &'static str) -> bool {
    log_phase_yaw(phase, Instant::now().as_millis(), latest_yaw().await);
    let mut wait = core::pin::pin!(claim.wait_or_stop(duration_ms));
    loop {
        match select(wait.as_mut(), Timer::after(Duration::from_millis(YAW_LOG_INTERVAL_MS))).await {
            Either::First(stopped) => {
                let yaw = latest_yaw().await;
                log_phase_yaw(end_phase, Instant::now().as_millis(), yaw);
                return stopped;
            }
            Either::Second(()) => {
                let yaw = latest_yaw().await;
                log_phase_yaw(phase, Instant::now().as_millis(), yaw);
            }
        }
    }
}

/// Log one phase yaw sample.
fn log_phase_yaw(phase: &'static str, now_ms: u64, yaw: Option<(f32, u64)>) {
    let (yaw_deg, sample_ms) = yaw_fields(yaw);
    info!(
        "turns: rest_yaw phase={=str} now_ms={=u64} yaw={=?} sample_ms={=?}",
        phase, now_ms, yaw_deg, sample_ms
    );
}
