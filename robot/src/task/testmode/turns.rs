//! Turns test mode task.
//!
//! Validates in-place rotation accuracy with four 90° left turns and four 90°
//! right turns at speed 80.
//!
//! # Test Sequence
//!
//! 1. Load calibration from flash (if available)
//! 2. Count down five seconds
//! 3. Four separate 90° left (counter-clockwise) turns at speed 80, each followed
//!    by a Brake plus 500 ms Idle settle
//! 4. Pause five seconds
//! 5. Four separate 90° right (clockwise) turns at speed 80, each followed by the
//!    same Brake plus 500 ms Idle settle
//! 6. Settle for one second
//!
//! Each 90° turn is its own queue, so its completion telemetry is the queue's
//! last step, and the settle is a separate queue, so Stop can cancel it. The
//! running screen follows the current 90° step and progress from the panel-only
//! readout leaf. On success the task maps all eight turns into the neutral
//! [`touch_ui::TurnsTestSummary`] and publishes it before completing; the Result
//! Report then holds until Back, like the Basic Motor Test and Straight Drive. A
//! failed turn fails the claim with its reason, which stays on the panel. Each
//! completed turn logs an always-on INFO summary, the final outcome is logged,
//! and test phase transitions stay behind `telemetry_logs`.
//!
//! Under `telemetry_logs`, the rotation IMU is held streaming across each turn
//! into its Brake/Idle settle so the same DMP session observes the settle and
//! resting yaw. The baseline stops the stream between turns so the normal
//! stop/restart boundary remains observable; `telemetry_logs_dmp_continuous`
//! keeps one DMP stream running across all turns, settles and the inter-block
//! pause for the continuous-stream A/B arm. A mode/build metadata line and
//! per-phase yaw samples separate the two arms. Default builds have no hold,
//! sampling or new logs, and cold-start DMP Settling stays on the drive
//! preflight.

#[cfg(feature = "telemetry_logs")]
use core::sync::atomic::Ordering;

use defmt::{error, info, warn};
use embassy_executor::Spawner;
#[cfg(feature = "telemetry_logs")]
use embassy_futures::select::{Either, select};
#[cfg(feature = "telemetry_logs")]
use embassy_time::{Duration, Instant, Timer};
use touch_ui::{
    TurnsTestPhase, TurnsTestReadout, TurnsTestStatus, TurnsTestStepResult, TurnsTestSummary,
    turns_test::TURNS_PER_BLOCK,
};

use super::submit;
#[cfg(feature = "telemetry_logs")]
use crate::{
    build_identity,
    task::{
        drive::hold_rotation_imu,
        sensors::imu::{self, IMU_READY},
    },
};
use crate::{
    system::{
        event::{Events, raise_event},
        state::{
            calibration,
            drive_test_readout::{self, DriveTestReadout, DriveTestSummary},
        },
    },
    task::{
        drive::{
            CompletionStatus, CompletionTelemetry, DriveAction, DriveCommand, DriveQueueBuilder, DriveQueueCompletion,
            types::{DriveQueueBuildError, RotationDirection, RotationMotion},
        },
        procedure::Claim,
        sensors::imu::{DmpFusionMode, set_dmp_fusion_mode},
    },
};

/// The angle every turn turns, in degrees.
const TARGET_DEG: f32 = 90.0;

/// Speed every turn commands (0-100).
const TURN_SPEED: u8 = 80;

/// Countdown before the first turn, in milliseconds.
const COUNTDOWN_MS: u64 = 5_000;

/// Settle time after each turn's brake, in milliseconds.
const SETTLE_MS: u64 = 500;

/// Pause between the left and right blocks, in milliseconds.
const PAUSE_MS: u64 = 5_000;

/// Final settle after the last turn, in milliseconds.
const FINAL_SETTLE_MS: u64 = 1_000;

/// Interval between settle-yaw observation logs under `telemetry_logs`.
#[cfg(feature = "telemetry_logs")]
const YAW_LOG_INTERVAL_MS: u64 = 50;

/// Maximum wait for the IMU task to acknowledge a telemetry stop.
#[cfg(feature = "telemetry_logs")]
const YAW_STOP_WAIT_TIMEOUT_MS: u64 = 100;

/// DMP stream mode label for the A/B telemetry metadata.
#[cfg(feature = "telemetry_logs_dmp_continuous")]
const DMP_STREAM_MODE: &str = "continuous";
/// Baseline per-turn stop/start mode label for the A/B telemetry metadata.
#[cfg(all(feature = "telemetry_logs", not(feature = "telemetry_logs_dmp_continuous")))]
const DMP_STREAM_MODE: &str = "per_turn";

/// How the Turns Test run ended.
enum TurnsTestOutcome {
    /// All eight turns, their settles, the pause and the final settle ran.
    Complete(TurnsTestSummary),
    /// The operator stopped during the countdown, a turn, a settle or the pause.
    Stopped,
    /// A turn or settle failed with the reason to show the operator.
    Failed(&'static str),
}

/// Spawn the turns test task via the controller.
///
/// The caller's claim travels with the task. Returns `false` when the spawn failed,
/// so the controller can abandon the claim rather than leave its running screen up
/// with no task behind it.
#[must_use]
pub(super) fn spawn(spawner: Spawner, claim: Claim) -> bool {
    turns_test_task(claim).map_or_else(
        |_| {
            error!("turns: spawn failed");
            false
        },
        |token| {
            spawner.spawn(token);
            true
        },
    )
}

/// Turns test task: runs the eight turns, publishes the held Result Report on
/// success, and reports the claim's terminal outcome.
#[embassy_executor::task]
async fn turns_test_task(claim: Claim) {
    // A new run never shows the previous run's numbers.
    drive_test_readout::clear().await;

    let outcome = run_turns_test(&claim).await;
    #[cfg(feature = "telemetry_logs")]
    stop_yaw_stream().await;

    match outcome {
        TurnsTestOutcome::Complete(summary) => {
            // Publish the summary before completing so the finished view has its
            // report on the very first draw. The readout leaf survives for the
            // held Result Report and is cleared when the next run starts.
            drive_test_readout::publish_summary(DriveTestSummary::TurnsTest(summary)).await;
            log_outcome(&summary);
            claim.complete("Turns complete").await;
        }
        TurnsTestOutcome::Stopped => {
            // An operator Stop ends the run with no Result Report, so nothing of
            // this run may linger on the panel.
            drive_test_readout::clear().await;
            info!("turns: outcome=stopped");
            claim.finish().await;
        }
        TurnsTestOutcome::Failed(reason) => {
            drive_test_readout::clear().await;
            info!("turns: outcome=failed reason={=str}", reason);
            claim.fail(reason).await;
        }
    }
}

/// Run the turns test, returning its outcome.
async fn run_turns_test(claim: &Claim) -> TurnsTestOutcome {
    if !calibration::is_initialized().await {
        raise_event(Events::Initialize).await;
    }

    // Force 6-axis fusion (gyro + accel) to avoid magnetometer yaw issues.
    info!("turns: setting IMU DMP fusion mode to Axis6");
    set_dmp_fusion_mode(DmpFusionMode::Axis6);
    #[cfg(feature = "telemetry_logs")]
    log_dmp_ab_metadata();

    enter_phase(claim, TurnsTestPhase::Countdown).await;
    if claim.wait_or_stop(COUNTDOWN_MS).await {
        return TurnsTestOutcome::Stopped;
    }

    let mut summary = TurnsTestSummary::empty();
    for index in 0..TURNS_PER_BLOCK {
        let step = index + 1;
        let result = match run_turn(claim, RotationDirection::CounterClockwise, step).await {
            Ok(result) => result,
            Err(outcome) => return outcome,
        };
        summary = summary.with_left_step(usize::from(index), result);
    }

    enter_phase(claim, TurnsTestPhase::Pause).await;
    #[cfg(feature = "telemetry_logs")]
    let stopped = wait_with_yaw_log(claim, PAUSE_MS, "pause", "pause_end").await;
    #[cfg(not(feature = "telemetry_logs"))]
    let stopped = claim.wait_or_stop(PAUSE_MS).await;
    if stopped {
        return TurnsTestOutcome::Stopped;
    }

    for index in 0..TURNS_PER_BLOCK {
        let step = TURNS_PER_BLOCK + index + 1;
        let result = match run_turn(claim, RotationDirection::Clockwise, step).await {
            Ok(result) => result,
            Err(outcome) => return outcome,
        };
        summary = summary.with_right_step(usize::from(index), result);
    }

    enter_phase(claim, TurnsTestPhase::FinalSettle).await;
    #[cfg(feature = "telemetry_logs")]
    let stopped = wait_with_yaw_log(claim, FINAL_SETTLE_MS, "final_settle", "final_resting").await;
    #[cfg(not(feature = "telemetry_logs"))]
    let stopped = claim.wait_or_stop(FINAL_SETTLE_MS).await;
    if stopped {
        return TurnsTestOutcome::Stopped;
    }
    TurnsTestOutcome::Complete(summary)
}

/// Run one 90° turn and its brake/settle queue.
///
/// The turn is its own queue so its completion carries that turn's telemetry;
/// the settle is a separate queue so Stop can cancel it. A failed or cancelled
/// completion returns the matching outcome instead of running the settle.
async fn run_turn(
    claim: &Claim,
    direction: RotationDirection,
    step: u8,
) -> Result<TurnsTestStepResult, TurnsTestOutcome> {
    if claim.is_stop_requested() {
        return Err(TurnsTestOutcome::Stopped);
    }
    enter_phase(claim, TurnsTestPhase::turn(step)).await;
    #[cfg(feature = "telemetry_logs")]
    hold_rotation_imu(true);

    let completion = match submit(build_turn_queue(direction)).await {
        Ok(completion) => completion,
        Err(reason) => return Err(TurnsTestOutcome::Failed(reason)),
    };
    let result = report_turn(step, &completion);
    match completion.status {
        CompletionStatus::Success => {}
        CompletionStatus::Cancelled => return Err(TurnsTestOutcome::Stopped),
        CompletionStatus::Failed(reason) => return Err(TurnsTestOutcome::Failed(reason)),
    }
    if claim.is_stop_requested() {
        return Err(TurnsTestOutcome::Stopped);
    }

    enter_phase(claim, TurnsTestPhase::settle(step)).await;
    let settle = match submit_settle(step, build_settle(), result.final_yaw_deg).await {
        Ok(completion) => completion,
        Err(reason) => return Err(TurnsTestOutcome::Failed(reason)),
    };
    match settle.status {
        CompletionStatus::Success => {}
        CompletionStatus::Cancelled => return Err(TurnsTestOutcome::Stopped),
        CompletionStatus::Failed(reason) => return Err(TurnsTestOutcome::Failed(reason)),
    }
    if claim.is_stop_requested() {
        return Err(TurnsTestOutcome::Stopped);
    }
    // Baseline stops between turns so the next turn sees the normal DMP
    // stop/restart boundary. The continuous A/B arm keeps one stream running
    // through the pause and final settle; the final baseline turn does too.
    #[cfg(all(feature = "telemetry_logs", not(feature = "telemetry_logs_dmp_continuous")))]
    if step < TURNS_PER_BLOCK * 2 {
        stop_yaw_stream().await;
    }

    Ok(result)
}

/// Publish a phase to Activity, the live readout leaf and the optional telemetry
/// log.
async fn enter_phase(claim: &Claim, phase: TurnsTestPhase) {
    claim.phase(phase.label(), Some(phase.progress_percent())).await;
    drive_test_readout::publish_live(DriveTestReadout::TurnsTest(TurnsTestReadout::with_phase(phase))).await;
    #[cfg(feature = "telemetry_logs")]
    info!(
        "turns: phase={=str} percent={=u8}",
        phase.label(),
        phase.progress_percent()
    );
}

/// Build one turn's queue: the 90° rotation alone, so its telemetry is the
/// queue's last step.
fn build_turn_queue(direction: RotationDirection) -> Result<DriveQueueBuilder, DriveQueueBuildError> {
    let mut queue = DriveQueueBuilder::new();
    queue.push_abort_on_fail(DriveCommand::Drive(DriveAction::RotateExact {
        degrees: TARGET_DEG,
        direction,
        motion: RotationMotion::Stationary { speed: TURN_SPEED },
    }))?;
    Ok(queue)
}

/// Build the settle queue: brake, then idle for the settle time.
fn build_settle() -> Result<DriveQueueBuilder, DriveQueueBuildError> {
    let mut queue = DriveQueueBuilder::new();
    queue.push_abort_on_fail(DriveCommand::Drive(DriveAction::Brake))?;
    queue.push_abort_on_fail(DriveCommand::Drive(DriveAction::Idle { duration_ms: SETTLE_MS }))?;
    Ok(queue)
}

/// Submit the settle queue, logging settle and resting yaw under `telemetry_logs`.
async fn submit_settle(
    step: u8,
    queue: Result<DriveQueueBuilder, DriveQueueBuildError>,
    final_yaw_deg: Option<f32>,
) -> Result<DriveQueueCompletion, &'static str> {
    #[cfg(feature = "telemetry_logs")]
    {
        submit_settle_with_yaw_log(step, queue, final_yaw_deg).await
    }
    #[cfg(not(feature = "telemetry_logs"))]
    {
        let _ = (step, final_yaw_deg);
        submit(queue).await
    }
}

/// Map one turn's completion telemetry into the neutral panel step result.
///
/// Missing telemetry leaves the fields unknown so the log line renders its
/// placeholder rather than zero.
const fn turn_step_result(completion: &DriveQueueCompletion) -> TurnsTestStepResult {
    let mut step = TurnsTestStepResult {
        target_deg: Some(TARGET_DEG),
        ..TurnsTestStepResult::empty()
    };
    let Some(step_completion) = completion.last_step_completion.as_ref() else {
        return step;
    };
    step.status = Some(match step_completion.status {
        CompletionStatus::Success => TurnsTestStatus::Success,
        CompletionStatus::Cancelled => TurnsTestStatus::Cancelled,
        CompletionStatus::Failed(_) => TurnsTestStatus::Failed,
    });
    if let CompletionTelemetry::RotateExact {
        start_yaw_deg,
        final_yaw_deg,
        angle_error_deg,
        duration_ms,
        ..
    } = step_completion.telemetry
    {
        step.error_deg = Some(angle_error_deg);
        step.start_yaw_deg = start_yaw_deg;
        step.final_yaw_deg = Some(final_yaw_deg);
        step.duration_ms = Some(duration_ms);
    }
    step
}

/// Log one turn's always-on INFO summary and return the mapped step result.
///
/// The summary carries target, achieved, signed error, duration and status in
/// the neutral log line, plus the turn's anchored start and final yaw. The
/// encoder travel and high-rate control detail stay behind `telemetry_logs`.
fn report_turn(step_index: u8, completion: &DriveQueueCompletion) -> TurnsTestStepResult {
    let result = turn_step_result(completion);
    let summary = result.log_line();
    info!(
        "turns: step={=u8} start_yaw={=?} final_yaw={=?} {=str}",
        step_index,
        result.start_yaw_deg,
        result.final_yaw_deg,
        summary.as_str()
    );
    #[cfg(feature = "telemetry_logs")]
    {
        let (left_counts, right_counts, left_revs, right_revs) =
            completion
                .last_step_completion
                .as_ref()
                .map_or((None, None, None, None), |step| {
                    if let CompletionTelemetry::RotateExact {
                        achieved_left_counts,
                        achieved_right_counts,
                        achieved_left_revs,
                        achieved_right_revs,
                        ..
                    } = step.telemetry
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
            step_index, left_counts, right_counts, left_revs, right_revs
        );
    }
    if let Some(step_completion) = completion.last_step_completion.as_ref()
        && let CompletionStatus::Failed(reason) = step_completion.status
    {
        warn!("turns: step failed: {=str}", reason);
    }
    result
}

/// Submit the settle queue while observing the IMU yaw at a fixed cadence.
#[cfg(feature = "telemetry_logs")]
async fn submit_settle_with_yaw_log(
    step: u8,
    queue: Result<DriveQueueBuilder, DriveQueueBuildError>,
    final_yaw_deg: Option<f32>,
) -> Result<DriveQueueCompletion, &'static str> {
    log_turn_settle_yaw(step, "settle", Instant::now().as_millis(), latest_yaw().await);
    let mut settle = core::pin::pin!(submit(queue));
    loop {
        match select(
            settle.as_mut(),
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
                log_turn_settle_yaw(step, "settle", Instant::now().as_millis(), yaw);
            }
        }
    }
}

/// Stop the telemetry yaw stream and wait for the IMU task to acknowledge.
#[cfg(feature = "telemetry_logs")]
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
#[cfg(feature = "telemetry_logs")]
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
#[cfg(feature = "telemetry_logs")]
const fn yaw_fields(yaw: Option<(f32, u64)>) -> (Option<f32>, Option<u64>) {
    match yaw {
        Some((yaw_deg, sample_ms)) => (Some(yaw_deg), Some(sample_ms)),
        None => (None, None),
    }
}

/// Normalise a yaw delta to (−180, 180] degrees.
#[cfg(feature = "telemetry_logs")]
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

/// Log one per-turn settle yaw sample.
#[cfg(feature = "telemetry_logs")]
fn log_turn_settle_yaw(step: u8, phase: &'static str, now_ms: u64, yaw: Option<(f32, u64)>) {
    let (yaw_deg, sample_ms) = yaw_fields(yaw);
    info!(
        "turns: settle_yaw step={=u8} phase={=str} now_ms={=u64} yaw={=?} sample_ms={=?}",
        step, phase, now_ms, yaw_deg, sample_ms
    );
}

/// Log the per-turn resting yaw and its delta from the turn's logged final yaw.
#[cfg(feature = "telemetry_logs")]
fn log_turn_resting_yaw(step: u8, now_ms: u64, yaw: Option<(f32, u64)>, final_yaw_deg: Option<f32>) {
    let (yaw_deg, sample_ms) = yaw_fields(yaw);
    let delta_deg = match (final_yaw_deg, yaw_deg) {
        (Some(final_yaw), Some(resting_yaw)) => Some(normalize_yaw_delta(resting_yaw - final_yaw)),
        _ => None,
    };
    info!(
        "turns: settle_yaw step={=u8} phase=resting now_ms={=u64} yaw={=?} sample_ms={=?} final_yaw={=?} delta_deg={=?}",
        step, now_ms, yaw_deg, sample_ms, final_yaw_deg, delta_deg
    );
}

/// Log the DMP A/B mode, build identity and run metadata.
#[cfg(feature = "telemetry_logs")]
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
#[cfg(feature = "telemetry_logs")]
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
#[cfg(feature = "telemetry_logs")]
fn log_phase_yaw(phase: &'static str, now_ms: u64, yaw: Option<(f32, u64)>) {
    let (yaw_deg, sample_ms) = yaw_fields(yaw);
    info!(
        "turns: settle_yaw phase={=str} now_ms={=u64} yaw={=?} sample_ms={=?}",
        phase, now_ms, yaw_deg, sample_ms
    );
}

/// Log the final test outcome and the summary values on success.
fn log_outcome(summary: &TurnsTestSummary) {
    info!(
        "turns: outcome=complete target_deg={=f32} left_sum_deg={=?} right_sum_deg={=?} final_heading_deg={=?}",
        TARGET_DEG,
        summary.left_sum_deg(),
        summary.right_sum_deg(),
        summary.final_heading_deg()
    );
}
