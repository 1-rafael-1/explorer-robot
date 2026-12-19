//! Attitude Zero Calibration procedure: still-window capture of the flat
//! Uncorrected Orientation.
//!
//! The runner selects six-axis fusion, starts IMU readings, and opens in the
//! Prompt's Ready state with live Raw pitch and roll. Entering the menu starts no
//! capture: the operator taps Capture deliberately, then the runner feeds fresh
//! timestamped Uncorrected Orientation readings into the pure
//! [`attitude_cal::Capture`] state machine. A continuous still window is averaged
//! by the model, a reading gap resets it, and a timeout fails explicitly as not
//! still. The runner publishes a typed [`touch_ui::AttitudeCalibrationSnapshot`]
//! at the panel's 10 Hz telemetry rate for the Prompt screen; Activity State
//! carries only the lifecycle phase and progress percent.
//!
//! Capture, Save and Redo reach the runner through [`ATTITUDE_ACTION`], sent by
//! the UI task when the Prompt reports them. Save persists the frozen captured
//! Attitude Zero through flash storage and reports `Calibration saved` only once
//! flash acknowledges the write; a failed write reports the failure and leaves
//! the previous Attitude Zero in force. Redo discards the result or failure,
//! restores the default fusion mode and stops IMU readings, then starts a fresh
//! six-axis reading session so Ready still shows live Raw pitch and roll.
//!
//! Only fresh timestamped readings are evidence: a missing or stale reading is
//! not observed, and the model's timeout is advanced every tick so a stalled
//! IMU still fails with an explicit not-still outcome. On every exit path the
//! fusion mode returns to [`DEFAULT_FUSION_MODE`], IMU readings stop, and the
//! panel-only snapshot is cleared.

use attitude_cal::{Capture, CaptureFailure, CaptureSample, CaptureState, Orientation, STILL_WINDOW_MS};
use defmt::{info, warn};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel};
use embassy_time::Instant;
use touch_ui::{AttitudeCalibrationSnapshot, AttitudeCalibrationState, AttitudeFailure, AttitudePromptAction};

use crate::{
    system::state::attitude_cal as attitude_cal_state,
    task::{
        io::flash_storage,
        procedure::Claim,
        sensors::imu::{
            DEFAULT_FUSION_MODE, DmpFusionMode, READING_STALE_MS, get_latest_readings, set_dmp_fusion_mode,
            start_imu_readings, stop_imu_readings,
        },
    },
};

/// The panel's existing telemetry rate: one snapshot per 100 ms.
const PROMPT_INTERVAL_MS: u64 = 100;

/// The result recorded once the Attitude Zero is written to flash.
const RESULT_SAVED: &str = "Calibration saved";

/// The failure reason when flash does not take the Attitude Zero, so the durable
/// calibration stays the previous one.
const RESULT_SAVE_FAILED: &str = "Calibration save failed";

/// An operator action from the Attitude Zero Prompt screen.
///
/// The panel names what was tapped; the runner decides what it means for the
/// running Procedure.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AttitudeAction {
    /// Begin the still-window capture.
    Capture,
    /// Persist the frozen captured Attitude Zero and end the Procedure.
    Save,
    /// Discard the captured result or failure and return to Ready.
    Redo,
}

impl From<AttitudePromptAction> for AttitudeAction {
    /// Map the panel's neutral action onto this Procedure's action.
    fn from(action: AttitudePromptAction) -> Self {
        match action {
            AttitudePromptAction::Capture => Self::Capture,
            AttitudePromptAction::Save => Self::Save,
            AttitudePromptAction::Redo => Self::Redo,
        }
    }
}

/// Operator actions waiting for the runner.
///
/// Capacity two is enough for a burst of taps: the runner drains the queue on
/// every 100 ms tick, so a tap is never far ahead of the loop.
static ATTITUDE_ACTION: Channel<CriticalSectionRawMutex, AttitudeAction, 2> = Channel::new();

/// Deliver one operator action to the running calibration.
///
/// Never blocks: the UI task must stay responsive, so a full queue drops the
/// tap and logs it. The runner drains the queue each tick.
pub fn send_action(action: AttitudeAction) {
    if ATTITUDE_ACTION.try_send(action).is_err() {
        warn!("attitude cal: operator action dropped — queue full");
    }
}

/// Selects six-axis fusion and starts the IMU readings, restoring both on drop.
///
/// The guard makes the restore and the stop unconditional on every exit path,
/// including Stop and a failure. It sends the mode before the start because the
/// IMU command queue is ordered.
struct ReadingsGuard;

impl ReadingsGuard {
    /// Select six-axis fusion and start the IMU readings.
    fn start() -> Self {
        set_dmp_fusion_mode(DmpFusionMode::Axis6);
        start_imu_readings();
        Self
    }
}

impl Drop for ReadingsGuard {
    fn drop(&mut self) {
        set_dmp_fusion_mode(DEFAULT_FUSION_MODE);
        stop_imu_readings();
    }
}

/// How the run ended.
enum RunOutcome {
    /// The operator tapped Save on a captured result.
    Saved,
    /// The operator stopped the Procedure.
    Stopped,
}

/// Run the Attitude Zero Calibration under `claim`.
///
/// `claim` is the one Active Claim the caller took and published. The runner
/// makes the claim's terminal call itself, after restoring the IMU and clearing
/// the panel snapshot.
pub async fn run_attitude_zero_calibration(claim: &Claim) {
    info!("=== Starting Attitude Zero Calibration ===");
    attitude_cal_state::clear().await;

    let mut imu_guard = ReadingsGuard::start();
    let mut capture = Capture::new();
    let mut capture_started_ms: Option<u64> = None;
    let mut last_observed_ms: Option<u64> = None;

    // Activity State is only the lifecycle record. The live capture state,
    // raw values and progress travel in the panel-only snapshot.
    claim.phase("Calibrating", None).await;

    // A tap that landed as the previous run ended is stale; discard it so it
    // cannot start this run's capture.
    while ATTITUDE_ACTION.try_receive().is_ok() {}

    let outcome = 'run: loop {
        // Drain the operator's taps first, so a Capture, Save or Redo is
        // reflected by this tick's snapshot.
        let mut save = false;
        while let Ok(action) = ATTITUDE_ACTION.try_receive() {
            match action {
                AttitudeAction::Capture => {
                    if matches!(capture.state(), CaptureState::Idle) {
                        let now_ms = Instant::now().as_millis();
                        capture.start(now_ms);
                        capture_started_ms = Some(now_ms);
                    }
                }
                AttitudeAction::Redo => {
                    // Only a captured result or a failure offers Redo; discard it
                    // and return to Ready. The old guard restores the default
                    // fusion mode and stops the readings before the fresh guard
                    // selects six-axis and starts them again, so Ready still has
                    // live Raw pitch and roll. The IMU command queue is ordered,
                    // so the cleanup reaches the IMU before the new start.
                    if matches!(capture.state(), CaptureState::Captured | CaptureState::Failed(_)) {
                        capture = Capture::new();
                        capture_started_ms = None;
                        drop(imu_guard);
                        imu_guard = ReadingsGuard::start();
                    }
                }
                AttitudeAction::Save => {
                    // Save is offered only for a qualifying captured result.
                    if matches!(capture.state(), CaptureState::Captured) {
                        save = true;
                        break;
                    }
                }
            }
        }
        if save {
            break 'run RunOutcome::Saved;
        }

        let now_ms = Instant::now().as_millis();

        // Only readings the driver acquired recently are evidence: the shared
        // snapshot keeps its last value when packets stop, so a stalled IMU must
        // not look like a held orientation. The acquisition time, not the polling
        // time, is the sample timestamp, and a repeated acquisition is observed
        // only once so one reading cannot outweigh newer evidence.
        let readings = get_latest_readings().await.fresh(READING_STALE_MS);
        // The calibration always measures the Uncorrected Orientation, so a
        // re-calibration never composes the previous Attitude Zero into the new
        // measurement.
        let uncorrected = readings.uncorrected_orientation;
        if let Some(reading) = uncorrected
            && last_observed_ms != Some(reading.at_ms)
        {
            last_observed_ms = Some(reading.at_ms);
            let value = reading.value;
            capture.observe(CaptureSample::new(
                reading.at_ms,
                Orientation::new(value.yaw, value.pitch, value.roll),
            ));
        }

        // Advance the timeout even when readings stop arriving, so a stalled IMU
        // ends with the explicit not-still failure instead of hanging.
        capture.tick(now_ms);

        let progress = capture_started_ms
            .filter(|_| matches!(capture.state(), CaptureState::Capturing))
            .map(|started_at_ms| progress_percent(now_ms.saturating_sub(started_at_ms)));
        attitude_cal_state::publish(build_snapshot(
            &capture,
            uncorrected.map(|reading| (reading.value.pitch, reading.value.roll)),
            progress,
        ))
        .await;

        if claim.wait_or_stop(PROMPT_INTERVAL_MS).await {
            break 'run RunOutcome::Stopped;
        }
    };

    // The guard's drop restores the default fusion mode and stops the readings
    // before the claim's terminal call, so the panel and the IMU agree about the
    // end of the run.
    drop(imu_guard);
    attitude_cal_state::clear().await;

    match outcome {
        RunOutcome::Saved => {
            let Some(zero) = capture.result() else {
                // Save is offered only on a captured result, so this cannot happen
                // in practice; finish cleanly without claiming a save.
                warn!("Attitude Zero calibration: Save had no captured result");
                claim.finish().await;
                return;
            };
            // A Stop that landed before the write must still abort without
            // touching flash or Calibration State.
            if claim.is_stop_requested() {
                claim.finish().await;
                return;
            }
            info!("Attitude Zero calibration: saving attitude zero");
            match flash_storage::save_attitude_zero(zero).await {
                Ok(()) => claim.complete(RESULT_SAVED).await,
                Err(error) => {
                    warn!("Attitude Zero calibration save failed: {}", error.label());
                    claim.fail(RESULT_SAVE_FAILED).await;
                }
            }
        }
        RunOutcome::Stopped => claim.finish().await,
    }
}

/// Whether every elapsed millisecond of the still window is complete.
///
/// The result is capped at 99 while capturing so a full bar means the capture
/// qualified rather than that it is still running.
fn progress_percent(elapsed_ms: u64) -> u8 {
    let percent = elapsed_ms.saturating_mul(100) / STILL_WINDOW_MS;
    u8::try_from(percent.min(99)).unwrap_or(99)
}

/// Build the panel-only snapshot the Prompt formats for the current state.
fn build_snapshot(capture: &Capture, raw: Option<(f32, f32)>, progress: Option<u8>) -> AttitudeCalibrationSnapshot {
    let (raw_pitch_deg, raw_roll_deg) = match raw {
        Some((pitch, roll)) => (Some(pitch), Some(roll)),
        None => (None, None),
    };
    match capture.state() {
        CaptureState::Idle => AttitudeCalibrationSnapshot {
            state: AttitudeCalibrationState::Ready,
            raw_pitch_deg,
            raw_roll_deg,
            captured_pitch_deg: None,
            captured_roll_deg: None,
            progress: None,
        },
        CaptureState::Capturing => AttitudeCalibrationSnapshot {
            state: AttitudeCalibrationState::Capturing,
            raw_pitch_deg,
            raw_roll_deg,
            captured_pitch_deg: None,
            captured_roll_deg: None,
            progress,
        },
        CaptureState::Captured => {
            let result = capture.result();
            AttitudeCalibrationSnapshot {
                state: AttitudeCalibrationState::Captured,
                raw_pitch_deg,
                raw_roll_deg,
                captured_pitch_deg: result.map(|zero| zero.pitch_deg()),
                captured_roll_deg: result.map(|zero| zero.roll_deg()),
                progress: Some(100),
            }
        }
        CaptureState::Failed(failure) => {
            let (state, rejected) = match failure {
                CaptureFailure::NotStill => (AttitudeCalibrationState::Failed(AttitudeFailure::NotStill), None),
                CaptureFailure::TiltTooLarge { total_tilt_deg } => (
                    AttitudeCalibrationState::Rejected(AttitudeFailure::TotalTiltTooLarge { total_tilt_deg }),
                    capture.rejected_result(),
                ),
            };
            AttitudeCalibrationSnapshot {
                state,
                raw_pitch_deg,
                raw_roll_deg,
                captured_pitch_deg: rejected.map(|zero| zero.pitch_deg()),
                captured_roll_deg: rejected.map(|zero| zero.roll_deg()),
                progress: None,
            }
        }
    }
}
