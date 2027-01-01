//! Drive Tuning Calibration procedure: the commissioning sequence for the
//! per-robot robot-intrinsic drive tuning record.
//!
//! The procedure runs on a reference surface with the robot on the floor and
//! requires a loaded **Motor Calibration Curve** and both measured **Distance
//! Scales**; without them it fails fast with an operator-visible reason. It
//! measures bounded responses through the existing drive, motor and IMU seams
//! and derives the calibrated values with the pure, host-tested formulas in
//! `drive_core::drive_tuning`:
//!
//! 1. **Static rest** — bounded fresh IMU samples of the gravity-referenced
//!    accelerometer residual, raw gyro rate and DMP yaw produce the stillness
//!    thresholds and rest yaw delta.
//! 2. **Brake/stop bursts** — two short in-place rotation bursts braked to rest
//!    measure the brake-time yaw rate, rest yaw delta and effective stopping
//!    time, producing the stop-time default/limits and stop-observation gates.
//! 3. **Step/breakaway bursts** — two short guard-bypassing in-place bursts at
//!    the Motor Calibration Floor's derived Correction Step start effort (with a
//!    bounded retry at the ladder's top effort) measure motion onset and rest
//!    delta, producing the motion-onset gates.
//! 4. **Heading plant bursts** — two short straight rolling bursts with a known
//!    opposite differential command measure the rolling yaw rate, identify the
//!    heading plant gain, derive conservative straight heading gains and verify
//!    the predicted closed-loop damping and natural frequency.
//! 5. **Verification and save** — the candidate tuning is applied temporarily
//!    for a short straight closed-loop drive, the versioned record is built and
//!    validated, and flash storage confirms the save.
//!
//! The sequence is bounded and safe by construction: every phase has a
//! wall-clock maximum, every wait checks the Stop latch, the Floor-Drop Gate is
//! armed before motion and the floor-drop flag and motor rail are checked on
//! every sampling tick, and each phase brakes before it returns. Stop, abort
//! and any failure restore the previously applied tuning and write nothing: the
//! temporary verification tuning is an override in the calibration leaf and is
//! always cleared before the terminal call. A successful save publishes the
//! held Result Report through the panel-only drive test readout leaf; a save
//! timeout reports `Unconfirmed` and leaves the previous applied tuning in
//! force, matching the Motor and Distance saves.
//!
//! The derived formulas are provisional and validated on the other surfaces; the
//! record holds only robot-intrinsic values and excludes floor-dependent
//! distance scales, per-floor tables, stored stop profiles and accelerometer
//! calibration.

use defmt::{info, warn};
use drive_core::{
    DriveTuning,
    drive_tuning::{
        BrakeStopSample, DriveTuningRecord, HeadingGainTuning, HeadingPlantSample, MIN_REST_CAPTURE_SAMPLES,
        MotionOnsetTuning, RestCaptureSample, StepBurstSample, StillTuning, StopTuning, derive_heading_plant_gain,
        derive_motion_onset_tuning, derive_still_tuning, derive_stop_tuning, heading_gains_for_plant,
        verify_heading_gains,
    },
};
use embassy_time::{Duration, Instant};
use libm::sqrtf;
use touch_ui::{DriveTuningResult, SummaryStatus};

use crate::{
    system::state::{calibration, drive_test_readout, perception, power},
    task::{
        drive::{
            CompletionStatus, DriveAction, DriveCommand, DriveDirection, DriveDistanceKind, DriveQueueBuilder,
            types::DriveCalibrationPath,
        },
        io::flash_storage,
        motor_driver::{self, MotorCommand, TARGET_MOTOR_VOLTAGE, TrackPolicy},
        procedure::Claim,
        sensors::{
            imu::{self, DEFAULT_FUSION_MODE, DmpFusionMode, READING_STALE_MS},
            rangefinder,
        },
    },
};

// ── Bounded measurement constants ────────────────────────────────────────────

/// How long to wait for a first motor rail sample, in milliseconds.
const RAIL_WAIT_TIMEOUT_MS: u64 = 1_000;

/// Poll interval while waiting for the rail sample, in milliseconds.
const RAIL_POLL_MS: u64 = 20;

/// Delay after enabling the motor drivers before the first motor command, in
/// milliseconds.
const DRIVER_WAKE_MS: u64 = 100;

/// Sampling tick for the burst and rest loops, in milliseconds.
const IMU_TICK_MS: u64 = 10;

/// Number of static-rest samples the procedure aims to collect.
const REST_CAPTURE_TARGET: usize = 16;

/// Interval between static-rest samples, in milliseconds.
const REST_SAMPLE_INTERVAL_MS: u64 = 100;

/// Maximum wall-clock time for the static-rest capture, in milliseconds.
const REST_CAPTURE_TIMEOUT_MS: u64 = 4_000;

/// Hold window over which yaw movement must stay inside the rest tolerance to
/// confirm rest, in milliseconds.
const REST_HOLD_MS: u64 = 60;

/// Minimum rest tolerance used for the procedure's stop detection, in degrees.
///
/// The static-rest capture derives the real tolerance; this floor keeps an
/// unusually quiet capture from making the stop detector wait for quantisation
/// noise to stop moving.
const MIN_REST_TOLERANCE_DEG: f32 = 0.05;

/// Number of brake/stop bursts measured.
const BRAKE_BURST_COUNT: usize = 2;

/// Spin rest before the brake-rate window, in milliseconds.
const SPIN_REST_MS: u64 = 300;

/// Brake-rate measurement window, in milliseconds.
const SPIN_RATE_WINDOW_MS: u64 = 200;

/// Maximum wait for yaw to come to rest after a brake, in milliseconds.
const BRAKE_REST_TIMEOUT_MS: u64 = 1_500;

/// Rest between two bursts of the same phase, in milliseconds.
const INTER_BURST_REST_MS: u64 = 200;

/// Number of step/breakaway bursts measured.
const STEP_BURST_COUNT: usize = 2;

/// Maximum duration of one step/breakaway burst, in milliseconds.
const STEP_BURST_MAX_MS: u64 = 500;

/// Yaw movement from the burst start that ends a successful step burst, in
/// degrees.
const STEP_MIN_ROTATION_DEG: f32 = 1.0;

/// Yaw-rate magnitude that counts as motion onset during a step burst, in
/// degrees per millisecond.
const ONSET_DETECT_RATE_DEG_PER_MS: f32 = 0.002;

/// Consecutive fresh samples above the onset threshold needed to confirm motion
/// onset.
const ONSET_CONFIRM_SAMPLES: u8 = 2;

/// Number of heading plant bursts measured.
const HEADING_BURST_COUNT: usize = 2;

/// Base forward speed of a heading plant burst, in percent.
const HEADING_BASE_SPEED: u8 = 40;

/// Differential command applied to either side of the base speed during a
/// heading plant burst, in speed units.
const HEADING_DIFFERENTIAL: i8 = 8;

/// Rolling rest before the heading rate window, in milliseconds.
const HEADING_REST_MS: u64 = 400;

/// Yaw-rate measurement window during a heading plant burst, in milliseconds.
const HEADING_RATE_WINDOW_MS: u64 = 400;

/// Distance of the candidate-tuning verification drive, in centimetres.
const VERIFY_DISTANCE_CM: f32 = 25.0;

/// Speed of the candidate-tuning verification drive, in percent.
///
/// Below the usual calibrated floor: a sub-floor requested speed is not lifted
/// to the floor, so the drive stays at 40 % and its approach ramp ends at the
/// low rolling approach speed.
const VERIFY_SPEED: u8 = 40;

// ── Operator-visible reasons ─────────────────────────────────────────────────

/// The reason a low motor rail refuses the run, or aborts it mid-run.
const LOW_RAIL_REASON: &str = "Motor rail below 6.0 V";

/// The reason no rail sample was available to judge.
const NO_RAIL_REASON: &str = "Motor rail unavailable";

/// The reason a tripped floor-drop protection aborts the run.
const FLOOR_DROP_REASON: &str = "floor drop detected";

/// The reason the static-rest capture produced too few samples.
const REST_CAPTURE_REASON: &str = "Rest capture timed out";

/// The reason a brake burst did not come to rest in time.
const BRAKE_REST_REASON: &str = "Brake stop timed out";

/// The reason no fresh IMU yaw arrived during a motion phase.
const IMU_MISSING_REASON: &str = "IMU readings missing";

/// The reason a step burst did not break away inside its bound.
const STEP_NO_BREAKAWAY_REASON: &str = "Step burst did not break away";

// ── Local types ──────────────────────────────────────────────────────────────

/// Why one commissioning phase ended early.
#[derive(Clone, Copy)]
enum PhaseError {
    /// The operator or a failsafe asked the procedure to stop.
    Stopped,
    /// The phase failed with the operator-visible reason.
    Failed(&'static str),
}

/// The outcome of the whole commissioning sequence.
enum ReportOutcome {
    /// The record was written and confirmed; hold this Result Report.
    Saved(DriveTuningResult),
    /// The record was not written; hold this Result Report with its status.
    NotSaved(DriveTuningResult, &'static str),
    /// The operator or a failsafe stopped the procedure.
    Stopped,
}

/// One fresh yaw sample taken from the shared IMU snapshot.
#[derive(Clone, Copy)]
struct YawTick {
    /// DMP yaw in degrees.
    yaw_deg: f32,
    /// The driver's acquisition time, in milliseconds.
    at_ms: u64,
}

/// The result of the pre-run motor rail check.
enum RailCheck {
    /// The rail is at or above the compensation target.
    Ready,
    /// The rail is measured but below the target, with the measured volts.
    Low(f32),
    /// No sample arrived within the short wait.
    Missing,
    /// The operator pressed Stop while the check waited.
    Stopped,
}

/// Keeps the IMU readings on for the procedure and restores the default fusion
/// mode and stopped state on every exit path.
struct ReadingsGuard;

impl ReadingsGuard {
    /// Select six-axis fusion and start the IMU readings.
    fn start() -> Self {
        imu::set_dmp_fusion_mode(DmpFusionMode::Axis6);
        imu::start_imu_readings();
        Self
    }
}

impl Drop for ReadingsGuard {
    /// Restore the default fusion mode and stop the readings.
    fn drop(&mut self) {
        imu::set_dmp_fusion_mode(DEFAULT_FUSION_MODE);
        imu::stop_imu_readings();
    }
}

// ── Entry point ──────────────────────────────────────────────────────────────

/// Run the Drive Tuning Calibration under `claim`.
///
/// `claim` is the one Active Claim the caller took and published. The runner
/// makes the claim's terminal call itself, after restoring the previously
/// applied tuning, stopping the motors and the IMU readings, and publishing or
/// clearing the held Result Report.
pub async fn run_drive_tuning_calibration(claim: &Claim) {
    info!("=== Starting Drive Tuning Calibration ===");
    drive_test_readout::clear().await;

    // Preconditions: the robot-intrinsic tuning consumes the loaded motor curve
    // and the measured distance scales, and requires a non-zero motor run id to
    // record as its source.
    let Some(motor_floor) = calibration::get_motor_curve().await.map(|curve| curve.floor_percent()) else {
        warn!("Drive Tuning calibration refused: no motor calibration curve loaded");
        claim.fail("Run Motor Calibration first").await;
        return;
    };
    let scales = calibration::get_directional_distance_scale().await;
    if !scales.both_measured() {
        warn!("Drive Tuning calibration refused: distance scales are not both measured");
        claim.fail("Run Distance Calibration first").await;
        return;
    }
    let motor_run_id = calibration::get_motor_run_id().await;
    if motor_run_id == 0 {
        warn!("Drive Tuning calibration refused: motor calibration run id is zero");
        claim.fail("Run Motor Calibration first").await;
        return;
    }

    // This Procedure drives the motor driver directly, so it must run the same
    // Floor-Drop Gate the drive dispatch applies before a motor command.
    if let Err(refusal) = rangefinder::arm_for_motion().await {
        release_idle().await;
        claim.fail(refusal.reason()).await;
        return;
    }

    // Refuse to bake a sagging battery into the tuning. This is a structural
    // refusal before any motion, so it fails without a Result Report summary.
    match wait_for_rail(claim).await {
        RailCheck::Ready => {}
        RailCheck::Low(volts) => {
            warn!(
                "Drive Tuning calibration refused: rail {} V is below the 6.0 V target",
                volts
            );
            release_idle().await;
            claim.fail(LOW_RAIL_REASON).await;
            return;
        }
        RailCheck::Missing => {
            warn!("Drive Tuning calibration refused: no motor rail sample");
            release_idle().await;
            claim.fail(NO_RAIL_REASON).await;
            return;
        }
        RailCheck::Stopped => {
            release_idle().await;
            claim.finish().await;
            return;
        }
    }

    let imu_guard = ReadingsGuard::start();
    let outcome = commission(claim, motor_floor, motor_run_id).await;

    // Every exit path restores the previously applied tuning, brakes and coasts
    // the motors and returns the drivers to standby before reporting.
    calibration::set_drive_tuning_override(None).await;
    motor_driver::send_motor_command(MotorCommand::BrakeAll).await;
    drop(imu_guard);
    release_idle().await;

    match outcome {
        ReportOutcome::Saved(result) => {
            drive_test_readout::publish_summary(drive_test_readout::DriveTestSummary::DriveTuning(result)).await;
            claim.complete("Calibration saved").await;
        }
        ReportOutcome::NotSaved(result, reason) => {
            drive_test_readout::publish_summary(drive_test_readout::DriveTestSummary::DriveTuning(result)).await;
            claim.fail(reason).await;
        }
        ReportOutcome::Stopped => {
            drive_test_readout::clear().await;
            claim.finish().await;
        }
    }
}

/// Run the whole commissioning sequence and return its report outcome.
///
/// The caller restores the applied tuning, stops motion and reports; this
/// function only measures, derives, verifies and saves.
#[allow(clippy::too_many_lines)]
async fn commission(claim: &Claim, motor_floor: u8, motor_run_id: u32) -> ReportOutcome {
    // The Derived Correction Step ladder comes from the loaded motor curve's
    // floor; the rest of the tuning starts from the compiled defaults.
    let ladder = DriveTuning::DEFAULT.with_motor_floor(Some(motor_floor));
    let mut tuning = ladder;
    let mut result = DriveTuningResult::empty();

    // (a) Static rest capture.
    claim.phase("Static rest", Some(0)).await;
    let still = match capture_rest(claim).await {
        Ok(still) => still,
        Err(error) => return failure(error, result),
    };
    tuning = tuning.with_still_tuning(still);
    result = result.with_still_tuning(still);
    let rest_tolerance_deg = still.rest_delta_deg.max(MIN_REST_TOLERANCE_DEG);
    info!(
        "Drive tuning rest: acc={=f32}g gyro={=f32}dps rest_delta={=f32}deg",
        still.still_accel_residual_g, still.still_gyro_dps, still.rest_delta_deg
    );

    // Wake the drivers only once the still capture is complete, so nothing can
    // move while the static thresholds are measured.
    if let Err(error) = wake_drivers(claim).await {
        return failure(error, result);
    }
    motor_driver::send_motor_command(MotorCommand::CoastAll).await;

    // (b) Brake/stop bursts.
    claim.phase("Brake burst", Some(20)).await;
    let stop = match measure_brake_stop(claim, ladder.step_speed_start, rest_tolerance_deg).await {
        Ok(stop) => stop,
        Err(error) => return failure(error, result),
    };
    tuning = tuning.with_stop_tuning(stop);
    result = result.with_stop_tuning(stop);
    info!(
        "Drive tuning stop: default={=f32}ms min={=f32}ms max={=f32}ms",
        stop.default_stop_time_ms, stop.min_stop_time_ms, stop.max_stop_time_ms
    );

    // (c) Step/breakaway bursts at the motor-floor-derived effort ladder.
    claim.phase("Step burst", Some(40)).await;
    let onset = match measure_motion_onset(claim, ladder, rest_tolerance_deg).await {
        Ok(onset) => onset,
        Err(error) => return failure(error, result),
    };
    tuning = tuning.with_motion_onset_tuning(onset);
    result = result.with_motion_onset_tuning(onset);
    info!(
        "Drive tuning onset: yaw={=f32}deg/ms travel={=f32}rev/ms",
        onset.motion_onset_rate_deg_per_ms, onset.motion_onset_rate_revs_per_ms
    );

    // (d) Heading plant bursts and closed-loop gain derivation.
    claim.phase("Heading burst", Some(60)).await;
    let (plant_gain, gains) = match measure_heading_plant(claim, rest_tolerance_deg).await {
        Ok(value) => value,
        Err(error) => return failure(error, result),
    };
    tuning = tuning.with_heading_gain_tuning(gains);
    result = result.with_heading_gain_tuning(gains);
    info!(
        "Drive tuning heading plant gain={=f32} deg/s/unit kp={=f32} ki={=f32} kd={=f32}",
        plant_gain, gains.straight_imu_kp, gains.straight_imu_ki, gains.straight_imu_kd
    );

    // Build and validate the versioned record before the verification drive so
    // an implausible derivation never moves the robot under candidate tuning.
    let previous_run_id = calibration::get_drive_tuning_record()
        .await
        .map_or(0, |record| record.run_id());
    let run_id = next_run_id(previous_run_id);
    let record = match DriveTuningRecord::new(run_id, motor_run_id, motor_floor, tuning) {
        Ok(record) => record,
        Err(error) => {
            warn!("Drive Tuning record rejected: {}", error.label());
            return failure(PhaseError::Failed(error.label()), result);
        }
    };
    let result = result
        .with_record(
            record.run_id(),
            record.source_motor_run_id(),
            record.source_motor_floor_percent(),
        )
        .with_tuning(record.tuning());

    // (e) Short verification run with the candidate tuning applied temporarily.
    claim.phase("Verify", Some(85)).await;
    calibration::set_drive_tuning_override(Some(record.tuning())).await;
    if let Err(error) = run_verification_drive(claim).await {
        return failure(error, result);
    }

    // The flash write is one atomic `store_item` and cannot be interrupted once
    // it is dispatched, so this is the last moment a Stop can be honoured
    // without writing.
    if claim.is_stop_requested() {
        return ReportOutcome::Stopped;
    }
    claim.phase("Saving", Some(95)).await;

    match flash_storage::save_drive_tuning(record).await {
        Ok(()) => ReportOutcome::Saved(result.with_status(SummaryStatus::Saved)),
        Err(error) => {
            let reason = error.label();
            warn!("Drive Tuning calibration save failed: {}", reason);
            let status = match error {
                flash_storage::DriveTuningSaveError::TimedOut => SummaryStatus::Unconfirmed(reason),
                flash_storage::DriveTuningSaveError::QueueFull | flash_storage::DriveTuningSaveError::WriteFailed => {
                    SummaryStatus::NotSaved(reason)
                }
            };
            ReportOutcome::NotSaved(result.with_status(status), reason)
        }
    }
}

/// Map a phase error to the report outcome, attaching the partial Result Report
/// when a measurement or derivation failed.
const fn failure(error: PhaseError, result: DriveTuningResult) -> ReportOutcome {
    match error {
        PhaseError::Stopped => ReportOutcome::Stopped,
        PhaseError::Failed(reason) => {
            ReportOutcome::NotSaved(result.with_status(SummaryStatus::NotSaved(reason)), reason)
        }
    }
}

/// The next Drive Tuning Calibration Run Id: one more than `current`, never
/// zero.
const fn next_run_id(current: u32) -> u32 {
    let next = current.wrapping_add(1);
    if next == 0 { 1 } else { next }
}

// ── Static rest capture ──────────────────────────────────────────────────────

/// Capture bounded static-rest samples and derive the stillness tuning.
async fn capture_rest(claim: &Claim) -> Result<StillTuning, PhaseError> {
    let mut samples = [RestCaptureSample {
        accel_residual_g: 0.0,
        gyro_rate_dps: 0.0,
        yaw_deg: 0.0,
    }; REST_CAPTURE_TARGET];
    let mut count = 0usize;
    let started_ms = Instant::now().as_millis();
    let mut last_orientation_ms: Option<u64> = None;

    while count < REST_CAPTURE_TARGET {
        if claim.wait_or_stop(REST_SAMPLE_INTERVAL_MS).await {
            return Err(PhaseError::Stopped);
        }
        if let Some(reason) = safety_violation() {
            return Err(PhaseError::Failed(reason));
        }
        let readings = imu::get_latest_readings().await.fresh(READING_STALE_MS);
        if let (Some(orientation), Some(accel), Some(gyro)) =
            (readings.orientation, readings.raw_accel, readings.raw_gyro)
            && last_orientation_ms != Some(orientation.at_ms)
        {
            last_orientation_ms = Some(orientation.at_ms);
            let accel_norm =
                sqrtf(accel.value.x * accel.value.x + accel.value.y * accel.value.y + accel.value.z * accel.value.z);
            let gyro_rate =
                sqrtf(gyro.value.x * gyro.value.x + gyro.value.y * gyro.value.y + gyro.value.z * gyro.value.z);
            let accel_residual_g = (accel_norm - 1.0).abs();
            let yaw_deg = wrap_yaw_deg(orientation.value.yaw);
            if accel_residual_g.is_finite() && gyro_rate.is_finite() && yaw_deg.is_finite() {
                samples[count] = RestCaptureSample {
                    accel_residual_g,
                    gyro_rate_dps: gyro_rate,
                    yaw_deg,
                };
                count += 1;
            }
        }
        if Instant::now().as_millis().saturating_sub(started_ms) >= REST_CAPTURE_TIMEOUT_MS {
            break;
        }
    }

    if count < MIN_REST_CAPTURE_SAMPLES {
        return Err(PhaseError::Failed(REST_CAPTURE_REASON));
    }
    derive_still_tuning(&samples[..count]).map_err(|error| PhaseError::Failed(error.label()))
}

// ── Brake/stop bursts ────────────────────────────────────────────────────────

/// Measure the brake/stop tuning from bounded in-place rotation bursts.
async fn measure_brake_stop(claim: &Claim, effort: u8, rest_tolerance_deg: f32) -> Result<StopTuning, PhaseError> {
    let mut samples = [BrakeStopSample {
        brake_rate_deg_per_ms: 0.0,
        rest_delta_deg: 0.0,
        stop_time_ms: 0.0,
    }; BRAKE_BURST_COUNT];
    for sample in &mut samples {
        *sample = brake_burst(claim, effort, rest_tolerance_deg).await?;
        if claim.wait_or_stop(INTER_BURST_REST_MS).await {
            return Err(PhaseError::Stopped);
        }
        if let Some(reason) = safety_violation() {
            return Err(PhaseError::Failed(reason));
        }
    }
    derive_stop_tuning(&samples).map_err(|error| PhaseError::Failed(error.label()))
}

/// Run one in-place rotation burst and brake it to rest, always braking on exit.
async fn brake_burst(claim: &Claim, effort: u8, rest_tolerance_deg: f32) -> Result<BrakeStopSample, PhaseError> {
    let speed = i8::try_from(effort.min(100)).unwrap_or(100);
    motor_driver::send_motor_command(MotorCommand::SetTracks {
        left_speed: speed,
        right_speed: -speed,
        policy: TrackPolicy::TRIMMED,
    })
    .await;
    let result = brake_burst_inner(claim, rest_tolerance_deg).await;
    motor_driver::send_motor_command(MotorCommand::BrakeAll).await;
    result
}

/// Measure the steady yaw rate before the brake and the rest delta after it.
#[allow(clippy::cast_precision_loss)]
async fn brake_burst_inner(claim: &Claim, rest_tolerance_deg: f32) -> Result<BrakeStopSample, PhaseError> {
    let spin_started_ms = Instant::now().as_millis();
    let mut last_yaw_ms: Option<u64> = None;
    let mut latest: Option<YawTick> = None;
    while Instant::now().as_millis().saturating_sub(spin_started_ms) < SPIN_REST_MS {
        if claim.wait_or_stop(IMU_TICK_MS).await {
            return Err(PhaseError::Stopped);
        }
        if let Some(reason) = safety_violation() {
            return Err(PhaseError::Failed(reason));
        }
        if let Some(tick) = next_fresh_yaw(last_yaw_ms).await {
            last_yaw_ms = Some(tick.at_ms);
            latest = Some(tick);
        }
    }

    let rate_started_ms = Instant::now().as_millis();
    let rate_start = latest;
    let mut rate_end = latest;
    while Instant::now().as_millis().saturating_sub(rate_started_ms) < SPIN_RATE_WINDOW_MS {
        if claim.wait_or_stop(IMU_TICK_MS).await {
            return Err(PhaseError::Stopped);
        }
        if let Some(reason) = safety_violation() {
            return Err(PhaseError::Failed(reason));
        }
        if let Some(tick) = next_fresh_yaw(last_yaw_ms).await {
            last_yaw_ms = Some(tick.at_ms);
            rate_end = Some(tick);
        }
    }

    let (Some(start), Some(end)) = (rate_start, rate_end) else {
        return Err(PhaseError::Failed(IMU_MISSING_REASON));
    };
    let elapsed_ms = end.at_ms.saturating_sub(start.at_ms);
    if elapsed_ms == 0 {
        return Err(PhaseError::Failed(IMU_MISSING_REASON));
    }
    let brake_rate_deg_per_ms = wrap_delta_deg(start.yaw_deg, end.yaw_deg) / elapsed_ms as f32;
    let yaw_at_brake = end.yaw_deg;

    motor_driver::send_motor_command(MotorCommand::BrakeAll).await;
    let yaw_at_rest = wait_until_yaw_rest(claim, rest_tolerance_deg, BRAKE_REST_TIMEOUT_MS, BRAKE_REST_REASON).await?;
    let rest_delta_deg = wrap_delta_deg(yaw_at_brake, yaw_at_rest);
    let stop_time_ms = rest_delta_deg / brake_rate_deg_per_ms;
    Ok(BrakeStopSample {
        brake_rate_deg_per_ms,
        rest_delta_deg,
        stop_time_ms,
    })
}

// ── Step/breakaway bursts ────────────────────────────────────────────────────

/// Measure the motion-onset tuning from bounded correction-style step bursts.
async fn measure_motion_onset(
    claim: &Claim,
    ladder: DriveTuning,
    rest_tolerance_deg: f32,
) -> Result<MotionOnsetTuning, PhaseError> {
    let mut samples = [StepBurstSample {
        effort_percent: 0,
        onset_delay_ms: 0.0,
        onset_rate_deg_per_ms: 0.0,
        rest_delta_deg: 0.0,
    }; STEP_BURST_COUNT];
    for sample in &mut samples {
        *sample = match step_burst(claim, ladder.step_speed_start, rest_tolerance_deg).await {
            Ok(sample) => sample,
            Err(PhaseError::Stopped) => return Err(PhaseError::Stopped),
            Err(PhaseError::Failed(_)) if ladder.step_speed_max != ladder.step_speed_start => {
                // Give the derived ladder's top effort one bounded chance before
                // failing the phase.
                step_burst(claim, ladder.step_speed_max, rest_tolerance_deg).await?
            }
            Err(error) => return Err(error),
        };
        if claim.wait_or_stop(INTER_BURST_REST_MS).await {
            return Err(PhaseError::Stopped);
        }
        if let Some(reason) = safety_violation() {
            return Err(PhaseError::Failed(reason));
        }
    }
    derive_motion_onset_tuning(&samples).map_err(|error| PhaseError::Failed(error.label()))
}

/// Run one guard-bypassing in-place step burst and brake it to rest, always
/// braking on exit.
async fn step_burst(claim: &Claim, effort: u8, rest_tolerance_deg: f32) -> Result<StepBurstSample, PhaseError> {
    let speed = i8::try_from(effort.min(100)).unwrap_or(100);
    motor_driver::send_motor_command(MotorCommand::SetTracks {
        left_speed: speed,
        right_speed: -speed,
        policy: TrackPolicy::CORRECTION_STEP,
    })
    .await;
    let result = step_burst_inner(claim, effort, rest_tolerance_deg).await;
    motor_driver::send_motor_command(MotorCommand::BrakeAll).await;
    result
}

/// Measure motion onset, onset rate and rest delta for one step burst.
#[allow(clippy::cast_precision_loss)]
async fn step_burst_inner(claim: &Claim, effort: u8, rest_tolerance_deg: f32) -> Result<StepBurstSample, PhaseError> {
    let burst_started_ms = Instant::now().as_millis();
    let mut last_yaw_ms: Option<u64> = None;
    let mut previous: Option<YawTick> = None;
    let mut start_yaw: Option<f32> = None;
    let mut onset: Option<(f32, f32)> = None;
    let mut onset_run: u8 = 0;
    let mut first_crossing: Option<(u64, f32)> = None;

    loop {
        if claim.wait_or_stop(IMU_TICK_MS).await {
            return Err(PhaseError::Stopped);
        }
        if let Some(reason) = safety_violation() {
            return Err(PhaseError::Failed(reason));
        }
        if let Some(tick) = next_fresh_yaw(last_yaw_ms).await {
            last_yaw_ms = Some(tick.at_ms);
            if start_yaw.is_none() {
                start_yaw = Some(tick.yaw_deg);
            }
            if let Some(prev) = previous {
                let dt_ms = tick.at_ms.saturating_sub(prev.at_ms);
                if dt_ms > 0 {
                    let rate = wrap_delta_deg(prev.yaw_deg, tick.yaw_deg) / dt_ms as f32;
                    if rate.abs() >= ONSET_DETECT_RATE_DEG_PER_MS {
                        onset_run = onset_run.saturating_add(1);
                        if onset.is_none() && onset_run < ONSET_CONFIRM_SAMPLES {
                            first_crossing = Some((tick.at_ms, rate.abs()));
                        }
                        if onset.is_none()
                            && onset_run >= ONSET_CONFIRM_SAMPLES
                            && let Some((first_ms, first_rate)) = first_crossing
                        {
                            onset = Some((
                                first_ms.saturating_sub(burst_started_ms) as f32,
                                first_rate.max(rate.abs()),
                            ));
                        }
                    } else {
                        onset_run = 0;
                        if onset.is_none() {
                            first_crossing = None;
                        }
                    }
                }
            }
            previous = Some(tick);
        }

        let now_ms = Instant::now().as_millis();
        let moved_deg = match (start_yaw, previous) {
            (Some(start), Some(tick)) => wrap_delta_deg(start, tick.yaw_deg).abs(),
            _ => 0.0,
        };
        if onset.is_some() && moved_deg >= STEP_MIN_ROTATION_DEG {
            break;
        }
        if now_ms.saturating_sub(burst_started_ms) >= STEP_BURST_MAX_MS {
            break;
        }
    }

    let (Some(start), Some(_tick), Some((onset_delay_ms, onset_rate_deg_per_ms))) = (start_yaw, previous, onset) else {
        return Err(PhaseError::Failed(STEP_NO_BREAKAWAY_REASON));
    };

    motor_driver::send_motor_command(MotorCommand::BrakeAll).await;
    let yaw_at_rest = wait_until_yaw_rest(claim, rest_tolerance_deg, BRAKE_REST_TIMEOUT_MS, BRAKE_REST_REASON).await?;
    let rest_delta_deg = wrap_delta_deg(start, yaw_at_rest);
    Ok(StepBurstSample {
        effort_percent: effort.min(100),
        onset_delay_ms,
        onset_rate_deg_per_ms,
        rest_delta_deg,
    })
}

// ── Heading plant bursts ─────────────────────────────────────────────────────

/// Measure the heading plant and derive the verified straight heading gains.
async fn measure_heading_plant(claim: &Claim, rest_tolerance_deg: f32) -> Result<(f32, HeadingGainTuning), PhaseError> {
    let mut samples = [HeadingPlantSample {
        differential_command: 0.0,
        yaw_rate_deg_per_s: 0.0,
    }; HEADING_BURST_COUNT];
    let signs: [i8; HEADING_BURST_COUNT] = [1, -1];
    for (index, sign) in signs.into_iter().enumerate() {
        let command = HEADING_DIFFERENTIAL.saturating_mul(sign);
        samples[index] = heading_burst(claim, command, rest_tolerance_deg).await?;
        if claim.wait_or_stop(INTER_BURST_REST_MS).await {
            return Err(PhaseError::Stopped);
        }
        if let Some(reason) = safety_violation() {
            return Err(PhaseError::Failed(reason));
        }
    }

    let plant_gain = derive_heading_plant_gain(&samples).map_err(|error| PhaseError::Failed(error.label()))?;
    let gains = heading_gains_for_plant(plant_gain).map_err(|error| PhaseError::Failed(error.label()))?;
    verify_heading_gains(gains, plant_gain).map_err(|error| PhaseError::Failed(error.label()))?;
    Ok((plant_gain, gains))
}

/// Run one straight rolling heading plant burst and brake it to rest, always
/// braking on exit.
async fn heading_burst(
    claim: &Claim,
    differential: i8,
    rest_tolerance_deg: f32,
) -> Result<HeadingPlantSample, PhaseError> {
    let base = i16::from(HEADING_BASE_SPEED);
    let delta = i16::from(differential);
    let left = i8::try_from((base + delta).clamp(0, 100)).unwrap_or(0);
    let right = i8::try_from((base - delta).clamp(0, 100)).unwrap_or(0);
    motor_driver::send_motor_command(MotorCommand::SetTracks {
        left_speed: left,
        right_speed: right,
        policy: TrackPolicy::TRIMMED,
    })
    .await;
    let result = heading_burst_inner(claim, differential, rest_tolerance_deg).await;
    motor_driver::send_motor_command(MotorCommand::BrakeAll).await;
    result
}

/// Measure the steady rolling yaw rate during one heading plant burst.
#[allow(clippy::cast_precision_loss)]
async fn heading_burst_inner(
    claim: &Claim,
    differential: i8,
    rest_tolerance_deg: f32,
) -> Result<HeadingPlantSample, PhaseError> {
    let burst_started_ms = Instant::now().as_millis();
    let mut last_yaw_ms: Option<u64> = None;
    while Instant::now().as_millis().saturating_sub(burst_started_ms) < HEADING_REST_MS {
        if claim.wait_or_stop(IMU_TICK_MS).await {
            return Err(PhaseError::Stopped);
        }
        if let Some(reason) = safety_violation() {
            return Err(PhaseError::Failed(reason));
        }
        if let Some(tick) = next_fresh_yaw(last_yaw_ms).await {
            last_yaw_ms = Some(tick.at_ms);
        }
    }

    let window_started_ms = Instant::now().as_millis();
    let mut start_tick: Option<YawTick> = None;
    let mut end_tick: Option<YawTick> = None;
    while Instant::now().as_millis().saturating_sub(window_started_ms) < HEADING_RATE_WINDOW_MS {
        if claim.wait_or_stop(IMU_TICK_MS).await {
            return Err(PhaseError::Stopped);
        }
        if let Some(reason) = safety_violation() {
            return Err(PhaseError::Failed(reason));
        }
        if let Some(tick) = next_fresh_yaw(last_yaw_ms).await {
            last_yaw_ms = Some(tick.at_ms);
            if start_tick.is_none() {
                start_tick = Some(tick);
            }
            end_tick = Some(tick);
        }
    }

    let (Some(start), Some(end)) = (start_tick, end_tick) else {
        return Err(PhaseError::Failed(IMU_MISSING_REASON));
    };
    let elapsed_ms = end.at_ms.saturating_sub(start.at_ms);
    if elapsed_ms == 0 {
        return Err(PhaseError::Failed(IMU_MISSING_REASON));
    }
    let yaw_rate_deg_per_s = wrap_delta_deg(start.yaw_deg, end.yaw_deg) / elapsed_ms as f32 * 1_000.0;

    motor_driver::send_motor_command(MotorCommand::BrakeAll).await;
    let _rest_yaw = wait_until_yaw_rest(claim, rest_tolerance_deg, BRAKE_REST_TIMEOUT_MS, BRAKE_REST_REASON).await?;
    Ok(HeadingPlantSample {
        differential_command: f32::from(differential),
        yaw_rate_deg_per_s,
    })
}

// ── Verification drive ───────────────────────────────────────────────────────

/// Drive a short bounded straight leg under the candidate tuning and require it
/// to complete successfully.
async fn run_verification_drive(claim: &Claim) -> Result<(), PhaseError> {
    if claim.is_stop_requested() {
        return Err(PhaseError::Stopped);
    }
    if let Some(reason) = safety_violation() {
        return Err(PhaseError::Failed(reason));
    }

    let mut queue = DriveQueueBuilder::new();
    queue
        .push_abort_on_fail(DriveCommand::Drive(DriveAction::DriveDistance {
            kind: DriveDistanceKind::Straight {
                distance_cm: VERIFY_DISTANCE_CM,
            },
            direction: DriveDirection::Forward,
            speed: VERIFY_SPEED,
            calibration: DriveCalibrationPath::Trimmed,
        }))
        .map_err(|error| PhaseError::Failed(error.label()))?;
    let completion = queue
        .submit()
        .await
        .map_err(|error| PhaseError::Failed(error.label()))?;
    match completion.status {
        CompletionStatus::Success => Ok(()),
        CompletionStatus::Cancelled if claim.is_stop_requested() => Err(PhaseError::Stopped),
        CompletionStatus::Cancelled => Err(PhaseError::Failed("Verification cancelled")),
        CompletionStatus::Failed(reason) => Err(PhaseError::Failed(reason)),
    }
}

// ── Sensing, safety and rest helpers ─────────────────────────────────────────

/// Keep the procedure's wait interruptible and check the floor drop and rail.
async fn wait_or_fail(claim: &Claim, duration_ms: u64) -> Result<(), PhaseError> {
    if claim.wait_or_stop(duration_ms).await {
        return Err(PhaseError::Stopped);
    }
    if let Some(reason) = safety_violation() {
        return Err(PhaseError::Failed(reason));
    }
    Ok(())
}

/// Wait until yaw movement over the hold window is inside `tolerance_deg`.
async fn wait_until_yaw_rest(
    claim: &Claim,
    tolerance_deg: f32,
    timeout_ms: u64,
    timeout_reason: &'static str,
) -> Result<f32, PhaseError> {
    let started_ms = Instant::now().as_millis();
    let mut last_yaw_ms: Option<u64> = None;
    let mut window: Option<(u64, f32)> = None;
    loop {
        wait_or_fail(claim, IMU_TICK_MS).await?;
        if let Some(tick) = next_fresh_yaw(last_yaw_ms).await {
            last_yaw_ms = Some(tick.at_ms);
            match window {
                Some((start_ms, start_yaw)) => {
                    if tick.at_ms.saturating_sub(start_ms) >= REST_HOLD_MS {
                        if wrap_delta_deg(start_yaw, tick.yaw_deg).abs() <= tolerance_deg {
                            return Ok(tick.yaw_deg);
                        }
                        window = Some((tick.at_ms, tick.yaw_deg));
                    }
                }
                None => window = Some((tick.at_ms, tick.yaw_deg)),
            }
        }
        if Instant::now().as_millis().saturating_sub(started_ms) >= timeout_ms {
            return Err(PhaseError::Failed(timeout_reason));
        }
    }
}

/// Return the next fresh yaw sample newer than `last_ms`, or `None` when the
/// snapshot holds no newer reading.
async fn next_fresh_yaw(last_ms: Option<u64>) -> Option<YawTick> {
    let readings = imu::get_latest_readings().await.fresh(READING_STALE_MS);
    let reading = readings.orientation?;
    if last_ms == Some(reading.at_ms) {
        return None;
    }
    Some(YawTick {
        yaw_deg: reading.value.yaw,
        at_ms: reading.at_ms,
    })
}

/// A floor-drop or low-rail violation, if one is present right now.
fn safety_violation() -> Option<&'static str> {
    if perception::is_floor_drop_detected() {
        return Some(FLOOR_DROP_REASON);
    }
    if let Some((volts, _)) = power::try_get_rail_sample()
        && volts < TARGET_MOTOR_VOLTAGE
    {
        return Some(LOW_RAIL_REASON);
    }
    None
}

/// Wake the motor drivers from standby before the first motor command.
async fn wake_drivers(claim: &Claim) -> Result<(), PhaseError> {
    motor_driver::send_motor_command(MotorCommand::SetAllDriversEnable { enabled: true }).await;
    wait_or_fail(claim, DRIVER_WAKE_MS).await
}

/// Coast both tracks and return the drivers to standby.
async fn release_idle() {
    motor_driver::send_motor_command(MotorCommand::CoastAll).await;
    motor_driver::send_motor_command(MotorCommand::SetAllDriversEnable { enabled: false }).await;
}

/// Wait for a motor rail sample and judge it against the 6 V target.
async fn wait_for_rail(claim: &Claim) -> RailCheck {
    let deadline = Instant::now() + Duration::from_millis(RAIL_WAIT_TIMEOUT_MS);
    loop {
        if claim.is_stop_requested() {
            return RailCheck::Stopped;
        }
        if let Some((volts, _)) = power::try_get_rail_sample() {
            return if volts < TARGET_MOTOR_VOLTAGE {
                RailCheck::Low(volts)
            } else {
                RailCheck::Ready
            };
        }
        if Instant::now() >= deadline {
            return RailCheck::Missing;
        }
        if claim.wait_or_stop(RAIL_POLL_MS).await {
            return RailCheck::Stopped;
        }
    }
}

/// Wrap a yaw angle into `[-180, 180]` degrees.
fn wrap_yaw_deg(yaw_deg: f32) -> f32 {
    let mut wrapped = yaw_deg % 360.0;
    if wrapped > 180.0 {
        wrapped -= 360.0;
    } else if wrapped < -180.0 {
        wrapped += 360.0;
    }
    wrapped
}

/// The signed wrapped difference `to - from` in `[-180, 180]` degrees.
fn wrap_delta_deg(from_deg: f32, to_deg: f32) -> f32 {
    wrap_yaw_deg(to_deg - from_deg)
}
