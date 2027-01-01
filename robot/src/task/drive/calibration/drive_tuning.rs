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
//!    accelerometer residual, raw gyro rate and DMP yaw produce the quiet
//!    static rest lower bound for the stillness thresholds and rest yaw delta.
//! 2. **Brake/stop bursts** — two short in-place rotation bursts braked to rest
//!    measure the brake-time yaw rate, rest yaw delta and effective stopping
//!    time, producing the stop-time default/limits and stop-observation gates.
//!    A burst that produces no measurable rotation is retried once at the
//!    derived ladder's top effort and fails as `Brake burst did not move` if it
//!    still does not move.
//! 3. **Step/breakaway bursts** — two short guard-bypassing in-place bursts at
//!    the Motor Calibration Floor's derived Correction Step start effort (with a
//!    bounded retry at the ladder's top effort) measure motion onset and rest
//!    delta, producing the motion-onset gates.
//! 4. **Heading plant bursts** — two short straight rolling bursts at the
//!    operating speed (80 %) with known opposite differential commands measure
//!    the rolling yaw rate, reject a pair whose responses do not oppose the
//!    commands, identify the heading plant gain and implied yaw bias from the
//!    signed slope, derive conservative straight heading gains and verify the
//!    predicted closed-loop damping and natural frequency.
//! 5. **Landing-like stop burst and post-motion Braked Rest samples** — the
//!    robot rolls straight at the Travel Landing's approach end speed (the
//!    loaded Motor Calibration Curve floor raised by the stall-safe margin) for
//!    a bounded time and brakes; its brake-to-rest settle is sampled over the
//!    drive's Braked Rest timeout and is the primary landing-like input for the
//!    stillness thresholds. The moderate-effort brake and step bursts' brake
//!    commands also sample the same post-motion window as supplementary input
//!    (the higher-speed heading bursts are excluded because their settle is not
//!    comparable to a drive's landing stop); the median per-window settled peak
//!    and the per-field covering maximum with the static lower bound become the
//!    stillness thresholds and rest yaw delta applied to every drive (a
//!    motion-dominated window is rejected, not averaged in).
//! 6. **Verification and save** — the candidate tuning is applied temporarily
//!    for an 80 cm straight verification drive run forward then reverse as two
//!    queued legs at the operating speed (the procedure releases its IMU stream
//!    first so each drive leg takes the normal fresh-start path); any leg failure
//!    fails the verification. The versioned record is built and validated, and
//!    flash storage confirms the save.
//!
//! The sequence is bounded and safe by construction: every phase has a
//! wall-clock maximum, every wait checks the Stop latch, the Floor-Drop Gate is
//! armed before motion and the floor-drop flag and a fresh motor-rail sample are
//! checked on every sampling tick, and each phase brakes before it returns. A
//! yaw-rest check requires yaw movement below half the derived rest tolerance
//! over a 200 ms hold so slow creep is not accepted as rest. Stop, abort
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
    BodyMotion, DriveTuning, Observation, approach_end_speed,
    drive_tuning::{
        BrakeStopSample, DerivationError, DriveTuningRecord, HeadingGainTuning, HeadingPlantIdentification,
        HeadingPlantSample, MIN_REST_CAPTURE_SAMPLES, MotionOnsetTuning, POST_MOTION_SETTLE_START_MS,
        POST_MOTION_SETTLE_WINDOW_MS, PostMotionRestSample, RestCaptureSample, StepBurstSample, StillTuning,
        StopTuning, derive_landing_stop_still_tuning, derive_motion_onset_tuning, derive_post_motion_still_tuning,
        derive_still_tuning, derive_stop_tuning, heading_gains_for_plant, identify_heading_plant, verify_heading_gains,
    },
    tuning::{REST_POLL_MS, REST_TIMEOUT_MS},
};
use embassy_time::{Duration, Instant};
use touch_ui::{DriveTuningResult, SummaryStatus};

use crate::{
    system::state::{calibration, drive_test_readout, perception, power},
    task::{
        drive::{
            CompletionStatus, DriveAction, DriveCommand, DriveDirection, DriveDistanceKind, DriveQueueBuilder,
            sensors::data::map_body_motion, types::DriveCalibrationPath,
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

/// Maximum age of a motor-rail sample for the in-run safety check, in
/// milliseconds.
///
/// Provenance: provisional, from the 2027-01-01 Drive Tuning hardware capture.
/// The battery task samples the rail every 5 s, so a sample taken before a short
/// burst can be several seconds old and still report the pre-burst voltage. A
/// burst lasts well under a second, so only a sample no older than 1 s is
/// trusted for the low-rail check; an older sample is ignored rather than
/// treated as evidence the loaded rail is still high.
const RAIL_SAMPLE_MAX_AGE_MS: u64 = 1_000;

/// Sampling tick for the burst and rest loops, in milliseconds.
const IMU_TICK_MS: u64 = 10;

/// Bounded wait for the IMU task to acknowledge a stop before the verification
/// drive, in milliseconds.
const IMU_STOP_WAIT_TIMEOUT_MS: u64 = 500;

/// Number of static-rest samples the procedure aims to collect.
const REST_CAPTURE_TARGET: usize = 16;

/// Interval between static-rest samples, in milliseconds.
const REST_SAMPLE_INTERVAL_MS: u64 = 100;

/// Maximum wall-clock time for the static-rest capture, in milliseconds.
const REST_CAPTURE_TIMEOUT_MS: u64 = 4_000;

/// Duration of one post-motion sample window from the brake command, in
/// milliseconds.
///
/// Provenance: matches the drive's `REST_TIMEOUT_MS` (500 ms), the deadline a
/// real Braked Rest must confirm inside. Sampling starts at the brake command so
/// the window sees the same settle the drive's rest check sees, not only the
/// quiescent tail.
const POST_REST_WINDOW_MS: u64 = REST_TIMEOUT_MS;

/// Interval between post-motion samples, in milliseconds.
///
/// Provenance: matches the drive's `REST_POLL_MS` (50 ms), the cadence at which
/// its Braked Rest check observes fresh body-motion samples. Ten samples span
/// the 500 ms window.
const POST_REST_SAMPLE_INTERVAL_MS: u64 = REST_POLL_MS;

/// Capacity of the post-motion sample buffer.
///
/// Only the moderate-effort brake and step bursts sample post-motion windows
/// (two of each, ten samples each at the 50 ms cadence, at most 40 samples);
/// retry windows can add more. The buffer matches the derivation's 64-sample
/// bound and drops samples from any extra retry windows once full.
const POST_REST_SAMPLE_CAPACITY: usize = 64;

/// Hold window over which yaw movement must stay inside the rest threshold to
/// confirm rest, in milliseconds.
///
/// Provenance: provisional, tightened from 60 ms after the 2027-01-01 Drive
/// Tuning hardware capture, where a 0.05 deg floor over 60 ms accepted creep of
/// about 0.5-0.8 deg/s as rest. With the half-tolerance threshold below, 200 ms
/// limits accepted drift at the 0.05 deg floor to about 0.125 deg/s while
/// staying well inside `BRAKE_REST_TIMEOUT_MS`.
const REST_HOLD_MS: u64 = 200;

/// Fraction of the rest tolerance that yaw movement over `REST_HOLD_MS` may
/// reach for the robot to count as at rest.
///
/// Provenance: provisional, from the 2027-01-01 Drive Tuning hardware capture
/// (the same creep observation that lengthened `REST_HOLD_MS`). Requiring less
/// than the full tolerance rejects slow creep while scaling with the derived
/// rest delta on a noisier surface.
const REST_TOLERANCE_FRACTION: f32 = 0.5;

/// Minimum rest tolerance used for the procedure's stop detection, in degrees.
///
/// The static-rest capture derives the real tolerance; this floor keeps an
/// unusually quiet capture from making the stop detector wait for quantisation
/// noise to stop moving.
const MIN_REST_TOLERANCE_DEG: f32 = 0.05;

/// Number of brake/stop bursts measured.
const BRAKE_BURST_COUNT: usize = 2;

/// Maximum attempts for one brake/stop burst sample (the first attempt plus
/// one bounded retry at the ladder's top effort).
///
/// Provenance: provisional; mirrors the step/breakaway burst's single bounded
/// retry at the top effort so a transient no-motion burst is retried without
/// making the phase unbounded.
const BRAKE_BURST_MAX_ATTEMPTS: u8 = 2;

/// Minimum rotation across the brake-rate window that counts as a measured
/// burst (degrees).
///
/// Provenance: provisional, from the 2027-01-01 Drive Tuning hardware capture.
/// A 35 % burst that only crept through the 200 ms window (rate -0.00517 deg/ms,
/// about 1 deg) produced a 7.4 ms stop time that poisoned the derived stop
/// default (59.2 ms, min 14.8 ms, max 184.9 ms), while the 60 % retry rotated
/// about 10.8 deg (rate -0.054 deg/ms) and produced a 110.9 ms stop time.
/// Requiring 2 deg across the window rejects the marginal burst at about a
/// fifth of a real burst while staying well above creep.
const BRAKE_BURST_MIN_ROTATION_DEG: f32 = 2.0;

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
///
/// Provenance: provisional, from the 2027-01-01 Drive Tuning hardware captures.
/// At 40 % the +/-8 differential put the inner track at 32 %, near the
/// breakaway knee, spreading the measured plant gain 4x across runs; the
/// operating speed of 80 % keeps both tracks (88 % / 72 %) well above the motor
/// floor's breakaway band.
const HEADING_BASE_SPEED: u8 = 80;

/// Differential command applied to either side of the base speed during a
/// heading plant burst, in speed units.
const HEADING_DIFFERENTIAL: i8 = 8;

/// Rolling rest before the heading rate window, in milliseconds.
const HEADING_REST_MS: u64 = 400;

/// Yaw-rate measurement window during a heading plant burst, in milliseconds.
const HEADING_RATE_WINDOW_MS: u64 = 400;

/// Duration of the landing-like forward stop burst before it brakes, in
/// milliseconds.
///
/// Provenance: provisional, from the 2027-01-01 Drive Tuning hardware capture.
/// The Travel Landing's approach ends at the loaded Motor Calibration Curve
/// floor raised by the stall-safe margin and brakes from there, so the
/// landing-like stop rolls straight at that approach end speed and brakes after
/// half a second (a few centimetres at the floor speed); the brake and the
/// post-brake settle are what the drive's Braked Rest check faces. The fixed
/// duration bounds the burst's time and travel.
const LANDING_BURST_DURATION_MS: u64 = 500;

/// Distance of each candidate-tuning verification leg, in centimetres.
///
/// Provenance: provisional. 80 cm leaves a real cruise section before the
/// 0.75 rev (about 14 cm) ramp-down window at the 80 % operating speed, and the
/// forward-then-reverse pair returns the robot near its starting point.
const VERIFY_DISTANCE_CM: f32 = 80.0;

/// Speed of the candidate-tuning verification drive, in percent.
///
/// The test-mode operating speed (Straight Drive and Distance Calibration run
/// at 80 %), so the verification exercises the same cruise and 80 % Braked Rest
/// the normal drive uses.
const VERIFY_SPEED: u8 = 80;

// ── Operator-visible reasons ─────────────────────────────────────────────────

/// The reason a low motor rail refuses the run, or aborts it mid-run.
const LOW_RAIL_REASON: &str = "Motor rail below 6.0 V";

/// The reason no rail sample was available to judge.
const NO_RAIL_REASON: &str = "Motor rail unavailable";

/// The reason a tripped floor-drop protection aborts the run.
const FLOOR_DROP_REASON: &str = "floor drop detected";

/// The reason the static-rest capture produced too few samples.
const REST_CAPTURE_REASON: &str = "Rest capture timed out";

/// The reason the post-motion Braked Rest sampling produced too few samples.
const POST_REST_REASON: &str = "Rest samples missing";

/// The reason a brake burst did not come to rest in time.
const BRAKE_REST_REASON: &str = "Brake stop timed out";

/// The reason a brake burst produced no measurable rotation after its bounded
/// retry.
const BRAKE_NO_MOTION_REASON: &str = "Brake burst did not move";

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

/// One brake burst attempt's result.
enum BrakeBurstOutcome {
    /// The burst rotated and braked to rest with a usable stop sample.
    Sample(BrakeStopSample),
    /// The burst did not produce a measurable rotation.
    NoMotion {
        /// The measured brake-time yaw rate, in degrees per millisecond.
        brake_rate_deg_per_ms: f32,
    },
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

/// One fresh rest sample measured from the shared IMU snapshot.
#[derive(Clone, Copy)]
struct RestReading {
    /// The orientation acquisition time, in milliseconds.
    at_ms: u64,
    /// Wrapped DMP yaw in degrees.
    yaw_deg: f32,
    /// Gravity-referenced body-motion residual and raw gyro rate.
    motion: BodyMotion,
}

/// Bounded post-motion samples collected from each burst's brake command.
struct PostRestSampler {
    /// Collected samples, with yaw relative to each window's first sample.
    samples: [PostMotionRestSample; POST_REST_SAMPLE_CAPACITY],
    /// Number of valid samples collected so far.
    count: usize,
    /// Next burst window identifier.
    next_window_id: u8,
}

impl PostRestSampler {
    /// An empty sampler.
    const fn new() -> Self {
        Self {
            samples: [PostMotionRestSample {
                window_id: 0,
                since_brake_ms: 0,
                accel_residual_g: 0.0,
                gyro_rate_dps: 0.0,
                yaw_deg: 0.0,
            }; POST_REST_SAMPLE_CAPACITY],
            count: 0,
            next_window_id: 0,
        }
    }

    /// Start a new post-brake window and return its identifier.
    const fn begin_window(&mut self) -> u8 {
        let id = self.next_window_id;
        self.next_window_id = self.next_window_id.wrapping_add(1);
        id
    }

    /// Number of post-motion windows that have settled-portion samples.
    fn settled_window_count(&self) -> u8 {
        let mut ids = [0_u8; POST_REST_SAMPLE_CAPACITY];
        let mut count = 0usize;
        for sample in &self.samples[..self.count] {
            if !(POST_MOTION_SETTLE_START_MS..=POST_MOTION_SETTLE_WINDOW_MS).contains(&sample.since_brake_ms) {
                continue;
            }
            if !ids[..count].contains(&sample.window_id) && count < ids.len() {
                ids[count] = sample.window_id;
                count += 1;
            }
        }
        u8::try_from(count).unwrap_or(u8::MAX)
    }

    /// Append one fresh post-motion sample, ignoring it once the buffer is full.
    fn push(&mut self, window_id: u8, since_brake_ms: u64, reading: RestReading, base_yaw: f32) {
        if self.count >= self.samples.len() {
            return;
        }
        self.samples[self.count] = PostMotionRestSample {
            window_id,
            since_brake_ms,
            accel_residual_g: reading.motion.accel_residual_g,
            gyro_rate_dps: reading.motion.gyro_rate_dps,
            yaw_deg: wrap_delta_deg(base_yaw, reading.yaw_deg),
        };
        self.count += 1;
    }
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

/// Keeps the IMU readings on for the measurement phases and restores the
/// default fusion mode and stopped state on every exit path.
///
/// The verification drive must own its IMU session so its pre-flight takes the
/// fresh-start path (start, first sample, DMP Settling, drain). [`Self::release`]
/// stops the measurement stream before the drive is submitted; [`Drop`] makes
/// the release idempotent on every other exit path.
struct ReadingsGuard {
    /// Whether the guard still owns the started readings.
    active: bool,
}

impl ReadingsGuard {
    /// Select six-axis fusion and start the IMU readings.
    fn start() -> Self {
        imu::set_dmp_fusion_mode(DmpFusionMode::Axis6);
        imu::start_imu_readings();
        Self { active: true }
    }

    /// Restore the default fusion mode, stop the readings and wait for the IMU
    /// task to acknowledge so the next drive takes its fresh-start path.
    async fn release(&mut self, claim: &Claim) -> Result<(), PhaseError> {
        self.stop();
        let deadline = Instant::now() + Duration::from_millis(IMU_STOP_WAIT_TIMEOUT_MS);
        while imu::IMU_READY.load(core::sync::atomic::Ordering::Relaxed) {
            if Instant::now() >= deadline {
                warn!("Drive tuning: IMU stop not acknowledged before verification drive");
                break;
            }
            if claim.wait_or_stop(IMU_TICK_MS).await {
                return Err(PhaseError::Stopped);
            }
        }
        Ok(())
    }

    /// Restore the default fusion mode and stop the readings, once.
    fn stop(&mut self) {
        if self.active {
            imu::set_dmp_fusion_mode(DEFAULT_FUSION_MODE);
            imu::stop_imu_readings();
            self.active = false;
        }
    }
}

impl Drop for ReadingsGuard {
    /// Restore the default fusion mode and stop the readings.
    fn drop(&mut self) {
        self.stop();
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

    let mut imu_guard = ReadingsGuard::start();
    let outcome = commission(claim, &mut imu_guard, motor_floor, motor_run_id).await;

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
async fn commission(claim: &Claim, imu_guard: &mut ReadingsGuard, motor_floor: u8, motor_run_id: u32) -> ReportOutcome {
    // The Derived Correction Step ladder comes from the loaded motor curve's
    // floor; the rest of the tuning starts from the compiled defaults.
    let ladder = DriveTuning::DEFAULT.with_motor_floor(Some(motor_floor));
    let mut tuning = ladder;
    let mut result = DriveTuningResult::empty();

    // (a) Static rest capture: the quiet lower bound for the stillness
    // thresholds and rest yaw delta.
    claim.phase("Static rest", Some(0)).await;
    let static_still = match capture_rest(claim).await {
        Ok(still) => still,
        Err(error) => return failure(error, result),
    };
    tuning = tuning.with_still_tuning(static_still);
    result = result.with_still_tuning(static_still);
    let mut rest_tolerance_deg = static_still.rest_delta_deg.max(MIN_REST_TOLERANCE_DEG);
    info!(
        "Drive tuning rest: acc={=f32}g gyro={=f32}dps rest_delta={=f32}deg",
        static_still.still_accel_residual_g, static_still.still_gyro_dps, static_still.rest_delta_deg
    );

    // Wake the drivers only once the still capture is complete, so nothing can
    // move while the static thresholds are measured.
    if let Err(error) = wake_drivers(claim).await {
        return failure(error, result);
    }
    motor_driver::send_motor_command(MotorCommand::CoastAll).await;

    // Every moderate-effort brake and step burst's Braked Rest is sampled from
    // its brake command, so the stillness thresholds are covered by real
    // post-motion rest comparable to a drive's landing stop; the heading bursts
    // confirm rest but do not contribute windows. The landing-like forward stop
    // burst is the primary landing input and samples its own window.
    let mut post_rest = PostRestSampler::new();
    let mut landing_post_rest = PostRestSampler::new();

    // (b) Brake/stop bursts.
    claim.phase("Brake burst", Some(20)).await;
    let stop = match measure_brake_stop(claim, ladder, rest_tolerance_deg, &mut post_rest).await {
        Ok(stop) => stop,
        Err(error) => return failure(error, result),
    };
    tuning = tuning.with_stop_tuning(stop);
    result = result.with_stop_tuning(stop);
    info!(
        "Drive tuning stop: default={=f32}ms min={=f32}ms max={=f32}ms",
        stop.default_stop_time_ms, stop.min_stop_time_ms, stop.max_stop_time_ms
    );
    if let Some(still) = match combined_still_tuning(static_still, &post_rest) {
        Ok(still) => still,
        Err(error) => return failure(error, result),
    } {
        tuning = tuning.with_still_tuning(still);
        result = result.with_still_tuning(still);
        rest_tolerance_deg = still.rest_delta_deg.max(MIN_REST_TOLERANCE_DEG);
    }

    // (c) Step/breakaway bursts at the motor-floor-derived effort ladder.
    claim.phase("Step burst", Some(40)).await;
    let onset = match measure_motion_onset(claim, ladder, rest_tolerance_deg, &mut post_rest).await {
        Ok(onset) => onset,
        Err(error) => return failure(error, result),
    };
    tuning = tuning.with_motion_onset_tuning(onset);
    result = result.with_motion_onset_tuning(onset);
    info!(
        "Drive tuning onset: yaw={=f32}deg/ms travel={=f32}rev/ms",
        onset.motion_onset_rate_deg_per_ms, onset.motion_onset_rate_revs_per_ms
    );
    if let Some(still) = match combined_still_tuning(static_still, &post_rest) {
        Ok(still) => still,
        Err(error) => return failure(error, result),
    } {
        tuning = tuning.with_still_tuning(still);
        result = result.with_still_tuning(still);
        rest_tolerance_deg = still.rest_delta_deg.max(MIN_REST_TOLERANCE_DEG);
    }

    // (d) Heading plant bursts at the operating speed and closed-loop gain
    // derivation.
    claim.phase("Heading burst", Some(60)).await;
    let (identification, gains) = match measure_heading_plant(claim, rest_tolerance_deg).await {
        Ok(value) => value,
        Err(error) => return failure(error, result),
    };
    tuning = tuning.with_heading_gain_tuning(gains);
    result = result.with_heading_gain_tuning(gains);
    info!(
        "Drive tuning heading plant gain={=f32} deg/s/unit bias={=f32}deg/s kp={=f32} ki={=f32} kd={=f32}",
        identification.gain,
        identification.bias_deg_per_s,
        gains.straight_imu_kp,
        gains.straight_imu_ki,
        gains.straight_imu_kd
    );

    // (e) Landing-like forward stop burst: roll straight at the Travel
    // Landing's approach end speed (the loaded Motor Calibration Curve floor
    // raised by the stall-safe margin) and brake, so the settle the drive's
    // landing stop faces is measured directly and becomes the primary
    // stillness-threshold input.
    claim.phase("Landing burst", Some(70)).await;
    let landing_speed = approach_end_speed(VERIFY_SPEED, motor_floor);
    if let Err(error) = measure_landing_stop(claim, landing_speed, rest_tolerance_deg, &mut landing_post_rest).await {
        return failure(error, result);
    }

    // The final stillness thresholds are the per-field covering maximum of the
    // static lower bound, the landing-like stop (primary) and the moderate-stop
    // post-motion Braked Rest windows (supplementary).
    let landing_still = match landing_post_motion_still(&landing_post_rest) {
        Ok(Some(still)) => still,
        Ok(None) => return failure(PhaseError::Failed(POST_REST_REASON), result),
        Err(error) => return failure(error, result),
    };
    let moderate_still = match post_motion_still(&post_rest) {
        Ok(Some(still)) => still,
        Ok(None) => return failure(PhaseError::Failed(POST_REST_REASON), result),
        Err(error) => return failure(error, result),
    };
    let post_still = landing_still.covering(moderate_still);
    let still = static_still.covering(post_still);
    tuning = tuning.with_still_tuning(still);
    result = result.with_still_tuning(still);
    info!(
        "Drive tuning rest landing: acc={=f32}g gyro={=f32}dps rest_delta={=f32}deg windows={=u8}",
        landing_still.still_accel_residual_g,
        landing_still.still_gyro_dps,
        landing_still.rest_delta_deg,
        landing_post_rest.settled_window_count()
    );
    info!(
        "Drive tuning rest post-motion: acc={=f32}g gyro={=f32}dps rest_delta={=f32}deg windows={=u8}",
        post_still.still_accel_residual_g,
        post_still.still_gyro_dps,
        post_still.rest_delta_deg,
        post_rest
            .settled_window_count()
            .saturating_add(landing_post_rest.settled_window_count())
    );
    info!(
        "Drive tuning rest applied: acc={=f32}g gyro={=f32}dps rest_delta={=f32}deg",
        still.still_accel_residual_g, still.still_gyro_dps, still.rest_delta_deg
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

    // (f) Forward-then-reverse verification run with the candidate tuning
    // applied temporarily. The candidate override stays applied while the
    // procedure releases its IMU stream; the drive owns the IMU session for the
    // run.
    claim.phase("Verify", Some(85)).await;
    calibration::set_drive_tuning_override(Some(record.tuning())).await;
    if let Err(error) = run_verification_drive(claim, imu_guard).await {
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
        let now_ms = Instant::now().as_millis();
        let readings = imu::get_latest_readings().await.fresh(READING_STALE_MS);
        if let Some(reading) = rest_reading(&readings, now_ms)
            && last_orientation_ms != Some(reading.at_ms)
        {
            last_orientation_ms = Some(reading.at_ms);
            samples[count] = RestCaptureSample {
                accel_residual_g: reading.motion.accel_residual_g,
                gyro_rate_dps: reading.motion.gyro_rate_dps,
                yaw_deg: reading.yaw_deg,
            };
            count += 1;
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

// ── Post-motion Braked Rest sampling ─────────────────────────────────────────

/// Map fresh IMU readings into the same gravity-referenced body-motion signal
/// the drive's Braked Rest uses, plus the wrapped DMP yaw.
fn rest_reading(readings: &imu::ImuReadings, now_ms: u64) -> Option<RestReading> {
    let orientation = readings.orientation?;
    let sample = map_body_motion(readings)?;
    let motion = BodyMotion::from_observation(&Observation {
        now_ms,
        encoder: None,
        yaw: None,
        body_motion: Some(sample),
    })?;
    Some(RestReading {
        at_ms: orientation.at_ms,
        yaw_deg: wrap_yaw_deg(orientation.value.yaw),
        motion,
    })
}

/// Wait for yaw rest, optionally sampling a post-motion window from the brake
/// command.
///
/// The call starts at the brake command and, when `post_rest` is supplied,
/// samples the same gravity-referenced body-motion signal the drive's Braked
/// Rest check reads every [`POST_REST_SAMPLE_INTERVAL_MS`] for
/// [`POST_REST_WINDOW_MS`], while running the yaw-rest hold in the same loop.
/// Each sample carries its time since the brake and yaw relative to the window's
/// first sample; the pure derivation ignores the braking transient and derives
/// the thresholds from the settled portion. Sampling runs alongside the hold, so
/// the procedure spends at most the 500 ms window per burst from the brake. A
/// missing packet only shortens the window; it never fabricates a sample.
/// Moderate-effort bursts pass the sampler; the heading plant bursts pass
/// `None` because their 80 % settle is not comparable to a landing stop.
async fn brake_to_rest_with_post_motion(
    claim: &Claim,
    rest_tolerance_deg: f32,
    timeout_ms: u64,
    timeout_reason: &'static str,
    mut post_rest: Option<&mut PostRestSampler>,
) -> Result<f32, PhaseError> {
    let brake_ms = Instant::now().as_millis();
    let window_id = post_rest.as_deref_mut().map(PostRestSampler::begin_window);
    let sampling = post_rest.is_some();
    let rest_threshold_deg = rest_tolerance_deg * REST_TOLERANCE_FRACTION;
    let mut last_yaw_ms: Option<u64> = None;
    let mut hold_window: Option<(u64, f32)> = None;
    let mut rest_yaw: Option<f32> = None;
    let mut next_sample_ms = brake_ms.saturating_add(POST_REST_SAMPLE_INTERVAL_MS);
    let window_end_ms = brake_ms.saturating_add(POST_REST_WINDOW_MS);
    let mut last_sample_orientation_ms: Option<u64> = None;
    let mut window_base_yaw: Option<f32> = None;
    loop {
        wait_or_fail(claim, IMU_TICK_MS).await?;
        let now_ms = Instant::now().as_millis();
        let readings = imu::get_latest_readings().await.fresh(READING_STALE_MS);
        if rest_yaw.is_none()
            && let Some(tick) = yaw_tick(&readings, last_yaw_ms)
        {
            last_yaw_ms = Some(tick.at_ms);
            match hold_window {
                Some((start_ms, start_yaw)) => {
                    if tick.at_ms.saturating_sub(start_ms) >= REST_HOLD_MS {
                        if wrap_delta_deg(start_yaw, tick.yaw_deg).abs() <= rest_threshold_deg {
                            rest_yaw = Some(tick.yaw_deg);
                        } else {
                            hold_window = Some((tick.at_ms, tick.yaw_deg));
                        }
                    }
                }
                None => hold_window = Some((tick.at_ms, tick.yaw_deg)),
            }
        }
        if sampling && now_ms >= next_sample_ms && now_ms <= window_end_ms {
            if let Some(reading) = rest_reading(&readings, now_ms)
                && last_sample_orientation_ms != Some(reading.at_ms)
            {
                last_sample_orientation_ms = Some(reading.at_ms);
                let base_yaw = *window_base_yaw.get_or_insert(reading.yaw_deg);
                if let (Some(sampler), Some(id)) = (post_rest.as_deref_mut(), window_id) {
                    sampler.push(id, now_ms.saturating_sub(brake_ms), reading, base_yaw);
                }
            }
            next_sample_ms = now_ms.saturating_add(POST_REST_SAMPLE_INTERVAL_MS);
        }
        if let Some(yaw) = rest_yaw
            && now_ms >= window_end_ms
        {
            return Ok(yaw);
        }
        if now_ms.saturating_sub(brake_ms) >= timeout_ms {
            return Err(PhaseError::Failed(timeout_reason));
        }
    }
}

/// Derive the landing-like forward stop's stillness tuning, once enough settled
/// samples exist.
fn landing_post_motion_still(sampler: &PostRestSampler) -> Result<Option<StillTuning>, PhaseError> {
    if sampler.count < MIN_REST_CAPTURE_SAMPLES {
        return Ok(None);
    }
    match derive_landing_stop_still_tuning(&sampler.samples[..sampler.count]) {
        Ok(still) => Ok(Some(still)),
        Err(DerivationError::InsufficientSamples { .. }) => Ok(None),
        Err(error) => Err(PhaseError::Failed(error.label())),
    }
}

/// Derive the post-motion stillness tuning from the post-brake windows, once
/// enough settled samples exist.
fn post_motion_still(sampler: &PostRestSampler) -> Result<Option<StillTuning>, PhaseError> {
    if sampler.count < MIN_REST_CAPTURE_SAMPLES {
        return Ok(None);
    }
    match derive_post_motion_still_tuning(&sampler.samples[..sampler.count]) {
        Ok(still) => Ok(Some(still)),
        Err(DerivationError::InsufficientSamples { .. }) => Ok(None),
        Err(error) => Err(PhaseError::Failed(error.label())),
    }
}

/// The per-field covering combination of the static lower bound and the
/// post-motion samples collected so far, when enough exist.
fn combined_still_tuning(
    static_still: StillTuning,
    sampler: &PostRestSampler,
) -> Result<Option<StillTuning>, PhaseError> {
    let Some(post_still) = post_motion_still(sampler)? else {
        return Ok(None);
    };
    Ok(Some(static_still.covering(post_still)))
}

// ── Landing-like forward stop burst ───────────────────────────────────────────

/// Roll straight at the approach end speed for a bounded time, brake and sample
/// the post-motion window.
///
/// The tracks run together (`TRIMMED`) at `speed` for
/// [`LANDING_BURST_DURATION_MS`], checking the Stop latch, floor-drop and rail
/// freshness every tick, then brake and run the same yaw-rest hold and
/// post-motion window as the brake and step bursts. The outer call always brakes
/// on exit, including Stop or a safety failure during the roll.
async fn measure_landing_stop(
    claim: &Claim,
    speed: u8,
    rest_tolerance_deg: f32,
    post_rest: &mut PostRestSampler,
) -> Result<(), PhaseError> {
    let speed = speed.min(100);
    let signed = i8::try_from(speed).unwrap_or(100);
    info!(
        "Drive tuning landing: speed={=u8}% duration={=u64}ms",
        speed, LANDING_BURST_DURATION_MS
    );
    motor_driver::send_motor_command(MotorCommand::SetTracks {
        left_speed: signed,
        right_speed: signed,
        policy: TrackPolicy::TRIMMED,
    })
    .await;
    let result = landing_burst_inner(claim, rest_tolerance_deg, post_rest).await;
    motor_driver::send_motor_command(MotorCommand::BrakeAll).await;
    result
}

/// Hold the straight roll for the bounded burst duration, then brake and wait
/// for Braked Rest while sampling the post-motion window.
async fn landing_burst_inner(
    claim: &Claim,
    rest_tolerance_deg: f32,
    post_rest: &mut PostRestSampler,
) -> Result<(), PhaseError> {
    let started_ms = Instant::now().as_millis();
    while Instant::now().as_millis().saturating_sub(started_ms) < LANDING_BURST_DURATION_MS {
        wait_or_fail(claim, IMU_TICK_MS).await?;
    }
    motor_driver::send_motor_command(MotorCommand::BrakeAll).await;
    let _rest_yaw = brake_to_rest_with_post_motion(
        claim,
        rest_tolerance_deg,
        BRAKE_REST_TIMEOUT_MS,
        BRAKE_REST_REASON,
        Some(post_rest),
    )
    .await?;
    Ok(())
}

// ── Brake/stop bursts ────────────────────────────────────────────────────────

/// Measure the brake/stop tuning from bounded in-place rotation bursts.
///
/// A burst that produces no measurable rotation is retried once at the derived
/// ladder's top effort before failing with [`BRAKE_NO_MOTION_REASON`]. Every
/// attempt logs its measured rate (and, when it moved, its rest delta and stop
/// time).
async fn measure_brake_stop(
    claim: &Claim,
    ladder: DriveTuning,
    rest_tolerance_deg: f32,
    post_rest: &mut PostRestSampler,
) -> Result<StopTuning, PhaseError> {
    let mut samples = [BrakeStopSample {
        brake_rate_deg_per_ms: 0.0,
        rest_delta_deg: 0.0,
        stop_time_ms: 0.0,
    }; BRAKE_BURST_COUNT];
    for sample in &mut samples {
        let mut attempt = 0_u8;
        let mut accepted: Option<BrakeStopSample> = None;
        while attempt < BRAKE_BURST_MAX_ATTEMPTS {
            let effort = if attempt == 0 {
                ladder.step_speed_start
            } else {
                ladder.step_speed_max
            };
            match brake_burst(claim, effort, rest_tolerance_deg, post_rest).await? {
                BrakeBurstOutcome::Sample(reading) => {
                    info!(
                        "Drive tuning brake: rate={=f32}deg/ms rest={=f32}deg stop={=f32}ms",
                        reading.brake_rate_deg_per_ms, reading.rest_delta_deg, reading.stop_time_ms
                    );
                    accepted = Some(reading);
                    break;
                }
                BrakeBurstOutcome::NoMotion { brake_rate_deg_per_ms } => {
                    info!(
                        "Drive tuning brake: rate={=f32}deg/ms moved=false",
                        brake_rate_deg_per_ms
                    );
                    attempt += 1;
                    if attempt < BRAKE_BURST_MAX_ATTEMPTS {
                        info!("Drive tuning brake: retry at {=u8}%", ladder.step_speed_max);
                        wait_or_fail(claim, INTER_BURST_REST_MS).await?;
                    }
                }
            }
        }
        let Some(reading) = accepted else {
            return Err(PhaseError::Failed(BRAKE_NO_MOTION_REASON));
        };
        *sample = reading;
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
async fn brake_burst(
    claim: &Claim,
    effort: u8,
    rest_tolerance_deg: f32,
    post_rest: &mut PostRestSampler,
) -> Result<BrakeBurstOutcome, PhaseError> {
    let speed = i8::try_from(effort.min(100)).unwrap_or(100);
    motor_driver::send_motor_command(MotorCommand::SetTracks {
        left_speed: speed,
        right_speed: -speed,
        policy: TrackPolicy::TRIMMED,
    })
    .await;
    let result = brake_burst_inner(claim, rest_tolerance_deg, post_rest).await;
    motor_driver::send_motor_command(MotorCommand::BrakeAll).await;
    result
}

/// Measure the steady yaw rate before the brake and the rest delta after it.
#[allow(clippy::cast_precision_loss)]
async fn brake_burst_inner(
    claim: &Claim,
    rest_tolerance_deg: f32,
    post_rest: &mut PostRestSampler,
) -> Result<BrakeBurstOutcome, PhaseError> {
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
    let rotation_deg = wrap_delta_deg(start.yaw_deg, end.yaw_deg);
    let brake_rate_deg_per_ms = rotation_deg / elapsed_ms as f32;
    if rotation_deg.abs() < BRAKE_BURST_MIN_ROTATION_DEG {
        return Ok(BrakeBurstOutcome::NoMotion { brake_rate_deg_per_ms });
    }
    let yaw_at_brake = end.yaw_deg;

    motor_driver::send_motor_command(MotorCommand::BrakeAll).await;
    let yaw_at_rest = brake_to_rest_with_post_motion(
        claim,
        rest_tolerance_deg,
        BRAKE_REST_TIMEOUT_MS,
        BRAKE_REST_REASON,
        Some(post_rest),
    )
    .await?;
    let rest_delta_deg = wrap_delta_deg(yaw_at_brake, yaw_at_rest);
    let stop_time_ms = rest_delta_deg / brake_rate_deg_per_ms;
    Ok(BrakeBurstOutcome::Sample(BrakeStopSample {
        brake_rate_deg_per_ms,
        rest_delta_deg,
        stop_time_ms,
    }))
}

// ── Step/breakaway bursts ────────────────────────────────────────────────────

/// Measure the motion-onset tuning from bounded correction-style step bursts.
async fn measure_motion_onset(
    claim: &Claim,
    ladder: DriveTuning,
    rest_tolerance_deg: f32,
    post_rest: &mut PostRestSampler,
) -> Result<MotionOnsetTuning, PhaseError> {
    let mut samples = [StepBurstSample {
        effort_percent: 0,
        onset_delay_ms: 0.0,
        onset_rate_deg_per_ms: 0.0,
        rest_delta_deg: 0.0,
    }; STEP_BURST_COUNT];
    for sample in &mut samples {
        *sample = match step_burst(claim, ladder.step_speed_start, rest_tolerance_deg, post_rest).await {
            Ok(sample) => sample,
            Err(PhaseError::Stopped) => return Err(PhaseError::Stopped),
            Err(PhaseError::Failed(_)) if ladder.step_speed_max != ladder.step_speed_start => {
                // Give the derived ladder's top effort one bounded chance before
                // failing the phase.
                step_burst(claim, ladder.step_speed_max, rest_tolerance_deg, post_rest).await?
            }
            Err(error) => return Err(error),
        };
        info!(
            "Drive tuning step: effort={=u8}% onset_delay={=f32}ms onset={=f32}deg/ms rest_delta={=f32}deg",
            sample.effort_percent, sample.onset_delay_ms, sample.onset_rate_deg_per_ms, sample.rest_delta_deg
        );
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
async fn step_burst(
    claim: &Claim,
    effort: u8,
    rest_tolerance_deg: f32,
    post_rest: &mut PostRestSampler,
) -> Result<StepBurstSample, PhaseError> {
    let speed = i8::try_from(effort.min(100)).unwrap_or(100);
    motor_driver::send_motor_command(MotorCommand::SetTracks {
        left_speed: speed,
        right_speed: -speed,
        policy: TrackPolicy::CORRECTION_STEP,
    })
    .await;
    let result = step_burst_inner(claim, effort, rest_tolerance_deg, post_rest).await;
    motor_driver::send_motor_command(MotorCommand::BrakeAll).await;
    result
}

/// Measure motion onset, onset rate and rest delta for one step burst.
#[allow(clippy::cast_precision_loss)]
async fn step_burst_inner(
    claim: &Claim,
    effort: u8,
    rest_tolerance_deg: f32,
    post_rest: &mut PostRestSampler,
) -> Result<StepBurstSample, PhaseError> {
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
    let yaw_at_rest = brake_to_rest_with_post_motion(
        claim,
        rest_tolerance_deg,
        BRAKE_REST_TIMEOUT_MS,
        BRAKE_REST_REASON,
        Some(post_rest),
    )
    .await?;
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
async fn measure_heading_plant(
    claim: &Claim,
    rest_tolerance_deg: f32,
) -> Result<(HeadingPlantIdentification, HeadingGainTuning), PhaseError> {
    let mut samples = [HeadingPlantSample {
        differential_command: 0.0,
        yaw_rate_deg_per_s: 0.0,
    }; HEADING_BURST_COUNT];
    let signs: [i8; HEADING_BURST_COUNT] = [1, -1];
    for (index, sign) in signs.into_iter().enumerate() {
        let command = HEADING_DIFFERENTIAL.saturating_mul(sign);
        samples[index] = heading_burst(claim, command, rest_tolerance_deg).await?;
        info!(
            "Drive tuning heading: diff={=f32} yaw_rate={=f32}deg/s",
            samples[index].differential_command, samples[index].yaw_rate_deg_per_s
        );
        if claim.wait_or_stop(INTER_BURST_REST_MS).await {
            return Err(PhaseError::Stopped);
        }
        if let Some(reason) = safety_violation() {
            return Err(PhaseError::Failed(reason));
        }
    }

    let identification = identify_heading_plant(&samples).map_err(|error| PhaseError::Failed(error.label()))?;
    let gains = heading_gains_for_plant(identification.gain).map_err(|error| PhaseError::Failed(error.label()))?;
    verify_heading_gains(gains, identification.gain).map_err(|error| PhaseError::Failed(error.label()))?;
    Ok((identification, gains))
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
    let _rest_yaw = brake_to_rest_with_post_motion(
        claim,
        rest_tolerance_deg,
        BRAKE_REST_TIMEOUT_MS,
        BRAKE_REST_REASON,
        None,
    )
    .await?;
    Ok(HeadingPlantSample {
        differential_command: f32::from(differential),
        yaw_rate_deg_per_s,
    })
}

// ── Verification drive ───────────────────────────────────────────────────────

/// Drive the forward-then-reverse verification legs under the candidate tuning
/// and require both to complete successfully.
///
/// Releases the procedure's IMU readings before submitting the two-leg drive
/// queue, so each leg's drive pre-flight takes the normal fresh-start path:
/// start, first sample, DMP Settling and queue drain. The legs run at the
/// operating speed through the same candidate tuning override; the first leg's
/// successful distance teardown stops its IMU stream before the reverse leg
/// starts, and the drive teardown waits for the stop acknowledgement so the
/// second leg also starts fresh. Any failure aborts the queue and fails the
/// verification.
async fn run_verification_drive(claim: &Claim, imu_guard: &mut ReadingsGuard) -> Result<(), PhaseError> {
    if claim.is_stop_requested() {
        return Err(PhaseError::Stopped);
    }
    if let Some(reason) = safety_violation() {
        return Err(PhaseError::Failed(reason));
    }

    imu_guard.release(claim).await?;

    let mut queue = DriveQueueBuilder::new();
    for direction in [DriveDirection::Forward, DriveDirection::Reverse] {
        queue
            .push_abort_on_fail(DriveCommand::Drive(DriveAction::DriveDistance {
                kind: DriveDistanceKind::Straight {
                    distance_cm: VERIFY_DISTANCE_CM,
                },
                direction,
                speed: VERIFY_SPEED,
                calibration: DriveCalibrationPath::Trimmed,
            }))
            .map_err(|error| PhaseError::Failed(error.label()))?;
    }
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

/// Return the next fresh yaw sample newer than `last_ms`, or `None` when the
/// snapshot holds no newer reading.
async fn next_fresh_yaw(last_ms: Option<u64>) -> Option<YawTick> {
    let readings = imu::get_latest_readings().await.fresh(READING_STALE_MS);
    yaw_tick(&readings, last_ms)
}

/// Extract the snapshot's yaw tick when it is newer than `last_ms`.
fn yaw_tick(readings: &imu::ImuReadings, last_ms: Option<u64>) -> Option<YawTick> {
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
///
/// Only a rail sample no older than [`RAIL_SAMPLE_MAX_AGE_MS`] is trusted, so a
/// pre-burst sample cannot hide a sag measured during the run.
fn safety_violation() -> Option<&'static str> {
    if perception::is_floor_drop_detected() {
        return Some(FLOOR_DROP_REASON);
    }
    let now_ms = Instant::now().as_millis();
    if let Some((volts, sampled_at)) = power::try_get_rail_sample()
        && now_ms.saturating_sub(sampled_at.as_millis()) <= RAIL_SAMPLE_MAX_AGE_MS
        && volts < TARGET_MOTOR_VOLTAGE
    {
        return Some(LOW_RAIL_REASON);
    }
    None
}

/// Wake the motor drivers from standby before the first motor command.
async fn wake_drivers(claim: &Claim) -> Result<(), PhaseError> {
    if motor_driver::wake_drivers_if_standby().await {
        wait_or_fail(claim, motor_driver::DRIVER_WAKE_MS).await?;
    }
    Ok(())
}

/// Coast both tracks and return the drivers to standby.
async fn release_idle() {
    motor_driver::release_drivers_idle().await;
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
