//! Permanent feature-gated hardware-in-the-loop yaw-step bench harness.
//!
//! Compiled only with the non-default `bench_yaw_step` feature, so the default
//! firmware compiles no harness code, timers, tasks or new logs. It boots
//! straight into a bounded scripted routine and logs machine-readable
//! `bench-yaw:` lines under the benchmark log gate (the feature itself). It is a
//! characterisation instrument, not a controller accuracy gate: no `PASS`/`FAIL`
//! verdict is produced and no UI Procedure, panel screen or Result Report is
//! added.
//!
//! The routine drives the production motor paths:
//!
//! - [`MotorCommand::SetTracks`] with [`TrackPolicy::CORRECTION_STEP`] for short
//!   breakaway and rest-displacement measurements from rest;
//! - [`MotorCommand::SetTracks`] with [`TrackPolicy::RAW`] for the steady-state
//!   yaw-rate sweep across several commanded duties in both in-place rotation
//!   directions;
//! - scripted [`MotorCommand::BrakeAll`] (**Short Brake**) and
//!   [`MotorCommand::CoastAll`] (**Coast**) stops for the stop comparison.
//!
//! It waits for the saved calibration load, a motor-rail sample and the IMU DMP
//! stream (including the same filter stabilisation wait as the drive preflight),
//! starts the encoder sampler at the bench cadence, logs build identity, run
//! metadata, schedule, raw per-sample yaw/encoder data and per-point summaries,
//! then brakes, stops the sampler and IMU stream, logs completion and holds.
//!
//! The pure schedule and aggregation live in [`drive_core::yaw_bench`] so they
//! are host-tested; this module owns the hardware orchestration. The routine
//! runs outside a Procedure and its Floor-Drop Gate, like the other bench
//! phases: keep the rangefinders covered and the floor-drop gate clear as
//! described in `docs/agents/motor-bench.md`.

use core::sync::atomic::Ordering;

use defmt::info;
use drive_core::{
    RotationDirection, YawSample,
    yaw_bench::{
        MotionOnsetTracker, REST_DELTA_DEG, REST_HOLD_MS, REST_TIMEOUT_MS, SAMPLE_INTERVAL_MS, STEP_DURATION_MS,
        STEP_DUTY, STEP_ONSET_DEG, STEP_REPEATS, STOP_DELTA_DEG, STOP_DUTY, STOP_HOLD_MS, STOP_TIMEOUT_MS,
        SWEEP_POINT_COUNT, SWEEP_POINTS, SWEEP_SPINUP_MS, SWEEP_WINDOW_MS, SteadyStateTracker, StopMode, StopTracker,
        direction_label, rotation_tracks, yaw_delta_deg,
    },
};
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer};

use crate::{
    build_identity,
    system::state::{calibration, power},
    task::{
        drive::{clear_encoder_measurement, get_latest_encoder_measurement},
        motor_driver::{self, MotorCommand, TrackPolicy, voltage_compensation},
        sensors::{
            encoders::{self, EncoderCommand, EncoderMeasurement},
            imu::{self, DEFAULT_FUSION_MODE, IMU_READY},
        },
    },
};

// ── Timing constants ──────────────────────────────────────────────────────────

/// Time to wait for the boot calibration load before aborting, in milliseconds.
const CALIBRATION_WAIT_MS: u64 = 10_000;

/// Delay after calibration before the first motor command, in milliseconds.
const BOOT_DELAY_MS: u64 = 3_000;

/// Time to wait for a motor-rail sample before aborting, in milliseconds.
const RAIL_WAIT_MS: u64 = 5_000;

/// Time to wait for the IMU DMP stream before aborting, in milliseconds.
const IMU_WAIT_MS: u64 = 2_000;

/// DMP filter stabilisation wait after the first sample, in milliseconds.
const IMU_STABILISE_MS: u64 = 150;

/// Bounded wait for the IMU stop acknowledgement, in milliseconds.
const IMU_STOP_WAIT_MS: u64 = 500;

/// Poll interval for readiness waits, in milliseconds.
const READY_POLL_MS: u64 = 50;

/// Minimum yaw-rate magnitude logged as rolling for a sweep point, in degrees
/// per second.
const ROLLING_RATE_MIN_DEG_PER_S: f32 = 1.0;

/// Brief delay after enabling the drivers before the sampler starts, in
/// milliseconds.
const DRIVER_ENABLE_DELAY_MS: u64 = 10;

/// Delay around the sampler stop, reset and start, in milliseconds.
const SAMPLER_DELAY_MS: u64 = 100;

// ── Runtime data ──────────────────────────────────────────────────────────────

/// Runtime conditions captured after readiness for the metadata line.
struct RunContext {
    /// The motor-rail voltage read before motion, in volts.
    rail_v: f32,
    /// The voltage-compensation factor the driver derives at `rail_v`.
    vcomp: f32,
    /// The monotonic id of the applied Motor Calibration record, or `0`.
    motor_run_id: u32,
}

/// One bench sampling instant with the latest yaw and encoder snapshots.
#[derive(Clone, Copy)]
struct BenchSample {
    /// Bench clock uptime when the sample was read, in milliseconds.
    now_ms: u64,
    /// The newest finite IMU yaw reading, if any.
    yaw: Option<YawSample>,
    /// The newest encoder measurement, if any.
    encoder: Option<EncoderMeasurement>,
}

// ── Spawn and task ────────────────────────────────────────────────────────────

/// Spawn the yaw-step bench task.
#[allow(clippy::unwrap_used)]
pub fn init(spawner: Spawner) {
    spawner.spawn(bench_yaw_step_task().unwrap());
}

/// Wait for readiness, run the scripted routine, stop safely and hold.
#[embassy_executor::task]
async fn bench_yaw_step_task() {
    let started_ms = now_ms();
    match prepare().await {
        Ok(context) => {
            log_metadata(&context, started_ms);
            log_schedule();
            run_bench().await;
            info!(
                "bench-yaw: complete status=ok elapsed_ms={=u64} sweep_points={=usize} step_repeats={=u8} stop_modes={=usize}",
                now_ms().saturating_sub(started_ms),
                SWEEP_POINT_COUNT,
                STEP_REPEATS,
                StopMode::ALL.len()
            );
        }
        Err(reason) => {
            info!(
                "bench-yaw: complete status=aborted reason={=str} elapsed_ms={=u64}",
                reason,
                now_ms().saturating_sub(started_ms)
            );
        }
    }
    finish_motion().await;
    hold().await;
}

// ── Readiness and setup ───────────────────────────────────────────────────────

/// Wait for the boot calibration load, rail sample, IMU stream and sampler.
async fn prepare() -> Result<RunContext, &'static str> {
    wait_for_calibration().await?;
    Timer::after(Duration::from_millis(BOOT_DELAY_MS)).await;
    let (rail_v, _) = wait_for_rail().await?;
    let vcomp = voltage_compensation(rail_v);
    let motor_run_id = calibration::get_motor_run_id().await;
    wait_for_imu().await?;
    start_sampling().await;
    Ok(RunContext {
        rail_v,
        vcomp,
        motor_run_id,
    })
}

/// Wait until the boot flow has loaded every calibration leaf.
async fn wait_for_calibration() -> Result<(), &'static str> {
    let deadline = now_ms().saturating_add(CALIBRATION_WAIT_MS);
    loop {
        if calibration::is_initialized().await {
            return Ok(());
        }
        if now_ms() >= deadline {
            return Err("calibration_not_ready");
        }
        Timer::after(Duration::from_millis(READY_POLL_MS)).await;
    }
}

/// Wait for the first motor-rail sample from the battery monitor.
async fn wait_for_rail() -> Result<(f32, Instant), &'static str> {
    let deadline = now_ms().saturating_add(RAIL_WAIT_MS);
    loop {
        if let Some(sample) = power::try_get_rail_sample() {
            return Ok(sample);
        }
        if now_ms() >= deadline {
            return Err("rail_unavailable");
        }
        Timer::after(Duration::from_millis(READY_POLL_MS)).await;
    }
}

/// Start the DMP stream and wait for its first sample plus filter settling.
async fn wait_for_imu() -> Result<(), &'static str> {
    imu::set_dmp_fusion_mode(DEFAULT_FUSION_MODE);
    imu::start_imu_readings();

    let deadline = now_ms().saturating_add(IMU_WAIT_MS);
    loop {
        if IMU_READY.load(Ordering::Relaxed) {
            let readings = imu::get_latest_readings().await;
            if readings.orientation.is_some() {
                break;
            }
        }
        if now_ms() >= deadline {
            imu::stop_imu_readings();
            return Err("imu_not_ready");
        }
        Timer::after(Duration::from_millis(READY_POLL_MS)).await;
    }

    // Same DMP filter stabilisation wait as the drive motion preflight.
    Timer::after(Duration::from_millis(IMU_STABILISE_MS)).await;
    Ok(())
}

/// Enable the drivers, clear the encoder counters and start high-rate sampling.
async fn start_sampling() {
    motor_driver::send_motor_command(MotorCommand::SetAllDriversEnable { enabled: true }).await;
    Timer::after(Duration::from_millis(DRIVER_ENABLE_DELAY_MS)).await;

    encoders::send_command(EncoderCommand::Stop).await;
    Timer::after(Duration::from_millis(SAMPLER_DELAY_MS)).await;
    encoders::send_command(EncoderCommand::Reset).await;
    Timer::after(Duration::from_millis(SAMPLER_DELAY_MS)).await;
    clear_encoder_measurement().await;
    encoders::send_command(EncoderCommand::Start {
        interval_ms: SAMPLE_INTERVAL_MS,
    })
    .await;
    Timer::after(Duration::from_millis(SAMPLER_DELAY_MS)).await;
}

/// Stop both tracks, stop the sampler and stop the IMU stream.
async fn finish_motion() {
    motor_driver::send_motor_command(MotorCommand::BrakeAll).await;
    encoders::send_command(EncoderCommand::Stop).await;
    imu::stop_imu_readings();

    let deadline = now_ms().saturating_add(IMU_STOP_WAIT_MS);
    while IMU_READY.load(Ordering::Relaxed) && now_ms() < deadline {
        Timer::after(Duration::from_millis(10)).await;
    }
}

/// Hold forever so the finished bench boot keeps its final log.
async fn hold() -> ! {
    loop {
        Timer::after(Duration::from_secs(3_600)).await;
    }
}

// ── Metadata and schedule logging ─────────────────────────────────────────────

/// Log build identity and run metadata with the `bench-yaw:` prefix.
fn log_metadata(context: &RunContext, started_ms: u64) {
    info!(
        "bench-yaw: meta run_id={=u32} feature=bench_yaw_step version={=str} commit={=str} dirty={=bool} build_unix={=u32} started_ms={=u64} uptime_ms={=u64} sample_ms={=u64} rail_v={=f32} vcomp={=f32} motor_run_id={=u32} sweep_points={=usize}",
        build_identity::BUILD_UNIX,
        build_identity::VERSION,
        build_identity::COMMIT_SHORT,
        build_identity::dirty(),
        build_identity::BUILD_UNIX,
        started_ms,
        now_ms(),
        SAMPLE_INTERVAL_MS,
        context.rail_v,
        context.vcomp,
        context.motor_run_id,
        SWEEP_POINT_COUNT,
    );
}

/// Log every scripted sweep, step and stop schedule point.
fn log_schedule() {
    for (index, point) in SWEEP_POINTS.iter().enumerate() {
        info!(
            "bench-yaw: schedule index={=usize} kind=steady dir={=str} duty={=u8} spinup_ms={=u64} window_ms={=u64}",
            index,
            direction_label(point.direction),
            point.duty,
            SWEEP_SPINUP_MS,
            SWEEP_WINDOW_MS
        );
    }
    for direction in [RotationDirection::Clockwise, RotationDirection::CounterClockwise] {
        let label = direction_label(direction);
        info!(
            "bench-yaw: schedule kind=step dir={=str} duty={=u8} duration_ms={=u64} repeats={=u8} onset_deg={=f32}",
            label, STEP_DUTY, STEP_DURATION_MS, STEP_REPEATS, STEP_ONSET_DEG
        );
        for mode in StopMode::ALL {
            info!(
                "bench-yaw: schedule kind=stop dir={=str} duty={=u8} mode={=str} spinup_ms={=u64} window_ms={=u64}",
                label,
                STOP_DUTY,
                mode.label(),
                SWEEP_SPINUP_MS,
                SWEEP_WINDOW_MS
            );
        }
    }
}

// ── Scripted routine ──────────────────────────────────────────────────────────

/// Run the steady sweep, short-step and stop-comparison sections in order.
async fn run_bench() {
    run_steady_sweep().await;
    run_short_steps().await;
    run_stop_comparison().await;
}

/// Sweep every scripted duty in both directions and log steady-state rates.
async fn run_steady_sweep() {
    for point in SWEEP_POINTS {
        let direction = direction_label(point.direction);
        let _ = brake_to_rest("pre_sweep", direction, point.duty, 0).await;

        let (left, right) = rotation_tracks(point.direction, point.duty);
        motor_driver::send_motor_command(MotorCommand::SetTracks {
            left_speed: left,
            right_speed: right,
            policy: TrackPolicy::RAW,
        })
        .await;

        sample_window("spinup", direction, point.duty, 0, SWEEP_SPINUP_MS, |_| {}).await;

        let mut rate_tracker = SteadyStateTracker::new();
        let mut first_encoder: Option<(u16, u16)> = None;
        let mut last_encoder: Option<(u16, u16)> = None;
        sample_window("steady", direction, point.duty, 0, SWEEP_WINDOW_MS, |sample| {
            if let Some(yaw) = sample.yaw {
                rate_tracker.observe(yaw);
            }
            if let Some(encoder) = sample.encoder {
                if first_encoder.is_none() {
                    first_encoder = Some((encoder.left, encoder.right));
                }
                last_encoder = Some((encoder.left, encoder.right));
            }
        })
        .await;

        motor_driver::send_motor_command(MotorCommand::BrakeAll).await;
        log_steady_point(direction, point.duty, &rate_tracker, first_encoder, last_encoder);
    }
}

/// Log one steady-state sweep point summary.
fn log_steady_point(
    direction: &'static str,
    duty: u8,
    tracker: &SteadyStateTracker,
    first_encoder: Option<(u16, u16)>,
    last_encoder: Option<(u16, u16)>,
) {
    let rate = tracker.finish();
    let (valid, first_yaw, last_yaw, elapsed_ms, samples, rate_deg_per_s) = rate.map_or_else(
        || (false, 0.0, 0.0, 0, tracker.samples(), 0.0),
        |rate| {
            (
                true,
                rate.first_yaw_deg,
                rate.last_yaw_deg,
                rate.elapsed_ms,
                rate.samples,
                rate.rate_deg_per_s,
            )
        },
    );
    let rolling = valid && rate_deg_per_s.abs() >= ROLLING_RATE_MIN_DEG_PER_S;
    let (encoder_ok, left_delta, right_delta) = match (first_encoder, last_encoder) {
        (Some((first_left, first_right)), Some((last_left, last_right))) => (
            true,
            last_left.wrapping_sub(first_left),
            last_right.wrapping_sub(first_right),
        ),
        _ => (false, 0, 0),
    };
    info!(
        "bench-yaw: steady dir={=str} duty={=u8} rate_dps={=f32} rolling={=bool} valid={=bool} yaw_start={=f32} yaw_end={=f32} elapsed_ms={=u64} samples={=u16} enc_ok={=bool} left_delta={=u16} right_delta={=u16}",
        direction,
        duty,
        rate_deg_per_s,
        rolling,
        valid,
        first_yaw,
        last_yaw,
        elapsed_ms,
        samples,
        encoder_ok,
        left_delta,
        right_delta
    );
}

/// Repeat the short guard-bypassing Correction Step from rest in both
/// directions.
async fn run_short_steps() {
    for direction in [RotationDirection::Clockwise, RotationDirection::CounterClockwise] {
        let direction_name = direction_label(direction);
        for rep in 1..=STEP_REPEATS {
            let (start_yaw, pre_rest_ok) = brake_to_rest("step_pre", direction_name, STEP_DUTY, rep).await;
            let Some(start_yaw) = start_yaw else {
                info!(
                    "bench-yaw: step dir={=str} duty={=u8} rep={=u8} moved=false rest_ok=false pre_rest_ok={=bool} reason=no_rest",
                    direction_name, STEP_DUTY, rep, pre_rest_ok
                );
                continue;
            };

            let start_encoder = get_latest_encoder_measurement().await;
            let (left, right) = rotation_tracks(direction, STEP_DUTY);
            motor_driver::send_motor_command(MotorCommand::SetTracks {
                left_speed: left,
                right_speed: right,
                policy: TrackPolicy::CORRECTION_STEP,
            })
            .await;
            let command_ms = now_ms();
            let mut onset = MotionOnsetTracker::new(command_ms, start_yaw, STEP_ONSET_DEG);
            sample_window("step_run", direction_name, STEP_DUTY, rep, STEP_DURATION_MS, |sample| {
                if let Some(yaw) = sample.yaw {
                    onset.observe(yaw);
                }
            })
            .await;

            motor_driver::send_motor_command(MotorCommand::BrakeAll).await;
            let brake_ms = now_ms();
            let (rest_yaw, rest_ok) = observe_rest("step_rest", direction_name, STEP_DUTY, rep, brake_ms).await;

            let onset = onset.onset();
            let moved = onset.is_some();
            let delay_ms = onset.map_or(0, |onset| onset.delay_ms);
            let (rest_yaw_deg, rest_delta_deg) =
                rest_yaw.map_or((0.0, 0.0), |rest_yaw| (rest_yaw, yaw_delta_deg(start_yaw, rest_yaw)));
            let end_encoder = get_latest_encoder_measurement().await;
            let (encoder_ok, left_delta, right_delta) = encoder_delta(start_encoder, end_encoder);
            info!(
                "bench-yaw: step dir={=str} duty={=u8} rep={=u8} moved={=bool} delay_ms={=u64} rest_delta_deg={=f32} rest_ok={=bool} pre_rest_ok={=bool} start_yaw={=f32} rest_yaw={=f32} duration_ms={=u64} enc_ok={=bool} left_delta={=u16} right_delta={=u16}",
                direction_name,
                STEP_DUTY,
                rep,
                moved,
                delay_ms,
                rest_delta_deg,
                rest_ok,
                pre_rest_ok,
                start_yaw,
                rest_yaw_deg,
                STEP_DURATION_MS,
                encoder_ok,
                left_delta,
                right_delta
            );
        }
    }
}

/// Compare Short Brake and Coast stops from the same duty in both directions.
async fn run_stop_comparison() {
    for direction in [RotationDirection::Clockwise, RotationDirection::CounterClockwise] {
        let direction_name = direction_label(direction);
        for mode in StopMode::ALL {
            let _ = brake_to_rest("stop_pre", direction_name, STOP_DUTY, 0).await;

            let (left, right) = rotation_tracks(direction, STOP_DUTY);
            motor_driver::send_motor_command(MotorCommand::SetTracks {
                left_speed: left,
                right_speed: right,
                policy: TrackPolicy::RAW,
            })
            .await;
            sample_window("stop_spinup", direction_name, STOP_DUTY, 0, SWEEP_SPINUP_MS, |_| {}).await;

            let mut roll_tracker = SteadyStateTracker::new();
            let mut last_roll_yaw: Option<YawSample> = None;
            sample_window("stop_roll", direction_name, STOP_DUTY, 0, SWEEP_WINDOW_MS, |sample| {
                if let Some(yaw) = sample.yaw {
                    roll_tracker.observe(yaw);
                    last_roll_yaw = Some(yaw);
                }
            })
            .await;
            let roll_rate_deg_per_s = roll_tracker.finish().map_or(0.0, |rate| rate.rate_deg_per_s);

            let stop_sample = tick_sample("stop_cmd", direction_name, STOP_DUTY, 0).await;
            let stop_yaw_sample = stop_sample.yaw.or(last_roll_yaw);
            let (stop_yaw_valid, stop_yaw_deg) = stop_yaw_sample.map_or((false, 0.0), |yaw| (true, yaw.yaw_deg));

            let command = match mode {
                StopMode::Brake => MotorCommand::BrakeAll,
                StopMode::Coast => MotorCommand::CoastAll,
            };
            motor_driver::send_motor_command(command).await;
            let stop_ms = now_ms();
            let phase = match mode {
                StopMode::Brake => "stop_brake",
                StopMode::Coast => "stop_coast",
            };

            let mut tracker = StopTracker::new(stop_ms, stop_yaw_deg, STOP_DELTA_DEG, STOP_HOLD_MS);
            let deadline = stop_ms.saturating_add(STOP_TIMEOUT_MS);
            loop {
                let sample = tick_sample(phase, direction_name, STOP_DUTY, 0).await;
                if let Some(yaw) = sample.yaw {
                    tracker.observe(yaw);
                }
                if tracker.stopped() || sample.now_ms >= deadline {
                    break;
                }
            }

            let rest_ok = tracker.stopped();
            info!(
                "bench-yaw: stop mode={=str} dir={=str} duty={=u8} roll_rate_dps={=f32} stop_time_ms={=u64} stop_delta_deg={=f32} rest_ok={=bool} stop_yaw_valid={=bool} stop_yaw={=f32} rest_yaw={=f32} samples={=u16}",
                mode.label(),
                direction_name,
                STOP_DUTY,
                roll_rate_deg_per_s,
                tracker.stop_time_ms(),
                tracker.stop_distance_deg(),
                rest_ok,
                stop_yaw_valid,
                stop_yaw_deg,
                tracker.rest_yaw_deg(),
                tracker.samples()
            );
        }
    }
}

// ── Braked rest and sampling ──────────────────────────────────────────────────

/// Brake both tracks and wait for confirmed braked rest.
async fn brake_to_rest(phase: &'static str, direction: &'static str, duty: u8, rep: u8) -> (Option<f32>, bool) {
    motor_driver::send_motor_command(MotorCommand::BrakeAll).await;
    let brake_ms = now_ms();
    observe_rest(phase, direction, duty, rep, brake_ms).await
}

/// Observe yaw until rest is confirmed or [`REST_TIMEOUT_MS`] expires.
async fn observe_rest(
    phase: &'static str,
    direction: &'static str,
    duty: u8,
    rep: u8,
    since_ms: u64,
) -> (Option<f32>, bool) {
    let deadline = since_ms.saturating_add(REST_TIMEOUT_MS);
    let mut tracker: Option<StopTracker> = None;
    loop {
        let sample = tick_sample(phase, direction, duty, rep).await;
        if let Some(yaw) = sample.yaw {
            let active =
                tracker.get_or_insert_with(|| StopTracker::new(since_ms, yaw.yaw_deg, REST_DELTA_DEG, REST_HOLD_MS));
            active.observe(yaw);
            if active.stopped() {
                let rest_yaw = active.rest_yaw_deg();
                info!(
                    "bench-yaw: rest phase={=str} dir={=str} duty={=u8} rep={=u8} ok=true yaw={=f32} elapsed_ms={=u64}",
                    phase,
                    direction,
                    duty,
                    rep,
                    rest_yaw,
                    active.stop_time_ms()
                );
                return (Some(rest_yaw), true);
            }
        }
        if sample.now_ms >= deadline {
            let rest_yaw = tracker.map_or(0.0, |tracker| tracker.rest_yaw_deg());
            info!(
                "bench-yaw: rest phase={=str} dir={=str} duty={=u8} rep={=u8} ok=false yaw={=f32} elapsed_ms={=u64}",
                phase, direction, duty, rep, rest_yaw, REST_TIMEOUT_MS
            );
            return (None, false);
        }
    }
}

/// Wait one bench sample interval, read the latest sensors and log them.
async fn tick_sample(phase: &'static str, direction: &'static str, duty: u8, rep: u8) -> BenchSample {
    Timer::after(Duration::from_millis(SAMPLE_INTERVAL_MS)).await;
    let sample = read_sample().await;
    log_sample(phase, direction, duty, rep, &sample);
    sample
}

/// Sample for a fixed duration and hand every sample to `observe`.
async fn sample_window(
    phase: &'static str,
    direction: &'static str,
    duty: u8,
    rep: u8,
    duration_ms: u64,
    mut observe: impl FnMut(&BenchSample),
) {
    let deadline = now_ms().saturating_add(duration_ms);
    loop {
        let sample = tick_sample(phase, direction, duty, rep).await;
        observe(&sample);
        if sample.now_ms >= deadline {
            break;
        }
    }
}

/// Read the latest finite IMU yaw and encoder measurement.
async fn read_sample() -> BenchSample {
    let now_ms = now_ms();
    let readings = imu::get_latest_readings().await;
    let yaw = readings.orientation.and_then(|reading| {
        let yaw_deg = reading.value.yaw;
        yaw_deg.is_finite().then_some(YawSample {
            yaw_deg,
            timestamp_ms: reading.at_ms,
        })
    });
    let encoder = get_latest_encoder_measurement().await;
    BenchSample { now_ms, yaw, encoder }
}

/// Log one raw per-sample yaw/encoder line under the bench log gate.
fn log_sample(phase: &'static str, direction: &'static str, duty: u8, rep: u8, sample: &BenchSample) {
    let (yaw_ok, yaw_deg, yaw_ms) = sample
        .yaw
        .map_or((false, 0.0, 0), |yaw| (true, yaw.yaw_deg, yaw.timestamp_ms));
    let (enc_ok, left, right, enc_ms) = sample.encoder.map_or((false, 0, 0, 0), |encoder| {
        (true, encoder.left, encoder.right, encoder.timestamp_ms)
    });
    info!(
        "bench-yaw: sample phase={=str} dir={=str} duty={=u8} rep={=u8} t_ms={=u64} yaw_ok={=bool} yaw={=f32} yaw_ms={=u64} enc_ok={=bool} left={=u16} right={=u16} enc_ms={=u64}",
        phase, direction, duty, rep, sample.now_ms, yaw_ok, yaw_deg, yaw_ms, enc_ok, left, right, enc_ms
    );
}

/// The wrapping encoder delta between two measurements, when both exist.
const fn encoder_delta(start: Option<EncoderMeasurement>, end: Option<EncoderMeasurement>) -> (bool, u16, u16) {
    match (start, end) {
        (Some(start), Some(end)) => (
            true,
            end.left.wrapping_sub(start.left),
            end.right.wrapping_sub(start.right),
        ),
        _ => (false, 0, 0),
    }
}

/// The current time, in milliseconds since boot.
fn now_ms() -> u64 {
    Instant::now().as_millis()
}
