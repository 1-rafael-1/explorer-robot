//! Motor Driver Task
//!
//! Controls 2× JGB37-520 motors (one per track) via a single TB6612FNG driver.
//! Direction and standby pins are direct GPIO.
//!
//! # Hardware Configuration

#![allow(clippy::missing_docs_in_private_items)]
//!
//! **Left Track Motor (PWM Slice 2):**
//! - PWM: GPIO 4 (PWM2A)
//! - Direction forward: GPIO 5 (direct)
//! - Direction backward: GPIO 6 (direct)
//!
//! **Right Track Motor (PWM Slice 3):**
//! - PWM: GPIO 7 (PWM3B)
//! - Direction forward: GPIO 8 (direct)
//! - Direction backward: GPIO 10 (direct)
//!
//! **Standby pin:** GPIO 12 (direct, active high)
//!
//! # Voltage Compensation
//!
//! Scales PWM duty to maintain 6V at the motors as the measured `+8V` rail
//! (`VM`) drains. The battery task stores this rail separately from the
//! pack-terminal voltage it displays.
//! At 8.4V rail: factor = 6.0/8.4 ≈ 0.714
//! At 6.0V rail: factor = 6.0/6.0 = 1.0
//!
//! # Calibration and track policy
//!
//! `SetTracks` resolves each requested track through the loaded Motor
//! Calibration Curve published in the calibration state leaf, applying the
//! direction's **Direction Speed Trim** derived from the Directional Distance
//! Scale to the common Target Speed before inversion. Zero stays zero, a
//! magnitude below the Calibration Floor is passed through raw, and everything
//! else is the interpolated per-track, per-direction correction. An absent curve
//! is the identity, so an uncalibrated robot drives on the raw request. Voltage
//! compensation is applied afterwards.
//!
//! Every track command carries a [`TrackPolicy`], the product of two axes:
//!
//! - Calibration layers: [`CalibrationLayers::Trimmed`] applies the curve and
//!   Direction Speed Trim; [`CalibrationLayers::MotorOnly`] applies the curve
//!   with no Direction Speed Trim (the trim is `1.0` for both directions);
//!   [`CalibrationLayers::Raw`] bypasses both.
//! - Motor Output Stage operation: [`StageOperation::Guarded`] shapes every
//!   upward change, while [`StageOperation::CorrectionStep`] bypasses the guard.
//!
//! [`TrackPolicy::TRIMMED`] is the normal calibrated drive.
//! [`TrackPolicy::MOTOR_ONLY`] is used by the Basic Motor Test corrected
//! verification, the bench precision regression and both Distance Calibration
//! legs so those measurement contexts never depend on distance scales.
//! [`TrackPolicy::RAW`] is used by the Motor Calibration sweep so it measures the
//! raw drivetrain: a sweep that ran through the loaded curve would measure the
//! corrected duty and re-derive a near-identity curve.
//! [`TrackPolicy::CORRECTION_STEP`] uses the same curve and Direction Speed Trim
//! as `TRIMMED` plus voltage compensation and is the dedicated Fine Correction
//! policy that reaches the stage's guard-bypassing operation.
//!
//! # Motor Output Stage
//!
//! Every resolved track command — `SetTracks` under any [`TrackPolicy`] — passes
//! through one pure Motor Output Stage before it reaches the pins. The stage
//! owns the Motor Inrush Guard and a Latched Stop, and every command path — the
//! track commands, `BrakeAll`, `CoastAll` and `SetAllDriversEnable` — calls the
//! stage and writes the shaped pair it returns. The stage holds logical per-mille; the pure
//! `electrical_output` mapping in `motor-output-stage` applies the left-motor
//! inversion from the adapter's `LEFT_MOTOR_INVERTED` polarity and maps each
//! shaped output to an H-bridge `DirectionState` and a per-mille PWM duty. The
//! task remains the thin hardware writer: it writes that direction state and
//! duty to the pins.
//!
//! A `ShortBrake` output writes both TB6612FNG direction pins high and full 1000
//! per-mille PWM duty. On the TB6612FNG, PWM low puts the outputs in
//! high-impedance Stop even when both direction pins are high, so a real Short
//! Brake needs PWM high. That full duty is the H-bridge enable for the short, not
//! a motor-speed command: the electrical mapping produces it after the stage and
//! voltage compensation never scales it. Normal Forward/Reverse duties remain
//! voltage-compensated in `resolve_track_speed` before the stage.
//!
//! The guard shapes every upward change at the Duty Slew Limit (4 per-mille/ms);
//! a same-sign decrease and a zero target apply at once; a direction change
//! brakes that track, holds it for 120 ms, then ramps the new direction. A
//! command that arrives mid-ramp overwrites the target, and the next tick
//! continues from the applied duty. Only the `CorrectionStep` stage operation
//! selected by [`TrackPolicy::CORRECTION_STEP`] bypasses that shaping: the stage
//! applies its resolved duties immediately with no Start Ramp.
//!
//! The main loop selects between the command channel and the 5 ms shaping tick,
//! so the command channel keeps draining during a ramp. The tick measures the
//! actual elapsed time between ticks and passes it to the stage, which clamps a
//! delayed step to 50 ms (`MAX_RAMP_STEP_MS`). `BrakeAll`, `CoastAll` and
//! `SetAllDriversEnable` stop through the stage, which latches the stop; the tick
//! always writes the stage's output, but a latched stop cannot be undone by a
//! tick. A later track command clears the latch and starts a fresh guarded ramp
//! from zero, while a [`TrackPolicy::CORRECTION_STEP`] command clears it and
//! applies its duty at once.
//!
//! # Standby enable state
//!
//! The motor driver task is the sole owner of the standby pin and the sole
//! publisher of the shared enable state in [`crate::system::state::motor_enable`].
//! It publishes [`DriverEnable::Enabled`](drive_core::standby::DriverEnable::Enabled)
//! after enabling the pin at boot and publishes the applied state after every
//! `SetAllDriversEnable` command. Every other path reads that published state
//! through [`wake_drivers`], [`wake_drivers_if_standby`],
//! [`disable_drivers_if_enabled`] and [`release_drivers_idle`] instead of keeping
//! a private copy, so a hands-on calibration toggling the drivers cannot leave
//! the drive loop or another procedure believing the opposite.
//!
//! # Hardware write order
//!
//! `write_track` chooses the pin/PWM order from the new electrical state. A new
//! `ShortBrake` sets the direction pins first and full PWM second, so the pins
//! can only move into the both-high short state before the enable is raised. A
//! new `Coast`, `Forward` or `Reverse` sets PWM first and the direction pins
//! second. Setting PWM first matters when leaving `ShortBrake`: the pin writes
//! are sequential, so a pin transition can pass through a driving state (for
//! example both-high to both-low passes through `Reverse`), and the PWM must
//! already be at the new duty or zero before that happens. The target duty is
//! therefore in place before any driving pin change, and leaving a stop never
//! briefly applies full Short Brake PWM in a driving direction.
//!
//! # Architecture
//!
//! The motor driver uses a single-layer control system:
//! 1. **PWM Control**: Speed via PWM duty cycle on GPIO 4, 7
//! 2. **Direction Control**: Direct GPIO Output pins (forward/backward per track)
//! 3. **Standby**: Direct GPIO Output (active high, enable both driver halves)
//!
//! # Usage
//!
//! ```rust
//! // Drive straight at 50%
//! motor_driver::send_motor_command(MotorCommand::SetTracks {
//!     left_speed: 50,
//!     right_speed: 50,
//!     policy: TrackPolicy::TRIMMED,
//! })
//! .await;
//!
//! // Emergency stop
//! motor_driver::send_motor_command(MotorCommand::BrakeAll).await;
//! ```

use defmt::{Format, debug, info, warn};
use drive_core::standby::{DriverEnable, StandbyPlan, WakePlan, standby_plan, wake_plan};
use embassy_futures::select::{Either, select};
use embassy_rp::{
    gpio::{Level, Output},
    pwm::{Pwm, SetDutyCycle},
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel};
use embassy_time::{Duration, Instant, Ticker, Timer};
use motor_cal::{Curve, DirectionSpeedTrim, Track as CurveTrack, resolve_track_speed};
use motor_inrush_guard::TrackOutput;
use motor_output_stage::{DirectionState, MotorOutputStage, StopKind, Track as OutputTrack, electrical_output};

use crate::system::state::{calibration, motion, motor_enable, power};

/// Target motor voltage (we compensate battery voltage down to this).
pub const TARGET_MOTOR_VOLTAGE: f32 = 6.0;

/// The left motor's drive leads are reversed relative to the right, so the
/// hardware output is the negation of the logically resolved left command.
///
/// The inversion is applied only to the left hardware output, after the curve
/// and voltage compensation are resolved, so the logical speeds, the curve and
/// the reported correction all stay logical. A curve saved under the old
/// polarity must be re-derived; the v5 pair calibration does that on its next
/// run.
const LEFT_MOTOR_INVERTED: bool = true;

/// Command queue depth — enough for drive task bursts without blocking.
const COMMAND_QUEUE_SIZE: usize = 16;

/// The Motor Output Stage's shaping tick, in milliseconds: the interval at which
/// the main loop advances the stage and rewrites the PWM and direction pins.
const RAMP_TICK_MS: u32 = 5;

/// Command channel for motor control operations.
static MOTOR_COMMAND_CHANNEL: Channel<CriticalSectionRawMutex, MotorCommand, COMMAND_QUEUE_SIZE> = Channel::new();

/// Send a motor command to the driver task.
pub async fn send_motor_command(command: MotorCommand) {
    MOTOR_COMMAND_CHANNEL.sender().send(command).await;
}

/// Delay after enabling the motor drivers from standby before the first motor
/// command, in milliseconds.
pub const DRIVER_WAKE_MS: u64 = 100;

/// Enable the motor drivers when the published state is standby.
///
/// Returns `true` when an enable command was sent and the wake delay applies;
/// `false` when the motor driver task already reports the drivers enabled.
pub async fn wake_drivers_if_standby() -> bool {
    match wake_plan(motor_enable::get()) {
        WakePlan::AlreadyEnabled => false,
        WakePlan::EnableAndWait => {
            send_motor_command(MotorCommand::SetAllDriversEnable { enabled: true }).await;
            true
        }
    }
}

/// Enable the motor drivers from standby and wait the wake delay only when a
/// wake was actually needed.
pub async fn wake_drivers() {
    if wake_drivers_if_standby().await {
        Timer::after(Duration::from_millis(DRIVER_WAKE_MS)).await;
    }
}

/// Disable the motor drivers when the published state is enabled.
///
/// Returns `true` when a disable command was sent; callers stop or coast the
/// tracks first, and this only changes the standby pin through the motor driver
/// task.
pub async fn disable_drivers_if_enabled() -> bool {
    match standby_plan(motor_enable::get()) {
        StandbyPlan::AlreadyStandby => false,
        StandbyPlan::BrakeCoastDisable => {
            send_motor_command(MotorCommand::SetAllDriversEnable { enabled: false }).await;
            true
        }
    }
}

/// Coast both tracks and disable the motor drivers when they are enabled.
pub async fn release_drivers_idle() {
    send_motor_command(MotorCommand::CoastAll).await;
    disable_drivers_if_enabled().await;
}

async fn receive_motor_command() -> MotorCommand {
    MOTOR_COMMAND_CHANNEL.receiver().receive().await
}

// ── Public types ─────────────────────────────────────────────────────────────────

/// Track selection (left or right side of robot).
#[derive(Debug, Clone, Copy, Eq, PartialEq, Format)]
pub enum Track {
    Left,
    Right,
}

/// Which calibration layers a track command applies.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Format)]
pub enum CalibrationLayers {
    /// Neither curve nor trim.
    Raw,
    /// Curve and Direction Speed Trim.
    Trimmed,
    /// Curve only, trim skipped.
    MotorOnly,
}

/// Which Motor Output Stage operation a track command uses.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Format)]
pub enum StageOperation {
    /// Ordinary guard-shaped `set_targets`.
    Guarded,
    /// The explicit guard-bypassing `correction_step` used only by Fine
    /// Correction.
    CorrectionStep,
}

/// The policy one [`MotorCommand::SetTracks`] command applies: the calibration
/// layers that resolve the requested speeds and the Motor Output Stage operation
/// that shapes the resolved duties.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Format)]
pub struct TrackPolicy {
    /// Calibration layers applied to the requested track speeds.
    pub calibration: CalibrationLayers,
    /// Motor Output Stage operation applied to the resolved duties.
    pub shaping: StageOperation,
}

impl TrackPolicy {
    /// Normal calibrated drive: curve and Direction Speed Trim, guard-shaped.
    pub const TRIMMED: Self = Self {
        calibration: CalibrationLayers::Trimmed,
        shaping: StageOperation::Guarded,
    };

    /// Curve applied with Direction Speed Trim skipped, guard-shaped.
    pub const MOTOR_ONLY: Self = Self {
        calibration: CalibrationLayers::MotorOnly,
        shaping: StageOperation::Guarded,
    };

    /// Neither curve nor trim, guard-shaped.
    pub const RAW: Self = Self {
        calibration: CalibrationLayers::Raw,
        shaping: StageOperation::Guarded,
    };

    /// Curve and Direction Speed Trim through the guard-bypassing Correction
    /// Step operation.
    pub const CORRECTION_STEP: Self = Self {
        calibration: CalibrationLayers::Trimmed,
        shaping: StageOperation::CorrectionStep,
    };
}

/// Motor control commands.
///
/// `SetTracks` is the only track-motion command; its [`TrackPolicy`] selects the
/// calibration layers (curve and Direction Speed Trim) and the Motor Output
/// Stage shaping operation (ordinary guarded or the guard-bypassing Correction
/// Step). `BrakeAll`, `CoastAll` are raw/safety commands.
#[derive(Debug, Clone, Copy, Format)]
pub enum MotorCommand {
    /// Set both tracks at once under `policy` (calibrated with Direction Speed
    /// Trim + voltage compensated). Speed range: -100 (full backward) to +100
    /// (full forward).
    SetTracks {
        left_speed: i8,
        right_speed: i8,
        policy: TrackPolicy,
    },

    /// Short-brake all motors (Latched Stop).
    BrakeAll,

    /// Coast all motors (freewheeling).
    CoastAll,

    /// Enable/disable the motor driver via standby pin.
    /// When disabled, all motor outputs are off (low power).
    SetAllDriversEnable { enabled: bool },
}

// ── Internal types ───────────────────────────────────────────────────────────────

/// Motor direction pin pair (forward, backward) on direct GPIO.
struct MotorPins<'a> {
    forward: Output<'a>,
    backward: Output<'a>,
}

impl MotorPins<'_> {
    /// Write the TB6612FNG direction pins for one electrical direction state.
    fn set_direction(&mut self, direction: DirectionState) {
        match direction {
            DirectionState::Forward => {
                self.forward.set_high();
                self.backward.set_low();
            }
            DirectionState::Reverse => {
                self.forward.set_low();
                self.backward.set_high();
            }
            DirectionState::Coast => {
                self.forward.set_low();
                self.backward.set_low();
            }
            DirectionState::ShortBrake => {
                self.forward.set_high();
                self.backward.set_high();
            }
        }
    }
}

/// PWM channel mapping for the two motors.
struct PwmChannels {
    left: embassy_rp::pwm::PwmOutput<'static>,
    right: embassy_rp::pwm::PwmOutput<'static>,
}

impl PwmChannels {
    /// Write one track's PWM duty in per-mille.
    fn set_duty(&mut self, track: Track, duty_per_mille: u16) {
        let pwm = match track {
            Track::Left => &mut self.left,
            Track::Right => &mut self.right,
        };
        let _ = pwm.set_duty_cycle_fraction(duty_per_mille, 1000);
    }
}

/// The motor outputs: both PWM channels and both direction pin pairs.
///
/// Grouping them lets the command path and the stage tick write the same
/// hardware with one call each, and keeps the argument counts down.
struct Outputs<'a> {
    pwm: PwmChannels,
    left: MotorPins<'a>,
    right: MotorPins<'a>,
}

impl Outputs<'_> {
    /// Write one track's **Shaped Track Output** to the hardware.
    ///
    /// The pure [`electrical_output`] mapping applies the left-motor inversion
    /// from the adapter's polarity and resolves the direction state and PWM
    /// duty, so everything above this write stays logical. The direction pins
    /// and PWM are written in the order that keeps a transition safe:
    /// `ShortBrake` sets the direction pins first, while `Coast`, `Forward` and
    /// `Reverse` set PWM first. Setting PWM first means a sequential pin change
    /// that passes through a driving state (for example both-high to both-low
    /// passes through `Reverse`) cannot apply the old Short Brake full duty in
    /// that direction.
    fn write_track(&mut self, track: Track, output: TrackOutput) {
        let (output_track, pins) = match track {
            Track::Left => (OutputTrack::Left, &mut self.left),
            Track::Right => (OutputTrack::Right, &mut self.right),
        };
        let electrical = electrical_output(output, output_track, LEFT_MOTOR_INVERTED);
        match electrical.direction {
            DirectionState::ShortBrake => {
                pins.set_direction(electrical.direction);
                self.pwm.set_duty(track, electrical.duty_per_mille);
            }
            DirectionState::Coast | DirectionState::Forward | DirectionState::Reverse => {
                self.pwm.set_duty(track, electrical.duty_per_mille);
                pins.set_direction(electrical.direction);
            }
        }
    }

    /// Write the stage's shaped pair to the pins, left then right.
    fn write(&mut self, shaped: (TrackOutput, TrackOutput)) {
        self.write_track(Track::Left, shaped.0);
        self.write_track(Track::Right, shaped.1);
    }
}

// ── Helpers ──────────────────────────────────────────────────────────────────────

/// Minimum time between the motors becoming idle and a rail sample being
/// trusted, so a sample taken while the rail is still recovering is rejected.
const RAIL_IDLE_SETTLE: Duration = Duration::from_millis(250);

/// Get the latest motor-rail sample from system state (truly non-blocking).
/// Returns the voltage and the time it was measured, or `None` if no sample is
/// available yet or if the mutex is busy.
fn try_get_rail_sample() -> Option<(f32, Instant)> {
    power::try_get_rail_sample()
}

/// Wait for the first motor-rail voltage reading from system state.
async fn wait_for_rail_voltage() -> (f32, Instant) {
    loop {
        if let Some(sample) = try_get_rail_sample() {
            return sample;
        }
        Timer::after(Duration::from_millis(100)).await;
    }
}

/// The PWM scale the driver applies at `rail_volts`.
///
/// This is the single rule both the driver and the Motor Calibration record use:
/// the 6 V target over the measured rail, or `1.0` when the rail is at or below
/// the target and cannot be compensated. It is pure, so a caller can record the
/// compensation for a rail it read at command time.
pub fn voltage_compensation(rail_volts: f32) -> f32 {
    if rail_volts < TARGET_MOTOR_VOLTAGE {
        1.0
    } else {
        TARGET_MOTOR_VOLTAGE / rail_volts
    }
}

/// Calculate the voltage compensation factor from the measured motor rail.
///
/// Scales duty cycle to maintain 6V at the motors as the rail drains.
///
/// Examples:
/// - At 8.4V rail: factor = 6.0/8.4 = 0.714 (71.4% duty cycle for 100% speed)
/// - At 7.2V rail: factor = 6.0/7.2 = 0.833 (83.3% duty cycle for 100% speed)
/// - At 6.0V rail: factor = 6.0/6.0 = 1.000 (100% duty cycle for 100% speed)
fn calculate_voltage_compensation(rail_voltage: f32) -> f32 {
    if rail_voltage < TARGET_MOTOR_VOLTAGE {
        warn!(
            "Motor rail {}V below target {}V — cannot compensate",
            rail_voltage, TARGET_MOTOR_VOLTAGE
        );
    }
    voltage_compensation(rail_voltage)
}

// ── Command processing ───────────────────────────────────────────────────────────

/// Process a track command: resolve each track through the loaded curve and
/// trim `policy.calibration` selects, apply voltage compensation, hand the
/// resolved targets to the Motor Output Stage under `policy.shaping`, publish
/// the requested speeds to motion state, then write the pair the stage returns.
///
/// `Guarded` operations shape every upward change at the Duty Slew Limit; a
/// same-sign decrease and a zero target apply at once. `CorrectionStep` is the
/// explicit bypass: the stage applies its resolved targets immediately with no
/// Start Ramp. The stage holds the resolved target, so the voltage compensation
/// sampled for this command is held for the whole ramp and the tick never
/// re-resolves it.
async fn process_track_command(
    outputs: &mut Outputs<'_>,
    stage: &mut MotorOutputStage,
    voltage_comp: f32,
    policy: TrackPolicy,
    left: i8,
    right: i8,
) {
    // Copy the calibration out of the leaves; the locks are released before
    // motion state is touched, so the documented lock order is never inverted. A
    // raw command never consults the curve or scales at all, and a motor-only
    // command never consults the scales, so a calibration sweep or measurement
    // never depends on distance trim.
    let (curve, trim): (Option<Curve>, DirectionSpeedTrim) = match policy.calibration {
        CalibrationLayers::Raw => (None, DirectionSpeedTrim::identity()),
        CalibrationLayers::MotorOnly => (calibration::get_motor_curve().await, DirectionSpeedTrim::identity()),
        CalibrationLayers::Trimmed => (
            calibration::get_motor_curve().await,
            calibration::get_direction_speed_trim().await,
        ),
    };
    let final_left = resolve_track_speed(curve.as_ref(), CurveTrack::Left, left, trim, voltage_comp);
    let final_right = resolve_track_speed(curve.as_ref(), CurveTrack::Right, right, trim, voltage_comp);

    // The left leads are reversed relative to the right, so the physical output is
    // the negation of the logically resolved command. The log's hardware duty goes
    // through the same pure electrical mapping as the hardware write, so the two
    // cannot disagree; the stage keeps the logical duty.
    #[cfg(any(
        feature = "telemetry_logs",
        feature = "bench_motor_calibrate",
        feature = "bench_motor_measure"
    ))]
    let hardware_left = electrical_output(TrackOutput::Duty(final_left), OutputTrack::Left, LEFT_MOTOR_INVERTED)
        .signed_duty_per_mille();

    #[cfg(feature = "telemetry_logs")]
    info!(
        "{}: logical [{}, {}] -> resolved_permille [{}, {}] (vcomp: {}); hardware_permille left {} (inverted={})",
        match policy.shaping {
            StageOperation::CorrectionStep => "CorrectionStep",
            StageOperation::Guarded => match policy.calibration {
                CalibrationLayers::Raw => "SetTracks (raw)",
                CalibrationLayers::MotorOnly => "SetTracks (motor-only)",
                CalibrationLayers::Trimmed => "SetTracks",
            },
        },
        left,
        right,
        final_left,
        final_right,
        voltage_comp,
        hardware_left,
        LEFT_MOTOR_INVERTED
    );
    #[cfg(any(feature = "bench_motor_calibrate", feature = "bench_motor_measure"))]
    if matches!(policy.shaping, StageOperation::Guarded) {
        info!(
            "bench-motor: left requested={} resolved_permille={} hardware_permille={} inverted={}",
            left, final_left, hardware_left, LEFT_MOTOR_INVERTED
        );
    }

    // The resolved targets are what the stage applies. Guarded commands hold the
    // logical duty and ramp every upward change from the currently applied duty,
    // so a retarget mid-ramp continues rather than restarting; the correction-step
    // operation is the explicit bypass and applies its targets immediately. Both
    // clear any latched stop.
    let shaped = match policy.shaping {
        StageOperation::Guarded => stage.set_targets(final_left, final_right),
        StageOperation::CorrectionStep => stage.correction_step(final_left, final_right),
    };

    // Publish the requested (pre-correction) speeds to motion state so other
    // tasks (drive, orchestrator) see what was asked for, not the applied duty.
    motion::set_track_speeds(left, right).await;

    // Write the shaped output — the target for a decrease or zero, and the start
    // of a ramp for an increase.
    outputs.write(shaped);
}

/// Stop both tracks through the stage and publish zero motion state.
///
/// `BrakeAll` and `CoastAll` share this path so the stop invariant — stop the
/// stage, write exactly the returned output, publish zero — lives in one place.
async fn stop_all(outputs: &mut Outputs<'_>, stage: &mut MotorOutputStage, kind: StopKind) {
    let shaped = stage.stop(kind);
    outputs.write(shaped);
    motion::set_track_speeds(0, 0).await;
}

/// Whether either track is still commanded non-zero after `command`.
///
/// `SetAllDriversEnable` keeps the prior active state when enabling and always
/// clears it when disabling, matching the standby path's stop.
const fn motors_active_after(was_active: bool, command: MotorCommand) -> bool {
    match command {
        MotorCommand::SetTracks {
            left_speed,
            right_speed,
            ..
        } => left_speed != 0 || right_speed != 0,
        MotorCommand::BrakeAll | MotorCommand::CoastAll => false,
        MotorCommand::SetAllDriversEnable { enabled } => enabled && was_active,
    }
}

/// Process a motor command.
#[allow(clippy::too_many_lines)]
async fn process_command(
    outputs: &mut Outputs<'_>,
    standby: &mut Output<'_>,
    stage: &mut MotorOutputStage,
    voltage_comp: f32,
    command: MotorCommand,
) {
    match command {
        MotorCommand::SetTracks {
            left_speed,
            right_speed,
            policy,
        } => {
            process_track_command(outputs, stage, voltage_comp, policy, left_speed, right_speed).await;
        }
        MotorCommand::BrakeAll => {
            debug!("Braking all motors");
            stop_all(outputs, stage, StopKind::Brake).await;
        }
        MotorCommand::CoastAll => {
            debug!("Coasting all motors");
            stop_all(outputs, stage, StopKind::Coast).await;
        }
        MotorCommand::SetAllDriversEnable { enabled } => {
            info!("Motor driver enable: {}", enabled);
            // Stop (coast) through the stage so a later re-enable cannot restore
            // a stale duty; the latch keeps the tick from undoing the zero.
            let shaped = stage.stop(StopKind::Coast);
            outputs.write(shaped);
            if enabled {
                standby.set_high();
            } else {
                standby.set_low();
            }
            motor_enable::publish(DriverEnable::from_enabled(enabled));
        }
    }
}

// ── Main task ────────────────────────────────────────────────────────────────────

/// Motor driver task — processes commands and controls PWM + GPIO direction pins.
///
/// # Arguments
/// * `pwm_left` — PWM slice for left track motor (GPIO 4, PWM2 CH A)
/// * `pwm_right` — PWM slice for right track motor (GPIO 7, PWM3 CH B)
/// * `left_fwd` — GPIO for left motor forward direction (GPIO 5)
/// * `left_bwd` — GPIO for left motor backward direction (GPIO 6)
/// * `right_fwd` — GPIO for right motor forward direction (GPIO 8)
/// * `right_bwd` — GPIO for right motor backward direction (GPIO 10)
/// * `standby_pin` — GPIO for TB6612FNG standby pin (GPIO 12, active high)
#[allow(clippy::similar_names)]
#[embassy_executor::task]
pub async fn motor_driver(
    pwm_left: Pwm<'static>,
    pwm_right: Pwm<'static>,
    left_fwd: embassy_rp::Peri<'static, embassy_rp::peripherals::PIN_5>,
    left_bwd: embassy_rp::Peri<'static, embassy_rp::peripherals::PIN_6>,
    right_fwd: embassy_rp::Peri<'static, embassy_rp::peripherals::PIN_8>,
    right_bwd: embassy_rp::Peri<'static, embassy_rp::peripherals::PIN_10>,
    standby_pin: embassy_rp::Peri<'static, embassy_rp::peripherals::PIN_12>,
) {
    info!("Motor driver task starting");

    // Split PWM slices into individual channel outputs. The left motor uses
    // channel A (GPIO 4, PWM2A) and the right motor channel B (GPIO 7, PWM3B),
    // so each slice yields the channel in a different position.
    let (left_ch, _) = pwm_left.split();
    let (_, right_ch) = pwm_right.split();

    let (Some(left_pwm), Some(right_pwm)) = (left_ch, right_ch) else {
        warn!("PWM channels not configured; motor driver exiting");
        return;
    };

    let mut outputs = Outputs {
        pwm: PwmChannels {
            left: left_pwm,
            right: right_pwm,
        },
        // Initialize direction pins — start in coast.
        left: MotorPins {
            forward: Output::new(left_fwd, Level::Low),
            backward: Output::new(left_bwd, Level::Low),
        },
        right: MotorPins {
            forward: Output::new(right_fwd, Level::Low),
            backward: Output::new(right_bwd, Level::Low),
        },
    };

    // Standby pin — start disabled for safety
    let mut standby = Output::new(standby_pin, Level::Low);

    // The applied curve is read from the calibration state leaf on each
    // `SetTracks`, so the driver holds no calibration copy of its own.

    // Ensure motion state is zeroed
    motion::set_track_speeds(0, 0).await;

    // The motors start idle; this timestamp lets the loop reject rail samples
    // taken before the last stop.
    let mut idle_since = Instant::now();

    // Wait for the first motor-rail reading before allowing motor commands
    info!("Waiting for motor rail voltage reading...");
    let (initial_voltage, initial_sampled_at) = wait_for_rail_voltage().await;
    let mut applied_compensation = calculate_voltage_compensation(initial_voltage);
    power::set_compensation(applied_compensation).await;
    info!(
        "Motor rail: {}V, voltage compensation: {}",
        initial_voltage, applied_compensation
    );

    // Enable driver and publish the applied state so every command path sees
    // the boot state.
    standby.set_high();
    motor_enable::publish(DriverEnable::BOOT_ENABLED);
    info!("Motor driver enabled");

    // Track whether motors are currently active (any motor speed != 0)
    let mut motors_active = false;

    // The last sample the idle refresh evaluated. The refresh runs on every
    // 5 ms tick, so this keeps it to one computation per new 5 s ADC sample.
    let mut last_comp_sample = Some(initial_sampled_at);

    // The single Motor Output Stage owned by this task loop: it holds the guard
    // and the latched stop, and this loop writes the shaped pair it returns.
    let mut stage = MotorOutputStage::new();
    let mut ticker = Ticker::every(Duration::from_millis(u64::from(RAMP_TICK_MS)));
    // The wall-clock time the stage was last advanced, so each tick can pass the
    // real elapsed time rather than the nominal interval.
    let mut last_advance = Instant::now();

    // Main loop: select between the command channel and the stage's 5 ms tick, so
    // the command channel keeps draining during a ramp and no command path ever
    // awaits a timer.
    loop {
        // Keep the applied factor current while the motors are idle, including
        // between commands: the Power page reads it and the rail changes with
        // the supply. A drive start also refreshes here before its command is
        // processed, so the factor it applies comes from an idle sample.
        // Mid-drive and the stop transition keep the current factor: the loaded
        // rail sags, and chasing it would increase duty and sag further. Only a
        // sample taken at least `RAIL_IDLE_SETTLE` after the motors became idle
        // is trusted, and each sample is evaluated once even though the tick
        // wakes this loop every 5 ms.
        if !motors_active
            && let Some((current_voltage, sampled_at)) = try_get_rail_sample()
            && Some(sampled_at) != last_comp_sample
            && sampled_at.saturating_duration_since(idle_since) >= RAIL_IDLE_SETTLE
        {
            last_comp_sample = Some(sampled_at);
            let candidate = voltage_compensation(current_voltage);
            if (candidate - applied_compensation).abs() > 0.01 {
                // The logging wrapper warns when the rail cannot reach the
                // target; call it only when the factor changes, so an idle low
                // rail does not log on every sample.
                let new_comp = calculate_voltage_compensation(current_voltage);
                info!(
                    "Voltage compensation updated: {} -> {} (idle sample, {}V rail)",
                    applied_compensation, new_comp, current_voltage
                );
                applied_compensation = new_comp;
                power::set_compensation(new_comp).await;
            }
        }

        let command = match select(receive_motor_command(), ticker.next()).await {
            Either::First(command) => command,
            Either::Second(()) => {
                let now = Instant::now();
                let elapsed_ms =
                    u32::try_from(now.saturating_duration_since(last_advance).as_millis()).unwrap_or(u32::MAX);
                last_advance = now;
                // Always write the shaped output, even while a stop is latched, so
                // the hardware keeps seeing the latched stop. The stage's advance
                // is a no-op while latched, so a tick cannot undo a stop.
                outputs.write(stage.advance(elapsed_ms));
                continue;
            }
        };

        let was_motors_active = motors_active;
        let next_motors_active = motors_active_after(was_motors_active, command);

        // Record when the motors last became idle. A rail sample older than
        // this timestamp was taken while they were loaded.
        if was_motors_active && !next_motors_active {
            idle_since = Instant::now();
        }

        motors_active = next_motors_active;
        process_command(&mut outputs, &mut standby, &mut stage, applied_compensation, command).await;
    }
}
