//! The hardware-independent drive control law and the vocabulary it speaks.
//!
//! `drive-core` owns the drive model: the shared command vocabulary, the
//! observation the adapter feeds in, the actions the model emits and the typed
//! terminal outcome. The drive task remains the adapter — it owns the sensor
//! lifecycle, timers, motor commands, the queue, the epoch, interrupts and
//! completion.
//!
//! It is `#![no_std]` and allocation-free, and depends on no HAL, no
//! `embassy-*` crate and no `defmt`. The model never reads a clock, starts a
//! sensor or commands a motor; every timestamp arrives with the observation.
//! The `std` feature exists only to enable the host integration tests under
//! `tests/`; the library never links `std`. The `bench` feature enables the pure
//! schedule and measurement aggregation for the feature-gated yaw-step bench
//! harness; `std` also compiles it for its host tests. Neither feature is on in
//! the default firmware build.
//!
//! Units: every duration and timestamp is in milliseconds, every encoder count
//! is the raw 16-bit hardware counter value, and every angle is in degrees.
//!
//! The control law's capture- and bench-tuned constants are the compiled
//! defaults grouped in [`tuning`], with their units and provenance.
//! [`tuning::DriveTuning`] carries the resolved robot-intrinsic calibrated and
//! derived values the intents read at runtime; [`Intent::new`] passes the
//! compiled [`tuning::DriveTuning::DEFAULT`] and [`Intent::new_with_tuning`]
//! accepts a resolved tuning from the adapter. The pure calibration derivation
//! functions and the versioned, bounded [`drive_tuning::DriveTuningRecord`] live
//! in [`drive_tuning`]; flash storage remains the adapter's concern.

#![no_std]
#![warn(missing_docs)]

mod body_motion;
mod brake_coast;
mod correction;
mod correction_step;
mod distance;
pub mod drive_tuning;
mod idle;
mod rate_filter;
mod rotation;
pub mod standby;
mod travel;
pub mod tuning;
mod turn_frame;
#[cfg(any(feature = "bench", feature = "std"))]
pub mod yaw_bench;
mod yaw_rate;

// ── Drive vocabulary ──────────────────────────────────────────────────────────

pub use body_motion::BodyMotion;
pub use correction::{Correction, CorrectionTerminal, FineLandingPolicy, Handoff, HandoffTimes};
/// The resolved directional encoder scales a distance drive consumes.
///
/// The adapter resolves the pair before constructing the intent, and the model
/// selects the travel direction's scale, so the model never reads calibration
/// state.
pub use motor_cal::{DirectionalDistanceScale, DistanceScale};
pub use travel::approach_end_speed;
pub use tuning::DriveTuning;
pub use yaw_rate::{StopModel, YawRateEstimator, rate_toward_target};

/// Drive direction for distance-based commands.
#[derive(Debug, Clone, Copy, Eq, PartialEq)]
pub enum DriveDirection {
    /// Forward motion
    Forward,
    /// Reverse motion
    Reverse,
}

/// Turn side for curved motion: the inner-track side in both travel directions.
#[derive(Debug, Clone, Copy, Eq, PartialEq)]
pub enum TurnDirection {
    /// The left track is the inner (shorter, slower) track: a forward left arc
    /// turns counter-clockwise and a reverse left arc turns clockwise.
    Left,
    /// The right track is the inner (shorter, slower) track: a forward right arc
    /// turns clockwise and a reverse right arc turns counter-clockwise.
    Right,
}

/// Distance command specification
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum DriveDistanceKind {
    /// Straight-line distance in centimeters.
    Straight {
        /// Target distance along the centerline (cm).
        distance_cm: f32,
    },
    /// Curved distance specified by centerline radius and arc length (centimeters).
    CurveArc {
        /// Radius from robot centerline (cm).
        radius_cm: f32,
        /// Desired arc length along the robot centerline (cm).
        arc_length_cm: f32,
        /// Turn direction (left/right).
        direction: TurnDirection,
    },
}

/// Rotation direction for precise turning
#[derive(Debug, Clone, Copy, Eq, PartialEq)]
pub enum RotationDirection {
    /// Clockwise rotation (right turn)
    Clockwise,
    /// Counter-clockwise rotation (left turn)
    CounterClockwise,
}

/// Combined motion options during rotation
#[derive(Debug, Clone, Copy, Eq, PartialEq)]
pub enum RotationMotion {
    /// Rotate in place at the given rotation speed (0-100)
    ///
    /// This is the "speed differential" input for turns-in-place:
    /// the controller will command left/right tracks as equal-and-opposite
    /// using this value as the magnitude.
    Stationary {
        /// Rotation speed (0-100)
        speed: u8,
    },

    /// Rotate while moving at specified speed (-100 to +100)
    /// Positive = forward, negative = reverse
    WhileMoving(i8),
}

/// Completion telemetry for long-running commands.
///
/// Used by per-command completions to return command-specific details.
#[derive(Debug, Clone, PartialEq)]
pub enum CompletionTelemetry {
    /// No telemetry payload.
    None,
    /// Telemetry for `RotateExact`.
    RotateExact {
        /// Anchored yaw at the start of the turn (degrees), if a sample anchored it.
        start_yaw_deg: Option<f32>,
        /// IMU yaw at completion (degrees).
        final_yaw_deg: f32,
        /// Signed error (degrees): achieved - target.
        angle_error_deg: f32,
        /// Duration in milliseconds.
        duration_ms: u64,
        /// Signed sprocket revolutions on the left track, using the commanded
        /// track direction for the sign and its directional scale. `None` when no
        /// encoder sample was observed (for example a build without encoder
        /// sampling).
        achieved_left_revs: Option<f32>,
        /// Signed sprocket revolutions on the right track, using the commanded
        /// track direction for the sign and its directional scale. `None` when no
        /// encoder sample was observed.
        achieved_right_revs: Option<f32>,
        /// Signed encoder pulse counts accumulated on the left track. `None` when
        /// no encoder sample was observed.
        achieved_left_counts: Option<i32>,
        /// Signed encoder pulse counts accumulated on the right track. `None` when
        /// no encoder sample was observed.
        achieved_right_counts: Option<i32>,
    },
    /// Telemetry for `DriveDistance`.
    DriveDistance {
        /// Achieved revolutions (left track sprocket).
        achieved_left_revs: f32,
        /// Achieved revolutions (right track sprocket).
        achieved_right_revs: f32,
        /// Raw encoder counts accumulated on the left track.
        achieved_left_counts: u32,
        /// Raw encoder counts accumulated on the right track.
        achieved_right_counts: u32,
        /// Target revolutions (left track sprocket).
        target_left_revs: f32,
        /// Target revolutions (right track sprocket).
        target_right_revs: f32,
        /// Heading reference captured at the start of the drive (degrees), if seen.
        reference_yaw_deg: Option<f32>,
        /// IMU yaw at completion, failure or cancellation (degrees), if seen.
        final_yaw_deg: Option<f32>,
        /// Duration in milliseconds.
        duration_ms: u64,
    },
}

// ── Observation ───────────────────────────────────────────────────────────────

/// One model observation: the adapter's clock and the latest sensor samples.
///
/// The adapter maps the encoder task's measurement, the IMU's yaw and the IMU's
/// raw body-motion readings into this type; the model does not depend on the
/// sensor task types. Every sample is absent until its sensor has produced one.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Observation {
    /// Monotonic time for this observation, in milliseconds.
    pub now_ms: u64,
    /// Latest absolute encoder counts, if the encoder task has produced one.
    pub encoder: Option<EncoderSample>,
    /// Latest yaw sample, if the IMU has produced one.
    pub yaw: Option<YawSample>,
    /// Latest raw body-motion sample, if the IMU has produced one.
    pub body_motion: Option<BodyMotionSample>,
}

/// The absolute counts of both encoder tracks at one instant.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EncoderSample {
    /// Left encoder count, as the 16-bit hardware counter reports it.
    pub left: u16,
    /// Right encoder count, as the 16-bit hardware counter reports it.
    pub right: u16,
    /// The sample's timestamp, in milliseconds.
    pub timestamp_ms: u64,
}

/// One yaw measurement from the IMU.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct YawSample {
    /// Yaw angle in degrees.
    pub yaw_deg: f32,
    /// The sample's timestamp, in milliseconds.
    pub timestamp_ms: u64,
}

/// One raw body-motion sample from the IMU, before gravity compensation.
///
/// The accelerometer has no calibrated form, so both vectors are the raw
/// readings in the sensor frame. The DMP roll and pitch supply the attitude for
/// the gravity reference ([`BodyMotion`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BodyMotionSample {
    /// Raw accelerometer reading in g, as `[x, y, z]` in the sensor frame.
    pub accel_g: [f32; 3],
    /// Raw gyroscope reading in degrees per second, as `[x, y, z]`.
    pub gyro_dps: [f32; 3],
    /// DMP roll angle at the sample, in degrees, for gravity compensation.
    pub roll_deg: f32,
    /// DMP pitch angle at the sample, in degrees, for gravity compensation.
    pub pitch_deg: f32,
    /// The sample's timestamp, in milliseconds.
    pub timestamp_ms: u64,
}

// ── Intent actions ────────────────────────────────────────────────────────────

/// One non-blocking action the adapter executes for an intent step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IntentAction {
    /// Command both tracks to the given speeds (-100 to +100).
    SetTracks {
        /// Left track speed.
        left: i8,
        /// Right track speed.
        right: i8,
    },
    /// Command a guard-bypassing **Correction Step** on both tracks (-100 to +100).
    ///
    /// Unlike [`SetTracks`](Self::SetTracks), the adapter routes this through the
    /// dedicated correction-step motor command, which reaches the Motor Output
    /// Stage's unshaped operation without a **Start Ramp**. Fine Correction, the
    /// straight rest heading landing and the Travel Landing's travel Correction
    /// Steps emit it.
    CorrectionStep {
        /// Left track speed.
        left: i8,
        /// Right track speed.
        right: i8,
    },
    /// Brake both tracks electrically.
    BrakeAll,
    /// Let both tracks freewheel.
    CoastAll,
    /// Sleep until the absolute deadline, then step again with a fresh observation.
    WaitUntil {
        /// Absolute deadline in milliseconds, on the same clock as `Observation::now_ms`.
        deadline_ms: u64,
    },
    /// The intent is finished.
    Finished,
}

// ── Outcome and faults ────────────────────────────────────────────────────────

/// The terminal result of a drive intent.
#[derive(Debug, Clone, PartialEq)]
pub enum DriveOutcome {
    /// The intent reached its goal.
    Completed {
        /// Command-specific telemetry.
        telemetry: CompletionTelemetry,
    },
    /// The intent stopped on a terminal fault.
    Failed {
        /// The terminal cause.
        fault: DriveFault,
        /// Command-specific telemetry.
        telemetry: CompletionTelemetry,
    },
}

/// The typed terminal cause of a failed drive intent.
///
/// The adapter turns [`DriveFault::label`] into the completion detail string;
/// the labels are wire detail and must not change.
#[derive(Debug, Clone, Copy, Eq, PartialEq)]
pub enum DriveFault {
    /// No fresh encoder sample arrived inside the timeout.
    EncoderTimeout,
    /// Encoder timestamps advanced but neither track's counts moved.
    Stall,
    /// One track moved while the other stayed still.
    EncoderAnomaly,
    /// The rotation exceeded its overall time bound.
    RotationTimeout,
    /// The correction phase overshot the target more times than allowed.
    CorrectionLimit,
    /// The correction phase ran past its timeout or could not reach Braked Rest.
    CorrectionTimeout,
    /// Every correction iteration was used without reaching tolerance.
    CorrectionExhausted,
    /// The travel landing exceeded its overall time bound or could not confirm
    /// Braked Rest inside the rest timeout.
    TravelTimeout,
    /// The straight drive's rest heading landing exceeded its overall time bound.
    HeadingTimeout,
    /// The brake or coast command did not settle to rest inside the timeout.
    SettleTimeout,
}

// ── Intent parameters, steps and the in-flight intent ─────────────────────────

/// The construction parameters of one drive intent.
///
/// This is one enum so later tickets can add the brake/coast and idle variants
/// without changing [`Intent::new`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum IntentParams {
    /// Rotate in place to an exact relative angle.
    RotateExact {
        /// Relative angle to turn, in degrees (positive magnitude).
        degrees: f32,
        /// Sign of the turn.
        direction: RotationDirection,
        /// Whether the turn happens in place or while the tracks keep moving.
        motion: RotationMotion,
        /// Directional Distance Scale used only to report accumulated track
        /// travel in telemetry and trace; it does not affect the control law.
        directional_distance_scale: DirectionalDistanceScale,
    },
    /// Drive a fixed distance, straight or along an arc.
    DriveDistance {
        /// Straight or curved distance specification.
        kind: DriveDistanceKind,
        /// Drive direction (forward or reverse).
        direction: DriveDirection,
        /// Target speed magnitude (0-100).
        speed: u8,
        /// The resolved directional encoder scales; the travel direction's
        /// scale is used for both target and reported distance.
        scale: DirectionalDistanceScale,
        /// Calibration Floor of the loaded Motor Calibration Curve, in whole
        /// percent (0 when no curve is loaded). The approach end speed and the
        /// heading-corrected track magnitudes are held at or above it.
        approach_floor: u8,
    },
    /// Drive at a speed and hold a heading until interrupted.
    ///
    /// There is no distance target, no ramp-down and no successful completion;
    /// it ends only on a fault or a cancellation.
    DriveContinuous {
        /// Drive direction (forward or reverse).
        direction: DriveDirection,
        /// Speed magnitude (0-100).
        speed: u8,
    },
    /// Brake both tracks electrically and wait for the encoder to settle.
    ///
    /// Selects the `BrakeCoast` intent state, as does [`Self::Coast`].
    Brake,
    /// Let both tracks freewheel and wait for the encoder to settle.
    ///
    /// Selects the `BrakeCoast` intent state, as does [`Self::Brake`].
    Coast,
    /// Park the robot for a fixed duration; zero completes immediately.
    Idle {
        /// How long to stay idle, in milliseconds.
        duration_ms: u64,
    },
}

/// Where a stationary `RotateExact` is between its two control layers.
#[derive(Debug, Clone, Copy, Eq, PartialEq)]
pub enum HandoffState {
    /// The coarse main phase before the Undershoot Handoff.
    Main,
    /// Fine Correction after the Undershoot Handoff.
    FineCorrection,
}

/// The outcome or current detail of a Fine Correction step.
#[derive(Debug, Clone, Copy, Eq, PartialEq)]
pub enum StepOutcome {
    /// A Correction Step is running.
    Running,
    /// The step ended because Predicted Rest reached the step's heading target.
    PredictedRestReached,
    /// The step ended after crossing the target (an overshoot).
    Overshoot,
    /// The step ended on its per-step timeout.
    Timeout,
    /// The step failed to break away inside the stall window and was braked for
    /// a retry.
    Stalled,
    /// Braked Rest confirmed convergence inside the tolerance.
    Converged,
    /// Braked Rest left a remaining error or the correction failed.
    Unconverged,
    /// The correction used its whole iteration budget.
    Exhausted,
}

/// A minimal, feature-gated snapshot of the decision behind one [`Step`].
///
/// The model never logs: when the `trace` feature is on it fills this in and the
/// adapter decides what to do with it. When the feature is off, [`Step::trace`]
/// is `None` and the model pays nothing for it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Trace {
    /// Last yaw used by the model, if a sample has been seen.
    pub yaw_deg: Option<f32>,
    /// Absolute target yaw, once the first sample has anchored it. For an arc it
    /// follows the current centreline progress while in flight and travel, and
    /// is the commanded final heading while the heading landing closes it.
    pub target_yaw_deg: Option<f32>,
    /// Signed remaining angle to the target, in degrees.
    pub remaining_deg: f32,
    /// Remaining distance to the target, in sprocket revolutions (distance intents).
    pub remaining_revs: f32,
    /// Achieved revolutions (left track sprocket), for distance intents.
    pub achieved_left_revs: f32,
    /// Achieved revolutions (right track sprocket), for distance intents.
    pub achieved_right_revs: f32,
    /// Signed heading error, in degrees, when available. A straight drive reports
    /// the DMP yaw delta from its captured reference; an arc reports the signed
    /// error in its commanded turn direction (positive means more turn in that
    /// direction).
    pub heading_error_deg: Option<f32>,
    /// Left track speed when the action carries track speeds (`SetTracks` or
    /// `CorrectionStep`).
    pub left: Option<i8>,
    /// Right track speed when the action carries track speeds (`SetTracks` or
    /// `CorrectionStep`).
    pub right: Option<i8>,
    /// Absolute deadline when the action is `WaitUntil`.
    pub deadline_ms: Option<u64>,
    /// Filtered absolute yaw rate in degrees per millisecond, when available.
    pub yaw_rate_deg_per_ms: Option<f32>,
    /// Absolute yaw the robot is predicted to rest at if it brakes now.
    pub predicted_rest_yaw_deg: Option<f32>,
    /// Filtered travel rate in sprocket revolutions per millisecond, when
    /// available.
    pub travel_rate_revs_per_ms: Option<f32>,
    /// Travel progress in sprocket revolutions the robot is predicted to rest
    /// at if it brakes now.
    pub predicted_rest_revs: Option<f32>,
    /// Latest travel stop's slip flag: encoder travel and IMU body motion
    /// disagreed on movement (a movement-vs-still diagnostic; magnitudes are
    /// logged through `travel_stop_encoder_revs` and
    /// `travel_imu_displacement_cm`).
    pub travel_slip: Option<bool>,
    /// Latest measured encoder travel through a travel brake, in sprocket
    /// revolutions.
    pub travel_stop_encoder_revs: Option<f32>,
    /// Latest logged-only accelerometer-derived travel displacement, in
    /// centimetres.
    pub travel_imu_displacement_cm: Option<f32>,
    /// Latest measured travel Step Response ratio (rest delta over predicted
    /// delta).
    pub travel_step_response: Option<f32>,
    /// Stationary rotation phase: main or Fine Correction; `None` otherwise.
    pub handoff_state: Option<HandoffState>,
    /// Zero-based index of the current or latest Correction Step (rotation or
    /// travel).
    pub correction_step: Option<u8>,
    /// The current or latest Correction Step outcome/detail (rotation or
    /// travel).
    pub step_outcome: Option<StepOutcome>,
    /// Latest measured rotation Correction Step rest delta in the step's
    /// direction, in degrees.
    pub correction_rest_delta_deg: Option<f32>,
    /// Adaptive heading target for the current or next rotation Correction Step,
    /// in degrees.
    pub correction_step_target_yaw_deg: Option<f32>,
    /// Current Correction Step effort (0-100 %), rotation or travel.
    pub correction_effort: Option<u8>,
    /// Stalled-step retries used on the current Correction Step, rotation or
    /// travel.
    pub correction_retry: Option<u8>,
    /// Whether the current or latest Correction Step has stalled and not yet
    /// broken away, rotation or travel.
    pub correction_stalled: Option<bool>,
    /// Curvature bias currently applied to the arc's nominal inner/outer track
    /// ratio, while the arc is in flight (dimensionless; positive slows the
    /// inner track to add curvature in the commanded turn direction, negative
    /// raises the inner ratio toward the outer track without inverting the
    /// turn).
    pub arc_curvature_bias: Option<f32>,
    /// Held arc heading-loop integral bias, while the arc is in flight
    /// (dimensionless).
    pub arc_integral_bias: Option<f32>,
}

/// The result of one [`Intent::step`] call.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Step {
    /// The one action the adapter executes before stepping again.
    pub action: IntentAction,
    /// The decision snapshot; `None` unless the `trace` feature is on.
    pub trace: Option<Trace>,
}

/// An in-flight drive intent.
///
/// The adapter constructs it with [`Intent::new`], repeatedly calls
/// [`Intent::step`] with a fresh [`Observation`], executes each returned
/// action and stops when the action is [`IntentAction::Finished`]. The intents
/// are private state; the adapter never matches on them.
pub struct Intent {
    /// The private intent state.
    state: IntentState,
}

/// The private intent states.
#[allow(
    clippy::large_enum_variant,
    reason = "one long-lived intent owns its fixed inline state; the no-alloc model cannot box it"
)]
enum IntentState {
    /// A precise rotation turn.
    RotateExact(rotation::RotationState),
    /// A drive to a fixed straight or curved distance.
    DriveDistance(distance::DistanceState),
    /// A drive held at a speed and heading until interrupted.
    DriveContinuous(distance::DistanceState),
    /// A brake or coast settle.
    BrakeCoast(brake_coast::BrakeCoastState),
    /// A fixed-duration park.
    Idle(idle::IdleState),
}

impl Intent {
    /// Construct an intent from its parameters with the compiled default
    /// tuning, starting at `now_ms`.
    ///
    /// Pure: it stores the start time and emits nothing. The first
    /// [`Intent::step`] emits the intent's initial action. Equivalent to
    /// [`Self::new_with_tuning`] with [`DriveTuning::DEFAULT`].
    #[must_use]
    pub const fn new(params: IntentParams, now_ms: u64) -> Self {
        Self::new_with_tuning(params, DriveTuning::DEFAULT, now_ms)
    }

    /// Construct an intent from its parameters and a resolved drive tuning,
    /// starting at `now_ms`.
    ///
    /// Pure: it stores the start time and emits nothing. The adapter passes the
    /// [`DriveTuning`] resolved from the stored calibration record (or the
    /// compiled default fallback) so the intent's calibrated paths read the
    /// robot-intrinsic values instead of the compiled constants.
    #[must_use]
    pub const fn new_with_tuning(params: IntentParams, tuning: DriveTuning, now_ms: u64) -> Self {
        let state = match params {
            IntentParams::RotateExact {
                degrees,
                direction,
                motion,
                directional_distance_scale,
            } => IntentState::RotateExact(rotation::RotationState::new(
                degrees,
                direction,
                motion,
                directional_distance_scale,
                tuning,
                now_ms,
            )),
            IntentParams::DriveDistance {
                kind,
                direction,
                speed,
                scale,
                approach_floor,
            } => IntentState::DriveDistance(distance::DistanceState::new_target(
                kind,
                direction,
                speed,
                scale,
                approach_floor,
                tuning,
                now_ms,
            )),
            IntentParams::DriveContinuous { direction, speed } => IntentState::DriveContinuous(
                distance::DistanceState::new_continuous(direction, speed, tuning, now_ms),
            ),
            IntentParams::Brake => {
                IntentState::BrakeCoast(brake_coast::BrakeCoastState::new(brake_coast::Action::Brake, now_ms))
            }
            IntentParams::Coast => {
                IntentState::BrakeCoast(brake_coast::BrakeCoastState::new(brake_coast::Action::Coast, now_ms))
            }
            IntentParams::Idle { duration_ms } => IntentState::Idle(idle::IdleState::new(duration_ms, now_ms)),
        };
        Self { state }
    }

    /// Advance the intent by one action.
    ///
    /// The adapter executes a non-blocking action (anything but `WaitUntil` and
    /// `Finished`) and calls `step` again immediately. A `WaitUntil` sleeps to
    /// the absolute deadline and then calls `step` with a fresh observation.
    #[must_use]
    pub fn step(&mut self, obs: &Observation) -> Step {
        match &mut self.state {
            IntentState::RotateExact(state) => state.step(obs),
            IntentState::DriveDistance(state) | IntentState::DriveContinuous(state) => state.step(obs),
            IntentState::BrakeCoast(state) => state.step(obs),
            IntentState::Idle(state) => state.step(obs),
        }
    }

    /// The terminal outcome, present once the `Finished` action has been emitted.
    #[must_use]
    pub fn outcome(&self) -> Option<DriveOutcome> {
        match &self.state {
            IntentState::RotateExact(state) => state.outcome(),
            IntentState::DriveDistance(state) | IntentState::DriveContinuous(state) => state.outcome(),
            IntentState::BrakeCoast(state) => state.outcome(),
            IntentState::Idle(state) => state.outcome(),
        }
    }

    /// Telemetry for the adapter to report if it cancels the intent at `now_ms`.
    ///
    /// `Cancelled` is never model output: the adapter constructs it on an
    /// interrupt and asks the model for this snapshot.
    #[must_use]
    pub fn cancellation_telemetry(&self, now_ms: u64) -> CompletionTelemetry {
        match &self.state {
            IntentState::RotateExact(state) => state.cancellation_telemetry(now_ms),
            IntentState::DriveDistance(state) | IntentState::DriveContinuous(state) => {
                state.cancellation_telemetry(now_ms)
            }
            IntentState::BrakeCoast(state) => state.cancellation_telemetry(now_ms),
            IntentState::Idle(state) => state.cancellation_telemetry(now_ms),
        }
    }
}

impl DriveFault {
    /// The exact operator-facing completion detail for this cause.
    ///
    /// These strings are wire detail and must not change: every fault is
    /// CamelCase except the lowercase settle timeout.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::EncoderTimeout => "EncoderTimeout",
            Self::Stall => "StallTimeout",
            Self::EncoderAnomaly => "EncoderAnomaly",
            Self::RotationTimeout => "RotateTimeout",
            Self::CorrectionLimit => "RotateCorrectionLimit",
            Self::CorrectionTimeout => "RotateCorrectionTimeout",
            Self::CorrectionExhausted => "CorrectionExhausted",
            Self::TravelTimeout => "TravelTimeout",
            Self::HeadingTimeout => "HeadingTimeout",
            Self::SettleTimeout => "encoder settle timeout",
        }
    }
}
