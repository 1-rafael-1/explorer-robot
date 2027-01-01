//! The distance and continuous drive control law.
//!
//! This module owns the `DriveDistance` and `DriveContinuous` intents: encoder
//! progress, the stall/encoder-timeout/anomaly checks, the speed ramp, the
//! straight in-flight heading hold and the closed-loop **Arc Heading Loop**. A
//! target straight or arc drive hands off to the shared **Travel Landing** in
//! [`crate::travel`], then closes its rest heading in place through the shared
//! heading landing in [`crate::correction`], and completes only at Braked Rest
//! inside the progress tolerance with heading within tolerance; a continuous
//! drive never completes.
//!
//! # Arc heading law
//!
//! An arc's nominal inner and outer track geometry is feed-forward only:
//!
//! - `left_arc = arc_length × left_radius / radius`
//! - `right_arc = arc_length × right_radius / radius`
//!
//! **Turn Side** names the inner track in both travel directions, so a forward
//! left arc and a reverse right arc turn counter-clockwise in the DMP yaw sense,
//! while a forward right arc and a reverse left arc turn clockwise. Progress `s`
//! is the centreline mean of both tracks' encoder revolutions (the same midpoint
//! convention as the straight drive and Distance Calibration) using the travel
//! direction's measured scale. With `s_eff = s × sprocket_circumference ×
//! ARC_DISTANCE_SCALE`, the heading target is
//! `yaw_start + σ × s_eff / radius`, signed by travel direction and Turn Side in
//! the DMP yaw sense. DMP yaw is the truth for heading: a proportional-integral
//! correction on the signed yaw error (positive means more turn in the commanded
//! direction) adjusts the nominal inner/outer ratio as a curvature bias, with a
//! clamp and anti-windup: a positive bias slows the inner track, while a
//! negative bias raises the inner ratio toward the nominal outer ratio and
//! clamps there so the inner track never outruns the outer and the commanded
//! turn direction cannot invert. The nominal track width and sprocket circumference are
//! never calibrated, and the yaw-rate estimator is fed during the arc for the
//! heading-handoff prediction and trace only, never in the in-flight law.
//!
//! # Straight lines
//!
//! Straight drives capture a heading reference on the first yaw sample and hold
//! it with a proportional heading correction, clamped by the current ramp speed.
//! A yaw sample older than the drive start is ignored, so a queued leftover can
//! never become the heading reference or feed the heading loop. On a target
//! straight drive the heading error is low-pass filtered, a
//! proportional-integral correction with anti-windup carries the steady
//! left/right differential at zero standing error, filtered yaw-rate damping
//! opposes the error's rate of change, the correction change is rate-limited
//! and a small hysteresis deadband gates the error input while the held
//! integral correction still applies; the raw yaw and heading error stay in the
//! trace. A continuous drive keeps the raw proportional law. Without a
//! fresh yaw sample the drive keeps running open-loop on the encoders; there is
//! no IMU-loss fault.
//!
//! # Landing
//!
//! A target straight or arc drive ramps down, hands off short, brakes and lands
//! its travel through the shared Travel Landing's Braked Rest, stop measurement
//! and travel Correction Steps. A drive that captured a heading reference then
//! closes its rest heading in place through the shared heading landing: the
//! straight drive against its captured reference heading, and the arc against
//! its commanded final heading `yaw_start + σ × arc_length / radius` with the
//! ±0.5° strict policy. A drive with no yaw reference runs open loop on the
//! encoders and completes at Braked Rest after the Travel Landing without a
//! heading landing.
//!
//! It is a pure step machine. It never reads a clock, starts a sensor, commands
//! a motor or allocates: every timestamp comes from the [`Observation`], and
//! every action is returned to the adapter to execute. A sleep becomes
//! [`IntentAction::WaitUntil`].

use drive_geometry::{
    SPROCKET_CIRCUMFERENCE_CM, TRACK_WIDTH_CM,
    angle::{normalize_angle_deg, yaw_delta_deg},
};
use libm::{expf, roundf};
use motor_cal::{Direction, DirectionalDistanceScale};

use crate::{
    CompletionTelemetry, DriveDirection, DriveDistanceKind, DriveFault, DriveOutcome, EncoderSample, IntentAction,
    Observation, RotationDirection, Step, StopModel, TurnDirection, YawRateEstimator, YawSample,
    correction::{Correction, FineLandingPolicy, Handoff, HandoffTimes},
    travel::{self, TravelHandoff, TravelLanding, TravelTrackSeed},
    tuning::{
        APPROACH_FLOOR_MARGIN, ARC_DISTANCE_SCALE, ARC_HEADING_TOLERANCE_DEG, ARC_IMU_KI, ARC_IMU_KP,
        ARC_MAX_CURVATURE_BIAS, ARC_PROGRESS_TOLERANCE_REVS, DriveTuning, ENCODER_ANOMALY_WINDOW_MS,
        ENCODER_TIMEOUT_MS, HEADING_LANDING_TIMEOUT_MS, MAX_SPEED, STALL_TIMEOUT_MS, STARTUP_GRACE_MS,
        STRAIGHT_HEADING_FALLBACK_TOLERANCE_DEG, STRAIGHT_HEADING_TOLERANCE_DEG,
        STRAIGHT_IMU_CORRECTION_RATE_PER_100MS, STRAIGHT_IMU_CORRECTION_SCALE, STRAIGHT_IMU_DEADBAND_ENTER_DEG,
        STRAIGHT_IMU_DEADBAND_EXIT_DEG, STRAIGHT_IMU_HEADING_FILTER_TAU_MS, STRAIGHT_IMU_MAX_CORRECTION,
        STRAIGHT_PROGRESS_TOLERANCE_REVS,
    },
    yaw_rate::PositionRateEstimator,
};

// ── Structural distance timings ──────────────────────────────────────────────

/// Distance drive control interval, and the adapter's tick, in milliseconds.
///
/// Structural timing, not a floor-tuned value; kept with the distance
/// controller rather than in [`crate::tuning`].
const CONTROL_INTERVAL_MS: u64 = 20;
/// Upper bound on the initial heading-reference wait (milliseconds).
///
/// Structural timing, not a floor-tuned value; kept with the distance
/// controller rather than in [`crate::tuning`].
const HEADING_REFERENCE_WAIT_MS: u64 = 50;
/// Poll interval inside the heading-reference wait (milliseconds).
///
/// Structural timing, not a floor-tuned value; kept with the distance
/// controller rather than in [`crate::tuning`].
const HEADING_REFERENCE_POLL_MS: u64 = 10;

// ── Pure geometry and encoder helpers ────────────────────────────────────────

/// Convert a travelled distance in centimetres into sprocket revolutions.
///
/// The scale cancels algebraically: `cm × counts/cm / (counts/cm × C) = cm / C`.
/// Keeping it in the expression ties this conversion to the same counts-per-rev
/// divisor that turns accumulated counts into revolutions, so both sides of a
/// drive use one figure.
const fn to_revs(cm: f32, counts_per_cm: f32, counts_per_rev: f32) -> f32 {
    cm * counts_per_cm / counts_per_rev
}

/// 16-bit counter delta with wraparound handling.
const fn calculate_delta_u16(current: u16, previous: u16) -> u16 {
    if current >= previous {
        current - previous
    } else {
        (u16::MAX - previous).wrapping_add(current).wrapping_add(1)
    }
}

/// Convert a speed magnitude and direction into a signed track speed.
#[allow(clippy::cast_possible_wrap)]
const fn signed_speed(speed: u8, direction: DriveDirection) -> i8 {
    let magnitude = if speed < MAX_SPEED { speed } else { MAX_SPEED } as i8;
    match direction {
        DriveDirection::Forward => magnitude,
        DriveDirection::Reverse => -magnitude,
    }
}

/// The DMP yaw sense of an arc's heading target per unit centreline progress.
///
/// DMP yaw increases counter-clockwise. Turn Side names the inner track in both
/// travel directions, so a forward left arc and a reverse right arc turn
/// counter-clockwise (`+1`), while a forward right arc and a reverse left arc
/// turn clockwise (`-1`).
const fn arc_turn_sign(direction: DriveDirection, turn: TurnDirection) -> f32 {
    match (direction, turn) {
        (DriveDirection::Forward, TurnDirection::Left) | (DriveDirection::Reverse, TurnDirection::Right) => 1.0,
        (DriveDirection::Forward, TurnDirection::Right) | (DriveDirection::Reverse, TurnDirection::Left) => -1.0,
    }
}

/// The next poll inside the heading-reference wait, never past its bound.
const fn heading_poll_deadline(now_ms: u64, deadline_ms: u64) -> u64 {
    let polled = now_ms.saturating_add(HEADING_REFERENCE_POLL_MS);
    if polled < deadline_ms { polled } else { deadline_ms }
}

// ── Step machine ─────────────────────────────────────────────────────────────

/// How a distance drive ends.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Mode {
    /// Complete when the encoder progress reaches the distance target.
    Target,
    /// Run until interrupted: no target, no completion check, no ramp-down.
    Continuous,
}

/// Where the step machine is between adapter actions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    /// The initial heading capture and track command have not been emitted yet.
    Start,
    /// Waiting for a heading sample until `deadline_ms`, then starting anyway.
    HeadingWait {
        /// Absolute end of the heading-reference wait.
        deadline_ms: u64,
    },
    /// Waiting for the next control tick at `deadline_ms`.
    Control {
        /// Absolute time at which the next control tick may begin.
        deadline_ms: u64,
    },
    /// The drive has handed off to the shared Travel Landing.
    TravelLanding,
    /// The drive has landed its travel and is closing its rest heading in place
    /// through the shared heading landing.
    HeadingLanding,
    /// The terminal `Finished` action has been emitted.
    Finished,
}

/// The per-drive straight/arc differences resolved once at construction.
///
/// Straight and arc drives share the centreline progress, approach ramp,
/// Travel Landing and heading landing; this profile carries only the values
/// that differ between them to those phases instead of re-matching
/// [`DriveDistanceKind`] at each one.
#[derive(Debug, Clone, Copy, PartialEq)]
struct TravelProfile {
    /// Progress tolerance for the trivial-drive exit and Travel Landing.
    progress_tolerance_revs: f32,
    /// Acceptance tolerance for the rest heading landing.
    heading_tolerance_deg: f32,
    /// Policy for the rest heading landing.
    heading_policy: FineLandingPolicy,
    /// Arc geometry when the drive is an arc; `None` for a straight drive.
    arc: Option<ArcProfile>,
}

impl TravelProfile {
    /// A straight drive's profile: straight progress tolerance and the quieted
    /// rest heading landing with its bounded fallback.
    const fn straight() -> Self {
        Self {
            progress_tolerance_revs: STRAIGHT_PROGRESS_TOLERANCE_REVS,
            heading_tolerance_deg: STRAIGHT_HEADING_TOLERANCE_DEG,
            heading_policy: FineLandingPolicy {
                fallback_tolerance_deg: Some(STRAIGHT_HEADING_FALLBACK_TOLERANCE_DEG),
                responsive_short_steps: true,
            },
            arc: None,
        }
    }

    /// An arc drive's profile: arc progress tolerance, the strict rest heading
    /// landing and the arc geometry for the in-flight heading target.
    const fn arc(radius_cm: f32, arc_length_cm: f32, turn_sign: f32, inner_left: bool) -> Self {
        Self {
            progress_tolerance_revs: ARC_PROGRESS_TOLERANCE_REVS,
            heading_tolerance_deg: ARC_HEADING_TOLERANCE_DEG,
            heading_policy: FineLandingPolicy::strict(),
            arc: Some(ArcProfile {
                radius_cm,
                arc_length_cm,
                turn_sign,
                inner_left,
            }),
        }
    }

    /// Whether this drive is an arc.
    const fn is_arc(&self) -> bool {
        self.arc.is_some()
    }
}

/// The arc geometry and yaw sense carried by a [`TravelProfile`].
#[derive(Debug, Clone, Copy, PartialEq)]
struct ArcProfile {
    /// Requested radius guarded against a zero divide (cm).
    radius_cm: f32,
    /// Requested centreline arc length (cm).
    arc_length_cm: f32,
    /// DMP yaw sense per unit centreline progress.
    turn_sign: f32,
    /// Whether the left track is the inner (shorter) side.
    inner_left: bool,
}

impl ArcProfile {
    /// The arc heading target for the current centreline encoder progress.
    fn target_yaw_deg(self, reference_yaw_deg: f32, progress_revs: f32) -> f32 {
        let progress_cm = progress_revs * SPROCKET_CIRCUMFERENCE_CM;
        let delta_deg = (progress_cm * ARC_DISTANCE_SCALE / self.radius_cm).to_degrees();
        normalize_angle_deg(reference_yaw_deg + self.turn_sign * delta_deg)
    }

    /// The arc's commanded final heading target `yaw_start + σ × arc_length /
    /// radius`, wrapped into (−180, 180].
    fn final_target_yaw_deg(self, reference_yaw_deg: f32) -> f32 {
        let delta_deg = (self.arc_length_cm / self.radius_cm).to_degrees();
        normalize_angle_deg(reference_yaw_deg + self.turn_sign * delta_deg)
    }

    /// Signed arc heading error in degrees: positive means the robot still needs
    /// to turn in the commanded direction.
    fn heading_error_deg(self, target_yaw_deg: f32, yaw_deg: f32) -> f32 {
        self.turn_sign * yaw_delta_deg(yaw_deg, target_yaw_deg)
    }
}

/// What one encoder read produced.
enum EncoderRead {
    /// A fresh sample with at least one moving track was accumulated.
    Progress,
    /// No fresh sample, a stale one, or a zero delta: no motor update this tick.
    NoUpdate,
    /// A terminal encoder fault was detected.
    Failed(DriveFault),
}

/// Private state of a distance or continuous intent.
pub struct DistanceState {
    /// How this drive ends: at its target, or only when interrupted.
    mode: Mode,
    /// Straight/arc differences resolved once at construction.
    profile: TravelProfile,
    /// Drive direction (forward or reverse).
    direction: DriveDirection,
    /// Base speed magnitude (0-100).
    base_speed: u8,
    /// Calibration Floor of the loaded Motor Calibration Curve, in whole
    /// percent; zero when no curve is loaded.
    approach_floor: u8,
    /// Resolved robot-intrinsic drive tuning for the calibrated paths.
    tuning: DriveTuning,
    /// Target revolutions for the left track sprocket (telemetry; arc targets
    /// are nominal-geometry feed-forward scaled by the Arc Distance Scale).
    target_left_revs: f32,
    /// Target revolutions for the right track sprocket (telemetry; arc targets
    /// are nominal-geometry feed-forward scaled by the Arc Distance Scale).
    target_right_revs: f32,
    /// Target travel progress in sprocket revolutions: the straight distance,
    /// or the arc's centreline arc length scaled by the Arc Distance Scale.
    target_progress_revs: f32,
    /// Left nominal speed scale relative to the max target (1.0 for the dominant
    /// track).
    left_ratio: f32,
    /// Right nominal speed scale relative to the max target (1.0 for the dominant
    /// track).
    right_ratio: f32,
    /// Accumulated left revolutions.
    accumulated_left_revs: f32,
    /// Accumulated right revolutions.
    accumulated_right_revs: f32,
    /// Raw encoder counts accumulated on the left track.
    accumulated_left_counts: u32,
    /// Raw encoder counts accumulated on the right track.
    accumulated_right_counts: u32,
    /// Encoder counts per sprocket revolution, from the measured counts/cm and
    /// the sprocket circumference.
    counts_per_rev: f32,
    /// IMU reference yaw captured at the first valid sample for straight-line
    /// heading control and the arc heading target.
    reference_yaw: Option<f32>,
    /// Accumulated arc curvature-bias integral (ratio, clamped to the bias
    /// clamp).
    arc_heading_integral: f32,
    /// Curvature bias currently applied to the nominal arc track ratio (ratio).
    arc_curvature_bias: f32,
    /// Yaw sample timestamp last folded into the arc heading integrator (ms).
    arc_integral_sample_ms: u64,
    /// Filtered heading error for the quieted straight target-drive correction
    /// (degrees).
    straight_heading_filtered_error_deg: f32,
    /// Accumulated integral correction for the quieted straight target-drive
    /// heading loop (speed units), clamped to the correction clamp.
    straight_heading_integral: f32,
    /// Yaw sample timestamp last folded into the straight heading filter (ms).
    straight_heading_filter_sample_ms: u64,
    /// Whether the straight heading deadband hysteresis is currently active.
    straight_heading_correction_active: bool,
    /// Rate-limited straight heading correction currently commanded (speed
    /// units).
    straight_heading_correction: f32,
    /// Control-tick time of the last straight heading correction update (ms).
    straight_heading_correction_ms: u64,
    /// Newest yaw sample seen, for telemetry and the feature-gated trace.
    last_yaw_deg: Option<f32>,
    /// Timestamp of the newest yaw sample folded into the state (milliseconds).
    last_yaw_sample_ms: u64,
    /// Last time we observed forward progress (ms).
    last_progress_ms: u64,
    /// Timestamp of the last processed encoder measurement (ms).
    last_encoder_timestamp_ms: u64,
    /// Last time we saw a new encoder measurement (ms).
    last_encoder_seen_ms: u64,
    /// Previous encoder measurement for computing deltas.
    last_encoder_measurement: Option<EncoderSample>,
    /// Absolute time of the first track command, for the startup grace.
    startup_grace_started_ms: Option<u64>,
    /// Sample timestamp of the first zero left delta in the current still run.
    left_zero_since_ms: Option<u64>,
    /// Sample timestamp of the first zero right delta in the current still run.
    right_zero_since_ms: Option<u64>,
    /// Whether the left track has produced a non-zero delta since that command.
    left_moved_since_start: bool,
    /// Whether the right track has produced a non-zero delta since that command.
    right_moved_since_start: bool,
    /// Start time (ms) used for duration telemetry.
    started_at_ms: u64,
    /// Filtered travel-rate estimator for the straight approach and handoff.
    travel_estimator: PositionRateEstimator,
    /// Observed stop behaviour used for the straight Predicted Rest handoff.
    travel_stop_model: StopModel,
    /// Filtered yaw-rate estimator carried into the straight rest heading
    /// landing.
    heading_estimator: YawRateEstimator,
    /// The Travel Landing, present once a straight drive has handed off.
    travel: Option<TravelLanding>,
    /// The shared heading landing, present once the Travel Landing has completed
    /// at Braked Rest on a drive that captured a heading reference.
    heading_landing: Option<Correction>,
    /// Where the step machine is between adapter actions.
    phase: Phase,
    /// The terminal outcome, present only once `Finished` has been emitted.
    outcome: Option<DriveOutcome>,
}

impl DistanceState {
    /// Create a target drive and precompute its targets and speed ratios.
    pub const fn new_target(
        kind: DriveDistanceKind,
        direction: DriveDirection,
        base_speed: u8,
        scales: DirectionalDistanceScale,
        approach_floor: u8,
        tuning: DriveTuning,
        started_at_ms: u64,
    ) -> Self {
        // Both tracks in one leg share the travel direction's scale; an
        // unmeasured direction resolves to nominal and never borrows the other.
        let travel = match direction {
            DriveDirection::Forward => Direction::Forward,
            DriveDirection::Reverse => Direction::Reverse,
        };
        let counts_per_cm = scales.scale(travel).counts_per_cm();
        // The target is `cm × counts/cm`; converting it to sprocket revolutions
        // divides by the counts per revolution the same scale implies. The
        // accumulated counts are divided by that same figure, so a wrong scale
        // still moves the robot the wrong distance, and no hard-coded
        // pulses-per-revolution constant remains in the drive path.
        let counts_per_rev = counts_per_cm * SPROCKET_CIRCUMFERENCE_CM;

        let (target_left_revs, target_right_revs, target_progress_revs, profile) = match kind {
            DriveDistanceKind::Straight { distance_cm } => {
                let revolutions = to_revs(distance_cm, counts_per_cm, counts_per_rev);
                (revolutions, revolutions, revolutions, TravelProfile::straight())
            }
            DriveDistanceKind::CurveArc {
                radius_cm,
                arc_length_cm,
                direction: turn,
            } => {
                let half_width = TRACK_WIDTH_CM * 0.5;
                let inner_radius = (radius_cm - half_width).max(0.0);
                let outer_radius = radius_cm + half_width;
                let (left_radius, right_radius, inner_left) = match turn {
                    TurnDirection::Left => (inner_radius, outer_radius, true),
                    TurnDirection::Right => (outer_radius, inner_radius, false),
                };
                let safe_radius = radius_cm.max(0.001);
                let left_arc_cm = arc_length_cm * (left_radius / safe_radius);
                let right_arc_cm = arc_length_cm * (right_radius / safe_radius);
                // The Arc Distance Scale divides the raw encoder progress target so
                // the commanded heading delta stays `σ × arc_length / radius`.
                let scaled_circumference = (ARC_DISTANCE_SCALE * SPROCKET_CIRCUMFERENCE_CM).max(0.001);
                let left_revs = left_arc_cm / scaled_circumference;
                let right_revs = right_arc_cm / scaled_circumference;
                let progress_revs = arc_length_cm / scaled_circumference;
                let profile =
                    TravelProfile::arc(safe_radius, arc_length_cm, arc_turn_sign(direction, turn), inner_left);
                (left_revs, right_revs, progress_revs, profile)
            }
        };

        let max_target = target_left_revs.max(target_right_revs);
        let left_ratio = if max_target > 0.0 {
            target_left_revs / max_target
        } else {
            1.0
        };
        let right_ratio = if max_target > 0.0 {
            target_right_revs / max_target
        } else {
            1.0
        };

        Self {
            mode: Mode::Target,
            profile,
            direction,
            base_speed,
            approach_floor,
            tuning,
            target_left_revs,
            target_right_revs,
            target_progress_revs,
            left_ratio,
            right_ratio,
            accumulated_left_revs: 0.0,
            accumulated_right_revs: 0.0,
            accumulated_left_counts: 0,
            accumulated_right_counts: 0,
            counts_per_rev,
            reference_yaw: None,
            arc_heading_integral: 0.0,
            arc_curvature_bias: 0.0,
            arc_integral_sample_ms: started_at_ms,
            straight_heading_filtered_error_deg: 0.0,
            straight_heading_integral: 0.0,
            straight_heading_filter_sample_ms: 0,
            straight_heading_correction_active: false,
            straight_heading_correction: 0.0,
            straight_heading_correction_ms: 0,
            last_yaw_deg: None,
            last_yaw_sample_ms: 0,
            last_progress_ms: started_at_ms,
            last_encoder_timestamp_ms: 0,
            last_encoder_seen_ms: started_at_ms,
            last_encoder_measurement: None,
            startup_grace_started_ms: None,
            left_zero_since_ms: None,
            right_zero_since_ms: None,
            left_moved_since_start: false,
            right_moved_since_start: false,
            started_at_ms,
            travel_estimator: PositionRateEstimator::new(),
            travel_stop_model: StopModel::new_with_tuning(tuning),
            heading_estimator: YawRateEstimator::new(),
            travel: None,
            heading_landing: None,
            phase: Phase::Start,
            outcome: None,
        }
    }

    /// Create a continuous drive: the straight controller with no target.
    ///
    /// Built through [`Self::new_target`] so it shares the straight controller's
    /// geometry. A continuous drive never consults the target, the progress
    /// ratios or the telemetry, so the nominal scale cannot affect any
    /// observable behaviour.
    pub const fn new_continuous(
        direction: DriveDirection,
        base_speed: u8,
        tuning: DriveTuning,
        started_at_ms: u64,
    ) -> Self {
        let mut state = Self::new_target(
            DriveDistanceKind::Straight { distance_cm: 0.0 },
            direction,
            base_speed,
            DirectionalDistanceScale::nominal(),
            0,
            tuning,
            started_at_ms,
        );
        state.mode = Mode::Continuous;
        state
    }

    /// Advance the intent one step and return the action the adapter executes.
    pub fn step(&mut self, obs: &Observation) -> Step {
        // A yaw sample timestamped before this drive began is a leftover in the
        // feedback queue, not an observation of this drive: the robot may have
        // rotated before the drive started. Drop it so it can neither become the
        // heading reference nor feed the heading loop; the model waits for a
        // fresh sample instead.
        let mut filtered = *obs;
        if filtered
            .yaw
            .is_some_and(|sample| sample.timestamp_ms < self.started_at_ms)
        {
            filtered.yaw = None;
        }
        let obs = &filtered;
        match self.phase {
            Phase::Start => self.start(obs),
            Phase::HeadingWait { deadline_ms } => self.heading_wait(obs, deadline_ms),
            Phase::Control { deadline_ms } => {
                if obs.now_ms < deadline_ms {
                    // Keep the reported/traced heading on the newest observation
                    // while waiting for the next control tick; control state is
                    // untouched until the tick itself runs.
                    self.record_yaw_sample(obs.yaw);
                    self.make_step(IntentAction::WaitUntil { deadline_ms })
                } else {
                    self.control_tick(obs)
                }
            }
            Phase::TravelLanding => self.travel_step(obs),
            Phase::HeadingLanding => self.heading_step(obs),
            Phase::Finished => self.make_step(IntentAction::Finished),
        }
    }

    /// The terminal outcome, once the `Finished` action has been emitted.
    pub fn outcome(&self) -> Option<DriveOutcome> {
        self.outcome.clone()
    }

    /// Telemetry for an intent that the adapter cancels at `now_ms`.
    pub const fn cancellation_telemetry(&self, now_ms: u64) -> CompletionTelemetry {
        self.make_telemetry(now_ms)
    }

    /// Emit the initial action: finish a trivial target, or start the tracks
    /// after waiting up to the heading-reference bound for a yaw sample.
    fn start(&mut self, obs: &Observation) -> Step {
        // Early exit for a target inside the completion tolerance: finish with
        // zero progress before any motor command.
        let tolerance = self.profile.progress_tolerance_revs;
        if self.mode == Mode::Target && self.target_progress_revs <= tolerance {
            self.outcome = Some(DriveOutcome::Completed {
                telemetry: CompletionTelemetry::DriveDistance {
                    achieved_left_revs: 0.0,
                    achieved_right_revs: 0.0,
                    achieved_left_counts: 0,
                    achieved_right_counts: 0,
                    target_left_revs: self.target_left_revs,
                    target_right_revs: self.target_right_revs,
                    reference_yaw_deg: self.reference_yaw,
                    final_yaw_deg: self.last_yaw_deg,
                    duration_ms: 0,
                },
            });
            self.phase = Phase::Finished;
            return self.make_step(IntentAction::Finished);
        }

        if let Some(sample) = obs.yaw {
            self.capture_reference(sample);
            return self.apply_initial_tracks(obs.now_ms);
        }

        let deadline_ms = self.started_at_ms.saturating_add(HEADING_REFERENCE_WAIT_MS);
        if obs.now_ms >= deadline_ms {
            return self.apply_initial_tracks(obs.now_ms);
        }

        self.phase = Phase::HeadingWait { deadline_ms };
        self.make_step(IntentAction::WaitUntil {
            deadline_ms: heading_poll_deadline(obs.now_ms, deadline_ms),
        })
    }

    /// Drain one poll of the heading-reference wait and start when it ends.
    ///
    /// The deadline is checked first, so the wait ends without reading a sample
    /// that arrives at exactly the bound; that sample is left for the first
    /// control tick.
    fn heading_wait(&mut self, obs: &Observation, deadline_ms: u64) -> Step {
        if obs.now_ms >= deadline_ms {
            return self.apply_initial_tracks(obs.now_ms);
        }

        if let Some(sample) = obs.yaw {
            self.capture_reference(sample);
            return self.apply_initial_tracks(obs.now_ms);
        }

        self.make_step(IntentAction::WaitUntil {
            deadline_ms: heading_poll_deadline(obs.now_ms, deadline_ms),
        })
    }

    /// Record the heading reference from a yaw sample.
    fn capture_reference(&mut self, sample: YawSample) {
        self.last_yaw_deg = Some(sample.yaw_deg);
        self.last_yaw_sample_ms = sample.timestamp_ms;
        self.reference_yaw = Some(sample.yaw_deg);
        self.reset_straight_heading_correction(sample.timestamp_ms);
        self.reset_arc_heading_correction(sample.timestamp_ms);
        self.heading_estimator.update(sample);
    }

    /// Reset the quieted straight heading correction when the reference is
    /// captured: the filter starts at zero error, the integral at zero
    /// correction and the commanded correction at zero.
    const fn reset_straight_heading_correction(&mut self, timestamp_ms: u64) {
        self.straight_heading_filtered_error_deg = 0.0;
        self.straight_heading_integral = 0.0;
        self.straight_heading_filter_sample_ms = timestamp_ms;
        self.straight_heading_correction_active = false;
        self.straight_heading_correction = 0.0;
        self.straight_heading_correction_ms = timestamp_ms;
    }

    /// Reset the arc heading loop when the reference is captured: the curvature
    /// bias and its integral start at zero and the integrator's sample clock
    /// starts at the reference sample.
    const fn reset_arc_heading_correction(&mut self, timestamp_ms: u64) {
        self.arc_heading_integral = 0.0;
        self.arc_curvature_bias = 0.0;
        self.arc_integral_sample_ms = timestamp_ms;
    }

    /// Command the base speed scaled by the track ratios and wait one tick.
    #[allow(clippy::cast_possible_truncation)]
    fn apply_initial_tracks(&mut self, now_ms: u64) -> Step {
        if self.startup_grace_started_ms.is_none() {
            self.startup_grace_started_ms = Some(now_ms);
        }

        let signed_base = signed_speed(self.base_speed, self.direction);
        let left = roundf(f32::from(signed_base) * self.left_ratio) as i8;
        let right = roundf(f32::from(signed_base) * self.right_ratio) as i8;

        self.phase = Phase::Control {
            deadline_ms: now_ms.saturating_add(CONTROL_INTERVAL_MS),
        };
        self.make_step(IntentAction::SetTracks { left, right })
    }

    /// Run one control tick: read encoders, finish or ramp, correct, command.
    fn control_tick(&mut self, obs: &Observation) -> Step {
        let now_ms = obs.now_ms;

        match self.read_encoder(now_ms, obs.encoder) {
            EncoderRead::Failed(fault) => {
                // Fold the terminal observation's yaw in so failure telemetry
                // records the controller's newest heading.
                self.drain_imu(obs.yaw);
                return self.fail(fault, now_ms);
            }
            EncoderRead::NoUpdate => {
                // No command is emitted on this tick, but record the newest yaw
                // for telemetry and the decision trace so the reported heading
                // keeps following observations while the drive waits without
                // encoder progress (for example during a control-phase stall).
                // Only the diagnostic yaw is updated here: folding the sample
                // into the heading-rate estimator or the arc heading loop on a
                // tick with no encoder progress would change the next control
                // tick's commands.
                self.record_yaw_sample(obs.yaw);
                let deadline_ms = now_ms.saturating_add(CONTROL_INTERVAL_MS);
                self.phase = Phase::Control { deadline_ms };
                return self.make_step(IntentAction::WaitUntil { deadline_ms });
            }
            EncoderRead::Progress => {}
        }

        // Only a target drive can finish and ramp. Straight and arc share the
        // centreline progress, the Undershoot Handoff and the approach ramp; an
        // arc's heading target follows that centreline progress.
        let base_speed = match self.mode {
            Mode::Target => {
                let remaining = self.target_progress_revs - self.progress_revs();
                if travel::should_handoff(remaining, self.travel_estimator.rate_per_ms(), self.travel_stop_model) {
                    self.drain_imu(obs.yaw);
                    self.begin_travel_landing(now_ms);
                    return self.make_step(IntentAction::BrakeAll);
                }
                travel::approach_speed(self.base_speed, remaining.max(0.0), self.approach_floor)
            }
            // No target: run at the commanded speed until an interrupt arrives.
            Mode::Continuous => self.base_speed.min(MAX_SPEED),
        };

        let latest_imu = self.drain_imu(obs.yaw);
        let signed_base = signed_speed(base_speed, self.direction);
        let (left, right) = self.apply_imu_corrections(latest_imu, signed_base, now_ms);

        let deadline_ms = now_ms.saturating_add(CONTROL_INTERVAL_MS);
        self.phase = Phase::Control { deadline_ms };
        self.make_step(IntentAction::SetTracks { left, right })
    }

    /// Read a fresh encoder sample, compute deltas and check stall and anomaly.
    fn read_encoder(&mut self, now_ms: u64, sample: Option<EncoderSample>) -> EncoderRead {
        if now_ms.saturating_sub(self.last_encoder_seen_ms) >= ENCODER_TIMEOUT_MS {
            return EncoderRead::Failed(DriveFault::EncoderTimeout);
        }

        let Some(measurement) = sample else {
            return EncoderRead::NoUpdate;
        };
        if measurement.timestamp_ms == 0 || measurement.timestamp_ms == self.last_encoder_timestamp_ms {
            return EncoderRead::NoUpdate;
        }
        self.last_encoder_timestamp_ms = measurement.timestamp_ms;
        self.last_encoder_seen_ms = now_ms;

        // Need two samples to compute deltas.
        let Some(previous) = self.last_encoder_measurement else {
            self.last_encoder_measurement = Some(measurement);
            return EncoderRead::NoUpdate;
        };

        let left_delta = calculate_delta_u16(measurement.left, previous.left);
        let right_delta = calculate_delta_u16(measurement.right, previous.right);
        self.last_encoder_measurement = Some(measurement);

        // The anomaly window is keyed on the encoder sample timestamp, not the
        // control tick: duplicate and missing samples do not advance it.
        if left_delta == 0 {
            if self.left_zero_since_ms.is_none() {
                self.left_zero_since_ms = Some(measurement.timestamp_ms);
            }
        } else {
            self.left_zero_since_ms = None;
        }
        if right_delta == 0 {
            if self.right_zero_since_ms.is_none() {
                self.right_zero_since_ms = Some(measurement.timestamp_ms);
            }
        } else {
            self.right_zero_since_ms = None;
        }

        let both_started = self.left_moved_since_start && self.right_moved_since_start;
        let grace_open = !both_started
            && self
                .startup_grace_started_ms
                .is_some_and(|start| now_ms.saturating_sub(start) < STARTUP_GRACE_MS);

        if left_delta == 0 && right_delta == 0 {
            if now_ms.saturating_sub(self.last_progress_ms) >= STALL_TIMEOUT_MS {
                return EncoderRead::Failed(DriveFault::Stall);
            }
            return EncoderRead::NoUpdate;
        }

        // Exactly one track has a zero delta. During the Start Ramp the tracks
        // can break away a sample apart; fault only once the grace has ended.
        // Once the grace is closed, a single zero sample is normal quantisation
        // at low rolling speed; fault only after the still track has been held
        // for the sustained window while the other track moves.
        if (left_delta == 0 || right_delta == 0) && !grace_open {
            let zero_since = if left_delta == 0 {
                self.left_zero_since_ms
            } else {
                self.right_zero_since_ms
            };
            let sustained = zero_since
                .is_some_and(|since| measurement.timestamp_ms.saturating_sub(since) >= ENCODER_ANOMALY_WINDOW_MS);
            if sustained {
                return EncoderRead::Failed(DriveFault::EncoderAnomaly);
            }
        }

        if left_delta != 0 {
            self.left_moved_since_start = true;
        }
        if right_delta != 0 {
            self.right_moved_since_start = true;
        }
        self.last_progress_ms = now_ms;
        self.accumulated_left_revs += f32::from(left_delta) / self.counts_per_rev;
        self.accumulated_right_revs += f32::from(right_delta) / self.counts_per_rev;
        self.accumulated_left_counts = self.accumulated_left_counts.saturating_add(u32::from(left_delta));
        self.accumulated_right_counts = self.accumulated_right_counts.saturating_add(u32::from(right_delta));

        if self.mode == Mode::Target {
            let progress = self.progress_revs();
            self.travel_estimator.update(progress, measurement.timestamp_ms);
        }

        EncoderRead::Progress
    }

    /// Record the newest yaw sample for telemetry and the decision trace only.
    ///
    /// Used by the wait paths where no control tick runs, so the reported
    /// heading stays live without feeding the heading-rate estimator or the
    /// heading loop (which would change the next commanded tracks).
    const fn record_yaw_sample(&mut self, sample: Option<YawSample>) {
        if let Some(sample) = sample {
            self.last_yaw_deg = Some(sample.yaw_deg);
            self.last_yaw_sample_ms = sample.timestamp_ms;
        }
    }

    /// Fold the newest yaw sample into the heading state.
    ///
    /// The observation carries only the newest sample, so there is nothing to
    /// drain. Returns that sample for the correction. The heading reference is
    /// captured on the first fresh sample; the yaw-rate estimator is fed for
    /// the handoff prediction and trace only.
    fn drain_imu(&mut self, sample: Option<YawSample>) -> Option<YawSample> {
        let sample = sample?;
        self.record_yaw_sample(Some(sample));

        if self.reference_yaw.is_none() {
            self.reference_yaw = Some(sample.yaw_deg);
            self.reset_straight_heading_correction(sample.timestamp_ms);
            self.reset_arc_heading_correction(sample.timestamp_ms);
        }
        self.heading_estimator.update(sample);

        Some(sample)
    }

    /// Update the arc heading loop for one control tick and return the
    /// curvature bias applied to the nominal inner/outer ratio.
    ///
    /// The bias is a proportional-integral function of the signed DMP yaw error,
    /// clamped to ±[`ARC_MAX_CURVATURE_BIAS`]. Positive bias slows the inner
    /// track to add curvature; negative bias raises the inner ratio toward the
    /// outer track and is clamped there in [`Self::apply_imu_corrections`], so
    /// the inner track can never become faster than the outer and the commanded
    /// turn direction cannot invert. The integral advances only on a fresh yaw
    /// sample timestamp, is clamped to the same bound and stops integrating
    /// further into saturation (anti-windup). The yaw-rate estimator is not part
    /// of this law.
    #[allow(clippy::cast_precision_loss)]
    fn arc_curvature_bias(&mut self, latest_imu: Option<YawSample>) -> f32 {
        let Some(reference_yaw) = self.reference_yaw else {
            return 0.0;
        };
        let Some(arc) = self.profile.arc else {
            return 0.0;
        };
        let Some(yaw_deg) = self.last_yaw_deg else {
            return self.arc_curvature_bias;
        };
        let target_yaw_deg = arc.target_yaw_deg(reference_yaw, self.progress_revs());
        let error_deg = arc.heading_error_deg(target_yaw_deg, yaw_deg);
        let max_bias = ARC_MAX_CURVATURE_BIAS;

        if let Some(sample) = latest_imu
            && sample.timestamp_ms > self.arc_integral_sample_ms
        {
            let dt_ms = sample.timestamp_ms - self.arc_integral_sample_ms;
            self.arc_integral_sample_ms = sample.timestamp_ms;
            let step = ARC_IMU_KI * error_deg * (dt_ms as f32 / 1000.0);
            let p_term = ARC_IMU_KP * error_deg;
            let saturated_high = p_term + self.arc_heading_integral >= max_bias && step > 0.0;
            let saturated_low = p_term + self.arc_heading_integral <= -max_bias && step < 0.0;
            if !saturated_high && !saturated_low {
                self.arc_heading_integral = (self.arc_heading_integral + step).clamp(-max_bias, max_bias);
            }
        }

        let bias = (ARC_IMU_KP * error_deg + self.arc_heading_integral).clamp(-max_bias, max_bias);
        self.arc_curvature_bias = bias;
        bias
    }

    /// Apply the arc curvature bias or the straight heading correction.
    ///
    /// Only a target straight drive quiets its heading correction; a continuous
    /// drive keeps the raw proportional law on the newest yaw sample.
    #[allow(clippy::cast_possible_truncation)]
    fn apply_imu_corrections(&mut self, latest_imu: Option<YawSample>, signed_base: i8, now_ms: u64) -> (i8, i8) {
        let mut left_ratio = self.left_ratio;
        let mut right_ratio = self.right_ratio;

        if let Some(arc) = self.profile.arc
            && self.reference_yaw.is_some()
        {
            let bias = self.arc_curvature_bias(latest_imu);
            // The outer track keeps its nominal ratio; the bias acts on the
            // inner ratio and clamps to `0..=outer_ratio`, so the inner track
            // can never become faster than the outer (a negative bias can
            // straighten the arc at most, never invert its turn direction).
            let inner_left = arc.inner_left;
            let (inner_ratio, outer_ratio) = if inner_left {
                (left_ratio, right_ratio)
            } else {
                (right_ratio, left_ratio)
            };
            let inner_ratio = (inner_ratio - bias).clamp(0.0, outer_ratio);
            if inner_left {
                left_ratio = inner_ratio;
                right_ratio = outer_ratio;
            } else {
                left_ratio = outer_ratio;
                right_ratio = inner_ratio;
            }
        }

        let left_speed = roundf(f32::from(signed_base) * left_ratio) as i8;
        let right_speed = roundf(f32::from(signed_base) * right_ratio) as i8;

        if !self.profile.is_arc()
            && let (Some(reference_yaw), Some(sample)) = (self.reference_yaw, latest_imu)
        {
            let heading_error = yaw_delta_deg(reference_yaw, sample.yaw_deg);
            let ramp_speed = signed_base.unsigned_abs();
            let max_correction =
                (f32::from(ramp_speed) * STRAIGHT_IMU_CORRECTION_SCALE).min(STRAIGHT_IMU_MAX_CORRECTION);
            let correction = if self.mode == Mode::Target {
                self.quieted_straight_heading_correction(sample, heading_error, max_correction, now_ms)
            } else {
                (self.tuning.straight_imu_kp * heading_error).clamp(-max_correction, max_correction)
            };
            let corrected_left = (roundf(f32::from(left_speed) + correction) as i8).clamp(-100, 100);
            let corrected_right = (roundf(f32::from(right_speed) - correction) as i8).clamp(-100, 100);
            return self.clamp_approach_floor(corrected_left, corrected_right, ramp_speed);
        }

        self.clamp_approach_floor(left_speed, right_speed, signed_base.unsigned_abs())
    }

    /// The quieted straight target-drive heading correction for one control
    /// tick, in speed units.
    ///
    /// The heading error passes through a one-pole low-pass advanced only by a
    /// fresh yaw sample's timestamp, then a small hysteresis deadband that gates
    /// the error input to both the proportional term and the integrator update.
    /// The integrator accumulates the gated filtered error over fresh-sample
    /// time, is clamped to the correction clamp and stops integrating further
    /// into saturation, so it carries the steady left/right differential at near
    /// zero error. Its held value still applies while the deadband is closed, so
    /// the loop does not zero the correction and cannot limit-cycle around the
    /// threshold. The combined proportional-integral target is clamped and the
    /// commanded correction is rate-limited so it cannot step. The trace keeps
    /// the raw heading error and yaw; only this control correction is filtered.
    #[allow(clippy::cast_precision_loss)]
    fn quieted_straight_heading_correction(
        &mut self,
        sample: YawSample,
        heading_error: f32,
        max_correction: f32,
        now_ms: u64,
    ) -> f32 {
        // Missing and duplicate samples do not advance the filter or the
        // integrator's clock.
        let mut dt_ms = 0.0_f32;
        if sample.timestamp_ms > self.straight_heading_filter_sample_ms {
            let elapsed_sample_ms = sample.timestamp_ms - self.straight_heading_filter_sample_ms;
            dt_ms = elapsed_sample_ms as f32;
            let alpha = 1.0 - expf(-dt_ms / STRAIGHT_IMU_HEADING_FILTER_TAU_MS);
            self.straight_heading_filtered_error_deg +=
                alpha * (heading_error - self.straight_heading_filtered_error_deg);
            self.straight_heading_filter_sample_ms = sample.timestamp_ms;
        }

        let magnitude = self.straight_heading_filtered_error_deg.abs();
        if self.straight_heading_correction_active {
            if magnitude < STRAIGHT_IMU_DEADBAND_EXIT_DEG {
                self.straight_heading_correction_active = false;
            }
        } else if magnitude > STRAIGHT_IMU_DEADBAND_ENTER_DEG {
            self.straight_heading_correction_active = true;
        }
        let gated_error = if self.straight_heading_correction_active {
            self.straight_heading_filtered_error_deg
        } else {
            0.0
        };

        // Derivative damping from the filtered yaw-rate estimator. The heading
        // error is `yaw − reference` (wrapped), so its rate of change is the
        // estimator's absolute yaw rate in degrees per millisecond. A negative
        // rate (yaw falling, as a positive correction turns it clockwise)
        // subtracts from the correction. The rate only changes on fresh yaw
        // samples; duplicate or missing samples leave it where it was. The term
        // is gated with the error input so a closed deadband applies only the
        // held integral correction.
        let tuning = self.tuning;
        let yaw_rate_deg_per_s = self.heading_estimator.rate_deg_per_ms().unwrap_or(0.0) * 1000.0;
        let derivative = if gated_error == 0.0 {
            0.0
        } else {
            tuning.straight_imu_kd * yaw_rate_deg_per_s
        };

        // Integrate only while the deadband passes the error, and stop
        // integrating further once the unclamped correction is saturated in the
        // direction the error would push it. The clamp bounds the held value
        // even if the speed-scaled clamp shrinks during ramp-down.
        if gated_error != 0.0 && dt_ms > 0.0 {
            let step = tuning.straight_imu_ki * gated_error * dt_ms / 1000.0;
            let unclamped = tuning.straight_imu_kp * gated_error + self.straight_heading_integral + derivative;
            let into_positive = unclamped >= max_correction && step > 0.0;
            let into_negative = unclamped <= -max_correction && step < 0.0;
            if !into_positive && !into_negative {
                self.straight_heading_integral += step;
            }
        }
        self.straight_heading_integral = self.straight_heading_integral.clamp(-max_correction, max_correction);

        let target = (tuning.straight_imu_kp * gated_error + self.straight_heading_integral + derivative)
            .clamp(-max_correction, max_correction);
        let elapsed_ms = now_ms.saturating_sub(self.straight_heading_correction_ms);
        let max_step = STRAIGHT_IMU_CORRECTION_RATE_PER_100MS * (elapsed_ms as f32) / 100.0;
        let change = (target - self.straight_heading_correction).clamp(-max_step, max_step);
        self.straight_heading_correction =
            (self.straight_heading_correction + change).clamp(-max_correction, max_correction);
        self.straight_heading_correction_ms = now_ms;
        self.straight_heading_correction
    }

    /// Hold both corrected track magnitudes at or above the approach floor plus
    /// the stall-safe margin.
    ///
    /// The lower bound is the loaded calibration floor raised by
    /// [`APPROACH_FLOOR_MARGIN`], capped by the current pre-correction command
    /// speed (the ramped or base speed passed into the heading correction) and
    /// `MAX_SPEED`. The floor is the highest Breakaway of the Motor Calibration
    /// legs, so a rolling track held exactly at it has no stall margin; the
    /// margin keeps the slower track above the breakaway knee. A drive requested
    /// below the floor is therefore not lifted to it (its command speed caps the
    /// bound), and its approach ramp may slow below the base speed without the
    /// heading correction raising it again. When heading correction pushes the
    /// slower track below the bound, both tracks are raised by the shortfall:
    /// the slower track reaches the bound and the faster track rises with it,
    /// preserving the heading correction differential. The ±100 bounds still
    /// apply.
    #[allow(clippy::cast_possible_wrap)]
    fn clamp_approach_floor(&self, left: i8, right: i8, command_speed: u8) -> (i8, i8) {
        if self.mode != Mode::Target || self.approach_floor == 0 {
            return (left, right);
        }
        let floor = self
            .approach_floor
            .saturating_add(APPROACH_FLOOR_MARGIN)
            .min(MAX_SPEED)
            .min(command_speed);
        let left_magnitude = left.unsigned_abs();
        let right_magnitude = right.unsigned_abs();
        let min_magnitude = left_magnitude.min(right_magnitude);
        if min_magnitude >= floor {
            return (left, right);
        }
        let deficit = floor - min_magnitude;
        let left_target = left_magnitude.saturating_add(deficit).min(MAX_SPEED) as i8;
        let right_target = right_magnitude.saturating_add(deficit).min(MAX_SPEED) as i8;
        let left_target = if left < 0 { -left_target } else { left_target };
        let right_target = if right < 0 { -right_target } else { right_target };
        (left_target, right_target)
    }

    /// Seed the shared Travel Landing from the drive's Undershoot Handoff.
    ///
    /// Straight and arc both close the centreline progress target; the tolerance
    /// is the straight progress tolerance or the arc progress tolerance (±2 cm).
    fn begin_travel_landing(&mut self, now_ms: u64) {
        let seed = TravelTrackSeed {
            counts_per_rev: self.counts_per_rev,
            left_revs: self.accumulated_left_revs,
            right_revs: self.accumulated_right_revs,
            left_counts: i32::try_from(self.accumulated_left_counts).unwrap_or(i32::MAX),
            right_counts: i32::try_from(self.accumulated_right_counts).unwrap_or(i32::MAX),
            last_encoder: self.last_encoder_measurement,
            last_encoder_timestamp_ms: self.last_encoder_timestamp_ms,
            last_encoder_seen_ms: self.last_encoder_seen_ms,
        };
        self.travel = Some(TravelLanding::new(TravelHandoff {
            target_revs: self.target_progress_revs,
            tolerance_revs: self.profile.progress_tolerance_revs,
            direction: self.direction,
            track: seed,
            now_ms,
            estimator: self.travel_estimator,
            stop_model: self.travel_stop_model,
            tuning: self.tuning,
        }));
        self.phase = Phase::TravelLanding;
    }

    /// Advance the Travel Landing and publish its terminal outcome.
    fn travel_step(&mut self, obs: &Observation) -> Step {
        // Keep the reported and traced heading on the newest resting yaw while
        // the landing brakes, so completion reports the Braked Rest heading.
        self.drain_imu(obs.yaw);
        let action = {
            let Some(travel) = self.travel.as_mut() else {
                return self.fail(DriveFault::TravelTimeout, obs.now_ms);
            };
            let action = travel.step(obs);
            self.accumulated_left_revs = travel.left_revs();
            self.accumulated_right_revs = travel.right_revs();
            self.accumulated_left_counts = u32::try_from(travel.left_counts().max(0)).unwrap_or(u32::MAX);
            self.accumulated_right_counts = u32::try_from(travel.right_counts().max(0)).unwrap_or(u32::MAX);
            action
        };

        if matches!(action, IntentAction::Finished) {
            let fault = self
                .travel
                .as_mut()
                .and_then(TravelLanding::take_terminal)
                .map_or(Some(DriveFault::TravelTimeout), |terminal| terminal.fault);
            return match fault {
                Some(fault) => {
                    let telemetry = self.make_telemetry(obs.now_ms);
                    self.outcome = Some(DriveOutcome::Failed { fault, telemetry });
                    self.phase = Phase::Finished;
                    self.make_step(IntentAction::Finished)
                }
                // No heading reference was ever captured: keep the open-loop
                // encoder behaviour and complete at Braked Rest.
                None if self.reference_yaw.is_none() => {
                    let telemetry = self.make_telemetry(obs.now_ms);
                    self.outcome = Some(DriveOutcome::Completed { telemetry });
                    self.phase = Phase::Finished;
                    self.make_step(IntentAction::Finished)
                }
                None => {
                    // Seed the heading landing while the brake is still latched at
                    // Braked Rest; its rest check begins before any next motor command.
                    self.begin_heading_landing(obs.now_ms);
                    self.phase = Phase::HeadingLanding;
                    self.heading_step(obs)
                }
            };
        }

        self.make_step(action)
    }

    /// Seed the shared heading landing from the drive's own state.
    ///
    /// A straight drive closes its captured reference heading with the tighter
    /// straight tolerance, bounded fallback and responsive short-step policy. An
    /// arc closes its commanded final heading `yaw_start + σ × arc_length /
    /// radius` with the ±0.5° strict policy (no fallback, rotation rate filter
    /// and stop-observation gate). The current yaw is the newest yaw at travel
    /// completion, and the direction is the yaw sense the positive remaining
    /// error points along. The estimator carries the yaw-rate history; the stop
    /// model is fresh because the travel stop model holds position stop
    /// behaviour, not yaw stop behaviour.
    fn begin_heading_landing(&mut self, now_ms: u64) {
        let Some(reference_yaw) = self.reference_yaw else {
            return;
        };
        let yaw_deg = self.last_yaw_deg.unwrap_or(reference_yaw);
        let target_yaw_deg = self
            .profile
            .arc
            .map_or(reference_yaw, |arc| arc.final_target_yaw_deg(reference_yaw));
        let residual = normalize_angle_deg(yaw_deg - target_yaw_deg);
        let direction = if residual >= 0.0 {
            RotationDirection::Clockwise
        } else {
            RotationDirection::CounterClockwise
        };
        self.heading_landing = Some(Correction::new(Handoff {
            target_yaw_deg,
            yaw_deg,
            direction,
            tolerance_deg: self.profile.heading_tolerance_deg,
            policy: self.profile.heading_policy,
            times: HandoffTimes {
                sample_ms: self.last_yaw_sample_ms,
                started_at_ms: self.started_at_ms,
                deadline_ms: now_ms.saturating_add(HEADING_LANDING_TIMEOUT_MS),
                deadline_fault: DriveFault::HeadingTimeout,
                now_ms,
            },
            estimator: self.heading_estimator,
            stop_model: StopModel::new_with_tuning(self.tuning),
            tuning: self.tuning,
        }));
    }

    /// Advance the rest heading landing and publish its terminal outcome.
    ///
    /// The heading steps are equal-and-opposite in place, so the travel track
    /// accumulators stay at the Travel Landing's values.
    fn heading_step(&mut self, obs: &Observation) -> Step {
        let (action, last_yaw, terminal) = {
            let Some(correction) = self.heading_landing.as_mut() else {
                return self.fail(DriveFault::HeadingTimeout, obs.now_ms);
            };
            let action = correction.step(obs);
            let last_yaw = correction.last_yaw();
            let terminal = if matches!(action, IntentAction::Finished) {
                correction.take_terminal()
            } else {
                None
            };
            (action, last_yaw, terminal)
        };
        self.last_yaw_deg = Some(last_yaw);

        if matches!(action, IntentAction::Finished) {
            let (fault, final_yaw_deg) = terminal.map_or((Some(DriveFault::HeadingTimeout), last_yaw), |terminal| {
                (terminal.fault, terminal.final_yaw_deg)
            });
            self.last_yaw_deg = Some(final_yaw_deg);
            let telemetry = self.make_telemetry(obs.now_ms);
            self.outcome = Some(match fault {
                Some(fault) => DriveOutcome::Failed { fault, telemetry },
                None => DriveOutcome::Completed { telemetry },
            });
            self.phase = Phase::Finished;
        }

        self.make_step(action)
    }

    /// Build the telemetry snapshot for a completion, failure or cancellation.
    const fn make_telemetry(&self, now_ms: u64) -> CompletionTelemetry {
        match self.mode {
            Mode::Target => CompletionTelemetry::DriveDistance {
                achieved_left_revs: self.accumulated_left_revs,
                achieved_right_revs: self.accumulated_right_revs,
                achieved_left_counts: self.accumulated_left_counts,
                achieved_right_counts: self.accumulated_right_counts,
                target_left_revs: self.target_left_revs,
                target_right_revs: self.target_right_revs,
                reference_yaw_deg: self.reference_yaw,
                final_yaw_deg: self.last_yaw_deg,
                duration_ms: now_ms.saturating_sub(self.started_at_ms),
            },
            Mode::Continuous => CompletionTelemetry::None,
        }
    }

    /// Compute centreline travel progress for completion, the handoff, the arc
    /// heading target and the trace.
    ///
    /// Straight and arc both use the centreline mean of both tracks, matching the
    /// midpoint counts the Distance Calibration scale is measured with.
    const fn progress_revs(&self) -> f32 {
        self.accumulated_left_revs.midpoint(self.accumulated_right_revs)
    }

    /// Record a terminal failure and emit `Finished`.
    ///
    /// The model emits no stop: the adapter's teardown stops the tracks after a
    /// terminal fault, so a fault needs no motor command here.
    fn fail(&mut self, fault: DriveFault, now_ms: u64) -> Step {
        self.outcome = Some(DriveOutcome::Failed {
            fault,
            telemetry: self.make_telemetry(now_ms),
        });
        self.phase = Phase::Finished;
        self.make_step(IntentAction::Finished)
    }

    /// Build a step, attaching a trace snapshot only when the `trace` feature is on.
    #[allow(clippy::unused_self, clippy::missing_const_for_fn)]
    fn make_step(&self, action: IntentAction) -> Step {
        #[cfg(feature = "trace")]
        {
            Step {
                action,
                trace: Some(self.trace(action)),
            }
        }
        #[cfg(not(feature = "trace"))]
        {
            Step { action, trace: None }
        }
    }

    /// The trace's target yaw and signed heading error for the current kind: a
    /// straight drive's captured reference, or the arc's in-flight progress
    /// target (or its commanded final target once the heading landing owns it).
    #[cfg(feature = "trace")]
    fn trace_target_yaw_and_error(&self, heading_landing: bool) -> (Option<f32>, Option<f32>) {
        let target_yaw_deg = self.profile.arc.map_or(self.reference_yaw, |arc| {
            self.reference_yaw.map(|reference_yaw| {
                if heading_landing {
                    arc.final_target_yaw_deg(reference_yaw)
                } else {
                    arc.target_yaw_deg(reference_yaw, self.progress_revs())
                }
            })
        });
        let heading_error_deg = match (self.profile.arc, target_yaw_deg, self.last_yaw_deg) {
            (None, Some(reference_yaw), Some(yaw_deg)) => Some(yaw_delta_deg(reference_yaw, yaw_deg)),
            (Some(arc), Some(target_yaw), Some(yaw_deg)) => Some(arc.heading_error_deg(target_yaw, yaw_deg)),
            _ => None,
        };
        (target_yaw_deg, heading_error_deg)
    }

    /// A snapshot of the decision behind `action`.
    ///
    /// Before the rest heading landing the distance intent has no remaining
    /// angle, so `remaining_deg` is zero; during it the shared heading landing
    /// supplies the remaining angle and correction fields. A straight drive's
    /// `target_yaw_deg` is its captured reference; an arc's follows its current
    /// centreline progress while in flight and travel, and its commanded final
    /// target while the heading landing closes it. The arc curvature bias and its
    /// integral are reported while the arc is in flight. The latest yaw, track
    /// speeds and wait deadline stay valid throughout.
    #[cfg(feature = "trace")]
    fn trace(&self, action: IntentAction) -> crate::Trace {
        let (left, right) = match action {
            IntentAction::SetTracks { left, right } | IntentAction::CorrectionStep { left, right } => {
                (Some(left), Some(right))
            }
            _ => (None, None),
        };
        let deadline_ms = match action {
            IntentAction::WaitUntil { deadline_ms } => Some(deadline_ms),
            _ => None,
        };
        let travel = self.travel.as_ref();
        let heading = self.heading_landing.as_ref();
        let target_kind = self.mode == Mode::Target;
        let (travel_rate_revs_per_ms, predicted_rest_revs) = match travel {
            Some(travel) => (travel.rate_revs_per_ms(), Some(travel.predicted_rest_revs())),
            None if target_kind => {
                let rate = self.travel_estimator.rate_per_ms();
                let predicted = self
                    .travel_stop_model
                    .predicted_rest_position(self.progress_revs(), rate);
                (rate, Some(predicted))
            }
            None => (None, None),
        };
        let yaw_rate_deg_per_ms = heading
            .and_then(Correction::yaw_rate_deg_per_ms)
            .or_else(|| self.profile.arc.and_then(|_| self.heading_estimator.rate_deg_per_ms()));
        let predicted_rest_yaw_deg = heading.map(Correction::predicted_rest_yaw_deg);
        let correction_step = heading.map_or_else(
            || travel.map(TravelLanding::step_index),
            |correction| Some(correction.step_index()),
        );
        let step_outcome = heading.map_or_else(
            || travel.and_then(TravelLanding::step_outcome),
            Correction::step_outcome,
        );
        let correction_effort = heading.map_or_else(
            || travel.map(TravelLanding::effort),
            |correction| Some(correction.effort()),
        );
        let correction_retry = heading.map_or_else(
            || travel.map(TravelLanding::retry),
            |correction| Some(correction.retry()),
        );
        let correction_stalled = heading.map_or_else(
            || travel.map(TravelLanding::stalled),
            |correction| Some(correction.stalled()),
        );

        let (target_yaw_deg, heading_error_deg) = self.trace_target_yaw_and_error(heading.is_some());
        let arc_in_flight = self.profile.is_arc()
            && matches!(
                self.phase,
                Phase::Start | Phase::HeadingWait { .. } | Phase::Control { .. }
            );

        crate::Trace {
            yaw_deg: self.last_yaw_deg,
            target_yaw_deg,
            remaining_deg: heading.map_or(0.0, Correction::remaining_deg),
            remaining_revs: match self.mode {
                Mode::Target => (self.target_progress_revs - self.progress_revs()).max(0.0),
                Mode::Continuous => 0.0,
            },
            achieved_left_revs: self.accumulated_left_revs,
            achieved_right_revs: self.accumulated_right_revs,
            heading_error_deg,
            left,
            right,
            deadline_ms,
            yaw_rate_deg_per_ms,
            predicted_rest_yaw_deg,
            travel_rate_revs_per_ms,
            predicted_rest_revs,
            travel_slip: travel.and_then(TravelLanding::slip),
            travel_stop_encoder_revs: travel.and_then(TravelLanding::stop_encoder_revs),
            travel_imu_displacement_cm: travel.and_then(TravelLanding::imu_displacement_cm),
            travel_step_response: travel.and_then(TravelLanding::step_response),
            handoff_state: None,
            correction_step,
            step_outcome,
            correction_rest_delta_deg: heading.and_then(Correction::rest_delta_deg),
            correction_step_target_yaw_deg: heading.map(Correction::step_target_yaw_deg),
            correction_effort,
            correction_retry,
            correction_stalled,
            arc_curvature_bias: arc_in_flight.then_some(self.arc_curvature_bias),
            arc_integral_bias: arc_in_flight.then_some(self.arc_heading_integral),
        }
    }
}
