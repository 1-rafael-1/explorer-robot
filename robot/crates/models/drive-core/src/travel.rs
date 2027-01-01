//! The shared **Travel Landing**: straight and arc travel's end-of-drive phase.
//!
//! A travelling drive ramps down along the remaining distance to a low rolling
//! speed and brakes short through an **Undershoot Handoff** using **Predicted
//! Rest** plus a margin. **Braked Rest** is confirmed from the body — the
//! gravity-referenced accelerometer and quiet gyro of [`BodyMotion`] — never
//! from encoder silence alone.
//!
//! The stop is measured from the encoder travel through the brake while the IMU
//! is the motion and slip truth. A disagreement raises a slip flag and the
//! accelerometer-derived displacement is recorded for the trace; neither ever
//! enters the control loop. Encoders remain the distance measure.
//!
//! Travel **Correction Steps** then close the remaining gap from rest, both
//! tracks moving together in the travel direction through the guard-bypassing
//! [`IntentAction::CorrectionStep`] action. They share the rotation step's
//! adaptive start effort, stall-retry ladder, iteration bound, Step Response
//! adaptation and exhaustion faults. Every step ends on Predicted Rest,
//! confirms Braked Rest and adapts the next step from its measured Step
//! Response; a reversal happens only when the resting progress has genuinely
//! overshot the target.
//!
//! Everything learned is local to this stop and this drive: the stop model and
//! response gain are created on the handoff and dropped with the intent. No
//! state is carried across commands, drives or floors.
//!
//! The module is pure. It reads only the [`Observation`], never reads a clock,
//! starts a sensor, commands a motor or allocates, and returns [`IntentAction`]s
//! for the adapter to execute. A sleep becomes [`IntentAction::WaitUntil`].

use libm::roundf;

use crate::{
    BodyMotion, DriveDirection, DriveFault, EncoderSample, IntentAction, Observation, StepOutcome, StopModel,
    body_motion::gravity_residual_g,
    correction::{
        MAX_ITERATIONS, MAX_RESPONSE_GAIN, MIN_RESPONSE_GAIN, POLL_INTERVAL_MS, RESPONSE_GAIN_ALPHA, REST_POLL_MS,
        REST_TIMEOUT_MS, REST_WINDOW_MS, STALL_WINDOW_MS, STEP_SPEED_MAX, STEP_SPEED_RETRY_STEP, STEP_SPEED_START,
        STEP_TIMEOUT_MS, start_effort_for_step_response,
    },
    yaw_rate::PositionRateEstimator,
};

// ── Travel Landing constants ──────────────────────────────────────────────────

/// Distance drive ramp-down begins when remaining revolutions drop below this
/// value (about 14.3 cm at the nominal sprocket circumference).
///
/// Provisional: tuned from the straight untethered captures. The original 0.25
/// rev window handed off while still at 43-69 % commanded speed; 0.75 rev gives
/// the approach room to reach [`APPROACH_END_SPEED`] before the Undershoot
/// Handoff.
const RAMP_DOWN_START_REVS: f32 = 0.75;
/// Low rolling speed held at the end of the approach ramp (0-100 %).
///
/// Provisional: tuned from the straight untethered captures. The drivetrain is
/// already rolling, so the breakaway floor does not set this speed; it is low
/// enough to shrink the stop distance and its surface-dependent spread.
const APPROACH_END_SPEED: u8 = 15;
/// Maximum speed clamp for distance driving (0-100 %).
const MAX_SPEED: u8 = 100;
/// Margin by which the Undershoot Handoff leaves the robot short of the target
/// (sprocket revolutions).
///
/// Provisional: tuned from the straight untethered captures.
const HANDOFF_MARGIN_REVS: f32 = 0.03;
/// Straight progress tolerance (sprocket revolutions, about 0.19 cm).
///
/// Provisional: the straight drive's own tuned landing tolerance.
pub const STRAIGHT_PROGRESS_TOLERANCE_REVS: f32 = 0.01;
/// Overall time bound of a Travel Landing from its handoff brake (ms).
///
/// Provisional: bounds the braked rests and Correction Steps together.
const LANDING_TIMEOUT_MS: u64 = 8_000;
/// Smallest predicted step delta used to observe a travel Step Response
/// (sprocket revolutions).
const MIN_PREDICTED_STEP_DELTA_REVS: f32 = 0.000_5;
/// Minimum filtered travel-rate magnitude that counts as motion onset
/// (sprocket revolutions per millisecond).
///
/// Provisional: about 3.8 cm/s at the nominal sprocket circumference, well
/// above quantisation noise and below the slowest rolling correction step.
const MOTION_ONSET_RATE_REVS_PER_MS: f32 = 0.000_2;
/// Encoder travel through a stop that counts as movement (sprocket
/// revolutions).
const STOP_ENCODER_MOVEMENT_REVS: f32 = 0.001;
/// Standard gravity (m/s²) for the logged-only accelerometer displacement.
const GRAVITY_MPS2: f32 = 9.806_65;
/// Longest body-motion sample gap used to integrate displacement (ms).
const MAX_IMU_INTEGRATION_GAP_MS: u64 = 200;

// ── Shared approach helpers ───────────────────────────────────────────────────

/// Compute the ramp-down speed for a travel drive approaching its target.
///
/// The ramp end speed is the low rolling approach speed, raised to the loaded
/// calibration floor when that floor is higher so the slowest approach keeps
/// the Motor Calibration Curve and Direction Speed Trim in force.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
pub fn approach_speed(base_speed: u8, remaining_revs: f32, approach_floor: u8) -> u8 {
    if remaining_revs <= RAMP_DOWN_START_REVS {
        let factor = (remaining_revs / RAMP_DOWN_START_REVS).clamp(0.0, 1.0);
        let scaled = roundf(f32::from(base_speed) * factor) as u8;
        let end_speed = APPROACH_END_SPEED.max(approach_floor).min(MAX_SPEED);
        scaled.clamp(end_speed, MAX_SPEED)
    } else {
        base_speed.min(MAX_SPEED)
    }
}

/// Whether a travel drive should brake now for its Undershoot Handoff.
///
/// The handoff triggers once Predicted Rest's remaining distance is within the
/// margin, so the robot rests short on every surface; it also triggers when the
/// current remaining distance is already inside the margin. A moving drive
/// never reverses at speed.
pub fn should_handoff(remaining_revs: f32, rate_revs_per_ms: Option<f32>, stop_model: StopModel) -> bool {
    if remaining_revs <= HANDOFF_MARGIN_REVS {
        return true;
    }
    let rate_toward = rate_revs_per_ms.unwrap_or(0.0);
    let predicted_remaining = remaining_revs - rate_toward * stop_model.stop_time_ms();
    predicted_remaining <= HANDOFF_MARGIN_REVS
}

// ── Pure track progress helpers ───────────────────────────────────────────────

/// Which track-progress measure the Travel Landing closes.
///
/// Straight and arc both close the centreline mean of the two tracks, matching
/// the midpoint counts convention the Distance Calibration scale uses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProgressMeasure {
    /// The centreline mean of both tracks.
    Centerline,
}

impl ProgressMeasure {
    /// Combine the two tracks' accumulated revolutions into travel progress.
    const fn progress(self, left_revs: f32, right_revs: f32) -> f32 {
        match self {
            Self::Centerline => left_revs.midpoint(right_revs),
        }
    }
}

/// 16-bit counter delta with wraparound handling.
const fn encoder_delta_u16(current: u16, previous: u16) -> u16 {
    if current >= previous {
        current - previous
    } else {
        (u16::MAX - previous).wrapping_add(current).wrapping_add(1)
    }
}

/// The seed state of a track-progress accumulator at the handoff.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TravelTrackSeed {
    /// Encoder counts per sprocket revolution.
    pub counts_per_rev: f32,
    /// Progress measure used for `remaining`.
    pub measure: ProgressMeasure,
    /// Accumulated left revolutions at the handoff.
    pub left_revs: f32,
    /// Accumulated right revolutions at the handoff.
    pub right_revs: f32,
    /// Signed accumulated left pulse counts at the handoff.
    pub left_counts: i32,
    /// Signed accumulated right pulse counts at the handoff.
    pub right_counts: i32,
    /// Last consumed encoder sample at the handoff.
    pub last_encoder: Option<EncoderSample>,
    /// Timestamp of the last consumed encoder sample.
    pub last_encoder_timestamp_ms: u64,
    /// Adapter clock when an encoder sample was last seen.
    pub last_encoder_seen_ms: u64,
}

/// The timestamp carried from the owning phase into the Travel Landing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TravelHandoffTimes {
    /// Absolute handoff brake time in milliseconds.
    pub now_ms: u64,
}

/// The seam state handed to the Travel Landing at the Undershoot Handoff.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TravelHandoff {
    /// Target progress in sprocket revolutions along the travel direction.
    pub target_revs: f32,
    /// Progress tolerance in sprocket revolutions.
    pub tolerance_revs: f32,
    /// Travel direction (forward or reverse).
    pub direction: DriveDirection,
    /// Track-progress accumulator seed.
    pub track: TravelTrackSeed,
    /// Timestamps carried across the handoff.
    pub times: TravelHandoffTimes,
    /// Filtered travel-rate estimator carried over from the approach.
    pub estimator: PositionRateEstimator,
    /// Observed stop model carried over from the approach.
    pub stop_model: StopModel,
}

/// The terminal result the Travel Landing hands to the owning phase.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TravelTerminal {
    /// The failure that ended the landing, or `None` on completion.
    pub fault: Option<DriveFault>,
}

/// The encoder progress accumulator used through the landing.
#[derive(Debug, Clone, Copy, PartialEq)]
struct TravelTrack {
    /// Encoder counts per sprocket revolution.
    counts_per_rev: f32,
    /// Progress measure used for `remaining`.
    measure: ProgressMeasure,
    /// Net left revolutions along the travel direction.
    left_revs: f32,
    /// Net right revolutions along the travel direction.
    right_revs: f32,
    /// Net signed left pulse counts along the travel direction.
    left_counts: i32,
    /// Net signed right pulse counts along the travel direction.
    right_counts: i32,
    /// Previous encoder sample for computing deltas.
    last_encoder: Option<EncoderSample>,
    /// Timestamp of the last processed encoder measurement (ms).
    last_encoder_timestamp_ms: u64,
    /// Last time a fresh encoder sample was seen (ms).
    last_encoder_seen_ms: u64,
    /// Sign of the current commanded motion relative to the travel direction.
    command_sign: i8,
}

impl TravelTrack {
    /// Build the landing's accumulator from the handoff seed.
    const fn new(seed: TravelTrackSeed) -> Self {
        Self {
            counts_per_rev: seed.counts_per_rev,
            measure: seed.measure,
            left_revs: seed.left_revs,
            right_revs: seed.right_revs,
            left_counts: seed.left_counts,
            right_counts: seed.right_counts,
            last_encoder: seed.last_encoder,
            last_encoder_timestamp_ms: seed.last_encoder_timestamp_ms,
            last_encoder_seen_ms: seed.last_encoder_seen_ms,
            command_sign: 1,
        }
    }

    /// Current travel progress in sprocket revolutions.
    const fn progress(&self) -> f32 {
        self.measure.progress(self.left_revs, self.right_revs)
    }

    /// Absorb a fresh encoder sample and update progress and net counts.
    fn absorb(&mut self, now_ms: u64, sample: Option<EncoderSample>) -> EncoderAbsorb {
        if let Some(measurement) = sample
            && measurement.timestamp_ms != 0
            && measurement.timestamp_ms > self.last_encoder_timestamp_ms
        {
            self.last_encoder_timestamp_ms = measurement.timestamp_ms;
            self.last_encoder_seen_ms = now_ms;
            if let Some(previous) = self.last_encoder {
                let left_delta = encoder_delta_u16(measurement.left, previous.left);
                let right_delta = encoder_delta_u16(measurement.right, previous.right);
                let sign_f = f32::from(self.command_sign);
                if self.counts_per_rev > 0.0 && self.counts_per_rev.is_finite() {
                    self.left_revs += sign_f * f32::from(left_delta) / self.counts_per_rev;
                    self.right_revs += sign_f * f32::from(right_delta) / self.counts_per_rev;
                }
                self.left_counts = self
                    .left_counts
                    .saturating_add(i32::from(self.command_sign) * i32::from(left_delta));
                self.right_counts = self
                    .right_counts
                    .saturating_add(i32::from(self.command_sign) * i32::from(right_delta));
            }
            self.last_encoder = Some(measurement);
            return EncoderAbsorb::Fresh(measurement.timestamp_ms);
        }

        if now_ms.saturating_sub(self.last_encoder_seen_ms) >= ENCODER_TIMEOUT_MS {
            EncoderAbsorb::TimedOut
        } else {
            EncoderAbsorb::NoUpdate
        }
    }
}

/// Encoder timeout for the landing, matching the distance controller's bound.
const ENCODER_TIMEOUT_MS: u64 = 300;

/// What one landing encoder read produced.
enum EncoderAbsorb {
    /// A fresh sample was consumed, with its timestamp.
    Fresh(u64),
    /// No fresh sample yet and the timeout has not expired.
    NoUpdate,
    /// No fresh sample arrived inside the timeout.
    TimedOut,
}

// ── Phase machine ─────────────────────────────────────────────────────────────

/// What to do once a Braked Rest check confirms rest.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RestPurpose {
    /// The initial rest after the Undershoot Handoff.
    Handoff,
    /// The rest after a step that ran to a normal, overshoot or timeout end.
    AfterStep,
    /// The rest after a stalled step, before retrying at a higher effort.
    StallRetry,
    /// The rest after a stalled step at the effort bound, before failing.
    StallExhausted,
}

/// Where the Travel Landing is between adapter actions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    /// Brake is latched; waiting for body stillness to confirm Braked Rest until
    /// `deadline_ms`.
    Rest {
        /// Absolute time at which the braked rest check times out.
        deadline_ms: u64,
        /// What the rest check does once it confirms.
        purpose: RestPurpose,
    },
    /// Check convergence, then emit a Correction Step or finish.
    IterationEntry,
    /// A Correction Step runs until `deadline_ms`; a fresh sample may end it
    /// once motion onset has occurred and Predicted Rest reaches the step target,
    /// while no motion onset by `stall_deadline_ms` retries the step.
    Step {
        /// Absolute per-step timeout.
        deadline_ms: u64,
        /// Absolute time at which a step with no motion onset is stalled.
        stall_deadline_ms: u64,
        /// Error sign the step started with, for overshoot detection.
        sign: i8,
        /// Whether motion onset has been seen in this step.
        motion_onset: bool,
    },
    /// `Finished` has been emitted.
    Finished,
}

/// The brake-time progress and rate of a stop waiting for rest.
#[derive(Debug, Clone, Copy, PartialEq)]
struct StopObservation {
    /// Travel progress at the brake command, in revolutions.
    progress_revs: f32,
    /// Filtered travel rate at the brake command, in revolutions per ms.
    rate_revs_per_ms: Option<f32>,
}

/// One Correction Step's start state and predicted delta.
#[derive(Debug, Clone, Copy, PartialEq)]
struct StepResponse {
    /// Error sign the step ran with (`+1` along the travel direction, `-1`
    /// reversed).
    sign: i8,
    /// Signed remaining distance when the step started, in revolutions.
    start_remaining: f32,
    /// Predicted rest delta in the step's direction at the brake, in
    /// revolutions.
    expected_delta: f32,
    /// Whether the step broke away and its prediction can adapt the gain.
    adapt: bool,
}

/// The logged-only double integration of the gravity-referenced accelerometer
/// through one stop.
#[derive(Debug, Clone, Copy, PartialEq)]
struct ImuStopIntegration {
    /// Last integrated sample timestamp (ms).
    last_ms: Option<u64>,
    /// Integrated velocity along the travel direction (m/s).
    velocity_mps: f32,
    /// Integrated displacement along the travel direction (m).
    displacement_m: f32,
}

impl ImuStopIntegration {
    /// Start a fresh stop integration.
    const fn new() -> Self {
        Self {
            last_ms: None,
            velocity_mps: 0.0,
            displacement_m: 0.0,
        }
    }

    /// Integrate one gravity-referenced along-travel acceleration sample.
    ///
    /// A sample that reads as still is a braked rest, so the integrated
    /// velocity is cleared after that interval instead of carrying a fictional
    /// constant velocity through rest.
    #[allow(clippy::cast_precision_loss)]
    fn observe(&mut self, timestamp_ms: u64, accel_mps2: f32, body_still: bool) {
        if let Some(previous_ms) = self.last_ms {
            let elapsed_ms = timestamp_ms.saturating_sub(previous_ms);
            if elapsed_ms > 0 && elapsed_ms <= MAX_IMU_INTEGRATION_GAP_MS {
                let dt = elapsed_ms as f32 / 1_000.0;
                let displacement_delta = self.velocity_mps * dt + 0.5 * accel_mps2 * dt * dt;
                self.velocity_mps += accel_mps2 * dt;
                self.displacement_m += displacement_delta;
            }
        }
        if body_still {
            self.velocity_mps = 0.0;
        }
        self.last_ms = Some(timestamp_ms);
    }

    /// Logged displacement in centimetres.
    const fn displacement_cm(&self) -> f32 {
        self.displacement_m * 100.0
    }
}

/// What one fresh body-motion sample said while braked.
enum RestBody {
    /// The body is still.
    Still {
        /// Sample timestamp in milliseconds.
        sample_ms: u64,
    },
    /// The body is moving.
    Moving,
    /// No fresh, valid sample arrived.
    Missing,
}

/// The Travel Landing phase machine.
pub struct TravelLanding {
    /// Target progress in sprocket revolutions.
    target_revs: f32,
    /// Progress tolerance in sprocket revolutions.
    tolerance_revs: f32,
    /// Travel direction (forward or reverse).
    direction: DriveDirection,
    /// Track-progress accumulator.
    track: TravelTrack,
    /// Absolute deadline of the landing phase.
    landing_deadline_ms: u64,
    /// Zero-based index of the current or latest Correction Step.
    iteration: u8,
    /// Sample time that anchored the current braked-rest window.
    rest_anchor_ms: Option<u64>,
    /// The terminal result, present once the landing has finished.
    terminal: Option<TravelTerminal>,
    /// Where the phase machine is between adapter actions.
    phase: Phase,
    /// Filtered travel-rate estimator carried over from the approach.
    estimator: PositionRateEstimator,
    /// Observed stop behaviour used for Predicted Rest and local adaptation.
    stop_model: StopModel,
    /// The stop whose resting progress has not been observed yet.
    pending_stop: Option<StopObservation>,
    /// The last step's start state and predicted delta, awaiting its rest delta.
    pending_step: Option<StepResponse>,
    /// Timestamp of the newest consumed body-motion sample.
    last_body_motion_timestamp_ms: u64,
    /// Whether any fresh body-motion sample during the current stop read as
    /// moving.
    stop_body_moved: bool,
    /// Logged-only accelerometer double integration through the current stop.
    imu_integration: ImuStopIntegration,
    /// Latest measured encoder travel through a brake (revolutions).
    last_stop_encoder_revs: Option<f32>,
    /// Latest logged-only accelerometer-derived displacement (cm).
    last_imu_displacement_cm: Option<f32>,
    /// Latest stop's slip flag: encoder travel and body motion disagreed.
    last_slip: Option<bool>,
    /// Latest valid travel Step Response ratio.
    last_step_response: Option<f32>,
    /// Active response gain, bounded to `MIN_RESPONSE_GAIN`..`MAX_RESPONSE_GAIN`.
    response_gain: f32,
    /// Adaptive start effort for the next Correction Step.
    step_start_effort: u8,
    /// Signed remaining-distance target for the current or next Correction Step.
    step_target_error: f32,
    /// Signed remaining distance when the current step started, in revolutions.
    step_start_remaining: f32,
    /// Current Correction Step effort (0-100 %).
    effort: u8,
    /// Stalled-step retries used on the current Correction Step.
    retry: u8,
    /// Whether the current or latest step has stalled and not yet broken away.
    stalled: bool,
    /// Current or latest Correction Step outcome/detail.
    step_outcome: Option<StepOutcome>,
}

impl TravelLanding {
    /// Seed the Travel Landing from the Undershoot Handoff.
    #[must_use]
    pub const fn new(handoff: TravelHandoff) -> Self {
        let TravelHandoff {
            target_revs,
            tolerance_revs,
            direction,
            track,
            times,
            estimator,
            stop_model,
        } = handoff;
        let track = TravelTrack::new(track);
        let progress = track.progress();
        let brake_rate = estimator.rate_per_ms();
        Self {
            target_revs,
            tolerance_revs,
            direction,
            track,
            landing_deadline_ms: times.now_ms.saturating_add(LANDING_TIMEOUT_MS),
            iteration: 0,
            rest_anchor_ms: None,
            terminal: None,
            phase: Phase::Rest {
                deadline_ms: times.now_ms.saturating_add(REST_TIMEOUT_MS),
                purpose: RestPurpose::Handoff,
            },
            estimator,
            stop_model,
            pending_stop: Some(StopObservation {
                progress_revs: progress,
                rate_revs_per_ms: brake_rate,
            }),
            pending_step: None,
            last_body_motion_timestamp_ms: 0,
            stop_body_moved: false,
            imu_integration: ImuStopIntegration::new(),
            last_stop_encoder_revs: None,
            last_imu_displacement_cm: None,
            last_slip: None,
            last_step_response: None,
            response_gain: MIN_RESPONSE_GAIN,
            step_start_effort: STEP_SPEED_START,
            step_target_error: 0.0,
            step_start_remaining: 0.0,
            effort: STEP_SPEED_START,
            retry: 0,
            stalled: false,
            step_outcome: None,
        }
    }

    /// Advance the Travel Landing by one action.
    pub fn step(&mut self, obs: &Observation) -> IntentAction {
        if matches!(self.phase, Phase::Finished) {
            return IntentAction::Finished;
        }
        if obs.now_ms > self.landing_deadline_ms {
            return self.fail_overall_timeout();
        }

        match self.absorb_encoder(obs) {
            EncoderAbsorb::TimedOut => return self.fail_encoder_timeout(),
            EncoderAbsorb::Fresh(timestamp_ms) => {
                let progress = self.track.progress();
                self.estimator.update(progress, timestamp_ms);
            }
            EncoderAbsorb::NoUpdate => {}
        }

        loop {
            match self.phase {
                Phase::Rest { deadline_ms, purpose } => {
                    if let Some(action) = self.rest_action(obs, deadline_ms, purpose) {
                        return action;
                    }
                }
                Phase::IterationEntry => {
                    if self.converged() {
                        self.complete();
                        return IntentAction::Finished;
                    }

                    self.retry = 0;
                    self.effort = self.step_start_effort;
                    self.stalled = false;
                    let sign = self.error_sign();
                    self.set_step_target(sign);
                    return self.begin_step(obs.now_ms, sign);
                }
                Phase::Step {
                    deadline_ms,
                    stall_deadline_ms,
                    sign,
                    motion_onset,
                } => {
                    return self.step_action(obs, deadline_ms, stall_deadline_ms, sign, motion_onset);
                }
                Phase::Finished => return IntentAction::Finished,
            }
        }
    }

    /// Absorb the observation's encoder sample into the track accumulator.
    fn absorb_encoder(&mut self, obs: &Observation) -> EncoderAbsorb {
        self.track.absorb(obs.now_ms, obs.encoder)
    }

    /// Advance the braked rest check, returning the adapter action or `None`
    /// when rest is confirmed and the purpose continues inside this call.
    fn rest_action(&mut self, obs: &Observation, deadline_ms: u64, purpose: RestPurpose) -> Option<IntentAction> {
        match self.absorb_rest_body(obs) {
            RestBody::Still { sample_ms } => {
                if let Some(anchor_ms) = self.rest_anchor_ms
                    && sample_ms.saturating_sub(anchor_ms) >= REST_WINDOW_MS
                {
                    self.rest_anchor_ms = Some(sample_ms);
                    self.confirm_rest();
                    self.measure_step_response();
                    if matches!(purpose, RestPurpose::StallRetry | RestPurpose::StallExhausted) && self.converged() {
                        self.complete();
                        return Some(IntentAction::Finished);
                    }
                    match purpose {
                        RestPurpose::Handoff => {
                            self.phase = Phase::IterationEntry;
                            return None;
                        }
                        RestPurpose::AfterStep => {
                            if self.converged() {
                                self.complete();
                                return Some(IntentAction::Finished);
                            }
                            self.iteration = self.iteration.saturating_add(1);
                            if self.iteration >= MAX_ITERATIONS {
                                self.exhaust();
                                return Some(IntentAction::Finished);
                            }
                            self.phase = Phase::IterationEntry;
                            return None;
                        }
                        RestPurpose::StallRetry => {
                            self.retry = self.retry.saturating_add(1);
                            self.effort = self.effort.saturating_add(STEP_SPEED_RETRY_STEP).min(STEP_SPEED_MAX);
                            let sign = self.error_sign();
                            self.set_step_target(sign);
                            return Some(self.begin_step(obs.now_ms, sign));
                        }
                        RestPurpose::StallExhausted => {
                            self.step_outcome = Some(StepOutcome::Exhausted);
                            self.fail(DriveFault::CorrectionExhausted);
                            return Some(IntentAction::Finished);
                        }
                    }
                } else if self.rest_anchor_ms.is_none() {
                    self.rest_anchor_ms = Some(sample_ms);
                }
            }
            RestBody::Moving => {
                self.stop_body_moved = true;
                self.rest_anchor_ms = None;
            }
            RestBody::Missing => {
                self.rest_anchor_ms = None;
            }
        }

        if obs.now_ms >= deadline_ms {
            self.fail(DriveFault::TravelTimeout);
            return Some(IntentAction::Finished);
        }

        let next_deadline = obs.now_ms.saturating_add(REST_POLL_MS).min(deadline_ms);
        Some(IntentAction::WaitUntil {
            deadline_ms: next_deadline,
        })
    }

    /// Consume a fresh body-motion sample while braked.
    fn absorb_rest_body(&mut self, obs: &Observation) -> RestBody {
        let Some(sample) = obs.body_motion else {
            return RestBody::Missing;
        };
        if sample.timestamp_ms == 0 || sample.timestamp_ms <= self.last_body_motion_timestamp_ms {
            return RestBody::Missing;
        }
        self.last_body_motion_timestamp_ms = sample.timestamp_ms;
        let Some(motion) = BodyMotion::from_observation(obs) else {
            return RestBody::Missing;
        };
        let body_still = motion.is_still();
        if let Some(residual) = gravity_residual_g(sample) {
            let travel_sign = match self.direction {
                DriveDirection::Forward => 1.0,
                DriveDirection::Reverse => -1.0,
            };
            let accel_mps2 = residual[0] * travel_sign * GRAVITY_MPS2;
            self.imu_integration
                .observe(sample.timestamp_ms, accel_mps2, body_still);
        }
        if body_still {
            RestBody::Still {
                sample_ms: sample.timestamp_ms,
            }
        } else {
            RestBody::Moving
        }
    }

    /// Consume a fresh body-motion sample while a Correction Step runs.
    ///
    /// Returns whether the body read as moving, which counts as motion onset.
    fn absorb_step_body(&mut self, obs: &Observation) -> Option<bool> {
        let sample = obs.body_motion?;
        if sample.timestamp_ms == 0 || sample.timestamp_ms <= self.last_body_motion_timestamp_ms {
            return None;
        }
        self.last_body_motion_timestamp_ms = sample.timestamp_ms;
        let motion = BodyMotion::from_observation(obs)?;
        Some(!motion.is_still())
    }

    /// Observe the stop that just reached rest and reset the estimator's motion
    /// state for the next step.
    fn confirm_rest(&mut self) {
        let rest_progress = self.track.progress();
        self.last_imu_displacement_cm = Some(self.imu_integration.displacement_cm());
        if let Some(stop) = self.pending_stop.take() {
            self.stop_model
                .observe_stop_position(stop.progress_revs, stop.rate_revs_per_ms, rest_progress);
            let encoder_delta = rest_progress - stop.progress_revs;
            let encoder_moved = encoder_delta.abs() >= STOP_ENCODER_MOVEMENT_REVS;
            self.last_stop_encoder_revs = Some(encoder_delta);
            self.last_slip = Some(encoder_moved != self.stop_body_moved);
        }
        self.estimator.reset_motion();
    }

    /// Measure the rest delta of the step that just reached Braked Rest and blend
    /// its response ratio into the adaptive step gain.
    fn measure_step_response(&mut self) {
        let Some(response) = self.pending_step.take() else {
            return;
        };
        let post_remaining = self.remaining();
        let sign_f = if response.sign > 0 { 1.0 } else { -1.0 };
        let rest_delta = sign_f * (response.start_remaining - post_remaining);
        if !rest_delta.is_finite() {
            return;
        }
        if !response.adapt || response.expected_delta.abs() < MIN_PREDICTED_STEP_DELTA_REVS {
            return;
        }
        let step_response = rest_delta / response.expected_delta;
        if !step_response.is_finite() {
            return;
        }
        self.last_step_response = Some(step_response);
        let ratio = step_response.clamp(MIN_RESPONSE_GAIN, MAX_RESPONSE_GAIN);
        let blended = self.response_gain + RESPONSE_GAIN_ALPHA * (ratio - self.response_gain);
        self.response_gain = blended.clamp(MIN_RESPONSE_GAIN, MAX_RESPONSE_GAIN);
        self.update_step_effort(step_response);
    }

    /// Adapt the next step's start effort from the observed rest response.
    fn update_step_effort(&mut self, ratio: f32) {
        let target = start_effort_for_step_response(ratio);
        if target < self.step_start_effort {
            self.step_start_effort = target;
        } else if target > self.step_start_effort {
            self.step_start_effort = (self.step_start_effort + target).div_ceil(2);
        }
    }

    /// Run one Step-phase poll and return the next action.
    fn step_action(
        &mut self,
        obs: &Observation,
        deadline_ms: u64,
        stall_deadline_ms: u64,
        sign: i8,
        motion_onset: bool,
    ) -> IntentAction {
        let now_ms = obs.now_ms;
        if now_ms > deadline_ms {
            self.begin_stop(now_ms, sign, StepOutcome::Timeout, motion_onset);
            return IntentAction::BrakeAll;
        }

        let mut motion_onset = motion_onset;
        if self.absorb_step_body(obs) == Some(true) {
            motion_onset = true;
            self.stalled = false;
        }
        let rate = self.estimator.rate_per_ms();
        if rate.is_some_and(|rate| rate.abs() >= MOTION_ONSET_RATE_REVS_PER_MS) {
            motion_onset = true;
            self.stalled = false;
        }

        if self.error_sign() != sign {
            self.begin_stop(now_ms, sign, StepOutcome::Overshoot, motion_onset);
            return IntentAction::BrakeAll;
        }

        if motion_onset {
            let predicted_rest = self.stop_model.predicted_rest_position(self.track.progress(), rate);
            let predicted_remaining = self.target_revs - predicted_rest;
            if self.step_target_reached(predicted_remaining, sign) {
                self.begin_stop(now_ms, sign, StepOutcome::PredictedRestReached, motion_onset);
                return IntentAction::BrakeAll;
            }
        }

        if !motion_onset && now_ms >= stall_deadline_ms {
            self.begin_stop(now_ms, sign, StepOutcome::Stalled, motion_onset);
            self.stalled = true;
            return IntentAction::BrakeAll;
        }

        self.phase = Phase::Step {
            deadline_ms,
            stall_deadline_ms,
            sign,
            motion_onset,
        };
        IntentAction::WaitUntil {
            deadline_ms: now_ms.saturating_add(POLL_INTERVAL_MS),
        }
    }

    /// Record the current error as the start of a step and derive its adaptive
    /// remaining-distance target.
    fn set_step_target(&mut self, sign: i8) {
        let remaining = self.remaining();
        self.step_start_remaining = remaining;
        let shortfall = remaining.abs() * self.step_target_shortfall();
        self.step_target_error = if sign > 0 { shortfall } else { -shortfall };
    }

    /// Enter the next Correction Step and return its guard-bypassing action.
    fn begin_step(&mut self, now_ms: u64, sign: i8) -> IntentAction {
        self.step_outcome = Some(StepOutcome::Running);
        self.track.command_sign = sign;
        self.phase = Phase::Step {
            deadline_ms: now_ms.saturating_add(STEP_TIMEOUT_MS),
            stall_deadline_ms: now_ms.saturating_add(STALL_WINDOW_MS),
            sign,
            motion_onset: false,
        };
        let (left, right) = self.step_speeds(sign);
        IntentAction::CorrectionStep { left, right }
    }

    /// Begin the braked rest check after a step ends at `now_ms`.
    fn begin_stop(&mut self, now_ms: u64, sign: i8, outcome: StepOutcome, motion_onset: bool) {
        let rate = self.estimator.rate_per_ms();
        let progress = self.track.progress();
        self.step_outcome = Some(outcome);
        self.pending_stop = Some(StopObservation {
            progress_revs: progress,
            rate_revs_per_ms: rate,
        });
        let expected_delta = if motion_onset {
            let predicted_rest = self.stop_model.predicted_rest_position(progress, rate);
            let predicted_remaining = self.target_revs - predicted_rest;
            let sign_f = if sign > 0 { 1.0 } else { -1.0 };
            sign_f * (self.step_start_remaining - predicted_remaining)
        } else {
            0.0
        };
        self.pending_step = Some(StepResponse {
            sign,
            start_remaining: self.step_start_remaining,
            expected_delta,
            adapt: motion_onset,
        });
        self.stop_body_moved = false;
        self.imu_integration = ImuStopIntegration::new();
        let purpose = match outcome {
            StepOutcome::Stalled if self.effort >= STEP_SPEED_MAX => RestPurpose::StallExhausted,
            StepOutcome::Stalled => RestPurpose::StallRetry,
            _ => RestPurpose::AfterStep,
        };
        self.start_rest(now_ms, purpose);
    }

    /// Enter a braked rest check at `now_ms`.
    const fn start_rest(&mut self, now_ms: u64, purpose: RestPurpose) {
        self.rest_anchor_ms = None;
        self.phase = Phase::Rest {
            deadline_ms: now_ms.saturating_add(REST_TIMEOUT_MS),
            purpose,
        };
    }

    /// Fail with a timeout, braking first when a Correction Step is running.
    fn fail_overall_timeout(&mut self) -> IntentAction {
        let action = if matches!(self.phase, Phase::Step { .. }) {
            self.pending_step = None;
            IntentAction::BrakeAll
        } else {
            IntentAction::Finished
        };
        self.fail(DriveFault::TravelTimeout);
        action
    }

    /// Fail with `EncoderTimeout`, braking first when a Correction Step is
    /// running.
    fn fail_encoder_timeout(&mut self) -> IntentAction {
        let action = if matches!(self.phase, Phase::Step { .. }) {
            self.pending_step = None;
            IntentAction::BrakeAll
        } else {
            IntentAction::Finished
        };
        self.fail(DriveFault::EncoderTimeout);
        action
    }

    /// Whether the remaining distance is inside the tolerance.
    fn converged(&self) -> bool {
        self.remaining().abs() <= self.tolerance_revs
    }

    /// Signed remaining distance to the target, in revolutions.
    const fn remaining(&self) -> f32 {
        self.target_revs - self.track.progress()
    }

    /// The sign of the current remaining distance, reading zero as negative so
    /// an on-target sample is never counted as an undershoot.
    fn error_sign(&self) -> i8 {
        if self.remaining() > 0.0 { 1 } else { -1 }
    }

    /// The fraction of the remaining distance left as a shortfall at the step's
    /// predicted-rest target.
    fn step_target_shortfall(&self) -> f32 {
        if self.response_gain > MIN_RESPONSE_GAIN {
            (1.0 - 1.0 / self.response_gain).clamp(0.0, 1.0)
        } else {
            0.0
        }
    }

    /// Whether the step's Predicted Rest has reached its adaptive target.
    fn step_target_reached(&self, predicted_remaining: f32, sign: i8) -> bool {
        let sign_f = if sign > 0 { 1.0 } else { -1.0 };
        sign_f * predicted_remaining <= sign_f * self.step_target_error
    }

    /// The track speeds for one travel Correction Step at the current effort.
    ///
    /// A positive error moves both tracks in the travel direction; a negative
    /// one reverses them.
    fn step_speeds(&self, sign: i8) -> (i8, i8) {
        let speed = i8::try_from(self.effort).unwrap_or(i8::MAX);
        let travel_sign = match self.direction {
            DriveDirection::Forward => 1,
            DriveDirection::Reverse => -1,
        };
        let command_sign = if sign > 0 { travel_sign } else { -travel_sign };
        let signed = command_sign * speed;
        (signed, signed)
    }

    /// Record a successful convergence that needs no further motor command.
    const fn complete(&mut self) {
        self.step_outcome = Some(StepOutcome::Converged);
        self.terminal = Some(TravelTerminal { fault: None });
        self.phase = Phase::Finished;
    }

    /// Record the exhaustion failure after the last iteration.
    fn exhaust(&mut self) {
        self.step_outcome = Some(StepOutcome::Exhausted);
        self.fail(DriveFault::CorrectionExhausted);
    }

    /// Record a terminal landing failure.
    fn fail(&mut self, fault: DriveFault) {
        if self.step_outcome != Some(StepOutcome::Exhausted) {
            self.step_outcome = Some(StepOutcome::Unconverged);
        }
        self.terminal = Some(TravelTerminal { fault: Some(fault) });
        self.phase = Phase::Finished;
    }

    /// Take the terminal result once the landing has finished.
    pub const fn take_terminal(&mut self) -> Option<TravelTerminal> {
        self.terminal.take()
    }

    /// Accumulated left revolutions along the travel direction.
    pub const fn left_revs(&self) -> f32 {
        self.track.left_revs
    }

    /// Accumulated right revolutions along the travel direction.
    pub const fn right_revs(&self) -> f32 {
        self.track.right_revs
    }

    /// Net signed left pulse counts along the travel direction.
    pub const fn left_counts(&self) -> i32 {
        self.track.left_counts
    }

    /// Net signed right pulse counts along the travel direction.
    pub const fn right_counts(&self) -> i32 {
        self.track.right_counts
    }

    /// The absolute travel the robot is predicted to rest at if it brakes now.
    #[cfg(feature = "trace")]
    #[must_use]
    pub fn predicted_rest_revs(&self) -> f32 {
        self.stop_model
            .predicted_rest_position(self.track.progress(), self.estimator.rate_per_ms())
    }

    /// The filtered travel rate in revolutions per millisecond, if available.
    #[cfg(feature = "trace")]
    #[must_use]
    pub const fn rate_revs_per_ms(&self) -> Option<f32> {
        self.estimator.rate_per_ms()
    }

    /// The latest stop's slip flag.
    #[cfg(feature = "trace")]
    #[must_use]
    pub const fn slip(&self) -> Option<bool> {
        self.last_slip
    }

    /// The latest measured encoder travel through a brake, in revolutions.
    #[cfg(feature = "trace")]
    #[must_use]
    pub const fn stop_encoder_revs(&self) -> Option<f32> {
        self.last_stop_encoder_revs
    }

    /// The latest logged-only accelerometer-derived displacement, in
    /// centimetres.
    #[cfg(feature = "trace")]
    #[must_use]
    pub const fn imu_displacement_cm(&self) -> Option<f32> {
        self.last_imu_displacement_cm
    }

    /// The latest valid travel Step Response ratio.
    #[cfg(feature = "trace")]
    #[must_use]
    pub const fn step_response(&self) -> Option<f32> {
        self.last_step_response
    }

    /// Zero-based index of the current or latest Correction Step.
    #[cfg(feature = "trace")]
    #[must_use]
    pub const fn step_index(&self) -> u8 {
        self.iteration
    }

    /// The current or latest Correction Step outcome/detail.
    #[cfg(feature = "trace")]
    #[must_use]
    pub const fn step_outcome(&self) -> Option<StepOutcome> {
        self.step_outcome
    }

    /// The current Correction Step effort (0-100 %).
    #[cfg(feature = "trace")]
    #[must_use]
    pub const fn effort(&self) -> u8 {
        self.effort
    }

    /// Stalled-step retries used on the current Correction Step.
    #[cfg(feature = "trace")]
    #[must_use]
    pub const fn retry(&self) -> u8 {
        self.retry
    }

    /// Whether the current or latest step has stalled and not yet broken away.
    #[cfg(feature = "trace")]
    #[must_use]
    pub const fn stalled(&self) -> bool {
        self.stalled
    }
}
