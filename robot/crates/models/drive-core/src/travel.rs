//! The shared **Travel Landing**: straight and arc travel's end-of-drive phase.
//!
//! A travelling drive ramps down along the remaining distance to a low rolling
//! speed and brakes short through an **Undershoot Handoff** using **Predicted
//! Rest** plus a margin. **Braked Rest** is confirmed from the body — the
//! gravity-referenced accelerometer and quiet gyro of [`BodyMotion`] — never
//! from encoder silence alone. Gravity is cancelled per sample from the DMP
//! roll/pitch attitude; the residual is computed from the raw (uncorrected)
//! accelerometer and gyro, so static sensor offsets and any remaining attitude
//! error are absorbed into the calibrated stillness thresholds that apply to
//! that per-sample residual. There is no per-stop static accelerometer
//! reference.
//!
//! The stop is measured from the encoder travel through the brake while the IMU
//! is the motion and slip truth. A movement-vs-still disagreement between the
//! encoder travel and the body motion raises the slip flag, while the encoder
//! stop travel and the logged-only accelerometer-derived displacement are
//! recorded for the trace (a magnitude disagreement is visible through those
//! two values, not the flag). Neither ever enters the control loop. Encoders
//! remain the distance measure.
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
    correction_step::{CorrectionStepState, Phase, RestConfirmation, RestPurpose, travel_step_speeds},
    tuning::{
        APPROACH_END_SPEED, APPROACH_FLOOR_MARGIN, DriveTuning, ENCODER_TIMEOUT_MS, HANDOFF_MARGIN_REVS,
        LANDING_TIMEOUT_MS, MAX_IMU_INTEGRATION_GAP_MS, MAX_SPEED, MIN_PREDICTED_STEP_DELTA_REVS, POLL_INTERVAL_MS,
        RAMP_DOWN_START_REVS, REST_POLL_MS, REST_WINDOW_MS, STOP_ENCODER_MOVEMENT_REVS,
    },
    yaw_rate::PositionRateEstimator,
};

/// Standard gravity (m/s²) for the logged-only accelerometer displacement.
const GRAVITY_MPS2: f32 = 9.806_65;

// ── Shared approach helpers ───────────────────────────────────────────────────

/// The approach end speed for a drive requested at `base_speed` with the loaded
/// calibration floor `approach_floor`.
///
/// When the requested base speed is at or above the loaded calibration floor the
/// end speed is the floor raised by the stall-safe [`APPROACH_FLOOR_MARGIN`]
/// (and at least the low rolling [`APPROACH_END_SPEED`]), capped at the
/// requested base speed and [`MAX_SPEED`]. The floor is the highest Breakaway of
/// the Motor Calibration legs, so holding a rolling track exactly at it gives no
/// stall margin; the margin keeps the approach above the breakaway knee while
/// never lifting the drive above what it asked for. A drive requested below the
/// floor (or with no loaded curve, `approach_floor == 0`) keeps the low rolling
/// [`APPROACH_END_SPEED`].
#[must_use]
pub fn approach_end_speed(base_speed: u8, approach_floor: u8) -> u8 {
    let rolling = APPROACH_END_SPEED.min(MAX_SPEED);
    if approach_floor == 0 || base_speed < approach_floor {
        return rolling;
    }
    let floor_end = APPROACH_END_SPEED.max(approach_floor.saturating_add(APPROACH_FLOOR_MARGIN).min(MAX_SPEED));
    floor_end.min(base_speed).max(rolling)
}

/// Compute the ramp-down speed for a travel drive approaching its target.
///
/// The ramp end speed is [`approach_end_speed`]: the low rolling speed, or the
/// loaded calibration floor raised by the stall-safe margin when the requested
/// base speed is at or above the floor (capped at the requested base speed). A
/// drive requested below the floor is not lifted to it: its ramp end speed stays
/// the low rolling [`APPROACH_END_SPEED`], where the curve and trim are bypassed
/// anyway.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
pub fn approach_speed(base_speed: u8, remaining_revs: f32, approach_floor: u8) -> u8 {
    if remaining_revs <= RAMP_DOWN_START_REVS {
        let factor = (remaining_revs / RAMP_DOWN_START_REVS).clamp(0.0, 1.0);
        let scaled = roundf(f32::from(base_speed) * factor) as u8;
        let end_speed = approach_end_speed(base_speed, approach_floor);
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
    /// Resolved robot-intrinsic drive tuning for the calibrated paths (body
    /// stillness thresholds, motion-onset rate, stop-observation gate and the
    /// step effort ladder).
    pub tuning: DriveTuning,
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
    /// Sample time that anchored the current braked-rest window.
    rest_anchor_ms: Option<u64>,
    /// The terminal result, present once the landing has finished.
    terminal: Option<TravelTerminal>,
    /// Shared Correction Step state and phase machine.
    steps: CorrectionStepState,
    /// Filtered travel-rate estimator carried over from the approach.
    estimator: PositionRateEstimator,
    /// Observed stop behaviour used for Predicted Rest and local adaptation.
    stop_model: StopModel,
    /// Resolved robot-intrinsic drive tuning for the calibrated paths.
    tuning: DriveTuning,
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
    /// Latest stop's slip flag: encoder travel and body motion disagreed on
    /// whether the robot moved (a movement-vs-still diagnostic; magnitudes are
    /// logged separately).
    last_slip: Option<bool>,
    /// Latest valid travel Step Response ratio.
    last_step_response: Option<f32>,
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
            tuning,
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
            rest_anchor_ms: None,
            terminal: None,
            steps: CorrectionStepState::new(progress, brake_rate, times.now_ms, tuning),
            estimator,
            stop_model,
            tuning,
            last_body_motion_timestamp_ms: 0,
            stop_body_moved: false,
            imu_integration: ImuStopIntegration::new(),
            last_stop_encoder_revs: None,
            last_imu_displacement_cm: None,
            last_slip: None,
            last_step_response: None,
        }
    }

    /// Advance the Travel Landing by one action.
    pub fn step(&mut self, obs: &Observation) -> IntentAction {
        if matches!(self.steps.phase, Phase::Finished) {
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
            match self.steps.phase {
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

                    self.steps.enter_iteration();
                    let sign = self.error_sign();
                    let remaining = self.remaining();
                    self.steps.set_step_target(remaining, sign);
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
                    let converged = self.converged();
                    let remaining = self.remaining();
                    let error_sign = self.error_sign();
                    let tuning = self.tuning;
                    let confirmation = self
                        .steps
                        .confirm_rest(purpose, converged, converged, false, remaining, error_sign, &tuning);
                    match confirmation {
                        RestConfirmation::Complete => {
                            self.set_terminal(None);
                            return Some(IntentAction::Finished);
                        }
                        RestConfirmation::Exhausted => {
                            self.set_terminal(Some(DriveFault::CorrectionExhausted));
                            return Some(IntentAction::Finished);
                        }
                        RestConfirmation::IterationEntry => return None,
                        RestConfirmation::RetryStep { sign } => return Some(self.begin_step(obs.now_ms, sign)),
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
        let body_still = motion.is_still_with_tuning(self.tuning);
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
        Some(!motion.is_still_with_tuning(self.tuning))
    }

    /// Observe the stop that just reached rest and reset the estimator's motion
    /// state for the next step.
    fn confirm_rest(&mut self) {
        let rest_progress = self.track.progress();
        self.last_imu_displacement_cm = Some(self.imu_integration.displacement_cm());
        if let Some(stop) = self.steps.pending_stop.take() {
            self.stop_model
                .observe_stop_position(stop.position, stop.rate_per_ms, rest_progress);
            let encoder_delta = rest_progress - stop.position;
            let encoder_moved = encoder_delta.abs() >= STOP_ENCODER_MOVEMENT_REVS;
            self.last_stop_encoder_revs = Some(encoder_delta);
            self.last_slip = Some(encoder_moved != self.stop_body_moved);
        }
        self.estimator.reset_motion();
    }

    /// Measure the rest delta of the step that just reached Braked Rest and blend
    /// its response ratio into the adaptive step gain.
    fn measure_step_response(&mut self) {
        let post_remaining = self.remaining();
        let tuning = self.tuning;
        if let Some(measured) =
            self.steps
                .measure_step_response(post_remaining, MIN_PREDICTED_STEP_DELTA_REVS, true, &tuning)
            && let Some(ratio) = measured.ratio
        {
            self.last_step_response = Some(ratio);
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
            self.steps.stalled = false;
        }
        let rate = self.estimator.rate_per_ms();
        if rate.is_some_and(|rate| rate.abs() >= self.tuning.motion_onset_rate_revs_per_ms) {
            motion_onset = true;
            self.steps.stalled = false;
        }

        if self.error_sign() != sign {
            self.begin_stop(now_ms, sign, StepOutcome::Overshoot, motion_onset);
            return IntentAction::BrakeAll;
        }

        if motion_onset {
            let predicted_rest = self.stop_model.predicted_rest_position(self.track.progress(), rate);
            let predicted_remaining = self.target_revs - predicted_rest;
            if self.steps.step_target_reached(predicted_remaining, sign) {
                self.begin_stop(now_ms, sign, StepOutcome::PredictedRestReached, motion_onset);
                return IntentAction::BrakeAll;
            }
        }

        if !motion_onset && now_ms >= stall_deadline_ms {
            self.begin_stop(now_ms, sign, StepOutcome::Stalled, motion_onset);
            self.steps.stalled = true;
            return IntentAction::BrakeAll;
        }

        self.steps.phase = Phase::Step {
            deadline_ms,
            stall_deadline_ms,
            sign,
            motion_onset,
        };
        IntentAction::WaitUntil {
            deadline_ms: now_ms.saturating_add(POLL_INTERVAL_MS),
        }
    }

    /// Enter the next Correction Step and return its guard-bypassing action.
    fn begin_step(&mut self, now_ms: u64, sign: i8) -> IntentAction {
        self.track.command_sign = sign;
        let speeds = self.step_speeds(sign);
        self.steps.begin_step(now_ms, sign, speeds)
    }

    /// Begin the braked rest check after a step ends at `now_ms`.
    fn begin_stop(&mut self, now_ms: u64, sign: i8, outcome: StepOutcome, motion_onset: bool) {
        let rate = self.estimator.rate_per_ms();
        let progress = self.track.progress();
        let expected_delta = if motion_onset {
            let predicted_rest = self.stop_model.predicted_rest_position(progress, rate);
            let predicted_remaining = self.target_revs - predicted_rest;
            self.steps.expected_step_delta(sign, predicted_remaining)
        } else {
            0.0
        };
        self.stop_body_moved = false;
        self.imu_integration = ImuStopIntegration::new();
        self.rest_anchor_ms = None;
        let tuning = self.tuning;
        self.steps.begin_stop(
            now_ms,
            sign,
            outcome,
            motion_onset,
            progress,
            rate,
            expected_delta,
            &tuning,
        );
    }

    /// Fail with a timeout, braking first when a Correction Step is running.
    fn fail_overall_timeout(&mut self) -> IntentAction {
        let action = if matches!(self.steps.phase, Phase::Step { .. }) {
            self.steps.pending_step = None;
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
        let action = if matches!(self.steps.phase, Phase::Step { .. }) {
            self.steps.pending_step = None;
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

    /// The track speeds for one travel Correction Step at the current effort.
    ///
    /// A positive error moves both tracks in the travel direction; a negative
    /// one reverses them.
    fn step_speeds(&self, sign: i8) -> (i8, i8) {
        travel_step_speeds(self.steps.effort, sign, self.direction)
    }

    /// Record a successful convergence that needs no further motor command.
    const fn complete(&mut self) {
        self.steps.complete();
        self.set_terminal(None);
    }

    /// Record a terminal landing failure.
    fn fail(&mut self, fault: DriveFault) {
        self.steps.fail();
        self.set_terminal(Some(fault));
    }

    /// Write the terminal landing result.
    const fn set_terminal(&mut self, fault: Option<DriveFault>) {
        self.terminal = Some(TravelTerminal { fault });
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

    /// The latest stop's slip flag: the encoder stop travel and body motion
    /// disagreed on whether the robot moved.
    ///
    /// A magnitude disagreement is not included in the flag; the logged
    /// `stop_encoder_revs` and `imu_displacement_cm` carry both magnitudes for
    /// the trace.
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
        self.steps.iteration
    }

    /// The current or latest Correction Step outcome/detail.
    #[cfg(feature = "trace")]
    #[must_use]
    pub const fn step_outcome(&self) -> Option<StepOutcome> {
        self.steps.step_outcome
    }

    /// The current Correction Step effort (0-100 %).
    #[cfg(feature = "trace")]
    #[must_use]
    pub const fn effort(&self) -> u8 {
        self.steps.effort
    }

    /// Stalled-step retries used on the current Correction Step.
    #[cfg(feature = "trace")]
    #[must_use]
    pub const fn retry(&self) -> u8 {
        self.steps.retry
    }

    /// Whether the current or latest step has stalled and not yet broken away.
    #[cfg(feature = "trace")]
    #[must_use]
    pub const fn stalled(&self) -> bool {
        self.steps.stalled
    }
}
