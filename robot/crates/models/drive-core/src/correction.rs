//! Fine Correction: the stationary rotation's Correction Step layer.
//!
//! An explicit phase machine runs after the **Undershoot Handoff** brakes the
//! stationary turn: a braked rest check, a **Correction Step** from rest toward
//! the target, a post-step braked rest check, then the next step or a terminal
//! result. It runs only for a stationary turn; a while-moving turn never enters
//! it.
//!
//! The module is pure. It reads only [`Observation::now_ms`] and
//! [`Observation::yaw`], never reads a clock, starts a sensor, commands a motor
//! or allocates, and it returns [`IntentAction`]s for the adapter to execute. A
//! sleep becomes [`IntentAction::WaitUntil`].
//!
//! # Policy
//!
//! Every stop is an active [`IntentAction::BrakeAll`] (the adapter's Latched
//! Stop), never a zero `SetTracks` coast; a later correction step
//! [`IntentAction::CorrectionStep`] clears the brake latch and bypasses the
//! **Motor Inrush Guard** (ADR-0067).
//!
//! 1. **Braked Rest** — after the handoff brake (and after every step), poll
//!    fresh yaw samples every [`REST_POLL_MS`]. The robot is at rest once the
//!    yaw stays within [`REST_DELTA_DEG`] of a window anchor for
//!    [`REST_WINDOW_MS`]; a larger move restarts the window. The wait is bounded
//!    by [`REST_TIMEOUT_MS`] and fails with `CorrectionTimeout` if rest is not
//!    confirmed. On confirmation the observed stop updates the stop model used
//!    by **Predicted Rest**, the estimator's motion state resets, and the step's
//!    measured rest delta adapts the next step. No convergence or telemetry is
//!    accepted from a moving sample.
//! 2. **Iteration entry** — converge at the resting yaw if
//!    `|error| <= TOLERANCE_DEG`. Otherwise emit the next **Correction Step**
//!    from rest at the adaptive step effort, toward the error's direction; a
//!    reversal happens only when the resting error has crossed the target. When
//!    an earlier step's measured rest delta exceeded its predicted delta, the
//!    response gain shrinks the next step's heading target short of the final
//!    target so every step approaches from one side, and the Step Response
//!    scales the step effort down from [`STEP_SPEED_START`] toward
//!    [`STEP_SPEED_MIN`] (a high-friction floor that matches its prediction
//!    keeps the full breakaway effort).
//! 3. **Correction Step** — while the step runs, feed fresh samples to the
//!    yaw-rate estimator. The step ends when **Predicted Rest** reaches the
//!    step's heading target, provided **motion onset** has been seen (the
//!    minimum trigger), or when the heading crosses the target (overshoot), or
//!    at the per-step timeout. If no motion onset arrives inside
//!    [`STALL_WINDOW_MS`], the step is stalled: it brakes and retries at the
//!    next effort in the bounded [`STEP_SPEED_MIN`]..[`STEP_SPEED_MAX`] ladder.
//!    Any end brakes immediately and hands over to the post-step rest check; a
//!    while-moving sample is never the terminal yaw. The bounded ladder failing
//!    breakaway is reported as `CorrectionExhausted`.
//! 4. **Post-step Braked Rest** — evaluate at the resting yaw. Convergence
//!    finishes at that resting yaw; otherwise increment the iteration and
//!    continue. After [`MAX_ITERATIONS`] steps without convergence the
//!    correction is exhausted. The overall turn deadline also bounds every
//!    phase and fails with `RotationTimeout`.

use crate::{
    CompletionTelemetry, DriveFault, DriveOutcome, IntentAction, Observation, RotationDirection, StepOutcome,
    YawRateEstimator, YawSample,
    rotation::normalize_angle,
    yaw_rate::{StopModel, rate_toward_target},
};

// ── Fine Correction constants ────────────────────────────────────────────────

/// Acceptable angle error in degrees.
const TOLERANCE_DEG: f32 = 0.5;
/// Maximum Correction Steps after the initial rest.
const MAX_ITERATIONS: u8 = 15;
/// Maximum time to wait for the braked robot to rest at each stop (ms).
const REST_TIMEOUT_MS: u64 = 500;
/// Poll interval for fresh yaw samples while waiting for Braked Rest (ms).
const REST_POLL_MS: u64 = 50;
/// Maximum yaw movement allowed across the rest window (degrees).
const REST_DELTA_DEG: f32 = 0.2;
/// Time the yaw must stay inside [`REST_DELTA_DEG`] to confirm rest (ms).
const REST_WINDOW_MS: u64 = 150;
/// Breakaway effort for a new Correction Step (0-100 %).
///
/// The assembled robot needs at least 50 % to break away reliably; 55 % sits
/// just above that band and coincides with the measured carpet rolling
/// threshold, keeping minimum Correction Steps small. The step starts here and
/// escalates only when a retry fails to break away.
const STEP_SPEED_START: u8 = 55;
/// Lowest Correction Step effort after a skidding Step Response (0-100 %).
///
/// A measured Step Response at or above [`STEP_RESPONSE_FULL_REDUCTION`] lowers
/// the next step's start effort to this floor; a high-friction floor whose rest
/// delta matches its prediction keeps [`STEP_SPEED_START`].
const STEP_SPEED_MIN: u8 = 45;
/// Step Response at or below which the full breakaway effort is kept.
const STEP_RESPONSE_KEEP_EFFORT: f32 = 1.25;
/// Step Response at or above which the step effort falls to
/// [`STEP_SPEED_MIN`].
const STEP_RESPONSE_FULL_REDUCTION: f32 = 1.5;
/// Effort increase for each stalled-step retry (percentage points).
const STEP_SPEED_RETRY_STEP: u8 = 10;
/// Maximum effort a stalled-step retry ladder may reach (0-100 %).
///
/// Provisional: bounded near the breakaway band rather than defaulting to full
/// power, and tuned from the bench measurements. Exhausting the ladder reports
/// the existing `CorrectionExhausted` fault rather than adding a new wire label.
const STEP_SPEED_MAX: u8 = 80;
/// Maximum time a single Correction Step may run before it brakes (ms).
const STEP_TIMEOUT_MS: u64 = 400;
/// Time after a step starts with no motion onset before it is treated as stalled
/// and braked for a retry (ms).
///
/// Provisional: tuned from the bench breakaway measurements.
const STALL_WINDOW_MS: u64 = 150;
/// Poll interval while a Correction Step runs and no fresh sample is available
/// (ms).
const POLL_INTERVAL_MS: u64 = 5;
/// Minimum filtered yaw-rate magnitude that counts as motion onset (deg/ms).
///
/// A step cannot end on Predicted Rest alone before this trigger is seen, so a
/// predicted step that is too small cannot stall the controller; the per-step
/// timeout remains the escape hatch.
/// Tuning iteration 01 lowered 20 °/s → 5 °/s because the ~100 ms motor
/// acceleration delayed onset and overshot. Iteration 07 lowered 5 °/s → 2 °/s:
/// hardwood Fine Correction steps still moved ~1–2° before the filtered rate
/// crossed 5 °/s, overshooting the adaptive step target into a limit cycle.
/// 2 °/s remains far above the ~3e-6 °/ms stationary yaw-rate noise.
const MOTION_ONSET_RATE_DEG_PER_MS: f32 = 0.002;
/// Weight of a new observed response ratio in the adaptive response gain.
const RESPONSE_GAIN_ALPHA: f32 = 0.5;
/// Smallest adaptive response gain.
///
/// A gain of one aims the step at the final target; keeping the gain at or above
/// one means the adaptive step target never reaches past the final target, so
/// steps always approach from one side.
const MIN_RESPONSE_GAIN: f32 = 1.0;
/// Largest adaptive response gain, bounding the adaptive target shortfall.
///
/// Iteration 08 raised 2 → 4 after hardwood/tiles Fine Correction steps still
/// overshot: a gain of 2 capped the shortfall at half the remaining error, so
/// an overshooting step still aimed too close to target. A gain of 4 caps the
/// shortfall at 75%, letting an overshooting step brake earlier while keeping
/// the target on the approaching side.
const MAX_RESPONSE_GAIN: f32 = 4.0;
/// Smallest predicted step delta trusted for a response-gain observation
/// (degrees).
const MIN_PREDICTED_STEP_DELTA_DEG: f32 = 0.1;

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

/// Where the Fine Correction phase is between adapter actions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    /// Brake is latched; waiting for fresh yaw samples to confirm Braked Rest
    /// until `deadline_ms`.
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

/// The brake-time yaw and rate of a stop that is waiting for rest.
#[derive(Debug, Clone, Copy, PartialEq)]
struct StopObservation {
    /// Yaw at the brake command, in degrees.
    yaw_deg: f32,
    /// Filtered absolute yaw rate at the brake command, in deg/ms.
    rate_deg_per_ms: Option<f32>,
}

/// One Correction Step's start state and predicted delta, used to adapt the next
/// step from the measured rest delta.
#[derive(Debug, Clone, Copy, PartialEq)]
struct StepResponse {
    /// Error sign the step ran with (`+1` along the turn, `-1` reversed).
    sign: i8,
    /// Signed remaining error when the step started, in degrees.
    start_remaining: f32,
    /// Predicted rest delta in the step's direction at the brake, in degrees.
    expected_delta: f32,
    /// Whether the step broke away and its prediction can adapt the gain.
    adapt: bool,
}

/// The main-phase state handed to Fine Correction at the Undershoot Handoff.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Handoff {
    /// Absolute target yaw in degrees, anchored by the turn on its first sample.
    pub target_yaw: f32,
    /// Anchored yaw at the start of the turn (degrees), if a sample anchored it.
    pub start_yaw: Option<f32>,
    /// Direction of the original turn.
    pub direction: RotationDirection,
    /// Yaw at the handoff brake in degrees.
    pub anchor_yaw: f32,
    /// Timestamp of the handoff sample in milliseconds.
    pub anchor_sample_ms: u64,
    /// Absolute turn start time in milliseconds.
    pub started_at_ms: u64,
    /// Absolute turn deadline in milliseconds; the correction phase also fails
    /// with `RotationTimeout` once it passes.
    pub turn_deadline_ms: u64,
    /// Absolute handoff time in milliseconds.
    pub now_ms: u64,
    /// Filtered yaw-rate estimator carried over from the main phase.
    pub estimator: YawRateEstimator,
    /// Observed stop model carried over from the main phase.
    pub stop_model: StopModel,
}

/// The Fine Correction state, seeded by the Undershoot Handoff.
pub struct Correction {
    /// Absolute target yaw in degrees, anchored by the turn on its first sample.
    target_yaw: f32,
    /// Anchored yaw at the start of the turn (degrees), if a sample anchored it.
    start_yaw: Option<f32>,
    /// Direction of the original turn.
    direction: RotationDirection,
    /// Newest measured yaw in degrees.
    last_yaw: f32,
    /// Timestamp of the newest consumed sample, used to reject stale samples.
    last_sample_ms: u64,
    /// Absolute turn start time, for the correction-inclusive duration telemetry.
    started_at_ms: u64,
    /// Absolute turn deadline, enforced across Fine Correction too.
    turn_deadline_ms: u64,
    /// Zero-based index of the current or latest Correction Step.
    iteration: u8,
    /// Yaw and sample time that anchored the current braked-rest window.
    rest_anchor: Option<(f32, u64)>,
    /// The terminal outcome, present once the correction has finished.
    outcome: Option<DriveOutcome>,
    /// Where the phase machine is between adapter actions.
    phase: Phase,
    /// Filtered yaw-rate estimator carried over from the turn.
    estimator: YawRateEstimator,
    /// Observed stop behaviour used for Predicted Rest.
    stop_model: StopModel,
    /// The stop whose rest yaw has not been observed yet.
    pending_stop: Option<StopObservation>,
    /// The last step's start state and predicted delta, awaiting its rest delta.
    pending_step: Option<StepResponse>,
    /// The latest measured rest delta in the step's direction (degrees).
    last_rest_delta_deg: Option<f32>,
    /// Active response gain, bounded to [`MIN_RESPONSE_GAIN`]..[`MAX_RESPONSE_GAIN`].
    response_gain: f32,
    /// Adaptive start effort for the next Correction Step.
    step_start_effort: u8,
    /// Signed remaining-error target for the current or next Correction Step.
    step_target_error: f32,
    /// Signed remaining error when the current step started, in degrees.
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

impl Correction {
    /// Seed Fine Correction from the Undershoot Handoff.
    ///
    /// The handoff sample seeds the phase's angle state and stale-sample check;
    /// the estimator and stop model carry over from the main phase, and the
    /// handoff brake becomes the first observed stop once Braked Rest is
    /// confirmed.
    #[must_use]
    pub const fn new(handoff: Handoff) -> Self {
        let Handoff {
            target_yaw,
            start_yaw,
            direction,
            anchor_yaw,
            anchor_sample_ms,
            started_at_ms,
            turn_deadline_ms,
            now_ms,
            estimator,
            stop_model,
        } = handoff;
        Self {
            target_yaw,
            start_yaw,
            direction,
            last_yaw: anchor_yaw,
            last_sample_ms: anchor_sample_ms,
            started_at_ms,
            turn_deadline_ms,
            iteration: 0,
            rest_anchor: None,
            outcome: None,
            phase: Phase::Rest {
                deadline_ms: now_ms.saturating_add(REST_TIMEOUT_MS),
                purpose: RestPurpose::Handoff,
            },
            estimator,
            stop_model,
            pending_stop: Some(StopObservation {
                yaw_deg: anchor_yaw,
                rate_deg_per_ms: estimator.rate_deg_per_ms(),
            }),
            pending_step: None,
            last_rest_delta_deg: None,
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

    /// Advance Fine Correction by one action.
    ///
    /// Pure: every time and sample comes from `obs`. Decision-only phases
    /// (rest expiry, iteration entry) are resolved inside this call, so every
    /// return is exactly one action for the adapter.
    pub fn step(&mut self, obs: &Observation) -> IntentAction {
        loop {
            if !matches!(self.phase, Phase::Finished) && obs.now_ms > self.turn_deadline_ms {
                return self.fail_overall_timeout(obs);
            }

            match self.phase {
                Phase::Rest { deadline_ms, purpose } => {
                    if let Some(action) = self.rest_action(obs, deadline_ms, purpose) {
                        return action;
                    }
                }
                Phase::IterationEntry => {
                    if self.converged() {
                        self.complete(obs.now_ms);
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
                    if obs.now_ms > deadline_ms {
                        // Consume any sample already in this observation so the
                        // rest window starts from samples after the brake.
                        self.absorb(obs);
                        self.begin_stop(obs.now_ms, sign, StepOutcome::Timeout, motion_onset);
                        return IntentAction::BrakeAll;
                    }

                    let mut motion_onset = motion_onset;
                    if self.absorb(obs).is_some() {
                        let rate = self.estimator.rate_deg_per_ms();
                        let onset = rate.is_some_and(|rate| rate.abs() >= MOTION_ONSET_RATE_DEG_PER_MS);
                        if onset {
                            motion_onset = true;
                            self.stalled = false;
                        }
                        self.phase = Phase::Step {
                            deadline_ms,
                            stall_deadline_ms,
                            sign,
                            motion_onset,
                        };

                        if self.error_sign() != sign {
                            self.begin_stop(obs.now_ms, sign, StepOutcome::Overshoot, motion_onset);
                            return IntentAction::BrakeAll;
                        }

                        if motion_onset {
                            let rate_toward = rate.map_or(0.0, |rate| rate_toward_target(rate, self.direction));
                            let predicted_remaining =
                                self.remaining_deg() - rate_toward * self.stop_model.stop_time_ms();
                            if self.step_target_reached(predicted_remaining, sign) {
                                self.begin_stop(obs.now_ms, sign, StepOutcome::PredictedRestReached, motion_onset);
                                return IntentAction::BrakeAll;
                            }
                        }
                    }

                    if !motion_onset && obs.now_ms >= stall_deadline_ms {
                        self.begin_stop(obs.now_ms, sign, StepOutcome::Stalled, motion_onset);
                        self.stalled = true;
                        return IntentAction::BrakeAll;
                    }

                    let deadline_ms = obs.now_ms.saturating_add(POLL_INTERVAL_MS);
                    return IntentAction::WaitUntil { deadline_ms };
                }
                Phase::Finished => return IntentAction::Finished,
            }
        }
    }

    /// The newest yaw the correction has seen, in degrees.
    #[must_use]
    pub const fn last_yaw(&self) -> f32 {
        self.last_yaw
    }

    /// Signed remaining angle to the target, in degrees.
    ///
    /// Positive means the turn still needs to move in the commanded direction;
    /// negative means it has gone past the target.
    #[must_use]
    pub fn remaining_deg(&self) -> f32 {
        self.remaining_at(self.last_yaw)
    }

    /// The filtered absolute yaw rate in degrees per millisecond, if available.
    #[cfg(feature = "trace")]
    #[must_use]
    pub const fn yaw_rate_deg_per_ms(&self) -> Option<f32> {
        self.estimator.rate_deg_per_ms()
    }

    /// The absolute yaw the robot is predicted to rest at if it brakes now.
    #[cfg(feature = "trace")]
    #[must_use]
    pub fn predicted_rest_yaw_deg(&self) -> f32 {
        self.stop_model
            .predicted_rest_yaw(self.last_yaw, self.estimator.rate_deg_per_ms())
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

    /// The latest measured Correction Step rest delta in the step's direction.
    #[cfg(feature = "trace")]
    #[must_use]
    pub const fn rest_delta_deg(&self) -> Option<f32> {
        self.last_rest_delta_deg
    }

    /// The adaptive heading target for the current or next Correction Step.
    #[cfg(feature = "trace")]
    #[must_use]
    pub fn step_target_yaw_deg(&self) -> f32 {
        match self.direction {
            RotationDirection::Clockwise => normalize_angle(self.target_yaw + self.step_target_error),
            RotationDirection::CounterClockwise => normalize_angle(self.target_yaw - self.step_target_error),
        }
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

    /// Take the terminal outcome once the correction has finished.
    pub const fn take_outcome(&mut self) -> Option<DriveOutcome> {
        self.outcome.take()
    }

    /// Consume a fresh yaw sample from `obs`, if there is one.
    ///
    /// Returns the consumed sample when it is newer than the last one.
    fn absorb(&mut self, obs: &Observation) -> Option<YawSample> {
        match obs.yaw {
            Some(sample) if sample.timestamp_ms > self.last_sample_ms => {
                self.last_yaw = sample.yaw_deg;
                self.last_sample_ms = sample.timestamp_ms;
                self.estimator.update(sample);
                Some(sample)
            }
            _ => None,
        }
    }

    /// Advance the braked rest check, returning the adapter action or `None`
    /// when rest is confirmed and the purpose continues inside this call.
    fn rest_action(&mut self, obs: &Observation, deadline_ms: u64, purpose: RestPurpose) -> Option<IntentAction> {
        if let Some(sample) = self.absorb(obs) {
            match self.rest_anchor {
                Some((anchor_yaw, anchor_ms)) => {
                    if normalize_angle(sample.yaw_deg - anchor_yaw).abs() > REST_DELTA_DEG {
                        self.rest_anchor = Some((sample.yaw_deg, sample.timestamp_ms));
                    } else if sample.timestamp_ms.saturating_sub(anchor_ms) >= REST_WINDOW_MS {
                        self.rest_anchor = Some((sample.yaw_deg, sample.timestamp_ms));
                        self.confirm_rest(sample.yaw_deg);
                        self.measure_step_response(sample.yaw_deg);
                        if matches!(purpose, RestPurpose::StallRetry | RestPurpose::StallExhausted) && self.converged()
                        {
                            self.complete(obs.now_ms);
                            return Some(IntentAction::Finished);
                        }
                        match purpose {
                            RestPurpose::Handoff => {
                                self.phase = Phase::IterationEntry;
                                return None;
                            }
                            RestPurpose::AfterStep => {
                                if self.converged() {
                                    self.complete(obs.now_ms);
                                    return Some(IntentAction::Finished);
                                }
                                self.iteration = self.iteration.saturating_add(1);
                                if self.iteration >= MAX_ITERATIONS {
                                    self.exhaust(obs.now_ms);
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
                                self.fail(DriveFault::CorrectionExhausted, obs.now_ms);
                                return Some(IntentAction::Finished);
                            }
                        }
                    }
                }
                None => {
                    self.rest_anchor = Some((sample.yaw_deg, sample.timestamp_ms));
                }
            }
        }

        if obs.now_ms >= deadline_ms {
            self.fail(DriveFault::CorrectionTimeout, obs.now_ms);
            return Some(IntentAction::Finished);
        }

        let next_deadline = obs.now_ms.saturating_add(REST_POLL_MS).min(deadline_ms);
        Some(IntentAction::WaitUntil {
            deadline_ms: next_deadline,
        })
    }

    /// Observe the stop that just reached rest and reset the estimator's motion
    /// state for the next step.
    fn confirm_rest(&mut self, rest_yaw: f32) {
        if let Some(stop) = self.pending_stop.take() {
            self.stop_model
                .observe_stop(stop.yaw_deg, stop.rate_deg_per_ms, rest_yaw);
        }
        self.estimator.reset_motion();
    }

    /// Measure the rest delta of the step that just reached Braked Rest and blend
    /// its response ratio into the adaptive step gain.
    fn measure_step_response(&mut self, rest_yaw: f32) {
        let Some(response) = self.pending_step.take() else {
            return;
        };
        let post_remaining = self.remaining_at(rest_yaw);
        let sign_f = if response.sign > 0 { 1.0 } else { -1.0 };
        let rest_delta = sign_f * (response.start_remaining - post_remaining);
        if !rest_delta.is_finite() {
            return;
        }
        self.last_rest_delta_deg = Some(rest_delta);
        if !response.adapt || response.expected_delta < MIN_PREDICTED_STEP_DELTA_DEG {
            return;
        }
        let step_response = rest_delta / response.expected_delta;
        let ratio = step_response.clamp(MIN_RESPONSE_GAIN, MAX_RESPONSE_GAIN);
        let blended = self.response_gain + RESPONSE_GAIN_ALPHA * (ratio - self.response_gain);
        self.response_gain = blended.clamp(MIN_RESPONSE_GAIN, MAX_RESPONSE_GAIN);
        self.update_step_effort(step_response);
    }

    /// Adapt the next step's start effort from the observed rest response.
    ///
    /// A Step Response at or below [`STEP_RESPONSE_KEEP_EFFORT`] is treated as a
    /// high-friction floor and keeps the full breakaway effort; a Step Response at
    /// or above [`STEP_RESPONSE_FULL_REDUCTION`] reduces the effort to
    /// [`STEP_SPEED_MIN`], linearly in between. Reductions apply immediately;
    /// recovery toward full effort advances halfway toward the target per
    /// observed response so a single sticky sample does not jump the step back
    /// to full aggressiveness.
    fn update_step_effort(&mut self, ratio: f32) {
        let target = start_effort_for_step_response(ratio);
        if target < self.step_start_effort {
            self.step_start_effort = target;
        } else if target > self.step_start_effort {
            self.step_start_effort = (self.step_start_effort + target).div_ceil(2);
        }
    }

    /// Record the current error as the start of a step and derive its adaptive
    /// heading target.
    fn set_step_target(&mut self, sign: i8) {
        let remaining = self.remaining_deg();
        self.step_start_remaining = remaining;
        let shortfall = remaining.abs() * self.step_target_shortfall();
        self.step_target_error = if sign > 0 { shortfall } else { -shortfall };
    }

    /// Enter the next Correction Step and return its guard-bypassing action.
    fn begin_step(&mut self, now_ms: u64, sign: i8) -> IntentAction {
        self.step_outcome = Some(StepOutcome::Running);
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
        let rate = self.estimator.rate_deg_per_ms();
        self.step_outcome = Some(outcome);
        self.pending_stop = Some(StopObservation {
            yaw_deg: self.last_yaw,
            rate_deg_per_ms: rate,
        });
        let expected_delta = if motion_onset {
            let predicted_rest = self.stop_model.predicted_rest_yaw(self.last_yaw, rate);
            let predicted_remaining = self.remaining_at(predicted_rest);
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
        let purpose = match outcome {
            StepOutcome::Stalled if self.effort >= STEP_SPEED_MAX => RestPurpose::StallExhausted,
            StepOutcome::Stalled => RestPurpose::StallRetry,
            _ => RestPurpose::AfterStep,
        };
        self.start_rest(now_ms, purpose);
    }

    /// Enter a braked rest check at `now_ms`.
    const fn start_rest(&mut self, now_ms: u64, purpose: RestPurpose) {
        self.rest_anchor = None;
        self.phase = Phase::Rest {
            deadline_ms: now_ms.saturating_add(REST_TIMEOUT_MS),
            purpose,
        };
    }

    /// Fail the correction when the turn's overall deadline has passed.
    ///
    /// A running Correction Step brakes before finishing; any other phase is
    /// already braked or between actions and finishes directly.
    fn fail_overall_timeout(&mut self, obs: &Observation) -> IntentAction {
        if matches!(self.phase, Phase::Step { .. }) {
            self.absorb(obs);
            self.pending_step = None;
            self.fail(DriveFault::RotationTimeout, obs.now_ms);
            IntentAction::BrakeAll
        } else {
            self.fail(DriveFault::RotationTimeout, obs.now_ms);
            IntentAction::Finished
        }
    }

    /// Whether the remaining error is inside the tolerance.
    fn converged(&self) -> bool {
        self.remaining_deg().abs() <= TOLERANCE_DEG
    }

    /// The current error sign: positive while the turn must still move in the
    /// commanded direction, otherwise negative. Exactly zero reads as negative,
    /// so an on-target sample is never counted as an undershoot.
    fn error_sign(&self) -> i8 {
        if self.remaining_deg() > 0.0 { 1 } else { -1 }
    }

    /// The signed remaining error at `yaw_deg` relative to the final target.
    fn remaining_at(&self, yaw_deg: f32) -> f32 {
        let diff = normalize_angle(yaw_deg - self.target_yaw);
        match self.direction {
            RotationDirection::Clockwise => diff,
            RotationDirection::CounterClockwise => -diff,
        }
    }

    /// The fraction of the remaining error left as a shortfall at the step's
    /// predicted-rest target.
    ///
    /// Zero at the base gain (aim at the final target); approaches one as the
    /// observed response exceeds the prediction, keeping the adaptive target on
    /// the approaching side of the final target.
    fn step_target_shortfall(&self) -> f32 {
        if self.response_gain > MIN_RESPONSE_GAIN {
            (1.0 - 1.0 / self.response_gain).clamp(0.0, 1.0)
        } else {
            0.0
        }
    }

    /// Whether the step's Predicted Rest has reached its adaptive target.
    fn step_target_reached(&self, predicted_remaining: f32, sign: i8) -> bool {
        let sign = if sign > 0 { 1.0 } else { -1.0 };
        sign * predicted_remaining <= sign * self.step_target_error
    }

    /// The track speeds for one Correction Step at the current effort.
    ///
    /// A positive error keeps the commanded direction; a non-positive one
    /// reverses it.
    fn step_speeds(&self, sign: i8) -> (i8, i8) {
        let speed = i8::try_from(self.effort).unwrap_or(i8::MAX);
        let effective_direction = if sign > 0 {
            self.direction
        } else {
            opposite(self.direction)
        };
        match effective_direction {
            RotationDirection::Clockwise => (speed, -speed),
            RotationDirection::CounterClockwise => (-speed, speed),
        }
    }

    /// Record a successful convergence that needs no further motor command.
    fn complete(&mut self, now_ms: u64) {
        self.step_outcome = Some(StepOutcome::Converged);
        self.outcome = Some(DriveOutcome::Completed {
            telemetry: self.telemetry(now_ms),
        });
        self.phase = Phase::Finished;
    }

    /// Record the exhaustion failure after the last iteration.
    fn exhaust(&mut self, now_ms: u64) {
        self.step_outcome = Some(StepOutcome::Exhausted);
        self.fail(DriveFault::CorrectionExhausted, now_ms);
    }

    /// Record a terminal correction failure at `now_ms`.
    fn fail(&mut self, fault: DriveFault, now_ms: u64) {
        if self.step_outcome != Some(StepOutcome::Exhausted) {
            self.step_outcome = Some(StepOutcome::Unconverged);
        }
        self.outcome = Some(DriveOutcome::Failed {
            fault,
            telemetry: self.telemetry(now_ms),
        });
        self.phase = Phase::Finished;
    }

    /// The correction-inclusive rotation telemetry at `now_ms`.
    ///
    /// The track-travel fields are unknown here; the owning rotation state fills
    /// them in when it publishes the outcome.
    fn telemetry(&self, now_ms: u64) -> CompletionTelemetry {
        CompletionTelemetry::RotateExact {
            start_yaw_deg: self.start_yaw,
            final_yaw_deg: self.last_yaw,
            angle_error_deg: -self.remaining_deg(),
            duration_ms: now_ms.saturating_sub(self.started_at_ms),
            achieved_left_revs: None,
            achieved_right_revs: None,
            achieved_left_counts: None,
            achieved_right_counts: None,
        }
    }
}

/// Map a measured Step Response to a start effort.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
fn start_effort_for_step_response(response_ratio: f32) -> u8 {
    if !response_ratio.is_finite() || response_ratio <= STEP_RESPONSE_KEEP_EFFORT {
        return STEP_SPEED_START;
    }
    if response_ratio >= STEP_RESPONSE_FULL_REDUCTION {
        return STEP_SPEED_MIN;
    }
    let span = STEP_RESPONSE_FULL_REDUCTION - STEP_RESPONSE_KEEP_EFFORT;
    let fraction = (response_ratio - STEP_RESPONSE_KEEP_EFFORT) / span;
    let range = f32::from(STEP_SPEED_START - STEP_SPEED_MIN);
    let rounded = (f32::from(STEP_SPEED_START) - fraction * range + 0.5) as u8;
    rounded.clamp(STEP_SPEED_MIN, STEP_SPEED_START)
}

/// The opposite rotation direction.
const fn opposite(direction: RotationDirection) -> RotationDirection {
    match direction {
        RotationDirection::Clockwise => RotationDirection::CounterClockwise,
        RotationDirection::CounterClockwise => RotationDirection::Clockwise,
    }
}
