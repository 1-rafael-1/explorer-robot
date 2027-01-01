//! Fine Correction: the shared heading-target landing phase.
//!
//! An explicit phase machine runs after an owning phase's **Undershoot Handoff**
//! brakes short of an absolute heading target: a braked rest check, a
//! **Correction Step** from rest toward the target, a post-step braked rest
//! check, then the next step or a terminal result. It is seeded by a [`Handoff`]
//! carrying the target heading, the handoff yaw, the yaw sense, the yaw-rate
//! estimator and the stop model, so it closes the gap without the owning phase's
//! frame or telemetry shape. `RotateExact` uses it after its main phase; a
//! while-moving turn never enters it.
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
//!    yaw stays within the handoff tuning's `rest_delta_deg` of a window anchor
//!    for [`REST_WINDOW_MS`]; a larger move restarts the window. The wait is
//!    bounded by [`crate::tuning::REST_TIMEOUT_MS`] and fails with `CorrectionTimeout` if rest
//!    is not confirmed. On confirmation the observed stop updates the stop model
//!    used by **Predicted Rest**, the estimator's motion state resets, and the
//!    step's measured rest delta adapts the next step. No convergence or
//!    telemetry is accepted from a moving sample.
//! 2. **Iteration entry** — converge at the resting yaw if
//!    `|error| <= tolerance_deg` supplied by the handoff. A landing with an
//!    optional fallback tolerance also completes at the resting yaw when the
//!    remaining error is no larger than half the last measured step rest delta
//!    (`|error| <= FINE_EARLY_STOP_STEP_FRACTION × |rest delta|`) and inside
//!    that fallback, because another full step would likely worsen the resting
//!    error. Otherwise emit the next **Correction Step**
//!    from rest at the adaptive step effort, toward the error's direction; a
//!    reversal happens only when the resting error has crossed the target. When
//!    an earlier step's measured rest delta exceeded its predicted delta, the
//!    response gain shrinks the next step's heading target short of the final
//!    target so every step approaches from one side, and the Step Response
//!    scales the step effort down from the tuning's `step_speed_start` toward
//!    `step_speed_min` (a high-friction floor that matches its prediction keeps
//!    the full breakaway effort).
//! 3. **Correction Step** — while the step runs, feed fresh samples to the
//!    yaw-rate estimator. The step ends when **Predicted Rest** reaches the
//!    step's heading target, provided **motion onset** has been seen (the
//!    minimum trigger), or when the heading crosses the target (overshoot), or
//!    at the per-step timeout. If no motion onset arrives inside
//!    [`crate::tuning::STALL_WINDOW_MS`], the step is stalled: it brakes and retries at the
//!    next effort in the bounded `step_speed_min..=step_speed_max` ladder.
//!    Any end brakes immediately and hands over to the post-step rest check; a
//!    while-moving sample is never the terminal yaw. The bounded ladder failing
//!    breakaway is reported as `CorrectionExhausted`.
//! 4. **Post-step Braked Rest** — evaluate at the resting yaw. Convergence
//!    finishes at that resting yaw; otherwise increment the iteration and
//!    continue. After [`crate::tuning::MAX_ITERATIONS`] steps without convergence the
//!    correction is exhausted unless the resting error is inside the handoff's
//!    optional bounded fallback, in which case it completes at that resting
//!    yaw. The owning phase's overall deadline also bounds
//!    every phase and fails with the deadline fault the owning phase supplied
//!    (`RotationTimeout` for a turn, `HeadingTimeout` for a straight drive's
//!    rest heading landing).
//!
//! # Landing policy
//!
//! [`Handoff::policy`] carries the fine-landing policy so the default Rotate
//! Exact path is unchanged: no fallback and the rotation rate filter and stop
//! observation gate. A straight rest heading landing passes the 0.2° target
//! tolerance, the bounded 0.5° fallback and `responsive_short_steps`, which
//! uses the more responsive fine yaw-rate filter and lower stop-observation
//! rate gate so Predicted Rest tracks short steps and the stop model learns
//! their stops. Every completion, including a fallback completion, is accepted
//! only at confirmed Braked Rest.

use drive_geometry::angle::normalize_angle_deg;

use crate::{
    DriveFault, IntentAction, Observation, RotationDirection, StepOutcome, YawRateEstimator, YawSample,
    correction_step::{CorrectionStepState, Phase, RestConfirmation, RestPurpose, rotation_step_speeds},
    tuning::{
        DriveTuning, FINE_EARLY_STOP_STEP_FRACTION, FINE_STEP_RATE_FILTER_TAU_MS, MIN_PREDICTED_STEP_DELTA_DEG,
        POLL_INTERVAL_MS, REST_POLL_MS, REST_WINDOW_MS,
    },
    yaw_rate::{StopModel, rate_toward_target},
};

// ── Heading target ────────────────────────────────────────────────────────────

/// The absolute heading target of a Fine Correction landing.
///
/// It holds only what the shared phase needs to close the gap: the absolute
/// target heading, the yaw sense a positive remaining error points along, the
/// newest measured yaw and the handoff's convergence tolerance. Unlike the main
/// phase's anchored turn frame it carries no command angle, start yaw or
/// rotation telemetry.
#[derive(Debug, Clone, Copy, PartialEq)]
struct HeadingTarget {
    /// Absolute target yaw in degrees.
    target_yaw_deg: f32,
    /// Yaw sense a positive remaining error points along.
    direction: RotationDirection,
    /// Newest measured yaw in degrees.
    last_yaw_deg: f32,
    /// Acceptable remaining-error magnitude at Braked Rest, in degrees.
    tolerance_deg: f32,
}

impl HeadingTarget {
    /// Create a heading target seeded with the handoff yaw.
    const fn new(target_yaw_deg: f32, yaw_deg: f32, direction: RotationDirection, tolerance_deg: f32) -> Self {
        Self {
            target_yaw_deg,
            direction,
            last_yaw_deg: yaw_deg,
            tolerance_deg,
        }
    }

    /// Acceptable remaining-error magnitude at Braked Rest, in degrees.
    const fn tolerance_deg(&self) -> f32 {
        self.tolerance_deg
    }

    /// Record the newest measured yaw.
    const fn observe(&mut self, yaw_deg: f32) {
        self.last_yaw_deg = yaw_deg;
    }

    /// The yaw sense a positive remaining error points along.
    const fn direction(&self) -> RotationDirection {
        self.direction
    }

    /// The newest measured yaw in degrees.
    const fn last_yaw(&self) -> f32 {
        self.last_yaw_deg
    }

    /// The signed remaining angle to the target, in degrees.
    ///
    /// Positive means the robot still needs to move in the approach direction;
    /// negative means it has gone past the target.
    #[must_use]
    const fn remaining(&self) -> f32 {
        self.remaining_at(self.last_yaw_deg)
    }

    /// The signed remaining error at `yaw_deg` relative to the target, in
    /// degrees.
    #[must_use]
    const fn remaining_at(&self, yaw_deg: f32) -> f32 {
        let diff = normalize_angle_deg(yaw_deg - self.target_yaw_deg);
        match self.direction {
            RotationDirection::Clockwise => diff,
            RotationDirection::CounterClockwise => -diff,
        }
    }

    /// The sign of the current remaining error, reading exactly zero as
    /// negative so an on-target sample is never counted as an undershoot.
    const fn error_sign(&self) -> i8 {
        if self.remaining() > 0.0 { 1 } else { -1 }
    }

    /// The absolute yaw at which the signed `remaining_deg` error is zero.
    #[cfg(feature = "trace")]
    #[must_use]
    const fn yaw_for_remaining(&self, remaining_deg: f32) -> f32 {
        match self.direction {
            RotationDirection::Clockwise => normalize_angle_deg(self.target_yaw_deg + remaining_deg),
            RotationDirection::CounterClockwise => normalize_angle_deg(self.target_yaw_deg - remaining_deg),
        }
    }
}

// ── Handoff and policy ────────────────────────────────────────────────────────

/// The timestamps and deadline carried from the owning phase into Fine
/// Correction.
///
/// Every field is a millisecond timestamp; the shared `_ms` unit suffix is
/// intentional and matches [`Observation`] and [`crate::Trace`].
#[allow(clippy::struct_field_names)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HandoffTimes {
    /// Timestamp of the handoff sample in milliseconds.
    pub sample_ms: u64,
    /// Absolute owning-phase start time in milliseconds.
    pub started_at_ms: u64,
    /// Absolute owning-phase deadline in milliseconds; the correction phase also
    /// fails once it passes.
    pub deadline_ms: u64,
    /// Fault the correction reports when the owning-phase deadline passes.
    pub deadline_fault: DriveFault,
    /// Absolute handoff time in milliseconds.
    pub now_ms: u64,
}

/// The fine-landing policy carried by a [`Handoff`].
///
/// The default is the strict Rotate Exact policy: no fallback, the 60 ms yaw-rate
/// filter and the rotation stop-observation rate gate. A straight rest heading
/// landing passes the 0.2° target tolerance with a bounded 0.5° fallback and the
/// responsive short-step policy, so its fine steps are predicted from a more
/// responsive rate and observed stops still teach the stop model.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FineLandingPolicy {
    /// Optional bounded fallback tolerance in degrees.
    ///
    /// `None` keeps strict target-only convergence (Rotate Exact). `Some` lets
    /// the landing complete at a resting error inside this fallback when the
    /// step resolution cannot improve it or when the iteration bound would
    /// otherwise exhaust; an error beyond the fallback still fails.
    pub fallback_tolerance_deg: Option<f32>,
    /// Whether short-step stopping uses the more responsive fine yaw-rate filter
    /// and the lower stop-observation rate gate. `false` keeps the rotation
    /// rate filter and stop gate unchanged.
    pub responsive_short_steps: bool,
}

impl FineLandingPolicy {
    /// The strict Rotate Exact policy: no fallback and unchanged rate/stop
    /// observation.
    #[must_use]
    pub const fn strict() -> Self {
        Self {
            fallback_tolerance_deg: None,
            responsive_short_steps: false,
        }
    }
}

impl Default for FineLandingPolicy {
    fn default() -> Self {
        Self::strict()
    }
}

/// The seam state handed to Fine Correction at the Undershoot Handoff.
///
/// It carries the absolute target heading, the current yaw at the handoff brake,
/// the yaw sense a positive remaining error points along, the timing and
/// deadline, and the yaw-rate estimator and stop model observed so far.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Handoff {
    /// Absolute target yaw in degrees.
    pub target_yaw_deg: f32,
    /// Yaw at the handoff brake in degrees, which seeds the newest yaw.
    pub yaw_deg: f32,
    /// Yaw sense a positive remaining error points along.
    pub direction: RotationDirection,
    /// Acceptable angle error at Braked Rest, in degrees. A rotation passes the
    /// rotation tolerance (0.5°); a straight rest heading landing passes its own
    /// tighter provisional tolerance.
    pub tolerance_deg: f32,
    /// Fine-landing policy: bounded fallback and short-step stopping behaviour.
    pub policy: FineLandingPolicy,
    /// Timestamps and deadline carried across the handoff.
    pub times: HandoffTimes,
    /// Filtered yaw-rate estimator carried over from the owning phase.
    pub estimator: YawRateEstimator,
    /// Observed stop model carried over from the owning phase.
    pub stop_model: StopModel,
    /// Resolved robot-intrinsic drive tuning for the correction's calibrated
    /// paths (rest delta, motion onset, stop observation gates, step effort
    /// ladder and the stop model's default/limits).
    pub tuning: DriveTuning,
}

/// The terminal result Fine Correction hands to the owning phase.
///
/// The owning phase adds its own accumulated track travel and telemetry shape.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CorrectionTerminal {
    /// The failure that ended the correction, or `None` on convergence.
    pub fault: Option<DriveFault>,
    /// Yaw at the terminal Braked Rest, in degrees.
    pub final_yaw_deg: f32,
    /// Signed angle error at the terminal rest, in degrees.
    pub angle_error_deg: f32,
    /// Correction-inclusive owning-phase duration in milliseconds.
    pub duration_ms: u64,
}

/// The Fine Correction state, seeded by the Undershoot Handoff.
pub struct Correction {
    /// Heading target: absolute target, approach sense and newest yaw.
    heading: HeadingTarget,
    /// Timestamp of the newest consumed sample, used to reject stale samples.
    last_sample_ms: u64,
    /// Absolute owning-phase start time, for the correction-inclusive duration.
    started_at_ms: u64,
    /// Absolute owning-phase deadline, enforced across Fine Correction too.
    deadline_ms: u64,
    /// Fault reported when the owning-phase deadline passes.
    deadline_fault: DriveFault,
    /// Fine-landing policy: fallback tolerance and short-step stopping mode.
    policy: FineLandingPolicy,
    /// Yaw and sample time that anchored the current braked-rest window.
    rest_anchor: Option<(f32, u64)>,
    /// The terminal result, present once the correction has finished.
    terminal: Option<CorrectionTerminal>,
    /// Shared Correction Step state and phase machine.
    steps: CorrectionStepState,
    /// Filtered yaw-rate estimator carried over from the turn.
    estimator: YawRateEstimator,
    /// Observed stop behaviour used for Predicted Rest.
    stop_model: StopModel,
    /// Resolved robot-intrinsic drive tuning for the calibrated paths.
    tuning: DriveTuning,
    /// The latest measured rest delta in the step's direction (degrees).
    last_rest_delta_deg: Option<f32>,
}

impl Correction {
    /// Seed Fine Correction from the Undershoot Handoff.
    ///
    /// The handoff seeds the phase's target, handoff yaw and approach direction;
    /// the handoff sample seeds the stale-sample check; the estimator and stop
    /// model carry over from the owning phase, and the handoff brake becomes the
    /// first observed stop once Braked Rest is confirmed.
    #[must_use]
    pub const fn new(handoff: Handoff) -> Self {
        let Handoff {
            target_yaw_deg,
            yaw_deg,
            direction,
            tolerance_deg,
            policy,
            times,
            estimator,
            stop_model,
            tuning,
        } = handoff;
        let HandoffTimes {
            sample_ms,
            started_at_ms,
            deadline_ms,
            deadline_fault,
            now_ms,
        } = times;
        let estimator = if policy.responsive_short_steps {
            estimator.with_filter_tau_ms(FINE_STEP_RATE_FILTER_TAU_MS)
        } else {
            estimator
        };
        Self {
            heading: HeadingTarget::new(target_yaw_deg, yaw_deg, direction, tolerance_deg),
            last_sample_ms: sample_ms,
            started_at_ms,
            deadline_ms,
            deadline_fault,
            policy,
            rest_anchor: None,
            terminal: None,
            steps: CorrectionStepState::new(yaw_deg, estimator.rate_deg_per_ms(), now_ms, tuning),
            estimator,
            stop_model,
            tuning,
            last_rest_delta_deg: None,
        }
    }

    /// Advance Fine Correction by one action.
    ///
    /// Pure: every time and sample comes from `obs`. Decision-only phases
    /// (rest expiry, iteration entry) are resolved inside this call, so every
    /// return is exactly one action for the adapter.
    pub fn step(&mut self, obs: &Observation) -> IntentAction {
        loop {
            if !matches!(self.steps.phase, Phase::Finished) && obs.now_ms > self.deadline_ms {
                return self.fail_overall_timeout(obs);
            }

            match self.steps.phase {
                Phase::Rest { deadline_ms, purpose } => {
                    if let Some(action) = self.rest_action(obs, deadline_ms, purpose) {
                        return action;
                    }
                }
                Phase::IterationEntry => {
                    if self.finished_at_rest() {
                        self.complete(obs.now_ms);
                        return IntentAction::Finished;
                    }

                    self.steps.enter_iteration();
                    let sign = self.heading.error_sign();
                    let remaining = self.heading.remaining();
                    self.steps.set_step_target(remaining, sign);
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
                        let onset = rate.is_some_and(|rate| rate.abs() >= self.tuning.motion_onset_rate_deg_per_ms);
                        if onset {
                            motion_onset = true;
                            self.steps.stalled = false;
                        }
                        self.steps.phase = Phase::Step {
                            deadline_ms,
                            stall_deadline_ms,
                            sign,
                            motion_onset,
                        };

                        if self.heading.error_sign() != sign {
                            self.begin_stop(obs.now_ms, sign, StepOutcome::Overshoot, motion_onset);
                            return IntentAction::BrakeAll;
                        }

                        if motion_onset {
                            let rate_toward =
                                rate.map_or(0.0, |rate| rate_toward_target(rate, self.heading.direction()));
                            let predicted_remaining =
                                self.remaining_deg() - rate_toward * self.stop_model.stop_time_ms();
                            if self.steps.step_target_reached(predicted_remaining, sign) {
                                self.begin_stop(obs.now_ms, sign, StepOutcome::PredictedRestReached, motion_onset);
                                return IntentAction::BrakeAll;
                            }
                        }
                    }

                    if !motion_onset && obs.now_ms >= stall_deadline_ms {
                        self.begin_stop(obs.now_ms, sign, StepOutcome::Stalled, motion_onset);
                        self.steps.stalled = true;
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
        self.heading.last_yaw()
    }

    /// Signed remaining angle to the target, in degrees.
    ///
    /// Positive means the turn still needs to move in the commanded direction;
    /// negative means it has gone past the target.
    #[must_use]
    pub const fn remaining_deg(&self) -> f32 {
        self.heading.remaining()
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
            .predicted_rest_yaw(self.last_yaw(), self.estimator.rate_deg_per_ms())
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

    /// The latest measured Correction Step rest delta in the step's direction.
    #[cfg(feature = "trace")]
    #[must_use]
    pub const fn rest_delta_deg(&self) -> Option<f32> {
        self.last_rest_delta_deg
    }

    /// The adaptive heading target for the current or next Correction Step.
    #[cfg(feature = "trace")]
    #[must_use]
    pub const fn step_target_yaw_deg(&self) -> f32 {
        self.heading.yaw_for_remaining(self.steps.step_target_error)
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

    /// Take the terminal result once the correction has finished.
    pub const fn take_terminal(&mut self) -> Option<CorrectionTerminal> {
        self.terminal.take()
    }

    /// Consume a fresh yaw sample from `obs`, if there is one.
    ///
    /// Returns the consumed sample when it is newer than the last one.
    fn absorb(&mut self, obs: &Observation) -> Option<YawSample> {
        match obs.yaw {
            Some(sample) if sample.timestamp_ms > self.last_sample_ms => {
                self.heading.observe(sample.yaw_deg);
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
                    if normalize_angle_deg(sample.yaw_deg - anchor_yaw).abs() > self.tuning.rest_delta_deg {
                        self.rest_anchor = Some((sample.yaw_deg, sample.timestamp_ms));
                    } else if sample.timestamp_ms.saturating_sub(anchor_ms) >= REST_WINDOW_MS {
                        self.rest_anchor = Some((sample.yaw_deg, sample.timestamp_ms));
                        self.confirm_rest(sample.yaw_deg);
                        self.measure_step_response(sample.yaw_deg);
                        let converged = self.converged();
                        let finished_at_rest = self.finished_at_rest();
                        let within_fallback = self.within_fallback();
                        let remaining = self.heading.remaining();
                        let error_sign = self.heading.error_sign();
                        let tuning = self.tuning;
                        let confirmation = self.steps.confirm_rest(
                            purpose,
                            converged,
                            finished_at_rest,
                            within_fallback,
                            remaining,
                            error_sign,
                            &tuning,
                        );
                        match confirmation {
                            RestConfirmation::Complete => {
                                self.set_terminal(None, obs.now_ms);
                                return Some(IntentAction::Finished);
                            }
                            RestConfirmation::Exhausted => {
                                self.set_terminal(Some(DriveFault::CorrectionExhausted), obs.now_ms);
                                return Some(IntentAction::Finished);
                            }
                            RestConfirmation::IterationEntry => return None,
                            RestConfirmation::RetryStep { sign } => return Some(self.begin_step(obs.now_ms, sign)),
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
        let min_rate = if self.policy.responsive_short_steps {
            self.tuning.fine_stop_observe_rate_deg_per_ms
        } else {
            self.tuning.min_stop_observe_rate_deg_per_ms
        };
        if let Some(stop) = self.steps.pending_stop.take() {
            self.stop_model
                .observe_stop_with_min_rate(stop.position, stop.rate_per_ms, rest_yaw, min_rate);
        }
        self.estimator.reset_motion();
    }

    /// Measure the rest delta of the step that just reached Braked Rest and blend
    /// its response ratio into the adaptive step gain.
    fn measure_step_response(&mut self, rest_yaw: f32) {
        let post_remaining = self.heading.remaining_at(rest_yaw);
        let tuning = self.tuning;
        if let Some(measured) =
            self.steps
                .measure_step_response(post_remaining, MIN_PREDICTED_STEP_DELTA_DEG, false, &tuning)
        {
            self.last_rest_delta_deg = Some(measured.rest_delta);
        }
    }

    /// Enter the next Correction Step and return its guard-bypassing action.
    fn begin_step(&mut self, now_ms: u64, sign: i8) -> IntentAction {
        let speeds = self.step_speeds(sign);
        self.steps.begin_step(now_ms, sign, speeds)
    }

    /// Begin the braked rest check after a step ends at `now_ms`.
    fn begin_stop(&mut self, now_ms: u64, sign: i8, outcome: StepOutcome, motion_onset: bool) {
        let rate = self.estimator.rate_deg_per_ms();
        let yaw = self.heading.last_yaw();
        let expected_delta = if motion_onset {
            let predicted_rest = self.stop_model.predicted_rest_yaw(yaw, rate);
            let predicted_remaining = self.heading.remaining_at(predicted_rest);
            self.steps.expected_step_delta(sign, predicted_remaining)
        } else {
            0.0
        };
        self.rest_anchor = None;
        let tuning = self.tuning;
        self.steps
            .begin_stop(now_ms, sign, outcome, motion_onset, yaw, rate, expected_delta, &tuning);
    }

    /// Fail the correction when the owning phase's overall deadline has passed.
    ///
    /// A running Correction Step brakes before finishing; any other phase is
    /// already braked or between actions and finishes directly.
    fn fail_overall_timeout(&mut self, obs: &Observation) -> IntentAction {
        if matches!(self.steps.phase, Phase::Step { .. }) {
            self.absorb(obs);
            self.steps.pending_step = None;
            self.fail(self.deadline_fault, obs.now_ms);
            IntentAction::BrakeAll
        } else {
            self.fail(self.deadline_fault, obs.now_ms);
            IntentAction::Finished
        }
    }

    /// Whether the remaining error is inside the handoff's tolerance.
    fn converged(&self) -> bool {
        self.remaining_deg().abs() <= self.heading.tolerance_deg()
    }

    /// Whether the remaining error is inside the handoff's optional fallback.
    fn within_fallback(&self) -> bool {
        self.policy
            .fallback_tolerance_deg
            .is_some_and(|fallback| self.remaining_deg().abs() <= fallback)
    }

    /// Whether the landing completes at the current resting yaw: either inside
    /// the target tolerance, or resolution-limited inside the optional fallback
    /// because another full step would likely worsen the error.
    fn finished_at_rest(&self) -> bool {
        self.converged() || self.resolution_limited_within_fallback()
    }

    /// Whether the remaining error cannot be improved by another full step: it is
    /// inside the optional fallback and no larger than
    /// [`FINE_EARLY_STOP_STEP_FRACTION`] of the last measured step rest delta.
    fn resolution_limited_within_fallback(&self) -> bool {
        if !self.within_fallback() {
            return false;
        }
        let Some(last_delta) = self.last_rest_delta_deg else {
            return false;
        };
        self.remaining_deg().abs() <= last_delta.abs() * FINE_EARLY_STOP_STEP_FRACTION
    }

    /// The track speeds for one Correction Step at the current effort.
    ///
    /// A positive error keeps the commanded direction; a non-positive one
    /// reverses it.
    fn step_speeds(&self, sign: i8) -> (i8, i8) {
        rotation_step_speeds(self.steps.effort, sign, self.heading.direction())
    }

    /// Record a successful convergence that needs no further motor command.
    const fn complete(&mut self, now_ms: u64) {
        self.steps.complete();
        self.set_terminal(None, now_ms);
    }

    /// Record a terminal correction failure at `now_ms`.
    fn fail(&mut self, fault: DriveFault, now_ms: u64) {
        self.steps.fail();
        self.set_terminal(Some(fault), now_ms);
    }

    /// Write the correction-inclusive terminal result at `now_ms`.
    const fn set_terminal(&mut self, fault: Option<DriveFault>, now_ms: u64) {
        self.terminal = Some(self.terminal_result(fault, now_ms));
    }

    /// The correction-inclusive terminal result at `now_ms`.
    const fn terminal_result(&self, fault: Option<DriveFault>, now_ms: u64) -> CorrectionTerminal {
        CorrectionTerminal {
            fault,
            final_yaw_deg: self.heading.last_yaw(),
            angle_error_deg: -self.heading.remaining(),
            duration_ms: now_ms.saturating_sub(self.started_at_ms),
        }
    }
}
