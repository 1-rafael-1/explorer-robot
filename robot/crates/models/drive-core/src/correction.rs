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
    DriveFault, IntentAction, Observation, RotationDirection, YawRateEstimator, YawSample,
    correction_step::{
        CorrectionStepState, RestSample, StepFrame, StepObservation, StepResponseMeasurement, advance,
        rotation_step_speeds,
    },
    tuning::{DriveTuning, FINE_EARLY_STOP_STEP_FRACTION, FINE_STEP_RATE_FILTER_TAU_MS, MIN_PREDICTED_STEP_DELTA_DEG},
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
        advance(self, obs)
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
            .predicted_rest_position(self.last_yaw(), self.estimator.rate_deg_per_ms())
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
    pub const fn step_outcome(&self) -> Option<crate::StepOutcome> {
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

impl StepFrame for Correction {
    fn steps(&self) -> &CorrectionStepState {
        &self.steps
    }

    fn steps_mut(&mut self) -> &mut CorrectionStepState {
        &mut self.steps
    }

    fn tuning(&self) -> DriveTuning {
        self.tuning
    }

    fn overall_deadline_ms(&self) -> u64 {
        self.deadline_ms
    }

    fn overall_timeout_fault(&self) -> DriveFault {
        self.deadline_fault
    }

    fn rest_timeout_fault(&self) -> DriveFault {
        DriveFault::CorrectionTimeout
    }

    fn on_overall_timeout(&mut self, obs: &Observation) {
        self.absorb(obs);
    }

    fn rest_sample(&mut self, obs: &Observation) -> RestSample {
        self.absorb(obs)
            .map_or(RestSample::Unobserved, |sample| RestSample::Position {
                position: sample.yaw_deg,
                timestamp_ms: sample.timestamp_ms,
            })
    }

    fn confirm_rest(&mut self) {
        let rest_yaw = self.heading.last_yaw();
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

    fn on_step_response(&mut self, measurement: Option<StepResponseMeasurement>) {
        if let Some(measured) = measurement {
            self.last_rest_delta_deg = Some(measured.rest_delta);
        }
    }

    fn min_predicted_step_delta(&self) -> f32 {
        MIN_PREDICTED_STEP_DELTA_DEG
    }

    fn reject_non_finite_ratio(&self) -> bool {
        false
    }

    fn position(&self) -> f32 {
        self.heading.last_yaw()
    }

    fn rate(&self) -> Option<f32> {
        self.estimator.rate_deg_per_ms()
    }

    fn predicted_rest(&self) -> f32 {
        self.stop_model.predicted_rest_position(self.position(), self.rate())
    }

    fn remaining_at_position(&self, position: f32) -> f32 {
        self.heading.remaining_at(position)
    }

    fn remaining(&self) -> f32 {
        self.heading.remaining()
    }

    fn error_sign(&self) -> i8 {
        self.heading.error_sign()
    }

    fn converged(&self) -> bool {
        Self::converged(self)
    }

    fn completed_at_rest(&self) -> bool {
        self.finished_at_rest()
    }

    fn within_fallback(&self) -> bool {
        Self::within_fallback(self)
    }

    fn predicted_remaining_for_step(&self) -> f32 {
        let rate_toward = self
            .rate()
            .map_or(0.0, |rate| rate_toward_target(rate, self.heading.direction()));
        self.remaining_deg() - rate_toward * self.stop_model.stop_time_ms()
    }

    fn observe_step(&mut self, obs: &Observation) -> StepObservation {
        if self.absorb(obs).is_some() {
            let onset = self
                .rate()
                .is_some_and(|rate| rate.abs() >= self.tuning.motion_onset_rate_deg_per_ms);
            StepObservation {
                fresh: true,
                motion_onset: onset,
            }
        } else {
            StepObservation {
                fresh: false,
                motion_onset: false,
            }
        }
    }

    fn on_step_timeout(&mut self, obs: &Observation) {
        self.absorb(obs);
    }

    fn on_begin_step(&mut self, _sign: i8) {}

    fn on_begin_stop(&mut self) {}

    fn step_speeds(&self, effort: u8, sign: i8) -> (i8, i8) {
        rotation_step_speeds(effort, sign, self.heading.direction())
    }

    fn set_terminal(&mut self, fault: Option<DriveFault>, now_ms: u64) {
        self.terminal = Some(self.terminal_result(fault, now_ms));
    }
}
