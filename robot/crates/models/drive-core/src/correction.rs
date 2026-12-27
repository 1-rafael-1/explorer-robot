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
//!    by **Predicted Rest**, and the estimator's motion state resets. No
//!    convergence or telemetry is accepted from a moving sample.
//! 2. **Iteration entry** — converge at the resting yaw if
//!    `|error| <= TOLERANCE_DEG`. Otherwise emit the next **Correction Step**
//!    from rest at the fixed [`STEP_SPEED`] breakaway effort, toward the error's
//!    direction; a reversal happens only when the resting error has crossed the
//!    target.
//! 3. **Correction Step** — while the step runs, feed fresh samples to the
//!    yaw-rate estimator. The step ends when **Predicted Rest** reaches the
//!    target, provided **motion onset** has been seen (the minimum trigger), or
//!    when the heading crosses the target (overshoot), or at the per-step
//!    timeout. Any end brakes immediately and hands over to the post-step rest
//!    check; a while-moving sample is never the terminal yaw.
//! 4. **Post-step Braked Rest** — evaluate at the resting yaw. Convergence
//!    finishes at that resting yaw; otherwise increment the iteration and
//!    continue. After [`MAX_ITERATIONS`] steps without convergence the
//!    correction is exhausted.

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
/// Fixed breakaway effort for every basic Correction Step (0-100 %).
///
/// The assembled robot needs at least 50 % to break away reliably; 60 % sits in
/// the existing 50–60 % breakaway band. Step sizing and effort adaptation are the
/// next ticket; this layer uses one conservative fixed effort.
const STEP_SPEED: u8 = 60;
/// Maximum time a single Correction Step may run before it brakes (ms).
const STEP_TIMEOUT_MS: u64 = 400;
/// Poll interval while a Correction Step runs and no fresh sample is available
/// (ms).
const POLL_INTERVAL_MS: u64 = 5;
/// Minimum filtered yaw-rate magnitude that counts as motion onset (deg/ms).
///
/// A step cannot end on Predicted Rest alone before this trigger is seen, so a
/// predicted step that is too small cannot stall the controller; the per-step
/// timeout remains the escape hatch.
const MOTION_ONSET_RATE_DEG_PER_MS: f32 = 0.02;

// ── Phase machine ─────────────────────────────────────────────────────────────

/// Where the Fine Correction phase is between adapter actions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    /// Brake is latched; waiting for fresh yaw samples to confirm Braked Rest
    /// until `deadline_ms`.
    Rest {
        /// Absolute time at which the braked rest check times out.
        deadline_ms: u64,
        /// Whether this rest check follows a Correction Step, and so increments
        /// the iteration and checks the exhaustion limit when it ends.
        after_step: bool,
    },
    /// Check convergence, then emit a Correction Step or finish.
    IterationEntry,
    /// A Correction Step runs until `deadline_ms`; a fresh sample may end it
    /// once motion onset has occurred and Predicted Rest reaches the target.
    Step {
        /// Absolute per-step timeout.
        deadline_ms: u64,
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
            iteration: 0,
            rest_anchor: None,
            outcome: None,
            phase: Phase::Rest {
                deadline_ms: now_ms.saturating_add(REST_TIMEOUT_MS),
                after_step: false,
            },
            estimator,
            stop_model,
            pending_stop: Some(StopObservation {
                yaw_deg: anchor_yaw,
                rate_deg_per_ms: estimator.rate_deg_per_ms(),
            }),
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
            match self.phase {
                Phase::Rest {
                    deadline_ms,
                    after_step,
                } => {
                    if let Some(action) = self.rest_action(obs, deadline_ms, after_step) {
                        return action;
                    }
                }
                Phase::IterationEntry => {
                    if self.converged() {
                        self.complete(obs.now_ms);
                        return IntentAction::Finished;
                    }

                    let sign = self.error_sign();
                    let (left, right) = self.step_speeds(sign);
                    self.step_outcome = Some(StepOutcome::Running);
                    self.phase = Phase::Step {
                        deadline_ms: obs.now_ms.saturating_add(STEP_TIMEOUT_MS),
                        sign,
                        motion_onset: false,
                    };
                    return IntentAction::CorrectionStep { left, right };
                }
                Phase::Step {
                    deadline_ms,
                    sign,
                    motion_onset,
                } => {
                    if obs.now_ms > deadline_ms {
                        // Consume any sample already in this observation so the
                        // rest window starts from samples after the brake.
                        self.absorb(obs);
                        self.begin_stop(obs.now_ms, StepOutcome::Timeout);
                        return IntentAction::BrakeAll;
                    }

                    if self.absorb(obs).is_some() {
                        let rate = self.estimator.rate_deg_per_ms();
                        let onset = rate.is_some_and(|rate| rate.abs() >= MOTION_ONSET_RATE_DEG_PER_MS);
                        let motion_onset = motion_onset || onset;
                        self.phase = Phase::Step {
                            deadline_ms,
                            sign,
                            motion_onset,
                        };

                        if self.error_sign() != sign {
                            self.begin_stop(obs.now_ms, StepOutcome::Overshoot);
                            return IntentAction::BrakeAll;
                        }

                        if motion_onset {
                            let rate_toward = rate.map_or(0.0, |rate| rate_toward_target(rate, self.direction));
                            let predicted_remaining =
                                self.remaining_deg() - rate_toward * self.stop_model.stop_time_ms();
                            let reached = if sign > 0 {
                                predicted_remaining <= 0.0
                            } else {
                                predicted_remaining >= 0.0
                            };
                            if reached {
                                self.begin_stop(obs.now_ms, StepOutcome::PredictedRestReached);
                                return IntentAction::BrakeAll;
                            }
                        }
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
        let diff = normalize_angle(self.last_yaw - self.target_yaw);
        match self.direction {
            RotationDirection::Clockwise => diff,
            RotationDirection::CounterClockwise => -diff,
        }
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
    /// when rest is confirmed and the iteration entry should run.
    fn rest_action(&mut self, obs: &Observation, deadline_ms: u64, after_step: bool) -> Option<IntentAction> {
        if let Some(sample) = self.absorb(obs) {
            match self.rest_anchor {
                Some((anchor_yaw, anchor_ms)) => {
                    if normalize_angle(sample.yaw_deg - anchor_yaw).abs() > REST_DELTA_DEG {
                        self.rest_anchor = Some((sample.yaw_deg, sample.timestamp_ms));
                    } else if sample.timestamp_ms.saturating_sub(anchor_ms) >= REST_WINDOW_MS {
                        self.rest_anchor = Some((sample.yaw_deg, sample.timestamp_ms));
                        self.confirm_rest(sample.yaw_deg);
                        if after_step {
                            if self.converged() {
                                self.complete(obs.now_ms);
                                return Some(IntentAction::Finished);
                            }
                            self.iteration = self.iteration.saturating_add(1);
                            if self.iteration >= MAX_ITERATIONS {
                                self.exhaust(obs.now_ms);
                                return Some(IntentAction::Finished);
                            }
                        }
                        self.phase = Phase::IterationEntry;
                        return None;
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

    /// Begin the braked rest check after a step ends at `now_ms`.
    const fn begin_stop(&mut self, now_ms: u64, outcome: StepOutcome) {
        self.step_outcome = Some(outcome);
        self.pending_stop = Some(StopObservation {
            yaw_deg: self.last_yaw,
            rate_deg_per_ms: self.estimator.rate_deg_per_ms(),
        });
        self.start_rest(now_ms, true);
    }

    /// Enter a braked rest check at `now_ms`.
    const fn start_rest(&mut self, now_ms: u64, after_step: bool) {
        self.rest_anchor = None;
        self.phase = Phase::Rest {
            deadline_ms: now_ms.saturating_add(REST_TIMEOUT_MS),
            after_step,
        };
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

    /// The track speeds for one Correction Step at the fixed breakaway effort.
    ///
    /// A positive error keeps the commanded direction; a non-positive one
    /// reverses it.
    fn step_speeds(&self, sign: i8) -> (i8, i8) {
        let speed = i8::try_from(STEP_SPEED).unwrap_or(i8::MAX);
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

/// The opposite rotation direction.
const fn opposite(direction: RotationDirection) -> RotationDirection {
    match direction {
        RotationDirection::Clockwise => RotationDirection::CounterClockwise,
        RotationDirection::CounterClockwise => RotationDirection::Clockwise,
    }
}
