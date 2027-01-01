//! The shared **Correction Step** state machine used by **Fine Correction** and
//! the **Travel Landing**.
//!
//! Both landings run the same adaptive step shape after their Undershoot
//! Handoff: Braked Rest checks, adaptive start effort, the stalled-step retry
//! ladder, Step Response adaptation, the iteration bound and the exhaustion
//! faults. The axis-specific pieces — the heading target or track progress, the
//! rest sensor, the stop model and the emitted speeds — stay with each owner;
//! this module owns the shared phase, transitions, adaptation and state.
//!
//! It is pure and allocation-free: every decision comes from the owner's
//! observation and the supplied probe values.

use crate::{
    DriveDirection, IntentAction, RotationDirection, StepOutcome,
    tuning::{
        DriveTuning, MAX_ITERATIONS, MAX_RESPONSE_GAIN, MIN_RESPONSE_GAIN, RESPONSE_GAIN_ALPHA, REST_TIMEOUT_MS,
        STALL_WINDOW_MS, STEP_SPEED_RETRY_STEP, STEP_TIMEOUT_MS,
    },
};

/// What to do once a Braked Rest check confirms rest.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RestPurpose {
    /// The initial rest after the Undershoot Handoff.
    Handoff,
    /// The rest after a step that ran to a normal, overshoot or timeout end.
    AfterStep,
    /// The rest after a stalled step, before retrying at a higher effort.
    StallRetry,
    /// The rest after a stalled step at the effort bound, before failing.
    StallExhausted,
}

/// Where a landing is between adapter actions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    /// Brake is latched; waiting for rest to confirm until `deadline_ms`.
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

/// The brake-time position and rate of a stop that is waiting for rest.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StopObservation {
    /// Position at the brake command (axis units: degrees or revolutions).
    pub position: f32,
    /// Filtered axis rate at the brake command (axis units per ms).
    pub rate_per_ms: Option<f32>,
}

/// One Correction Step's start state and predicted delta, used to adapt the next
/// step from the measured rest delta.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StepResponse {
    /// Error sign the step ran with (`+1` along the approach sense, `-1` reversed).
    pub sign: i8,
    /// Signed remaining error when the step started, in axis units.
    pub start_remaining: f32,
    /// Predicted rest delta in the step's direction at the brake, in axis units.
    pub expected_delta: f32,
    /// Whether the step broke away and its prediction can adapt the gain.
    pub adapt: bool,
}

/// The measured rest delta and optional Step Response ratio of a finished step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StepResponseMeasurement {
    /// Signed rest delta in the step's direction, in axis units.
    pub rest_delta: f32,
    /// Step Response ratio when the step adapted the gain.
    pub ratio: Option<f32>,
}

/// What a confirmed Braked Rest transitions to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RestConfirmation {
    /// The landing converged; finish with no fault.
    Complete,
    /// The landing exhausted its Correction Steps; finish with
    /// `CorrectionExhausted`.
    Exhausted,
    /// Continue at `IterationEntry` in the same call.
    IterationEntry,
    /// Retry the step at the current error sign.
    RetryStep {
        /// Current error sign for the retried step.
        sign: i8,
    },
}

/// The shared Correction Step state carried by both landing phase machines.
pub struct CorrectionStepState {
    /// Zero-based index of the current or latest Correction Step.
    pub iteration: u8,
    /// Where the phase machine is between adapter actions.
    pub phase: Phase,
    /// The stop whose rest position has not been observed yet.
    pub pending_stop: Option<StopObservation>,
    /// The last step's start state and predicted delta, awaiting its rest delta.
    pub pending_step: Option<StepResponse>,
    /// Active response gain, bounded to [`MIN_RESPONSE_GAIN`]..[`MAX_RESPONSE_GAIN`].
    pub response_gain: f32,
    /// Adaptive start effort for the next Correction Step.
    pub step_start_effort: u8,
    /// Signed remaining-error target for the current or next Correction Step.
    pub step_target_error: f32,
    /// Signed remaining error when the current step started, in axis units.
    pub step_start_remaining: f32,
    /// Current Correction Step effort (0-100 %).
    pub effort: u8,
    /// Stalled-step retries used on the current Correction Step.
    pub retry: u8,
    /// Whether the current or latest step has stalled and not yet broken away.
    pub stalled: bool,
    /// Current or latest Correction Step outcome/detail.
    pub step_outcome: Option<StepOutcome>,
}

impl CorrectionStepState {
    /// Seed the step state from the Undershoot Handoff.
    #[must_use]
    pub const fn new(
        handoff_position: f32,
        handoff_rate_per_ms: Option<f32>,
        now_ms: u64,
        tuning: DriveTuning,
    ) -> Self {
        Self {
            iteration: 0,
            phase: Phase::Rest {
                deadline_ms: now_ms.saturating_add(REST_TIMEOUT_MS),
                purpose: RestPurpose::Handoff,
            },
            pending_stop: Some(StopObservation {
                position: handoff_position,
                rate_per_ms: handoff_rate_per_ms,
            }),
            pending_step: None,
            response_gain: MIN_RESPONSE_GAIN,
            step_start_effort: tuning.step_speed_start,
            step_target_error: 0.0,
            step_start_remaining: 0.0,
            effort: tuning.step_speed_start,
            retry: 0,
            stalled: false,
            step_outcome: None,
        }
    }

    /// Reset the retry ladder and effort for a fresh step at `IterationEntry`.
    pub const fn enter_iteration(&mut self) {
        self.retry = 0;
        self.effort = self.step_start_effort;
        self.stalled = false;
    }

    /// Record the current error as the start of a step and derive its adaptive
    /// target.
    pub fn set_step_target(&mut self, remaining: f32, sign: i8) {
        self.step_start_remaining = remaining;
        let shortfall = remaining.abs() * self.step_target_shortfall();
        self.step_target_error = if sign > 0 { shortfall } else { -shortfall };
    }

    /// Signed delta from the step start to `predicted_remaining` in the step's
    /// direction.
    pub const fn expected_step_delta(&self, sign: i8, predicted_remaining: f32) -> f32 {
        let sign_f = if sign > 0 { 1.0 } else { -1.0 };
        sign_f * (self.step_start_remaining - predicted_remaining)
    }

    /// Enter the next Correction Step and return its guard-bypassing action.
    pub const fn begin_step(&mut self, now_ms: u64, sign: i8, (left, right): (i8, i8)) -> IntentAction {
        self.step_outcome = Some(StepOutcome::Running);
        self.phase = Phase::Step {
            deadline_ms: now_ms.saturating_add(STEP_TIMEOUT_MS),
            stall_deadline_ms: now_ms.saturating_add(STALL_WINDOW_MS),
            sign,
            motion_onset: false,
        };
        IntentAction::CorrectionStep { left, right }
    }

    /// Begin the braked rest check after a step ends at `now_ms`.
    #[allow(clippy::too_many_arguments)]
    pub const fn begin_stop(
        &mut self,
        now_ms: u64,
        sign: i8,
        outcome: StepOutcome,
        motion_onset: bool,
        position: f32,
        rate_per_ms: Option<f32>,
        expected_delta: f32,
        tuning: &DriveTuning,
    ) {
        self.step_outcome = Some(outcome);
        self.pending_stop = Some(StopObservation { position, rate_per_ms });
        self.pending_step = Some(StepResponse {
            sign,
            start_remaining: self.step_start_remaining,
            expected_delta,
            adapt: motion_onset,
        });
        let purpose = match outcome {
            StepOutcome::Stalled if self.effort >= tuning.step_speed_max => RestPurpose::StallExhausted,
            StepOutcome::Stalled => RestPurpose::StallRetry,
            _ => RestPurpose::AfterStep,
        };
        self.phase = Phase::Rest {
            deadline_ms: now_ms.saturating_add(REST_TIMEOUT_MS),
            purpose,
        };
    }

    /// Measure the rest delta of the step that just reached Braked Rest and blend
    /// its response ratio into the adaptive step gain.
    ///
    /// `reject_non_finite_ratio` keeps the travel path's stricter ratio guard;
    /// the rotation path has always adapted from the raw ratio.
    pub fn measure_step_response(
        &mut self,
        post_remaining: f32,
        min_predicted_delta: f32,
        reject_non_finite_ratio: bool,
        tuning: &DriveTuning,
    ) -> Option<StepResponseMeasurement> {
        let response = self.pending_step.take()?;
        let sign_f = if response.sign > 0 { 1.0 } else { -1.0 };
        let rest_delta = sign_f * (response.start_remaining - post_remaining);
        if !rest_delta.is_finite() {
            return None;
        }
        if !response.adapt || response.expected_delta.abs() < min_predicted_delta {
            return Some(StepResponseMeasurement {
                rest_delta,
                ratio: None,
            });
        }
        let step_response = rest_delta / response.expected_delta;
        if reject_non_finite_ratio && !step_response.is_finite() {
            return Some(StepResponseMeasurement {
                rest_delta,
                ratio: None,
            });
        }
        let ratio = step_response.clamp(MIN_RESPONSE_GAIN, MAX_RESPONSE_GAIN);
        let blended = self.response_gain + RESPONSE_GAIN_ALPHA * (ratio - self.response_gain);
        self.response_gain = blended.clamp(MIN_RESPONSE_GAIN, MAX_RESPONSE_GAIN);
        self.update_step_effort(step_response, tuning);
        Some(StepResponseMeasurement {
            rest_delta,
            ratio: Some(step_response),
        })
    }

    /// Adapt the next step's start effort from the observed rest response.
    ///
    /// A Step Response at or below [`crate::tuning::STEP_RESPONSE_KEEP_EFFORT`] is
    /// treated as a high-friction floor and keeps the full breakaway effort; a
    /// Step Response at or above [`crate::tuning::STEP_RESPONSE_FULL_REDUCTION`]
    /// reduces the effort to [`crate::tuning::STEP_SPEED_MIN`], linearly in
    /// between. Reductions apply immediately; recovery toward full effort
    /// advances halfway toward the target per observed response so a single
    /// sticky sample does not jump the step back to full aggressiveness.
    fn update_step_effort(&mut self, ratio: f32, tuning: &DriveTuning) {
        let target = tuning.start_effort_for_step_response(ratio);
        if target < self.step_start_effort {
            self.step_start_effort = target;
        } else if target > self.step_start_effort {
            self.step_start_effort = (self.step_start_effort + target).div_ceil(2);
        }
    }

    /// Apply the common Braked Rest transitions: completion, iteration bound,
    /// fallback acceptance, stall retry and exhaustion.
    #[allow(clippy::too_many_arguments)]
    pub fn confirm_rest(
        &mut self,
        purpose: RestPurpose,
        converged: bool,
        finished_at_rest: bool,
        within_fallback: bool,
        remaining: f32,
        error_sign: i8,
        tuning: &DriveTuning,
    ) -> RestConfirmation {
        if matches!(purpose, RestPurpose::StallRetry | RestPurpose::StallExhausted) && converged {
            self.complete();
            return RestConfirmation::Complete;
        }
        match purpose {
            RestPurpose::Handoff => {
                self.phase = Phase::IterationEntry;
                RestConfirmation::IterationEntry
            }
            RestPurpose::AfterStep => {
                if finished_at_rest {
                    self.complete();
                    return RestConfirmation::Complete;
                }
                self.iteration = self.iteration.saturating_add(1);
                if self.iteration >= MAX_ITERATIONS {
                    if within_fallback {
                        self.complete();
                        RestConfirmation::Complete
                    } else {
                        self.exhaust();
                        RestConfirmation::Exhausted
                    }
                } else {
                    self.phase = Phase::IterationEntry;
                    RestConfirmation::IterationEntry
                }
            }
            RestPurpose::StallRetry => {
                self.retry = self.retry.saturating_add(1);
                self.effort = self
                    .effort
                    .saturating_add(STEP_SPEED_RETRY_STEP)
                    .min(tuning.step_speed_max);
                self.set_step_target(remaining, error_sign);
                RestConfirmation::RetryStep { sign: error_sign }
            }
            RestPurpose::StallExhausted => {
                self.exhaust();
                RestConfirmation::Exhausted
            }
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
    pub fn step_target_reached(&self, predicted_remaining: f32, sign: i8) -> bool {
        let sign_f = if sign > 0 { 1.0 } else { -1.0 };
        sign_f * predicted_remaining <= sign_f * self.step_target_error
    }

    /// Record a successful convergence that needs no further motor command.
    pub const fn complete(&mut self) {
        self.step_outcome = Some(StepOutcome::Converged);
        self.phase = Phase::Finished;
    }

    /// Record the exhaustion failure after the last iteration.
    pub fn exhaust(&mut self) {
        self.step_outcome = Some(StepOutcome::Exhausted);
        self.fail();
    }

    /// Record a terminal failure, preserving an exhausted outcome.
    pub fn fail(&mut self) {
        if self.step_outcome != Some(StepOutcome::Exhausted) {
            self.step_outcome = Some(StepOutcome::Unconverged);
        }
        self.phase = Phase::Finished;
    }
}

/// The track speeds for one rotation Correction Step at the current effort.
///
/// A positive error keeps the commanded direction; a non-positive one reverses
/// it.
pub fn rotation_step_speeds(effort: u8, sign: i8, direction: RotationDirection) -> (i8, i8) {
    let speed = i8::try_from(effort).unwrap_or(i8::MAX);
    let effective_direction = if sign > 0 { direction } else { opposite(direction) };
    match effective_direction {
        RotationDirection::Clockwise => (speed, -speed),
        RotationDirection::CounterClockwise => (-speed, speed),
    }
}

/// The track speeds for one travel Correction Step at the current effort.
///
/// A positive error moves both tracks in the travel direction; a negative one
/// reverses them.
pub fn travel_step_speeds(effort: u8, sign: i8, direction: DriveDirection) -> (i8, i8) {
    let speed = i8::try_from(effort).unwrap_or(i8::MAX);
    let travel_sign = match direction {
        DriveDirection::Forward => 1,
        DriveDirection::Reverse => -1,
    };
    let command_sign = if sign > 0 { travel_sign } else { -travel_sign };
    let signed = command_sign * speed;
    (signed, signed)
}

/// The opposite rotation direction.
const fn opposite(direction: RotationDirection) -> RotationDirection {
    match direction {
        RotationDirection::Clockwise => RotationDirection::CounterClockwise,
        RotationDirection::CounterClockwise => RotationDirection::Clockwise,
    }
}
