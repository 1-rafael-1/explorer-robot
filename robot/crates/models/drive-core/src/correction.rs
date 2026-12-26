//! The provisional post-stop rotation correction policy.
//!
//! An explicit phase machine: a braked rest check after the stationary turn
//! brakes, a torque-ladder pulse, a braked post-pulse rest check, then the next
//! iteration or a terminal result. It runs only for a stationary turn that
//! reached the target tolerance; a while-moving turn never enters it.
//!
//! The module is pure. It reads only [`Observation::now_ms`] and
//! [`Observation::yaw`], never reads a clock, starts a sensor, commands a motor
//! or allocates, and it returns [`IntentAction`]s for the adapter to execute. A
//! sleep becomes [`IntentAction::WaitUntil`].
//!
//! The policy is provisional and isolated: the physical result is recorded on
//! the bench, not gated. The transitions, the torque ladder, the overshoot
//! accounting, the rest window, the per-iteration timeout and the exhaustion
//! path are pinned by host tests.
//!
//! # Policy
//!
//! Every stop is an active [`IntentAction::BrakeAll`] (the adapter's Latched
//! Stop), never a zero `SetTracks` coast; a later pulse [`IntentAction::CorrectionStep`]
//! clears the brake latch and bypasses the **Motor Inrush Guard**. The 50 %
//! breakaway floor is kept because the assembled robot needs it to move
//! reliably, and braking removes the freewheel coast that otherwise carried a
//! pulse past the target.
//!
//! 1. **Braked rest check** — after the stationary turn brakes (and after every
//!    pulse stops), poll fresh yaw samples every [`REST_POLL_MS`]. The robot is
//!    at rest once the yaw stays within [`REST_DELTA_DEG`] of a window anchor
//!    for [`REST_WINDOW_MS`]; a larger move restarts the window. The wait is
//!    bounded by [`REST_TIMEOUT_MS`] and fails with `CorrectionTimeout` if rest
//!    is not confirmed. No convergence or telemetry is accepted from a moving
//!    sample.
//! 2. **Iteration entry** — converge at the resting yaw if
//!    `|error| <= TOLERANCE_DEG`. Otherwise count an overshoot when the error
//!    sign flipped since the previous iteration, and emit the next pulse.
//! 3. **Pulse** — a pulse at the torque-ladder speed whose sign follows the
//!    error. While it runs, a fresh sample either converges, flips the error
//!    sign (an overshoot) or neither. A converged, flipped or timed-out pulse
//!    brakes immediately and hands over to the post-pulse rest check; a
//!    while-moving sample is never the terminal yaw.
//! 4. **Post-pulse rest check** — evaluate at the resting yaw. Convergence
//!    finishes at that resting yaw; otherwise increment the iteration and
//!    continue. After [`MAX_ITERATIONS`] pulses without convergence the
//!    correction is exhausted.

use libm::roundf;

use crate::{
    CompletionTelemetry, DriveFault, DriveOutcome, IntentAction, Observation, RotationDirection, YawSample,
    rotation::normalize_angle,
};

// ── Correction policy constants ──────────────────────────────────────────────

/// Acceptable angle error in degrees.
const TOLERANCE_DEG: f32 = 0.5;
/// Maximum correction iterations (pulses) after the initial turn stops.
const MAX_ITERATIONS: u8 = 15;
/// Maximum time to wait for the braked robot to rest at each stop (ms).
const REST_TIMEOUT_MS: u64 = 500;
/// Poll interval for fresh yaw samples while waiting for braked rest (ms).
const REST_POLL_MS: u64 = 50;
/// Maximum yaw movement allowed across the rest window (degrees).
const REST_DELTA_DEG: f32 = 0.2;
/// Time the yaw must stay inside [`REST_DELTA_DEG`] to confirm rest (ms).
const REST_WINDOW_MS: u64 = 150;
/// Starting speed for the first pulse (0-100 %).
///
/// The assembled robot needs at least 50 % to break away reliably; earlier
/// 25–35 % pulses clicked without moving and exhausted the correction. Each
/// pulse is a **Correction Step** that bypasses the Motor Inrush Guard through
/// its dedicated action (ADR-0067). This speed and `ITER_TIMEOUT_MS` are retuned
/// only if the iteration count or a pulse timeout degrades as a result.
const SPEED_START: u8 = 60;
/// Speed reduction per iteration.
const SPEED_STEP: u8 = 2;
/// Minimum speed floor for a pulse (0-100 %).
const SPEED_MIN: u8 = 50;
/// Maximum time a single pulse may run before it stops and moves on (ms).
const ITER_TIMEOUT_MS: u64 = 400;
/// Poll interval while a pulse runs and no fresh sample is available (ms).
const POLL_INTERVAL_MS: u64 = 5;
/// Proportional gain from degrees of error to speed units.
const SPEED_PER_DEG: f32 = 6.0;

// ── Phase machine ─────────────────────────────────────────────────────────────

/// Where the correction phase is between adapter actions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    /// Brake is latched; waiting for fresh yaw samples to confirm rest until
    /// `deadline_ms`.
    Rest {
        /// Absolute time at which the braked rest check times out.
        deadline_ms: u64,
        /// Whether this rest check follows a pulse, and so increments the
        /// iteration and checks the exhaustion limit when it ends.
        after_pulse: bool,
    },
    /// Check convergence, then emit a pulse or finish.
    IterationEntry,
    /// A pulse runs until `deadline_ms`; a fresh sample may converge, overshoot
    /// or be ignored.
    Pulse {
        /// Absolute per-iteration timeout.
        deadline_ms: u64,
        /// Error sign the pulse started with, for overshoot detection.
        sign: i8,
    },
    /// `Finished` has been emitted.
    Finished,
}

/// The correction phase's state, seeded by the turn that just stopped.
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
    /// Index of the current pulse, from zero.
    iteration: u8,
    /// Overshoots counted during the correction.
    overshoot_count: u8,
    /// Error sign at the previous iteration entry, for inter-iteration overshoots.
    last_error_sign: i8,
    /// Yaw and sample time that anchored the current braked-rest window.
    rest_anchor: Option<(f32, u64)>,
    /// The terminal outcome, present once the correction has finished.
    outcome: Option<DriveOutcome>,
    /// Where the phase machine is between adapter actions.
    phase: Phase,
}

impl Correction {
    /// Seed the correction from the stopped turn.
    ///
    /// `anchor_yaw` and `anchor_sample_ms` are the turn's final sample; they seed
    /// the phase's angle state and stale-sample check, so the correction continues
    /// from the turn's last measurement.
    pub const fn new(
        target_yaw: f32,
        start_yaw: Option<f32>,
        direction: RotationDirection,
        anchor_yaw: f32,
        anchor_sample_ms: u64,
        started_at_ms: u64,
        now_ms: u64,
    ) -> Self {
        Self {
            target_yaw,
            start_yaw,
            direction,
            last_yaw: anchor_yaw,
            last_sample_ms: anchor_sample_ms,
            started_at_ms,
            iteration: 0,
            overshoot_count: 0,
            last_error_sign: 0,
            rest_anchor: None,
            outcome: None,
            phase: Phase::Rest {
                deadline_ms: now_ms.saturating_add(REST_TIMEOUT_MS),
                after_pulse: false,
            },
        }
    }

    /// Advance the correction by one action.
    ///
    /// Pure: every time and sample comes from `obs`. Decision-only phases
    /// (rest expiry, iteration entry) are resolved inside this call, so every
    /// return is exactly one action for the adapter.
    pub fn step(&mut self, obs: &Observation) -> IntentAction {
        loop {
            match self.phase {
                Phase::Rest {
                    deadline_ms,
                    after_pulse,
                } => {
                    if let Some(sample) = self.absorb(obs) {
                        match self.rest_anchor {
                            Some((anchor_yaw, anchor_ms)) => {
                                if normalize_angle(sample.yaw_deg - anchor_yaw).abs() > REST_DELTA_DEG {
                                    self.rest_anchor = Some((sample.yaw_deg, sample.timestamp_ms));
                                } else if sample.timestamp_ms.saturating_sub(anchor_ms) >= REST_WINDOW_MS {
                                    self.rest_anchor = Some((sample.yaw_deg, sample.timestamp_ms));
                                    if after_pulse {
                                        if self.converged() {
                                            self.complete(obs.now_ms);
                                            return IntentAction::Finished;
                                        }
                                        self.iteration = self.iteration.saturating_add(1);
                                        if self.iteration >= MAX_ITERATIONS {
                                            self.exhaust(obs.now_ms);
                                            return IntentAction::Finished;
                                        }
                                    }
                                    self.phase = Phase::IterationEntry;
                                    continue;
                                }
                            }
                            None => {
                                self.rest_anchor = Some((sample.yaw_deg, sample.timestamp_ms));
                            }
                        }
                    }

                    if obs.now_ms >= deadline_ms {
                        self.fail(DriveFault::CorrectionTimeout, obs.now_ms);
                        return IntentAction::Finished;
                    }

                    let next_deadline = obs.now_ms.saturating_add(REST_POLL_MS).min(deadline_ms);
                    return IntentAction::WaitUntil {
                        deadline_ms: next_deadline,
                    };
                }
                Phase::IterationEntry => {
                    if self.converged() {
                        self.complete(obs.now_ms);
                        return IntentAction::Finished;
                    }

                    let sign = self.error_sign();
                    if self.last_error_sign != 0 && sign != self.last_error_sign {
                        self.overshoot_count = self.overshoot_count.saturating_add(1);
                    }
                    self.last_error_sign = sign;

                    let (left, right) = self.pulse_speeds();
                    self.phase = Phase::Pulse {
                        deadline_ms: obs.now_ms.saturating_add(ITER_TIMEOUT_MS),
                        sign,
                    };
                    return IntentAction::CorrectionStep { left, right };
                }
                Phase::Pulse { deadline_ms, sign } => {
                    if obs.now_ms > deadline_ms {
                        // Consume any sample already in this observation so the
                        // rest window starts from samples after the brake.
                        self.absorb(obs);
                        self.start_rest(obs.now_ms, true);
                        return IntentAction::BrakeAll;
                    }

                    if self.absorb(obs).is_some() {
                        if self.converged() {
                            // A moving sample is not the resting yaw: brake and
                            // let the post-pulse rest check re-evaluate the error.
                            self.start_rest(obs.now_ms, true);
                            return IntentAction::BrakeAll;
                        }
                        if self.error_sign() != sign {
                            self.overshoot_count = self.overshoot_count.saturating_add(1);
                            self.start_rest(obs.now_ms, true);
                            return IntentAction::BrakeAll;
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
    pub const fn last_yaw(&self) -> f32 {
        self.last_yaw
    }

    /// Signed remaining angle to the target, in degrees.
    ///
    /// Positive means the turn still needs to move in the commanded direction;
    /// negative means it has gone past the target.
    pub fn remaining_deg(&self) -> f32 {
        let diff = normalize_angle(self.last_yaw - self.target_yaw);
        match self.direction {
            RotationDirection::Clockwise => diff,
            RotationDirection::CounterClockwise => -diff,
        }
    }

    /// Take the terminal outcome once the correction has finished.
    pub const fn take_outcome(&mut self) -> Option<DriveOutcome> {
        self.outcome.take()
    }

    /// Consume a fresh yaw sample from `obs`, if there is one.
    ///
    /// Returns the consumed sample when it is newer than the last one.
    const fn absorb(&mut self, obs: &Observation) -> Option<YawSample> {
        match obs.yaw {
            Some(sample) if sample.timestamp_ms > self.last_sample_ms => {
                self.last_yaw = sample.yaw_deg;
                self.last_sample_ms = sample.timestamp_ms;
                Some(sample)
            }
            _ => None,
        }
    }

    /// Enter a braked rest check at `now_ms`.
    const fn start_rest(&mut self, now_ms: u64, after_pulse: bool) {
        self.rest_anchor = None;
        self.phase = Phase::Rest {
            deadline_ms: now_ms.saturating_add(REST_TIMEOUT_MS),
            after_pulse,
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

    /// The track speeds for this iteration's pulse, using the torque ladder.
    ///
    /// The base speed scales with error magnitude (~6 speed units per degree),
    /// clamps between [`SPEED_MIN`] and [`SPEED_START`], then steps down by
    /// [`SPEED_STEP`] per iteration. A positive error keeps the commanded
    /// direction; a non-positive one reverses it.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    fn pulse_speeds(&self) -> (i8, i8) {
        let error_deg = self.remaining_deg();

        let proportional =
            (roundf(error_deg.abs() * SPEED_PER_DEG).clamp(0.0, 255.0) as u8).clamp(SPEED_MIN, SPEED_START);
        let speed = proportional
            .saturating_sub(self.iteration.saturating_mul(SPEED_STEP))
            .max(SPEED_MIN);

        let effective_direction = if error_deg > 0.0 {
            self.direction
        } else {
            opposite(self.direction)
        };

        let speed = i8::try_from(speed).unwrap_or(i8::MAX);
        match effective_direction {
            RotationDirection::Clockwise => (speed, -speed),
            RotationDirection::CounterClockwise => (-speed, speed),
        }
    }

    /// Record a successful convergence that needs no further motor command.
    fn complete(&mut self, now_ms: u64) {
        self.outcome = Some(DriveOutcome::Completed {
            telemetry: self.telemetry(now_ms),
        });
        self.phase = Phase::Finished;
    }

    /// Record the exhaustion failure after the last iteration.
    fn exhaust(&mut self, now_ms: u64) {
        self.fail(DriveFault::CorrectionExhausted, now_ms);
    }

    /// Record a terminal correction failure at `now_ms`.
    fn fail(&mut self, fault: DriveFault, now_ms: u64) {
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
