//! The rotation control law.
//!
//! This module owns the `RotateExact` intent: first-sample yaw anchoring, the
//! absolute target, the remaining-sign handling, ±180° normalisation, the
//! stationary and while-moving speed laws, ramp-down near the threshold, the
//! while-moving tolerance completion and overshoot reversal, the overall timeout
//! and the turn's completion telemetry. A stationary turn never completes on a
//! moving sample and never reverses at speed: its main phase brakes early with an
//! **Undershoot Handoff** using remaining heading, the filtered yaw rate, the
//! observed stop model and a margin, then hands over to **Fine Correction** in
//! [`crate::correction`], which owns Braked Rest, Correction Steps and the
//! terminal telemetry. A while-moving turn keeps its zero-speed stop contract.
//!
//! It is a pure step machine. It never reads a clock, starts a sensor,
//! commands a motor or allocates: every timestamp comes from the
//! [`Observation`], and every action is returned to the adapter to execute.
//! A sleep becomes [`IntentAction::WaitUntil`].

use drive_geometry::SPROCKET_CIRCUMFERENCE_CM;
use motor_cal::{Direction, DirectionalDistanceScale};

#[cfg(feature = "trace")]
use crate::HandoffState;
#[cfg(feature = "trace")]
use crate::Trace;
use crate::{
    CompletionTelemetry, DriveFault, DriveOutcome, EncoderSample, IntentAction, Observation, RotationDirection,
    RotationMotion, Step, YawRateEstimator, YawSample,
    correction::{Correction, Handoff},
    yaw_rate::{StopModel, rate_toward_target},
};

// ── Rotation control constants ───────────────────────────────────────────────

/// Maximum rotation speed (0-100%).
const SPEED_MAX: u8 = 100;
/// Minimum rotation speed to overcome friction.
const SPEED_MIN: u8 = 45;
/// Minimum stationary rotation speed to overcome the carpet breakaway threshold.
const STATIONARY_SPEED_MIN: u8 = 60;
/// Raised stationary rotation speed floor while the main phase is stalled.
const STATIONARY_STALL_SPEED: u8 = 80;
/// Yaw movement below this within the stall window counts as no progress (degrees).
const MAIN_STALL_MOVE_DEG: f32 = 0.2;
/// Time without main-phase yaw progress before the stall boost engages (ms).
const MAIN_STALL_WINDOW_MS: u64 = 250;
/// Acceptable angle error in degrees.
const TOLERANCE_DEG: f32 = 0.5;
/// While-moving overshoot deadband before reversing (degrees).
const CORRECTION_DEADBAND_DEG: f32 = 0.5;
/// Maximum while-moving overshoot-correction time before failing (milliseconds).
const CORRECTION_TIMEOUT_MS: u64 = 4_000;
/// Rotation ramp-down begins when remaining degrees drop below this value.
const RAMP_DOWN_START_DEG: f32 = 60.0;
/// Maximum number of while-moving corrective direction flips allowed.
const CORRECTION_MAX_FLIPS: u8 = 12;
/// Safety timeout for `RotateExact` (milliseconds).
const TIMEOUT_MS: u64 = 8_000;
/// Maximum time to wait for a fresh IMU sample per tick (milliseconds).
const IMU_WAIT_TIMEOUT_MS: u64 = 20;
/// Rotation control loop tick interval (ms). Must align with the IMU sampling rate.
const ROTATION_CONTROL_INTERVAL_MS: u64 = 20;
/// Maximum speed differential during combined motion.
const SPEED_DIFF_MAX: i8 = 30;
/// Margin by which the Undershoot Handoff leaves the robot short of the target
/// (degrees).
///
/// Provisional: tuned with the measured rotation plant. The handoff triggers when
/// Predicted Rest remaining minus the margin is at or below the margin, so the
/// handoff rests on the short side of the target.
const HANDOFF_MARGIN_DEG: f32 = 3.0;

// ── Pure state / maths ────────────────────────────────────────────────────────

/// Normalize an angle in degrees to the range (−180, +180].
pub const fn normalize_angle(deg: f32) -> f32 {
    let d = deg % 360.0;
    if d > 180.0 {
        d - 360.0
    } else if d < -180.0 {
        d + 360.0
    } else {
        d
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

/// Fold one track's pulse delta into its signed count and revolution totals.
fn accumulate_track(
    sign: i8,
    delta: u16,
    forward_counts_per_rev: f32,
    reverse_counts_per_rev: f32,
    counts: &mut i32,
    revs: &mut f32,
) {
    if sign == 0 || delta == 0 {
        return;
    }
    *counts = counts.saturating_add(i32::from(delta) * i32::from(sign));
    let counts_per_rev = if sign > 0 {
        forward_counts_per_rev
    } else {
        reverse_counts_per_rev
    };
    if counts_per_rev.is_finite() && counts_per_rev > 0.0 {
        let delta_revs = f32::from(delta) / counts_per_rev;
        *revs += if sign > 0 { delta_revs } else { -delta_revs };
    }
}

/// Clamp a float speed value to the valid `u8` range 0–100.
#[allow(clippy::cast_possible_truncation)]
fn clamp_speed_u8(value: f32) -> u8 {
    let clamped = value.clamp(0.0, 100.0);
    if clamped.is_nan() {
        0
    } else {
        let truncated = clamped as i32;
        u8::try_from(truncated).unwrap_or(0)
    }
}

/// Where the step machine is between adapter actions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    /// The initial zero-speed command has not been emitted yet.
    Start,
    /// Waiting for the next control tick at `deadline_ms`.
    Waiting {
        /// Absolute time at which the next control tick may begin.
        deadline_ms: u64,
    },
    /// A tick began at `tick_started_ms` with no sample; the adapter is serving
    /// the per-tick IMU sample wait and the next step performs the retry drain.
    RetrySample {
        /// Absolute time at which the tick began, before the sample wait.
        tick_started_ms: u64,
    },
    /// The stop command has been emitted; the terminal `Finished` follows.
    Stopping,
    /// The turn reached tolerance; the stationary correction phase is running.
    Correction,
    /// The terminal `Finished` action has been emitted.
    Finished,
}

/// Private state of a `RotateExact` intent.
pub struct RotationState {
    /// Target rotation angle in degrees.
    target_angle: f32,
    /// Last measured yaw angle (in degrees).
    last_yaw: Option<f32>,
    /// Absolute yaw at the start of the maneuver (degrees), set on the first sample.
    start_yaw: Option<f32>,
    /// Absolute target yaw (degrees), anchored on the first sample.
    target_yaw: Option<f32>,
    /// Direction of rotation.
    direction: RotationDirection,
    /// Type of motion during rotation.
    motion: RotationMotion,
    /// Base forward/reverse speed when rotating while moving.
    base_speed: i8,
    /// Count of while-moving corrective direction flips detected.
    correction_flips: u8,
    /// Timestamp when while-moving overshoot correction started (ms since boot).
    correction_started_at_ms: Option<u64>,
    /// Last signed error direction for while-moving flip detection.
    last_error_sign: i8,
    /// Absolute time the intent started, from `Intent::new`.
    started_at_ms: u64,
    /// Filtered yaw-rate estimator for the stationary turn.
    estimator: YawRateEstimator,
    /// Observed stop behaviour used for Predicted Rest.
    stop_model: StopModel,
    /// Where the step machine is between adapter actions.
    phase: Phase,
    /// The provisional post-stop correction, present once a stationary turn
    /// has reached tolerance and stopped.
    correction: Option<Correction>,
    /// The terminal outcome, recorded when the stop command is emitted and
    /// published when `Finished` is emitted.
    pending_outcome: Option<DriveOutcome>,
    /// The terminal outcome, present only once `Finished` has been emitted.
    outcome: Option<DriveOutcome>,
    /// Directional encoder counts per sprocket revolution for forward travel.
    forward_counts_per_rev: f32,
    /// Directional encoder counts per sprocket revolution for reverse travel.
    reverse_counts_per_rev: f32,
    /// Last consumed encoder sample, for wrap-safe deltas.
    last_encoder: Option<EncoderSample>,
    /// Timestamp of the last consumed encoder sample (ms).
    last_encoder_timestamp_ms: u64,
    /// Last non-zero commanded direction for the left track (+1 or -1).
    last_left_sign: i8,
    /// Last non-zero commanded direction for the right track (+1 or -1).
    last_right_sign: i8,
    /// Signed encoder pulse counts accumulated on the left track.
    accumulated_left_counts: i32,
    /// Signed encoder pulse counts accumulated on the right track.
    accumulated_right_counts: i32,
    /// Signed sprocket revolutions accumulated on the left track.
    accumulated_left_revs: f32,
    /// Signed sprocket revolutions accumulated on the right track.
    accumulated_right_revs: f32,
    /// Last stationary main-phase yaw and timestamp used as the progress anchor.
    main_progress_anchor: Option<(f32, u64)>,
    /// Whether the stationary main phase has engaged its persisted stall boost.
    main_stall_boost: bool,
}

impl RotationState {
    /// Create a rotation state for an intent that started at `started_at_ms`.
    pub const fn new(
        target_angle: f32,
        direction: RotationDirection,
        motion: RotationMotion,
        directional_distance_scale: DirectionalDistanceScale,
        started_at_ms: u64,
    ) -> Self {
        let base_speed = match motion {
            RotationMotion::Stationary { speed: _ } => 0,
            RotationMotion::WhileMoving(speed) => speed,
        };
        let forward_counts_per_rev =
            directional_distance_scale.scale(Direction::Forward).counts_per_cm() * SPROCKET_CIRCUMFERENCE_CM;
        let reverse_counts_per_rev =
            directional_distance_scale.scale(Direction::Reverse).counts_per_cm() * SPROCKET_CIRCUMFERENCE_CM;

        Self {
            target_angle,
            last_yaw: None,
            start_yaw: None,
            target_yaw: None,
            direction,
            motion,
            base_speed,
            correction_flips: 0,
            correction_started_at_ms: None,
            last_error_sign: 0,
            started_at_ms,
            estimator: YawRateEstimator::new(),
            stop_model: StopModel::new(),
            phase: Phase::Start,
            correction: None,
            pending_outcome: None,
            outcome: None,
            forward_counts_per_rev,
            reverse_counts_per_rev,
            last_encoder: None,
            last_encoder_timestamp_ms: 0,
            last_left_sign: 0,
            last_right_sign: 0,
            accumulated_left_counts: 0,
            accumulated_right_counts: 0,
            accumulated_left_revs: 0.0,
            accumulated_right_revs: 0.0,
            main_progress_anchor: None,
            main_stall_boost: false,
        }
    }

    /// Advance the intent one step and return the action the adapter executes.
    pub fn step(&mut self, obs: &Observation) -> Step {
        self.absorb_encoder(obs.encoder);

        let step = match self.phase {
            Phase::Start => {
                self.phase = Phase::Waiting {
                    deadline_ms: self.started_at_ms.saturating_add(ROTATION_CONTROL_INTERVAL_MS),
                };
                self.make_step(IntentAction::SetTracks { left: 0, right: 0 })
            }
            Phase::Waiting { deadline_ms } => {
                if obs.now_ms < deadline_ms {
                    self.make_step(IntentAction::WaitUntil { deadline_ms })
                } else {
                    self.begin_tick(obs)
                }
            }
            Phase::RetrySample { tick_started_ms } => self.retry_sample(obs, tick_started_ms),
            Phase::Correction => self.correction_step(obs),
            Phase::Stopping => {
                self.outcome = self.pending_outcome.take();
                self.phase = Phase::Finished;
                self.make_step(IntentAction::Finished)
            }
            Phase::Finished => self.make_step(IntentAction::Finished),
        };

        if let IntentAction::SetTracks { left, right } | IntentAction::CorrectionStep { left, right } = step.action {
            self.remember_track_directions(left, right);
        }
        step
    }

    /// Accumulate encoder pulse deltas, assigning each track's sign from its
    /// last non-zero commanded direction (zero commands keep the coast sign).
    fn absorb_encoder(&mut self, sample: Option<EncoderSample>) {
        let Some(sample) = sample else {
            return;
        };
        if sample.timestamp_ms == 0 || sample.timestamp_ms == self.last_encoder_timestamp_ms {
            return;
        }
        self.last_encoder_timestamp_ms = sample.timestamp_ms;
        let Some(previous) = self.last_encoder else {
            self.last_encoder = Some(sample);
            return;
        };
        let left_delta = encoder_delta_u16(sample.left, previous.left);
        let right_delta = encoder_delta_u16(sample.right, previous.right);
        self.last_encoder = Some(sample);

        let forward = self.forward_counts_per_rev;
        let reverse = self.reverse_counts_per_rev;
        accumulate_track(
            self.last_left_sign,
            left_delta,
            forward,
            reverse,
            &mut self.accumulated_left_counts,
            &mut self.accumulated_left_revs,
        );
        accumulate_track(
            self.last_right_sign,
            right_delta,
            forward,
            reverse,
            &mut self.accumulated_right_counts,
            &mut self.accumulated_right_revs,
        );
    }

    /// Remember the non-zero track command signs that give encoder deltas their
    /// direction; a zero command keeps the previous sign through the coast.
    const fn remember_track_directions(&mut self, left: i8, right: i8) {
        if left > 0 {
            self.last_left_sign = 1;
        } else if left < 0 {
            self.last_left_sign = -1;
        }
        if right > 0 {
            self.last_right_sign = 1;
        } else if right < 0 {
            self.last_right_sign = -1;
        }
    }

    /// The terminal outcome, once the `Finished` action has been emitted.
    pub fn outcome(&self) -> Option<DriveOutcome> {
        self.outcome.clone()
    }

    /// Telemetry for an intent that the adapter cancels at `now_ms`.
    pub fn cancellation_telemetry(&self, now_ms: u64) -> CompletionTelemetry {
        self.rotated_telemetry(
            self.start_yaw,
            self.current_yaw().unwrap_or(0.0),
            -self.current_remaining(),
            now_ms.saturating_sub(self.started_at_ms),
        )
    }

    /// Build the rotation completion telemetry with the accumulated track travel.
    const fn rotated_telemetry(
        &self,
        start_yaw_deg: Option<f32>,
        final_yaw_deg: f32,
        angle_error_deg: f32,
        duration_ms: u64,
    ) -> CompletionTelemetry {
        let travel = if self.last_encoder.is_some() {
            (
                Some(self.accumulated_left_revs),
                Some(self.accumulated_right_revs),
                Some(self.accumulated_left_counts),
                Some(self.accumulated_right_counts),
            )
        } else {
            (None, None, None, None)
        };
        CompletionTelemetry::RotateExact {
            start_yaw_deg,
            final_yaw_deg,
            angle_error_deg,
            duration_ms,
            achieved_left_revs: travel.0,
            achieved_right_revs: travel.1,
            achieved_left_counts: travel.2,
            achieved_right_counts: travel.3,
        }
    }

    /// Begin a control tick at `obs.now_ms`: check the overall timeout, then take
    /// a fresh sample or wait for one.
    fn begin_tick(&mut self, obs: &Observation) -> Step {
        let now_ms = obs.now_ms;
        if now_ms.saturating_sub(self.started_at_ms) > TIMEOUT_MS {
            return self.fail(DriveFault::RotationTimeout, now_ms);
        }

        if let Some(sample) = self.fresh_sample(obs) {
            self.process(sample, now_ms, now_ms)
        } else {
            self.phase = Phase::RetrySample {
                tick_started_ms: now_ms,
            };
            self.make_step(IntentAction::WaitUntil {
                deadline_ms: now_ms.saturating_add(IMU_WAIT_TIMEOUT_MS),
            })
        }
    }

    /// Retry the sample drain after the per-tick IMU wait.
    fn retry_sample(&mut self, obs: &Observation, tick_started_ms: u64) -> Step {
        if let Some(sample) = self.fresh_sample(obs) {
            self.process(sample, tick_started_ms, obs.now_ms)
        } else {
            let deadline_ms = obs.now_ms.saturating_add(ROTATION_CONTROL_INTERVAL_MS);
            self.phase = Phase::Waiting { deadline_ms };
            self.make_step(IntentAction::WaitUntil { deadline_ms })
        }
    }

    /// The newest yaw sample that is not older than the intent start.
    fn fresh_sample(&self, obs: &Observation) -> Option<YawSample> {
        obs.yaw.filter(|sample| sample.timestamp_ms >= self.started_at_ms)
    }

    /// Process one control sample at `now_ms`; `tick_started_ms` is the tick's
    /// start, which the while-moving flip-limit and correction-timeout checks
    /// measure from.
    fn process(&mut self, sample: YawSample, tick_started_ms: u64, now_ms: u64) -> Step {
        let done = self.update(&sample);

        if matches!(self.motion, RotationMotion::WhileMoving(_)) {
            return self.process_while_moving(sample, done, tick_started_ms, now_ms);
        }

        // Stationary main phase: feed the estimator, then hand off short instead
        // of completing on a moving sample or reversing at speed.
        self.estimator.update(sample);
        if self.should_handoff() {
            return self.handoff(&sample, now_ms);
        }
        self.update_main_stall(sample.yaw_deg, sample.timestamp_ms);

        let (left, right) = self.calculate_motor_speeds();
        self.phase = Phase::Waiting {
            deadline_ms: now_ms.saturating_add(ROTATION_CONTROL_INTERVAL_MS),
        };
        self.make_step(IntentAction::SetTracks { left, right })
    }

    /// Process a while-moving sample with the unchanged moving-turn law.
    fn process_while_moving(&mut self, sample: YawSample, done: bool, tick_started_ms: u64, now_ms: u64) -> Step {
        if done {
            return self.complete(&sample, now_ms);
        }

        if self.correction_flips >= CORRECTION_MAX_FLIPS {
            return self.fail(DriveFault::CorrectionLimit, tick_started_ms);
        }

        if let Some(start_ms) = self.correction_started_at_ms
            && tick_started_ms.saturating_sub(start_ms) > CORRECTION_TIMEOUT_MS
        {
            return self.fail(DriveFault::CorrectionTimeout, tick_started_ms);
        }

        let (left, right) = self.calculate_motor_speeds();
        self.phase = Phase::Waiting {
            deadline_ms: now_ms.saturating_add(ROTATION_CONTROL_INTERVAL_MS),
        };
        self.make_step(IntentAction::SetTracks { left, right })
    }

    /// Whether the stationary main phase should hand off to Fine Correction.
    ///
    /// The handoff triggers once Predicted Rest's remaining error is within
    /// [`HANDOFF_MARGIN_DEG`] of the target, so the robot rests short on the
    /// safe side. It also triggers when the current remaining error is already
    /// inside the margin.
    fn should_handoff(&self) -> bool {
        let remaining = self.remaining();
        if remaining <= HANDOFF_MARGIN_DEG {
            return true;
        }
        let rate_toward = self
            .estimator
            .rate_deg_per_ms()
            .map_or(0.0, |rate| rate_toward_target(rate, self.direction));
        let predicted_remaining = remaining - rate_toward * self.stop_model.stop_time_ms();
        predicted_remaining <= HANDOFF_MARGIN_DEG
    }

    /// Track stationary main-phase yaw progress and engage the stall boost after
    /// a full window without movement. Progress above the threshold resets the
    /// anchor and clears the boost, so the normal ramp returns once the robot
    /// moves again; a renewed stall window re-engages it.
    fn update_main_stall(&mut self, yaw_deg: f32, timestamp_ms: u64) {
        match self.main_progress_anchor {
            None => self.main_progress_anchor = Some((yaw_deg, timestamp_ms)),
            Some((anchor_yaw, anchor_ms)) => {
                if normalize_angle(yaw_deg - anchor_yaw).abs() > MAIN_STALL_MOVE_DEG {
                    self.main_progress_anchor = Some((yaw_deg, timestamp_ms));
                    self.main_stall_boost = false;
                } else if !self.main_stall_boost && timestamp_ms.saturating_sub(anchor_ms) >= MAIN_STALL_WINDOW_MS {
                    self.main_stall_boost = true;
                }
            }
        }
    }

    /// Brake for the Undershoot Handoff and seed Fine Correction.
    fn handoff(&mut self, sample: &YawSample, now_ms: u64) -> Step {
        let brake_yaw = self.last_yaw.unwrap_or(sample.yaw_deg);
        self.correction = Some(Correction::new(Handoff {
            target_yaw: self.target_yaw.unwrap_or(brake_yaw),
            start_yaw: self.start_yaw,
            direction: self.direction,
            anchor_yaw: brake_yaw,
            anchor_sample_ms: sample.timestamp_ms,
            started_at_ms: self.started_at_ms,
            turn_deadline_ms: self.started_at_ms.saturating_add(TIMEOUT_MS),
            now_ms,
            estimator: self.estimator,
            stop_model: self.stop_model,
        }));
        self.phase = Phase::Correction;
        self.make_step(IntentAction::BrakeAll)
    }

    /// Record a successful while-moving turn and emit the zero-speed stop.
    fn complete(&mut self, sample: &YawSample, now_ms: u64) -> Step {
        self.pending_outcome = Some(DriveOutcome::Completed {
            telemetry: self.rotated_telemetry(
                self.start_yaw,
                sample.yaw_deg,
                -self.remaining(),
                now_ms.saturating_sub(self.started_at_ms),
            ),
        });
        self.phase = Phase::Stopping;
        self.make_step(IntentAction::SetTracks { left: 0, right: 0 })
    }

    /// Advance the correction phase and publish its terminal outcome.
    fn correction_step(&mut self, obs: &Observation) -> Step {
        let action = match self.correction.as_mut() {
            Some(correction) => correction.step(obs),
            None => return self.fail(DriveFault::RotationTimeout, obs.now_ms),
        };

        if matches!(action, IntentAction::Finished) {
            let outcome = self.correction.as_mut().and_then(Correction::take_outcome);
            let patched = outcome.map(|outcome| self.with_encoder_telemetry(outcome));
            self.outcome = patched;
            self.phase = Phase::Finished;
        }

        self.make_step(action)
    }

    /// Fill the correction phase's outcome telemetry with the rotation state's
    /// accumulated track travel.
    fn with_encoder_telemetry(&self, outcome: DriveOutcome) -> DriveOutcome {
        let patch = |telemetry: CompletionTelemetry| match telemetry {
            CompletionTelemetry::RotateExact {
                start_yaw_deg,
                final_yaw_deg,
                angle_error_deg,
                duration_ms,
                ..
            } => self.rotated_telemetry(start_yaw_deg, final_yaw_deg, angle_error_deg, duration_ms),
            other => other,
        };
        match outcome {
            DriveOutcome::Completed { telemetry } => DriveOutcome::Completed {
                telemetry: patch(telemetry),
            },
            DriveOutcome::Failed { fault, telemetry } => DriveOutcome::Failed {
                fault,
                telemetry: patch(telemetry),
            },
        }
    }

    /// Record a terminal failure at `now_ms` and emit the stop command.
    ///
    /// A stationary turn brakes to rest; a while-moving turn keeps its
    /// zero-speed stop contract.
    fn fail(&mut self, fault: DriveFault, now_ms: u64) -> Step {
        self.pending_outcome = Some(DriveOutcome::Failed {
            fault,
            telemetry: self.rotated_telemetry(
                self.start_yaw,
                self.last_yaw.unwrap_or(0.0),
                -self.remaining(),
                now_ms.saturating_sub(self.started_at_ms),
            ),
        });
        self.phase = Phase::Stopping;
        let stop = if matches!(self.motion, RotationMotion::Stationary { .. }) {
            IntentAction::BrakeAll
        } else {
            IntentAction::SetTracks { left: 0, right: 0 }
        };
        self.make_step(stop)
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

    /// A snapshot of the decision behind `action`.
    #[cfg(feature = "trace")]
    fn trace(&self, action: IntentAction) -> Trace {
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

        let (
            yaw_rate_deg_per_ms,
            predicted_rest_yaw_deg,
            handoff_state,
            correction_step,
            step_outcome,
            correction_rest_delta_deg,
            correction_step_target_yaw_deg,
            correction_effort,
            correction_retry,
            correction_stalled,
        ) = self.correction.as_ref().map_or_else(
            || {
                if matches!(self.motion, RotationMotion::Stationary { .. }) {
                    let rate = self.estimator.rate_deg_per_ms();
                    let predicted = self.last_yaw.map(|yaw| self.stop_model.predicted_rest_yaw(yaw, rate));
                    (
                        rate,
                        predicted,
                        Some(HandoffState::Main),
                        None,
                        None,
                        None,
                        None,
                        None,
                        None,
                        None,
                    )
                } else {
                    (None, None, None, None, None, None, None, None, None, None)
                }
            },
            |correction| {
                (
                    correction.yaw_rate_deg_per_ms(),
                    Some(correction.predicted_rest_yaw_deg()),
                    Some(HandoffState::FineCorrection),
                    Some(correction.step_index()),
                    correction.step_outcome(),
                    correction.rest_delta_deg(),
                    Some(correction.step_target_yaw_deg()),
                    Some(correction.effort()),
                    Some(correction.retry()),
                    Some(correction.stalled()),
                )
            },
        );

        Trace {
            yaw_deg: self.current_yaw(),
            target_yaw_deg: self.target_yaw,
            remaining_deg: self.current_remaining(),
            remaining_revs: 0.0,
            achieved_left_revs: self.accumulated_left_revs,
            achieved_right_revs: self.accumulated_right_revs,
            heading_error_deg: None,
            left,
            right,
            deadline_ms,
            yaw_rate_deg_per_ms,
            predicted_rest_yaw_deg,
            handoff_state,
            correction_step,
            step_outcome,
            correction_rest_delta_deg,
            correction_step_target_yaw_deg,
            correction_effort,
            correction_retry,
            correction_stalled,
        }
    }

    /// The newest yaw: the turn's until it hands over, the correction's after.
    fn current_yaw(&self) -> Option<f32> {
        self.correction
            .as_ref()
            .map_or(self.last_yaw, |correction| Some(correction.last_yaw()))
    }

    /// The live remaining error, including during the correction phase.
    fn current_remaining(&self) -> f32 {
        self.correction
            .as_ref()
            .map_or_else(|| self.remaining(), Correction::remaining_deg)
    }

    /// Updates rotation state with a new yaw sample.
    ///
    /// Returns `true` if the target angle has been reached within tolerance.
    fn update(&mut self, sample: &YawSample) -> bool {
        let current_yaw = sample.yaw_deg;

        // On the very first sample: anchor start_yaw and compute the absolute target.
        if self.start_yaw.is_none() {
            self.start_yaw = Some(current_yaw);
            self.target_yaw = Some(match self.direction {
                RotationDirection::Clockwise => normalize_angle(current_yaw - self.target_angle),
                RotationDirection::CounterClockwise => normalize_angle(current_yaw + self.target_angle),
            });
        }

        self.last_yaw = Some(current_yaw);

        let remaining = self.remaining();
        let error_sign: i8 = if remaining >= 0.0 { 1 } else { -1 };
        if matches!(self.motion, RotationMotion::WhileMoving(_)) && remaining.abs() > CORRECTION_DEADBAND_DEG {
            if self.last_error_sign != 0 && error_sign != self.last_error_sign {
                self.correction_flips = self.correction_flips.saturating_add(1);
                if self.correction_started_at_ms.is_none() {
                    self.correction_started_at_ms = Some(sample.timestamp_ms);
                }
            }
            self.last_error_sign = error_sign;
        }

        remaining.abs() <= TOLERANCE_DEG
    }

    /// Remaining signed angle to target (degrees).
    ///
    /// Positive  → still needs to turn in the commanded direction (undershoot).
    /// Negative  → has gone past the target (overshoot).
    /// Returns `target_angle` when no IMU sample has been received yet.
    fn remaining(&self) -> f32 {
        let Some(current_yaw) = self.last_yaw else {
            return self.target_angle;
        };
        let Some(target_yaw) = self.target_yaw else {
            return self.target_angle;
        };
        let diff = normalize_angle(current_yaw - target_yaw);
        match self.direction {
            RotationDirection::Clockwise => diff,
            RotationDirection::CounterClockwise => -diff,
        }
    }

    /// Calculates appropriate motor speeds for the current rotation state.
    ///
    /// Returns `(left_speed, right_speed)`.
    fn calculate_motor_speeds(&self) -> (i8, i8) {
        // Signed error: positive => undershoot, negative => overshoot.
        let error_deg = self.remaining();
        let remaining_degrees = error_deg.abs();

        // While-moving overshoot reversal is unchanged. A stationary main phase
        // never reverses at speed; Fine Correction handles the landing.
        let effective_direction = match self.motion {
            RotationMotion::WhileMoving(_) if error_deg < -CORRECTION_DEADBAND_DEG => match self.direction {
                RotationDirection::Clockwise => RotationDirection::CounterClockwise,
                RotationDirection::CounterClockwise => RotationDirection::Clockwise,
            },
            RotationMotion::Stationary { .. } | RotationMotion::WhileMoving(_) => self.direction,
        };

        let rotation_speed = match self.motion {
            RotationMotion::Stationary { speed } => {
                // Keep a stationary floor to overcome static friction on carpet,
                // but still taper near the target to limit overshoot.
                let requested = speed.clamp(0, 100);
                if remaining_degrees < RAMP_DOWN_START_DEG {
                    let min = if self.main_stall_boost {
                        STATIONARY_STALL_SPEED
                    } else {
                        STATIONARY_SPEED_MIN
                    };
                    let max = requested.max(min);
                    let speed_range = max - min;
                    let speed_factor = remaining_degrees / RAMP_DOWN_START_DEG;
                    clamp_speed_u8(f32::from(min) + (f32::from(speed_range) * speed_factor))
                } else {
                    requested
                }
            }
            RotationMotion::WhileMoving(_) => {
                if remaining_degrees < RAMP_DOWN_START_DEG {
                    let speed_range = SPEED_MAX - SPEED_MIN;
                    let speed_factor = remaining_degrees / RAMP_DOWN_START_DEG;
                    clamp_speed_u8(f32::from(SPEED_MIN) + (f32::from(speed_range) * speed_factor))
                } else {
                    SPEED_MAX
                }
            }
        };
        let rotation_speed_signed = i8::try_from(rotation_speed).unwrap_or(i8::MAX);

        match self.motion {
            RotationMotion::Stationary { speed: _ } => match effective_direction {
                RotationDirection::Clockwise => (rotation_speed_signed, -rotation_speed_signed),
                RotationDirection::CounterClockwise => (-rotation_speed_signed, rotation_speed_signed),
            },
            RotationMotion::WhileMoving(_) => {
                let rotation_diff = rotation_speed_signed.min(SPEED_DIFF_MAX);
                match effective_direction {
                    RotationDirection::Clockwise => {
                        (self.base_speed, (self.base_speed - rotation_diff).clamp(-100, 100))
                    }
                    RotationDirection::CounterClockwise => {
                        ((self.base_speed - rotation_diff).clamp(-100, 100), self.base_speed)
                    }
                }
            }
        }
    }
}
