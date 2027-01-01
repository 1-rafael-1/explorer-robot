//! Drive-intent scenarios that mirror the `drive-core` host worked examples.
//!
//! Each scenario runs the compiled model through [`run_sim`], which substitutes
//! a synthetic clock and observation feed for the adapter's sensors. The
//! expected actions and terminal telemetry are the literal worked examples from
//! the matching `robot/crates/models/drive-core/tests/*.rs` files, never a
//! re-run of the model's arithmetic.

use drive_core::{
    BodyMotionSample, CompletionTelemetry, DirectionalDistanceScale, DistanceScale, DriveDirection, DriveDistanceKind,
    DriveFault, DriveOutcome, DriveTuning, EncoderSample, Intent, IntentAction, IntentParams, Observation,
    RotationDirection, RotationMotion, TurnDirection, YawSample,
};
use heapless::Vec;

/// Clockwise rotation.
const CW: RotationDirection = RotationDirection::Clockwise;
/// Counter-clockwise rotation.
const CCW: RotationDirection = RotationDirection::CounterClockwise;
/// A stationary turn at 60 % rotation speed.
const SPEED_60: RotationMotion = RotationMotion::Stationary { speed: 60 };
/// A stationary turn at 70 % rotation speed.
const SPEED_70: RotationMotion = RotationMotion::Stationary { speed: 70 };
/// A forward turn while moving at 50 %.
const FORWARD: RotationMotion = RotationMotion::WhileMoving(50);
/// A reverse turn while moving at −50 %.
const REVERSE: RotationMotion = RotationMotion::WhileMoving(-50);
/// Forward distance motion.
const DRIVE_FORWARD: DriveDirection = DriveDirection::Forward;
/// Reverse distance motion.
const DRIVE_REVERSE: DriveDirection = DriveDirection::Reverse;
/// The synthetic start time shared by every scenario.
const START_MS: u64 = 1_000;
/// How many leading actions each run keeps for sequence assertions.
const ACTION_PREFIX: usize = 32;
/// How many non-zero track commands each run keeps for torque-ladder assertions.
const TRACK_COMMAND_LOG: usize = 32;
/// Upper bound on emitted actions before a scenario is declared stuck.
const ACTION_GUARD: u32 = 20_000;

/// One named simulation scenario.
pub(super) struct Scenario {
    /// The name reported in the `drive-sim:` line.
    pub(super) name: &'static str,
    /// The scenario body; `Err` carries the failure detail.
    pub(super) run: fn() -> Result<(), &'static str>,
}

/// The scenarios run in order, each mirroring a host worked example.
pub(super) const SCENARIOS: &[Scenario] = &[
    Scenario {
        name: "rotate_stationary_cw",
        run: rotate_stationary_cw,
    },
    Scenario {
        name: "rotate_stationary_ccw",
        run: rotate_stationary_ccw,
    },
    Scenario {
        name: "rotate_while_moving_forward",
        run: rotate_while_moving_forward,
    },
    Scenario {
        name: "rotate_while_moving_reverse",
        run: rotate_while_moving_reverse,
    },
    Scenario {
        name: "rotate_first_sample_anchoring",
        run: rotate_first_sample_anchoring,
    },
    Scenario {
        name: "rotate_yaw_wrap",
        run: rotate_yaw_wrap,
    },
    Scenario {
        name: "rotate_ramp_down",
        run: rotate_ramp_down,
    },
    Scenario {
        name: "rotate_tolerance_completion",
        run: rotate_tolerance_completion,
    },
    Scenario {
        name: "rotate_overshoot_reverse",
        run: rotate_overshoot_reverse,
    },
    Scenario {
        name: "rotate_flip_limit",
        run: rotate_flip_limit,
    },
    Scenario {
        name: "rotate_timeout",
        run: rotate_timeout,
    },
    Scenario {
        name: "rotate_no_sample_wait",
        run: rotate_no_sample_wait,
    },
    Scenario {
        name: "rotate_correction_predicted_rest",
        run: rotate_correction_predicted_rest,
    },
    Scenario {
        name: "rotate_correction_after_rest",
        run: rotate_correction_after_rest,
    },
    Scenario {
        name: "rotate_correction_motion_onset",
        run: rotate_correction_motion_onset,
    },
    Scenario {
        name: "rotate_correction_low_rate_onset",
        run: rotate_correction_low_rate_onset,
    },
    Scenario {
        name: "rotate_correction_sign_flip",
        run: rotate_correction_sign_flip,
    },
    Scenario {
        name: "rotate_correction_exhausted",
        run: rotate_correction_exhausted,
    },
    Scenario {
        name: "rotate_correction_stall_retry",
        run: rotate_correction_stall_retry,
    },
    Scenario {
        name: "rotate_correction_stall_rest_tolerance",
        run: rotate_correction_stall_rest_tolerance,
    },
    Scenario {
        name: "rotate_correction_stall_bound_tolerance",
        run: rotate_correction_stall_bound_tolerance,
    },
    Scenario {
        name: "rotate_correction_overshoot_tolerance",
        run: rotate_correction_overshoot_tolerance,
    },
    Scenario {
        name: "rotate_correction_adaptation",
        run: rotate_correction_adaptation,
    },
    Scenario {
        name: "rotate_correction_iteration_exhausted",
        run: rotate_correction_iteration_exhausted,
    },
    Scenario {
        name: "rotate_correction_step_timeout",
        run: rotate_correction_step_timeout,
    },
    Scenario {
        name: "rotate_correction_turn_timeout",
        run: rotate_correction_turn_timeout,
    },
    Scenario {
        name: "distance_straight_forward",
        run: distance_straight_forward,
    },
    Scenario {
        name: "distance_straight_reverse",
        run: distance_straight_reverse,
    },
    Scenario {
        name: "distance_straight_centreline",
        run: distance_straight_centreline,
    },
    Scenario {
        name: "distance_travel_approach_handoff",
        run: distance_travel_approach_handoff,
    },
    Scenario {
        name: "distance_travel_rest_yaw",
        run: distance_travel_rest_yaw,
    },
    Scenario {
        name: "distance_short_early_finish",
        run: distance_short_early_finish,
    },
    Scenario {
        name: "distance_ramp_down",
        run: distance_ramp_down,
    },
    Scenario {
        name: "distance_approach_floor",
        run: distance_approach_floor,
    },
    Scenario {
        name: "distance_approach_floor_stall_margin",
        run: distance_approach_floor_stall_margin,
    },
    Scenario {
        name: "distance_sub_floor_approach",
        run: distance_sub_floor_approach,
    },
    Scenario {
        name: "distance_tolerance_completion",
        run: distance_tolerance_completion,
    },
    Scenario {
        name: "distance_wrap",
        run: distance_wrap,
    },
    Scenario {
        name: "distance_stale_sample",
        run: distance_stale_sample,
    },
    Scenario {
        name: "distance_asymmetric_start_grace",
        run: distance_asymmetric_start_grace,
    },
    Scenario {
        name: "distance_single_zero_progress",
        run: distance_single_zero_progress,
    },
    Scenario {
        name: "distance_encoder_timeout",
        run: distance_encoder_timeout,
    },
    Scenario {
        name: "distance_stall",
        run: distance_stall,
    },
    Scenario {
        name: "distance_encoder_anomaly",
        run: distance_encoder_anomaly,
    },
    Scenario {
        name: "distance_anomaly_both_zero_keeps_window",
        run: distance_anomaly_both_zero_keeps_window,
    },
    Scenario {
        name: "distance_anomaly_sample_timestamp_window",
        run: distance_anomaly_sample_timestamp_window,
    },
    Scenario {
        name: "distance_dead_encoder_after_grace",
        run: distance_dead_encoder_after_grace,
    },
    Scenario {
        name: "distance_curve_left",
        run: distance_curve_left,
    },
    Scenario {
        name: "distance_curve_right",
        run: distance_curve_right,
    },
    Scenario {
        name: "distance_heading_correction",
        run: distance_heading_correction,
    },
    Scenario {
        name: "distance_heading_sustained",
        run: distance_heading_sustained,
    },
    Scenario {
        name: "distance_heading_quiet_noise",
        run: distance_heading_quiet_noise,
    },
    Scenario {
        name: "distance_heading_rate_limit",
        run: distance_heading_rate_limit,
    },
    Scenario {
        name: "distance_heading_deadband_small_offset",
        run: distance_heading_deadband_small_offset,
    },
    Scenario {
        name: "distance_heading_deadband_hold",
        run: distance_heading_deadband_hold,
    },
    Scenario {
        name: "distance_heading_integral_bias",
        run: distance_heading_integral_bias,
    },
    Scenario {
        name: "distance_heading_damping",
        run: distance_heading_damping,
    },
    Scenario {
        name: "distance_heading_duplicate_yaw",
        run: distance_heading_duplicate_yaw,
    },
    Scenario {
        name: "distance_heading_anti_windup",
        run: distance_heading_anti_windup,
    },
    Scenario {
        name: "distance_heading_integral_reset",
        run: distance_heading_integral_reset,
    },
    Scenario {
        name: "distance_heading_reverse_sign",
        run: distance_heading_reverse_sign,
    },
    Scenario {
        name: "distance_heading_custom_tuning",
        run: distance_heading_custom_tuning,
    },
    Scenario {
        name: "distance_heading_approach_floor",
        run: distance_heading_approach_floor,
    },
    Scenario {
        name: "distance_heading_approach_floor_stall_margin",
        run: distance_heading_approach_floor_stall_margin,
    },
    Scenario {
        name: "distance_heading_sub_floor_approach",
        run: distance_heading_sub_floor_approach,
    },
    Scenario {
        name: "distance_no_imu",
        run: distance_no_imu,
    },
    Scenario {
        name: "distance_travel_correction_step",
        run: distance_travel_correction_step,
    },
    Scenario {
        name: "distance_travel_reversal",
        run: distance_travel_reversal,
    },
    Scenario {
        name: "distance_travel_stall_exhausted",
        run: distance_travel_stall_exhausted,
    },
    Scenario {
        name: "distance_travel_rest_timeout",
        run: distance_travel_rest_timeout,
    },
    Scenario {
        name: "distance_straight_rest_heading_cw",
        run: distance_straight_rest_heading_cw,
    },
    Scenario {
        name: "distance_straight_rest_heading_tight_tolerance",
        run: distance_straight_rest_heading_tight_tolerance,
    },
    Scenario {
        name: "distance_straight_rest_heading_ccw",
        run: distance_straight_rest_heading_ccw,
    },
    Scenario {
        name: "distance_straight_rest_heading_wrap",
        run: distance_straight_rest_heading_wrap,
    },
    Scenario {
        name: "distance_straight_rest_heading_carpet_quantum",
        run: distance_straight_rest_heading_carpet_quantum,
    },
    Scenario {
        name: "distance_straight_rest_heading_early_stop_guard",
        run: distance_straight_rest_heading_early_stop_guard,
    },
    Scenario {
        name: "distance_straight_rest_heading_fine_prediction",
        run: distance_straight_rest_heading_fine_prediction,
    },
    Scenario {
        name: "distance_straight_rest_heading_beyond_fallback_exhausted",
        run: distance_straight_rest_heading_beyond_fallback_exhausted,
    },
    Scenario {
        name: "distance_straight_rest_heading_exhausted",
        run: distance_straight_rest_heading_exhausted,
    },
    Scenario {
        name: "distance_straight_rest_heading_rest_timeout",
        run: distance_straight_rest_heading_rest_timeout,
    },
    Scenario {
        name: "distance_straight_rest_heading_deadline",
        run: distance_straight_rest_heading_deadline,
    },
    Scenario {
        name: "distance_straight_no_yaw_landing",
        run: distance_straight_no_yaw_landing,
    },
    Scenario {
        name: "continuous_hold",
        run: continuous_hold,
    },
    Scenario {
        name: "continuous_stall",
        run: continuous_stall,
    },
    Scenario {
        name: "continuous_encoder_timeout",
        run: continuous_encoder_timeout,
    },
    Scenario {
        name: "continuous_single_zero_progress",
        run: continuous_single_zero_progress,
    },
    Scenario {
        name: "continuous_anomaly",
        run: continuous_anomaly,
    },
    Scenario {
        name: "brake_settle",
        run: brake_settle,
    },
    Scenario {
        name: "coast_non_zero_reset",
        run: coast_non_zero_reset,
    },
    Scenario {
        name: "brake_wrap",
        run: brake_wrap,
    },
    Scenario {
        name: "brake_timeout",
        run: brake_timeout,
    },
    Scenario {
        name: "idle_zero",
        run: idle_zero,
    },
    Scenario {
        name: "idle_duration",
        run: idle_duration,
    },
];

// ── Simulation harness ────────────────────────────────────────────────────────

/// The summary of one simulated run.
struct RunResult {
    /// The first [`ACTION_PREFIX`] actions, for sequence assertions.
    actions: Vec<IntentAction, ACTION_PREFIX>,
    /// Every non-zero track command (`SetTracks` or `CorrectionStep`), in order:
    /// the turn ramps and correction steps.
    track_commands: Vec<(i8, i8), TRACK_COMMAND_LOG>,
    /// The total number of actions, including any beyond the prefix.
    count: usize,
    /// The last two actions, so long runs can still check their teardown.
    last_two: [Option<IntentAction>; 2],
    /// The synthetic clock when `Finished` arrived or the run was bounded.
    end_ms: u64,
    /// The terminal model outcome, absent for a bounded run that never finished.
    outcome: Option<DriveOutcome>,
}

/// Run one rotation intent with a scripted yaw feed and a recording executor.
///
/// The start step sees an empty observation, exactly like the rotation host
/// `start` helper.
fn run_sim(
    params: IntentParams,
    start_ms: u64,
    mut sample_at: impl FnMut(u64) -> Option<YawSample>,
) -> Result<RunResult, &'static str> {
    let initial = Observation {
        now_ms: start_ms,
        encoder: None,
        yaw: None,
        body_motion: None,
    };
    run_sim_inner(
        params,
        start_ms,
        initial,
        move |now_ms| Observation {
            now_ms,
            encoder: None,
            yaw: sample_at(now_ms),
            body_motion: None,
        },
        None,
    )
}

/// Run one distance or continuous intent with scripted encoder and yaw feeds.
///
/// The start observation is the feed's sample at `start_ms`, exactly like the
/// distance host `start` helper.
fn run_drive_sim(
    params: IntentParams,
    start_ms: u64,
    observe: impl FnMut(u64) -> (Option<EncoderSample>, Option<YawSample>),
) -> Result<RunResult, &'static str> {
    run_drive_sim_limited(params, start_ms, None, observe)
}

/// Run a distance or continuous intent, optionally stopping after `action_limit`
/// actions.
///
/// A bounded run that never reaches `Finished` reports `outcome: None`; it is how
/// the bench checks a continuous drive that correctly never completes.
fn run_drive_sim_limited(
    params: IntentParams,
    start_ms: u64,
    action_limit: Option<usize>,
    mut observe: impl FnMut(u64) -> (Option<EncoderSample>, Option<YawSample>),
) -> Result<RunResult, &'static str> {
    run_drive_sim_with_body_limited(params, start_ms, action_limit, move |now_ms| {
        let (encoder, yaw) = observe(now_ms);
        (encoder, yaw, None)
    })
}

/// Run one straight intent with scripted encoder, yaw and body-motion feeds.
fn run_drive_sim_body(
    params: IntentParams,
    start_ms: u64,
    observe: impl FnMut(u64) -> (Option<EncoderSample>, Option<YawSample>, Option<BodyMotionSample>),
) -> Result<RunResult, &'static str> {
    run_drive_sim_with_body_limited(params, start_ms, None, observe)
}

/// Run one intent with scripted encoder, yaw and body-motion feeds, optionally
/// stopping after `action_limit` actions.
fn run_drive_sim_with_body_limited(
    params: IntentParams,
    start_ms: u64,
    action_limit: Option<usize>,
    mut observe: impl FnMut(u64) -> (Option<EncoderSample>, Option<YawSample>, Option<BodyMotionSample>),
) -> Result<RunResult, &'static str> {
    let (encoder, yaw, body_motion) = observe(start_ms);
    let initial = Observation {
        now_ms: start_ms,
        encoder,
        yaw,
        body_motion,
    };
    run_sim_inner(
        params,
        start_ms,
        initial,
        move |now_ms| {
            let (encoder, yaw, body_motion) = observe(now_ms);
            Observation {
                now_ms,
                encoder,
                yaw,
                body_motion,
            }
        },
        action_limit,
    )
}

/// Run one intent with a scripted observation feed and a recording executor.
///
/// `SetTracks`, `CorrectionStep`, `BrakeAll` and `CoastAll` are recorded and
/// execution continues immediately. `WaitUntil` advances the synthetic clock to
/// its deadline; no real sleep happens. `Finished` ends the scenario.
fn run_sim_inner(
    params: IntentParams,
    start_ms: u64,
    mut observation: Observation,
    mut observe: impl FnMut(u64) -> Observation,
    action_limit: Option<usize>,
) -> Result<RunResult, &'static str> {
    let mut intent = Intent::new(params, start_ms);
    let mut actions = Vec::new();
    let mut track_commands = Vec::new();
    let mut count = 0_usize;
    let mut last_two = [None, None];
    let mut guard = 0_u32;

    loop {
        let step = intent.step(&observation);
        if actions.len() < ACTION_PREFIX {
            actions.push(step.action).map_err(|_| "action prefix overflow")?;
        }
        count += 1;
        last_two[0] = last_two[1];
        last_two[1] = Some(step.action);

        match step.action {
            IntentAction::SetTracks { left, right } | IntentAction::CorrectionStep { left, right } => {
                if left != 0 || right != 0 {
                    let _ = track_commands.push((left, right));
                }
            }
            IntentAction::BrakeAll | IntentAction::CoastAll => {}
            IntentAction::WaitUntil { deadline_ms } => {
                if deadline_ms < observation.now_ms {
                    return Err("wait deadline moved backwards");
                }
                observation = observe(deadline_ms);
            }
            IntentAction::Finished => {
                let Some(outcome) = intent.outcome() else {
                    return Err("finished without an outcome");
                };
                return Ok(RunResult {
                    actions,
                    track_commands,
                    count,
                    last_two,
                    end_ms: observation.now_ms,
                    outcome: Some(outcome),
                });
            }
        }

        if let Some(limit) = action_limit
            && count >= limit
        {
            return Ok(RunResult {
                actions,
                track_commands,
                count,
                last_two,
                end_ms: observation.now_ms,
                outcome: intent.outcome(),
            });
        }

        guard = guard.saturating_add(1);
        if guard > ACTION_GUARD {
            return Err("intent did not finish");
        }
    }
}

// ── Assertion helpers ─────────────────────────────────────────────────────────

/// A `SetTracks` action.
const fn set_tracks(left: i8, right: i8) -> IntentAction {
    IntentAction::SetTracks { left, right }
}

/// A guard-bypassing `CorrectionStep` action.
const fn correction_step(left: i8, right: i8) -> IntentAction {
    IntentAction::CorrectionStep { left, right }
}

/// A `WaitUntil` action.
const fn wait(deadline_ms: u64) -> IntentAction {
    IntentAction::WaitUntil { deadline_ms }
}

/// The terminal `Finished` action.
const FINISHED: IntentAction = IntentAction::Finished;

/// Rotation parameters for a scenario.
const fn rotate(degrees: f32, direction: RotationDirection, motion: RotationMotion) -> IntentParams {
    IntentParams::RotateExact {
        degrees,
        direction,
        motion,
        directional_distance_scale: DirectionalDistanceScale::nominal(),
    }
}

/// A yaw sample stamped at the observation time.
const fn sample(now_ms: u64, yaw_deg: f32) -> YawSample {
    YawSample {
        yaw_deg,
        timestamp_ms: now_ms,
    }
}

/// An absolute encoder sample stamped at the observation time.
///
/// The `Option` mirrors the host tests' `enc` helper: a feed composes this with
/// `None` for ticks without a sample.
#[allow(clippy::unnecessary_wraps)]
const fn encoder(left: u16, right: u16, timestamp_ms: u64) -> Option<EncoderSample> {
    Some(EncoderSample {
        left,
        right,
        timestamp_ms,
    })
}

/// A table encoder feed sampled at the 20 ms cadence.
fn encoder_table(entries: &[(u64, u16, u16)]) -> impl FnMut(u64) -> Option<EncoderSample> + '_ {
    let mut next_sample_ms = 0_u64;
    move |now_ms| {
        if now_ms < next_sample_ms {
            return None;
        }
        let (_, left, right) = entries
            .iter()
            .take_while(|(entry_ms, _, _)| *entry_ms <= now_ms)
            .last()?;
        next_sample_ms = now_ms.saturating_add(20);
        Some(EncoderSample {
            left: *left,
            right: *right,
            timestamp_ms: now_ms,
        })
    }
}

/// A table body-motion feed sampled at the 20 ms cadence.
fn body_table(entries: &[(u64, bool)]) -> impl FnMut(u64) -> Option<BodyMotionSample> + '_ {
    let mut next_sample_ms = 0_u64;
    move |now_ms| {
        if now_ms < next_sample_ms {
            return None;
        }
        let (_, moving) = entries.iter().take_while(|(entry_ms, _)| *entry_ms <= now_ms).last()?;
        next_sample_ms = now_ms.saturating_add(20);
        Some(BodyMotionSample {
            accel_g: if *moving { [0.2, 0.0, 1.0] } else { [0.0, 0.0, 1.0] },
            gyro_dps: [0.0, 0.0, 0.0],
            roll_deg: 0.0,
            pitch_deg: 0.0,
            timestamp_ms: now_ms,
        })
    }
}

/// The ten-counts-per-centimetre directional scales the distance host tests use.
fn scale() -> Result<DirectionalDistanceScale, &'static str> {
    let scale = DistanceScale::from_counts_per_cm(10.0).map_err(|_| "10 counts/cm outside the plausibility band")?;
    Ok(DirectionalDistanceScale::new(Some(scale), Some(scale)))
}

/// A straight distance parameter set.
fn straight(distance_cm: f32, direction: DriveDirection, speed: u8) -> Result<IntentParams, &'static str> {
    straight_with_floor(distance_cm, direction, speed, 0)
}

/// A straight distance parameter set with an explicit calibration floor.
fn straight_with_floor(
    distance_cm: f32,
    direction: DriveDirection,
    speed: u8,
    approach_floor: u8,
) -> Result<IntentParams, &'static str> {
    Ok(IntentParams::DriveDistance {
        kind: DriveDistanceKind::Straight { distance_cm },
        direction,
        speed,
        scale: scale()?,
        approach_floor,
    })
}

/// A curve-arc parameter set.
fn curve(
    radius_cm: f32,
    arc_length_cm: f32,
    turn: TurnDirection,
    direction: DriveDirection,
    speed: u8,
) -> Result<IntentParams, &'static str> {
    Ok(IntentParams::DriveDistance {
        kind: DriveDistanceKind::CurveArc {
            radius_cm,
            arc_length_cm,
            direction: turn,
        },
        direction,
        speed,
        scale: scale()?,
        approach_floor: 0,
    })
}

/// A continuous drive parameter set.
const fn continuous(speed: u8) -> IntentParams {
    IntentParams::DriveContinuous {
        direction: DRIVE_FORWARD,
        speed,
    }
}

/// A brake parameter set.
const fn brake() -> IntentParams {
    IntentParams::Brake
}

/// A coast parameter set.
const fn coast() -> IntentParams {
    IntentParams::Coast
}

/// An idle parameter set.
const fn idle(duration_ms: u64) -> IntentParams {
    IntentParams::Idle { duration_ms }
}

/// A table feed sampled at the 20 ms IMU cadence.
///
/// The feed emits at most one fresh sample per 20 ms, stamped at the observation
/// time and holding the newest table value. Rapid correction-step polls between
/// samples see `None`; rest polls spaced 50 ms see fresh samples.
fn sampled_table(entries: &[(u64, f32)]) -> impl FnMut(u64) -> Option<YawSample> + '_ {
    let mut next_sample_ms = 0_u64;
    move |now_ms| {
        if now_ms < next_sample_ms {
            return None;
        }
        let (_, yaw_deg) = entries.iter().take_while(|(entry_ms, _)| *entry_ms <= now_ms).last()?;
        next_sample_ms = now_ms.saturating_add(20);
        Some(YawSample {
            yaw_deg: *yaw_deg,
            timestamp_ms: now_ms,
        })
    }
}

/// Assert the run emitted exactly `expected` actions.
fn expect_actions(run: &RunResult, expected: &[IntentAction]) -> Result<(), &'static str> {
    if run.count != expected.len() {
        return Err("unexpected action count");
    }
    expect_prefix(run, expected)
}

/// Assert the run starts with `expected` actions.
fn expect_prefix(run: &RunResult, expected: &[IntentAction]) -> Result<(), &'static str> {
    for (index, expected_action) in expected.iter().enumerate() {
        match run.actions.get(index) {
            Some(action) if action == expected_action => {}
            _ => return Err("unexpected action"),
        }
    }
    Ok(())
}

/// Assert the run's non-zero track commands are exactly `expected`.
fn expect_track_commands(run: &RunResult, expected: &[(i8, i8)]) -> Result<(), &'static str> {
    if run.track_commands.len() != expected.len() {
        return Err("unexpected track_command count");
    }
    for (actual, &want) in run.track_commands.iter().zip(expected) {
        if *actual != want {
            return Err("unexpected track_command");
        }
    }
    Ok(())
}

/// Assert the last two actions are an active brake and `Finished`.
const fn expect_teardown(run: &RunResult) -> Result<(), &'static str> {
    match run.last_two {
        [Some(IntentAction::BrakeAll), Some(IntentAction::Finished)] => Ok(()),
        _ => Err("unexpected teardown"),
    }
}

/// Assert the run completed with the worked-example telemetry.
fn expect_completed(
    run: &RunResult,
    final_yaw_deg: f32,
    angle_error_deg: f32,
    duration_ms: u64,
) -> Result<(), &'static str> {
    match run.outcome.as_ref() {
        Some(DriveOutcome::Completed { telemetry }) => {
            expect_rotate_telemetry(telemetry, final_yaw_deg, angle_error_deg, duration_ms)
        }
        _ => Err("expected Completed"),
    }
}

/// Assert the run failed with `fault` and the worked-example telemetry.
fn expect_failed(
    run: &RunResult,
    fault: DriveFault,
    final_yaw_deg: f32,
    angle_error_deg: f32,
    duration_ms: u64,
) -> Result<(), &'static str> {
    match run.outcome.as_ref() {
        Some(DriveOutcome::Failed {
            fault: actual,
            telemetry,
        }) => {
            if *actual != fault {
                return Err("unexpected fault");
            }
            expect_rotate_telemetry(telemetry, final_yaw_deg, angle_error_deg, duration_ms)
        }
        _ => Err("expected Failed"),
    }
}

/// Assert a distance run completed with the worked-example telemetry.
fn expect_distance_completed(
    run: &RunResult,
    achieved: (f32, f32),
    counts: (u32, u32),
    targets: (f32, f32),
    duration_ms: u64,
) -> Result<(), &'static str> {
    match run.outcome.as_ref() {
        Some(DriveOutcome::Completed { telemetry }) => {
            expect_distance_telemetry(telemetry, achieved, counts, targets, duration_ms)
        }
        _ => Err("expected Completed"),
    }
}

/// Assert a distance run failed with `fault` and the worked-example telemetry.
fn expect_distance_failed(
    run: &RunResult,
    fault: DriveFault,
    achieved: (f32, f32),
    counts: (u32, u32),
    targets: (f32, f32),
    duration_ms: u64,
) -> Result<(), &'static str> {
    match run.outcome.as_ref() {
        Some(DriveOutcome::Failed {
            fault: actual,
            telemetry,
        }) => {
            if *actual != fault {
                return Err("unexpected fault");
            }
            expect_distance_telemetry(telemetry, achieved, counts, targets, duration_ms)
        }
        _ => Err("expected Failed"),
    }
}

/// Assert a continuous run failed with `fault` and no telemetry.
fn expect_failed_without_telemetry(run: &RunResult, fault: DriveFault) -> Result<(), &'static str> {
    match run.outcome.as_ref() {
        Some(DriveOutcome::Failed {
            fault: actual,
            telemetry,
        }) if *actual == fault && *telemetry == CompletionTelemetry::None => Ok(()),
        _ => Err("unexpected failure"),
    }
}

/// Assert a run completed with no telemetry.
fn expect_completed_without_telemetry(run: &RunResult) -> Result<(), &'static str> {
    match run.outcome.as_ref() {
        Some(DriveOutcome::Completed { telemetry }) if *telemetry == CompletionTelemetry::None => Ok(()),
        _ => Err("unexpected completion"),
    }
}

/// Assert a completed distance run reported the worked-example yaws.
fn expect_distance_yaws(run: &RunResult, reference: f32, final_yaw: f32) -> Result<(), &'static str> {
    match run.outcome.as_ref() {
        Some(DriveOutcome::Completed {
            telemetry:
                CompletionTelemetry::DriveDistance {
                    reference_yaw_deg,
                    final_yaw_deg,
                    ..
                },
        }) => match (reference_yaw_deg, final_yaw_deg) {
            (Some(actual_reference), Some(actual_final))
                if close(*actual_reference, reference) && close(*actual_final, final_yaw) =>
            {
                Ok(())
            }
            _ => Err("unexpected yaw telemetry"),
        },
        _ => Err("expected DriveDistance telemetry"),
    }
}

/// Assert a failed distance run reported the worked-example yaws.
fn expect_distance_failed_yaws(run: &RunResult, reference: f32, final_yaw: f32) -> Result<(), &'static str> {
    match run.outcome.as_ref() {
        Some(DriveOutcome::Failed {
            telemetry:
                CompletionTelemetry::DriveDistance {
                    reference_yaw_deg,
                    final_yaw_deg,
                    ..
                },
            ..
        }) => match (reference_yaw_deg, final_yaw_deg) {
            (Some(actual_reference), Some(actual_final))
                if close(*actual_reference, reference) && close(*actual_final, final_yaw) =>
            {
                Ok(())
            }
            _ => Err("unexpected yaw telemetry"),
        },
        _ => Err("expected failed DriveDistance telemetry"),
    }
}

/// Assert a completed distance run reported no heading sample.
const fn expect_distance_no_yaws(run: &RunResult) -> Result<(), &'static str> {
    match run.outcome.as_ref() {
        Some(DriveOutcome::Completed {
            telemetry:
                CompletionTelemetry::DriveDistance {
                    reference_yaw_deg,
                    final_yaw_deg,
                    ..
                },
        }) if reference_yaw_deg.is_none() && final_yaw_deg.is_none() => Ok(()),
        _ => Err("expected DriveDistance telemetry with no yaws"),
    }
}

/// Assert distance telemetry matches the worked example.
fn expect_distance_telemetry(
    telemetry: &CompletionTelemetry,
    achieved: (f32, f32),
    counts: (u32, u32),
    targets: (f32, f32),
    duration_ms: u64,
) -> Result<(), &'static str> {
    match telemetry {
        CompletionTelemetry::DriveDistance {
            achieved_left_revs,
            achieved_right_revs,
            achieved_left_counts,
            achieved_right_counts,
            target_left_revs,
            target_right_revs,
            duration_ms: actual_duration,
            ..
        } => {
            if !close(*achieved_left_revs, achieved.0) || !close(*achieved_right_revs, achieved.1) {
                return Err("unexpected achieved revolutions");
            }
            if (*achieved_left_counts, *achieved_right_counts) != counts {
                return Err("unexpected achieved counts");
            }
            if !close(*target_left_revs, targets.0) || !close(*target_right_revs, targets.1) {
                return Err("unexpected target revolutions");
            }
            if *actual_duration != duration_ms {
                return Err("unexpected duration");
            }
            Ok(())
        }
        _ => Err("expected DriveDistance telemetry"),
    }
}

/// Assert rotate telemetry matches the worked example.
fn expect_rotate_telemetry(
    telemetry: &CompletionTelemetry,
    final_yaw_deg: f32,
    angle_error_deg: f32,
    duration_ms: u64,
) -> Result<(), &'static str> {
    match telemetry {
        CompletionTelemetry::RotateExact {
            final_yaw_deg: yaw,
            angle_error_deg: error,
            duration_ms: duration,
            ..
        } => {
            if !close(*yaw, final_yaw_deg) {
                return Err("unexpected final yaw");
            }
            if !close(*error, angle_error_deg) {
                return Err("unexpected angle error");
            }
            if *duration != duration_ms {
                return Err("unexpected duration");
            }
            Ok(())
        }
        CompletionTelemetry::None | CompletionTelemetry::DriveDistance { .. } => Err("expected RotateExact telemetry"),
    }
}

/// Float equality for worked-example values.
fn close(actual: f32, expected: f32) -> bool {
    (actual - expected).abs() < 1e-3
}

// ── Rotation scenarios ────────────────────────────────────────────────────────

/// Clockwise stationary turn: the ramp law, an Undershoot Handoff and a braked
/// rest at the short side of the 30° target.
fn rotate_stationary_cw() -> Result<(), &'static str> {
    const TABLE: &[(u64, f32)] = &[
        (1_020, 0.0),
        (1_040, -2.0),
        (1_060, -4.0),
        (1_080, -6.0),
        (1_100, -8.0),
        (1_120, -10.0),
        (1_140, -12.0),
        (1_160, -14.0),
        (1_180, -16.0),
        (1_200, -18.0),
        (1_220, -20.0),
        (1_260, -29.8),
    ];
    let run = run_sim(rotate(30.0, CW, SPEED_60), START_MS, sampled_table(TABLE))?;

    expect_actions(
        &run,
        &[
            set_tracks(0, 0),
            wait(1_020),
            set_tracks(60, -60),
            wait(1_040),
            set_tracks(60, -60),
            wait(1_060),
            set_tracks(60, -60),
            wait(1_080),
            set_tracks(60, -60),
            wait(1_100),
            set_tracks(60, -60),
            wait(1_120),
            set_tracks(60, -60),
            wait(1_140),
            set_tracks(60, -60),
            wait(1_160),
            set_tracks(60, -60),
            wait(1_180),
            set_tracks(60, -60),
            wait(1_200),
            set_tracks(60, -60),
            wait(1_220),
            IntentAction::BrakeAll,
            wait(1_270),
            wait(1_320),
            wait(1_370),
            wait(1_420),
            FINISHED,
        ],
    )?;
    expect_completed(&run, -29.8, -0.2, 420)
}

/// Counter-clockwise stationary turn: the mirrored handoff and rest.
fn rotate_stationary_ccw() -> Result<(), &'static str> {
    const TABLE: &[(u64, f32)] = &[(1_020, 0.0), (1_040, 2.0), (1_060, 9.8)];
    let run = run_sim(rotate(10.0, CCW, SPEED_60), START_MS, sampled_table(TABLE))?;

    expect_actions(
        &run,
        &[
            set_tracks(0, 0),
            wait(1_020),
            set_tracks(-60, 60),
            wait(1_040),
            IntentAction::BrakeAll,
            wait(1_090),
            wait(1_140),
            wait(1_190),
            wait(1_240),
            FINISHED,
        ],
    )?;
    expect_completed(&run, 9.8, -0.2, 240)
}

/// Forward while-moving turn: the differential stays on the inner track.
fn rotate_while_moving_forward() -> Result<(), &'static str> {
    const CW_TABLE: &[(u64, f32)] = &[
        (1_020, 0.0),
        (1_040, -30.0),
        (1_060, -70.0),
        (1_080, -89.0),
        (1_100, -90.0),
    ];
    const CCW_TABLE: &[(u64, f32)] = &[(1_020, 0.0), (1_040, 30.0), (1_060, 70.0), (1_080, 89.0), (1_100, 90.0)];
    let cw = run_sim(rotate(90.0, CW, FORWARD), START_MS, sampled_table(CW_TABLE))?;
    expect_actions(
        &cw,
        &[
            set_tracks(0, 0),
            wait(1_020),
            set_tracks(50, 20),
            wait(1_040),
            set_tracks(50, 20),
            wait(1_060),
            set_tracks(50, 20),
            wait(1_080),
            set_tracks(50, 20),
            wait(1_100),
            set_tracks(0, 0),
            FINISHED,
        ],
    )?;
    expect_completed(&cw, -90.0, 0.0, 100)?;

    let ccw = run_sim(rotate(90.0, CCW, FORWARD), START_MS, sampled_table(CCW_TABLE))?;
    expect_actions(
        &ccw,
        &[
            set_tracks(0, 0),
            wait(1_020),
            set_tracks(20, 50),
            wait(1_040),
            set_tracks(20, 50),
            wait(1_060),
            set_tracks(20, 50),
            wait(1_080),
            set_tracks(20, 50),
            wait(1_100),
            set_tracks(0, 0),
            FINISHED,
        ],
    )?;
    expect_completed(&ccw, 90.0, 0.0, 100)
}

/// Reverse while-moving turn: the differential stays on the inner track.
fn rotate_while_moving_reverse() -> Result<(), &'static str> {
    const CW_TABLE: &[(u64, f32)] = &[
        (1_020, 0.0),
        (1_040, -30.0),
        (1_060, -70.0),
        (1_080, -89.0),
        (1_100, -90.0),
    ];
    const CCW_TABLE: &[(u64, f32)] = &[(1_020, 0.0), (1_040, 30.0), (1_060, 70.0), (1_080, 89.0), (1_100, 90.0)];
    let cw = run_sim(rotate(90.0, CW, REVERSE), START_MS, sampled_table(CW_TABLE))?;
    expect_actions(
        &cw,
        &[
            set_tracks(0, 0),
            wait(1_020),
            set_tracks(-50, -80),
            wait(1_040),
            set_tracks(-50, -80),
            wait(1_060),
            set_tracks(-50, -80),
            wait(1_080),
            set_tracks(-50, -80),
            wait(1_100),
            set_tracks(0, 0),
            FINISHED,
        ],
    )?;
    expect_completed(&cw, -90.0, 0.0, 100)?;

    let ccw = run_sim(rotate(90.0, CCW, REVERSE), START_MS, sampled_table(CCW_TABLE))?;
    expect_actions(
        &ccw,
        &[
            set_tracks(0, 0),
            wait(1_020),
            set_tracks(-80, -50),
            wait(1_040),
            set_tracks(-80, -50),
            wait(1_060),
            set_tracks(-80, -50),
            wait(1_080),
            set_tracks(-80, -50),
            wait(1_100),
            set_tracks(0, 0),
            FINISHED,
        ],
    )?;
    expect_completed(&ccw, 90.0, 0.0, 100)
}

/// The first sample anchors an absolute target instead of a zero-relative one.
fn rotate_first_sample_anchoring() -> Result<(), &'static str> {
    // Clockwise 20° from 170°: target yaw 150°.
    const CW_TABLE: &[(u64, f32)] = &[
        (1_020, 170.0),
        (1_040, 168.0),
        (1_060, 166.0),
        (1_080, 164.0),
        (1_100, 162.0),
        (1_120, 160.0),
        (1_160, 150.0),
    ];
    // Counter-clockwise 20° from 170°: target yaw wraps to −170°.
    const CCW_TABLE: &[(u64, f32)] = &[
        (1_020, 170.0),
        (1_040, 172.0),
        (1_060, 174.0),
        (1_080, 176.0),
        (1_100, 178.0),
        (1_120, 180.0),
        (1_160, -170.0),
    ];
    let cw = run_sim(rotate(20.0, CW, SPEED_60), START_MS, sampled_table(CW_TABLE))?;
    expect_actions(
        &cw,
        &[
            set_tracks(0, 0),
            wait(1_020),
            set_tracks(60, -60),
            wait(1_040),
            set_tracks(60, -60),
            wait(1_060),
            set_tracks(60, -60),
            wait(1_080),
            set_tracks(60, -60),
            wait(1_100),
            set_tracks(60, -60),
            wait(1_120),
            IntentAction::BrakeAll,
            wait(1_170),
            wait(1_220),
            wait(1_270),
            wait(1_320),
            FINISHED,
        ],
    )?;
    expect_completed(&cw, 150.0, 0.0, 320)?;

    let ccw = run_sim(rotate(20.0, CCW, SPEED_60), START_MS, sampled_table(CCW_TABLE))?;
    expect_actions(
        &ccw,
        &[
            set_tracks(0, 0),
            wait(1_020),
            set_tracks(-60, 60),
            wait(1_040),
            set_tracks(-60, 60),
            wait(1_060),
            set_tracks(-60, 60),
            wait(1_080),
            set_tracks(-60, 60),
            wait(1_100),
            set_tracks(-60, 60),
            wait(1_120),
            IntentAction::BrakeAll,
            wait(1_170),
            wait(1_220),
            wait(1_270),
            wait(1_320),
            FINISHED,
        ],
    )?;
    expect_completed(&ccw, -170.0, 0.0, 320)
}

/// The remaining error wraps across the ±180° seam.
fn rotate_yaw_wrap() -> Result<(), &'static str> {
    // Clockwise 20° from −170°: target yaw wraps to +170°.
    const TABLE: &[(u64, f32)] = &[
        (1_020, -170.0),
        (1_040, -172.0),
        (1_060, -174.0),
        (1_080, -176.0),
        (1_100, -178.0),
        (1_120, -180.0),
        (1_160, 170.0),
    ];
    let run = run_sim(rotate(20.0, CW, SPEED_60), START_MS, sampled_table(TABLE))?;

    expect_actions(
        &run,
        &[
            set_tracks(0, 0),
            wait(1_020),
            set_tracks(60, -60),
            wait(1_040),
            set_tracks(60, -60),
            wait(1_060),
            set_tracks(60, -60),
            wait(1_080),
            set_tracks(60, -60),
            wait(1_100),
            set_tracks(60, -60),
            wait(1_120),
            IntentAction::BrakeAll,
            wait(1_170),
            wait(1_220),
            wait(1_270),
            wait(1_320),
            FINISHED,
        ],
    )?;
    expect_completed(&run, 170.0, 0.0, 320)
}

/// Ramp-down above, exactly at and below the 60° threshold, then a handoff.
fn rotate_ramp_down() -> Result<(), &'static str> {
    const TABLE: &[(u64, f32)] = &[
        (1_020, 0.0),
        (1_040, -5.0),
        (1_060, -10.0),
        (1_080, -15.0),
        (1_100, -20.0),
        (1_120, -25.0),
        (1_140, -30.0),
        (1_160, -35.0),
        (1_180, -40.0),
        (1_200, -45.0),
        (1_220, -50.0),
        (1_240, -55.0),
        (1_260, -60.0),
        (1_280, -65.0),
        (1_300, -70.0),
        (1_340, -89.8),
    ];
    let run = run_sim(rotate(90.0, CW, SPEED_70), START_MS, sampled_table(TABLE))?;

    expect_prefix(
        &run,
        &[
            set_tracks(0, 0),
            wait(1_020),
            set_tracks(70, -70),
            wait(1_040),
            set_tracks(70, -70),
            wait(1_060),
            set_tracks(70, -70),
            wait(1_080),
            set_tracks(70, -70),
            wait(1_100),
            set_tracks(70, -70),
            wait(1_120),
            set_tracks(70, -70),
            wait(1_140),
            set_tracks(70, -70),
            wait(1_160),
            set_tracks(69, -69),
            wait(1_180),
            set_tracks(68, -68),
            wait(1_200),
            set_tracks(67, -67),
            wait(1_220),
            set_tracks(66, -66),
            wait(1_240),
            set_tracks(65, -65),
            wait(1_260),
            set_tracks(65, -65),
            wait(1_280),
            set_tracks(64, -64),
            wait(1_300),
            IntentAction::BrakeAll,
        ],
    )?;
    if run.end_ms != 1_500 {
        return Err("unexpected ramp-down end time");
    }
    expect_completed(&run, -89.8, -0.2, 500)
}

/// A moving sample inside tolerance brakes and finishes only at Braked Rest.
fn rotate_tolerance_completion() -> Result<(), &'static str> {
    const TABLE: &[(u64, f32)] = &[(1_020, 0.0), (1_040, -9.9)];
    let run = run_sim(rotate(10.0, CW, SPEED_60), START_MS, sampled_table(TABLE))?;

    expect_actions(
        &run,
        &[
            set_tracks(0, 0),
            wait(1_020),
            set_tracks(60, -60),
            wait(1_040),
            IntentAction::BrakeAll,
            wait(1_090),
            wait(1_140),
            wait(1_190),
            wait(1_240),
            FINISHED,
        ],
    )?;
    expect_completed(&run, -9.9, -0.1, 240)
}

/// An overshoot in the main phase brakes without reversing at speed.
fn rotate_overshoot_reverse() -> Result<(), &'static str> {
    const TABLE: &[(u64, f32)] = &[(1_020, 0.0), (1_040, -15.0), (1_060, -10.2)];
    let run = run_sim(rotate(10.0, CW, SPEED_60), START_MS, sampled_table(TABLE))?;

    expect_actions(
        &run,
        &[
            set_tracks(0, 0),
            wait(1_020),
            set_tracks(60, -60),
            wait(1_040),
            IntentAction::BrakeAll,
            wait(1_090),
            wait(1_140),
            wait(1_190),
            wait(1_240),
            FINISHED,
        ],
    )?;
    expect_track_commands(&run, &[(60, -60)])?;
    expect_completed(&run, -10.2, 0.2, 240)
}

/// A while-moving turn still fails after the twelfth corrective direction flip.
fn rotate_flip_limit() -> Result<(), &'static str> {
    let run = run_sim(rotate(90.0, CW, FORWARD), START_MS, |now| {
        if now == 1_020 {
            return Some(sample(now, 0.0));
        }
        if (1_040..=1_260).contains(&now) {
            let step = (now - 1_020) / 20;
            let yaw_deg = if step % 2 == 1 { -95.0 } else { 0.0 };
            return Some(sample(now, yaw_deg));
        }
        None
    })?;

    if run.end_ms != 1_260 {
        return Err("unexpected flip-limit end time");
    }
    if run.last_two != [Some(set_tracks(0, 0)), Some(FINISHED)] {
        return Err("unexpected flip-limit teardown");
    }
    expect_failed(&run, DriveFault::CorrectionLimit, 0.0, -90.0, 260)
}

/// The turn fails when the overall rotation timeout expires with samples present.
fn rotate_timeout() -> Result<(), &'static str> {
    let run = run_sim(rotate(90.0, CW, SPEED_60), START_MS, |now| Some(sample(now, 0.0)))?;

    if run.end_ms != 9_020 {
        return Err("unexpected timeout end time");
    }
    expect_teardown(&run)?;
    expect_failed(&run, DriveFault::RotationTimeout, 0.0, -90.0, 8_020)
}

/// No fresh sample: the wait cadence, the stale-sample filter and the timeout.
fn rotate_no_sample_wait() -> Result<(), &'static str> {
    let run = run_sim(rotate(90.0, CW, SPEED_60), START_MS, |now| {
        if now == 1_080 {
            Some(YawSample {
                yaw_deg: 0.0,
                timestamp_ms: 999,
            })
        } else {
            None
        }
    })?;

    expect_prefix(
        &run,
        &[
            set_tracks(0, 0),
            wait(1_020),
            wait(1_040),
            wait(1_060),
            wait(1_080),
            wait(1_100),
        ],
    )?;
    expect_teardown(&run)?;
    expect_failed(&run, DriveFault::RotationTimeout, 0.0, -90.0, 8_020)
}

// ── Correction scenarios ──────────────────────────────────────────────────────

/// A Correction Step ends on Predicted Rest using the observed stop behaviour.
fn rotate_correction_predicted_rest() -> Result<(), &'static str> {
    // The handoff brakes at −2° and rests at −8°, so the observed stop is 60 ms
    // and the blended stop model is 70 ms. The step's −8.42° sample would end
    // with the 80 ms default but not with the observed 70 ms model; it ends on
    // the next −8.84° sample and the rest at −10° converges.
    const SAMPLES: &[(u64, f32)] = &[
        (1_020, 0.0),
        (1_040, -2.0),
        (1_060, -8.0),
        (1_260, -8.42),
        (1_280, -8.84),
        (1_320, -10.0),
    ];
    let run = run_sim(rotate(10.0, CW, SPEED_60), START_MS, sampled_table(SAMPLES))?;

    expect_actions(
        &run,
        &[
            set_tracks(0, 0),
            wait(1_020),
            set_tracks(60, -60),
            wait(1_040),
            IntentAction::BrakeAll,
            wait(1_090),
            wait(1_140),
            wait(1_190),
            wait(1_240),
            correction_step(55, -55),
            wait(1_245),
            wait(1_250),
            wait(1_255),
            wait(1_260),
            wait(1_265),
            wait(1_270),
            wait(1_275),
            wait(1_280),
            IntentAction::BrakeAll,
            wait(1_330),
            wait(1_380),
            wait(1_430),
            wait(1_480),
            FINISHED,
        ],
    )?;
    expect_completed(&run, -10.0, 0.0, 480)
}

/// A move during the braked rest window restarts the braked rest.
fn rotate_correction_after_rest() -> Result<(), &'static str> {
    const SAMPLES: &[(u64, f32)] = &[(1_020, 0.0), (1_040, -2.0), (1_060, -9.5), (1_180, -9.8)];
    let run = run_sim(rotate(10.0, CW, SPEED_60), START_MS, sampled_table(SAMPLES))?;

    expect_actions(
        &run,
        &[
            set_tracks(0, 0),
            wait(1_020),
            set_tracks(60, -60),
            wait(1_040),
            IntentAction::BrakeAll,
            wait(1_090),
            wait(1_140),
            wait(1_190),
            wait(1_240),
            wait(1_290),
            wait(1_340),
            FINISHED,
        ],
    )?;
    expect_completed(&run, -9.8, -0.2, 340)
}

/// A sub-threshold motion sample stalls the step, then its 65 % retry converges.
fn rotate_correction_motion_onset() -> Result<(), &'static str> {
    const SAMPLES: &[(u64, f32)] = &[
        (1_020, 0.0),
        (1_040, -2.0),
        (1_060, -9.0),
        (1_260, -9.02),
        (1_280, -9.04),
        (1_600, -9.36),
        (1_620, -10.0),
    ];
    let run = run_sim(rotate(10.0, CW, SPEED_60), START_MS, sampled_table(SAMPLES))?;

    expect_prefix(
        &run,
        &[
            set_tracks(0, 0),
            wait(1_020),
            set_tracks(60, -60),
            wait(1_040),
            IntentAction::BrakeAll,
            wait(1_090),
            wait(1_140),
            wait(1_190),
            wait(1_240),
            correction_step(55, -55),
        ],
    )?;
    if run.end_ms != 1_810 {
        return Err("unexpected motion-onset end time");
    }
    expect_track_commands(&run, &[(60, -60), (55, -55), (65, -65)])?;
    expect_completed(&run, -10.0, 0.0, 810)
}

/// A 0.003°/ms motion onset ends the step on Predicted Rest without a retry.
fn rotate_correction_low_rate_onset() -> Result<(), &'static str> {
    let mut samples: Vec<(u64, f32), 32> = Vec::new();
    samples
        .extend_from_slice(&[(1_020, 0.0), (1_040, -2.0), (1_060, -9.0)])
        .map_err(|_| "sample table overflow")?;
    for step in 0..13_u16 {
        samples
            .push((1_260 + 20 * u64::from(step), -9.06 - 0.06 * f32::from(step)))
            .map_err(|_| "sample table overflow")?;
    }
    samples.push((1_520, -10.0)).map_err(|_| "sample table overflow")?;
    let run = run_sim(rotate(10.0, CW, SPEED_60), START_MS, sampled_table(&samples))?;

    expect_prefix(
        &run,
        &[
            set_tracks(0, 0),
            wait(1_020),
            set_tracks(60, -60),
            wait(1_040),
            IntentAction::BrakeAll,
            wait(1_090),
            wait(1_140),
            wait(1_190),
            wait(1_240),
            correction_step(55, -55),
        ],
    )?;
    if run.end_ms != 1_700 {
        return Err("unexpected low-rate onset end time");
    }
    expect_track_commands(&run, &[(60, -60), (55, -55)])?;
    expect_completed(&run, -10.0, 0.0, 700)
}

/// A sign flip after the rest check reverses the next Correction Step.
fn rotate_correction_sign_flip() -> Result<(), &'static str> {
    const SAMPLES: &[(u64, f32)] = &[
        (1_020, 0.0),
        (1_040, -2.0),
        (1_060, -11.0),
        (1_260, -10.5),
        (1_300, -10.1),
    ];
    let run = run_sim(rotate(10.0, CW, SPEED_60), START_MS, sampled_table(SAMPLES))?;

    if run.end_ms != 1_460 {
        return Err("unexpected sign-flip end time");
    }
    expect_track_commands(&run, &[(60, -60), (-55, 55)])?;
    expect_completed(&run, -10.1, 0.1, 460)
}

/// The bounded 55/65/75/80 % stalled-step ladder fails the correction.
fn rotate_correction_exhausted() -> Result<(), &'static str> {
    const SAMPLES: &[(u64, f32)] = &[(1_020, 0.0), (1_040, -90.0), (1_060, -80.0)];
    let run = run_sim(rotate(90.0, CW, SPEED_60), START_MS, sampled_table(SAMPLES))?;

    expect_track_commands(&run, &[(60, -60), (55, -55), (65, -65), (75, -75), (80, -80)])?;
    if run.end_ms != 2_640 {
        return Err("unexpected exhaustion end time");
    }
    expect_failed(&run, DriveFault::CorrectionExhausted, -80.0, -10.0, 1_640)
}

/// A stalled 55 % step retries at 65 % and converges.
fn rotate_correction_stall_retry() -> Result<(), &'static str> {
    const SAMPLES: &[(u64, f32)] = &[
        (1_020, 0.0),
        (1_040, -2.0),
        (1_060, -8.0),
        (1_600, -8.5),
        (1_620, -10.0),
    ];
    let run = run_sim(rotate(10.0, CW, SPEED_60), START_MS, sampled_table(SAMPLES))?;

    expect_track_commands(&run, &[(60, -60), (55, -55), (65, -65)])?;
    if run.end_ms != 1_810 {
        return Err("unexpected stalled-retry end time");
    }
    expect_completed(&run, -10.0, 0.0, 810)
}

/// A stalled step whose braked rest lands inside tolerance completes without a retry.
fn rotate_correction_stall_rest_tolerance() -> Result<(), &'static str> {
    const SAMPLES: &[(u64, f32)] = &[(1_020, 0.0), (1_040, -2.0), (1_060, -8.0), (1_490, -9.7)];
    let run = run_sim(rotate(10.0, CW, SPEED_60), START_MS, sampled_table(SAMPLES))?;

    expect_track_commands(&run, &[(60, -60), (55, -55)])?;
    if run.end_ms != 1_640 {
        return Err("unexpected stalled-rest-tolerance end time");
    }
    expect_completed(&run, -9.7, -0.3, 640)
}

/// A stalled step at the effort bound completes when its braked rest is inside tolerance.
fn rotate_correction_stall_bound_tolerance() -> Result<(), &'static str> {
    const SAMPLES: &[(u64, f32)] = &[(1_020, 0.0), (1_040, -90.0), (1_060, -80.0), (2_540, -89.7)];
    let run = run_sim(rotate(90.0, CW, SPEED_60), START_MS, sampled_table(SAMPLES))?;

    expect_track_commands(&run, &[(60, -60), (55, -55), (65, -65), (75, -75), (80, -80)])?;
    if run.end_ms != 2_690 {
        return Err("unexpected stalled-bound-tolerance end time");
    }
    expect_completed(&run, -89.7, -0.3, 1_690)
}

/// An overshoot that ends within tolerance still completes at Braked Rest.
fn rotate_correction_overshoot_tolerance() -> Result<(), &'static str> {
    const SAMPLES: &[(u64, f32)] = &[(1_020, 0.0), (1_040, -2.0), (1_060, -8.0), (1_260, -10.3)];
    let run = run_sim(rotate(10.0, CW, SPEED_60), START_MS, sampled_table(SAMPLES))?;

    expect_actions(
        &run,
        &[
            set_tracks(0, 0),
            wait(1_020),
            set_tracks(60, -60),
            wait(1_040),
            IntentAction::BrakeAll,
            wait(1_090),
            wait(1_140),
            wait(1_190),
            wait(1_240),
            correction_step(55, -55),
            wait(1_245),
            wait(1_250),
            wait(1_255),
            wait(1_260),
            IntentAction::BrakeAll,
            wait(1_310),
            wait(1_360),
            wait(1_410),
            wait(1_460),
            FINISHED,
        ],
    )?;
    expect_track_commands(&run, &[(60, -60), (55, -55)])?;
    expect_completed(&run, -10.3, 0.3, 460)
}

/// A larger observed rest delta raises the adaptive shortfall and lowers the next step effort.
fn rotate_correction_adaptation() -> Result<(), &'static str> {
    let samples_a: &[(u64, f32)] = &[
        (1_020, 0.0),
        (1_040, -2.0),
        (1_060, -8.0),
        (1_260, -8.42),
        (1_280, -8.84),
        (1_330, -14.0),
        (1_500, -13.59),
        (1_510, -10.0),
    ];
    let run_a = run_sim(rotate(10.0, CW, SPEED_60), START_MS, sampled_table(samples_a))?;
    expect_track_commands(&run_a, &[(60, -60), (55, -55), (-45, 45)])?;
    if run_a.end_ms != 1_700 {
        return Err("unexpected run-A adaptation end time");
    }
    expect_completed(&run_a, -10.0, 0.0, 700)?;

    let samples_b: &[(u64, f32)] = &[
        (1_020, 0.0),
        (1_040, -2.0),
        (1_060, -8.0),
        (1_260, -8.42),
        (1_280, -8.84),
        (1_330, -16.0),
        (1_500, -15.59),
        (1_520, -15.18),
        (1_530, -10.0),
    ];
    let run_b = run_sim(rotate(10.0, CW, SPEED_60), START_MS, sampled_table(samples_b))?;
    expect_track_commands(&run_b, &[(60, -60), (55, -55), (-45, 45)])?;
    if run_b.end_ms != 1_700 {
        return Err("unexpected run-B adaptation end time");
    }
    expect_completed(&run_b, -10.0, 0.0, 700)
}

/// Fifteen alternating overshoot steps exhaust the correction iteration budget.
fn rotate_correction_iteration_exhausted() -> Result<(), &'static str> {
    let mut samples: Vec<(u64, f32), 32> = Vec::new();
    samples
        .extend_from_slice(&[(1_020, 0.0), (1_040, -2.0), (1_060, -8.0)])
        .map_err(|_| "sample table overflow")?;
    for index in 0..15_u64 {
        let yaw_deg = if index % 2 == 0 { -11.0 } else { -9.0 };
        samples
            .push((1_260 + 220 * index, yaw_deg))
            .map_err(|_| "sample table overflow")?;
    }
    let run = run_sim(rotate(10.0, CW, SPEED_60), START_MS, sampled_table(&samples))?;

    let mut expected = [(0_i8, 0_i8); 16];
    expected[0] = (60, -60);
    for (index, track_command) in expected[1..].iter_mut().enumerate() {
        *track_command = if index % 2 == 0 { (55, -55) } else { (-55, 55) };
    }
    expect_track_commands(&run, &expected)?;
    if run.end_ms != 4_540 {
        return Err("unexpected iteration-exhaustion end time");
    }
    expect_failed(&run, DriveFault::CorrectionExhausted, -11.0, 1.0, 3_540)
}

/// A Correction Step that breaks away but misses Predicted Rest times out at 400 ms.
fn rotate_correction_step_timeout() -> Result<(), &'static str> {
    let mut samples: Vec<(u64, f32), 32> = Vec::new();
    samples
        .extend_from_slice(&[(1_020, 0.0), (1_040, -90.0), (1_060, -80.0)])
        .map_err(|_| "sample table overflow")?;
    for step in 1..=20_u16 {
        let yaw_deg = -80.0 - 0.41 * f32::from(step);
        samples
            .push((1_260 + 20 * u64::from(step - 1), yaw_deg))
            .map_err(|_| "sample table overflow")?;
    }
    samples.push((1_660, -89.8)).map_err(|_| "sample table overflow")?;
    let run = run_sim(rotate(90.0, CW, SPEED_60), START_MS, sampled_table(&samples))?;

    expect_track_commands(&run, &[(60, -60), (55, -55)])?;
    if run.end_ms != 1_845 {
        return Err("unexpected step-timeout end time");
    }
    expect_completed(&run, -89.8, -0.2, 845)
}

/// The overall 8 s turn timeout bounds a correcting turn.
fn rotate_correction_turn_timeout() -> Result<(), &'static str> {
    let mut samples: Vec<(u64, f32), 32> = Vec::new();
    samples
        .extend_from_slice(&[(1_020, 0.0), (1_040, -90.0), (1_060, -80.0)])
        .map_err(|_| "sample table overflow")?;
    for index in 0..14_u16 {
        let yaw_deg = -80.0 - 0.5 * f32::from(index + 1);
        samples
            .push((1_260 + 605 * u64::from(index), yaw_deg))
            .map_err(|_| "sample table overflow")?;
    }
    let run = run_sim(rotate(90.0, CW, SPEED_60), START_MS, sampled_table(&samples))?;

    expect_track_commands(
        &run,
        &[
            (60, -60),
            (55, -55),
            (55, -55),
            (55, -55),
            (55, -55),
            (55, -55),
            (55, -55),
            (55, -55),
            (55, -55),
            (55, -55),
            (55, -55),
            (55, -55),
            (55, -55),
            (55, -55),
        ],
    )?;
    if run.end_ms != 9_005 {
        return Err("unexpected correction turn-timeout end time");
    }
    expect_failed(&run, DriveFault::RotationTimeout, -86.5, -3.5, 8_005)
}

// ── Distance scenarios ────────────────────────────────────────────────────────

/// Straight forward: ramp down, Undershoot Handoff, Braked Rest and completion.
fn distance_straight_forward() -> Result<(), &'static str> {
    let params = straight(2.08, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ]);
    let mut body = body_table(&[(1_150, true), (1_200, false)]);
    let run = run_drive_sim_body(params, START_MS, |now| {
        (encoder(now), Some(sample(now, 0.0)), body(now))
    })?;

    expect_actions(
        &run,
        &[
            set_tracks(60, 60),
            wait(1_020),
            wait(1_040),
            set_tracks(15, 15),
            wait(1_060),
            set_tracks(15, 15),
            wait(1_080),
            set_tracks(15, 15),
            wait(1_100),
            IntentAction::BrakeAll,
            wait(1_150),
            wait(1_200),
            wait(1_250),
            wait(1_300),
            wait(1_350),
            wait(1_400),
            wait(1_450),
            wait(1_500),
            wait(1_550),
            FINISHED,
        ],
    )?;
    if run.end_ms != 1_550 {
        return Err("unexpected handoff end time");
    }
    expect_distance_completed(&run, (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 550)
}

/// Straight centreline progress: a 3:1 track split does not bias the handoff or
/// completion tolerance.
fn distance_straight_centreline() -> Result<(), &'static str> {
    let params = straight(2.08, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[
        (1_020, 0, 0),
        (1_040, 3, 1),
        (1_060, 6, 2),
        (1_080, 9, 3),
        (1_100, 12, 4),
        (1_150, 24, 18),
    ]);
    let mut body = body_table(&[(1_150, true), (1_200, false)]);
    let run = run_drive_sim_body(params, START_MS, |now| {
        (encoder(now), Some(sample(now, 0.0)), body(now))
    })?;

    expect_actions(
        &run,
        &[
            set_tracks(60, 60),
            wait(1_020),
            wait(1_040),
            set_tracks(15, 15),
            wait(1_060),
            set_tracks(15, 15),
            wait(1_080),
            set_tracks(15, 15),
            wait(1_100),
            IntentAction::BrakeAll,
            wait(1_150),
            wait(1_200),
            wait(1_250),
            wait(1_300),
            wait(1_350),
            wait(1_400),
            wait(1_450),
            wait(1_500),
            wait(1_550),
            FINISHED,
        ],
    )?;
    if run.end_ms != 1_550 {
        return Err("unexpected centreline end time");
    }
    expect_distance_completed(&run, (0.1262, 0.0947), (24, 18), (0.1094, 0.1094), 550)
}

/// The lengthened approach ramp reaches the end speed before the Predicted Rest
/// handoff.
fn distance_travel_approach_handoff() -> Result<(), &'static str> {
    let params = straight(20.0, DRIVE_FORWARD, 80)?;
    let mut encoder = encoder_table(&[
        (1_020, 0, 0),
        (1_040, 162, 162),
        (1_060, 164, 164),
        (1_080, 166, 166),
        (1_100, 168, 168),
        (1_120, 170, 170),
        (1_140, 172, 172),
        (1_160, 174, 174),
        (1_180, 176, 176),
        (1_200, 178, 178),
        (1_220, 180, 180),
        (1_240, 182, 182),
        (1_260, 184, 184),
        (1_280, 186, 186),
        (1_300, 188, 188),
    ]);
    let run = run_drive_sim_limited(params, START_MS, Some(30), |now| (encoder(now), Some(sample(now, 0.0))))?;

    expect_actions(
        &run,
        &[
            set_tracks(80, 80),
            wait(1_020),
            wait(1_040),
            set_tracks(21, 21),
            wait(1_060),
            set_tracks(20, 20),
            wait(1_080),
            set_tracks(19, 19),
            wait(1_100),
            set_tracks(18, 18),
            wait(1_120),
            set_tracks(17, 17),
            wait(1_140),
            set_tracks(16, 16),
            wait(1_160),
            set_tracks(15, 15),
            wait(1_180),
            set_tracks(15, 15),
            wait(1_200),
            set_tracks(15, 15),
            wait(1_220),
            set_tracks(15, 15),
            wait(1_240),
            set_tracks(15, 15),
            wait(1_260),
            set_tracks(15, 15),
            wait(1_280),
            set_tracks(15, 15),
            wait(1_300),
            IntentAction::BrakeAll,
        ],
    )?;
    if run.end_ms != 1_300 {
        return Err("unexpected approach handoff end time");
    }
    Ok(())
}

/// Straight reverse: the same Travel Landing with negative track commands.
fn distance_straight_reverse() -> Result<(), &'static str> {
    let params = straight(2.08, DRIVE_REVERSE, 60)?;
    let mut encoder = encoder_table(&[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ]);
    let mut body = body_table(&[(1_150, true), (1_200, false)]);
    let run = run_drive_sim_body(params, START_MS, |now| {
        (encoder(now), Some(sample(now, 0.0)), body(now))
    })?;

    expect_actions(
        &run,
        &[
            set_tracks(-60, -60),
            wait(1_020),
            wait(1_040),
            set_tracks(-15, -15),
            wait(1_060),
            set_tracks(-15, -15),
            wait(1_080),
            set_tracks(-15, -15),
            wait(1_100),
            IntentAction::BrakeAll,
            wait(1_150),
            wait(1_200),
            wait(1_250),
            wait(1_300),
            wait(1_350),
            wait(1_400),
            wait(1_450),
            wait(1_500),
            wait(1_550),
            FINISHED,
        ],
    )?;
    if run.end_ms != 1_550 {
        return Err("unexpected reverse handoff end time");
    }
    expect_distance_completed(&run, (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 550)
}

/// The travel landing refreshes yaw so completion reports the Braked Rest
/// heading rather than the handoff heading.
fn distance_travel_rest_yaw() -> Result<(), &'static str> {
    let params = straight(2.08, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ]);
    let mut body = body_table(&[(1_150, true), (1_200, false)]);
    let run = run_drive_sim_body(params, START_MS, |now| {
        let yaw_deg = if now >= 1_150 { 10.1 } else { 10.0 };
        (encoder(now), Some(sample(now, yaw_deg)), body(now))
    })?;

    expect_actions(
        &run,
        &[
            set_tracks(60, 60),
            wait(1_020),
            wait(1_040),
            set_tracks(15, 15),
            wait(1_060),
            set_tracks(15, 15),
            wait(1_080),
            set_tracks(15, 15),
            wait(1_100),
            IntentAction::BrakeAll,
            wait(1_150),
            wait(1_200),
            wait(1_250),
            wait(1_300),
            wait(1_350),
            wait(1_400),
            wait(1_450),
            wait(1_500),
            wait(1_550),
            FINISHED,
        ],
    )?;
    if run.end_ms != 1_550 {
        return Err("unexpected rest-yaw end time");
    }
    expect_distance_completed(&run, (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 550)?;
    expect_distance_yaws(&run, 10.0, 10.1)
}

/// A target inside the tolerance finishes on the first step, with no motor command.
fn distance_short_early_finish() -> Result<(), &'static str> {
    let params = straight(0.1, DRIVE_FORWARD, 60)?;
    let run = run_drive_sim(params, START_MS, |now| (None, Some(sample(now, 0.0))))?;

    expect_actions(&run, &[FINISHED])?;
    expect_distance_completed(&run, (0.0, 0.0), (0, 0), (0.0053, 0.0053), 0)
}

/// The speed ramps down over the lengthened 0.75 rev window.
fn distance_ramp_down() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let run = run_drive_sim_with_body_limited(params, START_MS, Some(8), |now| {
        let encoder = match now {
            1_020 => encoder(500, 500, now),
            1_040 => encoder(1_460, 1_460, now),
            1_060 => encoder(1_462, 1_462, now),
            1_080 => encoder(1_464, 1_464, now),
            _ => None,
        };
        (encoder, Some(sample(now, 0.0)), None)
    })?;

    expect_actions(
        &run,
        &[
            set_tracks(60, 60),
            wait(1_020),
            wait(1_040),
            set_tracks(17, 17),
            wait(1_060),
            set_tracks(16, 16),
            wait(1_080),
            set_tracks(15, 15),
        ],
    )
}

/// The approach ramp holds the loaded Calibration Floor plus the stall-safe
/// margin instead of the 15 % end speed.
fn distance_approach_floor() -> Result<(), &'static str> {
    let params = straight_with_floor(2.1, DRIVE_FORWARD, 100, 50)?;
    let run = run_drive_sim_limited(params, START_MS, Some(4), |now| {
        let encoder = match now {
            1_020 => encoder(500, 500, now),
            1_040 => encoder(515, 515, now),
            _ => None,
        };
        (encoder, Some(sample(now, 0.0)))
    })?;

    expect_actions(
        &run,
        &[set_tracks(100, 100), wait(1_020), wait(1_040), set_tracks(55, 55)],
    )
}

/// The approach ramp holds a 5-point stall margin above a 30 % Calibration
/// Floor (the captured motor curve's breakaway threshold).
fn distance_approach_floor_stall_margin() -> Result<(), &'static str> {
    let params = straight_with_floor(2.1, DRIVE_FORWARD, 80, 30)?;
    let run = run_drive_sim_limited(params, START_MS, Some(4), |now| {
        let encoder = match now {
            1_020 => encoder(500, 500, now),
            1_040 => encoder(515, 515, now),
            _ => None,
        };
        (encoder, Some(sample(now, 0.0)))
    })?;

    expect_actions(
        &run,
        &[set_tracks(80, 80), wait(1_020), wait(1_040), set_tracks(35, 35)],
    )
}

/// A drive requested below the loaded Calibration Floor is not lifted to it:
/// the ramp reaches the low rolling 15 % approach speed.
fn distance_sub_floor_approach() -> Result<(), &'static str> {
    let params = straight_with_floor(2.1, DRIVE_FORWARD, 40, 50)?;
    let run = run_drive_sim_limited(params, START_MS, Some(4), |now| {
        let encoder = match now {
            1_020 => encoder(500, 500, now),
            1_040 => encoder(515, 515, now),
            _ => None,
        };
        (encoder, Some(sample(now, 0.0)))
    })?;

    expect_actions(
        &run,
        &[set_tracks(40, 40), wait(1_020), wait(1_040), set_tracks(15, 15)],
    )
}

/// A moving sample inside tolerance brakes for Braked Rest instead of completing.
fn distance_tolerance_completion() -> Result<(), &'static str> {
    let params = straight(2.08, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[(1_020, 0, 0), (1_040, 22, 22)]);
    let mut body = body_table(&[(1_090, false)]);
    let run = run_drive_sim_body(params, START_MS, |now| {
        (encoder(now), Some(sample(now, 0.0)), body(now))
    })?;

    expect_actions(
        &run,
        &[
            set_tracks(60, 60),
            wait(1_020),
            wait(1_040),
            IntentAction::BrakeAll,
            wait(1_090),
            wait(1_140),
            wait(1_190),
            wait(1_240),
            wait(1_290),
            wait(1_340),
            wait(1_390),
            wait(1_440),
            FINISHED,
        ],
    )?;
    if run.end_ms != 1_440 {
        return Err("unexpected moving-sample completion time");
    }
    expect_distance_completed(&run, (0.1157, 0.1157), (22, 22), (0.1094, 0.1094), 440)
}

/// A 16-bit counter wrap counts the wrapped delta through the Travel Landing.
fn distance_wrap() -> Result<(), &'static str> {
    let params = straight(2.08, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[
        (1_020, 65_535, 65_535),
        (1_040, 1, 1),
        (1_060, 3, 3),
        (1_080, 5, 5),
        (1_100, 7, 7),
        (1_150, 18, 18),
    ]);
    let mut body = body_table(&[(1_150, true), (1_200, false)]);
    let run = run_drive_sim_body(params, START_MS, |now| {
        (encoder(now), Some(sample(now, 0.0)), body(now))
    })?;

    expect_actions(
        &run,
        &[
            set_tracks(60, 60),
            wait(1_020),
            wait(1_040),
            set_tracks(15, 15),
            wait(1_060),
            set_tracks(15, 15),
            wait(1_080),
            set_tracks(15, 15),
            wait(1_100),
            IntentAction::BrakeAll,
            wait(1_150),
            wait(1_200),
            wait(1_250),
            wait(1_300),
            wait(1_350),
            wait(1_400),
            wait(1_450),
            wait(1_500),
            wait(1_550),
            FINISHED,
        ],
    )?;
    if run.end_ms != 1_550 {
        return Err("unexpected wrap end time");
    }
    expect_distance_completed(&run, (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 550)
}

/// A repeated sample timestamp never commands the tracks again.
fn distance_stale_sample() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let run = run_drive_sim_limited(params, START_MS, Some(7), |now| {
        let encoder = match now {
            1_020 => encoder(100, 100, now),
            1_040 => encoder(200, 200, now),
            1_060 | 1_080 | 1_100 => encoder(200, 200, 1_040),
            _ => None,
        };
        (encoder, Some(sample(now, 0.0)))
    })?;

    expect_actions(
        &run,
        &[
            set_tracks(60, 60),
            wait(1_020),
            wait(1_040),
            set_tracks(60, 60),
            wait(1_060),
            wait(1_080),
            wait(1_100),
        ],
    )?;
    expect_track_commands(&run, &[(60, 60), (60, 60)])
}

/// An asymmetric start inside the startup grace is accepted as progress.
fn distance_asymmetric_start_grace() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let run = run_drive_sim_limited(params, START_MS, Some(6), |now| {
        let encoder = match now {
            1_020 => encoder(100, 100, now),
            1_040 => encoder(100, 200, now),
            1_060 => encoder(200, 260, now),
            _ => None,
        };
        (encoder, Some(sample(now, 0.0)))
    })?;

    expect_actions(
        &run,
        &[
            set_tracks(60, 60),
            wait(1_020),
            wait(1_040),
            set_tracks(60, 60),
            wait(1_060),
            set_tracks(60, 60),
        ],
    )
}

/// A single zero-delta sample after both tracks started is accepted as progress.
fn distance_single_zero_progress() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let run = run_drive_sim_limited(params, START_MS, Some(8), |now| {
        let encoder = match now {
            1_020 => encoder(100, 100, now),
            1_040 => encoder(200, 200, now),
            1_060 => encoder(200, 300, now),
            1_080 => encoder(300, 300, now),
            _ => None,
        };
        (encoder, Some(sample(now, 0.0)))
    })?;

    expect_actions(
        &run,
        &[
            set_tracks(60, 60),
            wait(1_020),
            wait(1_040),
            set_tracks(60, 60),
            wait(1_060),
            set_tracks(60, 60),
            wait(1_080),
            set_tracks(60, 60),
        ],
    )
}

/// No fresh encoder sample fails with the encoder-timeout label.
fn distance_encoder_timeout() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let run = run_drive_sim(params, START_MS, |now| {
        let encoder = match now {
            1_020 => encoder(100, 100, now),
            1_040 => encoder(200, 200, now),
            _ if now >= 1_060 => encoder(200, 200, 1_040),
            _ => None,
        };
        (encoder, Some(sample(now, 0.0)))
    })?;

    expect_distance_failed(
        &run,
        DriveFault::EncoderTimeout,
        (0.5260, 0.5260),
        (100, 100),
        (5.2604, 5.2604),
        340,
    )
}

/// Fresh timestamps with unchanged counts fail at the stall timeout.
fn distance_stall() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let run = run_drive_sim(params, START_MS, |now| {
        let encoder = match now {
            1_020 => encoder(100, 100, now),
            _ if now >= 1_040 => encoder(100, 100, now),
            _ => None,
        };
        (encoder, Some(sample(now, 0.0)))
    })?;

    expect_distance_failed(&run, DriveFault::Stall, (0.0, 0.0), (0, 0), (5.2604, 5.2604), 1_500)
}

/// One track held still for the sustained window while the other moves fails as
/// an encoder anomaly.
fn distance_encoder_anomaly() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let run = run_drive_sim(params, START_MS, |now| {
        let encoder = match now {
            1_020 => encoder(100, 100, now),
            1_040 => encoder(200, 200, now),
            _ if now >= 1_060 => {
                let steps = (now - 1_060) / 20 + 1;
                let right = 200 + 10 * u16::try_from(steps).unwrap_or(u16::MAX);
                encoder(200, right, now)
            }
            _ => None,
        };
        (encoder, Some(sample(now, 0.0)))
    })?;

    expect_distance_failed(
        &run,
        DriveFault::EncoderAnomaly,
        (0.5260, 1.0521),
        (100, 200),
        (5.2604, 5.2604),
        260,
    )
}

/// A both-zero sample does not reset the still window.
fn distance_anomaly_both_zero_keeps_window() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let mut right = 210_u16;
    let run = run_drive_sim(params, START_MS, move |now| {
        let encoder = match now {
            1_020 => encoder(100, 100, now),
            1_040 => encoder(200, 200, now),
            1_060 | 1_080 => encoder(200, 210, now),
            _ if (1_100..=1_260).contains(&now) => {
                right += 10;
                encoder(200, right, now)
            }
            _ => None,
        };
        (encoder, Some(sample(now, 0.0)))
    })?;

    expect_distance_failed(
        &run,
        DriveFault::EncoderAnomaly,
        (0.5260, 0.9995),
        (100, 190),
        (5.2604, 5.2604),
        260,
    )
}

/// Duplicate and missing samples do not advance the sample-timestamp window; a
/// fresh sample 200 ms after the stamp faults.
fn distance_anomaly_sample_timestamp_window() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let run = run_drive_sim(params, START_MS, |now| {
        let encoder = match now {
            1_020 => encoder(100, 100, now),
            1_040 => encoder(200, 200, now),
            1_060 => encoder(200, 300, now),
            1_080 | 1_100 | 1_140..=1_280 => encoder(200, 300, 1_060),
            1_300 => encoder(200, 400, 1_260),
            _ => None,
        };
        (encoder, Some(sample(now, 0.0)))
    })?;

    expect_distance_failed(
        &run,
        DriveFault::EncoderAnomaly,
        (0.5260, 1.0521),
        (100, 200),
        (5.2604, 5.2604),
        300,
    )
}

/// A track that never starts faults as an anomaly at the end of the grace, well
/// before `Stall` or `EncoderTimeout`.
fn distance_dead_encoder_after_grace() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let run = run_drive_sim(params, START_MS, |now| {
        let encoder = match now {
            1_020 => encoder(100, 100, now),
            _ if (1_040..=1_480).contains(&now) && now % 20 == 0 => {
                let steps = (now - 1_040) / 20 + 1;
                let right = 100 + 10 * u16::try_from(steps).unwrap_or(u16::MAX);
                encoder(100, right, now)
            }
            1_500 => encoder(100, 340, 1_500),
            _ => None,
        };
        (encoder, Some(sample(now, 0.0)))
    })?;

    expect_distance_failed(
        &run,
        DriveFault::EncoderAnomaly,
        (0.0, 1.210),
        (0, 230),
        (5.2604, 5.2604),
        500,
    )
}

/// A forward-left arc lands its centreline travel through the shared Travel
/// Landing, then closes its commanded final heading through the shared heading
/// landing and completes at Braked Rest.
fn distance_curve_left() -> Result<(), &'static str> {
    let params = curve(20.0, 5.0, TurnDirection::Left, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[
        (1_020, 0, 0),
        (1_040, 4, 4),
        (1_060, 8, 8),
        (1_080, 12, 12),
        (1_100, 16, 16),
        (1_120, 20, 20),
        (1_140, 24, 24),
        (1_160, 28, 28),
        (1_180, 32, 32),
        (1_230, 48, 48),
    ]);
    let mut body = body_table(&[(1_230, true), (1_280, false)]);
    let mut yaw = sampled_table(&[
        (1_000, 0.0),
        (1_040, 1.145_916),
        (1_060, 2.291_831),
        (1_080, 3.437_747),
        (1_100, 4.583_662),
        (1_120, 5.729_578),
        (1_140, 6.875_494),
        (1_160, 8.021_409),
        (1_180, 9.167_325),
        (1_230, 15.0),
        (1_650, 14.4),
        (1_670, 14.2),
    ]);
    let run = run_drive_sim_body(params, START_MS, |now| (encoder(now), yaw(now), body(now)))?;

    expect_prefix(
        &run,
        &[
            set_tracks(28, 60),
            wait(1_020),
            wait(1_040),
            set_tracks(9, 19),
            wait(1_060),
            set_tracks(8, 18),
            wait(1_080),
            set_tracks(7, 16),
            wait(1_100),
            set_tracks(7, 15),
            wait(1_120),
            set_tracks(7, 15),
            wait(1_140),
            set_tracks(7, 15),
            wait(1_160),
            set_tracks(7, 15),
            wait(1_180),
            IntentAction::BrakeAll,
            wait(1_230),
            wait(1_280),
            wait(1_330),
            wait(1_380),
            wait(1_430),
            wait(1_480),
            wait(1_530),
            wait(1_580),
            wait(1_630),
            correction_step(55, -55),
            wait(1_635),
            wait(1_640),
            wait(1_645),
            wait(1_650),
        ],
    )?;
    if run.last_two != [Some(wait(1_850)), Some(FINISHED)] {
        return Err("unexpected arc landing teardown");
    }
    if run.end_ms != 1_850 {
        return Err("unexpected arc landing end time");
    }
    expect_track_commands(
        &run,
        &[
            (28, 60),
            (9, 19),
            (8, 18),
            (7, 16),
            (7, 15),
            (7, 15),
            (7, 15),
            (7, 15),
            (55, -55),
        ],
    )?;
    expect_distance_completed(&run, (0.2525, 0.2525), (48, 48), (0.1677, 0.3584), 850)?;
    expect_distance_yaws(&run, 0.0, 14.2)
}

/// A forward-right arc mirrors the in-flight heading law: the right track is the
/// inner side, the target yaw is negative in the DMP sense, a 57.3° error
/// saturates the 0.25 curvature clamp and drives the inner right ratio to zero.
fn distance_curve_right() -> Result<(), &'static str> {
    let params = curve(10.0, 50.0, TurnDirection::Right, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[(1_020, 0, 0), (1_040, 100, 100)]);
    let mut yaw = sampled_table(&[(1_000, 0.0)]);
    let run = run_drive_sim_limited(params, START_MS, Some(4), |now| (encoder(now), yaw(now)))?;

    expect_actions(&run, &[set_tracks(60, 10), wait(1_020), wait(1_040), set_tracks(60, 0)])?;
    if run.end_ms != 1_040 {
        return Err("unexpected right arc end time");
    }
    expect_track_commands(&run, &[(60, 10), (60, 0)])
}

/// A straight drive holds the heading captured at start.
fn distance_heading_correction() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let run = run_drive_sim_limited(params, START_MS, Some(4), |now| {
        let encoder = match now {
            1_020 => encoder(500, 500, now),
            1_040 => encoder(1_000, 1_000, now),
            _ => None,
        };
        let yaw_deg = if now == 1_040 { 15.0 } else { 10.0 };
        (encoder, Some(sample(now, yaw_deg)))
    })?;

    // The first 40 ms tick is filtered and rate-limited to a 0.8 speed-unit
    // correction: 61 / 59, not the raw-law 68 / 52.
    expect_actions(
        &run,
        &[set_tracks(60, 60), wait(1_020), wait(1_040), set_tracks(61, 59)],
    )
}

/// A sustained heading error still converges through the filter and rate limit
/// to the 8 speed-unit clamp.
fn distance_heading_sustained() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let run = run_drive_sim_limited(params, START_MS, Some(162), |now| {
        let encoder = match now {
            1_020 => encoder(500, 500, now),
            now if now >= 1_040 => {
                let tick = (now - 1_040) / 20;
                let counts = 1_000 + u16::try_from(tick).unwrap_or(u16::MAX);
                encoder(counts, counts, now)
            }
            _ => None,
        };
        let yaw_deg = if now >= 1_040 { 5.0 } else { 0.0 };
        (encoder, Some(sample(now, yaw_deg)))
    })?;

    expect_prefix(
        &run,
        &[
            set_tracks(60, 60),
            wait(1_020),
            wait(1_040),
            set_tracks(61, 59),
            wait(1_060),
        ],
    )?;
    if run.last_two[1] != Some(set_tracks(68, 52)) {
        return Err("sustained heading correction did not converge");
    }
    Ok(())
}

/// Raw yaw noise plus a 0.6° burst does not command differential chatter.
fn distance_heading_quiet_noise() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let run = run_drive_sim_limited(params, START_MS, Some(42), |now| {
        let encoder = match now {
            1_020 => encoder(500, 500, now),
            now if now >= 1_040 => {
                let tick = (now - 1_040) / 20;
                let counts = 1_000 + u16::try_from(tick).unwrap_or(u16::MAX);
                encoder(counts, counts, now)
            }
            _ => None,
        };
        let tick = now.saturating_sub(1_040) / 20;
        let yaw_deg = if now < 1_040 {
            0.0
        } else if (8..13).contains(&tick) {
            0.6
        } else if tick % 2 == 0 {
            0.16
        } else {
            -0.16
        };
        (encoder, Some(sample(now, yaw_deg)))
    })?;

    expect_track_commands(&run, &[(60, 60); 21])?;
    if run.last_two[1] != Some(set_tracks(60, 60)) {
        return Err("noise commanded a differential");
    }
    Ok(())
}

/// A 5° step moves the correction at the bounded rate instead of jumping to the
/// clamp.
fn distance_heading_rate_limit() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let run = run_drive_sim_limited(params, START_MS, Some(6), |now| {
        let encoder = match now {
            1_020 => encoder(500, 500, now),
            1_040 => encoder(1_000, 1_000, now),
            1_060 => encoder(1_001, 1_001, now),
            _ => None,
        };
        let yaw_deg = if now >= 1_040 { 5.0 } else { 0.0 };
        (encoder, Some(sample(now, yaw_deg)))
    })?;

    expect_actions(
        &run,
        &[
            set_tracks(60, 60),
            wait(1_020),
            wait(1_040),
            set_tracks(61, 59),
            wait(1_060),
            set_tracks(61, 59),
        ],
    )
}

/// A small sustained offset stays inside the deadband and never commands a
/// differential.
fn distance_heading_deadband_small_offset() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let run = run_drive_sim_limited(params, START_MS, Some(22), |now| {
        let encoder = match now {
            1_020 => encoder(500, 500, now),
            now if now >= 1_040 => {
                let tick = (now - 1_040) / 20;
                let counts = 1_000 + u16::try_from(tick).unwrap_or(u16::MAX);
                encoder(counts, counts, now)
            }
            _ => None,
        };
        let yaw_deg = if now >= 1_040 { 0.15 } else { 0.0 };
        (encoder, Some(sample(now, yaw_deg)))
    })?;

    expect_track_commands(&run, &[(60, 60); 11])?;
    if run.last_two[1] != Some(set_tracks(60, 60)) {
        return Err("deadband commanded a differential");
    }
    Ok(())
}

/// After a large error builds the integral, a small error inside the deadband
/// gates the error inputs but holds the integral correction instead of zeroing
/// it.
fn distance_heading_deadband_hold() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let run = run_drive_sim_limited(params, START_MS, Some(222), |now| {
        let encoder = match now {
            1_020 => encoder(500, 500, now),
            now if now >= 1_040 => {
                let tick = (now - 1_040) / 20;
                let counts = 1_000 + u16::try_from(tick).unwrap_or(u16::MAX);
                encoder(counts, counts, now)
            }
            _ => None,
        };
        let tick = now.saturating_sub(1_040) / 20;
        let yaw_deg = if now < 1_040 {
            0.0
        } else if tick < 30 {
            5.0
        } else {
            0.05
        };
        (encoder, Some(sample(now, yaw_deg)))
    })?;

    if !run.track_commands.contains(&(68, 52)) {
        return Err("large error did not activate the correction");
    }
    if run.last_two[1] != Some(set_tracks(61, 59)) {
        return Err("small error did not hold the integral correction");
    }
    Ok(())
}

/// A sustained drivetrain bias converges to near-zero standing heading error
/// while the integral holds a non-zero steady left/right differential.
fn distance_heading_integral_bias() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let mut intent = Intent::new(params, START_MS);
    let start_observation = Observation {
        now_ms: START_MS,
        encoder: None,
        yaw: Some(sample(START_MS, 0.0)),
        body_motion: None,
    };
    let first = intent.step(&start_observation).action;
    if first != set_tracks(60, 60) {
        return Err("unexpected start action");
    }

    // Heading plant: +1°/s of drivetrain bias, countered by 0.25°/s per unit of
    // left/right differential. A P-only loop would hold a 1° standing error for
    // the 4-unit differential; the integral carries it at near-zero error.
    let mut error_deg = 0.0_f32;
    let mut peak_error_deg = 0.0_f32;
    let mut counts = 0_u16;
    let mut tracks = (60_i8, 60_i8);
    let mut last = first;
    for tick in 0..350_u32 {
        let now_ms = 1_020 + 20 * u64::from(tick);
        error_deg += 0.02 * (1.0 - 0.25 * f32::from(tracks.0 - tracks.1));
        if error_deg.abs() > peak_error_deg {
            peak_error_deg = error_deg.abs();
        }
        counts = counts.wrapping_add(1);
        let observation = Observation {
            now_ms,
            encoder: encoder(counts, counts, now_ms),
            yaw: Some(sample(now_ms, error_deg)),
            body_motion: None,
        };
        last = intent.step(&observation).action;
        if let IntentAction::SetTracks { left, right } = last {
            tracks = (left, right);
        }
    }

    if peak_error_deg <= 0.4 {
        return Err("bias did not drift the heading");
    }
    if error_deg.abs() >= 0.2 {
        return Err("standing heading error did not decay");
    }
    if last != set_tracks(62, 58) {
        return Err("non-zero steady correction missing");
    }
    Ok(())
}

/// The filtered yaw-rate damping opposes a returning heading error: the drive
/// holding +2° commands a larger differential than the one returning at
/// 0.1° per 20 ms sample at the same filter state.
fn distance_heading_damping() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let mut holding = Intent::new(params, START_MS);
    let mut returning = Intent::new(params, START_MS);
    let first_observation = Observation {
        now_ms: START_MS,
        encoder: None,
        yaw: Some(sample(START_MS, 0.0)),
        body_motion: None,
    };
    if holding.step(&first_observation).action != set_tracks(60, 60)
        || returning.step(&first_observation).action != set_tracks(60, 60)
    {
        return Err("unexpected start action");
    }
    let baseline = Observation {
        now_ms: 1_020,
        encoder: encoder(500, 500, 1_020),
        yaw: Some(sample(1_020, 0.0)),
        body_motion: None,
    };
    if holding.step(&baseline).action != wait(1_040) || returning.step(&baseline).action != wait(1_040) {
        return Err("unexpected baseline wait");
    }

    let mut holding_action = set_tracks(60, 60);
    let mut returning_action = set_tracks(60, 60);
    for tick in 0..=14_u32 {
        let now_ms = 1_040 + 20 * u64::from(tick);
        let counts = 1_000 + u16::try_from(tick).unwrap_or(u16::MAX);
        let holding_yaw = 2.0;
        let returning_yaw = if tick < 10 {
            2.0
        } else {
            2.0 - 0.1 * f32::from(u8::try_from(tick - 9).unwrap_or(u8::MAX))
        };
        holding_action = holding
            .step(&Observation {
                now_ms,
                encoder: encoder(counts, counts, now_ms),
                yaw: Some(sample(now_ms, holding_yaw)),
                body_motion: None,
            })
            .action;
        returning_action = returning
            .step(&Observation {
                now_ms,
                encoder: encoder(counts, counts, now_ms),
                yaw: Some(sample(now_ms, returning_yaw)),
                body_motion: None,
            })
            .action;
    }
    if holding_action != set_tracks(64, 56) {
        return Err("holding heading did not build the expected correction");
    }
    if returning_action != set_tracks(62, 58) {
        return Err("returning heading was not damped below the holding correction");
    }
    Ok(())
}

/// Resolved custom heading gains change the straight correction while the
/// default tuning keeps the compiled law.
fn distance_heading_custom_tuning() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let custom = DriveTuning {
        straight_imu_kp: 1.0,
        straight_imu_ki: 0.0,
        straight_imu_kd: 0.0,
        ..DriveTuning::DEFAULT
    };
    let mut default_intent = Intent::new(params, START_MS);
    let mut custom_intent = Intent::new_with_tuning(params, custom, START_MS);

    let start_observation = Observation {
        now_ms: START_MS,
        encoder: None,
        yaw: Some(sample(START_MS, 0.0)),
        body_motion: None,
    };
    if default_intent.step(&start_observation).action != set_tracks(60, 60)
        || custom_intent.step(&start_observation).action != set_tracks(60, 60)
    {
        return Err("unexpected start action");
    }

    let baseline = Observation {
        now_ms: START_MS + 20,
        encoder: encoder(500, 500, START_MS + 20),
        yaw: Some(sample(START_MS + 20, 0.0)),
        body_motion: None,
    };
    if default_intent.step(&baseline).action != wait(START_MS + 40)
        || custom_intent.step(&baseline).action != wait(START_MS + 40)
    {
        return Err("unexpected baseline wait");
    }

    let mut default_action = set_tracks(0, 0);
    let mut custom_action = set_tracks(0, 0);
    for tick in 0..30_u32 {
        let now_ms = START_MS + 40 + 20 * u64::from(tick);
        let counts = 1_000 + u16::try_from(tick).unwrap_or(u16::MAX);
        let observation = Observation {
            now_ms,
            encoder: encoder(counts, counts, now_ms),
            yaw: Some(sample(now_ms, 5.0)),
            body_motion: None,
        };
        default_action = default_intent.step(&observation).action;
        custom_action = custom_intent.step(&observation).action;
    }
    if default_action != set_tracks(68, 52) {
        return Err("default heading gains changed");
    }
    if custom_action != set_tracks(65, 55) {
        return Err("custom heading gains did not change the correction");
    }
    Ok(())
}

/// Duplicate yaw timestamps do not advance the filter, integrator or damping:
/// a changed yaw value with a stale timestamp leaves the saturated correction
/// in place.
fn distance_heading_duplicate_yaw() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let mut intent = Intent::new(params, START_MS);
    let start_observation = Observation {
        now_ms: START_MS,
        encoder: None,
        yaw: Some(sample(START_MS, 0.0)),
        body_motion: None,
    };
    if intent.step(&start_observation).action != set_tracks(60, 60) {
        return Err("unexpected start action");
    }

    let baseline = Observation {
        now_ms: 1_020,
        encoder: encoder(500, 500, 1_020),
        yaw: Some(sample(1_020, 0.0)),
        body_motion: None,
    };
    if intent.step(&baseline).action != wait(1_040) {
        return Err("unexpected baseline wait");
    }

    let mut last = set_tracks(60, 60);
    for tick in 0..30_u32 {
        let now_ms = 1_040 + 20 * u64::from(tick);
        let counts = 1_000 + u16::try_from(tick).unwrap_or(u16::MAX);
        let observation = Observation {
            now_ms,
            encoder: encoder(counts, counts, now_ms),
            yaw: Some(sample(now_ms, 5.0)),
            body_motion: None,
        };
        last = intent.step(&observation).action;
    }
    if last != set_tracks(68, 52) {
        return Err("sustained error did not reach the clamp");
    }
    for tick in 30..40_u32 {
        let now_ms = 1_040 + 20 * u64::from(tick);
        let counts = 1_000 + u16::try_from(tick).unwrap_or(u16::MAX);
        let observation = Observation {
            now_ms,
            encoder: encoder(counts, counts, now_ms),
            yaw: Some(sample(1_620, -5.0)),
            body_motion: None,
        };
        last = intent.step(&observation).action;
        if last != set_tracks(68, 52) {
            return Err("duplicate yaw sample changed the heading correction");
        }
    }
    Ok(())
}

/// Anti-windup stops the integrator accumulating behind the saturated clamp,
/// so reversing a large error releases the clamp promptly.
fn distance_heading_anti_windup() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let run = run_drive_sim_limited(params, START_MS, Some(242), |now| {
        let encoder = match now {
            1_020 => encoder(500, 500, now),
            now if now >= 1_040 => {
                let tick = (now - 1_040) / 20;
                let counts = 1_000 + u16::try_from(tick).unwrap_or(u16::MAX);
                encoder(counts, counts, now)
            }
            _ => None,
        };
        let yaw_deg = if now < 1_040 {
            0.0
        } else if now < 2_640 {
            5.0
        } else {
            -5.0
        };
        (encoder, Some(sample(now, yaw_deg)))
    })?;

    expect_prefix(
        &run,
        &[
            set_tracks(60, 60),
            wait(1_020),
            wait(1_040),
            set_tracks(61, 59),
            wait(1_060),
        ],
    )?;
    if run.last_two[1] != Some(set_tracks(52, 68)) {
        return Err("anti-windup did not release the clamp on reversal");
    }
    Ok(())
}

/// A late heading-reference capture resets the filter, integral and correction,
/// so the loop starts clean and only then responds at the rate limit.
fn distance_heading_integral_reset() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let run = run_drive_sim_limited(params, START_MS, Some(13), |now| {
        let encoder = match now {
            0..1_070 => None,
            1_070 => encoder(500, 500, now),
            _ => {
                let tick = (now - 1_090) / 20;
                let counts = 1_000 + u16::try_from(tick).unwrap_or(u16::MAX);
                encoder(counts, counts, now)
            }
        };
        let yaw = if now < 1_070 {
            None
        } else if now < 1_110 {
            Some(sample(now, 5.0))
        } else {
            Some(sample(now, 10.0))
        };
        (encoder, yaw)
    })?;

    expect_actions(
        &run,
        &[
            wait(1_010),
            wait(1_020),
            wait(1_030),
            wait(1_040),
            wait(1_050),
            set_tracks(60, 60),
            wait(1_070),
            wait(1_090),
            set_tracks(60, 60),
            wait(1_110),
            set_tracks(60, 60),
            wait(1_130),
            set_tracks(61, 59),
        ],
    )
}

/// The reverse drive keeps the integral correction sign: a +5° error builds a
/// positive correction on the negative base, −52 / −68 at the clamp.
fn distance_heading_reverse_sign() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_REVERSE, 60)?;
    let run = run_drive_sim_limited(params, START_MS, Some(162), |now| {
        let encoder = match now {
            1_020 => encoder(500, 500, now),
            now if now >= 1_040 => {
                let tick = (now - 1_040) / 20;
                let counts = 1_000 + u16::try_from(tick).unwrap_or(u16::MAX);
                encoder(counts, counts, now)
            }
            _ => None,
        };
        let yaw_deg = if now >= 1_040 { 5.0 } else { 0.0 };
        (encoder, Some(sample(now, yaw_deg)))
    })?;

    expect_prefix(&run, &[set_tracks(-60, -60), wait(1_020)])?;
    if run.last_two[1] != Some(set_tracks(-52, -68)) {
        return Err("reverse heading correction did not keep the sign");
    }
    Ok(())
}

/// Heading correction raises the outer track to hold the loaded Calibration
/// Floor at the approach base speed.
fn distance_heading_approach_floor() -> Result<(), &'static str> {
    let params = straight_with_floor(100.0, DRIVE_FORWARD, 50, 50)?;
    let run = run_drive_sim_limited(params, START_MS, Some(4), |now| {
        let encoder = match now {
            1_020 => encoder(500, 500, now),
            1_040 => encoder(1_000, 1_000, now),
            _ => None,
        };
        let yaw_deg = if now == 1_040 { 3.0 } else { 0.0 };
        (encoder, Some(sample(now, yaw_deg)))
    })?;

    // The first 40 ms tick gives a rate-limited 0.8 correction: 51 / 49, raised
    // by the 1-unit floor shortfall to 52 / 50.
    expect_actions(
        &run,
        &[set_tracks(50, 50), wait(1_020), wait(1_040), set_tracks(52, 50)],
    )
}

/// Heading correction on a sub-floor approach ramp holds the current 15 % ramp
/// command as its floor instead of lifting the drive back to base or floor.
fn distance_heading_sub_floor_approach() -> Result<(), &'static str> {
    let params = straight_with_floor(20.0, DRIVE_FORWARD, 40, 50)?;
    let run = run_drive_sim_limited(params, START_MS, Some(4), |now| {
        let encoder = match now {
            1_020 => encoder(0, 0, now),
            1_040 => encoder(162, 162, now),
            _ => None,
        };
        let yaw_deg = if now == 1_040 { 3.0 } else { 0.0 };
        (encoder, Some(sample(now, yaw_deg)))
    })?;

    // The first 40 ms tick gives a rate-limited 0.8 correction: 16 / 14,
    // raised by the 1-unit shortfall to the 15 % ramp speed to 17 / 15.
    expect_actions(
        &run,
        &[set_tracks(40, 40), wait(1_020), wait(1_040), set_tracks(17, 15)],
    )
}

/// Heading correction keeps the slower track at the Calibration Floor plus the
/// 5-point stall margin at a 30 % floor.
fn distance_heading_approach_floor_stall_margin() -> Result<(), &'static str> {
    let params = straight_with_floor(100.0, DRIVE_FORWARD, 35, 30)?;
    let run = run_drive_sim_limited(params, START_MS, Some(4), |now| {
        let encoder = match now {
            1_020 => encoder(500, 500, now),
            1_040 => encoder(1_000, 1_000, now),
            _ => None,
        };
        let yaw_deg = if now == 1_040 { 3.0 } else { 0.0 };
        (encoder, Some(sample(now, yaw_deg)))
    })?;

    // The first 40 ms tick gives a rate-limited 0.8 correction: 36 / 34, raised
    // by the 1-unit shortfall to the 35 % bound to 37 / 35.
    expect_actions(
        &run,
        &[set_tracks(35, 35), wait(1_020), wait(1_040), set_tracks(37, 35)],
    )
}

/// Without a yaw sample the drive waits its 50 ms bound then runs open loop.
fn distance_no_imu() -> Result<(), &'static str> {
    let params = straight(100.0, DRIVE_FORWARD, 60)?;
    let run = run_drive_sim_limited(params, START_MS, Some(9), |now| {
        let encoder = match now {
            1_070 => encoder(500, 500, now),
            1_090 => encoder(1_000, 1_000, now),
            _ => None,
        };
        (encoder, None)
    })?;

    expect_actions(
        &run,
        &[
            wait(1_010),
            wait(1_020),
            wait(1_030),
            wait(1_040),
            wait(1_050),
            set_tracks(60, 60),
            wait(1_070),
            wait(1_090),
            set_tracks(60, 60),
        ],
    )
}

/// One travel Correction Step ends on Predicted Rest and converges at Braked Rest.
fn distance_travel_correction_step() -> Result<(), &'static str> {
    let params = straight(2.08, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 10, 10),
        (1_370, 11, 11),
        (1_390, 12, 12),
        (1_410, 13, 13),
        (1_430, 14, 14),
        (1_450, 15, 15),
        (1_470, 16, 16),
        (1_490, 17, 17),
        (1_510, 18, 18),
        (1_530, 19, 19),
    ]);
    let mut body = body_table(&[(1_150, true), (1_200, false)]);
    let run = run_drive_sim_body(params, START_MS, |now| {
        (encoder(now), Some(sample(now, 0.0)), body(now))
    })?;

    expect_track_commands(&run, &[(60, 60), (15, 15), (15, 15), (15, 15), (55, 55)])?;
    if run.end_ms != 1_930 {
        return Err("unexpected correction-step end time");
    }
    expect_distance_completed(&run, (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 930)
}

/// A travel Correction Step reverses only after the rest genuinely overshoots.
fn distance_travel_reversal() -> Result<(), &'static str> {
    let params = straight(2.08, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 10, 10),
        (1_370, 12, 12),
        (1_390, 14, 14),
        (1_410, 16, 16),
        (1_460, 23, 23),
        (1_680, 24, 24),
    ]);
    let mut body = body_table(&[(1_150, true), (1_200, false), (1_460, true), (1_510, false)]);
    let run = run_drive_sim_body(params, START_MS, |now| {
        (encoder(now), Some(sample(now, 0.0)), body(now))
    })?;

    expect_track_commands(&run, &[(60, 60), (15, 15), (15, 15), (15, 15), (55, 55), (-55, -55)])?;
    if run.end_ms != 2_080 {
        return Err("unexpected reversal end time");
    }
    expect_distance_completed(&run, (0.1157, 0.1157), (22, 22), (0.1094, 0.1094), 1_080)
}

/// The bounded travel stall-retry ladder exhausts and fails deterministically.
fn distance_travel_stall_exhausted() -> Result<(), &'static str> {
    let params = straight(2.08, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 10, 10),
    ]);
    let mut body = body_table(&[(1_150, true), (1_200, false)]);
    let run = run_drive_sim_body(params, START_MS, |now| {
        (encoder(now), Some(sample(now, 0.0)), body(now))
    })?;

    expect_track_commands(
        &run,
        &[
            (60, 60),
            (15, 15),
            (15, 15),
            (15, 15),
            (55, 55),
            (65, 65),
            (75, 75),
            (80, 80),
        ],
    )?;
    if run.end_ms != 2_750 {
        return Err("unexpected stall-exhaustion end time");
    }
    expect_distance_failed(
        &run,
        DriveFault::CorrectionExhausted,
        (0.0526, 0.0526),
        (10, 10),
        (0.1094, 0.1094),
        1_750,
    )
}

/// Encoder silence with a moving body never confirms Braked Rest.
fn distance_travel_rest_timeout() -> Result<(), &'static str> {
    let params = straight(2.08, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ]);
    let mut body = body_table(&[(1_150, true)]);
    let run = run_drive_sim_body(params, START_MS, |now| {
        (encoder(now), Some(sample(now, 0.0)), body(now))
    })?;

    if run.end_ms != 1_600 {
        return Err("unexpected rest-timeout end time");
    }
    expect_distance_failed(
        &run,
        DriveFault::TravelTimeout,
        (0.0999, 0.0999),
        (19, 19),
        (0.1094, 0.1094),
        600,
    )
}

/// Straight rest heading clockwise: a +2° rest residual closes with one
/// clockwise Correction Step and completes at Braked Rest.
fn distance_straight_rest_heading_cw() -> Result<(), &'static str> {
    let params = straight(2.08, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ]);
    let mut body = body_table(&[(1_150, true), (1_200, false)]);
    let mut yaw = sampled_table(&[(1_000, 10.0), (1_150, 12.0), (1_570, 11.4), (1_600, 10.1)]);
    let run = run_drive_sim_body(params, START_MS, |now| (encoder(now), yaw(now), body(now)))?;

    expect_actions(
        &run,
        &[
            set_tracks(60, 60),
            wait(1_020),
            wait(1_040),
            set_tracks(15, 15),
            wait(1_060),
            set_tracks(15, 15),
            wait(1_080),
            set_tracks(15, 15),
            wait(1_100),
            IntentAction::BrakeAll,
            wait(1_150),
            wait(1_200),
            wait(1_250),
            wait(1_300),
            wait(1_350),
            wait(1_400),
            wait(1_450),
            wait(1_500),
            wait(1_550),
            correction_step(55, -55),
            wait(1_555),
            wait(1_560),
            wait(1_565),
            wait(1_570),
            IntentAction::BrakeAll,
            wait(1_620),
            wait(1_670),
            wait(1_720),
            wait(1_770),
            FINISHED,
        ],
    )?;
    if run.end_ms != 1_770 {
        return Err("unexpected rest heading end time");
    }
    expect_distance_completed(&run, (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 770)?;
    expect_distance_yaws(&run, 10.0, 10.1)
}

/// Straight rest heading tight tolerance: a +0.3° residual that the rotation
/// tolerance of 0.5° accepts still takes a Correction Step at the straight
/// landing's 0.2° tolerance and converges at 10.1°.
fn distance_straight_rest_heading_tight_tolerance() -> Result<(), &'static str> {
    let params = straight(2.08, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ]);
    let mut body = body_table(&[(1_150, true), (1_200, false)]);
    let mut yaw = sampled_table(&[(1_000, 10.0), (1_150, 10.3), (1_570, 10.15), (1_600, 10.1)]);
    let run = run_drive_sim_body(params, START_MS, |now| (encoder(now), yaw(now), body(now)))?;

    expect_actions(
        &run,
        &[
            set_tracks(60, 60),
            wait(1_020),
            wait(1_040),
            set_tracks(15, 15),
            wait(1_060),
            set_tracks(15, 15),
            wait(1_080),
            set_tracks(15, 15),
            wait(1_100),
            IntentAction::BrakeAll,
            wait(1_150),
            wait(1_200),
            wait(1_250),
            wait(1_300),
            wait(1_350),
            wait(1_400),
            wait(1_450),
            wait(1_500),
            wait(1_550),
            correction_step(55, -55),
            wait(1_555),
            wait(1_560),
            wait(1_565),
            wait(1_570),
            IntentAction::BrakeAll,
            wait(1_620),
            wait(1_670),
            wait(1_720),
            wait(1_770),
            FINISHED,
        ],
    )?;
    if run.end_ms != 1_770 {
        return Err("unexpected tight-tolerance end time");
    }
    expect_distance_completed(&run, (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 770)?;
    expect_distance_yaws(&run, 10.0, 10.1)
}

/// Straight rest heading counter-clockwise: the -2° residual mirrors the
/// clockwise worked example.
fn distance_straight_rest_heading_ccw() -> Result<(), &'static str> {
    let params = straight(2.08, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ]);
    let mut body = body_table(&[(1_150, true), (1_200, false)]);
    let mut yaw = sampled_table(&[(1_000, 10.0), (1_150, 8.0), (1_570, 8.6), (1_600, 9.9)]);
    let run = run_drive_sim_body(params, START_MS, |now| (encoder(now), yaw(now), body(now)))?;

    expect_track_commands(&run, &[(60, 60), (15, 15), (15, 15), (15, 15), (-55, 55)])?;
    if run.end_ms != 1_770 {
        return Err("unexpected rest heading end time");
    }
    expect_distance_completed(&run, (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 770)?;
    expect_distance_yaws(&run, 10.0, 9.9)
}

/// Straight rest heading across the ±180° seam: the 2° residual closes clockwise
/// from −179° toward the 179° reference.
fn distance_straight_rest_heading_wrap() -> Result<(), &'static str> {
    let params = straight(2.08, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ]);
    let mut body = body_table(&[(1_150, true), (1_200, false)]);
    let mut yaw = sampled_table(&[(1_000, 179.0), (1_150, -179.0), (1_570, 179.6), (1_600, 179.1)]);
    let run = run_drive_sim_body(params, START_MS, |now| (encoder(now), yaw(now), body(now)))?;

    expect_track_commands(&run, &[(60, 60), (15, 15), (15, 15), (15, 15), (55, -55)])?;
    if run.end_ms != 1_770 {
        return Err("unexpected rest heading end time");
    }
    expect_distance_completed(&run, (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 770)?;
    expect_distance_yaws(&run, 179.0, 179.1)
}

/// Straight rest heading carpet quantum: a +0.6° rest residual takes a 1° step
/// to a 0.4° overshoot, which completes inside the 0.5° fallback instead of
/// reversing into a limit cycle.
fn distance_straight_rest_heading_carpet_quantum() -> Result<(), &'static str> {
    let params = straight(2.08, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ]);
    let mut body = body_table(&[(1_150, true), (1_200, false)]);
    let mut yaw = sampled_table(&[(1_000, 10.0), (1_150, 10.6), (1_570, 9.6)]);
    let run = run_drive_sim_body(params, START_MS, |now| (encoder(now), yaw(now), body(now)))?;

    expect_actions(
        &run,
        &[
            set_tracks(60, 60),
            wait(1_020),
            wait(1_040),
            set_tracks(15, 15),
            wait(1_060),
            set_tracks(15, 15),
            wait(1_080),
            set_tracks(15, 15),
            wait(1_100),
            IntentAction::BrakeAll,
            wait(1_150),
            wait(1_200),
            wait(1_250),
            wait(1_300),
            wait(1_350),
            wait(1_400),
            wait(1_450),
            wait(1_500),
            wait(1_550),
            correction_step(55, -55),
            wait(1_555),
            wait(1_560),
            wait(1_565),
            wait(1_570),
            IntentAction::BrakeAll,
            wait(1_620),
            wait(1_670),
            wait(1_720),
            wait(1_770),
            FINISHED,
        ],
    )?;
    if run.end_ms != 1_770 {
        return Err("unexpected carpet-quantum end time");
    }
    expect_distance_completed(&run, (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 770)?;
    expect_distance_yaws(&run, 10.0, 9.6)
}

/// Straight rest heading early-stop guard: a 0.2° step leaving 0.4° short inside
/// the fallback is larger than half the step delta, so the landing takes a
/// second clockwise step instead of early-stopping or reversing.
fn distance_straight_rest_heading_early_stop_guard() -> Result<(), &'static str> {
    let params = straight(2.08, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ]);
    let mut body = body_table(&[(1_150, true), (1_200, false)]);
    let mut yaw = sampled_table(&[(1_000, 10.0), (1_150, 10.6), (1_570, 10.4), (1_790, 9.9)]);
    let run = run_drive_sim_body(params, START_MS, |now| (encoder(now), yaw(now), body(now)))?;

    expect_track_commands(&run, &[(60, 60), (15, 15), (15, 15), (15, 15), (55, -55), (55, -55)])?;
    if run.end_ms != 1_990 {
        return Err("unexpected early-stop-guard end time");
    }
    expect_distance_completed(&run, (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 990)?;
    expect_distance_yaws(&run, 10.0, 9.9)
}

/// Straight rest heading fine prediction: the 20 ms fine yaw-rate filter
/// predicts rest past the target on the 1 590 sample and brakes there, instead
/// of lagging to the 1 610 overshoot sample.
fn distance_straight_rest_heading_fine_prediction() -> Result<(), &'static str> {
    let params = straight(2.08, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ]);
    let mut body = body_table(&[(1_150, true), (1_200, false)]);
    let mut yaw = sampled_table(&[
        (1_000, 10.0),
        (1_150, 10.6),
        (1_570, 10.55),
        (1_590, 10.39),
        (1_610, 10.0),
    ]);
    let run = run_drive_sim_body(params, START_MS, |now| (encoder(now), yaw(now), body(now)))?;

    expect_prefix(
        &run,
        &[
            set_tracks(60, 60),
            wait(1_020),
            wait(1_040),
            set_tracks(15, 15),
            wait(1_060),
            set_tracks(15, 15),
            wait(1_080),
            set_tracks(15, 15),
            wait(1_100),
            IntentAction::BrakeAll,
            wait(1_150),
            wait(1_200),
            wait(1_250),
            wait(1_300),
            wait(1_350),
            wait(1_400),
            wait(1_450),
            wait(1_500),
            wait(1_550),
            correction_step(55, -55),
            wait(1_555),
            wait(1_560),
            wait(1_565),
            wait(1_570),
            wait(1_575),
            wait(1_580),
            wait(1_585),
            wait(1_590),
            IntentAction::BrakeAll,
        ],
    )?;
    if run.end_ms != 1_790 {
        return Err("unexpected fine-prediction end time");
    }
    expect_track_commands(&run, &[(60, 60), (15, 15), (15, 15), (15, 15), (55, -55)])?;
    expect_distance_completed(&run, (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 790)?;
    expect_distance_yaws(&run, 10.0, 10.0)
}

/// Straight rest heading beyond the fallback: 1.2° alternating steps rest 0.6°
/// from the target every time, so the fallback never applies and the fifteenth
/// rest exhausts the correction with `CorrectionExhausted`.
fn distance_straight_rest_heading_beyond_fallback_exhausted() -> Result<(), &'static str> {
    let params = straight(2.08, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ]);
    let mut body = body_table(&[(1_150, true), (1_200, false)]);
    let mut yaw_table: Vec<(u64, f32), 32> = Vec::new();
    yaw_table
        .extend_from_slice(&[(1_000, 10.0), (1_150, 10.6)])
        .map_err(|_| "yaw table overflow")?;
    for index in 0..15_u64 {
        let yaw_deg = if index % 2 == 0 { 9.4 } else { 10.6 };
        yaw_table
            .push((1_570 + 220 * index, yaw_deg))
            .map_err(|_| "yaw table overflow")?;
    }
    let mut yaw = sampled_table(&yaw_table);
    let run = run_drive_sim_body(params, START_MS, |now| (encoder(now), yaw(now), body(now)))?;

    let mut expected = [(0_i8, 0_i8); 19];
    expected[0] = (60, 60);
    expected[1] = (15, 15);
    expected[2] = (15, 15);
    expected[3] = (15, 15);
    for (index, track_command) in expected[4..].iter_mut().enumerate() {
        *track_command = if index % 2 == 0 { (55, -55) } else { (-55, 55) };
    }
    expect_track_commands(&run, &expected)?;
    if run.end_ms != 4_850 {
        return Err("unexpected beyond-fallback exhaustion end time");
    }
    expect_distance_failed(
        &run,
        DriveFault::CorrectionExhausted,
        (0.0999, 0.0999),
        (19, 19),
        (0.1094, 0.1094),
        3_850,
    )?;
    expect_distance_failed_yaws(&run, 10.0, 9.4)
}

/// Straight rest heading exhaustion: no heading step breaks away and the bounded
/// stall-retry ladder fails with `CorrectionExhausted`.
fn distance_straight_rest_heading_exhausted() -> Result<(), &'static str> {
    let params = straight(2.08, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ]);
    let mut body = body_table(&[(1_150, true), (1_200, false)]);
    let mut yaw = sampled_table(&[(1_000, 10.0), (1_150, 20.0)]);
    let run = run_drive_sim_body(params, START_MS, |now| (encoder(now), yaw(now), body(now)))?;

    expect_track_commands(
        &run,
        &[
            (60, 60),
            (15, 15),
            (15, 15),
            (15, 15),
            (55, -55),
            (65, -65),
            (75, -75),
            (80, -80),
        ],
    )?;
    if run.end_ms != 2_950 {
        return Err("unexpected rest heading exhaustion end time");
    }
    expect_distance_failed(
        &run,
        DriveFault::CorrectionExhausted,
        (0.0999, 0.0999),
        (19, 19),
        (0.1094, 0.1094),
        1_950,
    )?;
    expect_distance_failed_yaws(&run, 10.0, 20.0)
}

/// Straight rest heading rest timeout: with no yaw samples after travel
/// completion the initial Braked Rest window never confirms.
fn distance_straight_rest_heading_rest_timeout() -> Result<(), &'static str> {
    let params = straight(2.08, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ]);
    let mut body = body_table(&[(1_150, true), (1_200, false)]);
    let run = run_drive_sim_body(params, START_MS, |now| {
        let yaw = if now <= 1_350 { Some(sample(now, 0.0)) } else { None };
        (encoder(now), yaw, body(now))
    })?;

    expect_track_commands(&run, &[(60, 60), (15, 15), (15, 15), (15, 15)])?;
    if run.end_ms != 1_850 {
        return Err("unexpected rest heading rest-timeout end time");
    }
    expect_distance_failed(
        &run,
        DriveFault::CorrectionTimeout,
        (0.0999, 0.0999),
        (19, 19),
        (0.1094, 0.1094),
        850,
    )?;
    expect_distance_failed_yaws(&run, 0.0, 0.0)
}

/// Straight rest heading deadline: past the heading landing's 8 000 ms deadline
/// the drive fails with `HeadingTimeout` rather than a rotation timeout.
fn distance_straight_rest_heading_deadline() -> Result<(), &'static str> {
    let params = straight(2.08, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[
        (1_020, 0, 0),
        (1_040, 2, 2),
        (1_060, 4, 4),
        (1_080, 6, 6),
        (1_100, 8, 8),
        (1_150, 19, 19),
    ]);
    let mut body = body_table(&[(1_150, true), (1_200, false)]);
    let mut intent = Intent::new(params, START_MS);
    let mut now_ms = START_MS;
    loop {
        let observation = Observation {
            now_ms,
            encoder: encoder(now_ms),
            yaw: Some(sample(now_ms, 0.0)),
            body_motion: body(now_ms),
        };
        match intent.step(&observation).action {
            IntentAction::WaitUntil { deadline_ms } => {
                now_ms = deadline_ms;
                if now_ms == 1_400 {
                    break;
                }
            }
            IntentAction::SetTracks { .. } | IntentAction::BrakeAll => {}
            _ => return Err("unexpected action before the heading landing"),
        }
        if now_ms > 1_400 {
            return Err("travel landing never completed");
        }
    }

    let observation = Observation {
        now_ms: 9_351,
        encoder: None,
        yaw: Some(sample(9_351, 0.0)),
        body_motion: None,
    };
    if intent.step(&observation).action != FINISHED {
        return Err("expected Finished after the heading deadline");
    }
    match intent.outcome() {
        Some(DriveOutcome::Failed {
            fault: DriveFault::HeadingTimeout,
            telemetry,
        }) => {
            if DriveFault::HeadingTimeout.label() != "HeadingTimeout" {
                return Err("unexpected heading timeout label");
            }
            expect_distance_telemetry(&telemetry, (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 8_351)?;
            match telemetry {
                CompletionTelemetry::DriveDistance {
                    reference_yaw_deg,
                    final_yaw_deg,
                    ..
                } if matches!(
                    (reference_yaw_deg, final_yaw_deg),
                    (Some(reference), Some(final_yaw))
                        if close(reference, 0.0) && close(final_yaw, 0.0)
                ) =>
                {
                    Ok(())
                }
                _ => Err("unexpected yaw telemetry"),
            }
        }
        _ => Err("expected HeadingTimeout failure"),
    }
}

/// A straight drive with no yaw sample completes at Braked Rest without a
/// heading landing.
fn distance_straight_no_yaw_landing() -> Result<(), &'static str> {
    let params = straight(2.08, DRIVE_FORWARD, 60)?;
    let mut encoder = encoder_table(&[
        (1_070, 0, 0),
        (1_090, 2, 2),
        (1_110, 4, 4),
        (1_130, 6, 6),
        (1_150, 8, 8),
        (1_200, 19, 19),
    ]);
    let mut body = body_table(&[(1_200, true), (1_250, false)]);
    let run = run_drive_sim_body(params, START_MS, |now| (encoder(now), None, body(now)))?;

    expect_actions(
        &run,
        &[
            wait(1_010),
            wait(1_020),
            wait(1_030),
            wait(1_040),
            wait(1_050),
            set_tracks(60, 60),
            wait(1_070),
            wait(1_090),
            set_tracks(15, 15),
            wait(1_110),
            set_tracks(15, 15),
            wait(1_130),
            set_tracks(15, 15),
            wait(1_150),
            IntentAction::BrakeAll,
            wait(1_200),
            wait(1_250),
            wait(1_300),
            wait(1_350),
            wait(1_400),
            FINISHED,
        ],
    )?;
    if run.end_ms != 1_400 {
        return Err("unexpected no-yaw landing end time");
    }
    expect_distance_completed(&run, (0.0999, 0.0999), (19, 19), (0.1094, 0.1094), 400)?;
    expect_distance_no_yaws(&run)
}

// ── Continuous scenarios ──────────────────────────────────────────────────────

/// A continuous drive holds its speed and never ramps or completes.
fn continuous_hold() -> Result<(), &'static str> {
    let run = run_drive_sim_limited(continuous(60), START_MS, Some(8), |now| {
        let encoder = match now {
            1_020 => encoder(500, 500, now),
            1_040 => encoder(1_500, 1_500, now),
            1_060 => encoder(2_500, 2_500, now),
            1_080 => encoder(3_500, 3_500, now),
            _ => None,
        };
        (encoder, Some(sample(now, 0.0)))
    })?;

    expect_prefix(
        &run,
        &[
            set_tracks(60, 60),
            wait(1_020),
            wait(1_040),
            set_tracks(60, 60),
            wait(1_060),
            set_tracks(60, 60),
            wait(1_080),
            set_tracks(60, 60),
        ],
    )?;
    expect_track_commands(&run, &[(60, 60), (60, 60), (60, 60), (60, 60)]).and_then(|()| {
        if run.outcome.is_none() {
            Ok(())
        } else {
            Err("continuous drive completed")
        }
    })
}

/// A continuous drive fails on a stall without telemetry.
fn continuous_stall() -> Result<(), &'static str> {
    let run = run_drive_sim(continuous(60), START_MS, |now| {
        let encoder = match now {
            1_020 => encoder(100, 100, now),
            _ if now >= 1_040 => encoder(100, 100, now),
            _ => None,
        };
        (encoder, Some(sample(now, 0.0)))
    })?;

    expect_failed_without_telemetry(&run, DriveFault::Stall)
}

/// A continuous drive fails on an encoder timeout without telemetry.
fn continuous_encoder_timeout() -> Result<(), &'static str> {
    let run = run_drive_sim(continuous(60), START_MS, |now| {
        let encoder = match now {
            1_020 => encoder(100, 100, now),
            1_040 => encoder(200, 200, now),
            _ if now >= 1_060 => encoder(200, 200, 1_040),
            _ => None,
        };
        (encoder, Some(sample(now, 0.0)))
    })?;

    expect_failed_without_telemetry(&run, DriveFault::EncoderTimeout)
}

/// A continuous drive accepts a single zero-delta sample as progress.
fn continuous_single_zero_progress() -> Result<(), &'static str> {
    let run = run_drive_sim_limited(continuous(60), START_MS, Some(8), |now| {
        let encoder = match now {
            1_020 => encoder(100, 100, now),
            1_040 => encoder(200, 200, now),
            1_060 => encoder(200, 300, now),
            1_080 => encoder(300, 300, now),
            _ => None,
        };
        (encoder, Some(sample(now, 0.0)))
    })?;

    expect_actions(
        &run,
        &[
            set_tracks(60, 60),
            wait(1_020),
            wait(1_040),
            set_tracks(60, 60),
            wait(1_060),
            set_tracks(60, 60),
            wait(1_080),
            set_tracks(60, 60),
        ],
    )
}

/// A continuous drive fails on a sustained one-track-still anomaly without
/// telemetry.
fn continuous_anomaly() -> Result<(), &'static str> {
    let run = run_drive_sim(continuous(60), START_MS, |now| {
        let encoder = match now {
            1_020 => encoder(100, 100, now),
            1_040 => encoder(200, 200, now),
            _ if now >= 1_060 => {
                let steps = (now - 1_060) / 20 + 1;
                let right = 200 + 10 * u16::try_from(steps).unwrap_or(u16::MAX);
                encoder(200, right, now)
            }
            _ => None,
        };
        (encoder, Some(sample(now, 0.0)))
    })?;

    expect_failed_without_telemetry(&run, DriveFault::EncoderAnomaly)
}

// ── Brake, coast and idle scenarios ──────────────────────────────────────────

/// Brake emits `BrakeAll` and settles after three consecutive zero deltas.
fn brake_settle() -> Result<(), &'static str> {
    let run = run_drive_sim(brake(), START_MS, |now| {
        let encoder = match now {
            1_100 | 1_200 | 1_300 | 1_400 => encoder(100, 100, now),
            _ => None,
        };
        (encoder, None)
    })?;

    expect_actions(
        &run,
        &[
            IntentAction::BrakeAll,
            wait(1_100),
            wait(1_200),
            wait(1_300),
            wait(1_400),
            FINISHED,
        ],
    )?;
    expect_completed_without_telemetry(&run)
}

/// Coast resets the zero-delta count on motion before settling.
fn coast_non_zero_reset() -> Result<(), &'static str> {
    let run = run_drive_sim(coast(), START_MS, |now| {
        let encoder = match now {
            1_100 => encoder(100, 100, now),
            1_200 | 1_300 | 1_400 | 1_500 => encoder(110, 90, now),
            _ => None,
        };
        (encoder, None)
    })?;

    expect_actions(
        &run,
        &[
            IntentAction::CoastAll,
            wait(1_100),
            wait(1_200),
            wait(1_300),
            wait(1_400),
            wait(1_500),
            FINISHED,
        ],
    )?;
    expect_completed_without_telemetry(&run)
}

/// A wrapped counter delta is treated as motion, then equal counts settle.
fn brake_wrap() -> Result<(), &'static str> {
    let run = run_drive_sim(brake(), START_MS, |now| {
        let encoder = match now {
            1_100 => encoder(65_500, 65_500, now),
            1_200 | 1_300 | 1_400 | 1_500 => encoder(100, 100, now),
            _ => None,
        };
        (encoder, None)
    })?;

    expect_actions(
        &run,
        &[
            IntentAction::BrakeAll,
            wait(1_100),
            wait(1_200),
            wait(1_300),
            wait(1_400),
            wait(1_500),
            FINISHED,
        ],
    )?;
    expect_completed_without_telemetry(&run)
}

/// No encoder sample ever arrives: the settle times out with the exact label.
fn brake_timeout() -> Result<(), &'static str> {
    let run = run_drive_sim(brake(), START_MS, |_now| (None, None))?;

    expect_actions(
        &run,
        &[
            IntentAction::BrakeAll,
            wait(1_100),
            wait(1_200),
            wait(1_300),
            wait(1_400),
            wait(1_500),
            wait(1_600),
            wait(1_700),
            wait(1_800),
            wait(1_900),
            wait(2_000),
            wait(2_100),
            wait(2_200),
            wait(2_300),
            wait(2_400),
            wait(2_500),
            wait(2_600),
            wait(2_700),
            wait(2_800),
            wait(2_900),
            wait(3_000),
            FINISHED,
        ],
    )?;
    expect_failed_without_telemetry(&run, DriveFault::SettleTimeout)?;
    if DriveFault::SettleTimeout.label() != "encoder settle timeout" {
        return Err("unexpected settle fault label");
    }
    Ok(())
}

/// Zero-duration idle coasts and finishes on the next step.
fn idle_zero() -> Result<(), &'static str> {
    let run = run_drive_sim(idle(0), START_MS, |_now| (None, None))?;

    expect_actions(&run, &[IntentAction::CoastAll, FINISHED])?;
    expect_completed_without_telemetry(&run)
}

/// A non-zero idle coasts, waits its absolute deadline, then finishes.
fn idle_duration() -> Result<(), &'static str> {
    let run = run_drive_sim(idle(500), START_MS, |_now| (None, None))?;

    expect_actions(&run, &[IntentAction::CoastAll, wait(1_500), FINISHED])?;
    expect_completed_without_telemetry(&run)
}
