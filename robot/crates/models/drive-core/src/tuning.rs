//! Compiled defaults for the drive control law's tuning constants.
//!
//! This module is the single visible home for the drive's capture- and
//! bench-tuned constants, grouped by subsystem. Every value here is a compiled
//! default of the `drive-core` control law: the behavior is unchanged from the
//! values the owning modules used before they were grouped, and each constant
//! carries its units and tuning provenance (bench, capture or provisional).
//!
//! The module is the intended seam for a future per-robot stored or learned
//! tuning record: a calibration or learning layer can replace these defaults
//! with robot-specific values without changing the control law or scattering
//! the constants across modules. No flash or runtime configuration plumbing is
//! added yet; the control law still reads these compiled defaults directly
//! (ADR-0074 keeps every floor-dependent value explicit so a calibration can
//! be added later only on evidence).
//!
//! True physics and hardware-geometry constants do not belong here: standard
//! gravity stays with the logged-only accelerometer displacement in the Travel
//! Landing module, and track width and sprocket circumference live in
//! `drive-geometry`. Structural loop timings that are not floor-tuned (the
//! distance control interval and its heading-reference wait/poll) stay with the
//! distance controller.

// ── Shared speed clamp ───────────────────────────────────────────────────────

/// Maximum speed clamp for distance driving and the Travel Landing (0-100 %).
///
/// Provenance: structural ceiling, not floor-tuned. Shared by the distance
/// controller and the Travel Landing so their approach ramps clamp alike.
pub const MAX_SPEED: u8 = 100;

// ── Travel Landing ───────────────────────────────────────────────────────────

/// Distance drive ramp-down begins when remaining revolutions drop below this
/// value (sprocket revolutions, about 14.3 cm at the nominal sprocket
/// circumference).
///
/// Provenance: capture-tuned from the straight untethered captures. The
/// original 0.25 rev window handed off while still at 43-69 % commanded speed;
/// 0.75 rev gives the approach room to reach [`APPROACH_END_SPEED`] before the
/// Undershoot Handoff.
pub const RAMP_DOWN_START_REVS: f32 = 0.75;

/// Low rolling speed held at the end of the approach ramp (0-100 %).
///
/// Provenance: capture-tuned from the straight untethered captures. The
/// drivetrain is already rolling, so the breakaway floor does not set this
/// speed; it is low enough to shrink the stop distance and its
/// surface-dependent spread.
pub const APPROACH_END_SPEED: u8 = 15;

/// Margin by which the Undershoot Handoff leaves the robot short of the target
/// (sprocket revolutions).
///
/// Provenance: capture-tuned from the straight untethered captures.
pub const HANDOFF_MARGIN_REVS: f32 = 0.03;

/// Straight progress tolerance (sprocket revolutions, about 0.19 cm).
///
/// Provenance: capture-tuned; the straight drive's own tuned landing tolerance.
pub const STRAIGHT_PROGRESS_TOLERANCE_REVS: f32 = 0.01;

/// Overall time bound of a Travel Landing from its handoff brake (ms).
///
/// Provenance: provisional; bounds the braked rests and Correction Steps
/// together.
pub const LANDING_TIMEOUT_MS: u64 = 8_000;

/// Smallest predicted step delta used to observe a travel Step Response
/// (sprocket revolutions).
///
/// Provenance: provisional; ignores a step whose predicted delta is too small
/// to divide a meaningful Step Response out of.
pub const MIN_PREDICTED_STEP_DELTA_REVS: f32 = 0.000_5;

/// Minimum filtered travel-rate magnitude that counts as motion onset
/// (sprocket revolutions per millisecond).
///
/// Provenance: provisional; about 3.8 cm/s at the nominal sprocket
/// circumference, well above quantisation noise and below the slowest rolling
/// correction step.
pub const MOTION_ONSET_RATE_REVS_PER_MS: f32 = 0.000_2;

/// Encoder travel through a stop that counts as movement (sprocket
/// revolutions).
///
/// Provenance: provisional; compares the encoder stop delta with the IMU body
/// motion for the slip flag.
pub const STOP_ENCODER_MOVEMENT_REVS: f32 = 0.001;

/// Longest body-motion sample gap used to integrate displacement (ms).
///
/// Provenance: provisional; bounds the logged-only accelerometer displacement
/// integration so a dropped sample does not add a stale interval.
pub const MAX_IMU_INTEGRATION_GAP_MS: u64 = 200;

// ── Straight target-drive heading ────────────────────────────────────────────

/// Proportional gain for IMU heading correction on straight drives
/// (speed units per degree).
///
/// Provenance: provisional; the straight target-drive proportional gain kept
/// from the pre-quieted law.
pub const STRAIGHT_IMU_KP: f32 = 2.0;

/// Integral gain for the quieted straight target-drive heading correction, in
/// speed units per degree-second.
///
/// Provenance: capture-tuned from the straight untethered captures. The
/// hardwood capture showed a sustained ~1° standing heading error holding a
/// ~4-5 % left/right differential (about 3-4 speed units at speed 80) needed to
/// counter a real drivetrain/traction asymmetry; a proportional-only loop
/// cannot null that offset. The first PI capture (`KI = 2`) still oscillated
/// with the 250 ms error filter and rate limit, so the integral gain is halved
/// to lengthen the integral time constant to `KP / KI = 2 s`: a sustained 1°
/// initial offset builds about 1 speed unit per second (about 4 units in 4 s)
/// while the proportional term decays, damping the oscillation while still
/// settling the standing error inside the 0.2°/0.1° deadband and holding the
/// differential for the rest of the ~7 s 150 cm leg.
pub const STRAIGHT_IMU_KI: f32 = 1.0;

/// Derivative gain for the damped straight target-drive heading correction, in
/// speed units per degree-second.
///
/// Provenance: capture-tuned from the straight untethered captures. The
/// underdamped PI oscillation had about ±0.6° heading error with a ~1.5-2 s
/// period (yaw rates up to ~4-5 °/s) and a ±3 % differential command. The
/// derivative acts on the existing filtered yaw-rate estimator
/// (`heading_estimator`, degrees per millisecond, whose sign is the heading
/// error's rate of change) and opposes it: a 1 °/s heading rate subtracts 0.5
/// speed units from the correction, so a 3 °/s oscillation is damped by about
/// 1.5 speed units while staying well inside the ±8 correction clamp. The term
/// is gated by the same heading deadband as the proportional and integral
/// inputs, so yaw-rate noise at rest or a short yaw burst cannot command
/// differential chatter.
pub const STRAIGHT_IMU_KD: f32 = 0.5;

/// Maximum absolute heading correction (speed units) before scaling.
///
/// Provenance: provisional.
pub const STRAIGHT_IMU_MAX_CORRECTION: f32 = 8.0;

/// Correction clamp scales with current ramp speed:
/// `min(MAX, speed * SCALE)` (speed units per % speed).
///
/// Provenance: provisional.
pub const STRAIGHT_IMU_CORRECTION_SCALE: f32 = 0.15;

/// Time constant of the one-pole low-pass on the straight target drive's
/// in-flight heading error (ms).
///
/// Provenance: capture-tuned from the straight untethered captures. The DMP
/// yaw arrives at about 112.5 Hz with ±0.1-0.16° sample steps and up to about
/// 0.6° per 100 ms, so the proportional law acting on a raw sample commands a
/// dithering left/right differential. A 250 ms low-pass smooths the noise
/// before the law sees it while still converging on a sustained heading error
/// within a few hundred milliseconds.
pub const STRAIGHT_IMU_HEADING_FILTER_TAU_MS: f32 = 250.0;

/// Maximum change in the commanded straight heading correction per 100 ms
/// (speed units).
///
/// Provenance: capture-tuned. The rate limiter bounds how fast a filtered error
/// can change the left/right differential, so a noise spike that survives the
/// low-pass cannot command an instant step.
pub const STRAIGHT_IMU_CORRECTION_RATE_PER_100MS: f32 = 2.0;

/// Straight heading-error deadband entry threshold (degrees).
///
/// Provenance: capture-tuned. Below this filtered error the error input to the
/// proportional term and the integrator is held off (while the integral's held
/// correction still applies); a resting error at the threshold offsets a 150 cm
/// straight by `150 cm × sin(0.2°) ≈ 0.52 cm`, inside the < 1 cm cross-track
/// budget.
pub const STRAIGHT_IMU_DEADBAND_ENTER_DEG: f32 = 0.2;

/// Straight heading-error deadband exit threshold (degrees).
///
/// Provenance: capture-tuned hysteresis partner of
/// [`STRAIGHT_IMU_DEADBAND_ENTER_DEG`]. Once correcting, the loop keeps feeding
/// the error to P and the integrator until the filtered error falls below this
/// (while a held integral correction still applies), so a corrected drive rests
/// within `150 cm × sin(0.1°) ≈ 0.26 cm` of its heading reference.
pub const STRAIGHT_IMU_DEADBAND_EXIT_DEG: f32 = 0.1;

/// Convergence tolerance of the straight rest heading landing (degrees).
///
/// Provenance: capture-tuned. The shared Fine Correction default of 0.5° let a
/// forward leg rest at +0.407° and hand the reverse leg a reference rotated by
/// that angle (about 1 cm of cross-track over 150 cm). A 0.2° tolerance bounds
/// the leg-to-leg reference rotation to `150 cm × sin(0.2°) ≈ 0.52 cm`, inside
/// the < 1 cm cross-track budget, while remaining achievable with the shared
/// Correction Step controller's small in-place steps.
pub const STRAIGHT_HEADING_TOLERANCE_DEG: f32 = 0.2;

/// Bounded fallback tolerance of the straight rest heading landing (degrees).
///
/// Provenance: provisional, from the carpet rest-heading capture and the
/// original straight heading specification. On carpet the shared Correction
/// Step at its 45 % effort floor lands a physical quantum of about 1° of yaw,
/// larger than the 0.2° target, so the landing completes at a resting error
/// within this fallback when another step would only worsen the error or at the
/// iteration bound. It matches the rotation tolerance and the original straight
/// tolerance: the worst-case leg reference rotation is
/// `150 cm × sin(0.5°) ≈ 1.3 cm` of cross-track, accepted only when the step
/// quantum prevents a finer landing; the target stays 0.2° (typical error
/// expected ≤0.3°).
///
/// This constant matches the rotation tolerance and the original straight
/// tolerance: the worst-case leg reference rotation is
/// `150 cm × sin(0.5°) ≈ 1.3 cm` of cross-track, accepted only when the step
/// quantum prevents a finer landing; the target stays 0.2° (typical error
/// expected ≤0.3°).
pub const STRAIGHT_HEADING_FALLBACK_TOLERANCE_DEG: f32 = 0.5;

/// Overall time bound of the straight rest heading landing from its handoff
/// (ms).
///
/// Provenance: provisional; bounds the braked rest checks and heading
/// Correction Steps together, matching the Travel Landing's own bound.
pub const HEADING_LANDING_TIMEOUT_MS: u64 = 8_000;

// ── Inherited curve arc correction ───────────────────────────────────────────

/// Curve-arc completion tolerance for distance driving (sprocket revolutions).
///
/// Provenance: provisional; inherited curve-arc tolerance used by the current
/// `CurveArc` path.
pub const TOLERANCE_REVS: f32 = 0.01;

/// Curve yaw correction proportional gain (ratio per radian).
///
/// Provenance: provisional; inherited curve-arc correction gain.
pub const CURVE_YAW_KP: f32 = 0.5;

/// Maximum absolute curve yaw correction applied to the speed ratio (ratio).
///
/// Provenance: provisional; inherited curve-arc correction clamp.
pub const CURVE_YAW_MAX_CORRECTION: f32 = 0.25;

// ── Encoder anomaly / detection ──────────────────────────────────────────────

/// Sustained one-track-still window for the Encoder Anomaly (ms).
///
/// Provenance: capture-tuned from the low-speed approach captures. At a slow
/// rolling speed a single zero delta on one track is normal encoder
/// quantisation, so only a track held still for this sample-timestamp window
/// while the other moves is a genuine anomaly.
pub const ENCODER_ANOMALY_WINDOW_MS: u64 = 200;

/// Startup grace for the single-track-zero Encoder Anomaly (ms).
///
/// Provenance: provisional; derived from the Start Ramp and breakaway timing.
/// The worst 100 % Start Ramp is 250 ms at a rail at or below the 6 V target;
/// 500 ms is about twice that plus breakaway margin, and one third of the
/// 1500 ms stall timeout.
pub const STARTUP_GRACE_MS: u64 = 500;

/// Stall timeout during distance driving (ms).
///
/// Provenance: provisional fault-detection bound.
pub const STALL_TIMEOUT_MS: u64 = 1500;

/// Encoder timeout during distance driving and the Travel Landing (ms).
///
/// Provenance: provisional fault-detection bound, shared by the distance
/// controller and the Travel Landing so both fail an encoder-loss drive on the
/// same deadline.
pub const ENCODER_TIMEOUT_MS: u64 = 300;

// ── Body motion ──────────────────────────────────────────────────────────────

/// Longest age of a body-motion sample still treated as current (ms).
///
/// Provenance: provisional; matches the IMU task's stale-reading window.
pub const BODY_MOTION_STALE_MS: u64 = 500;

/// Largest gravity-referenced accelerometer residual that still reads as still
/// (g).
///
/// Provenance: provisional; set from the floor captures, not guessed in
/// advance.
pub const STILL_ACCEL_RESIDUAL_G: f32 = 0.05;

/// Largest raw gyro rate that still reads as quiet (degrees per second).
///
/// Provenance: provisional; set from the floor captures, not guessed in
/// advance.
pub const STILL_GYRO_DPS: f32 = 3.0;

// ── Fine Correction (shared) ─────────────────────────────────────────────────

/// Maximum Correction Steps after the initial rest (steps).
///
/// Provenance: provisional iteration bound.
pub const MAX_ITERATIONS: u8 = 15;

/// Fraction of the last measured Correction Step rest delta below which
/// another full step would likely worsen the resting error (dimensionless).
///
/// Provenance: capture-diagnosed from the carpet rest heading landing. The
/// 45 % effort floor lands about 0.9-1.25° per step while the straight target
/// is 0.2°; when the remaining error is no larger than half the last rest delta
/// the next full step would cross the target by a comparable amount, so a
/// landing with a fallback tolerance completes at the resting yaw instead of
/// reversing into a limit cycle.
pub const FINE_EARLY_STOP_STEP_FRACTION: f32 = 0.5;

/// Maximum time to wait for the braked robot to rest at each stop (ms).
///
/// Provenance: provisional.
pub const REST_TIMEOUT_MS: u64 = 500;

/// Poll interval for fresh yaw samples while waiting for Braked Rest (ms).
///
/// Provenance: provisional.
pub const REST_POLL_MS: u64 = 50;

/// Maximum yaw movement allowed across the rest window (degrees).
///
/// Provenance: provisional.
pub const REST_DELTA_DEG: f32 = 0.2;

/// Time the yaw must stay inside [`REST_DELTA_DEG`] to confirm rest (ms).
///
/// Provenance: provisional.
pub const REST_WINDOW_MS: u64 = 150;

/// Breakaway effort for a new Correction Step (0-100 %).
///
/// Provenance: bench-tuned from the assembled robot's breakaway and carpet
/// rolling measurements. The assembled robot needs at least 50 % to break away
/// reliably; 55 % sits just above that band and coincides with the measured
/// carpet rolling threshold, keeping minimum Correction Steps small. The step
/// starts here and escalates only when a retry fails to break away.
pub const STEP_SPEED_START: u8 = 55;

/// Lowest Correction Step effort after a skidding Step Response (0-100 %).
///
/// Provenance: provisional. A measured Step Response at or above
/// [`STEP_RESPONSE_FULL_REDUCTION`] lowers the next step's start effort to this
/// floor; a high-friction floor whose rest delta matches its prediction keeps
/// [`STEP_SPEED_START`].
pub const STEP_SPEED_MIN: u8 = 45;

/// Step Response at or below which the full breakaway effort is kept
/// (dimensionless response ratio).
///
/// Provenance: provisional.
pub const STEP_RESPONSE_KEEP_EFFORT: f32 = 1.25;

/// Step Response at or above which the step effort falls to [`STEP_SPEED_MIN`]
/// (dimensionless response ratio).
///
/// Provenance: provisional.
pub const STEP_RESPONSE_FULL_REDUCTION: f32 = 1.5;

/// Effort increase for each stalled-step retry (percentage points).
///
/// Provenance: provisional.
pub const STEP_SPEED_RETRY_STEP: u8 = 10;

/// Maximum effort a stalled-step retry ladder may reach (0-100 %).
///
/// Provenance: bench-tuned from the bench measurements. Bounded near the
/// breakaway band rather than defaulting to full power; exhausting the ladder
/// reports the existing `CorrectionExhausted` fault rather than adding a new
/// wire label.
pub const STEP_SPEED_MAX: u8 = 80;

/// Maximum time a single Correction Step may run before it brakes (ms).
///
/// Provenance: provisional.
pub const STEP_TIMEOUT_MS: u64 = 400;

/// Time after a step starts with no motion onset before it is treated as stalled
/// and braked for a retry (ms).
///
/// Provenance: bench-tuned from the bench breakaway measurements.
pub const STALL_WINDOW_MS: u64 = 150;

/// Poll interval while a Correction Step runs and no fresh sample is available
/// (ms).
///
/// Provenance: provisional.
pub const POLL_INTERVAL_MS: u64 = 5;

/// Minimum filtered yaw-rate magnitude that counts as motion onset (deg/ms).
///
/// Provenance: capture-tuned across tuning iterations 01 and 07. A step cannot
/// end on Predicted Rest alone before this trigger is seen, so a predicted step
/// that is too small cannot stall the controller; the per-step timeout remains
/// the escape hatch. Tuning iteration 01 lowered 20 °/s → 5 °/s because the
/// ~100 ms motor acceleration delayed onset and overshot. Iteration 07 lowered
/// 5 °/s → 2 °/s: hardwood Fine Correction steps still moved ~1–2° before the
/// filtered rate crossed 5 °/s, overshooting the adaptive step target into a
/// limit cycle. 2 °/s remains far above the ~3e-6 °/ms stationary yaw-rate
/// noise.
pub const MOTION_ONSET_RATE_DEG_PER_MS: f32 = 0.002;

/// Weight of a new observed response ratio in the adaptive response gain
/// (dimensionless weight).
///
/// Provenance: provisional.
pub const RESPONSE_GAIN_ALPHA: f32 = 0.5;

/// Smallest adaptive response gain (dimensionless).
///
/// Provenance: provisional. A gain of one aims the step at the final target;
/// keeping the gain at or above one means the adaptive step target never
/// reaches past the final target, so steps always approach from one side.
pub const MIN_RESPONSE_GAIN: f32 = 1.0;

/// Largest adaptive response gain, bounding the adaptive target shortfall
/// (dimensionless).
///
/// Provenance: capture-tuned at tuning iteration 08. Iteration 08 raised 2 → 4
/// after hardwood/tiles Fine Correction steps still overshot: a gain of 2
/// capped the shortfall at half the remaining error, so an overshooting step
/// still aimed too close to target. A gain of 4 caps the shortfall at 75 %,
/// letting an overshooting step brake earlier while keeping the target on the
/// approaching side.
pub const MAX_RESPONSE_GAIN: f32 = 4.0;

/// Smallest predicted step delta trusted for a response-gain observation
/// (degrees).
///
/// Provenance: provisional.
pub const MIN_PREDICTED_STEP_DELTA_DEG: f32 = 0.1;

// ── Rotate Exact main phase ──────────────────────────────────────────────────

/// Maximum rotation speed (0-100 %).
///
/// Provenance: structural ceiling, not floor-tuned.
pub const SPEED_MAX: u8 = 100;

/// Minimum rotation speed to overcome friction (0-100 %).
///
/// Provenance: provisional.
pub const SPEED_MIN: u8 = 45;

/// Minimum stationary rotation speed to overcome the carpet breakaway threshold
/// (0-100 %).
///
/// Provenance: bench-tuned; carpet breakaway threshold.
pub const STATIONARY_SPEED_MIN: u8 = 60;

/// Raised stationary rotation speed floor while the main phase is stalled
/// (0-100 %).
///
/// Provenance: provisional.
pub const STATIONARY_STALL_SPEED: u8 = 80;

/// Yaw movement below this within the stall window counts as no progress
/// (degrees).
///
/// Provenance: provisional.
pub const MAIN_STALL_MOVE_DEG: f32 = 0.2;

/// Time without main-phase yaw progress before the stall boost engages (ms).
///
/// Provenance: provisional.
pub const MAIN_STALL_WINDOW_MS: u64 = 250;

/// Acceptable angle error in degrees.
///
/// Provenance: provisional; the rotation acceptance tolerance (also the
/// Rotate Exact handoff tolerance passed to Fine Correction).
pub const TOLERANCE_DEG: f32 = 0.5;

/// While-moving overshoot deadband before reversing (degrees).
///
/// Provenance: provisional.
pub const CORRECTION_DEADBAND_DEG: f32 = 0.5;

/// Maximum while-moving overshoot-correction time before failing (milliseconds).
///
/// Provenance: provisional.
pub const CORRECTION_TIMEOUT_MS: u64 = 4_000;

/// Rotation ramp-down begins when remaining degrees drop below this value
/// (degrees).
///
/// Provenance: provisional.
pub const RAMP_DOWN_START_DEG: f32 = 60.0;

/// Maximum number of while-moving corrective direction flips allowed (flips).
///
/// Provenance: provisional.
pub const CORRECTION_MAX_FLIPS: u8 = 12;

/// Safety timeout for `RotateExact` (milliseconds).
///
/// Provenance: provisional.
pub const TIMEOUT_MS: u64 = 8_000;

/// Maximum time to wait for a fresh IMU sample per tick (milliseconds).
///
/// Provenance: provisional.
pub const IMU_WAIT_TIMEOUT_MS: u64 = 20;

/// Rotation control loop tick interval (ms). Must align with the IMU sampling
/// rate.
///
/// Provenance: structural timing, not floor-tuned.
pub const ROTATION_CONTROL_INTERVAL_MS: u64 = 20;

/// Maximum speed differential during combined motion (0-100 %).
///
/// Provenance: provisional.
pub const SPEED_DIFF_MAX: i8 = 30;

/// Margin by which the Undershoot Handoff leaves the robot short of the target
/// (degrees).
///
/// Provenance: bench-tuned with the measured rotation plant (provisional). The
/// handoff triggers when Predicted Rest remaining minus the margin is at or
/// below the margin, so the handoff rests on the short side of the target.
pub const HANDOFF_MARGIN_DEG: f32 = 3.0;

// ── Yaw rate / stop model ────────────────────────────────────────────────────

/// Time constant of the exponential yaw-rate filter (ms).
///
/// Provenance: provisional; tuned with the measured rotation plant. A sample
/// interval `dt` gets weight `dt / (tau + dt)`, so the filter behaves
/// consistently across sample cadences.
pub const RATE_FILTER_TAU_MS: f32 = 60.0;

/// Time constant of the yaw-rate filter for the fine short-step landing policy
/// (ms).
///
/// Provenance: provisional, from the carpet rest-heading capture. Short
/// Correction Steps at the 45 % effort floor last about 150-250 ms and the
/// 60 ms rotation filter lagged the brake-time rate so Predicted Rest
/// under-predicted the coast (about 0.23° predicted versus 0.82° measured after
/// the brake). 20 ms is about one control poll and two IMU samples: responsive
/// enough for motion onset and Predicted Rest on a short step while still
/// smoothing sample quantisation. The heading landing policy applies it only
/// when `responsive_short_steps` is set; Rotate Exact keeps the 60 ms filter.
pub const FINE_STEP_RATE_FILTER_TAU_MS: f32 = 20.0;

/// Longest sample gap treated as continuous motion (ms). A longer gap resets
/// the filter baseline and clears the rate.
///
/// Provenance: provisional.
pub const MAX_SAMPLE_GAP_MS: u64 = 200;

/// Initial effective stopping time before any stop is observed in the turn
/// (ms).
///
/// Provenance: bench-tuned from the bench stop measurements (provisional).
pub const DEFAULT_STOP_TIME_MS: f32 = 80.0;

/// Smallest stopping time accepted from an observed stop (ms).
///
/// Provenance: provisional.
pub const MIN_STOP_TIME_MS: f32 = 20.0;

/// Largest stopping time accepted from an observed stop (ms).
///
/// Provenance: provisional.
pub const MAX_STOP_TIME_MS: f32 = 250.0;

/// Minimum brake-time rate magnitude for a stop observation to be trusted
/// (degrees per millisecond).
///
/// Provenance: provisional.
pub const MIN_STOP_OBSERVE_RATE_DEG_PER_MS: f32 = 0.01;

/// Minimum brake-time rate magnitude for a fine short-step stop observation to
/// be trusted (degrees per millisecond).
///
/// Provenance: provisional, from the carpet rest-heading capture. Short-step
/// brake rates are about 0.003-0.008 °/ms, below the rotation 0.01 °/ms gate,
/// so the stop model never learned them and stayed at the 80 ms default. A
/// 0.001 °/ms floor (1 °/s) still sits far above the ~3e-6 °/ms stationary yaw
/// noise. The heading landing policy applies it only when
/// `responsive_short_steps` is set; Rotate Exact keeps the rotation gate.
pub const FINE_STOP_OBSERVE_RATE_DEG_PER_MS: f32 = 0.001;

/// Minimum brake-time linear rate magnitude for a travel stop observation to be
/// trusted (sprocket revolutions per millisecond).
///
/// Provenance: capture-tuned from the travel captures; linear rates are much
/// smaller than yaw rates in the same millisecond unit, so the rotation
/// threshold would reject every travel stop.
pub const MIN_STOP_OBSERVE_RATE_REVS_PER_MS: f32 = 0.000_05;

/// Weight of a new observed stop in the blended stopping-time estimate
/// (dimensionless weight).
///
/// Provenance: provisional.
pub const STOP_OBSERVE_ALPHA: f32 = 0.5;
