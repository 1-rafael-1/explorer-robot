//! Bounded input limits, plausibility bands and provisional derivation
//! constants for the Drive Tuning model.

use crate::tuning::{
    DEFAULT_STOP_TIME_MS, FINE_STOP_OBSERVE_RATE_DEG_PER_MS, MAX_STOP_TIME_MS, MIN_STOP_OBSERVE_RATE_DEG_PER_MS,
    MIN_STOP_OBSERVE_RATE_REVS_PER_MS, MIN_STOP_TIME_MS, MOTION_ONSET_RATE_DEG_PER_MS, MOTION_ONSET_RATE_REVS_PER_MS,
};

/// Maximum number of samples any bounded derivation accepts.
pub(super) const STAT_BUFFER_CAPACITY: usize = 64;

// ── Bounded input limits ─────────────────────────────────────────────────────

/// Minimum rest-capture samples for a robust statistic (static or post-motion).
pub const MIN_REST_CAPTURE_SAMPLES: usize = 4;

/// Minimum post-motion rest windows that must contribute rest samples to
/// [`derive_post_motion_still_tuning`].
///
/// The procedure samples two brake-burst and two step-burst windows. Requiring
/// at least two windows keeps the per-window median meaningful and stops a run
/// whose windows all lost their rest samples from being accepted silently.
/// The landing-like forward stop is the primary single-window input and uses
/// [`MIN_LANDING_STOP_REST_WINDOWS`] instead.
pub const MIN_POST_MOTION_REST_WINDOWS: usize = 2;

/// Minimum rest windows required by [`derive_landing_stop_still_tuning`].
///
/// The procedure measures one landing-like forward stop burst (a short straight
/// roll at the approach end speed followed by a brake), so one rest window
/// with at least [`MIN_REST_CAPTURE_SAMPLES`] rest samples is the primary
/// landing input.
pub const MIN_LANDING_STOP_REST_WINDOWS: usize = 1;

/// Maximum rest-capture samples accepted by [`derive_still_tuning`] (static or
/// post-motion).
pub const MAX_REST_CAPTURE_SAMPLES: usize = STAT_BUFFER_CAPACITY;

/// Maximum brake/stop samples accepted by [`derive_stop_tuning`].
pub const MAX_BRAKE_STOP_SAMPLES: usize = 32;

/// Maximum step/breakaway burst samples accepted by
/// [`derive_motion_onset_tuning`].
pub const MAX_STEP_BURST_SAMPLES: usize = 32;

/// Maximum heading plant samples accepted by the heading derivation functions.
pub const MAX_HEADING_PLANT_SAMPLES: usize = 32;

// ── Plausibility bands ───────────────────────────────────────────────────────

/// Smallest plausible stillness accelerometer residual threshold (g).
pub const PLAUSIBLE_MIN_STILL_ACCEL_RESIDUAL_G: f32 = 0.005;

/// Largest plausible stillness accelerometer residual threshold (g).
pub const PLAUSIBLE_MAX_STILL_ACCEL_RESIDUAL_G: f32 = 0.5;

/// Smallest plausible stillness gyro rate threshold (degrees per second).
pub const PLAUSIBLE_MIN_STILL_GYRO_DPS: f32 = 0.25;

/// Largest plausible stillness gyro rate threshold (degrees per second).
pub const PLAUSIBLE_MAX_STILL_GYRO_DPS: f32 = 20.0;

/// Smallest plausible rest yaw delta (degrees).
pub const PLAUSIBLE_MIN_REST_DELTA_DEG: f32 = 0.02;

/// Largest plausible rest yaw delta (degrees).
pub const PLAUSIBLE_MAX_REST_DELTA_DEG: f32 = 2.0;

/// Smallest plausible stopping time (ms).
pub const MIN_STOP_TIME_PLAUSIBLE_MS: f32 = 5.0;

/// Largest plausible stopping time (ms).
pub const MAX_STOP_TIME_PLAUSIBLE_MS: f32 = 1_000.0;

/// Smallest plausible default stopping time (ms).
pub const MIN_DEFAULT_STOP_TIME_MS: f32 = 10.0;

/// Largest plausible default stopping time (ms).
pub const MAX_DEFAULT_STOP_TIME_MS: f32 = 500.0;

/// Smallest plausible rotation stop-observation rate gate (degrees per ms).
pub const PLAUSIBLE_MIN_STOP_OBSERVE_RATE_DEG_PER_MS: f32 = 0.000_1;

/// Largest plausible rotation stop-observation rate gate (degrees per ms).
pub const PLAUSIBLE_MAX_STOP_OBSERVE_RATE_DEG_PER_MS: f32 = 0.2;

/// Smallest plausible fine stop-observation rate gate (degrees per ms).
pub const PLAUSIBLE_MIN_FINE_STOP_OBSERVE_RATE_DEG_PER_MS: f32 = 0.000_01;

/// Smallest plausible travel stop-observation rate gate (revolutions per ms).
pub const PLAUSIBLE_MIN_STOP_OBSERVE_RATE_REVS_PER_MS: f32 = 0.000_001;

/// Largest plausible travel stop-observation rate gate (revolutions per ms).
pub const PLAUSIBLE_MAX_STOP_OBSERVE_RATE_REVS_PER_MS: f32 = 0.01;

/// Smallest plausible rotation motion-onset gate (degrees per ms).
pub const PLAUSIBLE_MIN_MOTION_ONSET_RATE_DEG_PER_MS: f32 = 0.000_1;

/// Largest plausible rotation motion-onset gate (degrees per ms).
pub const PLAUSIBLE_MAX_MOTION_ONSET_RATE_DEG_PER_MS: f32 = 0.1;

/// Smallest plausible travel motion-onset gate (revolutions per ms).
pub const PLAUSIBLE_MIN_MOTION_ONSET_RATE_REVS_PER_MS: f32 = 0.000_001;

/// Largest plausible travel motion-onset gate (revolutions per ms).
pub const PLAUSIBLE_MAX_MOTION_ONSET_RATE_REVS_PER_MS: f32 = 0.01;

/// Smallest plausible straight heading proportional gain (speed units per deg).
pub const PLAUSIBLE_MIN_STRAIGHT_IMU_KP: f32 = 0.25;

/// Largest plausible straight heading proportional gain (speed units per deg).
pub const PLAUSIBLE_MAX_STRAIGHT_IMU_KP: f32 = 8.0;

/// Smallest plausible straight heading integral gain (speed units per deg-s).
pub const PLAUSIBLE_MIN_STRAIGHT_IMU_KI: f32 = 0.05;

/// Largest plausible straight heading integral gain (speed units per deg-s).
pub const PLAUSIBLE_MAX_STRAIGHT_IMU_KI: f32 = 4.0;

/// Smallest plausible straight heading derivative gain (speed units per deg-s).
pub const PLAUSIBLE_MIN_STRAIGHT_IMU_KD: f32 = 0.0;

/// Largest plausible straight heading derivative gain (speed units per deg-s).
pub const PLAUSIBLE_MAX_STRAIGHT_IMU_KD: f32 = 2.0;

/// Smallest plausible heading plant gain (deg/s per speed unit).
///
/// Provenance: provisional. The 2027-01-01 reference-surface captures measured
/// 0.269-1.037 deg/s/unit at the old 40 % base speed; the operating-speed
/// bursts are expected in the same conservative band.
pub const MIN_HEADING_PLANT_GAIN: f32 = 0.02;

/// Largest plausible heading plant gain (deg/s per speed unit).
///
/// Provenance: provisional; see [`MIN_HEADING_PLANT_GAIN`].
pub const MAX_HEADING_PLANT_GAIN: f32 = 5.0;

/// Time after the brake command before post-motion samples count as the
/// rest portion of a burst's window (ms).
///
/// Provenance: provisional, derived from the drive's Braked Rest timing and the
/// 2027-01-01 Drive Tuning hardware captures. The drive accepts a Braked Rest
/// only after `REST_WINDOW_MS` (150 ms) of continuous still samples inside
/// `REST_TIMEOUT_MS` (500 ms), so its last possible still window starts at
/// 350 ms; the second half of the 500 ms window (250-500 ms) covers that
/// confirmation interval with poll margin while excluding the braking transient
/// (capture 04's derived stop time was 71.2 ms default and 222.5 ms maximum).
/// Samples before this time are deceleration/braking motion, not rest, and are
/// ignored by [`derive_post_motion_still_tuning`].
pub const POST_MOTION_REST_START_MS: u64 = crate::tuning::REST_TIMEOUT_MS / 2;

/// Latest time after the brake command covered by a post-motion window (ms).
///
/// Provenance: matches the drive's `REST_TIMEOUT_MS` (500 ms), the deadline a
/// real Braked Rest must confirm inside.
pub const POST_MOTION_REST_WINDOW_MS: u64 = crate::tuning::REST_TIMEOUT_MS;

/// Headroom multiplier applied to the rest-portion peak residual
/// (dimensionless).
///
/// Provenance: provisional, from the 2027-01-01 Drive Tuning hardware captures.
/// Capture 03 saved quiet-tail thresholds of 0.664 dps gyro and 0.0336 g accel
/// that never confirmed a real 80 % stop, while capture 04's post-motion
/// thresholds (0.844 dps, 0.0735 g) confirmed every stop. The drive's rest check
/// samples the rest residual from the start of its 500 ms timeout, not only
/// the quiescent tail, so the post-motion threshold covers the measured
/// rest-portion peak of both accel and gyro with 25 % headroom. That stays
/// well below motion: capture 04's slow step-burst onset rate was
/// 0.004-0.008 deg/ms (4-8 dps) and a brake-burst spin rate was about
/// 12-25 dps.
pub const POST_MOTION_REST_PEAK_HEADROOM: f32 = 1.25;

/// Largest rest-portion gyro rate a post-motion rest window may show before
/// it is treated as motion contamination rather than rest (degrees per second).
///
/// Provenance: provisional, from the 2027-01-01 Drive Tuning hardware captures.
/// The accepted moderate-stop (brake and step) rest peaks were at most about
/// 2.6 dps (the capture-05 applied thresholds of 3.188 and 2.245 dps are those
/// peaks with headroom); the 80 % heading-burst rocking that used to set the
/// loose 6.195 dps threshold is excluded by window selection, and the
/// hand-contaminated window that recorded an 11.75 dps applied threshold had a
/// rest peak of about 9.4 dps. The step-burst motion-onset rate was
/// 0.004-0.008 deg/ms (4-8 dps), so a rest peak above 8 dps is motion, not
/// rest, and rejects the whole window instead of inflating the record.
pub const POST_MOTION_WINDOW_MAX_REST_GYRO_DPS: f32 = 8.0;

/// Largest rest-portion accelerometer residual a post-motion rest window
/// may show before it is treated as motion contamination rather than rest (g).
///
/// Provenance: provisional, from the 2027-01-01 Drive Tuning hardware captures.
/// The accepted moderate-stop rest peaks were at most about 0.124 g (the
/// capture-05 applied thresholds topped out at 0.155 g with headroom); 0.25 g
/// is about twice that and half the 0.5 g plausibility ceiling, so a rest
/// peak above it is motion, not rest.
pub const POST_MOTION_WINDOW_MAX_REST_ACCEL_RESIDUAL_G: f32 = 0.25;

/// Smallest accepted heading burst differential command magnitude (speed units).
pub(super) const MIN_HEADING_DIFFERENTIAL_COMMAND: f32 = 0.5;

/// Largest accepted heading burst differential command magnitude (speed units).
pub(super) const MAX_HEADING_DIFFERENTIAL_COMMAND: f32 = 100.0;

/// Smallest accepted heading burst rolling yaw rate magnitude (deg/s).
pub(super) const MIN_HEADING_YAW_RATE_DEG_PER_S: f32 = 0.05;

/// Largest accepted heading burst rolling yaw rate magnitude (deg/s).
pub(super) const MAX_HEADING_YAW_RATE_DEG_PER_S: f32 = 200.0;

/// Smallest accepted brake-time yaw rate magnitude (degrees per ms).
pub(super) const MIN_MEASURED_BRAKE_RATE_DEG_PER_MS: f32 = 0.000_1;

/// Largest accepted brake-time yaw rate magnitude (degrees per ms).
pub(super) const MAX_MEASURED_BRAKE_RATE_DEG_PER_MS: f32 = 1.0;

/// Smallest accepted brake rest delta magnitude (degrees).
pub(super) const MIN_MEASURED_BRAKE_REST_DELTA_DEG: f32 = 0.001;

/// Largest accepted brake rest delta magnitude (degrees).
pub(super) const MAX_MEASURED_BRAKE_REST_DELTA_DEG: f32 = 180.0;

/// Largest accepted step onset delay (ms).
pub(super) const MAX_STEP_ONSET_DELAY_MS: f32 = 1_000.0;

/// Smallest accepted step onset rate magnitude (degrees per ms).
pub(super) const MIN_STEP_ONSET_RATE_DEG_PER_MS: f32 = 0.000_01;

/// Largest accepted step onset rate magnitude (degrees per ms).
pub(super) const MAX_STEP_ONSET_RATE_DEG_PER_MS: f32 = 10.0;

/// Smallest accepted step rest delta magnitude (degrees).
pub(super) const MIN_STEP_REST_DELTA_DEG: f32 = 0.001;

/// Largest accepted step rest delta magnitude (degrees).
pub(super) const MAX_STEP_REST_DELTA_DEG: f32 = 360.0;

/// Largest accepted static-rest accelerometer residual sample (g).
pub(super) const MAX_REST_ACCEL_RESIDUAL_SAMPLE_G: f32 = 2.0;

/// Largest accepted static-rest gyro rate sample (degrees per second).
pub(super) const MAX_REST_GYRO_SAMPLE_DPS: f32 = 500.0;

/// Largest accepted static-rest yaw sample magnitude (degrees).
pub(super) const MAX_REST_YAW_SAMPLE_DEG: f32 = 360.0;

// ── Fixed derivation formula constants (provisional) ─────────────────────────

/// Multiple of robust MAD added above the median for the still thresholds.
///
/// Provenance: provisional. The same robust formula is applied to both the
/// quiet motors-off static rest and the measured post-motion Braked Rest
/// windows; the combined derivation takes the per-field covering maximum.
pub const STILL_STAT_MAD_MULTIPLE: f32 = 4.0;

/// Headroom multiplier applied to the still threshold statistic.
///
/// Provenance: provisional; see [`STILL_STAT_MAD_MULTIPLE`].
pub const STILL_HEADROOM_MULTIPLE: f32 = 1.5;

/// Multiple of robust yaw jitter used for the rest yaw delta.
///
/// Provenance: provisional; see [`STILL_STAT_MAD_MULTIPLE`].
pub const REST_DELTA_JITTER_MULTIPLE: f32 = 6.0;

/// Minimum-to-default stop-time ratio.
pub const STOP_TIME_MIN_RATIO: f32 = MIN_STOP_TIME_MS / DEFAULT_STOP_TIME_MS;

/// Maximum-to-default stop-time ratio.
pub const STOP_TIME_MAX_RATIO: f32 = MAX_STOP_TIME_MS / DEFAULT_STOP_TIME_MS;

/// Brake-rate ratio used for the rotation stop-observation gate.
pub const STOP_OBSERVE_RATE_RATIO: f32 = 0.1;

/// Rotation-gate ratio used for the fine stop-observation gate.
pub const FINE_STOP_OBSERVE_RATE_RATIO: f32 = FINE_STOP_OBSERVE_RATE_DEG_PER_MS / MIN_STOP_OBSERVE_RATE_DEG_PER_MS;

/// Rotation-gate ratio used for the travel stop-observation gate.
pub const TRAVEL_STOP_OBSERVE_RATE_RATIO: f32 = MIN_STOP_OBSERVE_RATE_REVS_PER_MS / MIN_STOP_OBSERVE_RATE_DEG_PER_MS;

/// Onset-rate ratio used for the rotation motion-onset gate.
pub const MOTION_ONSET_RATE_RATIO: f32 = 0.1;

/// Rotation-gate ratio used for the travel motion-onset gate.
pub const TRAVEL_MOTION_ONSET_RATE_RATIO: f32 = MOTION_ONSET_RATE_REVS_PER_MS / MOTION_ONSET_RATE_DEG_PER_MS;

/// Relative tolerance accepted between a brake sample's stop time and its
/// rest delta divided by brake rate.
pub(super) const BRAKE_STOP_TIME_CONSISTENCY_RATIO: f32 = 0.25;

/// Closed-loop damping ratio targeted by the heading loop-shaping formulas.
pub const HEADING_LOOP_DAMPING: f32 = 0.9;

/// Closed-loop natural frequency targeted by the heading loop-shaping formulas
/// (rad/s).
pub const HEADING_LOOP_NATURAL_FREQ_RAD_PER_S: f32 = 0.5;

/// Fraction of derivative contribution (`k × KD`) targeted by the heading
/// loop-shaping formulas.
pub const HEADING_LOOP_DERIVATIVE_RATIO: f32 = 0.25;

/// Minimum closed-loop damping ratio accepted by [`verify_heading_gains`].
pub const MIN_VERIFIED_DAMPING_RATIO: f32 = 0.6;

/// Minimum closed-loop natural frequency accepted by [`verify_heading_gains`]
/// (rad/s).
pub const MIN_VERIFIED_NATURAL_FREQ_RAD_PER_S: f32 = 0.25;

/// Maximum closed-loop natural frequency accepted by [`verify_heading_gains`]
/// (rad/s).
pub const MAX_VERIFIED_NATURAL_FREQ_RAD_PER_S: f32 = 2.0;
