//! Pure per-robot **Drive Tuning** calibration model: record codec, bounded
//! derivation functions and `DriveTuning` resolution.
//!
//! The commissioning procedure measures a few bounded responses on a reference
//! surface and derives the robot-intrinsic control-law tuning from them. Every
//! value here is **provisional**: the formulas are fixed loop-shaping and
//! plausibility rules chosen so a second prototype robot can be commissioned
//! without editing code, and they are validated on the other surfaces before
//! being trusted. The stored record holds only the derived robot-intrinsic
//! values; floor-dependent Distance Scales, per-floor tables, stored
//! stop/deceleration profiles and accelerometer calibration are deliberately
//! excluded.
//!
//! # Commissioning sequence (pure derivation)
//!
//! 1. **Rest capture** — [`RestCaptureSample`]s of the gravity-referenced
//!    accelerometer residual, gyro rate and DMP yaw produce
//!    [`StillTuning`] (`still_accel_residual_g`, `still_gyro_dps` and
//!    `rest_delta_deg`). The quiet motors-off static capture is the lower bound:
//!    the procedure also samples the real post-brake body motion from the
//!    landing-like **forward stop burst** (rolling straight at the Travel
//!    Landing's approach end speed and braking, which is the stop a drive's
//!    Braked Rest check faces) and, as supplementary input, from the moderate
//!    brake and step bursts over the drive's Braked Rest timeout (the higher-speed
//!    heading bursts are excluded because their settle is not comparable to a
//!    landing stop) and derives the post-motion threshold from the median of the
//!    per-window settled peaks ([`derive_post_motion_still_tuning`], with the
//!    landing stop as the primary single-window input through
//!    [`derive_landing_stop_still_tuning`]). [`derive_combined_still_tuning`]
//!    takes the per-field covering maximum of the static and post-motion
//!    derivations. The robust formula sits a multiple of the MAD above the median
//!    noise with headroom and `rest_delta_deg` is a multiple of the robust yaw
//!    jitter; all values are clamped to their plausibility bands (except a
//!    motion-dominated settled window, which is rejected).
//! 2. **Brake/stop response** — [`BrakeStopSample`]s (brake-time yaw rate, rest
//!    delta and the computed stop time) produce [`StopTuning`]: the median stop
//!    time is the default, the minimum/maximum are fixed ratios of it within
//!    fixed floors/ceilings, and the stop-observation gates are fixed ratios of
//!    the median brake rate above fixed floors.
//! 3. **Step/breakaway burst** — [`StepBurstSample`]s (effort, onset delay,
//!    onset rate and rest delta) produce [`MotionOnsetTuning`]: the motion-onset
//!    gates are a fixed ratio of the median onset rate with a fixed yaw-to-travel
//!    ratio and fixed floors. The Correction Step effort ladder is not derived
//!    here; it comes from the loaded Motor Calibration Curve floor through
//!    [`DriveTuning::with_motor_floor`] (floor + 5 / floor - 5 / floor + 30).
//! 4. **Heading plant burst** — [`HeadingPlantSample`]s (differential command
//!    units and measured rolling yaw rate in degrees per second) identify the
//!    plant gain and the implied standing yaw-rate bias with
//!    [`identify_heading_plant`], and derive [`HeadingGainTuning`]
//!    (`straight_imu_kp`, `straight_imu_ki`, `straight_imu_kd`) from fixed
//!    loop-shaping targets, clamped to conservative bands. The procedure drives
//!    the bursts at the operating speed (both tracks well above the breakaway
//!    knee) with opposite differentials. With both command signs the plant is
//!    the slope of the signed responses, `|r+ − r−| / |d+ − d−|`, and the
//!    implied bias is `(r+ + r−) / 2`, so a robot with a standing yaw bias is
//!    identified correctly instead of rejected; a pair whose responses do not
//!    straddle zero (the bias dominates / one burst did not respond in the
//!    opposite direction) is rejected. [`verify_heading_gains`] is the
//!    closed-loop verification predicate for the procedure: the predicted
//!    damping ratio and natural frequency of the identified plant under the
//!    derived gains must sit inside the conservative bounds.
//!
//! # Stored record
//!
//! [`DriveTuningRecord`] is a fixed-length, versioned, checksummed binary record
//! with a non-zero Calibration Run Id, the non-zero source Motor Calibration
//! Run Id and the source Calibration Floor. It stores the calibrated
//! robot-intrinsic fields (the step effort ladder is re-derived from the source
//! floor and can be re-derived from the current loaded floor on resolution).
//! [`resolve_drive_tuning`] handles the source-motor staleness check and the
//! compiled-defaults fallback. All multi-byte fields are little-endian:
//!
//! | Offset | Size | Field |
//! | --- | --- | --- |
//! | 0 | 1 | format version ([`DRIVE_TUNING_RECORD_VERSION`]) |
//! | 1 | 2 | encoded length ([`DRIVE_TUNING_RECORD_ENCODED_LEN`], `u16`) |
//! | 3 | 4 | Calibration Run Id (`u32`, non-zero) |
//! | 7 | 4 | source Motor Calibration Run Id (`u32`, non-zero) |
//! | 11 | 1 | source Calibration Floor (whole percent, `0..=100`) |
//! | 12 | 56 | 14 calibrated `f32` fields in [`DriveTuning`] order |
//! | 68 | 2 | CRC-16/CCITT-FALSE over bytes `0..68` (`u16`) |
//!
//! The module is `no_std`, allocation-free and deterministic: every input is a
//! bounded slice and every rejection is a typed error.

use libm::sqrtf;

use crate::tuning::{
    DEFAULT_STOP_TIME_MS, DriveTuning, FINE_STOP_OBSERVE_RATE_DEG_PER_MS, MAX_STOP_TIME_MS,
    MIN_STOP_OBSERVE_RATE_DEG_PER_MS, MIN_STOP_OBSERVE_RATE_REVS_PER_MS, MIN_STOP_TIME_MS,
    MOTION_ONSET_RATE_DEG_PER_MS, MOTION_ONSET_RATE_REVS_PER_MS, STEP_SPEED_MAX, STEP_SPEED_MIN, STEP_SPEED_START,
};

// ── Record format constants ──────────────────────────────────────────────────

/// Format version this module writes.
///
/// Version 2 keeps the 70-byte layout and fields unchanged but changes the
/// meaning and provenance of the stillness thresholds and heading gains: the
/// thresholds are derived from the static rest lower bound covered by measured
/// post-motion **Braked Rest** samples, and the heading gains are identified at
/// the operating speed and validated by a forward-then-reverse verification
/// drive. A version 1 record was derived from the static-only method, so those
/// values must not load silently; any other version is rejected rather than
/// guessed at. A later record section (for example arc tuning) bumps this
/// version and the encoded length.
pub const DRIVE_TUNING_RECORD_VERSION: u8 = 2;

/// The fixed encoded length of a [`DriveTuningRecord`], in bytes.
pub const DRIVE_TUNING_RECORD_ENCODED_LEN: usize = CHECKSUM_OFFSET + CHECKSUM_ENCODED_LEN;

/// Offset of the format version byte.
const VERSION_OFFSET: usize = 0;

/// Offset of the encoded length header (`u16`).
const LENGTH_OFFSET: usize = 1;

/// Offset of the Calibration Run Id (`u32`).
const RUN_ID_OFFSET: usize = 3;

/// Offset of the source Motor Calibration Run Id (`u32`).
const SOURCE_MOTOR_RUN_ID_OFFSET: usize = 7;

/// Offset of the source Calibration Floor byte.
const SOURCE_MOTOR_FLOOR_OFFSET: usize = 11;

/// Offset of the first calibrated field.
const FIELDS_OFFSET: usize = 12;

/// Encoded length of one calibrated `f32` field, in bytes.
const FIELD_ENCODED_LEN: usize = 4;

/// Number of calibrated fields stored in the record.
const CALIBRATED_FIELD_COUNT: usize = 14;

/// Offset of the integrity checksum.
const CHECKSUM_OFFSET: usize = FIELDS_OFFSET + CALIBRATED_FIELD_COUNT * FIELD_ENCODED_LEN;

/// Encoded length of the integrity checksum, in bytes.
const CHECKSUM_ENCODED_LEN: usize = 2;

/// The encoded length header value written by this version.
const RECORD_ENCODED_LEN_U16: u16 = 70;

/// Maximum number of samples any bounded derivation accepts.
const STAT_BUFFER_CAPACITY: usize = 64;

// ── Bounded input limits ─────────────────────────────────────────────────────

/// Minimum rest-capture samples for a robust statistic (static or post-motion).
pub const MIN_REST_CAPTURE_SAMPLES: usize = 4;

/// Minimum post-motion settle windows that must contribute settled samples to
/// [`derive_post_motion_still_tuning`].
///
/// The procedure samples two brake-burst and two step-burst windows. Requiring
/// at least two windows keeps the per-window median meaningful and stops a run
/// whose windows all lost their settled samples from being accepted silently.
/// The landing-like forward stop is the primary single-window input and uses
/// [`MIN_LANDING_STOP_SETTLE_WINDOWS`] instead.
pub const MIN_POST_MOTION_SETTLE_WINDOWS: usize = 2;

/// Minimum settle windows required by [`derive_landing_stop_still_tuning`].
///
/// The procedure measures one landing-like forward stop burst (a short straight
/// roll at the approach end speed followed by a brake), so one settled window
/// with at least [`MIN_REST_CAPTURE_SAMPLES`] settled samples is the primary
/// landing input.
pub const MIN_LANDING_STOP_SETTLE_WINDOWS: usize = 1;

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
/// settled portion of a burst's window (ms).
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
pub const POST_MOTION_SETTLE_START_MS: u64 = crate::tuning::REST_TIMEOUT_MS / 2;

/// Latest time after the brake command covered by a post-motion window (ms).
///
/// Provenance: matches the drive's `REST_TIMEOUT_MS` (500 ms), the deadline a
/// real Braked Rest must confirm inside.
pub const POST_MOTION_SETTLE_WINDOW_MS: u64 = crate::tuning::REST_TIMEOUT_MS;

/// Headroom multiplier applied to the settled-portion peak residual
/// (dimensionless).
///
/// Provenance: provisional, from the 2027-01-01 Drive Tuning hardware captures.
/// Capture 03 saved quiet-tail thresholds of 0.664 dps gyro and 0.0336 g accel
/// that never confirmed a real 80 % stop, while capture 04's post-motion
/// thresholds (0.844 dps, 0.0735 g) confirmed every stop. The drive's rest check
/// samples the settle residual from the start of its 500 ms timeout, not only
/// the quiescent tail, so the post-motion threshold covers the measured
/// settled-portion peak of both accel and gyro with 25 % headroom. That stays
/// well below motion: capture 04's slow step-burst onset rate was
/// 0.004-0.008 deg/ms (4-8 dps) and a brake-burst spin rate was about
/// 12-25 dps.
pub const POST_MOTION_SETTLE_PEAK_HEADROOM: f32 = 1.25;

/// Largest settled-portion gyro rate a post-motion rest window may show before
/// it is treated as motion contamination rather than rest (degrees per second).
///
/// Provenance: provisional, from the 2027-01-01 Drive Tuning hardware captures.
/// The accepted moderate-stop (brake and step) settle peaks were at most about
/// 2.6 dps (the capture-05 applied thresholds of 3.188 and 2.245 dps are those
/// peaks with headroom); the 80 % heading-burst rocking that used to set the
/// loose 6.195 dps threshold is excluded by window selection, and the
/// hand-contaminated window that recorded an 11.75 dps applied threshold had a
/// settled peak of about 9.4 dps. The step-burst motion-onset rate was
/// 0.004-0.008 deg/ms (4-8 dps), so a settled peak above 8 dps is motion, not
/// rest, and rejects the whole window instead of inflating the record.
pub const POST_MOTION_WINDOW_MAX_SETTLED_GYRO_DPS: f32 = 8.0;

/// Largest settled-portion accelerometer residual a post-motion rest window
/// may show before it is treated as motion contamination rather than rest (g).
///
/// Provenance: provisional, from the 2027-01-01 Drive Tuning hardware captures.
/// The accepted moderate-stop settle peaks were at most about 0.124 g (the
/// capture-05 applied thresholds topped out at 0.155 g with headroom); 0.25 g
/// is about twice that and half the 0.5 g plausibility ceiling, so a settled
/// peak above it is motion, not rest.
pub const POST_MOTION_WINDOW_MAX_SETTLED_ACCEL_RESIDUAL_G: f32 = 0.25;

/// Smallest accepted heading burst differential command magnitude (speed units).
const MIN_HEADING_DIFFERENTIAL_COMMAND: f32 = 0.5;

/// Largest accepted heading burst differential command magnitude (speed units).
const MAX_HEADING_DIFFERENTIAL_COMMAND: f32 = 100.0;

/// Smallest accepted heading burst rolling yaw rate magnitude (deg/s).
const MIN_HEADING_YAW_RATE_DEG_PER_S: f32 = 0.05;

/// Largest accepted heading burst rolling yaw rate magnitude (deg/s).
const MAX_HEADING_YAW_RATE_DEG_PER_S: f32 = 200.0;

/// Smallest accepted brake-time yaw rate magnitude (degrees per ms).
const MIN_MEASURED_BRAKE_RATE_DEG_PER_MS: f32 = 0.000_1;

/// Largest accepted brake-time yaw rate magnitude (degrees per ms).
const MAX_MEASURED_BRAKE_RATE_DEG_PER_MS: f32 = 1.0;

/// Smallest accepted brake rest delta magnitude (degrees).
const MIN_MEASURED_BRAKE_REST_DELTA_DEG: f32 = 0.001;

/// Largest accepted brake rest delta magnitude (degrees).
const MAX_MEASURED_BRAKE_REST_DELTA_DEG: f32 = 180.0;

/// Largest accepted step onset delay (ms).
const MAX_STEP_ONSET_DELAY_MS: f32 = 1_000.0;

/// Smallest accepted step onset rate magnitude (degrees per ms).
const MIN_STEP_ONSET_RATE_DEG_PER_MS: f32 = 0.000_01;

/// Largest accepted step onset rate magnitude (degrees per ms).
const MAX_STEP_ONSET_RATE_DEG_PER_MS: f32 = 10.0;

/// Smallest accepted step rest delta magnitude (degrees).
const MIN_STEP_REST_DELTA_DEG: f32 = 0.001;

/// Largest accepted step rest delta magnitude (degrees).
const MAX_STEP_REST_DELTA_DEG: f32 = 360.0;

/// Largest accepted static-rest accelerometer residual sample (g).
const MAX_REST_ACCEL_RESIDUAL_SAMPLE_G: f32 = 2.0;

/// Largest accepted static-rest gyro rate sample (degrees per second).
const MAX_REST_GYRO_SAMPLE_DPS: f32 = 500.0;

/// Largest accepted static-rest yaw sample magnitude (degrees).
const MAX_REST_YAW_SAMPLE_DEG: f32 = 360.0;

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
const BRAKE_STOP_TIME_CONSISTENCY_RATIO: f32 = 0.25;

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

// ── Field and error vocabulary ───────────────────────────────────────────────

/// One tuning field or commissioning measurement, for typed validation errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TuningField {
    /// `still_accel_residual_g`.
    StillAccelResidualG,
    /// `still_gyro_dps`.
    StillGyroDps,
    /// `rest_delta_deg`.
    RestDeltaDeg,
    /// `default_stop_time_ms`.
    DefaultStopTimeMs,
    /// `min_stop_time_ms`.
    MinStopTimeMs,
    /// `max_stop_time_ms`.
    MaxStopTimeMs,
    /// `min_stop_observe_rate_deg_per_ms`.
    MinStopObserveRateDegPerMs,
    /// `min_stop_observe_rate_revs_per_ms`.
    MinStopObserveRateRevsPerMs,
    /// `fine_stop_observe_rate_deg_per_ms`.
    FineStopObserveRateDegPerMs,
    /// `motion_onset_rate_deg_per_ms`.
    MotionOnsetRateDegPerMs,
    /// `motion_onset_rate_revs_per_ms`.
    MotionOnsetRateRevsPerMs,
    /// `step_speed_start`.
    StepSpeedStart,
    /// `step_speed_min`.
    StepSpeedMin,
    /// `step_speed_max`.
    StepSpeedMax,
    /// `straight_imu_kp`.
    StraightImuKp,
    /// `straight_imu_ki`.
    StraightImuKi,
    /// `straight_imu_kd`.
    StraightImuKd,
    /// A static-rest accelerometer residual measurement.
    AccelResidualG,
    /// A static-rest gyro rate measurement.
    GyroRateDps,
    /// A static-rest yaw measurement.
    YawDeg,
    /// A brake-time yaw rate measurement.
    BrakeRateDegPerMs,
    /// A brake rest delta measurement.
    BrakeRestDeltaDeg,
    /// A computed brake stop time measurement.
    BrakeStopTimeMs,
    /// A step burst effort measurement.
    StepEffortPercent,
    /// A step burst onset delay measurement.
    StepOnsetDelayMs,
    /// A step burst onset rate measurement.
    StepOnsetRateDegPerMs,
    /// A step burst rest delta measurement.
    StepRestDeltaDeg,
    /// A heading plant differential command measurement.
    HeadingDifferentialCommand,
    /// A heading plant rolling yaw rate measurement.
    HeadingYawRateDegPerS,
    /// A derived heading plant gain.
    HeadingPlantGain,
}

impl TuningField {
    /// A short `snake_case` name for operator logs and diagnostics.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::StillAccelResidualG => "still_accel_residual_g",
            Self::StillGyroDps => "still_gyro_dps",
            Self::RestDeltaDeg => "rest_delta_deg",
            Self::DefaultStopTimeMs => "default_stop_time_ms",
            Self::MinStopTimeMs => "min_stop_time_ms",
            Self::MaxStopTimeMs => "max_stop_time_ms",
            Self::MinStopObserveRateDegPerMs => "min_stop_observe_rate_deg_per_ms",
            Self::MinStopObserveRateRevsPerMs => "min_stop_observe_rate_revs_per_ms",
            Self::FineStopObserveRateDegPerMs => "fine_stop_observe_rate_deg_per_ms",
            Self::MotionOnsetRateDegPerMs => "motion_onset_rate_deg_per_ms",
            Self::MotionOnsetRateRevsPerMs => "motion_onset_rate_revs_per_ms",
            Self::StepSpeedStart => "step_speed_start",
            Self::StepSpeedMin => "step_speed_min",
            Self::StepSpeedMax => "step_speed_max",
            Self::StraightImuKp => "straight_imu_kp",
            Self::StraightImuKi => "straight_imu_ki",
            Self::StraightImuKd => "straight_imu_kd",
            Self::AccelResidualG => "accel_residual_g",
            Self::GyroRateDps => "gyro_rate_dps",
            Self::YawDeg => "yaw_deg",
            Self::BrakeRateDegPerMs => "brake_rate_deg_per_ms",
            Self::BrakeRestDeltaDeg => "brake_rest_delta_deg",
            Self::BrakeStopTimeMs => "brake_stop_time_ms",
            Self::StepEffortPercent => "step_effort_percent",
            Self::StepOnsetDelayMs => "step_onset_delay_ms",
            Self::StepOnsetRateDegPerMs => "step_onset_rate_deg_per_ms",
            Self::StepRestDeltaDeg => "step_rest_delta_deg",
            Self::HeadingDifferentialCommand => "heading_differential_command",
            Self::HeadingYawRateDegPerS => "heading_yaw_rate_deg_per_s",
            Self::HeadingPlantGain => "heading_plant_gain",
        }
    }

    /// The operator-visible reason when this field is not finite.
    ///
    /// Kept short enough for the held Result Report footer (`Not saved: ...`
    /// fits the 48-byte panel row) while naming the offending field.
    const fn non_finite_reason(self) -> &'static str {
        match self {
            Self::StillAccelResidualG => "stillness accel not finite",
            Self::StillGyroDps => "stillness gyro threshold not finite",
            Self::RestDeltaDeg => "rest yaw delta not finite",
            Self::DefaultStopTimeMs => "default stop time not finite",
            Self::MinStopTimeMs => "min stop time not finite",
            Self::MaxStopTimeMs => "max stop time not finite",
            Self::MinStopObserveRateDegPerMs => "stop observe rate not finite",
            Self::MinStopObserveRateRevsPerMs => "travel stop observe rate not finite",
            Self::FineStopObserveRateDegPerMs => "fine stop observe rate not finite",
            Self::MotionOnsetRateDegPerMs => "motion onset rate not finite",
            Self::MotionOnsetRateRevsPerMs => "travel onset rate not finite",
            Self::StepSpeedStart => "step start effort not finite",
            Self::StepSpeedMin => "step min effort not finite",
            Self::StepSpeedMax => "step max effort not finite",
            Self::StraightImuKp => "heading KP not finite",
            Self::StraightImuKi => "heading KI not finite",
            Self::StraightImuKd => "heading KD not finite",
            Self::AccelResidualG => "rest accel sample not finite",
            Self::GyroRateDps => "rest gyro sample not finite",
            Self::YawDeg => "rest yaw sample not finite",
            Self::BrakeRateDegPerMs => "brake rate not finite",
            Self::BrakeRestDeltaDeg => "brake rest delta not finite",
            Self::BrakeStopTimeMs => "brake stop time not finite",
            Self::StepEffortPercent => "step effort not finite",
            Self::StepOnsetDelayMs => "step onset delay not finite",
            Self::StepOnsetRateDegPerMs => "step onset rate not finite",
            Self::StepRestDeltaDeg => "step rest delta not finite",
            Self::HeadingDifferentialCommand => "heading differential not finite",
            Self::HeadingYawRateDegPerS => "heading yaw rate not finite",
            Self::HeadingPlantGain => "heading plant gain not finite",
        }
    }

    /// The operator-visible reason when a post-motion rest window's settled
    /// portion was motion-dominated, kept short enough for the held Result
    /// Report footer.
    const fn rest_window_motion_reason(self) -> &'static str {
        match self {
            Self::StillAccelResidualG => "rest window accel too high",
            Self::StillGyroDps => "rest window gyro too high",
            _ => "rest window shows motion",
        }
    }

    /// The operator-visible reason when this field is out of its plausibility
    /// band, kept short enough for the held Result Report footer.
    const fn out_of_range_reason(self) -> &'static str {
        match self {
            Self::StillAccelResidualG => "stillness accel out of range",
            Self::StillGyroDps => "stillness gyro threshold out of range",
            Self::RestDeltaDeg => "rest yaw delta out of range",
            Self::DefaultStopTimeMs => "default stop time out of range",
            Self::MinStopTimeMs => "min stop time out of range",
            Self::MaxStopTimeMs => "max stop time out of range",
            Self::MinStopObserveRateDegPerMs => "stop observe rate out of range",
            Self::MinStopObserveRateRevsPerMs => "travel stop observe rate out of range",
            Self::FineStopObserveRateDegPerMs => "fine stop observe rate out of range",
            Self::MotionOnsetRateDegPerMs => "motion onset rate out of range",
            Self::MotionOnsetRateRevsPerMs => "travel onset rate out of range",
            Self::StepSpeedStart => "step start effort out of range",
            Self::StepSpeedMin => "step min effort out of range",
            Self::StepSpeedMax => "step max effort out of range",
            Self::StraightImuKp => "heading KP out of range",
            Self::StraightImuKi => "heading KI out of range",
            Self::StraightImuKd => "heading KD out of range",
            Self::AccelResidualG => "rest accel sample out of range",
            Self::GyroRateDps => "rest gyro sample out of range",
            Self::YawDeg => "rest yaw sample out of range",
            Self::BrakeRateDegPerMs => "brake rate out of range",
            Self::BrakeRestDeltaDeg => "brake rest delta out of range",
            Self::BrakeStopTimeMs => "brake stop time out of range",
            Self::StepEffortPercent => "step effort out of range",
            Self::StepOnsetDelayMs => "step onset delay out of range",
            Self::StepOnsetRateDegPerMs => "step onset rate out of range",
            Self::StepRestDeltaDeg => "step rest delta out of range",
            Self::HeadingDifferentialCommand => "heading differential out of range",
            Self::HeadingYawRateDegPerS => "heading yaw rate out of range",
            Self::HeadingPlantGain => "heading plant gain out of range",
        }
    }
}

/// Why a calibration measurement or derived tuning was rejected.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum DerivationError {
    /// Fewer samples than the derivation needs.
    InsufficientSamples {
        /// Minimum samples required.
        required: usize,
        /// Samples supplied.
        found: usize,
    },
    /// More samples than the bounded derivation buffer accepts.
    TooManySamples {
        /// Maximum samples accepted.
        maximum: usize,
        /// Samples supplied.
        found: usize,
    },
    /// A measurement or derived field was not finite.
    NonFinite {
        /// The offending field.
        field: TuningField,
    },
    /// A measurement or derived field fell outside its plausibility band.
    OutOfRange {
        /// The offending field.
        field: TuningField,
    },
    /// Fewer post-motion settle windows had settled samples than the derivation
    /// needs.
    InsufficientRestWindows {
        /// Minimum windows required.
        required: usize,
        /// Windows with settled samples supplied.
        found: usize,
    },
    /// A post-motion rest window's settled portion was motion-dominated, not
    /// rest, so the window is rejected instead of inflating the thresholds.
    ContaminatedRestWindow {
        /// The contaminated field (gyro rate or accelerometer residual).
        field: TuningField,
    },
    /// Derived stop-time bounds did not satisfy `min <= default <= max`.
    InconsistentStopTimes,
    /// The fine stop-observation gate exceeded the rotation gate.
    FineStopGateAboveRotationGate,
    /// The heading gains were not positive and finite under the plant.
    InconsistentHeadingGains,
    /// The predicted closed-loop damping ratio fell below the verification
    /// bound.
    DampingBelowMinimum {
        /// Predicted closed-loop damping ratio.
        damping_ratio: f32,
    },
    /// The predicted closed-loop response fell outside the verification bound.
    ResponseOutsideBounds {
        /// Predicted closed-loop natural frequency in rad/s.
        natural_freq_rad_per_s: f32,
    },
    /// The opposite-differential heading plant bursts did not respond in
    /// opposite directions (their signed rates do not straddle zero, so the
    /// yaw bias dominates or one burst did not respond).
    HeadingPlantNotOpposite,
}

impl DerivationError {
    /// A short, stable phrase naming the rejection reason and, for a field
    /// error, the offending measurement or tuning field.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::InsufficientSamples { .. } => "not enough samples",
            Self::TooManySamples { .. } => "too many samples",
            Self::NonFinite { field } => field.non_finite_reason(),
            Self::OutOfRange { field } => field.out_of_range_reason(),
            Self::InsufficientRestWindows { .. } => "not enough rest windows",
            Self::ContaminatedRestWindow { field } => field.rest_window_motion_reason(),
            Self::InconsistentStopTimes => "inconsistent stop-time bounds",
            Self::FineStopGateAboveRotationGate => "fine stop gate above rotation gate",
            Self::InconsistentHeadingGains => "inconsistent heading gains",
            Self::DampingBelowMinimum { .. } => "heading damping below minimum",
            Self::ResponseOutsideBounds { .. } => "heading response outside bounds",
            Self::HeadingPlantNotOpposite => "heading bursts not opposite",
        }
    }
}

/// Why a [`DriveTuningRecord`] could not be built, encoded or decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RecordError {
    /// The input was not exactly [`DRIVE_TUNING_RECORD_ENCODED_LEN`] bytes.
    Length {
        /// Actual input length in bytes.
        actual: usize,
    },
    /// The format version is not [`DRIVE_TUNING_RECORD_VERSION`].
    UnsupportedVersion {
        /// The version found in the input.
        found: u8,
    },
    /// The encoded length header did not match the fixed record length.
    LengthHeaderMismatch {
        /// The length declared in the header.
        declared: u16,
        /// The expected fixed length.
        expected: usize,
    },
    /// The stored checksum did not match the payload.
    ChecksumMismatch {
        /// Checksum computed from the payload.
        expected: u16,
        /// Checksum stored in the input.
        found: u16,
    },
    /// The Calibration Run Id was zero.
    MissingRunId,
    /// The source Motor Calibration Run Id was zero.
    MissingSourceMotorRunId,
    /// The source Calibration Floor was above 100 %.
    SourceMotorFloorOutOfRange {
        /// The floor found in the input.
        found: u8,
    },
    /// A stored calibrated field was not finite.
    NonFinite {
        /// The offending field.
        field: TuningField,
    },
    /// A stored calibrated field fell outside its plausibility band.
    OutOfRange {
        /// The offending field.
        field: TuningField,
    },
    /// Stored stop-time bounds did not satisfy `min <= default <= max`.
    InconsistentStopTimes,
    /// Stored fine stop-observation gate exceeded the rotation gate.
    FineStopGateAboveRotationGate,
}

impl RecordError {
    /// A short, stable phrase naming the rejection reason.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Length { .. } => "wrong record length",
            Self::UnsupportedVersion { .. } => "unsupported record version",
            Self::LengthHeaderMismatch { .. } => "record length header mismatch",
            Self::ChecksumMismatch { .. } => "record checksum mismatch",
            Self::MissingRunId => "record has no run id",
            Self::MissingSourceMotorRunId => "record has no source motor run id",
            Self::SourceMotorFloorOutOfRange { .. } => "source motor floor out of range",
            Self::NonFinite { .. } => "record has a non-finite value",
            Self::OutOfRange { .. } => "record value out of range",
            Self::InconsistentStopTimes => "record stop times are inconsistent",
            Self::FineStopGateAboveRotationGate => "record fine stop gate above rotation gate",
        }
    }
}

/// Why a [`DriveTuningRecord`] could not be encoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EncodeError {
    /// The destination buffer is shorter than
    /// [`DRIVE_TUNING_RECORD_ENCODED_LEN`].
    BufferTooSmall {
        /// The encoded length required, in bytes.
        needed: usize,
    },
}

impl EncodeError {
    /// A short, stable phrase naming the rejection reason.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::BufferTooSmall { .. } => "record buffer too small",
        }
    }
}

// ── Bounded commissioning measurements and partial tuning values ─────────────

/// One static-rest capture sample.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RestCaptureSample {
    /// Gravity-referenced accelerometer residual norm, in g.
    pub accel_residual_g: f32,
    /// Raw gyro rate magnitude, in degrees per second.
    pub gyro_rate_dps: f32,
    /// DMP yaw at the sample, in degrees.
    pub yaw_deg: f32,
}

/// Derived stillness thresholds and rest yaw delta.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StillTuning {
    /// Largest gravity-referenced accelerometer residual that still reads as
    /// still (g).
    pub still_accel_residual_g: f32,
    /// Largest raw gyro rate that still reads as quiet (degrees per second).
    pub still_gyro_dps: f32,
    /// Maximum yaw movement allowed across the Braked Rest window (degrees).
    pub rest_delta_deg: f32,
}

impl StillTuning {
    /// The per-field covering maximum of two stillness derivations.
    ///
    /// A threshold must be wide enough for both the quiet static rest and the
    /// real post-motion Braked Rest, so each field takes the larger of the two
    /// measured thresholds rather than choosing one whole struct.
    #[must_use]
    pub const fn covering(self, other: Self) -> Self {
        Self {
            still_accel_residual_g: self.still_accel_residual_g.max(other.still_accel_residual_g),
            still_gyro_dps: self.still_gyro_dps.max(other.still_gyro_dps),
            rest_delta_deg: self.rest_delta_deg.max(other.rest_delta_deg),
        }
    }
}

/// One brake/stop response measurement.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BrakeStopSample {
    /// Filtered absolute yaw rate at the brake command (degrees per ms).
    pub brake_rate_deg_per_ms: f32,
    /// Yaw movement from the brake command to rest (degrees, signed).
    pub rest_delta_deg: f32,
    /// The computed effective stopping time, `rest_delta / brake_rate` (ms).
    pub stop_time_ms: f32,
}

/// Derived stop-time default/limits and stop-observation rate gates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StopTuning {
    /// Initial effective stopping time before any stop is observed (ms).
    pub default_stop_time_ms: f32,
    /// Smallest stopping time accepted from an observed stop (ms).
    pub min_stop_time_ms: f32,
    /// Largest stopping time accepted from an observed stop (ms).
    pub max_stop_time_ms: f32,
    /// Minimum brake-time yaw rate for a trusted rotation stop observation
    /// (degrees per ms).
    pub min_stop_observe_rate_deg_per_ms: f32,
    /// Minimum brake-time linear rate for a trusted travel stop observation
    /// (revolutions per ms).
    pub min_stop_observe_rate_revs_per_ms: f32,
    /// Minimum brake-time yaw rate for a trusted fine short-step observation
    /// (degrees per ms).
    pub fine_stop_observe_rate_deg_per_ms: f32,
}

/// One step/breakaway burst measurement.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StepBurstSample {
    /// Burst effort, in whole percent.
    pub effort_percent: u8,
    /// Time from the burst command to motion onset (ms).
    pub onset_delay_ms: f32,
    /// Filtered yaw-rate magnitude at motion onset (degrees per ms).
    pub onset_rate_deg_per_ms: f32,
    /// Yaw movement from the burst start to rest (degrees, signed).
    pub rest_delta_deg: f32,
}

/// Derived motion-onset gates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotionOnsetTuning {
    /// Minimum filtered yaw-rate magnitude that counts as rotation motion onset
    /// (degrees per ms).
    pub motion_onset_rate_deg_per_ms: f32,
    /// Minimum filtered travel-rate magnitude that counts as travel motion
    /// onset (revolutions per ms).
    pub motion_onset_rate_revs_per_ms: f32,
}

/// One heading plant identification burst measurement.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeadingPlantSample {
    /// Applied left/right differential command, in speed units (signed).
    pub differential_command: f32,
    /// Measured steady rolling yaw rate at that command (degrees per second,
    /// signed).
    pub yaw_rate_deg_per_s: f32,
}

/// Identified heading plant gain and the signed yaw-rate bias implied by the
/// opposite-differential bursts.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeadingPlantIdentification {
    /// Identified plant gain (deg/s per speed unit).
    pub gain: f32,
    /// Implied standing yaw-rate bias `(r+ + r−) / 2` (degrees per second).
    ///
    /// Zero when only one differential command sign was measured, because no
    /// opposite-sign pair exists to separate the plant slope from the bias.
    pub bias_deg_per_s: f32,
}

/// One body-motion sample captured after a calibration burst's brake command.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PostMotionRestSample {
    /// Burst window identifier; samples with the same value belong to one
    /// post-brake window.
    pub window_id: u8,
    /// Time elapsed since that burst's brake command, in milliseconds.
    pub since_brake_ms: u64,
    /// Gravity-referenced accelerometer residual norm, in g.
    pub accel_residual_g: f32,
    /// Raw gyro rate magnitude, in degrees per second.
    pub gyro_rate_dps: f32,
    /// DMP yaw relative to the window's first sample, in degrees.
    pub yaw_deg: f32,
}

/// Derived conservative straight heading loop gains.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeadingGainTuning {
    /// Proportional gain (speed units per degree).
    pub straight_imu_kp: f32,
    /// Integral gain (speed units per degree-second).
    pub straight_imu_ki: f32,
    /// Derivative gain (speed units per degree-second).
    pub straight_imu_kd: f32,
}

/// Predicted closed-loop response of the identified heading plant under a set
/// of gains.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HeadingPlantEstimate {
    /// Identified plant gain (deg/s per speed unit).
    pub plant_gain_deg_per_s_per_unit: f32,
    /// Predicted closed-loop damping ratio.
    pub damping_ratio: f32,
    /// Predicted closed-loop natural frequency (rad/s).
    pub natural_freq_rad_per_s: f32,
}

impl DriveTuning {
    /// Return this tuning with the static-rest derived values applied.
    #[must_use]
    pub const fn with_still_tuning(self, still: StillTuning) -> Self {
        let mut tuning = self;
        tuning.still_accel_residual_g = still.still_accel_residual_g;
        tuning.still_gyro_dps = still.still_gyro_dps;
        tuning.rest_delta_deg = still.rest_delta_deg;
        tuning
    }

    /// Return this tuning with the brake/stop derived values applied.
    #[must_use]
    pub const fn with_stop_tuning(self, stop: StopTuning) -> Self {
        let mut tuning = self;
        tuning.default_stop_time_ms = stop.default_stop_time_ms;
        tuning.min_stop_time_ms = stop.min_stop_time_ms;
        tuning.max_stop_time_ms = stop.max_stop_time_ms;
        tuning.min_stop_observe_rate_deg_per_ms = stop.min_stop_observe_rate_deg_per_ms;
        tuning.min_stop_observe_rate_revs_per_ms = stop.min_stop_observe_rate_revs_per_ms;
        tuning.fine_stop_observe_rate_deg_per_ms = stop.fine_stop_observe_rate_deg_per_ms;
        tuning
    }

    /// Return this tuning with the step/breakaway derived values applied.
    #[must_use]
    pub const fn with_motion_onset_tuning(self, onset: MotionOnsetTuning) -> Self {
        let mut tuning = self;
        tuning.motion_onset_rate_deg_per_ms = onset.motion_onset_rate_deg_per_ms;
        tuning.motion_onset_rate_revs_per_ms = onset.motion_onset_rate_revs_per_ms;
        tuning
    }

    /// Return this tuning with the heading plant derived gains applied.
    #[must_use]
    pub const fn with_heading_gain_tuning(self, heading: HeadingGainTuning) -> Self {
        let mut tuning = self;
        tuning.straight_imu_kp = heading.straight_imu_kp;
        tuning.straight_imu_ki = heading.straight_imu_ki;
        tuning.straight_imu_kd = heading.straight_imu_kd;
        tuning
    }
}

// ── Record ───────────────────────────────────────────────────────────────────

/// A versioned, checksummed per-robot drive tuning record.
///
/// Built with [`Self::new`], which validates the non-zero ids, the source floor
/// and every calibrated field's plausibility band, and normalises the step
/// effort ladder to the source floor. [`Self::encode`] writes the fixed
/// [`DRIVE_TUNING_RECORD_ENCODED_LEN`] bytes and [`Self::decode`] rejects every
/// malformed, unsupported, corrupt or implausible record.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DriveTuningRecord {
    /// Non-zero Calibration Run Id that produced this record.
    run_id: u32,
    /// Non-zero Motor Calibration Run Id whose floor the calibration consumed.
    source_motor_run_id: u32,
    /// Calibration Floor recorded from the source Motor Calibration Curve.
    source_motor_floor_percent: u8,
    /// Calibrated tuning normalised to the source motor floor.
    tuning: DriveTuning,
}

impl DriveTuningRecord {
    /// Build a record from the calibration run id, the source Motor Calibration
    /// run id/floor and the calibrated tuning.
    ///
    /// The input tuning's step effort ladder is ignored and re-derived from
    /// `source_motor_floor_percent` through
    /// [`DriveTuning::with_motor_floor`]; every other calibrated field is
    /// validated against its plausibility band.
    ///
    /// # Errors
    ///
    /// Returns [`RecordError::MissingRunId`] or
    /// [`RecordError::MissingSourceMotorRunId`] for a zero id,
    /// [`RecordError::SourceMotorFloorOutOfRange`] for a floor above 100, and
    /// the typed field errors for a non-finite or out-of-band calibrated value
    /// or inconsistent stop bounds/gates.
    pub fn new(
        run_id: u32,
        source_motor_run_id: u32,
        source_motor_floor_percent: u8,
        tuning: DriveTuning,
    ) -> Result<Self, RecordError> {
        if run_id == 0 {
            return Err(RecordError::MissingRunId);
        }
        if source_motor_run_id == 0 {
            return Err(RecordError::MissingSourceMotorRunId);
        }
        if source_motor_floor_percent > 100 {
            return Err(RecordError::SourceMotorFloorOutOfRange {
                found: source_motor_floor_percent,
            });
        }
        let tuning = tuning.with_motor_floor(Some(source_motor_floor_percent));
        validate_calibrated_tuning(tuning)?;
        Ok(Self {
            run_id,
            source_motor_run_id,
            source_motor_floor_percent,
            tuning,
        })
    }

    /// The Calibration Run Id of this record.
    #[must_use]
    pub const fn run_id(&self) -> u32 {
        self.run_id
    }

    /// The source Motor Calibration Run Id this record was calibrated against.
    #[must_use]
    pub const fn source_motor_run_id(&self) -> u32 {
        self.source_motor_run_id
    }

    /// The source Calibration Floor this record was calibrated against (whole
    /// percent).
    #[must_use]
    pub const fn source_motor_floor_percent(&self) -> u8 {
        self.source_motor_floor_percent
    }

    /// The calibrated tuning normalised to the source motor floor.
    #[must_use]
    pub const fn tuning(&self) -> DriveTuning {
        self.tuning
    }

    /// Whether the record is stale for a loaded Motor Calibration run id.
    ///
    /// A missing motor calibration (`None`) or a different run id is stale.
    #[must_use]
    pub const fn is_stale_for(&self, loaded_motor_run_id: Option<u32>) -> bool {
        match loaded_motor_run_id {
            Some(run_id) => run_id != self.source_motor_run_id,
            None => true,
        }
    }

    /// Resolve the tuning for the loaded motor calibration, or `None` when the
    /// record is stale.
    ///
    /// The step effort ladder is re-derived from the loaded floor when it is
    /// supplied, otherwise from the record's source floor.
    #[must_use]
    pub const fn resolve(
        &self,
        loaded_motor_run_id: Option<u32>,
        loaded_motor_floor_percent: Option<u8>,
    ) -> Option<DriveTuning> {
        if self.is_stale_for(loaded_motor_run_id) {
            return None;
        }
        let floor = match loaded_motor_floor_percent {
            Some(floor) => floor,
            None => self.source_motor_floor_percent,
        };
        Some(self.tuning.with_motor_floor(Some(floor)))
    }

    /// Encode the record into `out`, returning the bytes written.
    ///
    /// # Errors
    ///
    /// Returns [`EncodeError::BufferTooSmall`] when `out` is shorter than
    /// [`DRIVE_TUNING_RECORD_ENCODED_LEN`]. On success exactly that many bytes
    /// are written.
    pub fn encode(&self, out: &mut [u8]) -> Result<usize, EncodeError> {
        if out.len() < DRIVE_TUNING_RECORD_ENCODED_LEN {
            return Err(EncodeError::BufferTooSmall {
                needed: DRIVE_TUNING_RECORD_ENCODED_LEN,
            });
        }
        out[VERSION_OFFSET] = DRIVE_TUNING_RECORD_VERSION;
        out[LENGTH_OFFSET..LENGTH_OFFSET + 2].copy_from_slice(&RECORD_ENCODED_LEN_U16.to_le_bytes());
        out[RUN_ID_OFFSET..RUN_ID_OFFSET + 4].copy_from_slice(&self.run_id.to_le_bytes());
        out[SOURCE_MOTOR_RUN_ID_OFFSET..SOURCE_MOTOR_RUN_ID_OFFSET + 4]
            .copy_from_slice(&self.source_motor_run_id.to_le_bytes());
        out[SOURCE_MOTOR_FLOOR_OFFSET] = self.source_motor_floor_percent;

        let fields = [
            self.tuning.still_accel_residual_g,
            self.tuning.still_gyro_dps,
            self.tuning.rest_delta_deg,
            self.tuning.default_stop_time_ms,
            self.tuning.min_stop_time_ms,
            self.tuning.max_stop_time_ms,
            self.tuning.min_stop_observe_rate_deg_per_ms,
            self.tuning.min_stop_observe_rate_revs_per_ms,
            self.tuning.fine_stop_observe_rate_deg_per_ms,
            self.tuning.motion_onset_rate_deg_per_ms,
            self.tuning.motion_onset_rate_revs_per_ms,
            self.tuning.straight_imu_kp,
            self.tuning.straight_imu_ki,
            self.tuning.straight_imu_kd,
        ];
        for (index, field) in fields.iter().enumerate() {
            let offset = FIELDS_OFFSET + index * FIELD_ENCODED_LEN;
            out[offset..offset + FIELD_ENCODED_LEN].copy_from_slice(&field.to_bits().to_le_bytes());
        }
        let checksum = crc16(&out[..CHECKSUM_OFFSET]);
        out[CHECKSUM_OFFSET..DRIVE_TUNING_RECORD_ENCODED_LEN].copy_from_slice(&checksum.to_le_bytes());
        Ok(DRIVE_TUNING_RECORD_ENCODED_LEN)
    }

    /// Decode a record from exactly [`DRIVE_TUNING_RECORD_ENCODED_LEN`] bytes.
    ///
    /// # Errors
    ///
    /// Returns [`RecordError::Length`] for a wrong length,
    /// [`RecordError::UnsupportedVersion`] for an unknown format version,
    /// [`RecordError::LengthHeaderMismatch`] for a mismatched length header,
    /// [`RecordError::ChecksumMismatch`] for a corrupt payload,
    /// [`RecordError::MissingRunId`] / [`RecordError::MissingSourceMotorRunId`]
    /// for a zero id, [`RecordError::SourceMotorFloorOutOfRange`] for a floor
    /// above 100, and the typed field errors for a non-finite or out-of-band
    /// stored value or inconsistent stop bounds/gates. A rejected record is
    /// never partially decoded.
    pub fn decode(bytes: &[u8]) -> Result<Self, RecordError> {
        if bytes.len() != DRIVE_TUNING_RECORD_ENCODED_LEN {
            return Err(RecordError::Length { actual: bytes.len() });
        }
        let version = bytes[VERSION_OFFSET];
        if version != DRIVE_TUNING_RECORD_VERSION {
            return Err(RecordError::UnsupportedVersion { found: version });
        }
        let declared = u16_at(bytes, LENGTH_OFFSET);
        if declared != RECORD_ENCODED_LEN_U16 {
            return Err(RecordError::LengthHeaderMismatch {
                declared,
                expected: DRIVE_TUNING_RECORD_ENCODED_LEN,
            });
        }
        let expected = crc16(&bytes[..CHECKSUM_OFFSET]);
        let found = u16_at(bytes, CHECKSUM_OFFSET);
        if expected != found {
            return Err(RecordError::ChecksumMismatch { expected, found });
        }
        let run_id = u32_at(bytes, RUN_ID_OFFSET);
        if run_id == 0 {
            return Err(RecordError::MissingRunId);
        }
        let source_motor_run_id = u32_at(bytes, SOURCE_MOTOR_RUN_ID_OFFSET);
        if source_motor_run_id == 0 {
            return Err(RecordError::MissingSourceMotorRunId);
        }
        let source_motor_floor_percent = bytes[SOURCE_MOTOR_FLOOR_OFFSET];
        if source_motor_floor_percent > 100 {
            return Err(RecordError::SourceMotorFloorOutOfRange {
                found: source_motor_floor_percent,
            });
        }

        let mut fields = [0.0_f32; CALIBRATED_FIELD_COUNT];
        for (index, field) in fields.iter_mut().enumerate() {
            let offset = FIELDS_OFFSET + index * FIELD_ENCODED_LEN;
            *field = f32_at(bytes, offset);
        }
        let mut tuning = DriveTuning {
            still_accel_residual_g: fields[0],
            still_gyro_dps: fields[1],
            rest_delta_deg: fields[2],
            default_stop_time_ms: fields[3],
            min_stop_time_ms: fields[4],
            max_stop_time_ms: fields[5],
            min_stop_observe_rate_deg_per_ms: fields[6],
            min_stop_observe_rate_revs_per_ms: fields[7],
            fine_stop_observe_rate_deg_per_ms: fields[8],
            motion_onset_rate_deg_per_ms: fields[9],
            motion_onset_rate_revs_per_ms: fields[10],
            step_speed_start: STEP_SPEED_START,
            step_speed_min: STEP_SPEED_MIN,
            step_speed_max: STEP_SPEED_MAX,
            straight_imu_kp: fields[11],
            straight_imu_ki: fields[12],
            straight_imu_kd: fields[13],
        };
        validate_calibrated_tuning(tuning)?;
        tuning = tuning.with_motor_floor(Some(source_motor_floor_percent));
        Ok(Self {
            run_id,
            source_motor_run_id,
            source_motor_floor_percent,
            tuning,
        })
    }
}

/// Where a resolved [`DriveTuning`] came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DriveTuningSource {
    /// A valid calibrated record that matches the loaded motor calibration.
    Record,
    /// No valid record is loaded; compiled defaults are applied.
    Defaults,
    /// The record's source Motor Calibration run id differs from the loaded one;
    /// compiled defaults are applied.
    StaleMotorCalibration,
}

/// The applied tuning and its provenance.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ResolvedDriveTuning {
    /// The resolved tuning for the intents.
    pub tuning: DriveTuning,
    /// Where the tuning came from.
    pub source: DriveTuningSource,
}

/// Resolve the applied drive tuning from an optional loaded record and the
/// loaded Motor Calibration identity/floor.
///
/// A valid record whose source Motor Calibration run id matches the loaded run
/// id is used, with its step effort ladder re-derived from the loaded floor (or
/// the record's source floor when no floor is supplied). A missing record or a
/// stale record falls back to [`DriveTuning::DEFAULT`] with the loaded floor's
/// step ladder.
#[must_use]
pub const fn resolve_drive_tuning(
    record: Option<&DriveTuningRecord>,
    loaded_motor_run_id: Option<u32>,
    loaded_motor_floor_percent: Option<u8>,
) -> ResolvedDriveTuning {
    let defaults = DriveTuning::DEFAULT.with_motor_floor(loaded_motor_floor_percent);
    match record {
        None => ResolvedDriveTuning {
            tuning: defaults,
            source: DriveTuningSource::Defaults,
        },
        Some(record) => match record.resolve(loaded_motor_run_id, loaded_motor_floor_percent) {
            Some(tuning) => ResolvedDriveTuning {
                tuning,
                source: DriveTuningSource::Record,
            },
            None => ResolvedDriveTuning {
                tuning: defaults,
                source: DriveTuningSource::StaleMotorCalibration,
            },
        },
    }
}

// ── Bounded derivation functions ─────────────────────────────────────────────

/// Derive the stillness thresholds and rest yaw delta from rest-capture samples.
///
/// The same robust formula serves both the quiet motors-off static rest and the
/// post-motion **Braked Rest** windows measured after motion: the accelerometer
/// and gyro thresholds are `(median + 4 × MAD) × 1.5`, clamped to their
/// plausibility bands, and the rest yaw delta is `6 × MAD` of the yaw samples,
/// clamped to its plausibility band. The static capture is only the quiet lower
/// bound; [`derive_combined_still_tuning`] covers it with the post-motion rest.
/// Post-motion samples must carry yaw relative to the start of their own rest
/// window so the yaw statistic measures within-window jitter rather than the
/// heading changes between windows. Values are provisional.
///
/// # Errors
///
/// Returns [`DerivationError::InsufficientSamples`] /
/// [`DerivationError::TooManySamples`] when the sample count is outside
/// `MIN_REST_CAPTURE_SAMPLES..=MAX_REST_CAPTURE_SAMPLES`, or
/// [`DerivationError::NonFinite`] / [`DerivationError::OutOfRange`] for an
/// implausible sample.
pub fn derive_still_tuning(samples: &[RestCaptureSample]) -> Result<StillTuning, DerivationError> {
    ensure_sample_count(samples.len(), MIN_REST_CAPTURE_SAMPLES, MAX_REST_CAPTURE_SAMPLES)?;
    let mut accel = [0.0_f32; STAT_BUFFER_CAPACITY];
    let mut gyro = [0.0_f32; STAT_BUFFER_CAPACITY];
    let mut yaw = [0.0_f32; STAT_BUFFER_CAPACITY];
    for (index, sample) in samples.iter().enumerate() {
        check_input(
            TuningField::AccelResidualG,
            sample.accel_residual_g,
            0.0,
            MAX_REST_ACCEL_RESIDUAL_SAMPLE_G,
        )?;
        check_input(
            TuningField::GyroRateDps,
            sample.gyro_rate_dps,
            0.0,
            MAX_REST_GYRO_SAMPLE_DPS,
        )?;
        check_input(
            TuningField::YawDeg,
            sample.yaw_deg,
            -MAX_REST_YAW_SAMPLE_DEG,
            MAX_REST_YAW_SAMPLE_DEG,
        )?;
        accel[index] = sample.accel_residual_g;
        gyro[index] = sample.gyro_rate_dps;
        yaw[index] = sample.yaw_deg;
    }
    let len = samples.len();
    let mut buffer = [0.0_f32; STAT_BUFFER_CAPACITY];

    let accel_median = median(&accel[..len], &mut buffer);
    let accel_mad = mad(&accel[..len], accel_median, &mut buffer);
    let still_accel_residual_g = ((accel_median + STILL_STAT_MAD_MULTIPLE * accel_mad) * STILL_HEADROOM_MULTIPLE)
        .clamp(
            PLAUSIBLE_MIN_STILL_ACCEL_RESIDUAL_G,
            PLAUSIBLE_MAX_STILL_ACCEL_RESIDUAL_G,
        );

    let gyro_median = median(&gyro[..len], &mut buffer);
    let gyro_mad = mad(&gyro[..len], gyro_median, &mut buffer);
    let still_gyro_dps = ((gyro_median + STILL_STAT_MAD_MULTIPLE * gyro_mad) * STILL_HEADROOM_MULTIPLE)
        .clamp(PLAUSIBLE_MIN_STILL_GYRO_DPS, PLAUSIBLE_MAX_STILL_GYRO_DPS);

    let yaw_median = median(&yaw[..len], &mut buffer);
    let yaw_jitter = mad(&yaw[..len], yaw_median, &mut buffer);
    let rest_delta_deg =
        (yaw_jitter * REST_DELTA_JITTER_MULTIPLE).clamp(PLAUSIBLE_MIN_REST_DELTA_DEG, PLAUSIBLE_MAX_REST_DELTA_DEG);

    Ok(StillTuning {
        still_accel_residual_g,
        still_gyro_dps,
        rest_delta_deg,
    })
}

/// Derive the stillness thresholds and rest yaw delta from the post-brake body
/// motion sampled after a calibration burst.
///
/// Only the settled portion of each window ([`POST_MOTION_SETTLE_START_MS`]
/// through [`POST_MOTION_SETTLE_WINDOW_MS`] after the brake command) is rest:
/// the earlier samples are the braking/deceleration transient and are ignored so
/// they cannot inflate the threshold to something that accepts a moving robot.
/// The settled samples of all windows are pooled for the robust formula in
/// [`derive_still_tuning`] (per-window yaw relative to the settled start).
///
/// The accel and gyro thresholds additionally cover the **median of the
/// per-window settled peaks** times [`POST_MOTION_SETTLE_PEAK_HEADROOM`], so the
/// drive's rest check accepts the settle residual it sees from the start of its
/// 500 ms timeout, not only the quiescent tail, while one noisier moderate-stop
/// window cannot dominate the stored thresholds the way a bare per-field maximum
/// over all bursts did. A window whose settled peak is motion, not rest, is
/// rejected as contaminated ([`POST_MOTION_WINDOW_MAX_SETTLED_GYRO_DPS`],
/// [`POST_MOTION_WINDOW_MAX_SETTLED_ACCEL_RESIDUAL_G`]) instead of inflating the
/// thresholds, and at least [`MIN_POST_MOTION_SETTLE_WINDOWS`] windows must have
/// settled samples. A derived peak statistic whose headroom-covered value still
/// exceeds the plausibility ceiling is rejected as before. Values are
/// provisional.
///
/// # Errors
///
/// Returns [`DerivationError::InsufficientSamples`] when fewer than
/// [`MIN_REST_CAPTURE_SAMPLES`] settled samples exist,
/// [`DerivationError::InsufficientRestWindows`] when fewer than
/// [`MIN_POST_MOTION_SETTLE_WINDOWS`] windows have settled samples,
/// [`DerivationError::ContaminatedRestWindow`] when a window's settled peak is
/// motion rather than rest, the sample-count, non-finite or out-of-range errors
/// from [`derive_still_tuning`], or an [`DerivationError::OutOfRange`]
/// still-threshold error when the derived statistic is too large to be a rest
/// measurement.
pub fn derive_post_motion_still_tuning(samples: &[PostMotionRestSample]) -> Result<StillTuning, DerivationError> {
    derive_post_motion_still_tuning_with_min_windows(samples, MIN_POST_MOTION_SETTLE_WINDOWS)
}

/// Derive the stillness thresholds and rest yaw delta from the landing-like
/// forward stop burst's post-brake body motion.
///
/// The landing-like stop rolls straight at the Travel Landing's approach end
/// speed and brakes, so its settle is the primary input for the thresholds the
/// drive's Braked Rest check applies at a landing. It uses the same settled
/// portion ([`POST_MOTION_SETTLE_START_MS`] through
/// [`POST_MOTION_SETTLE_WINDOW_MS`]), robust formula, per-window settled-peak
/// cover with [`POST_MOTION_SETTLE_PEAK_HEADROOM`], per-window
/// motion-contamination rejection ([`POST_MOTION_WINDOW_MAX_SETTLED_GYRO_DPS`],
/// [`POST_MOTION_WINDOW_MAX_SETTLED_ACCEL_RESIDUAL_G`]) and plausibility bands
/// as [`derive_post_motion_still_tuning`], but accepts a single settled window
/// ([`MIN_LANDING_STOP_SETTLE_WINDOWS`]) because the procedure measures one
/// landing-like burst.
///
/// # Errors
///
/// Returns the sample-count, window-count, contaminated-window, non-finite or
/// out-of-range errors described by [`derive_post_motion_still_tuning`].
pub fn derive_landing_stop_still_tuning(samples: &[PostMotionRestSample]) -> Result<StillTuning, DerivationError> {
    derive_post_motion_still_tuning_with_min_windows(samples, MIN_LANDING_STOP_SETTLE_WINDOWS)
}

/// Shared post-motion derivation with an explicit minimum settled-window count.
fn derive_post_motion_still_tuning_with_min_windows(
    samples: &[PostMotionRestSample],
    min_windows: usize,
) -> Result<StillTuning, DerivationError> {
    ensure_sample_count(samples.len(), 1, MAX_REST_CAPTURE_SAMPLES)?;
    let mut settled = [RestCaptureSample {
        accel_residual_g: 0.0,
        gyro_rate_dps: 0.0,
        yaw_deg: 0.0,
    }; STAT_BUFFER_CAPACITY];
    let mut settled_count = 0usize;
    let mut window_ids = [0_u8; STAT_BUFFER_CAPACITY];
    let mut window_base_yaw = [0.0_f32; STAT_BUFFER_CAPACITY];
    let mut window_peak_accel = [0.0_f32; STAT_BUFFER_CAPACITY];
    let mut window_peak_gyro = [0.0_f32; STAT_BUFFER_CAPACITY];
    let mut window_count = 0usize;
    for sample in samples {
        check_input(
            TuningField::AccelResidualG,
            sample.accel_residual_g,
            0.0,
            MAX_REST_ACCEL_RESIDUAL_SAMPLE_G,
        )?;
        check_input(
            TuningField::GyroRateDps,
            sample.gyro_rate_dps,
            0.0,
            MAX_REST_GYRO_SAMPLE_DPS,
        )?;
        check_input(
            TuningField::YawDeg,
            sample.yaw_deg,
            -MAX_REST_YAW_SAMPLE_DEG,
            MAX_REST_YAW_SAMPLE_DEG,
        )?;
        if !(POST_MOTION_SETTLE_START_MS..=POST_MOTION_SETTLE_WINDOW_MS).contains(&sample.since_brake_ms) {
            continue;
        }
        let base_index = window_ids[..window_count]
            .iter()
            .position(|&id| id == sample.window_id)
            .unwrap_or_else(|| {
                let index = window_count;
                window_ids[index] = sample.window_id;
                window_base_yaw[index] = sample.yaw_deg;
                window_count += 1;
                index
            });
        settled[settled_count] = RestCaptureSample {
            accel_residual_g: sample.accel_residual_g,
            gyro_rate_dps: sample.gyro_rate_dps,
            yaw_deg: sample.yaw_deg - window_base_yaw[base_index],
        };
        settled_count += 1;
        window_peak_accel[base_index] = window_peak_accel[base_index].max(sample.accel_residual_g);
        window_peak_gyro[base_index] = window_peak_gyro[base_index].max(sample.gyro_rate_dps);
    }
    if settled_count < MIN_REST_CAPTURE_SAMPLES {
        return Err(DerivationError::InsufficientSamples {
            required: MIN_REST_CAPTURE_SAMPLES,
            found: settled_count,
        });
    }
    reject_contaminated_windows(&window_peak_accel[..window_count], &window_peak_gyro[..window_count])?;
    if window_count < min_windows {
        return Err(DerivationError::InsufficientRestWindows {
            required: min_windows,
            found: window_count,
        });
    }
    let robust = derive_still_tuning(&settled[..settled_count])?;
    let accel_cover = median_window_peak_cover(&window_peak_accel[..window_count]);
    let gyro_cover = median_window_peak_cover(&window_peak_gyro[..window_count]);
    if !accel_cover.is_finite() {
        return Err(DerivationError::NonFinite {
            field: TuningField::StillAccelResidualG,
        });
    }
    if accel_cover > PLAUSIBLE_MAX_STILL_ACCEL_RESIDUAL_G {
        return Err(DerivationError::OutOfRange {
            field: TuningField::StillAccelResidualG,
        });
    }
    if !gyro_cover.is_finite() {
        return Err(DerivationError::NonFinite {
            field: TuningField::StillGyroDps,
        });
    }
    if gyro_cover > PLAUSIBLE_MAX_STILL_GYRO_DPS {
        return Err(DerivationError::OutOfRange {
            field: TuningField::StillGyroDps,
        });
    }
    Ok(StillTuning {
        still_accel_residual_g: robust.still_accel_residual_g.max(accel_cover).clamp(
            PLAUSIBLE_MIN_STILL_ACCEL_RESIDUAL_G,
            PLAUSIBLE_MAX_STILL_ACCEL_RESIDUAL_G,
        ),
        still_gyro_dps: robust
            .still_gyro_dps
            .max(gyro_cover)
            .clamp(PLAUSIBLE_MIN_STILL_GYRO_DPS, PLAUSIBLE_MAX_STILL_GYRO_DPS),
        rest_delta_deg: robust.rest_delta_deg,
    })
}

/// Reject any post-motion window whose settled peak is motion, not rest.
///
/// A window above either documented contamination bound
/// ([`POST_MOTION_WINDOW_MAX_SETTLED_ACCEL_RESIDUAL_G`],
/// [`POST_MOTION_WINDOW_MAX_SETTLED_GYRO_DPS`]) fails the derivation with a
/// [`DerivationError::ContaminatedRestWindow`] naming the field instead of being
/// averaged into a threshold that would accept a moving robot.
fn reject_contaminated_windows(window_peak_accel: &[f32], window_peak_gyro: &[f32]) -> Result<(), DerivationError> {
    for (accel, gyro) in window_peak_accel.iter().zip(window_peak_gyro.iter()) {
        if *accel > POST_MOTION_WINDOW_MAX_SETTLED_ACCEL_RESIDUAL_G {
            return Err(DerivationError::ContaminatedRestWindow {
                field: TuningField::StillAccelResidualG,
            });
        }
        if *gyro > POST_MOTION_WINDOW_MAX_SETTLED_GYRO_DPS {
            return Err(DerivationError::ContaminatedRestWindow {
                field: TuningField::StillGyroDps,
            });
        }
    }
    Ok(())
}

/// Median of the per-window settled peaks times
/// [`POST_MOTION_SETTLE_PEAK_HEADROOM`].
fn median_window_peak_cover(window_peaks: &[f32]) -> f32 {
    let mut buffer = [0.0_f32; STAT_BUFFER_CAPACITY];
    median(window_peaks, &mut buffer) * POST_MOTION_SETTLE_PEAK_HEADROOM
}

/// Derive the stillness thresholds and rest yaw delta from the static-rest
/// capture covered by measured post-motion Braked Rest windows.
///
/// The static capture uses [`derive_still_tuning`]'s robust formula and the
/// moderate-stop post-brake windows use [`derive_post_motion_still_tuning`];
/// the result is the per-field maximum through [`StillTuning::covering`], so a
/// quiet static capture never lowers a threshold below what a real stop needs
/// and a noisy post-motion sample never lowers the static bound. Values are
/// provisional.
///
/// # Errors
///
/// Returns the sample-count, non-finite or out-of-range errors from either
/// derivation.
pub fn derive_combined_still_tuning(
    static_samples: &[RestCaptureSample],
    post_motion_samples: &[PostMotionRestSample],
) -> Result<StillTuning, DerivationError> {
    let static_still = derive_still_tuning(static_samples)?;
    let post_motion_still = derive_post_motion_still_tuning(post_motion_samples)?;
    Ok(static_still.covering(post_motion_still))
}

/// Derive the stop-time default/limits and stop-observation gates from
/// brake/stop measurements.
///
/// The default stopping time is the median of the measured stop times clamped
/// to the default band; the minimum and maximum are fixed ratios of the default
/// (`MIN_STOP_TIME_MS / DEFAULT_STOP_TIME_MS` and `MAX_STOP_TIME_MS /
/// DEFAULT_STOP_TIME_MS`) within the plausible floors/ceilings. The rotation
/// observe gate is a fixed ratio of the median brake rate, with the fine and
/// travel gates fixed fractions of it. Values are provisional.
///
/// # Errors
///
/// Returns the sample-count, non-finite or out-of-range errors for an empty,
/// oversized or implausible measurement; a brake sample whose stop time differs
/// from `rest_delta / brake_rate` by more than 25 % is rejected as out of
/// range.
pub fn derive_stop_tuning(samples: &[BrakeStopSample]) -> Result<StopTuning, DerivationError> {
    ensure_sample_count(samples.len(), 1, MAX_BRAKE_STOP_SAMPLES)?;
    let mut stop_times = [0.0_f32; STAT_BUFFER_CAPACITY];
    let mut brake_rates = [0.0_f32; STAT_BUFFER_CAPACITY];
    for (index, sample) in samples.iter().enumerate() {
        let brake_rate = sample.brake_rate_deg_per_ms.abs();
        check_input(
            TuningField::BrakeRateDegPerMs,
            brake_rate,
            MIN_MEASURED_BRAKE_RATE_DEG_PER_MS,
            MAX_MEASURED_BRAKE_RATE_DEG_PER_MS,
        )?;
        let rest_delta = sample.rest_delta_deg.abs();
        check_input(
            TuningField::BrakeRestDeltaDeg,
            rest_delta,
            MIN_MEASURED_BRAKE_REST_DELTA_DEG,
            MAX_MEASURED_BRAKE_REST_DELTA_DEG,
        )?;
        check_input(
            TuningField::BrakeStopTimeMs,
            sample.stop_time_ms,
            MIN_STOP_TIME_PLAUSIBLE_MS,
            MAX_STOP_TIME_PLAUSIBLE_MS,
        )?;
        let signed_stop_time = sample.rest_delta_deg / sample.brake_rate_deg_per_ms;
        if !signed_stop_time.is_finite()
            || !(MIN_STOP_TIME_PLAUSIBLE_MS..=MAX_STOP_TIME_PLAUSIBLE_MS).contains(&signed_stop_time)
        {
            return Err(DerivationError::OutOfRange {
                field: TuningField::BrakeStopTimeMs,
            });
        }
        if (sample.stop_time_ms - signed_stop_time).abs() > signed_stop_time * BRAKE_STOP_TIME_CONSISTENCY_RATIO {
            return Err(DerivationError::OutOfRange {
                field: TuningField::BrakeStopTimeMs,
            });
        }
        stop_times[index] = sample.stop_time_ms;
        brake_rates[index] = brake_rate;
    }
    let len = samples.len();
    let mut buffer = [0.0_f32; STAT_BUFFER_CAPACITY];
    let default_raw = median(&stop_times[..len], &mut buffer);
    let default_stop_time_ms = default_raw.clamp(MIN_DEFAULT_STOP_TIME_MS, MAX_DEFAULT_STOP_TIME_MS);
    let min_stop_time_ms = (default_stop_time_ms * STOP_TIME_MIN_RATIO).max(MIN_STOP_TIME_PLAUSIBLE_MS);
    let max_stop_time_ms = (default_stop_time_ms * STOP_TIME_MAX_RATIO).min(MAX_STOP_TIME_PLAUSIBLE_MS);

    let brake_rate_median = median(&brake_rates[..len], &mut buffer);
    let rotation_gate = (brake_rate_median * STOP_OBSERVE_RATE_RATIO).clamp(
        PLAUSIBLE_MIN_STOP_OBSERVE_RATE_DEG_PER_MS,
        PLAUSIBLE_MAX_STOP_OBSERVE_RATE_DEG_PER_MS,
    );
    let fine_stop_observe_rate_deg_per_ms = (rotation_gate * FINE_STOP_OBSERVE_RATE_RATIO)
        .clamp(PLAUSIBLE_MIN_FINE_STOP_OBSERVE_RATE_DEG_PER_MS, rotation_gate);
    let min_stop_observe_rate_revs_per_ms = (rotation_gate * TRAVEL_STOP_OBSERVE_RATE_RATIO).clamp(
        PLAUSIBLE_MIN_STOP_OBSERVE_RATE_REVS_PER_MS,
        PLAUSIBLE_MAX_STOP_OBSERVE_RATE_REVS_PER_MS,
    );

    Ok(StopTuning {
        default_stop_time_ms,
        min_stop_time_ms,
        max_stop_time_ms,
        min_stop_observe_rate_deg_per_ms: rotation_gate,
        min_stop_observe_rate_revs_per_ms,
        fine_stop_observe_rate_deg_per_ms,
    })
}

/// Derive the motion-onset gates from step/breakaway burst measurements.
///
/// The rotation gate is a fixed ratio of the median onset rate clamped to its
/// band; the travel gate is a fixed fraction of the rotation gate clamped to
/// its band. The effort ladder is not derived here: it comes from the loaded
/// Motor Calibration Curve floor through [`DriveTuning::with_motor_floor`].
/// Values are provisional.
///
/// # Errors
///
/// Returns the sample-count, non-finite or out-of-range errors for an empty,
/// oversized or implausible measurement.
pub fn derive_motion_onset_tuning(samples: &[StepBurstSample]) -> Result<MotionOnsetTuning, DerivationError> {
    ensure_sample_count(samples.len(), 1, MAX_STEP_BURST_SAMPLES)?;
    let mut onset_rates = [0.0_f32; STAT_BUFFER_CAPACITY];
    for (index, sample) in samples.iter().enumerate() {
        if sample.effort_percent == 0 || sample.effort_percent > 100 {
            return Err(DerivationError::OutOfRange {
                field: TuningField::StepEffortPercent,
            });
        }
        check_input(
            TuningField::StepOnsetDelayMs,
            sample.onset_delay_ms,
            0.0,
            MAX_STEP_ONSET_DELAY_MS,
        )?;
        check_input(
            TuningField::StepOnsetRateDegPerMs,
            sample.onset_rate_deg_per_ms,
            MIN_STEP_ONSET_RATE_DEG_PER_MS,
            MAX_STEP_ONSET_RATE_DEG_PER_MS,
        )?;
        check_input(
            TuningField::StepRestDeltaDeg,
            sample.rest_delta_deg.abs(),
            MIN_STEP_REST_DELTA_DEG,
            MAX_STEP_REST_DELTA_DEG,
        )?;
        onset_rates[index] = sample.onset_rate_deg_per_ms;
    }
    let len = samples.len();
    let mut buffer = [0.0_f32; STAT_BUFFER_CAPACITY];
    let onset_rate_median = median(&onset_rates[..len], &mut buffer);
    let motion_onset_rate_deg_per_ms = (onset_rate_median * MOTION_ONSET_RATE_RATIO).clamp(
        PLAUSIBLE_MIN_MOTION_ONSET_RATE_DEG_PER_MS,
        PLAUSIBLE_MAX_MOTION_ONSET_RATE_DEG_PER_MS,
    );
    let motion_onset_rate_revs_per_ms = (motion_onset_rate_deg_per_ms * TRAVEL_MOTION_ONSET_RATE_RATIO).clamp(
        PLAUSIBLE_MIN_MOTION_ONSET_RATE_REVS_PER_MS,
        PLAUSIBLE_MAX_MOTION_ONSET_RATE_REVS_PER_MS,
    );
    Ok(MotionOnsetTuning {
        motion_onset_rate_deg_per_ms,
        motion_onset_rate_revs_per_ms,
    })
}

/// Identifies the heading plant gain and implied yaw bias from heading plant
/// burst measurements.
///
/// With both differential command signs present, the signed yaw rates pair as
/// `plant × differential + bias`, so the plant is the slope between the two
/// signs' median responses and commands,
/// `|r+ − r−| / |d+ − d−|` (deg/s per speed unit), and the implied standing
/// bias is `(r+ + r−) / 2` (deg/s). A standing yaw bias therefore does not
/// distort the plant or reject a valid pair; only a pair whose median responses
/// do not straddle zero (the bias dominates or one burst did not respond in the
/// opposite direction) or whose samples disagree on the response direction is
/// rejected. With only one command sign present the bias cannot be separated,
/// so the gain falls back to the median of `|yaw_rate| / |differential|` and
/// the reported bias is zero. For a symmetric pair the slope equals the mean of
/// the magnitudes, so accepted-pair gains are unchanged.
///
/// # Errors
///
/// Returns the sample-count, non-finite or out-of-range errors for an empty,
/// oversized or implausible measurement, [`DerivationError::OutOfRange`] for a
/// derived gain outside the plausibility band, or
/// [`DerivationError::HeadingPlantNotOpposite`] when the responses do not
/// oppose the commands consistently.
pub fn identify_heading_plant(samples: &[HeadingPlantSample]) -> Result<HeadingPlantIdentification, DerivationError> {
    ensure_sample_count(samples.len(), 1, MAX_HEADING_PLANT_SAMPLES)?;
    let mut gains = [0.0_f32; STAT_BUFFER_CAPACITY];
    let mut positive_rates = [0.0_f32; STAT_BUFFER_CAPACITY];
    let mut negative_rates = [0.0_f32; STAT_BUFFER_CAPACITY];
    let mut positive_commands = [0.0_f32; STAT_BUFFER_CAPACITY];
    let mut negative_commands = [0.0_f32; STAT_BUFFER_CAPACITY];
    let mut positive_count = 0usize;
    let mut negative_count = 0usize;
    let mut response_sign: Option<bool> = None;
    for (index, sample) in samples.iter().enumerate() {
        let command = sample.differential_command.abs();
        check_input(
            TuningField::HeadingDifferentialCommand,
            command,
            MIN_HEADING_DIFFERENTIAL_COMMAND,
            MAX_HEADING_DIFFERENTIAL_COMMAND,
        )?;
        let yaw_rate = sample.yaw_rate_deg_per_s.abs();
        check_input(
            TuningField::HeadingYawRateDegPerS,
            yaw_rate,
            MIN_HEADING_YAW_RATE_DEG_PER_S,
            MAX_HEADING_YAW_RATE_DEG_PER_S,
        )?;
        let direction = sample.yaw_rate_deg_per_s * sample.differential_command > 0.0;
        match response_sign {
            Some(expected) if expected != direction => {
                return Err(DerivationError::HeadingPlantNotOpposite);
            }
            Some(_) => {}
            None => response_sign = Some(direction),
        }
        gains[index] = yaw_rate / command;
        if sample.differential_command > 0.0 {
            positive_rates[positive_count] = sample.yaw_rate_deg_per_s;
            positive_commands[positive_count] = sample.differential_command;
            positive_count += 1;
        } else {
            negative_rates[negative_count] = sample.yaw_rate_deg_per_s;
            negative_commands[negative_count] = sample.differential_command;
            negative_count += 1;
        }
    }
    let len = samples.len();
    let mut buffer = [0.0_f32; STAT_BUFFER_CAPACITY];
    if positive_count > 0 && negative_count > 0 {
        let positive_rate = median(&positive_rates[..positive_count], &mut buffer);
        let negative_rate = median(&negative_rates[..negative_count], &mut buffer);
        if positive_rate * negative_rate >= 0.0 {
            return Err(DerivationError::HeadingPlantNotOpposite);
        }
        let positive_command = median(&positive_commands[..positive_count], &mut buffer);
        let negative_command = median(&negative_commands[..negative_count], &mut buffer);
        let command_span = (positive_command - negative_command).abs();
        if command_span <= 0.0 || !command_span.is_finite() {
            return Err(DerivationError::HeadingPlantNotOpposite);
        }
        let gain = (positive_rate - negative_rate).abs() / command_span;
        check_input(
            TuningField::HeadingPlantGain,
            gain,
            MIN_HEADING_PLANT_GAIN,
            MAX_HEADING_PLANT_GAIN,
        )?;
        return Ok(HeadingPlantIdentification {
            gain,
            bias_deg_per_s: positive_rate.midpoint(negative_rate),
        });
    }
    let median_gain = median(&gains[..len], &mut buffer);
    check_input(
        TuningField::HeadingPlantGain,
        median_gain,
        MIN_HEADING_PLANT_GAIN,
        MAX_HEADING_PLANT_GAIN,
    )?;
    Ok(HeadingPlantIdentification {
        gain: median_gain,
        bias_deg_per_s: 0.0,
    })
}

/// Identifies the heading plant gain from heading plant burst measurements.
///
/// Returns [`identify_heading_plant`]'s gain (deg/s per speed unit).
///
/// # Errors
///
/// Returns the sample-count, non-finite or out-of-range errors for an empty,
/// oversized or implausible measurement, or
/// [`DerivationError::HeadingPlantNotOpposite`] when the responses do not
/// oppose the commands consistently.
pub fn derive_heading_plant_gain(samples: &[HeadingPlantSample]) -> Result<f32, DerivationError> {
    Ok(identify_heading_plant(samples)?.gain)
}

/// Apply the fixed heading loop-shaping formulas to an identified plant gain.
///
/// With `k` the plant gain in (deg/s) per speed unit, the closed-loop
/// characteristic under the proportional-integral-derivative law is
/// `(1 + k·KD)·s² + k·KP·s + k·KI = 0`. The fixed design targets a damping ratio
/// of [`HEADING_LOOP_DAMPING`] and natural frequency of
/// [`HEADING_LOOP_NATURAL_FREQ_RAD_PER_S`], with a fixed derivative share
/// [`HEADING_LOOP_DERIVATIVE_RATIO`], giving
/// `KP = 2·ζ·ωn·(1 + r)/k`, `KI = ωn²·(1 + r)/k` and `KD = r/k`, each clamped
/// to its conservative plausibility band. Values are provisional.
///
/// # Errors
///
/// Returns [`DerivationError::NonFinite`] or [`DerivationError::OutOfRange`]
/// when `plant_gain_deg_per_s_per_unit` is not a plausible plant gain.
pub fn heading_gains_for_plant(plant_gain_deg_per_s_per_unit: f32) -> Result<HeadingGainTuning, DerivationError> {
    check_input(
        TuningField::HeadingPlantGain,
        plant_gain_deg_per_s_per_unit,
        MIN_HEADING_PLANT_GAIN,
        MAX_HEADING_PLANT_GAIN,
    )?;
    let derivative_scale = 1.0 + HEADING_LOOP_DERIVATIVE_RATIO;
    let kp = (2.0 * HEADING_LOOP_DAMPING * HEADING_LOOP_NATURAL_FREQ_RAD_PER_S * derivative_scale
        / plant_gain_deg_per_s_per_unit)
        .clamp(PLAUSIBLE_MIN_STRAIGHT_IMU_KP, PLAUSIBLE_MAX_STRAIGHT_IMU_KP);
    let ki = (HEADING_LOOP_NATURAL_FREQ_RAD_PER_S * HEADING_LOOP_NATURAL_FREQ_RAD_PER_S * derivative_scale
        / plant_gain_deg_per_s_per_unit)
        .clamp(PLAUSIBLE_MIN_STRAIGHT_IMU_KI, PLAUSIBLE_MAX_STRAIGHT_IMU_KI);
    let kd = (HEADING_LOOP_DERIVATIVE_RATIO / plant_gain_deg_per_s_per_unit)
        .clamp(PLAUSIBLE_MIN_STRAIGHT_IMU_KD, PLAUSIBLE_MAX_STRAIGHT_IMU_KD);
    Ok(HeadingGainTuning {
        straight_imu_kp: kp,
        straight_imu_ki: ki,
        straight_imu_kd: kd,
    })
}

/// Derive conservative straight heading gains from heading plant burst
/// measurements.
///
/// # Errors
///
/// Returns the sample-count, non-finite or out-of-range error when the
/// measurements are missing, oversized or implausible.
pub fn derive_heading_gains(samples: &[HeadingPlantSample]) -> Result<HeadingGainTuning, DerivationError> {
    let plant_gain = derive_heading_plant_gain(samples)?;
    heading_gains_for_plant(plant_gain)
}

impl HeadingGainTuning {
    /// Validate that the gains are finite and inside their plausibility bands.
    ///
    /// # Errors
    ///
    /// Returns [`DerivationError::NonFinite`] or
    /// [`DerivationError::OutOfRange`] for the offending gain.
    pub fn validate(self) -> Result<(), DerivationError> {
        check_input(
            TuningField::StraightImuKp,
            self.straight_imu_kp,
            PLAUSIBLE_MIN_STRAIGHT_IMU_KP,
            PLAUSIBLE_MAX_STRAIGHT_IMU_KP,
        )?;
        check_input(
            TuningField::StraightImuKi,
            self.straight_imu_ki,
            PLAUSIBLE_MIN_STRAIGHT_IMU_KI,
            PLAUSIBLE_MAX_STRAIGHT_IMU_KI,
        )?;
        check_input(
            TuningField::StraightImuKd,
            self.straight_imu_kd,
            PLAUSIBLE_MIN_STRAIGHT_IMU_KD,
            PLAUSIBLE_MAX_STRAIGHT_IMU_KD,
        )?;
        Ok(())
    }

    /// Predict the closed-loop damping ratio and natural frequency of the
    /// identified plant under these gains.
    ///
    /// # Errors
    ///
    /// Returns [`DerivationError::InconsistentHeadingGains`] when the plant or
    /// gains cannot produce a finite, positive second-order response.
    pub fn predicted_closed_loop(
        self,
        plant_gain_deg_per_s_per_unit: f32,
    ) -> Result<HeadingPlantEstimate, DerivationError> {
        self.validate()?;
        check_input(
            TuningField::HeadingPlantGain,
            plant_gain_deg_per_s_per_unit,
            MIN_HEADING_PLANT_GAIN,
            MAX_HEADING_PLANT_GAIN,
        )?;
        let a2 = 1.0 + plant_gain_deg_per_s_per_unit * self.straight_imu_kd;
        let ku = plant_gain_deg_per_s_per_unit * self.straight_imu_ki;
        if !a2.is_finite() || a2 <= 0.0 || !ku.is_finite() || ku <= 0.0 {
            return Err(DerivationError::InconsistentHeadingGains);
        }
        let omega_sq = ku / a2;
        if !omega_sq.is_finite() || omega_sq <= 0.0 {
            return Err(DerivationError::InconsistentHeadingGains);
        }
        let natural_freq_rad_per_s = sqrtf(omega_sq);
        let denominator = 2.0 * sqrtf(a2 * ku);
        if !denominator.is_finite() || denominator <= 0.0 {
            return Err(DerivationError::InconsistentHeadingGains);
        }
        let damping_ratio = plant_gain_deg_per_s_per_unit * self.straight_imu_kp / denominator;
        if !natural_freq_rad_per_s.is_finite() || !damping_ratio.is_finite() {
            return Err(DerivationError::InconsistentHeadingGains);
        }
        Ok(HeadingPlantEstimate {
            plant_gain_deg_per_s_per_unit,
            damping_ratio,
            natural_freq_rad_per_s,
        })
    }
}

/// Verify the derived heading gains against the identified plant.
///
/// The procedure's verification predicate: the predicted closed-loop damping
/// ratio must be at least [`MIN_VERIFIED_DAMPING_RATIO`], and the predicted
/// natural frequency must be inside
/// [`MIN_VERIFIED_NATURAL_FREQ_RAD_PER_S`]..=[`MAX_VERIFIED_NATURAL_FREQ_RAD_PER_S`].
///
/// # Errors
///
/// Returns the prediction errors, [`DerivationError::DampingBelowMinimum`] or
/// [`DerivationError::ResponseOutsideBounds`] when the predicate fails.
pub fn verify_heading_gains(
    gains: HeadingGainTuning,
    plant_gain_deg_per_s_per_unit: f32,
) -> Result<HeadingPlantEstimate, DerivationError> {
    let estimate = gains.predicted_closed_loop(plant_gain_deg_per_s_per_unit)?;
    if estimate.damping_ratio < MIN_VERIFIED_DAMPING_RATIO {
        return Err(DerivationError::DampingBelowMinimum {
            damping_ratio: estimate.damping_ratio,
        });
    }
    if !(MIN_VERIFIED_NATURAL_FREQ_RAD_PER_S..=MAX_VERIFIED_NATURAL_FREQ_RAD_PER_S)
        .contains(&estimate.natural_freq_rad_per_s)
    {
        return Err(DerivationError::ResponseOutsideBounds {
            natural_freq_rad_per_s: estimate.natural_freq_rad_per_s,
        });
    }
    Ok(estimate)
}

// ── Shared validation and robust statistics ──────────────────────────────────

/// Check a derived `DriveTuning` field against a plausibility band for the
/// record.
fn check_record_field(field: TuningField, value: f32, min: f32, max: f32) -> Result<(), RecordError> {
    if !value.is_finite() {
        return Err(RecordError::NonFinite { field });
    }
    if !(min..=max).contains(&value) {
        return Err(RecordError::OutOfRange { field });
    }
    Ok(())
}

/// Validate every calibrated field of a tuning for the record.
fn validate_calibrated_tuning(tuning: DriveTuning) -> Result<(), RecordError> {
    check_record_field(
        TuningField::StillAccelResidualG,
        tuning.still_accel_residual_g,
        PLAUSIBLE_MIN_STILL_ACCEL_RESIDUAL_G,
        PLAUSIBLE_MAX_STILL_ACCEL_RESIDUAL_G,
    )?;
    check_record_field(
        TuningField::StillGyroDps,
        tuning.still_gyro_dps,
        PLAUSIBLE_MIN_STILL_GYRO_DPS,
        PLAUSIBLE_MAX_STILL_GYRO_DPS,
    )?;
    check_record_field(
        TuningField::RestDeltaDeg,
        tuning.rest_delta_deg,
        PLAUSIBLE_MIN_REST_DELTA_DEG,
        PLAUSIBLE_MAX_REST_DELTA_DEG,
    )?;
    check_record_field(
        TuningField::DefaultStopTimeMs,
        tuning.default_stop_time_ms,
        MIN_DEFAULT_STOP_TIME_MS,
        MAX_DEFAULT_STOP_TIME_MS,
    )?;
    check_record_field(
        TuningField::MinStopTimeMs,
        tuning.min_stop_time_ms,
        MIN_STOP_TIME_PLAUSIBLE_MS,
        MAX_STOP_TIME_PLAUSIBLE_MS,
    )?;
    check_record_field(
        TuningField::MaxStopTimeMs,
        tuning.max_stop_time_ms,
        MIN_STOP_TIME_PLAUSIBLE_MS,
        MAX_STOP_TIME_PLAUSIBLE_MS,
    )?;
    if tuning.min_stop_time_ms > tuning.default_stop_time_ms || tuning.default_stop_time_ms > tuning.max_stop_time_ms {
        return Err(RecordError::InconsistentStopTimes);
    }
    check_record_field(
        TuningField::MinStopObserveRateDegPerMs,
        tuning.min_stop_observe_rate_deg_per_ms,
        PLAUSIBLE_MIN_STOP_OBSERVE_RATE_DEG_PER_MS,
        PLAUSIBLE_MAX_STOP_OBSERVE_RATE_DEG_PER_MS,
    )?;
    check_record_field(
        TuningField::MinStopObserveRateRevsPerMs,
        tuning.min_stop_observe_rate_revs_per_ms,
        PLAUSIBLE_MIN_STOP_OBSERVE_RATE_REVS_PER_MS,
        PLAUSIBLE_MAX_STOP_OBSERVE_RATE_REVS_PER_MS,
    )?;
    check_record_field(
        TuningField::FineStopObserveRateDegPerMs,
        tuning.fine_stop_observe_rate_deg_per_ms,
        PLAUSIBLE_MIN_FINE_STOP_OBSERVE_RATE_DEG_PER_MS,
        PLAUSIBLE_MAX_STOP_OBSERVE_RATE_DEG_PER_MS,
    )?;
    if tuning.fine_stop_observe_rate_deg_per_ms > tuning.min_stop_observe_rate_deg_per_ms {
        return Err(RecordError::FineStopGateAboveRotationGate);
    }
    check_record_field(
        TuningField::MotionOnsetRateDegPerMs,
        tuning.motion_onset_rate_deg_per_ms,
        PLAUSIBLE_MIN_MOTION_ONSET_RATE_DEG_PER_MS,
        PLAUSIBLE_MAX_MOTION_ONSET_RATE_DEG_PER_MS,
    )?;
    check_record_field(
        TuningField::MotionOnsetRateRevsPerMs,
        tuning.motion_onset_rate_revs_per_ms,
        PLAUSIBLE_MIN_MOTION_ONSET_RATE_REVS_PER_MS,
        PLAUSIBLE_MAX_MOTION_ONSET_RATE_REVS_PER_MS,
    )?;
    check_record_field(
        TuningField::StraightImuKp,
        tuning.straight_imu_kp,
        PLAUSIBLE_MIN_STRAIGHT_IMU_KP,
        PLAUSIBLE_MAX_STRAIGHT_IMU_KP,
    )?;
    check_record_field(
        TuningField::StraightImuKi,
        tuning.straight_imu_ki,
        PLAUSIBLE_MIN_STRAIGHT_IMU_KI,
        PLAUSIBLE_MAX_STRAIGHT_IMU_KI,
    )?;
    check_record_field(
        TuningField::StraightImuKd,
        tuning.straight_imu_kd,
        PLAUSIBLE_MIN_STRAIGHT_IMU_KD,
        PLAUSIBLE_MAX_STRAIGHT_IMU_KD,
    )?;
    Ok(())
}

/// Check a sample count against the bounded derivation limits.
const fn ensure_sample_count(found: usize, minimum: usize, maximum: usize) -> Result<(), DerivationError> {
    if found < minimum {
        return Err(DerivationError::InsufficientSamples {
            required: minimum,
            found,
        });
    }
    if found > maximum {
        return Err(DerivationError::TooManySamples { maximum, found });
    }
    Ok(())
}

/// Check one input measurement is finite and inside an inclusive range.
fn check_input(field: TuningField, value: f32, min: f32, max: f32) -> Result<(), DerivationError> {
    if !value.is_finite() {
        return Err(DerivationError::NonFinite { field });
    }
    if !(min..=max).contains(&value) {
        return Err(DerivationError::OutOfRange { field });
    }
    Ok(())
}

/// Sort a small finite float slice ascending in place.
fn sort_ascending(values: &mut [f32]) {
    for index in 1..values.len() {
        let mut current = index;
        while current > 0 && values[current - 1] > values[current] {
            values.swap(current - 1, current);
            current -= 1;
        }
    }
}

/// Median of an ascending finite float slice (average of the middle pair when
/// the count is even).
const fn median_sorted(sorted: &[f32]) -> f32 {
    let middle = sorted.len() / 2;
    if sorted.len().is_multiple_of(2) {
        sorted[middle - 1].midpoint(sorted[middle])
    } else {
        sorted[middle]
    }
}

/// Median of a finite float slice, using `buffer` for the bounded sort copy.
fn median(values: &[f32], buffer: &mut [f32]) -> f32 {
    let len = values.len();
    for (slot, value) in buffer.iter_mut().zip(values.iter()) {
        *slot = *value;
    }
    sort_ascending(&mut buffer[..len]);
    median_sorted(&buffer[..len])
}

/// Median absolute deviation from `center` of a finite float slice, using
/// `buffer` for the bounded sort copy.
fn mad(values: &[f32], center: f32, buffer: &mut [f32]) -> f32 {
    let len = values.len();
    for (slot, value) in buffer.iter_mut().zip(values.iter()) {
        *slot = (*value - center).abs();
    }
    sort_ascending(&mut buffer[..len]);
    median_sorted(&buffer[..len])
}

/// Read a little-endian `u16` at `offset`.
const fn u16_at(bytes: &[u8], offset: usize) -> u16 {
    u16::from_le_bytes([bytes[offset], bytes[offset + 1]])
}

/// Read a little-endian `u32` at `offset`.
const fn u32_at(bytes: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes([bytes[offset], bytes[offset + 1], bytes[offset + 2], bytes[offset + 3]])
}

/// Read a little-endian `f32` bit pattern at `offset`.
const fn f32_at(bytes: &[u8], offset: usize) -> f32 {
    f32::from_bits(u32_at(bytes, offset))
}

/// CRC-16/CCITT-FALSE checksum over `bytes`.
fn crc16(bytes: &[u8]) -> u16 {
    let mut crc = 0xFFFF_u16;
    for &byte in bytes {
        crc ^= u16::from(byte) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}
