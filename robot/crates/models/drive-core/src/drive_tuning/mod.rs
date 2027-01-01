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
//!    heading bursts are excluded because their post-brake rest is not comparable to a
//!    landing stop) and derives the post-motion threshold from the median of the
//!    per-window rest peaks ([`derive_post_motion_still_tuning`], with the
//!    landing stop as the primary single-window input through
//!    [`derive_landing_stop_still_tuning`]). [`derive_combined_still_tuning`]
//!    takes the per-field covering maximum of the static and post-motion
//!    derivations. The robust formula sits a multiple of the MAD above the median
//!    noise with headroom and `rest_delta_deg` is a multiple of the robust yaw
//!    jitter; all values are clamped to their plausibility bands (except a
//!    motion-dominated rest window, which is rejected).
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

mod constants;
mod derivation;
mod phases;
mod record;
mod resolution;
mod vocabulary;

pub use constants::*;
pub use derivation::*;
pub use phases::*;
pub use record::*;
pub use resolution::*;
pub use vocabulary::*;
