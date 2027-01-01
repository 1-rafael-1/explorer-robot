//! Bounded derivation functions and robust statistics for the Drive Tuning
//! model.

use libm::sqrtf;

use super::{
    constants::{
        BRAKE_STOP_TIME_CONSISTENCY_RATIO, FINE_STOP_OBSERVE_RATE_RATIO, HEADING_LOOP_DAMPING,
        HEADING_LOOP_DERIVATIVE_RATIO, HEADING_LOOP_NATURAL_FREQ_RAD_PER_S, MAX_BRAKE_STOP_SAMPLES,
        MAX_DEFAULT_STOP_TIME_MS, MAX_HEADING_DIFFERENTIAL_COMMAND, MAX_HEADING_PLANT_GAIN, MAX_HEADING_PLANT_SAMPLES,
        MAX_HEADING_YAW_RATE_DEG_PER_S, MAX_MEASURED_BRAKE_RATE_DEG_PER_MS, MAX_MEASURED_BRAKE_REST_DELTA_DEG,
        MAX_REST_ACCEL_RESIDUAL_SAMPLE_G, MAX_REST_CAPTURE_SAMPLES, MAX_REST_GYRO_SAMPLE_DPS, MAX_REST_YAW_SAMPLE_DEG,
        MAX_STEP_BURST_SAMPLES, MAX_STEP_ONSET_DELAY_MS, MAX_STEP_ONSET_RATE_DEG_PER_MS, MAX_STEP_REST_DELTA_DEG,
        MAX_STOP_TIME_PLAUSIBLE_MS, MAX_VERIFIED_NATURAL_FREQ_RAD_PER_S, MIN_DEFAULT_STOP_TIME_MS,
        MIN_HEADING_DIFFERENTIAL_COMMAND, MIN_HEADING_PLANT_GAIN, MIN_HEADING_YAW_RATE_DEG_PER_S,
        MIN_LANDING_STOP_REST_WINDOWS, MIN_MEASURED_BRAKE_RATE_DEG_PER_MS, MIN_MEASURED_BRAKE_REST_DELTA_DEG,
        MIN_POST_MOTION_REST_WINDOWS, MIN_REST_CAPTURE_SAMPLES, MIN_STEP_ONSET_RATE_DEG_PER_MS,
        MIN_STEP_REST_DELTA_DEG, MIN_STOP_TIME_PLAUSIBLE_MS, MIN_VERIFIED_DAMPING_RATIO,
        MIN_VERIFIED_NATURAL_FREQ_RAD_PER_S, MOTION_ONSET_RATE_RATIO, PLAUSIBLE_MAX_MOTION_ONSET_RATE_DEG_PER_MS,
        PLAUSIBLE_MAX_MOTION_ONSET_RATE_REVS_PER_MS, PLAUSIBLE_MAX_REST_DELTA_DEG,
        PLAUSIBLE_MAX_STILL_ACCEL_RESIDUAL_G, PLAUSIBLE_MAX_STILL_GYRO_DPS, PLAUSIBLE_MAX_STOP_OBSERVE_RATE_DEG_PER_MS,
        PLAUSIBLE_MAX_STOP_OBSERVE_RATE_REVS_PER_MS, PLAUSIBLE_MAX_STRAIGHT_IMU_KD, PLAUSIBLE_MAX_STRAIGHT_IMU_KI,
        PLAUSIBLE_MAX_STRAIGHT_IMU_KP, PLAUSIBLE_MIN_FINE_STOP_OBSERVE_RATE_DEG_PER_MS,
        PLAUSIBLE_MIN_MOTION_ONSET_RATE_DEG_PER_MS, PLAUSIBLE_MIN_MOTION_ONSET_RATE_REVS_PER_MS,
        PLAUSIBLE_MIN_REST_DELTA_DEG, PLAUSIBLE_MIN_STILL_ACCEL_RESIDUAL_G, PLAUSIBLE_MIN_STILL_GYRO_DPS,
        PLAUSIBLE_MIN_STOP_OBSERVE_RATE_DEG_PER_MS, PLAUSIBLE_MIN_STOP_OBSERVE_RATE_REVS_PER_MS,
        PLAUSIBLE_MIN_STRAIGHT_IMU_KD, PLAUSIBLE_MIN_STRAIGHT_IMU_KI, PLAUSIBLE_MIN_STRAIGHT_IMU_KP,
        POST_MOTION_REST_PEAK_HEADROOM, POST_MOTION_REST_START_MS, POST_MOTION_REST_WINDOW_MS,
        POST_MOTION_WINDOW_MAX_REST_ACCEL_RESIDUAL_G, POST_MOTION_WINDOW_MAX_REST_GYRO_DPS, REST_DELTA_JITTER_MULTIPLE,
        STAT_BUFFER_CAPACITY, STILL_HEADROOM_MULTIPLE, STILL_STAT_MAD_MULTIPLE, STOP_OBSERVE_RATE_RATIO,
        STOP_TIME_MAX_RATIO, STOP_TIME_MIN_RATIO, TRAVEL_MOTION_ONSET_RATE_RATIO, TRAVEL_STOP_OBSERVE_RATE_RATIO,
    },
    vocabulary::{
        BrakeStopSample, DerivationError, HeadingGainTuning, HeadingPlantEstimate, HeadingPlantIdentification,
        HeadingPlantSample, MotionOnsetTuning, PostMotionRestSample, RestCaptureSample, StepBurstSample, StillTuning,
        StopTuning, TuningField,
    },
};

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

/// Whether a post-motion sample at `since_brake_ms` after its burst's brake
/// command lies in the rest portion of the sampling window.
///
/// Only samples at or after [`POST_MOTION_REST_START_MS`] and no later than
/// [`POST_MOTION_REST_WINDOW_MS`] are rest: earlier samples are the braking
/// transient and are ignored by the post-motion derivations.
#[must_use]
pub const fn is_post_motion_rest_sample(since_brake_ms: u64) -> bool {
    since_brake_ms >= POST_MOTION_REST_START_MS && since_brake_ms <= POST_MOTION_REST_WINDOW_MS
}

/// Derive the stillness thresholds and rest yaw delta from the post-brake body
/// motion sampled after a calibration burst.
///
/// Only the rest portion of each window ([`POST_MOTION_REST_START_MS`]
/// through [`POST_MOTION_REST_WINDOW_MS`] after the brake command) is rest:
/// the earlier samples are the braking/deceleration transient and are ignored so
/// they cannot inflate the threshold to something that accepts a moving robot.
/// The rest samples of all windows are pooled for the robust formula in
/// [`derive_still_tuning`] (per-window yaw relative to the rest start).
///
/// The accel and gyro thresholds additionally cover the **median of the
/// per-window rest peaks** times [`POST_MOTION_REST_PEAK_HEADROOM`], so the
/// drive's rest check accepts the rest residual it sees from the start of its
/// 500 ms timeout, not only the quiescent tail, while one noisier moderate-stop
/// window cannot dominate the stored thresholds the way a bare per-field maximum
/// over all bursts did. A window whose rest peak is motion, not rest, is
/// rejected as contaminated ([`POST_MOTION_WINDOW_MAX_REST_GYRO_DPS`],
/// [`POST_MOTION_WINDOW_MAX_REST_ACCEL_RESIDUAL_G`]) instead of inflating the
/// thresholds, and at least [`MIN_POST_MOTION_REST_WINDOWS`] windows must have
/// rest samples. A derived peak statistic whose headroom-covered value still
/// exceeds the plausibility ceiling is rejected as before. Values are
/// provisional.
///
/// # Errors
///
/// Returns [`DerivationError::InsufficientSamples`] when fewer than
/// [`MIN_REST_CAPTURE_SAMPLES`] rest samples exist,
/// [`DerivationError::InsufficientRestWindows`] when fewer than
/// [`MIN_POST_MOTION_REST_WINDOWS`] windows have rest samples,
/// [`DerivationError::ContaminatedRestWindow`] when a window's rest peak is
/// motion rather than rest, the sample-count, non-finite or out-of-range errors
/// from [`derive_still_tuning`], or an [`DerivationError::OutOfRange`]
/// still-threshold error when the derived statistic is too large to be a rest
/// measurement.
pub fn derive_post_motion_still_tuning(samples: &[PostMotionRestSample]) -> Result<StillTuning, DerivationError> {
    derive_post_motion_still_tuning_with_min_windows(samples, MIN_POST_MOTION_REST_WINDOWS)
}

/// Derive the stillness thresholds and rest yaw delta from the landing-like
/// forward stop burst's post-brake body motion.
///
/// The landing-like stop rolls straight at the Travel Landing's approach end
/// speed and brakes, so its post-brake rest is the primary input for the thresholds the
/// drive's Braked Rest check applies at a landing. It uses the same rest
/// portion ([`POST_MOTION_REST_START_MS`] through
/// [`POST_MOTION_REST_WINDOW_MS`]), robust formula, per-window rest-peak
/// cover with [`POST_MOTION_REST_PEAK_HEADROOM`], per-window
/// motion-contamination rejection ([`POST_MOTION_WINDOW_MAX_REST_GYRO_DPS`],
/// [`POST_MOTION_WINDOW_MAX_REST_ACCEL_RESIDUAL_G`]) and plausibility bands
/// as [`derive_post_motion_still_tuning`], but accepts a single rest window
/// ([`MIN_LANDING_STOP_REST_WINDOWS`]) because the procedure measures one
/// landing-like burst.
///
/// # Errors
///
/// Returns the sample-count, window-count, contaminated-window, non-finite or
/// out-of-range errors described by [`derive_post_motion_still_tuning`].
pub fn derive_landing_stop_still_tuning(samples: &[PostMotionRestSample]) -> Result<StillTuning, DerivationError> {
    derive_post_motion_still_tuning_with_min_windows(samples, MIN_LANDING_STOP_REST_WINDOWS)
}

/// Shared post-motion derivation with an explicit minimum rest-window count.
fn derive_post_motion_still_tuning_with_min_windows(
    samples: &[PostMotionRestSample],
    min_windows: usize,
) -> Result<StillTuning, DerivationError> {
    ensure_sample_count(samples.len(), 1, MAX_REST_CAPTURE_SAMPLES)?;
    let mut rest = [RestCaptureSample {
        accel_residual_g: 0.0,
        gyro_rate_dps: 0.0,
        yaw_deg: 0.0,
    }; STAT_BUFFER_CAPACITY];
    let mut rest_count = 0usize;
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
        if !is_post_motion_rest_sample(sample.since_brake_ms) {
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
        rest[rest_count] = RestCaptureSample {
            accel_residual_g: sample.accel_residual_g,
            gyro_rate_dps: sample.gyro_rate_dps,
            yaw_deg: sample.yaw_deg - window_base_yaw[base_index],
        };
        rest_count += 1;
        window_peak_accel[base_index] = window_peak_accel[base_index].max(sample.accel_residual_g);
        window_peak_gyro[base_index] = window_peak_gyro[base_index].max(sample.gyro_rate_dps);
    }
    if rest_count < MIN_REST_CAPTURE_SAMPLES {
        return Err(DerivationError::InsufficientSamples {
            required: MIN_REST_CAPTURE_SAMPLES,
            found: rest_count,
        });
    }
    reject_contaminated_windows(&window_peak_accel[..window_count], &window_peak_gyro[..window_count])?;
    if window_count < min_windows {
        return Err(DerivationError::InsufficientRestWindows {
            required: min_windows,
            found: window_count,
        });
    }
    let robust = derive_still_tuning(&rest[..rest_count])?;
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

/// Reject any post-motion window whose rest peak is motion, not rest.
///
/// A window above either documented contamination bound
/// ([`POST_MOTION_WINDOW_MAX_REST_ACCEL_RESIDUAL_G`],
/// [`POST_MOTION_WINDOW_MAX_REST_GYRO_DPS`]) fails the derivation with a
/// [`DerivationError::ContaminatedRestWindow`] naming the field instead of being
/// averaged into a threshold that would accept a moving robot.
fn reject_contaminated_windows(window_peak_accel: &[f32], window_peak_gyro: &[f32]) -> Result<(), DerivationError> {
    for (accel, gyro) in window_peak_accel.iter().zip(window_peak_gyro.iter()) {
        if *accel > POST_MOTION_WINDOW_MAX_REST_ACCEL_RESIDUAL_G {
            return Err(DerivationError::ContaminatedRestWindow {
                field: TuningField::StillAccelResidualG,
            });
        }
        if *gyro > POST_MOTION_WINDOW_MAX_REST_GYRO_DPS {
            return Err(DerivationError::ContaminatedRestWindow {
                field: TuningField::StillGyroDps,
            });
        }
    }
    Ok(())
}

/// Median of the per-window rest peaks times
/// [`POST_MOTION_REST_PEAK_HEADROOM`].
fn median_window_peak_cover(window_peaks: &[f32]) -> f32 {
    let mut buffer = [0.0_f32; STAT_BUFFER_CAPACITY];
    median(window_peaks, &mut buffer) * POST_MOTION_REST_PEAK_HEADROOM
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
