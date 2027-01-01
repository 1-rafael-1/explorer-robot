//! The neutral Drive Tuning Result Report.
//!
//! A completed **Drive Tuning Calibration** run holds one [`DriveTuningResult`]
//! until Back. The firmware maps its calibration run id, the source Motor
//! Calibration identity and floor, the derived robot-intrinsic tuning values and
//! the saved/not-saved outcome into this value; the model owns the labels, units
//! and placeholders the panel draws. Every missing or non-finite value renders
//! `--`, never `0`, so an unavailable measurement cannot look like a perfect
//! result.
//!
//! This module is panel-only: nothing here reaches Activity State or the Link
//! Protocol.

use drive_core::{
    DriveTuning,
    drive_tuning::{DriveTuningPhases, HeadingGainTuning, MotionOnsetTuning, StillTuning, StopTuning},
};

use crate::{
    basic_motor::SummaryStatus,
    buffer::TextBuf,
    format::{finite, line, placeholder},
};

/// The number of rows the Drive Tuning Result Report draws.
///
/// The record identity, the six displayed tuned values, the motion-onset gate
/// and the saved/not-saved footer fit the status panel's readout area in one
/// screen.
pub const REPORT_ROWS: usize = 12;

/// The held Result Report of one Drive Tuning Calibration run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DriveTuningResult {
    /// The Calibration Run Id of the record this run derived.
    pub run_id: Option<u32>,
    /// The non-zero Motor Calibration Run Id the run was calibrated against.
    pub source_motor_run_id: Option<u32>,
    /// The source Calibration Floor, in whole percent.
    pub source_motor_floor_percent: Option<u8>,
    /// The derived stillness accelerometer residual threshold (g).
    pub still_accel_residual_g: Option<f32>,
    /// The derived stillness gyro rate threshold (degrees per second).
    pub still_gyro_dps: Option<f32>,
    /// The derived rest yaw delta (degrees).
    pub rest_delta_deg: Option<f32>,
    /// The derived default stopping time (ms).
    pub default_stop_time_ms: Option<f32>,
    /// The derived motion-onset rotation gate (degrees per millisecond).
    pub motion_onset_rate_deg_per_ms: Option<f32>,
    /// The derived straight heading proportional gain.
    pub straight_imu_kp: Option<f32>,
    /// The derived straight heading integral gain.
    pub straight_imu_ki: Option<f32>,
    /// The derived straight heading derivative gain.
    pub straight_imu_kd: Option<f32>,
    /// The saved/not-saved status, or `None` before the save outcome is known.
    pub status: Option<SummaryStatus>,
}

impl DriveTuningResult {
    /// A result with no record identity, value or status yet.
    #[must_use]
    pub const fn empty() -> Self {
        Self {
            run_id: None,
            source_motor_run_id: None,
            source_motor_floor_percent: None,
            still_accel_residual_g: None,
            still_gyro_dps: None,
            rest_delta_deg: None,
            default_stop_time_ms: None,
            motion_onset_rate_deg_per_ms: None,
            straight_imu_kp: None,
            straight_imu_ki: None,
            straight_imu_kd: None,
            status: None,
        }
    }

    /// The same result with the record identity set.
    #[must_use]
    pub const fn with_record(mut self, run_id: u32, source_motor_run_id: u32, source_motor_floor_percent: u8) -> Self {
        self.run_id = Some(run_id);
        self.source_motor_run_id = Some(source_motor_run_id);
        self.source_motor_floor_percent = Some(source_motor_floor_percent);
        self
    }

    /// The same result with every derived phase present in `phases` applied.
    #[must_use]
    pub const fn with_phases(mut self, phases: DriveTuningPhases) -> Self {
        if let Some(still) = phases.still {
            self = self.with_still_tuning(still);
        }
        if let Some(stop) = phases.stop {
            self = self.with_stop_tuning(stop);
        }
        if let Some(motion_onset) = phases.motion_onset {
            self = self.with_motion_onset_tuning(motion_onset);
        }
        if let Some(heading_gains) = phases.heading_gains {
            self = self.with_heading_gain_tuning(heading_gains);
        }
        self
    }

    /// The same result with all derived tuning values set from a resolved
    /// tuning.
    #[must_use]
    pub const fn with_tuning(self, tuning: DriveTuning) -> Self {
        self.with_still_tuning(StillTuning {
            still_accel_residual_g: tuning.still_accel_residual_g,
            still_gyro_dps: tuning.still_gyro_dps,
            rest_delta_deg: tuning.rest_delta_deg,
        })
        .with_stop_tuning(StopTuning {
            default_stop_time_ms: tuning.default_stop_time_ms,
            min_stop_time_ms: tuning.min_stop_time_ms,
            max_stop_time_ms: tuning.max_stop_time_ms,
            min_stop_observe_rate_deg_per_ms: tuning.min_stop_observe_rate_deg_per_ms,
            min_stop_observe_rate_revs_per_ms: tuning.min_stop_observe_rate_revs_per_ms,
            fine_stop_observe_rate_deg_per_ms: tuning.fine_stop_observe_rate_deg_per_ms,
        })
        .with_motion_onset_tuning(MotionOnsetTuning {
            motion_onset_rate_deg_per_ms: tuning.motion_onset_rate_deg_per_ms,
            motion_onset_rate_revs_per_ms: tuning.motion_onset_rate_revs_per_ms,
        })
        .with_heading_gain_tuning(HeadingGainTuning {
            straight_imu_kp: tuning.straight_imu_kp,
            straight_imu_ki: tuning.straight_imu_ki,
            straight_imu_kd: tuning.straight_imu_kd,
        })
    }

    /// The same result with the static-rest derived values set.
    #[must_use]
    pub const fn with_still_tuning(mut self, still: StillTuning) -> Self {
        self.still_accel_residual_g = finite(Some(still.still_accel_residual_g));
        self.still_gyro_dps = finite(Some(still.still_gyro_dps));
        self.rest_delta_deg = finite(Some(still.rest_delta_deg));
        self
    }

    /// The same result with the brake/stop derived values set.
    #[must_use]
    pub const fn with_stop_tuning(mut self, stop: StopTuning) -> Self {
        self.default_stop_time_ms = finite(Some(stop.default_stop_time_ms));
        self
    }

    /// The same result with the step/breakaway derived values set.
    #[must_use]
    pub const fn with_motion_onset_tuning(mut self, onset: MotionOnsetTuning) -> Self {
        self.motion_onset_rate_deg_per_ms = finite(Some(onset.motion_onset_rate_deg_per_ms));
        self
    }

    /// The same result with the heading plant derived gains set.
    #[must_use]
    pub const fn with_heading_gain_tuning(mut self, gains: HeadingGainTuning) -> Self {
        self.straight_imu_kp = finite(Some(gains.straight_imu_kp));
        self.straight_imu_ki = finite(Some(gains.straight_imu_ki));
        self.straight_imu_kd = finite(Some(gains.straight_imu_kd));
        self
    }

    /// The same result with the run's saved/not-saved status.
    #[must_use]
    pub const fn with_status(mut self, status: SummaryStatus) -> Self {
        self.status = Some(status);
        self
    }

    /// Formatted Result Report row `index`, in draw order. Out-of-range indices
    /// return an empty row.
    #[must_use]
    pub fn row(&self, index: usize) -> TextBuf {
        match index {
            0 => line_u32("Run", self.run_id),
            1 => line_u32("Motor run", self.source_motor_run_id),
            2 => self.source_motor_floor_percent.map_or_else(
                || line(format_args!("Motor floor  {}", placeholder().as_str())),
                |floor| line(format_args!("Motor floor  {floor}%")),
            ),
            3 => self.still_accel_residual_g.map_or_else(
                || line(format_args!("Still acc  {}", placeholder().as_str())),
                |value| line(format_args!("Still acc  {value:.3} g")),
            ),
            4 => self.still_gyro_dps.map_or_else(
                || line(format_args!("Still gyro  {}", placeholder().as_str())),
                |value| line(format_args!("Still gyro  {value:.2} dps")),
            ),
            5 => self.rest_delta_deg.map_or_else(
                || line(format_args!("Rest delta  {}", placeholder().as_str())),
                |value| line(format_args!("Rest delta  {value:.3} deg")),
            ),
            6 => self.default_stop_time_ms.map_or_else(
                || line(format_args!("Stop time  {}", placeholder().as_str())),
                |value| line(format_args!("Stop time  {value:.0} ms")),
            ),
            7 => self.motion_onset_rate_deg_per_ms.map_or_else(
                || line(format_args!("Onset  {}", placeholder().as_str())),
                |value| line(format_args!("Onset  {value:.4} deg/ms")),
            ),
            8 => line_f32("Heading KP", self.straight_imu_kp),
            9 => line_f32("Heading KI", self.straight_imu_ki),
            10 => line_f32("Heading KD", self.straight_imu_kd),
            11 => self.status.map_or_else(placeholder, SummaryStatus::line),
            _ => TextBuf::new(),
        }
    }
}

/// Format an optional whole number row, or the placeholder.
fn line_u32(label: &str, value: Option<u32>) -> TextBuf {
    value.map_or_else(
        || {
            let missing = placeholder();
            line(format_args!("{label}  {}", missing.as_str()))
        },
        |value| line(format_args!("{label}  {value}")),
    )
}

/// Format an optional two-decimal row, or the placeholder.
fn line_f32(label: &str, value: Option<f32>) -> TextBuf {
    value.map_or_else(
        || {
            let missing = placeholder();
            line(format_args!("{label}  {}", missing.as_str()))
        },
        |value| line(format_args!("{label}  {value:.2}")),
    )
}
