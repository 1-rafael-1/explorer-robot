//! Field, error and measurement vocabulary for the Drive Tuning model.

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

    /// The operator-visible reason when a post-motion rest window's peak showed
    /// motion rather than rest, kept short enough for the held Result Report
    /// footer.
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
    /// Fewer post-motion rest windows had rest samples than the derivation
    /// needs.
    InsufficientRestWindows {
        /// Minimum windows required.
        required: usize,
        /// Windows with rest samples supplied.
        found: usize,
    },
    /// A post-motion rest window was motion-dominated rather than at rest, so
    /// the window is rejected instead of inflating the thresholds.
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
