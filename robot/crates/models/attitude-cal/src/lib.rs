//! Pure model for the Attitude Zero Calibration.
//!
//! This crate owns the hardware-independent rules behind Attitude Zero: the
//! proper-rotation correction applied to the Uncorrected Orientation, the
//! still-window capture state machine, the 10° total-tilt sanity check, and the
//! versioned, checksummed Attitude Zero record.
//!
//! It is `#![no_std]` and depends on no HAL, IMU, flash or UI code, so the
//! firmware and the host tests exercise the same logic. The `std` feature
//! exists only to enable the host integration tests; the library never links
//! `std`.
//!
//! Units: every angle is in degrees and every duration is in milliseconds.
//! Timestamps are caller-supplied monotonic milliseconds. The model never reads
//! a clock, so capture and timeout behave identically on the robot and on the
//! host.
//!
//! # Rotation semantics
//!
//! [`AttitudeZero`] is a proper unit-quaternion rotation, not two Euler-angle
//! offsets. An [`Orientation`] follows the same Z-Y-X Euler convention as the
//! DMP conversion: `R = Rz(yaw) · Ry(pitch) · Rx(roll)`. A measured flat
//! orientation has `R = Rz(yaw) · T` where `T = Ry(pitch) · Rx(roll)` is the
//! residual mounting tilt; the stored zero is `T⁻¹`, and applying it
//! right-multiplies the orientation quaternion (`R · T⁻¹`). This removes roll
//! and pitch while leaving heading as its own concept, and avoids Euler-order
//! artifacts when the mounting tilt is non-trivial. A missing or invalid record
//! yields the identity rotation.

#![no_std]
#![warn(missing_docs)]

/// Length of the continuous still window, in milliseconds.
pub const STILL_WINDOW_MS: u64 = 2_000;

/// Largest roll or pitch span accepted within the still window, in degrees
/// (inclusive).
pub const STILL_SPAN_LIMIT_DEG: f32 = 0.5;

/// Largest timestamp gap between consecutive fresh readings, in milliseconds.
///
/// A reading that arrives later than this after the previous accepted reading
/// starts a fresh still window, because the readings were not continuous.
pub const CAPTURE_SAMPLE_GAP_MS: u64 = 500;

/// Capture timeout, in milliseconds: no qualifying still window within this
/// long fails the capture with [`CaptureFailure::NotStill`].
pub const CAPTURE_TIMEOUT_MS: u64 = 15_000;

/// Largest allowed total tilt of the captured correction, in degrees
/// (inclusive).
///
/// This is checked as one combined tilt, not as independent pitch and roll
/// limits, so a combined pitch and roll can exceed the limit while each axis
/// alone stays below it.
pub const MAX_TOTAL_TILT_DEG: f32 = 10.0;

/// Format version of an encoded [`AttitudeZero`] record.
pub const ATTITUDE_ZERO_FORMAT_VERSION: u8 = 1;

/// Encoded length of an [`AttitudeZero`] record, in bytes.
///
/// Layout: one version byte, four big-endian `f32` quaternion components
/// (`w`, `x`, `y`, `z`), then a two-byte big-endian checksum.
pub const ATTITUDE_ZERO_ENCODED_LEN: usize = COMPONENTS_OFFSET + (4 * COMPONENT_ENCODED_LEN) + CHECKSUM_ENCODED_LEN;

/// Maximum number of window samples retained by [`Capture`].
///
/// The DMP runs at about 112.5 Hz and a 2 s window is about 225 samples, so the
/// buffer holds a full window at the sensor rate with headroom. When the buffer
/// is full the oldest sample is dropped.
const CAPTURE_WINDOW_CAPACITY: usize = 256;

/// Offset of the schema version byte in an encoded record.
const VERSION_OFFSET: usize = 0;

/// Offset of the first quaternion component in an encoded record.
const COMPONENTS_OFFSET: usize = 1;

/// Encoded length of one `f32` quaternion component, in bytes.
const COMPONENT_ENCODED_LEN: usize = 4;

/// Encoded length of the integrity checksum, in bytes.
const CHECKSUM_ENCODED_LEN: usize = 2;

/// Offset of the integrity checksum in an encoded record.
const CHECKSUM_OFFSET: usize = ATTITUDE_ZERO_ENCODED_LEN - CHECKSUM_ENCODED_LEN;

/// Largest deviation from a unit quaternion norm accepted on decode.
const ROTATION_NORM_TOLERANCE: f32 = 1e-3;

/// An Uncorrected Orientation as Z-Y-X Euler angles in degrees.
///
/// The rotation is `Rz(yaw) · Ry(pitch) · Rx(roll)`, matching the DMP
/// conversion. This crate treats it as the orientation before Attitude Zero is
/// applied.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Orientation {
    /// Heading / compass direction in degrees.
    pub yaw_deg: f32,
    /// Forward / backward tilt relative to gravity in degrees.
    pub pitch_deg: f32,
    /// Left / right tilt relative to gravity in degrees.
    pub roll_deg: f32,
}

impl Orientation {
    /// Builds an orientation from its three Euler angles in degrees.
    #[must_use]
    pub const fn new(yaw_deg: f32, pitch_deg: f32, roll_deg: f32) -> Self {
        Self {
            yaw_deg,
            pitch_deg,
            roll_deg,
        }
    }
}

/// A unit quaternion in Hamilton convention.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Quaternion {
    /// Scalar part.
    w: f32,
    /// X vector part.
    x: f32,
    /// Y vector part.
    y: f32,
    /// Z vector part.
    z: f32,
}

impl Quaternion {
    /// The identity rotation.
    const IDENTITY: Self = Self {
        w: 1.0,
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    /// Whether this rotation is exactly the identity.
    #[allow(clippy::float_cmp)]
    fn is_identity(self) -> bool {
        self == Self::IDENTITY
    }

    /// Builds the quaternion for a rotation about X by `degrees`.
    fn from_x_rotation(degrees: f32) -> Self {
        let half = degrees.to_radians() * 0.5;
        Self {
            w: libm::cosf(half),
            x: libm::sinf(half),
            y: 0.0,
            z: 0.0,
        }
    }

    /// Builds the quaternion for a rotation about Y by `degrees`.
    fn from_y_rotation(degrees: f32) -> Self {
        let half = degrees.to_radians() * 0.5;
        Self {
            w: libm::cosf(half),
            x: 0.0,
            y: libm::sinf(half),
            z: 0.0,
        }
    }

    /// Builds the quaternion for a rotation about Z by `degrees`.
    fn from_z_rotation(degrees: f32) -> Self {
        let half = degrees.to_radians() * 0.5;
        Self {
            w: libm::cosf(half),
            x: 0.0,
            y: 0.0,
            z: libm::sinf(half),
        }
    }

    /// Builds the quaternion for an [`Orientation`] in Z-Y-X order.
    fn from_orientation(orientation: Orientation) -> Self {
        Self::from_z_rotation(orientation.yaw_deg)
            .multiply(Self::from_y_rotation(orientation.pitch_deg))
            .multiply(Self::from_x_rotation(orientation.roll_deg))
    }

    /// Conjugates (inverts) this unit quaternion.
    const fn conjugate(self) -> Self {
        Self {
            w: self.w,
            x: -self.x,
            y: -self.y,
            z: -self.z,
        }
    }

    /// Multiplies this quaternion by `rhs`.
    #[allow(clippy::suboptimal_flops)]
    fn multiply(self, rhs: Self) -> Self {
        Self {
            w: (self.w * rhs.w) - (self.x * rhs.x) - (self.y * rhs.y) - (self.z * rhs.z),
            x: (self.w * rhs.x) + (self.x * rhs.w) + (self.y * rhs.z) - (self.z * rhs.y),
            y: (self.w * rhs.y) - (self.x * rhs.z) + (self.y * rhs.w) + (self.z * rhs.x),
            z: (self.w * rhs.z) + (self.x * rhs.y) - (self.y * rhs.x) + (self.z * rhs.w),
        }
    }

    /// Converts this quaternion to Z-Y-X Euler angles in degrees.
    #[allow(clippy::suboptimal_flops)]
    fn to_orientation(self) -> Orientation {
        let sin_roll_cosp = 2.0 * ((self.w * self.x) + (self.y * self.z));
        let cos_roll_cosp = 1.0 - (2.0 * ((self.x * self.x) + (self.y * self.y)));
        let roll = libm::atan2f(sin_roll_cosp, cos_roll_cosp);

        let sin_pitch = 2.0 * ((self.w * self.y) - (self.z * self.x));
        let pitch = if sin_pitch >= 1.0 {
            core::f32::consts::FRAC_PI_2
        } else if sin_pitch <= -1.0 {
            -core::f32::consts::FRAC_PI_2
        } else {
            libm::asinf(sin_pitch)
        };

        let sin_yaw_cosp = 2.0 * ((self.w * self.z) + (self.x * self.y));
        let cos_yaw_cosp = 1.0 - (2.0 * ((self.y * self.y) + (self.z * self.z)));
        let yaw = libm::atan2f(sin_yaw_cosp, cos_yaw_cosp);

        Orientation {
            yaw_deg: yaw.to_degrees(),
            pitch_deg: pitch.to_degrees(),
            roll_deg: roll.to_degrees(),
        }
    }

    /// The Euclidean norm of the quaternion.
    fn norm(self) -> f32 {
        libm::sqrtf((self.w * self.w) + (self.x * self.x) + (self.y * self.y) + (self.z * self.z))
    }

    /// The rotation angle of this quaternion, in degrees, in `0..=180`.
    fn rotation_angle_deg(self) -> f32 {
        let vector_norm = libm::sqrtf((self.x * self.x) + (self.y * self.y) + (self.z * self.z));
        let angle_rad = 2.0 * libm::atan2f(vector_norm, libm::fabsf(self.w));
        angle_rad.to_degrees()
    }
}

/// The Attitude Zero correction: a proper rotation applied to an
/// [`Orientation`].
///
/// The identity correction leaves the Uncorrected Orientation unchanged. A
/// correction built from a measured flat tilt removes that roll and pitch while
/// preserving heading.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AttitudeZero {
    /// The correction rotation applied on the right of an orientation.
    rotation: Quaternion,
}

impl AttitudeZero {
    /// The identity correction, used when Attitude Zero is Missing or invalid.
    #[must_use]
    pub const fn identity() -> Self {
        Self {
            rotation: Quaternion::IDENTITY,
        }
    }

    /// Builds the Attitude Zero that cancels a measured flat tilt.
    ///
    /// `pitch_deg` and `roll_deg` are the tilt observed in the Uncorrected
    /// Orientation while the robot rested on the declared flat surface.
    #[must_use]
    pub fn from_tilt(pitch_deg: f32, roll_deg: f32) -> Self {
        let tilt = Quaternion::from_y_rotation(pitch_deg).multiply(Quaternion::from_x_rotation(roll_deg));
        Self {
            rotation: tilt.conjugate(),
        }
    }

    /// Builds the Attitude Zero that cancels the tilt of `orientation`.
    #[must_use]
    pub fn from_orientation(orientation: Orientation) -> Self {
        Self::from_tilt(orientation.pitch_deg, orientation.roll_deg)
    }

    /// Applies this correction to an Uncorrected Orientation.
    ///
    /// The correction is a proper rotation composed with the orientation;
    /// heading is not stored in the Attitude Zero and is left as its own
    /// concept.
    #[must_use]
    pub fn apply(&self, orientation: Orientation) -> Orientation {
        if self.rotation.is_identity() {
            return orientation;
        }
        Quaternion::from_orientation(orientation)
            .multiply(self.rotation)
            .to_orientation()
    }

    /// The measured pitch offset this correction cancels, in degrees.
    #[must_use]
    pub fn pitch_deg(&self) -> f32 {
        self.rotation.conjugate().to_orientation().pitch_deg
    }

    /// The measured roll offset this correction cancels, in degrees.
    #[must_use]
    pub fn roll_deg(&self) -> f32 {
        self.rotation.conjugate().to_orientation().roll_deg
    }

    /// The total tilt of this correction, in degrees.
    ///
    /// This is the rotation angle of the proper correction rotation, so combined
    /// pitch and roll contribute as one tilt.
    #[must_use]
    pub fn total_tilt_deg(&self) -> f32 {
        self.rotation.rotation_angle_deg()
    }

    /// Checks the correction against the total-tilt sanity limit.
    ///
    /// # Errors
    ///
    /// Returns [`SanityError::TotalTiltTooLarge`] when the correction's total
    /// tilt exceeds [`MAX_TOTAL_TILT_DEG`], including a non-finite tilt.
    pub fn validate(&self) -> Result<(), SanityError> {
        let total_tilt_deg = self.total_tilt_deg();
        if total_tilt_deg.is_finite() && total_tilt_deg <= MAX_TOTAL_TILT_DEG {
            Ok(())
        } else {
            Err(SanityError::TotalTiltTooLarge { total_tilt_deg })
        }
    }

    /// The format version this correction encodes with.
    #[must_use]
    pub const fn version(&self) -> u8 {
        ATTITUDE_ZERO_FORMAT_VERSION
    }

    /// The checksum this correction encodes with.
    ///
    /// It is a CRC-16/CCITT-FALSE over the version byte and the four
    /// big-endian quaternion components.
    #[must_use]
    pub fn checksum(&self) -> u16 {
        let encoded = self.encode();
        u16::from_be_bytes([encoded[CHECKSUM_OFFSET], encoded[CHECKSUM_OFFSET + 1]])
    }

    /// Encodes the correction into its fixed-size flash representation.
    #[must_use]
    pub fn encode(&self) -> [u8; ATTITUDE_ZERO_ENCODED_LEN] {
        let mut encoded = [0_u8; ATTITUDE_ZERO_ENCODED_LEN];
        encoded[VERSION_OFFSET] = ATTITUDE_ZERO_FORMAT_VERSION;

        let components = [self.rotation.w, self.rotation.x, self.rotation.y, self.rotation.z];
        let mut offset = COMPONENTS_OFFSET;
        for component in components {
            encoded[offset..offset + COMPONENT_ENCODED_LEN].copy_from_slice(&component.to_be_bytes());
            offset += COMPONENT_ENCODED_LEN;
        }

        let checksum = crc16(&encoded[..CHECKSUM_OFFSET]);
        encoded[CHECKSUM_OFFSET..].copy_from_slice(&checksum.to_be_bytes());
        encoded
    }

    /// Decodes a correction from exactly [`ATTITUDE_ZERO_ENCODED_LEN`] bytes.
    ///
    /// # Errors
    ///
    /// Returns [`RecordError::Length`] for a wrong length (including a truncated
    /// value), [`RecordError::UnsupportedVersion`] for an unsupported
    /// [`ATTITUDE_ZERO_FORMAT_VERSION`], [`RecordError::ChecksumMismatch`] for a
    /// corrupt payload, [`RecordError::NonFinite`] for a non-finite component,
    /// [`RecordError::NotUnitLength`] for a non-unit quaternion, or
    /// [`RecordError::TotalTiltTooLarge`] for a stored zero over the sanity
    /// limit. A rejected value is never partially decoded.
    pub fn decode(bytes: &[u8]) -> Result<Self, RecordError> {
        if bytes.len() != ATTITUDE_ZERO_ENCODED_LEN {
            return Err(RecordError::Length { actual: bytes.len() });
        }
        let version = bytes[VERSION_OFFSET];
        if version != ATTITUDE_ZERO_FORMAT_VERSION {
            return Err(RecordError::UnsupportedVersion { found: version });
        }

        let expected = crc16(&bytes[..CHECKSUM_OFFSET]);
        let found = u16::from_be_bytes([bytes[CHECKSUM_OFFSET], bytes[CHECKSUM_OFFSET + 1]]);
        if expected != found {
            return Err(RecordError::ChecksumMismatch { expected, found });
        }

        let components = [
            component_at(bytes, 0),
            component_at(bytes, 1),
            component_at(bytes, 2),
            component_at(bytes, 3),
        ];
        if components.iter().any(|component| !component.is_finite()) {
            return Err(RecordError::NonFinite);
        }

        let rotation = Quaternion {
            w: components[0],
            x: components[1],
            y: components[2],
            z: components[3],
        };
        let norm = rotation.norm();
        if (norm - 1.0).abs() > ROTATION_NORM_TOLERANCE {
            return Err(RecordError::NotUnitLength { norm });
        }

        let zero = Self { rotation };
        match zero.validate() {
            Ok(()) => Ok(zero),
            Err(SanityError::TotalTiltTooLarge { total_tilt_deg }) => {
                Err(RecordError::TotalTiltTooLarge { total_tilt_deg })
            }
        }
    }
}

impl Default for AttitudeZero {
    /// The missing Attitude Zero is the identity rotation.
    fn default() -> Self {
        Self::identity()
    }
}

/// Applies `zero` to `orientation`.
///
/// This is the pure application seam for the IMU orientation conversion. A
/// missing Attitude Zero is represented by [`AttitudeZero::identity`].
#[must_use]
pub fn apply_attitude_zero(orientation: Orientation, zero: &AttitudeZero) -> Orientation {
    zero.apply(orientation)
}

/// Why a captured correction failed sanity validation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SanityError {
    /// The correction's total tilt exceeds [`MAX_TOTAL_TILT_DEG`].
    TotalTiltTooLarge {
        /// The correction's total tilt in degrees.
        total_tilt_deg: f32,
    },
}

impl SanityError {
    /// A short, stable phrase naming the rejection reason.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::TotalTiltTooLarge { .. } => "total tilt too large",
        }
    }
}

/// One fresh timestamped Uncorrected Orientation offered to a [`Capture`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CaptureSample {
    /// Acquisition timestamp, in milliseconds.
    pub timestamp_ms: u64,
    /// The Uncorrected Orientation at that timestamp.
    pub orientation: Orientation,
}

impl CaptureSample {
    /// Builds a capture sample.
    #[must_use]
    pub const fn new(timestamp_ms: u64, orientation: Orientation) -> Self {
        Self {
            timestamp_ms,
            orientation,
        }
    }
}

/// Why a capture did not produce an Attitude Zero.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CaptureFailure {
    /// No qualifying still window appeared within [`CAPTURE_TIMEOUT_MS`].
    NotStill,
    /// The captured correction's total tilt exceeded [`MAX_TOTAL_TILT_DEG`].
    TiltTooLarge {
        /// The captured correction's total tilt in degrees.
        total_tilt_deg: f32,
    },
}

impl CaptureFailure {
    /// A short, stable phrase naming the failure reason.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::NotStill => "not still",
            Self::TiltTooLarge { .. } => "total tilt too large",
        }
    }
}

/// The lifecycle state of a [`Capture`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CaptureState {
    /// No capture has started; samples are ignored.
    Idle,
    /// A still window is being accumulated.
    Capturing,
    /// A qualifying, validated correction was captured.
    Captured,
    /// The capture failed with an explicit reason and has no result.
    Failed(CaptureFailure),
}

/// One tilt measurement retained in the still window.
#[derive(Clone, Copy, Debug)]
struct WindowSample {
    /// Acquisition timestamp, in milliseconds.
    timestamp_ms: u64,
    /// Measured pitch, in degrees.
    pitch_deg: f32,
    /// Measured roll, in degrees.
    roll_deg: f32,
}

impl WindowSample {
    /// Initial placeholder for the fixed-size ring buffer.
    const EMPTY: Self = Self {
        timestamp_ms: 0,
        pitch_deg: 0.0,
        roll_deg: 0.0,
    };
}

/// The Attitude Zero still-window capture state machine.
///
/// A fresh capture starts only on an explicit [`start`](Self::start). While
/// capturing, timestamped samples are accumulated into a continuous fresh
/// window of [`STILL_WINDOW_MS`] whose roll and pitch spans stay at or below
/// [`STILL_SPAN_LIMIT_DEG`]. A gap longer than [`CAPTURE_SAMPLE_GAP_MS`] resets
/// the window. The first qualifying window is averaged, built into an
/// [`AttitudeZero`], and checked against the total-tilt limit. If no window
/// qualifies within [`CAPTURE_TIMEOUT_MS`], the capture fails with
/// [`CaptureFailure::NotStill`] and no result. The threshold is never relaxed.
#[derive(Clone, Debug)]
pub struct Capture {
    /// Current lifecycle state.
    state: CaptureState,
    /// Timestamp of the explicit capture start, in milliseconds.
    started_at_ms: u64,
    /// Timestamp of the most recent accepted sample.
    last_sample_ms: Option<u64>,
    /// Ring buffer of retained window samples.
    samples: [WindowSample; CAPTURE_WINDOW_CAPACITY],
    /// Index of the oldest retained sample.
    head: usize,
    /// Number of retained samples.
    len: usize,
    /// The frozen captured correction on success.
    result: Option<AttitudeZero>,
    /// The correction built from a qualifying window that was rejected for total
    /// tilt, retained only for the panel to display the rejected result.
    rejected: Option<AttitudeZero>,
}

impl Capture {
    /// A fresh capture in [`CaptureState::Idle`].
    #[must_use]
    pub const fn new() -> Self {
        Self {
            state: CaptureState::Idle,
            started_at_ms: 0,
            last_sample_ms: None,
            samples: [WindowSample::EMPTY; CAPTURE_WINDOW_CAPACITY],
            head: 0,
            len: 0,
            result: None,
            rejected: None,
        }
    }

    /// The current lifecycle state.
    #[must_use]
    pub const fn state(&self) -> CaptureState {
        self.state
    }

    /// The captured correction, or `None` until a capture succeeds.
    #[must_use]
    pub const fn result(&self) -> Option<AttitudeZero> {
        self.result
    }

    /// The correction built from a qualifying window that was rejected for total
    /// tilt, retained for display only; `None` after a success or a timeout.
    #[must_use]
    pub const fn rejected_result(&self) -> Option<AttitudeZero> {
        self.rejected
    }

    /// The failure reason, or `None` unless the capture failed.
    #[must_use]
    pub const fn failure(&self) -> Option<CaptureFailure> {
        match self.state {
            CaptureState::Failed(reason) => Some(reason),
            _ => None,
        }
    }

    /// Starts a fresh capture at `now_ms`, discarding any previous result.
    pub const fn start(&mut self, now_ms: u64) {
        self.state = CaptureState::Capturing;
        self.started_at_ms = now_ms;
        self.last_sample_ms = None;
        self.head = 0;
        self.len = 0;
        self.result = None;
        self.rejected = None;
    }

    /// Feeds one timestamped orientation sample into the capture.
    ///
    /// Samples are ignored unless the capture is [`CaptureState::Capturing`].
    /// Stale, out-of-order, non-finite or post-timeout samples are ignored. A
    /// sample that arrives after a gap longer than [`CAPTURE_SAMPLE_GAP_MS`]
    /// resets the window so earlier evidence is discarded.
    pub fn observe(&mut self, sample: CaptureSample) -> CaptureState {
        if !matches!(self.state, CaptureState::Capturing) {
            return self.state;
        }
        if sample.timestamp_ms < self.started_at_ms {
            return self.state;
        }
        if let Some(last) = self.last_sample_ms
            && sample.timestamp_ms < last
        {
            return self.state;
        }
        if sample.timestamp_ms.saturating_sub(self.started_at_ms) > CAPTURE_TIMEOUT_MS {
            self.fail(CaptureFailure::NotStill);
            return self.state;
        }
        if !sample.orientation.pitch_deg.is_finite() || !sample.orientation.roll_deg.is_finite() {
            return self.state;
        }

        if let Some(last) = self.last_sample_ms
            && sample.timestamp_ms.saturating_sub(last) > CAPTURE_SAMPLE_GAP_MS
        {
            self.head = 0;
            self.len = 0;
        }
        self.last_sample_ms = Some(sample.timestamp_ms);

        self.prune(sample.timestamp_ms);
        self.push(WindowSample {
            timestamp_ms: sample.timestamp_ms,
            pitch_deg: sample.orientation.pitch_deg,
            roll_deg: sample.orientation.roll_deg,
        });

        if let Some((pitch_deg, roll_deg)) = self.qualifying_average() {
            let zero = AttitudeZero::from_tilt(pitch_deg, roll_deg);
            match zero.validate() {
                Ok(()) => {
                    self.result = Some(zero);
                    self.rejected = None;
                    self.state = CaptureState::Captured;
                }
                Err(SanityError::TotalTiltTooLarge { total_tilt_deg }) => {
                    self.rejected = Some(zero);
                    self.fail(CaptureFailure::TiltTooLarge { total_tilt_deg });
                }
            }
            return self.state;
        }

        if sample.timestamp_ms.saturating_sub(self.started_at_ms) >= CAPTURE_TIMEOUT_MS {
            self.fail(CaptureFailure::NotStill);
        }
        self.state
    }

    /// Advances the timeout without a new sample.
    ///
    /// This is for a caller whose readings stopped arriving: a capture that
    /// has not qualified by `now_ms` fails with [`CaptureFailure::NotStill`].
    /// It does nothing outside [`CaptureState::Capturing`].
    pub const fn tick(&mut self, now_ms: u64) -> CaptureState {
        if matches!(self.state, CaptureState::Capturing)
            && now_ms.saturating_sub(self.started_at_ms) >= CAPTURE_TIMEOUT_MS
        {
            self.fail(CaptureFailure::NotStill);
        }
        self.state
    }

    /// Records a terminal capture failure with no result.
    const fn fail(&mut self, reason: CaptureFailure) {
        self.state = CaptureState::Failed(reason);
        self.result = None;
        self.head = 0;
        self.len = 0;
    }

    /// The sample at `offset` from the oldest retained sample.
    const fn entry(&self, offset: usize) -> WindowSample {
        self.samples[(self.head + offset) % CAPTURE_WINDOW_CAPACITY]
    }

    /// Drops samples that fall outside the still window.
    ///
    /// The newest sample at or before the window boundary is kept: it is the
    /// sample that brackets the start of the window, so sample spacing that
    /// does not divide the window exactly can still reach the full window.
    const fn prune(&mut self, now_ms: u64) {
        while self.len > 1 {
            let next = self.entry(1);
            if now_ms.saturating_sub(next.timestamp_ms) < STILL_WINDOW_MS {
                break;
            }
            self.head = (self.head + 1) % CAPTURE_WINDOW_CAPACITY;
            self.len -= 1;
        }
    }

    /// Appends `sample`, evicting the oldest when the ring is full.
    const fn push(&mut self, sample: WindowSample) {
        if self.len == CAPTURE_WINDOW_CAPACITY {
            self.head = (self.head + 1) % CAPTURE_WINDOW_CAPACITY;
            self.len -= 1;
        }
        let index = (self.head + self.len) % CAPTURE_WINDOW_CAPACITY;
        self.samples[index] = sample;
        self.len += 1;
    }

    /// The averaged tilt over the retained window if it qualifies as still.
    fn qualifying_average(&self) -> Option<(f32, f32)> {
        if self.len == 0 {
            return None;
        }
        let oldest = self.entry(0);
        let newest = self.entry(self.len - 1);
        if newest.timestamp_ms.saturating_sub(oldest.timestamp_ms) < STILL_WINDOW_MS {
            return None;
        }

        let mut pitch_min = oldest.pitch_deg;
        let mut pitch_max = oldest.pitch_deg;
        let mut roll_min = oldest.roll_deg;
        let mut roll_max = oldest.roll_deg;
        let mut pitch_sum = 0.0_f32;
        let mut roll_sum = 0.0_f32;
        for offset in 0..self.len {
            let sample = self.entry(offset);
            pitch_min = pitch_min.min(sample.pitch_deg);
            pitch_max = pitch_max.max(sample.pitch_deg);
            roll_min = roll_min.min(sample.roll_deg);
            roll_max = roll_max.max(sample.roll_deg);
            pitch_sum += sample.pitch_deg;
            roll_sum += sample.roll_deg;
        }
        if (pitch_max - pitch_min) > STILL_SPAN_LIMIT_DEG || (roll_max - roll_min) > STILL_SPAN_LIMIT_DEG {
            return None;
        }

        let count = f32::from(u16::try_from(self.len).unwrap_or(u16::MAX));
        Some((pitch_sum / count, roll_sum / count))
    }
}

impl Default for Capture {
    /// A fresh capture in [`CaptureState::Idle`].
    fn default() -> Self {
        Self::new()
    }
}

/// Reads component `index` as a big-endian `f32` from an encoded record.
const fn component_at(bytes: &[u8], index: usize) -> f32 {
    let offset = COMPONENTS_OFFSET + (index * COMPONENT_ENCODED_LEN);
    f32::from_be_bytes([bytes[offset], bytes[offset + 1], bytes[offset + 2], bytes[offset + 3]])
}

/// CRC-16/CCITT-FALSE checksum over `bytes`.
///
/// The bitwise form needs no lookup table. It detects every single-byte change,
/// including the erased-flash `0x00` to `0xFF` case.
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

/// Why an encoded Attitude Zero record was rejected.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RecordError {
    /// The input was not exactly [`ATTITUDE_ZERO_ENCODED_LEN`] bytes.
    Length {
        /// The actual length, in bytes.
        actual: usize,
    },
    /// The format version is not [`ATTITUDE_ZERO_FORMAT_VERSION`].
    UnsupportedVersion {
        /// The version found in the input.
        found: u8,
    },
    /// The stored checksum does not match the encoded payload.
    ChecksumMismatch {
        /// The checksum computed from the payload.
        expected: u16,
        /// The checksum stored in the input.
        found: u16,
    },
    /// One of the quaternion components is not finite.
    NonFinite,
    /// The quaternion is not unit length.
    NotUnitLength {
        /// The quaternion norm found in the input.
        norm: f32,
    },
    /// The stored correction's total tilt exceeds [`MAX_TOTAL_TILT_DEG`].
    TotalTiltTooLarge {
        /// The stored correction's total tilt in degrees.
        total_tilt_deg: f32,
    },
}
