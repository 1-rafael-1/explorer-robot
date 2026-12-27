//! Pure schedule and measurement aggregation for the yaw-step bench harness.
//!
//! This module is compiled only for the feature-gated firmware yaw bench
//! (`bench` feature) or the host tests (`std` feature). It owns the scripted
//! sweep schedule, the in-place rotation track mapping, and the pure
//! aggregators that turn timestamped yaw samples into the characterisation
//! summaries the harness logs: steady-state yaw rate, motion-onset delay and
//! stop distance/time. It reads no clock, touches no hardware and allocates
//! nothing; the firmware bench module performs the commands and sampling.
//!
//! Units match the rest of Drive Core: angles in degrees, timestamps and
//! durations in milliseconds, and yaw rates in degrees per second for the
//! logged summary (while [`crate::YawRateEstimator`] stays in degrees per
//! millisecond for the control law).

use crate::{RotationDirection, YawSample};

// ── Scripted schedule ─────────────────────────────────────────────────────────

/// Commanded duties (percent) for the steady-state yaw-rate sweep.
///
/// Ascending duties spanning the rolling range around the 20 % Calibration
/// Floor. Both rotation directions are measured at every duty, interleaved so
/// the net twist on the robot is small.
pub const SWEEP_DUTIES: [u8; 6] = [25, 35, 45, 55, 65, 75];

/// One steady-state sweep point: an in-place rotation direction and a duty.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SweepPoint {
    /// The rotation direction driven at this point.
    pub direction: RotationDirection,
    /// The commanded duty, in percent (0–100).
    pub duty: u8,
}

/// The number of steady-state sweep points.
pub const SWEEP_POINT_COUNT: usize = SWEEP_DUTIES.len() * 2;

/// The sweep points in execution order: clockwise then counter-clockwise at
/// each duty in [`SWEEP_DUTIES`].
pub const SWEEP_POINTS: [SweepPoint; SWEEP_POINT_COUNT] = build_sweep_points();

/// Build the sweep points from [`SWEEP_DUTIES`] in a const context.
const fn build_sweep_points() -> [SweepPoint; SWEEP_POINT_COUNT] {
    let mut points = [SweepPoint {
        direction: RotationDirection::Clockwise,
        duty: 0,
    }; SWEEP_POINT_COUNT];
    let mut index = 0;
    while index < SWEEP_DUTIES.len() {
        points[index * 2] = SweepPoint {
            direction: RotationDirection::Clockwise,
            duty: SWEEP_DUTIES[index],
        };
        points[index * 2 + 1] = SweepPoint {
            direction: RotationDirection::CounterClockwise,
            duty: SWEEP_DUTIES[index],
        };
        index += 1;
    }
    points
}

/// The duty used for the short breakaway/rest Correction Step measurements.
pub const STEP_DUTY: u8 = 60;

/// How many times each direction repeats the short Correction Step.
pub const STEP_REPEATS: u8 = 3;

/// The short Correction Step pulse duration, in milliseconds.
pub const STEP_PULSE_MS: u64 = 200;

/// The yaw displacement from the step start that counts as motion onset.
pub const STEP_ONSET_DEG: f32 = 0.2;

/// The duty used for the Short Brake versus Coast stopping comparison.
pub const STOP_DUTY: u8 = 60;

/// Sampling interval for the bench's yaw and encoder raw log, in milliseconds.
pub const SAMPLE_INTERVAL_MS: u64 = 10;

/// Spin-up interval before a steady-state measurement window, in milliseconds.
///
/// The raw `SetTracksRaw` command is guard-shaped (4 per-mille per millisecond),
/// so a 75 % start needs about 190 ms to reach its target; 400 ms leaves
/// headroom for the ramp and the initial breakaway.
pub const SWEEP_SPINUP_MS: u64 = 400;

/// The steady-state measurement window, in milliseconds.
pub const SWEEP_WINDOW_MS: u64 = 600;

/// The total yaw drift allowed inside the rest hold window, in degrees.
pub const REST_DELTA_DEG: f32 = 0.2;

/// Time the yaw must stay within [`REST_DELTA_DEG`] to confirm rest, in
/// milliseconds.
pub const REST_HOLD_MS: u64 = 200;

/// Maximum time to wait for braked rest during the routine, in milliseconds.
pub const SETTLE_TIMEOUT_MS: u64 = 1_500;

/// The total yaw drift allowed inside the stop hold window, in degrees.
pub const STOP_DELTA_DEG: f32 = 0.2;

/// Time the yaw must stay within [`STOP_DELTA_DEG`] to confirm a stop, in
/// milliseconds.
pub const STOP_HOLD_MS: u64 = 200;

/// Maximum time to observe a stop after its command, in milliseconds.
pub const STOP_TIMEOUT_MS: u64 = 2_500;

/// The stop command compared by the stop-distance measurement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StopMode {
    /// The Short Brake stop (`BrakeAll`).
    Brake,
    /// The outputs-off stop (`CoastAll`).
    Coast,
}

impl StopMode {
    /// Both stop modes in logged comparison order.
    pub const ALL: [Self; 2] = [Self::Brake, Self::Coast];

    /// The machine-readable label used in the `bench-yaw:` log lines.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Brake => "brake",
            Self::Coast => "coast",
        }
    }
}

/// The rotation direction's machine-readable log label.
#[must_use]
pub const fn direction_label(direction: RotationDirection) -> &'static str {
    match direction {
        RotationDirection::Clockwise => "CW",
        RotationDirection::CounterClockwise => "CCW",
    }
}

/// The logical left/right track speeds for an in-place rotation at `duty`.
///
/// Clockwise drives the left track forward and the right track backward;
/// counter-clockwise is the mirror. The duty is clamped to 0–100 so an
/// out-of-range schedule cannot command past full scale.
#[must_use]
pub fn rotation_tracks(direction: RotationDirection, duty: u8) -> (i8, i8) {
    let magnitude = i8::try_from(duty.min(100)).unwrap_or(i8::MAX);
    match direction {
        RotationDirection::Clockwise => (magnitude, -magnitude),
        RotationDirection::CounterClockwise => (-magnitude, magnitude),
    }
}

// ── Angle helpers ─────────────────────────────────────────────────────────────

/// Normalise an angle to (−180, 180] degrees.
#[must_use]
pub fn normalize_deg(deg: f32) -> f32 {
    let wrapped = deg % 360.0;
    if wrapped > 180.0 {
        wrapped - 360.0
    } else if wrapped < -180.0 {
        wrapped + 360.0
    } else {
        wrapped
    }
}

/// The signed shortest yaw change from `from_deg` to `to_deg`, in degrees.
#[must_use]
pub fn yaw_delta_deg(from_deg: f32, to_deg: f32) -> f32 {
    normalize_deg(to_deg - from_deg)
}

// ── Steady-state rate ────────────────────────────────────────────────────────

/// The measured steady-state yaw rate over one measurement window.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteadyStateRate {
    /// Yaw of the first accepted sample in the window, in degrees.
    pub first_yaw_deg: f32,
    /// Yaw of the last accepted sample in the window, in degrees.
    pub last_yaw_deg: f32,
    /// Window elapsed time between the first and last accepted samples, in
    /// milliseconds.
    pub elapsed_ms: u64,
    /// Number of accepted samples in the window.
    pub samples: u16,
    /// The signed average yaw rate over the window, in degrees per second.
    pub rate_deg_per_s: f32,
}

/// Aggregates a window of timestamped yaw samples into one steady-state rate.
///
/// Only strictly newer, finite yaw samples are accepted, so a repeated publish
/// cannot stretch or double-count the window. The rate is the shortest signed
/// yaw change from the first to the last sample divided by the elapsed time, so
/// a rotation that crosses the ±180° seam is handled without a wrap spike.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteadyStateTracker {
    /// The first accepted sample in the window.
    first: Option<YawSample>,
    /// The newest accepted sample in the window.
    last: Option<YawSample>,
    /// Number of accepted samples in the window.
    samples: u16,
}

impl SteadyStateTracker {
    /// Create an empty window tracker.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            first: None,
            last: None,
            samples: 0,
        }
    }

    /// Feed one sample into the window.
    ///
    /// Non-finite yaw and samples not newer than the last accepted timestamp
    /// are ignored.
    pub const fn observe(&mut self, sample: YawSample) {
        if !sample.yaw_deg.is_finite() {
            return;
        }
        if let Some(last) = self.last
            && sample.timestamp_ms <= last.timestamp_ms
        {
            return;
        }
        if self.first.is_none() {
            self.first = Some(sample);
        }
        self.last = Some(sample);
        self.samples = self.samples.saturating_add(1);
    }

    /// The steady-state rate over the accepted samples, if a positive time span
    /// exists.
    #[must_use]
    pub fn finish(&self) -> Option<SteadyStateRate> {
        let first = self.first?;
        let last = self.last?;
        let elapsed_ms = last.timestamp_ms.checked_sub(first.timestamp_ms)?;
        if elapsed_ms == 0 {
            return None;
        }
        let delta = yaw_delta_deg(first.yaw_deg, last.yaw_deg);
        #[allow(clippy::cast_precision_loss)]
        let elapsed_f = elapsed_ms as f32;
        let rate_deg_per_s = delta / elapsed_f * 1_000.0;
        if !rate_deg_per_s.is_finite() {
            return None;
        }
        Some(SteadyStateRate {
            first_yaw_deg: first.yaw_deg,
            last_yaw_deg: last.yaw_deg,
            elapsed_ms,
            samples: self.samples,
            rate_deg_per_s,
        })
    }

    /// The number of accepted samples so far.
    #[must_use]
    pub const fn samples(&self) -> u16 {
        self.samples
    }
}

impl Default for SteadyStateTracker {
    fn default() -> Self {
        Self::new()
    }
}

// ── Motion onset ─────────────────────────────────────────────────────────────

/// The first motion onset of a commanded step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MotionOnset {
    /// The timestamp of the first sample that crossed the motion threshold.
    pub onset_ms: u64,
    /// Time from the command to the onset sample, in milliseconds.
    pub delay_ms: u64,
}

/// Detects the first yaw displacement past a threshold after a command.
///
/// The displacement is measured from the yaw at the command and normalised
/// across the ±180° seam. Samples before the command are ignored; once onset is
/// recorded, later samples cannot move it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotionOnsetTracker {
    /// Timestamp of the step command, in milliseconds.
    command_ms: u64,
    /// Yaw at the command, in degrees.
    start_yaw_deg: f32,
    /// Absolute yaw displacement that counts as onset, in degrees.
    threshold_deg: f32,
    /// The first onset, if one has been observed.
    onset: Option<MotionOnset>,
}

impl MotionOnsetTracker {
    /// Start tracking onset for a command at `command_ms` from `start_yaw_deg`.
    #[must_use]
    pub const fn new(command_ms: u64, start_yaw_deg: f32, threshold_deg: f32) -> Self {
        Self {
            command_ms,
            start_yaw_deg,
            threshold_deg,
            onset: None,
        }
    }

    /// Feed one yaw sample; returns `true` when this sample records onset.
    pub fn observe(&mut self, sample: YawSample) -> bool {
        if self.onset.is_some() || !sample.yaw_deg.is_finite() || sample.timestamp_ms < self.command_ms {
            return false;
        }
        let delta = yaw_delta_deg(self.start_yaw_deg, sample.yaw_deg).abs();
        if delta < self.threshold_deg {
            return false;
        }
        self.onset = Some(MotionOnset {
            onset_ms: sample.timestamp_ms,
            delay_ms: sample.timestamp_ms.saturating_sub(self.command_ms),
        });
        true
    }

    /// The detected onset, if any.
    #[must_use]
    pub const fn onset(&self) -> Option<MotionOnset> {
        self.onset
    }
}

// ── Stop distance and time ───────────────────────────────────────────────────

/// Tracks yaw after a stop command until it rests inside a hold window.
///
/// Rest is confirmed when the yaw stays within `settle_delta_deg` of a moving
/// anchor for `hold_ms`. A sample that moves beyond the window resets the anchor
/// and the last-movement time, so a coasting robot is not accepted as stopped
/// early. The reported stop time is the last movement sample relative to the
/// stop command and the distance is the shortest signed yaw change from the
/// stop yaw to the resting yaw.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StopTracker {
    /// Timestamp of the stop command, in milliseconds.
    stop_ms: u64,
    /// Yaw at the stop command, in degrees.
    stop_yaw_deg: f32,
    /// Total yaw drift allowed inside the hold window, in degrees.
    settle_delta_deg: f32,
    /// Time the yaw must stay inside the window to confirm rest, in
    /// milliseconds.
    hold_ms: u64,
    /// Anchor yaw of the current still window, in degrees.
    anchor_yaw_deg: f32,
    /// Timestamp the current still window started, in milliseconds.
    anchor_ms: u64,
    /// Timestamp of the newest accepted sample, in milliseconds.
    last_ms: u64,
    /// Timestamp the yaw last moved beyond the still window, in milliseconds.
    last_move_ms: u64,
    /// Timestamp when rest was confirmed, if it has been.
    stopped_ms: Option<u64>,
    /// Number of accepted samples.
    samples: u16,
}

impl StopTracker {
    /// Start tracking a stop commanded at `stop_ms` from `stop_yaw_deg`.
    #[must_use]
    pub const fn new(stop_ms: u64, stop_yaw_deg: f32, settle_delta_deg: f32, hold_ms: u64) -> Self {
        Self {
            stop_ms,
            stop_yaw_deg,
            settle_delta_deg,
            hold_ms,
            anchor_yaw_deg: stop_yaw_deg,
            anchor_ms: stop_ms,
            last_ms: stop_ms,
            last_move_ms: stop_ms,
            stopped_ms: None,
            samples: 0,
        }
    }

    /// Feed one yaw sample; returns `true` when this sample confirms rest.
    ///
    /// Samples at or before the last accepted timestamp and non-finite yaw are
    /// ignored. Once rest is confirmed the tracker keeps the confirmed state.
    pub fn observe(&mut self, sample: YawSample) -> bool {
        if self.stopped_ms.is_some() || !sample.yaw_deg.is_finite() || sample.timestamp_ms <= self.last_ms {
            return false;
        }
        let drift = yaw_delta_deg(self.anchor_yaw_deg, sample.yaw_deg).abs();
        if drift > self.settle_delta_deg {
            self.anchor_yaw_deg = sample.yaw_deg;
            self.anchor_ms = sample.timestamp_ms;
            self.last_move_ms = sample.timestamp_ms;
        }
        self.last_ms = sample.timestamp_ms;
        self.samples = self.samples.saturating_add(1);
        if sample.timestamp_ms.saturating_sub(self.anchor_ms) >= self.hold_ms {
            self.stopped_ms = Some(self.last_move_ms);
            return true;
        }
        false
    }

    /// Whether rest has been confirmed.
    #[must_use]
    pub const fn stopped(&self) -> bool {
        self.stopped_ms.is_some()
    }

    /// The newest accepted yaw, in degrees.
    #[must_use]
    pub const fn rest_yaw_deg(&self) -> f32 {
        self.anchor_yaw_deg
    }

    /// Number of accepted samples.
    #[must_use]
    pub const fn samples(&self) -> u16 {
        self.samples
    }

    /// Time from the stop command to rest (or to the newest sample while still
    /// moving), in milliseconds.
    #[must_use]
    pub fn stop_time_ms(&self) -> u64 {
        self.stopped_ms.unwrap_or(self.last_ms).saturating_sub(self.stop_ms)
    }

    /// The shortest signed yaw change from the stop yaw to the resting yaw.
    #[must_use]
    pub fn stop_distance_deg(&self) -> f32 {
        yaw_delta_deg(self.stop_yaw_deg, self.anchor_yaw_deg)
    }
}
