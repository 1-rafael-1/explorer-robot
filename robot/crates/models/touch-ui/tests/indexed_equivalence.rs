//! Host-side rendered-output equivalence tests between the RGB565 reference
//! path and the 4-bit indexed display path.
//!
//! Every screen fixture is rendered twice: once into a recording `DrawTarget`
//! that captures an RGB565 frame, and once into an `IndexedSt7789` backed by a
//! 38,400-byte framebuffer and the `touch-ui` palette. The indexed frame is
//! flushed to a mock SPI device and the captured `RAMWR` payload is compared
//! byte-for-byte with the big-endian RGB565 reference frame. A colour outside
//! the palette trips the driver's `debug_assert!` while rendering and would
//! also break the byte comparison outside debug builds.

// The embedded-hal traits require `async fn`, but the mock resolves on its
// first poll and therefore has nothing to await.
#![allow(clippy::unused_async_trait_impl)]

use core::{
    convert::Infallible,
    future::Future,
    pin::pin,
    task::{Context, Poll, Waker},
};
use std::{
    cell::RefCell,
    panic::{AssertUnwindSafe, catch_unwind},
    rc::Rc,
};

use attitude_cal::ATTITUDE_ZERO_FORMAT_VERSION;
use dmp_cal::{CompassStep, DMP_BIAS_FORMAT_VERSION};
use embedded_graphics::{
    Pixel,
    draw_target::DrawTarget,
    geometry::{OriginDimensions, Point, Size},
    pixelcolor::{IntoStorage, Rgb565},
};
use embedded_hal::digital::OutputPin;
use embedded_hal_async::spi::{ErrorType, Operation, SpiDevice};
use link_state::{
    BridgeFlags, BridgeStatus, ControlOutcome, LinkState, Peer, Presence, Snapshot as LinkSnapshot, Station,
    StationSsid,
};
use motor_cal::RECORD_FORMAT_VERSION;
use st7789_async::IndexedSt7789;
use touch_ui::{
    AttitudeCalibrationSnapshot, AttitudeCalibrationState, AttitudeFailure, AttitudeZeroSummary, BasicMotorReadout,
    BasicMotorSummary, BasicMotorSummaryBuilder, BuildIdentity, CalibrationSummary, Correction, Direction,
    DirectionCalibrationSummary, DistanceCalibrationResult, DistanceCalibrationSummary, DmpBiasSummary,
    DmpCalibrationSnapshot, DmpCheckState, DmpHint, FloorState, InfoPage, MotorCalibrationSummary, Procedure,
    PromptView, ProtectionState, RangeStatusName, RangefinderPairSummary, RangefinderSensorSummary,
    RangefinderTestReadout, Readout, ResetCause, Screen, SensorReadout, SensorState, StatusView, StepIndex,
    StraightDriveLegResult, StraightDrivePhase, StraightDriveReadout, StraightDriveSummary, SummaryStatus, SystemInfo,
    TestLeg, Track, TurnsTestPhase, TurnsTestReadout, TurnsTestStatus, TurnsTestStepResult, TurnsTestSummary, Ui,
    ValueFlow,
    basic_motor::SUMMARY_POWERS,
    buffer::TextBuf,
    geometry::{FB_H, FB_W},
    imu::{Euler, ImuHealth, ImuReadout, ImuReadoutKind, MagDiagnostics, Vector3},
    palette::PALETTE,
    radar,
    system_info::CalibrationStatus,
    turns_test::TURNS_PER_BLOCK,
};

/// Panel width in pixels.
const WIDTH: u16 = 320;
/// Panel height in pixels.
const HEIGHT: u16 = 240;
/// Number of pixels in one full frame.
const PIXELS: usize = 320 * 240;
/// Size of the packed 4-bit framebuffer in bytes.
const INDEXED_BYTES: usize = PIXELS / 2;
/// Size of one full big-endian RGB565 wire frame in bytes.
const WIRE_BYTES: usize = PIXELS * 2;
/// Column address set command.
const CASET: u8 = 0x2A;
/// Row address set command.
const RASET: u8 = 0x2B;
/// Memory write command.
const RAMWR: u8 = 0x2C;

/// The data/command line level recorded with an SPI write.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Level {
    /// Logic low: command bytes.
    Low,
    /// Logic high: data bytes.
    High,
}

/// An output pin mock that records its level in shared state.
struct RecordingDc {
    /// Shared data/command line level.
    level: Rc<RefCell<Level>>,
}

impl embedded_hal::digital::ErrorType for RecordingDc {
    type Error = Infallible;
}

impl OutputPin for RecordingDc {
    fn set_low(&mut self) -> Result<(), Self::Error> {
        *self.level.borrow_mut() = Level::Low;
        Ok(())
    }

    fn set_high(&mut self) -> Result<(), Self::Error> {
        *self.level.borrow_mut() = Level::High;
        Ok(())
    }
}

/// A recording `SpiDevice` that tags each write with the current DC level.
struct RecordingSpi {
    /// Shared data/command line level.
    dc_level: Rc<RefCell<Level>>,
    /// Every SPI write, tagged with the DC level at the time of the write.
    writes: Vec<(Level, Vec<u8>)>,
}

impl ErrorType for RecordingSpi {
    type Error = Infallible;
}

impl SpiDevice<u8> for RecordingSpi {
    async fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), Self::Error> {
        for operation in operations.iter_mut() {
            if let Operation::Write(bytes) = operation {
                let level = *self.dc_level.borrow();
                self.writes.push((level, bytes.to_vec()));
            }
        }
        Ok(())
    }
}

/// The SPI traffic split by data/command line level.
#[derive(Default)]
struct Traffic {
    /// Command bytes sent with the data/command line low.
    commands: Vec<u8>,
    /// Payload bytes sent after `CASET`.
    caset: Vec<u8>,
    /// Payload bytes sent after `RASET`.
    raset: Vec<u8>,
    /// Payload bytes sent after `RAMWR`.
    ramwr: Vec<u8>,
}

/// Build a recording data/command pin and SPI device pair.
fn recording_pair() -> (RecordingDc, RecordingSpi) {
    let dc_level = Rc::new(RefCell::new(Level::High));
    let spi = RecordingSpi {
        dc_level: Rc::clone(&dc_level),
        writes: Vec::new(),
    };
    let dc = RecordingDc { level: dc_level };
    (dc, spi)
}

/// Split recorded writes into command and payload streams.
fn parse_traffic(writes: &[(Level, Vec<u8>)]) -> Traffic {
    let mut traffic = Traffic::default();
    let mut current = None;
    for (level, bytes) in writes {
        match level {
            Level::Low => {
                assert_eq!(bytes.len(), 1, "commands are single-byte writes");
                let command = bytes[0];
                traffic.commands.push(command);
                current = Some(command);
            }
            Level::High => match current {
                Some(CASET) => traffic.caset.extend_from_slice(bytes),
                Some(RASET) => traffic.raset.extend_from_slice(bytes),
                Some(RAMWR) => traffic.ramwr.extend_from_slice(bytes),
                Some(_) | None => {}
            },
        }
    }
    traffic
}

/// The big-endian `CASET`/`RASET` payload for an inclusive address window.
fn address_window(start: u16, end: u16) -> Vec<u8> {
    let mut bytes = Vec::with_capacity(4);
    bytes.extend_from_slice(&start.to_be_bytes());
    bytes.extend_from_slice(&end.to_be_bytes());
    bytes
}

/// Drive `fut` to completion on the calling thread.
///
/// Only valid for futures that resolve without external wake-ups: the recording
/// SPI device is ready on its first poll, so a no-op waker is sufficient.
fn block_on<F: Future>(fut: F) -> F::Output {
    let mut cx = Context::from_waker(Waker::noop());
    let mut fut = pin!(fut);
    loop {
        if let Poll::Ready(value) = fut.as_mut().poll(&mut cx) {
            return value;
        }
    }
}

/// A `DrawTarget` that records every drawn pixel into a full RGB565 frame.
struct RecordingDisplay {
    /// Pixels in row-major order.
    pixels: Vec<Rgb565>,
}

impl RecordingDisplay {
    /// A frame filled with black until the first full-frame clear.
    fn new() -> Self {
        Self {
            pixels: vec![Rgb565::new(0, 0, 0); PIXELS],
        }
    }

    /// The recorded frame as big-endian RGB565 wire bytes.
    fn wire_bytes(&self) -> Vec<u8> {
        let mut wire = Vec::with_capacity(WIRE_BYTES);
        for pixel in &self.pixels {
            wire.extend_from_slice(&pixel.into_storage().to_be_bytes());
        }
        wire
    }
}

impl Default for RecordingDisplay {
    fn default() -> Self {
        Self::new()
    }
}

impl OriginDimensions for RecordingDisplay {
    fn size(&self) -> Size {
        Size::new(u32::from(WIDTH), u32::from(HEIGHT))
    }
}

impl DrawTarget for RecordingDisplay {
    type Color = Rgb565;
    type Error = Infallible;

    fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = Pixel<Self::Color>>,
    {
        for Pixel(point, color) in pixels {
            let Ok(x) = usize::try_from(point.x) else {
                continue;
            };
            let Ok(y) = usize::try_from(point.y) else {
                continue;
            };
            if x >= usize::from(WIDTH) || y >= usize::from(HEIGHT) {
                continue;
            }
            self.pixels[y * usize::from(WIDTH) + x] = color;
        }
        Ok(())
    }
}

/// Assert that `ui` renders identically through the indexed and RGB565 paths.
fn assert_equivalent(name: &str, ui: &Ui, chunk_size: usize) {
    let mut reference = RecordingDisplay::new();
    assert!(ui.render(&mut reference).is_ok(), "{name}: reference render failed");
    let expected = reference.wire_bytes();
    assert_eq!(expected.len(), WIRE_BYTES, "{name}: reference frame size");

    let mut framebuffer = vec![0u8; INDEXED_BYTES];
    let (dc, spi) = recording_pair();
    let mut display = IndexedSt7789::new(spi, dc, &mut framebuffer, WIDTH, HEIGHT, &PALETTE);
    let rendered = catch_unwind(AssertUnwindSafe(|| ui.render(&mut display)));
    assert!(
        rendered.is_ok(),
        "{name}: indexed render panicked; the UI may draw a colour outside the palette"
    );
    assert!(matches!(rendered, Ok(Ok(()))), "{name}: indexed render failed");

    let mut chunk = vec![0u8; chunk_size];
    let flushed = block_on(display.flush(&mut chunk));
    assert!(flushed.is_ok(), "{name}: indexed flush failed");
    let (spi, _dc) = display.release();
    let traffic = parse_traffic(&spi.writes);

    assert_eq!(
        traffic.commands.as_slice(),
        [CASET, RASET, RAMWR],
        "{name}: unexpected command sequence"
    );
    assert_eq!(
        traffic.caset,
        address_window(0, WIDTH - 1),
        "{name}: unexpected CASET window"
    );
    assert_eq!(
        traffic.raset,
        address_window(0, HEIGHT - 1),
        "{name}: unexpected RASET window"
    );
    assert_eq!(traffic.ramwr.len(), WIRE_BYTES, "{name}: RAMWR payload size");
    assert_eq!(
        traffic.ramwr, expected,
        "{name}: indexed wire bytes differ from the RGB565 reference"
    );
}

/// Every detail page the System Info tree ships.
const fn all_info_pages() -> [InfoPage; 9] {
    [
        InfoPage::Firmware,
        InfoPage::Power,
        InfoPage::MotorCal,
        InfoPage::MotorCurve,
        InfoPage::Distance,
        InfoPage::Dmp,
        InfoPage::Attitude,
        InfoPage::Runtime,
        InfoPage::Sensors,
    ]
}

/// Every value-entry flow the UI ships.
const fn all_value_flows() -> [ValueFlow; 3] {
    [
        ValueFlow::DistanceCalibration,
        ValueFlow::DistanceCalibrationReverse,
        ValueFlow::AttemptStraight,
    ]
}

/// A short fixture name for `flow`.
const fn value_flow_name(flow: ValueFlow) -> &'static str {
    match flow {
        ValueFlow::DistanceCalibration => "value-distance-calibration",
        ValueFlow::DistanceCalibrationReverse => "value-distance-calibration-reverse",
        ValueFlow::AttemptStraight => "value-attempt-straight",
    }
}

/// A full calibration summary for the System Info pages.
const fn sample_calibration() -> CalibrationSummary {
    let corrections = [
        Some(Correction::Factor(1000)),
        Some(Correction::Factor(970)),
        Some(Correction::Factor(960)),
        Some(Correction::Factor(950)),
    ];
    CalibrationSummary {
        motor: MotorCalibrationSummary {
            record_version: Some(RECORD_FORMAT_VERSION),
            run_id: Some(7),
            floor_percent: Some(20),
            breakaways: [Some(20), Some(30), Some(40), Some(50)],
            counts: [
                [Some(400), Some(600), Some(800), Some(1000)],
                [Some(410), Some(610), Some(810), Some(1010)],
                [Some(420), Some(620), Some(820), Some(1020)],
                [Some(430), Some(630), Some(830), Some(1030)],
            ],
            corrections: [corrections; 4],
        },
        distance: DistanceCalibrationSummary {
            forward: DirectionCalibrationSummary {
                counts_per_cm: Some(17.4),
                counts_per_rev: Some(1740.0),
                measured: true,
                speed_trim: Some(17.4 / 17.6),
            },
            reverse: DirectionCalibrationSummary {
                counts_per_cm: Some(17.6),
                counts_per_rev: Some(1760.0),
                measured: true,
                speed_trim: Some(1.0),
            },
            record_version: Some(RECORD_FORMAT_VERSION),
        },
        dmp: DmpBiasSummary {
            snapshot_version: Some(DMP_BIAS_FORMAT_VERSION),
            bias: Some([1, -2, 3, -4, 5, -6, 7, -8, 9]),
        },
        attitude_zero: AttitudeZeroSummary {
            record_version: Some(ATTITUDE_ZERO_FORMAT_VERSION),
            pitch_deg: Some(2.5),
            roll_deg: Some(-1.25),
        },
    }
}

/// A full System Info snapshot for the detail-page fixtures.
const fn sample_system_info() -> SystemInfo {
    SystemInfo {
        battery_level: Some(87),
        battery_voltage: Some(7.4),
        rail_voltage: Some(8.1),
        compensation: Some(0.83),
        sample_age_ms: Some(1234),
        robot_identity: BuildIdentity {
            version_major: 1,
            version_minor: 2,
            version_patch: 3,
            commit: Some(*b"a1b2c3d4"),
            dirty: true,
            build_unix: 1_731_234_567,
        },
        bridge_identity: Some(BuildIdentity {
            version_major: 4,
            version_minor: 5,
            version_patch: 6,
            commit: Some(*b"deadbeef"),
            dirty: false,
            build_unix: 1_731_239_999,
        }),
        protocol_major: 2,
        protocol_minor: 3,
        motor_calibration: CalibrationStatus::Loaded,
        distance_calibration: CalibrationStatus::Loaded,
        dmp_calibration: CalibrationStatus::Loaded,
        attitude_calibration: CalibrationStatus::Loaded,
        calibration: sample_calibration(),
        uptime_ms: 3_723_000,
        reset_cause: ResetCause::Watchdog,
        lidar: SensorState::Streaming,
        rangefinder: Some(RangefinderPairSummary {
            pair: ProtectionState::Armed,
            front: RangefinderSensorSummary {
                state: ProtectionState::Armed,
                range_mm: Some(123),
                status: Some(RangeStatusName::Valid),
            },
            rear: RangefinderSensorSummary {
                state: ProtectionState::Degraded,
                range_mm: Some(812),
                status: Some(RangeStatusName::SignalFail),
            },
        }),
        imu: Some(SensorState::Streaming),
    }
}

/// A fully populated six-axis IMU readout.
const fn sample_readout() -> ImuReadout {
    ImuReadout::waiting(ImuReadoutKind::SixAxis)
        .with_health(ImuHealth::Live, 0)
        .with_orientation(Euler {
            yaw: 12.3,
            pitch: -45.6,
            roll: 78.9,
        })
        .with_raw_accel(Vector3 {
            x: 0.01,
            y: -0.02,
            z: 1.0,
        })
        .with_raw_gyro(Vector3 {
            x: 1.2,
            y: -3.4,
            z: 5.6,
        })
        .with_calibrated_gyro(Vector3 {
            x: -1.2,
            y: 3.4,
            z: -5.6,
        })
}

/// The XY-plane remap headings the nine-axis readout carries.
const SAMPLE_REMAP_XY: [f32; 8] = [-179.0, -135.0, -90.0, -45.0, 0.0, 45.0, 90.0, 134.0];
/// The XZ-plane remap headings the nine-axis readout carries.
const SAMPLE_REMAP_XZ: [f32; 8] = [-180.0, -90.0, -1.0, 0.0, 1.0, 90.0, 179.0, 180.0];
/// The YZ-plane remap headings the nine-axis readout carries.
const SAMPLE_REMAP_YZ: [f32; 8] = [0.0, 10.0, -10.0, 100.0, -100.0, 45.0, -45.0, 90.0];

/// A fully populated nine-axis IMU readout.
const fn sample_nine_axis_readout() -> ImuReadout {
    ImuReadout::waiting(ImuReadoutKind::NineAxis)
        .with_health(ImuHealth::Live, 0)
        .with_orientation(Euler {
            yaw: 12.3,
            pitch: -45.6,
            roll: 78.9,
        })
        .with_raw_accel(Vector3 {
            x: 0.01,
            y: -0.02,
            z: 1.0,
        })
        .with_raw_gyro(Vector3 {
            x: 1.2,
            y: -3.4,
            z: 5.6,
        })
        .with_calibrated_gyro(Vector3 {
            x: -1.2,
            y: 3.4,
            z: -5.6,
        })
        .with_raw_mag(Vector3 {
            x: 12.3,
            y: -45.6,
            z: 78.9,
        })
        .with_calibrated_mag(Vector3 {
            x: -1.5,
            y: 2.5,
            z: -3.5,
        })
        .with_dmp_calibration(CalibrationStatus::Loaded)
        .with_mag_available(true)
        .with_mag(MagDiagnostics {
            norm: 50.0,
            use_mag: true,
            raw_heading: -179.0,
            tilt_heading: Some(45.6),
            remap_xy: SAMPLE_REMAP_XY,
            remap_xz: SAMPLE_REMAP_XZ,
            remap_yz: SAMPLE_REMAP_YZ,
        })
}

/// A fully populated Rangefinder Test readout.
const fn sample_rangefinder() -> RangefinderTestReadout {
    RangefinderTestReadout {
        front: SensorReadout {
            state: Some(ProtectionState::Armed),
            range_mm: Some(123),
            status: Some(RangeStatusName::Valid),
            raw_status: Some(11),
            signal_rate: Some(1574),
            ambient_rate: Some(51),
            floor: Some(FloorState::Floor),
            age_ms: Some(10),
        },
        rear: SensorReadout {
            state: Some(ProtectionState::Degraded),
            range_mm: Some(812),
            status: Some(RangeStatusName::SignalFail),
            raw_status: Some(4),
            signal_rate: Some(1000),
            ambient_rate: Some(200),
            floor: Some(FloorState::Drop),
            age_ms: Some(20),
        },
        pair: Some(ProtectionState::Degraded),
        floor_drop: Some(true),
        threshold_mm: 400,
    }
}

/// A step position within the twenty-step motor cycle.
const fn motor_step(position: u8) -> StepIndex {
    StepIndex { position, total: 20 }
}

/// A running Basic Motor Test readout.
const fn sample_basic_motor() -> BasicMotorReadout {
    let mut readout = BasicMotorReadout::waiting();
    readout.start_pair(
        Direction::Forward,
        60,
        motor_step(12),
        Correction::Factor(930),
        Correction::Identity,
    );
    readout.sample(583, 568);
    readout
}

/// The ten Power Steps of one Test Leg.
const TEN_POWERS: [u8; 10] = [10, 20, 30, 40, 50, 60, 70, 80, 90, 100];
/// The four Test Legs in cycle order.
const SUMMARY_LEGS: [TestLeg; 4] = [
    TestLeg {
        track: Track::Left,
        direction: Direction::Forward,
    },
    TestLeg {
        track: Track::Left,
        direction: Direction::Reverse,
    },
    TestLeg {
        track: Track::Right,
        direction: Direction::Forward,
    },
    TestLeg {
        track: Track::Right,
        direction: Direction::Reverse,
    },
];
/// Breakaways for the healthy Basic Motor Test summary.
const SUMMARY_BREAKAWAYS: [u8; 4] = [20, 30, 40, 10];
/// Counts at the four tabulated points for the healthy summary.
const SUMMARY_COUNTS: [[Option<u16>; 4]; 4] = [
    [Some(120), Some(180), Some(240), Some(250)],
    [Some(130), Some(190), Some(250), Some(260)],
    [Some(140), Some(200), Some(260), Some(270)],
    [Some(150), Some(210), Some(270), Some(280)],
];
/// Corrections for the healthy Basic Motor Test summary.
const SUMMARY_CORRECTIONS: [Correction; 4] = [
    Correction::Identity,
    Correction::Raw,
    Correction::Factor(930),
    Correction::Factor(1000),
];

/// A healthy Basic Motor Test Result Report summary.
fn sample_basic_motor_summary() -> BasicMotorSummary {
    let mut builder = BasicMotorSummaryBuilder::new();
    for (index, leg) in SUMMARY_LEGS.into_iter().enumerate() {
        for power in TEN_POWERS {
            let moved = power >= SUMMARY_BREAKAWAYS[index];
            let point = SUMMARY_POWERS.iter().position(|&summary_power| summary_power == power);
            let count = point.map_or(Some(500), |point| SUMMARY_COUNTS[index][point]);
            builder.record(leg, power, count, moved, SUMMARY_CORRECTIONS[index]);
        }
    }
    builder.build()
}

/// One completed Straight Drive leg.
const fn straight_drive_leg(
    target_cm: f32,
    achieved_left_cm: f32,
    achieved_right_cm: f32,
    duration_ms: u64,
    reference_yaw_deg: f32,
    final_yaw_deg: f32,
) -> StraightDriveLegResult {
    StraightDriveLegResult {
        target_cm: Some(target_cm),
        achieved_left_cm: Some(achieved_left_cm),
        achieved_right_cm: Some(achieved_right_cm),
        duration_ms: Some(duration_ms),
        reference_yaw_deg: Some(reference_yaw_deg),
        final_yaw_deg: Some(final_yaw_deg),
    }
}

/// A healthy Straight Drive Result Report summary.
const fn sample_straight_drive_summary() -> StraightDriveSummary {
    StraightDriveSummary::empty()
        .with_forward(straight_drive_leg(150.0, 149.7, 149.9, 3_400, 10.0, 10.3))
        .with_reverse(straight_drive_leg(150.0, 150.1, 150.3, 3_200, 10.3, 10.2))
}

/// One completed 90-degree turn.
const fn turns_step(
    target_deg: f32,
    error_deg: f32,
    start_yaw_deg: f32,
    final_yaw_deg: f32,
    duration_ms: u64,
) -> TurnsTestStepResult {
    TurnsTestStepResult {
        target_deg: Some(target_deg),
        error_deg: Some(error_deg),
        start_yaw_deg: Some(start_yaw_deg),
        final_yaw_deg: Some(final_yaw_deg),
        duration_ms: Some(duration_ms),
        status: Some(TurnsTestStatus::Success),
    }
}

/// Starting yaw for each turn in the left block.
const LEFT_TURN_STARTS: [f32; 4] = [10.0, 100.0, 190.0, 280.0];
/// Starting yaw for each turn in the right block.
const RIGHT_TURN_STARTS: [f32; 4] = [200.0, 110.0, 20.0, -70.0];
/// Controller errors in the left turn block.
const LEFT_TURN_ERRORS: [f32; 4] = [0.4, -0.1, 0.2, 0.1];
/// Controller errors in the right turn block.
const RIGHT_TURN_ERRORS: [f32; 4] = [-0.2, 0.3, -0.1, -0.2];

/// A healthy eight-turn Turns Test Result Report summary.
fn sample_turns_test_summary() -> TurnsTestSummary {
    let mut summary = TurnsTestSummary::empty();
    for (index, (start, error)) in LEFT_TURN_STARTS.into_iter().zip(LEFT_TURN_ERRORS).enumerate() {
        let next = start + 90.0;
        summary = summary.with_left_step(index, turns_step(90.0, error, start, next - error, 1_800));
    }
    let last = usize::from(TURNS_PER_BLOCK) - 1;
    for (index, (start, error)) in RIGHT_TURN_STARTS.into_iter().zip(RIGHT_TURN_ERRORS).enumerate() {
        let final_yaw = if index == last { 10.3 } else { start - 90.0 };
        summary = summary.with_right_step(index, turns_step(90.0, error, start, final_yaw, 1_900));
    }
    summary
}

/// A saved Distance Calibration Result Report.
const fn sample_distance_result() -> DistanceCalibrationResult {
    DistanceCalibrationResult::empty(Direction::Forward)
        .with_measurement(2_604, 150, 17.36, 330.0)
        .with_status(SummaryStatus::Saved)
}

/// A representative Bridge Status for the Link fixtures.
const fn sample_bridge_status() -> BridgeStatus {
    BridgeStatus {
        rssi_dbm: Some(-57),
        channel: Some(6),
        station: Station::Associated,
        flags: BridgeFlags {
            provisioned: true,
            setup_open: false,
            link_ready: true,
        },
        uart_dropped_bytes: 1,
        dma_stalls: 2,
        crc_failures: 3,
        resyncs: 4,
        wdt_feeds: 5,
        wdt_withheld: 6,
        ssid: None,
    }
}

/// A live link snapshot carrying `control` and an optional Station Network SSID.
fn link_snapshot(control: ControlOutcome, ssid: Option<&[u8]>) -> LinkSnapshot {
    let mut state = LinkState::new();
    state.set_presence(Presence::Ready);
    state.set_peer(Peer::PeerLive);
    state.set_control(control);
    let mut status = sample_bridge_status();
    status.ssid = ssid.and_then(StationSsid::new);
    state.set_bridge_status(status, 0);
    state.snapshot(0)
}

/// A UI showing `view` on the running Status screen.
fn shown_status(view: &StatusView) -> Ui {
    let mut ui = Ui::new();
    assert!(ui.show_status(*view));
    assert_eq!(ui.screen(), Screen::Status);
    ui
}

/// A UI showing `view` on the guided Prompt screen.
fn shown_prompt(view: PromptView) -> Ui {
    let mut ui = Ui::new();
    assert!(ui.show_prompt(view));
    assert_eq!(ui.screen(), Screen::Prompt);
    ui
}

/// Representative Status fixtures, one for every readout variant.
fn readout_status_fixtures() -> Vec<(&'static str, StatusView)> {
    vec![
        (
            "status-imu-six-axis",
            StatusView::for_procedure(Procedure::Imu6Axis, "6-axis streaming")
                .with_readout(Readout::Imu(sample_readout()))
                .with_progress(60),
        ),
        (
            "status-imu-nine-axis",
            StatusView::for_procedure(Procedure::Imu9Axis, "9-axis streaming")
                .with_readout(Readout::Imu(sample_nine_axis_readout()))
                .with_progress(60),
        ),
        (
            "status-rangefinder",
            StatusView::for_procedure(Procedure::RangefinderTest, "Rangefinder test")
                .with_readout(Readout::Rangefinder(sample_rangefinder()))
                .with_progress(40),
        ),
        (
            "status-basic-motor",
            StatusView::for_procedure(Procedure::BasicMotor, "Basic motor test")
                .with_readout(Readout::BasicMotor(sample_basic_motor()))
                .with_progress(40),
        ),
        (
            "status-basic-motor-summary",
            StatusView::for_procedure(Procedure::BasicMotor, "Basic motor test")
                .with_readout(Readout::BasicMotorSummary(sample_basic_motor_summary()))
                .finished(),
        ),
        (
            "status-straight-drive",
            StatusView::for_procedure(Procedure::StraightDrive, "Straight drive")
                .with_readout(Readout::StraightDrive(StraightDriveReadout::with_phase(
                    StraightDrivePhase::Forward,
                )))
                .with_progress(20),
        ),
        (
            "status-straight-drive-summary",
            StatusView::for_procedure(Procedure::StraightDrive, "Straight drive")
                .with_readout(Readout::StraightDriveSummary(sample_straight_drive_summary()))
                .finished(),
        ),
        (
            "status-turns-test",
            StatusView::for_procedure(Procedure::Turns, "Turns test")
                .with_readout(Readout::TurnsTest(TurnsTestReadout::with_phase(TurnsTestPhase::turn(
                    5,
                ))))
                .with_progress(62),
        ),
        (
            "status-turns-test-summary",
            StatusView::for_procedure(Procedure::Turns, "Turns test")
                .with_readout(Readout::TurnsTestSummary(sample_turns_test_summary()))
                .finished(),
        ),
        (
            "status-distance-calibration",
            StatusView::for_procedure(Procedure::DistanceCalibration, "Calibration saved")
                .with_readout(Readout::DistanceCalibration(sample_distance_result()))
                .finished(),
        ),
    ]
}

/// Menu and list fixtures, including every System Info and value-entry screen.
fn list_fixtures() -> Vec<(&'static str, Ui)> {
    let mut fixtures = vec![("main-menu", Ui::new())];
    for (name, screen) in [
        ("calibrate", Screen::Calibrate),
        ("drive-mode", Screen::DriveMode),
        ("test-mode", Screen::TestMode),
    ] {
        let mut ui = Ui::new();
        assert!(ui.show_screen(screen));
        assert_eq!(ui.screen(), screen);
        fixtures.push((name, ui));
    }

    for (name, screen) in [
        ("system-info", Screen::SystemInfo),
        ("system-info-calibration", Screen::SystemInfoCalibration),
    ] {
        let mut ui = Ui::new();
        assert!(ui.set_system_info(sample_system_info()));
        assert!(ui.show_screen(screen));
        assert_eq!(ui.screen(), screen);
        fixtures.push((name, ui));
    }

    for page in all_info_pages() {
        let mut ui = Ui::new();
        assert!(ui.set_system_info(sample_system_info()));
        let screen = Screen::InfoPage(page);
        assert!(ui.show_screen(screen));
        assert_eq!(ui.screen(), screen);
        fixtures.push((page.title(), ui));
    }

    for flow in all_value_flows() {
        let mut ui = Ui::new();
        assert!(ui.show_value_entry(flow));
        assert_eq!(ui.screen(), Screen::ValueEntry(flow));
        fixtures.push((value_flow_name(flow), ui));
    }

    fixtures
}

/// Representative Status content fixtures outside the typed readouts.
fn status_fixtures() -> Vec<(&'static str, Ui)> {
    let mut label = TextBuf::new();
    label.fill(format_args!("Drive 150 cm"));
    let mut fixtures = vec![
        (
            "status-running",
            shown_status(&StatusView::new("Basic Motor Test", "Running", Screen::TestMode).with_progress(25)),
        ),
        (
            "status-manual-drive",
            shown_status(&StatusView::new("Manual Drive", "", Screen::MainMenu).with_text_body(label)),
        ),
        (
            "status-finished",
            shown_status(&StatusView::new("Motor", "Zero encoder - check wiring", Screen::Calibrate).finished()),
        ),
    ];
    for (name, view) in readout_status_fixtures() {
        fixtures.push((name, shown_status(&view)));
    }
    fixtures
}

/// Representative prompt fixtures for both prompt surfaces and every state.
fn prompt_fixtures() -> Vec<(&'static str, Ui)> {
    let dmp_check = DmpCalibrationSnapshot {
        step: CompassStep::NorthCheck,
        heading_deg: Some(5.0),
        target_heading_deg: Some(0.0),
        accuracy: Some(3),
        hint: DmpHint::None,
        check: DmpCheckState::Waiting,
        redo: true,
        prior_status: CalibrationStatus::Loaded,
    };
    let attitude_captured = AttitudeCalibrationSnapshot {
        state: AttitudeCalibrationState::Captured,
        raw_pitch_deg: Some(-1.25),
        raw_roll_deg: Some(0.5),
        captured_pitch_deg: Some(1.5),
        captured_roll_deg: Some(-2.25),
        progress: Some(100),
    };
    let attitude_failed = AttitudeCalibrationSnapshot {
        state: AttitudeCalibrationState::Failed(AttitudeFailure::TotalTiltTooLarge { total_tilt_deg: 12.5 }),
        raw_pitch_deg: Some(-1.25),
        raw_roll_deg: Some(0.5),
        captured_pitch_deg: None,
        captured_roll_deg: None,
        progress: None,
    };
    vec![
        (
            "prompt-dmp-start",
            shown_prompt(DmpCalibrationSnapshot::starting().prompt_view()),
        ),
        ("prompt-dmp-check", shown_prompt(dmp_check.prompt_view())),
        (
            "prompt-attitude-ready",
            shown_prompt(AttitudeCalibrationSnapshot::starting().prompt_view()),
        ),
        (
            "prompt-attitude-captured",
            shown_prompt(attitude_captured.prompt_view()),
        ),
        ("prompt-attitude-failed", shown_prompt(attitude_failed.prompt_view())),
    ]
}

/// Room Scan and Link fixtures, including both radar presence states.
fn room_and_link_fixtures() -> Vec<(&'static str, Ui)> {
    let mut no_data = Ui::new();
    assert!(no_data.show_screen(Screen::RoomScan));

    let mut with_frame = Ui::new();
    assert!(with_frame.show_screen(Screen::RoomScan));
    let mut slots: radar::Slots = [None; radar::SLOTS];
    slots[0] = Some(120.0);
    slots[45] = Some(230.0);
    slots[90] = Some(350.0);
    slots[180] = Some(480.0);
    slots[270] = Some(75.0);
    assert!(with_frame.set_sensor_state(SensorState::Streaming));
    assert!(with_frame.set_radar(Some((&slots, 1))));

    let mut link_off = Ui::new();
    assert!(link_off.show_screen(Screen::Link));

    let mut link_live = Ui::new();
    assert!(link_live.show_screen(Screen::Link));
    assert!(link_live.set_link(link_snapshot(ControlOutcome::Pending, Some(b"Home Network"))));
    assert!(link_live.set_battery(Some(87)));

    let mut link_timed_out = Ui::new();
    assert!(link_timed_out.show_screen(Screen::Link));
    assert!(link_timed_out.set_link(link_snapshot(ControlOutcome::TimedOut, None)));

    vec![
        ("room-scan-no-data", no_data),
        ("room-scan-frame", with_frame),
        ("link-off", link_off),
        ("link-live", link_live),
        ("link-timed-out", link_timed_out),
    ]
}

/// Every screen fixture rendered by the equivalence test.
fn fixtures() -> Vec<(&'static str, Ui)> {
    let mut fixtures = list_fixtures();
    fixtures.extend(status_fixtures());
    fixtures.extend(prompt_fixtures());
    fixtures.extend(room_and_link_fixtures());
    fixtures
}

/// Every fixture renders identically through the indexed and RGB565 paths.
#[test]
fn every_screen_matches_the_rgb565_reference_through_the_indexed_driver() {
    for (name, ui) in fixtures() {
        assert_equivalent(name, &ui, 2_048);
    }
}

/// Flushing the indexed frame matches the reference across small, robot-sized
/// and single-chunk buffers.
#[test]
fn indexed_flush_matches_the_reference_across_chunk_sizes() {
    let ui = Ui::new();
    for chunk_size in [64usize, 2_048, WIRE_BYTES] {
        assert_equivalent("main-menu", &ui, chunk_size);
    }
}

/// The fixture set covers every `Screen` variant, `InfoPage`, `ValueFlow` and
/// readout variant.
#[test]
fn fixtures_cover_every_screen_and_readout_variant() {
    let fixtures = fixtures();
    let screens: Vec<Screen> = fixtures.iter().map(|(_, ui)| ui.screen()).collect();
    for screen in [
        Screen::MainMenu,
        Screen::Calibrate,
        Screen::DriveMode,
        Screen::TestMode,
        Screen::SystemInfo,
        Screen::SystemInfoCalibration,
        Screen::Status,
        Screen::RoomScan,
        Screen::Prompt,
        Screen::Link,
    ] {
        assert!(screens.contains(&screen), "missing {screen:?} fixture");
    }
    for page in all_info_pages() {
        let screen = Screen::InfoPage(page);
        assert!(screens.contains(&screen), "missing {screen:?} fixture");
    }
    for flow in all_value_flows() {
        let screen = Screen::ValueEntry(flow);
        assert!(screens.contains(&screen), "missing {screen:?} fixture");
    }

    let readouts: Vec<Readout> = fixtures
        .iter()
        .filter_map(|(_, ui)| ui.status_view().and_then(|view| view.readout().copied()))
        .collect();
    for (name, present) in [
        ("IMU", readouts.iter().any(|readout| matches!(readout, Readout::Imu(_)))),
        (
            "Rangefinder",
            readouts
                .iter()
                .any(|readout| matches!(readout, Readout::Rangefinder(_))),
        ),
        (
            "Basic Motor",
            readouts.iter().any(|readout| matches!(readout, Readout::BasicMotor(_))),
        ),
        (
            "Basic Motor summary",
            readouts
                .iter()
                .any(|readout| matches!(readout, Readout::BasicMotorSummary(_))),
        ),
        (
            "Straight Drive",
            readouts
                .iter()
                .any(|readout| matches!(readout, Readout::StraightDrive(_))),
        ),
        (
            "Straight Drive summary",
            readouts
                .iter()
                .any(|readout| matches!(readout, Readout::StraightDriveSummary(_))),
        ),
        (
            "Turns Test",
            readouts.iter().any(|readout| matches!(readout, Readout::TurnsTest(_))),
        ),
        (
            "Turns Test summary",
            readouts
                .iter()
                .any(|readout| matches!(readout, Readout::TurnsTestSummary(_))),
        ),
        (
            "Distance Calibration",
            readouts
                .iter()
                .any(|readout| matches!(readout, Readout::DistanceCalibration(_))),
        ),
    ] {
        assert!(present, "missing {name} readout fixture");
    }
}

/// The test framebuffer and wire sizes match the panel geometry.
#[test]
fn indexed_fixture_uses_the_panel_dimensions() {
    assert_eq!(usize::from(WIDTH), FB_W);
    assert_eq!(usize::from(HEIGHT), FB_H);
    assert_eq!(INDEXED_BYTES, 38_400);
    assert_eq!(WIRE_BYTES, 153_600);
}

/// A colour outside the palette trips the driver's debug assertion and falls
/// back to index 0.
#[test]
fn an_unknown_colour_trips_the_palette_debug_assertion() {
    let mut framebuffer = vec![0xFFu8; INDEXED_BYTES];
    let (dc, spi) = recording_pair();
    let mut display = IndexedSt7789::new(spi, dc, &mut framebuffer, WIDTH, HEIGHT, &PALETTE);
    let unknown = Rgb565::new(31, 0, 0);
    assert!(
        PALETTE.iter().all(|&entry| entry != unknown),
        "the test colour must be outside the palette"
    );

    let drawn = catch_unwind(AssertUnwindSafe(|| {
        display.draw_iter([Pixel(Point::new(0, 0), unknown)])
    }));
    #[cfg(debug_assertions)]
    assert!(
        drawn.is_err(),
        "drawing an unknown colour must trip the palette debug_assert!"
    );
    #[cfg(not(debug_assertions))]
    assert!(
        drawn.is_ok(),
        "outside debug builds an unknown colour falls back to index 0"
    );
    drop(display.release());
    assert_eq!(
        framebuffer[0], 0x0F,
        "an unknown colour takes palette index 0 in the high nibble"
    );
}
