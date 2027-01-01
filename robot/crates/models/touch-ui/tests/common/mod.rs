//! Shared screen fixtures for the touch-ui integration tests.
//!
//! Both `ui` and `indexed_equivalence` exercise the same calibration, System
//! Info, information-page list and Bridge Status snapshots. Keeping those
//! builders here gives the suites one home so the fixtures cannot drift apart.

use attitude_cal::ATTITUDE_ZERO_FORMAT_VERSION;
use dmp_cal::DMP_BIAS_FORMAT_VERSION;
use drive_core::{
    DriveTuning,
    drive_tuning::{DRIVE_TUNING_RECORD_VERSION, DriveTuningSource},
};
use link_state::{BridgeFlags, BridgeStatus, Station};
use motor_cal::RECORD_FORMAT_VERSION;
use touch_ui::{
    AttitudeZeroSummary, BuildIdentity, CalibrationSummary, Correction, DirectionCalibrationSummary,
    DistanceCalibrationSummary, DmpBiasSummary, DriveTuningSummary, InfoPage, MotorCalibrationSummary, ProtectionState,
    RangeStatusName, RangefinderPairSummary, RangefinderSensorSummary, ResetCause, SensorState, SystemInfo,
    system_info::CalibrationStatus,
};

/// A full calibration summary for the calibration-page tests.
pub const fn sample_calibration() -> CalibrationSummary {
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
        drive_tuning: DriveTuningSummary {
            record_version: Some(DRIVE_TUNING_RECORD_VERSION),
            run_id: Some(11),
            source_motor_run_id: Some(7),
            source_motor_floor_percent: Some(20),
            tuning: Some(DriveTuning::DEFAULT.with_motor_floor(Some(20))),
            source: Some(DriveTuningSource::Record),
        },
    }
}

/// A full System Info snapshot for the detail-page tests.
///
/// Every field is populated, including the IMU lifecycle state. A suite that
/// exercises the unknown-IMU state derives from this snapshot instead of
/// restating the whole fixture.
pub const fn sample_system_info() -> SystemInfo {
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
        drive_tuning_calibration: CalibrationStatus::Loaded,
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

/// Every detail page the System Info tree ships.
pub const fn all_info_pages() -> [InfoPage; 10] {
    [
        InfoPage::Firmware,
        InfoPage::Power,
        InfoPage::MotorCal,
        InfoPage::MotorCurve,
        InfoPage::Distance,
        InfoPage::Dmp,
        InfoPage::Attitude,
        InfoPage::DriveTuning,
        InfoPage::Runtime,
        InfoPage::Sensors,
    ]
}

/// A representative Bridge Status for the Link tests.
pub const fn sample_bridge_status() -> BridgeStatus {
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
