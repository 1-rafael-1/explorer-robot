//! Host-testable touch UI model for the explorer-robot's graphics panel.
//!
//! This crate is the pure UI half of the robot's touch interface: the screen
//! tree, navigation, gesture tracking, hit-testing, layout geometry, the
//! palette, the widgets, the value-entry flow, and the Room Scan radar. It is
//! `#![no_std]` and HAL-free, drawing against a generic
//! [`embedded_graphics`] target, so the same model runs on the robot and under
//! host tests. The `std` feature only gates the host test targets; the library
//! itself never links `std`.
//!
//! It is a port of the bench feeler
//! (`hardware-tests/examples/touch_menu.rs`), which established the screen
//! model, navigation, tap-versus-drag thresholds, hit-testing, geometry,
//! palette, and widgets. The radar widget ports the drawing from
//! `hardware-tests/examples/lidar_tft_radar.rs`.
//!
//! # What lives here
//!
//! - [`screens`] holds the robot's menu tree and where Back returns.
//! - [`ui`] holds [`Ui`], the state model: which screen is shown, the active
//!   press, scrolling, hit-testing, and the value-entry value.
//! - [`geometry`] holds every on-screen rectangle, shared by hit-testing and
//!   rendering so the two cannot disagree.
//! - [`palette`] holds the colours and fonts.
//! - [`widgets`] holds the drawing functions.
//! - [`system_info`] holds the neutral System Info snapshot the firmware maps
//!   onto.
//! - [`info_page`] holds the System Info section menu, its detail pages and the
//!   on-demand row builders.
//! - [`basic_motor`] holds the neutral Basic Motor Test Readout the firmware
//!   maps onto and the label/value formatting the panel draws.
//! - [`imu`] holds the neutral IMU Test Readout the firmware maps onto and the
//!   row formatting the panel draws.
//! - [`rangefinder`] holds the neutral Rangefinder Test Readout the firmware
//!   maps onto and the two-column formatting the panel draws.
//! - [`turns_test`] holds the neutral Turns Test readout and Result Report the
//!   firmware maps onto and the row and per-step log formatting the panel draws.
//! - [`arc_drive`] holds the neutral Arc Drive readout and Result Report the
//!   firmware maps onto, the marker/sequence geometry and the row formatting the
//!   panel draws.
//! - [`dmp_cal`] holds the neutral DMP Compass Calibration snapshot the firmware
//!   maps onto, its status line, and the Prompt view it builds.
//! - [`attitude_cal`] holds the neutral Attitude Zero Calibration snapshot the
//!   firmware maps onto, its status line, and the Prompt view it builds.
//! - [`drive_tuning`] holds the neutral Drive Tuning Calibration Result Report
//!   the firmware maps onto and the row formatting the panel draws.
//! - [`sensor`] holds the neutral sensor lifecycle state the Room Scan caption
//!   shows.
//! - [`radar`] holds the Room Scan radar widget, fed by a neutral 360-slot
//!   input.
//! - [`hit`] names the interactive regions and the header action button.
//!
//! # What does not live here
//!
//! No firmware type, no driver, no HAL, and no `LiDAR` type crosses this
//! boundary: System Info takes a neutral snapshot and the radar takes a plain
//! 360-slot array of optional distances in centimetres.
//!
//! Rendering is full-frame on state change and throttled during a drag by the
//! caller, which flushes the framebuffer after each [`Ui::render`] call.

#![no_std]
#![warn(missing_docs)]
// Pixel geometry converts between `usize`, `u32`, `i32`, `i64` and `f32`. Every
// value is a small positive coordinate well inside the 320x240 framebuffer, so
// the conversions cannot truncate, wrap, or lose sign; the trigonometric
// plotting is the one place `f32` is used, and its precision loss is
// sub-pixel. This mirrors the bench feeler, which allows the same casts.
#![allow(
    clippy::cast_possible_truncation,
    clippy::cast_possible_wrap,
    clippy::cast_sign_loss,
    clippy::cast_precision_loss
)]

pub mod arc_drive;
pub mod attitude_cal;
pub mod basic_motor;
pub mod buffer;
pub mod calibration;
pub mod distance_cal;
pub mod dmp_cal;
pub mod drive_tuning;
mod format;
pub mod geometry;
pub mod hit;
pub mod imu;
pub mod info_page;
pub mod palette;
pub mod radar;
pub mod rangefinder;
pub mod screens;
pub mod sensor;
pub mod straight_drive;
pub mod system_info;
pub mod turns_test;
pub mod ui;
pub mod widgets;

pub use arc_drive::{
    ArcDriveLegResult, ArcDriveMarker, ArcDrivePhase, ArcDriveReadout, ArcDriveStatus, ArcDriveStep, ArcDriveSummary,
    ArcDriveTravelDirection, ArcDriveTurnResult, ArcDriveTurnSide,
};
pub use attitude_cal::{AttitudeCalibrationSnapshot, AttitudeCalibrationState, AttitudeFailure};
pub use basic_motor::{
    AllLegMax, BasicMotorReadout, BasicMotorSummary, BasicMotorSummaryBuilder, CorrectedCheck, CorrectedMax,
    Correction, Direction, StepIndex, SummaryRow, SummaryStatus, TestLeg, Track,
};
pub use calibration::{
    AttitudeZeroSummary, CALIBRATION_LEGS, CALIBRATION_POINTS, CalibrationSummary, DirectionCalibrationSummary,
    DistanceCalibrationSummary, DmpBiasSummary, DriveTuningSummary, MotorCalibrationSummary,
};
pub use distance_cal::{DistanceCalibrationResult, REPORT_ROWS as DISTANCE_CALIBRATION_REPORT_ROWS};
pub use dmp_cal::{DmpCalibrationSnapshot, DmpCheckFail, DmpCheckState, DmpHint};
pub use drive_tuning::{DriveTuningResult, REPORT_ROWS as DRIVE_TUNING_REPORT_ROWS};
pub use embedded_graphics;
pub use hit::{AttitudePromptAction, HeaderAction, Hit, LinkAction, PromptAction};
pub use imu::{Euler, ImuHealth, ImuReadout, ImuReadoutKind, MagDiagnostics, Vector3};
pub use info_page::{InfoPage, InfoRow, InfoRows, InfoSection, UNKNOWN};
pub use rangefinder::{FloorState, ProtectionState, RangeStatusName, RangefinderTestReadout, SensorReadout};
pub use screens::{
    AttitudePromptActions, Item, Procedure, PromptView, Readout, Screen, ScreenEntry, StatusView, Submenu, ValueFlow,
};
pub use sensor::SensorState;
pub use straight_drive::{StraightDriveLegResult, StraightDrivePhase, StraightDriveReadout, StraightDriveSummary};
pub use system_info::{
    BuildIdentity, CalibrationStatus, RangefinderPairSummary, RangefinderSensorSummary, ResetCause, ResetFlags,
    SystemInfo,
};
pub use turns_test::{
    TurnsTestBlockResult, TurnsTestDirection, TurnsTestPhase, TurnsTestReadout, TurnsTestStatus, TurnsTestStepResult,
    TurnsTestSummary,
};
pub use ui::{DRAG_RENDER_MS, HeaderStatus, TAP_MAX_MOVE, TAP_MIN_DURATION_MS, TICK_MS, Ui};
