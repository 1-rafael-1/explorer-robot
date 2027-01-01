//! The System Info section menu, its detail pages, and the on-demand rows.
//!
//! [`InfoSection`] is the five entries of the System Info section menu and
//! [`InfoPage`] is a full detail page. A page's rows are built one at a time by
//! [`InfoRows`], so the [`Ui`](crate::Ui) holds only the neutral [`SystemInfo`]
//! snapshot: no row array is retained and nothing is allocated. Each page fits
//! the [`INFO_PAGE_ROWS`](crate::geometry::INFO_PAGE_ROWS) budget and never
//! scrolls.
//!
//! The Firmware, Power, calibration, Runtime and Sensors pages carry real data.
//! The calibration pages read the retained
//! [`CalibrationSummary`](crate::calibration::CalibrationSummary) carried by
//! [`SystemInfo`], never flash; the Runtime and Sensors pages read the boot
//! reset cause, the uptime and the sensor leaves the firmware mapped.

use core::fmt::{self, Write as _};

use link_state::BuildIdentity;

use crate::{
    basic_motor::{Correction, SUMMARY_POWERS},
    buffer::TextBuf,
    calibration::{CALIBRATION_LEGS, CALIBRATION_POINTS, MotorCalibrationSummary},
    screens::Screen,
    sensor::SensorState,
    system_info::{CalibrationStatus, RangefinderSensorSummary, ResetCause, SystemInfo},
};

/// The value every unknown field renders.
///
/// The panel's ASCII fonts cannot draw the em dash, so
/// [`draw_info_page`](crate::widgets::draw_info_page) substitutes a hyphen on
/// the glass while the model carries the canonical character.
pub const UNKNOWN: &str = "\u{2014}";

/// One entry of the System Info section menu.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InfoSection {
    /// The robot's and the Bridge's builds.
    Firmware,
    /// The battery and rail measurements.
    Power,
    /// The calibration submenu.
    Calibration,
    /// Uptime and reset cause.
    Runtime,
    /// The sensor states.
    Sensors,
}

impl InfoSection {
    /// The label the section-menu button draws.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Firmware => "Firmware",
            Self::Power => "Power",
            Self::Calibration => "Calibration",
            Self::Runtime => "Runtime",
            Self::Sensors => "Sensors",
        }
    }

    /// The screen this section opens.
    ///
    /// `Calibration` opens the nested calibration submenu; the rest open their
    /// detail page.
    #[must_use]
    pub const fn destination(self) -> Screen {
        match self {
            Self::Firmware => Screen::InfoPage(InfoPage::Firmware),
            Self::Power => Screen::InfoPage(InfoPage::Power),
            Self::Calibration => Screen::SystemInfoCalibration,
            Self::Runtime => Screen::InfoPage(InfoPage::Runtime),
            Self::Sensors => Screen::InfoPage(InfoPage::Sensors),
        }
    }

    /// The screen Back returns to, which is the section menu for every entry.
    #[must_use]
    pub const fn parent(self) -> Screen {
        Screen::SystemInfo
    }
}

/// A full, non-scrolling System Info detail page.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InfoPage {
    /// The robot's and the Bridge's build identities.
    Firmware,
    /// The battery, pack and rail measurements.
    Power,
    /// Motor Calibration status and curve.
    MotorCal,
    /// The measured motor curve.
    MotorCurve,
    /// Distance calibration.
    Distance,
    /// The DMP bias snapshot.
    Dmp,
    /// The Attitude Zero calibration.
    Attitude,
    /// The per-robot Drive Tuning record and applied tuning.
    DriveTuning,
    /// Uptime and reset cause.
    Runtime,
    /// The sensor states.
    Sensors,
}

impl InfoPage {
    /// The header title and the label the entry that opens this page draws.
    #[must_use]
    pub const fn title(self) -> &'static str {
        match self {
            Self::Firmware => "Firmware",
            Self::Power => "Power",
            Self::MotorCal => "Motor Cal",
            Self::MotorCurve => "Motor Curve",
            Self::Distance => "Distance",
            Self::Dmp => "DMP",
            Self::Attitude => "Attitude",
            Self::DriveTuning => "Drive Tuning",
            Self::Runtime => "Runtime",
            Self::Sensors => "Sensors",
        }
    }

    /// The screen Back returns to.
    ///
    /// The six calibration pages return to the calibration submenu; every other
    /// page returns to the section menu.
    #[must_use]
    pub const fn parent(self) -> Screen {
        match self {
            Self::MotorCal | Self::MotorCurve | Self::Distance | Self::Dmp | Self::Attitude | Self::DriveTuning => {
                Screen::SystemInfoCalibration
            }
            Self::Firmware | Self::Power | Self::Runtime | Self::Sensors => Screen::SystemInfo,
        }
    }

    /// The number of rows this page draws.
    const fn row_count(self) -> usize {
        match self {
            Self::Firmware => 9,
            Self::Power | Self::Runtime | Self::Sensors => 5,
            Self::MotorCal => 8,
            Self::Distance => 10,
            Self::Attitude => 3,
            // The Drive Tuning page carries the status and applied source, the
            // record identity, the stillness and stop-derived values, the
            // motion-onset gate and the straight heading gains.
            Self::DriveTuning => 12,
            // The Motor Curve table has eleven rows. The DMP page also needs eleven:
            // status and snapshot version plus nine bias words, one per row, because
            // three unrestricted `i32`s do not fit the value column on one row.
            Self::MotorCurve | Self::Dmp => 11,
        }
    }

    /// The page's rows for `info`, built one at a time on demand.
    #[must_use]
    pub const fn rows(self, info: &SystemInfo) -> InfoRows<'_> {
        InfoRows::new(self, info)
    }

    /// Build row `index` of this page from `info`.
    fn row_at(self, info: &SystemInfo, index: usize) -> InfoRow {
        match self {
            Self::Firmware => firmware_row(info, index),
            Self::Power => power_row(info, index),
            Self::MotorCal => motor_cal_row(info, index),
            Self::MotorCurve => motor_curve_row(info, index),
            Self::Distance => distance_row(info, index),
            Self::Dmp => dmp_row(info, index),
            Self::Attitude => attitude_row(info, index),
            Self::DriveTuning => drive_tuning_row(info, index),
            Self::Runtime => runtime_row(info, index),
            Self::Sensors => sensors_row(info, index),
        }
    }
}

/// One label/value row of a detail page.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct InfoRow {
    /// The row's label, in the left column.
    label: TextBuf,
    /// The row's value, in the right column.
    value: TextBuf,
}

impl InfoRow {
    /// The row's label text.
    #[must_use]
    pub fn label(&self) -> &str {
        self.label.as_str()
    }

    /// The row's value text.
    #[must_use]
    pub fn value(&self) -> &str {
        self.value.as_str()
    }
}

/// A detail page's rows, built one at a time from the snapshot.
///
/// This holds only the page, a borrow of the snapshot, and the next index, so a
/// page costs no array and no allocation. It implements [`Iterator`] and
/// [`ExactSizeIterator`], so a caller can render rows as it draws them.
#[derive(Clone, Debug)]
pub struct InfoRows<'a> {
    /// The page being built.
    page: InfoPage,
    /// The snapshot the rows are read from.
    info: &'a SystemInfo,
    /// The index the next call to [`Iterator::next`] builds.
    next: usize,
    /// The page's fixed row count.
    len: usize,
}

impl<'a> InfoRows<'a> {
    /// Start iterating `page`'s rows over `info`.
    const fn new(page: InfoPage, info: &'a SystemInfo) -> Self {
        Self {
            page,
            info,
            next: 0,
            len: page.row_count(),
        }
    }
}

impl Iterator for InfoRows<'_> {
    type Item = InfoRow;

    fn next(&mut self) -> Option<Self::Item> {
        if self.next >= self.len {
            return None;
        }
        let index = self.next;
        self.next += 1;
        Some(self.page.row_at(self.info, index))
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        let remaining = self.len.saturating_sub(self.next);
        (remaining, Some(remaining))
    }
}

impl ExactSizeIterator for InfoRows<'_> {}

/// Build the Firmware page's row `index`.
fn firmware_row(info: &SystemInfo, index: usize) -> InfoRow {
    match index {
        0 => info_row("Robot ver", version_text(&info.robot_identity)),
        1 => info_row("Robot commit", commit_text(info.robot_identity.commit)),
        2 => info_row("Robot state", state_text(&info.robot_identity)),
        3 => info_row("Robot built", built_text(&info.robot_identity)),
        4 => info_row("Link ver", protocol_text(info.protocol_major, info.protocol_minor)),
        5 => info_row("Bridge ver", bridge_text(info.bridge_identity, version_text)),
        6 => info_row("Bridge commit", bridge_text(info.bridge_identity, commit_field_text)),
        7 => info_row("Bridge state", bridge_text(info.bridge_identity, state_text)),
        8 => info_row("Bridge built", bridge_text(info.bridge_identity, built_text)),
        _ => placeholder_row(),
    }
}

/// Build the Power page's row `index`.
fn power_row(info: &SystemInfo, index: usize) -> InfoRow {
    match index {
        0 => info_row("Battery", percentage_text(info.battery_level)),
        1 => info_row("Pack", voltage_text(info.battery_voltage)),
        2 => info_row("Rail", voltage_text(info.rail_voltage)),
        3 => info_row("Comp factor", factor_text(info.compensation)),
        4 => info_row("Sample age", age_text(info.sample_age_ms)),
        _ => placeholder_row(),
    }
}

/// Build the Motor Cal page's row `index`.
///
/// The page is motor-only: the distance scales and their measured flags live on
/// the Distance page, so the motor rows carry the curve's identity and the four
/// Test Leg Breakaways only.
fn motor_cal_row(info: &SystemInfo, index: usize) -> InfoRow {
    let motor = &info.calibration.motor;
    match index {
        0 => info_row("Status", status_text(info.motor_calibration)),
        1 => info_row("Record ver", number_text(motor.record_version.map(u32::from))),
        2 => info_row("Run id", number_text(motor.run_id)),
        3 => info_row("Floor", percent_text(motor.floor_percent)),
        4 => info_row("Brk L fwd", percent_text(motor.breakaways[0])),
        5 => info_row("Brk L rev", percent_text(motor.breakaways[1])),
        6 => info_row("Brk R fwd", percent_text(motor.breakaways[2])),
        7 => info_row("Brk R rev", percent_text(motor.breakaways[3])),
        _ => placeholder_row(),
    }
}

/// Build the Motor Curve page's row `index`.
///
/// The page is two fixed-width tables plus a footer: a counts header and four
/// leg rows, a corrections header and four leg rows, then the Calibration Floor.
fn motor_curve_row(info: &SystemInfo, index: usize) -> InfoRow {
    let motor = &info.calibration.motor;
    match index {
        0 => info_row("Counts", power_header()),
        1..=CALIBRATION_LEGS => {
            let leg = index - 1;
            info_row(LEG_LABELS[leg], table_value(count_cells(motor.counts[leg])))
        }
        _ if index == CALIBRATION_LEGS + 1 => info_row("Corr", power_header()),
        _ if index <= 2 * CALIBRATION_LEGS + 1 => {
            let leg = index - (CALIBRATION_LEGS + 2);
            info_row(LEG_LABELS[leg], table_value(correction_cells(motor.corrections[leg])))
        }
        _ if index == 2 * CALIBRATION_LEGS + 2 => info_row("Floor", motor_curve_footer(motor)),
        _ => placeholder_row(),
    }
}

/// Build the Distance page's row `index`.
///
/// Each direction shows its applied scale in counts/cm and counts/rev — the
/// measured scale or the nominal fallback — its measured status and the applied
/// Direction Speed Trim; the overall Status reads Loaded only when both
/// directions are measured.
fn distance_row(info: &SystemInfo, index: usize) -> InfoRow {
    let distance = &info.calibration.distance;
    let present = distance.record_version.is_some();
    match index {
        0 => info_row("Status", status_text(info.distance_calibration)),
        1 => info_row("Fwd counts/cm", decimal_text(distance.forward.counts_per_cm)),
        2 => info_row("Fwd counts/rev", whole_text(distance.forward.counts_per_rev)),
        3 => info_row("Fwd measured", measured_status_text(present, distance.forward.measured)),
        4 => info_row("Fwd trim", trim_text(distance.forward.speed_trim)),
        5 => info_row("Rev counts/cm", decimal_text(distance.reverse.counts_per_cm)),
        6 => info_row("Rev counts/rev", whole_text(distance.reverse.counts_per_rev)),
        7 => info_row("Rev measured", measured_status_text(present, distance.reverse.measured)),
        8 => info_row("Rev trim", trim_text(distance.reverse.speed_trim)),
        9 => info_row("Record ver", number_text(distance.record_version.map(u32::from))),
        _ => placeholder_row(),
    }
}

/// Build the DMP page's row `index`.
///
/// Each of the nine bias words gets its own row: an `i32` can need eleven glyphs (`-2147483648`),
/// and three do not fit the value column on one row.
fn dmp_row(info: &SystemInfo, index: usize) -> InfoRow {
    let dmp = &info.calibration.dmp;
    match index {
        0 => info_row("Status", status_text(info.dmp_calibration)),
        1 => info_row("Snapshot ver", number_text(dmp.snapshot_version.map(u32::from))),
        _ => {
            let word = index - 2;
            info_row(DMP_WORD_LABELS[word], bias_word_text(dmp.bias, word))
        }
    }
}

/// Build the Attitude page's row `index`.
///
/// The stored zero is shown as its pitch and roll in degrees at two decimals;
/// an unread or missing value reads the unknown marker.
fn attitude_row(info: &SystemInfo, index: usize) -> InfoRow {
    let attitude = &info.calibration.attitude_zero;
    match index {
        0 => info_row("Status", status_text(info.attitude_calibration)),
        1 => info_row("Pitch", degrees_text(attitude.pitch_deg)),
        2 => info_row("Roll", degrees_text(attitude.roll_deg)),
        _ => placeholder_row(),
    }
}

/// Build the Drive Tuning page's row `index`.
///
/// The page shows the applied status, where the applied tuning came from
/// (record, compiled defaults or a stale source motor calibration), the record
/// identity and the derived robot-intrinsic values the drive reads.
fn drive_tuning_row(info: &SystemInfo, index: usize) -> InfoRow {
    let drive_tuning = &info.calibration.drive_tuning;
    match index {
        0 => info_row("Status", status_text(info.drive_tuning_calibration)),
        1 => info_row("Applied", drive_tuning_source_text(drive_tuning.source)),
        2 => info_row("Record ver", number_text(drive_tuning.record_version.map(u32::from))),
        3 => info_row("Run id", number_text(drive_tuning.run_id)),
        4 => info_row("Motor run", number_text(drive_tuning.source_motor_run_id)),
        5 => info_row("Motor floor", percent_text(drive_tuning.source_motor_floor_percent)),
        6 => info_row(
            "Still acc",
            drive_tuning.tuning.map_or_else(unknown, |tuning| {
                text(format_args!("{:.3} g", tuning.still_accel_residual_g))
            }),
        ),
        7 => info_row(
            "Still gyro",
            drive_tuning
                .tuning
                .map_or_else(unknown, |tuning| text(format_args!("{:.2} dps", tuning.still_gyro_dps))),
        ),
        8 => info_row(
            "Rest delta",
            drive_tuning
                .tuning
                .map_or_else(unknown, |tuning| text(format_args!("{:.3} deg", tuning.rest_delta_deg))),
        ),
        9 => info_row(
            "Stop time",
            drive_tuning.tuning.map_or_else(unknown, |tuning| {
                text(format_args!("{:.0} ms", tuning.default_stop_time_ms))
            }),
        ),
        10 => info_row(
            "Onset",
            drive_tuning.tuning.map_or_else(unknown, |tuning| {
                text(format_args!("{:.4} deg/ms", tuning.motion_onset_rate_deg_per_ms))
            }),
        ),
        11 => info_row(
            "Heading PID",
            drive_tuning.tuning.map_or_else(unknown, |tuning| {
                text(format_args!(
                    "{:.2} {:.2} {:.2}",
                    tuning.straight_imu_kp, tuning.straight_imu_ki, tuning.straight_imu_kd
                ))
            }),
        ),
        _ => placeholder_row(),
    }
}

/// The applied Drive Tuning source label, or the unknown marker before any
/// resolution.
fn drive_tuning_source_text(source: Option<drive_core::drive_tuning::DriveTuningSource>) -> TextBuf {
    match source {
        Some(drive_core::drive_tuning::DriveTuningSource::Record) => text(format_args!("Record")),
        Some(drive_core::drive_tuning::DriveTuningSource::Defaults) => text(format_args!("Defaults")),
        Some(drive_core::drive_tuning::DriveTuningSource::StaleMotorCalibration) => text(format_args!("Stale motor")),
        None => unknown(),
    }
}

/// The nine bias-word row labels, in snapshot order.
const DMP_WORD_LABELS: [&str; 9] = [
    "Gyro X",
    "Gyro Y",
    "Gyro Z",
    "Accel X",
    "Accel Y",
    "Accel Z",
    "Compass X",
    "Compass Y",
    "Compass Z",
];

/// Build the Runtime page's row `index`.
fn runtime_row(info: &SystemInfo, index: usize) -> InfoRow {
    match index {
        0 => info_row("Uptime", uptime_text(info.uptime_ms)),
        1 => info_row("Reset cause", reset_cause_text(info.reset_cause)),
        2 => info_row("Version", version_text(&info.robot_identity)),
        3 => info_row("Commit", commit_text(info.robot_identity.commit)),
        4 => info_row("Link ver", protocol_text(info.protocol_major, info.protocol_minor)),
        _ => placeholder_row(),
    }
}

/// Build the Sensors page's row `index`.
fn sensors_row(info: &SystemInfo, index: usize) -> InfoRow {
    match index {
        0 => info_row("LiDAR", sensor_state_text(Some(info.lidar))),
        1 => info_row("RF pair", rangefinder_pair_text(info)),
        2 => info_row("RF front", rangefinder_sensor_text(info, true)),
        3 => info_row("RF rear", rangefinder_sensor_text(info, false)),
        4 => info_row("IMU", sensor_state_text(info.imu)),
        _ => placeholder_row(),
    }
}

/// The uptime in hours, minutes and seconds, or the unknown marker when it has
/// not been read yet (`0`).
fn uptime_text(uptime_ms: u32) -> TextBuf {
    if uptime_ms == 0 {
        return unknown();
    }
    let seconds = u64::from(uptime_ms) / 1000;
    let hours = seconds / 3600;
    let minutes = (seconds % 3600) / 60;
    let seconds = seconds % 60;
    if hours > 0 {
        text(format_args!("{hours}h {minutes:02}m {seconds:02}s"))
    } else if minutes > 0 {
        text(format_args!("{minutes}m {seconds:02}s"))
    } else {
        text(format_args!("{seconds} s"))
    }
}

/// The single reset-cause label, or the unknown marker when none is known.
fn reset_cause_text(cause: ResetCause) -> TextBuf {
    if cause.is_known() {
        text(format_args!("{}", cause.label()))
    } else {
        unknown()
    }
}

/// A sensor lifecycle name, or the unknown marker when it has not been read.
fn sensor_state_text(state: Option<SensorState>) -> TextBuf {
    state.map_or_else(unknown, |state| text(format_args!("{}", state.state_label())))
}

/// The rangefinder pair state, or the unknown marker without a snapshot.
fn rangefinder_pair_text(info: &SystemInfo) -> TextBuf {
    info.rangefinder
        .map_or_else(unknown, |pair| text(format_args!("{}", pair.pair.label())))
}

/// One rangefinder sensor's state with its range and status when present, or
/// the unknown marker without a snapshot.
fn rangefinder_sensor_text(info: &SystemInfo, front: bool) -> TextBuf {
    let Some(pair) = info.rangefinder else {
        return unknown();
    };
    let sensor = if front { pair.front } else { pair.rear };
    rangefinder_sensor_summary_text(sensor)
}

/// Format one sensor's summary as `state range status`, omitting any missing
/// part.
fn rangefinder_sensor_summary_text(sensor: RangefinderSensorSummary) -> TextBuf {
    let state = sensor.state.label();
    match (sensor.range_mm, sensor.status) {
        (Some(range), Some(status)) => text(format_args!("{state} {range}mm {}", status.label())),
        (Some(range), None) => text(format_args!("{state} {range}mm")),
        (None, Some(status)) => text(format_args!("{state} {}", status.label())),
        (None, None) => text(format_args!("{state}")),
    }
}

/// The Test Leg labels, in the cycle order the summary arrays use.
const LEG_LABELS: [&str; CALIBRATION_LEGS] = ["L fwd", "L rev", "R fwd", "R rev"];

/// The width of one fixed-width table cell, in glyphs.
///
/// Five glyphs hold the widest count (`65535`) and correction (`0.970`); six
/// leave a one-glyph gutter so columns read apart at the six-pixel font.
const TABLE_CELL_W: usize = 6;

/// The status label for a calibration domain.
fn status_text(status: CalibrationStatus) -> TextBuf {
    text(format_args!("{}", status.label()))
}

/// Format an optional whole number, or the unknown marker.
fn number_text(value: Option<u32>) -> TextBuf {
    value.map_or_else(unknown, |value| text(format_args!("{value}")))
}

/// Format an optional whole percent, or the unknown marker.
fn percent_text(percent: Option<u8>) -> TextBuf {
    percent.map_or_else(unknown, |percent| text(format_args!("{percent}%")))
}

/// Format an optional value to one decimal, or the unknown marker.
fn decimal_text(value: Option<f32>) -> TextBuf {
    value.map_or_else(unknown, |value| text(format_args!("{value:.1}")))
}

/// Format an optional Direction Speed Trim factor to three decimals, or the
/// unknown marker.
fn trim_text(value: Option<f32>) -> TextBuf {
    value.map_or_else(unknown, |value| text(format_args!("{value:.3}")))
}

/// Format an optional angle to two decimals in degrees, or the unknown marker.
fn degrees_text(degrees: Option<f32>) -> TextBuf {
    degrees.map_or_else(unknown, |degrees| text(format_args!("{degrees:.2} deg")))
}

/// Format an optional count to the nearest whole number, or the unknown marker.
fn whole_text(value: Option<f32>) -> TextBuf {
    value.map_or_else(unknown, |value| text(format_args!("{value:.0}")))
}

/// Format one direction's measured status, or the unknown marker when no record
/// is present.
fn measured_status_text(present: bool, measured: bool) -> TextBuf {
    if !present {
        unknown()
    } else if measured {
        text(format_args!("measured"))
    } else {
        text(format_args!("Missing"))
    }
}

/// The four tabulated powers as fixed-width header cells.
fn power_header() -> TextBuf {
    let cells = SUMMARY_POWERS.map(|power| text(format_args!("{power}")));
    table_value(cells)
}

/// The four counts as fixed-width cells, with the unknown marker for a gap.
fn count_cells(counts: [Option<u16>; CALIBRATION_POINTS]) -> [TextBuf; CALIBRATION_POINTS] {
    counts.map(|count| count.map_or_else(unknown, |count| text(format_args!("{count}"))))
}

/// The four corrections as fixed-width cells, with the unknown marker for a gap.
fn correction_cells(corrections: [Option<Correction>; CALIBRATION_POINTS]) -> [TextBuf; CALIBRATION_POINTS] {
    corrections.map(|correction| correction.map_or_else(unknown, Correction::text))
}

/// The Calibration Floor footer, e.g. `Floor 40%`.
///
/// The distance scale is not part of the motor curve, so it is not shown here.
fn motor_curve_footer(motor: &MotorCalibrationSummary) -> TextBuf {
    let floor = percent_text(motor.floor_percent);
    text(format_args!("Floor {}", floor.as_str()))
}

/// Join four cells into one right-aligned, fixed-width row.
fn table_value(cells: [TextBuf; CALIBRATION_POINTS]) -> TextBuf {
    let mut row = TextBuf::new();
    for cell in cells {
        let cell = cell.as_str();
        // Count glyphs, not UTF-8 bytes: the unknown marker draws as one hyphen.
        for _ in cell.chars().count()..TABLE_CELL_W {
            let _ = row.write_str(" ");
        }
        let _ = row.write_str(cell);
    }
    row
}

/// The bias word at `index`, or the unknown marker when no snapshot is loaded.
fn bias_word_text(bias: Option<[i32; 9]>, index: usize) -> TextBuf {
    bias.map_or_else(unknown, |bias| text(format_args!("{}", bias[index])))
}

/// The placeholder page's one row.
fn placeholder_row() -> InfoRow {
    info_row("Status", unknown())
}

/// Build an [`InfoRow`] from a static label and a formatted value.
fn info_row(label: &'static str, value: TextBuf) -> InfoRow {
    let mut label_buf = TextBuf::new();
    label_buf.fill(format_args!("{label}"));
    InfoRow {
        label: label_buf,
        value,
    }
}

/// Format `args` into a [`TextBuf`].
fn text(args: fmt::Arguments<'_>) -> TextBuf {
    let mut buf = TextBuf::new();
    buf.fill(args);
    buf
}

/// The unknown-value text.
fn unknown() -> TextBuf {
    text(format_args!("{UNKNOWN}"))
}

/// A Bridge field's text, or the unknown text when no fresh identity exists.
fn bridge_text(identity: Option<BuildIdentity>, field: fn(&BuildIdentity) -> TextBuf) -> TextBuf {
    identity.map_or_else(unknown, |id| field(&id))
}

/// A Bridge identity's commit text, in the shape [`bridge_text`] expects.
fn commit_field_text(identity: &BuildIdentity) -> TextBuf {
    commit_text(identity.commit)
}

/// A build's `major.minor.patch`, or the unknown text for the zero version.
fn version_text(identity: &BuildIdentity) -> TextBuf {
    let major = identity.version_major;
    let minor = identity.version_minor;
    let patch = identity.version_patch;
    if major == 0 && minor == 0 && patch == 0 {
        return unknown();
    }
    text(format_args!("{major}.{minor}.{patch}"))
}

/// A build's eight-character commit, or the unknown text when absent.
fn commit_text(commit: Option<[u8; 8]>) -> TextBuf {
    let Some(bytes) = commit else {
        return unknown();
    };
    let Ok(hex) = core::str::from_utf8(&bytes) else {
        return unknown();
    };
    text(format_args!("{hex}"))
}

/// A build's dirty state, or the unknown text for an entirely unknown identity.
fn state_text(identity: &BuildIdentity) -> TextBuf {
    if identity_is_unknown(identity) {
        unknown()
    } else if identity.dirty {
        text(format_args!("dirty"))
    } else {
        text(format_args!("clean"))
    }
}

/// A build's time in Unix seconds, or the unknown text when unset.
fn built_text(identity: &BuildIdentity) -> TextBuf {
    let built = identity.build_unix;
    if built == 0 {
        unknown()
    } else {
        text(format_args!("{built}"))
    }
}

/// The link-protocol `major.minor`, or the unknown text for `0.0`.
fn protocol_text(major: u8, minor: u8) -> TextBuf {
    if major == 0 && minor == 0 {
        unknown()
    } else {
        text(format_args!("{major}.{minor}"))
    }
}

/// A battery percentage, e.g. `87%`.
fn percentage_text(level: Option<u8>) -> TextBuf {
    level.map_or_else(unknown, |level| text(format_args!("{level}%")))
}

/// A voltage to one decimal, e.g. `8.1V`.
fn voltage_text(volts: Option<f32>) -> TextBuf {
    volts.map_or_else(unknown, |volts| text(format_args!("{volts:.1}V")))
}

/// A compensation factor to two decimals, e.g. `0.83`.
fn factor_text(factor: Option<f32>) -> TextBuf {
    factor.map_or_else(unknown, |factor| text(format_args!("{factor:.2}")))
}

/// A rail sample age in milliseconds, e.g. `1234 ms`.
fn age_text(age_ms: Option<u32>) -> TextBuf {
    age_ms.map_or_else(unknown, |ms| text(format_args!("{ms} ms")))
}

/// Whether `identity` is the neutral, never-populated build identity.
const fn identity_is_unknown(identity: &BuildIdentity) -> bool {
    identity.version_major == 0
        && identity.version_minor == 0
        && identity.version_patch == 0
        && identity.commit.is_none()
        && identity.build_unix == 0
        && !identity.dirty
}
