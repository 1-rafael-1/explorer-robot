//! The System Info section menu, its detail pages, and the on-demand rows.
//!
//! [`InfoSection`] is the five entries of the System Info section menu and
//! [`InfoPage`] is a full detail page. A page's rows are built one at a time by
//! [`InfoRows`], so the [`Ui`](crate::Ui) holds only the neutral [`SystemInfo`]
//! snapshot: no row array is retained and nothing is allocated. Each page fits
//! the [`INFO_PAGE_ROWS`](crate::geometry::INFO_PAGE_ROWS) budget and never
//! scrolls.
//!
//! The Firmware and Power pages carry real data. The calibration pages
//! (`MotorCal`, `MotorCurve`, `Distance`, `Dmp`) and the `Runtime` and `Sensors`
//! pages are placeholders until their tickets fill them in; they still open and
//! return to the right parent so the navigation is complete.

use core::fmt;

use link_state::BuildIdentity;

use crate::{buffer::TextBuf, screens::Screen, system_info::SystemInfo};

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
    /// Uptime and reset cause (filled in by a later ticket).
    Runtime,
    /// The sensor states (filled in by a later ticket).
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
    /// Motor Calibration status and curve (placeholder).
    MotorCal,
    /// The measured motor curve (placeholder).
    MotorCurve,
    /// Distance calibration (placeholder).
    Distance,
    /// The DMP bias snapshot (placeholder).
    Dmp,
    /// Uptime and reset cause (placeholder).
    Runtime,
    /// The sensor states (placeholder).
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
            Self::Runtime => "Runtime",
            Self::Sensors => "Sensors",
        }
    }

    /// The screen Back returns to.
    ///
    /// The four calibration pages return to the calibration submenu; every other
    /// page returns to the section menu.
    #[must_use]
    pub const fn parent(self) -> Screen {
        match self {
            Self::MotorCal | Self::MotorCurve | Self::Distance | Self::Dmp => Screen::SystemInfoCalibration,
            Self::Firmware | Self::Power | Self::Runtime | Self::Sensors => Screen::SystemInfo,
        }
    }

    /// The number of rows this page draws.
    const fn row_count(self) -> usize {
        match self {
            Self::Firmware => 9,
            Self::Power => 5,
            Self::MotorCal | Self::MotorCurve | Self::Distance | Self::Dmp | Self::Runtime | Self::Sensors => 1,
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
            Self::MotorCal | Self::MotorCurve | Self::Distance | Self::Dmp | Self::Runtime | Self::Sensors => {
                placeholder_row()
            }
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
