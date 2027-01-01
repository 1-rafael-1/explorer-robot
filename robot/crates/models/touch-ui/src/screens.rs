//! The robot's menu tree: the screens, their entries, and where Back returns.
//!
//! [`Item`] names every entry of the Main Menu and its Calibrate, Drive Mode and
//! Test Mode submenus, in one enumeration; [`Screen::items`] returns each list
//! screen's entries in display order and [`Item::label`] is the text the button
//! draws. Each entry carries its own label, the screen it opens, the screen Back
//! returns to, and whether it ends only on an explicit stop, so no other table in
//! the crate states a label or a parent relation.
//!
//! An entry is a [`Submenu`], a [`Procedure`], a [`ScreenEntry`], a System Info
//! [`InfoSection`] or a System Info [`InfoPage`], so the domain distinction is
//! in the type rather than in a guard.
//!
//! The in-list Back entries are dropped: the header Back button is the only way
//! back.

use crate::{
    arc_drive::{ArcDriveReadout, ArcDriveSummary},
    basic_motor::{BasicMotorReadout, BasicMotorSummary},
    buffer::TextBuf,
    distance_cal::DistanceCalibrationResult,
    drive_tuning::DriveTuningResult,
    imu::{ImuReadout, ImuReadoutKind},
    info_page::{InfoPage, InfoSection},
    rangefinder::RangefinderTestReadout,
    straight_drive::{StraightDriveReadout, StraightDriveSummary},
    turns_test::{TurnsTestReadout, TurnsTestSummary},
};

/// One entry in a list screen.
///
/// This is the single enumeration of every menu entry the crate ships, across the
/// Main Menu, its Calibrate, Drive Mode and Test Mode submenus, and the System
/// Info section and calibration submenus. Each variant supplies its
/// [`Item::label`], its [`Item::destination`], the [`Item::parent`] Back returns
/// to, and its [`Item::interactive`] flag, so the label a caller acts on and the
/// entry it sees are the same data.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Item {
    /// A submenu: Calibrate, Drive Mode, or Test Mode.
    Submenu(Submenu),
    /// A unit of work the Panel can start.
    Procedure(Procedure),
    /// A screen that is not a unit of work.
    ScreenEntry(ScreenEntry),
    /// An entry of the System Info section menu.
    Info(InfoSection),
    /// A System Info detail page.
    InfoPage(InfoPage),
}

/// The facts every Menu Entry supplies, resolved from its variant.
///
/// [`Item::entry`] is the enumeration's one dispatch: it matches the variant once
/// and projects it into these fields, so each accessor below reads a field
/// instead of repeating the same three-way match.
#[derive(Clone, Copy)]
struct EntryFacts {
    /// The entry's one name: the list button's text and the header it opens.
    label: &'static str,
    /// The screen the entry opens.
    destination: Screen,
    /// The screen Back returns to from `destination`.
    parent: Option<Screen>,
    /// Whether the entry's Procedure ends only on an explicit stop.
    interactive: bool,
    /// The Procedure the entry starts, or `None` for a submenu or a screen.
    procedure: Option<Procedure>,
}

impl Item {
    /// Project this entry's variant into its facts.
    ///
    /// This is the only place [`Item`] matches its variants; the accessors
    /// below all read this one value.
    const fn entry(self) -> EntryFacts {
        match self {
            Self::Submenu(submenu) => EntryFacts {
                label: submenu.label(),
                destination: submenu.destination(),
                parent: submenu.parent(),
                interactive: false,
                procedure: None,
            },
            Self::Procedure(procedure) => EntryFacts {
                label: procedure.label(),
                destination: procedure.destination(),
                parent: procedure.parent(),
                interactive: procedure.interactive(),
                procedure: Some(procedure),
            },
            Self::ScreenEntry(entry) => EntryFacts {
                label: entry.label(),
                destination: entry.destination(),
                parent: entry.parent(),
                interactive: false,
                procedure: None,
            },
            Self::Info(section) => EntryFacts {
                label: section.label(),
                destination: section.destination(),
                parent: Some(section.parent()),
                interactive: false,
                procedure: None,
            },
            Self::InfoPage(page) => EntryFacts {
                label: page.title(),
                destination: Screen::InfoPage(page),
                parent: Some(page.parent()),
                interactive: false,
                procedure: None,
            },
        }
    }

    /// The label the list button draws for this entry.
    #[must_use]
    pub const fn label(self) -> &'static str {
        self.entry().label
    }

    /// The header title of the screen this entry opens.
    ///
    /// An entry has one name (ADR-0013), so this is its [`Item::label`]; it is
    /// kept as a distinct accessor for the running screen, whose header reads the
    /// entry rather than restating it.
    #[must_use]
    pub const fn title(self) -> &'static str {
        self.entry().label
    }

    /// The screen this entry opens.
    #[must_use]
    pub const fn destination(self) -> Screen {
        self.entry().destination
    }

    /// The screen Back returns to from this entry's destination.
    #[must_use]
    pub const fn parent(self) -> Option<Screen> {
        self.entry().parent
    }

    /// Whether the Procedure this entry starts ends only on an explicit stop.
    ///
    /// A submenu and a screen are not Procedures, so they are never interactive.
    #[must_use]
    pub const fn interactive(self) -> bool {
        self.entry().interactive
    }

    /// The Procedure this entry starts, or `None` for a submenu or a screen.
    ///
    /// A caller obtains the Procedure's identity through this rather than
    /// inferring it from the label or the position.
    #[must_use]
    pub const fn as_procedure(self) -> Option<Procedure> {
        self.entry().procedure
    }
}

/// A submenu of the Main Menu, whose entry opens further entries.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Submenu {
    /// The Calibrate submenu.
    Calibrate,
    /// The Drive Mode submenu.
    DriveMode,
    /// The Test Mode submenu.
    TestMode,
}

impl Submenu {
    /// The label the Main Menu button draws for this submenu.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::Calibrate => "Calibrate",
            Self::DriveMode => "Drive Mode",
            Self::TestMode => "Test Mode",
        }
    }

    /// The submenu screen this entry opens.
    #[must_use]
    pub const fn destination(self) -> Screen {
        match self {
            Self::Calibrate => Screen::Calibrate,
            Self::DriveMode => Screen::DriveMode,
            Self::TestMode => Screen::TestMode,
        }
    }

    /// The screen Back returns to, which is the Main Menu for every submenu.
    #[must_use]
    pub const fn parent(self) -> Option<Screen> {
        match self {
            Self::Calibrate | Self::DriveMode | Self::TestMode => Some(Screen::MainMenu),
        }
    }
}

/// A unit of work the Panel can start.
///
/// Fifteen are modelled: motor, DMP compass, Attitude Zero, the two
/// direction-keyed distance calibrations and Drive Tuning; coast-and-avoid; the
/// seven test modes beside the deferred attempt-straight. Every one is listed on
/// its submenu today.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Procedure {
    /// Calibrate: motor calibration, opening the running screen.
    MotorCalibration,
    /// Calibrate: DMP compass calibration, opening the Prompt screen.
    ///
    /// The firmware Procedure guides the operator through the Compass Steps and
    /// publishes the panel-only [`crate::DmpCalibrationSnapshot`].
    DmpCompassCalibration,
    /// Calibrate: Attitude Zero Calibration, opening the Prompt screen.
    ///
    /// The calibration's vocabulary title is **Attitude Zero Calibration**; its
    /// short menu and header label is `Attitude` (ADR-0013). The Procedure is
    /// hands-on and holds the one Active Claim; the firmware publishes the
    /// panel-only [`crate::AttitudeCalibrationSnapshot`]. It is listed on the
    /// Calibrate submenu.
    Attitude,
    /// Calibrate: `Distance Fwd`, the Forward distance-calibration flow
    /// (full title **Distance Calibration (Forward)**).
    DistanceCalibration,
    /// Calibrate: `Distance Rev`, the Reverse distance-calibration flow
    /// (full title **Distance Calibration (Reverse)**).
    DistanceCalibrationReverse,
    /// Calibrate: the Drive Tuning Calibration, opening the running screen.
    ///
    /// It is hands-on and panel-only, with no wire `ProcedureId`, Catalogue
    /// entry or Link change; the firmware publishes its held Result Report
    /// through the panel-only drive test readout leaf.
    DriveTuning,
    /// Drive Mode: coast-and-avoid, opening the running screen.
    CoastAndAvoid,
    /// Drive Mode: the attempt-straight value screen, not started yet.
    AttemptStraight,
    /// Test Mode: the basic motor test, opening the running screen.
    BasicMotor,
    /// Test Mode: the turns test, opening the running screen.
    Turns,
    /// Test Mode: the straight drive test, opening the running screen.
    StraightDrive,
    /// Test Mode: the arc drive test, opening the running screen.
    ArcDrive,
    /// Test Mode: the six-axis IMU test, opening the running screen.
    Imu6Axis,
    /// Test Mode: the nine-axis IMU test, opening the running screen.
    Imu9Axis,
    /// Test Mode: the hands-on Rangefinder Test, opening the running screen.
    RangefinderTest,
}

impl Procedure {
    /// The label the list button draws for this Procedure.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::MotorCalibration => "Motor",
            Self::DmpCompassCalibration => "DMP Mag",
            Self::Attitude => "Attitude",
            Self::DistanceCalibration => "Distance Fwd",
            Self::DistanceCalibrationReverse => "Distance Rev",
            Self::DriveTuning => "Drive Tuning",
            Self::CoastAndAvoid => "Coast & Avoid",
            Self::AttemptStraight => "Attempt Straight",
            Self::BasicMotor => "Basic Motor Test",
            Self::Turns => "Turns Test",
            Self::StraightDrive => "Straight Drive",
            Self::ArcDrive => "Arc Drive",
            Self::Imu6Axis => "IMU Test (6-axis)",
            Self::Imu9Axis => "IMU Test (9-axis)",
            Self::RangefinderTest => "Rangefinders",
        }
    }

    /// The human-facing title for this Procedure's running screen.
    ///
    /// The menu keeps the short [`Self::label`], while the Procedure's own header
    /// uses the full calibration title where it differs (Attitude Zero
    /// Calibration). Every other Procedure uses its label.
    #[must_use]
    pub const fn title(self) -> &'static str {
        match self {
            Self::Attitude => "Attitude Zero Calibration",
            Self::DistanceCalibration => "Distance Calibration (Forward)",
            Self::DistanceCalibrationReverse => "Distance Calibration (Reverse)",
            Self::DriveTuning => "Drive Tuning Calibration",
            _ => self.label(),
        }
    }

    /// The screen this Procedure opens.
    ///
    /// Distance calibration finishes its drive step before its value-entry screen
    /// opens, and the deferred attempt-straight is only a value screen. The DMP
    /// compass calibration and the Attitude Zero Calibration are guided prompt by
    /// prompt, so they open [`Screen::Prompt`]; every other Procedure opens the
    /// running [`Screen::Status`].
    #[must_use]
    pub const fn destination(self) -> Screen {
        match self {
            Self::DistanceCalibration => Screen::ValueEntry(ValueFlow::DistanceCalibration),
            Self::DistanceCalibrationReverse => Screen::ValueEntry(ValueFlow::DistanceCalibrationReverse),
            Self::AttemptStraight => Screen::ValueEntry(ValueFlow::AttemptStraight),
            Self::DmpCompassCalibration | Self::Attitude => Screen::Prompt,
            Self::MotorCalibration
            | Self::CoastAndAvoid
            | Self::DriveTuning
            | Self::BasicMotor
            | Self::Turns
            | Self::StraightDrive
            | Self::ArcDrive
            | Self::Imu6Axis
            | Self::Imu9Axis
            | Self::RangefinderTest => Screen::Status,
        }
    }

    /// The screen Back returns to when this Procedure finishes.
    ///
    /// A test mode returns to the Test Mode menu it was opened from, both when
    /// the operator stops it and when a run-to-completion test finishes on its
    /// own. A calibration returns to the Calibrate submenu and a drive mode to
    /// the Drive Mode submenu.
    #[must_use]
    pub const fn parent(self) -> Option<Screen> {
        match self {
            Self::MotorCalibration
            | Self::DmpCompassCalibration
            | Self::Attitude
            | Self::DistanceCalibration
            | Self::DistanceCalibrationReverse
            | Self::DriveTuning => Some(Screen::Calibrate),
            Self::CoastAndAvoid | Self::AttemptStraight => Some(Screen::DriveMode),
            Self::BasicMotor | Self::Turns | Self::StraightDrive | Self::ArcDrive | Self::Imu6Axis | Self::Imu9Axis => {
                Some(Screen::TestMode)
            }
            Self::RangefinderTest => Some(Screen::TestMode),
        }
    }

    /// The screen this Procedure lands on when it finishes.
    ///
    /// This is its parent, or the Main Menu for a Procedure that names none. The
    /// firmware resolves a finished Procedure's landing screen through this
    /// rather than naming a screen, so where a finished Procedure lands stays a
    /// fact of its identity (ADR-0013).
    #[must_use]
    pub const fn landing_screen(self) -> Screen {
        match self.parent() {
            Some(screen) => screen,
            None => Screen::MainMenu,
        }
    }

    /// Whether this Procedure is one of the calibrations.
    #[must_use]
    pub const fn is_calibration(self) -> bool {
        matches!(
            self,
            Self::MotorCalibration
                | Self::DmpCompassCalibration
                | Self::Attitude
                | Self::DistanceCalibration
                | Self::DistanceCalibrationReverse
                | Self::DriveTuning
        )
    }

    /// Whether this Procedure needs an operator physically at the robot, and so
    /// can never be started from the Remote.
    ///
    /// This is the firmware's one availability rule
    /// (`procedure::is_startable(_, ClaimOrigin::Remote)`), which reads this set
    /// rather than keeping a second copy: motor, DMP compass and distance
    /// calibration, the Attitude Zero Calibration, Drive Tuning, the basic-motor
    /// test, the Rangefinder Test and attempt-straight. A Procedure left out of
    /// this set is Remote-startable.
    #[must_use]
    pub const fn is_hands_on(self) -> bool {
        matches!(
            self,
            Self::MotorCalibration
                | Self::DmpCompassCalibration
                | Self::Attitude
                | Self::DistanceCalibration
                | Self::DistanceCalibrationReverse
                | Self::DriveTuning
                | Self::BasicMotor
                | Self::RangefinderTest
                | Self::AttemptStraight
        )
    }

    /// Whether this Procedure ends only on an explicit stop.
    ///
    /// The flag is entry data: a run-to-completion test finishes on its own, while
    /// an interactive one and coast-and-avoid run until the operator stops them.
    /// The six-axis, nine-axis and Rangefinder tests and coast-and-avoid are
    /// interactive; the basic-motor test runs to completion, and the calibrations,
    /// the remaining tests and the deferred attempt-straight are not.
    #[must_use]
    pub const fn interactive(self) -> bool {
        matches!(
            self,
            Self::CoastAndAvoid | Self::Imu6Axis | Self::Imu9Axis | Self::RangefinderTest
        )
    }
}

/// A screen that is a Menu Entry but not a unit of work.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ScreenEntry {
    /// Main Menu: the System Info section menu.
    SystemInfo,
    /// Test Mode: the Room Scan radar screen.
    RoomScan,
    /// Main Menu: the read-only Link status screen.
    Link,
}

impl ScreenEntry {
    /// The label the list button draws for this entry.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::SystemInfo => "System Info",
            Self::RoomScan => "Room Scan",
            Self::Link => "Link",
        }
    }

    /// The screen this entry opens.
    #[must_use]
    pub const fn destination(self) -> Screen {
        match self {
            Self::SystemInfo => Screen::SystemInfo,
            Self::RoomScan => Screen::RoomScan,
            Self::Link => Screen::Link,
        }
    }

    /// The screen Back returns to.
    #[must_use]
    pub const fn parent(self) -> Option<Screen> {
        match self {
            Self::SystemInfo | Self::Link => Some(Screen::MainMenu),
            Self::RoomScan => Some(Screen::TestMode),
        }
    }
}

/// The Main Menu's entries, in display order.
///
/// Link is appended after Test Mode so the existing entries keep their indices;
/// the five entries overflow the list view and scroll.
const MAIN_MENU_ITEMS: [Item; 5] = [
    Item::ScreenEntry(ScreenEntry::SystemInfo),
    Item::Submenu(Submenu::Calibrate),
    Item::Submenu(Submenu::DriveMode),
    Item::Submenu(Submenu::TestMode),
    Item::ScreenEntry(ScreenEntry::Link),
];

/// The Calibrate submenu's entries, in display order.
///
/// `DMP Mag` is the only magnetometer calibration. `Attitude` is the Attitude
/// Zero Calibration, the two distance directions stay grouped next, Forward
/// then Reverse, and `Drive Tuning` follows them in calibration order: Motor,
/// Distance, Drive Tuning.
const CALIBRATE_ITEMS: [Item; 6] = [
    Item::Procedure(Procedure::MotorCalibration),
    Item::Procedure(Procedure::DmpCompassCalibration),
    Item::Procedure(Procedure::Attitude),
    Item::Procedure(Procedure::DistanceCalibration),
    Item::Procedure(Procedure::DistanceCalibrationReverse),
    Item::Procedure(Procedure::DriveTuning),
];

/// The Drive Mode submenu's entries, in display order.
const DRIVE_MODE_ITEMS: [Item; 2] = [
    Item::Procedure(Procedure::CoastAndAvoid),
    Item::Procedure(Procedure::AttemptStraight),
];

/// The Test Mode submenu's entries, in display order.
///
/// Room Scan is the last entry: it opens the sensor's live radar rather than
/// running a test-mode task, but it shares the menu and its single-active guard.
const TEST_MODE_ITEMS: [Item; 8] = [
    Item::Procedure(Procedure::BasicMotor),
    Item::Procedure(Procedure::Turns),
    Item::Procedure(Procedure::StraightDrive),
    Item::Procedure(Procedure::ArcDrive),
    Item::Procedure(Procedure::Imu6Axis),
    Item::Procedure(Procedure::Imu9Axis),
    Item::Procedure(Procedure::RangefinderTest),
    Item::ScreenEntry(ScreenEntry::RoomScan),
];

/// The System Info section menu's entries, in display order.
const INFO_SECTION_ITEMS: [Item; 5] = [
    Item::Info(InfoSection::Firmware),
    Item::Info(InfoSection::Power),
    Item::Info(InfoSection::Calibration),
    Item::Info(InfoSection::Runtime),
    Item::Info(InfoSection::Sensors),
];

/// The System Info calibration submenu's entries, in display order.
const INFO_CALIBRATION_ITEMS: [Item; 6] = [
    Item::InfoPage(InfoPage::MotorCal),
    Item::InfoPage(InfoPage::MotorCurve),
    Item::InfoPage(InfoPage::Distance),
    Item::InfoPage(InfoPage::Dmp),
    Item::InfoPage(InfoPage::Attitude),
    Item::InfoPage(InfoPage::DriveTuning),
];

/// Which menu screen the UI is showing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Screen {
    /// The robot's Main Menu.
    MainMenu,
    /// The Calibrate submenu.
    Calibrate,
    /// The Drive Mode submenu.
    DriveMode,
    /// The Test Mode submenu.
    TestMode,
    /// The System Info section menu.
    ///
    /// It lists the Firmware, Power, Calibration, Runtime and Sensors sections;
    /// each opens a detail page or the calibration submenu.
    SystemInfo,
    /// The System Info calibration submenu.
    ///
    /// It lists Motor Cal, Motor Curve, Distance, DMP, Attitude and Drive
    /// Tuning; each opens a detail page whose Back returns here.
    SystemInfoCalibration,
    /// A full, non-scrolling System Info detail page.
    InfoPage(InfoPage),
    /// A draggable value-entry screen for a distance flow.
    ValueEntry(ValueFlow),
    /// A running/status screen, whose content is supplied by [`StatusView`].
    ///
    /// The UI uses this for a procedure's progress and sensor state. A
    /// live procedure offers a touch Stop in the header; a finished Result
    /// Report offers Back instead.
    Status,
    /// The Room Scan screen: the sensor's live spins drawn as a radar.
    ///
    /// It is not a running procedure: its header offers Back, and the firmware
    /// enables the `LiDAR` on entry and disables it on exit.
    RoomScan,
    /// A guided prompt screen, whose content is supplied by [`PromptView`].
    ///
    /// A DMP compass calibration step shows one instruction, one dynamic status
    /// line, optional progress, and its Done/Redo actions. The header offers
    /// Stop. Its parent lives in the active [`PromptView`], so it returns to the
    /// Calibrate submenu when the Procedure ends.
    Prompt,
    /// The Link screen: a read-only status view of the link state.
    ///
    /// It is not a running procedure and takes no Active Claim: its header
    /// offers Back, and an absent Bridge leaves it and every other screen
    /// usable.
    Link,
}

impl Screen {
    /// The Menu Entry whose destination this screen is, if any.
    ///
    /// Every screen but the Main Menu, the running screen and the prompt screen
    /// is a Menu Entry's destination. The Main Menu is the root, and the running
    /// and prompt screens are shared by many Procedures, so their parents are
    /// held in the active [`StatusView`] and [`PromptView`] and resolved by
    /// [`crate::Ui`].
    #[must_use]
    pub const fn entry(self) -> Option<Item> {
        match self {
            Self::MainMenu | Self::Status | Self::Prompt => None,
            Self::Calibrate => Some(Item::Submenu(Submenu::Calibrate)),
            Self::DriveMode => Some(Item::Submenu(Submenu::DriveMode)),
            Self::TestMode => Some(Item::Submenu(Submenu::TestMode)),
            Self::SystemInfo => Some(Item::ScreenEntry(ScreenEntry::SystemInfo)),
            Self::SystemInfoCalibration => Some(Item::Info(InfoSection::Calibration)),
            Self::InfoPage(page) => Some(Item::InfoPage(page)),
            Self::RoomScan => Some(Item::ScreenEntry(ScreenEntry::RoomScan)),
            Self::Link => Some(Item::ScreenEntry(ScreenEntry::Link)),
            Self::ValueEntry(ValueFlow::DistanceCalibration) => Some(Item::Procedure(Procedure::DistanceCalibration)),
            Self::ValueEntry(ValueFlow::DistanceCalibrationReverse) => {
                Some(Item::Procedure(Procedure::DistanceCalibrationReverse))
            }
            Self::ValueEntry(ValueFlow::AttemptStraight) => Some(Item::Procedure(Procedure::AttemptStraight)),
        }
    }

    /// The title shown in the header for this screen.
    ///
    /// Every screen that is a Menu Entry's destination takes its title from that
    /// entry, so the header and the button that opened it are one string.
    /// [`Screen::MainMenu`] is the root, so it names itself; [`Screen::Status`]
    /// and [`Screen::Prompt`] have no title of their own — [`crate::Ui::title`]
    /// returns the dynamic title from the active [`StatusView`] or [`PromptView`]
    /// instead, and this fallback is only used if the enum is matched on
    /// directly.
    #[must_use]
    pub const fn title(self) -> &'static str {
        match self.entry() {
            Some(entry) => entry.title(),
            // The screens that are not a Menu Entry's destination name
            // themselves: the root menu and the running and prompt screens,
            // whose titles come from their own content instead.
            None => match self {
                Self::MainMenu => "Main Menu",
                Self::Prompt => "Prompt",
                _ => "Running",
            },
        }
    }

    /// The entries shown as list buttons on this screen, in order.
    ///
    /// Each entry supplies its own [`Item::label`], so this ordered slice is both
    /// what the screen draws and what a caller resolves through
    /// [`Item::destination`].
    ///
    /// System Info, Link, status, prompt and value-entry screens are not lists,
    /// so they have none; a detail page is not a list either.
    #[must_use]
    pub const fn items(self) -> &'static [Item] {
        match self {
            Self::MainMenu => &MAIN_MENU_ITEMS,
            Self::Calibrate => &CALIBRATE_ITEMS,
            Self::DriveMode => &DRIVE_MODE_ITEMS,
            Self::TestMode => &TEST_MODE_ITEMS,
            Self::SystemInfo => &INFO_SECTION_ITEMS,
            Self::SystemInfoCalibration => &INFO_CALIBRATION_ITEMS,
            Self::InfoPage(_) | Self::ValueEntry(_) | Self::Status | Self::Prompt | Self::RoomScan | Self::Link => &[],
        }
    }

    /// The screen Back returns to, or `None` on the Main Menu.
    ///
    /// Every screen that is an entry's destination takes its parent from that
    /// entry, so the tree has one parent relation rather than a second table.
    /// [`Screen::Status`] and [`Screen::Prompt`] are shared by many Procedures,
    /// so their parents are held in the active [`StatusView`] and [`PromptView`]
    /// and resolved by [`crate::Ui`]; this returns `None` for them.
    #[must_use]
    pub const fn parent(self) -> Option<Self> {
        match self.entry() {
            Some(entry) => entry.parent(),
            None => None,
        }
    }
}

/// A value-entry flow: the range, step, and preset for one distance setting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ValueFlow {
    /// Forward distance calibration: 0–500 cm in 1 cm steps.
    ///
    /// The upper bound is wide because a robot still on the retired
    /// 960-counts-per-revolution scale can overshoot the 150 cm nominal leg
    /// roughly threefold, and the operator must be able to enter what was
    /// actually measured rather than a clamped value.
    DistanceCalibration,
    /// Reverse distance calibration: the same range, step and preset as
    /// [`Self::DistanceCalibration`].
    DistanceCalibrationReverse,
    /// Attempt-straight-line distance: 10–5000 cm in 10 cm steps.
    AttemptStraight,
}

impl ValueFlow {
    /// The inclusive minimum value.
    #[must_use]
    pub const fn min(self) -> i32 {
        match self {
            Self::DistanceCalibration | Self::DistanceCalibrationReverse => 0,
            Self::AttemptStraight => 10,
        }
    }

    /// The inclusive maximum value.
    #[must_use]
    pub const fn max(self) -> i32 {
        match self {
            Self::DistanceCalibration | Self::DistanceCalibrationReverse => 500,
            Self::AttemptStraight => 5000,
        }
    }

    /// The fine-adjust step.
    #[must_use]
    pub const fn step(self) -> i32 {
        match self {
            Self::DistanceCalibration | Self::DistanceCalibrationReverse => 1,
            Self::AttemptStraight => 10,
        }
    }

    /// The value the screen opens at.
    #[must_use]
    pub const fn preset(self) -> i32 {
        match self {
            Self::DistanceCalibration | Self::DistanceCalibrationReverse => 150,
            Self::AttemptStraight => 100,
        }
    }

    /// The unit shown after the readout (both flows are centimetres).
    #[must_use]
    pub const fn unit(self) -> &'static str {
        match self {
            Self::DistanceCalibration | Self::DistanceCalibrationReverse | Self::AttemptStraight => "cm",
        }
    }
}

/// The typed readout a running screen shows instead of its body line.
///
/// The IMU tests, the Rangefinder Test, the Basic Motor Test, Straight Drive,
/// Turns Test, Arc Drive and the Distance and Drive Tuning calibrations each
/// fill the status panel with their own telemetry or Result Report, so the view
/// carries which readout it is rather than assuming one. A Procedure that shows
/// no readout leaves [`StatusView::readout`] empty. The Basic Motor Test,
/// Straight Drive, Turns Test and Arc Drive use their live variants while
/// running and their summary variants once completed, so the finished Result
/// Report draws the held report.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Readout {
    /// An IMU Test Readout.
    Imu(ImuReadout),
    /// A Rangefinder Test Readout.
    Rangefinder(RangefinderTestReadout),
    /// A Basic Motor Test Readout, drawn while the test runs.
    BasicMotor(BasicMotorReadout),
    /// A completed Basic Motor Test's Result Report summary.
    BasicMotorSummary(BasicMotorSummary),
    /// A Straight Drive Readout, drawn while the test runs.
    StraightDrive(StraightDriveReadout),
    /// A completed Straight Drive's Result Report summary.
    StraightDriveSummary(StraightDriveSummary),
    /// A Turns Test Readout, drawn while the test runs.
    TurnsTest(TurnsTestReadout),
    /// A completed Turns Test's Result Report summary.
    TurnsTestSummary(TurnsTestSummary),
    /// An Arc Drive Readout, drawn while the test runs.
    ArcDrive(ArcDriveReadout),
    /// A completed Arc Drive's Result Report summary.
    ArcDriveSummary(ArcDriveSummary),
    /// A completed Distance Calibration's held Result Report.
    DistanceCalibration(DistanceCalibrationResult),
    /// A completed Drive Tuning Calibration's held Result Report.
    DriveTuning(DriveTuningResult),
}

impl Readout {
    /// The Procedure whose screen this readout shapes.
    ///
    /// The Basic Motor Test and the Motor Calibration share the Basic Motor
    /// summary, and both direction-keyed Distance Calibrations share the Distance
    /// Calibration Result Report; [`Readout::belongs_to`] is the full membership
    /// test.
    #[must_use]
    pub const fn procedure(self) -> Procedure {
        match self {
            Self::Imu(readout) => match readout.kind {
                ImuReadoutKind::SixAxis => Procedure::Imu6Axis,
                ImuReadoutKind::NineAxis => Procedure::Imu9Axis,
            },
            Self::Rangefinder(_) => Procedure::RangefinderTest,
            Self::BasicMotor(_) | Self::BasicMotorSummary(_) => Procedure::BasicMotor,
            Self::StraightDrive(_) | Self::StraightDriveSummary(_) => Procedure::StraightDrive,
            Self::TurnsTest(_) | Self::TurnsTestSummary(_) => Procedure::Turns,
            Self::ArcDrive(_) | Self::ArcDriveSummary(_) => Procedure::ArcDrive,
            Self::DistanceCalibration(_) => Procedure::DistanceCalibration,
            Self::DriveTuning(_) => Procedure::DriveTuning,
        }
    }

    /// Whether this readout is a finished Result Report summary rather than live
    /// telemetry.
    #[must_use]
    pub const fn is_summary(self) -> bool {
        matches!(
            self,
            Self::BasicMotorSummary(_)
                | Self::StraightDriveSummary(_)
                | Self::TurnsTestSummary(_)
                | Self::ArcDriveSummary(_)
                | Self::DistanceCalibration(_)
                | Self::DriveTuning(_)
        )
    }

    /// Whether this readout may be shown for `procedure`.
    ///
    /// Every variant maps to one Procedure except the two shared summaries:
    /// [`Readout::BasicMotorSummary`] serves the Basic Motor Test and the Motor
    /// Calibration, and [`Readout::DistanceCalibration`] serves both distance
    /// calibration directions.
    #[must_use]
    pub const fn belongs_to(self, procedure: Procedure) -> bool {
        match (self, procedure) {
            (Self::Imu(readout), Procedure::Imu6Axis) => matches!(readout.kind, ImuReadoutKind::SixAxis),
            (Self::Imu(readout), Procedure::Imu9Axis) => matches!(readout.kind, ImuReadoutKind::NineAxis),
            (Self::Rangefinder(_), Procedure::RangefinderTest)
            | (Self::BasicMotor(_), Procedure::BasicMotor)
            | (Self::BasicMotorSummary(_), Procedure::BasicMotor | Procedure::MotorCalibration)
            | (Self::StraightDrive(_) | Self::StraightDriveSummary(_), Procedure::StraightDrive)
            | (Self::TurnsTest(_) | Self::TurnsTestSummary(_), Procedure::Turns)
            | (Self::ArcDrive(_) | Self::ArcDriveSummary(_), Procedure::ArcDrive)
            | (Self::DistanceCalibration(_), Procedure::DistanceCalibration | Procedure::DistanceCalibrationReverse)
            | (Self::DriveTuning(_), Procedure::DriveTuning) => true,
            _ => false,
        }
    }

    /// The placeholder live readout a Procedure shows before its producer
    /// publishes telemetry, or `None` when the Procedure shows no such readout.
    ///
    /// The Rangefinder Test's placeholder carries the firmware's Floor-Drop
    /// threshold, so its adapter supplies that waiting readout itself.
    #[must_use]
    pub const fn waiting(procedure: Procedure) -> Option<Self> {
        match procedure {
            Procedure::Imu6Axis => Some(Self::Imu(ImuReadout::waiting(ImuReadoutKind::SixAxis))),
            Procedure::Imu9Axis => Some(Self::Imu(ImuReadout::waiting(ImuReadoutKind::NineAxis))),
            Procedure::BasicMotor => Some(Self::BasicMotor(BasicMotorReadout::waiting())),
            Procedure::StraightDrive => Some(Self::StraightDrive(StraightDriveReadout::waiting())),
            Procedure::Turns => Some(Self::TurnsTest(TurnsTestReadout::waiting())),
            Procedure::ArcDrive => Some(Self::ArcDrive(ArcDriveReadout::waiting())),
            Procedure::MotorCalibration
            | Procedure::DmpCompassCalibration
            | Procedure::Attitude
            | Procedure::DistanceCalibration
            | Procedure::DistanceCalibrationReverse
            | Procedure::DriveTuning
            | Procedure::CoastAndAvoid
            | Procedure::AttemptStraight
            | Procedure::RangefinderTest => None,
        }
    }

    /// The empty Result Report a Procedure shows while its held summary is
    /// absent, or `None` when the Procedure has no such fallback.
    #[must_use]
    pub const fn empty_summary(procedure: Procedure) -> Option<Self> {
        match procedure {
            Procedure::BasicMotor => Some(Self::BasicMotorSummary(BasicMotorSummary::empty())),
            Procedure::StraightDrive => Some(Self::StraightDriveSummary(StraightDriveSummary::empty())),
            Procedure::Turns => Some(Self::TurnsTestSummary(TurnsTestSummary::empty())),
            Procedure::ArcDrive => Some(Self::ArcDriveSummary(ArcDriveSummary::empty())),
            Procedure::MotorCalibration
            | Procedure::DmpCompassCalibration
            | Procedure::Attitude
            | Procedure::DistanceCalibration
            | Procedure::DistanceCalibrationReverse
            | Procedure::DriveTuning
            | Procedure::CoastAndAvoid
            | Procedure::AttemptStraight
            | Procedure::Imu6Axis
            | Procedure::Imu9Axis
            | Procedure::RangefinderTest => None,
        }
    }
}

/// The neutral content of a running/status screen.
///
/// The firmware maps its activity state onto this and calls
/// [`crate::Ui::show_status`] on entry and [`crate::Ui::set_status`] as progress
/// advances. `parent` is where the header action returns, `progress` is the
/// percent the widget draws as a bar when the procedure can report one, and
/// `finished` marks the view as a Result Report — a procedure that has already
/// completed or failed and only waits to be dismissed, rather than one still
/// running. `body` is a compile-time line; a runtime-formatted line (such as a
/// Manual Drive's command label) travels in a fixed-capacity [`TextBuf`] and is
/// drawn instead of `body`. The model never formats a number, so no dynamic text
/// is produced here. When a readout is present it replaces the body line; the
/// progress bar is still drawn when `progress` is present, so the Basic Motor
/// Test keeps its cycle bar below its rows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StatusView {
    /// The header title.
    pub title: &'static str,
    /// The compile-time body line: the procedure's phase or the sensor's state.
    /// Ignored when [`StatusView::readout`] is present.
    pub body: &'static str,
    /// A runtime-formatted body line, drawn instead of [`StatusView::body`] when
    /// present.
    text_body: Option<TextBuf>,
    /// A typed readout, drawn instead of the body line when present.
    readout: Option<Readout>,
    /// Percent progress (0–100), drawn as a bar; `None` to draw no bar.
    pub progress: Option<u8>,
    /// The screen the header action returns to.
    pub parent: Screen,
    /// Whether this is a finished Result Report, whose header offers Back rather
    /// than Stop.
    pub finished: bool,
}

impl StatusView {
    /// Build a status view with no progress bar.
    #[must_use]
    pub const fn new(title: &'static str, body: &'static str, parent: Screen) -> Self {
        Self {
            title,
            body,
            text_body: None,
            readout: None,
            progress: None,
            parent,
            finished: false,
        }
    }

    /// Build a status view for `procedure`, taking its title and the screen the
    /// header action returns to from the entry's own identity.
    ///
    /// This is the constructor the firmware uses while a Procedure runs, so it
    /// never restates either a title or a parent. A Procedure with no parent is
    /// rooted at the Main Menu.
    #[must_use]
    pub const fn for_procedure(procedure: Procedure, body: &'static str) -> Self {
        Self {
            title: procedure.title(),
            body,
            text_body: None,
            readout: None,
            progress: None,
            parent: procedure.landing_screen(),
            finished: false,
        }
    }

    /// Give the view a runtime-formatted body line, drawn instead of [`Self::body`].
    ///
    /// A Manual Drive's command label is the case this exists for: the label is
    /// built from the drive value, so it cannot be a `&'static str`. Existing
    /// constructors keep their behaviour by leaving this empty.
    #[must_use]
    pub const fn with_text_body(self, body: TextBuf) -> Self {
        Self {
            text_body: Some(body),
            ..self
        }
    }

    /// The body line to draw: the runtime-formatted one when present, otherwise
    /// the compile-time [`Self::body`].
    #[must_use]
    pub fn body_text(&self) -> &str {
        self.text_body.as_ref().map_or(self.body, |body| body.as_str())
    }

    /// Give the view a typed readout, drawn instead of the body line.
    ///
    /// The IMU tests, the Rangefinder Test and the Basic Motor Test use this;
    /// every other running screen leaves it empty and keeps its ordinary body
    /// line. A progress bar, when the view has one, is still drawn.
    #[must_use]
    pub const fn with_readout(self, readout: Readout) -> Self {
        Self {
            readout: Some(readout),
            ..self
        }
    }

    /// The typed readout to draw, if this view carries one.
    #[must_use]
    pub const fn readout(&self) -> Option<&Readout> {
        self.readout.as_ref()
    }

    /// The same view carrying a percent progress bar.
    #[must_use]
    pub const fn with_progress(self, percent: u8) -> Self {
        Self {
            progress: Some(percent),
            ..self
        }
    }

    /// Mark the view as a finished Result Report, whose header offers Back.
    ///
    /// A finished view carries no progress bar: the bar means "where am I" in a
    /// run, and a run that has ended has no position left to carry.
    #[must_use]
    pub const fn finished(self) -> Self {
        Self {
            finished: true,
            progress: None,
            ..self
        }
    }
}

/// The Attitude Zero prompt action availability.
///
/// `Capture` and `Save` share the prompt's primary action slot and never coexist:
/// Ready offers Capture, Captured offers Save and Redo, and a failure or rejection
/// offers Redo. A disabled action is neither drawn nor hittable.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AttitudePromptActions {
    /// Whether the Capture action is available.
    pub capture: bool,
    /// Whether the Save action is available.
    pub save: bool,
    /// Whether the Redo action is available.
    pub redo: bool,
}

/// The neutral content of a guided prompt screen.
///
/// A DMP Compass Calibration maps its current Compass Step or Compass Check onto
/// this and calls [`crate::Ui::show_prompt`] on entry and [`crate::Ui::set_prompt`]
/// as the step advances. It carries the Procedure title (drawn in the header), one
/// compile-time instruction line, one runtime-formatted status line in a
/// fixed-capacity [`TextBuf`] (so the model never allocates and stays `Copy`), the
/// optional percent progress, the availability of the Done and Redo actions, and
/// the screen Stop returns to. The header always offers Stop.
///
/// An Attitude Zero Calibration uses the same surface with its own Capture, Save
/// and Redo action set ([`Self::with_attitude_actions`]); its Done/Redo flags stay
/// disabled so the two action sets cannot overlap.
///
/// The status line is deliberately one line: the fixed-capacity buffer and the
/// single-line layout are the established pattern, so instructions stay short and
/// the numbers carry the detail.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PromptView {
    /// The header title: the Procedure's label.
    pub title: &'static str,
    /// The compile-time instruction line for this prompt.
    pub instruction: &'static str,
    /// The runtime-formatted status line (heading, target, accuracy and hint),
    /// drawn below the instruction when a producer has supplied one.
    status: TextBuf,
    /// Percent progress (0–100), drawn as a bar; `None` to draw no bar.
    pub progress: Option<u8>,
    /// Whether the Done action is available.
    pub done: bool,
    /// Whether the Redo action is available. It is offered only on the final
    /// Compass Checks, and a disabled Redo is neither drawn nor hittable.
    pub redo: bool,
    /// The Attitude Zero action set, or `None` when this is a Done/Redo prompt.
    attitude: Option<AttitudePromptActions>,
    /// The screen the header Stop returns to.
    pub parent: Screen,
}

impl PromptView {
    /// Build a prompt with an empty status line, Done available, Redo unavailable
    /// and no progress bar.
    #[must_use]
    pub const fn new(title: &'static str, instruction: &'static str, parent: Screen) -> Self {
        Self {
            title,
            instruction,
            status: TextBuf::new(),
            progress: None,
            done: true,
            redo: false,
            attitude: None,
            parent,
        }
    }

    /// Build a prompt for `procedure`, taking its title and the screen Stop
    /// returns to from the entry's own identity.
    ///
    /// This is the constructor the firmware uses while a DMP Compass Calibration
    /// runs, so it never restates either a title or a parent. A Procedure with no
    /// parent is rooted at the Main Menu.
    #[must_use]
    pub const fn for_procedure(procedure: Procedure, instruction: &'static str) -> Self {
        Self::new(procedure.title(), instruction, procedure.landing_screen())
    }

    /// Give the prompt its runtime-formatted status line.
    #[must_use]
    pub const fn with_status(self, status: TextBuf) -> Self {
        Self { status, ..self }
    }

    /// The status line to draw, empty when the producer has supplied none.
    #[must_use]
    pub fn status_text(&self) -> &str {
        self.status.as_str()
    }

    /// The same prompt carrying a percent progress bar.
    #[must_use]
    pub const fn with_progress(self, percent: u8) -> Self {
        Self {
            progress: Some(percent),
            ..self
        }
    }

    /// Offer the Redo action as well as Done.
    #[must_use]
    pub const fn with_redo(self) -> Self {
        Self { redo: true, ..self }
    }

    /// Replace the Done/Redo action set with the Attitude Zero action set.
    ///
    /// A prompt with attitude actions never offers Done or Redo through the DMP
    /// action set: its header still offers Stop and its own Capture, Save and
    /// Redo actions are hit-tested and drawn from `actions`.
    #[must_use]
    pub const fn with_attitude_actions(self, actions: AttitudePromptActions) -> Self {
        Self {
            done: false,
            redo: false,
            attitude: Some(actions),
            ..self
        }
    }

    /// The Attitude Zero action availability, or `None` for a Done/Redo prompt.
    #[must_use]
    pub const fn attitude_actions(&self) -> Option<AttitudePromptActions> {
        self.attitude
    }
}
