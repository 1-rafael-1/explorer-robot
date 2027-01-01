//! Host-side integration tests for the Attitude Zero Calibration panel model.
//!
//! These exercise the model's external behaviour: the Procedure identity and its
//! Calibrate entry, the Ready/Capturing/Captured/Failed/
//! Rejected prompt states, Raw two-decimal formatting, the Capture/Save/Redo
//! actions and hit-testing, header Stop returning to Calibrate, and the
//! two-decimal Euler row in both IMU Test readouts. As with the other drawings,
//! rendering is asserted only to succeed and to stay inside the shared geometry.

use embedded_graphics::{
    Pixel, draw_target::DrawTarget, geometry::OriginDimensions, pixelcolor::Rgb565, prelude::*, primitives::Rectangle,
};
use touch_ui::{
    AttitudeCalibrationSnapshot, AttitudeCalibrationState, AttitudeFailure, AttitudePromptAction, Euler, Hit,
    ImuReadout, ImuReadoutKind, Item, Procedure, Screen, TAP_MIN_DURATION_MS, Ui,
    buffer::{TEXT_BUF_LEN, TextBuf},
    geometry::{
        FB_H, FB_W, back_button_rect, panel_rect, prompt_action_rect, prompt_done_rect, prompt_instruction_rect,
        prompt_progress_rect, prompt_redo_rect, prompt_status_rect,
    },
    widgets::wrap_text,
};

/// A draw target that discards every pixel, so a test can render a screen
/// without depending on the panel or asserting its pixels.
struct DiscardDisplay;

impl OriginDimensions for DiscardDisplay {
    fn size(&self) -> Size {
        Size::new(
            u32::try_from(FB_W).unwrap_or(u32::MAX),
            u32::try_from(FB_H).unwrap_or(u32::MAX),
        )
    }
}

impl DrawTarget for DiscardDisplay {
    type Color = Rgb565;
    type Error = core::convert::Infallible;

    fn draw_iter<I>(&mut self, _pixels: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = Pixel<Self::Color>>,
    {
        Ok(())
    }
}

/// Render `ui` into [`DiscardDisplay`], asserting only that drawing succeeds.
fn render_ok(ui: &Ui) {
    assert!(ui.render(&mut DiscardDisplay).is_ok());
}

/// The rectangle's inclusive bottom-right corner.
fn bottom_right(rect: Rectangle) -> Point {
    Point::new(
        rect.top_left.x + i32::try_from(rect.size.width).unwrap_or(i32::MAX) - 1,
        rect.top_left.y + i32::try_from(rect.size.height).unwrap_or(i32::MAX) - 1,
    )
}

/// A tap at `p`: pen-down, no movement, release exactly at the duration floor.
fn tap(ui: &mut Ui, p: Point) {
    let _ = ui.pointer_down(p, 0);
    let _ = ui.pointer_up(TAP_MIN_DURATION_MS);
}

/// A snapshot with the given state and distinct live/captured values so a test
/// can tell which pair the prompt is displaying.
const fn snapshot(state: AttitudeCalibrationState, progress: Option<u8>) -> AttitudeCalibrationSnapshot {
    AttitudeCalibrationSnapshot {
        state,
        raw_pitch_deg: Some(-1.25),
        raw_roll_deg: Some(0.5),
        captured_pitch_deg: Some(1.5),
        captured_roll_deg: Some(-2.25),
        progress,
    }
}

/// The Attitude Zero Calibration is a hands-on calibration with its own Prompt
/// surface, listed on the Calibrate submenu.
#[test]
fn the_attitude_procedure_identity_matches_the_menu_model() {
    let procedure = Procedure::Attitude;
    assert_eq!(procedure.label(), "Attitude");
    assert_eq!(procedure.parent(), Some(Screen::Calibrate));
    assert_eq!(procedure.landing_screen(), Screen::Calibrate);
    assert!(
        procedure.is_calibration(),
        "the Attitude Zero Calibration is a calibration"
    );
    assert_eq!(procedure.destination(), Screen::Prompt);
    assert!(procedure.is_hands_on(), "the operator must be at the robot");
    assert!(
        !procedure.interactive(),
        "a calibration ends on Save or Stop, not a timer"
    );
    assert_eq!(Item::Procedure(procedure).label(), "Attitude");
    assert_eq!(Item::Procedure(procedure).parent(), Some(Screen::Calibrate));
    assert!(!Item::Procedure(procedure).interactive());

    // The live Calibrate menu lists Attitude beside the other calibrations and
    // nowhere else.
    assert_eq!(
        Screen::Calibrate.items(),
        [
            Item::Procedure(Procedure::MotorCalibration),
            Item::Procedure(Procedure::DmpCompassCalibration),
            Item::Procedure(Procedure::Attitude),
            Item::Procedure(Procedure::DistanceCalibration),
            Item::Procedure(Procedure::DistanceCalibrationReverse),
            Item::Procedure(Procedure::DriveTuning),
        ]
        .as_slice()
    );
    for screen in [
        Screen::MainMenu,
        Screen::DriveMode,
        Screen::TestMode,
        Screen::SystemInfo,
        Screen::SystemInfoCalibration,
    ] {
        assert!(
            screen.items().iter().all(|item| item.as_procedure() != Some(procedure)),
            "{procedure:?} is not listed on {screen:?}"
        );
    }
}

/// A neutral snapshot opens Ready with placeholders, Capture only and the
/// Procedure's own title and parent.
#[test]
fn a_neutral_attitude_snapshot_opens_ready_with_capture_only() {
    let snapshot = AttitudeCalibrationSnapshot::starting();
    assert_eq!(snapshot, AttitudeCalibrationSnapshot::default());
    assert_eq!(snapshot.state, AttitudeCalibrationState::Ready);
    assert_eq!(snapshot.status_text().as_str(), "Raw pitch=-- roll=--");
    assert!(snapshot.status_text().as_str().len() <= TEXT_BUF_LEN);

    let view = snapshot.prompt_view();
    assert_eq!(view.title, "Attitude Zero Calibration");
    assert_eq!(view.parent, Screen::Calibrate);
    assert_eq!(view.instruction, "Place robot flat. Tap Capture.");
    assert_eq!(view.status_text(), "Raw pitch=-- roll=--");
    assert_eq!(view.progress, None);
    assert!(!view.done, "Attitude does not use the DMP Done action");
    assert!(!view.redo, "Attitude does not use the DMP Redo action");

    let actions = view
        .attitude_actions()
        .expect("the Attitude snapshot supplies its action set");
    assert!(actions.capture);
    assert!(!actions.save);
    assert!(!actions.redo);

    let mut ui = Ui::new();
    assert!(ui.show_prompt(view));
    assert_eq!(ui.screen(), Screen::Prompt);
    assert_eq!(ui.title(), "Attitude Zero Calibration");
    assert_eq!(
        ui.hit_test(AttitudePromptAction::Capture.rect().center()),
        Some(Hit::AttitudePromptAction(AttitudePromptAction::Capture))
    );
    assert_eq!(
        ui.hit_test(prompt_redo_rect().center()),
        None,
        "an unavailable Redo is not hittable"
    );
    render_ok(&ui);
}

/// Ready shows live Raw pitch and roll labelled Raw at two decimals, with `--`
/// for a value the sensor has not supplied.
#[test]
fn ready_shows_live_raw_pitch_and_roll_to_two_decimals() {
    let snapshot = AttitudeCalibrationSnapshot {
        state: AttitudeCalibrationState::Ready,
        raw_pitch_deg: Some(-1.25),
        raw_roll_deg: Some(0.5),
        captured_pitch_deg: None,
        captured_roll_deg: None,
        progress: None,
    };
    assert_eq!(snapshot.status_text().as_str(), "Raw pitch=-1.25 roll=0.50");
    assert!(snapshot.status_text().as_str().starts_with("Raw"));

    let missing_roll = AttitudeCalibrationSnapshot {
        raw_roll_deg: None,
        ..snapshot
    };
    assert_eq!(missing_roll.status_text().as_str(), "Raw pitch=-1.25 roll=--");

    let missing_pitch = AttitudeCalibrationSnapshot {
        raw_pitch_deg: None,
        ..snapshot
    };
    assert_eq!(missing_pitch.status_text().as_str(), "Raw pitch=-- roll=0.50");
}

/// Capturing shows the live Raw values and progress; no prompt action is
/// hittable while the window accumulates, but the header Stop stays available.
#[test]
fn a_capturing_prompt_shows_progress_and_offers_no_action() {
    let snapshot = snapshot(AttitudeCalibrationState::Capturing, Some(42));
    assert_eq!(snapshot.status_text().as_str(), "Raw pitch=-1.25 roll=0.50 42%");
    assert!(snapshot.status_text().as_str().len() <= TEXT_BUF_LEN);

    let view = snapshot.prompt_view();
    assert_eq!(view.instruction, "Hold still while capture runs.");
    assert_eq!(view.status_text(), "Raw pitch=-1.25 roll=0.50 42%");
    assert_eq!(view.progress, Some(42));

    let actions = view.attitude_actions().expect("Attitude action set");
    assert!(!actions.capture);
    assert!(!actions.save);
    assert!(!actions.redo);

    let mut ui = Ui::new();
    assert!(ui.show_prompt(view));
    assert_eq!(ui.hit_test(prompt_action_rect(0).center()), None);
    assert_eq!(ui.hit_test(prompt_action_rect(1).center()), None);
    assert_eq!(ui.hit_test(back_button_rect().center()), Some(Hit::Stop));
    render_ok(&ui);
}

/// Captured freezes the captured Raw result, offers Save and Redo, and reports
/// their taps through `last_activation` without navigating.
#[test]
fn a_captured_prompt_freezes_raw_values_and_offers_save_and_redo() {
    let snapshot = snapshot(AttitudeCalibrationState::Captured, Some(100));
    assert_eq!(
        snapshot.status_text().as_str(),
        "Raw pitch=1.50 roll=-2.25 100%",
        "the captured result replaces the live reading"
    );

    let view = snapshot.prompt_view();
    assert_eq!(view.instruction, "Captured. Save or Redo.");
    assert_eq!(view.progress, Some(100));
    let actions = view.attitude_actions().expect("Attitude action set");
    assert!(!actions.capture);
    assert!(actions.save);
    assert!(actions.redo);

    let mut ui = Ui::new();
    assert!(ui.show_prompt(view));
    let save = prompt_action_rect(0).center();
    let redo = prompt_action_rect(1).center();
    assert_eq!(
        ui.hit_test(save),
        Some(Hit::AttitudePromptAction(AttitudePromptAction::Save))
    );
    assert_eq!(
        ui.hit_test(redo),
        Some(Hit::AttitudePromptAction(AttitudePromptAction::Redo))
    );

    tap(&mut ui, save);
    assert_eq!(
        ui.last_activation(),
        Some(Hit::AttitudePromptAction(AttitudePromptAction::Save))
    );
    assert_eq!(ui.screen(), Screen::Prompt, "the firmware decides what Save means");

    tap(&mut ui, redo);
    assert_eq!(
        ui.last_activation(),
        Some(Hit::AttitudePromptAction(AttitudePromptAction::Redo))
    );
    assert_eq!(ui.screen(), Screen::Prompt);
    render_ok(&ui);
}

/// Failed and Rejected name their explicit reason and offer only Redo.
#[test]
fn failed_and_rejected_prompts_name_their_reason_and_offer_redo() {
    assert_eq!(AttitudeFailure::NotStill.label(), "not still");
    assert_eq!(
        AttitudeFailure::TotalTiltTooLarge { total_tilt_deg: 11.3 }.label(),
        "total tilt too large"
    );

    let failed = snapshot(AttitudeCalibrationState::Failed(AttitudeFailure::NotStill), None);
    assert_eq!(failed.status_text().as_str(), "Raw pitch=-1.25 roll=0.50");
    let failed_view = failed.prompt_view();
    assert_eq!(failed_view.instruction, "Capture failed: not still.");
    assert_eq!(failed_view.progress, None);
    let failed_actions = failed_view.attitude_actions().expect("Attitude action set");
    assert!(!failed_actions.capture);
    assert!(!failed_actions.save);
    assert!(failed_actions.redo);

    let rejected = snapshot(
        AttitudeCalibrationState::Rejected(AttitudeFailure::TotalTiltTooLarge { total_tilt_deg: 11.3 }),
        None,
    );
    assert_eq!(
        rejected.status_text().as_str(),
        "Raw pitch=1.50 roll=-2.25",
        "a rejected capture shows the frozen result it refused"
    );
    let rejected_view = rejected.prompt_view();
    assert_eq!(rejected_view.instruction, "Capture rejected: total tilt too large.");
    let rejected_actions = rejected_view.attitude_actions().expect("Attitude action set");
    assert!(!rejected_actions.capture);
    assert!(!rejected_actions.save);
    assert!(rejected_actions.redo);

    for (snapshot, expected_instruction) in [
        (failed, "Capture failed: not still."),
        (rejected, "Capture rejected: total tilt too large."),
    ] {
        let mut ui = Ui::new();
        assert!(ui.show_prompt(snapshot.prompt_view()));
        assert_eq!(ui.title(), "Attitude Zero Calibration");
        assert_eq!(
            ui.prompt_view().map(|view| view.instruction),
            Some(expected_instruction)
        );
        assert_eq!(
            ui.hit_test(prompt_action_rect(0).center()),
            None,
            "Capture and Save are not hittable on a failed or rejected prompt"
        );
        assert_eq!(
            ui.hit_test(prompt_action_rect(1).center()),
            Some(Hit::AttitudePromptAction(AttitudePromptAction::Redo))
        );
        assert_eq!(ui.hit_test(back_button_rect().center()), Some(Hit::Stop));
        render_ok(&ui);
    }
}

/// Capture/Save/Redo are hittable only inside their drawn rectangles; the
/// header Stop is never confused with them.
#[test]
fn attitude_actions_are_hittable_only_inside_their_drawn_rectangles() {
    // Ready: the primary slot is Capture, the secondary slot is empty.
    let mut ready = Ui::new();
    assert!(ready.show_prompt(snapshot(AttitudeCalibrationState::Ready, None).prompt_view()));
    let capture_rect = prompt_done_rect();
    assert_eq!(
        ready.hit_test(capture_rect.top_left),
        Some(Hit::AttitudePromptAction(AttitudePromptAction::Capture))
    );
    assert_eq!(
        ready.hit_test(capture_rect.center()),
        Some(Hit::AttitudePromptAction(AttitudePromptAction::Capture))
    );
    assert_eq!(ready.hit_test(prompt_redo_rect().center()), None);

    // Captured: the primary slot is Save, the secondary slot is Redo.
    let mut captured = Ui::new();
    assert!(captured.show_prompt(snapshot(AttitudeCalibrationState::Captured, None).prompt_view()));
    let save_rect = prompt_done_rect();
    let redo_rect = prompt_redo_rect();
    assert_eq!(
        captured.hit_test(save_rect.top_left),
        Some(Hit::AttitudePromptAction(AttitudePromptAction::Save))
    );
    assert_eq!(
        captured.hit_test(redo_rect.top_left),
        Some(Hit::AttitudePromptAction(AttitudePromptAction::Redo))
    );

    // The gap between the two slots and the space below them are not hittable.
    let gap = Point::new(bottom_right(save_rect).x + 1, save_rect.center().y);
    assert!(gap.x < redo_rect.top_left.x);
    assert_eq!(captured.hit_test(gap), None);
    let below = Point::new(save_rect.center().x, bottom_right(save_rect).y + 1);
    assert_eq!(captured.hit_test(below), None);

    // The text regions are not action regions, and the header action stays Stop.
    assert_eq!(captured.hit_test(prompt_instruction_rect().center()), None);
    assert_eq!(captured.hit_test(prompt_status_rect().center()), None);
    assert_eq!(captured.hit_test(back_button_rect().center()), Some(Hit::Stop));

    // No action region may overlap the header Stop or the other action slot.
    assert!(!save_rect.contains(back_button_rect().center()));
    assert!(!back_button_rect().contains(save_rect.center()));
    assert!(!save_rect.contains(redo_rect.center()));
    assert!(!redo_rect.contains(save_rect.center()));
    assert_eq!(AttitudePromptAction::Capture.rect(), save_rect);
    assert_eq!(AttitudePromptAction::Save.rect(), save_rect);
    assert_eq!(AttitudePromptAction::Redo.rect(), redo_rect);
}

/// Header Stop is available in every Attitude Zero prompt state and returns to
/// the Calibrate submenu; the command-level landing seam agrees.
#[test]
fn stop_returns_to_calibrate_from_every_attitude_prompt_state() {
    let states = [
        AttitudeCalibrationState::Ready,
        AttitudeCalibrationState::Capturing,
        AttitudeCalibrationState::Captured,
        AttitudeCalibrationState::Failed(AttitudeFailure::NotStill),
        AttitudeCalibrationState::Rejected(AttitudeFailure::TotalTiltTooLarge { total_tilt_deg: 12.5 }),
    ];
    for state in states {
        let mut ui = Ui::new();
        assert!(ui.show_prompt(snapshot(state, None).prompt_view()));
        assert_eq!(ui.hit_test(back_button_rect().center()), Some(Hit::Stop));
        tap(&mut ui, back_button_rect().center());
        assert_eq!(ui.last_activation(), Some(Hit::Stop));
        assert_eq!(ui.screen(), Screen::Calibrate);
        assert_eq!(ui.prompt_view(), None);
    }

    let mut ui = Ui::new();
    assert!(ui.show_prompt(snapshot(AttitudeCalibrationState::Captured, None).prompt_view()));
    assert!(ui.show_screen(Procedure::Attitude.landing_screen()));
    assert_eq!(ui.screen(), Screen::Calibrate);
}

/// Every Attitude prompt state renders inside the shared panel geometry, with
/// wrapped ASCII instructions and a status line within the panel row budget.
#[test]
fn every_attitude_prompt_fits_the_panel_and_renders() {
    let max_chars = (prompt_instruction_rect().size.width / 6) as usize;
    assert_eq!(max_chars, 40);
    let panel = panel_rect();
    let states = [
        (AttitudeCalibrationState::Ready, None),
        (AttitudeCalibrationState::Capturing, Some(50)),
        (AttitudeCalibrationState::Captured, Some(100)),
        (AttitudeCalibrationState::Failed(AttitudeFailure::NotStill), None),
        (
            AttitudeCalibrationState::Rejected(AttitudeFailure::TotalTiltTooLarge { total_tilt_deg: 12.5 }),
            None,
        ),
    ];

    for (state, progress) in states {
        let snapshot = snapshot(state, progress);
        let view = snapshot.prompt_view();

        let instruction = view.instruction;
        assert!(instruction.is_ascii(), "{instruction:?} needs a non-ASCII glyph");
        let mut lines = ["", ""];
        let count = wrap_text(instruction, max_chars, &mut lines);
        assert!(
            (1..=2).contains(&count),
            "{instruction:?} wrapped to {count} lines for {state:?}"
        );
        for line in &lines[..count] {
            assert!(
                line.chars().count() <= max_chars,
                "{line:?} is longer than the prompt row"
            );
        }

        let status = view.status_text();
        assert!(status.is_ascii(), "{status:?} needs a non-ASCII glyph");
        assert!(
            status.len() <= TEXT_BUF_LEN,
            "{status:?} is longer than the panel's 48-byte row"
        );
        let mut status_lines = ["", ""];
        let status_count = wrap_text(status, max_chars, &mut status_lines);
        assert!(
            (1..=2).contains(&status_count),
            "{status:?} wrapped to {status_count} lines for {state:?}"
        );

        assert!(bottom_right(prompt_instruction_rect()).y <= prompt_status_rect().top_left.y);
        assert!(bottom_right(prompt_status_rect()).y < prompt_action_rect(0).top_left.y);
        let bar = prompt_progress_rect();
        assert!(bar.top_left.y > prompt_status_rect().top_left.y);
        assert!(bottom_right(bar).y < prompt_action_rect(0).top_left.y);

        for index in 0..2 {
            let rect = prompt_action_rect(index);
            assert!(rect.top_left.x >= panel.top_left.x);
            assert!(rect.top_left.y >= panel.top_left.y);
            assert!(bottom_right(rect).x < bottom_right(panel).x);
            assert!(bottom_right(rect).y < bottom_right(panel).y);
        }

        let mut ui = Ui::new();
        assert!(ui.show_prompt(view));
        render_ok(&ui);
    }
}

/// Both the six-axis and nine-axis IMU Test Readouts render the Euler row with
/// two decimals for yaw, pitch and roll.
#[test]
fn both_imu_readouts_render_a_two_decimal_euler_row() {
    for kind in [ImuReadoutKind::SixAxis, ImuReadoutKind::NineAxis] {
        let readout = ImuReadout::waiting(kind).with_orientation(Euler {
            yaw: 12.3,
            pitch: -45.6,
            roll: 78.9,
        });
        let rows = readout.rows();
        assert_eq!(
            rows[0].as_str(),
            "Euler yaw=12.30 pitch=-45.60 roll=78.90",
            "{kind:?} Euler row"
        );
        let mut text = TextBuf::new();
        text.fill(format_args!("{}", rows[0].as_str()));
        assert_eq!(text.as_str(), "Euler yaw=12.30 pitch=-45.60 roll=78.90");
    }
}
