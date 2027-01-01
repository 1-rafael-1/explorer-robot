//! Host tests for the Drive Tuning Procedure model, its held Result Report and
//! the Drive Tuning calibration summary page.

use drive_core::{
    DriveTuning,
    drive_tuning::{
        DRIVE_TUNING_RECORD_VERSION, DriveTuningRecord, DriveTuningSource, ResolvedDriveTuning, StillTuning,
        resolve_drive_tuning,
    },
};
use embedded_graphics::{pixelcolor::Rgb565, prelude::*};
use touch_ui::{
    CalibrationSummary, DriveTuningResult, InfoPage, Item, Procedure, Readout, SummaryStatus, SystemInfo, UNKNOWN, Ui,
    geometry::{back_button_rect, menu_item_rect},
    screens::{Screen, StatusView},
    system_info::CalibrationStatus,
};

#[allow(dead_code)]
mod common;

/// Tap the list item at `index` on the current list screen.
fn tap_item(ui: &mut Ui, index: usize) {
    let point = menu_item_rect(index, ui.scroll()).center();
    let _ = ui.pointer_down(point, 0);
    let _ = ui.pointer_up(touch_ui::TAP_MIN_DURATION_MS);
}

/// Tap at `point`.
fn tap(ui: &mut Ui, point: Point) {
    let _ = ui.pointer_down(point, 0);
    let _ = ui.pointer_up(touch_ui::TAP_MIN_DURATION_MS);
}

/// A draw target that discards every pixel.
struct DiscardDisplay;

impl OriginDimensions for DiscardDisplay {
    fn size(&self) -> Size {
        Size::new(320, 240)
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

/// The rows of `page` as owned `(label, value)` pairs.
fn info_rows(page: InfoPage, info: &SystemInfo) -> Vec<(String, String)> {
    page.rows(info)
        .map(|row| (row.label().to_owned(), row.value().to_owned()))
        .collect()
}

/// A valid Drive Tuning record calibrated against motor run 7 with floor 20.
fn record() -> DriveTuningRecord {
    match DriveTuningRecord::new(11, 7, 20, DriveTuning::DEFAULT) {
        Ok(record) => record,
        Err(error) => panic!("the default tuning must be a valid record: {error:?}"),
    }
}

/// Resolve the sample record against a loaded motor run id and floor.
fn resolved(record: Option<&DriveTuningRecord>, motor_run_id: u32, motor_floor: u8) -> ResolvedDriveTuning {
    resolve_drive_tuning(record, Some(motor_run_id), Some(motor_floor))
}

/// The Drive Tuning Procedure is a hands-on, panel-only calibration opening the
/// running screen, listed last on the Calibrate submenu.
#[test]
fn the_drive_tuning_procedure_identity_matches_the_menu_model() {
    let procedure = Procedure::DriveTuning;
    assert_eq!(procedure.label(), "Drive Tuning");
    assert_eq!(procedure.title(), "Drive Tuning Calibration");
    assert_eq!(procedure.parent(), Some(Screen::Calibrate));
    assert_eq!(procedure.landing_screen(), Screen::Calibrate);
    assert!(procedure.is_calibration(), "Drive Tuning is a calibration");
    assert!(
        procedure.is_hands_on(),
        "the operator must be at the robot on the reference surface"
    );
    assert!(!procedure.interactive(), "a calibration ends on its own or on Stop");
    assert_eq!(procedure.destination(), Screen::Status);

    assert_eq!(Item::Procedure(procedure).label(), "Drive Tuning");
    assert_eq!(Item::Procedure(procedure).parent(), Some(Screen::Calibrate));
    assert_eq!(Item::Procedure(procedure).destination(), Screen::Status);

    assert_eq!(
        Screen::Calibrate.items().last(),
        Some(&Item::Procedure(Procedure::DriveTuning)),
        "Drive Tuning follows the distance calibrations"
    );
}

/// The Drive Tuning Result Report renders the record identity, the derived
/// values and the save outcome, and every missing value is a placeholder.
#[test]
fn drive_tuning_result_rows_show_record_values_and_status() {
    let tuning = DriveTuning::DEFAULT.with_motor_floor(Some(20));
    let saved = DriveTuningResult::empty()
        .with_record(42, 7, 20)
        .with_tuning(tuning)
        .with_status(SummaryStatus::Saved);
    assert_eq!(saved.row(0).as_str(), "Run  42");
    assert_eq!(saved.row(1).as_str(), "Motor run  7");
    assert_eq!(saved.row(2).as_str(), "Motor floor  20%");
    assert_eq!(saved.row(3).as_str(), "Still acc  0.050 g");
    assert_eq!(saved.row(4).as_str(), "Still gyro  3.00 dps");
    assert_eq!(saved.row(5).as_str(), "Rest delta  0.200 deg");
    assert_eq!(saved.row(6).as_str(), "Stop time  80 ms");
    assert_eq!(saved.row(7).as_str(), "Onset  0.0020 deg/ms");
    assert_eq!(saved.row(8).as_str(), "Heading KP  2.00");
    assert_eq!(saved.row(9).as_str(), "Heading KI  1.00");
    assert_eq!(saved.row(10).as_str(), "Heading KD  0.50");
    assert_eq!(saved.row(11).as_str(), "Saved");

    let rejected = saved.with_status(SummaryStatus::NotSaved("verification failed"));
    assert_eq!(rejected.row(11).as_str(), "Not saved: verification failed");
    let unconfirmed = saved.with_status(SummaryStatus::Unconfirmed("save timed out"));
    assert_eq!(unconfirmed.row(11).as_str(), "Unconfirmed: save timed out");

    // The longest field-specific derivation reason must still fit the held
    // Result Report footer row.
    let longest_field_reason = saved.with_status(SummaryStatus::NotSaved("stillness gyro threshold out of range"));
    assert_eq!(
        longest_field_reason.row(11).as_str(),
        "Not saved: stillness gyro threshold out of range"
    );

    let empty = DriveTuningResult::empty();
    assert_eq!(empty.row(0).as_str(), "Run  --");
    assert_eq!(empty.row(1).as_str(), "Motor run  --");
    assert_eq!(empty.row(2).as_str(), "Motor floor  --");
    assert_eq!(empty.row(3).as_str(), "Still acc  --");
    assert_eq!(empty.row(4).as_str(), "Still gyro  --");
    assert_eq!(empty.row(5).as_str(), "Rest delta  --");
    assert_eq!(empty.row(6).as_str(), "Stop time  --");
    assert_eq!(empty.row(7).as_str(), "Onset  --");
    assert_eq!(empty.row(8).as_str(), "Heading KP  --");
    assert_eq!(empty.row(9).as_str(), "Heading KI  --");
    assert_eq!(empty.row(10).as_str(), "Heading KD  --");
    assert_eq!(empty.row(11).as_str(), "--");
    assert_eq!(empty.row(12).as_str(), "");

    let view = StatusView::for_procedure(Procedure::DriveTuning, "Calibration saved")
        .with_readout(Readout::DriveTuning(saved))
        .finished();
    let mut ui = Ui::new();
    assert!(ui.show_status(view));
    assert_eq!(ui.title(), "Drive Tuning Calibration");
    render_ok(&ui);
}

/// A partially derived Result Report shows only the phases that produced a
/// value, so an unmeasured phase cannot look like the compiled default.
#[test]
fn drive_tuning_result_shows_only_derived_phases() {
    let partial = DriveTuningResult::empty().with_still_tuning(StillTuning {
        still_accel_residual_g: 0.025,
        still_gyro_dps: 1.5,
        rest_delta_deg: 0.1,
    });
    assert_eq!(partial.row(0).as_str(), "Run  --");
    assert_eq!(partial.row(3).as_str(), "Still acc  0.025 g");
    assert_eq!(partial.row(4).as_str(), "Still gyro  1.50 dps");
    assert_eq!(partial.row(5).as_str(), "Rest delta  0.100 deg");
    assert_eq!(partial.row(6).as_str(), "Stop time  --");
    assert_eq!(partial.row(8).as_str(), "Heading KP  --");
}

/// The calibration summary's Drive Tuning part resolves a matching record, a
/// stale record and an absent record to the applied tuning and its source.
#[test]
fn calibration_summary_maps_drive_tuning_and_its_source() {
    let record = record();
    let applied = CalibrationSummary::empty().with_drive_tuning(Some(&record), resolved(Some(&record), 7, 20));
    assert_eq!(applied.drive_tuning.record_version, Some(DRIVE_TUNING_RECORD_VERSION));
    assert_eq!(applied.drive_tuning.run_id, Some(11));
    assert_eq!(applied.drive_tuning.source_motor_run_id, Some(7));
    assert_eq!(applied.drive_tuning.source_motor_floor_percent, Some(20));
    assert_eq!(applied.drive_tuning.source, Some(DriveTuningSource::Record));
    assert_eq!(
        applied.drive_tuning.tuning,
        Some(DriveTuning::DEFAULT.with_motor_floor(Some(20)))
    );

    let stale = CalibrationSummary::empty().with_drive_tuning(Some(&record), resolved(Some(&record), 9, 20));
    assert_eq!(
        stale.drive_tuning.source,
        Some(DriveTuningSource::StaleMotorCalibration)
    );
    assert_eq!(stale.drive_tuning.run_id, Some(11), "the stored record is still named");
    assert_eq!(
        stale.drive_tuning.tuning,
        Some(DriveTuning::DEFAULT.with_motor_floor(Some(20))),
        "a stale record falls back to the compiled defaults with the loaded floor"
    );

    let missing = CalibrationSummary::empty().with_drive_tuning(None, resolved(None, 7, 20));
    assert_eq!(missing.drive_tuning.record_version, None);
    assert_eq!(missing.drive_tuning.run_id, None);
    assert_eq!(missing.drive_tuning.source, Some(DriveTuningSource::Defaults));
    assert_eq!(
        missing.drive_tuning.tuning,
        Some(DriveTuning::DEFAULT.with_motor_floor(Some(20)))
    );
}

/// A Drive Tuning update preserves the other four calibration parts.
#[test]
fn a_drive_tuning_update_preserves_the_other_calibration_parts() {
    let applied = common::sample_calibration();
    let record = record();
    let updated = applied.with_drive_tuning(None, resolved(None, 7, 20));
    assert_eq!(updated.motor, applied.motor);
    assert_eq!(updated.distance, applied.distance);
    assert_eq!(updated.dmp, applied.dmp);
    assert_eq!(updated.attitude_zero, applied.attitude_zero);
    assert_eq!(updated.drive_tuning.source, Some(DriveTuningSource::Defaults));

    let restored = applied.with_drive_tuning(Some(&record), resolved(Some(&record), 7, 20));
    assert_eq!(restored.motor, applied.motor);
    assert_eq!(restored.dmp, applied.dmp);
    assert_eq!(restored.drive_tuning.source, Some(DriveTuningSource::Record));
}

/// The Drive Tuning System Info page shows the applied source, the record
/// identity and the robot-intrinsic values.
#[test]
fn drive_tuning_page_names_the_applied_record() {
    assert_eq!(
        info_rows(InfoPage::DriveTuning, &common::sample_system_info()),
        vec![
            ("Status".to_owned(), "Loaded".to_owned()),
            ("Applied".to_owned(), "Record".to_owned()),
            ("Record ver".to_owned(), DRIVE_TUNING_RECORD_VERSION.to_string()),
            ("Run id".to_owned(), "11".to_owned()),
            ("Motor run".to_owned(), "7".to_owned()),
            ("Motor floor".to_owned(), "20%".to_owned()),
            ("Still acc".to_owned(), "0.050 g".to_owned()),
            ("Still gyro".to_owned(), "3.00 dps".to_owned()),
            ("Rest delta".to_owned(), "0.200 deg".to_owned()),
            ("Stop time".to_owned(), "80 ms".to_owned()),
            ("Onset".to_owned(), "0.0020 deg/ms".to_owned()),
            ("Heading PID".to_owned(), "2.00 1.00 0.50".to_owned()),
        ]
    );
}

/// A neutral snapshot renders every Drive Tuning row as the unknown marker or a
/// status label, within the 12-row budget.
#[test]
fn drive_tuning_page_shows_unknown_values_without_a_summary() {
    let info = SystemInfo::new();
    let rows = info_rows(InfoPage::DriveTuning, &info);
    assert_eq!(rows.len(), 12);
    assert_eq!(rows[0], ("Status".to_owned(), "Unknown".to_owned()));
    assert_eq!(rows[1], ("Applied".to_owned(), UNKNOWN.to_owned()));
    for (label, value) in &rows[2..] {
        assert_eq!(value, UNKNOWN, "{label} is unknown");
    }
}

/// A stale record shows Missing with the defaults applied, while a missing
/// record shows Missing with Defaults named as the applied source.
#[test]
fn drive_tuning_page_shows_missing_and_stale_states() {
    let record = record();
    let mut stale = common::sample_system_info();
    stale.drive_tuning_calibration = CalibrationStatus::Missing;
    stale.calibration = CalibrationSummary::empty().with_drive_tuning(Some(&record), resolved(Some(&record), 9, 20));
    let rows = info_rows(InfoPage::DriveTuning, &stale);
    assert_eq!(rows[0], ("Status".to_owned(), "Missing".to_owned()));
    assert_eq!(rows[1], ("Applied".to_owned(), "Stale motor".to_owned()));
    assert_eq!(rows[3], ("Run id".to_owned(), "11".to_owned()));
    assert_eq!(rows[4], ("Motor run".to_owned(), "7".to_owned()));

    let mut missing = common::sample_system_info();
    missing.drive_tuning_calibration = CalibrationStatus::Missing;
    missing.calibration = CalibrationSummary::empty().with_drive_tuning(None, resolved(None, 7, 20));
    let rows = info_rows(InfoPage::DriveTuning, &missing);
    assert_eq!(rows[0], ("Status".to_owned(), "Missing".to_owned()));
    assert_eq!(rows[1], ("Applied".to_owned(), "Defaults".to_owned()));
    assert_eq!(rows[2], ("Record ver".to_owned(), UNKNOWN.to_owned()));
    assert_eq!(rows[3], ("Run id".to_owned(), UNKNOWN.to_owned()));
    assert_eq!(rows[4], ("Motor run".to_owned(), UNKNOWN.to_owned()));
    assert_eq!(rows[5], ("Motor floor".to_owned(), UNKNOWN.to_owned()));
    assert_eq!(rows[6], ("Still acc".to_owned(), "0.050 g".to_owned()));
}

/// The Drive Tuning page opens from Calibration and Back returns to the
/// calibration submenu, which in turn returns to System Info.
#[test]
fn drive_tuning_page_opens_and_back_returns_to_calibration_submenu() {
    let mut ui = Ui::new();
    tap_item(&mut ui, 0);
    tap_item(&mut ui, 2);
    assert_eq!(ui.screen(), Screen::SystemInfoCalibration);

    let index = Screen::SystemInfoCalibration
        .items()
        .iter()
        .position(|item| *item == Item::InfoPage(InfoPage::DriveTuning))
        .expect("the calibration submenu lists Drive Tuning");
    tap_item(&mut ui, index);
    assert_eq!(ui.screen(), Screen::InfoPage(InfoPage::DriveTuning));
    assert_eq!(ui.title(), "Drive Tuning");
    tap(&mut ui, back_button_rect().center());
    assert_eq!(ui.screen(), Screen::SystemInfoCalibration);

    tap(&mut ui, back_button_rect().center());
    assert_eq!(ui.screen(), Screen::SystemInfo);

    // A finished Result Report also draws its held report without error.
    let saved = DriveTuningResult::empty()
        .with_record(42, 7, 20)
        .with_tuning(DriveTuning::DEFAULT.with_motor_floor(Some(20)))
        .with_status(SummaryStatus::Saved);
    let view = StatusView::for_procedure(Procedure::DriveTuning, "Calibration saved")
        .with_readout(Readout::DriveTuning(saved))
        .finished();
    assert!(ui.show_status(view));
    render_ok(&ui);
}
