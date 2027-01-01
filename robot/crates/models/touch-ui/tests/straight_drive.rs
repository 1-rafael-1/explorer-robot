//! Host-side tests for the Straight Drive panel readout and Result Report.
//!
//! The model owns the labels, units, placeholders and row formatting. These
//! tests pin the live phase/progress rows, each leg's report rows, the
//! forward-minus-reverse return line, the final-versus-initial heading with
//! angle normalisation, and that missing values stay `--` rather than becoming
//! misleading zeroes. They also check the report fits the panel's row and width
//! budget and renders.

use embedded_graphics::{
    Pixel, draw_target::DrawTarget, geometry::OriginDimensions, pixelcolor::Rgb565, prelude::*, primitives::Rectangle,
};
use touch_ui::{
    Procedure, Readout, StatusView, StraightDriveLegResult, StraightDrivePhase, StraightDriveReadout,
    StraightDriveSummary, Ui,
    geometry::{
        FB_H, FB_W, panel_rect, progress_readout_area, progress_readout_row_rect, readout_area, readout_row_rect,
    },
    palette::SMALL_FONT,
    straight_drive::{LIVE_ROWS, REPORT_ROWS},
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

/// One completed leg as the firmware maps its completion telemetry into the
/// neutral model.
const fn leg(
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

/// A healthy two-leg run: forward averages 149.8 cm (+0.3 deg), reverse
/// averages 150.2 cm (-0.1 deg), the return is -0.4 cm and the final heading
/// is +0.2 deg versus the initial heading.
fn healthy_summary() -> StraightDriveSummary {
    StraightDriveSummary::empty()
        .with_forward(leg(150.0, 149.7, 149.9, 3_400, 10.0, 10.3))
        .with_reverse(leg(150.0, 150.1, 150.3, 3_200, 10.3, 10.2))
}

/// The formatted report rows for `summary`, in draw order.
fn report_rows(summary: &StraightDriveSummary) -> [String; REPORT_ROWS] {
    core::array::from_fn(|index| summary.row(index).as_str().to_owned())
}

/// Test that each leg's report rows carry its target, achieved average,
/// achieved left and right distances, signed error, duration and heading error,
/// followed by the return line and final heading versus initial.
#[test]
fn straight_drive_report_rows_show_each_leg_and_the_summary_lines() {
    let summary = healthy_summary();
    let rows = report_rows(&summary);
    assert_eq!(
        rows,
        [
            "Robot-estimated; unjudged".to_owned(),
            "Forward target 150.0 cm".to_owned(),
            "  avg 149.8 cm  err -0.2 cm".to_owned(),
            "  L 149.7 cm  R 149.9 cm".to_owned(),
            "  dur 3.4 s  hdg +0.3 deg".to_owned(),
            "Reverse target 150.0 cm".to_owned(),
            "  avg 150.2 cm  err +0.2 cm".to_owned(),
            "  L 150.1 cm  R 150.3 cm".to_owned(),
            "  dur 3.2 s  hdg -0.1 deg".to_owned(),
            "Return -0.4 cm (fwd - rev)".to_owned(),
            "Heading vs start +0.2 deg".to_owned(),
        ]
    );

    let return_cm = summary.return_cm().unwrap_or(f32::NAN);
    assert!((return_cm - -0.4).abs() < 1e-4, "return was {return_cm}");
    let final_heading = summary.final_heading_deg().unwrap_or(f32::NAN);
    assert!((final_heading - 0.2).abs() < 1e-4, "final heading was {final_heading}");
}

/// Test that an empty report renders the existing `--` placeholder everywhere
/// and never a zero, so missing data cannot look like a perfect result.
#[test]
fn an_empty_straight_drive_report_shows_placeholders_not_zero() {
    let rows = report_rows(&StraightDriveSummary::empty());
    assert_eq!(rows[0], "Robot-estimated; unjudged");
    for index in 1..REPORT_ROWS {
        assert!(rows[index].contains("--"), "row {index} is {:?}", rows[index]);
        assert!(
            !rows[index].contains('0'),
            "row {index} shows a zero: {:?}",
            rows[index]
        );
    }
    assert_eq!(rows[1], "Forward target --");
    assert_eq!(rows[2], "  avg --  err --");
    assert_eq!(rows[3], "  L --  R --");
    assert_eq!(rows[4], "  dur --  hdg --");
    assert_eq!(rows[9], "Return -- (fwd - rev)");
    assert_eq!(rows[10], "Heading vs start --");
}

/// Test that a partial leg keeps the fields it has, and a missing track or yaw
/// keeps the derived average, error or heading as `--` instead of inventing a
/// value.
#[test]
fn partial_straight_drive_values_keep_placeholders_for_unknown_fields() {
    let summary = StraightDriveSummary::empty().with_forward(StraightDriveLegResult {
        target_cm: Some(150.0),
        achieved_left_cm: Some(149.7),
        achieved_right_cm: None,
        duration_ms: Some(3_400),
        reference_yaw_deg: Some(10.0),
        final_yaw_deg: None,
    });
    let rows = report_rows(&summary);
    assert_eq!(rows[1], "Forward target 150.0 cm");
    assert_eq!(rows[2], "  avg --  err --");
    assert_eq!(rows[3], "  L 149.7 cm  R --");
    assert_eq!(rows[4], "  dur 3.4 s  hdg --");
    assert_eq!(rows[9], "Return -- (fwd - rev)");
    assert_eq!(rows[10], "Heading vs start --");

    // Non-finite numeric junk is unknown data, not a number to print.
    let junk = StraightDriveSummary::empty().with_forward(StraightDriveLegResult {
        target_cm: Some(f32::NAN),
        achieved_left_cm: Some(f32::INFINITY),
        achieved_right_cm: Some(f32::NEG_INFINITY),
        duration_ms: None,
        reference_yaw_deg: Some(f32::NAN),
        final_yaw_deg: Some(0.0),
    });
    let rows = report_rows(&junk);
    assert_eq!(rows[1], "Forward target --");
    assert_eq!(rows[2], "  avg --  err --");
    assert_eq!(rows[3], "  L --  R --");
    assert_eq!(rows[4], "  dur --  hdg --");
}

/// Test that a heading comparison across the ±180° boundary normalises into
/// (−180, 180] for both the leg heading error and the final-versus-initial line.
#[test]
fn straight_drive_heading_errors_wrap_across_the_boundary() {
    let wrap_positive = StraightDriveSummary::empty()
        .with_forward(StraightDriveLegResult {
            target_cm: Some(150.0),
            achieved_left_cm: Some(150.0),
            achieved_right_cm: Some(150.0),
            duration_ms: Some(3_000),
            reference_yaw_deg: Some(179.0),
            final_yaw_deg: Some(-179.0),
        })
        .with_reverse(StraightDriveLegResult {
            target_cm: Some(150.0),
            achieved_left_cm: Some(150.0),
            achieved_right_cm: Some(150.0),
            duration_ms: Some(3_000),
            reference_yaw_deg: Some(-179.0),
            final_yaw_deg: Some(-179.0),
        });
    let rows = report_rows(&wrap_positive);
    assert_eq!(rows[4], "  dur 3.0 s  hdg +2.0 deg");
    assert_eq!(rows[10], "Heading vs start +2.0 deg");

    let wrap_negative = StraightDriveSummary::empty()
        .with_forward(StraightDriveLegResult {
            target_cm: Some(150.0),
            achieved_left_cm: Some(150.0),
            achieved_right_cm: Some(150.0),
            duration_ms: Some(3_000),
            reference_yaw_deg: Some(-179.0),
            final_yaw_deg: Some(179.0),
        })
        .with_reverse(StraightDriveLegResult {
            target_cm: Some(150.0),
            achieved_left_cm: Some(150.0),
            achieved_right_cm: Some(150.0),
            duration_ms: Some(3_000),
            reference_yaw_deg: Some(179.0),
            final_yaw_deg: Some(179.0),
        });
    let rows = report_rows(&wrap_negative);
    assert_eq!(rows[4], "  dur 3.0 s  hdg -2.0 deg");
    assert_eq!(rows[10], "Heading vs start -2.0 deg");
}

/// Test that the live running readout names the current leg/phase and its
/// progress, and shows placeholders before the run starts. The leg ends at the
/// drive's own Braked Rest, so no separate brake phase is presented.
#[test]
fn a_straight_drive_live_readout_shows_the_current_phase_and_progress() {
    assert_eq!(LIVE_ROWS, 2);
    let waiting = StraightDriveReadout::waiting();
    assert_eq!(waiting.row(0).as_str(), "Phase  --");
    assert_eq!(waiting.row(1).as_str(), "Progress  --");

    for (phase, label, progress) in [
        (StraightDrivePhase::Countdown, "Countdown", 0),
        (StraightDrivePhase::Forward, "Forward 150 cm", 20),
        (StraightDrivePhase::Reverse, "Reverse 150 cm", 60),
        (StraightDrivePhase::Coast, "Coasting", 100),
    ] {
        let readout = StraightDriveReadout::with_phase(phase);
        assert_eq!(readout.row(0).as_str(), format!("Phase  {label}"));
        assert_eq!(readout.row(1).as_str(), format!("Progress  {progress}%"));
        assert_eq!(phase.label(), label);
        assert_eq!(phase.progress_percent(), progress);
        assert!(
            !phase.label().to_ascii_lowercase().contains("brak"),
            "retired brake phase label: {label}"
        );
    }
}

/// Test that the report is explicitly unjudged and that no row carries a
/// pass/fail verdict.
#[test]
fn the_straight_drive_report_is_robot_estimated_and_unjudged() {
    let summary = healthy_summary();
    let rows = report_rows(&summary);
    assert_eq!(rows[0], "Robot-estimated; unjudged");
    for row in &rows {
        let lower = row.to_ascii_lowercase();
        assert!(!lower.contains("pass"), "verdict in {row:?}");
        assert!(!lower.contains("fail"), "verdict in {row:?}");
        assert!(!lower.contains(" ok"), "verdict in {row:?}");
    }
}

/// Test that every report row fits the panel width and the row budget, that
/// no two rows overlap inside the status panel, and that the finished report
/// renders without a progress bar.
#[test]
fn the_straight_drive_report_fits_the_panel_and_renders() {
    assert!(REPORT_ROWS <= 12, "the report must fit the panel's row budget");

    let area = readout_area();
    let panel = panel_rect();
    let summary = StraightDriveSummary::empty()
        .with_forward(leg(150.0, 149.7, 149.9, 3_400, 10.0, 10.3))
        .with_reverse(leg(150.0, 150.1, 150.3, 3_200, 10.3, 10.2));

    for index in 0..REPORT_ROWS {
        let rect = readout_row_rect(index, REPORT_ROWS);
        assert!(rect.top_left.y > panel.top_left.y, "row {index} above panel");
        assert!(rect.size.height > 0, "row {index} has no height");
        assert!(bottom_right(rect).y < bottom_right(panel).y, "row {index} below panel");
        let row = summary.row(index);
        let width = u32::try_from(row.as_str().len()).unwrap_or(u32::MAX) * SMALL_FONT.character_size.width;
        assert!(
            width <= area.size.width,
            "{} needs {width} px of {} px",
            row.as_str(),
            area.size.width
        );
        if index > 0 {
            let previous = readout_row_rect(index - 1, REPORT_ROWS);
            assert!(bottom_right(previous).y < rect.top_left.y, "row {index} overlaps");
        }
    }

    // Extreme but representable values still fit the width.
    let wide = StraightDriveSummary::empty()
        .with_forward(leg(999.9, -999.9, 999.9, 999_900, 100.0, -100.0))
        .with_reverse(leg(999.9, -999.9, 999.9, 999_900, -100.0, 100.0));
    for index in 0..REPORT_ROWS {
        let row = wide.row(index);
        let width = u32::try_from(row.as_str().len()).unwrap_or(u32::MAX) * SMALL_FONT.character_size.width;
        assert!(
            width <= area.size.width,
            "{} needs {width} px of {} px",
            row.as_str(),
            area.size.width
        );
    }

    let view = StatusView::for_procedure(Procedure::StraightDrive, "Straight drive")
        .with_readout(Readout::StraightDriveSummary(summary))
        .with_progress(100)
        .finished();
    assert!(view.finished);
    assert_eq!(view.progress, None, "a finished report carries no progress bar");
    let mut ui = Ui::new();
    assert!(ui.show_status(view));
    render_ok(&ui);
}

/// Test that the live Straight Drive readout draws above the progress bar and
/// renders while running.
#[test]
fn a_running_straight_drive_readout_renders_above_the_progress_bar() {
    let area = progress_readout_area();
    let panel = panel_rect();
    assert!(area.top_left.y > panel.top_left.y);
    assert!(bottom_right(area).y < bottom_right(panel).y);
    for index in 0..LIVE_ROWS {
        let rect = progress_readout_row_rect(index, LIVE_ROWS);
        assert!(rect.top_left.y > panel.top_left.y);
        assert!(bottom_right(rect).y < bottom_right(panel).y);
    }

    let view = StatusView::for_procedure(Procedure::StraightDrive, "Countdown")
        .with_readout(Readout::StraightDrive(StraightDriveReadout::with_phase(
            StraightDrivePhase::Forward,
        )))
        .with_progress(20);
    let mut ui = Ui::new();
    assert!(ui.show_status(view));
    render_ok(&ui);
}

/// Test that the readout enum carries both new Straight Drive variants.
#[test]
fn the_readout_enum_carries_the_straight_drive_variants() {
    let live = Readout::StraightDrive(StraightDriveReadout::with_phase(StraightDrivePhase::Reverse));
    let summary = Readout::StraightDriveSummary(healthy_summary());
    assert_eq!(
        StatusView::for_procedure(Procedure::StraightDrive, "Straight drive")
            .with_readout(live)
            .readout(),
        Some(&live)
    );
    assert_eq!(
        StatusView::for_procedure(Procedure::StraightDrive, "Straight drive")
            .with_readout(summary)
            .readout(),
        Some(&summary)
    );
}
