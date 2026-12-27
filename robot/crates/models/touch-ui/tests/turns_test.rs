//! Host-side tests for the Turns Test panel readout and Result Report.
//!
//! The neutral model owns the phase labels, step/progress formatting, block
//! sums, final-versus-initial heading, placeholders and per-step log line. These
//! tests pin the live readout through all eight turns, the basic Result Report
//! rows (with no per-step rows), the `--` placeholders for missing values,
//! angle normalisation, control-counting, and that both readouts fit the panel's
//! row and width budget and render.

use embedded_graphics::{
    Pixel, draw_target::DrawTarget, geometry::OriginDimensions, pixelcolor::Rgb565, prelude::*, primitives::Rectangle,
};
use touch_ui::{
    Procedure, Readout, StatusView, TurnsTestDirection, TurnsTestPhase, TurnsTestReadout, TurnsTestStatus,
    TurnsTestStepResult, TurnsTestSummary, Ui,
    geometry::{
        FB_H, FB_W, panel_rect, progress_readout_area, progress_readout_row_rect, readout_area, readout_row_rect,
    },
    palette::SMALL_FONT,
    turns_test::{LIVE_ROWS, REPORT_ROWS, TOTAL_TURNS, TURNS_PER_BLOCK},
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

/// One completed 90° turn as the firmware maps its rotation completion telemetry
/// into the neutral model.
const fn step(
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

/// A healthy eight-turn run: left errors sum to +0.6°, right errors sum to
/// −0.2°, the first turn starts at 10.0° and the last ends at 10.3°, so the final
/// heading versus initial is +0.3°.
fn healthy_summary() -> TurnsTestSummary {
    let left = [0.4_f32, -0.1, 0.2, 0.1];
    let right = [-0.2_f32, 0.3, -0.1, -0.2];
    let mut summary = TurnsTestSummary::empty();
    for (index, error) in left.into_iter().enumerate() {
        #[allow(clippy::cast_precision_loss)]
        let start = 10.0 + (index as f32) * 90.0;
        let next = start + 90.0;
        summary = summary.with_left_step(index, step(90.0, error, start, next - error, 1_800));
    }
    for (index, error) in right.into_iter().enumerate() {
        #[allow(clippy::cast_precision_loss)]
        let start = 200.0 - (index as f32) * 90.0;
        let final_yaw = if index == TURNS_PER_BLOCK as usize - 1 {
            10.3
        } else {
            start - 90.0
        };
        summary = summary.with_right_step(index, step(90.0, error, start, final_yaw, 1_900));
    }
    summary
}

/// The formatted report rows for `summary`, in draw order.
fn report_rows(summary: &TurnsTestSummary) -> [String; REPORT_ROWS] {
    core::array::from_fn(|index| summary.row(index).as_str().to_owned())
}

/// Test that the finished report shows the two block sums and the final heading
/// versus initial, and does not draw any per-step result rows.
#[test]
fn turns_report_rows_show_block_sums_and_final_heading_without_per_step_rows() {
    let summary = healthy_summary();
    let rows = report_rows(&summary);
    assert_eq!(
        rows,
        [
            "Robot-estimated; unjudged".to_owned(),
            "Left 4x90 sum +0.6 deg".to_owned(),
            "Right 4x90 sum -0.2 deg".to_owned(),
            "Heading vs start +0.3 deg".to_owned(),
        ]
    );

    let left_sum = summary.left_sum_deg().unwrap_or(f32::NAN);
    assert!((left_sum - 0.6).abs() < 1e-4, "left sum was {left_sum}");
    let right_sum = summary.right_sum_deg().unwrap_or(f32::NAN);
    assert!((right_sum - -0.2).abs() < 1e-4, "right sum was {right_sum}");
    let final_heading = summary.final_heading_deg().unwrap_or(f32::NAN);
    assert!((final_heading - 0.3).abs() < 1e-4, "final heading was {final_heading}");

    assert_eq!(REPORT_ROWS, 4, "the report keeps per-step results off the panel");
    for row in &rows {
        let lower = row.to_ascii_lowercase();
        assert!(!lower.contains("step"), "per-step row on panel: {row:?}");
        assert!(!row.contains("90.2"), "per-step achieved value on panel: {row:?}");
        assert!(!row.contains("1.8"), "per-step duration on panel: {row:?}");
    }
}

/// Test that the per-step log summary carries target, achieved, error, duration
/// and status, and derives achieved as target plus the signed controller error.
#[test]
fn turns_per_step_log_line_carries_target_achieved_error_duration_and_status() {
    let completed = step(90.0, 0.2, 10.0, 10.2, 1_800);
    assert!((completed.achieved_deg().unwrap_or(f32::NAN) - 90.2).abs() < 1e-4);
    assert_eq!(
        completed.log_line().as_str(),
        "tgt 90.0 ach 90.2 err +0.2 dur 1.8s Success"
    );

    let cancelled = TurnsTestStepResult {
        status: Some(TurnsTestStatus::Cancelled),
        ..step(90.0, -0.2, 10.0, 9.8, 2_000)
    };
    assert_eq!(
        cancelled.log_line().as_str(),
        "tgt 90.0 ach 89.8 err -0.2 dur 2.0s Cancelled"
    );

    let empty = TurnsTestStepResult::empty();
    assert_eq!(empty.achieved_deg(), None);
    assert_eq!(empty.log_line().as_str(), "tgt -- ach -- err -- dur -- --");
}

/// Test that an empty or incomplete report renders `--` placeholders rather than
/// zero, so an incomplete run cannot look perfect.
#[test]
fn an_empty_turns_report_shows_placeholders_not_zero() {
    let rows = report_rows(&TurnsTestSummary::empty());
    assert_eq!(
        rows,
        [
            "Robot-estimated; unjudged".to_owned(),
            "Left 4x90 sum --".to_owned(),
            "Right 4x90 sum --".to_owned(),
            "Heading vs start --".to_owned(),
        ]
    );

    // Three of four steps present: the block sum stays unknown, not a partial sum.
    let mut partial = TurnsTestSummary::empty()
        .with_left_step(0, step(90.0, 0.2, 10.0, 100.2, 1_800))
        .with_left_step(1, step(90.0, 0.1, 100.2, 190.1, 1_800))
        .with_left_step(2, step(90.0, 0.3, 190.1, 280.4, 1_800));
    let rows = report_rows(&partial);
    assert_eq!(rows[1], "Left 4x90 sum --");
    assert_eq!(rows[3], "Heading vs start --");

    // Non-finite values are unknown data, never numbers to print.
    partial = partial.with_left_step(
        3,
        TurnsTestStepResult {
            target_deg: Some(f32::NAN),
            error_deg: Some(f32::INFINITY),
            start_yaw_deg: Some(f32::NAN),
            final_yaw_deg: Some(f32::NEG_INFINITY),
            duration_ms: None,
            status: None,
        },
    );
    let rows = report_rows(&partial);
    assert_eq!(rows[1], "Left 4x90 sum --");
    assert_eq!(rows[3], "Heading vs start --");
}

/// Test that the final heading uses the first turn's anchored start yaw and the
/// last turn's final yaw, normalised into (−180, 180].
#[test]
fn turns_final_heading_wraps_across_the_boundary() {
    let mut wrap_positive = healthy_summary();
    wrap_positive = wrap_positive.with_left_step(0, step(90.0, 0.0, 179.0, -91.0, 1_800));
    wrap_positive = wrap_positive.with_right_step(3, step(90.0, 0.0, -91.0, -179.0, 1_800));
    assert_eq!(report_rows(&wrap_positive)[3], "Heading vs start +2.0 deg");
    let heading = wrap_positive.final_heading_deg().unwrap_or(f32::NAN);
    assert!((heading - 2.0).abs() < 1e-4, "heading was {heading}");

    let mut wrap_negative = healthy_summary();
    wrap_negative = wrap_negative.with_left_step(0, step(90.0, 0.0, -179.0, 91.0, 1_800));
    wrap_negative = wrap_negative.with_right_step(3, step(90.0, 0.0, 91.0, 179.0, 1_800));
    assert_eq!(report_rows(&wrap_negative)[3], "Heading vs start -2.0 deg");
    let heading = wrap_negative.final_heading_deg().unwrap_or(f32::NAN);
    assert!((heading - -2.0).abs() < 1e-4, "heading was {heading}");
}

/// Test that the live running readout names the current 90° step through all
/// eight turns and its progress, and shows placeholders before the run starts.
#[test]
fn a_turns_live_readout_shows_the_current_step_and_progress() {
    assert_eq!(LIVE_ROWS, 2);
    assert_eq!(TURNS_PER_BLOCK * 2, TOTAL_TURNS);
    let waiting = TurnsTestReadout::waiting();
    assert_eq!(waiting.row(0).as_str(), "Step  --");
    assert_eq!(waiting.row(1).as_str(), "Progress  --");

    for (phase, row0, progress, direction) in [
        (TurnsTestPhase::Countdown, "Countdown", 0_u8, None::<TurnsTestDirection>),
        (
            TurnsTestPhase::turn(1),
            "Step 1/8  Left 90 deg",
            12,
            Some(TurnsTestDirection::Left),
        ),
        (
            TurnsTestPhase::turn(4),
            "Step 4/8  Left 90 deg",
            50,
            Some(TurnsTestDirection::Left),
        ),
        (
            TurnsTestPhase::turn(5),
            "Step 5/8  Right 90 deg",
            62,
            Some(TurnsTestDirection::Right),
        ),
        (
            TurnsTestPhase::turn(8),
            "Step 8/8  Right 90 deg",
            100,
            Some(TurnsTestDirection::Right),
        ),
        (
            TurnsTestPhase::braked_rest(1),
            "Braked rest after step 1/8",
            12,
            Some(TurnsTestDirection::Left),
        ),
        (
            TurnsTestPhase::braked_rest(8),
            "Braked rest after step 8/8",
            100,
            Some(TurnsTestDirection::Right),
        ),
        (TurnsTestPhase::Pause, "Pause 5 s", 50, None),
        (TurnsTestPhase::FinalBrakedRest, "Final braked rest", 100, None),
    ] {
        let readout = TurnsTestReadout::with_phase(phase);
        assert_eq!(readout.row(0).as_str(), row0);
        assert_eq!(readout.row(1).as_str(), format!("Progress  {progress}%"));
        assert_eq!(phase.progress_percent(), progress);
        assert_eq!(phase.direction(), direction);
    }

    assert_eq!(TurnsTestPhase::turn(1).step(), Some(1));
    assert_eq!(TurnsTestPhase::braked_rest(8).step(), Some(8));
    assert_eq!(TurnsTestPhase::Pause.step(), None);
    assert_eq!(TurnsTestPhase::Countdown.label(), "Countdown");
    assert_eq!(TurnsTestPhase::turn(1).label(), "Left 90 turn");
    assert_eq!(TurnsTestPhase::turn(5).label(), "Right 90 turn");
    assert_eq!(TurnsTestPhase::braked_rest(1).label(), "Left braked rest");
    assert_eq!(TurnsTestPhase::braked_rest(5).label(), "Right braked rest");
    assert_eq!(TurnsTestPhase::Pause.label(), "Pause");
    assert_eq!(TurnsTestPhase::FinalBrakedRest.label(), "Final braked rest");
}

/// Test that the report is explicitly unjudged and that no row carries a
/// pass/fail verdict.
#[test]
fn the_turns_report_is_robot_estimated_and_unjudged() {
    let rows = report_rows(&healthy_summary());
    assert_eq!(rows[0], "Robot-estimated; unjudged");
    for row in &rows {
        let lower = row.to_ascii_lowercase();
        assert!(!lower.contains("pass"), "verdict in {row:?}");
        assert!(!lower.contains("fail"), "verdict in {row:?}");
        assert!(!lower.contains(" ok"), "verdict in {row:?}");
    }
}

/// Test that every report row fits the panel width and row budget, that no two
/// rows overlap inside the status panel, and that the finished report renders
/// without a progress bar.
#[test]
fn the_turns_report_fits_the_panel_and_renders() {
    assert!(REPORT_ROWS <= 12, "the report must fit the panel's row budget");

    let area = readout_area();
    let panel = panel_rect();
    let summary = healthy_summary();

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
    let mut wide = TurnsTestSummary::empty();
    for index in 0..TURNS_PER_BLOCK as usize {
        wide = wide.with_left_step(index, step(90.0, 45.0, 179.9, -179.9, 999_900));
        wide = wide.with_right_step(index, step(90.0, -45.0, -179.9, 179.9, 999_900));
    }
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

    let view = StatusView::for_procedure(Procedure::Turns, "Turns test")
        .with_readout(Readout::TurnsTestSummary(summary))
        .with_progress(100)
        .finished();
    assert!(view.finished);
    assert_eq!(view.progress, None, "a finished report carries no progress bar");
    let mut ui = Ui::new();
    assert!(ui.show_status(view));
    render_ok(&ui);
}

/// Test that the live Turns Test readout draws above the progress bar and
/// renders while running.
#[test]
fn a_running_turns_readout_renders_above_the_progress_bar() {
    let area = progress_readout_area();
    let panel = panel_rect();
    assert!(area.top_left.y > panel.top_left.y);
    assert!(bottom_right(area).y < bottom_right(panel).y);
    for index in 0..LIVE_ROWS {
        let rect = progress_readout_row_rect(index, LIVE_ROWS);
        assert!(rect.top_left.y > panel.top_left.y);
        assert!(bottom_right(rect).y < bottom_right(panel).y);
    }

    let view = StatusView::for_procedure(Procedure::Turns, "Left 90 turn")
        .with_readout(Readout::TurnsTest(TurnsTestReadout::with_phase(TurnsTestPhase::turn(
            5,
        ))))
        .with_progress(62);
    let mut ui = Ui::new();
    assert!(ui.show_status(view));
    render_ok(&ui);
}

/// Test that the readout enum carries both new Turns Test variants and that
/// the Procedure identity still names the Test Mode parent.
#[test]
fn the_readout_enum_carries_the_turns_test_variants() {
    let live = Readout::TurnsTest(TurnsTestReadout::with_phase(TurnsTestPhase::turn(1)));
    let summary = Readout::TurnsTestSummary(healthy_summary());
    let view = StatusView::for_procedure(Procedure::Turns, "Left 90 turn");
    assert_eq!(view.title, "Turns Test");
    assert_eq!(view.parent, touch_ui::Screen::TestMode);
    assert_eq!(view.with_readout(live).readout(), Some(&live));
    assert_eq!(view.with_readout(summary).readout(), Some(&summary));
}
