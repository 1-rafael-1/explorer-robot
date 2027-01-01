//! Host-side tests for the Arc Drive panel readout and Result Report.
//!
//! The model owns the sequence tags, marker placements, phase labels, pause
//! countdown, derived per-leg heading error, revs, cumulative yaw, status and
//! row formatting. These tests pin the out-and-back sequence and marker
//! geometry, the live phase and pause countdown rows, every leg and turn report
//! row, wrap-safe heading error and cumulative yaw, the `--` placeholders for
//! missing values, and that the report fits the panel's row and width budget and
//! renders.

use embedded_graphics::{
    Pixel, draw_target::DrawTarget, geometry::OriginDimensions, pixelcolor::Rgb565, prelude::*, primitives::Rectangle,
};
use touch_ui::{
    ArcDriveLegResult, ArcDriveMarker, ArcDrivePhase, ArcDriveReadout, ArcDriveStatus, ArcDriveStep, ArcDriveSummary,
    ArcDriveTravelDirection, ArcDriveTurnResult, ArcDriveTurnSide, Procedure, Readout, StatusView, Ui,
    arc_drive::{
        COUNTDOWN_MS, LEG_ARC_LENGTH_CM, LEG_COUNT, LIVE_ROWS, PAUSE_COUNT, PAUSE_MS, PAUSE_SECONDS, RADIUS_CM,
        REPORT_ROWS, SPEED, TURN_ANGLE_DEG,
    },
    geometry::{
        FB_H, FB_W, panel_rect, progress_readout_area, progress_readout_row_rect, readout_area, readout_row_rect,
    },
    palette::SMALL_FONT,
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

/// One completed arc leg as the firmware maps its completion telemetry into the
/// neutral model.
const fn leg(
    reference_yaw_deg: f32,
    final_yaw_deg: f32,
    achieved_left_revs: f32,
    achieved_right_revs: f32,
    status: ArcDriveStatus,
) -> ArcDriveLegResult {
    ArcDriveLegResult {
        reference_yaw_deg: Some(reference_yaw_deg),
        final_yaw_deg: Some(final_yaw_deg),
        achieved_left_revs: Some(achieved_left_revs),
        achieved_right_revs: Some(achieved_right_revs),
        status: Some(status),
    }
}

/// One completed in-place 180° turn as the firmware maps its rotation telemetry
/// into the neutral model.
const fn turn(
    start_yaw_deg: f32,
    final_yaw_deg: f32,
    angle_error_deg: f32,
    achieved_left_revs: f32,
    achieved_right_revs: f32,
    status: ArcDriveStatus,
) -> ArcDriveTurnResult {
    ArcDriveTurnResult {
        start_yaw_deg: Some(start_yaw_deg),
        final_yaw_deg: Some(final_yaw_deg),
        angle_error_deg: Some(angle_error_deg),
        achieved_left_revs: Some(achieved_left_revs),
        achieved_right_revs: Some(achieved_right_revs),
        status: Some(status),
    }
}

/// A healthy eight-leg plus turn run: every leg averages 5.8 revs, heading
/// errors are within ±0.3°, and the final cumulative yaw is near −180° after
/// the turn.
fn healthy_summary() -> ArcDriveSummary {
    ArcDriveSummary::empty()
        .with_leg(0, leg(10.0, 100.2, 5.2, 6.4, ArcDriveStatus::Success))
        .with_leg(1, leg(100.2, 190.0, 5.3, 6.3, ArcDriveStatus::Success))
        .with_leg(2, leg(190.0, 100.1, 5.4, 6.2, ArcDriveStatus::Success))
        .with_leg(3, leg(100.1, 10.4, 5.1, 6.5, ArcDriveStatus::Success))
        .with_turn(turn(10.4, -169.4, -0.2, -1.2, 1.2, ArcDriveStatus::Success))
        .with_leg(4, leg(-169.4, 100.4, 5.2, 6.4, ArcDriveStatus::Success))
        .with_leg(5, leg(100.4, 10.2, 5.3, 6.3, ArcDriveStatus::Success))
        .with_leg(6, leg(10.2, 100.3, 5.4, 6.2, ArcDriveStatus::Success))
        .with_leg(7, leg(100.3, 190.5, 5.1, 6.5, ArcDriveStatus::Success))
}

/// The formatted report rows for `summary`, in draw order.
fn report_rows(summary: &ArcDriveSummary) -> [String; REPORT_ROWS] {
    core::array::from_fn(|index| summary.row(index).as_str().to_owned())
}

/// Test the fixed sequence, the commanded yaw signs, the compact tags and the
/// marker placements encoded in the model.
#[test]
fn arc_drive_sequence_encodes_legs_turn_signs_and_marker_placements() {
    assert_eq!(LEG_COUNT, 8);
    assert_eq!(PAUSE_COUNT, 9);
    assert_eq!(RADIUS_CM, 70.0);
    assert_eq!(SPEED, 80);
    assert_eq!(TURN_ANGLE_DEG, 180.0);
    assert!((LEG_ARC_LENGTH_CM - 109.955_74).abs() < 1e-3);
    assert_eq!(COUNTDOWN_MS, 5_000);
    assert_eq!(PAUSE_MS, 10_000);
    assert_eq!(u64::from(PAUSE_SECONDS) * 1_000, PAUSE_MS);

    let expected_legs = [
        (1, "FL1", "Forward left", 90.0, ArcDriveMarker::East, 1, 11),
        (2, "FL2", "Forward left", 90.0, ArcDriveMarker::North, 2, 22),
        (3, "RL1", "Reverse left", -90.0, ArcDriveMarker::East, 3, 33),
        (4, "RL2", "Reverse left", -90.0, ArcDriveMarker::Start, 4, 44),
        (5, "FR1", "Forward right", -90.0, ArcDriveMarker::West, 6, 66),
        (6, "FR2", "Forward right", -90.0, ArcDriveMarker::North, 7, 77),
        (7, "RR1", "Reverse right", 90.0, ArcDriveMarker::West, 8, 88),
        (8, "RR2", "Reverse right", 90.0, ArcDriveMarker::Start, 9, 100),
    ];
    for (leg, tag, label, delta, marker, sequence, progress) in expected_legs {
        let step = ArcDriveStep::Leg { leg };
        assert_eq!(step.tag(), tag);
        assert_eq!(step.label(), label);
        assert_eq!(step.commanded_delta_deg(), Some(delta));
        assert_eq!(step.marker_after(), Some(marker));
        assert_eq!(step.sequence_index(), Some(sequence));
        assert_eq!(step.progress_percent(), progress);
    }

    let expected_motion = [
        (1, ArcDriveTravelDirection::Forward, ArcDriveTurnSide::Left),
        (2, ArcDriveTravelDirection::Forward, ArcDriveTurnSide::Left),
        (3, ArcDriveTravelDirection::Reverse, ArcDriveTurnSide::Left),
        (4, ArcDriveTravelDirection::Reverse, ArcDriveTurnSide::Left),
        (5, ArcDriveTravelDirection::Forward, ArcDriveTurnSide::Right),
        (6, ArcDriveTravelDirection::Forward, ArcDriveTurnSide::Right),
        (7, ArcDriveTravelDirection::Reverse, ArcDriveTurnSide::Right),
        (8, ArcDriveTravelDirection::Reverse, ArcDriveTurnSide::Right),
    ];
    for (leg, travel, side) in expected_motion {
        let step = ArcDriveStep::Leg { leg };
        assert_eq!(step.travel_direction(), Some(travel));
        assert_eq!(step.turn_side(), Some(side));
    }

    let turn = ArcDriveStep::Turn;
    assert_eq!(turn.tag(), "TRN");
    assert_eq!(turn.label(), "Turn 180");
    assert_eq!(turn.travel_direction(), None);
    assert_eq!(turn.turn_side(), None);
    assert_eq!(turn.commanded_delta_deg(), Some(180.0));
    assert_eq!(turn.marker_after(), Some(ArcDriveMarker::RightStart));
    assert_eq!(turn.sequence_index(), Some(5));
    assert_eq!(turn.progress_percent(), 55);

    let sequence = ArcDriveStep::SEQUENCE;
    assert_eq!(
        sequence,
        [
            ArcDriveStep::Leg { leg: 1 },
            ArcDriveStep::Leg { leg: 2 },
            ArcDriveStep::Leg { leg: 3 },
            ArcDriveStep::Leg { leg: 4 },
            ArcDriveStep::Turn,
            ArcDriveStep::Leg { leg: 5 },
            ArcDriveStep::Leg { leg: 6 },
            ArcDriveStep::Leg { leg: 7 },
            ArcDriveStep::Leg { leg: 8 },
        ]
    );
    for (index, step) in sequence.into_iter().enumerate() {
        assert_eq!(step.sequence_index(), Some(u8::try_from(index + 1).unwrap()));
    }
    assert_eq!(ArcDriveStep::Leg { leg: 0 }.travel_direction(), None);
    assert_eq!(ArcDriveStep::Leg { leg: 9 }.turn_side(), None);

    // Two east and two north pauses for the left block, two west and two north
    // for the right block, the shared north point, the right block's own start
    // after the turn and the start closure after each block's reverse legs.
    let mut markers = std::vec::Vec::new();
    for leg in 1..=4 {
        markers.push(ArcDriveStep::Leg { leg }.marker_after());
    }
    markers.push(turn.marker_after());
    for leg in 5..=8 {
        markers.push(ArcDriveStep::Leg { leg }.marker_after());
    }
    assert_eq!(
        markers,
        [
            Some(ArcDriveMarker::East),
            Some(ArcDriveMarker::North),
            Some(ArcDriveMarker::East),
            Some(ArcDriveMarker::Start),
            Some(ArcDriveMarker::RightStart),
            Some(ArcDriveMarker::West),
            Some(ArcDriveMarker::North),
            Some(ArcDriveMarker::West),
            Some(ArcDriveMarker::Start),
        ]
    );
    assert_eq!(
        markers
            .iter()
            .filter(|marker| **marker == Some(ArcDriveMarker::North))
            .count(),
        2,
        "north is the shared 180 degree point of both blocks"
    );
    assert_eq!(
        markers
            .iter()
            .filter(|marker| **marker == Some(ArcDriveMarker::RightStart))
            .count(),
        1
    );
}

/// Test that the live readout names every phase, shows progress while an action
/// runs and shows the pause countdown and marker during a pause.
#[test]
fn arc_drive_live_readout_names_phases_and_pause_countdown() {
    assert_eq!(LIVE_ROWS, 2);
    let waiting = ArcDriveReadout::waiting();
    assert_eq!(waiting.row(0).as_str(), "Phase  --");
    assert_eq!(waiting.row(1).as_str(), "Progress  --");

    for (phase, row0, row1) in [
        (ArcDrivePhase::Countdown, "Countdown", "Progress  0%"),
        (ArcDrivePhase::leg(1), "Leg 1/8  Forward left 90", "Progress  11%"),
        (ArcDrivePhase::leg(4), "Leg 4/8  Reverse left 90", "Progress  44%"),
        (ArcDrivePhase::turn(), "Turn 180 deg", "Progress  55%"),
        (ArcDrivePhase::leg(5), "Leg 5/8  Forward right 90", "Progress  66%"),
        (ArcDrivePhase::leg(8), "Leg 8/8  Reverse right 90", "Progress  100%"),
        (
            ArcDrivePhase::pause(ArcDriveStep::Leg { leg: 1 }, 10),
            "Pause at East marker",
            "Countdown  10 s",
        ),
        (
            ArcDrivePhase::pause(ArcDriveStep::Leg { leg: 2 }, 7),
            "Pause at North marker",
            "Countdown  7 s",
        ),
        (
            ArcDrivePhase::pause(ArcDriveStep::Leg { leg: 4 }, 1),
            "Pause at Start marker",
            "Countdown  1 s",
        ),
        (
            ArcDrivePhase::pause(ArcDriveStep::Turn, 5),
            "Pause at Right start marker",
            "Countdown  5 s",
        ),
        (
            ArcDrivePhase::pause(ArcDriveStep::Leg { leg: 5 }, 9),
            "Pause at West marker",
            "Countdown  9 s",
        ),
    ] {
        let readout = ArcDriveReadout::with_phase(phase);
        assert_eq!(readout.row(0).as_str(), row0);
        assert_eq!(readout.row(1).as_str(), row1);
        assert_eq!(readout.phase(), Some(phase));
    }

    assert_eq!(ArcDrivePhase::Countdown.label(), "Countdown");
    assert_eq!(ArcDrivePhase::leg(3).label(), "Leg 3/8 Rev left");
    assert_eq!(ArcDrivePhase::turn().label(), "Turn 180");
    assert_eq!(
        ArcDrivePhase::pause(ArcDriveStep::Leg { leg: 6 }, 8).label(),
        "Pause north"
    );
    assert_eq!(ArcDrivePhase::pause(ArcDriveStep::Turn, 8).label(), "Pause right start");
    assert_eq!(
        ArcDrivePhase::pause(ArcDriveStep::Leg { leg: 4 }, 8).marker(),
        Some(ArcDriveMarker::Start)
    );
    assert_eq!(
        ArcDrivePhase::pause(ArcDriveStep::Leg { leg: 4 }, 8).remaining_secs(),
        Some(8)
    );
    assert_eq!(ArcDrivePhase::leg(1).remaining_secs(), None);
    assert_eq!(ArcDrivePhase::leg(1).marker(), None);
}

/// Test that the finished report shows every leg's heading error, revs and
/// cumulative yaw, the 180° turn result and the overall status.
#[test]
fn arc_drive_report_rows_show_each_leg_turn_cumulative_yaw_and_status() {
    let summary = healthy_summary();
    let rows = report_rows(&summary);
    assert_eq!(
        rows,
        [
            "Robot-estimated; unjudged".to_owned(),
            "FL1 hdg +0.2 rev 5.8 yaw +90.2 Success".to_owned(),
            "FL2 hdg -0.2 rev 5.8 yaw +180.0 Success".to_owned(),
            "RL1 hdg +0.1 rev 5.8 yaw +90.1 Success".to_owned(),
            "RL2 hdg +0.3 rev 5.8 yaw +0.4 Success".to_owned(),
            "TRN hdg -0.2 rev 1.2 yaw -179.4 Success".to_owned(),
            "FR1 hdg -0.2 rev 5.8 yaw +90.4 Success".to_owned(),
            "FR2 hdg -0.2 rev 5.8 yaw +0.2 Success".to_owned(),
            "RR1 hdg +0.1 rev 5.8 yaw +90.3 Success".to_owned(),
            "RR2 hdg +0.2 rev 5.8 yaw -179.5 Success".to_owned(),
            "Status  Success".to_owned(),
        ]
    );

    assert!((summary.leg_heading_error_deg(0).unwrap_or(f32::NAN) - 0.2).abs() < 1e-4);
    assert!((summary.leg_heading_error_deg(3).unwrap_or(f32::NAN) - 0.3).abs() < 1e-4);
    assert!((summary.leg_revs(0).unwrap_or(f32::NAN) - 5.8).abs() < 1e-4);
    assert!((summary.turn_heading_error_deg().unwrap_or(f32::NAN) - -0.2).abs() < 1e-4);
    assert!((summary.turn_revs().unwrap_or(f32::NAN) - 1.2).abs() < 1e-4);
    assert!((summary.leg_cumulative_yaw_deg(0).unwrap_or(f32::NAN) - 90.2).abs() < 1e-4);
    assert!((summary.turn_cumulative_yaw_deg().unwrap_or(f32::NAN) - -179.4).abs() < 1e-4);
    let final_yaw = summary.final_cumulative_yaw_deg().unwrap_or(f32::NAN);
    assert!((final_yaw - -179.5).abs() < 1e-4, "final yaw was {final_yaw}");
    assert!(
        (final_yaw.abs() - 180.0).abs() < 1.0,
        "final cumulative yaw should be near 180 degrees after the turn: {final_yaw}"
    );
    assert_eq!(summary.overall_status(), Some(ArcDriveStatus::Success));
}

/// Test that an empty report and partial or non-finite telemetry keep the `--`
/// placeholder instead of a zero or an invented derived value.
#[test]
fn empty_and_partial_arc_drive_reports_show_placeholders() {
    let empty = report_rows(&ArcDriveSummary::empty());
    assert_eq!(empty[0], "Robot-estimated; unjudged");
    assert_eq!(empty[1], "FL1 hdg -- rev -- yaw -- --");
    assert_eq!(empty[2], "FL2 hdg -- rev -- yaw -- --");
    assert_eq!(empty[5], "TRN hdg -- rev -- yaw -- --");
    assert_eq!(empty[9], "RR2 hdg -- rev -- yaw -- --");
    assert_eq!(empty[10], "Status  --");
    for row in &empty[1..5] {
        assert!(row.contains("--"), "row is {row:?}");
        assert!(!row.contains('0'), "placeholder row shows a zero: {row:?}");
    }
    let summary = ArcDriveSummary::empty();
    assert_eq!(summary.leg_heading_error_deg(0), None);
    assert_eq!(summary.leg_revs(0), None);
    assert_eq!(summary.leg_cumulative_yaw_deg(0), None);
    assert_eq!(summary.turn_heading_error_deg(), None);
    assert_eq!(summary.turn_revs(), None);
    assert_eq!(summary.turn_cumulative_yaw_deg(), None);
    assert_eq!(summary.final_cumulative_yaw_deg(), None);
    assert_eq!(summary.overall_status(), None);
    assert_eq!(summary.leg(0), Some(ArcDriveLegResult::empty()));
    assert_eq!(summary.leg(8), None);

    // Only the first leg is present: its row is complete, every later row keeps
    // placeholders and no partial cumulative yaw is invented.
    let mut partial = ArcDriveSummary::empty().with_leg(0, leg(10.0, 100.2, 5.2, 6.4, ArcDriveStatus::Success));
    assert_eq!(report_rows(&partial)[1], "FL1 hdg +0.2 rev 5.8 yaw +90.2 Success");
    assert_eq!(report_rows(&partial)[2], "FL2 hdg -- rev -- yaw -- --");
    assert_eq!(report_rows(&partial)[10], "Status  --");
    assert_eq!(partial.turn_cumulative_yaw_deg(), None);
    assert_eq!(partial.overall_status(), None);

    // Non-finite values are unknown data, not numbers to print.
    partial = ArcDriveSummary::empty()
        .with_leg(
            0,
            ArcDriveLegResult {
                reference_yaw_deg: Some(f32::NAN),
                final_yaw_deg: Some(0.0),
                achieved_left_revs: Some(f32::INFINITY),
                achieved_right_revs: Some(0.0),
                status: None,
            },
        )
        .with_turn(ArcDriveTurnResult {
            start_yaw_deg: Some(f32::NEG_INFINITY),
            final_yaw_deg: Some(0.0),
            angle_error_deg: Some(f32::NAN),
            achieved_left_revs: Some(0.0),
            achieved_right_revs: Some(f32::NAN),
            status: None,
        });
    let rows = report_rows(&partial);
    assert_eq!(rows[1], "FL1 hdg -- rev -- yaw -- --");
    assert_eq!(rows[5], "TRN hdg -- rev -- yaw -- --");
}

/// Test that heading error and cumulative yaw wrap across the ±180° boundary
/// in both directions and that reverse arcs use their negative commanded delta.
#[test]
fn arc_drive_heading_errors_and_cumulative_yaw_wrap() {
    let summary = ArcDriveSummary::empty()
        .with_leg(0, leg(179.0, -90.8, 5.2, 6.4, ArcDriveStatus::Success))
        .with_leg(1, leg(-90.8, -0.8, 5.3, 6.3, ArcDriveStatus::Success))
        .with_leg(2, leg(-0.8, -91.0, 5.4, 6.2, ArcDriveStatus::Success))
        .with_leg(3, leg(-91.0, 178.7, 5.1, 6.5, ArcDriveStatus::Success));

    // Leg 1: +90.2 achieved against a +90 command crosses 180 and is +0.2 error.
    assert!((summary.leg_heading_error_deg(0).unwrap_or(f32::NAN) - 0.2).abs() < 1e-4);
    assert!((summary.leg_cumulative_yaw_deg(0).unwrap_or(f32::NAN) - 90.2).abs() < 1e-4);
    // Leg 2: +90.0 more wraps the cumulative yaw across +180 to -179.8.
    assert!((summary.leg_heading_error_deg(1).unwrap_or(f32::NAN) - 0.0).abs() < 1e-4);
    assert!((summary.leg_cumulative_yaw_deg(1).unwrap_or(f32::NAN) - -179.8).abs() < 1e-4);
    // Leg 3: reverse-left is commanded -90; achieved -90.2 gives -0.2 error.
    assert!((summary.leg_heading_error_deg(2).unwrap_or(f32::NAN) - -0.2).abs() < 1e-4);
    assert!((summary.leg_cumulative_yaw_deg(2).unwrap_or(f32::NAN) - 90.0).abs() < 1e-4);
    // Leg 4: wraps across -180 on the way to +178.7 (delta -90.3), error -0.3.
    assert!((summary.leg_heading_error_deg(3).unwrap_or(f32::NAN) - -0.3).abs() < 1e-4);
    assert!((summary.leg_cumulative_yaw_deg(3).unwrap_or(f32::NAN) - -0.3).abs() < 1e-4);

    // A turn after four zero-delta legs wraps its own +179.9° delta across the
    // cumulative boundary.
    let zero_delta = leg(-179.0, -179.0, 5.2, 6.4, ArcDriveStatus::Success);
    let wrapped = ArcDriveSummary::empty()
        .with_leg(0, zero_delta)
        .with_leg(1, zero_delta)
        .with_leg(2, zero_delta)
        .with_leg(3, zero_delta)
        .with_turn(turn(-179.0, 0.9, 0.1, -1.2, 1.2, ArcDriveStatus::Success));
    assert!((wrapped.turn_cumulative_yaw_deg().unwrap_or(f32::NAN) - 179.9).abs() < 1e-4);
}

/// Test that each leg and the turn carry their own status and that the overall
/// status combines them, with failure outranking cancellation.
#[test]
fn arc_drive_per_leg_and_overall_statuses_are_reported() {
    let cancelled = ArcDriveSummary::empty()
        .with_leg(0, leg(10.0, 100.0, 5.8, 5.8, ArcDriveStatus::Cancelled))
        .with_leg(1, leg(100.0, 190.0, 5.8, 5.8, ArcDriveStatus::Success))
        .with_leg(2, leg(190.0, 100.0, 5.8, 5.8, ArcDriveStatus::Success))
        .with_leg(3, leg(100.0, 10.0, 5.8, 5.8, ArcDriveStatus::Success))
        .with_turn(turn(10.0, -170.0, 0.0, -1.2, 1.2, ArcDriveStatus::Success))
        .with_leg(4, leg(-170.0, 100.0, 5.8, 5.8, ArcDriveStatus::Success))
        .with_leg(5, leg(100.0, 10.0, 5.8, 5.8, ArcDriveStatus::Success))
        .with_leg(6, leg(10.0, 100.0, 5.8, 5.8, ArcDriveStatus::Success))
        .with_leg(7, leg(100.0, 190.0, 5.8, 5.8, ArcDriveStatus::Success));
    assert_eq!(cancelled.overall_status(), Some(ArcDriveStatus::Cancelled));
    let rows = report_rows(&cancelled);
    assert!(rows[1].ends_with(" Cancelled"), "row is {:?}", rows[1]);
    assert_eq!(rows[10], "Status  Cancelled");

    let failed = cancelled.with_leg(7, leg(100.0, 190.0, 5.8, 5.8, ArcDriveStatus::Failed));
    assert_eq!(failed.overall_status(), Some(ArcDriveStatus::Failed));
    let rows = report_rows(&failed);
    assert!(rows[9].ends_with(" Failed"), "row is {:?}", rows[9]);
    assert_eq!(rows[10], "Status  Failed");

    assert_eq!(ArcDriveStatus::Success.label(), "Success");
    assert_eq!(ArcDriveStatus::Cancelled.label(), "Cancelled");
    assert_eq!(ArcDriveStatus::Failed.label(), "Failed");
}

/// Test that the report is explicitly unjudged and that no row carries a
/// pass/fail verdict.
#[test]
fn the_arc_drive_report_is_robot_estimated_and_unjudged() {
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
fn the_arc_drive_report_fits_the_panel_and_renders() {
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

    // Extreme but representable values still fit the width, including the
    // longest status label.
    let extreme = ArcDriveSummary::empty()
        .with_leg(0, leg(179.9, -179.9, 99.9, 99.9, ArcDriveStatus::Cancelled))
        .with_turn(turn(179.9, -179.9, 179.9, -99.9, 99.9, ArcDriveStatus::Cancelled))
        .with_leg(7, leg(179.9, -179.9, 99.9, 99.9, ArcDriveStatus::Cancelled));
    for index in 0..REPORT_ROWS {
        let row = extreme.row(index);
        let width = u32::try_from(row.as_str().len()).unwrap_or(u32::MAX) * SMALL_FONT.character_size.width;
        assert!(
            width <= area.size.width,
            "{} needs {width} px of {} px",
            row.as_str(),
            area.size.width
        );
    }

    let view = StatusView::for_procedure(Procedure::ArcDrive, "Arc drive")
        .with_readout(Readout::ArcDriveSummary(summary))
        .with_progress(100)
        .finished();
    assert!(view.finished);
    assert_eq!(view.progress, None, "a finished report carries no progress bar");
    let mut ui = Ui::new();
    assert!(ui.show_status(view));
    render_ok(&ui);
}

/// Test that the live Arc Drive readout draws above the progress bar and
/// renders while running.
#[test]
fn a_running_arc_drive_readout_renders_above_the_progress_bar() {
    let area = progress_readout_area();
    let panel = panel_rect();
    assert!(area.top_left.y > panel.top_left.y);
    assert!(bottom_right(area).y < bottom_right(panel).y);
    for index in 0..LIVE_ROWS {
        let rect = progress_readout_row_rect(index, LIVE_ROWS);
        assert!(rect.top_left.y > panel.top_left.y);
        assert!(bottom_right(rect).y < bottom_right(panel).y);
    }

    let view = StatusView::for_procedure(Procedure::ArcDrive, "Arc drive")
        .with_readout(Readout::ArcDrive(ArcDriveReadout::with_phase(ArcDrivePhase::pause(
            ArcDriveStep::Leg { leg: 2 },
            8,
        ))))
        .with_progress(22);
    let mut ui = Ui::new();
    assert!(ui.show_status(view));
    render_ok(&ui);
}

/// Test that the readout enum carries both Arc Drive variants and that the
/// Procedure identity, label and Test Mode parent are unchanged.
#[test]
fn the_readout_enum_carries_the_arc_drive_variants() {
    let live = Readout::ArcDrive(ArcDriveReadout::with_phase(ArcDrivePhase::leg(5)));
    let summary = Readout::ArcDriveSummary(healthy_summary());
    let view = StatusView::for_procedure(Procedure::ArcDrive, "Arc drive");
    assert_eq!(view.title, "Arc Drive");
    assert_eq!(view.parent, touch_ui::Screen::TestMode);
    assert_eq!(view.with_readout(live).readout(), Some(&live));
    assert_eq!(view.with_readout(summary).readout(), Some(&summary));
    assert_eq!(Procedure::ArcDrive.label(), "Arc Drive");
}
