//! On-screen layout geometry, shared by hit-testing and rendering.
//!
//! Every rectangle a tap can land on is defined here once, so the hit test and
//! the drawing pass cannot disagree. Coordinates are framebuffer pixels in the
//! panel's landscape orientation.
//!
//! The layout is a port of the bench feeler: a tall titled header, a column of
//! wide buttons inset from the edges, a right-edge scroll indicator, and a
//! value screen with a readout, a slider, fine-adjust buttons, and a footer.

use embedded_graphics::{
    prelude::{Point, Size},
    primitives::Rectangle,
};

use crate::{basic_motor::SUMMARY_TABLE_ROWS, rangefinder::ROWS as RANGEFINDER_ROWS, screens::ValueFlow};

/// Framebuffer width in pixels (landscape after the orientation transform).
pub const FB_W: usize = 320;

/// Framebuffer height in pixels.
pub const FB_H: usize = 240;

/// Height of the title header at the top of the screen, in pixels.
///
/// Deliberately tall: it holds a comfortably sized Back/Cancel target below the
/// panel's bezel-adjacent top edge.
pub const HEADER_H: u32 = 48;

/// Height of one list button, in pixels.
pub const BUTTON_H: u32 = 38;

/// Vertical gap between adjacent buttons, in pixels (also the gap below the
/// header).
pub const BUTTON_GAP: u32 = 8;

/// Horizontal inset of the button column from the screen edges, in pixels.
///
/// Wide enough to leave a clear gutter for the 25 px scroll indicator.
pub const SIDE_MARGIN: u32 = 32;

/// Inner horizontal padding between a button's edge and its label, in pixels.
pub const BUTTON_PAD: u32 = 12;

/// Stroke width of a button's outline, in pixels.
pub const BUTTON_BORDER_W: u32 = 1;

/// Height of the header divider line, in pixels.
pub const DIVIDER_H: u32 = 1;

/// Width of the header Back (and Stop) button, in pixels.
pub const BACK_W: u32 = 84;

/// Vertical inset of the header action button from the header's top and bottom,
/// in pixels.
pub const BACK_MARGIN: u32 = 12;

/// Horizontal gap between the header action button and the centered title, in
/// pixels.
pub const HEADER_ACTION_GAP: u32 = 8;

/// Width of the fixed header status slot on the right, in pixels.
///
/// The slot always occupies the same rectangle, so a missing or changing link
/// phase and battery never move the title or the header action.
pub const HEADER_STATUS_W: u32 = 92;

/// Horizontal inset of the status panel from the screen edges, in pixels.
pub const PANEL_MARGIN: u32 = 24;

/// Height of the status panel's progress bar, in pixels.
pub const PROGRESS_H: u32 = 14;

/// Inset of the prompt's text lines and action row from the panel's side edges,
/// in pixels.
pub const PROMPT_INSET: u32 = 16;

/// Bottom inset of the prompt's action row from the panel's bottom edge, in
/// pixels.
pub const PROMPT_ACTION_MARGIN: u32 = 16;

/// Height of the prompt's instruction and status lines, in pixels.
pub const PROMPT_LINE_H: u32 = 24;

/// Vertical gap between the prompt's instruction and status lines, in pixels.
pub const PROMPT_LINE_GAP: u32 = 4;

/// Width of a prompt action button, in pixels.
pub const PROMPT_ACTION_W: u32 = 112;

/// Horizontal gap between the prompt's Done and Redo buttons, in pixels.
pub const PROMPT_ACTION_GAP: u32 = 16;

/// Inset of the status panel's progress bar from the panel's side and bottom
/// edges, in pixels.
pub const PROGRESS_INSET: u32 = 24;

/// Stroke width of the status panel's border, in pixels.
pub const PANEL_BORDER: u32 = 2;

/// Inset of the IMU Test Readout from the status panel's edges, in pixels.
pub const READOUT_INSET: u32 = 4;

/// Tallest row pitch the IMU Test Readout uses, in pixels.
///
/// A sparse readout grows its rows to fill the panel up to this pitch; a dense
/// one compresses below it so every row still fits.
pub const READOUT_MAX_PITCH: u32 = 26;

/// Width of the Basic Motor Test Readout's label column, in pixels.
///
/// The longest label is `Correction` (ten glyphs, 60 px), so 88 px holds it
/// with room to breathe and leaves 176 px of the panel's 264-pixel inner width
/// for the value column. That fits the widest live rows, including a corrected
/// `Last` row such as `Corr Fwd 100% L 65535 R 65535` (29 glyphs, 174 px).
pub const BASIC_MOTOR_LABEL_W: u32 = 88;

/// Width of the Basic Motor Test Result Report's label column, in pixels.
///
/// The rows name a table (`Counts`, `Corr`) or a Test Leg (`L fwd`), so eight
/// glyphs of the six-pixel font leave the rest of the 264-pixel inner width for
/// the value columns.
pub const BASIC_MOTOR_SUMMARY_LABEL_W: u32 = 48;

/// The number of rows the Basic Motor Test Result Report draws: the two tables,
/// the Floor/Spread line and the two footer lines (`Corr max` and `All-leg max`,
/// or the saved/not-saved status).
///
/// Both footer rows are reserved even when one is empty, so the Basic Motor Test
/// and a Motor Calibration place their tables identically.
pub const BASIC_MOTOR_SUMMARY_ROWS: usize = SUMMARY_TABLE_ROWS + 3;

/// Vertical gap between the Basic Motor Test Readout and the progress bar, in
/// pixels.
///
/// The readout band stops short of the bar's top edge so the two never touch.
pub const BASIC_MOTOR_BAR_GAP: u32 = 4;

/// Horizontal gap between the Rangefinder Test Readout's two sensor columns, in
/// pixels.
pub const RANGEFINDER_COLUMN_GAP: u32 = 8;

/// Height of the Rangefinder Test Readout footer, in pixels.
pub const RANGEFINDER_FOOTER_H: u32 = 20;

/// Vertical gap between the Rangefinder Test Readout's sensor columns and its
/// footer, in pixels.
pub const RANGEFINDER_FOOTER_GAP: u32 = 4;

/// Number of rows a System Info detail page budgets.
///
/// A page that would need more is split into another page, not made scrollable.
pub const INFO_PAGE_ROWS: usize = 12;

/// Height of one System Info detail-page row, in pixels.
///
/// Twelve rows at an eleven-pixel pitch fit the space below the header without
/// scrolling.
pub const INFO_PAGE_ROW_H: u32 = 11;

/// Width of a detail-page row's label column, in pixels.
///
/// The longest Firmware and Power labels (`Robot commit`, `Bridge commit`,
/// `Comp factor`, `Sample age`) fit in sixteen glyphs of the six-pixel font.
pub const INFO_PAGE_LABEL_W: u32 = 96;

/// Height of one compact Link info row, in pixels.
///
/// The five-row block and the result band must both fit the 240-pixel framebuffer, so this is
/// one pixel tighter than the four-row layout it replaces.
pub const LINK_INFO_ROW_H: u32 = 12;

/// Number of rows in the Link screen's compact info block.
pub const LINK_INFO_ROWS: usize = 5;

/// Width of the Link info block's left column, in pixels.
///
/// The left column carries the longer labels (`Bridge`, `Station`, `Status`),
/// so it is wider than the right one.
pub const LINK_INFO_LEFT_W: u32 = 156;

/// Vertical gap between the Link info block and the action buttons, and between
/// the buttons and the result band, in pixels.
pub const LINK_SECTION_GAP: u32 = 4;

/// Height of one Link action button, in pixels.
pub const LINK_ACTION_H: u32 = 24;

/// Vertical gap between adjacent Link action buttons, in pixels.
pub const LINK_ACTION_GAP: u32 = 3;

/// Number of Link action buttons.
pub const LINK_ACTION_COUNT: usize = 3;

/// Height of one line in the Link result band, in pixels.
pub const LINK_RESULT_LINE_H: u32 = 12;

/// Number of lines in the Link result band.
pub const LINK_RESULT_LINES: usize = 3;

/// Width of the scroll-indicator track, in pixels.
pub const SCROLL_W: u32 = 25;

/// Right-margin inset of the scroll indicator from the screen edge, in pixels.
pub const SCROLL_MARGIN: u32 = 4;

/// Minimum height of the scroll indicator's thumb, in pixels.
pub const SCROLL_MIN_THUMB_H: u32 = 20;

/// Width of the header Cancel button on value screens, in pixels.
pub const CANCEL_W: u32 = 96;

/// Height of the value-entry readout area, in pixels.
pub const READOUT_H: u32 = 56;

/// Horizontal inset of the slider from the screen edges, in pixels.
pub const SLIDER_MARGIN: u32 = 32;

/// Thickness of the slider track, in pixels.
pub const SLIDER_H: u32 = 10;

/// Vertical offset of the slider track from the top of the screen, in pixels.
pub const SLIDER_Y: u32 = 104;

/// Width of the slider thumb, in pixels.
pub const SLIDER_THUMB_W: u32 = 16;

/// Height of the slider thumb and its touch band, in pixels.
pub const SLIDER_THUMB_H: u32 = 28;

/// Width of a fine-adjust button, in pixels.
pub const NUDGE_W: u32 = 64;

/// Height of a fine-adjust button, in pixels.
pub const NUDGE_H: u32 = 44;

/// Vertical offset of the fine-adjust row from the top of the screen, in
/// pixels.
pub const NUDGE_Y: u32 = 132;

/// Height of the footer at the bottom of the value screen, in pixels.
pub const FOOTER_H: u32 = 36;

/// Vertical inset of the footer Save button from the footer's top and bottom,
/// in pixels.
pub const FOOTER_PAD: u32 = 6;

/// Width of the footer Save button, in pixels.
pub const SAVE_W: u32 = 96;

/// Height of the Room Scan screen's sensor-state caption band, in pixels.
///
/// The band sits along the screen's bottom edge, over the radar's lowest ring.
pub const CAPTION_H: u32 = 20;

/// Vertical offset of the first list item below the header, in pixels.
#[must_use]
pub const fn list_top() -> u32 {
    HEADER_H + BUTTON_GAP
}

/// Height of the list view below the header, in pixels.
#[must_use]
pub const fn list_view_height() -> u32 {
    FB_H as u32 - list_top()
}

/// Total height of a list of `count` buttons and the gaps between them, in
/// pixels.
#[must_use]
pub const fn list_content_height(count: usize) -> u32 {
    count as u32 * BUTTON_H + (count as u32).saturating_sub(1) * BUTTON_GAP
}

/// The largest scroll offset for a list of `count` items, or `0` when it fits.
#[must_use]
pub const fn max_scroll_for(count: usize) -> u32 {
    list_content_height(count).saturating_sub(list_view_height())
}

/// The on-screen rectangle of list item `index` at scroll offset `scroll`.
///
/// Every menu shares this geometry, and it is used by both rendering and
/// hit-testing so the two can never disagree.
#[must_use]
pub const fn menu_item_rect(index: usize, scroll: u32) -> Rectangle {
    let x = SIDE_MARGIN;
    let y = (list_top() + index as u32 * (BUTTON_H + BUTTON_GAP)).saturating_sub(scroll);
    let width = FB_W as u32 - 2 * SIDE_MARGIN;
    Rectangle::new(Point::new(x as i32, y as i32), Size::new(width, BUTTON_H))
}

/// The on-screen rectangle of a header action button of the given width, inset
/// from the header's top-left.
#[must_use]
pub const fn header_action_rect(width: u32) -> Rectangle {
    Rectangle::new(
        Point::new(SIDE_MARGIN as i32, BACK_MARGIN as i32),
        Size::new(width, HEADER_H - 2 * BACK_MARGIN),
    )
}

/// The on-screen rectangle of the header Back button.
#[must_use]
pub const fn back_button_rect() -> Rectangle {
    header_action_rect(BACK_W)
}

/// The on-screen rectangle of the header Cancel button on value screens.
#[must_use]
pub const fn cancel_button_rect() -> Rectangle {
    header_action_rect(CANCEL_W)
}

/// The on-screen rectangle of the fixed header status slot, on the right of the
/// header.
///
/// The slot is the same rectangle on every screen and for every value; it holds
/// the compact link phase and the battery on two small-font lines.
#[must_use]
pub const fn header_status_rect() -> Rectangle {
    Rectangle::new(
        Point::new(
            (FB_W as u32 - SCROLL_MARGIN - HEADER_STATUS_W) as i32,
            BACK_MARGIN as i32,
        ),
        Size::new(HEADER_STATUS_W, HEADER_H - 2 * BACK_MARGIN),
    )
}

/// The on-screen rectangle the header title is centered in.
///
/// It starts after the header action button (when there is one) and ends before
/// the fixed status slot, so the slot's content can never move the title.
#[must_use]
pub const fn header_title_rect(action_width: Option<u32>) -> Rectangle {
    let left = match action_width {
        Some(width) => SIDE_MARGIN + width + HEADER_ACTION_GAP,
        None => 0,
    };
    let right = header_status_rect().top_left.x as u32;
    Rectangle::new(
        Point::new(left as i32, 0),
        Size::new(right.saturating_sub(left), HEADER_H),
    )
}

/// The on-screen rectangle of the scroll-indicator track, in the right margin
/// beside the list.
#[must_use]
pub const fn scroll_track_rect() -> Rectangle {
    Rectangle::new(
        Point::new((FB_W as u32 - SCROLL_MARGIN - SCROLL_W) as i32, list_top() as i32),
        Size::new(SCROLL_W, list_view_height()),
    )
}

/// The on-screen rectangle of the status panel, inset from the screen edges and
/// below the header.
#[must_use]
pub const fn panel_rect() -> Rectangle {
    Rectangle::new(
        Point::new(PANEL_MARGIN as i32, HEADER_H as i32 + PANEL_MARGIN as i32),
        Size::new(
            FB_W as u32 - 2 * PANEL_MARGIN,
            FB_H as u32 - HEADER_H - 2 * PANEL_MARGIN,
        ),
    )
}

/// The on-screen rectangle of the status panel's progress bar, inset from the
/// panel's side and bottom edges.
#[must_use]
pub const fn progress_bar_rect() -> Rectangle {
    let panel = panel_rect();
    Rectangle::new(
        Point::new(
            panel.top_left.x + PROGRESS_INSET as i32,
            panel.top_left.y + panel.size.height as i32 - PROGRESS_INSET as i32 - PROGRESS_H as i32,
        ),
        Size::new(panel.size.width - 2 * PROGRESS_INSET, PROGRESS_H),
    )
}

/// The on-screen rectangle of the prompt's instruction line, near the top of
/// the status panel.
#[must_use]
pub const fn prompt_instruction_rect() -> Rectangle {
    let panel = panel_rect();
    Rectangle::new(
        Point::new(
            panel.top_left.x + PROMPT_INSET as i32,
            panel.top_left.y + PROMPT_INSET as i32,
        ),
        Size::new(panel.size.width - 2 * PROMPT_INSET, PROMPT_LINE_H),
    )
}

/// The on-screen rectangle of the prompt's dynamic status line, directly below
/// the instruction line.
#[must_use]
pub const fn prompt_status_rect() -> Rectangle {
    let instruction = prompt_instruction_rect();
    Rectangle::new(
        Point::new(
            instruction.top_left.x,
            instruction.top_left.y + PROMPT_LINE_H as i32 + PROMPT_LINE_GAP as i32,
        ),
        instruction.size,
    )
}

/// The on-screen rectangle of the prompt's optional progress bar, between the
/// status line and the action row.
#[must_use]
pub const fn prompt_progress_rect() -> Rectangle {
    let status = prompt_status_rect();
    Rectangle::new(
        Point::new(
            status.top_left.x,
            status.top_left.y + PROMPT_LINE_H as i32 + PROMPT_LINE_GAP as i32,
        ),
        Size::new(status.size.width, PROGRESS_H),
    )
}

/// The on-screen rectangle of prompt action button `index` (the primary slot is
/// 0, the secondary slot is 1), centered as a pair in a row above the panel's
/// bottom edge.
///
/// Done and Redo occupy slots 0 and 1 on a DMP Compass Calibration prompt;
/// Capture/Save (never together) occupy slot 0 and Redo slot 1 on an Attitude
/// Zero prompt. The row never moves with progress, so the actions stay where the
/// operator learned them.
#[must_use]
pub const fn prompt_action_rect(index: usize) -> Rectangle {
    let panel = panel_rect();
    let row_width = 2 * PROMPT_ACTION_W + PROMPT_ACTION_GAP;
    let left = panel.top_left.x + (panel.size.width as i32 - row_width as i32) / 2;
    let y = panel.top_left.y + panel.size.height as i32 - PROMPT_ACTION_MARGIN as i32 - BUTTON_H as i32;
    Rectangle::new(
        Point::new(left + index as i32 * (PROMPT_ACTION_W + PROMPT_ACTION_GAP) as i32, y),
        Size::new(PROMPT_ACTION_W, BUTTON_H),
    )
}

/// The on-screen rectangle of the prompt's Done button (also the primary slot
/// for Capture and Save).
#[must_use]
pub const fn prompt_done_rect() -> Rectangle {
    prompt_action_rect(0)
}

/// The on-screen rectangle of the prompt's Redo button.
#[must_use]
pub const fn prompt_redo_rect() -> Rectangle {
    prompt_action_rect(1)
}

/// The on-screen rectangle of the IMU Test Readout, the status panel inset on
/// every side.
#[must_use]
pub const fn readout_area() -> Rectangle {
    let panel = panel_rect();
    Rectangle::new(
        Point::new(
            panel.top_left.x + READOUT_INSET as i32,
            panel.top_left.y + READOUT_INSET as i32,
        ),
        Size::new(
            panel.size.width - 2 * READOUT_INSET,
            panel.size.height - 2 * READOUT_INSET,
        ),
    )
}

/// The row pitch the IMU Test Readout uses for `rows` rows, in pixels.
///
/// The pitch grows to fill [`readout_area`] and is capped at
/// [`READOUT_MAX_PITCH`], so a short readout is evenly spaced instead of
/// crowded. Zero rows use a zero pitch.
#[must_use]
pub const fn readout_row_pitch(rows: usize) -> u32 {
    row_pitch_in(readout_area(), rows)
}

/// The on-screen rectangle of readout row `index` of `rows`.
///
/// Each row is one pitch tall and the whole block is vertically centred in
/// [`readout_area`], so a short block sits in the middle of the panel and
/// twelve rows fill it without touching the border.
#[must_use]
pub const fn readout_row_rect(index: usize, rows: usize) -> Rectangle {
    row_rect_in(readout_area(), index, rows)
}

/// The row pitch for `rows` rows inside `area`, capped at
/// [`READOUT_MAX_PITCH`].
const fn row_pitch_in(area: Rectangle, rows: usize) -> u32 {
    if rows == 0 {
        return 0;
    }
    let fill = area.size.height / rows as u32;
    if fill < READOUT_MAX_PITCH {
        fill
    } else {
        READOUT_MAX_PITCH
    }
}

/// The rectangle of row `index` of `rows` inside `area`, centred as a block.
const fn row_rect_in(area: Rectangle, index: usize, rows: usize) -> Rectangle {
    let pitch = row_pitch_in(area, rows);
    let block = (rows as u32).saturating_mul(pitch);
    let offset = area.size.height.saturating_sub(block) / 2;
    Rectangle::new(
        Point::new(
            area.top_left.x,
            area.top_left.y + (offset as i32) + (index as u32).saturating_mul(pitch) as i32,
        ),
        Size::new(area.size.width, pitch),
    )
}

/// The on-screen rectangle of a labelled readout drawn above a progress bar:
/// the panel inset like the other readouts, ending above the bar.
///
/// The IMU and Rangefinder readouts fill [`readout_area`]. A readout that shares
/// the panel with a progress bar stops [`BASIC_MOTOR_BAR_GAP`] short of the bar's
/// top edge so the two never overlap.
#[must_use]
pub const fn progress_readout_area() -> Rectangle {
    let area = readout_area();
    let bar = progress_bar_rect();
    let available = bar.top_left.y - area.top_left.y;
    let height = if available > 0 { available as u32 } else { 0 };
    Rectangle::new(
        area.top_left,
        Size::new(area.size.width, height.saturating_sub(BASIC_MOTOR_BAR_GAP)),
    )
}

/// The on-screen rectangle of row `index` among `rows` in
/// [`progress_readout_area`].
#[must_use]
pub const fn progress_readout_row_rect(index: usize, rows: usize) -> Rectangle {
    row_rect_in(progress_readout_area(), index, rows)
}

/// The on-screen rectangle of the Basic Motor Test Readout: the panel inset like
/// the other readouts, ending above the progress bar.
///
/// The IMU and Rangefinder readouts fill [`readout_area`]. The Basic Motor Test
/// keeps its cycle bar below the readout, so its band stops
/// [`BASIC_MOTOR_BAR_GAP`] short of the bar's top edge and never overlaps it.
#[must_use]
pub const fn basic_motor_readout_area() -> Rectangle {
    progress_readout_area()
}

/// The on-screen rectangle of Basic Motor Test Readout row `index` among
/// `rows`.
///
/// The rows share [`basic_motor_readout_area`] at up to [`READOUT_MAX_PITCH`]
/// and the block is centred in the band, so a short block reads like the other
/// readouts and the rows still fit above the bar.
#[must_use]
pub const fn basic_motor_row_rect(index: usize, rows: usize) -> Rectangle {
    row_rect_in(basic_motor_readout_area(), index, rows)
}

/// The on-screen rectangle of the label cell in Basic Motor Test Readout row
/// `index` among `rows`.
#[must_use]
pub const fn basic_motor_label_rect(index: usize, rows: usize) -> Rectangle {
    let row = basic_motor_row_rect(index, rows);
    Rectangle::new(row.top_left, Size::new(BASIC_MOTOR_LABEL_W, row.size.height))
}

/// The on-screen rectangle of the value cell in Basic Motor Test Readout row
/// `index` among `rows`, starting after the label column.
#[must_use]
pub const fn basic_motor_value_rect(index: usize, rows: usize) -> Rectangle {
    let row = basic_motor_row_rect(index, rows);
    Rectangle::new(
        Point::new(row.top_left.x + BASIC_MOTOR_LABEL_W as i32, row.top_left.y),
        Size::new(row.size.width - BASIC_MOTOR_LABEL_W, row.size.height),
    )
}

/// The on-screen rectangle of the Basic Motor Test Result Report: the full
/// readout area, with no progress bar reserved.
///
/// The Result Report is a finished view, so the bar it shared the panel with
/// while running is gone and both tables may use the whole band.
#[must_use]
pub const fn basic_motor_summary_area() -> Rectangle {
    readout_area()
}

/// The on-screen rectangle of Result Report row `index`.
///
/// The thirteen rows share [`basic_motor_summary_area`] at an even pitch, and the
/// block is centred, so every row fits between the panel's top and bottom edges
/// and no two rows overlap. The 136-pixel band compresses the pitch to ten
/// pixels, matching the ten-pixel glyph.
#[must_use]
pub const fn basic_motor_summary_row_rect(index: usize) -> Rectangle {
    row_rect_in(basic_motor_summary_area(), index, BASIC_MOTOR_SUMMARY_ROWS)
}

/// The on-screen rectangle of the label cell in Result Report row `index`.
#[must_use]
pub const fn basic_motor_summary_label_rect(index: usize) -> Rectangle {
    let row = basic_motor_summary_row_rect(index);
    Rectangle::new(row.top_left, Size::new(BASIC_MOTOR_SUMMARY_LABEL_W, row.size.height))
}

/// The on-screen rectangle of value cell `column` of `columns` in Result Report
/// row `index`, starting after the label column.
///
/// The cells split the row's remaining width evenly, so the counts table's five
/// columns and the corrections table's four never overlap, and the widest value
/// still fits its own column.
#[must_use]
pub const fn basic_motor_summary_cell_rect(column: usize, columns: usize, index: usize) -> Rectangle {
    let row = basic_motor_summary_row_rect(index);
    let width = if columns == 0 {
        0
    } else {
        (row.size.width - BASIC_MOTOR_SUMMARY_LABEL_W) / columns as u32
    };
    Rectangle::new(
        Point::new(
            row.top_left.x + BASIC_MOTOR_SUMMARY_LABEL_W as i32 + (column as u32 * width) as i32,
            row.top_left.y,
        ),
        Size::new(width, row.size.height),
    )
}

/// The number of rows in a Rangefinder Test Readout column: its header above
/// the seven data rows.
const RANGEFINDER_TOTAL_ROWS: usize = RANGEFINDER_ROWS + 1;

/// The on-screen rectangle of the Rangefinder Test Readout header for sensor
/// column `column` (0 is front, 1 is rear).
///
/// The header sits above the seven data rows, and the header plus data rows
/// share the height left above [`rangefinder_footer_rect`] at an even pitch.
#[must_use]
pub const fn rangefinder_header_rect(column: usize) -> Rectangle {
    rangefinder_row_rect(column, 0)
}

/// The on-screen rectangle of Rangefinder Test Readout sensor column `column`
/// (0 is front, 1 is rear) at data row `row`.
///
/// The two columns split [`readout_area`] either side of
/// [`RANGEFINDER_COLUMN_GAP`], and each column's header and seven data rows
/// share the height left above [`rangefinder_footer_rect`].
#[must_use]
pub const fn rangefinder_column_rect(column: usize, row: usize) -> Rectangle {
    rangefinder_row_rect(column, row + 1)
}

/// The rectangle of Rangefinder Test Readout row `row` (0 is the header) in
/// sensor column `column`.
const fn rangefinder_row_rect(column: usize, row: usize) -> Rectangle {
    let area = readout_area();
    let width = (area.size.width - RANGEFINDER_COLUMN_GAP) / 2;
    let rows_height = area.size.height - RANGEFINDER_FOOTER_H - RANGEFINDER_FOOTER_GAP;
    let pitch = rows_height / RANGEFINDER_TOTAL_ROWS as u32;
    Rectangle::new(
        Point::new(
            area.top_left.x + (column as u32 * (width + RANGEFINDER_COLUMN_GAP)) as i32,
            area.top_left.y + (row as u32 * pitch) as i32,
        ),
        Size::new(width, pitch),
    )
}

/// The on-screen rectangle of the Rangefinder Test Readout footer, along the
/// bottom of [`readout_area`].
#[must_use]
pub const fn rangefinder_footer_rect() -> Rectangle {
    let area = readout_area();
    Rectangle::new(
        Point::new(
            area.top_left.x,
            area.top_left.y + area.size.height as i32 - RANGEFINDER_FOOTER_H as i32,
        ),
        Size::new(area.size.width, RANGEFINDER_FOOTER_H),
    )
}

/// The on-screen rectangle of the value-entry readout area.
#[must_use]
pub const fn readout_rect() -> Rectangle {
    Rectangle::new(
        Point::new(SIDE_MARGIN as i32, HEADER_H as i32),
        Size::new(FB_W as u32 - 2 * SIDE_MARGIN, READOUT_H),
    )
}

/// The on-screen rectangle of the slider track.
#[must_use]
pub const fn slider_track_rect() -> Rectangle {
    Rectangle::new(
        Point::new(SLIDER_MARGIN as i32, SLIDER_Y as i32),
        Size::new(FB_W as u32 - 2 * SLIDER_MARGIN, SLIDER_H),
    )
}

/// The on-screen rectangle of the slider's touch band: the track height widened
/// to the thumb height so the slider is comfortable to grab.
#[must_use]
pub const fn slider_touch_rect() -> Rectangle {
    let y = SLIDER_Y + SLIDER_H / 2 - SLIDER_THUMB_H / 2;
    Rectangle::new(
        Point::new(SLIDER_MARGIN as i32, y as i32),
        Size::new(FB_W as u32 - 2 * SLIDER_MARGIN, SLIDER_THUMB_H),
    )
}

/// The on-screen rectangle of the fine-adjust decrement button.
#[must_use]
pub const fn nudge_minus_rect() -> Rectangle {
    Rectangle::new(
        Point::new(SIDE_MARGIN as i32, NUDGE_Y as i32),
        Size::new(NUDGE_W, NUDGE_H),
    )
}

/// The on-screen rectangle of the fine-adjust increment button.
#[must_use]
pub const fn nudge_plus_rect() -> Rectangle {
    Rectangle::new(
        Point::new((FB_W as u32 - SIDE_MARGIN - NUDGE_W) as i32, NUDGE_Y as i32),
        Size::new(NUDGE_W, NUDGE_H),
    )
}

/// The on-screen rectangle of the value screen's footer band.
#[must_use]
pub const fn footer_rect() -> Rectangle {
    Rectangle::new(
        Point::new(0, (FB_H as u32 - FOOTER_H) as i32),
        Size::new(FB_W as u32, FOOTER_H),
    )
}

/// The on-screen rectangle of the footer Save button, centered in the footer.
#[must_use]
pub const fn save_button_rect() -> Rectangle {
    Rectangle::new(
        Point::new(
            ((FB_W as u32 - SAVE_W) / 2) as i32,
            (FB_H as u32 - FOOTER_H + FOOTER_PAD) as i32,
        ),
        Size::new(SAVE_W, FOOTER_H - 2 * FOOTER_PAD),
    )
}

/// The on-screen rectangle of the Room Scan screen's sensor-state caption.
///
/// A full-width band along the bottom edge: the radar's outer ring reaches the
/// screen edge, so the caption carries its own background to stay legible.
#[must_use]
pub const fn room_scan_caption_rect() -> Rectangle {
    Rectangle::new(
        Point::new(0, (FB_H as u32 - CAPTION_H) as i32),
        Size::new(FB_W as u32, CAPTION_H),
    )
}

/// Vertical offset of the Link screen's compact info block.
#[must_use]
pub const fn link_info_top() -> u32 {
    list_top()
}

/// The on-screen rectangle of Link info row `index`.
#[must_use]
pub const fn link_info_row_rect(index: usize) -> Rectangle {
    Rectangle::new(
        Point::new(
            SIDE_MARGIN as i32,
            (link_info_top() + index as u32 * LINK_INFO_ROW_H) as i32,
        ),
        Size::new(FB_W as u32 - 2 * SIDE_MARGIN, LINK_INFO_ROW_H),
    )
}

/// The on-screen rectangle of one cell in Link info row `row`.
///
/// Column `0` is the left cell and every other column is the right cell.
#[must_use]
pub const fn link_info_cell_rect(row: usize, column: usize) -> Rectangle {
    let row_rect = link_info_row_rect(row);
    if column == 0 {
        Rectangle::new(row_rect.top_left, Size::new(LINK_INFO_LEFT_W, row_rect.size.height))
    } else {
        Rectangle::new(
            Point::new(row_rect.top_left.x + LINK_INFO_LEFT_W as i32, row_rect.top_left.y),
            Size::new(row_rect.size.width - LINK_INFO_LEFT_W, row_rect.size.height),
        )
    }
}

/// Vertical offset of the Link screen's action buttons.
#[must_use]
pub const fn link_actions_top() -> u32 {
    link_info_top() + LINK_INFO_ROWS as u32 * LINK_INFO_ROW_H + LINK_SECTION_GAP
}

/// The on-screen rectangle of Link action button `index`.
#[must_use]
pub const fn link_action_rect(index: usize) -> Rectangle {
    Rectangle::new(
        Point::new(
            SIDE_MARGIN as i32,
            (link_actions_top() + index as u32 * (LINK_ACTION_H + LINK_ACTION_GAP)) as i32,
        ),
        Size::new(FB_W as u32 - 2 * SIDE_MARGIN, LINK_ACTION_H),
    )
}

/// Vertical offset of the Link screen's result band.
#[must_use]
pub const fn link_result_top() -> u32 {
    link_actions_top()
        + LINK_ACTION_COUNT as u32 * LINK_ACTION_H
        + (LINK_ACTION_COUNT as u32 - 1) * LINK_ACTION_GAP
        + LINK_SECTION_GAP
}

/// The on-screen rectangle of the Link screen's result band.
#[must_use]
pub const fn link_result_rect() -> Rectangle {
    Rectangle::new(
        Point::new(SIDE_MARGIN as i32, link_result_top() as i32),
        Size::new(
            FB_W as u32 - 2 * SIDE_MARGIN,
            LINK_RESULT_LINES as u32 * LINK_RESULT_LINE_H,
        ),
    )
}

/// The on-screen rectangle of result-band line `index`.
#[must_use]
pub const fn link_result_line_rect(index: usize) -> Rectangle {
    Rectangle::new(
        Point::new(
            SIDE_MARGIN as i32,
            (link_result_top() + index as u32 * LINK_RESULT_LINE_H) as i32,
        ),
        Size::new(FB_W as u32 - 2 * SIDE_MARGIN, LINK_RESULT_LINE_H),
    )
}

/// The on-screen rectangle of the System Info detail-page area: the full height
/// below the header, inset from the side edges.
#[must_use]
pub const fn info_page_area() -> Rectangle {
    Rectangle::new(
        Point::new(SIDE_MARGIN as i32, list_top() as i32),
        Size::new(FB_W as u32 - 2 * SIDE_MARGIN, FB_H as u32 - list_top()),
    )
}

/// The on-screen rectangle of System Info detail-page row `index`.
///
/// The twelve rows share [`info_page_area`] at the fixed [`INFO_PAGE_ROW_H`]
/// pitch and the block is centred, so every row fits inside the 240-pixel
/// framebuffer and no two rows overlap.
#[must_use]
pub const fn info_page_row_rect(index: usize) -> Rectangle {
    let area = info_page_area();
    let block = INFO_PAGE_ROWS as u32 * INFO_PAGE_ROW_H;
    let offset = area.size.height.saturating_sub(block) / 2;
    Rectangle::new(
        Point::new(
            area.top_left.x,
            area.top_left.y + offset as i32 + (index as u32).saturating_mul(INFO_PAGE_ROW_H) as i32,
        ),
        Size::new(area.size.width, INFO_PAGE_ROW_H),
    )
}

/// The on-screen rectangle of the label cell in detail-page row `index`.
#[must_use]
pub const fn info_page_label_rect(index: usize) -> Rectangle {
    let row = info_page_row_rect(index);
    Rectangle::new(row.top_left, Size::new(INFO_PAGE_LABEL_W, row.size.height))
}

/// The on-screen rectangle of the value cell in detail-page row `index`,
/// starting after the label column.
#[must_use]
pub const fn info_page_value_rect(index: usize) -> Rectangle {
    let row = info_page_row_rect(index);
    Rectangle::new(
        Point::new(row.top_left.x + INFO_PAGE_LABEL_W as i32, row.top_left.y),
        Size::new(row.size.width - INFO_PAGE_LABEL_W, row.size.height),
    )
}

/// The on-screen rectangle of the slider thumb for `value`.
#[must_use]
pub fn slider_thumb_rect(flow: ValueFlow, value: i32) -> Rectangle {
    let left = SLIDER_MARGIN as i32;
    let travel = FB_W as i32 - 2 * SLIDER_MARGIN as i32 - SLIDER_THUMB_W as i32;
    let span = flow.max() - flow.min();
    let ratio = (value - flow.min()).clamp(0, span);
    let x = left + (i64::from(travel) * i64::from(ratio) / i64::from(span)) as i32;
    let y = SLIDER_Y as i32 + SLIDER_H as i32 / 2 - SLIDER_THUMB_H as i32 / 2;
    Rectangle::new(Point::new(x, y), Size::new(SLIDER_THUMB_W, SLIDER_THUMB_H))
}

/// The value nearest to pointer `x` on the slider, snapped to `flow`'s step and
/// clamped to its range.
#[must_use]
pub fn slider_value(flow: ValueFlow, x: i32) -> i32 {
    let left = SLIDER_MARGIN as i32;
    let width = FB_W as i32 - 2 * SLIDER_MARGIN as i32;
    let span = i64::from(flow.max()) - i64::from(flow.min());
    let offset = i64::from((x - left).clamp(0, width));
    let raw = i64::from(flow.min()) + offset * span / i64::from(width);
    let increment = i64::from(flow.step());
    let count = (raw - i64::from(flow.min()) + increment / 2) / increment;
    let snapped = i64::from(flow.min()) + count * increment;
    let clamped = snapped.clamp(i64::from(flow.min()), i64::from(flow.max()));
    i32::try_from(clamped).unwrap_or_else(|_| flow.min())
}
