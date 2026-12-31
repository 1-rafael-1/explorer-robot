//! The panel palette and typography.
//!
//! Every colour and font lives here so the look can be restyled on glass
//! without touching layout or interaction code. Colours are built with the
//! panel's RGB subpixel order.
//!
//! The 4-bit indexed **Display** can show at most 16 colours at once: no
//! gradients, alpha, antialiasing, or arbitrary per-pixel colours. If the UI
//! later needs more than 16 colours, the fallback is an 8-bit indexed
//! framebuffer (256 colours, 76,800 B, saving 75 KiB) or an RGB565 framebuffer
//! (153,600 B); see ADR-0072.

use embedded_graphics::{
    mono_font::{
        MonoFont,
        ascii::{FONT_6X10, FONT_9X15, FONT_9X15_BOLD, FONT_10X20},
    },
    pixelcolor::Rgb565,
};

/// Index of [`BG`] in [`PALETTE`].
pub const BG_INDEX: usize = 0;

/// Index of [`BUTTON_BG`] in [`PALETTE`].
pub const BUTTON_BG_INDEX: usize = 1;

/// Index of [`BUTTON_BORDER`] in [`PALETTE`].
pub const BUTTON_BORDER_INDEX: usize = 2;

/// Index of [`TEXT`] in [`PALETTE`].
pub const TEXT_INDEX: usize = 3;

/// Index of [`MUTED`] in [`PALETTE`].
pub const MUTED_INDEX: usize = 4;

/// Index of [`ACCENT`] in [`PALETTE`].
pub const ACCENT_INDEX: usize = 5;

/// Index of [`RADAR_RING`] in [`PALETTE`].
pub const RADAR_RING_INDEX: usize = 6;

/// Index of [`RADAR_RETURN`] in [`PALETTE`].
pub const RADAR_RETURN_INDEX: usize = 7;

/// The RGB channels of the eight named colours, in palette order.
const NAMED_RGB: [(u8, u8, u8); 8] = [
    (2, 4, 6),
    (8, 12, 16),
    (18, 24, 30),
    (30, 60, 30),
    (14, 28, 14),
    (3, 40, 31),
    (31, 63, 31),
    (21, 63, 6),
];

/// Build a palette colour from its RGB channels.
const fn rgb((r, g, b): (u8, u8, u8)) -> Rgb565 {
    Rgb565::new(r, g, b)
}

/// Background colour stored at index 0 and repeated in the placeholder slots.
const BG_COLOR: Rgb565 = rgb(NAMED_RGB[BG_INDEX]);

/// The sixteen-entry panel palette.
///
/// Indices 0–7 hold the UI's named colours in the order above; indices 8–15
/// are placeholders reserved for future colours, initialised to [`BG`].
///
/// The Display stores these as 4-bit palette indices, so the table is limited
/// to 16 colours. See the module documentation for the 8-bit indexed and
/// RGB565 fallbacks.
pub const PALETTE: [Rgb565; 16] = [
    BG_COLOR,
    rgb(NAMED_RGB[BUTTON_BG_INDEX]),
    rgb(NAMED_RGB[BUTTON_BORDER_INDEX]),
    rgb(NAMED_RGB[TEXT_INDEX]),
    rgb(NAMED_RGB[MUTED_INDEX]),
    rgb(NAMED_RGB[ACCENT_INDEX]),
    rgb(NAMED_RGB[RADAR_RING_INDEX]),
    rgb(NAMED_RGB[RADAR_RETURN_INDEX]),
    BG_COLOR,
    BG_COLOR,
    BG_COLOR,
    BG_COLOR,
    BG_COLOR,
    BG_COLOR,
    BG_COLOR,
    BG_COLOR,
];

/// The indices of the eight named colours, in palette order.
const NAMED_INDICES: [usize; 8] = [
    BG_INDEX,
    BUTTON_BG_INDEX,
    BUTTON_BORDER_INDEX,
    TEXT_INDEX,
    MUTED_INDEX,
    ACCENT_INDEX,
    RADAR_RING_INDEX,
    RADAR_RETURN_INDEX,
];

const _: () = {
    let mut i = 0;
    while i < NAMED_INDICES.len() {
        assert!(NAMED_INDICES[i] < PALETTE.len());

        let mut j = i + 1;
        while j < NAMED_INDICES.len() {
            assert!(NAMED_INDICES[i] != NAMED_INDICES[j]);
            assert!(
                NAMED_RGB[i].0 != NAMED_RGB[j].0
                    || NAMED_RGB[i].1 != NAMED_RGB[j].1
                    || NAMED_RGB[i].2 != NAMED_RGB[j].2
            );
            j += 1;
        }

        i += 1;
    }
};

/// Screen background: a near-black blue-grey.
pub const BG: Rgb565 = PALETTE[BG_INDEX];

/// Unpressed button fill: a dark slate that reads as a raised surface.
pub const BUTTON_BG: Rgb565 = PALETTE[BUTTON_BG_INDEX];

/// Button outline: a subtle step up from [`BUTTON_BG`].
pub const BUTTON_BORDER: Rgb565 = PALETTE[BUTTON_BORDER_INDEX];

/// Primary text (titles and labels): near-white.
pub const TEXT: Rgb565 = PALETTE[TEXT_INDEX];

/// Muted chrome (the header divider and the scroll track): a mid grey, dimmer
/// than [`TEXT`].
pub const MUTED: Rgb565 = PALETTE[MUTED_INDEX];

/// Accent used for the pressed/selected state: a saturated teal.
pub const ACCENT: Rgb565 = PALETTE[ACCENT_INDEX];

/// Radar range-ring and crosshair colour.
pub const RADAR_RING: Rgb565 = PALETTE[RADAR_RING_INDEX];

/// Radar mark colour for a valid return.
pub const RADAR_RETURN: Rgb565 = PALETTE[RADAR_RETURN_INDEX];

/// Bold font used for the header title.
pub const TITLE_FONT: &MonoFont<'static> = &FONT_9X15_BOLD;

/// Regular font used for button labels.
pub const LABEL_FONT: &MonoFont<'static> = &FONT_9X15;

/// Small font used for the System Info rows, the status body text, and the
/// Room Scan caption.
pub const SMALL_FONT: &MonoFont<'static> = &FONT_6X10;

/// Large font used for the value-entry readout.
pub const READOUT_FONT: &MonoFont<'static> = &FONT_10X20;
