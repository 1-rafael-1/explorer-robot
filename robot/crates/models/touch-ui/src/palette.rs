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

/// Raw RGB565 channel values for a palette colour.
#[derive(Debug, Clone, Copy)]
struct Rgb {
    /// Red channel (0..=31).
    r: u8,
    /// Green channel (0..=63).
    g: u8,
    /// Blue channel (0..=31).
    b: u8,
}

impl Rgb {
    /// Build a channel triple.
    const fn new(r: u8, g: u8, b: u8) -> Self {
        Self { r, g, b }
    }

    /// Whether every channel fits the RGB565 5-6-5 layout.
    const fn fits_rgb565(self) -> bool {
        self.r <= 31 && self.g <= 63 && self.b <= 31
    }

    /// Whether two colours have identical channels.
    const fn same(self, other: Self) -> bool {
        self.r == other.r && self.g == other.g && self.b == other.b
    }
}

/// One named palette colour and the slot it occupies.
#[derive(Debug, Clone, Copy)]
struct NamedColour {
    /// Palette slot index.
    slot: usize,
    /// Channel values for the slot.
    rgb: Rgb,
}

/// Assemble the sixteen palette slots from the named colours.
///
/// Named colours must occupy slots `0..named.len()` in declaration order, so
/// the first row is slot 0 ([`BG`]) and each following row takes the next slot.
/// Every other slot is a placeholder filled with index 0 ([`BG`]), the
/// background and unknown-colour fallback.
///
/// Because this function fills the placeholders from the declared slots, their
/// invariant holds by construction rather than by re-assertion; a declaration
/// that leaves a gap or reorders slots is rejected by the contiguity assertion.
/// This is the single place that validates slots and channels and fills
/// placeholders.
const fn palette_channels(named: &[NamedColour]) -> [Rgb; 16] {
    let mut channels = [Rgb::new(0, 0, 0); 16];
    let mut occupied = [false; 16];
    let mut i = 0;
    while i < named.len() {
        let slot = named[i].slot;
        assert!(
            slot == i,
            "named palette slots must be contiguous from 0 in declaration order"
        );
        assert!(slot < 16, "palette slot out of range");
        assert!(named[i].rgb.fits_rgb565(), "RGB565 channel out of range");
        channels[slot] = named[i].rgb;
        occupied[slot] = true;
        i += 1;
    }

    let bg = channels[0];
    let mut slot = 0;
    while slot < 16 {
        if !occupied[slot] {
            channels[slot] = bg;
        }
        slot += 1;
    }
    channels
}

/// Convert palette channels into RGB565 colours.
const fn palette_colours(channels: [Rgb; 16]) -> [Rgb565; 16] {
    let mut palette = [Rgb565::new(0, 0, 0); 16];
    let mut i = 0;
    while i < 16 {
        let color = channels[i];
        palette[i] = Rgb565::new(color.r, color.g, color.b);
        i += 1;
    }
    palette
}

/// Define the Palette from one list of named colours.
///
/// Each entry declares the colour constant, its index constant, the palette
/// slot it occupies, and its RGB565 channels. The named constants, their
/// indices, the palette table and the placeholder slots all derive from this
/// list.
macro_rules! define_palette {
    (
        $(
            $(#[$doc:meta])*
            $color:ident : $index:ident = $slot:literal => ($r:expr, $g:expr, $b:expr);
        )*
    ) => {
        $(
            #[doc = concat!("Index of [`", stringify!($color), "`] in [`PALETTE`].")]
            pub const $index: usize = $slot;

            $(#[$doc])*
            pub const $color: Rgb565 = PALETTE[$index];
        )*

        /// The named colours with their palette slots and channels.
        const NAMED_COLOURS: &[NamedColour] = &[
            $( NamedColour { slot: $index, rgb: Rgb { r: $r, g: $g, b: $b } } ),*
        ];

        /// The channels of every palette slot, with placeholders filled from
        /// index 0.
        const PALETTE_CHANNELS: [Rgb; 16] = palette_channels(NAMED_COLOURS);

        /// The sixteen-entry panel palette.
        ///
        /// Named colours occupy their declared slots; the remaining slots are
        /// placeholders reserved for future colours, initialised to index 0
        /// ([`BG`]), the background and unknown-colour fallback.
        ///
        /// The Display stores these as 4-bit palette indices, so the table is
        /// limited to 16 colours. See the module documentation for the 8-bit
        /// indexed and RGB565 fallbacks.
        pub const PALETTE: [Rgb565; 16] = palette_colours(PALETTE_CHANNELS);
    };
}

define_palette! {
    /// Screen background: a near-black blue-grey.
    BG: BG_INDEX = 0 => (2, 4, 6);

    /// Unpressed button fill: a dark slate that reads as a raised surface.
    BUTTON_BG: BUTTON_BG_INDEX = 1 => (8, 12, 16);

    /// Button outline: a subtle step up from [`BUTTON_BG`].
    BUTTON_BORDER: BUTTON_BORDER_INDEX = 2 => (18, 24, 30);

    /// Primary text (titles and labels): near-white.
    TEXT: TEXT_INDEX = 3 => (30, 60, 30);

    /// Muted chrome (the header divider and the scroll track): a mid grey,
    /// dimmer than [`TEXT`].
    MUTED: MUTED_INDEX = 4 => (14, 28, 14);

    /// Accent used for the pressed/selected state: a saturated teal.
    ACCENT: ACCENT_INDEX = 5 => (3, 40, 31);

    /// Radar range-ring and crosshair colour.
    RADAR_RING: RADAR_RING_INDEX = 6 => (31, 63, 31);

    /// Radar mark colour for a valid return.
    RADAR_RETURN: RADAR_RETURN_INDEX = 7 => (21, 63, 6);
}

// `Rgb565` has no const accessor to compare colours, so the assertions run on
// the declared `Rgb` channels, the exact values `PALETTE` is built from.
const _: () = {
    // Index 0 is the background and the unknown-colour fallback.
    assert!(BG_INDEX == 0);

    let named = NAMED_COLOURS;

    // Named indices and their declared colours are pairwise distinct. Slot
    // range, contiguous 0-based ordering, channel range and placeholder filling
    // are all enforced once by `palette_channels`.
    let mut i = 0;
    while i < named.len() {
        let mut j = i + 1;
        while j < named.len() {
            assert!(named[i].slot != named[j].slot, "named palette indices must be distinct");
            assert!(
                !named[i].rgb.same(named[j].rgb),
                "named palette colours must be distinct"
            );
            j += 1;
        }
        i += 1;
    }
};

/// Bold font used for the header title.
pub const TITLE_FONT: &MonoFont<'static> = &FONT_9X15_BOLD;

/// Regular font used for button labels.
pub const LABEL_FONT: &MonoFont<'static> = &FONT_9X15;

/// Small font used for the System Info rows, the status body text, and the
/// Room Scan caption.
pub const SMALL_FONT: &MonoFont<'static> = &FONT_6X10;

/// Large font used for the value-entry readout.
pub const READOUT_FONT: &MonoFont<'static> = &FONT_10X20;
