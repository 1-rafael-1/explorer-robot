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
type Rgb = (u8, u8, u8);

/// Assemble the sixteen palette slots from the named colours.
///
/// Named colours fill their declared slots; every other slot repeats index 0
/// ([`BG`]), the background and unknown-colour fallback.
const fn palette_channels(named: &[(usize, Rgb)]) -> [Rgb; 16] {
    let mut channels = [(0, 0, 0); 16];
    let mut occupied = [false; 16];
    let mut i = 0;
    while i < named.len() {
        let slot = named[i].0;
        assert!(slot < 16, "palette slot out of range");
        channels[slot] = named[i].1;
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
        let (r, g, b) = channels[i];
        palette[i] = Rgb565::new(r, g, b);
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
        const NAMED_COLOURS: &[(usize, Rgb)] = &[
            $( ($index, ($r, $g, $b)) ),*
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
// `PALETTE_CHANNELS`, the exact table `PALETTE` is built from.
const _: () = {
    // Index 0 is the background and the unknown-colour fallback.
    assert!(BG_INDEX == 0);

    let named = NAMED_COLOURS;

    // Every named slot is in range and its channels fit RGB565, so distinct
    // channel triples are distinct colours.
    let mut i = 0;
    while i < named.len() {
        assert!(named[i].0 < PALETTE_CHANNELS.len(), "palette slot out of range");
        let (r, g, b) = named[i].1;
        assert!(r <= 31 && g <= 63 && b <= 31, "RGB565 channel out of range");
        i += 1;
    }

    // Named indices, and the colours at those indices in the shipped table,
    // are pairwise distinct.
    i = 0;
    while i < named.len() {
        let mut j = i + 1;
        while j < named.len() {
            assert!(named[i].0 != named[j].0, "named palette indices must be distinct");
            let a = PALETTE_CHANNELS[named[i].0];
            let b = PALETTE_CHANNELS[named[j].0];
            assert!(
                a.0 != b.0 || a.1 != b.1 || a.2 != b.2,
                "named palette colours must be distinct"
            );
            j += 1;
        }
        i += 1;
    }

    // Every unnamed slot is a placeholder set to BG (index 0).
    let bg = PALETTE_CHANNELS[BG_INDEX];
    let mut slot = 0;
    while slot < PALETTE_CHANNELS.len() {
        let mut is_named = false;
        let mut i = 0;
        while i < named.len() {
            if named[i].0 == slot {
                is_named = true;
            }
            i += 1;
        }
        if !is_named {
            let c = PALETTE_CHANNELS[slot];
            assert!(
                c.0 == bg.0 && c.1 == bg.1 && c.2 == bg.2,
                "placeholder palette slots must repeat BG"
            );
        }
        slot += 1;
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
