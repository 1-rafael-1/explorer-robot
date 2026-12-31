//! Pure expansion of packed 4-bit palette indices to ST7789 wire bytes.
//!
//! The module is synchronous and free of SPI or GPIO so the nibble order,
//! palette lookup, big-endian RGB565 encoding and chunk arithmetic can be
//! tested directly. [`expand_next_chunk`] is the only seam; the indexed
//! driver's `flush` streams its result.

use embedded_graphics::pixelcolor::{IntoStorage, Rgb565};

/// Expand the next chunk of packed palette indices into big-endian RGB565.
///
/// Reads up to `out.len() / 4` packed bytes from `framebuffer` starting at
/// `*offset` and advances `*offset` past the consumed bytes. Each packed byte
/// yields two pixels: the high nibble first (the even/left pixel), then the low
/// nibble. Each pixel is written as two big-endian RGB565 bytes, so one packed
/// byte writes four wire bytes.
///
/// Returns the filled prefix of `out`; it is empty once `*offset` reaches the
/// end of `framebuffer`. Any bytes past the returned prefix are left untouched.
///
/// # Panics
///
/// Panics if `out` holds fewer than four bytes or its length is not a
/// multiple of four.
pub fn expand_next_chunk<'out>(
    palette: &[Rgb565; 16],
    framebuffer: &[u8],
    offset: &mut usize,
    out: &'out mut [u8],
) -> &'out [u8] {
    assert!(
        out.len() >= 4 && out.len().is_multiple_of(4),
        "chunk must be at least 4 bytes and a multiple of 4"
    );
    let packed_count = (out.len() / 4).min(framebuffer.len() - *offset);
    let wire_len = packed_count * 4;
    for (slot, &packed) in framebuffer[*offset..*offset + packed_count].iter().enumerate() {
        let high = palette[usize::from(packed >> 4)];
        let low = palette[usize::from(packed & 0x0F)];
        let base = slot * 4;
        out[base..base + 2].copy_from_slice(&high.into_storage().to_be_bytes());
        out[base + 2..base + 4].copy_from_slice(&low.into_storage().to_be_bytes());
    }
    *offset += packed_count;
    &out[..wire_len]
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Test palette with distinct big-endian wire bytes for every index.
    const PALETTE: [Rgb565; 16] = [
        Rgb565::new(0, 0, 0),    // 0x0000 -> 00 00
        Rgb565::new(31, 0, 0),   // 0xF800 -> F8 00
        Rgb565::new(0, 63, 0),   // 0x07E0 -> 07 E0
        Rgb565::new(0, 0, 31),   // 0x001F -> 00 1F
        Rgb565::new(31, 63, 31), // 0xFFFF -> FF FF
        Rgb565::new(1, 2, 3),    // 0x0843 -> 08 43
        Rgb565::new(16, 32, 16), // 0x8410 -> 84 10
        Rgb565::new(31, 32, 0),  // 0xFC00 -> FC 00
        Rgb565::new(15, 63, 15), // 0x7FEF -> 7F EF
        Rgb565::new(10, 21, 11), // 0x52AB -> 52 AB
        Rgb565::new(31, 63, 0),  // 0xFFE0 -> FF E0
        Rgb565::new(0, 0, 1),    // 0x0001 -> 00 01
        Rgb565::new(31, 0, 31),  // 0xF81F -> F8 1F
        Rgb565::new(0, 1, 0),    // 0x0020 -> 00 20
        Rgb565::new(1, 0, 0),    // 0x0800 -> 08 00
        Rgb565::new(2, 0, 0),    // 0x1000 -> 10 00
    ];

    #[test]
    fn expands_high_nibble_before_low_nibble_in_big_endian() {
        let mut out = [0xAAu8; 4];
        let mut offset = 0usize;

        let wire = expand_next_chunk(&PALETTE, &[0x12], &mut offset, &mut out);

        assert_eq!(wire, [0xF8, 0x00, 0x07, 0xE0].as_slice());
        assert_eq!(offset, 1);
    }

    #[test]
    fn maps_every_palette_index_through_the_packed_byte() {
        let indexed = [0x01u8, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF];
        let mut out = [0xAAu8; 32];
        let mut offset = 0usize;

        let wire = expand_next_chunk(&PALETTE, &indexed, &mut offset, &mut out);

        assert_eq!(
            wire,
            [
                0x00, 0x00, 0xF8, 0x00, 0x07, 0xE0, 0x00, 0x1F, // 0, 1, 2, 3
                0xFF, 0xFF, 0x08, 0x43, 0x84, 0x10, 0xFC, 0x00, // 4, 5, 6, 7
                0x7F, 0xEF, 0x52, 0xAB, 0xFF, 0xE0, 0x00, 0x01, // 8, 9, 10, 11
                0xF8, 0x1F, 0x00, 0x20, 0x08, 0x00, 0x10, 0x00, // 12, 13, 14, 15
            ]
            .as_slice()
        );
        assert_eq!(offset, indexed.len());
    }

    #[test]
    fn expands_partial_final_chunk_and_advances_offset() {
        let indexed = [0x12u8, 0x34, 0x56, 0x78, 0x9A];
        let mut out = [0xAAu8; 8];
        let mut offset = 0usize;

        {
            let first = expand_next_chunk(&PALETTE, &indexed, &mut offset, &mut out);
            assert_eq!(first, [0xF8, 0x00, 0x07, 0xE0, 0x00, 0x1F, 0xFF, 0xFF].as_slice());
        }
        assert_eq!(offset, 2);

        {
            let second = expand_next_chunk(&PALETTE, &indexed, &mut offset, &mut out);
            assert_eq!(second, [0x08, 0x43, 0x84, 0x10, 0xFC, 0x00, 0x7F, 0xEF].as_slice());
        }
        assert_eq!(offset, 4);

        {
            let third = expand_next_chunk(&PALETTE, &indexed, &mut offset, &mut out);
            assert_eq!(third, [0x52, 0xAB, 0xFF, 0xE0].as_slice());
        }
        assert_eq!(offset, 5);

        {
            let exhausted = expand_next_chunk(&PALETTE, &indexed, &mut offset, &mut out);
            assert_eq!(exhausted, &[][..]);
        }
        assert_eq!(offset, 5);
    }

    #[test]
    fn leaves_unused_output_bytes_untouched() {
        let mut out = [0xAAu8; 8];
        let mut offset = 0usize;

        let wire = expand_next_chunk(&PALETTE, &[0x01], &mut offset, &mut out);

        assert_eq!(wire, [0x00, 0x00, 0xF8, 0x00].as_slice());
        assert_eq!(out[4..], [0xAA; 4]);
    }

    #[test]
    #[should_panic(expected = "chunk must be at least 4 bytes and a multiple of 4")]
    fn rejects_chunk_shorter_than_four_bytes() {
        let mut out = [0u8; 3];
        let mut offset = 0usize;

        let _ = expand_next_chunk(&PALETTE, &[0x01], &mut offset, &mut out);
    }

    #[test]
    #[should_panic(expected = "chunk must be at least 4 bytes and a multiple of 4")]
    fn rejects_chunk_not_a_multiple_of_four_bytes() {
        let mut out = [0u8; 5];
        let mut offset = 0usize;

        let _ = expand_next_chunk(&PALETTE, &[0x01], &mut offset, &mut out);
    }
}
