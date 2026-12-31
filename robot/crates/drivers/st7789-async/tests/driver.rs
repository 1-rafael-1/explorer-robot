//! Host-side integration tests for the RGB565 ST7789 driver.
//!
//! A recording SPI device captures every bus write together with the
//! data/command pin level at the time of the write, so each flush can be split
//! into command bytes and payload bytes and checked against the ST7789 wire
//! contract.

// The embedded-hal traits require `async fn`, but the mock resolves on its
// first poll and therefore has nothing to await.
#![allow(clippy::unused_async_trait_impl)]

use core::convert::Infallible;
use std::{
    cell::RefCell,
    future::Future,
    panic::{AssertUnwindSafe, catch_unwind},
    pin::pin,
    rc::Rc,
    task::{Context, Poll, Waker},
};

use embedded_graphics::{
    Pixel,
    draw_target::DrawTarget,
    geometry::{Point, Size},
    pixelcolor::{IntoStorage, Rgb565, RgbColor},
    primitives::Rectangle,
};
use embedded_hal::digital::OutputPin;
use embedded_hal_async::spi::{ErrorType, Operation, SpiDevice};
use st7789_async::{IndexedSt7789, St7789};

/// The data/command line level recorded by [`RecordingSpi`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Level {
    /// Logic low: command bytes.
    Low,
    /// Logic high: data bytes.
    High,
}

/// An output pin mock that records its level in shared state.
struct RecordingDc {
    /// Shared data/command line level.
    level: Rc<RefCell<Level>>,
}

impl embedded_hal::digital::ErrorType for RecordingDc {
    type Error = Infallible;
}

impl OutputPin for RecordingDc {
    fn set_low(&mut self) -> Result<(), Self::Error> {
        *self.level.borrow_mut() = Level::Low;
        Ok(())
    }

    fn set_high(&mut self) -> Result<(), Self::Error> {
        *self.level.borrow_mut() = Level::High;
        Ok(())
    }
}

/// A recording `SpiDevice` that tags each write with the current DC level.
struct RecordingSpi {
    /// Shared data/command line level.
    dc_level: Rc<RefCell<Level>>,
    /// Every SPI write, tagged with the DC level at the time of the write.
    writes: Vec<(Level, Vec<u8>)>,
}

impl ErrorType for RecordingSpi {
    type Error = Infallible;
}

impl SpiDevice<u8> for RecordingSpi {
    async fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), Self::Error> {
        for operation in operations.iter_mut() {
            if let Operation::Write(bytes) = operation {
                let level = *self.dc_level.borrow();
                self.writes.push((level, bytes.to_vec()));
            }
        }
        Ok(())
    }
}

/// The SPI traffic split by data/command line level.
#[derive(Default)]
struct Traffic {
    /// Command bytes sent with the data/command line low.
    commands: Vec<u8>,
    /// Payload bytes sent after `CASET`.
    caset: Vec<u8>,
    /// Payload bytes sent after `RASET`.
    raset: Vec<u8>,
    /// Payload bytes sent after `RAMWR`.
    ramwr: Vec<u8>,
    /// Each individual payload write sent after `RAMWR`.
    ramwr_chunks: Vec<Vec<u8>>,
}

/// Split recorded writes into command and payload streams.
fn parse_traffic(writes: &[(Level, Vec<u8>)]) -> Traffic {
    /// Column address set.
    const CASET: u8 = 0x2A;
    /// Row address set.
    const RASET: u8 = 0x2B;
    /// Memory write.
    const RAMWR: u8 = 0x2C;

    let mut traffic = Traffic::default();
    let mut current = None;
    for (level, bytes) in writes {
        match level {
            Level::Low => {
                assert_eq!(bytes.len(), 1, "commands are single-byte writes");
                let command = bytes[0];
                traffic.commands.push(command);
                current = Some(command);
            }
            Level::High => match current {
                Some(CASET) => traffic.caset.extend_from_slice(bytes),
                Some(RASET) => traffic.raset.extend_from_slice(bytes),
                Some(RAMWR) => {
                    traffic.ramwr.extend_from_slice(bytes);
                    traffic.ramwr_chunks.push(bytes.clone());
                }
                Some(_) | None => {}
            },
        }
    }
    traffic
}

/// Palette with sixteen distinct colours; entry `i` has red channel `i`.
static MAPPING_PALETTE: [Rgb565; 16] = [
    Rgb565::new(0, 0, 0),
    Rgb565::new(1, 2, 1),
    Rgb565::new(2, 4, 2),
    Rgb565::new(3, 6, 3),
    Rgb565::new(4, 8, 4),
    Rgb565::new(5, 10, 5),
    Rgb565::new(6, 12, 6),
    Rgb565::new(7, 14, 7),
    Rgb565::new(8, 16, 8),
    Rgb565::new(9, 18, 9),
    Rgb565::new(10, 20, 10),
    Rgb565::new(11, 22, 11),
    Rgb565::new(12, 24, 12),
    Rgb565::new(13, 26, 13),
    Rgb565::new(14, 28, 14),
    Rgb565::new(15, 30, 15),
];

/// Build a recording data/command pin and SPI device pair.
fn recording_pair() -> (RecordingDc, RecordingSpi) {
    let dc_level = Rc::new(RefCell::new(Level::High));
    let spi = RecordingSpi {
        dc_level: Rc::clone(&dc_level),
        writes: Vec::new(),
    };
    let dc = RecordingDc { level: dc_level };
    (dc, spi)
}

/// Expand packed 4-bit indices to big-endian RGB565 wire bytes.
fn expand_indexed(palette: &[Rgb565; 16], indexed: &[u8]) -> Vec<u8> {
    let mut wire = Vec::with_capacity(indexed.len() * 4);
    for &packed in indexed {
        for index in [packed >> 4, packed & 0x0F] {
            wire.extend_from_slice(&palette[usize::from(index)].into_storage().to_be_bytes());
        }
    }
    wire
}

/// The big-endian `CASET`/`RASET` payload for an inclusive address window.
fn address_window(start: u16, end: u16) -> Vec<u8> {
    let mut bytes = Vec::with_capacity(4);
    bytes.extend_from_slice(&start.to_be_bytes());
    bytes.extend_from_slice(&end.to_be_bytes());
    bytes
}

/// Drive `fut` to completion on the calling thread.
///
/// Only valid for futures that resolve without external wake-ups — the
/// recording SPI device is ready on its first poll, so a no-op waker is
/// sufficient.
fn block_on<F: Future>(fut: F) -> F::Output {
    let mut cx = Context::from_waker(Waker::noop());
    let mut fut = pin!(fut);
    loop {
        if let Poll::Ready(value) = fut.as_mut().poll(&mut cx) {
            return value;
        }
    }
}

#[test]
fn flush_emits_address_window_single_ramwr_and_big_endian_rgb565_payload() {
    /// Test framebuffer width in pixels.
    const WIDTH: u16 = 4;
    /// Test framebuffer height in pixels.
    const HEIGHT: u16 = 2;

    let mut framebuffer = [0u8; WIDTH as usize * HEIGHT as usize * 2];
    let dc_level = Rc::new(RefCell::new(Level::High));
    let spi = RecordingSpi {
        dc_level: Rc::clone(&dc_level),
        writes: Vec::new(),
    };
    let dc = RecordingDc { level: dc_level };
    let mut display = St7789::new(spi, dc, &mut framebuffer, WIDTH, HEIGHT);

    let draw = display.draw_iter([
        Pixel(Point::new(0, 0), Rgb565::RED),
        Pixel(Point::new(2, 0), Rgb565::GREEN),
        Pixel(Point::new(1, 1), Rgb565::WHITE),
        Pixel(Point::new(3, 1), Rgb565::BLUE),
        // Out of bounds: must be clipped, not written past the frame.
        Pixel(Point::new(4, 0), Rgb565::MAGENTA),
    ]);
    assert!(draw.is_ok());
    assert!(block_on(display.flush()).is_ok());

    let (spi, _) = display.release();
    let traffic = parse_traffic(&spi.writes);

    assert_eq!(traffic.commands, vec![0x2A, 0x2B, 0x2C]);
    let ramwr_count = traffic
        .commands
        .iter()
        .fold(0usize, |count, &command| count + usize::from(command == 0x2C));
    assert_eq!(ramwr_count, 1, "flush must issue exactly one RAMWR");
    assert_eq!(traffic.caset, address_window(0, WIDTH - 1));
    assert_eq!(traffic.raset, address_window(0, HEIGHT - 1));
    assert_eq!(
        traffic.ramwr,
        vec![
            0xF8, 0x00, 0x00, 0x00, 0x07, 0xE0, 0x00, 0x00, // RED, black, GREEN, black
            0x00, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x1F, // black, WHITE, black, BLUE
        ]
    );
}

#[test]
#[should_panic(expected = "width must be even")]
fn indexed_new_rejects_odd_width() {
    let mut framebuffer = [0u8; 3];
    let (dc, spi) = recording_pair();
    drop(IndexedSt7789::new(spi, dc, &mut framebuffer, 3, 2, &MAPPING_PALETTE));
}

#[test]
#[should_panic(expected = "framebuffer must hold exactly width * height / 2 bytes")]
fn indexed_new_rejects_wrong_framebuffer_length() {
    let mut framebuffer = [0u8; 3];
    let (dc, spi) = recording_pair();
    drop(IndexedSt7789::new(spi, dc, &mut framebuffer, 4, 2, &MAPPING_PALETTE));
}

#[test]
fn indexed_draw_iter_packs_nibbles_across_rows() {
    const WIDTH: u16 = 4;
    const HEIGHT: u16 = 2;

    let mut framebuffer = [0u8; WIDTH as usize * HEIGHT as usize / 2];
    let (dc, spi) = recording_pair();
    let mut display = IndexedSt7789::new(spi, dc, &mut framebuffer, WIDTH, HEIGHT, &MAPPING_PALETTE);

    let draw = display.draw_iter([
        Pixel(Point::new(0, 0), MAPPING_PALETTE[5]),
        Pixel(Point::new(1, 0), MAPPING_PALETTE[7]),
        Pixel(Point::new(2, 0), MAPPING_PALETTE[1]),
        Pixel(Point::new(3, 0), MAPPING_PALETTE[15]),
        Pixel(Point::new(0, 1), MAPPING_PALETTE[2]),
        Pixel(Point::new(3, 1), MAPPING_PALETTE[14]),
    ]);
    assert!(draw.is_ok());
    drop(display.release());

    assert_eq!(framebuffer, [0x57, 0x1F, 0x20, 0x0E]);
}

#[test]
fn indexed_fill_solid_handles_odd_start_and_partial_rows() {
    const WIDTH: u16 = 6;
    const HEIGHT: u16 = 2;

    let mut framebuffer = [0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC];
    let (dc, spi) = recording_pair();
    let mut display = IndexedSt7789::new(spi, dc, &mut framebuffer, WIDTH, HEIGHT, &MAPPING_PALETTE);

    let fill = display.fill_solid(&Rectangle::new(Point::new(1, 0), Size::new(4, 1)), MAPPING_PALETTE[7]);
    assert!(fill.is_ok());
    let fill = display.fill_solid(&Rectangle::new(Point::new(3, 1), Size::new(1, 1)), MAPPING_PALETTE[2]);
    assert!(fill.is_ok());
    drop(display.release());

    assert_eq!(framebuffer, [0x17, 0x77, 0x76, 0x78, 0x92, 0xBC]);
}

#[test]
fn indexed_fill_solid_clips_to_framebuffer() {
    const WIDTH: u16 = 6;
    const HEIGHT: u16 = 2;

    let mut framebuffer = [0u8; 6];
    let (dc, spi) = recording_pair();
    let mut display = IndexedSt7789::new(spi, dc, &mut framebuffer, WIDTH, HEIGHT, &MAPPING_PALETTE);

    let fill = display.fill_solid(&Rectangle::new(Point::new(-2, 0), Size::new(4, 3)), MAPPING_PALETTE[9]);
    assert!(fill.is_ok());
    drop(display.release());

    assert_eq!(framebuffer, [0x99, 0x00, 0x00, 0x99, 0x00, 0x00]);
}

#[test]
fn indexed_fill_solid_clips_right_and_bottom_edges() {
    const WIDTH: u16 = 6;
    const HEIGHT: u16 = 2;

    let mut framebuffer = [0u8; 6];
    let (dc, spi) = recording_pair();
    let mut display = IndexedSt7789::new(spi, dc, &mut framebuffer, WIDTH, HEIGHT, &MAPPING_PALETTE);

    let fill = display.fill_solid(&Rectangle::new(Point::new(4, 1), Size::new(10, 10)), MAPPING_PALETTE[3]);
    assert!(fill.is_ok());
    drop(display.release());

    assert_eq!(framebuffer, [0x00, 0x00, 0x00, 0x00, 0x00, 0x33]);
}

#[test]
fn indexed_clear_fills_through_fill_solid() {
    const WIDTH: u16 = 6;
    const HEIGHT: u16 = 2;

    let mut framebuffer = [0u8; 6];
    let (dc, spi) = recording_pair();
    let mut display = IndexedSt7789::new(spi, dc, &mut framebuffer, WIDTH, HEIGHT, &MAPPING_PALETTE);

    let clear = display.clear(MAPPING_PALETTE[4]);
    assert!(clear.is_ok());
    drop(display.release());

    assert_eq!(framebuffer, [0x44; 6]);
}

#[test]
fn indexed_fill_contiguous_uses_generic_per_pixel_path() {
    const WIDTH: u16 = 4;
    const HEIGHT: u16 = 1;

    let mut framebuffer = [0u8; 2];
    let (dc, spi) = recording_pair();
    let mut display = IndexedSt7789::new(spi, dc, &mut framebuffer, WIDTH, HEIGHT, &MAPPING_PALETTE);

    let fill = display.fill_contiguous(
        &Rectangle::new(Point::new(0, 0), Size::new(4, 1)),
        [
            MAPPING_PALETTE[1],
            MAPPING_PALETTE[2],
            MAPPING_PALETTE[3],
            MAPPING_PALETTE[4],
        ],
    );
    assert!(fill.is_ok());
    drop(display.release());

    assert_eq!(framebuffer, [0x12, 0x34]);
}

#[test]
fn indexed_palette_maps_all_sixteen_entries() {
    const WIDTH: u16 = 16;
    const HEIGHT: u16 = 1;

    let mut framebuffer = [0u8; 8];
    let (dc, spi) = recording_pair();
    let mut display = IndexedSt7789::new(spi, dc, &mut framebuffer, WIDTH, HEIGHT, &MAPPING_PALETTE);

    let draw = display
        .draw_iter((0u8..16).map(|index| Pixel(Point::new(i32::from(index), 0), MAPPING_PALETTE[usize::from(index)])));
    assert!(draw.is_ok());
    drop(display.release());

    assert_eq!(framebuffer, [0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF]);
}

#[test]
fn indexed_unknown_colour_falls_back_to_index_zero() {
    const WIDTH: u16 = 2;
    const HEIGHT: u16 = 1;

    let mut framebuffer = [0xFFu8; 1];
    let (dc, spi) = recording_pair();
    let mut display = IndexedSt7789::new(spi, dc, &mut framebuffer, WIDTH, HEIGHT, &MAPPING_PALETTE);

    let unknown = Rgb565::new(31, 0, 0);
    assert!(MAPPING_PALETTE.iter().all(|&entry| entry != unknown));
    let panicked = catch_unwind(AssertUnwindSafe(|| {
        display.draw_iter([Pixel(Point::new(0, 0), unknown)])
    }));
    #[cfg(debug_assertions)]
    assert!(panicked.is_err(), "unknown colour must trip the palette debug_assert!");
    #[cfg(not(debug_assertions))]
    assert!(panicked.is_ok());
    drop(display.release());

    assert_eq!(framebuffer, [0x0F]);
}

#[test]
#[should_panic(expected = "chunk must be at least 4 bytes and a multiple of 4")]
fn indexed_flush_rejects_short_chunk() {
    let mut framebuffer = [0u8; 2];
    let (dc, spi) = recording_pair();
    let mut display = IndexedSt7789::new(spi, dc, &mut framebuffer, 4, 1, &MAPPING_PALETTE);
    let mut chunk = [0u8; 2];
    let _ = block_on(display.flush(&mut chunk));
}

#[test]
#[should_panic(expected = "chunk must be at least 4 bytes and a multiple of 4")]
fn indexed_flush_rejects_non_multiple_of_four_chunk() {
    let mut framebuffer = [0u8; 2];
    let (dc, spi) = recording_pair();
    let mut display = IndexedSt7789::new(spi, dc, &mut framebuffer, 4, 1, &MAPPING_PALETTE);
    let mut chunk = [0u8; 6];
    let _ = block_on(display.flush(&mut chunk));
}

#[test]
fn indexed_flush_emits_single_window_and_ramwr_with_reference_bytes() {
    const WIDTH: u16 = 4;
    const HEIGHT: u16 = 3;

    let indexed = [0x01u8, 0x23, 0x45, 0x67, 0x89, 0xAB];
    let mut framebuffer = indexed;
    let (dc, spi) = recording_pair();
    let mut display = IndexedSt7789::new(spi, dc, &mut framebuffer, WIDTH, HEIGHT, &MAPPING_PALETTE);
    let mut chunk = [0u8; 8];

    let flush = block_on(display.flush(&mut chunk));
    assert!(flush.is_ok());
    let (spi, _) = display.release();
    let traffic = parse_traffic(&spi.writes);

    assert_eq!(traffic.commands, vec![0x2A, 0x2B, 0x2C]);
    let ramwr_count = traffic
        .commands
        .iter()
        .fold(0usize, |count, &command| count + usize::from(command == 0x2C));
    assert_eq!(ramwr_count, 1, "flush must issue exactly one RAMWR");
    assert_eq!(traffic.caset, address_window(0, WIDTH - 1));
    assert_eq!(traffic.raset, address_window(0, HEIGHT - 1));
    assert_eq!(traffic.ramwr, expand_indexed(&MAPPING_PALETTE, &indexed));
    let chunk_lengths: Vec<usize> = traffic.ramwr_chunks.iter().map(Vec::len).collect();
    assert_eq!(chunk_lengths, vec![8, 8, 8]);
}

#[test]
fn indexed_flush_streams_identical_bytes_across_chunk_sizes() {
    const WIDTH: u16 = 4;
    const HEIGHT: u16 = 3;

    let indexed = [0x01u8, 0x23, 0x45, 0x67, 0x89, 0xAB];
    let expected = expand_indexed(&MAPPING_PALETTE, &indexed);

    for chunk_size in [4usize, 8, 64] {
        let mut framebuffer = indexed;
        let (dc, spi) = recording_pair();
        let mut display = IndexedSt7789::new(spi, dc, &mut framebuffer, WIDTH, HEIGHT, &MAPPING_PALETTE);
        let mut chunk = vec![0u8; chunk_size];

        let flush = block_on(display.flush(&mut chunk));
        assert!(flush.is_ok());
        let (spi, _) = display.release();
        let traffic = parse_traffic(&spi.writes);

        assert_eq!(traffic.ramwr, expected, "chunk size {chunk_size}");
        let mut expected_lengths = Vec::new();
        let mut remaining = indexed.len();
        while remaining > 0 {
            let count = (chunk_size / 4).min(remaining);
            expected_lengths.push(count * 4);
            remaining -= count;
        }
        let actual_lengths: Vec<usize> = traffic.ramwr_chunks.iter().map(Vec::len).collect();
        assert_eq!(actual_lengths, expected_lengths, "chunk size {chunk_size}");
    }
}

#[test]
fn indexed_wire_bytes_match_rgb565_driver() {
    const WIDTH: u16 = 4;
    const HEIGHT: u16 = 2;

    let mut indexed_framebuffer = [0u8; WIDTH as usize * HEIGHT as usize / 2];
    let (indexed_dc, indexed_spi) = recording_pair();
    let mut indexed = IndexedSt7789::new(
        indexed_spi,
        indexed_dc,
        &mut indexed_framebuffer,
        WIDTH,
        HEIGHT,
        &MAPPING_PALETTE,
    );

    let mut rgb_framebuffer = [0u8; WIDTH as usize * HEIGHT as usize * 2];
    let (rgb_dc, rgb_spi) = recording_pair();
    let mut rgb = St7789::new(rgb_spi, rgb_dc, &mut rgb_framebuffer, WIDTH, HEIGHT);

    let pixels = [
        (Point::new(0, 0), MAPPING_PALETTE[1]),
        (Point::new(1, 0), MAPPING_PALETTE[2]),
        (Point::new(2, 0), MAPPING_PALETTE[3]),
        (Point::new(3, 0), MAPPING_PALETTE[7]),
        (Point::new(0, 1), MAPPING_PALETTE[4]),
        (Point::new(3, 1), MAPPING_PALETTE[15]),
    ];
    let indexed_draw = indexed.draw_iter(pixels.iter().map(|&(position, color)| Pixel(position, color)));
    assert!(indexed_draw.is_ok());
    let rgb_draw = rgb.draw_iter(pixels.iter().map(|&(position, color)| Pixel(position, color)));
    assert!(rgb_draw.is_ok());

    let mut chunk = [0u8; 8];
    let indexed_flush = block_on(indexed.flush(&mut chunk));
    assert!(indexed_flush.is_ok());
    let rgb_flush = block_on(rgb.flush());
    assert!(rgb_flush.is_ok());

    let (indexed_spi, _) = indexed.release();
    let (rgb_spi, _) = rgb.release();
    let indexed_traffic = parse_traffic(&indexed_spi.writes);
    let rgb_traffic = parse_traffic(&rgb_spi.writes);

    assert_eq!(indexed_traffic.commands, rgb_traffic.commands);
    assert_eq!(indexed_traffic.caset, rgb_traffic.caset);
    assert_eq!(indexed_traffic.raset, rgb_traffic.raset);
    assert_eq!(indexed_traffic.ramwr, rgb_traffic.ramwr);
}
