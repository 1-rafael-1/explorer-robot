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
    pin::pin,
    rc::Rc,
    task::{Context, Poll, Waker},
};

use embedded_graphics::{
    Pixel,
    draw_target::DrawTarget,
    geometry::Point,
    pixelcolor::{Rgb565, RgbColor},
};
use embedded_hal::digital::OutputPin;
use embedded_hal_async::spi::{ErrorType, Operation, SpiDevice};
use st7789_async::St7789;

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
                Some(RAMWR) => traffic.ramwr.extend_from_slice(bytes),
                Some(_) | None => {}
            },
        }
    }
    traffic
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
