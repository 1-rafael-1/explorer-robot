//! Host-only recording SPI and data/command mocks for the ST7789 wire tests.
//!
//! A recording SPI device captures every bus write together with the
//! data/command pin level at the time of the write, so each flush can be split
//! into command bytes and payload bytes and checked against the ST7789 wire
//! contract. The module is compiled only for host builds with the
//! `test_mocks` feature (`std` enables it) and is shared by this crate's
//! integration tests and dependent crates' host tests; it is not part of the
//! driver's embedded interface.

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
    vec::Vec,
};

use embedded_hal::digital::OutputPin;
use embedded_hal_async::spi::{ErrorType, Operation, SpiDevice};

// Source the mock's command opcodes from the driver's command table so the
// mock cannot drift from the wire constants used to build a frame.

/// Column address set command.
pub const CASET: u8 = crate::CASET;
/// Row address set command.
pub const RASET: u8 = crate::RASET;
/// Memory write command.
pub const RAMWR: u8 = crate::RAMWR;

/// The data/command line level recorded by [`RecordingSpi`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Level {
    /// Logic low: command bytes.
    Low,
    /// Logic high: data bytes.
    High,
}

/// An output pin mock that records its level in shared state.
pub struct RecordingDc {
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
pub struct RecordingSpi {
    /// Shared data/command line level.
    dc_level: Rc<RefCell<Level>>,
    /// Every SPI write, tagged with the DC level at the time of the write.
    pub writes: Vec<(Level, Vec<u8>)>,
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
#[derive(Debug, Default)]
pub struct Traffic {
    /// Command bytes sent with the data/command line low.
    pub commands: Vec<u8>,
    /// Payload bytes sent after [`CASET`].
    pub caset: Vec<u8>,
    /// Payload bytes sent after [`RASET`].
    pub raset: Vec<u8>,
    /// Payload bytes sent after [`RAMWR`].
    pub ramwr: Vec<u8>,
    /// Each individual payload write sent after [`RAMWR`].
    pub ramwr_chunks: Vec<Vec<u8>>,
}

/// Split recorded writes into command and payload streams.
///
/// # Panics
///
/// Panics if a recorded command write is not a single byte.
#[must_use]
pub fn parse_traffic(writes: &[(Level, Vec<u8>)]) -> Traffic {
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

/// Build a recording data/command pin and SPI device pair.
#[must_use]
pub fn recording_pair() -> (RecordingDc, RecordingSpi) {
    let dc_level = Rc::new(RefCell::new(Level::High));
    let spi = RecordingSpi {
        dc_level: Rc::clone(&dc_level),
        writes: Vec::new(),
    };
    let dc = RecordingDc { level: dc_level };
    (dc, spi)
}

/// The big-endian [`CASET`]/[`RASET`] payload for an inclusive address window.
#[must_use]
pub fn address_window(start: u16, end: u16) -> Vec<u8> {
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
#[must_use]
pub fn block_on<F: Future>(fut: F) -> F::Output {
    let mut cx = Context::from_waker(Waker::noop());
    let mut fut = pin!(fut);
    loop {
        if let Poll::Ready(value) = fut.as_mut().poll(&mut cx) {
            return value;
        }
    }
}
