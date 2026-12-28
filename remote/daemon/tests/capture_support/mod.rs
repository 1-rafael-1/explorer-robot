//! Shared fixtures for the Log Capture integration tests.
//!
//! The fixture ELF carries a fixed defmt table, and the frame builders below encode records
//! against it: index 0 is `INFO "Hello from firmware: {=u8}!"`, index 1 is
//! `WARN "warn value {=u16}"`, index 2 is `ERROR "error code {=u8}"`, and the timestamp format
//! is `{=u32:us}`. The output streams record written bytes and flushes so the tests assert the
//! exact stdout/stderr split without touching the process's streams. A second fixture declares
//! defmt's default rzCOBS encoding for the record-framing path.

#![allow(dead_code)]

use std::{
    fmt::Display,
    io::{self, Write},
    path::PathBuf,
    sync::{Arc, Mutex, PoisonError},
};

use remote_daemon::log_capture::{LogCapture, LogCaptureMode};

/// The decoded line for the info frame with timestamp 1.234567 s and value 42.
pub const INFO_LINE: &str = "1.234567 INFO Hello from firmware: 42!";

/// The decoded line for the warn frame with timestamp 2.000000 s and value 7.
pub const WARN_LINE: &str = "2.000000 WARN warn value 7";

/// The decoded line for the error frame with timestamp 3.500000 s and value 9.
pub const ERROR_LINE: &str = "3.500000 ERROR error code 9";

/// Extracts a value, failing the test rather than unwrapping (the workspace denies `unwrap`).
pub fn must<T, E: Display>(result: Result<T, E>, what: &str) -> T {
    result.unwrap_or_else(|error| {
        eprintln!("{what}: {error}");
        std::process::abort()
    })
}

/// Returns the path of a fixture file under `tests/fixtures/`.
#[must_use]
pub fn fixture_path(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests")
        .join("fixtures")
        .join(name)
}

/// Returns the matching firmware fixture ELF.
#[must_use]
pub fn firmware_elf() -> PathBuf {
    fixture_path("firmware.elf")
}

/// Returns the rzCOBS-encoded firmware fixture ELF (defmt's default encoding).
#[must_use]
pub fn rzcobs_firmware_elf() -> PathBuf {
    fixture_path("firmware_rzcobs.elf")
}

/// A shared, thread-safe writer that records everything written and counts flushes.
#[derive(Clone, Default)]
pub struct SharedOutput {
    /// The recorded bytes and flush count.
    inner: Arc<Mutex<Recorded>>,
}

/// The state behind a [`SharedOutput`].
#[derive(Default)]
struct Recorded {
    /// Every byte written.
    bytes: Vec<u8>,
    /// How many flushes were called.
    flushes: usize,
}

impl SharedOutput {
    /// Creates an empty output.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Returns everything written as UTF-8 text.
    #[must_use]
    pub fn text(&self) -> String {
        let recorded = self.inner.lock().unwrap_or_else(PoisonError::into_inner);
        String::from_utf8_lossy(&recorded.bytes).into_owned()
    }

    /// Returns the written lines.
    #[must_use]
    pub fn lines(&self) -> Vec<String> {
        self.text().lines().map(ToOwned::to_owned).collect()
    }

    /// Returns how many lines were written.
    #[must_use]
    pub fn line_count(&self) -> usize {
        self.lines().len()
    }

    /// Returns whether any written line contains `needle`.
    #[must_use]
    pub fn contains(&self, needle: &str) -> bool {
        self.text().contains(needle)
    }

    /// Returns the number of flushes requested.
    #[must_use]
    pub fn flushes(&self) -> usize {
        self.inner.lock().unwrap_or_else(PoisonError::into_inner).flushes
    }
}

impl Write for SharedOutput {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        if let Ok(mut recorded) = self.inner.lock() {
            recorded.bytes.extend_from_slice(buf);
        }
        Ok(buf.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        if let Ok(mut recorded) = self.inner.lock() {
            recorded.flushes += 1;
        }
        Ok(())
    }
}

/// A scripted capture plus its output and diagnostic streams.
pub struct CaptureFixture {
    /// The Log Capture mode shared with the host and link.
    pub mode: LogCaptureMode,
    /// The decoded-line/marker stream.
    pub out: SharedOutput,
    /// The diagnostics stream.
    pub err: SharedOutput,
}

/// Builds a capture over the matching firmware fixture ELF and recording streams.
#[must_use]
pub fn capture_fixture() -> CaptureFixture {
    capture_with_elf(&firmware_elf())
}

/// Builds a capture over an explicit ELF path and recording streams.
#[must_use]
pub fn capture_with_elf(path: &std::path::Path) -> CaptureFixture {
    let out = SharedOutput::new();
    let err = SharedOutput::new();
    let capture = must(
        LogCapture::from_elf_path(path, Box::new(out.clone()), Box::new(err.clone())),
        "load the capture ELF",
    );
    CaptureFixture {
        mode: LogCaptureMode::on(Arc::new(Mutex::new(capture))),
        out,
        err,
    }
}

/// Encodes the fixture's info record (index 0) with a microsecond timestamp and u8 value.
#[must_use]
pub fn info_frame(timestamp_us: u32, value: u8) -> Vec<u8> {
    let mut frame = Vec::with_capacity(7);
    frame.extend_from_slice(&0u16.to_le_bytes());
    frame.extend_from_slice(&timestamp_us.to_le_bytes());
    frame.push(value);
    frame
}

/// Encodes the fixture's warn record (index 1) with a microsecond timestamp and u16 value.
#[must_use]
pub fn warn_frame(timestamp_us: u32, value: u16) -> Vec<u8> {
    let mut frame = Vec::with_capacity(8);
    frame.extend_from_slice(&1u16.to_le_bytes());
    frame.extend_from_slice(&timestamp_us.to_le_bytes());
    frame.extend_from_slice(&value.to_le_bytes());
    frame
}

/// Encodes the fixture's error record (index 2) with a microsecond timestamp and u8 value.
#[must_use]
pub fn error_frame(timestamp_us: u32, value: u8) -> Vec<u8> {
    let mut frame = Vec::with_capacity(7);
    frame.extend_from_slice(&2u16.to_le_bytes());
    frame.extend_from_slice(&timestamp_us.to_le_bytes());
    frame.push(value);
    frame
}

/// Encodes one raw defmt frame the way `defmt::Encoder` does under rzCOBS.
///
/// `leading_separator` mirrors the encoder's first-frame `0x00`; later frames in the same
/// encoder start directly with the encoded body and end with one `0x00` separator.
#[must_use]
pub fn rzcobs_encode(raw: &[u8], leading_separator: bool) -> Vec<u8> {
    let mut out = Vec::new();
    if leading_separator {
        out.push(0);
    }
    let mut run = 0u8;
    let mut zeros = 0u8;
    for &byte in raw {
        if run < 7 {
            if byte == 0 {
                zeros |= 1 << run;
            } else {
                out.push(byte);
            }
            run += 1;
            if run == 7 && zeros != 0 {
                out.push(zeros);
                run = 0;
                zeros = 0;
            }
        } else if byte == 0 {
            out.push((run - 7) | 0x80);
            run = 0;
            zeros = 0;
        } else {
            out.push(byte);
            run += 1;
            if run == 134 {
                out.push(0xFF);
                run = 0;
                zeros = 0;
            }
        }
    }
    match run {
        0 => {}
        1..=6 => out.push((zeros | (0xFF << run)) & 0x7F),
        _ => out.push((run - 7) | 0x80),
    }
    out.push(0);
    out
}

/// A structurally valid defmt frame whose index is absent from the fixture table.
#[must_use]
pub fn malformed_frame() -> Vec<u8> {
    let mut frame = Vec::with_capacity(6);
    frame.extend_from_slice(&0x00FEu16.to_le_bytes());
    frame.extend_from_slice(&123u32.to_le_bytes());
    frame
}
