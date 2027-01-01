//! Shared formatting helpers for the readout models.
//!
//! The readout models share the same unknown-value handling, zero-collapse and
//! row-cell construction, so they live in one place rather than as a copy in
//! each model.

use crate::buffer::TextBuf;

/// A finite value, or `None` when it is absent or not a usable number.
pub const fn finite(value: Option<f32>) -> Option<f32> {
    match value {
        Some(number) if number.is_finite() => Some(number),
        _ => None,
    }
}

/// Collapse values that round to zero at one decimal place into positive zero,
/// so a tiny negative residual never prints as `-0.0`.
pub fn display_zero(value: f32) -> f32 {
    if value.abs() < 0.05 { 0.0 } else { value }
}

/// Format `args` into a row cell.
pub fn line(args: core::fmt::Arguments<'_>) -> TextBuf {
    let mut row = TextBuf::new();
    row.fill(args);
    row
}

/// The placeholder for a value that is not known.
pub fn placeholder() -> TextBuf {
    line(format_args!("--"))
}

/// Format a finite value with one decimal place and `suffix` written verbatim,
/// or `--` when it is absent or not finite.
pub fn one_decimal(value: Option<f32>, suffix: &str) -> TextBuf {
    finite(value)
        .map(display_zero)
        .map_or_else(placeholder, |value| line(format_args!("{value:.1}{suffix}")))
}

/// Format the magnitude of a finite value with one decimal place and `suffix`
/// written verbatim, or `--` when it is absent or not finite.
pub fn magnitude_one_decimal(value: Option<f32>, suffix: &str) -> TextBuf {
    finite(value)
        .map(display_zero)
        .map_or_else(placeholder, |value| line(format_args!("{:.1}{suffix}", value.abs())))
}

/// Format a signed finite value with one decimal place, a leading `+` when it
/// is positive, and `suffix` written verbatim, or `--` when it is absent or not
/// finite.
pub fn signed_one_decimal(value: Option<f32>, suffix: &str) -> TextBuf {
    match finite(value).map(display_zero) {
        Some(value) if value > 0.0 => line(format_args!("+{value:.1}{suffix}")),
        Some(value) => line(format_args!("{value:.1}{suffix}")),
        None => placeholder(),
    }
}

/// Format a duration in milliseconds as seconds with one decimal place and
/// `suffix` written verbatim, or `--` when it is absent.
pub fn seconds_from_ms(duration_ms: Option<u64>, suffix: &str) -> TextBuf {
    duration_ms.map_or_else(placeholder, |milliseconds| {
        #[allow(clippy::cast_precision_loss)]
        let seconds = milliseconds as f32 / 1000.0;
        line(format_args!("{seconds:.1}{suffix}"))
    })
}
