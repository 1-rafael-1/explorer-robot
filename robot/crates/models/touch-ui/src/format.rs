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
