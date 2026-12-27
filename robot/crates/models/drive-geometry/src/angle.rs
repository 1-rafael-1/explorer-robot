//! Shared angle wrapping for yaw and heading maths.
//!
//! Every yaw consumer wraps angles into the same (−180, 180] range through
//! these helpers: the drive model's rotation frame and straight-drive heading
//! error, the yaw-step bench, the Turns Test telemetry observer and the panel
//! readouts. Keeping the wrap here means the seam cannot drift between them.

/// Normalise an angle in degrees into (−180, 180].
///
/// A residual that normalises to zero collapses to positive zero, so a readout
/// or log line cannot print `-0.0`.
#[must_use]
pub const fn normalize_angle_deg(degrees: f32) -> f32 {
    let mut normalized = degrees % 360.0;
    if normalized > 180.0 {
        normalized -= 360.0;
    } else if normalized <= -180.0 {
        normalized += 360.0;
    }
    if normalized == 0.0 { 0.0 } else { normalized }
}

/// The signed shortest yaw change from `from_deg` to `to_deg`, in degrees.
///
/// The result is normalised into (−180, 180] by [`normalize_angle_deg`].
#[must_use]
pub const fn yaw_delta_deg(from_deg: f32, to_deg: f32) -> f32 {
    normalize_angle_deg(to_deg - from_deg)
}
