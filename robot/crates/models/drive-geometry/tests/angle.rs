//! Host-side tests pinning the shared angle wrapping.
//!
//! The assertions compare raw bits so the (-180, 180] seam and the positive-zero
//! collapse are pinned for every consumer, not only the ones that happen to log
//! a formatted value.

use drive_geometry::angle::{normalize_angle_deg, yaw_delta_deg};

#[test]
fn normalize_wraps_into_the_half_open_half_turn_range() {
    let cases: [(f32, f32); 10] = [
        (0.0, 0.0),
        (-0.0, 0.0),
        (180.0, 180.0),
        (190.0, -170.0),
        (-190.0, 170.0),
        (360.0, 0.0),
        (-360.0, 0.0),
        (-180.0, 180.0),
        (540.0, 180.0),
        (-540.0, 180.0),
    ];
    for (input, expected) in cases {
        assert_eq!(
            normalize_angle_deg(input).to_bits(),
            expected.to_bits(),
            "normalize_angle_deg({input})"
        );
    }
}

#[test]
fn yaw_delta_is_the_shortest_signed_turn_across_the_seam() {
    assert_eq!(yaw_delta_deg(170.0, -170.0).to_bits(), 20.0_f32.to_bits());
    assert_eq!(yaw_delta_deg(-170.0, 170.0).to_bits(), (-20.0_f32).to_bits());
    assert_eq!(yaw_delta_deg(-180.0, 0.0).to_bits(), 180.0_f32.to_bits());
}
