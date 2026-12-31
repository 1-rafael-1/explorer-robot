//! Host-side integration tests for the `lidar-cloud` crate.
//!
//! These exercise the driver-reduction-to-cloud mapping (millimetres and
//! mounting offset), the no-return versus zero-millimetre representation, the
//! Cloud's size, the Front Sector stop test at its boundary angles and
//! threshold, and the deliberately opposite readings the two consumers give to
//! a missing return.

use core::num::NonZeroU16;

use coin_d6::{Point, Scan, bucketise};
use lidar_cloud::{
    Cloud, FRONT_SECTOR_HALF_ANGLE_DEG, FRONT_SECTOR_THRESHOLD_MM, RangeMm, SLOT_WIDTH_DEG, SLOTS,
    front_sector_obstacle, is_clear,
};

/// Build a [`Scan`] from `(angle_deg, distance_mm)` pairs; a distance of `0`
/// becomes a no-return.
fn build_scan(points: &[(f32, u16)]) -> Scan<400> {
    let mut scan = Scan::<400>::new();
    scan.len = points.len();
    for (i, &(angle_deg, distance_mm)) in points.iter().enumerate() {
        scan.points[i] = Point {
            angle_deg,
            distance_mm: NonZeroU16::new(distance_mm),
            intensity: 1,
        };
    }
    scan
}

/// Reduce a synthetic scan the way the firmware publish path does — bucketise a
/// single Spin into one-degree buckets covering the [`SLOTS`] grid — and map it
/// into a cloud.
fn cloud_from_scan(scan: &Scan<400>, sequence: u64) -> Cloud {
    let reduction = bucketise::<400, SLOTS>(scan, SLOT_WIDTH_DEG);
    Cloud::from_reduction(&reduction, sequence)
}

/// A cloud with every slot a no-return.
const fn empty_cloud() -> Cloud {
    Cloud::from_slots([None; SLOTS], 0)
}

/// A cloud with `distance_mm` at each listed slot and no-return elsewhere.
fn cloud_with(slots: &[(usize, u16)]) -> Cloud {
    let mut distances = [None; SLOTS];
    for &(slot, distance_mm) in slots {
        distances[slot] = Some(distance_mm);
    }
    Cloud::from_slots(distances, 0)
}

#[test]
fn the_cloud_is_seven_hundred_and_twenty_eight_bytes() {
    assert_eq!(core::mem::size_of::<Cloud>(), 728);
}

#[test]
fn mapping_from_a_synthetic_scan_places_returns_in_their_slots() {
    // Native bearing 180 is dead ahead after the 180° mounting offset.
    let cloud = cloud_from_scan(&build_scan(&[(180.0, 1000)]), 7);

    assert_eq!(cloud.sequence(), 7);
    assert_eq!(cloud.distance_mm(0), Some(1000));
    // Every other slot is a no-return, not a distance.
    assert_eq!(cloud.distance_mm(1), None);
    assert_eq!(cloud.distance_mm(SLOTS - 1), None);
}

#[test]
fn millimetres_survive_the_reduction_without_quantisation() {
    let cloud = cloud_from_scan(&build_scan(&[(180.0, 1234)]), 0);

    assert_eq!(cloud.distance_mm(0), Some(1234));
}

#[test]
fn mounting_offset_rotates_native_bearings() {
    // Slot = native bearing - 180°, modulo 360.
    let cloud = cloud_from_scan(&build_scan(&[(0.0, 500), (225.0, 800), (270.0, 900)]), 0);

    assert_eq!(cloud.distance_mm(180), Some(500));
    assert_eq!(cloud.distance_mm(45), Some(800));
    assert_eq!(cloud.distance_mm(90), Some(900));
}

#[test]
fn a_bucket_with_no_valid_return_is_none_not_zero() {
    // The scan has no point near dead ahead, so slot 0 must be `None`.
    let cloud = cloud_from_scan(&build_scan(&[(45.0, 1000)]), 0);

    assert_eq!(cloud.distance_mm(0), None);
    assert_eq!(cloud.distance_mm(225), Some(1000));
}

#[test]
fn a_zero_millimetre_return_is_preserved_and_distinct_from_no_return() {
    let mut distances = [None; SLOTS];
    distances[0] = Some(0);
    let cloud = Cloud::from_slots(distances, 0);

    assert_eq!(cloud.distance_mm(0), Some(0));
    assert_eq!(cloud.distance_mm(1), None);
    assert_eq!(RangeMm::from_mm(0).mm(), 0);
}

#[test]
fn the_driver_65535_mm_saturates_below_the_no_return_sentinel() {
    let cloud = cloud_from_scan(&build_scan(&[(180.0, u16::MAX)]), 0);

    assert_eq!(cloud.distance_mm(0), Some(65_534));
    assert_eq!(RangeMm::from_mm(u16::MAX).mm(), 65_534);
}

#[test]
fn front_sector_includes_its_boundary_angles() {
    // A return exactly at +45° (slot 45) and exactly at -45° (slot 315) count.
    let half = 45usize;

    assert!(front_sector_obstacle(&cloud_with(&[(half, 100)]), 0.0, 45.0, 300));
    assert!(front_sector_obstacle(
        &cloud_with(&[(SLOTS - half, 100)]),
        0.0,
        45.0,
        300
    ));
}

#[test]
fn front_sector_excludes_just_outside_the_boundary() {
    // One degree outside ±45° is not in the sector.
    assert!(!front_sector_obstacle(&cloud_with(&[(46, 100)]), 0.0, 45.0, 300));
    assert!(!front_sector_obstacle(
        &cloud_with(&[(SLOTS - 46, 100)]),
        0.0,
        45.0,
        300
    ));
}

#[test]
fn front_sector_threshold_is_inclusive_and_ignores_returns_beyond() {
    assert!(front_sector_obstacle(&cloud_with(&[(0, 300)]), 0.0, 45.0, 300));
    assert!(!front_sector_obstacle(&cloud_with(&[(0, 301)]), 0.0, 45.0, 300));
    assert!(!front_sector_obstacle(&cloud_with(&[(0, 2000)]), 0.0, 45.0, 300));
}

#[test]
fn a_missing_return_cannot_trigger_the_stop_test() {
    let cloud = empty_cloud();

    assert!(!cloud.front_sector_obstacle());
    assert!(!front_sector_obstacle(
        &cloud,
        0.0,
        FRONT_SECTOR_HALF_ANGLE_DEG,
        FRONT_SECTOR_THRESHOLD_MM
    ));
}

#[test]
fn gap_selection_treats_a_missing_return_as_not_clear() {
    // The two consumers deliberately disagree: no return is neither an obstacle
    // (the stop test above) nor a clear angle (here).
    assert!(!is_clear(None, 400));
    assert!(is_clear(Some(401), 400));
    assert!(!is_clear(Some(400), 400));
    assert!(!is_clear(Some(50), 400));
    assert!(!is_clear(Some(0), 400));
}

#[test]
fn the_named_constants_bind_the_stop_rule() {
    // A return inside the named sector at the named threshold reports an
    // obstacle through the convenience method.
    assert_eq!(FRONT_SECTOR_THRESHOLD_MM, 300);
    assert!(cloud_with(&[(0, FRONT_SECTOR_THRESHOLD_MM)]).front_sector_obstacle());
    assert!(!cloud_with(&[(0, FRONT_SECTOR_THRESHOLD_MM + 1)]).front_sector_obstacle());
}
