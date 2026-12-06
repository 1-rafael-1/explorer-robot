//! Host-side integration tests for the post-processing stage.
//!
//! These exercise the retired-aggregate oracle's angle binning, validity gate and
//! median/mean reducers, [`coin_d6::bucketise`]'s one-scan reduction and its
//! equivalence to one-scan aggregation, plus [`coin_d6::angle_correction_deg`]'s
//! sign and magnitude. The composite `aggregate` implementation lives only in the
//! `lidar-legacy-oracle` crate; it is the frozen "before" reference here.

use core::num::NonZeroU16;

use coin_d6::{AggregationMethod, Point, Scan, angle_correction_deg, bucketise, fuse};
use lidar_legacy_oracle::{LegacyConfig, aggregate};

/// Build a [`Scan`] from a compact list of `(angle_deg, distance_mm, intensity)`
/// triples; the scan's `len` is set to the number of triples and the remaining
/// points stay zeroed. A `distance_mm` of `0` becomes a no-return (`None`).
fn build_scan(points: &[(f32, u16, u8)]) -> Scan<400> {
    let mut scan = Scan::<400>::new();
    scan.len = points.len();
    for (i, &(angle_deg, distance_mm, intensity)) in points.iter().enumerate() {
        scan.points[i] = Point {
            angle_deg,
            distance_mm: NonZeroU16::new(distance_mm),
            intensity,
        };
    }
    scan
}

/// Build a [`LegacyConfig`] with the given parameters and a 1° bin width.
/// (The general tests use 1° for clean integer bucket indices; the crate's
/// default is 0.9°, which is covered separately.)
fn config(validity_ratio: f32, method: AggregationMethod) -> LegacyConfig {
    LegacyConfig {
        validity_ratio,
        method,
        resolution_deg: 1.0,
    }
}

/// The number of output buckets for a 1° bin width.
const BINS: usize = 360;

#[test]
fn post_processing_validity_gate_emits_no_return_below_ratio() {
    let scans = [
        build_scan(&[(0.0, 100, 10)]),
        build_scan(&[(0.0, 200, 20)]),
        build_scan(&[(0.0, 0, 0)]),
        build_scan(&[(0.0, 0, 0)]),
        build_scan(&[(0.0, 0, 0)]),
    ];

    let out = aggregate::<400, BINS>(&scans, &config(0.5, AggregationMethod::Median));

    // 2/5 valid = 0.4 < 0.5, so the 0° bucket is dropped.
    assert_eq!(out.len, BINS);
    assert_eq!(out.points[0].distance_mm, None);
    assert_eq!(out.points[0].intensity, 0);
}

#[test]
fn post_processing_validity_gate_keeps_point_at_or_above_ratio() {
    let scans = [
        build_scan(&[(0.0, 100, 10)]),
        build_scan(&[(0.0, 200, 20)]),
        build_scan(&[(0.0, 300, 30)]),
        build_scan(&[(0.0, 0, 0)]),
        build_scan(&[(0.0, 0, 0)]),
    ];

    let out = aggregate::<400, BINS>(&scans, &config(0.5, AggregationMethod::Median));

    // 3/5 valid = 0.6 >= 0.5, so the 0° bucket survives with the median.
    assert_eq!(out.len, BINS);
    assert_eq!(out.points[0].distance_mm, NonZeroU16::new(200));
    assert_eq!(out.points[0].intensity, 20);
}

#[test]
fn post_processing_median_and_mean_differ() {
    let distances = [10u16, 10, 40];
    let intensities = [1u8, 1, 7];
    let scans = distances
        .iter()
        .zip(intensities)
        .map(|(&d, int)| build_scan(&[(0.0, d, int)]))
        .collect::<Vec<_>>();

    let median_out = aggregate::<400, BINS>(&scans, &config(0.5, AggregationMethod::Median));
    assert_eq!(median_out.points[0].distance_mm, NonZeroU16::new(10));
    assert_eq!(median_out.points[0].intensity, 1);

    let mean_out = aggregate::<400, BINS>(&scans, &config(0.5, AggregationMethod::Mean));
    // (10 + 10 + 40) / 3 == 20; (1 + 1 + 7) / 3 == 3.
    assert_eq!(mean_out.points[0].distance_mm, NonZeroU16::new(20));
    assert_eq!(mean_out.points[0].intensity, 3);
}

#[test]
fn post_processing_all_no_return_yields_no_return() {
    let scans = [
        build_scan(&[(0.0, 0, 0)]),
        build_scan(&[(0.0, 0, 0)]),
        build_scan(&[(0.0, 0, 0)]),
    ];

    let out = aggregate::<400, BINS>(&scans, &config(0.5, AggregationMethod::Median));

    assert_eq!(out.len, BINS);
    assert_eq!(out.points[0].distance_mm, None);
    assert_eq!(out.points[0].intensity, 0);
}

#[test]
fn post_processing_aggregate_bins_by_angle_not_index() {
    // The two scans report the 20° return at different indices (1 and 0), so
    // index-aligned aggregation would fuse 10° with 20° and corrupt both. By
    // angle, 10° and 20° land in separate buckets and are reduced correctly.
    let scans = [
        build_scan(&[(10.0, 100, 10), (20.0, 150, 15)]),
        build_scan(&[(20.0, 250, 25)]),
    ];

    let out = aggregate::<400, BINS>(&scans, &config(0.5, AggregationMethod::Median));

    // 10° bucket: only the first scan contributes (1/2 = 0.5, kept) → 100.
    assert_eq!(out.points[10].distance_mm, NonZeroU16::new(100));
    // 20° bucket: median of [150, 250].
    assert_eq!(out.points[20].distance_mm, NonZeroU16::new(200));
    // Empty buckets are no-returns.
    assert_eq!(out.points[0].distance_mm, None);
}

#[test]
fn post_processing_aggregate_sets_bucket_start_angle() {
    let scans = [build_scan(&[(10.2, 100, 10)])];

    let out = aggregate::<400, BINS>(&scans, &config(0.5, AggregationMethod::Median));

    // A point at 10.2° falls in the [10°, 11°) bucket, labelled 10° (the
    // bucket's lower edge, matching the device's native angle grid).
    assert_eq!(out.points[10].distance_mm, NonZeroU16::new(100));
    assert_eq!(out.points[10].angle_deg, 10.0);
}

#[test]
fn post_processing_default_resolution_is_native_0_9_degrees() {
    let scans = [build_scan(&[(0.9, 100, 10)])];

    // BUCKETS is 400 so the 0.9° grid (400 buckets) fits without coarsening,
    // preserving the previous capacity-bound behaviour.
    let out = aggregate::<400, 400>(&scans, &LegacyConfig::default());

    // 0.9° is the native resolution → 360 / 0.9 = 400 buckets.
    assert_eq!(out.len, 400);
    // A point at 0.9° falls in bucket 1, labelled with the native 0.9° angle.
    assert_eq!(out.points[1].distance_mm, NonZeroU16::new(100));
    assert!((out.points[1].angle_deg - 0.9).abs() < 1e-4);
    // Bucket 0 has no return below 0.9°.
    assert_eq!(out.points[0].distance_mm, None);
}

#[test]
fn post_processing_angle_correction_matches_known_distances() {
    // Positive at 1000 mm.
    assert!((angle_correction_deg(NonZeroU16::new(1000).unwrap()) - 0.191_017).abs() < 1e-4);
    // Negative at 50 mm.
    assert!((angle_correction_deg(NonZeroU16::new(50).unwrap()) - (-0.169_037)).abs() < 1e-4);
}

#[test]
fn post_processing_angle_correction_crosses_zero_at_the_zero_distance() {
    // The zero-distance constant is 90.15 mm, which a `u16` distance cannot
    // represent exactly; the nearest integers must therefore straddle zero.
    assert!(angle_correction_deg(NonZeroU16::new(90).unwrap()) < 0.0);
    assert!(angle_correction_deg(NonZeroU16::new(91).unwrap()) > 0.0);
    // Both are tiny compared with the correction's ~0.19° peak magnitude.
    assert!((angle_correction_deg(NonZeroU16::new(90).unwrap())).abs() < 0.01);
    assert!((angle_correction_deg(NonZeroU16::new(91).unwrap())).abs() < 0.01);
}

#[test]
fn post_processing_bucket_count_ceils_to_cover_full_range() {
    // A point near the end of the revolution must still land in the last bucket
    // even though the bucket width (1.9°) does not divide 360° evenly.
    let scans = [build_scan(&[(359.5, 100, 10)])];

    let out = aggregate::<400, BINS>(
        &scans,
        &LegacyConfig {
            validity_ratio: 1.0,
            method: AggregationMethod::Median,
            resolution_deg: 1.9,
        },
    );

    // 360 / 1.9 ≈ 189.47, so `ceil` produces 190 buckets (not 189).
    assert_eq!(out.len, 190);
    // 359.5° falls in the last bucket [359.1°, 361°).
    assert_eq!(out.points[189].distance_mm, NonZeroU16::new(100));
}

#[test]
fn post_processing_coarsens_when_resolution_exceeds_capacity() {
    // 0.5° would need 720 buckets, more than the 400-slot output can hold. The
    // grid is coarsened to 400 × 0.9° so the full circle is still represented.
    let scans = [build_scan(&[(300.0, 100, 10)])];

    let out = aggregate::<400, 400>(
        &scans,
        &LegacyConfig {
            validity_ratio: 1.0,
            method: AggregationMethod::Median,
            resolution_deg: 0.5,
        },
    );

    assert_eq!(out.len, 400);
    // 300° lands in bucket floor(300 / 0.9) = 333, not silently dropped.
    assert_eq!(out.points[333].distance_mm, NonZeroU16::new(100));
}

#[test]
fn post_processing_bucket_reduces_to_nearest_valid_return() {
    // Two samples in the same 1° bucket (10.1° at 150mm, 10.9° at 90mm). The
    // nearest return (90mm) is the representative, not the first sample.
    let scans = [build_scan(&[(10.1, 150, 50), (10.9, 90, 10)])];

    let out = aggregate::<400, BINS>(&scans, &config(0.5, AggregationMethod::Median));

    assert_eq!(out.points[10].distance_mm, NonZeroU16::new(90));
    assert_eq!(out.points[10].intensity, 10);
}

#[test]
fn post_processing_valid_return_not_shadowed_by_no_return() {
    // A no-return (10.1°) precedes a valid 90mm return (10.9°) in the same 1°
    // bucket. The valid return must surface, not the no-return.
    let scans = [build_scan(&[(10.1, 0, 0), (10.9, 90, 10)])];

    let out = aggregate::<400, BINS>(&scans, &config(0.5, AggregationMethod::Median));

    assert_eq!(out.points[10].distance_mm, NonZeroU16::new(90));
    assert_eq!(out.points[10].intensity, 10);
}

#[test]
fn post_processing_counts_validity_once_per_revolution() {
    // One revolution contributes two samples to the same 1° bucket; the other
    // contributes none. Validity is keyed per revolution, so 1/2 = 0.5 < 0.75
    // and the bucket must drop — even though there are two valid *samples*.
    let scans = [build_scan(&[(10.1, 90, 10), (10.9, 150, 50)]), build_scan(&[])];

    let out = aggregate::<400, BINS>(&scans, &config(0.75, AggregationMethod::Median));

    assert_eq!(out.points[10].distance_mm, None);
}

#[test]
fn post_processing_tie_break_prefers_higher_intensity() {
    // Two samples in the same bucket at equal distance (100mm), with intensities
    // 5 and 90. The tie is broken by higher intensity.
    let scans = [build_scan(&[(10.1, 100, 5), (10.9, 100, 90)])];

    let out = aggregate::<400, BINS>(&scans, &config(0.5, AggregationMethod::Median));

    assert_eq!(out.points[10].distance_mm, NonZeroU16::new(100));
    assert_eq!(out.points[10].intensity, 90);
}

/// A tiny deterministic 32-bit LCG (Numerical Recipes constants) so the
/// randomised equivalence tests need no crate dependency.
struct Lcg(u32);

impl Lcg {
    /// Advance the generator and return the next 32-bit value.
    fn next_u32(&mut self) -> u32 {
        self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        self.0
    }

    /// A bearing in `[0, 360)`.
    #[allow(clippy::cast_precision_loss)]
    fn next_angle_deg(&mut self) -> f32 {
        // The top 24 bits are exact in an `f32`, so this fraction is in `[0, 1)`.
        (self.next_u32() >> 8) as f32 / 16_777_216.0 * 360.0
    }
}

/// Build a pseudo-random scan of up to `max_points` points mixing valid returns,
/// no-returns and varied distances/intensities, to feed the equivalence oracle.
#[allow(clippy::cast_possible_truncation)]
fn random_scan(rng: &mut Lcg, max_points: usize) -> Scan<400> {
    let len = (rng.next_u32() as usize) % (max_points + 1);
    let mut scan = Scan::<400>::new();
    scan.len = len;
    for point in &mut scan.points[..len] {
        let angle_deg = rng.next_angle_deg();
        let raw = rng.next_u32();
        // About one point in eight is a no-return.
        let distance = if raw % 8 == 0 { 0 } else { (raw % 4000) as u16 + 1 };
        let intensity = (rng.next_u32() % 256) as u8;
        *point = Point {
            angle_deg,
            distance_mm: NonZeroU16::new(distance),
            intensity,
        };
    }
    scan
}

/// Assert that `bucketise` on one scan equals `aggregate` over a one-element
/// slice on the same `BUCKETS`-slot grid, comparing `len`, the recorded grid and
/// every emitted point. A validity ratio of `1.0` makes the single-scan
/// aggregation pure bucketisation (each bucket is either fully valid or fully a
/// no-return).
fn assert_matches_one_scan_aggregate_at<const BUCKETS: usize>(scan: &Scan<400>, resolution_deg: f32) {
    let bucketised = bucketise::<400, BUCKETS>(scan, resolution_deg);
    let aggregated = aggregate::<400, BUCKETS>(
        core::slice::from_ref(scan),
        &LegacyConfig {
            validity_ratio: 1.0,
            method: AggregationMethod::Median,
            resolution_deg,
        },
    );

    assert_eq!(bucketised.len, aggregated.len);
    assert_eq!(bucketised.resolution_deg, aggregated.resolution_deg);
    assert!(bucketised.len <= BUCKETS);
    for i in 0..bucketised.len {
        assert_eq!(
            bucketised.points[i].angle_deg, aggregated.points[i].angle_deg,
            "angle at {i}"
        );
        assert_eq!(
            bucketised.points[i].distance_mm, aggregated.points[i].distance_mm,
            "distance at {i}"
        );
        assert_eq!(
            bucketised.points[i].intensity, aggregated.points[i].intensity,
            "intensity at {i}"
        );
    }
}

/// The 1.0° / 360-bucket equivalence check.
fn assert_matches_one_scan_aggregate(scan: &Scan<400>, resolution_deg: f32) {
    assert_matches_one_scan_aggregate_at::<BINS>(scan, resolution_deg);
}

#[test]
fn post_processing_bucketise_keeps_nearest_valid_return() {
    // Two samples in the same 1° bucket (10.1° at 150mm, 10.9° at 90mm). The
    // nearest return (90mm) is the representative, not the first sample.
    let scan = build_scan(&[(10.1, 150, 50), (10.9, 90, 10)]);

    let out = bucketise::<400, BINS>(&scan, 1.0);

    assert_eq!(out.len, BINS);
    assert_eq!(out.points[10].distance_mm, NonZeroU16::new(90));
    assert_eq!(out.points[10].intensity, 10);
}

#[test]
fn post_processing_bucketise_distance_tie_prefers_higher_intensity() {
    // Equal distance (100mm) with intensities 5 and 90: the tie goes to the
    // higher intensity.
    let scan = build_scan(&[(10.1, 100, 5), (10.9, 100, 90)]);

    let out = bucketise::<400, BINS>(&scan, 1.0);

    assert_eq!(out.points[10].distance_mm, NonZeroU16::new(100));
    assert_eq!(out.points[10].intensity, 90);
}

#[test]
fn post_processing_bucketise_equal_distance_and_intensity_keeps_first() {
    // Two samples in the same bucket with equal distance (100mm) AND equal
    // intensity (50) at different bearings. With both values equal the output is
    // identical whichever sample is first, so the bucket's representative is
    // that distance/intensity; the code keeps the first because it replaces only
    // on a strict improvement.
    let scan = build_scan(&[(10.1, 100, 50), (10.9, 100, 50)]);

    let out = bucketise::<400, BINS>(&scan, 1.0);

    assert_eq!(out.points[10].distance_mm, NonZeroU16::new(100));
    assert_eq!(out.points[10].intensity, 50);
}

#[test]
fn post_processing_bucketise_no_return_bucket_stays_no_return() {
    // A bucket whose only sample is a no-return emits a no-return.
    let scan = build_scan(&[(10.1, 0, 0)]);

    let out = bucketise::<400, BINS>(&scan, 1.0);

    assert_eq!(out.points[10].distance_mm, None);
    assert_eq!(out.points[10].intensity, 0);
}

#[test]
fn post_processing_bucketise_valid_return_not_shadowed_by_no_return() {
    // A no-return (10.1°) precedes a valid 90mm return (10.9°) in the same 1°
    // bucket. The valid return must surface, not the no-return.
    let scan = build_scan(&[(10.1, 0, 0), (10.9, 90, 10)]);

    let out = bucketise::<400, BINS>(&scan, 1.0);

    assert_eq!(out.points[10].distance_mm, NonZeroU16::new(90));
    assert_eq!(out.points[10].intensity, 10);
}

#[test]
fn post_processing_bucketise_wraps_across_zero() {
    // A point near 360° and one near 0° land in their own buckets, not a shared
    // one.
    let scan = build_scan(&[(359.9, 111, 11), (0.1, 222, 22)]);

    let out = bucketise::<400, BINS>(&scan, 1.0);

    assert_eq!(out.points[359].distance_mm, NonZeroU16::new(111));
    assert_eq!(out.points[0].distance_mm, NonZeroU16::new(222));
}

#[test]
fn post_processing_bucketise_normalises_out_of_range_bearings() {
    // Out-of-range bearings normalise exactly as `aggregate` does: -0.1° is
    // 359.9°, and 360.1° is 0.1°.
    let scan = build_scan(&[(-0.1, 333, 33), (360.1, 444, 44)]);

    let out = bucketise::<400, BINS>(&scan, 1.0);

    assert_eq!(out.points[359].distance_mm, NonZeroU16::new(333));
    assert_eq!(out.points[0].distance_mm, NonZeroU16::new(444));
}

#[test]
fn post_processing_bucketise_sets_bucket_lower_edge_angle() {
    // 10.2° falls in the [10°, 11°) bucket, labelled with its lower edge, 10.0°.
    let scan = build_scan(&[(10.2, 100, 10)]);

    let out = bucketise::<400, BINS>(&scan, 1.0);

    assert_eq!(out.points[10].distance_mm, NonZeroU16::new(100));
    assert_eq!(out.points[10].angle_deg, 10.0);
    // Every emitted bucket carries its lower edge.
    for (bin, point) in out.points[..out.len].iter().enumerate() {
        assert_eq!(point.angle_deg, bin as f32);
    }
}

#[test]
fn post_processing_bucketise_coarsens_when_resolution_exceeds_capacity() {
    // 0.5° needs 720 buckets; with a 400-slot output the grid coarsens to
    // 400 × 0.9°, and 300° still lands in bucket floor(300 / 0.9) = 333.
    let scan = build_scan(&[(300.0, 100, 10)]);

    let out = bucketise::<400, 400>(&scan, 0.5);

    assert_eq!(out.len, 400);
    assert!((out.resolution_deg - 0.9).abs() < 1e-6);
    assert_eq!(out.points[333].distance_mm, NonZeroU16::new(100));
}

#[test]
fn post_processing_bucketise_bucket_count_ceils_to_cover_full_range() {
    // 1.9° does not divide 360°, so `ceil` produces 190 buckets and a point near
    // the end of the revolution still lands in the last one.
    let scan = build_scan(&[(359.5, 100, 10)]);

    let out = bucketise::<400, BINS>(&scan, 1.9);

    assert_eq!(out.len, 190);
    assert!((out.resolution_deg - 1.9).abs() < 1e-6);
    assert_eq!(out.points[189].distance_mm, NonZeroU16::new(100));
}

#[test]
fn post_processing_bucketise_invalid_resolution_falls_back() {
    // A non-finite, zero or negative resolution falls back to 1.0°, giving the
    // full 360-bucket grid.
    for resolution_deg in [f32::NAN, 0.0, -1.0] {
        let scan = build_scan(&[(10.2, 100, 10)]);

        let out = bucketise::<400, BINS>(&scan, resolution_deg);

        assert_eq!(out.len, BINS);
        assert!((out.resolution_deg - 1.0).abs() < 1e-6);
        assert_eq!(out.points[10].distance_mm, NonZeroU16::new(100));
    }
}

#[test]
fn post_processing_bucketise_records_effective_grid() {
    let out = bucketise::<400, BINS>(&build_scan(&[(0.0, 100, 10)]), 1.0);
    assert!((out.resolution_deg - 1.0).abs() < 1e-6);

    // An empty scan still emits the full grid of no-returns, on the recorded
    // grid — it is not an empty reduction.
    let empty = Scan::<400>::new();
    let out = bucketise::<400, BINS>(&empty, 1.0);
    assert_eq!(out.len, BINS);
    assert!((out.resolution_deg - 1.0).abs() < 1e-6);
    assert!(
        out.points[..out.len]
            .iter()
            .all(|point| point.distance_mm.is_none() && point.intensity == 0)
    );
}

#[test]
fn post_processing_aggregate_records_effective_grid() {
    let out = aggregate::<400, BINS>(
        &[build_scan(&[(0.0, 100, 10)])],
        &config(0.5, AggregationMethod::Median),
    );
    assert!((out.resolution_deg - 1.0).abs() < 1e-6);

    // Coarsening is reflected in the recorded grid.
    let out = aggregate::<400, 400>(
        &[build_scan(&[(300.0, 100, 10)])],
        &LegacyConfig {
            validity_ratio: 1.0,
            method: AggregationMethod::Median,
            resolution_deg: 0.5,
        },
    );
    assert!((out.resolution_deg - 0.9).abs() < 1e-6);
}

#[test]
fn post_processing_bucketise_matches_aggregate_for_one_scan() {
    // On deterministic pseudo-random scans, `bucketise` on one scan must equal
    // `aggregate` over a one-element slice on the same grid.
    let mut rng = Lcg(0x1234_5678);
    for _ in 0..64 {
        let scan = random_scan(&mut rng, 400);
        assert_matches_one_scan_aggregate(&scan, 1.0);
    }
}

/// A boundary-heavy scan: exact and near bucket edges, a wrap across 0°, ties,
/// no-returns mixed with valid returns.
fn boundary_scan() -> Scan<400> {
    build_scan(&[
        (0.0, 100, 5),
        (0.9, 0, 0),
        (10.0, 150, 50),
        (10.2, 150, 50),
        (10.2, 0, 9),
        (10.5, 90, 10),
        (10.9, 90, 90),
        (180.0, 400, 40),
        (359.0, 0, 0),
        (359.5, 130, 13),
        (359.9, 120, 12),
        (-0.1, 140, 14),
        (360.1, 150, 15),
    ])
}

/// An all-no-return scan: every bucket is a no-return.
fn all_none_scan() -> Scan<400> {
    build_scan(&[
        (0.0, 0, 0),
        (45.0, 0, 0),
        (90.0, 0, 0),
        (180.0, 0, 0),
        (270.0, 0, 0),
        (359.0, 0, 0),
    ])
}

#[test]
fn post_processing_bucketise_matches_aggregate_on_boundaries() {
    assert_matches_one_scan_aggregate(&boundary_scan(), 1.0);
    assert_matches_one_scan_aggregate(&all_none_scan(), 1.0);
}

#[test]
fn post_processing_bucketise_matches_aggregate_on_native_grid() {
    // 0.9° is the native grid: 400 buckets, no coarsening.
    let mut rng = Lcg(0x0000_0d09);
    for _ in 0..64 {
        let scan = random_scan(&mut rng, 400);
        assert_matches_one_scan_aggregate_at::<400>(&scan, 0.9);
    }
    assert_matches_one_scan_aggregate_at::<400>(&boundary_scan(), 0.9);
    assert_matches_one_scan_aggregate_at::<400>(&all_none_scan(), 0.9);
}

#[test]
fn post_processing_bucketise_matches_aggregate_on_nondividing_width() {
    // 1.9° does not divide 360°, so `ceil` produces 190 buckets.
    let mut rng = Lcg(0x0000_0199);
    for _ in 0..64 {
        let scan = random_scan(&mut rng, 400);
        assert_matches_one_scan_aggregate_at::<400>(&scan, 1.9);
    }
    assert_matches_one_scan_aggregate_at::<400>(&boundary_scan(), 1.9);
    assert_matches_one_scan_aggregate_at::<400>(&all_none_scan(), 1.9);
}

#[test]
fn post_processing_bucketise_matches_aggregate_on_coarsening_width() {
    // 0.5° would need 720 buckets, so a 400-slot output coarsens to 400 × 0.9°.
    let mut rng = Lcg(0x0000_0050);
    for _ in 0..64 {
        let scan = random_scan(&mut rng, 400);
        assert_matches_one_scan_aggregate_at::<400>(&scan, 0.5);
    }
    assert_matches_one_scan_aggregate_at::<400>(&boundary_scan(), 0.5);
    assert_matches_one_scan_aggregate_at::<400>(&all_none_scan(), 0.5);
}

/// The largest `f32` strictly below `value` (for the positive angles used here).
const fn next_lower_f32(value: f32) -> f32 {
    f32::from_bits(value.to_bits() - 1)
}

#[test]
fn post_processing_bucketise_matches_aggregate_at_float_overlap_boundary() {
    // At a 0.9° grid, `6 * 0.9f32` rounds *below* 5.4 while `5 * 0.9f32 + 0.9`
    // rounds above it, so the largest f32 below 5.4 lies in BOTH bucket 5
    // ([4.5, 5.4)) and bucket 6 ([5.3999996…, 6.3…)). The legacy oracle therefore
    // reports this return in two buckets; `bucketise` must write it to both.
    let bearing = next_lower_f32(5.4);
    let scan = build_scan(&[(bearing, 123, 42)]);

    let out = bucketise::<400, 400>(&scan, 0.9);
    assert_eq!(out.points[5].distance_mm, NonZeroU16::new(123), "bucket 5");
    assert_eq!(out.points[6].distance_mm, NonZeroU16::new(123), "bucket 6");
    for bin in (0..out.len).filter(|&bin| bin != 5 && bin != 6) {
        assert_eq!(out.points[bin].distance_mm, None, "unexpected return at {bin}");
    }

    assert_matches_one_scan_aggregate_at::<400>(&scan, 0.9);
}

#[test]
fn post_processing_bucketise_matches_aggregate_at_float_gap_boundary() {
    // At a 0.9° grid, bucket 9's upper edge rounds *below* 9.0 while bucket 10's
    // lower edge is exactly 9.0, leaving a sliver that no bucket covers. The
    // oracle drops a bearing there; `bucketise` must drop it too rather than
    // forcing it into a bucket.
    let bearing = next_lower_f32(9.0);
    let scan = build_scan(&[(bearing, 123, 42)]);

    let out = bucketise::<400, 400>(&scan, 0.9);
    assert!(
        out.points[..out.len].iter().all(|point| point.distance_mm.is_none()),
        "a bearing in the float gap belongs to no bucket"
    );

    assert_matches_one_scan_aggregate_at::<400>(&scan, 0.9);
}

#[test]
fn post_processing_bucketise_exact_edge_goes_to_the_upper_bucket() {
    // A bearing exactly on a shared boundary belongs to the upper bucket only:
    // `[9, 10)` excludes 10 and `[10, 11)` includes it.
    let scan = build_scan(&[(10.0, 100, 10)]);

    let out = bucketise::<400, BINS>(&scan, 1.0);
    assert_eq!(out.points[9].distance_mm, None, "lower bucket must not claim the edge");
    assert_eq!(out.points[10].distance_mm, NonZeroU16::new(100));

    assert_matches_one_scan_aggregate_at::<BINS>(&scan, 1.0);
}

#[test]
fn post_processing_bucketise_just_below_edge_stays_in_lower_bucket() {
    // One f32 below the 10° edge stays in the lower bucket: 9.999999 < 10.
    let bearing = next_lower_f32(10.0);
    let scan = build_scan(&[(bearing, 100, 10)]);

    let out = bucketise::<400, BINS>(&scan, 1.0);
    assert_eq!(out.points[9].distance_mm, NonZeroU16::new(100));
    assert_eq!(out.points[10].distance_mm, None);

    assert_matches_one_scan_aggregate_at::<BINS>(&scan, 1.0);
}

#[test]
fn post_processing_bucketise_coarsened_grid_collapses_several_native_samples() {
    // Requesting 0.5° with a 400-slot output coarsens to 400 × 0.9°, so several
    // native samples share bucket 11 ([9.9, 10.8)). The nearest valid return wins.
    let scan = build_scan(&[(10.0, 300, 30), (10.2, 150, 15), (10.4, 220, 22), (10.6, 90, 9)]);

    let out = bucketise::<400, 400>(&scan, 0.5);
    assert_eq!(out.resolution_deg, 0.9);
    assert_eq!(out.points[11].distance_mm, NonZeroU16::new(90));
    assert_eq!(out.points[11].intensity, 9);

    assert_matches_one_scan_aggregate_at::<400>(&scan, 0.5);
}

/// Assert that `fuse` over the bucketised `scans` equals `aggregate` over the
/// same scans on the same grid, comparing `len`, the recorded grid and every
/// emitted point by angle, distance and intensity.
fn assert_fuse_matches_aggregate(
    scans: &[Scan<400>],
    resolution_deg: f32,
    method: AggregationMethod,
    validity_ratio: f32,
) {
    let parts: Vec<_> = scans
        .iter()
        .map(|scan| bucketise::<400, BINS>(scan, resolution_deg))
        .collect();
    let fused = fuse::<BINS>(&parts, method, validity_ratio);
    let aggregated = aggregate::<400, BINS>(
        scans,
        &LegacyConfig {
            validity_ratio,
            method,
            resolution_deg,
        },
    );

    assert_eq!(fused.len, aggregated.len);
    assert_eq!(fused.resolution_deg, aggregated.resolution_deg);
    for i in 0..fused.len {
        assert_eq!(
            fused.points[i].angle_deg, aggregated.points[i].angle_deg,
            "angle at {i}"
        );
        assert_eq!(
            fused.points[i].distance_mm, aggregated.points[i].distance_mm,
            "distance at {i}"
        );
        assert_eq!(
            fused.points[i].intensity, aggregated.points[i].intensity,
            "intensity at {i}"
        );
    }
}

#[test]
fn post_processing_fuse_empty_parts_returns_empty_reduction() {
    let out = fuse::<BINS>(&[], AggregationMethod::Median, 0.5);

    assert_eq!(out.len, 0);
    assert_eq!(out.resolution_deg, 0.0);
    assert!(out.points.iter().all(|point| *point == Point::default()));
}

#[test]
fn post_processing_fuse_single_part_reproduces_the_part() {
    let scan = build_scan(&[
        (0.0, 100, 5),
        (10.2, 150, 50),
        (10.9, 90, 10),
        (180.0, 0, 0),
        (359.5, 130, 13),
    ]);
    let part = bucketise::<400, BINS>(&scan, 1.0);

    // A ratio of 1.0 keeps every bucket the part has a return in, and drops only
    // the buckets that are already no-returns, so `fuse` reproduces the part.
    let out = fuse::<BINS>(core::slice::from_ref(&part), AggregationMethod::Median, 1.0);

    assert_eq!(out.len, part.len);
    assert_eq!(out.resolution_deg, part.resolution_deg);
    for i in 0..part.len {
        assert_eq!(out.points[i].angle_deg, part.points[i].angle_deg, "angle at {i}");
        assert_eq!(out.points[i].distance_mm, part.points[i].distance_mm, "distance at {i}");
        assert_eq!(out.points[i].intensity, part.points[i].intensity, "intensity at {i}");
    }
}

#[test]
fn post_processing_fuse_median_and_mean_differ() {
    let distances = [10u16, 10, 40];
    let intensities = [1u8, 1, 7];
    let parts: Vec<_> = distances
        .iter()
        .zip(intensities)
        .map(|(&d, int)| bucketise::<400, BINS>(&build_scan(&[(0.0, d, int)]), 1.0))
        .collect();

    let median_out = fuse::<BINS>(&parts, AggregationMethod::Median, 0.5);
    assert_eq!(median_out.points[0].distance_mm, NonZeroU16::new(10));
    assert_eq!(median_out.points[0].intensity, 1);

    let mean_out = fuse::<BINS>(&parts, AggregationMethod::Mean, 0.5);
    // (10 + 10 + 40) / 3 == 20; (1 + 1 + 7) / 3 == 3.
    assert_eq!(mean_out.points[0].distance_mm, NonZeroU16::new(20));
    assert_eq!(mean_out.points[0].intensity, 3);
}

#[test]
fn post_processing_fuse_validity_gate_emits_no_return_below_ratio() {
    let parts: Vec<_> = [(0.0, 100, 10), (0.0, 200, 20), (0.0, 0, 0), (0.0, 0, 0), (0.0, 0, 0)]
        .iter()
        .map(|&(angle, distance, intensity)| bucketise::<400, BINS>(&build_scan(&[(angle, distance, intensity)]), 1.0))
        .collect();

    let out = fuse::<BINS>(&parts, AggregationMethod::Median, 0.5);

    // 2/5 valid = 0.4 < 0.5, so the 0° bucket is dropped.
    assert_eq!(out.len, BINS);
    assert_eq!(out.points[0].distance_mm, None);
    assert_eq!(out.points[0].intensity, 0);
}

#[test]
fn post_processing_fuse_validity_gate_keeps_point_at_or_above_ratio() {
    // Exactly at the ratio: 2 of 4 parts valid == 0.5.
    let at_ratio: Vec<_> = [(0.0, 100, 10), (0.0, 200, 20), (0.0, 0, 0), (0.0, 0, 0)]
        .iter()
        .map(|&(angle, distance, intensity)| bucketise::<400, BINS>(&build_scan(&[(angle, distance, intensity)]), 1.0))
        .collect();
    let out = fuse::<BINS>(&at_ratio, AggregationMethod::Median, 0.5);
    // Median of [100, 200] == 150; median of [10, 20] == 15.
    assert_eq!(out.points[0].distance_mm, NonZeroU16::new(150));
    assert_eq!(out.points[0].intensity, 15);

    // Above the ratio: 3 of 5 parts valid == 0.6.
    let above_ratio: Vec<_> = [(0.0, 100, 10), (0.0, 200, 20), (0.0, 300, 30), (0.0, 0, 0), (0.0, 0, 0)]
        .iter()
        .map(|&(angle, distance, intensity)| bucketise::<400, BINS>(&build_scan(&[(angle, distance, intensity)]), 1.0))
        .collect();
    let out = fuse::<BINS>(&above_ratio, AggregationMethod::Median, 0.5);
    assert_eq!(out.points[0].distance_mm, NonZeroU16::new(200));
    assert_eq!(out.points[0].intensity, 20);
}

#[test]
fn post_processing_fuse_counts_validity_once_per_revolution() {
    // One part contributes two samples to the same 1° bucket; the other
    // contributes none. Validity is keyed per part, so 1/2 = 0.5 < 0.75 and the
    // bucket must drop — even though there are two valid samples.
    let parts = [
        bucketise::<400, BINS>(&build_scan(&[(10.1, 90, 10), (10.9, 150, 50)]), 1.0),
        bucketise::<400, BINS>(&Scan::<400>::new(), 1.0),
    ];

    let out = fuse::<BINS>(&parts, AggregationMethod::Median, 0.75);

    assert_eq!(out.points[10].distance_mm, None);
}

#[cfg(debug_assertions)]
#[test]
#[should_panic]
fn post_processing_fuse_rejects_mismatched_grids() {
    let scan = build_scan(&[(0.0, 100, 10)]);

    // Same `BUCKETS = 400` so both are `Reduction<400>`, but the 1.0° grid emits
    // 360 buckets while the 0.9° grid emits 400, so the grids differ and the
    // debug assertion fires.
    let native = bucketise::<400, 400>(&scan, 0.9);
    let one_degree = bucketise::<400, 400>(&scan, 1.0);
    assert_ne!(native.len, one_degree.len);

    let _ = fuse::<400>(&[native, one_degree], AggregationMethod::Median, 0.5);
}

#[test]
fn post_processing_fuse_matches_aggregate_for_five_random_scans() {
    let mut rng = Lcg(0x0BAD_F00D);
    let methods = [AggregationMethod::Median, AggregationMethod::Mean];
    let ratios = [0.5, 0.8, 1.0];

    for _ in 0..16 {
        let scans: Vec<_> = (0..5).map(|_| random_scan(&mut rng, 400)).collect();
        for method in methods {
            for ratio in ratios {
                assert_fuse_matches_aggregate(&scans, 1.0, method, ratio);
            }
        }
    }
}

#[test]
fn post_processing_fuse_matches_aggregate_on_boundaries() {
    // A boundary-heavy set of five scans: exact and near bucket edges, a wrap
    // across 0°, distance and intensity ties, and no-returns mixed with valid
    // returns.
    let scans = [
        build_scan(&[
            (0.0, 100, 5),
            (0.9, 0, 0),
            (10.0, 150, 50),
            (10.2, 150, 50),
            (10.2, 0, 9),
            (10.5, 90, 10),
            (10.9, 90, 90),
            (180.0, 400, 40),
            (359.0, 0, 0),
            (359.5, 130, 13),
            (359.9, 120, 12),
            (-0.1, 140, 14),
            (360.1, 150, 15),
        ]),
        build_scan(&[
            (0.0, 0, 0),
            (0.9, 200, 20),
            (10.0, 151, 51),
            (10.9, 0, 0),
            (180.5, 401, 41),
            (359.5, 131, 13),
            (359.9, 0, 0),
            (0.1, 141, 14),
        ]),
        build_scan(&[
            (0.0, 101, 6),
            (10.5, 91, 11),
            (10.9, 91, 91),
            (180.0, 0, 0),
            (359.9, 121, 12),
        ]),
        build_scan(&[
            (10.2, 152, 52),
            (10.9, 92, 12),
            (180.0, 402, 42),
            (359.5, 132, 14),
            (0.0, 102, 7),
        ]),
        build_scan(&[
            (0.0, 103, 8),
            (10.0, 153, 53),
            (10.9, 93, 13),
            (180.0, 403, 43),
            (359.9, 123, 15),
        ]),
    ];

    for method in [AggregationMethod::Median, AggregationMethod::Mean] {
        for ratio in [0.5, 0.8, 1.0] {
            assert_fuse_matches_aggregate(&scans, 1.0, method, ratio);
        }
    }
}
