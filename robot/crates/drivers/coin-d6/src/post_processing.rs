//! Post-processing: reduce one Spin onto an angular grid and fuse several.
//!
//! The COIN-D6 spins continuously and reports the same nominal angle across
//! successive revolutions, but every revolution starts at whatever angle its
//! ring-start packet lands on and can contain a slightly different number of
//! points (both effects are especially pronounced while the motor is spinning
//! up). Two pure operations cover that shape:
//!
//! - [`bucketise`] reduces a **single** [`Scan`] onto a fixed-width angular grid
//!   in one pass, keeping each bucket's nearest valid return. The live firmware
//!   path calls this once per Spin.
//! - [`fuse`] combines several already-bucketised [`Reduction`]s that share a
//!   grid, applying a validity gate and a median/mean reducer across them. A
//!   multi-Spin caller bucketises each Spin into an array it owns, then fuses.
//!
//! The retired one-call composite aggregation is preserved, frozen, as the
//! `lidar-legacy-oracle` test/bench oracle; it is not part of this driver.

use core::num::NonZeroU16;

use crate::types::{AggregationMethod, Point, Reduction, Scan};

/// Numerator constant of the vendor's distance-dependent angle correction.
pub const ANGLE_CORRECTION_COEFF: f32 = 19.16;

/// Zero-distance constant (mm) of the vendor's angle correction.
pub const ANGLE_CORRECTION_ZERO_MM: f32 = 90.15;

/// The vendor's distance-dependent angle correction, in degrees.
///
/// Transcribed verbatim from the vendor SDK:
/// `atan(19.16 * (d - 90.15) / (90.15 * d))`, added directly as degrees.
///
/// The `atan` result is *not* converted from radians to degrees — the vendor
/// treats the raw `atan` output as a degree offset, so this quirk is preserved
/// verbatim. Takes a [`NonZeroU16`] because a no-return point (`None`) has no
/// meaningful correction.
#[must_use]
pub fn angle_correction_deg(distance_mm: NonZeroU16) -> f32 {
    let d = f32::from(distance_mm.get());
    libm::atanf(ANGLE_CORRECTION_COEFF * (d - ANGLE_CORRECTION_ZERO_MM) / (ANGLE_CORRECTION_ZERO_MM * d))
}

/// Reduce a single scan onto a caller-chosen angular grid in one pass.
///
/// [`bucketise`] assigns each point of `scan` to a bucket of `resolution_deg` and
/// keeps the bucket's nearest valid return, without the cross-Spin validity gate
/// or reducer that [`fuse`] applies. On a single scan it produces exactly what
/// the retired composite aggregation did with the same grid and a `Median`
/// method, which is the property the equivalence tests assert against the oracle.
///
/// The grid is `ceil(360 / resolution_deg)` buckets of width `resolution_deg`,
/// coarsened to `BUCKETS` buckets of width `360 / BUCKETS` when it does not fit;
/// a non-finite or non-positive resolution falls back to `1.0°`. A point belongs
/// to bucket `b` when its wrap-normalised bearing lies in
/// `[b * resolution, (b + 1) * resolution)`, evaluated with the same per-bucket
/// interval the legacy oracle uses. That interval is not guaranteed to tile
/// `[0, 360)` exactly in float arithmetic: adjacent buckets can overlap or leave
/// a sliver gap, so a point on an overlap is written into **both** buckets and a
/// point in a gap is dropped — exactly as the oracle places it. Each bucket keeps
/// the nearest valid return (smallest `distance_mm`; ties broken by higher
/// intensity, then by first-in-scan order), and an empty or all-no-return bucket
/// is a no-return. Every emitted point's angle is its bucket's lower edge.
///
/// The output always has `len == bins` (the number of emitted buckets); points
/// beyond `len` remain default. An empty scan therefore yields `bins` no-return
/// buckets rather than an empty [`Reduction`]. [`Reduction::resolution_deg`]
/// records the effective grid width.
///
/// This is allocation- and heap-free: it writes directly into the output grid,
/// with no scratch buffer.
#[must_use]
pub fn bucketise<const N: usize, const BUCKETS: usize>(scan: &Scan<N>, resolution_deg: f32) -> Reduction<BUCKETS> {
    let (bins, resolution) = effective_grid::<BUCKETS>(resolution_deg);

    let mut out = Reduction::<BUCKETS>::new();
    out.len = bins;
    out.resolution_deg = resolution;

    // The output points double as the per-bucket accumulator: a default point
    // has `distance_mm == None`, so the first valid return always takes the
    // slot and later ones only replace it when closer (or an equal distance
    // with a higher intensity).
    if bins != 0 {
        for point in &scan.points[..scan.len] {
            let bearing = normalise_angle(point.angle_deg);
            // A no-return in a mixed bucket is simply ignored; the bucket is a
            // no-return only when no valid sample is found.
            let Some(distance) = point.distance_mm else {
                continue;
            };
            let distance = distance.get();

            // Float rounding makes `floor(bearing / resolution)` disagree with
            // the oracle's `bin * resolution` interval at bin edges, so test the
            // neighbouring candidates and write into every bucket whose interval
            // actually contains the bearing. A point on an overlap lands in two
            // buckets, matching the legacy oracle.
            let approx = approximate_bucket(bearing, resolution);
            let start = approx.saturating_sub(1);
            let end = approx.saturating_add(2).min(bins);
            for bin in start..end {
                if !bucket_contains(bearing, bin, resolution) {
                    continue;
                }
                let slot = &mut out.points[bin];
                let replace = slot.distance_mm.is_none_or(|current| {
                    let current = current.get();
                    distance < current || (distance == current && point.intensity > slot.intensity)
                });
                if replace {
                    slot.distance_mm = NonZeroU16::new(distance);
                    slot.intensity = point.intensity;
                }
            }
        }
    }

    for (bin, point) in out.points.iter_mut().take(bins).enumerate() {
        point.angle_deg = bucket_angle_deg(bin, resolution);
    }

    out
}

/// Fuse several already-bucketised reductions into a single [`Reduction`].
///
/// [`fuse`] reduces several already-bucketised reductions bucket by bucket,
/// applying a cross-Spin validity gate and a median/mean reducer. Each part is a
/// [`Reduction`] produced by [`bucketise`] on the **same** angular grid. The
/// caller owns the storage for the parts, so `fuse` allocates nothing and copies
/// no more than the output [`Reduction`].
///
/// For each bucket, a part contributes a valid sample when its
/// [`Point::distance_mm`] is `Some`. Validity is counted **once per part**, not
/// per sample, so the fraction is `valid / parts.len()`. If no part is valid or
/// that fraction falls below `validity_ratio`, the bucket is a no-return
/// (`distance_mm == None`, `intensity == 0`). Otherwise the valid parts'
/// representative distances and intensities are reduced with `method` using the
/// same heap-free median/mean the retired composite used.
///
/// Every part must lie on the same grid: they must share the same `len` and
/// `resolution_deg` as `parts[0]`. This is checked with a debug assertion rather
/// than silently fusing mismatched grids. The output carries `parts[0]`'s `len`
/// and `resolution_deg`, each emitted point's angle is that bucket's angle from
/// `parts[0]`, and points beyond `len` remain default. An empty `parts` slice
/// yields an empty [`Reduction`].
#[must_use]
pub fn fuse<const BUCKETS: usize>(
    parts: &[Reduction<BUCKETS>],
    method: AggregationMethod,
    validity_ratio: f32,
) -> Reduction<BUCKETS> {
    let Some(first) = parts.first() else {
        return Reduction::new();
    };

    debug_assert!(
        parts
            .iter()
            .all(|part| part.len == first.len && part.resolution_deg.to_bits() == first.resolution_deg.to_bits()),
        "fuse requires every part to share the same grid (matching len and resolution_deg)",
    );

    let bins = first.len;

    let mut out = Reduction::<BUCKETS>::new();
    out.len = bins;
    out.resolution_deg = first.resolution_deg;

    for bin in 0..bins {
        let (distance, intensity) = reduce_fused_bin(parts, bin, method, validity_ratio);
        out.points[bin] = Point {
            angle_deg: first.points[bin].angle_deg,
            distance_mm: NonZeroU16::new(distance),
            intensity,
        };
    }

    out
}

/// The number of angular buckets [`bucketise`] emits and the effective bin width.
///
/// `ceil(360 / resolution)` buckets are used when they fit within `BUCKETS`. If
/// that exceeds `BUCKETS`, the grid is coarsened to `BUCKETS` buckets of width
/// `360 / BUCKETS` so the full `[0, 360)` range is still represented rather than
/// silently dropping higher-angle points.
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::cast_precision_loss
)]
fn effective_grid<const BUCKETS: usize>(resolution_deg: f32) -> (usize, f32) {
    let resolution = sanitise_resolution(resolution_deg);
    let exact_bins = libm::ceilf(360.0 / resolution);
    if exact_bins <= BUCKETS as f32 {
        (exact_bins as usize, resolution)
    } else {
        (BUCKETS, 360.0 / BUCKETS as f32)
    }
}

/// The representative bearing of bucket `bin`, in degrees.
///
/// Uses the bucket's lower edge so the output grid lines up with the device's
/// native angles (`0°, 0.9°, 1.8°, …`) rather than an arbitrary half-bin
/// offset.
#[allow(clippy::cast_precision_loss)]
fn bucket_angle_deg(bin: usize, resolution_deg: f32) -> f32 {
    bin as f32 * resolution_deg
}

/// Coerce an angle into `[0, 360)`.
///
/// Angle correction can push a bearing just past 360° or just below 0°, so
/// binning must normalise before deciding which bucket a point lands in. The
/// `%` operator matches `rem_euclid(360.0)` here because the input is always
/// within one correction step of the valid range.
pub(crate) fn normalise_angle(angle_deg: f32) -> f32 {
    let wrapped = angle_deg % 360.0;
    if wrapped < 0.0 { wrapped + 360.0 } else { wrapped }
}

/// The approximate bucket of `bearing`: `floor(bearing / resolution_deg)`.
///
/// This is only a starting point. Float rounding means the exact bucket can be
/// one lower or one higher, so [`bucketise`] tests the neighbouring candidates
/// with [`bucket_contains`].
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::cast_precision_loss
)]
fn approximate_bucket(bearing: f32, resolution_deg: f32) -> usize {
    libm::floorf(bearing / resolution_deg) as usize
}

/// Whether bucket `bin`'s `[lower, upper)` interval contains `bearing`.
///
/// This mirrors the legacy oracle exactly: `lower = bin * resolution` and
/// `upper = lower + resolution`, evaluated in `f32`, so it reproduces the
/// oracle's boundary behaviour instead of an idealised tiling.
#[allow(clippy::cast_precision_loss)]
fn bucket_contains(bearing: f32, bin: usize, resolution_deg: f32) -> bool {
    let lower = bin as f32 * resolution_deg;
    bearing >= lower && bearing < lower + resolution_deg
}

/// Reduce all parts at one angular bucket to a single `(distance, intensity)`,
/// applying the validity gate and the configured method.
///
/// The returned distance is raw millimetres, with `0` used internally to mean
/// "no return"; [`fuse`] maps it back onto `Option<NonZeroU16>`. This reads the
/// per-part bucket representatives directly from the already-bucketised
/// [`Reduction`]s instead of rescanning raw points.
fn reduce_fused_bin<const BUCKETS: usize>(
    parts: &[Reduction<BUCKETS>],
    bin: usize,
    method: AggregationMethod,
    validity_ratio: f32,
) -> (u16, u8) {
    let valid = parts
        .iter()
        .filter(|part| part.points[bin].distance_mm.is_some())
        .count();

    // `valid` and `parts.len()` are tiny (bounded by the number of parts, far
    // below `f32`'s exact-integer range), so these casts are lossless.
    #[allow(clippy::cast_precision_loss)]
    let valid_fraction = (valid as f32) / (parts.len() as f32);

    if valid == 0 || valid_fraction < validity_ratio {
        return (0, 0);
    }

    let (distance, intensity) = match method {
        AggregationMethod::Median => (
            median_part_distance(parts, bin, valid),
            median_part_intensity(parts, bin, valid),
        ),
        AggregationMethod::Mean => (
            mean_part_distance(parts, bin, valid),
            mean_part_intensity(parts, bin, valid),
        ),
    };

    (distance, intensity)
}

/// The representative distance (in millimetres) of `part` in bucket `bin`, if
/// any.
///
/// `None` when the part has a no-return in the bucket, matching how a no-return
/// bucket in a raw scan behaves.
fn part_distance_at_bin<const BUCKETS: usize>(part: &Reduction<BUCKETS>, bin: usize) -> Option<u16> {
    part.points[bin].distance_mm.map(NonZeroU16::get)
}

/// The intensity of `part`'s representative return in bucket `bin`, if any.
///
/// Validity is keyed on `distance_mm.is_some()`, exactly as in [`bucketise`], so
/// a no-return point's intensity is ignored even if it is non-zero.
fn part_intensity_at_bin<const BUCKETS: usize>(part: &Reduction<BUCKETS>, bin: usize) -> Option<u8> {
    part.points[bin].distance_mm.map(|_| part.points[bin].intensity)
}

/// The median of the valid distances in bucket `bin` (reduced over `valid`
/// parts), computed with an `O(n²)` selection so the crate stays heap-free.
fn median_part_distance<const BUCKETS: usize>(parts: &[Reduction<BUCKETS>], bin: usize, valid: usize) -> u16 {
    let upper = valid / 2;
    if valid % 2 == 1 {
        select_part_distance(parts, bin, upper)
    } else {
        let lower = select_part_distance(parts, bin, upper - 1);
        let upper = select_part_distance(parts, bin, upper);
        // Both are `u16` and `lower <= upper`, so this stays in range.
        lower + (upper - lower) / 2
    }
}

/// The arithmetic mean of the valid distances in bucket `bin`, truncated to a
/// whole millimetre.
fn mean_part_distance<const BUCKETS: usize>(parts: &[Reduction<BUCKETS>], bin: usize, valid: usize) -> u16 {
    let sum: usize = parts
        .iter()
        .filter_map(|part| part_distance_at_bin(part, bin))
        .map(usize::from)
        .sum();
    // An average of `u16` values cannot exceed `u16::MAX`, so the division is
    // always in range; `unwrap_or` only guards the (unreachable) conversion
    // failure path without panicking.
    u16::try_from(sum / valid).unwrap_or(u16::MAX)
}

/// The median of the valid intensities in bucket `bin` (validity is keyed on
/// `distance_mm.is_some()`).
fn median_part_intensity<const BUCKETS: usize>(parts: &[Reduction<BUCKETS>], bin: usize, valid: usize) -> u8 {
    let upper = valid / 2;
    if valid % 2 == 1 {
        select_part_intensity(parts, bin, upper)
    } else {
        let lower = select_part_intensity(parts, bin, upper - 1);
        let upper = select_part_intensity(parts, bin, upper);
        // Both are `u8` and `lower <= upper`, so this stays in range.
        lower + (upper - lower) / 2
    }
}

/// The arithmetic mean of the valid intensities in bucket `bin`, truncated to a
/// whole intensity step.
fn mean_part_intensity<const BUCKETS: usize>(parts: &[Reduction<BUCKETS>], bin: usize, valid: usize) -> u8 {
    let sum: usize = parts
        .iter()
        .filter_map(|part| part_intensity_at_bin(part, bin))
        .map(usize::from)
        .sum();
    // An average of `u8` values cannot exceed `u8::MAX`, so the division is
    // always in range; `unwrap_or` only guards the (unreachable) conversion
    // failure path without panicking.
    u8::try_from(sum / valid).unwrap_or(u8::MAX)
}

/// The `k`-th smallest (0-indexed) valid distance in bucket `bin`.
///
/// Selection by counting: for each candidate distance, count how many valid
/// distances are strictly smaller and how many are equal; the first candidate
/// whose rank bracket contains `k` is the answer. This is `O(n²)` over the small
/// set of valid parts, avoiding a heap allocation.
fn select_part_distance<const BUCKETS: usize>(parts: &[Reduction<BUCKETS>], bin: usize, k: usize) -> u16 {
    for part in parts {
        let Some(value) = part_distance_at_bin(part, bin) else {
            continue;
        };

        let (less, equal) = rank_part_distance(parts, bin, value);
        if less <= k && k < less + equal {
            return value;
        }
    }
    // Unreachable: the caller only invokes selection when `valid > 0`, so at
    // least one part has a valid distance to select.
    0
}

/// Count the valid distances in bucket `bin` that are strictly smaller than
/// (`less`) and equal to (`equal`) `value`.
fn rank_part_distance<const BUCKETS: usize>(parts: &[Reduction<BUCKETS>], bin: usize, value: u16) -> (usize, usize) {
    let mut less = 0usize;
    let mut equal = 0usize;
    for part in parts {
        let Some(distance) = part_distance_at_bin(part, bin) else {
            continue;
        };
        if distance < value {
            less += 1;
        } else if distance == value {
            equal += 1;
        }
    }
    (less, equal)
}

/// The `k`-th smallest (0-indexed) valid intensity in bucket `bin`.
///
/// Validity is keyed on `distance_mm.is_some()` (not intensity), so an
/// intensity of zero on a valid sample is still a real value.
fn select_part_intensity<const BUCKETS: usize>(parts: &[Reduction<BUCKETS>], bin: usize, k: usize) -> u8 {
    for part in parts {
        let Some(value) = part_intensity_at_bin(part, bin) else {
            continue;
        };

        let (less, equal) = rank_part_intensity(parts, bin, value);
        if less <= k && k < less + equal {
            return value;
        }
    }
    0
}

/// Count the valid intensities in bucket `bin` that are strictly smaller than
/// (`less`) and equal to (`equal`) `value`.
fn rank_part_intensity<const BUCKETS: usize>(parts: &[Reduction<BUCKETS>], bin: usize, value: u8) -> (usize, usize) {
    let mut less = 0usize;
    let mut equal = 0usize;
    for part in parts {
        let Some(v) = part_intensity_at_bin(part, bin) else {
            continue;
        };
        if v < value {
            less += 1;
        } else if v == value {
            equal += 1;
        }
    }
    (less, equal)
}

/// Coerce the configured bucket width to a safe, positive, finite value.
fn sanitise_resolution(resolution_deg: f32) -> f32 {
    if resolution_deg.is_finite() && resolution_deg > 0.0 {
        resolution_deg
    } else {
        1.0
    }
}
