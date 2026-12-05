//! Post-processing: aggregates multiple revolutions into a single stable scan.
//!
//! The COIN-D6 spins continuously and reports the same nominal angle across
//! successive revolutions, but every revolution starts at whatever angle its
//! ring-start packet lands on and can contain a slightly different number of
//! points (both effects are especially pronounced while the motor is spinning
//! up). [`aggregate`] therefore reduces revolutions **by angle** — each point is
//! binned into a fixed-width angular bucket — rather than by index, so that a
//! revolution whose index-0 point sits at a different bearing cannot skew the
//! fused scan.

use core::num::NonZeroU16;

use crate::types::{AggregationConfig, AggregationMethod, Point, Reduction, Scan};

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

/// Reduce multiple revolutions to a single sanitized [`Reduction`].
///
/// The input capacity `N` bounds the native scans; the output bucket count is
/// the independent constant `BUCKETS`. A caller therefore names its own bucket
/// count rather than borrowing the scan's capacity, and a bucket count smaller
/// than the caller's slot count cannot be requested.
///
/// Each revolution is reduced **by angle**, not by index: points are assigned to
/// fixed-width angular buckets of width [`AggregationConfig::resolution_deg`],
/// and each bucket is fused independently. A point belongs to bucket `b` when
/// its (angle-corrected, wrap-normalised) bearing falls in
/// `[b * resolution, (b + 1) * resolution)`, so revolutions that start at
/// different angles are matched correctly.
///
/// Within a single revolution, when several samples land in the same bucket
/// (the grid coarser than the device's native resolution, or angle correction
/// pushing adjacent samples together), the bucket collapses to its **nearest
/// valid return** — the smallest `distance_mm` — so coarsening never hides a
/// closer obstacle. No-return samples are ignored unless the whole bucket is a
/// no-return.
///
/// For each bucket, a sample is *valid* when its `distance_mm` is `Some`. If the
/// fraction of revolutions contributing a valid sample falls below
/// [`AggregationConfig::validity_ratio`], the output point is a no-return
/// (`distance_mm == None`, `intensity == 0`); otherwise the valid distances and
/// intensities are reduced with the configured [`AggregationMethod`].
///
/// The output is a fixed grid of `min(ceil(360 / resolution), BUCKETS)` points
/// (one per bucket), sorted by bearing, with each point's angle set to its
/// bucket's lower edge (the device's native angle for that bucket). An empty
/// input slice yields an empty [`Reduction`].
#[must_use]
pub fn aggregate<const N: usize, const BUCKETS: usize>(
    scans: &[Scan<N>],
    config: &AggregationConfig,
) -> Reduction<BUCKETS> {
    if scans.is_empty() {
        return Reduction::new();
    }

    let (bins, resolution) = effective_grid::<BUCKETS>(config.resolution_deg);

    let mut out = Reduction::<BUCKETS>::new();
    out.len = bins;
    out.resolution_deg = resolution;

    for bin in 0..bins {
        let angle = bucket_angle_deg(bin, resolution);
        let (distance, intensity) = reduce_bucket(scans, bin, resolution, config);
        out.points[bin] = Point {
            angle_deg: angle,
            distance_mm: NonZeroU16::new(distance),
            intensity,
        };
    }

    out
}

/// Reduce a single scan onto a caller-chosen angular grid in one pass.
///
/// [`bucketise`] is the pure one-scan half of [`aggregate`]: it assigns each
/// point of `scan` to a bucket of `resolution_deg` and keeps the bucket's
/// nearest valid return, without the cross-scan validity gate or reducer. On a
/// single scan it produces exactly what [`aggregate`] would with the same grid
/// and a `Median` method, which is the property the equivalence tests assert.
///
/// The grid is `ceil(360 / resolution_deg)` buckets of width `resolution_deg`,
/// coarsened to `BUCKETS` buckets of width `360 / BUCKETS` when it does not fit;
/// a non-finite or non-positive resolution falls back to `1.0°`. A point belongs
/// to bucket `b` when its wrap-normalised bearing lies in
/// `[b * resolution, (b + 1) * resolution)`. Each bucket keeps the nearest valid
/// return (smallest `distance_mm`; ties broken by higher intensity, then by
/// first-in-scan order), and an empty or all-no-return bucket is a no-return.
/// Every emitted point's angle is its bucket's lower edge.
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
            let bin = bucket_index(bearing, resolution, bins);
            // A no-return in a mixed bucket is simply ignored; the bucket is a
            // no-return only when no valid sample is found.
            let Some(distance) = point.distance_mm else {
                continue;
            };
            let distance = distance.get();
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

    for (bin, point) in out.points.iter_mut().take(bins).enumerate() {
        point.angle_deg = bucket_angle_deg(bin, resolution);
    }

    out
}

/// Fuse several already-bucketised reductions into a single [`Reduction`].
///
/// [`fuse`] is the pure multi-revolution half of [`aggregate`]: each part is a
/// [`Reduction`] produced by [`bucketise`] on the **same** angular grid, and
/// `fuse` reduces them bucket by bucket. The caller owns the storage for the
/// parts, so `fuse` allocates nothing and copies no more than the output
/// [`Reduction`].
///
/// For each bucket, a part contributes a valid sample when its
/// [`Point::distance_mm`] is `Some`. Validity is counted **once per part**, not
/// per sample, so the fraction is `valid / parts.len()`. If no part is valid or
/// that fraction falls below `validity_ratio`, the bucket is a no-return
/// (`distance_mm == None`, `intensity == 0`). Otherwise the valid parts'
/// representative distances and intensities are reduced with `method` using the
/// same heap-free median/mean as [`aggregate`].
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

/// The number of angular buckets `aggregate` emits and the effective bin width.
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

/// The index of the bucket whose `[lower, upper)` interval contains `bearing`.
///
/// The division computes the bucket in one step; the interval check then repairs
/// the rare case where float rounding put the result one bucket off, so a point
/// exactly on a boundary lands in the higher bucket just as [`aggregate`]'s
/// interval test would place it. The result is clamped into `0..bins` so it can
/// always index the emitted grid.
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::cast_precision_loss
)]
fn bucket_index(bearing: f32, resolution_deg: f32, bins: usize) -> usize {
    let mut bin = libm::floorf(bearing / resolution_deg) as usize;
    let lower = bin as f32 * resolution_deg;
    if bearing < lower {
        bin = bin.saturating_sub(1);
    } else if bearing >= lower + resolution_deg {
        bin += 1;
    }
    bin.min(bins.saturating_sub(1))
}

/// The representative valid return of `scan` in bucket `bin`, if any.
///
/// Several native samples can land in one bucket when the configured grid is
/// coarser than the device's native resolution (the capacity-coarsening path)
/// or when angle correction pushes adjacent samples together. The
/// representative is the **nearest valid return** — the smallest `distance_mm`
/// — so coarsening a bucket never hides a closer obstacle. No-return samples
/// are ignored; a bucket is a no-return only when every sample in it is a
/// no-return. Distance ties are broken by higher intensity, then by
/// first-in-revolution order.
///
/// Points within a revolution are already in increasing bearing order, but the
/// array is not globally sorted because it wraps through 360°, so this does a
/// linear scan.
#[allow(clippy::cast_precision_loss)]
fn representative_at_bin<const N: usize>(scan: &Scan<N>, bin: usize, resolution_deg: f32) -> Option<(u16, u8)> {
    let lower = bin as f32 * resolution_deg;
    let upper = lower + resolution_deg;

    let mut best: Option<(u16, u8)> = None;
    for point in &scan.points[..scan.len] {
        let bearing = normalise_angle(point.angle_deg);
        if bearing < lower || bearing >= upper {
            continue;
        }
        // A no-return in a mixed bucket is simply ignored; the bucket is a
        // no-return only when no valid sample is found.
        let Some(distance) = point.distance_mm else {
            continue;
        };
        let distance = distance.get();
        match best {
            None => best = Some((distance, point.intensity)),
            Some((best_distance, best_intensity)) => {
                if distance < best_distance || (distance == best_distance && point.intensity > best_intensity) {
                    best = Some((distance, point.intensity));
                }
            }
        }
    }
    best
}

/// The representative distance (in millimetres) of `scan` in bucket `bin`, if
/// any.
///
/// `None` when the scan has no valid return in the bucket (no point, or only
/// no-returns).
fn distance_at_bin<const N: usize>(scan: &Scan<N>, bin: usize, resolution_deg: f32) -> Option<u16> {
    representative_at_bin(scan, bin, resolution_deg).map(|(distance, _)| distance)
}

/// The intensity of `scan`'s representative valid return in bucket `bin`, if
/// any.
///
/// Validity is keyed on `distance_mm.is_some()`, so a no-return point's
/// intensity is ignored even if it is non-zero.
fn intensity_at_bin<const N: usize>(scan: &Scan<N>, bin: usize, resolution_deg: f32) -> Option<u8> {
    representative_at_bin(scan, bin, resolution_deg).map(|(_, intensity)| intensity)
}

/// Reduce all revolutions at one angular bucket to a single `(distance,
/// intensity)`, applying the validity gate and the configured method.
///
/// The returned distance is raw millimetres, with `0` used internally to mean
/// "no return"; [`aggregate`] maps it back onto `Option<NonZeroU16>`.
fn reduce_bucket<const N: usize>(
    scans: &[Scan<N>],
    bin: usize,
    resolution_deg: f32,
    config: &AggregationConfig,
) -> (u16, u8) {
    let spins = scans.len();
    let valid = scans
        .iter()
        .filter(|scan| distance_at_bin(scan, bin, resolution_deg).is_some())
        .count();

    // `valid` and `spins` are tiny (bounded by the number of spins, far below
    // `f32`'s exact-integer range), so these casts are lossless.
    #[allow(clippy::cast_precision_loss)]
    let valid_fraction = (valid as f32) / (spins as f32);

    if valid == 0 || valid_fraction < config.validity_ratio {
        return (0, 0);
    }

    let distance = match config.method {
        AggregationMethod::Median => median_distance(scans, bin, resolution_deg, valid),
        AggregationMethod::Mean => mean_distance(scans, bin, resolution_deg, valid),
    };
    let intensity = match config.method {
        AggregationMethod::Median => median_intensity(scans, bin, resolution_deg, valid),
        AggregationMethod::Mean => mean_intensity(scans, bin, resolution_deg, valid),
    };

    (distance, intensity)
}

/// The median of the valid distances in bucket `bin` (reduced over `valid`
/// samples), computed with an `O(n²)` selection so the crate stays heap-free.
fn median_distance<const N: usize>(scans: &[Scan<N>], bin: usize, resolution_deg: f32, valid: usize) -> u16 {
    let upper = valid / 2;
    if valid % 2 == 1 {
        select_distance(scans, bin, resolution_deg, upper)
    } else {
        let lower = select_distance(scans, bin, resolution_deg, upper - 1);
        let upper = select_distance(scans, bin, resolution_deg, upper);
        // Both are `u16` and `lower <= upper`, so this stays in range.
        lower + (upper - lower) / 2
    }
}

/// The arithmetic mean of the valid distances in bucket `bin`, truncated to a
/// whole millimetre.
fn mean_distance<const N: usize>(scans: &[Scan<N>], bin: usize, resolution_deg: f32, valid: usize) -> u16 {
    let sum: usize = scans
        .iter()
        .filter_map(|scan| distance_at_bin(scan, bin, resolution_deg))
        .map(usize::from)
        .sum();
    // An average of `u16` values cannot exceed `u16::MAX`, so the division is
    // always in range; `unwrap_or` only guards the (unreachable) conversion
    // failure path without panicking.
    u16::try_from(sum / valid).unwrap_or(u16::MAX)
}

/// The median of the valid intensities in bucket `bin` (validity is keyed on
/// `distance_mm.is_some()`).
fn median_intensity<const N: usize>(scans: &[Scan<N>], bin: usize, resolution_deg: f32, valid: usize) -> u8 {
    let upper = valid / 2;
    if valid % 2 == 1 {
        select_intensity(scans, bin, resolution_deg, upper)
    } else {
        let lower = select_intensity(scans, bin, resolution_deg, upper - 1);
        let upper = select_intensity(scans, bin, resolution_deg, upper);
        // Both are `u8` and `lower <= upper`, so this stays in range.
        lower + (upper - lower) / 2
    }
}

/// The arithmetic mean of the valid intensities in bucket `bin`, truncated to a
/// whole intensity step.
fn mean_intensity<const N: usize>(scans: &[Scan<N>], bin: usize, resolution_deg: f32, valid: usize) -> u8 {
    let sum: usize = scans
        .iter()
        .filter_map(|scan| intensity_at_bin(scan, bin, resolution_deg))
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
/// set of valid samples, avoiding a heap allocation.
fn select_distance<const N: usize>(scans: &[Scan<N>], bin: usize, resolution_deg: f32, k: usize) -> u16 {
    for scan in scans {
        let Some(value) = distance_at_bin(scan, bin, resolution_deg) else {
            continue;
        };

        let (less, equal) = rank_distance(scans, bin, resolution_deg, value);
        if less <= k && k < less + equal {
            return value;
        }
    }
    // Unreachable: `reduce_bucket` only calls this when `valid > 0`, so at least
    // one scan has a valid distance to select.
    0
}

/// Count the valid distances in bucket `bin` that are strictly smaller than
/// (`less`) and equal to (`equal`) `value`.
fn rank_distance<const N: usize>(scans: &[Scan<N>], bin: usize, resolution_deg: f32, value: u16) -> (usize, usize) {
    let mut less = 0usize;
    let mut equal = 0usize;
    for scan in scans {
        let Some(d) = distance_at_bin(scan, bin, resolution_deg) else {
            continue;
        };
        if d < value {
            less += 1;
        } else if d == value {
            equal += 1;
        }
    }
    (less, equal)
}

/// The `k`-th smallest (0-indexed) valid intensity in bucket `bin`.
///
/// Validity is keyed on `distance_mm.is_some()` (not intensity), so an
/// intensity of zero on a valid sample is still a real value.
fn select_intensity<const N: usize>(scans: &[Scan<N>], bin: usize, resolution_deg: f32, k: usize) -> u8 {
    for scan in scans {
        let Some(value) = intensity_at_bin(scan, bin, resolution_deg) else {
            continue;
        };

        let (less, equal) = rank_intensity(scans, bin, resolution_deg, value);
        if less <= k && k < less + equal {
            return value;
        }
    }
    0
}

/// Count the valid intensities in bucket `bin` that are strictly smaller than
/// (`less`) and equal to (`equal`) `value`.
fn rank_intensity<const N: usize>(scans: &[Scan<N>], bin: usize, resolution_deg: f32, value: u8) -> (usize, usize) {
    let mut less = 0usize;
    let mut equal = 0usize;
    for scan in scans {
        let Some(v) = intensity_at_bin(scan, bin, resolution_deg) else {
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

/// Reduce all parts at one angular bucket to a single `(distance, intensity)`,
/// applying the validity gate and the configured method.
///
/// The returned distance is raw millimetres, with `0` used internally to mean
/// "no return"; [`fuse`] maps it back onto `Option<NonZeroU16>`. This mirrors
/// [`reduce_bucket`] but reads the per-part bucket representatives directly from
/// the already-bucketised [`Reduction`]s instead of rescanning raw points.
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

    let distance = match method {
        AggregationMethod::Median => fused_median_distance(parts, bin, valid),
        AggregationMethod::Mean => fused_mean_distance(parts, bin, valid),
    };
    let intensity = match method {
        AggregationMethod::Median => fused_median_intensity(parts, bin, valid),
        AggregationMethod::Mean => fused_mean_intensity(parts, bin, valid),
    };

    (distance, intensity)
}

/// The representative distance (in millimetres) of `part` in bucket `bin`, if
/// any.
///
/// `None` when the part has a no-return in the bucket, matching
/// [`distance_at_bin`] on the raw scan.
fn fused_distance_at_bin<const BUCKETS: usize>(part: &Reduction<BUCKETS>, bin: usize) -> Option<u16> {
    part.points[bin].distance_mm.map(NonZeroU16::get)
}

/// The intensity of `part`'s representative return in bucket `bin`, if any.
///
/// Validity is keyed on `distance_mm.is_some()`, exactly as in [`aggregate`], so
/// a no-return point's intensity is ignored even if it is non-zero.
fn fused_intensity_at_bin<const BUCKETS: usize>(part: &Reduction<BUCKETS>, bin: usize) -> Option<u8> {
    part.points[bin].distance_mm.map(|_| part.points[bin].intensity)
}

/// The median of the valid distances in bucket `bin` (reduced over `valid`
/// parts), computed with an `O(n²)` selection so the crate stays heap-free.
fn fused_median_distance<const BUCKETS: usize>(parts: &[Reduction<BUCKETS>], bin: usize, valid: usize) -> u16 {
    let upper = valid / 2;
    if valid % 2 == 1 {
        fused_select_distance(parts, bin, upper)
    } else {
        let lower = fused_select_distance(parts, bin, upper - 1);
        let upper = fused_select_distance(parts, bin, upper);
        // Both are `u16` and `lower <= upper`, so this stays in range.
        lower + (upper - lower) / 2
    }
}

/// The arithmetic mean of the valid distances in bucket `bin`, truncated to a
/// whole millimetre.
fn fused_mean_distance<const BUCKETS: usize>(parts: &[Reduction<BUCKETS>], bin: usize, valid: usize) -> u16 {
    let sum: usize = parts
        .iter()
        .filter_map(|part| fused_distance_at_bin(part, bin))
        .map(usize::from)
        .sum();
    // An average of `u16` values cannot exceed `u16::MAX`, so the division is
    // always in range; `unwrap_or` only guards the (unreachable) conversion
    // failure path without panicking.
    u16::try_from(sum / valid).unwrap_or(u16::MAX)
}

/// The median of the valid intensities in bucket `bin` (validity is keyed on
/// `distance_mm.is_some()`).
fn fused_median_intensity<const BUCKETS: usize>(parts: &[Reduction<BUCKETS>], bin: usize, valid: usize) -> u8 {
    let upper = valid / 2;
    if valid % 2 == 1 {
        fused_select_intensity(parts, bin, upper)
    } else {
        let lower = fused_select_intensity(parts, bin, upper - 1);
        let upper = fused_select_intensity(parts, bin, upper);
        // Both are `u8` and `lower <= upper`, so this stays in range.
        lower + (upper - lower) / 2
    }
}

/// The arithmetic mean of the valid intensities in bucket `bin`, truncated to a
/// whole intensity step.
fn fused_mean_intensity<const BUCKETS: usize>(parts: &[Reduction<BUCKETS>], bin: usize, valid: usize) -> u8 {
    let sum: usize = parts
        .iter()
        .filter_map(|part| fused_intensity_at_bin(part, bin))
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
fn fused_select_distance<const BUCKETS: usize>(parts: &[Reduction<BUCKETS>], bin: usize, k: usize) -> u16 {
    for part in parts {
        let Some(value) = fused_distance_at_bin(part, bin) else {
            continue;
        };

        let (less, equal) = fused_rank_distance(parts, bin, value);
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
fn fused_rank_distance<const BUCKETS: usize>(parts: &[Reduction<BUCKETS>], bin: usize, value: u16) -> (usize, usize) {
    let mut less = 0usize;
    let mut equal = 0usize;
    for part in parts {
        let Some(distance) = fused_distance_at_bin(part, bin) else {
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
fn fused_select_intensity<const BUCKETS: usize>(parts: &[Reduction<BUCKETS>], bin: usize, k: usize) -> u8 {
    for part in parts {
        let Some(value) = fused_intensity_at_bin(part, bin) else {
            continue;
        };

        let (less, equal) = fused_rank_intensity(parts, bin, value);
        if less <= k && k < less + equal {
            return value;
        }
    }
    0
}

/// Count the valid intensities in bucket `bin` that are strictly smaller than
/// (`less`) and equal to (`equal`) `value`.
fn fused_rank_intensity<const BUCKETS: usize>(parts: &[Reduction<BUCKETS>], bin: usize, value: u8) -> (usize, usize) {
    let mut less = 0usize;
    let mut equal = 0usize;
    for part in parts {
        let Some(v) = fused_intensity_at_bin(part, bin) else {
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
