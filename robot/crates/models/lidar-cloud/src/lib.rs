//! Firmware-side `LiDAR` cloud boundary.
//!
//! This crate is the one place the COIN-D6 driver's millimetre scan becomes the
//! firmware's point cloud, and the one place the obstacle rule is defined. It is
//! `#![no_std]` and HAL-free so it can run on the robot's second core and be
//! exercised by host tests.
//!
//! # The cloud
//!
//! A [`Cloud`] is [`SLOTS`] one-degree bins of an optional distance in
//! millimetres. Slot `0` is dead ahead and increasing slots run clockwise,
//! matching the bench radar example (ADR-0012). A bin with no valid return is
//! `None` — never a distance. Each slot is an [`Option<RangeMm>`], where
//! [`RangeMm`] stores `mm + 1` in a `NonZeroU16`: the niche keeps the slot two
//! bytes (a `Cloud` is 728 B) while 0 mm remains a valid return and `None` is
//! the explicit no-return state (ADR-0071).
//!
//! The angular reduction itself is **not new code**: [`Cloud::from_reduction`]
//! maps the driver's by-angle [`Reduction`] — produced by the firmware at a
//! one-degree bucket — into the grid, so the driver's nearest-valid-return rule
//! *is* the grid. The native scan type never reaches this crate.
//!
//! # No return is not clear
//!
//! A missing return is not an obstacle (it cannot phantom-brake the robot) and
//! it is not a clear angle either (a blind spot must never extend a navigable
//! gap). [`front_sector_obstacle`] ignores `None`; [`is_clear`] treats it as
//! **not** clear. The two give deliberately opposite answers to the same input.

#![no_std]
#![warn(missing_docs)]

use core::num::NonZeroU16;

use coin_d6::Reduction;

/// Number of one-degree slots in a [`Cloud`].
pub const SLOTS: usize = 360;

/// Angular width of one [`Cloud`] slot, in degrees.
///
/// The cloud is a one-degree grid, so this is also the reduction resolution a
/// caller must reduce scans onto before [`Cloud::from_reduction`]. Reducing onto
/// any other grid would place returns in buckets that do not match the slot
/// convention, so the grid has this one home rather than being restated at each
/// call site. [`SLOTS`] slots of this width cover the full circle.
///
/// The width is deliberately *wider* than the sensor's native 0.9° spacing
/// (ADR-0002): a grid at or under the sample spacing leaves slots with no sample
/// as the rotor drifts through its settle band, and an empty slot is
/// indistinguishable from a measured no-return (ADR-0011). At 1.0° a slot is
/// normally sampled, so a `None` slot usually means "measured, no return" rather
/// than an unsampled hole — though per-point angle correction can still spread
/// adjacent returns past a boundary and leave a slot empty. See ADR-0029.
pub const SLOT_WIDTH_DEG: f32 = 1.0;

/// The COIN-D6's mounting rotation, in degrees.
///
/// The sensor's native bearings are rotated by this to bring slot `0` to dead
/// ahead. This is the single place the mounting rotation is applied: the radar
/// widget plots the neutral slot order and carries no correction of its own
/// (ADR-0012). Confirm on the robot when the `LiDAR` is mounted.
pub const MOUNTING_OFFSET_DEG: f32 = 180.0;

/// Centre of the Front Sector, in degrees relative to dead ahead.
pub const FRONT_SECTOR_CENTRE_DEG: f32 = 0.0;

/// Half-angle of the Front Sector, in degrees. The stop test sweeps
/// ±this about [`FRONT_SECTOR_CENTRE_DEG`].
pub const FRONT_SECTOR_HALF_ANGLE_DEG: f32 = 45.0;

/// Distance at or below which a return inside the Front Sector is an obstacle,
/// in millimetres.
pub const FRONT_SECTOR_THRESHOLD_MM: u16 = 300;

/// A distance in whole millimetres stored as `mm + 1` in a `NonZeroU16`.
///
/// The offset keeps the non-zero niche, so an `Option<RangeMm>` is two bytes,
/// while `0 mm` remains a valid distance and `None` is the no-return state. The
/// representable range is `0..=65,534 mm`; 65,535 saturates to 65,534 so a real
/// return can never collide with the wire no-return sentinel (ADR-0071).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct RangeMm(NonZeroU16);

impl RangeMm {
    /// The largest distance representable, in millimetres.
    pub const MAX_MM: u16 = 65_534;

    /// Build from a distance in whole millimetres, saturating at [`RangeMm::MAX_MM`].
    ///
    /// `65,535` would need `65,536` stored and does not fit, so it saturates to
    /// `65,534`. The sensor's range is far below that.
    #[must_use]
    pub const fn from_mm(mm: u16) -> Self {
        let stored = mm.saturating_add(1);
        match NonZeroU16::new(stored) {
            Some(stored) => Self(stored),
            // `stored` is at least 1, so this arm is unreachable; it avoids
            // `unwrap`/`expect` in `no_std`.
            None => Self(NonZeroU16::MIN),
        }
    }

    /// The distance in whole millimetres.
    #[must_use]
    pub const fn mm(self) -> u16 {
        self.0.get() - 1
    }
}

/// A 360-slot, one-degree `LiDAR` point cloud in millimetres.
///
/// Slot `0` is dead ahead; increasing slots run clockwise. A slot is
/// `None` when the sensor measured no valid return at that bearing.
#[derive(Debug, Clone)]
pub struct Cloud {
    /// Distance per slot in millimetres; `None` is no return.
    distances_mm: [Option<RangeMm>; SLOTS],
    /// Monotonically increasing scan sequence number.
    sequence: u64,
}

impl Cloud {
    /// Build a cloud directly from per-slot distances, in millimetres.
    ///
    /// This is for known-geometry clouds: the crate's host tests build fixed
    /// scenes with it, since [`Cloud::from_reduction`] only accepts a real driver
    /// reduction. Real scans go through [`Cloud::from_reduction`]. `Some(0)` is
    /// a valid zero-distance return; `None` is no return.
    #[must_use]
    pub const fn from_slots(distances_mm: [Option<u16>; SLOTS], sequence: u64) -> Self {
        let mut distances_mm_range = [None; SLOTS];
        let mut slot = 0;
        while slot < SLOTS {
            distances_mm_range[slot] = match distances_mm[slot] {
                Some(mm) => Some(RangeMm::from_mm(mm)),
                None => None,
            };
            slot += 1;
        }
        Self {
            distances_mm: distances_mm_range,
            sequence,
        }
    }

    /// Map a by-angle reduction into a cloud, applying the mounting offset.
    ///
    /// `reduction` is the driver's [`Reduction`] over a one-degree bucket,
    /// produced by the firmware as the grid the robot reasons in. Each bucket's
    /// millimetres are copied straight into the cloud; the driver's `None` is a
    /// no-return and `65,535 mm` saturates to `65,534`. Native bearing `b` lands
    /// in slot `(b - MOUNTING_OFFSET_DEG)` so slot zero is dead ahead; read the
    /// other way, slot `slot` reads native bucket
    /// `(slot + MOUNTING_OFFSET_DEG) mod SLOTS`.
    ///
    /// The bucket count is [`SLOTS`] by construction, so a mismatch is a compile
    /// error rather than a panic. A bucket past the reduction's emitted grid
    /// (`len`) degrades to a no-return rather than being read as default data.
    #[must_use]
    #[allow(
        clippy::cast_precision_loss,
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss
    )]
    pub fn from_reduction(reduction: &Reduction<SLOTS>, sequence: u64) -> Self {
        let mut distances_mm = [None; SLOTS];
        for (slot, out) in distances_mm.iter_mut().enumerate() {
            // `slot` and the offset are both within a few hundred, so the cast
            // to `f32` is exact. `f32::round` is unavailable in `no_std`, so add
            // a half and truncate; the result is in `0..360`.
            let native = normalise_angle(slot as f32 + MOUNTING_OFFSET_DEG) + 0.5;
            let native = native as usize % SLOTS;
            if native < reduction.len
                && let Some(distance_mm) = reduction.points[native].distance_mm
            {
                *out = Some(RangeMm::from_mm(distance_mm.get()));
            }
        }

        Self { distances_mm, sequence }
    }

    /// The distance in slot `slot`, in millimetres, or `None` for no return.
    ///
    /// Returns `None` for an out-of-range slot as well as for a missing return.
    /// `Some(0)` is a real zero-distance return.
    #[must_use]
    pub fn distance_mm(&self, slot: usize) -> Option<u16> {
        self.distances_mm.get(slot).copied().flatten().map(RangeMm::mm)
    }

    /// The scan sequence number this cloud was published with.
    #[must_use]
    pub const fn sequence(&self) -> u64 {
        self.sequence
    }

    /// Whether this cloud reports an obstacle in the robot's Front Sector.
    ///
    /// Uses the named [`FRONT_SECTOR_CENTRE_DEG`],
    /// [`FRONT_SECTOR_HALF_ANGLE_DEG`] and [`FRONT_SECTOR_THRESHOLD_MM`]; the
    /// rule itself is [`front_sector_obstacle`].
    #[must_use]
    pub fn front_sector_obstacle(&self) -> bool {
        front_sector_obstacle(
            self,
            FRONT_SECTOR_CENTRE_DEG,
            FRONT_SECTOR_HALF_ANGLE_DEG,
            FRONT_SECTOR_THRESHOLD_MM,
        )
    }
}

impl Default for Cloud {
    /// A cloud with every slot a no-return and sequence `0`.
    fn default() -> Self {
        Self {
            distances_mm: [None; SLOTS],
            sequence: 0,
        }
    }
}

/// Whether a forward cone about `centre_deg` contains a return at or below
/// `threshold_mm`.
///
/// This is the single source of truth for the Coast-and-Avoid stop rule. It
/// sweeps the closed angular window `centre_deg ± half_angle_deg`, including
/// both boundary angles, and reports an obstacle for any slot whose distance is
/// `Some(d)` with `d <= threshold_mm`.
///
/// A missing return (`None`) is **not** an obstacle: a dropout cannot
/// phantom-brake the robot. See [`is_clear`] for the deliberately opposite
/// reading gap selection uses.
#[must_use]
#[allow(clippy::cast_precision_loss)]
pub fn front_sector_obstacle(cloud: &Cloud, centre_deg: f32, half_angle_deg: f32, threshold_mm: u16) -> bool {
    let centre = normalise_angle(centre_deg);
    let half = half_angle_deg.abs();

    for (slot, distance) in cloud.distances_mm.iter().enumerate() {
        // Signed angular offset from the centre, in (-180, 180], so a cone that
        // straddles 0° needs no special case.
        let bearing = slot as f32;
        let offset = normalise_angle(bearing - centre + 180.0) - 180.0;
        if offset.abs() > half {
            continue;
        }
        if let Some(distance) = distance
            && distance.mm() <= threshold_mm
        {
            return true;
        }
    }

    false
}

/// Coerce an angle into `[0, 360)`.
///
/// `f32` has no `rem_euclid` in `no_std`, so the wrap is done explicitly.
fn normalise_angle(angle_deg: f32) -> f32 {
    let wrapped = angle_deg % 360.0;
    if wrapped < 0.0 { wrapped + 360.0 } else { wrapped }
}

/// Whether a slot's distance is a clear angle at `threshold_mm`.
///
/// A return farther than the threshold is clear; a return at or below it is an
/// obstacle; a missing return (`None`) is **not** clear. The `LiDAR` returns no
/// reading for a black or specular surface as readily as for open space, so
/// "clear" must mean "we actually measured past it".
#[must_use]
pub const fn is_clear(distance_mm: Option<u16>, threshold_mm: u16) -> bool {
    matches!(distance_mm, Some(distance) if distance > threshold_mm)
}
