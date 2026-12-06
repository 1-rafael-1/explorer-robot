# Bucketisation and fusion are separate post-processing operations

The COIN-D6 driver exposed one aggregation routine that fused several Spins by angle with a
median/mean and a validity gate. The flight path reads one Spin per iteration but still called
that routine with a single Spin to resample onto the 360 × 1° Cloud grid, so it paid the
multi-Spin cost for a degenerate case. The two operations are orthogonal: resampling one Spin
onto a grid, and combining several resampled Spins. Splitting them makes the live path a single
pass with an obvious cost, while multi-Spin callers compose the two operations and own the
storage between them.

**Status:** accepted.

**Considered Options**

- Keep the composite with a one-Spin fast path. Rejected: it leaves the conflated API and keeps
  two algorithms behind one call, so the fast path and the general path must be kept in step.
- Implement the composite as `fuse(bucketise(...))` inside the driver. Rejected: it needs N × B
  scratch in the driver or a hidden allocation; the caller, which knows how many Spins it holds,
  should own that storage.
- Drop fusion entirely. Rejected: it is a legitimate driver capability for the bench/radar and
  eventual publication, and dead-code elimination makes its presence free when nothing calls it.

**Decision**

- `bucketise` reduces one Spin onto a caller-chosen grid by angular containment, keeping the
  nearest valid return per bucket. It does no cross-Spin math.
- `fuse` combines several Reductions on the same grid with the configured median/mean and a
  validity ratio. Validity is counted once per Spin, not once per sample.
- The flight path calls `read_scan` + `bucketise` only; it never calls `fuse`.
- `aggregate` and `read_aggregated` are removed. Multi-Spin callers compose `bucketise` + `fuse`
  and own the N × B storage for the parts.
- Bucket and fusion parameters are separate inputs: `bucketise` takes the grid resolution,
  `fuse` takes the median/mean method and the validity ratio.
- Bucket assignment reproduces the legacy oracle's membership exactly. For each point the
  approximate bucket `floor(bearing / resolution)` is computed once, then the candidate buckets
  `approx - 1 ..= approx + 1` are tested with the same interval predicate the oracle uses:
  `bearing >= bin * resolution && bearing < bin * resolution + resolution`, evaluated in `f32`.
  The point's representative (nearest return, with the same tie-break) is written into *every*
  bucket whose interval contains it.
- The interval is inclusive on the lower edge and exclusive on the upper edge, evaluated per
  candidate bucket rather than assuming an ideal tiling. Float rounding means adjacent buckets can
  overlap or leave a sliver gap, so a point exactly on an overlap may populate **two** buckets and
  a point in a gap belongs to none — both matching the legacy oracle. `fuse` reads per-bucket
  representatives, so the same point appearing in two adjacent buckets is handled correctly.
- Equivalence to the retired aggregate is therefore exact at float boundaries, not merely up to the
  one-step index repair the earlier single-index assignment used.

**Consequences**

- The live path costs one pass over the points and has an obvious cost model: no cross-Spin
  validity gate and no reducer.
- Multi-Spin callers must provide N × B storage and keep every part on one grid; `fuse`
  debug-asserts that the parts share `len` and `resolution_deg`.
- `validity_ratio` and the median/mean become fusion-only; they no longer describe the live path.
- The radar example composes the two operations explicitly.
- ADR-0002's driver API description is amended.

**Gate outcome**

The bench (`robot/crates/hardware-tests/examples/lidar_bucketise_bench.rs`) ran on the robot
board (RP2350B, J7 LiDAR branch) in a cluttered scene, with the 1° / 360-slot Cloud grid, the
M33 DWT cycle counter at 150 MHz and 200 Spins. The retired `aggregate` cost mean 46,525,693
cycles/Spin (min 46,091,193, max 46,973,478; 311.5 % of core1). `bucketise` cost mean 55,268
cycles/Spin (min 54,985, max 59,090; 0.37 % of core1) at a measured 10.043 Hz spin rate — an
841.81× speedup — with 0 of 72,000 Cloud-slot mismatches and 0 Front Sector mismatches. The
verdict is **GO**: the problem was real and the improvement confirmed. The composite was removed
(ticket 05); the retired implementation survives only as the dev-only `lidar-legacy-oracle`
test/bench oracle.

**References**

- [ADR-0002](0002-coin-d6-async-driver.md) — the driver this splits; amended to describe
  `bucketise` + `fuse`.
- [ADR-0011](0011-no-return-is-not-clear.md) — a no-return bin is neither an obstacle nor a
  clear angle; unchanged.
- [ADR-0012](0012-one-mounting-correction.md) — one mounting correction owned by the cloud
  crate; unchanged.
- [ADR-0015](0015-lidar-only-obstacle-edges.md) — only the LiDAR raises obstacle edges;
  unchanged.
- [ADR-0029](0029-cloud-grid-wider-than-native-to-avoid-holes.md) — the 1° grid is wider than
  the native 0.9° to avoid holes; unchanged.
