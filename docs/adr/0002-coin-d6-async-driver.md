# COIN-D6 360° LiDAR: hand-rolled async driver

The COIN-D6 360° spinning dToF LiDAR streams a continuous point cloud over
UART. We chose to hand-roll a `#![no_std]`, HAL-agnostic async driver — owning
the UART and the power-MOSFET pin, feeding bytes through a pure decoder, and
exposing single-revolution scans — modelled on `st7789-async`. (An aggregated
scan, originally exposed here, is superseded by the 2026-12-05 amendment,
ADR-0064.) The pure decoder, post-processing, and warm-up stages are host-tested
so the framing, reduction, and settle logic can be validated without hardware.

**Status:** accepted

**Decision**

- Hand-rolled `#![no_std]`, HAL-agnostic async driver in the `coin-d6` workspace
  crate, modelled on `st7789-async`.
- Generic over `embedded_io_async::Read + Write` and a synchronous
  `embedded_hal::digital::OutputPin` for the branch's active-high power enable
  (a load-switch enable or MOSFET gate).
  **Deviation:** the spec named `embedded_hal_async::serial`, but
  `embedded-hal-async` 1.0 has no `serial` module, so the driver uses
  `embedded-io-async` (the standard async serial trait). The example drives the
  sensor with embassy's interrupt-driven `BufferedUart`, which implements those
  traits directly, so no adapter is needed.
- Decoupled `Scan`/`Point` with no knowledge of the robot's point-cloud
  representation; native 0.9° / 400 points, millimetres, with `Scan` sized to
  512 for headroom against slow-spin truncation.
- A pure byte-stream `Decoder` (checksum, `AA 55` header resync, ring-start
  delimiting, angle interpolation incl. wrap, `0xFE`/`0xFF` spin-up skipping)
  plus pure `bucketise`/`fuse` and `angle_correction_deg`. (The original single
  `aggregate` routine is superseded by the 2026-12-05 amendment, ADR-0064.)
- The two orthogonal axes are split across the two operations: `bucketise`
  collapses each angular bucket of one revolution to its **nearest valid
  return** (so coarsening the grid can never hide a closer obstacle), while
  `fuse` combines buckets across revolutions by the configured median/mean with
  a validity gate.
- An optional rotor warm-up phase (`CoinD6::warm_up`) driven by a pure `Warmup`
  state machine: the per-revolution point count proxies rotor speed, and the
  phase settles, plateaus, or exhausts according to a `WarmupConfig`. The pure
  decoder, post-processing, and warm-up stages are host-tested via
  `cargo test -p coin-d6 --features std --target x86_64-unknown-linux-gnu --tests`.
- The passive concurrency model: no spawned tasks; the caller awaits
  `read_scan`/`warm_up`. (The removed `read_aggregated` is superseded by the
  2026-12-05 amendment, ADR-0064.)
- UART read errors (overrun, break, framing, parity) are treated as recoverable
  resync rather than fatal: `embedded_io::ErrorKind` cannot distinguish them
  (embassy maps every UART error to `Other`), so the driver resyncs the decoder
  and keeps reading instead of surfacing `Error::Uart`.
- The distance-dependent angle correction transcribed verbatim from the vendor
  SDK and gated by `Config::angle_correction` (flagged for hardware validation).
- A portable data-starvation watchdog for the `Error::Timeout` variant — byte
  count, end-of-stream, and missed chunks from UART errors all count toward it;
  the driver is executor-agnostic and has no wall clock, and the example can add
  a wall-clock timeout at the caller level.

**Consequences**

- The driver lives in `coin-d6/`, decoupled from `embassy-rp`, so it can be
  host-tested in isolation and reused later.
- Because UART read errors resync rather than fail, a caller that pauses after
  `power_on()` (for example a delay) no longer crashes on the resulting RX
  overrun — the driver re-synchronises and continues.
- Robot firmware integration — rewiring core1 and the 400/0.9° `LidarPointCloud`
  — is a separate follow-up.

## Amendment — 2026-12-05: bucketise and fuse replace the composite (ADR-0064)

The decision above exposed a single aggregation routine that fused several Spins. The live
flight path reads one Spin but still called it, paying the multi-Spin cost for a degenerate
case. The driver now exposes two caller-composed operations instead. This amendment records the
API and attribution changes; the rest of the decision above stands.

- `aggregate` and `read_aggregated` are replaced by `bucketise` and `fuse`.
- The two-axis insight is kept, split across the two operations: the **within-Spin nearest
  return** rule belongs to `bucketise`, and the **across-Spin median/mean with a validity gate**
  belongs to `fuse`.
- Multi-Spin composition is caller-owned: the caller provides the N × B storage, bucketises each
  Spin onto one grid, then fuses. The live path calls `read_scan` + `bucketise` only and never
  calls `fuse`.
- The decoder, warm-up, angle-correction, no-return and watchdog decisions above are unchanged.
