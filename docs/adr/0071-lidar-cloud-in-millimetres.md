# LiDAR cloud in millimetres end to end

The COIN-D6 driver delivers each return as `Point::distance_mm: Option<NonZeroU16>`. The
firmware's `lidar_cloud::Cloud` then converts it to `[Option<f32>; 360]` in centimetres
(2,888 B), the wire `LIDAR_CLOUD` payload carries whole centimetres (`[u16; 360]`, 720 B,
`0xFFFF` = no return), and the Remote App's App Boundary carries `ranges_cm`. Every hop
therefore quantises the sensor's native millimetre data or pays an 8-byte slot for it, and
the Remote App cannot zoom or resolve returns at the precision the sensor already produced.

The project has a single owner today, so there is no installed base to keep compatible.
The requirement is millimetres from the sensor to the Remote App, with the App owning how
it displays them; the current centimetre wire and App Boundary fields are dead weight.

**Status:** accepted. This is a breaking wire change: `LIDAR_CLOUD` keeps its id (`0x0005`)
and 720-byte layout but changes from centimetres to millimetres, so the Link Protocol major
moves to 3. `link-protocol` moves to `3.0.0` (`PROTOCOL_MAJOR = 3`, `PROTOCOL_MINOR = 0`)
and every consumer moves to `version = "3"`. The App Boundary's `lidar` value replaces
`ranges_cm` with `ranges_mm` and bumps `hello.protocol` from 1 to 2. No compatibility shim,
dual field, or dual decode is added.

**Considered Options**

- **Keep centimetres on the wire and convert at display.** Rejected. It loses the sensor's
  1 mm data at the first hop and keeps a quantisation decision in the middle of the
  connected systems; zooming cannot recover it.
- **Add a new additive stream id (e.g. `LIDAR_CLOUD_MM`) and keep the cm stream.** Rejected.
  There is a sole owner and no installed peer to keep; keeping two 720-byte streams or an
  unused transitional id would be a boat anchor.
- **Change `LIDAR_CLOUD` payload semantics in place and bump the major.** Accepted. ADR-0030
  and ADR-0040 classify a payload-semantics change as major; it keeps one payload and one
  stream, with every component reflashed together.
- **Use `0` as the wire no-return sentinel.** Rejected. Zero can be real data and is a poor
  sentinel; `0xFFFF` already worked and stays.
- **Store raw `u16` with an in-memory `0xFFFF` sentinel.** Rejected. It is the simplest layout
  and copies to the wire directly, but it puts a magic no-data value in the domain type where
  any caller can mistake it for a distance.
- **Store a plain `Option<NonZeroU16>`.** Rejected. The niche slot is fine, but its values are
  the distances themselves, so it cannot represent a 0 mm return. The chosen `RangeMm` newtype
  keeps the niche while storing `mm + 1`.
- **Keep `ranges_cm` alongside `ranges_mm` in the App Boundary.** Rejected. The schema is
  for a system in development with one owner; a historic alias would be dead weight. The
  additive-only rule is amended to allow a breaking field change when the field is replaced
  and the protocol version moves.
- **Make the touch UI millimetre-native.** Rejected. The panel plots a 5 m radius at 120 px
  (about 4 cm per pixel); millimetres add no panel benefit and would couple `touch-ui` to
  the `Cloud` representation.

**Decision**

*Cloud storage and API.*

`lidar_cloud::Cloud` stores one range per slot as **`Option<RangeMm>`**, where `RangeMm` is a
`NonZeroU16` newtype storing `mm + 1`, plus the existing `u64` sequence: **728 B** (2,888 →
728 B; saves 2,160 B = 2.11 KiB per Cloud). `None` is no-return; `Some(RangeMm)` covers
**0..=65,534 mm**, including 0. The niche gives 2 B per slot and the type expresses the
no-data state without a magic value in the domain.

`Cloud::from_reduction` maps the driver's `distance_mm: Option<NonZeroU16>`: `None` → `None`,
`Some(v)` → `Some(RangeMm::from_mm(v.get()))` with the driver's 65,535 mm saturating to
65,534 (the sensor range is far below). The driver's `Option<NonZeroU16>` cannot express 0,
so the sensor never produces a 0 mm return today; `RangeMm::from_mm(0)` stores `1`, so a
0 mm return from any other source is preserved as a valid return. The API exposes millimetre
values (`distance_mm` returns `Option<u16>`); a No Return is neither an obstacle nor a clear
angle (ADR-0011, ADR-0015), and threshold constants move to millimetres with the same
inclusive comparisons.

*Wire.*

`LIDAR_CLOUD` (`0x0005`) stays 720 bytes (`[u16; 360]`, little-endian) and changes its
payload semantics from whole centimetres to whole millimetres:

- `0xFFFF` = no return (unchanged sentinel);
- valid distances are `0..=65,534` mm, including 0; every value in that range is a return;
- the sentinel lives **only in the wire codec**: encode maps `None → 0xFFFF` and
  `Some(RangeMm) → mm` (`stored - 1`); decode maps `0xFFFF → None` and `x → RangeMm` storing
  `x + 1`. The domain type never sees `0xFFFF`.

Because the payload semantics changed, the Link Protocol major moves:

- `link-protocol` `2.4.0 → 3.0.0`, `PROTOCOL_MAJOR = 3`, `PROTOCOL_MINOR = 0`;
- every consumer's `version = "2"` requirement moves to `version = "3"` (`robot/`,
  `bridge/`, `bridge-core`, `bridge-net`, `remote/daemon`, `remote/bridge-stub`,
  `remote/robot-stub`, `link-core`);
- old robot, daemon and Bridge builds are incompatible and are all reflashed;
- the Bridge is recompiled with the new `link-protocol` (it re-stamps frames with
  `PROTOCOL_MAJOR` = 3) and `bridge/Cargo.toml` bumps;
- `explorer-robot` and `remote-daemon` bump; `bridge-net` keeps its preamble version
  `1.0.0` while its Beacon `LINK_MAJOR` follows `PROTOCOL_MAJOR` = 3;
- the stream layout, staging total (1,791 B) and 5 Hz/10 Hz airtime are unchanged
  (ADR-0033); no new stream or capability is added.

There is no dual-length decode, compatibility shim, or old-major forwarding path.

*App Boundary and Remote App.*

The App Boundary replaces `lidar.ranges_cm` with `lidar.ranges_mm` (360 entries, integer
millimetres, `null` = no return; `first_deg`, `step_deg`, `clockwise` unchanged), removes
`ranges_cm`, and bumps `hello.protocol` from `1` to `2` in both the daemon schema and the
app (`schema.rs`, `protocol.js`). ADR-0038's rule is amended: the schema is **additive by
default**; a breaking field change replaces the field and bumps the protocol version, with
no historic alias kept. The daemon decodes the millimetre wire stream and publishes
`ranges_mm`.

The app's scan data path carries millimetres with no quantisation. Its world geometry stays
in centimetres and converts millimetres to fractional centimetres at the geometry seam,
preserving 1 mm precision in JavaScript numbers; the display may show millimetres directly
and zoom without losing precision.

*Touch UI.*

`touch-ui::radar` keeps its neutral `[Option<f32>; 360]` centimetre API. The robot UI
adapter converts the `Cloud`'s millimetres to centimetres when handing the radar its slots.
The rationale lives in the spec and the adapter: the panel plots a 5 m radius at 120 px
(≈ 4 cm per pixel), so millimetres add no panel benefit and the UI model crate stays
independent of the Cloud representation.

**Consequences**

- The sensor's 1 mm data survives from the driver to the Remote App; no hop quantises it.
- `PERCEPTION_STATE` drops from 2,904 B to about 744 B; the LiDAR task and matcher copies
  each save 2.11 KiB per Cloud.
- The codec adds one `±1` and a sentinel branch per slot at the wire boundary: ~2–3k cycles
  per 720-byte frame (arithmetic estimate, ~15–20 µs at 150 MHz), negligible at 5–10 Hz and
  dwarfed by the existing little-endian loop.
- All three components must be updated and reflashed together; an old build's version is
  rejected (`VERSION_MISMATCH`/major mismatch) rather than silently misread.
- Wire size, frame time and stream rates are unchanged; the staging budget and UART load
  budget do not move.
- The App Boundary protocol version moves to 2; an old app page is refused with a protocol
  mismatch rather than shown a stale/missing field.
- The old centimetre `ranges_cm` field and its tests, stubs and fixtures are removed.
- `bridge/tools/link-probe.py` and the stub/test fixtures must be updated to wire major 3
  and millimetre ranges (the probe's hard-coded minor 3 was already stale against 4).

**References**

- [ADR-0011](0011-no-return-is-not-clear.md) — no return is neither an obstacle nor clear.
- [ADR-0015](0015-lidar-only-obstacle-edges.md) — LiDAR-only obstacle edges.
- [ADR-0030](0030-link-protocol-envelope.md) — envelope, versioning and major-mismatch
  behaviour.
- [ADR-0031](0031-link-protocol-payloads.md) — the `LIDAR_CLOUD` catalogue entry and ids.
- [ADR-0033](0033-uart1-baud-and-ring-budget.md) — wire rates, staging and RAM budget.
- [ADR-0038](0038-remote-app-boundary-and-rendering.md) — App Boundary schema and units.
- [ADR-0039](0039-remote-daemon-relay.md) — the Relay and `hello.protocol`.
- [ADR-0040](0040-repo-and-build-layout.md) — crate version mirrors the wire version and
  consumer `version = "3"` resolution failures.
