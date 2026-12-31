# 4-bit indexed TFT framebuffer with palette expansion in the display driver

The Panel's Display is a 320×240 landscape ST7789 TFT rendered by `st7789-async`. The
firmware owns one full-frame RGB565 framebuffer (`153_600` B, 150.0 KiB), the largest static
RAM consumer, and flushes the whole frame on state change, on a value-changing 10 Hz tick, and
at 20 fps during a drag. A full-frame flush is 153,600 bytes at 64 MHz, about 19 ms.

The Touch UI palette is exactly eight `Rgb565` colours, fonts are 1-bit, and there are no
alpha or gradient blends, so a frame never needs more than a small fixed set of colours. The
post-2026-12-31 budget for the full-logging build is 231.2 KiB free, 167.2 KiB after the
64 KiB main-stack planning reserve.

A 4-bit indexed framebuffer stores two pixels per byte and cuts the framebuffer to 38,400 B
(112.5 KiB saved) while keeping the single full-frame render pass that a strip/band buffer
would give up. The driver is intended to be publishable as a standalone crate, so the
4-bit capability is added additively and never replaces the existing RGB565 contract.

**Status:** accepted. `explorer-robot` bumps `0.2.14 → 0.2.15`; there is no wire change and no
Bridge, Remote or `link-protocol` change. `st7789-async` is not a deployed identity and gains
an additive type without a package bump.

**Considered Options**

- **8-bit indexed (76,800 B, 75 KiB saved, 256 colours).** Rejected. The 4-bit format saves
  37.5 KiB more with the same single-pass render, and today's UI uses eight colours. The
  16-colour limit is accepted; 8-bit indexed stays the documented fallback if the UI ever
  needs more than 16 colours.
- **Strip/band RGB565 (4 bands: 38,400 B, 112.5 KiB saved; 8 bands: 19,200 B, 131.3 KiB).**
  Rejected. It matches the 4-bit saving at four bands only by traversing the scene four times
  through a band `DrawTarget`, and eight bands double the passes for 18.8 KiB.
- **4-bit indexed plus 8-band strips (4,800 B, 145.3 KiB saved).** Rejected for now. It
  combines both mechanisms for 32.8 KiB more than 4-bit alone and remains a future lever.
- **Direct SPI with no framebuffer.** Rejected. It would need many SPI transactions per frame
  and re-render on every dirty update.
- **RGB444 (12-bit, 115,200 B, 37.5 KiB saved).** Rejected. It saves little and changes the
  driver and colour quality for no meaningful gain.
- **Expand the indexed frame into a full second RGB565 buffer before flushing.** Rejected.
  38,400 + 153,600 = 192,000 B, worse than today's 153,600 B. Streaming the expansion through
  a small reused chunk buffer keeps the saving.
- **Keep the driver RGB565-only and put the indexed target in `touch-ui` or the robot binary.**
  Rejected. `robot` is a thumb binary with no host-test harness, and `touch-ui` should not own
  a display buffer and flush seam. The driver is the right home for a 4-bit frame, and embedded
  users with the same memory pressure benefit from it.
- **Make the indexed format a generic parameter of `St7789`, or replace `St7789` with an
  indexed-only driver.** Rejected. Replacing breaks the driver's documented RGB565 contract,
  its examples and the hardware tests; a format generic makes a const constructor and existing
  type annotations carry an extra parameter. A parallel additive type shares the private
  command path without disturbing `St7789`.
- **A cargo feature for the indexed mode.** Rejected. The feature adds no dependency; choosing
  the indexed type is the opt-in and keeps `cfg` out of the crate.
- **Overlap chunk conversion with the SPI write using a double buffer.** Deferred. The current
  SPI device API awaits each write, so overlap needs a different streaming primitive. Convert
  and write serially first, measure on glass, and revisit only if the drag budget misses.

**Decision**

*Display storage and Palette.*

The Display framebuffer is a 320×240 array of 4-bit palette indices: **38,400 B**, two pixels
per byte, with the **high nibble holding the even (left) pixel** and the low nibble the odd
pixel. Each row is 160 bytes with no padding (320 is even). A zeroed framebuffer reads as the
background because the background is index 0.

The Palette stays in `touch-ui` as the single source: a 16-entry `Rgb565` table whose entries
0–7 are `BG`, `BUTTON_BG`, `BUTTON_BORDER`, `TEXT`, `MUTED`, `ACCENT`, `RADAR_RING` and
`RADAR_RETURN` in that order, and whose entries 8–15 are placeholders reserved for future
colours. The existing named colour constants derive from their indices so widgets and imports
do not change. Compile-time assertions require the eight named indices to be in range and
pairwise distinct. **Index 0 (`BG`) is the unknown-colour fallback.** A colour outside the
table draws index 0 with a `debug_assert!`; a host test renders every screen and fails on any
unknown colour, so a regression cannot reach the glass silently.

`Ui::render` and the widgets remain generic over `DrawTarget<Color = Rgb565>`; no widget is
rewritten.

*Driver.*

`st7789-async` gains a parallel additive type, `IndexedSt7789`, alongside `St7789`, sharing a
private initialisation, address-window and command core. `St7789`'s public API, its big-endian
RGB565 wire contract and its examples are unchanged.

`IndexedSt7789::new(spi, dc, framebuffer, width, height, palette)` asserts the framebuffer is
exactly `width * height / 2` bytes and the width is even, and borrows a
`&'static [Rgb565; 16]` palette — a plain array reference, so the driver has no dependency on
`touch-ui`. It implements `DrawTarget<Color = Rgb565>`; colours map through the palette with
index 0 as the unknown fallback. `fill_solid` is overridden to write packed bytes directly
(whole spans are `(index << 4) | index` with at most a nibble fixup at each row end);
`draw_iter` and `fill_contiguous` keep the generic per-pixel path.

`flush(&mut self, chunk: &mut [u8])` accepts a caller-owned chunk buffer (at least 4 bytes,
a multiple of 4), expands the indexed frame to big-endian RGB565 into that chunk and streams
it: one address window and one `RAMWR` per frame, then repeated data writes. The driver owns
no hidden buffer, so an embedded user chooses the chunk size and memory cost. The wire bytes
are byte-for-byte the same RGB565 stream the RGB565 path sends.

The driver gains no cargo feature for indexed mode and no separate public framebuffer type. One small
`indexed_full_frame` example and a README entry present the feature.

*Robot wiring.*

The panel's display becomes `IndexedSt7789`. The framebuffer static shrinks to 38,400 B, and a
**2,048 B** static chunk buffer sits beside it, taken by `Panel::new` together with the
framebuffer and passed to `Panel::flush`. The 2 KiB chunk is the largest allowed size (512
indexed bytes → 2,048 wire bytes, 75 writes, not row-aligned because full-frame streaming needs
no alignment) and is static so it does not inflate the `ui-task` future. Conversion and SPI
write are serial. The robot passes the `touch-ui` palette table to the driver. The
render-and-flush seam is unchanged.

Static RAM becomes 38,400 + 2,048 = **40,448 B** instead of 153,600 B: a net saving of
**113,152 B (110.5 KiB)**. The full-logging build's post-reserve headroom therefore moves from
167.2 KiB to about 277.7 KiB.

*Tests, builds and timing.*

Driver host tests live in `st7789-async`: the crate gains a `std` feature, its arm-only
`embassy-rp`/`embassy-executor` dev-dependencies are gated to the arm target as `coin-d6` does,
and CI gains a host-test line. They cover nibble packing, `fill_solid`, palette mapping and
unknown fallback, chunk expansion, the single `RAMWR`, and the wire bytes through a mock
SPI/DC.

`touch-ui` keeps its existing host tests and gains a dev-dependency on the driver and a
rendered-output equivalence test over every screen (all `Screen` variants, `InfoPage`s,
`ValueFlow`s, plus `Status` and `Prompt` fixtures): the indexed render expanded to RGB565
equals the RGB565 reference render.

Default and `telemetry_logs,remote_logging` release builds must pass, with static RAM measured.
On glass, the full flush must stay near the ~19 ms SPI floor (gate ≤ ~22 ms), a drag render
plus flush must fit the existing 20 fps cadence (≤ 50 ms), and the 10 Hz tick well under
100 ms. The drag, Room Scan and screen transitions are checked before the feature is resolved,
including that the ST7789 accepts continued pixel data across chip-select toggles between
chunks while `RAMWR` is active.

*Limits and fallback.*

The 4-bit format allows at most 16 colours at once: no gradients, alpha, antialiasing or
arbitrary per-pixel colours. If the UI later needs more than 16 colours, the fallback is
8-bit indexed (256 colours, 76,800 B, saves 75 KiB) or RGB565. This is recorded in the spec.

**Consequences**

- The framebuffer drops from 153,600 B to 38,400 B; with the 2 KiB chunk the net saving is
  113,152 B (110.5 KiB), and the full-logging build's post-reserve headroom rises from 167.2
  to about 277.7 KiB.
- The Display can show at most 16 colours. Restyling means editing the Palette table; adding
  a colour uses one of the eight free indices.
- An unknown colour renders as `BG` in release builds, trips `debug_assert!` in debug builds,
  and fails the exhaustive screen test in CI.
- `st7789-async` gains a useful, additive 4-bit mode for memory-constrained users without
  breaking the existing RGB565 API; its examples and the hardware tests stay on RGB565.
- `touch-ui` gains a test-only dependency on the driver, and `st7789-async` gains a `std`
  feature, arm-gated dev-dependencies and a CI host-test step.
- Flush remains ~19 ms of SPI time; the added cost is palette lookup, nibble packing and the
  index-to-RGB565 expansion. On-glass timing is required before the feature is marked resolved.
- No wire change: the ST7789 still receives big-endian RGB565, and no Bridge, Remote or
  protocol code changes.

**References**

- [ADR-0001](0001-async-st7789-display-driver.md) — the async ST7789 display driver.
- [ADR-0003](0003-st7789-tft-display.md) — the ST7789 TFT panel and the full-frame flush
  decision.
- [ADR-0008](0008-graphics-tft-and-touch-on-shared-spi1.md) — the graphics TFT and touch on
  the shared SPI1 bus.
