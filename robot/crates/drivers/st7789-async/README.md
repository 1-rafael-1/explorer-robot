# st7789-async

A custom async driver for the ST7789 (and ST7789-compatible) TFT
controller. It's written against `embedded-hal-async` so it isn't tied to a
specific HAL: it owns the SPI bus and data/command pin, borrows a
caller-allocated framebuffer, and exposes an `embedded_graphics::DrawTarget`
plus an async `flush`. It is one of the robot workspace's drivers, used by the
firmware's panel UI; see the [robot page](../../../../docs/components/robot.md)
and [architecture.md](../../../../docs/architecture.md).

## Examples

All examples run on an RP2350 using a compatible display (SPI0, write-only). The
RGB565 examples store the framebuffer as **big-endian RGB565** so it can be
DMA'd to the panel verbatim; `indexed_full_frame` uses the additive 4-bit
indexed display type described below.

| Example               | What it shows                                                                      |
|-----------------------|------------------------------------------------------------------------------------|
| `full_frame`          | Compose the whole 320×240 RGB565 frame and flush it all every tick. Simplest, but bandwidth-bound. |
| `partial_redraw`      | Track the changed RGB565 rectangle and flush only that. Fast.                      |
| `indexed_full_frame`  | Draw into a 4-bit indexed framebuffer and stream the expanded RGB565 frame through a caller-owned chunk. |

Run one with:

```sh
cargo run -p st7789-async --example full_frame --release
cargo run -p st7789-async --example partial_redraw --release
cargo run -p st7789-async --example indexed_full_frame --release
```

Use `--release`: at `opt-level = 0` the framebuffer clear/draw is unusably slow.

## 4-bit indexed mode

`IndexedSt7789` is an additive alternative to `St7789`; the RGB565 type, its
public API, its big-endian RGB565 wire contract and its examples are unchanged.

```rust
use st7789_async::IndexedSt7789;

// 320×240 at two pixels per byte: 38,400 bytes instead of 153,600.
let mut display = IndexedSt7789::new(spi, dc, &mut framebuffer, 320, 240, &PALETTE);
display.init(&Config::default(), &mut delay).await?;
display.clear(PALETTE[0])?;
// ...draw standard embedded-graphics Rgb565 primitives...
display.flush(&mut chunk).await?;
```

The framebuffer holds 4-bit palette indices, two pixels per byte: the high
nibble is the even (left) pixel and the low nibble the odd (right) pixel, with
a row stride of `width / 2` bytes and no padding. `width` must be even and the
buffer must be exactly `width * height / 2` bytes, which the constructor
asserts. A zeroed framebuffer reads as palette index 0.

The palette is a plain `&'static [Rgb565; 16]` array supplied by the caller; the
driver has no dependency on any UI crate. Indexed mode implements
`DrawTarget<Color = Rgb565>`: colours are looked up in the palette, and a
colour not present maps to index 0 with a `debug_assert!` in debug builds.
`fill_solid` (and therefore `clear`) writes packed bytes directly, including
odd start columns and partial rows; other drawing methods use the generic
per-pixel path.

`flush(&mut self, chunk: &mut [u8])` takes a caller-owned expansion chunk (at
least 4 bytes and a multiple of 4) and owns no hidden buffer. It expands the
packed frame to big-endian RGB565 into the chunk and streams it with one
address window and one `RAMWR` per frame followed by repeated data writes. The
wire bytes are byte-for-byte identical to the RGB565 driver's big-endian
stream, so the panel input format does not change.

## Host tests

Enable the `std` feature to run the host-side integration tests. It turns on
the host-only `test_mocks` feature, which exposes the recording SPI/DC mock
module (`st7789_async::test_support`) used by these tests and by dependent
crates' integration tests; on bare-metal targets the feature compiles to
nothing.

```sh
cargo test -p st7789-async --features std --target x86_64-unknown-linux-gnu --tests
```

## Wiring

| Signal | RP2350 pin |
|--------|-----------|
| SCK    | GPIO 18   |
| MOSI   | GPIO 19   |
| CS     | GPIO 17   |
| DC/RS  | GPIO 26   |
| RST    | GPIO 27   |
| BLK    | GPIO 20   |
