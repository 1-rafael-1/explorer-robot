//! Async ST7789 TFT display driver.
//!
//! A minimal, hand-rolled driver for the ST7789 (and ST7789-compatible) TFT
//! controller over a write-only SPI bus. Unlike [`mipidsi`], which is blocking
//! and write-through, this driver owns an async SPI bus and a data/command pin,
//! borrows a caller-allocated framebuffer, and exposes an
//! [`embedded_graphics::DrawTarget`] implementation plus an async [`flush`]
//! ([`St7789::flush`]).
//!
//! The driver is generic over [`embedded_hal_async::spi::SpiDevice`] and an
//! async delay, so it is not coupled to any specific HAL. The data/command pin
//! uses the synchronous [`embedded_hal::digital::OutputPin`] trait, since
//! toggling a GPIO is instantaneous.
//!
//! The framebuffer is a caller-allocated byte slice of `width * height * 2`
//! bytes, stored big-endian RGB565 so [`flush`](St7789::flush) can DMA it to
//! the panel verbatim (the ST7789 expects 16-bit pixels MSB-first on the wire).
//!
//! [`IndexedSt7789`] is an additive alternative backed by a 4-bit indexed
//! framebuffer (two pixels per byte, sixteen-entry palette). It expands to the
//! same big-endian RGB565 wire stream during [`IndexedSt7789::flush`] through a
//! caller-owned chunk buffer, so the driver keeps no hidden buffer.
//!
//! Enable the `std` feature to build and run the host-side integration tests;
//! the shared recording SPI/DC mocks then live in `test_support`.
//!
//! # Example
//!
//! ```ignore
//! let mut display = St7789::new(spi, dc, framebuffer, 320, 240);
//! display.init(&Config::default(), &mut delay).await?;
//! display.clear(Rgb565::BLACK)?;
//! // ...draw with embedded-graphics...
//! display.flush().await?;
//! ```

#![no_std]
#![warn(missing_docs)]

/// The `test_mocks` feature is host-only: on a `no_std` target it compiles to
/// nothing, so the workspace's `--all-features` clippy pass stays valid for the
/// firmware.
#[cfg(all(feature = "test_mocks", not(target_os = "none")))]
extern crate std;

#[cfg(all(feature = "test_mocks", not(target_os = "none")))]
pub mod test_support;

mod expansion;

use core::convert::Infallible;

use embedded_graphics::{
    Pixel,
    draw_target::DrawTarget,
    geometry::{Dimensions, Point, Size},
    pixelcolor::{IntoStorage, Rgb565},
    primitives::Rectangle,
};
use embedded_hal::digital::OutputPin;
use embedded_hal_async::{delay::DelayNs, spi::SpiDevice};

// ── MIPI DCS opcodes ──────────────────────────────────────────────────────────

/// Software reset.
const SWRESET: u8 = 0x01;
/// Sleep out.
const SLPOUT: u8 = 0x11;
/// Normal display mode on.
const NORON: u8 = 0x13;
/// Display inversion off.
const INVOFF: u8 = 0x20;
/// Display inversion on.
const INVON: u8 = 0x21;
/// Display on.
const DISPON: u8 = 0x29;
/// Column address set.
const CASET: u8 = 0x2A;
/// Row address set.
const RASET: u8 = 0x2B;
/// Memory write.
const RAMWR: u8 = 0x2C;
/// Memory data access control.
const MADCTL: u8 = 0x36;
/// Interface pixel format.
const COLMOD: u8 = 0x3A;

/// `COLMOD` value for 16 bits per pixel (RGB565).
const COLMOD_RGB565: u8 = 0x55;

/// Driver error.
///
/// Combines errors from the SPI bus and the data/command GPIO.
#[derive(Debug)]
pub enum Error<SpiE, PinE> {
    /// The SPI bus returned an error.
    Spi(SpiE),
    /// The data/command GPIO returned an error.
    Pin(PinE),
}

/// Subpixel order.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum ColorOrder {
    /// Red, green, blue subpixel order.
    #[default]
    Rgb,
    /// Blue, green, red subpixel order.
    Bgr,
}

/// Clockwise display rotation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rotation {
    /// No rotation.
    Deg0,
    /// 90° clockwise.
    Deg90,
    /// 180° clockwise.
    Deg180,
    /// 270° clockwise.
    Deg270,
}

impl Rotation {
    /// The clockwise rotation angle in degrees.
    const fn degree(self) -> i32 {
        match self {
            Self::Deg0 => 0,
            Self::Deg90 => 90,
            Self::Deg180 => 180,
            Self::Deg270 => 270,
        }
    }

    /// Combine this rotation with `other` (adding the two angles, mod 360°).
    const fn rotate(self, other: Self) -> Self {
        match (self.degree() + other.degree()) % 360 {
            0 => Self::Deg0,
            90 => Self::Deg90,
            180 => Self::Deg180,
            _ => Self::Deg270,
        }
    }

    /// Whether this rotation swaps the horizontal and vertical axes.
    const fn is_vertical(self) -> bool {
        matches!(self, Self::Deg90 | Self::Deg270)
    }
}

/// Display orientation: a clockwise rotation plus an optional mirror.
///
/// Mirrors are applied *after* rotation, matching the orientation helpers this
/// API is derived from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Orientation {
    /// Clockwise rotation.
    pub rotation: Rotation,
    /// Whether the image is mirrored.
    pub mirrored: bool,
}

impl Orientation {
    /// Identity orientation.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            rotation: Rotation::Deg0,
            mirrored: false,
        }
    }

    /// Rotate clockwise by `rotation`.
    #[must_use]
    pub const fn rotate(self, rotation: Rotation) -> Self {
        Self {
            rotation: self.rotation.rotate(rotation),
            mirrored: self.mirrored,
        }
    }

    /// Flip across the horizontal axis.
    #[must_use]
    pub const fn flip_horizontal(self) -> Self {
        if self.rotation.is_vertical() {
            Self {
                rotation: self.rotation.rotate(Rotation::Deg180),
                mirrored: !self.mirrored,
            }
        } else {
            Self {
                rotation: self.rotation,
                mirrored: !self.mirrored,
            }
        }
    }

    /// Flip across the vertical axis.
    #[must_use]
    pub const fn flip_vertical(self) -> Self {
        if self.rotation.is_vertical() {
            Self {
                rotation: self.rotation,
                mirrored: !self.mirrored,
            }
        } else {
            Self {
                rotation: self.rotation.rotate(Rotation::Deg180),
                mirrored: !self.mirrored,
            }
        }
    }
}

impl Default for Orientation {
    fn default() -> Self {
        Self::new()
    }
}

/// Display configuration used during [`St7789::init`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Subpixel order (MADCTL `BGR` bit).
    pub color_order: ColorOrder,
    /// Display orientation.
    pub orientation: Orientation,
    /// Whether to invert colours (`INVON` vs `INVOFF`).
    pub invert_colors: bool,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            color_order: ColorOrder::Rgb,
            orientation: Orientation::new(),
            invert_colors: false,
        }
    }
}

/// Compute the MADCTL register value from a [`Config`].
fn madctl(config: Config) -> u8 {
    let (reverse_rows, reverse_columns) = match config.orientation.rotation {
        Rotation::Deg0 => (false, false),
        Rotation::Deg90 => (false, true),
        Rotation::Deg180 => (true, true),
        Rotation::Deg270 => (true, false),
    };
    let reverse_columns = reverse_columns ^ config.orientation.mirrored;

    let mut value = 0u8;
    if reverse_rows {
        value |= 1u8 << 7; // MY: row address order
    }
    if reverse_columns {
        value |= 1u8 << 6; // MX: column address order
    }
    if config.orientation.rotation.is_vertical() {
        value |= 1u8 << 5; // MV: row/column exchange
    }
    if config.color_order == ColorOrder::Bgr {
        value |= 1u8 << 3; // BGR: subpixel order
    }
    value
}

/// A validated pixel coordinate inside a framebuffer.
#[derive(Debug, Clone, Copy)]
struct PixelPosition {
    /// Column in pixels.
    x: usize,
    /// Row in pixels.
    y: usize,
}

/// Framebuffer geometry shared by the display types.
///
/// Holds the validated pixel dimensions and the coordinate rules common to
/// both framebuffer formats: the non-zero constructor assertion, the bounding
/// box, and out-of-bounds clipping.
#[derive(Debug, Clone, Copy)]
struct FrameGeometry {
    /// Framebuffer width in pixels.
    width: u16,
    /// Framebuffer height in pixels.
    height: u16,
}

impl FrameGeometry {
    /// Create geometry from non-zero dimensions.
    ///
    /// # Panics
    ///
    /// Panics if `width` or `height` is zero.
    const fn new(width: u16, height: u16) -> Self {
        assert!(width != 0 && height != 0, "width and height must be non-zero");
        Self { width, height }
    }

    /// The frame's bounding box, anchored at the origin.
    fn bounding_box(self) -> Rectangle {
        Rectangle::new(
            Point::new(0, 0),
            Size::new(u32::from(self.width), u32::from(self.height)),
        )
    }

    /// Convert framebuffer coordinates to unsigned pixel coordinates, clipping
    /// points outside the frame.
    fn pixel(self, x: i32, y: i32) -> Option<PixelPosition> {
        let x = usize::try_from(x).ok()?;
        let y = usize::try_from(y).ok()?;
        (x < usize::from(self.width) && y < usize::from(self.height)).then_some(PixelPosition { x, y })
    }
}

/// Shared SPI and command core used by every display type.
struct Core<SPI, DC> {
    /// The async SPI bus.
    spi: SPI,
    /// The data/command GPIO.
    dc: DC,
}

impl<SPI, DC> Core<SPI, DC>
where
    SPI: SpiDevice<u8>,
    DC: OutputPin,
{
    /// Wrap an SPI device and a data/command pin.
    const fn new(spi: SPI, dc: DC) -> Self {
        Self { spi, dc }
    }

    /// Send the ST7789 bring-up sequence.
    async fn init(&mut self, config: &Config, delay: &mut impl DelayNs) -> Result<(), Error<SPI::Error, DC::Error>> {
        self.write_command(SWRESET).await?;
        delay.delay_ms(150).await;

        self.write_command(SLPOUT).await?;
        delay.delay_ms(10).await;

        self.write_command_data(MADCTL, &[madctl(*config)]).await?;

        self.write_command(if config.invert_colors { INVON } else { INVOFF })
            .await?;

        self.write_command_data(COLMOD, &[COLMOD_RGB565]).await?;
        delay.delay_ms(10).await;

        self.write_command(NORON).await?;
        delay.delay_ms(10).await;

        self.write_command(DISPON).await?;
        delay.delay_ms(120).await;

        Ok(())
    }

    /// Set the inclusive address window for subsequent pixel writes.
    async fn set_address_window(
        &mut self,
        x0: u16,
        y0: u16,
        x1: u16,
        y1: u16,
    ) -> Result<(), Error<SPI::Error, DC::Error>> {
        let mut buf = [0u8; 4];

        buf[0..2].copy_from_slice(&x0.to_be_bytes());
        buf[2..4].copy_from_slice(&x1.to_be_bytes());
        self.write_command_data(CASET, &buf).await?;

        buf[0..2].copy_from_slice(&y0.to_be_bytes());
        buf[2..4].copy_from_slice(&y1.to_be_bytes());
        self.write_command_data(RASET, &buf).await?;

        Ok(())
    }

    /// Send `RAMWR` and then the data verbatim.
    async fn write_pixels(&mut self, data: &[u8]) -> Result<(), Error<SPI::Error, DC::Error>> {
        self.write_command(RAMWR).await?;
        self.write_data(data).await
    }

    /// Set an address window and write its pixels in one shot.
    async fn fill_region(
        &mut self,
        x0: u16,
        y0: u16,
        x1: u16,
        y1: u16,
        data: &[u8],
    ) -> Result<(), Error<SPI::Error, DC::Error>> {
        self.set_address_window(x0, y0, x1, y1).await?;
        self.write_pixels(data).await
    }

    /// Address the full frame and start a `RAMWR` pixel stream.
    async fn begin_frame(&mut self, geometry: FrameGeometry) -> Result<(), Error<SPI::Error, DC::Error>> {
        self.set_address_window(0, 0, geometry.width - 1, geometry.height - 1)
            .await?;
        self.write_command(RAMWR).await?;
        self.dc.set_high().map_err(Error::Pin)
    }

    /// Send a command byte with the data/command line held low.
    async fn write_command(&mut self, command: u8) -> Result<(), Error<SPI::Error, DC::Error>> {
        self.dc.set_low().map_err(Error::Pin)?;
        self.spi.write(&[command]).await.map_err(Error::Spi)
    }

    /// Send a command byte followed by its data payload.
    async fn write_command_data(&mut self, command: u8, data: &[u8]) -> Result<(), Error<SPI::Error, DC::Error>> {
        self.write_command(command).await?;
        self.write_data(data).await
    }

    /// Send raw data with the data/command line held high.
    async fn write_data(&mut self, data: &[u8]) -> Result<(), Error<SPI::Error, DC::Error>> {
        self.dc.set_high().map_err(Error::Pin)?;
        self.spi.write(data).await.map_err(Error::Spi)
    }
}

/// An asynchronous ST7789 display driver.
///
/// Owns an async SPI bus and a data/command pin, and borrows a caller-allocated
/// framebuffer. A reset pin is deliberately *not* owned here: the caller
/// performs a hardware reset (or relies on the software reset issued during
/// [`init`](Self::init)) before constructing the driver.
pub struct St7789<'fb, SPI, DC> {
    /// Shared SPI and command core.
    core: Core<SPI, DC>,
    /// The caller-allocated framebuffer, big-endian RGB565.
    framebuffer: &'fb mut [u8],
    /// Validated framebuffer geometry.
    geometry: FrameGeometry,
}

impl<'fb, SPI, DC, PinE> St7789<'fb, SPI, DC>
where
    SPI: SpiDevice<u8>,
    DC: OutputPin<Error = PinE>,
{
    /// Create a new driver from an SPI device, a data/command pin, a
    /// framebuffer, and the framebuffer's dimensions.
    ///
    /// The framebuffer must hold exactly `width * height * 2` bytes, stored as
    /// big-endian RGB565.
    ///
    /// # Panics
    ///
    /// Panics if `width` or `height` is zero, or if `framebuffer` is not
    /// exactly `width * height * 2` bytes long.
    pub const fn new(spi: SPI, dc: DC, framebuffer: &'fb mut [u8], width: u16, height: u16) -> Self {
        let geometry = FrameGeometry::new(width, height);
        assert!(
            framebuffer.len() == width as usize * height as usize * 2,
            "framebuffer must hold exactly width * height * 2 bytes"
        );
        Self {
            core: Core::new(spi, dc),
            framebuffer,
            geometry,
        }
    }

    /// Initialise the display.
    ///
    /// Sends a software reset followed by the standard ST7789 bring-up sequence:
    /// sleep out, address mode, inversion, pixel format, normal mode, and
    /// display on, with the required inter-command delays.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Spi`] if the SPI bus fails, or [`Error::Pin`] if the
    /// data/command GPIO fails.
    pub async fn init(&mut self, config: &Config, delay: &mut impl DelayNs) -> Result<(), Error<SPI::Error, PinE>> {
        self.core.init(config, delay).await
    }

    /// Set the address window for subsequent pixel writes.
    ///
    /// Coordinates are inclusive, matching the ST7789 `CASET`/`RASET` format:
    /// to cover a `w`-wide, `h`-tall region starting at `(x0, y0)`, pass
    /// `(x0, y0, x0 + w - 1, y0 + h - 1)`.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Spi`] if the SPI bus fails, or [`Error::Pin`] if the
    /// data/command GPIO fails.
    pub async fn set_address_window(
        &mut self,
        x0: u16,
        y0: u16,
        x1: u16,
        y1: u16,
    ) -> Result<(), Error<SPI::Error, PinE>> {
        self.core.set_address_window(x0, y0, x1, y1).await
    }

    /// Write raw pixel data at the current address window.
    ///
    /// Sends the `RAMWR` command and then the data verbatim. The caller is
    /// responsible for providing pixels in the byte order the controller
    /// expects (big-endian RGB565 for the ST7789).
    ///
    /// # Errors
    ///
    /// Returns [`Error::Spi`] if the SPI bus fails, or [`Error::Pin`] if the
    /// data/command GPIO fails.
    pub async fn write_pixels(&mut self, data: &[u8]) -> Result<(), Error<SPI::Error, PinE>> {
        self.core.write_pixels(data).await
    }

    /// Set an address window and write its pixels in one shot.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Spi`] if the SPI bus fails, or [`Error::Pin`] if the
    /// data/command GPIO fails.
    pub async fn fill_region(
        &mut self,
        x0: u16,
        y0: u16,
        x1: u16,
        y1: u16,
        data: &[u8],
    ) -> Result<(), Error<SPI::Error, PinE>> {
        self.core.fill_region(x0, y0, x1, y1, data).await
    }

    /// Borrow the raw framebuffer bytes (read access).
    pub const fn data(&self) -> &[u8] {
        &*self.framebuffer
    }

    /// Flush the entire framebuffer to the panel.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Spi`] if the SPI bus fails, or [`Error::Pin`] if the
    /// data/command GPIO fails.
    pub async fn flush(&mut self) -> Result<(), Error<SPI::Error, PinE>> {
        self.core.begin_frame(self.geometry).await?;
        self.core.write_data(self.framebuffer).await
    }

    /// Consume the driver and return the SPI bus and data/command pin.
    ///
    /// The borrowed framebuffer is simply dropped; the caller retains ownership
    /// of its storage.
    pub fn release(self) -> (SPI, DC) {
        (self.core.spi, self.core.dc)
    }
}

impl<SPI, DC> St7789<'_, SPI, DC> {
    /// Write a single pixel into the framebuffer, clipping out-of-bounds points.
    fn set_pixel(&mut self, x: i32, y: i32, color: Rgb565) {
        let Some(position) = self.geometry.pixel(x, y) else {
            return;
        };

        let index = (position.y * usize::from(self.geometry.width) + position.x) * 2;
        let bytes = color.into_storage().to_be_bytes();
        self.framebuffer[index] = bytes[0];
        self.framebuffer[index + 1] = bytes[1];
    }
}

/// An asynchronous ST7789 display driver backed by a 4-bit indexed framebuffer.
///
/// Two pixels are packed per byte: the high nibble holds the even (left) pixel
/// and the low nibble holds the odd (right) pixel. Rows are `width / 2` bytes
/// with no padding, so the framebuffer length is exactly `width * height / 2`
/// bytes and `width` must be even. A zeroed framebuffer reads as palette index
/// 0, which callers conventionally use as the background.
///
/// Colours drawn through `DrawTarget<Color = Rgb565>` are looked up in the
/// sixteen-entry palette. A colour that is not in the palette draws palette
/// index 0 and trips a `debug_assert!` in debug builds.
///
/// [`flush`](Self::flush) expands the packed frame to big-endian RGB565 into a
/// caller-owned chunk buffer and streams it as one address window and one
/// `RAMWR` per frame; the driver owns no hidden expansion buffer.
pub struct IndexedSt7789<'fb, SPI, DC> {
    /// Shared SPI and command core.
    core: Core<SPI, DC>,
    /// The caller-allocated framebuffer, two 4-bit palette indices per byte.
    framebuffer: &'fb mut [u8],
    /// Validated framebuffer geometry (width is even).
    geometry: FrameGeometry,
    /// The sixteen-entry RGB565 palette.
    palette: &'static [Rgb565; 16],
}

impl<'fb, SPI, DC, PinE> IndexedSt7789<'fb, SPI, DC>
where
    SPI: SpiDevice<u8>,
    DC: OutputPin<Error = PinE>,
{
    /// Create a new indexed driver from an SPI device, a data/command pin, a
    /// packed framebuffer, its dimensions, and a sixteen-entry palette.
    ///
    /// The framebuffer must hold exactly `width * height / 2` bytes. The high
    /// nibble is the even (left) pixel and the low nibble the odd (right) pixel,
    /// with a row stride of `width / 2` bytes and no padding.
    ///
    /// # Panics
    ///
    /// Panics if `width` or `height` is zero, if `width` is odd, or if
    /// `framebuffer` is not exactly `width * height / 2` bytes long.
    pub const fn new(
        spi: SPI,
        dc: DC,
        framebuffer: &'fb mut [u8],
        width: u16,
        height: u16,
        palette: &'static [Rgb565; 16],
    ) -> Self {
        let geometry = FrameGeometry::new(width, height);
        assert!(width.is_multiple_of(2), "width must be even");
        assert!(
            framebuffer.len() == width as usize * height as usize / 2,
            "framebuffer must hold exactly width * height / 2 bytes"
        );
        Self {
            core: Core::new(spi, dc),
            framebuffer,
            geometry,
            palette,
        }
    }

    /// Initialise the display.
    ///
    /// Sends a software reset followed by the standard ST7789 bring-up sequence:
    /// sleep out, address mode, inversion, pixel format, normal mode, and
    /// display on, with the required inter-command delays. The panel stays in
    /// 16-bit RGB565 input mode; indexed pixels are expanded during
    /// [`flush`](Self::flush).
    ///
    /// # Errors
    ///
    /// Returns [`Error::Spi`] if the SPI bus fails, or [`Error::Pin`] if the
    /// data/command GPIO fails.
    pub async fn init(&mut self, config: &Config, delay: &mut impl DelayNs) -> Result<(), Error<SPI::Error, PinE>> {
        self.core.init(config, delay).await
    }

    /// Borrow the raw indexed framebuffer bytes (read access).
    pub const fn data(&self) -> &[u8] {
        &*self.framebuffer
    }

    /// Flush the entire indexed framebuffer to the panel.
    ///
    /// The packed frame is expanded to big-endian RGB565 into `chunk`, then
    /// streamed with one full-frame address window and one `RAMWR` command
    /// followed by repeated data writes. Each chunk holds `chunk.len() / 4`
    /// indexed bytes (four wire bytes per packed byte). The emitted wire bytes
    /// are identical to the RGB565 driver's big-endian stream.
    ///
    /// # Panics
    ///
    /// Panics if `chunk` is shorter than 4 bytes or its length is not a
    /// multiple of 4.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Spi`] if the SPI bus fails, or [`Error::Pin`] if the
    /// data/command GPIO fails.
    pub async fn flush(&mut self, chunk: &mut [u8]) -> Result<(), Error<SPI::Error, PinE>> {
        assert!(
            chunk.len() >= 4 && chunk.len().is_multiple_of(4),
            "chunk must be at least 4 bytes and a multiple of 4"
        );

        self.core.begin_frame(self.geometry).await?;

        let mut offset = 0usize;
        while offset < self.framebuffer.len() {
            let wire = expansion::expand_next_chunk(self.palette, self.framebuffer, &mut offset, chunk);
            self.core.write_data(wire).await?;
        }
        Ok(())
    }

    /// Consume the driver and return the SPI bus and data/command pin.
    ///
    /// The borrowed framebuffer is simply dropped; the caller retains ownership
    /// of its storage.
    pub fn release(self) -> (SPI, DC) {
        (self.core.spi, self.core.dc)
    }
}

impl<SPI, DC> IndexedSt7789<'_, SPI, DC> {
    /// Packed framebuffer row stride in bytes: two pixels per byte, no padding.
    fn row_bytes(&self) -> usize {
        usize::from(self.geometry.width) / 2
    }

    /// Resolve a colour to its palette index, or `None` if it is not in the
    /// palette.
    ///
    /// An unknown colour draws palette index 0 via the caller's fallback.
    fn resolve_index(&self, color: Rgb565) -> Option<u8> {
        let storage = color.into_storage();
        (0u8..16).find(|&index| self.palette[usize::from(index)].into_storage() == storage)
    }

    /// Trip `debug_assert!` after an unknown colour has drawn palette index 0.
    fn assert_known(color: Rgb565, resolved: Option<u8>) {
        debug_assert!(
            resolved.is_some(),
            "colour {:#06x} is not in the palette; drawing palette index 0",
            color.into_storage()
        );
    }

    /// Merge `index` into the nibble for column `x`, preserving the other pixel.
    ///
    /// Even (left) columns occupy the high nibble; odd (right) columns the low
    /// nibble.
    const fn merge_nibble(byte: u8, x: usize, index: u8) -> u8 {
        if x.is_multiple_of(2) {
            (byte & 0x0F) | (index << 4)
        } else {
            (byte & 0xF0) | index
        }
    }

    /// Write one packed pixel, clipping out-of-bounds points.
    fn set_pixel(&mut self, x: i32, y: i32, color: Rgb565) {
        let Some(position) = self.geometry.pixel(x, y) else {
            return;
        };

        let resolved = self.resolve_index(color);
        let index = resolved.unwrap_or(0);
        let byte = position.y * self.row_bytes() + position.x / 2;
        self.framebuffer[byte] = Self::merge_nibble(self.framebuffer[byte], position.x, index);
        Self::assert_known(color, resolved);
    }
}

impl<SPI, DC> Dimensions for St7789<'_, SPI, DC> {
    fn bounding_box(&self) -> Rectangle {
        self.geometry.bounding_box()
    }
}

impl<SPI, DC> DrawTarget for St7789<'_, SPI, DC> {
    type Color = Rgb565;
    type Error = Infallible;

    fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = Pixel<Self::Color>>,
    {
        for Pixel(point, color) in pixels {
            self.set_pixel(point.x, point.y, color);
        }
        Ok(())
    }
}

impl<SPI, DC> Dimensions for IndexedSt7789<'_, SPI, DC> {
    fn bounding_box(&self) -> Rectangle {
        self.geometry.bounding_box()
    }
}

impl<SPI, DC> DrawTarget for IndexedSt7789<'_, SPI, DC> {
    type Color = Rgb565;
    type Error = Infallible;

    fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = Pixel<Self::Color>>,
    {
        for Pixel(point, color) in pixels {
            self.set_pixel(point.x, point.y, color);
        }
        Ok(())
    }

    fn fill_solid(&mut self, area: &Rectangle, color: Rgb565) -> Result<(), Self::Error> {
        let clipped = area.intersection(&self.bounding_box());
        if clipped.size.width == 0 || clipped.size.height == 0 {
            return Ok(());
        }
        let Ok(x0) = usize::try_from(clipped.top_left.x) else {
            return Ok(());
        };
        let Ok(y0) = usize::try_from(clipped.top_left.y) else {
            return Ok(());
        };
        let Ok(span_width) = usize::try_from(clipped.size.width) else {
            return Ok(());
        };
        let Ok(span_height) = usize::try_from(clipped.size.height) else {
            return Ok(());
        };

        let resolved = self.resolve_index(color);
        let index = resolved.unwrap_or(0);
        let row_bytes = self.row_bytes();
        let packed = (index << 4) | index;
        for row in y0..y0 + span_height {
            let base = row * row_bytes;
            let end = x0 + span_width;
            let mut x = x0;
            if !x.is_multiple_of(2) {
                let byte = base + x / 2;
                self.framebuffer[byte] = Self::merge_nibble(self.framebuffer[byte], x, index);
                x += 1;
            }
            let even_end = end & !1;
            if x < even_end {
                let first = base + x / 2;
                let last = base + even_end / 2;
                self.framebuffer[first..last].fill(packed);
                x = even_end;
            }
            if x < end {
                let byte = base + x / 2;
                self.framebuffer[byte] = Self::merge_nibble(self.framebuffer[byte], x, index);
            }
        }
        Self::assert_known(color, resolved);
        Ok(())
    }
}
