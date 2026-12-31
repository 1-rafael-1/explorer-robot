//! ST7789 async driver — 4-bit indexed full-frame example.
//!
//! Draws an RGB565 scene into a 4-bit indexed framebuffer (two pixels per byte,
//! 320×240 = `38_400` bytes), then expands the frame to big-endian RGB565 into
//! a caller-owned 2 KiB chunk buffer and flushes the whole frame every tick.

#![no_std]
#![no_main]
// Demo code: coordinate casts between embedded-graphics `i32` and the display's
// `u16`, and `.unwrap()` on draw/flush results, are intentional.
#![allow(
    clippy::unwrap_used,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::cast_possible_wrap,
    clippy::cast_precision_loss,
    clippy::used_underscore_binding
)]

use defmt::info;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_rp::{
    bind_interrupts,
    gpio::{Level, Output},
    peripherals::DMA_CH6,
    spi::{self, Spi},
};
use embassy_time::{Delay, Duration, Ticker, Timer};
use embedded_graphics::{
    geometry::{Point, Size},
    mono_font::{MonoTextStyle, ascii::FONT_10X20},
    pixelcolor::Rgb565,
    prelude::*,
    primitives::Rectangle,
    text::Text,
};
use embedded_hal_bus::spi::ExclusiveDevice;
use panic_probe as _;
use st7789_async::{ColorOrder, Config, IndexedSt7789, Orientation, Rotation};
use static_cell::ConstStaticCell;

bind_interrupts!(struct Irqs {
    DMA_IRQ_0 => embassy_rp::dma::InterruptHandler<DMA_CH6>;
});

/// SPI clock frequency in Hz.
const DISPLAY_FREQ: u32 = 64_000_000;

/// Landscape width in pixels after 90° rotation (native panel is 240×320 portrait).
const SCREEN_W: i32 = 320;
/// Framebuffer width in pixels.
const FB_W: usize = 320;
/// Framebuffer height in pixels.
const FB_H: usize = 240;

/// Expansion chunk size in bytes (a multiple of 4; holds 512 indexed bytes).
const CHUNK_BYTES: usize = 2048;

/// Animation tick interval in milliseconds.
const ANIM_INTERVAL_MS: u64 = 30;

/// The caller-allocated 4-bit indexed framebuffer (`38_400` bytes).
type Fb = [u8; FB_W * FB_H / 2];

/// Statically-allocated indexed framebuffer.
static FB: ConstStaticCell<Fb> = ConstStaticCell::new([0; FB_W * FB_H / 2]);

/// Statically-allocated RGB565 expansion chunk.
static CHUNK: ConstStaticCell<[u8; CHUNK_BYTES]> = ConstStaticCell::new([0; CHUNK_BYTES]);

/// Sixteen-entry RGB565 palette.
///
/// Entries 0–7 are the UI colours; entries 8–15 are background placeholders.
/// Index 0 is the background and the fallback for colours not in the table.
static PALETTE: [Rgb565; 16] = [
    Rgb565::new(2, 4, 6),
    Rgb565::new(8, 12, 16),
    Rgb565::new(18, 24, 30),
    Rgb565::new(30, 60, 30),
    Rgb565::new(14, 28, 14),
    Rgb565::new(3, 40, 31),
    Rgb565::new(31, 63, 31),
    Rgb565::new(21, 63, 6),
    Rgb565::new(2, 4, 6),
    Rgb565::new(2, 4, 6),
    Rgb565::new(2, 4, 6),
    Rgb565::new(2, 4, 6),
    Rgb565::new(2, 4, 6),
    Rgb565::new(2, 4, 6),
    Rgb565::new(2, 4, 6),
    Rgb565::new(2, 4, 6),
];

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_rp::init(embassy_rp::config::Config::default());
    info!("st7789-async indexed full-frame example");

    let bl = p.PIN_20;
    let rst = p.PIN_27;
    let cs = p.PIN_17;
    let dcx = p.PIN_26;
    let mosi = p.PIN_19;
    let clk = p.PIN_18;

    // Backlight on.
    let _backlight = Output::new(bl, Level::High);

    // Hardware reset: RST low, settle, RST high, settle.
    let mut rst = Output::new(rst, Level::Low);
    rst.set_low();
    Timer::after(Duration::from_millis(10)).await;
    rst.set_high();
    Timer::after(Duration::from_millis(120)).await;

    // Write-only async SPI (SPI0, no MISO).
    let mut spi_config = spi::Config::default();
    spi_config.frequency = embassy_rp::time::Hertz(DISPLAY_FREQ);
    spi_config.phase = spi::Phase::CaptureOnSecondTransition;
    spi_config.polarity = spi::Polarity::IdleHigh;
    let spi = Spi::new_txonly(p.SPI0, clk, mosi, p.DMA_CH6, Irqs, spi_config).unwrap();

    // Exclusive CS-toggling device on the dedicated bus.
    let cs = Output::new(cs, Level::High);
    let dev = ExclusiveDevice::new(spi, cs, Delay);

    let dcx = Output::new(dcx, Level::Low);
    let fb = FB.take();
    let chunk = CHUNK.take();
    let mut display = IndexedSt7789::new(dev, dcx, fb, FB_W as u16, FB_H as u16, &PALETTE);

    let config = Config {
        // Panel-specific: this panel is RGB-ordered. Flip to `Bgr` for a
        // BGR-ordered panel.
        color_order: ColorOrder::Rgb,
        // Mounting-specific: add `.flip_vertical()` if the image comes out
        // upside-down.
        orientation: Orientation::new().rotate(Rotation::Deg90),
        invert_colors: false,
    };

    display.init(&config, &mut Delay).await.unwrap();
    info!("display initialised");

    let style = MonoTextStyle::new(&FONT_10X20, PALETTE[3]);
    let mut x: i32 = 0;
    let mut ticker = Ticker::every(Duration::from_millis(ANIM_INTERVAL_MS));
    loop {
        ticker.next().await;

        display.clear(PALETTE[0]).unwrap();
        Text::new("4-bit indexed ST7789", Point::new(20, 200), style)
            .draw(&mut display)
            .unwrap();
        display
            .fill_solid(&Rectangle::new(Point::new(x, 100), Size::new(48, 48)), PALETTE[5])
            .unwrap();

        display.flush(&mut chunk[..]).await.unwrap();

        x += 4;
        if x >= SCREEN_W {
            x = 0;
        }
    }
}
