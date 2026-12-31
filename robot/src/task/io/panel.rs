//! Shared-bus panel primitives: ST7789 display and resistive touch on SPI1.
//!
//! The display and the touch controller share one full-duplex `SPI1` bus. Each
//! device speaks through its own [`SpiDeviceWithConfig`], which locks the bus (a
//! [`CriticalSectionRawMutex`]), applies its own bus configuration, asserts its
//! own chip select for the transaction, and releases. The display runs at 64 MHz
//! and the touch controller at ~200 kHz, both Mode 3, so only the clock differs
//! between the two configurations.
//!
//! This module owns the hardware primitives and nothing else: it does not spawn
//! a task. [`Panel`] wraps the display, the touch controller, and the
//! caller-side touch filter, and exposes bring-up with retry, full-frame flush,
//! and calibrated touch sampling for the touch UI task to consume. When the
//! display will not initialise [`Panel::bring_up`] reports failure so the UI task
//! can keep the firmware alive in a degraded state and retry with a backoff.
//!
//! Pin map (ADR-0008, ADR-0024): `SPI1` SCK/MOSI/MISO = GPIO 42/43/44;
//! display CS/DC/RST/BLK = GPIO 41/45/46/47; touch CS/PENIRQ = GPIO 38/39;
//! the switched 5 V branch's TPS22917 enable is GPIO 0.

use defmt::info;
use embassy_embedded_hal::shared_bus::asynch::spi::SpiDeviceWithConfig;
use embassy_rp::{
    gpio::{Input, Level, Output, Pull},
    mode::Async,
    peripherals::{DMA_CH6, DMA_CH7, PIN_42, PIN_43, PIN_44, SPI1},
    spi::{self, Spi},
    time::Hertz,
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, mutex::Mutex};
use embassy_time::{Delay, Duration, Timer};
use embedded_graphics::prelude::*;
use moving_median::MovingMedian;
use st7789_async::{ColorOrder, Config as DisplayConfig, IndexedSt7789, Orientation, Rotation};
use static_cell::{ConstStaticCell, StaticCell};
use touch_async::{Calibration, TouchPanel, TouchSample};
use touch_ui::palette::PALETTE;

use crate::{Irqs, resources::PanelResources};

// ── Bus and framebuffer ───────────────────────────────────────────────────────

/// The shared full-duplex `SPI1` bus carrying both panel devices.
pub type PanelBus = Mutex<CriticalSectionRawMutex, Spi<'static, Async>>;

/// The chip-select-aware SPI device both panel drivers speak through.
pub type PanelDevice = SpiDeviceWithConfig<'static, CriticalSectionRawMutex, Spi<'static, Async>, Output<'static>>;

/// The ST7789 display driver, exposed so the UI task can draw into it.
///
/// The display is backed by the 4-bit indexed framebuffer and expands it to
/// big-endian RGB565 during [`Panel::flush`] using the touch UI palette.
pub type Display = IndexedSt7789<'static, PanelDevice, Output<'static>>;

/// The touch driver owned by the panel.
type Touch = TouchPanel<PanelDevice>;

/// Display SPI clock in Hz (64 MHz): fast enough to flush a full frame.
const DISPLAY_FREQ: u32 = 64_000_000;

/// Touch SPI clock in Hz (200 kHz): the `XPT2046`-class controller's speed.
const TOUCH_FREQ: u32 = 200_000;

/// Framebuffer width in pixels (landscape after the 90° rotation).
const FB_W: usize = 320;

/// Framebuffer height in pixels.
const FB_H: usize = 240;

/// Framebuffer byte length (4-bit palette indices, two pixels per byte).
const FB_LEN: usize = FB_W * FB_H / 2;

/// Expansion chunk length in bytes: 512 indexed bytes become 2,048 wire bytes.
///
/// The full frame is 38,400 indexed bytes, so the flush takes 75 chunks of
/// 2,048 big-endian RGB565 bytes. Chunks are not row-aligned because the
/// full-frame stream needs no alignment.
const CHUNK_LEN: usize = 2_048;

/// Attempts before the display is declared offline.
const INIT_RETRIES: u8 = 5;

/// Delay between initialisation attempts.
const INIT_RETRY_DELAY: Duration = Duration::from_millis(200);

/// Panel reset low pulse, in milliseconds.
const PANEL_RESET_LOW_MS: u64 = 10;

/// Panel settle after the reset is released, in milliseconds.
const PANEL_RESET_HIGH_MS: u64 = 120;

/// Statically-allocated indexed framebuffer (`38_400` bytes of zeroed `.bss`).
static FB: ConstStaticCell<[u8; FB_LEN]> = ConstStaticCell::new([0; FB_LEN]);

/// Static RGB565 expansion chunk (`2_048` bytes of zeroed `.bss`), held beside
/// the framebuffer so the flush does not inflate the UI task's future.
static CHUNK: ConstStaticCell<[u8; CHUNK_LEN]> = ConstStaticCell::new([0; CHUNK_LEN]);

/// Static storage for the shared bus, created once by [`Panel::new`].
static PANEL_SPI_BUS: StaticCell<PanelBus> = StaticCell::new();

/// Build the display's bus configuration: Mode 3 at [`DISPLAY_FREQ`].
///
/// The ST7789 and the touch controller share Mode 3 and differ only in clock
/// speed, so each device's [`SpiDeviceWithConfig`] reconfigures the bus before
/// its own transactions.
fn display_spi_config() -> spi::Config {
    let mut config = spi::Config::default();
    config.frequency = Hertz(DISPLAY_FREQ);
    config.phase = spi::Phase::CaptureOnSecondTransition;
    config.polarity = spi::Polarity::IdleHigh;
    config
}

/// Build the touch controller's bus configuration: Mode 3 at [`TOUCH_FREQ`].
fn touch_spi_config() -> spi::Config {
    let mut config = spi::Config::default();
    config.frequency = Hertz(TOUCH_FREQ);
    config.phase = spi::Phase::CaptureOnSecondTransition;
    config.polarity = spi::Polarity::IdleHigh;
    config
}

/// Construct the shared full-duplex `SPI1` bus from the panel's pins and DMA.
///
/// The bus is created with the touch controller's configuration; each
/// [`SpiDeviceWithConfig`] reconfigures it before its own transactions, so the
/// initial configuration is immaterial. Transmit and receive each own a DMA
/// channel because the bus is full duplex.
///
/// # Panics
///
/// Panics if the fixed SPI configuration is rejected. The constants above are
/// valid for the RP2350's peripheral clock, so this is a programming error.
#[must_use]
#[allow(clippy::unwrap_used)]
pub fn new_shared_bus(
    spi: embassy_rp::Peri<'static, SPI1>,
    sck: embassy_rp::Peri<'static, PIN_42>,
    mosi: embassy_rp::Peri<'static, PIN_43>,
    miso: embassy_rp::Peri<'static, PIN_44>,
    tx_dma: embassy_rp::Peri<'static, DMA_CH6>,
    rx_dma: embassy_rp::Peri<'static, DMA_CH7>,
    irqs: Irqs,
) -> PanelBus {
    Mutex::new(Spi::new(spi, sck, mosi, miso, tx_dma, rx_dma, irqs, touch_spi_config()).unwrap())
}

/// Build the panel's display configuration.
///
/// This panel is RGB-ordered (with `Bgr` the red and blue channels swap), and
/// the 90° rotation gives the readable landscape orientation that the mirrored
/// [`CALIBRATION`] was derived for.
const fn display_config() -> DisplayConfig {
    DisplayConfig {
        color_order: ColorOrder::Rgb,
        orientation: Orientation::new().rotate(Rotation::Deg90),
        invert_colors: false,
    }
}

// ── Touch tuning ──────────────────────────────────────────────────────────────

/// Length of the moving-median window, in samples, for the raw `x`/`y` counts.
const MEDIAN_WINDOW: usize = 5;

/// The panel's measured touch calibration, mirrored for this orientation.
///
/// [`Calibration::MEASURED`] was measured in the `touch_coexistence`
/// orientation, which is this landscape orientation plus a horizontal mirror; a
/// mirror reverses the on-screen X axis, so mirroring the raw X endpoints
/// derives this orientation's calibration from the measured values.
const CALIBRATION: Calibration = Calibration::MEASURED.mirrored_x();

// ── Panel ─────────────────────────────────────────────────────────────────────

/// The panel hardware handed to the touch UI task.
///
/// Create one with [`Panel::new`] and drive it with [`Panel::bring_up`],
/// [`Panel::display_mut`], [`Panel::flush`], [`Panel::wait_for_pen_down`], and
/// [`Panel::read_touch`]. The caller owns it for the lifetime of the firmware,
/// so the display, the touch controller, and the framebuffer have a single
/// owner.
pub struct Panel {
    /// The ST7789 display driver.
    display: Display,
    /// The touch controller driver.
    touch: Touch,
    /// The pen-down interrupt line: the gesture's primary pen-up signal, read
    /// through [`Panel::pen_up`]. It is not the sole authority, because the touch
    /// UI bounds how long a stuck-low line may hold a gesture open.
    irq: Input<'static>,
    /// The expansion chunk handed to the display driver on every flush.
    chunk: &'static mut [u8; CHUNK_LEN],
    /// The display's reset line, pulsed once at boot.
    rst: Output<'static>,
    /// The display's backlight line, held high while the panel is powered.
    blk: Output<'static>,
    /// The switched 5 V branch's TPS22917 enable, held high while the panel is
    /// powered.
    pwr: Output<'static>,
    /// Whether the backlight/reset pulse has already happened.
    reset_done: bool,
    /// The caller-side smoothing filters applied to raw touch samples.
    filters: Filters,
}

impl Panel {
    /// Take the panel's pins, build the shared bus, and construct the drivers.
    ///
    /// The backlight is turned on here; the reset pulse and controller
    /// initialisation happen in [`Panel::bring_up`], which is the first
    /// operation that must await. This must be called exactly once per boot:
    /// it consumes the static framebuffer and expansion chunk together.
    #[must_use]
    pub fn new(pins: PanelResources) -> Self {
        let bus = PANEL_SPI_BUS.init(new_shared_bus(
            pins.spi,
            pins.sck,
            pins.mosi,
            pins.miso,
            pins.tx_dma,
            pins.rx_dma,
            Irqs,
        ));
        let display_dev =
            SpiDeviceWithConfig::new(bus, Output::new(pins.display_cs, Level::High), display_spi_config());
        let touch_dev = SpiDeviceWithConfig::new(bus, Output::new(pins.touch_cs, Level::High), touch_spi_config());
        let width = u16::try_from(FB_W).unwrap_or(u16::MAX);
        let height = u16::try_from(FB_H).unwrap_or(u16::MAX);
        let fb = FB.take();
        let chunk = CHUNK.take();
        Self {
            display: IndexedSt7789::new(
                display_dev,
                Output::new(pins.dc, Level::Low),
                fb,
                width,
                height,
                &PALETTE,
            ),
            touch: TouchPanel::new(touch_dev),
            irq: Input::new(pins.penirq, Pull::Up),
            rst: Output::new(pins.rst, Level::Low),
            chunk,
            blk: Output::new(pins.blk, Level::High),
            pwr: Output::new(pins.power_enable, Level::High),
            reset_done: false,
            filters: Filters::new(),
        }
    }

    /// Bring the display up, pulsing the reset line on the first call.
    ///
    /// Returns `true` once the display is initialised; `false` if every attempt
    /// failed, in which case the caller should back off and retry.
    pub async fn bring_up(&mut self) -> bool {
        if !self.reset_done {
            self.reset_done = true;
            self.pwr.set_high();
            self.blk.set_high();
            hardware_reset(&mut self.rst).await;
        }

        let config = display_config();
        for attempt in 1..=INIT_RETRIES {
            if self.display.init(&config, &mut Delay).await.is_ok() {
                info!("panel online");
                return true;
            }
            defmt::warn!("panel init failed (attempt {}/{})", attempt, INIT_RETRIES);
            Timer::after(INIT_RETRY_DELAY).await;
        }
        false
    }

    /// The display draw target the UI renders a full frame into.
    pub const fn display_mut(&mut self) -> &mut Display {
        &mut self.display
    }

    /// Flush the whole framebuffer to the panel.
    ///
    /// The indexed framebuffer is expanded to big-endian RGB565 through the
    /// static chunk buffer, one address window and one `RAMWR` per frame.
    /// Returns `Err(())` if the transfer fails, which takes the panel offline
    /// until the next successful bring-up.
    pub async fn flush(&mut self) -> Result<(), ()> {
        self.display.flush(self.chunk.as_mut_slice()).await.map_err(|_| ())
    }

    /// Wait for the pen to go down, returning its first calibrated pixel.
    ///
    /// The filters are cleared first so carried-over samples cannot pull the
    /// first point toward wherever the finger last was. Returns `None` if the
    /// wait or the sample transaction fails; the caller should retry after a
    /// tick.
    pub async fn wait_for_pen_down(&mut self) -> Option<Point> {
        match self.touch.wait_for_touch(&mut self.irq).await {
            Ok(raw) => {
                // Start each gesture with fresh filters: carried-over samples would
                // pull the first point toward wherever the finger last was.
                self.filters.clear();
                Some(self.filters.point(raw))
            }
            Err(_) => None,
        }
    }

    /// Read one sample while the pen is down.
    ///
    /// Returns `Ok(Some(point))` for a calibrated pixel, `Ok(None)` when the
    /// controller reports no contact, and `Err(())` on a transient bus error.
    /// `PENIRQ` is the primary pen-up signal: a finger still down can produce
    /// `Ok(None)` on noise or `Err(())` on a bad read, so a gesture does not end
    /// the moment this reports no contact.
    ///
    /// It is not an unbounded authority, however. Sustained disagreement between
    /// this sample stream and the line — no contact reported while `PENIRQ` stays
    /// low, or contact reported that never releases — ends the gesture after the
    /// touch UI's bounded window. Without that bound a stuck-low line would hold
    /// the gesture open forever and hide every running screen's Touch Stop.
    pub async fn read_touch(&mut self) -> Result<Option<Point>, ()> {
        match self.touch.read().await {
            Ok(Some(raw)) => Ok(Some(self.filters.point(raw))),
            Ok(None) => Ok(None),
            Err(_) => Err(()),
        }
    }

    /// Whether the pen has been lifted (`PENIRQ` is high).
    ///
    /// This is the primary pen-up signal, but not the only way a gesture ends:
    /// the touch UI also ends one whose line stays low while the controller
    /// reports no contact, or one whose contact never releases.
    #[must_use]
    // `Input::is_high` is not `const`, so clippy's `missing_const_for_fn`
    // suggestion does not compile here.
    #[allow(clippy::missing_const_for_fn)]
    pub fn pen_up(&self) -> bool {
        self.irq.is_high()
    }
}

/// Pulse the panel's reset line low, then high, letting the controller settle.
async fn hardware_reset(rst: &mut Output<'static>) {
    rst.set_low();
    Timer::after(Duration::from_millis(PANEL_RESET_LOW_MS)).await;
    rst.set_high();
    Timer::after(Duration::from_millis(PANEL_RESET_HIGH_MS)).await;
}

// ── Input filtering ───────────────────────────────────────────────────────────

/// The caller-side smoothing filters applied to raw touch samples.
struct Filters {
    /// Moving median of the raw X counts.
    x: MovingMedian<u16, MEDIAN_WINDOW>,
    /// Moving median of the raw Y counts.
    y: MovingMedian<u16, MEDIAN_WINDOW>,
}

impl Filters {
    /// Create filters with empty windows.
    fn new() -> Self {
        Self {
            x: MovingMedian::new(),
            y: MovingMedian::new(),
        }
    }

    /// Clear both windows so a new gesture starts from fresh samples.
    fn clear(&mut self) {
        self.x.clear();
        self.y.clear();
    }

    /// Filter one raw sample and map it into landscape framebuffer pixels.
    ///
    /// This is the delivery boundary: the UI receives a calibrated [`Point`] in
    /// framebuffer space, never raw counts.
    fn point(&mut self, raw: TouchSample) -> Point {
        // `add_value` only rejects NaN, which `u16` cannot produce.
        let _ = self.x.add_value(raw.x);
        let _ = self.y.add_value(raw.y);
        let x = self.x.median().unwrap_or(raw.x);
        let y = self.y.median().unwrap_or(raw.y);
        CALIBRATION.to_pixels(TouchSample {
            x,
            y,
            z1: raw.z1,
            z2: raw.z2,
        })
    }
}
