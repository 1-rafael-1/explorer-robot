//! explorer-robot v3 firmware entry point
//!
//! Core0 hosts orchestrator, motor driver, encoders, battery monitor,
//! RGB LED, panel (TFT + touch), the VL53L1X rangefinder pair, flash storage,
//! UI, testmode and startup.
//!
//! Core1 hosts the real COIN-D6 `LiDAR` driver task, powered on demand.

#![no_std]
#![no_main]

use defmt::info;
// No RTT tee (ADR-0070): `remote_logging` replaces `defmt-rtt` as the one global logger.
#[cfg(not(feature = "remote_logging"))]
use defmt_rtt as _;
use embassy_executor::{Executor, Spawner};
use embassy_rp::{
    adc::{Adc, Channel, Config as AdcConfig, InterruptHandler as AdcInterruptHandler},
    bind_interrupts,
    block::ImageDef,
    config::Config,
    dma::InterruptHandler as DmaInterruptHandler,
    flash::Flash,
    gpio::{Level, Output, Pull},
    i2c::{Config as I2cConfig, I2c, InterruptHandler as I2cInterruptHandler},
    mode::Async,
    multicore::{Stack, spawn_core1},
    peripherals::{
        ADC, DMA_CH0, DMA_CH1, DMA_CH2, DMA_CH3, DMA_CH4, DMA_CH5, DMA_CH6, DMA_CH7, FLASH, I2C0, I2C1, PIN_16, PIN_17,
        PIN_18, PIN_19, PIN_20, PIN_21, PIN_26, PIN_27, PIN_40, PIO0, PIO1, SPI0, TRNG, UART0, UART1,
    },
    pio::{InterruptHandler as PioInterruptHandler, Pio},
    pio_programs::{
        pwm::{PioPwm, PioPwmProgram},
        uart::{PioUartRx, PioUartRxProgram, PioUartTx, PioUartTxProgram},
    },
    pwm::{Config as PwmConfig, InputMode, Pwm},
    spi::{self, Spi},
    time::Hertz,
    trng::InterruptHandler as TrngInterruptHandler,
    uart,
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, mutex::Mutex};
use panic_probe as _;
use static_cell::StaticCell;

use crate::resources::{
    AiCamResources, AssignedResources, BatteryResources, CoreResources, D6LidarResources, ImuResources,
    MotorDriverResources, PanelResources, Rangefinder0Resources, Rangefinder1Resources, RemoteLinkResources,
    RgbLedResources, StorageResources,
};

#[cfg(feature = "bench_drive_sim")]
mod bench_drive_sim;
#[cfg(feature = "bench_lidar")]
mod bench_lidar;
#[cfg(any(feature = "bench_motor_calibrate", feature = "bench_motor_measure"))]
mod bench_precision;
#[cfg(feature = "bench_yaw_step")]
mod bench_yaw_step;
pub mod build_identity;
#[cfg(feature = "remote_logging")]
mod remote_logging;
mod resources;
mod system;
mod task;

// ── Crate-level type alias ────────────────────────────────────────────────────

/// Shared I2C0 bus protected by a critical-section mutex.
///
/// Reserved for the front VL53L1X rangefinder on core0.
pub type I2cBusShared = Mutex<CriticalSectionRawMutex, I2c<'static, Async>>;

/// Shared I2C1 bus protected by a critical-section mutex.
///
/// Reserved for the rear VL53L1X rangefinder on core0. Keeping the two
/// sensors on separate buses avoids an address clash when both use the default
/// `0x29` address.
pub type I2c1BusShared = Mutex<CriticalSectionRawMutex, I2c<'static, Async>>;

// ── Interrupt bindings ─────────────────────────────────────────────────────────

bind_interrupts!(pub struct Irqs {
    I2C0_IRQ => I2cInterruptHandler<I2C0>;
    I2C1_IRQ => I2cInterruptHandler<I2C1>;
    ADC_IRQ_FIFO => AdcInterruptHandler;
    PIO0_IRQ_0 => PioInterruptHandler<PIO0>;
    PIO1_IRQ_0 => PioInterruptHandler<PIO1>;
    DMA_IRQ_0 => DmaInterruptHandler<DMA_CH0>, DmaInterruptHandler<DMA_CH1>, DmaInterruptHandler<DMA_CH2>,
        DmaInterruptHandler<DMA_CH3>, DmaInterruptHandler<DMA_CH4>, DmaInterruptHandler<DMA_CH5>,
        DmaInterruptHandler<DMA_CH6>, DmaInterruptHandler<DMA_CH7>;
    UART0_IRQ => uart::BufferedInterruptHandler<UART0>;
    UART1_IRQ => uart::BufferedInterruptHandler<UART1>;
    TRNG_IRQ => TrngInterruptHandler<TRNG>;
});

// ── Boot descriptor ────────────────────────────────────────────────────────────

/// Firmware image type for bootloader
#[unsafe(link_section = ".start_block")]
#[used]
pub static IMAGE_DEF: ImageDef = ImageDef::secure_exe();

// ── Core stacks & executors ────────────────────────────────────────────────────

/// Core1 stack — 32 KiB for the real COIN-D6 `LiDAR` driver task.
///
/// The task future lives in its static `TaskPool`, but the generated state-machine
/// `poll` frames are far larger than the future's steady-state buffers: the compiler
/// allocates the `Scan`, the `Cloud`/`Reduction` temporaries and the inlined
/// bring-up/streaming states on the stack. With the firmware package built at
/// `opt-level = 1` (see the workspace `[profile.dev.package.explorer-robot]`), the
/// whole chain folds into one ~30 KiB frame. At `opt-level = 0` the chain is not
/// inlined and nests to roughly 178 KiB (`lidar` 44 + `serve_enabled` 94 +
/// `stream_scans` 24 + `publish_scan` 15), which is why the dev profile override
/// exists. The task also shares this stack with the core1 `UART0_IRQ` handler.
///
/// The RP2350 runs with `MSPLIM` set to the stack bottom, so an undersized stack
/// faults on the first store below it — before the task's first log — and takes
/// core1 down while core0 keeps running. 32 KiB is hardware-validated for this
/// `LiDAR` task (Room Scan and the Remote App `LIDAR_CLOUD` stream). That margin is
/// LiDAR-only; re-check the stack when the core1 matcher (ADR-0007) or another
/// core1 frame lands, or if RAM becomes strapped.
static mut CORE1_STACK: Stack<32768> = Stack::new();

/// Executor for core0 (orchestrator, drive, UI, sensors on I2C).
static EXECUTOR0: StaticCell<Executor> = StaticCell::new();

/// Executor for core1 (`LiDAR` driver).
static EXECUTOR1: StaticCell<Executor> = StaticCell::new();

// ── Shared bus helpers ─────────────────────────────────────────────────────────

/// Initialise the shared I2C0 bus for the front VL53L1X rangefinder.
///
/// Must be called on core0 so that `I2c::new` enables `I2C0_IRQ` on
/// core0's NVIC. Returns a `'static` reference for sharing across tasks.
fn init_i2c_bus(
    i2c0: embassy_rp::Peri<'static, I2C0>,
    sda: embassy_rp::Peri<'static, PIN_16>,
    scl: embassy_rp::Peri<'static, PIN_17>,
) -> &'static I2cBusShared {
    static I2C_BUS: StaticCell<I2cBusShared> = StaticCell::new();

    let mut i2c_config = I2cConfig::default();
    i2c_config.frequency = Hertz(400_000);

    let i2c = I2c::new(i2c0, scl, sda, Irqs, i2c_config);
    I2C_BUS.init(Mutex::new(i2c))
}

/// Initialise the shared I2C1 bus for the rear VL53L1X rangefinder.
///
/// Must be called on core0 so that `I2c::new` enables `I2C1_IRQ` on
/// core0's NVIC. The two sensors may share the same 7-bit address because they
/// are on electrically separate buses.
fn init_i2c1_bus(
    i2c1: embassy_rp::Peri<'static, I2C1>,
    sda: embassy_rp::Peri<'static, PIN_26>,
    scl: embassy_rp::Peri<'static, PIN_27>,
) -> &'static I2c1BusShared {
    static I2C1_BUS: StaticCell<I2c1BusShared> = StaticCell::new();

    let mut i2c_config = I2cConfig::default();
    i2c_config.frequency = Hertz(400_000);

    let i2c = I2c::new(i2c1, scl, sda, Irqs, i2c_config);
    I2C1_BUS.init(Mutex::new(i2c))
}

/// Motor PWM configuration: 20 kHz, the TB6612FNG's sweet spot.
fn motor_pwm_config() -> PwmConfig {
    let desired_freq_hz = 20_000u32;
    let clock_freq_hz = embassy_rp::clocks::clk_sys_freq();
    #[allow(clippy::cast_possible_truncation)]
    let divider = ((clock_freq_hz / desired_freq_hz) / 65535 + 1) as u8;
    #[allow(clippy::cast_possible_truncation)]
    let period = (clock_freq_hz / (desired_freq_hz * u32::from(divider))) as u16 - 1;

    let mut cfg = PwmConfig::default();
    cfg.divider_x16 = u16::from(divider) * 16;
    cfg.top = period;
    cfg
}

/// Encoder PWM input configuration (no divider, no phase-correct).
fn encoder_pwm_config() -> PwmConfig {
    let mut cfg = PwmConfig::default();
    cfg.divider_x16 = 16;
    cfg.phase_correct = false;
    cfg
}

// ── Init functions (one per subsystem) ────────────────────────────────────────

/// Spawn the orchestrator event loop.
#[allow(clippy::unwrap_used)]
fn init_orchestrate(spawner: Spawner) {
    spawner.spawn(task::orchestrate::orchestrate().unwrap());
}

/// Set up ADC-based battery voltage monitoring.
#[allow(clippy::unwrap_used)]
fn init_battery_monitoring(
    spawner: Spawner,
    adc: embassy_rp::Peri<'static, ADC>,
    // RP2350B ADC pin (ADC0). Provisional: confirm against the board's battery
    // voltage-divider wiring before first flash.
    adc_pin: embassy_rp::Peri<'static, PIN_40>,
) {
    let adc = Adc::new(adc, Irqs, AdcConfig::default());
    let battery_channel = Channel::new_pin(adc_pin, Pull::None);
    spawner.spawn(task::battery_charge_read::battery_charge_read(adc, battery_channel).unwrap());
}

/// Set up PIO-driven RGB LED (PWM on SM 0–2).
#[allow(clippy::unwrap_used)]
fn init_rgb_led(spawner: Spawner, rgb: RgbLedResources) {
    let Pio {
        common: mut pio_common,
        sm0,
        sm1,
        sm2,
        ..
    } = Pio::new(rgb.pio, Irqs);

    let rgb_program = PioPwmProgram::new(&mut pio_common);
    let pwm_red = PioPwm::new(&mut pio_common, sm0, rgb.red, &rgb_program);
    let pwm_green = PioPwm::new(&mut pio_common, sm1, rgb.green, &rgb_program);
    let pwm_blue = PioPwm::new(&mut pio_common, sm2, rgb.blue, &rgb_program);
    spawner.spawn(task::indicators::rgb_led_indicate::rgb_led_indicate(pwm_red, pwm_green, pwm_blue).unwrap());
}

/// Set up the TB6612FNG motor driver and encoder reader.
///
/// Spawns the motor driver task and the encoder reader task so that both
/// are running before any drive commands arrive.
#[allow(clippy::unwrap_used)]
fn init_motor_driver(spawner: Spawner, motor_pins: MotorDriverResources) {
    let pwm_cfg = motor_pwm_config();
    let pwm_left = Pwm::new_output_a(motor_pins.left_pwm_slice, motor_pins.left_pwm_pin, pwm_cfg.clone());
    let pwm_right = Pwm::new_output_b(motor_pins.right_pwm_slice, motor_pins.right_pwm_pin, pwm_cfg);

    spawner.spawn(
        task::motor_driver::motor_driver(
            pwm_left,
            pwm_right,
            motor_pins.left_fwd,
            motor_pins.left_bwd,
            motor_pins.right_fwd,
            motor_pins.right_bwd,
            motor_pins.standby,
        )
        .unwrap(),
    );

    let enc_cfg = encoder_pwm_config();
    let enc_left = Pwm::new_input(
        motor_pins.enc_left_slice,
        motor_pins.enc_left_pin,
        Pull::None,
        InputMode::RisingEdge,
        enc_cfg.clone(),
    );
    let enc_right = Pwm::new_input(
        motor_pins.enc_right_slice,
        motor_pins.enc_right_pin,
        Pull::None,
        InputMode::RisingEdge,
        enc_cfg,
    );
    spawner.spawn(task::sensors::encoders::encoder_read(enc_left, enc_right).unwrap());

    // Drive subsystem tasks: queue executor runs per-step completions;
    // the drive task coordinates intents, sensors, and motor commands.
    spawner.spawn(task::drive::drive_queue_executor().unwrap());
    spawner.spawn(task::drive::drive().unwrap());
}

/// Build the VL53L1X pair session and spawn its task on core0.
///
/// Both modules start held off through `XSHUT`; the task releases and
/// initialises them on demand. The buses are initialised here so `I2C0_IRQ` and
/// `I2C1_IRQ` are enabled on core0's NVIC.
#[allow(clippy::unwrap_used)]
fn init_rangefinder(spawner: Spawner, front: Rangefinder0Resources, rear: Rangefinder1Resources) {
    let front_bus = init_i2c_bus(front.i2c, front.sda, front.scl);
    let rear_bus = init_i2c1_bus(rear.i2c, rear.sda, rear.scl);

    let session = task::sensors::rangefinder::RangefinderSession::new(
        front_bus,
        rear_bus,
        front.xshut,
        front.interrupt,
        rear.xshut,
        rear.interrupt,
    );
    spawner.spawn(task::sensors::rangefinder::rangefinder_task(session).unwrap());
}

/// Set up flash storage for calibration data persistence.
#[allow(clippy::unwrap_used)]
fn init_flash_storage(
    spawner: Spawner,
    flash: embassy_rp::Peri<'static, FLASH>,
    dma_ch: embassy_rp::Peri<'static, DMA_CH0>,
) {
    let flash = Flash::<Async, { 2048 * 1024 }>::new(flash, dma_ch, Irqs);
    spawner.spawn(task::io::flash_storage::flash_storage(flash).unwrap());
}

/// Initialise the on-demand testmode controller.
fn init_testing(spawner: Spawner) {
    task::testmode::init_testing(spawner);
}

/// Initialise the calibration controller.
fn init_calibration(spawner: Spawner) {
    task::drive::calibration::init(spawner);
}

/// Initialise the touch UI controller, which owns the panel.
///
/// The bus carries both the ST7789 display and the touch controller, each with
/// its own chip select and per-device configuration (ADR-0008).
fn init_ui(spawner: Spawner, panel_pins: PanelResources) {
    task::ui::init_ui(spawner, panel_pins);
}

/// Initialise the dedicated SPI0 bus and chip-select for the IMU.
///
/// Returns the SPI bus and CS pin for passing to [`init_imu`].
///
/// # Panics
///
/// Panics if the fixed SPI configuration is rejected. The constants above are
/// valid for the RP2350's peripheral clock, so this is a programming error.
#[allow(clippy::unwrap_used)]
fn init_imu_spi(
    spi0: embassy_rp::Peri<'static, SPI0>,
    sck: embassy_rp::Peri<'static, PIN_18>,
    mosi: embassy_rp::Peri<'static, PIN_19>,
    miso: embassy_rp::Peri<'static, PIN_20>,
    cs: embassy_rp::Peri<'static, PIN_21>,
    dma_ch1: embassy_rp::Peri<'static, DMA_CH1>,
    dma_ch2: embassy_rp::Peri<'static, DMA_CH2>,
) -> (Spi<'static, Async>, Output<'static>) {
    let mut spi_config = spi::Config::default();
    spi_config.frequency = Hertz(7_000_000);
    let imu_spi = Spi::new(spi0, sck, mosi, miso, dma_ch1, dma_ch2, Irqs, spi_config).unwrap();
    let imu_cs = Output::new(cs, embassy_rp::gpio::Level::High);
    (imu_spi, imu_cs)
}

/// Initialise the IMU (ICM-20948) on the dedicated SPI0 bus.
///
/// The IMU task owns the SPI bus exclusively — the `Mutex` wrapper is a
/// formality (single user, never contended) that satisfies the `SpiDevice` API.
#[allow(clippy::unwrap_used)]
fn init_imu(spawner: Spawner, spi: Spi<'static, Async>, cs: Output<'static>) {
    static SPI_BUS: StaticCell<Mutex<CriticalSectionRawMutex, Spi<'static, Async>>> = StaticCell::new();
    let spi_bus = SPI_BUS.init(Mutex::new(spi));
    spawner.spawn(task::sensors::imu::inertial_measurement_read(spi_bus, cs).unwrap());
}

/// Build the COIN-D6 `LiDAR` session and spawn its task on core1.
///
/// The session retains UART0 and the contiguous TX/RX pair (GPIO 28 / GPIO 29),
/// with the TPS22917 high-side load-switch enable on GPIO 30 held low. No UART
/// is constructed at boot: the task builds one per powered period, after it has
/// asserted the branch and waited for the switch rise (ADR-0023).
///
/// Must be called on **core1** so `UART0_IRQ` is enabled on core1's NVIC,
/// mirroring how `init_i2c_bus` must run on core0 for `I2C0_IRQ`.
#[allow(clippy::unwrap_used)]
fn init_lidar(spawner: Spawner, d6_pins: D6LidarResources) {
    let session =
        task::sensors::lidar::LidarSession::new(d6_pins.uart, d6_pins.uart_tx, d6_pins.uart_rx, d6_pins.power_enable);

    spawner.spawn(task::sensors::lidar::lidar_task(session).unwrap());
}

/// Bring up the Grove Vision AI V2 camera's PIO0 UART and load-switch enable.
///
/// The camera uses two PIO0 state machines (TX on SM0, RX on SM1). This leaves
/// PIO1 for the RGB LED and PIO2 free, and leaves hardware UART1 free for the
/// buffered Link Port.
///
/// This only brings the transport up — no protocol implementation yet.
/// Returns the PIO UART halves and the TPS22917 enable for the real driver task
/// to consume once it exists.
fn init_ai_cam_pio(
    ai_cam_pins: AiCamResources,
) -> (
    PioUartTx<'static, PIO0, 0>,
    PioUartRx<'static, PIO0, 1>,
    Output<'static>,
) {
    let Pio {
        common: mut pio0_common,
        sm0,
        sm1,
        ..
    } = Pio::new(ai_cam_pins.pio, Irqs);

    let tx_program = PioUartTxProgram::new(&mut pio0_common);
    let rx_program = PioUartRxProgram::new(&mut pio0_common);

    let tx = PioUartTx::<PIO0, 0>::new(115_200, &mut pio0_common, sm0, ai_cam_pins.uart_tx, &tx_program);
    let rx = PioUartRx::<PIO0, 1>::new(115_200, &mut pio0_common, sm1, ai_cam_pins.uart_rx, &rx_program);

    // Powered off by default; the real driver drives this high to power the module.
    let power_enable = Output::new(ai_cam_pins.power_enable, Level::Low);

    (tx, rx, power_enable)
}

/// Build the Link Port session and spawn its task on core0.
///
/// The session retains UART1, the GPIO 36/37 pads, `EXP_PWR`/`EXP_EN`/`EXP_BOOT`,
/// `EXP_IRQ` and the hardware TRNG. No UART is constructed at boot: the task
/// builds one per powered period, after it has asserted the branch and waited
/// for the switch rise (ADR-0023, ADR-0032).
///
/// Must be called on **core0** so `UART1_IRQ` and `TRNG_IRQ` are enabled on
/// core0's NVIC, mirroring how `init_lidar` must run on core1 for `UART0_IRQ`.
#[allow(clippy::unwrap_used)]
fn init_remote_link(spawner: Spawner, pins: RemoteLinkResources, trng: embassy_rp::Peri<'static, TRNG>) {
    let session = task::remote_link::RemoteLinkSession::new(pins, trng);

    spawner.spawn(task::remote_link::remote_link_task(session).unwrap());
    task::remote_link::spawn_drive_job(spawner);
}

/// Spawn the startup task that fires the `Initialize` event.
#[allow(clippy::unwrap_used)]
fn init_startup(spawner: Spawner) {
    spawner.spawn(task::startup::startup().unwrap());
}

// ── Entry point ────────────────────────────────────────────────────────────────

/// Main entry point — initializes hardware, spawns all tasks, and starts the executor.
#[allow(clippy::unwrap_used)]
#[allow(clippy::too_many_lines)]
#[cortex_m_rt::entry]
fn main() -> ! {
    let mut config = Config::default();
    config.clocks = embassy_rp::clocks::ClockConfig::system_freq(150_000_000)
        .unwrap_or_else(|e| defmt::panic!("Failed to configure system clocks {}", e));
    let p = embassy_rp::init(config);

    info!(
        "explorer-robot v{} booting... commit={} dirty={} build_unix_seconds={}",
        build_identity::VERSION,
        build_identity::COMMIT_FULL,
        build_identity::dirty(),
        build_identity::BUILD_UNIX_SECONDS,
    );

    // Why did the previous run end? The POWMAN flags are sticky across resets, so
    // this distinguishes a brownout/glitch from a debugger or RUN-pin reset. Read
    // them once and retain them for the Runtime page, whether or not the telemetry
    // log is enabled.
    let reset = embassy_rp::pac::POWMAN.chip_reset().read();
    let boot_info = crate::system::state::boot::BootInfo {
        por: reset.had_por(),
        bor: reset.had_bor(),
        glitch: reset.had_glitch_detect(),
        debugger: reset.had_dp_reset_req(),
        run: reset.had_run_low(),
        watchdog: reset.had_watchdog_reset_powman()
            || reset.had_watchdog_reset_powman_async()
            || reset.had_watchdog_reset_swcore()
            || reset.had_watchdog_reset_rsm(),
        rescue: reset.had_rescue(),
    };
    crate::system::state::boot::set(boot_info);

    #[cfg(feature = "telemetry_logs")]
    {
        info!(
            "[boot] reset: por={} bor={} glitch={} dp={} run={} wdt={} rescue={}",
            boot_info.por,
            boot_info.bor,
            boot_info.glitch,
            boot_info.debugger,
            boot_info.run,
            boot_info.watchdog,
            boot_info.rescue
        );
    }

    // ── Board resource bundles (ADR-0022) ───────────────────────────────────
    let r = split_resources!(p);

    let rgb_pins = r.rgb;
    let motor_pins = r.motor;
    let d6_pins = r.lidar;
    let ai_cam_pins = r.ai_cam;
    let panel_pins = r.panel;
    let imu = r.imu;
    let rangefinder0 = r.rangefinder0;
    let rangefinder1 = r.rangefinder1;
    let battery = r.battery;
    let storage = r.storage;
    let core = r.core;
    let remote_link_pins = r.remote_link;

    // ── Core1: LiDAR driver ─────────────────────────────────────────────────
    #[allow(static_mut_refs)]
    spawn_core1(core.core1, unsafe { &mut CORE1_STACK }, move || {
        // Initialised on core1 so UART0_IRQ is enabled on core1's NVIC.
        let executor1 = EXECUTOR1.init(Executor::new());
        executor1.run(|spawner| {
            init_lidar(spawner, d6_pins);
        });
    });

    // ── Core0: all other tasks ──────────────────────────────────────────────
    let executor0 = EXECUTOR0.init(Executor::new());
    executor0.run(move |spawner| {
        // I2C0 and I2C1 are reserved one per VL53L1X, so both sensors keep the
        // default 0x29 address.

        // SPI bus for ICM20948 IMU
        let (imu_spi, imu_cs) = init_imu_spi(imu.spi, imu.sck, imu.mosi, imu.miso, imu.cs, imu.tx_dma, imu.rx_dma);

        // The camera is brought up on PIO0 so it does not occupy UART1.
        let (_ai_cam_tx, _ai_cam_rx, _ai_cam_power) = init_ai_cam_pio(ai_cam_pins);

        init_orchestrate(spawner);
        init_battery_monitoring(spawner, battery.adc, battery.pin);
        init_rgb_led(spawner, rgb_pins);
        init_motor_driver(spawner, motor_pins);
        init_ui(spawner, panel_pins);
        init_rangefinder(spawner, rangefinder0, rangefinder1);
        init_imu(spawner, imu_spi, imu_cs);
        init_remote_link(spawner, remote_link_pins, core.trng);
        init_flash_storage(spawner, storage.flash, storage.dma);
        init_testing(spawner);
        init_calibration(spawner);
        init_startup(spawner);
        #[cfg(any(feature = "bench_motor_calibrate", feature = "bench_motor_measure"))]
        bench_precision::init(spawner);
        #[cfg(feature = "bench_drive_sim")]
        bench_drive_sim::init(spawner);
        #[cfg(feature = "bench_yaw_step")]
        bench_yaw_step::init(spawner);
        #[cfg(feature = "bench_lidar")]
        bench_lidar::init(spawner);
    });
}
