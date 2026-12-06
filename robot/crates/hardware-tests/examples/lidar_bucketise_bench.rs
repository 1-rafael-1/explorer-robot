//! `LiDAR` bucketise gate bench.
//!
//! Reads real `COIN-D6` Spins over UART0 in the bench's cluttered surroundings and
//! measures, on the **same** Spin, the cost of the retired one-Spin aggregation
//! oracle ([`lidar_legacy_oracle::aggregate`]) against the new
//! [`coin_d6::bucketise`] using the `M33` `DWT` cycle counter. Both reductions
//! target the `lidar-cloud` 360-slot, one-degree grid ([`lidar_cloud::SLOTS`] ×
//! [`lidar_cloud::SLOT_WIDTH_DEG`]), so their end-to-end Clouds can be compared
//! slot by slot and on the Front Sector boolean.
//!
//! The bench prints min/mean/max cycles per Spin, the true spin rate measured in
//! a dedicated read-only phase (so buffered revolutions cannot inflate it), the
//! resulting percentage of core1, the mean number of populated buckets (a
//! cluttered-scene proxy), the mismatch counts, and a final Go/No-Go verdict:
//!
//! ```text
//! lidar-bench: gate=GO reason=...
//! ```
//!
//! The gate is Go only when the current aggregation is a real cost (mean ≥
//! 1 000 000 cycles per Spin), bucketise is at most 20 % of it (≥ 5×), and every
//! Cloud slot and the Front Sector boolean match.
//!
//! Wiring is the robot board's `J7` `LiDAR` branch, which this example drives
//! directly: `UART0` at 230 400 baud with MCU TX on GPIO28, MCU RX on GPIO29, and
//! the `LiDAR` power enable on GPIO30 (active high). The hardware-tests crate
//! enables the `rp235xb` feature so GPIO30 exists; the other examples keep their
//! breadboard pins.
//!
//! Run from the repository root with:
//!
//! ```sh
//! cargo run -p hardware-tests --example lidar_bucketise_bench --release
//! ```

#![no_std]
#![no_main]
// Bench code: `.unwrap()` on driver/GPIO results is intentional, the large
// `Scan`/`Reduction`/`Cloud` values make the `main` future large, and the
// cycle/scene counters are small integers cast to `f32`/`u32` for logging.
#![allow(
    clippy::unwrap_used,
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    clippy::cast_possible_wrap,
    clippy::cast_precision_loss,
    clippy::cast_lossless,
    clippy::used_underscore_binding,
    clippy::large_futures
)]

use coin_d6::{CoinD6, Config as LidarConfig, Reduction, Scan, WarmupConfig, WarmupOutcome, bucketise};
use defmt::info;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_rp::{
    bind_interrupts,
    gpio::{Level, Output},
    peripherals::UART0,
    uart::{self, BufferedUart},
};
use embassy_time::{Duration, Instant, Timer};
use lidar_cloud::{Cloud, SLOT_WIDTH_DEG, SLOTS};
use lidar_legacy_oracle::{LegacyConfig, aggregate};
use panic_probe as _;
use static_cell::StaticCell;

// Interrupt bindings for the `LiDAR` UART.
bind_interrupts!(struct Irqs {
    UART0_IRQ => uart::BufferedInterruptHandler<UART0>;
});

/// `LiDAR` UART baud rate (230400 8N1).
const BAUD_RATE: u32 = 230_400;
/// `LiDAR` ingest buffer size; large enough for the largest possible packet.
const INGEST_BUF_LEN: usize = 1024;
/// `BufferedUart` RX ring buffer size.
const RX_BUF_LEN: usize = 4096;
/// `BufferedUart` TX ring buffer size (start/stop commands are 4 bytes).
const TX_BUF_LEN: usize = 16;

/// Native scan capacity the driver decodes into.
const SCAN_CAPACITY: usize = 512;

/// Spins measured before the summary and the verdict.
const MEASURED_SPINS: usize = 200;

/// Spins read back-to-back (with no reduction between them) to measure the
/// sensor's true revolution period.
const SPIN_RATE_SPINS: u32 = 32;

/// Print one progress line every this many Spins (keeps RTT light).
const PROGRESS_EVERY: usize = 25;

/// core1 clock: the `DWT` cycle counter ticks at this rate on the `RP2350`.
const CORE_HZ: f32 = 150_000_000.0;

/// Minimum mean cycles per Spin for the current aggregation to be a real cost.
const PROBLEM_THRESHOLD_CYCLES: u64 = 1_000_000;

/// Maximum bucketise-to-aggregation ratio for the improvement to count, as a
/// fraction: bucketise must be `<= 1 / IMPROVEMENT_DIVISOR` of aggregation.
const IMPROVEMENT_DIVISOR: u64 = 5;

/// Static TX ring buffer for the `LiDAR`'s buffered UART.
static TX_BUF: StaticCell<[u8; TX_BUF_LEN]> = StaticCell::new();
/// Static RX ring buffer for the `LiDAR`'s buffered UART.
static RX_BUF: StaticCell<[u8; RX_BUF_LEN]> = StaticCell::new();

/// Min/mean/max cycle statistics accumulated over the measured Spins.
struct CycleStats {
    /// Smallest cycle delta seen.
    min: u32,
    /// Largest cycle delta seen.
    max: u32,
    /// Sum of every cycle delta, in `u64` so tens of millions per Spin cannot
    /// overflow.
    sum: u64,
}

impl CycleStats {
    /// Empty statistics: no samples recorded yet.
    const fn new() -> Self {
        Self {
            min: u32::MAX,
            max: 0,
            sum: 0,
        }
    }

    /// Fold one measured cycle delta into the statistics.
    fn record(&mut self, cycles: u32) {
        self.min = self.min.min(cycles);
        self.max = self.max.max(cycles);
        self.sum = self.sum.saturating_add(u64::from(cycles));
    }

    /// Integer mean cycles over `spins` samples.
    fn mean(&self, spins: usize) -> u64 {
        self.sum / u64::from(spins as u32).max(1)
    }
}

/// Per-bucket differences between the two reductions on one Spin.
#[derive(Default, Clone, Copy)]
struct RawDiff {
    /// Whether the emitted bucket counts differ.
    len: u32,
    /// Whether the recorded grid resolutions differ.
    resolution: u32,
    /// Buckets whose emitted angle differs.
    angle: u32,
    /// Buckets whose distance differs.
    distance: u32,
    /// Buckets whose intensity differs.
    intensity: u32,
    /// Buckets where any of angle, distance or intensity differs.
    buckets: u32,
}

impl RawDiff {
    /// Whether any bucket or grid metadata differs.
    const fn any(&self) -> bool {
        self.len != 0
            || self.resolution != 0
            || self.angle != 0
            || self.distance != 0
            || self.intensity != 0
            || self.buckets != 0
    }

    /// Accumulate `other` into this total.
    const fn add(&mut self, other: Self) {
        self.len += other.len;
        self.resolution += other.resolution;
        self.angle += other.angle;
        self.distance += other.distance;
        self.intensity += other.intensity;
        self.buckets += other.buckets;
    }
}

/// Time `work` with the `DWT` cycle counter, returning its value and the cycle
/// delta. `black_box` pins the work between the two counter reads so the
/// optimiser cannot sink it past the end sample.
fn timed<R>(work: impl FnOnce() -> R) -> (R, u32) {
    let start = cortex_m::peripheral::DWT::cycle_count();
    let value = core::hint::black_box(work());
    let end = cortex_m::peripheral::DWT::cycle_count();
    (value, end.wrapping_sub(start))
}

/// Compare the two reductions bucket by bucket on one Spin.
fn diff_reductions(before: &Reduction<SLOTS>, after: &Reduction<SLOTS>) -> RawDiff {
    let mut diff = RawDiff::default();
    if before.len != after.len {
        diff.len = 1;
    }
    if before.resolution_deg.to_bits() != after.resolution_deg.to_bits() {
        diff.resolution = 1;
    }

    let buckets = before.len.max(after.len).min(SLOTS);
    for bucket in 0..buckets {
        let old = &before.points[bucket];
        let new = &after.points[bucket];
        let angle = old.angle_deg.to_bits() != new.angle_deg.to_bits();
        let distance = old.distance_mm != new.distance_mm;
        let intensity = old.intensity != new.intensity;

        if angle {
            diff.angle += 1;
        }
        if distance {
            diff.distance += 1;
        }
        if intensity {
            diff.intensity += 1;
        }
        if angle || distance || intensity {
            diff.buckets += 1;
        }
    }

    diff
}

/// Count the Cloud slots whose distance (or no-return) differs, comparing by
/// bit pattern so equal `f32` values are compared exactly.
fn count_slot_mismatches(old: &Cloud, new: &Cloud) -> u32 {
    old.slots()
        .iter()
        .zip(new.slots().iter())
        .filter(|(old, new)| (**old).map(f32::to_bits) != (**new).map(f32::to_bits))
        .count() as u32
}

/// The embassy entry point: bring up the `LiDAR`, warm it up, then measure both
/// reductions on each Spin and print the verdict.
#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_rp::init(embassy_rp::config::Config::default());
    info!("lidar-bench: start");

    // ── Cycle counter: DWT on the M33 ───────────────────────────────────────
    // Enabled once, before any measurement. Interrupts stay on: the UART is
    // interrupt-driven, so masking them would drop bytes. Interrupt noise is
    // absorbed by reporting min/mean/max over many Spins.
    let mut core = cortex_m::peripheral::Peripherals::take().unwrap_or_else(|| {
        info!("lidar-bench: cortex-m peripherals already taken; stealing for DWT");
        // Nothing else uses DWT/DCB, so this aliases only unused registers.
        unsafe { cortex_m::peripheral::Peripherals::steal() }
    });
    cortex_m::peripheral::DWT::unlock();
    core.DCB.enable_trace();
    core.DWT.enable_cycle_counter();
    let counter_available = cortex_m::peripheral::DWT::has_cycle_counter();
    info!("lidar-bench: dwt_cycle_counter={}", counter_available);
    if !counter_available {
        info!("lidar-bench: gate=NO-GO reason=dwt_cycle_counter_unavailable");
        loop {
            Timer::after(Duration::from_secs(60)).await;
        }
    }

    // ── LiDAR: COIN-D6 over UART0 ───────────────────────────────────────────
    let power = Output::new(p.PIN_30, Level::Low);

    let mut uart_config = uart::Config::default();
    uart_config.baudrate = BAUD_RATE;
    let uart = BufferedUart::new(
        p.UART0,
        p.PIN_28,
        p.PIN_29,
        Irqs,
        TX_BUF.init([0; TX_BUF_LEN]),
        RX_BUF.init([0; RX_BUF_LEN]),
        uart_config,
    );

    let mut ingest = [0u8; INGEST_BUF_LEN];
    let mut lidar = CoinD6::new(uart, power, &mut ingest, LidarConfig::default());

    lidar.power_on().await.unwrap();
    info!("lidar-bench: lidar powered on");
    lidar.start().await.unwrap();
    info!("lidar-bench: lidar started");

    let mut scan = Scan::<SCAN_CAPACITY>::new();

    match lidar.warm_up(&mut scan, &WarmupConfig::default()).await.unwrap() {
        WarmupOutcome::Settled { spins, points } => {
            info!("lidar-bench: warm-up settled: {} spins, {} points", spins, points);
        }
        WarmupOutcome::Plateaued { spins, points } => {
            info!("lidar-bench: warm-up plateaued: {} spins, {} points", spins, points);
        }
        WarmupOutcome::Exhausted { spins } => {
            info!("lidar-bench: warm-up exhausted after {} spins", spins);
        }
    }

    // ── True spin rate ──────────────────────────────────────────────────────
    // Measure the revolution period in a dedicated read-only phase. Reads
    // separated by the ~300 ms aggregation would return revolutions buffered
    // while that computation ran, inflating the apparent rate; back-to-back
    // reads track the sensor's actual period.
    let rate_start = Instant::now();
    for _ in 0..SPIN_RATE_SPINS {
        lidar.read_scan(&mut scan).await.unwrap();
    }
    let mean_read_us = rate_start.elapsed().as_micros() / u64::from(SPIN_RATE_SPINS);
    // `max(1)` keeps a sub-microsecond period from dividing by zero.
    let spin_rate_hz = 1_000_000.0 / (mean_read_us as f32).max(1.0);
    info!(
        "lidar-bench: spin_rate_hz={} period_us={} over {} spins",
        spin_rate_hz, mean_read_us, SPIN_RATE_SPINS
    );

    // The "before" configuration: the retired one-Spin aggregation oracle onto
    // the Cloud's one-degree grid. The method is irrelevant on a single Spin; the
    // nearest-valid-return rule is what both paths share.
    let aggregate_config = LegacyConfig {
        resolution_deg: SLOT_WIDTH_DEG,
        ..Default::default()
    };

    let mut aggregate_stats = CycleStats::new();
    let mut bucketise_stats = CycleStats::new();
    let mut populated_buckets_total: u64 = 0;
    let mut raw_total = RawDiff::default();
    let mut raw_spins_differing: u32 = 0;
    let mut slot_mismatches_total: u64 = 0;
    let mut slot_mismatch_spins: u32 = 0;
    let mut front_sector_mismatches: u32 = 0;

    for spin in 0..MEASURED_SPINS {
        // Read one Spin. The read is not timed here; the dedicated read-only
        // phase above measured the true spin period.
        lidar.read_scan(&mut scan).await.unwrap();

        // Run both reductions on the SAME Spin, alternating order so neither
        // path consistently benefits from cache/SRAM state warmed by the other.
        let (before, before_cycles, after, after_cycles) = if spin % 2 == 0 {
            let (before, before_cycles) =
                timed(|| aggregate::<SCAN_CAPACITY, SLOTS>(core::slice::from_ref(&scan), &aggregate_config));
            let (after, after_cycles) = timed(|| bucketise::<SCAN_CAPACITY, SLOTS>(&scan, SLOT_WIDTH_DEG));
            (before, before_cycles, after, after_cycles)
        } else {
            let (after, after_cycles) = timed(|| bucketise::<SCAN_CAPACITY, SLOTS>(&scan, SLOT_WIDTH_DEG));
            let (before, before_cycles) =
                timed(|| aggregate::<SCAN_CAPACITY, SLOTS>(core::slice::from_ref(&scan), &aggregate_config));
            (before, before_cycles, after, after_cycles)
        };

        aggregate_stats.record(before_cycles);
        bucketise_stats.record(after_cycles);
        populated_buckets_total += after.points[..after.len]
            .iter()
            .filter(|point| point.distance_mm.is_some())
            .count() as u64;

        // Raw reduction comparison: angle, distance and intensity per bucket.
        let spin_raw = diff_reductions(&before, &after);
        if spin_raw.any() {
            raw_spins_differing += 1;
        }
        raw_total.add(spin_raw);

        // End-to-end Cloud comparison: all 360 slots and the Front Sector.
        let sequence = u64::from(spin as u32);
        let old_cloud = Cloud::from_reduction(&before, sequence);
        let new_cloud = Cloud::from_reduction(&after, sequence);
        let slot_mismatches = count_slot_mismatches(&old_cloud, &new_cloud);
        slot_mismatches_total += u64::from(slot_mismatches);
        if slot_mismatches != 0 {
            slot_mismatch_spins += 1;
        }
        if old_cloud.front_sector_obstacle() != new_cloud.front_sector_obstacle() {
            front_sector_mismatches += 1;
        }

        if (spin + 1) % PROGRESS_EVERY == 0 {
            info!(
                "lidar-bench: spin={} aggregate={} bucketise={} cycles",
                spin + 1,
                before_cycles,
                after_cycles
            );
        }
    }

    // ── Summary ─────────────────────────────────────────────────────────────
    let mean_before = aggregate_stats.mean(MEASURED_SPINS);
    let mean_after = bucketise_stats.mean(MEASURED_SPINS);
    let populated_buckets_mean = populated_buckets_total / u64::from(MEASURED_SPINS as u32);
    let load_before = mean_before as f32 * spin_rate_hz / CORE_HZ * 100.0;
    let load_after = mean_after as f32 * spin_rate_hz / CORE_HZ * 100.0;
    let speedup_x100 = mean_before.saturating_mul(100) / mean_after.max(1);
    let slots_total = MEASURED_SPINS * SLOTS;

    info!(
        "lidar-bench: spins={} populated_buckets_mean={} of {}",
        MEASURED_SPINS, populated_buckets_mean, SLOTS
    );
    info!(
        "lidar-bench: aggregate cycles min={} mean={} max={}",
        aggregate_stats.min, mean_before, aggregate_stats.max
    );
    info!(
        "lidar-bench: bucketise cycles min={} mean={} max={}",
        bucketise_stats.min, mean_after, bucketise_stats.max
    );
    info!("lidar-bench: speedup_x100={}", speedup_x100);
    info!("lidar-bench: spin_rate_hz={} period_us={}", spin_rate_hz, mean_read_us);
    info!(
        "lidar-bench: core1_load_percent aggregate={} bucketise={}",
        load_before, load_after
    );
    info!(
        "lidar-bench: reduction_mismatch spins_differing={} len={} resolution={} angle={} distance={} intensity={} buckets={}",
        raw_spins_differing,
        raw_total.len,
        raw_total.resolution,
        raw_total.angle,
        raw_total.distance,
        raw_total.intensity,
        raw_total.buckets
    );
    info!(
        "lidar-bench: cloud slots_total={} slot_mismatches={} spins_with_slot_mismatch={} front_sector_mismatches={}",
        slots_total, slot_mismatches_total, slot_mismatch_spins, front_sector_mismatches
    );

    // ── Go/No-Go ────────────────────────────────────────────────────────────
    let problem_confirmed = mean_before >= PROBLEM_THRESHOLD_CYCLES;
    let improvement_confirmed = mean_after.saturating_mul(IMPROVEMENT_DIVISOR) <= mean_before;
    let outputs_identical = slot_mismatches_total == 0 && front_sector_mismatches == 0;

    if problem_confirmed && improvement_confirmed && outputs_identical {
        info!("lidar-bench: gate=GO reason=problem_confirmed+improvement_confirmed+outputs_identical");
    } else {
        info!(
            "lidar-bench: gate=NO-GO reason=problem_confirmed={} improvement_confirmed={} outputs_identical={}",
            problem_confirmed, improvement_confirmed, outputs_identical
        );
    }

    // Keep the target alive so the log is complete before the capture times out.
    loop {
        Timer::after(Duration::from_secs(60)).await;
    }
}
