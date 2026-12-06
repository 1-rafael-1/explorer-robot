//! Bench trigger for the `LiDAR`, compiled only with the non-default `bench_lidar` feature.
//!
//! Room Scan is panel-only, so exercising the `LiDAR` load on the link otherwise needs a
//! human at the touch screen. This task enables the sensor after boot so the
//! `LIDAR_CLOUD` stream flows to the Bridge without touching the UI. It issues no
//! motion and touches no other sensor; the production build is unchanged.

use defmt::info;
use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};

/// Let the link, the Bridge and the daemon settle before the cloud starts.
const SETTLE_MS: u64 = 10_000;

/// Spawn the bench `LiDAR` task.
#[allow(clippy::unwrap_used)]
pub fn init(spawner: Spawner) {
    spawner.spawn(bench_lidar_task().unwrap());
}

/// Enables the sensor once, then holds so the log stays quiet.
#[embassy_executor::task]
async fn bench_lidar_task() {
    Timer::after(Duration::from_millis(SETTLE_MS)).await;
    info!("bench-lidar: enabling the LiDAR");
    crate::task::sensors::lidar::enable().await;
}
