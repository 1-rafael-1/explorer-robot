//! Perception state module.
//!
//! Owns the `LiDAR` point cloud behind a single interface. Obstacle and
//! floor-drop detection flags are exposed via lock-free atomics (fast path)
//! while the point cloud sits behind a mutex (rich path). The `LiDAR` task is
//! the only writer of the obstacle flag.
//!
//! Obstacle perception is driven by a 360° `LiDAR` point cloud. The front and
//! rear VL53L1X rangefinders are floor-drop detectors (stairs, ledges) — they are
//! **not** obstacle sensors. The rangefinder task is the sole writer of the
//! aggregate and per-sensor floor-drop flags.
//!
//! Lock order (when multiple state mutexes are needed):
//! 1) power state mutex (use power module accessors)
//! 2) `CALIBRATION_STATE`
//! 3) perception mutex (private — use accessor functions)
//! 4) `MOTION_STATE`
//! 5) `ACTIVITY_STATE` (use accessor functions, see `activity` module)
//! 6) `IMU_TEST_STATE` — independent leaf; never taken while another state mutex is held
//! 7) `RANGEFINDER_STATE` / `RANGEFINDER_TEST_STATE` — independent leaves; never taken while another state mutex is held

use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};

use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, mutex::Mutex};
use lidar_cloud::Cloud;
use rangefinder::{FloorDropStatus, FloorState, PairState};

// ── LiDAR point cloud ────────────────────────────────────────────────────────
//
// The cloud type is the `lidar-cloud` crate's [`Cloud`]: 360 one-degree slots of
// an optional distance in centimetres, slot 0 dead ahead, increasing slots
// clockwise on the glass (ADR-0012). A missing return is `None`, never a zero
// distance.

// ── Atomics (lock-free fast path for reads) ────────────────────────────────────

/// `LiDAR` obstacle detection flag — written by `set_lidar_obstacle`, read lock-free.
static LIDAR_OBSTACLE: AtomicBool = AtomicBool::new(false);
/// Aggregate floor-drop flag (the OR of both sensors) — written by the rangefinder task.
static FLOOR_DROP: AtomicBool = AtomicBool::new(false);
/// Front rangefinder floor-drop flag — written by the rangefinder task.
static FLOOR_DROP_FRONT: AtomicBool = AtomicBool::new(false);
/// Rear rangefinder floor-drop flag — written by the rangefinder task.
static FLOOR_DROP_REAR: AtomicBool = AtomicBool::new(false);
/// Coherent per-sensor reported floor states and pair state — packed into one
/// cell so lock-free readers never see a torn sensor/pair combination.
static FLOOR_DROP_STATUS: AtomicU8 =
    AtomicU8::new(FloorDropStatus::new(FloorState::Unknown, FloorState::Unknown, PairState::Off).encode());
/// Monotonic sequence of aggregate floor-drop detected edges — incremented on
/// each `false -> true` transition so the drive can run at most one
/// Floor-Drop Escape per event.
static FLOOR_DROP_EVENT: AtomicU32 = AtomicU32::new(0);

/// The per-sensor floor-drop decisions and their aggregate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FloorDrops {
    /// The front rangefinder's held floor-drop decision.
    pub front: bool,
    /// The rear rangefinder's held floor-drop decision.
    pub rear: bool,
}

impl FloorDrops {
    /// Build the pair from its sides.
    #[must_use]
    pub const fn new(front: bool, rear: bool) -> Self {
        Self { front, rear }
    }

    /// Whether either sensor sees a floor drop.
    #[must_use]
    pub const fn any(self) -> bool {
        self.front || self.rear
    }
}

// ── Mutex (full picture: point cloud) ─────────────────────────────────────────

/// Mutex-guarded state holding the `LiDAR` point cloud.
static PERCEPTION_STATE: Mutex<CriticalSectionRawMutex, PerceptionState> = Mutex::new(PerceptionState { lidar: None });

/// Internal state behind the mutex — holds the `LiDAR` point cloud.
struct PerceptionState {
    /// Latest `LiDAR` point cloud, if available.
    lidar: Option<Cloud>,
}

// ── Change detection ──────────────────────────────────────────────────────────

/// Outcome of a setter that may change the obstacle flag.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChangeDetected {
    /// The obstacle flag did not change.
    NoChange,
    /// The obstacle flag transitioned from false → true.
    ChangedToDetected,
    /// The obstacle flag transitioned from true → false.
    ChangedToCleared,
}

/// Short log label for one sensor's reported floor state.
pub const fn floor_state_label(state: FloorState) -> &'static str {
    match state {
        FloorState::Unknown => "Unknown",
        FloorState::Floor => "Floor",
        FloorState::Drop => "Drop",
    }
}

/// Short log label for the pair's Floor-Drop Protection state.
pub const fn pair_state_label(pair: PairState) -> &'static str {
    match pair {
        PairState::Off => "Off",
        PairState::Arming => "Arming",
        PairState::Armed => "Armed",
        PairState::Degraded => "Degraded",
        PairState::Failed => "Failed",
    }
}

// ── Public accessors (lock-free) ──────────────────────────────────────────────

/// Set the `LiDAR` obstacle flag.
///
/// Returns whether the obstacle state changed. The flag lives only in the
/// lock-free atomic; the `LiDAR` task is its sole writer, so nothing else
/// mirrors the value back into this module.
pub fn set_lidar_obstacle(detected: bool) -> ChangeDetected {
    let old = LIDAR_OBSTACLE.load(Ordering::Relaxed);
    LIDAR_OBSTACLE.store(detected, Ordering::Relaxed);
    change_detected(old, detected)
}

/// Set the per-sensor floor-drop flags and their aggregate, together with the
/// coherent per-sensor floor state and pair snapshot.
///
/// Returns whether the aggregate changed. The rangefinder task is the sole
/// writer; the floor-drop behaviour handler reads the live value for the
/// indicator and combines it with the event edge for the brake decision. The
/// status snapshot is stored on every call, even when the aggregate flag does
/// not change, so `Floor`/`Drop`/`Unknown` transitions during an invalid hold
/// or recovery stay visible to the drive loop.
pub fn set_floor_drop(drops: FloorDrops, status: FloorDropStatus) -> ChangeDetected {
    FLOOR_DROP_STATUS.store(status.encode(), Ordering::Relaxed);
    FLOOR_DROP_FRONT.store(drops.front, Ordering::Relaxed);
    FLOOR_DROP_REAR.store(drops.rear, Ordering::Relaxed);
    let detected = drops.any();
    let old = FLOOR_DROP.load(Ordering::Relaxed);
    FLOOR_DROP.store(detected, Ordering::Relaxed);
    let change = change_detected(old, detected);
    if matches!(change, ChangeDetected::ChangedToDetected) {
        FLOOR_DROP_EVENT.fetch_add(1, Ordering::Relaxed);
    }
    change
}

/// Returns `true` if the `LiDAR` sensor reports an obstacle.
/// Lock-free — safe to call from any context.
pub fn is_obstacle_detected() -> bool {
    LIDAR_OBSTACLE.load(Ordering::Relaxed)
}

/// Returns `true` if a floor drop is currently detected.
/// Lock-free — safe to call from any context.
pub fn is_floor_drop_detected() -> bool {
    FLOOR_DROP.load(Ordering::Relaxed)
}

/// Returns the per-sensor floor-drop decisions.
/// Lock-free — safe to call from any context.
pub fn floor_drops() -> FloorDrops {
    FloorDrops::new(
        FLOOR_DROP_FRONT.load(Ordering::Relaxed),
        FLOOR_DROP_REAR.load(Ordering::Relaxed),
    )
}

/// Returns each sensor's reported floor state and the pair's Floor-Drop
/// Protection state as one coherent lock-free snapshot.
///
/// Lock-free — safe to call from any context. The drive path reads this for the
/// Floor-Drop Escape decision and its ongoing interlock.
pub fn floor_drop_status() -> FloorDropStatus {
    FloorDropStatus::decode(FLOOR_DROP_STATUS.load(Ordering::Relaxed))
}

/// Returns the current floor-drop event sequence.
///
/// It increments once per aggregate detected edge, so the drive can bound the
/// Floor-Drop Escape to one move per drop event even when an interrupted
/// Activity's teardown races the brake interrupt. Lock-free — safe to call from
/// any context.
pub fn floor_drop_event() -> u32 {
    FLOOR_DROP_EVENT.load(Ordering::Relaxed)
}

// ── Public accessors (async — touch the mutex) ────────────────────────────────

/// Replace the stored `LiDAR` point cloud with a new scan.
pub async fn update_lidar_points(cloud: Cloud) {
    let mut state = PERCEPTION_STATE.lock().await;
    state.lidar = Some(cloud);
}

/// Return a clone of the current `LiDAR` point cloud, if available.
pub async fn get_lidar_snapshot() -> Option<Cloud> {
    PERCEPTION_STATE.lock().await.lidar.clone()
}

/// Run `f` with the stored `LiDAR` cloud borrowed under the lock.
///
/// A caller that only reads the cloud — the Room Scan refresh, which hands the
/// slots to the UI model under the mutex — uses this instead of
/// [`get_lidar_snapshot`] so the 360-slot array is never cloned. The closure
/// runs while the perception mutex is held, so it must not take another lock:
/// perception is lock-order step 3 (see the module docs). The borrowed cloud is
/// `None` when the sensor has published nothing.
pub async fn with_lidar<R>(f: impl FnOnce(Option<&Cloud>) -> R) -> R {
    let state = PERCEPTION_STATE.lock().await;
    f(state.lidar.as_ref())
}

/// Clear the stored `LiDAR` cloud and its obstacle flag.
///
/// Called by the `LiDAR` task's disable and terminal-failure paths so stale data
/// cannot outlive a powered-down sensor: the cloud becomes absent and the
/// obstacle flag is cleared in the lock-free snapshot.
///
/// Returns [`ChangeDetected::ChangedToCleared`] when the obstacle flag had been
/// set, so the caller can raise the matching cleared edge. Takes only the
/// perception mutex (lock-order step 3) and holds no other lock.
pub async fn clear_lidar_state() -> ChangeDetected {
    let old = LIDAR_OBSTACLE.swap(false, Ordering::Relaxed);

    let mut state = PERCEPTION_STATE.lock().await;
    state.lidar = None;
    drop(state);

    change_detected(old, false)
}

// ── Internal helpers ──────────────────────────────────────────────────────────

/// Map (old, new) obstacle flag states to a `ChangeDetected` variant.
const fn change_detected(old: bool, new: bool) -> ChangeDetected {
    match (old, new) {
        (false, true) => ChangeDetected::ChangedToDetected,
        (true, false) => ChangeDetected::ChangedToCleared,
        _ => ChangeDetected::NoChange,
    }
}
