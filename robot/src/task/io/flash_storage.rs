//! Flash storage task for persistent calibration data
//!
//! This module provides a task that manages storing and retrieving calibration data
//! to/from flash memory using the `sequential-storage` crate. It handles motor
//! calibration, distance calibration, the DMP Bias Snapshot, the Attitude Zero
//! and the per-robot Drive Tuning record.
//!
//! The data is stored in the `FLASH_STORAGE` section of flash memory defined in
//! `memory.x` (last 8 KB = 2 sectors of 4 KB each).

use core::sync::atomic::{AtomicU32, Ordering};

use attitude_cal::{ATTITUDE_ZERO_ENCODED_LEN, AttitudeZero};
use defmt::{debug, error, info, warn};
use dmp_cal::{DMP_BIAS_ENCODED_LEN, DmpBiasSnapshot};
use drive_core::drive_tuning::{DRIVE_TUNING_RECORD_ENCODED_LEN, DriveTuningRecord};
use embassy_futures::select::{Either, select};
use embassy_rp::{
    flash::{ERASE_SIZE, Flash},
    mode::Async,
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel, mutex::Mutex};
use embassy_time::{Duration, Instant, Timer};
use motor_cal::{
    Direction, DirectionSpeedTrim, DirectionalDistanceScale, DistanceScale, MotorCalibrationRecord, RECORD_ENCODED_LEN,
};
use sequential_storage::{
    cache::NoCache,
    map::{Key, MapConfig, MapStorage, SerializationError, Value},
};

use crate::system::{
    event::{Events, raise_event},
    state::calibration,
};

/// Size of one flash sector (4 KB on RP2350).
const FLASH_SECTOR_SIZE: usize = ERASE_SIZE;

/// Number of sectors to use for storage (2 sectors for wear leveling).
const STORAGE_SECTOR_COUNT: usize = 2;

/// Total storage size.
const STORAGE_SIZE: usize = FLASH_SECTOR_SIZE * STORAGE_SECTOR_COUNT;

/// Size of the command queue.
const COMMAND_QUEUE_SIZE: usize = 3;

/// Channel for sending flash storage commands.
static FLASH_COMMAND_CHANNEL: Channel<CriticalSectionRawMutex, FlashCommand, COMMAND_QUEUE_SIZE> = Channel::new();

/// Reply slot for one in-flight DMP Bias Snapshot save.
///
/// Capacity one matches the single Active Claim that can start a calibration;
/// a late answer to a timed-out request is dropped rather than wedging the task.
static DMP_BIAS_SAVE_REPLY: Channel<CriticalSectionRawMutex, bool, 1> = Channel::new();

/// The single-slot, sequence-tagged reply channel shared by the sequenced saves.
type SaveReply<E> = Channel<CriticalSectionRawMutex, (u32, Result<(), E>), 1>;

/// Reply slot for one in-flight Motor Calibration Curve save.
///
/// Capacity one and one writer match the DMP bias reply: a late answer to a
/// timed-out request is dropped, and the next save drains it before dispatching
/// its own command. Each reply carries the save's sequence number so a stale
/// answer can never be mistaken for the current request.
static MOTOR_CURVE_SAVE_REPLY: SaveReply<MotorCurveSaveError> = Channel::new();

/// The sequence number of the most recent Motor Calibration Curve save.
static MOTOR_CURVE_SAVE_SEQ: AtomicU32 = AtomicU32::new(0);

/// The sequence of the save whose caller is still waiting, or `0` for none.
///
/// The flash task publishes an applied curve only when this still matches the
/// command's sequence, so a save that completed after its caller timed out does
/// not change the leaf behind the caller's back.
static MOTOR_CURVE_SAVE_ACTIVE: AtomicU32 = AtomicU32::new(0);

/// Reply slot for one in-flight Distance Scale save.
///
/// Capacity one and one writer match the other calibration replies: a late
/// answer to a timed-out request is dropped, and the next save drains it before
/// dispatching its own command. Each reply carries the save's sequence number so
/// a stale answer can never be mistaken for the current request.
static DISTANCE_SCALE_SAVE_REPLY: SaveReply<DistanceScaleSaveError> = Channel::new();

/// The sequence number of the most recent Distance Scale save.
static DISTANCE_SCALE_SAVE_SEQ: AtomicU32 = AtomicU32::new(0);

/// The sequence of the Distance Scale save whose caller is still waiting, or
/// `0` for none.
///
/// The flash task publishes the new scales and summary only when this still
/// matches the command's sequence, so a save that completed after its caller
/// timed out does not change the leaf behind the caller's back.
static DISTANCE_SCALE_SAVE_ACTIVE: AtomicU32 = AtomicU32::new(0);

/// Reply slot for one in-flight Attitude Zero save.
///
/// Capacity one and one writer match the Motor Calibration reply: a late answer
/// to a timed-out request is dropped, and the next save drains it before
/// dispatching its own command. Each reply carries the save's sequence number so
/// a stale answer can never be mistaken for the current request.
static ATTITUDE_ZERO_SAVE_REPLY: SaveReply<AttitudeZeroSaveError> = Channel::new();

/// The sequence number of the most recent Attitude Zero save.
static ATTITUDE_ZERO_SAVE_SEQ: AtomicU32 = AtomicU32::new(0);

/// The sequence of the Attitude Zero save whose caller is still waiting, or `0`
/// for none.
///
/// The flash task publishes the applied rotation and summary only when this
/// still matches the command's sequence, so a save that completed after its
/// caller timed out does not change the leaf behind the caller's back.
static ATTITUDE_ZERO_SAVE_ACTIVE: AtomicU32 = AtomicU32::new(0);

/// Reply slot for one in-flight Drive Tuning record save.
///
/// Capacity one and one writer match the other calibration replies: a late
/// answer to a timed-out request is dropped, and the next save drains it before
/// dispatching its own command. Each reply carries the save's sequence number so
/// a stale answer can never be mistaken for the current request.
static DRIVE_TUNING_SAVE_REPLY: SaveReply<DriveTuningSaveError> = Channel::new();

/// The sequence number of the most recent Drive Tuning record save.
static DRIVE_TUNING_SAVE_SEQ: AtomicU32 = AtomicU32::new(0);

/// The sequence of the Drive Tuning save whose caller is still waiting, or `0`
/// for none.
///
/// The flash task publishes the applied tuning, status and summary only when
/// this still matches the command's sequence, so a save that completed after
/// its caller timed out does not change the leaf behind the caller's back.
static DRIVE_TUNING_SAVE_ACTIVE: AtomicU32 = AtomicU32::new(0);

/// How long [`save_dmp_bias`] waits for the flash task before reporting failure.
///
/// A save erases and rewrites up to one 4 KB sector, which is well under this;
/// the margin covers a queue that is still draining an earlier command.
const DMP_BIAS_SAVE_TIMEOUT_MS: u64 = 5_000;

/// How long [`save_motor_curve`] waits for the flash task before reporting
/// failure.
///
/// The record is one atomic `store_item` over the same 4 KB sector, so the bound
/// and its reasoning match the DMP bias save.
const MOTOR_CURVE_SAVE_TIMEOUT_MS: u64 = 5_000;

/// How long [`save_attitude_zero`] waits for the flash task before reporting
/// failure.
///
/// The record is one atomic `store_item` over the same 4 KB sector, so the bound
/// and its reasoning match the DMP bias save.
const ATTITUDE_ZERO_SAVE_TIMEOUT_MS: u64 = 5_000;

/// How long [`save_distance_scale`] waits for the flash task before reporting
/// failure.
///
/// The record is one atomic `store_item` over the same 4 KB sector, so the bound
/// and its reasoning match the DMP bias save.
const DISTANCE_SCALE_SAVE_TIMEOUT_MS: u64 = 5_000;

/// How long [`save_drive_tuning`] waits for the flash task before reporting
/// failure.
///
/// The record is one atomic `store_item` over the same 4 KB sector, so the bound
/// and its reasoning match the DMP bias save.
const DRIVE_TUNING_SAVE_TIMEOUT_MS: u64 = 5_000;

/// One sequenced calibration save's shared state: sequence counter, active slot,
/// reply channel, timeout and the error values the handshake returns.
struct SaveSlot<E: Copy + 'static> {
    /// The monotonic sequence counter for this save kind.
    seq_counter: &'static AtomicU32,
    /// The sequence of the save whose caller is still waiting, or `0` for none.
    active: &'static AtomicU32,
    /// The one-slot reply channel for this save kind.
    reply: &'static SaveReply<E>,
    /// How long to wait for the flash task's answer, in milliseconds.
    timeout_ms: u64,
    /// The error to report when the command could not be enqueued.
    queue_full: E,
    /// The error to report when the deadline passes first.
    timed_out: E,
    /// The save kind's label for the drop and timeout logs.
    name: &'static str,
}

impl<E: Copy + 'static> SaveSlot<E> {
    /// Allocate a sequence, dispatch through `dispatch`, and wait for the
    /// matching reply or the timeout.
    async fn save(self, dispatch: impl FnOnce(u32) -> bool) -> Result<(), E> {
        let seq = next_save_seq(self.seq_counter);
        self.active.store(seq, Ordering::Relaxed);

        // A late answer to an earlier request must not be mistaken for this one.
        while self.reply.try_receive().is_ok() {}

        if !dispatch(seq) {
            self.active.store(0, Ordering::Relaxed);
            warn!("{} save dropped — flash command queue full", self.name);
            return Err(self.queue_full);
        }

        let deadline = Instant::now() + Duration::from_millis(self.timeout_ms);
        loop {
            match select(self.reply.receive(), Timer::at(deadline)).await {
                Either::First((reply_seq, result)) => {
                    if reply_seq != seq {
                        // A stale answer: discard it and keep waiting for ours.
                        continue;
                    }
                    self.active.store(0, Ordering::Relaxed);
                    return result;
                }
                Either::Second(()) => {
                    self.active.store(0, Ordering::Relaxed);
                    warn!("{} save timed out after {}ms", self.name, self.timeout_ms);
                    return Err(self.timed_out);
                }
            }
        }
    }
}

/// Allocate a sequence no earlier reply can carry, avoiding zero (the "none"
/// sentinel for the active slot).
fn next_save_seq(seq_counter: &'static AtomicU32) -> u32 {
    let seq = seq_counter.fetch_add(1, Ordering::Relaxed).wrapping_add(1);
    if seq == 0 {
        seq_counter.store(1, Ordering::Relaxed);
        1
    } else {
        seq
    }
}

/// The last durable DMP Bias Snapshot, managed by the `flash_storage` task only.
///
/// Set by the boot query when flash holds a valid snapshot, and by a save only
/// after `store_item` succeeded. Never cleared, so a failed save leaves the
/// previous durable snapshot here for the DMP calibration runner to restore.
static DMP_BIAS_CACHE: Mutex<CriticalSectionRawMutex, Option<DmpBiasWords>> = Mutex::new(None);

/// Return the latest cached DMP Bias Snapshot, if the boot query found one.
///
/// `None` before the boot query runs, after a query that found no snapshot, and
/// before any save. The DMP calibration runner uses it to restore the DMP after
/// a Stop or failure without writing flash again.
pub async fn get_cached_dmp_bias() -> Option<DmpBiasWords> {
    *DMP_BIAS_CACHE.lock().await
}

/// Send a flash storage command.
pub async fn send_flash_command(command: FlashCommand) {
    FLASH_COMMAND_CHANNEL.send(command).await;
}

/// Save a DMP Bias Snapshot and report whether flash took it.
///
/// [`send_flash_command`] only enqueues the write, so a caller that returns on
/// the enqueue reports success before persistence has happened. This waits for
/// the task's answer: `true` once `store_item` succeeded, `false` when the
/// write failed, the command could not be enqueued, or the task did not answer.
/// The caller must treat `false` as "the old snapshot is still the durable
/// one".
pub async fn save_dmp_bias(words: DmpBiasWords) -> bool {
    // A late answer to a timed-out request must not be mistaken for this one.
    while DMP_BIAS_SAVE_REPLY.try_receive().is_ok() {}

    if FLASH_COMMAND_CHANNEL
        .try_send(FlashCommand::SaveDmpBias(words))
        .is_err()
    {
        warn!("DMP bias save dropped — flash command queue full");
        return false;
    }

    match select(
        DMP_BIAS_SAVE_REPLY.receive(),
        Timer::after(Duration::from_millis(DMP_BIAS_SAVE_TIMEOUT_MS)),
    )
    .await
    {
        Either::First(saved) => saved,
        Either::Second(()) => {
            warn!("DMP bias save timed out after {}ms", DMP_BIAS_SAVE_TIMEOUT_MS);
            false
        }
    }
}

/// Save a Motor Calibration record and report what flash did with it.
///
/// [`send_flash_command`] only enqueues the write, so a caller that returns on
/// the enqueue reports success before persistence has happened. This waits for
/// the task's answer, matching it to this save's sequence number: `Ok(())` once
/// `store_item` succeeded, and an error when the write failed, the command could
/// not be enqueued, or the task did not answer within
/// [`MOTOR_CURVE_SAVE_TIMEOUT_MS`].
///
/// A timeout is deliberately ambiguous: the task never published the record, so
/// the applied curve is unchanged, but the write may still complete after the
/// deadline, so a reboot may load it. Only [`MotorCurveSaveError::QueueFull`] and
/// [`MotorCurveSaveError::WriteFailed`] prove nothing was written.
///
/// The write is one atomic `store_item` once dispatched: it cannot be
/// interrupted, so a caller that wants to honour a Stop must check for it before
/// calling this.
///
/// # Errors
///
/// Returns [`MotorCurveSaveError::WriteFailed`] when the task reports a failed
/// write, [`MotorCurveSaveError::QueueFull`] when the command could not be
/// enqueued, or [`MotorCurveSaveError::TimedOut`] when the deadline passes first.
pub async fn save_motor_curve(record: MotorCalibrationRecord) -> Result<(), MotorCurveSaveError> {
    SaveSlot {
        seq_counter: &MOTOR_CURVE_SAVE_SEQ,
        active: &MOTOR_CURVE_SAVE_ACTIVE,
        reply: &MOTOR_CURVE_SAVE_REPLY,
        timeout_ms: MOTOR_CURVE_SAVE_TIMEOUT_MS,
        queue_full: MotorCurveSaveError::QueueFull,
        timed_out: MotorCurveSaveError::TimedOut,
        name: "Motor curve",
    }
    .save(|seq| {
        FLASH_COMMAND_CHANNEL
            .try_send(FlashCommand::SaveMotorCurve(MotorCalibrationPayload(record), seq))
            .is_ok()
    })
    .await
}

/// Save an Attitude Zero correction and report what flash did with it.
///
/// [`send_flash_command`] only enqueues the write, so a caller that returns on
/// the enqueue reports success before persistence has happened. This waits for
/// the task's answer, matching it to this save's sequence number: `Ok(())` once
/// `store_item` succeeded, and an error when the write failed, the command could
/// not be enqueued, or the task did not answer within
/// [`ATTITUDE_ZERO_SAVE_TIMEOUT_MS`].
///
/// A timeout is deliberately ambiguous: the task never published the rotation, so
/// the applied correction is unchanged, but the write may still complete after
/// the deadline, so a reboot may load it. Only
/// [`AttitudeZeroSaveError::QueueFull`] and
/// [`AttitudeZeroSaveError::WriteFailed`] prove nothing was written.
///
/// The write is one atomic `store_item` once dispatched: it cannot be
/// interrupted, so a caller that wants to honour a Stop must check for it before
/// calling this.
///
/// # Errors
///
/// Returns [`AttitudeZeroSaveError::WriteFailed`] when the task reports a failed
/// write, [`AttitudeZeroSaveError::QueueFull`] when the command could not be
/// enqueued, or [`AttitudeZeroSaveError::TimedOut`] when the deadline passes
/// first.
pub async fn save_attitude_zero(zero: AttitudeZero) -> Result<(), AttitudeZeroSaveError> {
    SaveSlot {
        seq_counter: &ATTITUDE_ZERO_SAVE_SEQ,
        active: &ATTITUDE_ZERO_SAVE_ACTIVE,
        reply: &ATTITUDE_ZERO_SAVE_REPLY,
        timeout_ms: ATTITUDE_ZERO_SAVE_TIMEOUT_MS,
        queue_full: AttitudeZeroSaveError::QueueFull,
        timed_out: AttitudeZeroSaveError::TimedOut,
        name: "Attitude zero",
    }
    .save(|seq| {
        FLASH_COMMAND_CHANNEL
            .try_send(FlashCommand::SaveAttitudeZero(AttitudeZeroPayload(zero), seq))
            .is_ok()
    })
    .await
}

/// Save one direction's Distance Scale and report what flash did with it.
///
/// [`send_flash_command`] only enqueues the write, so a caller that returns on
/// the enqueue reports success before persistence has happened. This waits for
/// the task's answer, matching it to this save's sequence number: `Ok(())` once
/// `store_item` succeeded, and an error when the write failed, the command could
/// not be enqueued, the record could not be read, or the task did not answer
/// within [`DISTANCE_SCALE_SAVE_TIMEOUT_MS`].
///
/// A timeout is deliberately ambiguous: the task never published the new scales,
/// so the applied scales are unchanged, but the write may still complete after
/// the deadline, so a reboot may load it. Only
/// [`DistanceScaleSaveError::QueueFull`], [`DistanceScaleSaveError::WriteFailed`]
/// and [`DistanceScaleSaveError::ReadFailed`] prove nothing was written.
///
/// The write is one atomic `store_item` once dispatched: it cannot be
/// interrupted, so a caller that wants to honour a Stop must check for it before
/// calling this.
///
/// # Errors
///
/// Returns [`DistanceScaleSaveError::WriteFailed`] when the task reports a failed
/// write, [`DistanceScaleSaveError::ReadFailed`] when the existing motor record
/// could not be read, [`DistanceScaleSaveError::QueueFull`] when the command
/// could not be enqueued, or [`DistanceScaleSaveError::TimedOut`] when the
/// deadline passes first.
pub async fn save_distance_scale(direction: Direction, scale: DistanceScale) -> Result<(), DistanceScaleSaveError> {
    SaveSlot {
        seq_counter: &DISTANCE_SCALE_SAVE_SEQ,
        active: &DISTANCE_SCALE_SAVE_ACTIVE,
        reply: &DISTANCE_SCALE_SAVE_REPLY,
        timeout_ms: DISTANCE_SCALE_SAVE_TIMEOUT_MS,
        queue_full: DistanceScaleSaveError::QueueFull,
        timed_out: DistanceScaleSaveError::TimedOut,
        name: "Distance scale",
    }
    .save(|seq| {
        FLASH_COMMAND_CHANNEL
            .try_send(FlashCommand::SaveDistanceScale(direction, scale, seq))
            .is_ok()
    })
    .await
}

/// Save a Drive Tuning record and report what flash did with it.
///
/// [`send_flash_command`] only enqueues the write, so a caller that returns on
/// the enqueue reports success before persistence has happened. This waits for
/// the task's answer, matching it to this save's sequence number: `Ok(())` once
/// `store_item` succeeded, and an error when the write failed, the command could
/// not be enqueued, or the task did not answer within
/// [`DRIVE_TUNING_SAVE_TIMEOUT_MS`].
///
/// A timeout is deliberately ambiguous: the task never published the record, so
/// the applied tuning is unchanged, but the write may still complete after the
/// deadline, so a reboot may load it. Only [`DriveTuningSaveError::QueueFull`]
/// and [`DriveTuningSaveError::WriteFailed`] prove nothing was written.
///
/// The write is one atomic `store_item` once dispatched: it cannot be
/// interrupted, so a caller that wants to honour a Stop must check for it before
/// calling this.
///
/// # Errors
///
/// Returns [`DriveTuningSaveError::WriteFailed`] when the task reports a failed
/// write, [`DriveTuningSaveError::QueueFull`] when the command could not be
/// enqueued, or [`DriveTuningSaveError::TimedOut`] when the deadline passes
/// first.
pub async fn save_drive_tuning(record: DriveTuningRecord) -> Result<(), DriveTuningSaveError> {
    SaveSlot {
        seq_counter: &DRIVE_TUNING_SAVE_SEQ,
        active: &DRIVE_TUNING_SAVE_ACTIVE,
        reply: &DRIVE_TUNING_SAVE_REPLY,
        timeout_ms: DRIVE_TUNING_SAVE_TIMEOUT_MS,
        queue_full: DriveTuningSaveError::QueueFull,
        timed_out: DriveTuningSaveError::TimedOut,
        name: "Drive tuning",
    }
    .save(|seq| {
        FLASH_COMMAND_CHANNEL
            .try_send(FlashCommand::SaveDriveTuning(DriveTuningPayload(record), seq))
            .is_ok()
    })
    .await
}

/// Why [`save_drive_tuning`] did not confirm the write.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum DriveTuningSaveError {
    /// The command could not be enqueued: the flash command queue was full.
    QueueFull,
    /// The flash task reported that `store_item` failed.
    WriteFailed,
    /// The task did not answer before [`DRIVE_TUNING_SAVE_TIMEOUT_MS`].
    TimedOut,
}

impl DriveTuningSaveError {
    /// A short, operator-facing reason for the log and Result Report.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::QueueFull => "flash command queue full",
            Self::WriteFailed => "flash write failed",
            Self::TimedOut => "save timed out",
        }
    }
}

/// Why [`save_distance_scale`] did not confirm the write.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum DistanceScaleSaveError {
    /// The command could not be enqueued: the flash command queue was full.
    QueueFull,
    /// The flash task reported that `store_item` failed.
    WriteFailed,
    /// The existing Motor Calibration record could not be read.
    ReadFailed,
    /// The task did not answer before [`DISTANCE_SCALE_SAVE_TIMEOUT_MS`]; the
    /// dispatched write may still land, so a reboot may load the new scale.
    TimedOut,
}

impl DistanceScaleSaveError {
    /// A short, operator-facing reason for the log and Result Report footer.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::QueueFull => "flash command queue full",
            Self::WriteFailed => "flash write failed",
            Self::ReadFailed => "flash read failed",
            Self::TimedOut => "save timed out",
        }
    }
}

/// Why [`save_motor_curve`] did not confirm the write.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum MotorCurveSaveError {
    /// The command could not be enqueued: the flash command queue was full.
    QueueFull,
    /// The flash task reported that `store_item` failed.
    WriteFailed,
    /// The task did not answer before [`MOTOR_CURVE_SAVE_TIMEOUT_MS`].
    TimedOut,
}

impl MotorCurveSaveError {
    /// A short, operator-facing reason for the log and Result Report footer.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::QueueFull => "flash command queue full",
            Self::WriteFailed => "flash write failed",
            Self::TimedOut => "save timed out",
        }
    }
}

/// Why [`save_attitude_zero`] did not confirm the write.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum AttitudeZeroSaveError {
    /// The command could not be enqueued: the flash command queue was full.
    QueueFull,
    /// The flash task reported that `store_item` failed.
    WriteFailed,
    /// The task did not answer before [`ATTITUDE_ZERO_SAVE_TIMEOUT_MS`].
    TimedOut,
}

impl AttitudeZeroSaveError {
    /// A short, operator-facing reason for the log and Result Report.
    #[must_use]
    pub const fn label(self) -> &'static str {
        match self {
            Self::QueueFull => "flash command queue full",
            Self::WriteFailed => "flash write failed",
            Self::TimedOut => "save timed out",
        }
    }
}

/// Receive a flash storage command.
async fn receive_flash_command() -> FlashCommand {
    FLASH_COMMAND_CHANNEL.receive().await
}

// ── Public types ─────────────────────────────────────────────────────────────────

/// Type of calibration data.
#[derive(Debug, Clone, Copy, defmt::Format, PartialEq, Eq)]
pub enum CalibrationKind {
    /// Motor calibration data.
    Motor,
    /// Distance calibration data.
    Distance,
    /// DMP Bias Snapshot.
    DmpBias,
    /// Attitude Zero record.
    ///
    /// Internal boot-load kind only: it is never mapped to a wire calibration
    /// kind, and the Remote does not see the Attitude Zero boot load.
    AttitudeZero,
    /// Drive Tuning record.
    ///
    /// Internal boot-load kind only: it is never mapped to a wire calibration
    /// kind, and the Remote does not see the Drive Tuning boot load.
    DriveTuning,
}

/// Calibration data variants.
#[derive(Debug, Clone, Copy, defmt::Format)]
pub enum CalibrationDataKind {
    /// A valid Motor Calibration Curve was loaded and published to the leaf.
    ///
    /// Only the record's identity travels here: the curve itself lives in the
    /// calibration state leaf, so this event is never a second copy of what is
    /// applied.
    Motor(MotorCalSummary),
    /// The Directional Distance Scale loaded from the Motor Calibration record.
    ///
    /// The values live in the calibration state leaf already; this carries them
    /// to the boot report so the operator sees both direction scales and their
    /// measured flags.
    Distance(DistanceScalesSummary),
    /// DMP Bias Snapshot (nine raw bias words).
    DmpBias(DmpBiasWords),
    /// A valid Attitude Zero record was loaded, carrying its stored pitch and
    /// roll in degrees for the boot report.
    AttitudeZero {
        /// The stored zero's pitch, in degrees.
        pitch_deg: f32,
        /// The stored zero's roll, in degrees.
        roll_deg: f32,
    },
    /// A valid Drive Tuning record was loaded, carrying the record identity the
    /// boot report names.
    DriveTuning(DriveTuningRecordSummary),
}

/// Identity of the Drive Tuning record that was loaded.
#[derive(Debug, Clone, Copy, defmt::Format, PartialEq, Eq)]
pub struct DriveTuningRecordSummary {
    /// The Calibration Run Id of the stored record.
    pub run_id: u32,
    /// The Motor Calibration Run Id the record was calibrated against.
    pub source_motor_run_id: u32,
    /// The source Calibration Floor, in whole percent.
    pub source_motor_floor_percent: u8,
}

/// The Directional Distance Scale as it crosses the boot event boundary.
#[derive(Debug, Clone, Copy, defmt::Format, PartialEq)]
pub struct DistanceScalesSummary {
    /// The Forward scale in force, in counts per centimetre.
    pub forward_counts_per_cm: f32,
    /// The Reverse scale in force, in counts per centimetre.
    pub reverse_counts_per_cm: f32,
    /// Whether Forward's scale came from Distance Calibration.
    pub forward_measured: bool,
    /// Whether Reverse's scale came from Distance Calibration.
    pub reverse_measured: bool,
    /// The Forward Direction Speed Trim derived from the pair.
    pub forward_speed_trim: f32,
    /// The Reverse Direction Speed Trim derived from the pair.
    pub reverse_speed_trim: f32,
}

impl From<DirectionalDistanceScale> for DistanceScalesSummary {
    fn from(scales: DirectionalDistanceScale) -> Self {
        let trim = DirectionSpeedTrim::from_scales(scales);
        Self {
            forward_counts_per_cm: scales.scale(Direction::Forward).counts_per_cm(),
            reverse_counts_per_cm: scales.scale(Direction::Reverse).counts_per_cm(),
            forward_measured: scales.is_measured(Direction::Forward),
            reverse_measured: scales.is_measured(Direction::Reverse),
            forward_speed_trim: trim.trim(Direction::Forward),
            reverse_speed_trim: trim.trim(Direction::Reverse),
        }
    }
}

/// Identity of the Motor Calibration Curve record that was loaded.
#[derive(Debug, Clone, Copy, defmt::Format, PartialEq, Eq)]
pub struct MotorCalSummary {
    /// The monotonic id of the run that produced the record.
    pub run_id: u32,
    /// The Calibration Floor, in whole percent.
    pub floor_percent: u8,
}

/// Commands that can be sent to the flash storage task.
///
/// The Motor Calibration Curve variant is deliberately one unit: a save carries
/// the whole versioned record, which dwarfs the other commands. The channel
/// holds only three, and `no_std` without an allocator leaves no box to hide
/// the payload behind, so the size difference is accepted rather than papered
/// over.
#[allow(clippy::large_enum_variant)]
#[derive(Debug, Clone)]
pub enum FlashCommand {
    /// Save the DMP Bias Snapshot.
    SaveDmpBias(DmpBiasWords),

    /// Save a Motor Calibration Curve record and publish it as the applied
    /// curve.
    ///
    /// The Motor Calibration Procedure is the only writer; the storage plumbing
    /// lives here so the record and the key are versioned and checksummed in one
    /// place. `u32` is the save's sequence: the task publishes the record's curve,
    /// scale and run id only while that sequence is still the active one, and
    /// answers [`save_motor_curve`] with `Ok(())` only after `store_item`
    /// succeeded.
    SaveMotorCurve(MotorCalibrationPayload, u32),

    /// Save one direction's measured Distance Calibration scale.
    ///
    /// The scale is written into the same versioned Motor Calibration record:
    /// an existing record keeps its curve, raw measurements, run id and the
    /// other direction's scale, and only takes the new scale and measured flag.
    /// `u32` is the save's sequence: the task publishes the record's scales and
    /// summary only while that sequence is still active, and answers
    /// [`save_distance_scale`] with `Ok(())` only after `store_item` succeeded.
    SaveDistanceScale(Direction, DistanceScale, u32),

    /// Save an Attitude Zero correction and publish it as the applied rotation.
    ///
    /// The Attitude Zero Procedure is the only writer; the storage plumbing lives
    /// here so the record and key are versioned and checksummed in one place.
    /// `u32` is the save's sequence: the task publishes the rotation, status and
    /// summary only while that sequence is still the active one, and answers
    /// [`save_attitude_zero`] with `Ok(())` only after `store_item` succeeded.
    SaveAttitudeZero(AttitudeZeroPayload, u32),

    /// Save a per-robot Drive Tuning record and publish it as the applied
    /// tuning.
    ///
    /// The Drive Tuning Calibration is the only writer; the storage plumbing
    /// lives here so the record and key are versioned and checksummed in one
    /// place. `u32` is the save's sequence: the task publishes the applied
    /// tuning, status and summary only while that sequence is still the active
    /// one, and answers [`save_drive_tuning`] with `Ok(())` only after
    /// `store_item` succeeded.
    SaveDriveTuning(DriveTuningPayload, u32),

    /// Request calibration data (responds via event).
    GetData(CalibrationKind),
}

impl FlashCommand {
    /// A short name for the command debug log, without the payload.
    const fn label(&self) -> &'static str {
        match self {
            Self::SaveDmpBias(_) => "SaveDmpBias",
            Self::SaveMotorCurve(..) => "SaveMotorCurve",
            Self::SaveDistanceScale(..) => "SaveDistanceScale",
            Self::SaveAttitudeZero(..) => "SaveAttitudeZero",
            Self::SaveDriveTuning(..) => "SaveDriveTuning",
            Self::GetData(_) => "GetData",
        }
    }
}

// ── Persisted data structures ───────────────────────────────────────────────────

/// The nine raw DMP bias words as the firmware carries them.
///
/// `dmp-cal` is a pure model with no `defmt` dependency, and the calibration
/// data kinds derive `defmt::Format`, so the payload crosses the task boundary
/// as this small firmware-local type. Encoding and validation stay in
/// [`DmpBiasSnapshot`].
#[derive(Debug, Clone, Copy, defmt::Format, PartialEq, Eq)]
pub struct DmpBiasWords {
    /// Raw gyroscope bias words.
    pub gyro: [i32; 3],
    /// Raw accelerometer bias words.
    pub accel: [i32; 3],
    /// Raw compass bias words.
    pub compass: [i32; 3],
}

impl From<DmpBiasSnapshot> for DmpBiasWords {
    fn from(snapshot: DmpBiasSnapshot) -> Self {
        Self {
            gyro: snapshot.gyro_bias(),
            accel: snapshot.accel_bias(),
            compass: snapshot.compass_bias(),
        }
    }
}

impl From<DmpBiasWords> for DmpBiasSnapshot {
    fn from(words: DmpBiasWords) -> Self {
        Self::new(words.gyro, words.accel, words.compass)
    }
}

// ── Sequential-storage keys ─────────────────────────────────────────────────────

/// Storage keys for sequential-storage.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
enum StorageKey {
    /// Retired motor calibration key (`2 × f32`). Never read, written or
    /// migrated again, but kept so the numeric key is never reused and an old
    /// flash entry stays a known, ignored record rather than corrupting the map.
    #[allow(dead_code)]
    RetiredMotorCalibration = 0,
    /// Retired distance calibration key (a bare `f32` factor). Never read,
    /// written or migrated again, but kept so the numeric key is never reused and
    /// an old flash entry stays a known, ignored record rather than corrupting
    /// the map. Both direction scales live in [`StorageKey::MotorCurve`].
    #[allow(dead_code)]
    RetiredDistanceFactor = 1,
    /// Retired host-calibration key. Never requested or written again, but kept
    /// so the numeric key is never reused and an old flash entry stays a known,
    /// ignored record rather than corrupting the map.
    #[allow(dead_code)]
    ImuFlags = 2,
    DmpBias = 3,
    /// The versioned, checksummed Motor Calibration Curve record.
    MotorCurve = 4,
    /// The versioned, checksummed Attitude Zero record.
    AttitudeZero = 5,
    /// The versioned, checksummed per-robot Drive Tuning record.
    DriveTuning = 6,
}

impl Key for StorageKey {
    fn serialize_into(&self, buffer: &mut [u8]) -> Result<usize, SerializationError> {
        if buffer.is_empty() {
            return Err(SerializationError::BufferTooSmall);
        }
        buffer[0] = *self as u8;
        Ok(1)
    }

    fn deserialize_from(buffer: &[u8]) -> Result<(Self, usize), SerializationError>
    where
        Self: Sized,
    {
        if buffer.is_empty() {
            return Err(SerializationError::BufferTooSmall);
        }
        match buffer[0] {
            0 => Ok((Self::RetiredMotorCalibration, 1)),
            1 => Ok((Self::RetiredDistanceFactor, 1)),
            2 => Ok((Self::ImuFlags, 1)),
            3 => Ok((Self::DmpBias, 1)),
            4 => Ok((Self::MotorCurve, 1)),
            5 => Ok((Self::AttitudeZero, 1)),
            6 => Ok((Self::DriveTuning, 1)),
            _ => Err(SerializationError::InvalidFormat),
        }
    }
}

// ── Value impl for the Motor Calibration Curve record ───────────────────────────

/// A Motor Calibration Curve record as it crosses the task boundary and is
/// stored in flash.
///
/// The firmware-local newtype exists because `sequential-storage`'s `Value`
/// trait is foreign to both `motor-cal` and this crate (the orphan rule).
/// Encoding stays in the model: [`Value::serialize_into`] delegates to
/// [`MotorCalibrationRecord::encode_into`] and [`Value::deserialize_from`] to
/// [`MotorCalibrationRecord::decode`], so the stored bytes are the versioned,
/// checksummed payload rather than a firmware-specific layout.
#[derive(Debug, Clone)]
pub struct MotorCalibrationPayload(
    /// The record to store or the record that was loaded.
    pub MotorCalibrationRecord,
);

impl Value<'_> for MotorCalibrationPayload {
    fn serialize_into(&self, buffer: &mut [u8]) -> Result<usize, SerializationError> {
        self.0
            .encode_into(buffer)
            .map_err(|_| SerializationError::BufferTooSmall)
    }

    fn deserialize_from(buffer: &[u8]) -> Result<(Self, usize), SerializationError>
    where
        Self: Sized,
    {
        let record = MotorCalibrationRecord::decode(buffer).map_err(|_| SerializationError::InvalidFormat)?;
        Ok((Self(record), RECORD_ENCODED_LEN))
    }
}

// ── Value impl for the Attitude Zero record ──────────────────────────────────────

/// An Attitude Zero correction as it crosses the task boundary and is stored in
/// flash.
///
/// The firmware-local newtype exists because `sequential-storage`'s `Value`
/// trait is foreign to both `attitude-cal` and this crate (the orphan rule).
/// Encoding and validation stay in the model: [`Value::serialize_into`]
/// delegates to [`AttitudeZero::encode`] and [`Value::deserialize_from`] to
/// [`AttitudeZero::decode`], so the stored bytes are the versioned, checksummed
/// payload rather than a firmware-specific layout.
#[derive(Debug, Clone, Copy)]
pub struct AttitudeZeroPayload(
    /// The correction to store or the correction that was loaded.
    pub AttitudeZero,
);

impl Value<'_> for AttitudeZeroPayload {
    fn serialize_into(&self, buffer: &mut [u8]) -> Result<usize, SerializationError> {
        if buffer.len() < ATTITUDE_ZERO_ENCODED_LEN {
            return Err(SerializationError::BufferTooSmall);
        }
        let encoded = self.0.encode();
        buffer[..ATTITUDE_ZERO_ENCODED_LEN].copy_from_slice(&encoded);
        Ok(ATTITUDE_ZERO_ENCODED_LEN)
    }

    fn deserialize_from(buffer: &[u8]) -> Result<(Self, usize), SerializationError>
    where
        Self: Sized,
    {
        if buffer.len() < ATTITUDE_ZERO_ENCODED_LEN {
            return Err(SerializationError::BufferTooSmall);
        }
        let zero = AttitudeZero::decode(&buffer[..ATTITUDE_ZERO_ENCODED_LEN])
            .map_err(|_| SerializationError::InvalidFormat)?;
        Ok((Self(zero), ATTITUDE_ZERO_ENCODED_LEN))
    }
}

// ── Value impl for the Drive Tuning record ─────────────────────────────────────

/// A Drive Tuning record as it crosses the task boundary and is stored in flash.
///
/// The firmware-local newtype exists because `sequential-storage`'s `Value`
/// trait is foreign to both `drive-core` and this crate (the orphan rule).
/// Encoding and validation stay in the model: [`Value::serialize_into`]
/// delegates to [`DriveTuningRecord::encode`] and [`Value::deserialize_from`] to
/// [`DriveTuningRecord::decode`], so the stored bytes are the versioned,
/// checksummed payload rather than a firmware-specific layout.
#[derive(Debug, Clone, Copy)]
pub struct DriveTuningPayload(
    /// The record to store or the record that was loaded.
    pub DriveTuningRecord,
);

impl Value<'_> for DriveTuningPayload {
    fn serialize_into(&self, buffer: &mut [u8]) -> Result<usize, SerializationError> {
        self.0.encode(buffer).map_err(|_| SerializationError::BufferTooSmall)
    }

    fn deserialize_from(buffer: &[u8]) -> Result<(Self, usize), SerializationError>
    where
        Self: Sized,
    {
        if buffer.len() < DRIVE_TUNING_RECORD_ENCODED_LEN {
            return Err(SerializationError::BufferTooSmall);
        }
        let record = DriveTuningRecord::decode(&buffer[..DRIVE_TUNING_RECORD_ENCODED_LEN])
            .map_err(|_| SerializationError::InvalidFormat)?;
        Ok((Self(record), DRIVE_TUNING_RECORD_ENCODED_LEN))
    }
}

// ── Value impl for DmpBiasWords (DMP Bias Snapshot, 39 bytes) ───────────────────

/// Persists the DMP Bias Snapshot through the model's versioned, checksummed
/// encoding. A corrupt or incompatible value is rejected on load.
impl Value<'_> for DmpBiasWords {
    fn serialize_into(&self, buffer: &mut [u8]) -> Result<usize, SerializationError> {
        if buffer.len() < DMP_BIAS_ENCODED_LEN {
            return Err(SerializationError::BufferTooSmall);
        }
        let encoded = DmpBiasSnapshot::from(*self).encode();
        buffer[..DMP_BIAS_ENCODED_LEN].copy_from_slice(&encoded);
        Ok(DMP_BIAS_ENCODED_LEN)
    }

    fn deserialize_from(buffer: &[u8]) -> Result<(Self, usize), SerializationError>
    where
        Self: Sized,
    {
        if buffer.len() < DMP_BIAS_ENCODED_LEN {
            return Err(SerializationError::BufferTooSmall);
        }
        let snapshot =
            DmpBiasSnapshot::decode(&buffer[..DMP_BIAS_ENCODED_LEN]).map_err(|_| SerializationError::InvalidFormat)?;
        Ok((Self::from(snapshot), DMP_BIAS_ENCODED_LEN))
    }
}

// ── Storage handles ────────────────────────────────────────────────────────────

/// The one `sequential-storage` map this task owns.
type CalibrationStorage = MapStorage<StorageKey, Flash<'static, Async, { 2048 * 1024 }>, NoCache>;

/// The error a fetch or store on that map returns.
type StorageError = sequential_storage::Error<embassy_rp::flash::Error>;

/// Fetch the one Motor Calibration record, or `None` when flash holds none.
async fn fetch_motor_record(
    storage: &mut CalibrationStorage,
    buffer: &mut [u8],
) -> Result<Option<MotorCalibrationRecord>, StorageError> {
    Ok(storage
        .fetch_item::<MotorCalibrationPayload>(buffer, &StorageKey::MotorCurve)
        .await?
        .map(|payload| payload.0))
}

/// Publish a loaded Motor Calibration record, or clear the motor and distance
/// parts when no valid record exists.
///
async fn publish_loaded_record(record: Option<&MotorCalibrationRecord>) {
    if let Some(record) = record {
        calibration::set_motor_calibration(Some(record.curve()), record.scales()).await;
        calibration::set_motor_run_id(record.run_id()).await;
        publish_motor_summary(Some(record)).await;
    } else {
        calibration::set_motor_calibration(None, DirectionalDistanceScale::nominal()).await;
        calibration::set_motor_run_id(0).await;
        publish_motor_summary(None).await;
    }
}

/// Publish the motor and distance summary parts for `record`, or clear them.
///
async fn publish_motor_summary(record: Option<&MotorCalibrationRecord>) {
    let current = calibration::get_calibration_summary().await;
    let summary = current.with_motor_record(record);
    calibration::set_calibration_summary(&summary).await;
}

/// Publish the distance part of a record without disturbing the applied motor part.
///
/// A Distance read or save applies the scale alone, so the motor curve rows must
/// keep showing the curve the driver is actually using.
async fn publish_distance_summary(record: Option<&MotorCalibrationRecord>) {
    let current = calibration::get_calibration_summary().await;
    let summary = current.with_distance_record(record);
    calibration::set_calibration_summary(&summary).await;
}

/// Publish the DMP summary part for `words`, or clear it.
///
async fn publish_dmp_summary(words: Option<DmpBiasWords>) {
    let snapshot = words.map(DmpBiasSnapshot::from);
    let current = calibration::get_calibration_summary().await;
    let summary = current.with_dmp_snapshot(snapshot.as_ref());
    calibration::set_calibration_summary(&summary).await;
}

/// Publish the Attitude Zero summary part for `zero`, or clear it.
async fn publish_attitude_zero_summary(zero: Option<&AttitudeZero>) {
    let current = calibration::get_calibration_summary().await;
    let summary = current.with_attitude_zero(zero);
    calibration::set_calibration_summary(&summary).await;
}

// ── Flash storage task ──────────────────────────────────────────────────────────

/// Flash storage task.
///
/// This task handles all flash read/write operations for calibration data.
/// It responds to commands sent via the command channel and uses sequential-storage
/// for wear leveling and data integrity.
///
/// The `FLASH_STORAGE` memory region is defined in `memory.x` at the last 8 KB
/// of the 2048 KB flash. We reference it by absolute flash address offset.
#[allow(clippy::too_many_lines)]
#[embassy_executor::task]
pub async fn flash_storage(flash: Flash<'static, Async, { 2048 * 1024 }>) {
    info!("Flash storage task started");

    // FLASH_STORAGE region starts at 0x10000000 + (2048K - 8K).
    // MapConfig interprets the range relative to the provided Flash instance,
    // so we pass the absolute offset from flash base.
    #[allow(clippy::cast_possible_truncation)]
    let flash_base: u32 = (2048 * 1024 - 8 * 1024) as u32;
    #[allow(clippy::cast_possible_truncation)]
    let flash_range = flash_base..(flash_base + STORAGE_SIZE as u32);

    // Create storage instance (owns flash and cache).
    let mut storage = MapStorage::<StorageKey, _, _>::new(flash, MapConfig::new(flash_range.clone()), NoCache::new());

    // Scratch buffer for serialization/deserialization. The Motor Calibration
    // record is the largest item at `RECORD_ENCODED_LEN` bytes; the key byte and
    // flash word alignment need a little headroom. The DMP Bias Snapshot (39
    // bytes) fits easily.
    let mut data_buffer: [u8; RECORD_ENCODED_LEN + 8] = [0; RECORD_ENCODED_LEN + 8];

    // Main command processing loop
    loop {
        let command = receive_flash_command().await;
        debug!("Flash command received: {}", command.label());

        match command {
            FlashCommand::GetData(kind) => match kind {
                CalibrationKind::Motor => {
                    info!("Loading motor calibration record from flash...");
                    match fetch_motor_record(&mut storage, &mut data_buffer).await {
                        Ok(Some(record)) => {
                            let curve = record.curve();
                            let scales = record.scales();
                            let trim = DirectionSpeedTrim::from_scales(scales);
                            info!(
                                "Motor calibration curve loaded: run={}, floor={}%, fwd={} (measured={}) trim_fwd={}, rev={} (measured={}) trim_rev={}",
                                record.run_id(),
                                curve.floor_percent(),
                                scales.scale(Direction::Forward).counts_per_cm(),
                                scales.is_measured(Direction::Forward),
                                trim.trim(Direction::Forward),
                                scales.scale(Direction::Reverse).counts_per_cm(),
                                scales.is_measured(Direction::Reverse),
                                trim.trim(Direction::Reverse)
                            );

                            // Publish the derived curve and directional scales to the one
                            // calibration leaf; the driver and drive path read them there.
                            publish_loaded_record(Some(&record)).await;

                            raise_event(Events::CalibrationDataLoaded(
                                CalibrationKind::Motor,
                                Some(CalibrationDataKind::Motor(MotorCalSummary {
                                    run_id: record.run_id(),
                                    floor_percent: curve.floor_percent(),
                                })),
                            ))
                            .await;
                        }
                        Ok(None) => {
                            info!("No motor calibration record found in flash");
                            publish_loaded_record(None).await;
                            raise_event(Events::CalibrationDataLoaded(CalibrationKind::Motor, None)).await;
                        }
                        Err(e) => {
                            error!("Failed to load motor calibration record: {}", defmt::Debug2Format(&e));
                            publish_loaded_record(None).await;
                            raise_event(Events::CalibrationDataLoaded(CalibrationKind::Motor, None)).await;
                        }
                    }
                }

                CalibrationKind::Distance => {
                    // The encoder scale travels inside the one Motor Calibration
                    // record, so this query reads the same key rather than the
                    // retired bare-factor key.
                    info!("Loading distance calibration from flash...");
                    match fetch_motor_record(&mut storage, &mut data_buffer).await {
                        Ok(Some(record)) => {
                            let scales = record.scales();
                            let trim = DirectionSpeedTrim::from_scales(scales);
                            info!(
                                "Distance calibration loaded: fwd={} counts/cm (measured={}) trim_fwd={}, rev={} counts/cm (measured={}) trim_rev={}",
                                scales.scale(Direction::Forward).counts_per_cm(),
                                scales.is_measured(Direction::Forward),
                                trim.trim(Direction::Forward),
                                scales.scale(Direction::Reverse).counts_per_cm(),
                                scales.is_measured(Direction::Reverse),
                                trim.trim(Direction::Reverse)
                            );
                            publish_loaded_record(Some(&record)).await;
                            raise_event(Events::CalibrationDataLoaded(
                                CalibrationKind::Distance,
                                Some(CalibrationDataKind::Distance(DistanceScalesSummary::from(scales))),
                            ))
                            .await;
                        }
                        Ok(None) => {
                            info!("No distance calibration found in flash - nominal scales in force");
                            publish_loaded_record(None).await;
                            raise_event(Events::CalibrationDataLoaded(CalibrationKind::Distance, None)).await;
                        }
                        Err(e) => {
                            error!("Failed to load distance calibration: {}", defmt::Debug2Format(&e));
                            publish_loaded_record(None).await;
                            raise_event(Events::CalibrationDataLoaded(CalibrationKind::Distance, None)).await;
                        }
                    }
                }
                CalibrationKind::DmpBias => {
                    info!("Loading DMP bias snapshot from flash...");
                    match storage
                        .fetch_item::<DmpBiasWords>(&mut data_buffer, &StorageKey::DmpBias)
                        .await
                    {
                        Ok(Some(words)) => {
                            info!("DMP bias snapshot loaded: {}", words);
                            *DMP_BIAS_CACHE.lock().await = Some(words);
                            publish_dmp_summary(Some(words)).await;

                            raise_event(Events::CalibrationDataLoaded(
                                CalibrationKind::DmpBias,
                                Some(CalibrationDataKind::DmpBias(words)),
                            ))
                            .await;
                        }
                        Ok(None) => {
                            info!("No DMP bias snapshot found in flash");
                            publish_dmp_summary(None).await;
                            raise_event(Events::CalibrationDataLoaded(CalibrationKind::DmpBias, None)).await;
                        }
                        Err(e) => {
                            error!("Failed to load DMP bias snapshot: {}", defmt::Debug2Format(&e));
                            publish_dmp_summary(None).await;
                            raise_event(Events::CalibrationDataLoaded(CalibrationKind::DmpBias, None)).await;
                        }
                    }
                }
                CalibrationKind::AttitudeZero => {
                    info!("Loading attitude zero from flash...");
                    match storage
                        .fetch_item::<AttitudeZeroPayload>(&mut data_buffer, &StorageKey::AttitudeZero)
                        .await
                    {
                        Ok(Some(payload)) => {
                            let zero = payload.0;
                            info!(
                                "Attitude zero loaded: pitch={} roll={}",
                                zero.pitch_deg(),
                                zero.roll_deg()
                            );
                            calibration::set_attitude_zero(Some(&zero)).await;
                            publish_attitude_zero_summary(Some(&zero)).await;
                            raise_event(Events::CalibrationDataLoaded(
                                CalibrationKind::AttitudeZero,
                                Some(CalibrationDataKind::AttitudeZero {
                                    pitch_deg: zero.pitch_deg(),
                                    roll_deg: zero.roll_deg(),
                                }),
                            ))
                            .await;
                        }
                        Ok(None) => {
                            warn!("No attitude zero record found in flash — attitude zero missing");
                            calibration::set_attitude_zero(None).await;
                            publish_attitude_zero_summary(None).await;
                            raise_event(Events::CalibrationDataLoaded(CalibrationKind::AttitudeZero, None)).await;
                        }
                        Err(e) => {
                            warn!(
                                "Attitude zero record rejected (corrupt, truncated or wrong version): {}",
                                defmt::Debug2Format(&e)
                            );
                            calibration::set_attitude_zero(None).await;
                            publish_attitude_zero_summary(None).await;
                            raise_event(Events::CalibrationDataLoaded(CalibrationKind::AttitudeZero, None)).await;
                        }
                    }
                }
                CalibrationKind::DriveTuning => {
                    info!("Loading drive tuning record from flash...");
                    match storage
                        .fetch_item::<DriveTuningPayload>(&mut data_buffer, &StorageKey::DriveTuning)
                        .await
                    {
                        Ok(Some(payload)) => {
                            let record = payload.0;
                            // Resolution against the loaded Motor Calibration
                            // identity and floor happens in the calibration leaf.
                            calibration::set_drive_tuning(Some(&record)).await;
                            let status = calibration::get_drive_tuning_cal_status().await;
                            info!(
                                "Drive tuning loaded: run={}, source_motor_run={}, floor={}%, status={:?}",
                                record.run_id(),
                                record.source_motor_run_id(),
                                record.source_motor_floor_percent(),
                                status
                            );
                            raise_event(Events::CalibrationDataLoaded(
                                CalibrationKind::DriveTuning,
                                Some(CalibrationDataKind::DriveTuning(DriveTuningRecordSummary {
                                    run_id: record.run_id(),
                                    source_motor_run_id: record.source_motor_run_id(),
                                    source_motor_floor_percent: record.source_motor_floor_percent(),
                                })),
                            ))
                            .await;
                        }
                        Ok(None) => {
                            info!("No drive tuning record found in flash - compiled defaults in force");
                            calibration::set_drive_tuning(None).await;
                            raise_event(Events::CalibrationDataLoaded(CalibrationKind::DriveTuning, None)).await;
                        }
                        Err(e) => {
                            warn!(
                                "Drive tuning record rejected (corrupt, truncated or wrong version): {}",
                                defmt::Debug2Format(&e)
                            );
                            calibration::set_drive_tuning(None).await;
                            raise_event(Events::CalibrationDataLoaded(CalibrationKind::DriveTuning, None)).await;
                        }
                    }
                }
            },

            FlashCommand::SaveDmpBias(words) => {
                info!("Saving DMP bias snapshot to flash...");

                let saved = match storage.store_item(&mut data_buffer, &StorageKey::DmpBias, &words).await {
                    Ok(()) => {
                        // Cache the snapshot only once flash holds it, so a failed
                        // write leaves the last durable snapshot in the cache for a
                        // Stop to restore. The save keeps the cache and the log
                        // only. Raising `CalibrationDataLoaded` here would re-enter
                        // the boot path and could discard the "Calibration saved"
                        // Result Report; only `GetData(DmpBias)` produces that
                        // event.
                        *DMP_BIAS_CACHE.lock().await = Some(words);
                        publish_dmp_summary(Some(words)).await;
                        info!("DMP bias snapshot saved successfully");
                        true
                    }
                    Err(e) => {
                        error!("Failed to save DMP bias snapshot: {}", defmt::Debug2Format(&e));
                        false
                    }
                };

                // A late answer to a timed-out request must not wedge the task, so
                // a full reply slot drops this one.
                if DMP_BIAS_SAVE_REPLY.try_send(saved).is_err() {
                    warn!("DMP bias save result dropped — no waiter");
                }
            }

            FlashCommand::SaveMotorCurve(payload, seq) => {
                let record = &payload.0;
                info!("Saving motor calibration curve to flash (run {})...", record.run_id());

                match storage
                    .store_item(&mut data_buffer, &StorageKey::MotorCurve, &payload)
                    .await
                {
                    Ok(()) => {
                        // Publish only once flash holds the record and the caller is
                        // still waiting, so a timed-out caller's late write cannot
                        // change the leaf behind its back. The reply below is the
                        // save confirmation; the run id is still published so the
                        // leaf names the durable record, but it is not the
                        // confirmation.
                        if MOTOR_CURVE_SAVE_ACTIVE.load(Ordering::Relaxed) == seq {
                            calibration::set_motor_calibration(Some(record.curve()), record.scales()).await;
                            calibration::set_motor_run_id(record.run_id()).await;
                            publish_motor_summary(Some(record)).await;
                            let trim = DirectionSpeedTrim::from_scales(record.scales());
                            info!(
                                "Motor calibration curve saved successfully: trim_fwd={} trim_rev={}",
                                trim.trim(Direction::Forward),
                                trim.trim(Direction::Reverse)
                            );
                        } else {
                            info!(
                                "Motor calibration curve saved to flash but the caller is gone; applied curve unchanged"
                            );
                        }
                        if MOTOR_CURVE_SAVE_REPLY.try_send((seq, Ok(()))).is_err() {
                            warn!("Motor curve save result dropped — no waiter");
                        }
                    }
                    Err(e) => {
                        error!("Failed to save motor calibration curve: {}", defmt::Debug2Format(&e));
                        // Do not publish: the previous record is still the durable
                        // one. A full reply slot drops the answer rather than
                        // wedging the task; the caller then reports its bounded
                        // timeout.
                        if MOTOR_CURVE_SAVE_REPLY
                            .try_send((seq, Err(MotorCurveSaveError::WriteFailed)))
                            .is_err()
                        {
                            warn!("Motor curve save result dropped — no waiter");
                        }
                    }
                }
            }

            FlashCommand::SaveDistanceScale(direction, scale, seq) => {
                info!(
                    "Saving {} distance calibration ({} counts/cm)...",
                    direction.label(),
                    scale.counts_per_cm()
                );

                // The v5 record always carries the motor curve. Saving a distance
                // scale updates only that direction and preserves the curve, raw
                // measurements, run id and the other direction's scale.
                let outcome = match fetch_motor_record(&mut storage, &mut data_buffer).await {
                    Ok(Some(record)) => {
                        let record = record.with_direction_scale(direction, scale);
                        let payload = MotorCalibrationPayload(record);
                        match storage
                            .store_item(&mut data_buffer, &StorageKey::MotorCurve, &payload)
                            .await
                        {
                            Ok(()) => {
                                let record = &payload.0;
                                if DISTANCE_SCALE_SAVE_ACTIVE.load(Ordering::Relaxed) == seq {
                                    // Publish only once flash holds the record and the
                                    // caller is still waiting, so a failed or timed-out
                                    // save leaves the previous scales in force.
                                    calibration::set_distance_scales(record.scales()).await;
                                    publish_distance_summary(Some(record)).await;
                                    let trim = DirectionSpeedTrim::from_scales(record.scales());
                                    info!(
                                        "Distance calibration saved: fwd={} counts/cm trim_fwd={}, rev={} counts/cm trim_rev={}",
                                        record.scales().scale(Direction::Forward).counts_per_cm(),
                                        trim.trim(Direction::Forward),
                                        record.scales().scale(Direction::Reverse).counts_per_cm(),
                                        trim.trim(Direction::Reverse)
                                    );
                                } else {
                                    info!(
                                        "Distance calibration saved to flash but the caller is gone; applied scales unchanged"
                                    );
                                }
                                Ok(())
                            }
                            Err(e) => {
                                error!("Failed to save distance calibration: {}", defmt::Debug2Format(&e));
                                Err(DistanceScaleSaveError::WriteFailed)
                            }
                        }
                    }
                    Ok(None) => {
                        error!("Cannot save distance calibration: no motor calibration record");
                        Err(DistanceScaleSaveError::ReadFailed)
                    }
                    Err(e) => {
                        error!(
                            "Cannot save distance calibration: motor record unreadable ({})",
                            defmt::Debug2Format(&e)
                        );
                        Err(DistanceScaleSaveError::ReadFailed)
                    }
                };
                if DISTANCE_SCALE_SAVE_REPLY.try_send((seq, outcome)).is_err() {
                    warn!("Distance scale save result dropped - no waiter");
                }
            }

            FlashCommand::SaveDriveTuning(payload, seq) => {
                let record = payload.0;
                info!(
                    "Saving drive tuning to flash (run {}, source motor run {}, floor {}%)...",
                    record.run_id(),
                    record.source_motor_run_id(),
                    record.source_motor_floor_percent()
                );

                match storage
                    .store_item(&mut data_buffer, &StorageKey::DriveTuning, &payload)
                    .await
                {
                    Ok(()) => {
                        // Publish only once flash holds the record and the caller
                        // is still waiting, so a failed or timed-out save leaves
                        // the previous applied tuning and summary in force. The
                        // reply below is the save confirmation.
                        if DRIVE_TUNING_SAVE_ACTIVE.load(Ordering::Relaxed) == seq {
                            calibration::set_drive_tuning(Some(&record)).await;
                            info!("Drive tuning saved successfully");
                        } else {
                            info!("Drive tuning saved to flash but the caller is gone; applied tuning unchanged");
                        }
                        if DRIVE_TUNING_SAVE_REPLY.try_send((seq, Ok(()))).is_err() {
                            warn!("Drive tuning save result dropped — no waiter");
                        }
                    }
                    Err(e) => {
                        error!("Failed to save drive tuning: {}", defmt::Debug2Format(&e));
                        // Do not publish: the previous record is still the durable
                        // one. A full reply slot drops the answer rather than
                        // wedging the task; the caller reports its bounded timeout.
                        if DRIVE_TUNING_SAVE_REPLY
                            .try_send((seq, Err(DriveTuningSaveError::WriteFailed)))
                            .is_err()
                        {
                            warn!("Drive tuning save result dropped — no waiter");
                        }
                    }
                }
            }

            FlashCommand::SaveAttitudeZero(payload, seq) => {
                info!("Saving attitude zero to flash...");

                match storage
                    .store_item(&mut data_buffer, &StorageKey::AttitudeZero, &payload)
                    .await
                {
                    Ok(()) => {
                        // Publish only once flash holds the record and the caller is
                        // still waiting, so a failed or timed-out save leaves the
                        // previous applied rotation and summary in force. The reply
                        // below is the save confirmation.
                        if ATTITUDE_ZERO_SAVE_ACTIVE.load(Ordering::Relaxed) == seq {
                            calibration::set_attitude_zero(Some(&payload.0)).await;
                            publish_attitude_zero_summary(Some(&payload.0)).await;
                            info!("Attitude zero saved successfully");
                        } else {
                            info!("Attitude zero saved to flash but the caller is gone; applied rotation unchanged");
                        }
                        if ATTITUDE_ZERO_SAVE_REPLY.try_send((seq, Ok(()))).is_err() {
                            warn!("Attitude zero save result dropped — no waiter");
                        }
                    }
                    Err(e) => {
                        error!("Failed to save attitude zero: {}", defmt::Debug2Format(&e));
                        // Do not publish: the previous Attitude Zero is still the
                        // durable one. A full reply slot drops the answer rather
                        // than wedging the task; the caller reports its bounded
                        // timeout.
                        if ATTITUDE_ZERO_SAVE_REPLY
                            .try_send((seq, Err(AttitudeZeroSaveError::WriteFailed)))
                            .is_err()
                        {
                            warn!("Attitude zero save result dropped — no waiter");
                        }
                    }
                }
            }
        }

        // Small delay to prevent tight loop
        Timer::after(Duration::from_millis(10)).await;
    }
}
