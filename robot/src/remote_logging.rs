//! Link-backed `defmt` global logger (ADR-0070).
//!
//! With the `remote_logging` feature enabled this module replaces `defmt-rtt` as the one global
//! logger. Each `info!`/`warn!`/`error!` record is encoded with [`defmt::Encoder`] into the
//! 512-byte [`StagingBuffer`] across `acquire`/`write`/`release`, then committed as one complete
//! frame to the static 8 KiB [`LogRing`]. A frame that does not fit staging is dropped whole and
//! counted by the ring; frames are never truncated. The producer path runs in a critical section
//! and never awaits or blocks.
//!
//! The 10 Hz Link Task drains at most one 1024-byte batch per tick through [`drain_batch`]. There
//! is no RTT tee: a `remote_logging` build has no RTT log sink.

use core::{
    cell::UnsafeCell,
    sync::atomic::{AtomicBool, Ordering},
};

use critical_section::RestoreState;
use defmt::{Encoder, Logger};
use log_ring::{LogRing, MAX_BATCH_BYTES, StagingBuffer};

/// The `defmt` global logger for Link-backed Firmware Logs.
#[defmt::global_logger]
struct RemoteLogger;

/// Shared state for the Link-backed global logger and the Link Task drain.
struct LoggerState {
    /// Whether the logger is currently acquired in a critical section.
    taken: AtomicBool,
    /// Critical-section restore token saved by `acquire` and consumed by `release`.
    cs_restore: UnsafeCell<RestoreState>,
    /// The one defmt encoder shared across log call sites.
    encoder: UnsafeCell<Encoder>,
    /// The 512-byte staging buffer for one complete encoded frame.
    staging: UnsafeCell<StagingBuffer>,
    /// The 8 KiB drop-oldest ring of complete framed records.
    ring: UnsafeCell<LogRing>,
}

impl LoggerState {
    /// Creates the logger state with an empty staging buffer and ring.
    const fn new() -> Self {
        Self {
            taken: AtomicBool::new(false),
            cs_restore: UnsafeCell::new(RestoreState::invalid()),
            encoder: UnsafeCell::new(Encoder::new()),
            staging: UnsafeCell::new(StagingBuffer::new()),
            ring: UnsafeCell::new(LogRing::new()),
        }
    }

    /// Acquires the critical section and begins one staged defmt frame.
    #[allow(clippy::panic)] // Mirrors `defmt-rtt`: a re-entered acquire is a protocol bug.
    fn acquire(&self) {
        // SAFETY: the returned restore token is stored for the matching `release`.
        let restore = unsafe { critical_section::acquire() };

        // Critical sections nest, but the defmt protocol requires one acquire per frame.
        assert!(
            !self.taken.load(Ordering::Relaxed),
            "remote defmt logger taken reentrantly"
        );
        self.taken.store(true, Ordering::Relaxed);

        // SAFETY: the critical section is held and `taken` grants exclusive access to the cells.
        unsafe {
            self.cs_restore.get().write(restore);
            let staging = &mut *self.staging.get();
            staging.reset();
            let encoder = &mut *self.encoder.get();
            encoder.start_frame(|bytes| staging.write(bytes));
        }
    }

    /// Encodes one unencoded defmt fragment into the staged frame.
    ///
    /// # Safety
    ///
    /// Must only be called between [`Self::acquire`] and [`Self::release`].
    unsafe fn write(&self, bytes: &[u8]) {
        // SAFETY: `acquire` holds the critical section and grants exclusive access to the cells.
        unsafe {
            let staging = &mut *self.staging.get();
            let encoder = &mut *self.encoder.get();
            encoder.write(bytes, |encoded| staging.write(encoded));
        }
    }

    /// Commits the staged frame to the ring and releases the critical section.
    ///
    /// # Safety
    ///
    /// Must only be called after the matching [`Self::acquire`].
    #[allow(clippy::panic)] // Mirrors `defmt-rtt`: an unbalanced release is a protocol bug.
    unsafe fn release(&self) {
        assert!(
            self.taken.load(Ordering::Relaxed),
            "remote defmt logger release out of context"
        );

        // SAFETY: `acquire` holds the critical section and grants exclusive access to the cells.
        unsafe {
            let staging = &mut *self.staging.get();
            let encoder = &mut *self.encoder.get();
            encoder.end_frame(|bytes| staging.write(bytes));
            let ring = &mut *self.ring.get();
            let _ = ring.commit_staged(staging);
            let restore = self.cs_restore.get().read();
            self.taken.store(false, Ordering::Relaxed);
            // SAFETY: paired with exactly one `acquire` above.
            critical_section::release(restore);
        }
    }
}

/// The static logger state.
static LOGGER: LoggerState = LoggerState::new();

// SAFETY: every access to the cells is serialized by the critical section and the `taken` flag;
// no reference into the state escapes a critical section.
unsafe impl Sync for LoggerState {}

// SAFETY: the implementation follows the defmt acquire/write/release protocol exactly.
unsafe impl Logger for RemoteLogger {
    fn acquire() {
        LOGGER.acquire();
    }

    unsafe fn write(bytes: &[u8]) {
        // SAFETY: defmt guarantees this call is within acquire/release.
        unsafe {
            LOGGER.write(bytes);
        }
    }

    unsafe fn flush() {
        // The ring has no external consumer to wait for; the Link Task drains on its own tick.
    }

    unsafe fn release() {
        // SAFETY: defmt guarantees this call closes the matching acquire.
        unsafe {
            LOGGER.release();
        }
    }
}

/// Drains at most one 1024-byte batch from the log ring.
///
/// Runs in a critical section so it cannot race the producer path on either core. Returns `None`
/// when the ring has neither a record nor a pending drop.
pub fn drain_batch(out: &mut [u8; MAX_BATCH_BYTES]) -> Option<usize> {
    critical_section::with(|_cs| {
        // SAFETY: the closure runs in a critical section, so the producer cannot access the ring.
        let ring = unsafe { &mut *LOGGER.ring.get() };
        ring.drain_batch(out)
    })
}

/// Marks the last drained batch as emitted by the Link Core.
///
/// Called from the Link Task after the emitted `LOG` frame leaves the core; the next drain then
/// carries only new drops. Without this confirmation the next drain keeps the in-flight count.
pub fn confirm_emitted() {
    critical_section::with(|_cs| {
        // SAFETY: the closure runs in a critical section, so the producer cannot access the ring.
        let ring = unsafe { &mut *LOGGER.ring.get() };
        ring.confirm_emitted();
    });
}
