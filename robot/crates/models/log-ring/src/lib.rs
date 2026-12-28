//! Pure Firmware Log buffering for the Log Stream (ADR-0070).
//!
//! [`LogRing`] owns the robot-side Firmware Log buffering rules: a fixed 8 KiB drop-oldest ring
//! of complete encoded frames, a saturating dropped-record count and packing into a Log Stream
//! batch of at most 1024 bytes. The batch byte layout lives in the dependency-free [`log_batch`]
//! crate; this crate keeps the buffering policy and delegates header and record framing to it.
//! [`StagingBuffer`] owns the 512-byte staging acceptance for one frame across a defmt logger's
//! `acquire`/`write`/`release` cycle.
//!
//! The crate is `#![no_std]` and depends on neither `defmt` nor the firmware or a HAL. The
//! logger glue, the critical section and the Link Task supply those; the `std` feature exists only
//! for the host test harness.

#![no_std]
#![warn(missing_docs)]

mod drain;

pub use drain::{LogDrain, LogLink, LogRingSource};
/// The validated shared batch layout handed from the ring drain to the link seam.
pub use log_batch::Batch as LogBatch;

/// Maximum bytes in one complete encoded Firmware Log record.
pub const MAX_RECORD_BYTES: usize = 512;

/// Fixed ring capacity in bytes, including each stored record's two-byte length prefix.
pub const RING_BYTES: usize = 8 * 1024;

/// The fixed buffer that receives one drained Log Stream batch.
pub type BatchBuffer = [u8; log_batch::PAYLOAD_MAX];

/// The outcome of offering one encoded record to [`LogRing`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Admission {
    /// The complete record was stored in the ring.
    Stored,
    /// The record had zero length and was ignored without changing the drop count.
    Empty,
    /// The record exceeded the staging cap or ring capacity and was rejected whole and counted.
    Oversize,
}

/// A 512-byte staging buffer for one frame across a defmt logger's `acquire`/`write`/`release`.
///
/// Writes that would exceed [`MAX_RECORD_BYTES`] mark the buffer overflowed and leave it with no
/// accepted bytes, so a caller can never commit a truncated frame.
#[derive(Debug)]
pub struct StagingBuffer {
    /// The accepted frame bytes.
    bytes: [u8; MAX_RECORD_BYTES],
    /// The number of bytes written while the frame fit.
    len: usize,
    /// Whether a write exceeded [`MAX_RECORD_BYTES`].
    overflowed: bool,
}

impl StagingBuffer {
    /// Creates an empty staging buffer.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            bytes: [0; MAX_RECORD_BYTES],
            len: 0,
            overflowed: false,
        }
    }

    /// Clears the buffer for the next frame.
    pub const fn reset(&mut self) {
        self.len = 0;
        self.overflowed = false;
    }

    /// Appends a fragment of the frame, or marks the whole frame overflowed if it does not fit.
    ///
    /// Once overflowed, the buffer accepts no further fragments and reports no accepted bytes
    /// until [`StagingBuffer::reset`] starts the next frame.
    pub fn write(&mut self, chunk: &[u8]) {
        if self.overflowed {
            return;
        }
        let Some(end) = self.len.checked_add(chunk.len()) else {
            self.overflowed = true;
            return;
        };
        if end > MAX_RECORD_BYTES {
            self.overflowed = true;
            return;
        }
        self.bytes[self.len..end].copy_from_slice(chunk);
        self.len = end;
    }

    /// Returns whether a write exceeded [`MAX_RECORD_BYTES`].
    #[must_use]
    pub const fn is_overflowed(&self) -> bool {
        self.overflowed
    }

    /// Returns whether there are no accepted bytes, including after an overflow rejection.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Returns the accepted frame length, or zero when the frame overflowed.
    #[must_use]
    pub const fn len(&self) -> usize {
        if self.overflowed { 0 } else { self.len }
    }

    /// Returns the accepted frame bytes, or an empty slice when the frame overflowed.
    #[must_use]
    pub fn bytes(&self) -> &[u8] {
        if self.overflowed { &[] } else { &self.bytes[..self.len] }
    }
}

impl Default for StagingBuffer {
    fn default() -> Self {
        Self::new()
    }
}

/// The fixed drop-oldest ring of complete Firmware Log records.
///
/// Records are stored as `len: u16` little-endian followed by the complete frame bytes, the same
/// record framing the shared [`log_batch`] layout uses inside a Log Stream batch. The ring holds
/// at most [`RING_BYTES`] bytes of framed records and drops the oldest record whenever a new
/// record needs space.
#[derive(Debug)]
pub struct LogRing {
    /// The circular byte storage.
    bytes: [u8; RING_BYTES],
    /// The physical index of the oldest record's length prefix.
    head: usize,
    /// The number of framed bytes currently stored.
    used: usize,
    /// The number of complete records currently stored.
    records: usize,
    /// Drops not yet included in any drained batch.
    dropped: u16,
    /// Drops included in the last drained batch and not yet confirmed emitted.
    unemitted_dropped: u16,
}

impl LogRing {
    /// Creates an empty ring with no pending drops.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            bytes: [0; RING_BYTES],
            head: 0,
            used: 0,
            records: 0,
            dropped: 0,
            unemitted_dropped: 0,
        }
    }

    /// Offers one complete encoded record to the ring.
    ///
    /// A zero-length record is ignored without changing the drop count. A record longer than
    /// [`MAX_RECORD_BYTES`] is rejected whole and counted. A valid record is stored whole,
    /// evicting the oldest records first when the ring is full.
    pub fn push_record(&mut self, record: &[u8]) -> Admission {
        if record.is_empty() {
            return Admission::Empty;
        }
        if record.len() > MAX_RECORD_BYTES {
            self.count_drop();
            return Admission::Oversize;
        }
        if log_batch::encode_length(record.len()).is_err() {
            self.count_drop();
            return Admission::Oversize;
        }
        let framed = log_batch::frame_len(record.len());
        if framed > RING_BYTES {
            self.count_drop();
            return Admission::Oversize;
        }
        while self.used + framed > RING_BYTES {
            self.evict_oldest();
        }
        let tail = self.used;
        let mut written = 0;
        if log_batch::write_record(record, |chunk| {
            self.write_at(tail + written, chunk);
            written += chunk.len();
        })
        .is_err()
        {
            self.count_drop();
            return Admission::Oversize;
        }
        self.used += framed;
        self.records += 1;
        Admission::Stored
    }

    /// Commits a completed staging buffer to the ring.
    ///
    /// An overflowed staging buffer is dropped whole and counted. Otherwise the staged bytes are
    /// offered to [`LogRing::push_record`].
    pub fn commit_staged(&mut self, staging: &StagingBuffer) -> Admission {
        if staging.is_overflowed() {
            self.count_drop();
            return Admission::Oversize;
        }
        self.push_record(staging.bytes())
    }

    /// Drains at most one batch payload into `out`.
    ///
    /// The payload starts with the little-endian pending dropped count, followed by zero or more
    /// `len: u16` little-endian length-prefixed complete records, using the shared [`log_batch`]
    /// layout. When the ring has no records but drops are pending, it returns a marker-only
    /// batch. When there is neither a record nor a pending drop, it returns [`None`].
    ///
    /// The batch's drop count remains in flight until [`LogRing::confirm_emitted`] is called. If
    /// the Link Core is replaced before emission, the next drain carries the unconfirmed count
    /// forward instead of silently losing it.
    pub fn drain_batch(&mut self, out: &mut BatchBuffer) -> Option<usize> {
        let batch = self.drain(out)?;
        Some(batch.encoded_len())
    }

    /// Drains at most one validated batch into `out` for the link seam.
    ///
    /// [`LogRing::drain_batch`] returns its encoded length for the ring's own callers; the drain
    /// handshake uses this typed form so publishing is infallible. The one-batch policy, drop
    /// accounting and in-flight confirmation are shared with [`LogRing::drain_batch`].
    pub fn drain<'a>(&mut self, out: &'a mut BatchBuffer) -> Option<log_batch::Batch<'a>> {
        if self.records == 0 && self.dropped == 0 && self.unemitted_dropped == 0 {
            return None;
        }

        let dropped = self.take_dropped();
        let mut builder = log_batch::BatchBuilder::new(out, dropped).ok()?;
        while self.records > 0 {
            let length = self.length_at(0);
            let framed = log_batch::frame_len(length);
            let Ok(pushed) = builder.push_frame_with(length, |payload| {
                self.copy_from_ring(log_batch::RECORD_LENGTH_BYTES, payload);
            }) else {
                break;
            };
            if !pushed {
                break;
            }
            self.advance_head(framed);
        }
        Some(builder.finish())
    }

    /// Marks the last drained batch as emitted, releasing its in-flight drop count.
    ///
    /// The Link Task calls this when the Link Core reports the `LOG` batch emitted. Drops that
    /// occurred after the drain stay pending for the next batch.
    pub const fn confirm_emitted(&mut self) {
        self.unemitted_dropped = 0;
    }

    /// Takes the drop count for a new batch, folding any unconfirmed in-flight count back in.
    const fn take_dropped(&mut self) -> u16 {
        let total = self.dropped.saturating_add(self.unemitted_dropped);
        self.dropped = 0;
        self.unemitted_dropped = total;
        total
    }

    /// Returns the number of framed bytes currently buffered.
    #[must_use]
    pub const fn buffered_bytes(&self) -> usize {
        self.used
    }

    /// Returns the number of complete records currently buffered.
    #[must_use]
    pub const fn record_count(&self) -> usize {
        self.records
    }

    /// Returns whether there are no buffered records.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.records == 0
    }

    /// Returns the pending saturating dropped-record count.
    #[must_use]
    pub const fn pending_dropped(&self) -> u16 {
        self.dropped
    }

    /// Returns the drop count carried by the last drained but unconfirmed batch.
    #[must_use]
    pub const fn unemitted_dropped(&self) -> u16 {
        self.unemitted_dropped
    }

    /// Maps a logical byte offset from the head to a physical index in `bytes`.
    const fn physical(&self, offset: usize) -> usize {
        let index = self.head + offset;
        if index >= RING_BYTES { index - RING_BYTES } else { index }
    }

    /// Increments the dropped-record count with saturation.
    const fn count_drop(&mut self) {
        self.dropped = self.dropped.saturating_add(1);
    }

    /// Reads the little-endian record length at a logical offset from the head.
    fn length_at(&self, offset: usize) -> usize {
        let mut prefix = [0u8; log_batch::RECORD_LENGTH_BYTES];
        self.copy_from_ring(offset, &mut prefix);
        log_batch::decode_length(prefix)
    }

    /// Copies `dst.len()` bytes from a logical offset from the head, wrapping at the ring end.
    fn copy_from_ring(&self, offset: usize, dst: &mut [u8]) {
        let mut source = self.physical(offset);
        let mut copied = 0;
        while copied < dst.len() {
            let count = (RING_BYTES - source).min(dst.len() - copied);
            dst[copied..copied + count].copy_from_slice(&self.bytes[source..source + count]);
            copied += count;
            source = 0;
        }
    }

    /// Writes `chunk` at a logical offset from the head, wrapping at the end of the ring.
    fn write_at(&mut self, offset: usize, chunk: &[u8]) {
        let mut destination = self.physical(offset);
        let mut copied = 0;
        while copied < chunk.len() {
            let count = (RING_BYTES - destination).min(chunk.len() - copied);
            self.bytes[destination..destination + count].copy_from_slice(&chunk[copied..copied + count]);
            copied += count;
            destination = 0;
        }
    }

    /// Advances the head past the framed record of `framed` bytes.
    const fn advance_head(&mut self, framed: usize) {
        self.head = self.physical(framed);
        self.used -= framed;
        self.records -= 1;
    }

    /// Evicts the oldest complete record and counts it as dropped.
    fn evict_oldest(&mut self) {
        let framed = log_batch::frame_len(self.length_at(0));
        self.advance_head(framed);
        self.count_drop();
    }
}

impl Default for LogRing {
    fn default() -> Self {
        Self::new()
    }
}
