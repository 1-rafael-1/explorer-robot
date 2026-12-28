//! Host tests for the firmware-independent logger glue and the LOG drain handshake.
//!
//! The robot's global logger and Link Task cannot run on the host, so this suite models the
//! `acquire`/`write`/`release` staging lifecycle and exercises the same [`LogDrain`] interface the
//! Link Task uses: gating on the `LOG` request and the pending batch, draining one batch per
//! tick, publishing through the link seam, and confirming emission when the Link Core reports it.

use std::{fmt::Debug, vec, vec::Vec};

use log_batch::{Batch, HEADER_BYTES as BATCH_HEADER_BYTES, PAYLOAD_MAX as MAX_BATCH_BYTES, RECORD_LENGTH_BYTES};
use log_ring::{Admission, LogBatch, LogDrain, LogLink, LogRing, MAX_RECORD_BYTES, StagingBuffer};

/// Extracts a successful result, failing clearly without unwrapping or expecting.
fn must<T, E: Debug>(result: Result<T, E>, what: &str) -> T {
    match result {
        Ok(value) => value,
        Err(error) => {
            eprintln!("{what}: {error:?}");
            std::process::abort()
        }
    }
}

/// Parses a published batch through the shared layout.
fn parse_batch(payload: &[u8]) -> (u16, Vec<&[u8]>) {
    let batch = must(
        Batch::parse(payload),
        "a published batch must decode through the shared layout",
    );
    (batch.dropped, batch.records().collect())
}

/// Builds a deterministic record of `len` bytes whose first four bytes are `id`.
fn numbered_record(id: u32, len: usize) -> Vec<u8> {
    assert!(len >= 4, "numbered records carry a four-byte id");
    let mut record = vec![0x5A ^ u8::try_from(id & 0xFF).unwrap_or(0); len];
    record[..4].copy_from_slice(&id.to_le_bytes());
    record
}

/// Models the global logger's `acquire`/`write`/`release` cycle over staging and ring.
struct StagedLogger {
    /// The 512-byte staging buffer shared across one frame.
    staging: StagingBuffer,
    /// The 8 KiB drop-oldest ring that receives completed frames.
    ring: LogRing,
}

impl StagedLogger {
    /// Starts a frame: `acquire` resets staging and `Encoder::start_frame` writes into it.
    const fn acquire(&mut self) -> &mut StagingBuffer {
        self.staging.reset();
        &mut self.staging
    }

    /// Ends a frame: `Encoder::end_frame` finishes and `release` commits staging atomically.
    fn release(&mut self) -> Admission {
        self.ring.commit_staged(&self.staging)
    }
}

/// A minimal link seam that models the Link Core's `LOG` request, pending slot and emission.
struct FakeLink {
    /// Whether a Log Capture requested `LOG`.
    requested: bool,
    /// Whether the last published batch is still waiting for emission.
    pending: bool,
    /// Whether a batch emitted since the last confirmation.
    emitted: bool,
    /// Every batch published to this link, in order.
    published: Vec<Vec<u8>>,
    /// The tick timestamp of each publish.
    published_at: Vec<u64>,
}

impl FakeLink {
    /// Builds a link with the given `LOG` request state.
    const fn new(requested: bool) -> Self {
        Self {
            requested,
            pending: false,
            emitted: false,
            published: Vec::new(),
            published_at: Vec::new(),
        }
    }

    /// Models the Link Core emitting the pending batch.
    fn emit(&mut self) {
        assert!(self.pending, "only a pending batch can emit");
        self.pending = false;
        self.emitted = true;
    }
}

impl LogLink for FakeLink {
    fn log_requested(&self) -> bool {
        self.requested
    }

    fn log_pending(&self) -> bool {
        self.pending
    }

    fn publish_log_batch(&mut self, batch: LogBatch<'_>, now_ms: u64) {
        let mut encoded = [0u8; MAX_BATCH_BYTES];
        let len = must(batch.encode_payload(&mut encoded), "a drained batch encodes");
        self.pending = true;
        self.published.push(encoded[..len].to_vec());
        self.published_at.push(now_ms);
    }

    fn take_log_emitted(&mut self) -> bool {
        let emitted = self.emitted;
        self.emitted = false;
        emitted
    }
}

/// Fragmented frame writes commit one complete record; an oversize frame is dropped whole and
/// reported with the next valid record.
#[test]
fn logger_acquire_write_release_commits_whole_frames_and_counts_oversize() {
    let mut logger = StagedLogger {
        staging: StagingBuffer::new(),
        ring: LogRing::new(),
    };

    let header = *b"FRM";

    // acquire -> fragmented write -> release: one complete frame is committed.
    let staging = logger.acquire();
    staging.write(&header);
    staging.write(&[0x11, 0x22, 0x33]);
    let admission = logger.release();
    assert_eq!(admission, Admission::Stored);
    assert_eq!(logger.ring.record_count(), 1);

    // A frame split across fragments that crosses 512 bytes is rejected whole and counted.
    let staging = logger.acquire();
    staging.write(&vec![0xAA; MAX_RECORD_BYTES]);
    staging.write(&[0xBB]);
    assert!(staging.is_overflowed(), "staging must mark the frame overflowed");
    assert_eq!(staging.len(), 0, "an overflowed frame exposes no partial bytes");
    let admission = logger.release();
    assert_eq!(admission, Admission::Oversize);
    assert_eq!(logger.ring.pending_dropped(), 1);
    assert_eq!(logger.ring.record_count(), 1, "no partial frame may enter the ring");

    // The next valid frame commits normally; the batch carries the drop and only complete frames.
    let staging = logger.acquire();
    staging.write(b"next");
    assert_eq!(logger.release(), Admission::Stored);

    let mut out = [0u8; MAX_BATCH_BYTES];
    let Some(len) = logger.ring.drain_batch(&mut out) else {
        return;
    };
    let (dropped, records) = parse_batch(&out[..len]);
    assert_eq!(dropped, 1, "the oversize frame is counted in the emitted batch");
    assert_eq!(records, [b"FRM\x11\x22\x33".as_slice(), b"next".as_slice()]);
    logger.ring.confirm_emitted();
    assert!(
        logger.ring.drain_batch(&mut out).is_none(),
        "all records and drops drained"
    );
}

/// The drain loop waits for the request and the pending guard, emits one batch per tick, and
/// reports an oversize-only tick as a marker-only batch.
#[test]
fn log_drain_waits_for_request_and_pending_batch_then_reports_drops() {
    let mut ring = LogRing::new();
    let mut link = FakeLink::new(false);

    // Records accumulate while no Log Capture requests LOG.
    for id in 0..3 {
        assert_eq!(ring.push_record(&numbered_record(id, 32)), Admission::Stored);
    }
    LogDrain::sample(&mut ring, &mut link, 0);
    assert_eq!(ring.record_count(), 3, "unrequested LOG must not drain the ring");
    assert_eq!(link.published.len(), 0);

    // The request arrives; one tick drains one batch and marks the slot pending.
    link.requested = true;
    LogDrain::sample(&mut ring, &mut link, 100);
    assert_eq!(ring.record_count(), 0);
    assert!(link.pending);
    assert_eq!(link.published_at, [100]);
    let (dropped, records) = parse_batch(&link.published[0]);
    assert_eq!(dropped, 0);
    assert_eq!(records.len(), 3, "every buffered record is drained whole");
    assert_eq!(
        link.published[0].len(),
        BATCH_HEADER_BYTES + 3 * (RECORD_LENGTH_BYTES + 32),
        "at most one batch per tick"
    );

    // While the batch is pending (for example throttled), the ring accumulates instead.
    for id in 3..5 {
        assert_eq!(ring.push_record(&numbered_record(id, 32)), Admission::Stored);
    }
    LogDrain::sample(&mut ring, &mut link, 200);
    assert_eq!(ring.record_count(), 2, "pending blocks the next drain");
    assert_eq!(link.published.len(), 1);

    // The previous batch emits; only the Link Core's emission notice confirms it.
    link.emit();
    LogDrain::confirm_emitted(&mut ring, &mut link);
    assert!(!link.emitted, "the emission notice is consumed once");
    LogDrain::confirm_emitted(&mut ring, &mut link);
    assert!(!link.emitted, "confirmation is one-shot");
    LogDrain::sample(&mut ring, &mut link, 300);
    assert_eq!(link.published.len(), 2);
    let (dropped, records) = parse_batch(&link.published[1]);
    assert_eq!(dropped, 0);
    assert_eq!(records.len(), 2);
    link.emit();
    LogDrain::confirm_emitted(&mut ring, &mut link);
    assert!(!link.emitted);

    // Only drops remain: the next emitted batch is a marker-only header.
    assert_eq!(ring.push_record(&vec![0xEE; MAX_RECORD_BYTES + 1]), Admission::Oversize);
    assert_eq!(ring.record_count(), 0);
    assert_eq!(ring.pending_dropped(), 1);
    LogDrain::sample(&mut ring, &mut link, 400);
    assert_eq!(link.published.len(), 3);
    assert_eq!(
        link.published[2].len(),
        BATCH_HEADER_BYTES,
        "marker-only batch has no records"
    );
    let (dropped, records) = parse_batch(&link.published[2]);
    assert_eq!(dropped, 1);
    assert_eq!(records.len(), 0);
    link.emit();
    LogDrain::confirm_emitted(&mut ring, &mut link);
    assert!(!link.emitted);

    // Empty ring with no pending drops produces no batch.
    LogDrain::sample(&mut ring, &mut link, 500);
    assert_eq!(link.published.len(), 3);
}

/// An unconfirmed drop count stays in flight and rolls forward when the Link Core is replaced
/// before it emits the drained batch.
#[test]
fn log_drain_rolls_unconfirmed_drops_forward_when_the_link_core_is_replaced() {
    let mut ring = LogRing::new();
    let mut first = FakeLink::new(true);

    assert_eq!(ring.push_record(&vec![0xEE; MAX_RECORD_BYTES + 1]), Admission::Oversize);
    LogDrain::sample(&mut ring, &mut first, 0);
    assert_eq!(first.published.len(), 1);
    assert_eq!(ring.pending_dropped(), 0);
    assert_eq!(ring.unemitted_dropped(), 1, "the drained drop is still in flight");

    // The old core never emits; a replacement core arrives with new drops pending.
    for _ in 0..2 {
        assert_eq!(ring.push_record(&vec![0xDD; MAX_RECORD_BYTES + 1]), Admission::Oversize);
    }
    let mut replacement = FakeLink::new(true);
    LogDrain::sample(&mut ring, &mut replacement, 100);
    assert_eq!(
        replacement.published.len(),
        1,
        "the replacement core drains without waiting for the old emission"
    );
    let (dropped, records) = parse_batch(&replacement.published[0]);
    assert_eq!(dropped, 3, "the in-flight drop count rolls forward with the new drops");
    assert_eq!(records.len(), 0);
    assert_eq!(ring.unemitted_dropped(), 3);

    replacement.emit();
    LogDrain::confirm_emitted(&mut ring, &mut replacement);
    assert!(!replacement.emitted);
    assert_eq!(ring.unemitted_dropped(), 0);
    LogDrain::sample(&mut ring, &mut replacement, 200);
    assert_eq!(replacement.published.len(), 1, "an empty ring publishes nothing");
}
