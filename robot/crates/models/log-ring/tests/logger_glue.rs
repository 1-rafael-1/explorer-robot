//! Host tests for the firmware-independent logger glue and Link Task drain rules.
//!
//! The robot's global logger and Link Task cannot run on the host, so this suite models the
//! `acquire`/`write`/`release` staging lifecycle and the pending-gate drain loop over the public
//! `log-ring` API: complete frames commit atomically, oversize frames are dropped whole and
//! counted, and a batch is drained only once the previous one has been emitted.

use std::{vec, vec::Vec};

use log_ring::{
    Admission, BATCH_HEADER_BYTES, LogRing, MAX_BATCH_BYTES, MAX_RECORD_BYTES, RECORD_LENGTH_BYTES, StagingBuffer,
};

/// Parses a batch strictly: header, then length-prefixed complete records with no trailing bytes.
fn parse_batch(payload: &[u8]) -> (u16, Vec<&[u8]>) {
    assert!(
        payload.len() >= BATCH_HEADER_BYTES,
        "a batch must include the dropped header"
    );
    assert!(payload.len() <= MAX_BATCH_BYTES, "a batch must not exceed 1024 bytes");
    let dropped = u16::from_le_bytes([payload[0], payload[1]]);
    let mut records = Vec::new();
    let mut offset = BATCH_HEADER_BYTES;
    while offset < payload.len() {
        assert!(
            offset + RECORD_LENGTH_BYTES <= payload.len(),
            "a record length prefix must be complete"
        );
        let len = usize::from(u16::from_le_bytes([payload[offset], payload[offset + 1]]));
        offset += RECORD_LENGTH_BYTES;
        assert!(len > 0, "a zero-length record must not be emitted");
        assert!(offset + len <= payload.len(), "a record must be complete");
        records.push(&payload[offset..offset + len]);
        offset += len;
    }
    (dropped, records)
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

/// Models the Link Task loop: no drain while `LOG` is unrequested or the previous batch is
/// pending, one whole-records batch per tick after emission, and a marker-only drop report.
#[test]
fn link_task_drain_waits_for_request_and_pending_batch_then_reports_drops() {
    let mut ring = LogRing::new();
    let mut out = [0u8; MAX_BATCH_BYTES];
    let mut requested = false;
    let mut pending = false;

    // Records accumulate while no Log Capture requests LOG.
    for id in 0..3 {
        assert_eq!(ring.push_record(&numbered_record(id, 32)), Admission::Stored);
    }
    if requested && !pending {
        assert!(ring.drain_batch(&mut out).is_none());
    }
    assert_eq!(ring.record_count(), 3, "unrequested LOG must not drain the ring");

    // The request arrives; one tick drains one batch and marks the slot pending.
    requested = true;
    if requested && !pending {
        let Some(len) = ring.drain_batch(&mut out) else {
            return;
        };
        assert_eq!(
            len,
            BATCH_HEADER_BYTES + 3 * (RECORD_LENGTH_BYTES + 32),
            "at most one batch per tick"
        );
        pending = true;
        let (dropped, records) = parse_batch(&out[..len]);
        assert_eq!(dropped, 0);
        assert_eq!(records.len(), 3, "every buffered record is drained whole");
    }
    assert_eq!(ring.record_count(), 0);

    // While the batch is pending (for example throttled), the ring accumulates instead.
    for id in 3..5 {
        assert_eq!(ring.push_record(&numbered_record(id, 32)), Admission::Stored);
    }
    if requested && !pending {
        assert!(
            ring.drain_batch(&mut out).is_none(),
            "a pending batch must block the next drain"
        );
    }
    assert_eq!(ring.record_count(), 2, "the ring accumulates while pending");

    // The previous batch emits; the next tick drains at most one batch again.
    pending = false;
    ring.confirm_emitted();
    if requested && !pending {
        let Some(len) = ring.drain_batch(&mut out) else {
            return;
        };
        let (dropped, records) = parse_batch(&out[..len]);
        assert_eq!(dropped, 0);
        assert_eq!(records.len(), 2);
    }

    // Only drops remain: the next emitted batch is a marker-only header.
    assert_eq!(ring.push_record(&vec![0xEE; MAX_RECORD_BYTES + 1]), Admission::Oversize);
    assert_eq!(ring.record_count(), 0);
    assert_eq!(ring.pending_dropped(), 1);
    let Some(len) = ring.drain_batch(&mut out) else {
        return;
    };
    assert_eq!(len, BATCH_HEADER_BYTES, "marker-only batch has no records");
    let (dropped, records) = parse_batch(&out[..len]);
    assert_eq!(dropped, 1);
    assert_eq!(records.len(), 0);
    ring.confirm_emitted();

    // Empty ring with no pending drops produces no batch.
    assert!(ring.drain_batch(&mut out).is_none());
}
