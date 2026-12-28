//! Host-side integration tests for the `log-ring` crate.
//!
//! These exercise the 512-byte staging cap, the 8 KiB drop-oldest ring, saturation counts, batch
//! packing and the low-rate-versus-stall saturation scenario. The `std` feature exists only to
//! enable this harness; the crate itself is always `no_std`.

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
    let mut record = vec![0xA5 ^ u8::try_from(id & 0xFF).unwrap_or(0); len];
    record[..4].copy_from_slice(&id.to_le_bytes());
    record
}

/// Asserts that `record` is the complete numbered record for `id`.
fn assert_numbered_record(record: &[u8], id: u32, len: usize) {
    assert_eq!(record.len(), len, "record {id} must keep its full length");
    let mut expected = vec![0xA5 ^ u8::try_from(id & 0xFF).unwrap_or(0); len];
    expected[..4].copy_from_slice(&id.to_le_bytes());
    assert_eq!(record, expected.as_slice(), "record {id} must be complete and intact");
}

/// A record over 512 bytes is rejected whole and counted; 512 bytes is accepted whole.
#[test]
fn staging_cap_accepts_512_and_rejects_513_whole() {
    let mut ring = LogRing::new();

    let max = vec![0x5A; MAX_RECORD_BYTES];
    assert_eq!(ring.push_record(&max), Admission::Stored);
    assert_eq!(ring.pending_dropped(), 0);
    assert_eq!(ring.record_count(), 1);
    assert_eq!(ring.buffered_bytes(), RECORD_LENGTH_BYTES + MAX_RECORD_BYTES);

    let oversize = vec![0xA5; MAX_RECORD_BYTES + 1];
    assert_eq!(ring.push_record(&oversize), Admission::Oversize);
    assert_eq!(ring.pending_dropped(), 1);
    assert_eq!(ring.record_count(), 1, "an oversize record must not be stored");
    assert_eq!(
        ring.buffered_bytes(),
        RECORD_LENGTH_BYTES + MAX_RECORD_BYTES,
        "an oversize record must not add a partial frame"
    );
}

/// A staging frame that grows past 512 bytes is rejected whole and counted, never truncated.
#[test]
fn staging_buffer_overflow_rejects_the_whole_frame() {
    let mut staging = StagingBuffer::new();
    assert!(staging.is_empty());
    staging.write(&[1; 300]);
    staging.write(&[2; 212]);
    assert!(!staging.is_overflowed());
    assert_eq!(staging.len(), MAX_RECORD_BYTES);

    let mut ring = LogRing::new();
    assert_eq!(ring.commit_staged(&staging), Admission::Stored);
    assert_eq!(ring.record_count(), 1);
    assert_eq!(ring.pending_dropped(), 0);

    staging.reset();
    staging.write(&[3; 300]);
    staging.write(&[4; 213]);
    assert!(staging.is_overflowed());
    assert_eq!(staging.len(), 0, "an overflowed frame exposes no partial length");
    assert!(
        staging.bytes().is_empty(),
        "an overflowed frame exposes no partial bytes"
    );
    assert!(staging.is_empty());
    staging.write(&[5; 1]);
    assert!(staging.is_overflowed(), "a later write must not clear the overflow");

    assert_eq!(ring.commit_staged(&staging), Admission::Oversize);
    assert_eq!(ring.pending_dropped(), 1);
    assert_eq!(ring.record_count(), 1, "the overflowed frame must not enter the ring");

    let mut out = [0u8; MAX_BATCH_BYTES];
    let drained = ring.drain_batch(&mut out);
    assert!(drained.is_some(), "the stored record must form a batch");
    let Some(len) = drained else { return };
    let (dropped, records) = parse_batch(&out[..len]);
    assert_eq!(dropped, 1, "the batch must carry the overflow drop");
    assert_eq!(records.len(), 1);
    let mut expected = vec![1; 300];
    expected.extend_from_slice(&[2; 212]);
    assert_eq!(records[0], expected.as_slice());
    assert_eq!(ring.record_count(), 0);
    assert_eq!(ring.pending_dropped(), 0);
}

/// A full ring drops the oldest records and keeps the newest in order.
#[test]
fn drop_oldest_keeps_the_newest_records_in_order() {
    let mut ring = LogRing::new();
    for fill in 0u8..16 {
        assert_eq!(ring.push_record(&vec![fill; 510]), Admission::Stored);
    }
    assert_eq!(ring.record_count(), 16, "16 framed records fill the 8 KiB ring exactly");
    assert_eq!(ring.buffered_bytes(), 8192);
    assert_eq!(ring.pending_dropped(), 0);

    assert_eq!(ring.push_record(&vec![16; 510]), Admission::Stored);
    assert_eq!(ring.pending_dropped(), 1, "the oldest record must be dropped");
    assert_eq!(ring.record_count(), 16);
    assert_eq!(ring.buffered_bytes(), 8192);

    assert_eq!(ring.push_record(&vec![17; 510]), Admission::Stored);
    assert_eq!(ring.pending_dropped(), 2);
    assert_eq!(ring.record_count(), 16);

    let mut out = [0u8; MAX_BATCH_BYTES];
    for expected in 2u8..18 {
        let drained = ring.drain_batch(&mut out);
        assert!(drained.is_some(), "record {expected} must be drained");
        let Some(len) = drained else { return };
        let (dropped, records) = parse_batch(&out[..len]);
        assert_eq!(dropped, if expected == 2 { 2 } else { 0 });
        assert_eq!(records.len(), 1, "one full record fills a batch");
        assert_eq!(records[0], vec![expected; 510].as_slice());
        ring.confirm_emitted();
    }
    assert_eq!(ring.record_count(), 0);
    assert_eq!(ring.pending_dropped(), 0);
    assert!(
        ring.drain_batch(&mut out).is_none(),
        "an empty ring without drops has no batch"
    );
}

/// A record too large for the freed space evicts several oldest records, keeping each whole.
#[test]
fn overflow_evicts_multiple_oldest_records_whole() {
    let mut ring = LogRing::new();
    for fill in 0u8..16 {
        assert_eq!(ring.push_record(&vec![fill; 510]), Admission::Stored);
    }

    let big = vec![0xEE; MAX_RECORD_BYTES];
    assert_eq!(ring.push_record(&big), Admission::Stored);
    assert_eq!(ring.pending_dropped(), 2, "a 514-byte frame needs two 512-byte slots");
    assert_eq!(ring.record_count(), 15);
    assert_eq!(ring.buffered_bytes(), 14 * 512 + 514);

    let mut out = [0u8; MAX_BATCH_BYTES];
    for expected in 2u8..16 {
        let drained = ring.drain_batch(&mut out);
        assert!(drained.is_some(), "record {expected} must be drained");
        let Some(len) = drained else { return };
        let (dropped, records) = parse_batch(&out[..len]);
        assert_eq!(dropped, if expected == 2 { 2 } else { 0 });
        assert_eq!(records.len(), 1);
        assert_eq!(records[0], vec![expected; 510].as_slice());
        ring.confirm_emitted();
    }

    let drained = ring.drain_batch(&mut out);
    assert!(drained.is_some(), "the big record must be drained last");
    let Some(len) = drained else { return };
    let (dropped, records) = parse_batch(&out[..len]);
    assert_eq!(dropped, 0);
    assert_eq!(records.len(), 1);
    assert_eq!(records[0], big.as_slice(), "the big record must be complete");
    ring.confirm_emitted();
    assert!(ring.drain_batch(&mut out).is_none());
}

/// A record that crosses the physical end of the ring stays complete across the wrap.
#[test]
fn a_record_that_wraps_at_the_ring_end_stays_complete() {
    let mut ring = LogRing::new();
    for fill in 0x10u8..0x20 {
        assert_eq!(ring.push_record(&vec![fill; 510]), Admission::Stored);
    }
    for fill in 0x80u8..0x8F {
        assert_eq!(ring.push_record(&vec![fill; 510]), Admission::Stored);
        assert_eq!(ring.record_count(), 16);
    }

    let wrapping = vec![0xFE; 512];
    assert_eq!(ring.push_record(&wrapping), Admission::Stored);
    assert_eq!(ring.pending_dropped(), 17);
    assert_eq!(ring.record_count(), 15);

    let mut out = [0u8; MAX_BATCH_BYTES];
    for fill in 0x81u8..0x8F {
        let drained = ring.drain_batch(&mut out);
        assert!(drained.is_some(), "record {fill:#x} must be drained");
        let Some(len) = drained else { return };
        let (dropped, records) = parse_batch(&out[..len]);
        assert_eq!(dropped, if fill == 0x81 { 17 } else { 0 });
        assert_eq!(records.len(), 1);
        assert_eq!(records[0], vec![fill; 510].as_slice());
        ring.confirm_emitted();
    }

    let drained = ring.drain_batch(&mut out);
    assert!(drained.is_some(), "the wrapped record must be drained");
    let Some(len) = drained else { return };
    let (dropped, records) = parse_batch(&out[..len]);
    assert_eq!(dropped, 0);
    assert_eq!(records.len(), 1);
    assert_eq!(records[0], wrapping.as_slice(), "the wrapped record must be intact");
    ring.confirm_emitted();
    assert!(ring.drain_batch(&mut out).is_none());
}

/// A zero-length record is ignored and an empty ring without drops emits no batch.
#[test]
fn zero_length_record_is_ignored_and_empty_ring_has_no_batch() {
    let mut ring = LogRing::new();
    let mut out = [0u8; MAX_BATCH_BYTES];

    assert_eq!(ring.push_record(&[]), Admission::Empty);
    assert_eq!(ring.pending_dropped(), 0);
    assert_eq!(ring.record_count(), 0);
    assert_eq!(ring.buffered_bytes(), 0);
    assert!(ring.drain_batch(&mut out).is_none());

    let mut staging = StagingBuffer::new();
    staging.reset();
    assert_eq!(ring.commit_staged(&staging), Admission::Empty);
    assert_eq!(ring.pending_dropped(), 0);
    assert!(ring.drain_batch(&mut out).is_none());
}

/// Pending drops with no records emit a marker-only batch with a little-endian count.
#[test]
fn marker_only_batch_carries_little_endian_drops_and_resets() {
    let mut ring = LogRing::new();
    let oversize = vec![0u8; MAX_RECORD_BYTES + 1];
    for _ in 0..258 {
        assert_eq!(ring.push_record(&oversize), Admission::Oversize);
    }
    assert_eq!(ring.pending_dropped(), 258);
    assert_eq!(ring.record_count(), 0);

    let mut out = [0u8; MAX_BATCH_BYTES];
    let drained = ring.drain_batch(&mut out);
    assert!(drained.is_some(), "a pending drop must emit a marker-only batch");
    let Some(len) = drained else { return };
    assert_eq!(len, BATCH_HEADER_BYTES, "a marker-only batch is just the header");
    assert_eq!(
        &out[..BATCH_HEADER_BYTES],
        &[0x02, 0x01],
        "dropped must be little-endian"
    );
    let (dropped, records) = parse_batch(&out[..len]);
    assert_eq!(dropped, 258);
    assert_eq!(records.len(), 0);
    assert_eq!(ring.pending_dropped(), 0, "the emitted batch consumes the drop count");
    ring.confirm_emitted();
    assert!(
        ring.drain_batch(&mut out).is_none(),
        "a confirmed marker must not repeat"
    );

    // If the drained marker never emits (for example the Link Core is replaced), the next drain
    // must carry its count forward instead of losing the loss count.
    for _ in 0..3 {
        assert_eq!(ring.push_record(&oversize), Admission::Oversize);
    }
    let Some(len) = ring.drain_batch(&mut out) else {
        return;
    };
    let (dropped, _) = parse_batch(&out[..len]);
    assert_eq!(dropped, 3);
    let Some(len) = ring.drain_batch(&mut out) else {
        return;
    };
    let (dropped, _) = parse_batch(&out[..len]);
    assert_eq!(dropped, 3, "an unconfirmed marker is carried into the next drain");
    ring.confirm_emitted();
    assert!(ring.drain_batch(&mut out).is_none());
}

/// Ring-overflow drops saturate at the u16 maximum and the batch header carries it.
#[test]
fn overflow_drops_saturate_at_u16_max() {
    let mut ring = LogRing::new();
    let small = [0x55u8; 1];
    let framed = RECORD_LENGTH_BYTES + small.len();
    let capacity_records = log_ring::RING_BYTES / framed;
    let pushes = capacity_records + usize::from(u16::MAX) + 10;

    for _ in 0..pushes {
        assert_eq!(ring.push_record(&small), Admission::Stored);
    }

    assert_eq!(ring.record_count(), capacity_records);
    assert_eq!(ring.buffered_bytes(), capacity_records * framed);
    assert_eq!(ring.pending_dropped(), u16::MAX, "the drop count must saturate");

    let mut out = [0u8; MAX_BATCH_BYTES];
    let drained = ring.drain_batch(&mut out);
    assert!(drained.is_some(), "buffered records must drain");
    let Some(len) = drained else { return };
    assert_eq!(
        &out[..BATCH_HEADER_BYTES],
        &[0xFF, 0xFF],
        "saturated drops must be encoded"
    );
    let (dropped, records) = parse_batch(&out[..len]);
    assert_eq!(dropped, u16::MAX);
    assert_ne!(records.len(), 0);
    assert_eq!(ring.pending_dropped(), 0);
}

/// Batch packing fills at most 1024 bytes exactly and leaves the next record for the next batch.
#[test]
fn batch_packing_fills_1024_bytes_and_leaves_overflow_for_the_next_batch() {
    let mut ring = LogRing::new();
    let first = vec![0x11; 511];
    let second = vec![0x22; 507];
    let third = vec![0x33; 1];
    assert_eq!(ring.push_record(&first), Admission::Stored);
    assert_eq!(ring.push_record(&second), Admission::Stored);
    assert_eq!(ring.push_record(&third), Admission::Stored);

    let mut out = [0u8; MAX_BATCH_BYTES];
    let drained = ring.drain_batch(&mut out);
    assert!(drained.is_some(), "two fitting records must form a batch");
    let Some(len) = drained else { return };
    assert_eq!(len, MAX_BATCH_BYTES, "the first batch must fill exactly 1024 bytes");
    assert_eq!(&out[2..4], &[0xFF, 0x01], "record length must be little-endian u16");
    assert_eq!(&out[4..6], &[0x11, 0x11]);
    let (dropped, records) = parse_batch(&out[..len]);
    assert_eq!(dropped, 0);
    assert_eq!(records, vec![first.as_slice(), second.as_slice()]);

    let drained = ring.drain_batch(&mut out);
    assert!(drained.is_some(), "the waiting record must drain next");
    let Some(len) = drained else { return };
    assert_eq!(len, BATCH_HEADER_BYTES + RECORD_LENGTH_BYTES + 1);
    let (dropped, records) = parse_batch(&out[..len]);
    assert_eq!(dropped, 0);
    assert_eq!(records, vec![third.as_slice()]);
    assert!(ring.drain_batch(&mut out).is_none());
}

/// A record that would overflow the batch waits whole for the next batch.
#[test]
fn a_record_that_would_overflow_the_batch_waits_whole_for_the_next_batch() {
    let mut ring = LogRing::new();
    let first = vec![0xA1; MAX_RECORD_BYTES];
    let second = vec![0xB2; MAX_RECORD_BYTES];
    let third = vec![0xC3; 100];
    assert_eq!(ring.push_record(&first), Admission::Stored);
    assert_eq!(ring.push_record(&second), Admission::Stored);
    assert_eq!(ring.push_record(&third), Admission::Stored);

    let mut out = [0u8; MAX_BATCH_BYTES];
    let drained = ring.drain_batch(&mut out);
    assert!(drained.is_some(), "the first record must fit a batch alone");
    let Some(len) = drained else { return };
    assert_eq!(len, BATCH_HEADER_BYTES + RECORD_LENGTH_BYTES + MAX_RECORD_BYTES);
    let (dropped, records) = parse_batch(&out[..len]);
    assert_eq!(dropped, 0);
    assert_eq!(
        records,
        vec![first.as_slice()],
        "the second record must wait, not split"
    );

    let drained = ring.drain_batch(&mut out);
    assert!(drained.is_some(), "the waiting records must form the next batch");
    let Some(len) = drained else { return };
    assert_eq!(
        len,
        BATCH_HEADER_BYTES + (RECORD_LENGTH_BYTES + second.len()) + (RECORD_LENGTH_BYTES + third.len())
    );
    let (dropped, records) = parse_batch(&out[..len]);
    assert_eq!(dropped, 0);
    assert_eq!(records, vec![second.as_slice(), third.as_slice()]);
    assert!(ring.drain_batch(&mut out).is_none());
}

/// Steady 6 KB/s production with a 10 Hz drain loses nothing; a long stall drops the exact oldest
/// count and every surviving record remains complete.
#[test]
fn saturation_scenario_drains_6_kb_per_second_then_stall_reports_exact_drops() {
    const RECORD_BYTES: usize = 100;
    const RECORDS_PER_SECOND: u32 = 60;
    const TICKS_PER_SECOND: u32 = 10;
    const RECORDS_PER_TICK: u32 = RECORDS_PER_SECOND / TICKS_PER_SECOND;
    const NORMAL_TICKS: u32 = 100;
    const STALL_TICKS: u32 = 30;

    let mut ring = LogRing::new();
    let mut out = [0u8; MAX_BATCH_BYTES];
    let mut next_id: u32 = 0;

    // 60 x 100-byte records per second is ~6 KB/s; draining once per 100 ms tick is 10 Hz.
    for _ in 0..NORMAL_TICKS {
        let tick_first_id = next_id;
        for _ in 0..RECORDS_PER_TICK {
            let record = numbered_record(next_id, RECORD_BYTES);
            assert_eq!(ring.push_record(&record), Admission::Stored);
            next_id += 1;
        }
        let drained = ring.drain_batch(&mut out);
        assert!(drained.is_some(), "steady state must emit one batch per tick");
        let Some(len) = drained else { return };
        assert!(len <= MAX_BATCH_BYTES);
        let (dropped, records) = parse_batch(&out[..len]);
        assert_eq!(dropped, 0, "steady state at ~6 KB/s must not drop");
        assert_eq!(records.len(), usize::try_from(RECORDS_PER_TICK).unwrap_or(0));
        for (index, &record) in records.iter().enumerate() {
            let expected_id = tick_first_id + u32::try_from(index).unwrap_or(0);
            assert_numbered_record(record, expected_id, RECORD_BYTES);
        }
        assert_eq!(ring.record_count(), 0, "steady state must drain to empty");
        assert_eq!(ring.pending_dropped(), 0);
    }
    assert_eq!(next_id, NORMAL_TICKS * RECORDS_PER_TICK);

    // A 3 s stall produces 180 x 100-byte records (18 KB) with no drains.
    let stall_first_id = next_id;
    for _ in 0..STALL_TICKS {
        for _ in 0..RECORDS_PER_TICK {
            let record = numbered_record(next_id, RECORD_BYTES);
            assert_eq!(ring.push_record(&record), Admission::Stored);
            next_id += 1;
        }
    }
    let produced_in_stall = usize::try_from(STALL_TICKS * RECORDS_PER_TICK).unwrap_or(0);
    let framed = RECORD_LENGTH_BYTES + RECORD_BYTES;
    let capacity_records = log_ring::RING_BYTES / framed;
    let expected_drops = produced_in_stall - capacity_records;

    assert_eq!(
        ring.record_count(),
        capacity_records,
        "the ring holds its exact capacity"
    );
    assert_eq!(ring.buffered_bytes(), capacity_records * framed);
    assert_eq!(
        ring.pending_dropped(),
        u16::try_from(expected_drops).unwrap_or(u16::MAX),
        "the exact oldest count must be dropped"
    );
    assert_eq!(expected_drops, 100, "this scenario drops 100 of 180 records");

    let surviving_first_id = stall_first_id + u32::try_from(expected_drops).unwrap_or(0);
    let mut expected_id = surviving_first_id;
    let mut batches = 0u32;
    while let Some(len) = ring.drain_batch(&mut out) {
        assert!(len <= MAX_BATCH_BYTES);
        let (dropped, records) = parse_batch(&out[..len]);
        let expected_header = if batches == 0 {
            u16::try_from(expected_drops).unwrap_or(u16::MAX)
        } else {
            0
        };
        assert_eq!(dropped, expected_header, "only the first batch carries the drop count");
        assert_eq!(records.len(), 10, "each stall batch packs ten complete records");
        for &record in &records {
            assert_numbered_record(record, expected_id, RECORD_BYTES);
            expected_id += 1;
        }
        ring.confirm_emitted();
        batches += 1;
    }

    assert_eq!(batches, 8, "80 surviving records drain in eight ten-record batches");
    assert_eq!(expected_id, next_id, "every surviving record is present exactly once");
    assert_eq!(ring.record_count(), 0);
    assert_eq!(ring.pending_dropped(), 0);
}
