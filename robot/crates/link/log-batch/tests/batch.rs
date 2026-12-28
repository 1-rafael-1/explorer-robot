//! Host tests for the shared LOG Stream batch byte layout (ADR-0070).

use std::fmt::Debug;

use log_batch::{
    Batch, BatchBuilder, BatchError, HEADER_BYTES, PAYLOAD_MAX, RECORD_LENGTH_BYTES, RECORD_MAX, decode_length,
    encode_frames, encode_length, encode_records, frame_len, read_header, write_header, write_record,
};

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

/// The header is a little-endian `u16` dropped count and rejects a short buffer.
#[test]
fn header_is_little_endian_and_bounded() {
    let mut bytes = [0u8; HEADER_BYTES];
    assert_eq!(write_header(&mut bytes, 0x0102), Ok(HEADER_BYTES));
    assert_eq!(bytes, [0x02, 0x01]);
    assert_eq!(read_header(&bytes), Ok(0x0102));

    assert_eq!(read_header(&bytes[..1]), Err(BatchError::Length));
    assert_eq!(write_header(&mut [], 0), Err(BatchError::BufferTooSmall));
}

/// Record length prefixes and frame sizes share one encoding.
#[test]
fn record_length_prefix_is_little_endian_and_bounded() {
    assert_eq!(encode_length(9), Ok([9, 0]));
    assert_eq!(decode_length([9, 0]), 9);
    assert_eq!(frame_len(9), RECORD_LENGTH_BYTES + 9);
    assert_eq!(encode_length(usize::from(u16::MAX) + 1), Err(BatchError::Value));
}

/// A batch round-trips complete frames and exposes the opaque records in order.
#[test]
fn batch_round_trips_dropped_and_records() {
    let mut out = [0u8; PAYLOAD_MAX];
    let len = HEADER_BYTES + frame_len(5) + frame_len(5);
    assert_eq!(
        encode_frames(7, [b"first".as_slice(), b"third".as_slice()], &mut out),
        Ok(len)
    );
    let batch = must(Batch::parse(&out[..len]), "a packed batch must decode");
    assert_eq!(batch.dropped, 7);
    assert_eq!(
        batch.records().collect::<Vec<_>>(),
        vec![b"first".as_slice(), b"third".as_slice()]
    );

    let mut encoded = [0u8; PAYLOAD_MAX];
    let written = batch.encode_payload(&mut encoded);
    assert_eq!(written, Ok(HEADER_BYTES + frame_len(5) + frame_len(5)));
    assert_eq!(&encoded[..HEADER_BYTES], &[7, 0]);
}

/// A marker-only batch is just the little-endian dropped count.
#[test]
fn marker_only_batch_is_just_the_header() {
    let marker = Batch::marker(u16::MAX);
    let mut out = [0u8; PAYLOAD_MAX];
    assert_eq!(marker.encode_payload(&mut out), Ok(HEADER_BYTES));
    assert_eq!(&out[..HEADER_BYTES], &[0xFF, 0xFF]);
    let decoded = Batch::parse(&out[..HEADER_BYTES]);
    assert_eq!(decoded, Ok(Batch::marker(u16::MAX)));
    assert_eq!(Batch::marker(12).records().count(), 0);
}

/// A record at the single-record cap fits the payload exactly.
#[test]
fn record_at_the_cap_fills_the_payload() {
    let frame = vec![0xABu8; RECORD_MAX];
    let mut out = [0u8; PAYLOAD_MAX];
    assert_eq!(encode_frames(0, [frame.as_slice()], &mut out), Ok(PAYLOAD_MAX));
    let batch = must(Batch::parse(&out), "the full-payload batch must decode");
    assert_eq!(batch.records().next(), Some(frame.as_slice()));
}

/// The builder packs frames that fit and leaves an overflow for a later batch.
#[test]
fn batch_builder_packs_validated_frames_until_full() {
    let mut out = [0u8; PAYLOAD_MAX];
    let mut builder = must(BatchBuilder::new(&mut out, 5), "the header fits");
    assert!(must(builder.push_frame(b"first"), "the first frame fits"));
    assert!(!must(
        builder.push_frame(&vec![0xAA; RECORD_MAX]),
        "an over-cap frame is not an encoder error"
    ));
    assert_eq!(builder.len(), HEADER_BYTES + frame_len(5));
    let batch = builder.finish();
    assert_eq!(batch.encoded_len(), HEADER_BYTES + frame_len(5));
    assert_eq!(batch.dropped, 5);
    assert_eq!(batch.records().collect::<Vec<_>>(), vec![b"first".as_slice()]);
    let mut encoded = [0u8; PAYLOAD_MAX];
    let len = must(batch.encode_payload(&mut encoded), "the built batch encodes");
    assert_eq!(len, batch.encoded_len());
    assert_eq!(must(Batch::parse(&encoded[..len]), "the built batch decodes"), batch);
}

/// Writing a record through a segmented sink emits the prefix and frame verbatim.
#[test]
fn write_record_emits_the_prefix_then_frame() {
    let mut record = [0u8; RECORD_LENGTH_BYTES + 3];
    let mut written = 0;
    let len = must(
        write_record(b"abc", |chunk| {
            record[written..written + chunk.len()].copy_from_slice(chunk);
            written += chunk.len();
        }),
        "a valid record writes",
    );
    assert_eq!(len, frame_len(3));
    assert_eq!(&record[..written], &[3, 0, b'a', b'b', b'c']);
    assert_eq!(
        write_record(b"", |_| {}),
        Err(BatchError::Value),
        "an empty frame is rejected"
    );
}

/// Raw record regions validate, iterate and re-encode identically.
#[test]
fn raw_record_region_validates_and_round_trips() {
    let mut records = [0u8; HEADER_BYTES + RECORD_LENGTH_BYTES + 3 + RECORD_LENGTH_BYTES + 2];
    let mut out = [0u8; PAYLOAD_MAX];
    let len = records.len();
    assert_eq!(
        encode_frames(3, [b"abc".as_slice(), b"de".as_slice()], &mut out),
        Ok(len)
    );
    records.copy_from_slice(&out[..len]);

    let batch = must(Batch::from_raw(3, &records[HEADER_BYTES..]), "the raw region validates");
    assert_eq!(batch.raw_records(), &records[HEADER_BYTES..]);
    assert_eq!(
        batch.records().collect::<Vec<_>>(),
        vec![b"abc".as_slice(), b"de".as_slice()]
    );

    let mut encoded = [0u8; PAYLOAD_MAX];
    assert_eq!(batch.encode_payload(&mut encoded), Ok(len));
    assert_eq!(&encoded[..len], &records);
}

/// Every structural violation is rejected with the documented error.
#[test]
fn malformed_batches_are_rejected() {
    assert_eq!(Batch::parse(&[]), Err(BatchError::Length), "missing header");
    assert_eq!(Batch::parse(&[0]), Err(BatchError::Length), "short header");
    assert_eq!(
        Batch::parse(&[0, 0, 1]),
        Err(BatchError::Length),
        "a trailing prefix byte is truncated"
    );
    assert_eq!(
        Batch::parse(&[0, 0, 4, 0, 1, 2]),
        Err(BatchError::Length),
        "a truncated record is rejected"
    );
    assert_eq!(
        Batch::parse(&[0, 0, 0, 0]),
        Err(BatchError::Value),
        "a zero-length record is rejected"
    );
    assert_eq!(
        Batch::parse(&[0, 0, 1, 0, b'a', 0]),
        Err(BatchError::Length),
        "a trailing byte after a complete record is rejected"
    );

    let over_cap = vec![0u8; PAYLOAD_MAX + 1];
    assert_eq!(Batch::parse(&over_cap), Err(BatchError::Length));
    let over_cap_records = vec![0u8; PAYLOAD_MAX - HEADER_BYTES + 1];
    assert_eq!(
        encode_records(0, &over_cap_records, &mut [0u8; PAYLOAD_MAX]),
        Err(BatchError::Value),
        "an over-cap raw region is rejected"
    );

    let mut out = [0u8; PAYLOAD_MAX];
    assert_eq!(encode_frames(0, [b"".as_slice()], &mut out), Err(BatchError::Value));
    let oversized = vec![0x11u8; RECORD_MAX + 1];
    assert_eq!(
        encode_frames(0, [oversized.as_slice()], &mut out),
        Err(BatchError::Value)
    );
    assert_eq!(encode_frames(0, [], &mut []), Err(BatchError::BufferTooSmall));
    assert_eq!(
        encode_frames(0, [b"abc".as_slice()], &mut [0u8; HEADER_BYTES + RECORD_LENGTH_BYTES]),
        Err(BatchError::BufferTooSmall)
    );
}
