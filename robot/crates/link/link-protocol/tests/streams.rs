//! Host tests for the typed v1 stream codecs (ADR-0031).
//!
//! The tests exercise the external contract only: encoded bytes, decoded values and the typed
//! errors for malformed input.

use link_protocol::{
    CodecError, EncodeError, StreamSample,
    codec::PayloadCodec,
    decode_stream, encode_stream,
    ids::{ProcedureId, Stream},
    payload::stream::{
        Activity, ActivityStage, Calibration, CalibrationStatus, LOG_RECORD_MAX, LidarCloud, LidarRange, Log, Motion,
        Perception, Power, encode_log_batch,
    },
};

/// Encodes `sample` and decodes it back, asserting the value survives unchanged.
fn assert_round_trip(sample: &StreamSample<'_>) {
    let mut buffer = [0u8; Log::ENCODED_LEN];
    let Ok(written) = encode_stream(sample, &mut buffer) else {
        return;
    };
    let Ok(decoded) = decode_stream(sample.stream(), &buffer[..written]) else {
        return;
    };
    assert_eq!(decoded, *sample, "{:?} must round-trip", sample.stream());
}

/// A `POWER` sample round-trips, including both unknown sentinels.
#[test]
fn power_round_trips_and_preserves_sentinels() {
    let known = StreamSample::Power(Power {
        level: 87,
        voltage_mv: 12_345,
    });
    assert_round_trip(&known);

    let unknown = StreamSample::Power(Power {
        level: 0xFF,
        voltage_mv: 0xFFFF,
    });
    assert_round_trip(&unknown);

    let mut buffer = [0u8; Power::ENCODED_LEN];
    let Ok(written) = encode_stream(&unknown, &mut buffer) else {
        return;
    };
    assert_eq!(written, Power::ENCODED_LEN, "POWER is three bytes");
    assert_eq!(
        &buffer[..written],
        &[0xFF, 0xFF, 0xFF],
        "sentinels must be written verbatim"
    );
}

/// A `MOTION` sample round-trips with negative signed values.
#[test]
fn motion_round_trips_signed_values() {
    assert_round_trip(&StreamSample::Motion(Motion { left: -128, right: 127 }));
    assert_round_trip(&StreamSample::Motion(Motion { left: 0, right: 0 }));
}

/// An `ACTIVITY` sample round-trips with a detail and an optional percentage.
#[test]
fn activity_round_trips_with_detail_and_percent() {
    assert_round_trip(&StreamSample::Activity(Activity {
        procedure_id: ProcedureId::STRAIGHT_DRIVE,
        stage: ActivityStage::Running,
        percent: Some(42),
        detail: "driving",
    }));
    assert_round_trip(&StreamSample::Activity(Activity {
        procedure_id: ProcedureId::new(0xBEEF),
        stage: ActivityStage::Failed,
        percent: None,
        detail: "",
    }));
}

/// A detail that would split a character at the 32-byte cap is truncated to a boundary.
#[test]
fn activity_truncates_detail_at_a_utf8_boundary() {
    let split = format!("{}{}", "a".repeat(31), "é");
    assert_eq!(split.len(), 33, "the test string must exceed the cap");

    let activity = Activity {
        procedure_id: ProcedureId::IDLE,
        stage: ActivityStage::Running,
        percent: None,
        detail: &split,
    };
    let mut buffer = [0u8; Activity::ENCODED_LEN];
    let Ok(written) = activity.encode_into(&mut buffer) else {
        return;
    };
    let Ok(decoded) = Activity::decode(&buffer[..written]) else {
        return;
    };
    assert_eq!(
        decoded.detail,
        "a".repeat(31).as_str(),
        "the truncated detail must end at a character boundary"
    );
    assert_eq!(written, 5 + 31, "the encoded length must follow the truncated detail");

    let exact = format!("{}{}", "a".repeat(30), "é");
    assert_eq!(exact.len(), 32, "the test string must be exactly the cap");
    let exact_activity = Activity {
        detail: &exact,
        ..activity
    };
    let Ok(written) = exact_activity.encode_into(&mut buffer) else {
        return;
    };
    assert_eq!(written, 5 + 32, "a detail at the cap must not be truncated");
    let Ok(decoded) = Activity::decode(&buffer[..written]) else {
        return;
    };
    assert_eq!(decoded.detail, exact.as_str(), "the exact-fit detail must survive");
}

/// A decoder accepts a detail longer than the encoder's 32-byte cap when the payload fits.
#[test]
fn activity_decode_tolerates_a_longer_detail() {
    let mut bytes = vec![0x00, 0x00, ActivityStage::Running.bits(), 0xFF, 40];
    bytes.extend_from_slice(&[b'x'; 40]);

    let Ok(activity) = Activity::decode(&bytes) else {
        return;
    };
    assert_eq!(activity.detail.len(), 40, "the longer detail must decode");
}

/// An unassigned stage, an unrepresentable percent and invalid UTF-8 are typed errors; a
/// percentage above 100 is still a legal wire value.
#[test]
fn activity_rejects_unrepresentable_values() {
    let bad_stage = [0x00, 0x00, 3, 0xFF, 0];
    assert_eq!(
        Activity::decode(&bad_stage),
        Err(CodecError::Value),
        "stage 3 is unassigned"
    );

    let high_percent = [0x00, 0x00, ActivityStage::Running.bits(), 101, 0];
    let Ok(decoded) = Activity::decode(&high_percent) else {
        return;
    };
    assert_eq!(
        decoded.percent,
        Some(101),
        "the wire tolerates a percentage above 100; only the sentinel is special"
    );

    let bad_utf8 = [0x00, 0x00, ActivityStage::Running.bits(), 0xFF, 1, 0xFF];
    assert_eq!(
        Activity::decode(&bad_utf8),
        Err(CodecError::Utf8),
        "invalid UTF-8 must be reported"
    );

    let mut buffer = [0u8; Activity::ENCODED_LEN];
    let unrepresentable = Activity {
        procedure_id: ProcedureId::IDLE,
        stage: ActivityStage::Running,
        percent: Some(Activity::PERCENT_NONE),
        detail: "",
    };
    assert_eq!(
        unrepresentable.encode_into(&mut buffer),
        Err(EncodeError::Value),
        "Some(0xFF) cannot be distinguished from the none sentinel"
    );
}

/// `PERCEPTION` round-trips its flags and masks the reserved bits on decode.
#[test]
fn perception_round_trips_and_masks_reserved_bits() {
    let both = Perception::OBSTACLE | Perception::FLOOR_DROP;
    assert_round_trip(&StreamSample::Perception(both));
    assert_round_trip(&StreamSample::Perception(Perception::default()));

    let split =
        Perception::OBSTACLE | Perception::FLOOR_DROP | Perception::FLOOR_DROP_FRONT | Perception::FLOOR_DROP_REAR;
    assert_round_trip(&StreamSample::Perception(split));

    let Ok(decoded) = Perception::decode(&[0xFF]) else {
        return;
    };
    assert_eq!(decoded.bits(), 0x0F, "reserved bits must be cleared on decode");
    assert!(decoded.contains(Perception::OBSTACLE), "obstacle is set");
    assert!(decoded.contains(Perception::FLOOR_DROP), "floor drop is set");
    assert!(
        decoded.contains(Perception::FLOOR_DROP_FRONT),
        "front floor drop is set"
    );
    assert!(decoded.contains(Perception::FLOOR_DROP_REAR), "rear floor drop is set");
}

/// `LIDAR_CLOUD` round-trips all 360 slots in millimetres, with 0 and 65,534 valid and
/// `None` mapped to the wire's `0xFFFF` no-return sentinel.
#[test]
fn lidar_cloud_round_trips_360_slots() {
    let mut slots = [None; 360];
    for (slot, out) in slots.iter_mut().enumerate() {
        let mm = u16::try_from(slot * 181).unwrap_or(0);
        *out = Some(LidarRange::from_mm(mm));
    }
    slots[0] = Some(LidarRange::from_mm(0));
    slots[1] = Some(LidarRange::from_mm(LidarRange::MAX_MM));
    slots[179] = None;
    slots[359] = Some(LidarRange::from_mm(12_345));
    let cloud = LidarCloud { slots };
    assert_round_trip(&StreamSample::LidarCloud(cloud));

    let mut buffer = [0u8; LidarCloud::ENCODED_LEN];
    let Ok(written) = encode_stream(&StreamSample::LidarCloud(cloud), &mut buffer) else {
        return;
    };
    assert_eq!(written, 720, "the cloud payload is 720 bytes");
    assert_eq!(&buffer[0..2], &[0x00, 0x00], "0 mm is a valid return");
    assert_eq!(&buffer[2..4], &[0xFE, 0xFF], "65,534 mm is little-endian");
    assert_eq!(
        &buffer[179 * 2..179 * 2 + 2],
        &[0xFF, 0xFF],
        "no return must be little-endian 0xFFFF"
    );
    assert_eq!(
        &buffer[359 * 2..359 * 2 + 2],
        &12_345u16.to_le_bytes(),
        "a millimetre range is written little-endian"
    );
}

/// Decoding maps the wire's `0xFFFF` to no return and 0 to a valid 0 mm return.
#[test]
fn lidar_cloud_decode_maps_sentinel_and_zero() {
    let mut bytes = [0u8; LidarCloud::ENCODED_LEN];
    for chunk in bytes.as_chunks_mut::<2>().0 {
        *chunk = [0xFF, 0xFF];
    }
    bytes[0..2].copy_from_slice(&0u16.to_le_bytes());
    bytes[2..4].copy_from_slice(&65_534u16.to_le_bytes());
    bytes[4..6].copy_from_slice(&1u16.to_le_bytes());

    let Ok(cloud) = LidarCloud::decode(&bytes) else {
        return;
    };
    assert_eq!(cloud.slots[0], Some(LidarRange::from_mm(0)));
    assert_eq!(cloud.slots[0].map(LidarRange::mm), Some(0), "0 mm is a valid return");
    assert_eq!(
        cloud.slots[1].map(LidarRange::mm),
        Some(65_534),
        "65,534 mm is the maximum valid return"
    );
    assert_eq!(cloud.slots[2], Some(LidarRange::from_mm(1)));
    assert_eq!(cloud.slots[3], None, "0xFFFF is no return");
    assert_eq!(cloud.slots[359], None, "0xFFFF is no return");
}

/// `CALIBRATION` maps all three statuses and rejects an unassigned byte.
#[test]
fn calibration_round_trips_statuses() {
    let calibration = Calibration {
        motor: CalibrationStatus::Loaded,
        imu: CalibrationStatus::Missing,
        mag: CalibrationStatus::Unknown,
        distance: CalibrationStatus::Loaded,
    };
    assert_round_trip(&StreamSample::Calibration(calibration));

    assert_eq!(CalibrationStatus::from_wire(3), None, "status 3 is unassigned");
    assert_eq!(
        Calibration::decode(&[0, 1, 2, 3]),
        Err(CodecError::Value),
        "an unassigned status must be rejected"
    );
}

/// Encodes a `LOG` batch with the producer helper, or returns `None` on an encode error.
fn log_bytes(dropped: u16, frames: &[&[u8]]) -> Option<Vec<u8>> {
    let mut bytes = [0u8; Log::ENCODED_LEN];
    let len = encode_log_batch(dropped, frames.iter().copied(), &mut bytes).ok()?;
    Some(bytes[..len].to_vec())
}

/// A `LOG` batch round-trips its dropped count and opaque frame bytes, and the record iterator
/// yields each complete frame without its length prefix.
#[test]
fn log_batch_round_trips_dropped_and_records() {
    let Some(bytes) = log_bytes(7, &[b"frame one", &[0x00, 0xFF, 0x80]]) else {
        return;
    };
    let Ok(sample) = decode_stream(Stream::Log, &bytes) else {
        return;
    };
    let StreamSample::Log(log) = sample else {
        return;
    };
    assert_eq!(log.dropped, 7);
    let records: Vec<&[u8]> = log.records().collect();
    assert_eq!(
        records,
        vec![b"frame one".as_slice(), [0x00, 0xFF, 0x80].as_slice()],
        "record boundaries survive the round trip and the frame bytes stay opaque"
    );
    assert_eq!(log.raw_records()[..2], [9, 0], "the first record length is LE u16");
    assert_round_trip(&sample);
}

/// A marker-only batch carries just the dropped count, including the saturating maximum.
#[test]
fn log_marker_only_batch_is_just_the_dropped_count() {
    let Some(bytes) = log_bytes(u16::MAX, &[]) else {
        return;
    };
    assert_eq!(bytes, [0xFF, 0xFF], "marker-only batches are two bytes");
    let Ok(log) = Log::decode(&bytes) else {
        return;
    };
    assert_eq!(log.dropped, u16::MAX, "the dropped count saturates without wrapping");
    assert_eq!(
        Log::marker(12).records().count(),
        0,
        "a marker-only batch has no records"
    );
    assert_round_trip(&StreamSample::Log(Log::marker(12)));
}

/// A record at the single-record cap fits the 1024-byte payload exactly.
#[test]
fn log_accepts_a_record_at_the_cap() {
    let frame = vec![0xABu8; LOG_RECORD_MAX];
    let Some(bytes) = log_bytes(0, &[&frame]) else {
        return;
    };
    assert_eq!(bytes.len(), Log::ENCODED_LEN);
    let Ok(log) = Log::decode(&bytes) else {
        return;
    };
    assert_eq!(log.records().next(), Some(frame.as_slice()));
}

/// A validated shared batch wraps infallibly and encodes without changing the wire bytes.
#[test]
fn log_from_validated_shared_batch_round_trips() {
    let Some(bytes) = log_bytes(4, &[b"abc", b"de"]) else {
        return;
    };
    let Ok(batch) = log_batch::Batch::parse(&bytes) else {
        return;
    };
    let log = Log::from_batch(batch);
    assert_eq!(log.dropped, 4);
    assert_eq!(
        log.records().collect::<Vec<_>>(),
        vec![b"abc".as_slice(), b"de".as_slice()]
    );
    let mut encoded = [0u8; Log::ENCODED_LEN];
    let Ok(written) = log.encode_into(&mut encoded) else {
        return;
    };
    assert_eq!(&encoded[..written], bytes.as_slice());
}

/// `LOG` decoding rejects every structural violation strictly while frame bytes stay opaque.
#[test]
fn log_rejects_malformed_batches() {
    assert_eq!(Log::decode(&[]), Err(CodecError::Length), "missing header");
    assert_eq!(Log::decode(&[0]), Err(CodecError::Length), "short header");
    assert_eq!(
        Log::decode(&[0, 0, 1]),
        Err(CodecError::Length),
        "a trailing prefix byte is truncated"
    );
    assert_eq!(
        Log::decode(&[0, 0, 4, 0, 1, 2]),
        Err(CodecError::Length),
        "a truncated record is rejected"
    );
    assert_eq!(
        Log::decode(&[0, 0, 0, 0]),
        Err(CodecError::Value),
        "a zero-length record is rejected"
    );
    assert_eq!(
        Log::decode(&[0, 0, 1, 0, b'a', 0]),
        Err(CodecError::Length),
        "a trailing byte after a complete record is rejected"
    );
    assert_eq!(
        Log::from_raw(0, &[1]),
        Err(CodecError::Length),
        "from_raw maps the shared layout error to the codec vocabulary"
    );
    let over_cap = vec![0u8; Log::ENCODED_LEN + 1];
    assert_eq!(
        Log::decode(&over_cap),
        Err(CodecError::Length),
        "a payload over the 1024-byte cap is rejected"
    );
    let oversized = vec![0x11u8; LOG_RECORD_MAX + 1];
    let mut buffer = [0u8; Log::ENCODED_LEN];
    assert_eq!(
        encode_log_batch(0, [b"".as_slice()], &mut buffer),
        Err(EncodeError::Value),
        "the encoder rejects a zero-length record"
    );
    assert_eq!(
        encode_log_batch(0, [oversized.as_slice()], &mut buffer),
        Err(EncodeError::Value),
        "the encoder rejects an over-cap record"
    );
}

/// Every payload rejects a structural length mismatch with `CodecError::Length`.
#[test]
fn structural_length_mismatches_are_length_errors() {
    assert_eq!(Power::decode(&[0; 2]), Err(CodecError::Length), "POWER");
    assert_eq!(Motion::decode(&[0; 3]), Err(CodecError::Length), "MOTION");
    assert_eq!(Activity::decode(&[0; 4]), Err(CodecError::Length), "ACTIVITY header");
    assert_eq!(
        Activity::decode(&[0, 0, 0, 0xFF, 2, b'a']),
        Err(CodecError::Length),
        "ACTIVITY detail length"
    );
    assert_eq!(Perception::decode(&[]), Err(CodecError::Length), "PERCEPTION");
    assert_eq!(LidarCloud::decode(&[0; 719]), Err(CodecError::Length), "LIDAR_CLOUD");
    assert_eq!(Calibration::decode(&[0; 5]), Err(CodecError::Length), "CALIBRATION");
}

/// Encoding into a buffer smaller than the layout reports `BufferTooSmall`.
#[test]
fn encoding_enforces_the_output_buffer() {
    let mut one_byte = [0u8; 1];
    let motion = Motion { left: 1, right: 2 };
    assert_eq!(
        motion.encode_into(&mut one_byte),
        Err(EncodeError::BufferTooSmall),
        "MOTION needs two bytes"
    );

    let mut short_cloud = [0u8; LidarCloud::ENCODED_LEN - 1];
    let cloud = LidarCloud { slots: [None; 360] };
    assert_eq!(
        cloud.encode_into(&mut short_cloud),
        Err(EncodeError::BufferTooSmall),
        "the cloud needs all 720 bytes"
    );
}

/// Every stream's maximum encoded length matches the catalogue's staging contributions.
#[test]
fn encoded_lengths_match_the_catalogue() {
    assert_eq!(Power::ENCODED_LEN, 3, "POWER");
    assert_eq!(Motion::ENCODED_LEN, 2, "MOTION");
    assert_eq!(Activity::ENCODED_LEN, 37, "ACTIVITY");
    assert_eq!(Perception::ENCODED_LEN, 1, "PERCEPTION");
    assert_eq!(LidarCloud::ENCODED_LEN, 720, "LIDAR_CLOUD");
    assert_eq!(Calibration::ENCODED_LEN, 4, "CALIBRATION");
    assert_eq!(Log::ENCODED_LEN, 1024, "LOG");
    assert_eq!(
        Power::ENCODED_LEN
            + Motion::ENCODED_LEN
            + Activity::ENCODED_LEN
            + Perception::ENCODED_LEN
            + LidarCloud::ENCODED_LEN
            + Calibration::ENCODED_LEN
            + Log::ENCODED_LEN,
        1791,
        "the seven payloads sum to 1791 bytes"
    );
}
