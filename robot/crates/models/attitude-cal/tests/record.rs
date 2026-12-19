//! Host-side integration tests for the versioned, checksummed Attitude Zero
//! record.
//!
//! Every assertion is made through the crate's public API. The checksum helper
//! here is an independent CRC-16/CCITT-FALSE implementation so a deliberately
//! tampered, integrity-valid payload can test content validation.

use attitude_cal::{
    ATTITUDE_ZERO_ENCODED_LEN, ATTITUDE_ZERO_FORMAT_VERSION, AttitudeZero, MAX_TOTAL_TILT_DEG, Orientation, RecordError,
};

/// Tolerance for comparing angles in degrees.
const EPS_DEG: f32 = 1e-3;

/// Assert `actual` is within [`EPS_DEG`] of `expected`.
fn assert_angle(actual: f32, expected: f32) {
    assert!(
        (actual - expected).abs() <= EPS_DEG,
        "expected {expected} deg, got {actual} deg"
    );
}

/// CRC-16/CCITT-FALSE over `bytes`.
fn crc16(bytes: &[u8]) -> u16 {
    let mut crc = 0xFFFF_u16;
    for &byte in bytes {
        crc ^= u16::from(byte) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// Recompute the trailing checksum after a deliberate payload edit.
fn fix_checksum(bytes: &mut [u8; ATTITUDE_ZERO_ENCODED_LEN]) {
    let checksum_end = ATTITUDE_ZERO_ENCODED_LEN - 2;
    let checksum = crc16(&bytes[..checksum_end]);
    bytes[checksum_end..].copy_from_slice(&checksum.to_be_bytes());
}

/// Decode bytes that must be a valid record.
fn decoded(bytes: &[u8]) -> AttitudeZero {
    match AttitudeZero::decode(bytes) {
        Ok(zero) => zero,
        Err(error) => unreachable!("expected a decodable Attitude Zero, got {error:?}"),
    }
}

#[test]
fn record_round_trips_with_version_and_checksum() {
    let zero = AttitudeZero::from_tilt(4.5, -3.25);
    let bytes = zero.encode();

    assert_eq!(bytes.len(), ATTITUDE_ZERO_ENCODED_LEN);
    assert_eq!(bytes[0], ATTITUDE_ZERO_FORMAT_VERSION);

    let checksum_end = ATTITUDE_ZERO_ENCODED_LEN - 2;
    let stored = u16::from_be_bytes([bytes[checksum_end], bytes[checksum_end + 1]]);
    assert_eq!(stored, zero.checksum());
    assert_eq!(stored, crc16(&bytes[..checksum_end]));

    let round_tripped = decoded(&bytes);
    assert_eq!(round_tripped, zero);
    assert_angle(round_tripped.pitch_deg(), 4.5);
    assert_angle(round_tripped.roll_deg(), -3.25);
    assert_eq!(round_tripped.encode(), bytes);
}

#[test]
fn record_rejects_a_wrong_version() {
    let mut corrupt = AttitudeZero::identity().encode();
    corrupt[0] = ATTITUDE_ZERO_FORMAT_VERSION + 1;

    assert!(matches!(
        AttitudeZero::decode(&corrupt),
        Err(RecordError::UnsupportedVersion { found }) if found == ATTITUDE_ZERO_FORMAT_VERSION + 1
    ));
}

#[test]
fn record_rejects_a_corrupt_checksum() {
    let mut corrupt = AttitudeZero::from_tilt(2.0, -1.0).encode();
    corrupt[3] ^= 0xFF;

    assert!(matches!(
        AttitudeZero::decode(&corrupt),
        Err(RecordError::ChecksumMismatch { .. })
    ));
}

#[test]
fn record_rejects_truncated_and_oversized_input() {
    let bytes = AttitudeZero::from_tilt(2.0, -1.0).encode();

    let truncated = ATTITUDE_ZERO_ENCODED_LEN - 1;
    assert!(matches!(
        AttitudeZero::decode(&bytes[..truncated]),
        Err(RecordError::Length { actual }) if actual == truncated
    ));
    assert!(matches!(
        AttitudeZero::decode(&[]),
        Err(RecordError::Length { actual: 0 })
    ));

    let mut oversized = [0_u8; ATTITUDE_ZERO_ENCODED_LEN + 1];
    oversized[..ATTITUDE_ZERO_ENCODED_LEN].copy_from_slice(&bytes);
    assert!(matches!(
        AttitudeZero::decode(&oversized),
        Err(RecordError::Length { actual }) if actual == ATTITUDE_ZERO_ENCODED_LEN + 1
    ));
}

#[test]
fn record_rejects_non_finite_and_non_unit_values() {
    let mut non_finite = AttitudeZero::identity().encode();
    non_finite[1..5].copy_from_slice(&f32::NAN.to_be_bytes());
    fix_checksum(&mut non_finite);
    assert!(matches!(AttitudeZero::decode(&non_finite), Err(RecordError::NonFinite)));

    let mut zero_norm = AttitudeZero::identity().encode();
    for component in 0..4 {
        let offset = 1 + (component * 4);
        zero_norm[offset..offset + 4].copy_from_slice(&0.0_f32.to_be_bytes());
    }
    fix_checksum(&mut zero_norm);
    assert!(matches!(
        AttitudeZero::decode(&zero_norm),
        Err(RecordError::NotUnitLength { .. })
    ));
}

#[test]
fn record_rejects_a_saved_zero_over_the_total_tilt_limit() {
    let bytes = AttitudeZero::from_tilt(MAX_TOTAL_TILT_DEG + 0.5, 0.0).encode();

    match AttitudeZero::decode(&bytes) {
        Err(RecordError::TotalTiltTooLarge { total_tilt_deg }) => {
            assert!(total_tilt_deg > MAX_TOTAL_TILT_DEG);
        }
        other => unreachable!("expected a total-tilt rejection, got {other:?}"),
    }
}

#[test]
fn a_missing_or_invalid_record_yields_an_identity_correction() {
    let uncorrected = Orientation::new(25.0, 5.0, -2.0);

    let missing = AttitudeZero::default();
    assert_eq!(missing, AttitudeZero::identity());
    assert_eq!(missing.apply(uncorrected), uncorrected);

    let invalid = [0_u8; ATTITUDE_ZERO_ENCODED_LEN];
    let recovered = match AttitudeZero::decode(&invalid) {
        Ok(zero) => zero,
        Err(_) => AttitudeZero::default(),
    };
    assert_eq!(recovered, AttitudeZero::identity());
    assert_eq!(recovered.apply(uncorrected), uncorrected);
}
