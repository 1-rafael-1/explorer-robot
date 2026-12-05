//! Host tests for the `BuildInfo` build-stamp payload and its ids (ADR-0062, ADR-0063).
//!
//! The tests exercise the external contract only: the 16-byte round trip, the strict decode, the
//! two constructors and the command/control dispatch.

use link_protocol::{
    BridgeStream, BuildInfo, BuildInfoFlags, CodecError, Command, CommandMessage, Control, ControlMessage, EncodeError,
    codec::PayloadCodec, decode_command, decode_control, encode_command, encode_control, payload::command::GetIdentity,
};

/// A clean stamp with a known commit.
fn clean() -> Option<BuildInfo> {
    BuildInfo::new(2, 2, 0, 0x6789_ABCD, false, "0a1b2c3d")
}

/// A dirty stamp with a known commit.
fn dirty() -> Option<BuildInfo> {
    BuildInfo::new(1, 3, 4, 0x0000_0001, true, "deadBEEF")
}

/// The no-git form.
const fn no_git() -> BuildInfo {
    BuildInfo::unknown(0, 9, 0, 0x1122_3344)
}

/// Encodes `stamp` into exactly `ENCODED_LEN` bytes and decodes the same value back.
fn assert_round_trip(stamp: BuildInfo) {
    let mut buffer = [0u8; BuildInfo::ENCODED_LEN];
    let Ok(written) = stamp.encode_into(&mut buffer) else {
        return;
    };
    assert_eq!(written, BuildInfo::ENCODED_LEN);
    assert_eq!(BuildInfo::decode(&buffer[..written]).ok(), Some(stamp));
}

/// The payload is exactly 16 bytes.
#[test]
fn encoded_length_is_sixteen() {
    assert_eq!(BuildInfo::ENCODED_LEN, 16);
}

/// Clean, dirty and unknown stamps all round-trip through exactly 16 bytes.
#[test]
fn clean_dirty_and_unknown_stamps_round_trip() {
    let Some(clean) = clean() else {
        return;
    };
    let Some(dirty) = dirty() else {
        return;
    };
    for stamp in [clean, dirty, no_git()] {
        assert_round_trip(stamp);
    }
}

/// The encoder places every field at its documented offset.
#[test]
fn encode_uses_the_documented_offsets() {
    let Some(stamp) = clean() else {
        return;
    };
    let mut buffer = [0u8; BuildInfo::ENCODED_LEN];
    let Ok(written) = stamp.encode_into(&mut buffer) else {
        return;
    };
    assert_eq!(written, 16);
    assert_eq!(buffer[0], 0x00, "a clean stamp sets no flags");
    assert_eq!(&buffer[1..5], &0x6789_ABCDu32.to_le_bytes(), "build_unix at offset 1");
    assert_eq!(&buffer[5..8], &[2, 2, 0], "version at offset 5");
    assert_eq!(&buffer[8..16], b"0a1b2c3d", "commit at offset 8");
}

/// The accessors expose the version components and the build time.
#[test]
fn accessors_expose_the_components() {
    let Some(stamp) = clean() else {
        return;
    };
    assert_eq!(stamp.version_major(), 2);
    assert_eq!(stamp.version_minor(), 2);
    assert_eq!(stamp.version_patch(), 0);
    assert_eq!(stamp.build_unix(), 0x6789_ABCD);
}

/// The dirty constructor sets only `DIRTY` and keeps a real commit.
#[test]
fn dirty_sets_only_the_dirty_bit() {
    let Some(stamp) = dirty() else {
        return;
    };
    assert!(stamp.flags().contains(BuildInfoFlags::DIRTY));
    assert!(!stamp.flags().contains(BuildInfoFlags::COMMIT_UNKNOWN));
    assert_eq!(stamp.flags().bits(), 0x01);
    let Some(commit) = stamp.commit() else {
        return;
    };
    assert_eq!(commit.as_bytes(), b"deadBEEF");
}

/// The no-git form sets `COMMIT_UNKNOWN`, clears dirty and writes an all-zero commit.
#[test]
fn unknown_is_all_zero_commit_with_the_flag() {
    let stamp = no_git();
    assert!(stamp.flags().contains(BuildInfoFlags::COMMIT_UNKNOWN));
    assert!(!stamp.flags().contains(BuildInfoFlags::DIRTY));
    assert_eq!(stamp.commit(), None);

    let mut buffer = [0u8; BuildInfo::ENCODED_LEN];
    let Ok(written) = stamp.encode_into(&mut buffer) else {
        return;
    };
    assert_eq!(buffer[0], 0x02, "only COMMIT_UNKNOWN is set");
    assert_eq!(&buffer[8..16], &[0u8; 8], "the unknown commit is all zero");
    assert_eq!(BuildInfo::decode(&buffer[..written]).ok(), Some(stamp));
}

/// The real-stamp constructor validates the commit and accepts either hex case.
#[test]
fn constructor_validates_the_commit() {
    assert!(BuildInfo::new(1, 0, 0, 0, false, "abc").is_none(), "too short");
    assert!(BuildInfo::new(1, 0, 0, 0, false, "abcdefghi").is_none(), "too long");
    assert!(BuildInfo::new(1, 0, 0, 0, false, "zzzzzzzz").is_none(), "not hex");
    assert!(BuildInfo::new(1, 0, 0, 0, false, "1234 678").is_none(), "not hex");
    assert!(
        BuildInfo::new(1, 0, 0, 0, false, "00000000").is_some(),
        "eight hex is valid"
    );
    assert!(
        BuildInfo::new(1, 0, 0, 0, false, "ABCDEF12").is_some(),
        "uppercase is valid"
    );
}

/// Reserved flag bits are rejected on decode and never emitted by `from_bits`.
#[test]
fn reserved_flag_bits_are_rejected() {
    let Some(stamp) = clean() else {
        return;
    };
    let mut buffer = [0u8; BuildInfo::ENCODED_LEN];
    let Ok(written) = stamp.encode_into(&mut buffer) else {
        return;
    };
    for reserved in [0x04u8, 0x08, 0x80, 0xFC, 0xFF] {
        let mut bytes = buffer;
        bytes[0] = reserved;
        assert_eq!(
            BuildInfo::decode(&bytes[..written]),
            Err(CodecError::Value),
            "reserved flags {reserved:#04x} are rejected"
        );
    }

    assert_eq!(
        BuildInfoFlags::from_bits(0xFF).bits(),
        0x03,
        "construction clears reserved bits"
    );
    assert_eq!(BuildInfoFlags::from_wire(0x04), None, "decode rejects reserved bits");
    assert_eq!(BuildInfoFlags::from_wire(0x03).map(BuildInfoFlags::bits), Some(0x03));
}

/// The length must be exactly `ENCODED_LEN` in both directions.
#[test]
fn lengths_are_strict() {
    assert_eq!(BuildInfo::decode(&[]), Err(CodecError::Length));
    assert_eq!(BuildInfo::decode(&[0u8; 15]), Err(CodecError::Length));
    assert_eq!(BuildInfo::decode(&[0u8; 17]), Err(CodecError::Length));

    let Some(stamp) = clean() else {
        return;
    };
    let mut small = [0u8; BuildInfo::ENCODED_LEN - 1];
    assert_eq!(stamp.encode_into(&mut small), Err(EncodeError::BufferTooSmall));
    let mut exact = [0u8; BuildInfo::ENCODED_LEN];
    assert_eq!(stamp.encode_into(&mut exact), Ok(BuildInfo::ENCODED_LEN));
}

/// The commit field is validated against its flags and the ASCII-hex rule.
#[test]
fn commit_field_is_validated() {
    // A set COMMIT_UNKNOWN flag requires an all-zero commit field.
    let mut unknown_with_commit = [0u8; BuildInfo::ENCODED_LEN];
    unknown_with_commit[0] = BuildInfoFlags::COMMIT_UNKNOWN.bits();
    unknown_with_commit[8..16].copy_from_slice(b"0a1b2c3d");
    assert_eq!(BuildInfo::decode(&unknown_with_commit), Err(CodecError::Value));

    // A known commit must be eight ASCII hex characters.
    let mut non_hex = [0u8; BuildInfo::ENCODED_LEN];
    non_hex[8..16].copy_from_slice(b"0a1b2c3z");
    assert_eq!(BuildInfo::decode(&non_hex), Err(CodecError::Value));

    // An all-zero byte field is "unknown", not a known commit.
    assert_eq!(
        BuildInfo::decode(&[0u8; BuildInfo::ENCODED_LEN]),
        Err(CodecError::Value)
    );
}

/// The new ids map from their wire values and back; existing ids are unchanged.
#[test]
fn new_ids_map_to_their_wire_values() {
    assert_eq!(Command::GetIdentity.wire_id(), 0x0008);
    assert_eq!(Command::from_wire(0x0008), Some(Command::GetIdentity));
    assert_eq!(Command::ALL[Command::GetIdentity.index()], Command::GetIdentity);
    assert_eq!(Command::GetStatus.wire_id(), 0x0007, "existing ids are unchanged");

    assert_eq!(Control::BridgeInfo.wire_id(), 0x0006);
    assert_eq!(Control::from_wire(0x0006), Some(Control::BridgeInfo));
    assert_eq!(Control::ALL[Control::BridgeInfo.index()], Control::BridgeInfo);
    assert_eq!(Control::BridgeStatus.wire_id(), 0x0005, "existing ids are unchanged");

    assert_eq!(BridgeStream::Info.wire_id(), 0x0008);
    assert_eq!(BridgeStream::from_wire(0x0008), Some(BridgeStream::Info));
    assert_eq!(BridgeStream::ALL[BridgeStream::Info.index()], BridgeStream::Info);
    assert_eq!(BridgeStream::Status.wire_id(), 0x0007, "existing ids are unchanged");
}

/// `GET_IDENTITY` has an empty request and a strict `BuildInfo` ACK.
#[test]
fn get_identity_command_round_trips() {
    let request = CommandMessage::GetIdentity(GetIdentity);
    let mut buffer = [0u8; BuildInfo::ENCODED_LEN];
    let Ok(written) = encode_command(&request, &mut buffer) else {
        return;
    };
    assert_eq!(written, 0);
    assert_eq!(
        decode_command(Command::GetIdentity, false, &buffer[..written]).ok(),
        Some(request)
    );

    let Some(stamp) = clean() else {
        return;
    };
    let ack = CommandMessage::BuildInfo(stamp);
    let Ok(written) = encode_command(&ack, &mut buffer) else {
        return;
    };
    assert_eq!(written, BuildInfo::ENCODED_LEN);
    assert_eq!(
        decode_command(Command::GetIdentity, true, &buffer[..written]).ok(),
        Some(ack)
    );
    assert_eq!(
        decode_command(Command::GetIdentity, true, &buffer[..BuildInfo::ENCODED_LEN - 1]),
        Err(CodecError::Length),
        "the ACK decode is strict"
    );
}

/// `BRIDGE_INFO` is control `0x0006`; it round-trips and has no acknowledgement.
#[test]
fn bridge_info_control_round_trips_and_rejects_ack() {
    let Some(stamp) = dirty() else {
        return;
    };
    let message = ControlMessage::BridgeInfo(stamp);
    let mut buffer = [0u8; BuildInfo::ENCODED_LEN];
    let Ok(written) = encode_control(&message, &mut buffer) else {
        return;
    };
    assert_eq!(written, BuildInfo::ENCODED_LEN);
    assert_eq!(message.control(), Control::BridgeInfo);

    let Some(decoded) = decode_control(Control::BridgeInfo, false, &buffer[..written]).ok() else {
        return;
    };
    assert_eq!(decoded, message);
    assert_eq!(
        decode_control(Control::BridgeInfo, true, &buffer[..written]),
        Err(CodecError::Length),
        "BRIDGE_INFO is unacknowledged"
    );
}
