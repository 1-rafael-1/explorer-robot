//! The robot stub's fixed build identity: clean, dirty and unknown stamps answered as a typed
//! `BuildInfo` ACK.

mod support;

use link_protocol::{
    BuildInfo, BuildInfoFlags, Class, Command, CommandMessage, Flags,
    codec::{PayloadCodec, decode_command},
};
use robot_stub::{Config, IdentityMode, Persona};
use support::Bench;

/// The Boot Id the stub mints for this powered link period.
const BOOT_ID: u32 = 0x0BAD_C0DE;

/// The fixed stamp's version and build time the three modes share.
const STAMP_VERSION: (u8, u8, u8) = (0, 1, 0);
const STAMP_BUILD_UNIX: u32 = 1_700_000_000;
const STAMP_COMMIT: [u8; 8] = *b"abcdef12";

/// Drives one `GET_IDENTITY` through the stub in `mode` and returns the decoded ACK.
fn serve_identity(mode: IdentityMode) -> BuildInfo {
    let mut bench = Bench::new(Config::default(), BOOT_ID, Persona::Baseline);
    bench.stub.set_identity(mode);
    bench.run_until(100);

    bench.peer.send_get_identity(1);
    bench.step_now();

    let frames = bench
        .peer
        .frames_of(Class::Command, Command::GetIdentity.wire_id(), None, bench.at());
    assert_eq!(frames.len(), 1, "exactly one GET_IDENTITY ACK is sent");
    let frame = frames[0];
    assert!(frame.flags.contains(Flags::IS_ACK), "the reply is an acknowledgement");
    assert_eq!(frame.seq, 1, "the ACK mirrors the request's sequence");
    assert_eq!(
        frame.payload.len(),
        BuildInfo::ENCODED_LEN,
        "the typed ACK carries the bare BuildInfo payload, without a status byte"
    );

    let Ok(CommandMessage::BuildInfo(info)) = decode_command(Command::GetIdentity, true, &frame.payload) else {
        assert_eq!(0, usize::MAX, "the ACK decodes as a typed BuildInfo");
        std::process::abort();
    };
    info
}

/// A clean build names its version, commit and build time with no dirty or unknown flag.
#[test]
fn a_clean_identity_is_a_typed_build_info_ack() {
    let info = serve_identity(IdentityMode::Clean);

    assert_eq!(
        (info.version_major(), info.version_minor(), info.version_patch()),
        STAMP_VERSION
    );
    assert_eq!(info.build_unix(), STAMP_BUILD_UNIX);
    assert_eq!(info.commit().map(|commit| *commit.as_bytes()), Some(STAMP_COMMIT));
    assert!(
        !info.flags().contains(BuildInfoFlags::DIRTY),
        "a clean build is not dirty"
    );
    assert!(
        !info.flags().contains(BuildInfoFlags::COMMIT_UNKNOWN),
        "a clean build knows its commit"
    );
}

/// A dirty build carries the same commit with the dirty bit set.
#[test]
fn a_dirty_identity_sets_the_dirty_flag() {
    let info = serve_identity(IdentityMode::Dirty);

    assert_eq!(
        (info.version_major(), info.version_minor(), info.version_patch()),
        STAMP_VERSION
    );
    assert_eq!(info.build_unix(), STAMP_BUILD_UNIX);
    assert_eq!(info.commit().map(|commit| *commit.as_bytes()), Some(STAMP_COMMIT));
    assert!(
        info.flags().contains(BuildInfoFlags::DIRTY),
        "a dirty build sets the dirty bit"
    );
    assert!(
        !info.flags().contains(BuildInfoFlags::COMMIT_UNKNOWN),
        "a dirty build still knows its commit"
    );
}

/// An unknown build has a `null` commit, `COMMIT_UNKNOWN` set and the dirty bit clear.
#[test]
fn an_unknown_identity_has_no_commit() {
    let info = serve_identity(IdentityMode::Unknown);

    assert_eq!(
        (info.version_major(), info.version_minor(), info.version_patch()),
        STAMP_VERSION
    );
    assert_eq!(info.build_unix(), STAMP_BUILD_UNIX);
    assert_eq!(info.commit(), None, "an unknown build invents no commit");
    assert!(
        info.flags().contains(BuildInfoFlags::COMMIT_UNKNOWN),
        "an unknown build sets COMMIT_UNKNOWN"
    );
    assert!(
        !info.flags().contains(BuildInfoFlags::DIRTY),
        "an unknown build is not dirty"
    );
}

/// The typed `BuildInfo` ACK encodes exactly the payload the stamp decodes back to.
#[test]
fn the_ack_round_trips_through_the_codec() {
    let info = serve_identity(IdentityMode::Clean);
    let mut payload = [0u8; BuildInfo::ENCODED_LEN];
    let Ok(len) = info.encode_into(&mut payload) else {
        assert_eq!(0, usize::MAX, "the stamp encodes");
        std::process::abort();
    };
    assert_eq!(len, BuildInfo::ENCODED_LEN);
    assert_eq!(
        BuildInfo::decode(&payload[..len]).map(|decoded| decoded == info),
        Ok(true)
    );
}
