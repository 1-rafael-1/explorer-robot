//! The Bridge Stub's fixed build identity: `BRIDGE_INFO` at boot and on the cadence, and the
//! simulated robot's `GET_IDENTITY` answer.

mod support;

use std::time::Duration;

use bridge_stub::{IdentityMode, Scenario};
use link_protocol::{BridgeStream, BuildInfoFlags, Class, Command, Status};
use support::{BenchError, command_build_info, stream_build_info};

/// The token the tests pair with.
const TOKEN: &[u8] = b"pairing-token-01";

/// The fixed stamp's version and build time the three modes share.
const STAMP_VERSION: (u8, u8, u8) = (0, 1, 0);
const STAMP_BUILD_UNIX: u32 = 1_700_000_000;
const STAMP_COMMIT: [u8; 8] = *b"abcdef12";

/// Returns the `BRIDGE_INFO` frames the client has observed.
fn info_frames(client: &support::Client) -> Vec<support::Observed> {
    client.frames_of(Class::Stream, BridgeStream::Info.wire_id())
}

/// The Bridge emits one `BRIDGE_INFO` at boot, before the interval elapses.
#[test]
fn bridge_info_is_emitted_at_boot() -> Result<(), BenchError> {
    let scenario = Scenario::new(TOKEN);
    let stub = support::start(&scenario)?;
    let (mut client, _) = support::accepted(stub.link_addr(), TOKEN)?;
    client.pump(Duration::from_millis(300))?;

    let info = info_frames(&client);
    assert_eq!(info.len(), 1, "exactly one BRIDGE_INFO is emitted at boot");
    let stamp = stream_build_info(&info[0].payload)?;
    assert_eq!(
        (stamp.version_major(), stamp.version_minor(), stamp.version_patch()),
        STAMP_VERSION
    );
    assert_eq!(stamp.build_unix(), STAMP_BUILD_UNIX);
    assert_eq!(stamp.commit().map(|commit| *commit.as_bytes()), Some(STAMP_COMMIT));
    assert!(
        !stamp.flags().contains(BuildInfoFlags::DIRTY),
        "the default identity is clean"
    );
    Ok(())
}

/// The Bridge repeats `BRIDGE_INFO` every `info_interval_ms`, with a fresh sequence.
#[test]
fn bridge_info_repeats_on_the_interval() -> Result<(), BenchError> {
    let mut scenario = Scenario::new(TOKEN);
    scenario.info_interval_ms = 100;
    let stub = support::start(&scenario)?;
    let (mut client, _) = support::accepted(stub.link_addr(), TOKEN)?;
    client.pump(Duration::from_millis(350))?;

    let info = info_frames(&client);
    assert!(
        info.len() >= 3,
        "a 100 ms interval delivers at least three stamps in 350 ms, got {}",
        info.len()
    );
    for (index, frame) in info.iter().enumerate() {
        assert_eq!(
            frame.seq,
            u16::try_from(index + 1).unwrap_or(u16::MAX),
            "the BRIDGE_INFO sequence is consecutive from one"
        );
    }
    Ok(())
}

/// Clean, dirty and unknown identities are all expressible without hardware.
#[test]
fn the_three_identity_modes_are_emitted() -> Result<(), BenchError> {
    for (mode, dirty, unknown) in [
        (IdentityMode::Clean, false, false),
        (IdentityMode::Dirty, true, false),
        (IdentityMode::Unknown, false, true),
    ] {
        let mut scenario = Scenario::new(TOKEN);
        scenario.build_identity = mode;
        let stub = support::start(&scenario)?;
        let (mut client, _) = support::accepted(stub.link_addr(), TOKEN)?;
        client.pump(Duration::from_millis(200))?;

        let info = info_frames(&client);
        assert_eq!(info.len(), 1, "{mode:?} emits one stamp at boot");
        let stamp = stream_build_info(&info[0].payload)?;
        assert_eq!(
            stamp.flags().contains(BuildInfoFlags::DIRTY),
            dirty,
            "{mode:?} dirty bit"
        );
        assert_eq!(
            stamp.flags().contains(BuildInfoFlags::COMMIT_UNKNOWN),
            unknown,
            "{mode:?} unknown bit"
        );
        if unknown {
            assert_eq!(stamp.commit(), None, "{mode:?} invents no commit");
        } else {
            assert_eq!(
                stamp.commit().map(|commit| *commit.as_bytes()),
                Some(STAMP_COMMIT),
                "{mode:?} names its commit"
            );
        }
    }
    Ok(())
}

/// The simulated robot answers `GET_IDENTITY` with the same fixed stamp.
#[test]
fn get_identity_is_answered_with_the_build_stamp() -> Result<(), BenchError> {
    let mut scenario = Scenario::new(TOKEN);
    scenario.build_identity = IdentityMode::Dirty;
    let stub = support::start(&scenario)?;
    let (mut client, _) = support::accepted(stub.link_addr(), TOKEN)?;

    client.send_get_identity(1)?;
    client.pump(Duration::from_millis(300))?;

    let replies = client.frames_of(Class::Command, Command::GetIdentity.wire_id());
    assert_eq!(replies.len(), 1, "exactly one GET_IDENTITY ACK");
    let stamp = command_build_info(&replies[0].payload)?;
    assert!(stamp.flags().contains(BuildInfoFlags::DIRTY));
    assert_eq!(stamp.commit().map(|commit| *commit.as_bytes()), Some(STAMP_COMMIT));
    Ok(())
}

/// An explicit `command_acks` entry keeps the old robot's generic status ACK.
#[test]
fn an_explicit_command_ack_keeps_the_generic_status() -> Result<(), BenchError> {
    let mut scenario = Scenario::new(TOKEN);
    scenario.traffic.command_acks = vec![(Command::GetIdentity, Status::UnknownId)];
    let stub = support::start(&scenario)?;
    let (mut client, _) = support::accepted(stub.link_addr(), TOKEN)?;

    client.send_get_identity(1)?;
    client.pump(Duration::from_millis(300))?;

    let replies = client.frames_of(Class::Command, Command::GetIdentity.wire_id());
    assert_eq!(replies.len(), 1, "exactly one GET_IDENTITY ACK");
    assert_eq!(
        replies[0].payload,
        vec![Status::UnknownId.bits()],
        "the old robot's status-only UNKNOWN_ID answer is still scriptable"
    );
    Ok(())
}
