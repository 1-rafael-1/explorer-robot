//! Build identities on the App Snapshot (ADR-0063).
//!
//! The Relay identity is always present; the robot identity arrives from `GET_IDENTITY` and the
//! Bridge identity from the `BRIDGE_INFO` stream. Both are retained across a robot Boot Id change
//! until replaced.

mod support;

use remote_daemon::{
    build_identity,
    relay::Relay,
    schema::{BuildIdentity, BuildVersion},
};
use support::{must, session_with_app, snapshot};

/// Builds a schema identity with one short commit and a dirty bit.
fn identity(commit: &str, dirty: bool) -> BuildIdentity {
    BuildIdentity {
        version: BuildVersion {
            major: 1,
            minor: 2,
            patch: 3,
        },
        commit: Some(commit.to_owned()),
        dirty,
        build_unix: 1_700_000_000,
    }
}

/// The first snapshot carries the Relay identity and no robot or Bridge identity yet.
#[test]
fn a_snapshot_carries_the_relay_identity_and_nulls_for_the_rest() {
    let mut relay = Relay::new();
    let app = session_with_app(&mut relay, 7, 0);

    let assembled = must(snapshot(&relay.poll(app, 0)), "snapshot");
    assert_eq!(
        assembled.identity.relay,
        Some(build_identity::identity()),
        "the Relay serves its own compiled stamp"
    );
    assert_eq!(assembled.identity.robot, None, "the robot has not answered yet");
    assert_eq!(assembled.identity.bridge, None, "the Bridge has not reported yet");
}

/// A robot identity reaches the snapshot and a later answer replaces it.
#[test]
fn a_robot_identity_reaches_the_snapshot_and_is_replaced() {
    let mut relay = Relay::new();
    let app = session_with_app(&mut relay, 7, 0);
    let _ = relay.poll(app, 0);

    let first = identity("abcdef12", false);
    relay.on_robot_identity(Some(first.clone()));
    let assembled = must(snapshot(&relay.poll(app, 10)), "snapshot after the first answer");
    assert_eq!(assembled.identity.robot, Some(first));

    let second = identity("01234567", true);
    relay.on_robot_identity(Some(second.clone()));
    let assembled = must(snapshot(&relay.poll(app, 20)), "snapshot after the replacement");
    assert_eq!(assembled.identity.robot, Some(second), "a later answer wins");
}

/// The robot identity survives a Boot Id change until it is explicitly cleared.
#[test]
fn a_robot_identity_survives_a_boot_id_change_until_cleared() {
    let mut relay = Relay::new();
    let app = session_with_app(&mut relay, 7, 0);
    let robot = identity("deadbeef", true);
    relay.on_robot_identity(Some(robot.clone()));
    let _ = relay.poll(app, 11);

    relay.session_up(8, 100);
    let assembled = must(snapshot(&relay.poll(app, 110)), "snapshot after the Boot Id change");
    assert_eq!(assembled.boot_id, Some(8));
    assert_eq!(
        assembled.identity.robot,
        Some(robot),
        "a build identity is not Session state"
    );

    relay.on_robot_identity(None);
    let assembled = must(snapshot(&relay.poll(app, 120)), "snapshot after an unknown answer");
    assert_eq!(
        assembled.identity.robot, None,
        "an old robot's UNKNOWN_ID clears the identity to null"
    );
    assert!(assembled.identity.relay.is_some(), "the Relay identity is unaffected");
}

/// A Bridge identity reaches the snapshot, replaces a prior value and survives a Boot Id change.
#[test]
fn a_bridge_identity_reaches_the_snapshot_and_survives_a_boot_id_change() {
    let mut relay = Relay::new();
    let app = session_with_app(&mut relay, 7, 0);
    let _ = relay.poll(app, 0);

    let first = identity("01234567", false);
    relay.on_bridge_identity(Some(first.clone()));
    let assembled = must(snapshot(&relay.poll(app, 10)), "snapshot after the first stamp");
    assert_eq!(assembled.identity.bridge, Some(first));

    let second = identity("89abcdef", true);
    relay.on_bridge_identity(Some(second.clone()));
    let assembled = must(snapshot(&relay.poll(app, 20)), "snapshot after the replacement");
    assert_eq!(assembled.identity.bridge, Some(second.clone()), "a later stamp wins");

    relay.session_up(8, 100);
    let assembled = must(snapshot(&relay.poll(app, 110)), "snapshot after the Boot Id change");
    assert_eq!(assembled.boot_id, Some(8));
    assert_eq!(
        assembled.identity.bridge,
        Some(second),
        "a Bridge build identity is not robot Session state"
    );
}
