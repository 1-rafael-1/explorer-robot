# Versioning

The deployed packages carry a manual version compiled into the **Build Stamp**
(ADR-0062), shown in the boot log, System Info and `GET_IDENTITY`. The commit is
authoritative and the version is a human label, but a change that ships without its
version bump is still a missed repository convention.

## Check before the final commit

1. List the deployed packages changed by the work (`git diff --name-only <base>...HEAD`).
2. Bump each changed package's manual version once for the feature, in the same
   feature commit (not once per ticket).
3. Let Cargo update the lockfile through a normal `cargo check` or build, and commit
   the manifest plus lockfile together.

| Changed paths | Manifest | Package |
| --- | --- | --- |
| `robot/` | `robot/Cargo.toml` | `explorer-robot` |
| `bridge/` | `bridge/Cargo.toml` | `bridge-firmware` |
| `remote/` (daemon, `bridge-net`, embedded app) | `remote/daemon/Cargo.toml` | `remote-daemon` |
| `robot/crates/link/link-protocol/` (wire change only) | `robot/crates/link/link-protocol/Cargo.toml` | `link-protocol` |

**Dependency rule (Bridge).** `bridge-firmware` compiles `robot/crates/link/link-protocol/` and
`remote/bridge-net/`. A change to either is a change to a compiled Bridge dependency and bumps
`bridge/Cargo.toml` even when `bridge/` itself is unchanged; this is the same path set the
Bridge's dirty check uses in `bridge/build.rs`. The wire contract is compiled into the Bridge
(envelope parser/encoder, ids, Bridge-relevant payloads and `PROTOCOL_MAJOR`, which the Bridge
re-stamps on forwarded frames), so a wire change is not outside the Bridge merely because the
Bridge does not interpret every payload. `build-support` is build-time only and does not trigger
a package bump.

`build-support` is host-only and stays at `0.0.0`. Internal workspace crates under
`robot/crates/` are not deployed identities, so they do not need a bump for a robot
feature unless their own manifest is later published.

## Which digit

- **Patch** (`0.2.1 -> 0.2.2`) — every feature or change increment in a deployed
  package under the current `0.2.x` practice. One bump per package per feature/PR.
- **Minor** (`0.1.0 -> 0.2.0`) — when the maintainer declares a new milestone or
  compatibility boundary.
- **`link-protocol`** — its major/minor are the wire version and follow
  ADR-0030/0040/0063: an additive wire id is a minor bump with the
  `PROTOCOL_MAJOR`/`PROTOCOL_MINOR` constants; a panel-only change leaves both
  unchanged.

Example: Attitude Zero Calibration changed the robot package, so `explorer-robot` moved
`0.2.1 -> 0.2.2` (commit `3c2cf49`).
