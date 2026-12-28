# Identity on the wire: a build stamp on the Link Protocol and in the App Snapshot

ADR-0062 compiles a **Build Stamp** into the robot, the Bridge and the daemon. A
stamp on the boot log is enough for the operator standing at the board, but not
for the panel's Firmware page or the app's System section: those need the other
component's build, which means it has to cross the Link Protocol. Three questions
follow: what payload carries a stamp, which messages carry it in each direction,
and how the version behaves when a new message is added to a tree that is rebuilt
and reflashed together.

The payload is one fixed-size `BuildInfo`, the same for the robot and the Bridge;
the message and its direction name the component, so the payload carries neither a
component nor a format version. `GET_IDENTITY` (`0x0008`) reads the robot's stamp,
`BRIDGE_INFO` carries the Bridge's stamp to the robot (control) and to the daemon
(stream). The App Snapshot gains an `identity` object and the daemon serves the
same compiled stamp at `/version.json`. The change is **additive**, so the wire
minor moves to 2.2.0 and the major stays 2.

**Status:** accepted. `link-protocol` moves from 2.1.0 to 2.2.0, `PROTOCOL_MAJOR`
stays `2` and `PROTOCOL_MINOR` goes `1 → 2`. `Command::GetIdentity = 0x0008`,
`Control::BridgeInfo = 0x0006` and `BridgeStream::Info = 0x0008` are added; every
existing id and payload is unchanged, `BRIDGE_STATUS` stays 61 bytes at 1 Hz, and
there is no shim or dual-length decode. An old Bridge keeps forwarding frames at
major 2 and never emits `BRIDGE_INFO`; the panel and app read `—`, and the bench
test, not the runtime, is what forces the Bridge update. The App Boundary stays at
its current protocol version and the new `identity` field is additive and
optional.

**Considered Options**

- **A wire major bump.** Rejected. ADR-0030 and ADR-0040 classify a new id or an
  optional field as **minor**; only a payload-layout or header-semantics change is
  major. A major bump would also break the old Bridge: it re-stamps every
  forwarded frame with the major it was built with, so an old Bridge would stop
  forwarding rather than stay transparent.
- **A compatibility shim or a dual-length decoder.** Rejected. Nothing is
  ambiguous here — the new messages have new ids and the old ones do not move — so
  a shim would add a second lifecycle for no benefit.
- **Extending `BRIDGE_STATUS` with the stamp.** Rejected. Static identity would be
  repeated sixty times a minute; the 1 Hz snapshot's shape, delivery and freshness
  rules are settled (ADR-0042, ADR-0050), and the identity changes only when the
  firmware does.
- **Extending `HELLO_ACK` or adding a `DEVICE_INFO` control.** Rejected. `HELLO`
  is the session handshake, not an identity exchange, and the robot must not be
  asked to relay the Bridge's build. The Bridge originates its own stamp in both
  directions.
- **A robot-relayed Bridge identity.** Rejected. The Bridge already speaks to the
  daemon; a relayed copy would be a second path, a second freshness rule and a
  second failure mode.
- **A branch field in the payload.** Rejected for the reasons in ADR-0062: the
  commit and the dirty bit already name the build.
- **A separate app identity or an asset hash.** Rejected. The daemon embeds the
  app assets, so the app and the upload are one build; their identities cannot
  diverge.

**Decision**

*The `BuildInfo` payload.*

One fixed-size, `Copy` payload carries the build identity for both components. It
is the same payload in every message; the id and direction name whose build it is.

| offset | size | field | encoding |
|---|---|---|---|
| 0 | 1 | `flags` | bit 0 `DIRTY`; bit 1 `COMMIT_UNKNOWN`; every other bit reserved and zero |
| 1 | 4 | `build_unix` | seconds since the Unix epoch, little-endian |
| 5 | 3 | `version` | `major`, `minor`, `patch`, each `u8` |
| 8 | 8 | `commit` | eight ASCII hex characters; all-zero when `COMMIT_UNKNOWN` |

`ENCODED_LEN` is 16. Decoding is strict: any other length is a length error, an
ASCII-invalid commit is a value error, a reserved flag bit is a value error, and
the commit field must be all zero exactly when `COMMIT_UNKNOWN` is set. A
`COMMIT_UNKNOWN` stamp with a non-zero commit field is rejected, and a known stamp
must carry exactly eight ASCII hex characters. The version components come from
the package's `CARGO_PKG_VERSION_MAJOR`, `MINOR` and `PATCH`; a component that does
not fit `u8` is a build error, not a silent truncation. The commit is the
eight-character short form; the full commit stays in the boot log.

*The wire ids.*

| message | id | direction | delivery |
|---|---|---|---|
| `Command::GetIdentity` | `0x0008` | PC → robot | reliable; empty request, `BuildInfo` ACK |
| `Control::BridgeInfo` | `0x0006` | Bridge → robot | unacknowledged control frame |
| `BridgeStream::Info` | `0x0008` | Bridge → daemon | lossy, latest-wins stream |

`GET_IDENTITY` is one command in the existing reliable/at-most-once command class
and answers with the typed `BuildInfo` acknowledgement. `BRIDGE_INFO` is
unacknowledged, like `BRIDGE_STATUS`: the robot stores the latest copy and the
daemon coalesces the stream. The robot's `Stream` catalogue stays exactly six
entries at this point; the Bridge-originated ids live in the separate `BridgeStream` enum, so
`link-core`'s stream slots and `Stream::COUNT` stay robot-shaped. (ADR-0070 later added the
seventh robot stream `LOG` (`0x0014`); the Bridge ids remain outside `Stream`.)

*The Bridge stream band.*

The Bridge-originated stream ids are `0x0007` and `0x0008`:

| id | stream | payload |
|---|---|---|
| `0x0007` | `BRIDGE_STATUS` | the 61-byte status snapshot |
| `0x0008` | `BRIDGE_INFO` | the 16-byte build stamp |

This corrects the earlier note that the whole `0x0007–0x000F` range was free for
future core robot streams. The robot's core catalogue keeps the ids outside the
Bridge band; `Stream::from_wire` deliberately returns `None` for `0x0007` and
`0x0008`, and the remaining ids in the band stay free. ADR-0031's control list,
which ended at `0x0005`, is extended by `0x0006 BRIDGE_INFO`; its `0x0006+`
reserved note now starts at `0x0007`.

*`BRIDGE_STATUS` is unchanged.*

The Bridge Status payload stays exactly 61 bytes at 1 Hz. The static identity is
not repeated sixty times a minute; the 1 Hz snapshot keeps its shape, delivery
class and lease behaviour (ADR-0042, ADR-0050). `BRIDGE_INFO` is emitted at boot
and every 10 seconds, to both the robot (control) and the daemon (stream). It is
not a request/response and has no presence trigger, because the Bridge cannot see
the robot's Session. The repeat recovers a lost frame, a Bridge reset and a daemon
that connects late. A full Bridge ring drops the stream without affecting the
control frame.

*The version rule.*

The change is additive, so:

- `PROTOCOL_MAJOR` stays `2` and `PROTOCOL_MINOR` goes `1 → 2`;
- `link-protocol` goes `2.1.0 → 2.2.0`;
- every consumer's existing `version = "2"` requirement still resolves, so no
  manifest changes are needed for a minor bump;
- the crate/wire mirror test asserts the crate is `2.2.0` and the constants are
  `2`/`2`;
- there is no wire major bump, no compatibility shim and no dual-length decode.

The minor bump is chosen because the change is additive, not because old builds
are promised support. The Discovery Beacon and the `EXPH` preamble keep their
current versions and layouts; the Beacon's Link major remains 2.

*The old-Bridge behaviour.*

An old Bridge is tolerated at the runtime level. It forwards frames under the
`PROTOCOL_MAJOR` it was built with, which is still `2`, so a minor bump leaves it
transparent. It never originates `BRIDGE_INFO`, so the panel's Bridge rows and the
app's Bridge row read `—`. The runtime does not try to distinguish "old Bridge"
from "no Bridge": `—` is the only runtime signal, and the
[bench checklist](../agents/firmware-identity-bench.md) is the enforcement —
update the Wi-Fi firmware when the Bridge build tag is absent or does not match.
An old robot under a new daemon answers `GET_IDENTITY` with `UNKNOWN_ID`; the
daemon treats that as "no identity", not as a fatal error.

*The typed query ACK.*

The typed `GET_STATUS`, `GET_CATALOGUE` and `GET_IDENTITY` acknowledgements carry
the typed payload with **no status byte**, as ADR-0031's response layouts show.
Only the non-query commands use the generic status-byte-plus-result ACK that
ADR-0030 describes. The new `GET_IDENTITY` ACK is the `BuildInfo` bytes alone; a
status byte in front of them would make the length 17 and fail strict decode.

This was a latent `link-core` bug, fixed here: `ack_command` previously prepended
the status byte for every command, which no query response wanted. It now checks
`Command::is_query` and stores the result verbatim for the three queries, and the
robot-stub tests assert the `GET_IDENTITY` ACK length is exactly
`BuildInfo::ENCODED_LEN`. The framing matches ADR-0031 and the stubs; it is not a
new rule.

*The App Snapshot `identity`.*

The App Boundary's `snapshot` message gains an additive `identity` object:

```text
"identity": { "robot": <BuildIdentity|null>, "bridge": <BuildIdentity|null>, "relay": <BuildIdentity|null> }
```

Each component is a `BuildIdentity`-shaped object — `version {major, minor,
patch}`, `commit` (eight hex characters or `null`), `dirty`, `build_unix` — or
`null` when unknown. The Relay is the daemon together with the embedded app, so
its identity is the daemon's compiled stamp. The object does not include the
link-protocol version: that is a protocol fact, not a build identity.

- `robot` is filled by the daemon's bring-up `GET_IDENTITY`, after status and
  catalogue. It is one-shot per Session; an `UNKNOWN_ID` or a malformed reply
  yields `null` and is not retried until the Session is re-established. The value
  is a property of the running robot binary, so it survives a Boot Id change until
  a later answer replaces it.
- `bridge` is decoded from the `BRIDGE_INFO` stream. It is not counted as a robot
  frame for the stall timer and survives a Session close and a Boot Id change
  until the Bridge's next stamp replaces it.
- `relay` is always the daemon's own stamp.

The app keeps every component in its store and renders `—` for a `null`. The
daemon serves `/version.json` dynamically from the compiled stamp, with the same
strict headers the app boundary already sets, including `Cache-Control:
no-store`; it never writes a generated file into the app tree. The app fetches
`/version.json` with `no-store` for the connection screen and diagnostics, so a
stale Relay build is never shown across a daemon upgrade. A failed or absent
fetch leaves the row at `—` and never blocks a connection.

**Consequences**

- The panel's Firmware page names the robot's and the Bridge's builds; the app's
  System section names the robot, the Bridge and the Relay. Unknown values read
  `—` everywhere; no surface invents a version or a build time.
- The robot stores one extra 16-byte stamp beside the Bridge Status, with its own
  receipt counter and freshness. The Bridge repeats it every 10 s, so the panel
  waits one cadence plus margin (15 s) before calling it stale; reusing the 2 s
  Status window would mark a fresh identity stale immediately.
- The Bridge originates two small messages at boot and every 10 s. The added
  payload is 16 bytes per 10 s in each direction, 32 bytes in all, negligible
  against the 1 Hz status and the LiDAR cloud.
- The band's allocation lives in the separate `BridgeStream` enum and this ADR. A
  future Bridge stream takes the next free id in the band, not a robot stream id.
- An old Bridge is transparent but visibly silent: the runtime cannot tell it
  apart from an absent Bridge. That is a deliberate operator decision recorded in
  ADR-0062 and enforced by the bench case.
- The `link-core` `ack_command` fix is observable: the three query ACKs are their
  typed payloads at the wire, and a 17-byte `GET_IDENTITY` ACK is a length error.

**References**

- [ADR-0030](0030-link-protocol-envelope.md) — the frame, classes and delivery
  guarantees; the Bridge forwards without rejecting on version.
- [ADR-0031](0031-link-protocol-payloads.md) — the payload catalogue, the typed
  query responses and the control/stream id allocation.
- [ADR-0040](0040-repo-and-build-layout.md) — the workspace and version-mirror
  rules behind the 2.2.0 bump; an additive id is a minor bump.
- [ADR-0041](0041-reliability-mechanisms-in-protocol.md) — the reliable command
  class `GET_IDENTITY` uses.
- [ADR-0042](0042-bridge-telemetry.md) — the Bridge-originated `BRIDGE_STATUS`
  control/stream and its 1 Hz cadence.
- [ADR-0050](0050-network-identity.md) — the 61-byte Bridge Status layout and the
  Bridge's display-only identity; this ADR does not extend that payload.
- [ADR-0062](0062-build-identity-at-compile-time.md) — the compile-time stamp
  this payload carries and the no-branch decision.
- [Firmware identity bench and glass pass](../agents/firmware-identity-bench.md) —
  the manual cases for the 10 s cadence, the Bridge reset and the old-Bridge
  update.

**Open items**

- The bench and glass pass in the checklist is **pending/manual**. Nothing on this
  page claims it has run: the host suites cover the codecs, ids, link core, link
  state, page model, daemon and app seams, while the radio cadence, the real
  Bridge reset, the old-Bridge update and the glass remain unverified until the
  operator records the results sheet.
