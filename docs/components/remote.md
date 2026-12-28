# Remote

The PC-side client: the `explorer-robot-remote-daemon` binary hosts the **Relay** and serves
the static web app, with the two bench stubs and the shared `bridge-net`
network edge in the same workspace. The daemon owns the **Session** and the
protocol; the app draws pixels. Nothing here is built for the robot's target.
There is still no packaged software or installer — the repository's `0.1.0`
release attaches hardware fabrication files and has no prebuilt software
binaries ([ADR-0069](../adr/0069-hardware-design-files-under-mit.md)): the operator
starts from a clone, and either installs the daemon for their own account with
`cargo install --path daemon --locked` (it then runs as
`explorer-robot-remote-daemon` from any directory, in a terminal or as a
manually started systemd user unit; see the
[daemon README](../../remote/daemon/README.md#installing-for-the-current-user))
or runs it through Cargo with the commands below.

## Build identity

Every deployed component compiles a **Build Stamp** (ADR-0062). The daemon prints
its own once at startup:

```text
explorer-robot-remote-daemon: version=<version> commit=<short commit> full=<full commit> dirty=<bool> build_unix=<n>
```

The stamp is baked in by `build.rs` through the shared `build-support` helper; the
daemon never reads git at runtime. Its dirty path set is `remote` (daemon,
`bridge-net`, the stubs and the embedded app) plus `robot/crates/link/link-protocol`,
so a dirty app or daemon marks the Relay but not the robot or the Bridge.

**The App Snapshot.** `snapshot.identity` is `{ robot, bridge, relay }`, each a
`BuildIdentity`-shaped object or `null` (ADR-0063). The daemon fills `robot` from
the one-shot `GET_IDENTITY` (`0x0008`) it sends after status and catalogue during
bring-up; an old robot's `UNKNOWN_ID` or a malformed reply yields `null`, not a
fatal error, and the query is not retried until the Session is re-established.
It fills `bridge` from the `BRIDGE_INFO` stream (`0x0008`), which is latest-wins
and not counted as a robot frame for the stall timer. `relay` is always the
daemon's own stamp, because the daemon embeds the app assets: the daemon and the
app are one build and their identities cannot diverge. Identities describe the
running binaries, so they survive a Boot Id change until a later value replaces
them.

**`/version.json`.** The daemon serves the same `schema::BuildIdentity` at
`/version.json`, built from the compiled stamp with the app's strict headers,
including `Cache-Control: no-store`. It never writes a generated file into the app
tree, so it works with the embedded app and with `--assets` alike. The app fetches
it with `no-store` for the connection screen and diagnostics; a failed or absent
fetch leaves the Relay row at `—` and never blocks a connection.

**The stubs.** `robot-stub` answers `GET_IDENTITY` with a fixed stamp and
`--identity clean|dirty|unknown` selects the form (unknown carries
`COMMIT_UNKNOWN` and no commit). `bridge-stub` emits `BRIDGE_INFO` with the same
`--identity` knob and `--info-interval <ms>` (default 10 000) sets the cadence.
The fixed stamps exercise the daemon and app identity paths on the host without a
robot or a Bridge.

See the [firmware identity bench and glass pass](../agents/firmware-identity-bench.md)
for the manual phone/glass pass; it is **pending/manual**.

## Prerequisites

- Rust stable **1.99.1** (the repository-root pin, which this workspace inherits) with `cargo`.
- On Linux, the `libudev` and `pkg-config` development packages, because
  `robot-stub` depends on `serialport`, which links `libudev`. CI installs the
  Debian/Ubuntu packages with:

  ```sh
  sudo apt-get update && sudo apt-get install -y libudev-dev pkg-config
  ```

- On macOS or Windows, `libudev` is not needed, but the workspace config pins
  the Linux host triple. Set `CARGO_BUILD_TARGET` to the host triple before
  building; see [ADR-0040](../../docs/adr/0040-repo-and-build-layout.md).

`libudev` and `pkg-config` are needed to build the whole workspace (and
therefore `robot-stub`). Installing only the daemon —
`cd remote && cargo install --path daemon --locked`, below — builds the
`remote-daemon` package and its dependencies, not `robot-stub`, so it does not
need either.

## The current-directory rule

Cargo merges `.cargo/config.toml` from the **current directory upward**. The
repository root sets the robot's `thumbv8m.main-none-eabihf` default, and the
host workspace's [`.cargo/config.toml`](../../remote/.cargo/config.toml)
overrides it with `x86_64-unknown-linux-gnu`. The override applies only when
the current directory is `remote/` or below.

Enter the workspace before running any host command:

```sh
cd remote
```

The wrong way is `cargo test --workspace --manifest-path remote/Cargo.toml`
from the repository root. Cargo discovers configuration from the working
directory, not from the manifest path, so that form still inherits the robot's
`thumbv8m.main-none-eabihf` target and fails to compile the host code (for
example `std` and `tokio`). Enter the workspace instead; see
[ADR-0040](../../docs/adr/0040-repo-and-build-layout.md).

## Test, build and run

Each command below assumes the repository root as the starting directory and
enters the `remote/` host workspace (`remote/Cargo.toml`). The workspace
members are `bridge-net`, `bridge-stub`, `remote-daemon` (the `daemon/`
package) and `robot-stub`; `app/` is a static folder, not a Cargo package. All
three commands build for `x86_64-unknown-linux-gnu`, the target set by
`remote/.cargo/config.toml`.

The shared `link-protocol` and `link-core` crates are root-workspace
members and are tested by the robot workspace's host tests, not by the command
below; the [remote README](../../remote/README.md) has those commands.

### Test the workspace

```sh
cd remote && cargo test --workspace
```

This compiles and runs every test in all four members: `bridge-net`'s Beacon,
preamble and version suites; `bridge-stub`'s Beacon, preamble, deny, traffic and
binary suites; `remote-daemon`'s unit tests and its app, Relay, token-store,
discovery, handshake and link suites; and `robot-stub`'s persona, fault-knob and
loopback suites. The first run compiles the whole workspace and takes several
minutes.

Expected output: one `Running …` block per test binary, each ending in
`test result: ok.` with `0 failed`, then the four `Doc-tests` blocks, and exit
0. The end-to-end suites to look for are `host_chain` (discovery → preamble →
`HELLO` → `/ws`) and `link_stub` (daemon link ↔ Bridge Stub); `config_store`
covers the token store. Timings vary by machine:

```text
     Running tests/host_chain.rs (target/x86_64-unknown-linux-gnu/debug/deps/host_chain-...)
test result: ok. 8 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 3.01s
...
   Doc-tests robot_stub
test result: ok. 0 passed; 0 failed; 0 ignored; 0 measured; 0 filtered out; finished in 0.00s
```

A non-zero exit, a `FAILED` line, or a compile error naming `thumbv8m` means the
command did not run from `remote/`.

### Build the workspace

```sh
cd remote && cargo build --workspace
```

Expected output: the crates compile and the run ends with exit 0:

```text
   Compiling remote-daemon v0.2.3 (remote/daemon)
    Finished `dev` profile [unoptimized + debuginfo] target(s) in ...
```

The host artifacts land under `remote/target/x86_64-unknown-linux-gnu/debug/`.
Nothing is produced for the robot, the Bridge or the Release profile.

### Run the daemon

Install it for the current user once, from `remote/` (this builds only the
daemon package, so the bench stubs' `libudev`/`pkg-config` prerequisite does not
apply):

```sh
cd remote && cargo install --path daemon --locked
```

That puts `explorer-robot-remote-daemon` in `~/.cargo/bin`, on `PATH`, so it
starts from any directory. Stop it with `Ctrl-C`:

```sh
explorer-robot-remote-daemon
```

It serves without opening a browser; `--open` opens the default browser at the
printed URL, and `--port` chooses the app port.

Or run it as a systemd **user** service instead of leaving a terminal open. The
unit is checked in at
[`remote/daemon/explorer-robot-remote-daemon.service`](../../remote/daemon/explorer-robot-remote-daemon.service)
and is started and stopped by hand — it is deliberately **not enabled at login**:

```sh
mkdir -p ~/.config/systemd/user
cp remote/daemon/explorer-robot-remote-daemon.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user start explorer-robot-remote-daemon
systemctl --user status explorer-robot-remote-daemon
```

The service keeps the loopback-only default and a fixed bookmarked URL,
`http://127.0.0.1:8765/`; its logs are in
`journalctl --user -u explorer-robot-remote-daemon`.
The [daemon README](../../remote/daemon/README.md#running-as-a-user-service) has
the install, upgrade and uninstall details. There is no token flag, and pairing
still happens in the app. Upgrade either path by re-running the install and
restarting (the unit with `systemctl --user restart explorer-robot-remote-daemon`), and
uninstall with `cargo uninstall remote-daemon`; the
[daemon README](../../remote/daemon/README.md#upgrading) has the details.

To work from the source checkout instead, print the flags without starting the
long-running process:

```sh
cd remote && cargo run -p remote-daemon -- --help
```

Expected output (exit 0):

```text
The remote explorer daemon: one JSON WebSocket for the app, raw TCP to the Bridge.

Usage: explorer-robot-remote-daemon [OPTIONS]

Options:
      --host <HOST>    Serve the app on this address instead of loopback [default: 127.0.0.1]
      --port <PORT>    Serve the app on this port; the default 8765 falls back to an ephemeral port when taken
      --open           Open the default browser at the served URL after startup
      --assets <PATH>  Serve the SPA from this folder instead of the embedded copy
      --serve-tests    Serve the browser test suite under tests/ (bench only)
      --config <PATH>  Use this config file instead of the per-user default
      --logs <ELF>     Decode Firmware Logs from the robot using this firmware ELF, writing them to stdout
      --verbose        Trace discovery and Session changes to stderr
  -h, --help           Print help
  -V, --version        Print version
```

To serve from the checkout, start the daemon and stop it with `Ctrl-C`:

```sh
cd remote && cargo run -p remote-daemon --
```

It prints the app URL and serves at `http://127.0.0.1:8765/` (or an ephemeral
port if 8765 is taken). It does not open a browser unless `--open` is given. The
installed binary was verified from a directory outside the clone: `GET /`
returned the embedded app and `GET /ws` completed a WebSocket upgrade; a real
browser launch was not exercised headlessly.

## Daemon flags

| flag | meaning |
|---|---|
| `--host <HOST>` | app bind address; default `127.0.0.1` (loopback only) |
| `--port <PORT>` | app port; default 8765, with an ephemeral fallback when taken |
| `--open` | open the default browser at the served URL after startup |
| `--assets <PATH>` | serve the SPA from disk instead of the embedded copy |
| `--serve-tests` | serve the browser bench suite under `tests/`; never a production surface |
| `--config <PATH>` | use this `config.toml` instead of the per-user default |
| `--logs <ELF>` | decode Firmware Logs from the matching firmware ELF; requests `LOG` and owns the Session headlessly |
| `--verbose` | trace discovery and Session changes to stderr |

`--logs <ELF>` is one path-valued flag: missing, unreadable, non-ELF or
`.defmt`-less input fails fast, decoded Firmware Logs and the two loss markers
(`!! firmware-logs dropped: N` and `!! log batch gap: seq A -> B`) go to
line-flushed stdout, and diagnostics, decode errors, `--verbose` traces and the
5 s no-log warning stay on stderr. The app may still attach, but `LOG` never
enters the Relay's stream slots or App Snapshot, and the Bridge's single-client
rule means the systemd user unit or another daemon must be stopped or given the
flag for a capture to connect. The
[daemon README](../../remote/daemon/README.md#capturing-firmware-logs---logs-)
has the flag reference and caveats, and the
[assembled-robot runbook](../operate.md#7-capture-firmware-logs-over-the-link-untethered)
has the end-to-end build, flash and capture recipe.

There is deliberately **no token flag**: a pairing secret is never accepted on
the command line, so it cannot land in shell history, process listings or
screenshots. The config store is the only token source. The
[daemon README](../../remote/daemon/README.md) documents the install, upgrade and
uninstall lifecycle, the network defaults, the app messages and the headless
Bridge Stub recipe.

## The Remote App

The app is the static SPA in `remote/app/`: vanilla ES modules and one `<canvas>`,
no bundler, no build step, no wasm and no third-party JavaScript. The Relay serves
it at `/` and the one JSON App Boundary at `/ws`; the app never parses the binary
wire. The full module map and test commands are in the
[app README](../../remote/app/README.md).

- **Connection and pairing.** The app derives `ws://<page-host>/ws` from the page
  origin. The server greets first; the app checks `hello.protocol` and greets
  back. Loopback needs no token; a LAN peer sends `auth` (stored) or `pair`
  (submitted) as the first frame. The twelve-character **Pairing Token** is kept
  in `sessionStorage` for the tab only, is never rendered back, and is cleared on
  **4401** or a robot `unauthorized`. The connection screen distinguishes
  searching, connecting, connected, no robots, pairing required, unauthorized,
  busy, setup mode and reconnecting; a rejected socket never leaves a
  half-rendered shell.
- **World Frame radar.** One canvas in the robot's World Frame (identity Pose in
  v1). Each scan pairs with the Pose at its own timestamp and the robot marker
  uses the newest Pose. Drag pans, tap picks, wheel/pinch zooms, and the camera
  cluster offers keyboard pan/zoom/center. The drawn footprint is the tap guard.
  The radar is the robot's map, not a second one.
- **Point-and-go.** A tap or the numeric form commits a **Target Point** with a
  bearing/distance preview; **Go** recomputes the legs from the current Pose and
  sends `rotate_by` only for a non-zero centidegree, then `drive_distance` at the
  fixed speeds (35 drive, 60 rotate). There is no clamp, cap, scan-age gate or
  beyond-range warning: the robot's drive protection owns obstacle safety. The
  completion Event, not the ACK, is the outcome; a `busy` drive leg is reported
  without a retry. Stop is always visible and context-sensitive.
- **Activity, Events and results.** The live Activity and the last terminal
  Result Report (or a Stopped card, or busy) all read the one store. Labels come
  from the Catalogue except Idle, Booting and Manual Drive. Events are on demand
  with an unread badge, replay from the snapshot after a reload, and a sequence
  gap or overflow marks an in-flight Volatile Command's outcome unknown.
- **Bridge status.** A header chip (station and RSSI bucket) and a Robot/Link
  panel (RSSI, channel, network, provisioning, setup open, link ready, UART/DMA/CRC and
  watchdog counters). The network row names the **Station Network** and shows the
  app's own unknown placeholder (`—`) when the Bridge reports none or only spaces; a
  non-text SSID arrives as the daemon's replacement characters. The app shows status
  only; it does not rotate the token or duplicate the panel's Link screen.
- **System build identity.** A System section in the Robot/Link panel renders the
  robot, Bridge and Relay builds from `snapshot.identity`, and the connection
  screen fetches `/version.json` with `no-store` for the Relay. Each row renders
  `—` when its identity is `null` and marks a dirty build; a Bridge Status that
  has stopped advancing hides the retained Bridge build rather than showing it as
  current. Reloading keeps the rows because the snapshot carries them.
- **Accessibility and phone.** Native controls, a visible 3 px focus ring,
  logical focus order, Escape closes overlays and cancels a preview, 34 px
  targets, and states labelled as well as coloured. One responsive shell: wide
  radar-first, compact status strip + radar + drive bar + tabbed sheet at
  `max-width: 900px` or `max-height: 520px`.

### The real-chain test

`tests/real.html` exercises the app modules against the real Relay and Bridge
Stub, not the fake socket. From the repository root:

```sh
.github/scripts/run_web_tests.sh     # app boot smoke + every static test page
.github/scripts/run_real_chain.sh    # real Relay + Bridge Stub, plus the `/` boot check
```

`run_real_chain.sh` builds `remote-daemon` and `bridge-stub`, starts the stub with
fast `motion`/`activity` Streams and scripted `obstacle`/`floor_drop`/
`procedure_completed` Events, writes a temporary config with the stub's
`bench-token`, starts the daemon at `--assets app --serve-tests --port 0`, waits for `GET /` and
the CSP header, then renders `tests/real.html`. The page asserts
discovery/Session/`connection.connected`, the App Snapshot, at least one Stream,
the scripted Events, the `rotate_by` and `drive_distance` ACKs, `stop_motion` and
the Stopped report, a second connection's snapshot/replayed Events/event cursor
and the Result Report reconstructed from the replayed `procedure_completed`
(`COAST_AND_AVOID`, stage `complete`), and `GET /` with the strict CSP. The runner
also asserts `data-boot="ok"` at `/`; the ADR-0039 `frame-ancestors 'none'` CSP
blocks the same check in a same-origin iframe. Because the page finishes over a
real WebSocket, the runner polls the page's `data-*` attribute with a
standard-library DevTools-pipe client (`chrome_wait.py`); `chrome --dump-dom`
dumps at the load event and is too early.

The real chain also pins the boundary the fake socket cannot: it found that the
planner's Stop sent `brake: 1` while the Relay's `stop_motion` schema requires a
boolean. The planner now sends `{ brake: true }`, and `tests/planner.html` asserts
the same shape. No Rust or schema changed.

## App serving and `--assets`

`GET /` serves the static SPA and `GET /ws` is the Relay's one versioned JSON
WebSocket boundary (ADR-0038, ADR-0039). The daemon embeds `remote/app/` at
compile time. During development, `--assets <path>` serves a folder from disk
instead, so an edit does not need a rebuild:

```sh
cd remote && cargo run -p remote-daemon -- --assets app
```

The browser suite under `tests/` contains a real-chain page that drives on load,
so it is served only with `--serve-tests`; a normal daemon (embedded or
`--assets`) never exposes it. `run_real_chain.sh` passes the flag.

The Remote App and its behaviour are described above. The headless Chrome suite
(the CI `web` job) serves the folder same-origin and runs the app boot smoke and
every static page (pure, state, radar, planner, fake socket, pairing, bridge and
accessibility); `run_real_chain.sh` adds the real Relay + Bridge Stub page and
the `/` boot check. See the [app README](../../remote/app/README.md) for the
module map and the test pages.

## Acceptance and known limits

The spec's acceptance is demonstrated by the suite above: connection and
pairing (fake socket), live state, Events and Activity (state/fake pages), the
World Frame radar (radar page), point-and-go and Stop (planner page and the real
chain ACKs), the reload that reconstructs the snapshot and the Result Report
from the replayed `procedure_completed` (real chain), Bridge status (bridge
page), the accessible layout (accessible page), and the real chain from
discovery through `/ws`. Still manual or provisional:

- The real-phone pinch and pan pass remains the one open acceptance item; the
  844×390 and 422 px checks are layout checks, not touch tests.
- The Firefox pass and the LAN run are manual; the headless gate is Chrome on
  loopback.
- The Relay's timers (2 s heartbeat, 5 s grace, 8 s backoff) are provisional until
  a real phone exercises them. On a real LAN the 3 s stall proved too strict to
  *tear down* on: at −78…−83 dBm the link black-holes for 10–30 s, so the daemon
  reports `reconnecting` at 3 s but keeps the socket and recovers in place,
  abandoning it only at `STALL_CAP` (60 s) or on a TCP error (ADR-0039).
- The test pages ship inside the embedded folder but are unlinked from the app and
  served only with `--serve-tests`; `tests/real.html` also refuses to drive unless
  the Session names the Bridge Stub.
- The fixed drive/rotate speeds, icon footprint and preview styling are
  bench-confirmable.

## What the daemon stores

- **Configuration directory.** `explorer-remote/config.toml` lives in the
  platform's per-user configuration directory. On Linux that is
  `$XDG_CONFIG_HOME/explorer-remote/config.toml`, or
  `~/.config/explorer-remote/config.toml` when `XDG_CONFIG_HOME` is unset. It
  is created mode `0600` on Unix and written atomically; `--config <PATH>`
  points at a different file.
- **Token store.** The file is the only token source. `default_token` is used
  for a manual `host:port` endpoint; `devices` maps a lower-case hex device id
  to `{ token, name }`; `last_endpoint` and `last_device` record the last
  choices. A discovered device uses only its own token, and an unpaired one is
  reported as `pairing_required`.
- **Pairing.** A **Pairing Token** is one 60-bit secret per robot, shown as
  twelve base32 characters (no `I`, `L`, `O` or `U`) in three groups of four on
  the robot panel's `Link` screen. The operator types it into the app once; the
  app's `pair` message stores it under the last device. The Bridge and the
  daemon prove knowledge of it with a mutual HMAC-SHA256 challenge-response
  before the first Link Protocol frame, so the token itself is never sent
  (ADR-0036, ADR-0037). Rotation is local from the panel and needs no reflash.

The Relay's stream and event retention is in memory only: a daemon restart is
honestly a fresh `snapshot`. Only the token, the last endpoint and the last
device id are persisted; nothing is recorded for replay.

## Bench-required steps

These need hardware or a person at the panel and were not verified on this
machine:

- discovering a real Bridge's Discovery Beacon and opening a Session to the
  real robot;
- reading the panel's Pairing Token, typing it into the app, and rotating it;
- running `robot-stub --port /dev/ttyUSB0` (or `/dev/ttyACM*`) against a real
  Bridge;
- Wi-Fi provisioning and Setup Mode;
- reading the Bridge panel's network row against a real Bridge (the fake socket and
  the Bridge Stub cover the rendering, not a live SSID).

The headless `bridge-stub` chain is covered by `run_real_chain.sh` above. The
stubs replace hardware but are still bench tools: see the
[robot-stub README](../../remote/robot-stub/README.md) and
[bridge-stub README](../../remote/bridge-stub/README.md), and the
[daemon README](../../remote/daemon/README.md#running-against-the-bridge-stub-headlessly)
for the headless daemon + Bridge Stub recipe. The [bench page](bench.md) owns
the harness, power and wiring.

## Common failures

| symptom | cause and fix |
|---|---|
| compile error naming `thumbv8m.main-none-eabihf`, or `std`/`tokio` missing | the command ran outside `remote/`; `cd remote` first |
| `libudev` or `pkg-config` not found while building `robot-stub` | install `libudev-dev` and `pkg-config` (Linux) |
| `GET /` answers 404 | the embedded app is missing, or `--assets` points at the wrong folder; check `remote/app/index.html` |
| `pairing_required` or `unauthorized` | the device has no stored token; pair from the panel (bench-required) |
| port 8765 in use | the daemon falls back to an ephemeral port; use the printed URL or `--port` |
| no robots discovered | broadcast is blocked, or the Bridge is in AP-only Setup Mode; use a manual `host:port` (bench-required) |

## Source material

- [remote README](../../remote/README.md) — the current-directory rule and the
  workspace commands.
- [remote-daemon README](../../remote/daemon/README.md) — the daemon flags, the
  config store and the network defaults.
- [app README](../../remote/app/README.md) — the static SPA and the `--assets`
  development override.
- [bridge-net README](../../remote/bridge-net/README.md) — the shared Beacon,
  preamble and ports.
- [robot-stub README](../../remote/robot-stub/README.md) and
  [bridge-stub README](../../remote/bridge-stub/README.md) — the bench personas.
- [link-protocol README](../../robot/crates/link/link-protocol/README.md) — the wire contract;
  [link-core README](../../robot/crates/link/link-core/README.md) — the core the Robot Stub
  runs.
- [CONTEXT.md](../../CONTEXT.md) — the glossary's Remote, Relay, Session and
  Pairing Token entries.

Owning decisions:

- [ADR-0036](../../docs/adr/0036-wifi-provisioning.md) — Wi-Fi provisioning, the
  credential record and the Pairing Token slot.
- [ADR-0037](../../docs/adr/0037-reachability-and-trust.md) — reachability and
  trust.
- [ADR-0038](../../docs/adr/0038-remote-app-boundary-and-rendering.md) — the app
  boundary.
- [ADR-0039](../../docs/adr/0039-remote-daemon-relay.md) — the daemon relay.
- [ADR-0040](../../docs/adr/0040-repo-and-build-layout.md) — the
  current-directory rule and the three workspaces.
- [ADR-0042](../../docs/adr/0042-bridge-telemetry.md) — Bridge Status and the
  daemon's `bridge` message.
- [ADR-0050](../../docs/adr/0050-network-identity.md) — the Station Network in the
  Bridge panel.
- [ADR-0062](../../docs/adr/0062-build-identity-at-compile-time.md) — the Build
  Stamp compiled into the daemon.
- [ADR-0063](../../docs/adr/0063-identity-on-the-wire.md) — `GET_IDENTITY`,
  `BRIDGE_INFO`, the snapshot `identity` and `/version.json`.
