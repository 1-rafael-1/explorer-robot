# Firmware identity bench and glass pass

How an operator accepts the firmware-identity feature on the real robot, the
Bridge, the panel and the phone app. The host seams (codecs, link core, link
state, panel model, daemon, app) are covered by the automated suites; this page
is the manual pass for the parts with no host harness: the compiled stamps, the
10 s `BRIDGE_INFO` radio cadence, the Bridge reset, the old-Bridge minor bump,
the panel glass and the real phone.

The build-identity decisions are in [ADR-0062](../adr/0062-build-identity-at-compile-time.md)
and [ADR-0063](../adr/0063-identity-on-the-wire.md).

## What the feature promises

- The robot, the Bridge and the daemon each compile a **Build Identity** into
  their binary: manual version, short commit, dirty flag and build time. There
  is no branch.
- The identity survives a power cycle because it is compiled in, never stored in
  flash.
- A branch switch with identical sources changes the commit; an uncommitted edit
  sets the dirty flag.
- The panel's **Firmware** page names the robot and the Bridge; the app's
  **System** section names the robot, the Bridge and the relay (daemon + embedded
  app).
- Anything unknown reads `—` in the app and the model; the panel's ASCII font
  draws the same marker as a hyphen (`-`). Never a fake version.

## Preflight (host)

Run from the repository root before flashing:

```sh
cargo +nightly fmt --all -- --check
cargo check --workspace
cargo clippy --workspace --target thumbv8m.main-none-eabihf --no-deps -- -D warnings
cargo test --manifest-path build-support/Cargo.toml --target x86_64-unknown-linux-gnu
cargo clippy --manifest-path build-support/Cargo.toml --target x86_64-unknown-linux-gnu --all-targets -- -D warnings
cargo test -p link-protocol --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p link-core --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p link-state --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p touch-ui --features std --target x86_64-unknown-linux-gnu --tests
(cd bridge && cargo check)
(cd bridge && cargo test -p bridge-core --features std --target x86_64-unknown-linux-gnu --tests)
(cd remote && cargo test --workspace)
.github/scripts/run_web_tests.sh
.github/scripts/run_real_chain.sh
```

Every command must pass before the hardware pass. Note the commit the tree is
on (`git rev-parse --short=8 HEAD`) on the results sheet.

## Safety and setup

- Use a ≥ 2 A supply for the robot board (the boot identity path does not move
  the motors, but the panel and the drive still draw).
- Keep the Bridge's data partition intact when flashing; only the app changes.
  `espflash erase-flash` is not needed for this pass.
- Two branches with **identical sources** are needed for the commit case. Create
  the second commit without changing the tree:

  ```sh
  git switch -c bench-a
  git switch -c bench-b
  git commit --allow-empty -m "Bench B: identical sources, new commit"
  ```

  `bench-a` and `bench-b` have the same tree and different commits, which is
  exactly what the stamp must distinguish.

## Case 1 — Build A names itself

1. On `bench-a`, build and flash the robot, the Bridge and start the daemon.
   The daemon is headless by default: open the printed URL, or start it with
   `--open` to launch the browser.
2. Read the robot boot log: it must print
   `explorer-robot v<version> booting... commit=<full commit> dirty=<bool> build_unix_seconds=<n>`.
   Copy the full commit.
3. Read the Bridge boot log: it must print
   `bridge build: version=<version> commit=<full commit> dirty=<bool> built_unix=<n>`.
4. Read the daemon startup log: it must print
   `explorer-robot-remote-daemon: version=<version> commit=<short commit> full=<full commit> dirty=<bool> build_unix=<n>`.
5. On the panel, **Main Menu → System Info → Firmware**: the Robot rows name A's
   version, commit, dirty state and build time; the Link ver row reads `2.2`; the
   Bridge rows name the Bridge's build.
6. In the phone app, open **Robot / Link → System**: the Robot, Bridge and Relay
   rows name A's builds. Refresh the page; the rows survive the reload.

Pass when every surface names the same commit A. Fail if any surface invents a
version, shows a branch, or disagrees with the boot log.

## Case 2 — Commit B after an identical-source branch switch

1. Switch to `bench-b`, rebuild and reflash the robot.
2. Confirm the boot log, the panel Firmware page and the app Robot row now name
   B's new commit. The version is unchanged; only the commit (and build time)
   moved.
3. Power-cycle the robot. Confirm both still name B: the identity is compiled in
   and survives the reboot.

**If the robot was built without git** (a checkout copy with no `.git`, or
`GIT_CEILING_DIRECTORIES` pointing at the repository root before the build), the
build still succeeds and the commit reads `unknown`; the panel and app read `—`
for the commit. Confirm that is what you see, and that the boot log still prints
the real build time.

## Case 3 — Per-package dirty state

Make a **real** tracked edit (append a line; do not just `touch`), then rebuild
only the package under test and revert the edit afterwards.

1. **Robot:** edit a file under `robot/` and rebuild the robot firmware. The boot
   log, panel Firmware Robot rows and app Robot row report `dirty`. The Bridge
   and relay rows must not report dirty.
2. **Bridge:** edit a file under `bridge/` and rebuild the Bridge. Its boot log,
   panel Bridge rows and app Bridge row report `dirty`. The robot and relay rows
   must not.
3. **Daemon/app:** edit a file under `remote/` (including `remote/app`) and
   rebuild the daemon. `GET /version.json`, the app Relay row and the startup log
   report `dirty`. The robot and Bridge rows must not.
4. **Unrelated path:** edit only a `docs/` file and rebuild the robot. The robot
   must stay clean: a dirty docs/app/unrelated path does not mark the firmware.
5. **Shared crate:** edit `robot/crates/link/link-protocol/` and rebuild the
   robot and the daemon. Both must report `dirty`; the shared crate is in both
   path sets.

Pass when exactly the package (and the packages that link the shared crate)
reports dirty.

## Case 4 — Bridge identity, reset and absence

1. With the Bridge updated, the panel Firmware page and the app Bridge row name
   the Bridge build within 10 s of boot.
2. **Reset** the Bridge (its reset button or power cycle). Within one 10 s
   cadence the Bridge build returns; the robot build is unaffected.
3. **Unplug** the Bridge. After the identity's freshness window (15 s) the panel
   and app show `—` for the Bridge build, not the last build. Replug it and
   confirm the build returns within 10 s.
4. Confirm the existing **Link** screen is unchanged: five info rows, three
   actions, three result lines, 238 of 240 px used. Firmware identity belongs on
   the Firmware page, not the Link screen.

## Case 5 — Old Bridge under the minor bump

This is the case that forces the Wi-Fi firmware update: the wire minor moved to
2.2.0, but the Bridge forwards frames with the major (`2`) it was built with, so
an old Bridge stays transparent.

1. Flash the **Bridge** from `main` (before this branch) and leave the robot and
   daemon on this branch.
2. Confirm the link still works: HELLO, streams and commands all pass through
   the old Bridge under the minor bump.
3. Confirm the panel Firmware page and the app Bridge row read `—` for the
   Bridge build. The old Bridge never emits `BRIDGE_INFO`, which is the expected
   and only runtime signal.
4. **Bench-test instruction:** when the Bridge row reads `—`, stop and update the
   Wi-Fi firmware — flash `bridge/` from this branch. Confirm the Bridge build
   tag then appears. Do not ship a mismatched Bridge. The runtime does not try to
   distinguish "old Bridge" from "no Bridge"; the bench is the enforcement.

## Case 6 — Glass pass

Open every new page and check it is legible, fits without scrolling, and returns
to the right parent:

- **System Info** is a section list: Firmware, Power, Calibration, Runtime,
  Sensors. Back returns to the Main Menu.
- **Firmware** (9 rows): robot version/commit/state/built, Link ver, Bridge
  version/commit/state/built. Back → System Info.
- **Power** (5 rows): battery, pack, rail, compensation factor, sample age. Back
  → System Info.
- **Calibration** submenu: Motor Cal, Motor Curve, Distance, DMP. Back → System
  Info. Each page: Back → the Calibration submenu.
  - **Motor Cal:** status, record version, run id, floor, scale,
    measured/nominal, four per-leg breakaways.
  - **Motor Curve:** counts and per-mille corrections tables at 40/60/80/100 %
    for the four Test Legs, plus the floor/scale footer.
  - **Distance:** status, counts/cm, counts/sprocket rev, measured/nominal,
    record version.
  - **DMP:** status, snapshot version, the nine bias words.
- **Runtime** (5 rows): uptime, reset cause, version, commit, Link ver. Power-cycle
  and confirm the reset cause names the cycle.
- **Sensors** (5 rows): LiDAR, RF pair, RF front, RF rear, IMU. The IMU reads `—`
  (no lifecycle accessor yet).

No detail page may scroll. A page that would overflow is split, not made
scrollable. The unknown marker is `—` in the model/app and a hyphen on the glass;
confirm it is legible and does not read as a real value.

## Case 7 — Phone app agrees

1. Open the app on a real phone (not just the desktop browser).
2. **Robot / Link → System** must agree with the panel: the Robot and Bridge rows
   name the same builds, and the Relay row names the daemon/app build.
3. Reload the page; the System section survives because the snapshot carries the
   identity.
4. Before pairing, the connection screen shows the Relay build (fetched from
   `/version.json` with `no-store`).
5. Kill the Bridge: the Bridge row reads `—`; the Robot and Relay rows remain.

## Results sheet

Record one line per case so the next operator can repeat it.

| Date | Robot commit | Bridge commit | Daemon commit | Case | Pass/Fail | Notes |
|---|---|---|---|---|---|---|
|  |  |  |  | 1 Build A |  |  |
|  |  |  |  | 2 Build B + power cycle |  |  |
|  |  |  |  | 3 per-package dirty |  |  |
|  |  |  |  | 4 Bridge reset/unplug |  |  |
|  |  |  |  | 5 old Bridge / update |  |  |
|  |  |  |  | 6 glass |  |  |
|  |  |  |  | 7 phone app |  |  |

Any failure should be diagnosed before the ADRs and component docs (ticket 12)
record the implementation as verified.
