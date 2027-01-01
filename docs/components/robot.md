# Robot

The robot firmware: the `explorer-robot` package on the RP2350B, covering the
drive subsystem, LiDAR perception, the panel UI and the robot side of the Link
Protocol (the `LinkCore` in [link-core](../../robot/crates/link/link-core/README.md)).

The firmware package's manifest is `robot/Cargo.toml`; the root `Cargo.toml` is
a virtual workspace manifest that lists `robot` and its crates as members.

The panel's **Link screen** has five info rows: Bridge presence and Peer, RSSI and
Channel, Station and Setup, the **Bridge Status** freshness (`No status` /
`Fresh` / `Stale`), and a full-width `Network` row naming the **Station Network**
(`Network: --` when the Bridge reports none). The row text and layout are
host-tested; confirming the rendered glass and the actions below the block is
**bench-required**.

**The Display.** The panel's 320×240 landscape ST7789 Display is backed by a
4-bit indexed framebuffer: 38,400 B of palette indices (two pixels per byte,
high nibble the even pixel, 160 B per row) with a 2,048 B static expansion
chunk beside it, replacing the former 153,600 B RGB565 frame. `Panel::new`
takes both statics once; `st7789-async`'s `IndexedSt7789` draws through the
generic `DrawTarget<Color = Rgb565>` using the `touch-ui` 16-entry **Palette**,
and `Panel::flush` expands the frame in 2,048-byte chunks (512 indexed bytes
per write, 75 writes per frame) to the same big-endian RGB565 wire stream with
one address window and one `RAMWR`. The render/flush seam and Touch UI model
are unchanged; see [ADR-0072](../adr/0072-4bit-indexed-tft-framebuffer.md).

Run every command on this page from the **repository root**. Cargo discovers
`.cargo/config.toml` from the current directory upward, and the root file sets
both the `thumbv8m.main-none-eabihf` default target and the `probe-rs` runner.
Do not run a robot build from `remote/`, and do not use `--manifest-path` to
reach the robot workspace from another directory: neither changes the config
Cargo reads, so the host workspace's target would apply instead. The three
workspaces and their build targets are described in
[ADR-0040](../../docs/adr/0040-repo-and-build-layout.md).

**Not packaged.** There is no published robot binary, OTA update or installer;
the repository's `0.1.0` release attaches hardware fabrication files and has no
prebuilt software binaries
([ADR-0069](../adr/0069-hardware-design-files-under-mit.md)). The operator path is
a clone, the pinned toolchain and `probe-rs`; the firmware is built from source
and flashed over SWD.

## Build identity and System Info

The firmware compiles a **Build Stamp** into the binary (ADR-0062): the package
version, the full and short commit, a dirty flag and the build time, with no
branch. The boot log prints it once:

```text
explorer-robot v<version> booting... commit=<full commit> dirty=<bool> build_unix_seconds=<n>
```

The stamp is never written to flash: a power cycle keeps it, and it cannot be
lost with or confused for calibration storage. A git-less build still starts: the
commit reads `unknown`, the commit-unknown flag is set and the dirty flag is
clear. The robot's own stamp is always present; the Bridge's is only present while
a fresh `BRIDGE_INFO` is in hand. Bump the robot package version in `robot/Cargo.toml`
when `robot/` changes; see [`docs/agents/versioning.md`](../agents/versioning.md).

**The Link side.** `link-core` stores the latest Bridge stamp from the
unacknowledged `BRIDGE_INFO` control (`0x0006`) beside the Bridge Status, and
publishes it into **Link State** through `LinkCore::bridge_identity()` and
`bridge_identity_updates()`. The update counter advances on every accepted stamp,
including a byte-identical repeat, so the Link Task can refresh the received-at
time on the Bridge's 10 s cadence. Link State rates the identity stale after
`BRIDGE_IDENTITY_STALE_AFTER_MS = 15_000` (one cadence plus margin), not the 2 s
Status window, and the panel drops a stale or absent identity rather than showing
the last Bridge build as current. `GET_IDENTITY` (`0x0008`) is answered with the
typed `BuildInfo` ACK: the 16 payload bytes and no status byte, as ADR-0031's
query responses specify.

**The System Info pages.** `Screen::SystemInfo` is a section list — Firmware,
Power, Calibration, Runtime, Sensors — and `Calibration` opens a nested submenu
of Motor Cal, Motor Curve, Distance, DMP, Attitude and Drive Tuning. Each
detail entry is a full, non-scrolling page: 12 rows at an 11-pixel pitch
(`INFO_PAGE_ROWS`, `INFO_PAGE_ROW_H`) with a 96-pixel label column. Firmware 9
rows; Power, Runtime and Sensors 5; Attitude 3; Motor Cal 8; Distance 10;
Motor Curve, DMP and Drive Tuning 12.
The Distance page shows separate Forward and Reverse counts/cm, counts/rev,
measured status and applied Direction Speed Trim, and reports overall Distance
`Loaded` only when both directions are measured; Motor Cal keeps motor-only
rows. The Drive Tuning page shows its calibration status, the applied source
(`Record`, `Defaults` or `Stale motor`), the record version/run id, the source
motor run id and floor, and the applied stillness, stop, motion-onset and
heading gains. `InfoPage` and `InfoRow`
are pure builders in `touch-ui`; the rows are built on demand from the `Copy`
`SystemInfo` snapshot and are never retained. Every unread value renders `—`
(the ASCII font draws a hyphen on the glass).

`read_system_info` (`robot/src/task/ui/mod.rs`) gathers the snapshot once per UI
tick in the documented lock order: the power accessor first, then
`CALIBRATION_STATE`, then the independent link snapshot, then the independent
boot, LiDAR and rangefinder leaves. No lock is held across an await. It maps the
compiled stamp and the retained link snapshot, drops the Bridge identity when it
is absent or stale, and reads the link-protocol version from the compiled
constants (`3.0`).

**The `BootInfo` leaf.** `system/state/boot.rs` reads the `POWMAN` reset-cause
flags once at startup into a compact flag bag (power-on, brown-out, glitch,
debugger, RUN, watchdog, rescue) and exposes it lock-free. `Runtime` reduces the
flags to one reset cause by precedence; the `telemetry_logs` feature still logs
the raw flags at boot. The leaf is read-only after startup.

**The motor-enable leaf.** `system/state/motor_enable.rs` publishes the motor
driver's applied enable state (`Standby` or `Enabled`) as an independent
lock-free leaf. The motor driver task is the sole writer: it publishes `Enabled`
after it enables the standby pin at boot and publishes the applied state after
every `SetAllDriversEnable` command. The drive dispatch, calibration tasks and
bench routines read this leaf through the shared motor-driver wake/disable
helpers instead of keeping a private copy; a movement action wakes the drivers
only from `Standby` (and waits the 100 ms wake delay only then), and an explicit
`Standby` action stops and disables them only from `Enabled`.

**The calibration summary.** `CalibrationState` retains a `CalibrationSummary`
leaf (record format version, run id, floor, per-leg breakaways, the four powers'
counts and corrections, both direction scales and measured flags with their
derived Direction Speed Trim, the nine DMP bias words, the Attitude Zero
record version/pitch/roll, and the Drive Tuning record identity, applied source
and resolved values). The Motor Calibration record is format version 5: it
always carries the motor curve, raw measurements, both direction scales and a
non-zero Calibration Run Id; version 4 and curve-less records are rejected as
not calibrated and never migrated. A distance-scale save preserves the curve,
raw measurements, run id and the other direction, and updates the scales and
derived trim immediately after flash confirmation. The summary is built once at
boot load and again when a save lands, so the UI tick copies it and never reads
flash. The motor driver applies the trim on normal `SetTracks` (`TRIMMED`) and
skips it on the motor-only path (`MOTOR_ONLY`); the raw policy (`RAW`) bypasses
both.

**Drive Tuning record and runtime tuning.** The per-robot **Drive Tuning**
record lives under its own `DriveTuning` flash key as a versioned, checksummed
70-byte payload (format version 2): a non-zero Calibration Run Id, the non-zero
source Motor Calibration Run Id and source floor, fourteen calibrated `f32`
fields and a CRC. Version 2 keeps the layout and fields of version 1 but changes
the provenance of the stillness thresholds and heading gains (static lower
bound covered by the landing-like forward stop's settle as the primary input
and the moderate-effort brake and step post-motion Braked Rest windows as
supplementary, heading bursts excluded and motion-contaminated windows rejected;
operating-speed heading bursts with a bias-tolerant signed-slope plant and
forward-then-reverse verification), so a version 1 record is rejected
rather than silently loaded and the robot falls back to the compiled defaults
until Drive Tuning is re-run. Boot loads it after the Motor Calibration query and resolves
it through `drive_core::drive_tuning::resolve_drive_tuning` against the loaded
motor run id and floor; the applied `DriveTuning` is stored in
`CalibrationState` and passed through `Intent::new_with_tuning` at every drive
intent construction site (`DriveDistance`, `DriveContinuous`, `RotateExact`,
`Brake`, `Coast`, `Idle`). A missing, corrupt or stale record (its source motor
run differs from the loaded run) falls back to the compiled `tuning.rs`
defaults with the loaded floor's step ladder, reports `Missing`, and shows
`Applied: Defaults` or `Stale motor`; it never blocks boot or motion. The
record excludes floor-dependent distance scales, per-floor tables, stored
stop/deceleration profiles, accelerometer calibration and fixed geometry.

**Drive Tuning Calibration procedure.** `Calibrate` lists a hands-on,
panel-only `Drive Tuning` entry (titled **Drive Tuning Calibration**) after the
distance calibrations. It has no wire `ProcedureId`, no Remote Catalogue entry
and no Link Protocol, Bridge or Remote change; like Attitude Zero, its
`CalibrationDataLoaded` boot event is not forwarded on the wire. It requires a
loaded Motor Calibration Curve and both measured Directional Distance Scales
and fails fast with a clear reason without them. On a reference surface, under
the one Active Claim, with the Floor-Drop Gate armed, the motor rail checked
and the stop latch checked between bounded samples, it runs: (1) static rest
capture of the quiet lower bound; (2) two brake/stop bursts (a burst that rotates
less than 2° across its rate window is retried once at the derived ladder's top
effort and fails as `Brake burst did not move` if it still does not move);
(3) two step/breakaway bursts at the motor-floor-derived effort ladder; (4) two
straight rolling heading plant bursts at the 80 % operating speed with ±8
differential (the plant is the signed-response slope `|r+ − r−| / |d+ − d−|`
and the implied yaw bias `(r+ + r−) / 2` is logged; only a pair whose responses
do not oppose the commands is rejected, so a standing yaw bias is tolerated);
(5) a bounded landing-like forward stop burst: the tracks roll straight together
at the Travel Landing's approach end speed (the loaded Motor Calibration Curve
floor raised by the 5-point stall-safe margin) for 0.5 s and brake, sampling its
250–500 ms settle window as the primary landing-like stillness input; (6) a
bounded post-brake sample window from every brake and step burst's brake
command covering the drive's 500 ms Braked Rest timeout at the 50 ms poll
cadence (yaw relative to the window's first sample; the heading bursts confirm
rest but do not contribute windows), whose settled portions (250-500 ms,
excluding the braking transient) supplement the landing-like window (median
per-window settled peak with 25 % headroom, per-field covering with the static
rest lower bound), deriving the stillness thresholds and rest yaw delta; a
window whose settled peak is motion rather than rest fails the run as `rest
window gyro too high` or `rest window accel too high` instead of loosening the
record, and at least two moderate windows and one landing window with settled
samples are required; the landing stop always brakes on exit and checks the Stop
latch, floor-drop and rail freshness every tick; and (7) an 80 cm straight
verification drive at 80 % run forward then reverse as two queued legs under the
candidate tuning applied as a temporary override. Before (7) the procedure releases its IMU stream and restores the
default fusion mode so the drive takes the normal fresh-start path; the drive
pre-flight also drains the IMU feedback queue when it finds the stream already
running, the distance teardown waits for the IMU stop acknowledgement so the
reverse leg also starts fresh, and the distance model ignores yaw samples
timestamped before the drive started, so a queued stale sample can never become
a heading reference. Any failure of either verification leg fails the
verification. Then it builds and validates the record and saves it with the
existing flash confirmation, 5 s timeout and restore semantics. The in-run rest
check requires yaw movement below half the derived rest tolerance over a 200 ms
hold so slow creep is not accepted as rest, and the low-rail check ignores rail
samples older than 1 s; derivation failures name the offending measurement or
tuning field in the Result Report reason. Stop, abort or verification failure
restores the previously applied tuning and writes nothing. A save timeout
reports `Unconfirmed: save timed out`; only queue-full and write failure prove
nothing was written. The held Result Report is published through the panel-only
drive test readout leaf and holds until Back; `System Info → Calibration → Drive
Tuning` shows the applied state.

**Approach floor stall margin.** The loaded **Calibration Floor** is the highest
Breakaway of the four Motor Calibration legs, so holding a rolling track exactly
at it leaves no stall margin. The **Travel Landing**'s approach end speed and the
straight heading-correction floor therefore add a fixed 5-point stall-safe margin
above the floor (`APPROACH_FLOOR_MARGIN`, matching the Correction Step start
offset `floor + 5`), capped at the current requested base/command speed. A drive
requested below the floor keeps the 15 % low rolling approach and is not lifted
to the floor plus margin; the heading clamp keeps raising the outer track with
the inner so the correction differential is preserved. The Drive Tuning
calibration's landing-like stop burst rolls at that same approach end speed.

**Distance Calibration procedures.** `Calibrate` lists `Distance Fwd` and
`Distance Rev` together after Attitude and before `Drive Tuning`, both hands-on
and panel-only. Each requires
a loaded Motor Calibration Curve, drives the fixed 150 cm leg at speed 80 in its
direction on the nominal scale through the motor-only path (curve applied,
Direction Speed Trim skipped), and saves only its own direction's scale and
measured flag with flash confirmation, preserving the motor curve, run id and the
other direction. A save timeout matches the Motor and Attitude saves: the runtime
applied scale is left unchanged and the Result Report reads `Unconfirmed: save
timed out`, but the dispatched flash write may still land, so a reboot may load
the new scale; only `QueueFull`, `WriteFailed` and `ReadFailed` prove nothing was
written. The Forward procedure keeps wire `ProcedureId` `0x0004`; the
Reverse procedure adds the additive `0x0010`. The Catalogue, Activity stream and
command mapping carry both, and the Reverse entry carries the same calibration
flag and disabled-for-Remote availability as Forward.

See the [firmware identity bench and glass pass](../agents/firmware-identity-bench.md)
for the manual acceptance; it is **pending/manual**, not a verified result.

## Prerequisites

- **Rust 1.99.1.** [`rust-toolchain.toml`](../../rust-toolchain.toml) pins one
  channel for the whole repository and requests the `rustfmt`, `clippy` and
  `rust-src` components plus the `thumbv8m.main-none-eabihf` and
  `riscv32imc-unknown-none-elf` targets. `rustup` selects and installs it
  automatically inside the repository; confirm with `rustup show
  active-toolchain`. If a target is ever missing, add it explicitly.
- **Embassy master.** The robot follows embassy's own advice to use git when a
  needed change has no release: the root manifest's `[patch.crates-io]` pins
  `embassy-rp`, `embassy-embedded-hal`, `embassy-sync`, `embassy-executor`,
  `embassy-time` and `embassy-futures` to one commit (`9b0680bd`).
  Update every patched crate together and let the lockfile record the revision.
- **Nightly rustfmt.** The formatting gate deliberately invokes nightly
  (`cargo +nightly fmt`), not the pinned stable toolchain; install a nightly
  toolchain with the `rustfmt` component.
- **`probe-rs`.** Installed separately and **not pinned** by this repository.
  Install a recent release (for example `cargo install probe-rs-tools
  --locked`) and check it knows the chip with `probe-rs --version`. A version
  that cannot select `RP235x` cannot flash the robot.
- **`memory.x`.** Lives at the package root and is part of the firmware, not a
  generated file. [`build.rs`](../../robot/build.rs) reads it with
  `include_bytes!("memory.x")` — a path relative to `build.rs`, not to the
  shell's current directory — copies it into `OUT_DIR`, adds `OUT_DIR` to the
  linker search path, and passes `-Tlink.x -Tdefmt.x`. The copy matters in a
  workspace: the linker does not search the package directory, so the
  package-relative copy is what makes the memory map findable. The
  `cargo:rerun-if-changed=memory.x` directive rebuilds when it changes. Do not
  move or rename it.

```sh
rustup show active-toolchain
rustup target add thumbv8m.main-none-eabihf   # only if the pinned toolchain lacks it
cargo +nightly fmt --version                   # nightly rustfmt for the formatting gate
probe-rs --version                             # separate install, not pinned here
```

## Build and test

These are the robot commands from the `robot` job in
[`.github/workflows/ci.yml`](../../.github/workflows/ci.yml); the workflow also
runs the feature-combination clippy and release-build gates, an `--all-features`
clippy pass and builds the crate examples.

### Build

```sh
cargo build --workspace --release --target thumbv8m.main-none-eabihf
```

A cold cache compiles the whole workspace; a warm cache compiles only what
changed. Either way the last line is the invariant:

```text
   Compiling link-protocol v3.0.0 (...)
   Compiling link-core v0.1.0 (...)
    Finished `release` profile [optimized + debuginfo] target(s) in 0.61s
```

The firmware binary is
`target/thumbv8m.main-none-eabihf/release/explorer-robot`.

The logging features are orthogonal and must build and lint independently. The
workspace release build above covers the default build; CI gates the three
non-default combinations at release:

```sh
cargo build -p explorer-robot --release --target thumbv8m.main-none-eabihf --features telemetry_logs
cargo build -p explorer-robot --release --target thumbv8m.main-none-eabihf --features remote_logging
cargo build -p explorer-robot --release --target thumbv8m.main-none-eabihf --features telemetry_logs,remote_logging
```

### Formatting

```sh
cargo +nightly fmt --all -- --check
```

Expected: no output and exit status 0. A formatting diff prints the affected
files and exits non-zero.

### Clippy

```sh
cargo clippy --workspace --target thumbv8m.main-none-eabihf --no-deps -- -D warnings
cargo clippy --workspace --target thumbv8m.main-none-eabihf --all-features --no-deps -- -D warnings
cargo clippy -p explorer-robot --target thumbv8m.main-none-eabihf --features telemetry_logs --no-deps -- -D warnings
cargo clippy -p explorer-robot --target thumbv8m.main-none-eabihf --features remote_logging --no-deps -- -D warnings
cargo clippy -p explorer-robot --target thumbv8m.main-none-eabihf --features telemetry_logs,remote_logging --no-deps -- -D warnings
```

Expected: `Checking`/`Compiling` lines for the workspace crates, then:

```text
    Finished `dev` profile [unoptimized + debuginfo] target(s) in 2.15s
```

There are no warnings; `-D warnings` promotes any to an error. The
`--all-features` pass covers the bench features together with both logging
features; the three per-package passes prove the orthogonal logging combinations.

### Host tests

The firmware is `no_std` and cannot run the built-in test harness, so the
testable logic lives in workspace crates behind their `std` features. Each
command forces the host target, because the workspace default is the bare-metal
one. Every suite must end with `test result: ok.` and `0 failed`.

```sh
cargo test -p coin-d6 --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p touch-async --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p st7789-async --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p lidar-cloud --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p touch-ui --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p attitude-cal --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p dmp-cal --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p motor-cal --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p motor-inrush-guard --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p motor-output-stage --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p drive-geometry --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p drive-core --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p rangefinder --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p vl53l1x --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p log-batch --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p link-protocol --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p link-core --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p claim-slot --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p indicator-led --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p link-state --features std --target x86_64-unknown-linux-gnu --tests
cargo test -p log-ring --features std --target x86_64-unknown-linux-gnu --tests
```

Expected, once per test binary:

```text
running N tests
...
test result: ok. N passed; 0 failed; 0 ignored; 0 measured; 0 filtered out
```

## Flash and run

**Bench-required** — these steps need the board and a debug probe. The root
`.cargo/config.toml` selects `probe-rs` as the runner for bare-metal ARM
targets:

```toml
runner = "probe-rs run --chip RP235x --protocol swd --speed 16000"
```

So a plain `cargo run` builds for `thumbv8m.main-none-eabihf`, flashes, resets
and attaches RTT:

```sh
cargo run -p explorer-robot --release
```

Expected: the release build finishes, `probe-rs` reports the selected probe and
`RP235x` chip, and the firmware's `defmt` output appears over RTT. The runner
uses SWD at 16 MHz (`--speed 16000` kHz).

### RTT and `defmt` logging

The firmware logs through `defmt`. By default (and with `telemetry_logs` alone)
it uses `defmt-rtt`, linked from `src/main.rs`. The default filter is
`DEFMT_LOG=info` from `.cargo/config.toml`; override it in the environment:

```sh
DEFMT_LOG=debug cargo run -p explorer-robot --release
```

Because the log stream is RTT, `probe-rs` must stay attached; closing it stops
the output. **Bench-required.**

#### Logging feature matrix

`remote_logging` is orthogonal to `telemetry_logs`: it does not imply it, and
`telemetry_logs` itself does not select a logger. A `remote_logging` build
replaces `defmt-rtt` with the Link-backed global logger and links **no RTT log
sink** (no RTT tee):

| Build features | Global logger | Streamed log content |
| --- | --- | --- |
| default | `defmt-rtt` | default log sites over RTT |
| `telemetry_logs` | `defmt-rtt` | Firmware Log sites over RTT |
| `remote_logging` | Link-backed | default log sites over the `LOG` Stream |
| `telemetry_logs,remote_logging` | Link-backed | Firmware Log sites over the `LOG` Stream |

The Link-backed logger encodes each defmt frame into 512-byte staging and
commits complete frames to an 8 KiB drop-oldest ring; an oversize frame is
dropped whole and counted. The 10 Hz Link Task drains at most one 1 KiB batch
per tick, only while `LOG` is requested and the previous batch has emitted; a
published batch is emitted once and unchanged batches are not re-heartbeated.
`LOG`'s baseline rate is 0, so a build without a Log Capture stays quiet. Loss
is visible in the daemon's stdout: `!! firmware-logs dropped: N` for ring overflow
or an oversize record and `!! log batch gap: seq A -> B` for lost batches. In a
`remote_logging` build `probe-rs` sees no log output, and a panic goes to the
log ring and can be lost if the Link is down. See
[ADR-0070](../adr/0070-firmware-logs-over-the-link.md).

New logging points are ordinary `#[cfg(feature = "telemetry_logs")] info!` calls
with no new message type; existing `info!` sites and the drive-core trace are
unchanged and follow whichever global logger the feature combination selects.
The distance control tick records the newest yaw for telemetry and the decision
trace on its no-encoder-progress wait paths, so the trace yaw keeps following
observations during a control-phase stall without changing the commanded
tracks.

Some bring-up diagnostics are compiled only with the `telemetry_logs` feature:
the boot reset cause, the LiDAR power/UART-up lines, and the room-scan intent.
Use `--features telemetry_logs` when bench-testing those:

```sh
cargo run -p explorer-robot --release --features telemetry_logs
```

To stream the telemetry set over the Link instead of RTT, add
`remote_logging` (no probe tether needed once flashed):

```sh
cargo build -p explorer-robot --release --features telemetry_logs,remote_logging
```

The full build, ELF-matching and daemon capture recipe is in the
[assembled-robot runbook: Capture Firmware Logs over the Link](../operate.md#7-capture-firmware-logs-over-the-link-untethered).

Turns Test also carries the telemetry-gated DMP lifecycle A/B. The baseline
`--features telemetry_logs` build stops and restarts the DMP between turns;
`--features telemetry_logs_dmp_continuous` holds one stream across all turns,
braked rests and the inter-block pause. The captures identify the arm with
`turns: dmp_ab mode=...` (plus build identity and start time), log fresh-start
transient and stable yaw with `imu: fresh_start`, and log per-phase zero-motion
yaw under `turns: rest_yaw`. Default builds keep the per-turn lifecycle and
emit none of these logs; cold-start DMP Settling is unchanged.

### Recovery

If the application is stale but the board still runs, re-running `cargo run
-p explorer-robot --release` is enough. If `probe-rs` reports a locked or invalid image, or the
firmware will not start, erase the chip and reflash:

```sh
probe-rs erase --chip RP235x
cargo run -p explorer-robot --release
```

The erase mass-erases the RP2350 flash, including the `FLASH_STORAGE`
calibration region at the top of flash (see [`memory.x`](../../robot/memory.x)), so
calibration data is lost. Both steps are **bench-required**.

## LiDAR power and harness

The LiDAR is on switched 5 V (`LIDAR_PWR`, GPIO30) through `J7`. Set a bench
supply to at least 500 mA: the measured baseline is about 320 mA with the LiDAR
spinning and the remote link up, and the motors, rangefinders, RGB LED and AI
camera off. A weaker link can raise it slightly.

`J7.1` is switched 5 V, `J7.2` GND, `J7.3` the sensor RX / MCU TX, and `J7.4`
the sensor TX / MCU RX. A swapped RX/TX pair leaves the branch powered but
produces no scans.

The device-info probe is best-effort: a missed frame is logged and tolerated,
and warm-up is the proof that data flows. The power/probe and room-scan intent
logs are behind `telemetry_logs` (see above).

The LiDAR task's release frame is about 29 KiB, so the 32 KiB core1 stack and
the dev package `opt-level = 1` override are load-bearing. The 32 KiB stack was
validated on hardware with Room Scan and the Remote App `LIDAR_CLOUD` stream; it
is a LiDAR-only result, so re-check the stack when the core1 matcher (ADR-0007)
lands. Do not reduce either without re-measuring.

## Common failures

| Symptom | Cause and fix |
|---|---|
| `can't find crate` or a missing-target error for `thumbv8m...` | The target is not installed: `rustup target add thumbv8m.main-none-eabihf`. |
| Host tests try to build for `thumbv8m...` | `--target x86_64-unknown-linux-gnu` was omitted, or the command ran from `remote/`. |
| `probe-rs` finds no probe or cannot attach | Check the SWD wiring and that the probe is connected; this step is bench-required. |
| Linker cannot find `memory.x` or a memory region | `memory.x` was moved or removed from the package root; `build.rs` embeds it from there. |
| `cargo +nightly fmt` cannot find the toolchain | Install a nightly toolchain with `rustfmt`; the pin only supplies stable 1.99.1. |
| Host test crate cannot resolve `std` | The `--features std` flag was omitted; the feature is host-only. |
| LiDAR never spins in Room Scan; caption may show `LiDAR failed` | Check the J7 RX/TX pair (`J7.3` = sensor RX/MCU TX, `J7.4` = sensor TX/MCU RX) and set the bench supply to at least 500 mA; a 300 mA limit prevents spin-up. Use `--features telemetry_logs` for the probe/warm-up lines. |
| No `[lidar]` log and no power gate | Core1 may have faulted on an undersized stack; keep the validated 32 KiB `CORE1_STACK` and the dev package `opt-level = 1`. |

## Source material

- [Root README](../../README.md) — the front door and the hardware summary.
- [Robot package README](../../robot/README.md) — the package and its crate buckets.
- [link-protocol](../../robot/crates/link/link-protocol/README.md) — the Link
  Protocol wire contract.
- [link-core](../../robot/crates/link/link-core/README.md) — `LinkCore`, the
  robot side of the protocol.
- [coin-d6](../../robot/crates/drivers/coin-d6/README.md) — the LiDAR driver and
  its wiring.
- [st7789-async](../../robot/crates/drivers/st7789-async/README.md) — the display
  driver.
- [hardware-tests](../../robot/crates/hardware-tests/README.md) — standalone sensor
  checks that run beside the firmware.
- [CONTEXT.md](../../CONTEXT.md) — the domain glossary.

Owning decisions:

- [ADR-0007](../../docs/adr/0007-odometry-architecture.md) — odometry
  architecture.
- [ADR-0010](../../docs/adr/0010-lidar-on-demand-power.md) — the LiDAR's on-demand
  power lifecycle.
- [ADR-0030](../../docs/adr/0030-link-protocol-envelope.md) — the Link Protocol
  envelope.
- [ADR-0031](../../docs/adr/0031-link-protocol-payloads.md) — the Link Protocol
  payloads.
- [ADR-0032](../../docs/adr/0032-remote-link-task.md) — the robot's Link task.
- [ADR-0033](../../docs/adr/0033-uart1-baud-and-ring-budget.md) — the UART baud
  and ring budget.
- [ADR-0034](../../docs/adr/0034-one-active-claim.md) — one Active Claim.
- [ADR-0035](../../docs/adr/0035-failsafe-deadman.md) — the Deadman.
- [ADR-0040](../../docs/adr/0040-repo-and-build-layout.md) — the three
  workspaces.
- [ADR-0042](../../docs/adr/0042-bridge-telemetry.md) — Bridge Status on the
  Link screen.
- [ADR-0050](../../docs/adr/0050-network-identity.md) — the Device Name and the
  Station Network.
- [ADR-0062](../../docs/adr/0062-build-identity-at-compile-time.md) — the Build
  Stamp compiled into the firmware.
- [ADR-0063](../../docs/adr/0063-identity-on-the-wire.md) — `GET_IDENTITY`,
  `BRIDGE_INFO` and the System Info identity surfaces.
- [ADR-0072](../../docs/adr/0072-4bit-indexed-tft-framebuffer.md) — the 4-bit
  indexed Display framebuffer and palette expansion in the display driver.
