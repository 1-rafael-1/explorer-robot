# Run the assembled robot

How to take the assembled, flashed robot from power-on to a Test Mode run and the
LiDAR scan in the Remote App. Building and flashing are on the component pages:
[Robot](components/robot.md), [Bridge](components/bridge.md) and
[Remote](components/remote.md).

## What the pieces do

| Piece | What it does |
|---|---|
| Robot | Owns motion, the panel UI, the sensors, calibration and safety. Its panel menu runs the Test Mode Procedures and Room Scan. |
| Link Port | UART1 at 921600 8N1 between the robot and the Bridge, carrying the Link Protocol over the robot's `J9`/`J10` connector pair. |
| Bridge | The ESP32-C3 network edge: broadcasts the Discovery Beacon, authenticates one Remote against the Pairing Token, and forwards the Link Protocol over the station Wi-Fi. |
| Remote daemon | `explorer-robot-remote-daemon`: discovers the Bridge, opens the authenticated link, and serves the Remote App and one `/ws` JSON WebSocket on this PC. |
| Remote App | The browser app: connection and pairing, telemetry, the World Frame LiDAR radar, Bridge status and Stop. |

```text
Robot --UART1 Link Port--> Bridge --Wi-Fi--> Remote daemon --/ws--> Remote App (browser)
```

The robot works locally without any of this: with no Bridge and no Wi-Fi, boot,
every Procedure and every panel screen still work. The Link and Remote are
additive.

## Before you power on

- Read the [hardware safety notes](../hardware/README.md#safety): 2S LiPo,
  8.4 V maximum; never power from USB and `J9` at once; a bench supply needs at
  least 500 mA for the LiDAR.
- The robot must be flashed with the current firmware and the Bridge with the
  current image ([Robot](components/robot.md), [Bridge](components/bridge.md)).
  Calibration is stored on the robot; if the Calibration pages report Missing,
  run the Calibrate entries first (Motor, DMP Mag, Attitude, Distance Fwd,
  Distance Rev, Drive Tuning).

### Calibrate in order: Motor → Distance → Drive Tuning

The drive calibrations are ordered and gated. Run **Motor** first (tracks
free), then **Distance Fwd** and **Distance Rev** on the floor in use (the
operator measures each leg's real travel and enters it), then **Drive Tuning**.
Distance scales remain floor-dependent, so re-run the distance calibration on a
different surface; Drive Tuning itself is robot-intrinsic and is measured on a
clean **reference surface** (hardwood is close to ideal) and validated on the
other surfaces.

**Drive Tuning** needs a loaded Motor Calibration Curve and both Distance
Scales; without them it refuses with a clear reason. It is a hands-on,
panel-only Procedure (`Calibrate → Drive Tuning`, titled **Drive Tuning
Calibration**). Place the robot on the reference surface with clear space to
roll and an operator at the panel, then start it and stay clear: it captures a
short still window, gives two brief in-place brake bursts and two brief
breakaway bursts, rolls two shallow arcs at the 80 % operating speed (±8
differential) to identify the heading plant, rolls straight briefly at the
Travel Landing's approach floor speed and brakes to measure the landing-like
post-brake rest, samples the body motion from the landing stop and from the brake and
step bursts' brake commands over the drive's 500 ms Braked Rest timeout (the
higher-speed heading bursts confirm rest but are excluded because their rest window
is not comparable to a drive's landing stop), and runs an 80 cm verification
drive **forward then reverse** at 80 % (two stops) before auto-saving the
versioned record with flash confirmation. The stillness thresholds and rest yaw
delta cover the quiet static rest with the measured post-motion rest values;
the landing-like forward stop window is the primary input, the moderate brake
and step windows are supplementary, and the braking transient is not rest. The
thresholds use the rest-portion peak with headroom (median across the
supplementary windows) so one noisier window cannot loosen the record; a rest
window that shows motion instead of rest fails the run with `rest window gyro
too high` or `rest window accel too high` rather than being stored. The heading bursts identify the plant from the signed response slope,
so a standing yaw bias is logged rather than rejected, and only a pair whose
responses do not oppose the commands fails instead of saving bad gains. A brake
burst that rotates less than 2° across its rate window is retried once and then
fails with `Brake burst did not move`; a rejected derivation names the offending
measurement or tuning field in the failure reason. The held **Result Report**
lists the record identity and derived values with `Saved` (or the
failure/unconfirmed reason) and holds until Back; `System Info → Calibration →
Drive Tuning` shows the applied record, its source motor run/floor and whether
the drive is using `Record`, `Defaults` or `Stale motor` values. Stopping or
failing restores the previously applied tuning and writes nothing; re-running
Motor Calibration makes the stored Drive Tuning record stale until Drive Tuning
is run again, which falls back to the compiled defaults with a visible `Missing`
state. The record format version changed for the post-motion-rest and
operating-speed derivation, so a record saved by earlier firmware is rejected
(not migrated) and also falls back to the compiled defaults until Drive Tuning
is re-run.

## 1. Power on and check the link on the panel

Power the robot. The touch panel opens at the Main Menu: System Info, Calibrate,
Drive Mode, Test Mode and Link.

Open **Link**. The screen shows Bridge presence and Peer, RSSI and Channel,
Station and Setup, the Bridge Status freshness and the **Station Network**. With
the Bridge running and on Wi-Fi, the Bridge is present and the link is ready. If
the Bridge has no usable credentials it opens Setup Mode — continue below.

## 2. Connect the Bridge to Wi-Fi

Provisioning is needed on first boot, after a network change, or when the Bridge
has lost the station for five minutes. The Bridge opens a ten-minute setup
window, also raisable from the robot panel's `BRIDGE_CONTROL` request:

1. Join the setup access point `ExplorerRobot-XXXX` (password `explorer-setup`);
   `XXXX` is the Device Name suffix.
2. Open `http://192.168.4.1/`.
3. Choose the home **2.4 GHz** SSID, enter its passphrase and submit. The page
   shows `unprovisioned` → `connecting` → `connected to X at 192.168.x.x`.
4. Rejoin your home network on the PC.

The Pairing Token is shown on the robot panel's **Link** screen (twelve
characters in three groups of four); on a serial console it prints in the boot
banner as `pairing_code=XXXX-XXXX-XXXX`. A panel **Forget network** rotates the
token, so pair again afterwards. Details:
[Bridge — the credential record, first boot and Setup Mode](components/bridge.md#the-credential-record-first-boot-and-setup-mode).

## 3. Start the daemon

Install the daemon once from the `remote/` workspace and start it:

```sh
cd remote && cargo install --path daemon --locked
explorer-robot-remote-daemon --open
```

It binds to loopback and prints its URL, `http://127.0.0.1:8765/` (or an
ephemeral port if 8765 is taken). To keep it running without a terminal, use the
checked-in systemd user unit as described in the
[daemon README](../remote/daemon/README.md#running-as-a-user-service). To serve
a phone on the LAN, opt into `--host` deliberately: the default is loopback
only. Working from the checkout instead:
`cd remote && cargo run -p remote-daemon --`.

## 4. Open the app and pair

Open the printed URL. The Remote daemon discovers the Bridge's **Discovery
Beacon** on the LAN (UDP broadcast on port 9001) and opens the TCP connection on
port 9000 after the mutual HMAC-SHA256 preamble; the browser app connects to the
daemon over `/ws`. The first connection asks for the **Pairing Token**: type the
twelve characters from the panel's Link screen. The token is stored in the
per-user config file and is never passed as a command-line flag; loopback needs
no token. If no robot is found, check that the PC and the Bridge are on the same
network and that the Bridge is not in AP-only Setup Mode; a manual `host:port`
is a bench option. Details: [Remote](components/remote.md#the-remote-app).

## 5. Run a Test Mode from the panel

On the panel: **Test Mode** → **Straight Drive** or **Turns Test**.

- **Straight Drive** drives a fixed straight leg forward and then the same leg
  in reverse, and ends in a held **Result Report** of robot-estimated distance
  and heading for each leg.
- **Turns Test** turns four 90° steps in one direction, pauses, then turns four
  90° steps the other way, and ends in a held **Result Report** of robot-estimated
  heading error per block and against the initial heading.

The Procedure runs under the one Active Claim, so the panel, the Remote or the
deadman can stop it; stopping early ends without a Result Report. The Result
Report holds until you deliberately leave it. The test modes judge nothing:
ground truth is your external measure of where the robot landed (tape) or its
heading. Current operator-measured results: about 1 cm per 150 cm leg for
Straight Drive and under 0.5° for Turns Test, on hardwood, tiles and carpet.

## 6. Watch the LiDAR scan in the Remote App

On the panel: **Test Mode** → **Room Scan**. It enables the LiDAR and draws the
live radar on the panel; it does not drive. While the LiDAR is streaming, the
robot sends `LIDAR_CLOUD` over the Link and the Remote App draws it in the
**World Frame** radar (measured returns, occlusion edges and unseen space). The
scan updates only in Room Scan, while the robot is stationary — it is not shown
live while Straight Drive or Turns Test are running.

## 7. Capture Firmware Logs over the Link (untethered)

Use **Log Capture** when you want the robot's **Firmware Logs** over the Wi-Fi Link
without a probe and laptop tether. Flashing and memory access still use `probe-rs`;
this replaces only the logging transport. The build matrix and the no-RTT consequence
are in [Robot](components/robot.md#logging-feature-matrix).

### Build and keep the matching ELF

Choose the build for the logs you want:

- `--features telemetry_logs,remote_logging` streams the high-rate telemetry log set
  (what `telemetry_logs` alone sends over RTT).
- `--features remote_logging` streams only the build's default log sites, without the
  high-rate telemetry sites.

From the repository root:

```sh
cargo build -p explorer-robot --release --features telemetry_logs,remote_logging
cp target/thumbv8m.main-none-eabihf/release/explorer-robot /path/to/explorer-robot-telemetry.elf
cargo run -p explorer-robot --release --features telemetry_logs,remote_logging
```

Copy the ELF somewhere stable **before** flashing or rebuilding: the daemon decodes
Firmware Logs against that exact ELF, and deliberately has no ELF auto-search. If you
rebuild the firmware, use the new ELF for the next capture; a stale ELF produces
decode errors on stderr and skipped records.

A `remote_logging` build links no RTT log sink and prints no logs through `probe-rs`;
flash/reset as usual and disconnect the probe and tether once the build has booted.
There is no RTT tee: to get probe logs, build with `telemetry_logs` without
`remote_logging`.

### Stop any competing daemon

The Bridge allows one authenticated client. If the systemd user unit or another daemon
is running, stop it first (or add `--logs <ELF>` to its command line):

```sh
systemctl --user stop explorer-robot-remote-daemon
```

Also stop any other daemon on this PC; the Discovery Beacon listener also binds UDP
9001. Pairing uses the existing per-user token store from
[step 4](#4-open-the-app-and-pair); there is no token flag on the capture command.

### Start the capture

The matching firmware ELF must be supplied; the daemon holds the Session headlessly
and requests `LOG` at 10 Hz even with no app open:

```sh
# from remote/
cargo run -p remote-daemon -- --logs /path/to/explorer-robot-telemetry.elf > firmware.log
```

Or with the installed binary, from any directory:

```sh
explorer-robot-remote-daemon --logs /path/to/explorer-robot-telemetry.elf > firmware.log
```

- **stdout** (`firmware.log` here) receives one decoded Firmware Log per line, flushed,
  plus the loss markers below. Pipe it to a file or agent, or watch it live with
  `tail -f firmware.log`.
- **stderr** receives daemon startup/diagnostics (including the URL and build stamp in
  capture mode), decode errors and the 5 s no-log warning. Leave stderr on the terminal
  or redirect it separately; it never contaminates the capture.

The app server still runs while capturing, so the Remote App may attach to the printed
URL; `LOG` is routed only to the capture and never enters the App Snapshot or App
Boundary. The Remote App **Log View** is not built yet.

With the capture running, run the test from the panel as usual (for example
**Test Mode** → **Turns Test** or **Straight Drive**), then stop the capture with
`Ctrl-C`. Use the untethered build and matching ELF for the whole run.

### Read the capture

Decoded lines keep defmt's timestamp, level and text. Two fixed markers are plain
lines in the capture:

- `!! firmware-logs dropped: N` — the robot's 8 KiB ring overflowed or an oversize
  record (over 512 bytes) was dropped; the next batch reports the count.
- `!! log batch gap: seq A -> B` — one or more `LOG` batches were lost over the Link
  or at the Bridge (latest-wins coalescing); the missing sequence range is not
  recoverable.

If the Session is up but no Firmware Logs arrive for 5 s, the daemon prints a warning
on stderr and keeps the Session alive: check that the flashed build includes
`remote_logging`, that the supplied ELF matches it, and that the robot is paired and
reachable. Malformed/undecodable records are reported on stderr (rate-limited) and
skipped while capture continues; a wrong ELF is the usual cause. Logs are not retained
or replayed by the daemon — the redirected file or pipe is the capture.

## 8. What does not work yet

- **Coast-and-Avoid** has not been run on the assembled robot; it waits on the
  footprint-aware LiDAR obstacle detector. **Reach Point** (with its gap
  analysis) is not implemented.
- The Room mapping Drive Mode is not implemented. AI-camera support is not
  implemented either; the README describes the exploratory streaming direction.
- The Remote App's drive UI (point-and-go / Manual Drive) is developed against
  the bench stub but is not yet part of the verified robot workflow; the manual
  phone pass is unfinished.
- Straight Drive shows an occasional heading wobble — an open tuning item.

## Where to go next

- [Robot](components/robot.md) — build, flash, panel, LiDAR and failure recovery.
- [Bridge](components/bridge.md) — build, flash, provisioning and recovery.
- [Remote](components/remote.md) — daemon flags, the app and its tests.
- [Bench](components/bench.md) — harness, wiring, power and the bench tools.
- [Hardware](../hardware/README.md) — BOM, print notes, assembly and safety.
- [Domain glossary](../CONTEXT.md) and [ADRs](adr/).
