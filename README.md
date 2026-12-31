# explorer-robot

![The assembled robot running Turns Test on the floor, then the Remote App showing the Room Scan LiDAR view](docs/images/robot-demo.gif)

*The assembled robot running **Turns Test** on the floor, then the Remote App showing the **Room Scan** LiDAR view.*

A hand-built tracked robot: a 3D-printed chassis and track pods from my own CAD, a
hand-designed RP2350B PCB (v0.1), Rust firmware on [Embassy](https://embassy.dev/),
an ESP32-C3 Wi-Fi bridge and a browser app that shows the LiDAR scan.

The robot is assembled and drives on the floor. Its two tested movements are
**Straight Drive** (a 150 cm straight leg forward and back) and **Turns Test**
(four 90° turns one way, then four the other way): about **1 cm distance
precision over the 150 cm leg** and **under 0.5° turn precision**, measured by
hand with tape and an external heading check on hardwood, tiles and carpet (the
test procedure is in the [operator runbook](docs/operate.md)). A 360° COIN-D6
LiDAR, two VL53L1X rangefinders, an ICM-20948 IMU, an ST7789 touch panel and an
RGB LED are mounted and working, and the Wi-Fi link was verified on two networks
down to −79 dBm.

## What I find interesting

- The chassis and track pods are my own CAD, printed in PLA, and the board is a
  KiCad PCB v0.1 I designed by hand around an RP2350B and brought up on the
  bench.
- The robot firmware in Rust on [Embassy](https://embassy.dev/), the ESP32-C3
  Bridge firmware in Rust, the Link Protocol, the host daemon and the browser app
  live in one repository. The app is plain browser JavaScript modules, with no
  framework, bundler or build step.
- The RP2350B has no radio, so a separate ESP32-C3 is the Wi-Fi bridge over the
  robot's UART1 Link Port. Two VL53L1X rangefinders cover front and rear
  floor-drop detection; the 360° LiDAR is the obstacle sensor.
- The decisions are written down in [ADRs](docs/adr/) and the vocabulary in the
  [domain glossary](CONTEXT.md); behaviour is checked by host tests and bench
  measurements, and the [hardware page](hardware/README.md) has the BOM, print
  notes and electrical safety.
- There is a [Roadmap](#roadmap) of what is not built yet.

**Straight Drive**, **Turns Test**, **Room Scan** and the other capitalized names
are the panel menu's own labels; the [operator runbook](docs/operate.md) explains
what each does.

## State

What is not built yet is in the [Roadmap](#roadmap).

| Area | Works today |
|---|---|
| Robot | Assembled and integrated: PCB v0.1, touch panel, LiDAR, two VL53L1X rangefinders, ICM-20948 IMU, RGB LED, battery and C3 bridge. **Straight Drive** ≈ 1 cm per 150 cm leg and **Turns Test** < 0.5° on hardwood, tiles and carpet (measured by hand with tape and an external heading check). LiDAR clouds stream over the Link; the link was verified on two networks down to −79 dBm. |
| Remote | The daemon connects over the Bridge, pairs with the panel's Pairing Token, shows telemetry and the LiDAR room scan, and can send Stop. |
| Hardware | PCB v0.1, chassis, track pods and print files are in [`hardware/`](hardware/README.md); the Grove Vision AI V2 bay is reserved and the camera is not mounted. |

## Hardware, PCB and Remote App

![Assembled robot: printed chassis and track pods, LiDAR, RGB LED, touch panel running the Room Scan radar and the hand-designed PCB v0.1 inside](docs/images/assembled-robot.jpg)

*Assembled robot: printed chassis and track pods, LiDAR, RGB LED, the touch
panel running the Room Scan radar, and the hand-designed PCB v0.1 inside.*

![Rear view: motor connectors and wiring, LiDAR mount and RGB LED](docs/images/assembled-robot-rear.jpg)

*Rear view: the motor connectors and wiring, LiDAR mount and RGB LED.*

![Touch panel showing the System Info menu](docs/images/assembled-robot-menu.jpg)

*Touch panel: the System Info menu (Firmware, Power, Calibration, Runtime,
Sensors).*

![CAD assembly of the tracked chassis with LiDAR and front panel](docs/images/assembly_view.png)

*CAD assembly of the robot: tracked chassis, LiDAR and front panel. The assembled
robot follows this design.*

![PCB v0.1 with connectors and wiring](docs/images/pcb-v0.1.jpg)

*PCB v0.1, assembled and wired for bench bring-up.*

![Bench setup with the PCB, panel, LiDAR, rangefinders and motors](docs/images/bench-bring-up.jpg)

*Bench bring-up: PCB, panel, LiDAR, rangefinders, RGB LED and motors.*

![Remote App showing the live Room Scan LiDAR view, robot pose and link status](docs/images/remote-app-room-scan.png)

*Remote App showing the live LiDAR scan from **Room Scan** — blue measured
returns, dotted red occlusion edges, dark unseen space — with the robot pose and
link status on the right.*

## Run the assembled robot

If you have the assembled, flashed robot, start with
[Run the assembled robot](docs/operate.md): power-on, Bridge Wi-Fi provisioning,
the daemon, pairing, a Test Mode run and the LiDAR scan in the Remote App.

## Build one

The hardware sources are in [`hardware/`](hardware/README.md): the SolidCraft CAD,
the KiCad schematic and PCB, the `.3mf` print files under `hardware/cad/print files/`,
the mechanical parts list and the [electronic BOM](hardware/eda/explorer-robot/production/bom.csv)
(with LCSC part numbers). The `0.1.0` release gathers the generated fabrication
files (gerbers and drill, BOM/designator/position CSVs, board render, print
files, STEP).

The firmware is Rust only — there is no Arduino or MicroPython port — and the PCB
is a hand-designed SMD board. The [hardware page](hardware/README.md) has the
parts, print notes and assembly; the component pages cover the firmware.

**Safety:** 2S LiPo, 8.4 V maximum; never power from USB and `J9` at once. See the
[hardware safety notes](hardware/README.md#safety).

## Aim

The target is a tracked robot that explores a room, keeps its own map and pose,
and executes multi-stage drive paths sent from the web app. The robot owns the
map and localisation; the web app is the display and supervision surface. The AI
camera is an open exploration rather than a committed goal: instead of loading a
single object model onto the edge chip, the direction worth testing is a plain
camera board streaming frames to the Remote App for detection. Low interest at
the moment.

## Repository map

The repository is one tree with three Cargo workspaces, split by build target so
the robot's `thumbv8m` build never sees the RISC-V or host dependency graphs
([ADR-0040](docs/adr/0040-repo-and-build-layout.md)), plus the hardware sources
and the written material.

| Part | Directory | What it is | README |
|---|---|---|---|
| Robot firmware | `robot/`, root `Cargo.toml` | The `explorer-robot` Embassy firmware for the RP2350B (`thumbv8m.main-none-eabihf`) and its workspace crates: the Link Protocol, `LinkCore`, the drivers and the host-testable models | [robot](robot/README.md) |
| Bridge | `bridge/` | Its own workspace: the ESP32-C3 RISC-V firmware (`riscv32imc-unknown-none-elf`, `build-std`) that translates between the home network and the robot's UART1, and the HAL-free `bridge-core` rules | [bridge](bridge/README.md) |
| Remote | `remote/` | Its own host workspace (`x86_64-unknown-linux-gnu`): the `remote-daemon` relay, the shared `bridge-net` network edge, the two bench stubs and the static Remote App with its headless browser suite | [remote](remote/README.md) |
| Hardware | `hardware/` | SolidCraft chassis and running gear, KiCad schematic and PCB, BOM, print notes, assembly photos and safety notes — no Cargo target | [hardware](hardware/README.md) |
| Documentation | `docs/`, `CONTEXT.md` | The docs index, the [operator runbook](docs/operate.md), [architecture and data flow](docs/architecture.md), the [component pages](docs/README.md#component-pages), the [ADRs](docs/adr/), the [domain glossary](CONTEXT.md) and the README images — no Cargo target | [docs](docs/README.md) |

The robot workspace holds `link-protocol` and `link-core` under
`robot/crates/link/`, the async drivers under `robot/crates/drivers/`, and the
pure models under `robot/crates/models/`; see the [robot package
README](robot/README.md) for the bucket map.

## Quickstart

For the assembled robot, the operator path is
[Run the assembled robot](docs/operate.md); to build the hardware, see
[Build one](#build-one). To build and test the software from source:

| Part | Start here | First command |
|---|---|---|
| Robot | [Robot page](docs/components/robot.md) | `cargo build --workspace --release --target thumbv8m.main-none-eabihf` from the repository root |
| Bridge | [Bridge page](docs/components/bridge.md) | `cd bridge && cargo build` |
| Remote | [Remote page](docs/components/remote.md) | `cd remote && cargo test --workspace` |
| Remote App | [app README](remote/app/README.md) | `.github/scripts/run_web_tests.sh` |
| Bench | [Bench page](docs/components/bench.md) | Wire the bench first, then `cd remote && cargo run -p bridge-stub -- --help` |

## Toolchain and dependencies

- **One Rust pin for the whole repository.** [`rust-toolchain.toml`](rust-toolchain.toml)
  selects channel **1.99.1** with the `rustfmt`, `clippy` and `rust-src`
  components and the `thumbv8m.main-none-eabihf` and
  `riscv32imc-unknown-none-elf` targets. There are no per-workspace toolchain
  files, so `rustup` applies the same pin inside `robot/`, `bridge/` and
  `remote/`.
- **The robot follows a recent pinned Embassy commit.** The root manifest's
  `[patch.crates-io]` points `embassy-rp` and its companion crates at one recent
  embassy commit so the build is reproducible. I follow Embassy releases closely
  and am watching for the next Espressif and Embassy releases; when they line up
  I'll likely switch the robot back to released versions and move to the
  then-current Rust toolchain.
- **The Bridge is on released crates today.** `embassy-net` 0.9.1 (the
  smoltcp-backed release), with `esp-hal` 1.2.2, `esp-radio` 1.0.0-beta.1 and
  `esp-rtos` 0.4.0. I'm looking to migrate the Bridge to the newer `embassy-net`
  generation once the matching Espressif release is available; the reasoning is
  in [the Bridge dependency pin](docs/components/bridge.md#dependency-pin).
- **Firmware is source-only; the release has no prebuilt software binaries.**
  There are no published binaries, OTA updates or installers. Build from source:
  `probe-rs` and SWD for the robot, `espflash` for the Bridge, `cargo` for the
  Remote. The `0.1.0` release attaches the hardware fabrication files
  ([ADR-0069](docs/adr/0069-hardware-design-files-under-mit.md)); GitHub's source
  archives cover the source.

## How this was built

The AI workflow is part of the experiment. I use a deliberately small,
composable set of agent skills — [mattpocock/skills](https://github.com/mattpocock/skills) —
with an agent (DeepSeek V4.1 Flash in [Zed](https://zed.dev/)): grilling
sessions to settle a design before building, ADRs to record the decisions, a
code graph for navigation and impact checks, and incremental tickets. The bet is
that the method carries the work even on a cheap model; the evidence is the
repository's ADRs, host tests and bench results.

What AI did **not** do:

- **PCB** — designed by hand in KiCad. AI was used to discuss electronics
  questions and to review the schematic and board.
- **CAD design** — modelled by hand in FreeCAD. AI was used there only to
  discuss engineering questions (for example, whether to drive a track from the
  rear or the front). I later switched to SolidCraft for the better user
  experience; since it has no FreeCAD import, AI re-created some parts from STEP
  files and did convenience work — mainly answering usage questions, repairing
  assemblies broken by Flatpak, and placing the many track links around a track
  pod.
- **Electronics learning** — *Practical Electronics for Inventors*, *The Art of
  Electronics* and its learning companion *Learning the Art of Electronics*.
- **Ownership** — architecture, review, tests, bench measurements and the final
  decisions are mine. Code and documentation are drafted with the agent and
  co-reviewed; everything that requires hardware is verified on the bench.

## Roadmap

- [ ] **Floor-drop protection** — Make floor-drop protection reliable driving forward. Document the reverse sensor-placement limitation.
- [ ] **Rangefinder placement revision** — Revise the rangefinder placement in the chassis so floor-drop protection works in reverse. The rear sensor looks straight down and inboard, where the motor weight already has the robot tipping over the edge.
- [ ] **Tilt drive compensation** — Adapt motor power on slopes so the robot keeps the intended speed as the front raises or lowers.
- [ ] **Roll drive compensation** — Detect roll that threatens to topple the robot and stop it. Test and compensate straight-drive slip when one side is higher than the other.
- [ ] **Blocked, stalled and crashed detection** — Detect a crash against an obstacle: stationary with motors powered, sliding after an angled collision, or a violent IMU jolt. Also detect motors powered with encoders turning far less than expected or nothing; decide which sensors give reliable detection.
- [ ] **Closed-loop track speed control** — Close the residual and low-speed error left by the feed-forward motor curve. It may prove too heavy for the RP2350.
- [ ] **Straight-drive heading wobble** — The occasional heading wobble seen on Straight Drive is still an open tuning item.
- [ ] **Arc drive tuning** — Tune arc driving the way straight and rotation are tuned, using encoders and IMU for as much precision as possible. Pose and heading relative to a map are out of scope.
- [ ] **LiDAR obstacle detector** — Make the LiDAR a first-class obstacle detector using the robot's real footprint: how much room there is from the LiDAR centre to the front, sides and rear. Obstacles should raise the `ObstacleDetected` event.
- [ ] **Coast-and-Avoid** — Make the Drive Mode work on the assembled robot, using the footprint-aware LiDAR obstacle detector.
- [ ] **Pose and localisation in the map** — Give the robot its pose and position in a map from onboard sensing, using odometry and scan matching.
- [ ] **Occupancy grid mapping** — Let the robot build the occupancy grid map it localises in.
- [ ] **Room mapping Drive Mode** — A Drive Mode where the robot moves around and maps as far as it can.
- [ ] **Reach Point** — A Drive Mode where the robot is sent to a point N metres away and uses the LiDAR to find a path there. It is also the per-leg primitive for remote drive paths, and is experimental.
- [ ] **Remote drive paths** — Let the operator point and click a drive path on the Remote App's map and send it to the robot for execution.
- [ ] **Remote Drive Mode commands** — Let the Remote App command every Drive Mode.
- [ ] **Map save and push** — Save a robot-built map to the Remote App, and push a map from the Remote App to the robot for it to use. Relocalising after a push is experimental.
- [ ] **Room Scan panel visuals** — Improve the panel's room-scan drawing so continuous walls look continuous and the layout is clear. The data is good; the Remote App shows what can be done with it.
- [ ] **AI camera exploration** — Explore a plain camera board streaming images to the Remote App for detection, instead of one edge model on the Grove Vision AI V2. Low interest at the moment.

## Read next

- [Run the assembled robot](docs/operate.md)
- [Documentation index](docs/README.md)
- [Architecture — repo map and data flow](docs/architecture.md)
- Component pages: [robot](docs/components/robot.md),
  [bridge](docs/components/bridge.md), [remote](docs/components/remote.md),
  [bench](docs/components/bench.md)
- [Domain glossary](CONTEXT.md) and the [architecture decision records](docs/adr/)
- [Hardware notes](hardware/README.md)

## Author

Built by Rafael Koch ([@1-rafael-1](https://github.com/1-rafael-1)) in spare
time. The project grew out of [simple-robot](https://github.com/1-rafael-1/simple-robot) —
I got quite carried away, kept finding out more, and now even use it in part to test
workflows and concepts for work: the hobby feeds the job. By profession I work
in ERP consulting and software development management (20+ years); my degree is
in earth sciences. I'm an autodidact in electronics, embedded Rust and mechanical
design. I love this hobby because it has so many facets, and I rediscovered the
joy of learning. Contact: [rafael.koch@gmx.net](mailto:rafael.koch@gmx.net) or
GitHub issues. This is a solo spare-time project: issues and pull requests are
welcome, though replies may be slow.

## Thanks

This stands on a lot of open-source work. The firmware runs on
[Embassy](https://embassy.dev/) (`embassy-rp`, `embassy-executor`,
`embassy-time`, `embassy-sync`, `embassy-embedded-hal`, `embassy-futures`); the
Bridge on [`esp-hal`](https://github.com/esp-rs/esp-hal), `esp-radio`, `esp-rtos`
and `embassy-net` (with `smoltcp`); the Remote daemon on
[`tokio`](https://tokio.rs/) and [`axum`](https://github.com/tokio-rs/axum).
`defmt`, `heapless`, `sequential-storage`, `embedded-graphics`, `nalgebra`,
`micromath`, `nanorand`, `serde` and `clap` do a lot of the everyday work, and
`probe-rs` and `espflash` do the flashing.

The `rp235xb` footprints and 3D models are derived from the Raspberry Pi RP2350B
Minimal reference design, some footprints and symbols come from the EasyEDA
library, and the VL53L1X driver's initialisation and read sequences are ported
from `vl53l1x-simple` 0.2.0; see
[THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md).

## License

MIT — see [LICENSE](LICENSE). The hardware design files in `hardware/` are under
the same MIT licence ([ADR-0069](docs/adr/0069-hardware-design-files-under-mit.md)).

Portions are derived from the Raspberry Pi RP2350B Minimal reference design
(MIT); see [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md) for details.
