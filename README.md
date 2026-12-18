# explorer-robot

A tracked robot that is being built to explore a room on its own, keep a map of
it, and take drive paths from a PC. It is built around a custom RP2350B board,
with a 360° COIN-D6 LiDAR, two VL53L1X rangefinders, an ICM-20948 IMU, an ST7789
touch panel, an ESP32-C3 bridge for the network link, and a Grove Vision AI V2
camera that is not yet integrated. The firmware is written in Rust on
[Embassy](https://embassy.dev/); the PC side is a web app.

The chassis and PCB v0.1 exist, and the firmware runs on the board. The robot is
not yet assembled, so the autonomous modes have not run on a complete robot. It
builds on hardware experience from
[simple-robot](https://github.com/1-rafael-1/simple-robot).

![CAD assembly of the tracked chassis with LiDAR and front panel](docs/images/assembly_view.png)

*CAD assembly of the robot: tracked chassis, LiDAR and front panel.*

## State

| Area | State |
|---|---|
| Hardware | Chassis V1 is a demonstrator; it needs extending before the hardware can be mounted securely, and a second iteration is planned. PCB v0.1 is assembled and brought up on the bench. The robot is not assembled; panel, LiDAR, antenna, C3 bridge, rangefinders, RGB LED and cabling are still to mount, with space reserved for the AI camera. |
| Firmware | Board bring-up passes and the fitted components can be driven. Motor calibration measures a speed curve. The panel menu covers tests, calibration and LiDAR. LiDAR clouds stream over the Link. Coast-and-avoid is wired to the panel's LiDAR warm-up but has not run on an assembled chassis; attempt-straight-line and gap analysis are unwired. Room exploration is not implemented. The AI camera driver is not implemented. |
| Remote | Bridge firmware and remote daemon carry the network link. The web app connects, pairs, shows telemetry and the LiDAR room scan, and sends point-and-go. Drive and exploration UI are partial; the manual phone touch pass is not done. |
| Next | Integrate the PCB, cabling, panel, LiDAR, antenna, C3 board, rangefinders and RGB LED into the chassis, then drive in the real world, then finish the autonomous modes and room exploration. |

## PCB, bench and Remote App

![PCB v0.1 with connectors and wiring](docs/images/pcb-v0.1.jpg)

*PCB v0.1, assembled and wired for bench bring-up.*

![Bench setup with the PCB, panel, LiDAR, rangefinders and motors](docs/images/bench-bring-up.jpg)

*Bench bring-up: PCB, panel, LiDAR, rangefinders, RGB LED and motors.*

![Remote App showing a LiDAR room scan, robot pose and link status](docs/images/remote-app-room-scan.png)

*Remote App showing a LiDAR room scan, robot pose and link status.*

## Aim

The target is a tracked robot that explores a room, keeps its own map and pose,
and executes multi-stage drive paths sent from the web app. The robot owns the
map and localisation; the web app is the display and supervision surface. Once
the AI camera is integrated, the next extension is item search: the camera is
loaded with a model for an object, and the robot drives until it finds the object
or counts the instances it finds.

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
| Documentation | `docs/`, `CONTEXT.md` | The docs index, [architecture and data flow](docs/architecture.md), the [component pages](docs/README.md#component-pages), the [ADRs](docs/adr/), the [domain glossary](CONTEXT.md) and the README images — no Cargo target | [docs](docs/README.md) |

The robot workspace holds `link-protocol` and `link-core` under
`robot/crates/link/`, the async drivers under `robot/crates/drivers/`, and the
pure models under `robot/crates/models/`; see the [robot package
README](robot/README.md) for the bucket map.

## Quickstart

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
- **The robot follows Embassy master.** The root manifest's
  `[patch.crates-io]` pins `embassy-rp` and its companion crates to one embassy
  commit, updated as a set.
- **The Bridge stays on the released `embassy-net` 0.9.1.** `esp-hal` 1.2.2,
  `esp-radio` 1.0.0-beta.1 and `esp-rtos` 0.4.0 pin the released embassy crates,
  whose `xarxa-driver` generation does not match embassy master's. The Bridge
  moves once the Espressif crates ship the newer generation; the reasoning is in
  [the Bridge dependency pin](docs/components/bridge.md#dependency-pin).
- **Nothing is packaged.** There are no published binaries, releases, OTA
  updates or installers. Build from source: `probe-rs` and SWD for the robot,
  `espflash` for the Bridge, `cargo` for the Remote.

## AI use

Almost all code is written with heavy agent assistance in the
[Zed editor](https://zed.dev/), currently with DeepSeek V4.1 Flash. The model is
not one of the large frontier models; it is sufficient for this work, and
evaluating how far agentic workflows carry a project of this size is part of the
exercise. AI is also used to draft and format documentation and to maintain the
code and documentation graph with Graphify.

The PCB was not designed by AI. AI was used to discuss electronics questions and
to review the schematic and PCB; the circuit and layout were made by hand. The
CAD work was done in SolidCraft with AI Assistance only for converting STEP Files from my originl FreeCAD design into SolidCraft pasrametric parts so I could continue work without redoing sll.

Code is co-reviewed with AI and tested, including on the hardware where a change
requires it. Documentation is co-reviewed with AI.

## Read next

- [Documentation index](docs/README.md)
- [Architecture — repo map and data flow](docs/architecture.md)
- Component pages: [robot](docs/components/robot.md),
  [bridge](docs/components/bridge.md), [remote](docs/components/remote.md),
  [bench](docs/components/bench.md)
- [Domain glossary](CONTEXT.md) and the [architecture decision records](docs/adr/)
- [Hardware notes](hardware/README.md)

## License

MIT — see [LICENSE](LICENSE).

Portions are derived from the Raspberry Pi RP2350B Minimal reference design
(MIT); see [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md) for details.
