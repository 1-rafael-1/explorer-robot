# Explorer Robot — Domain Glossary

> This glossary records the canonical terms for the explorer-robot v3 firmware. It is a living document — update it whenever a term is resolved during design or implementation.

## Hardware

- **Weight Distribution** — Motors (~400g) at the rear, battery (~100g) at the front. Remaining components (PCB, LiDAR, rangefinder) biased forward to achieve roughly centered center of mass for even track pressure and stable climbing.
- **Track** — Left or right side of the robot. Each track has three sprockets: rear drive sprocket (motor-coupled, toothed), middle road wheel (weight-bearing, smooth), and front idler (tensioner, smooth). Rear drive keeps the bottom track run in tension under load, maximizing traction and preventing track bunching.
- **Motor** — A single JGB37-520 6V 165RPM DC motor with hall encoder. Two motors (one per track).
- **Motor Driver** — The TB6612FNG dual H-bridge chip. Controls direction (via direct GPIO) and speed (via PWM) for both motors. One standby pin enables/disables the driver.
- **Encoder** — Two-channel (A/B) hall encoder on each JGB37-520 motor, read as a single-channel rising-edge pulse counter via PWM input mode. The encoder is on the motor shaft (11 pulses per motor revolution) behind the 30:1 gearbox, giving **330 pulses per sprocket revolution**. The counter measures rotation only, so direction is inferred from the motor command rather than measured from the A/B phase.
- **IMU** — ICM-20948 9-axis inertial measurement unit (accelerometer, gyroscope, magnetometer). Connected via dedicated SPI bus (CS, SCK, MOSI, MISO). Its **VDDIO is 1.8 V only** (1.71–1.95 V, unlike the MPU-9250), so it runs on a dedicated 1.8 V rail and its SPI and INT lines are level-shifted to the 3V3 MCU (ADR-0017). The CS line is pulled up to 3V3 on the MCU side (`R46`, 2.2 kΩ) so the IMU stays deselected while the RP2350 is in reset; firmware resets the IMU before verifying its identity.
- **LiDAR** — COIN-D6 360° spinning dTOF LiDAR on dedicated UART0 (core1): MCU TX on GPIO28, MCU RX on GPIO29, with an active-high TPS22917 high-side load switch on GPIO30. The 5 V branch is switched; the connector ground is solid. Emits continuous scan data at a native 0.9° resolution (400 points per revolution) with distances in millimetres, over UART at 230400 baud 8N1 with a start/stop command protocol. Driven by the `coin-d6` workspace crate on core1, and powered only while a mode needs it. Its UART is quiesced, deinitialized, and both TX and RX are tri-stated before the branch is switched off (ADR-0023).
- **AI Cam** — Grove Vision AI V2 on-device ML camera module (Himax WiseEye2), on a PIO0 UART (core0): MCU TX on GPIO24, MCU RX on GPIO25, with an active-high TPS22917 high-side load switch on GPIO23. The module requires a 5 V input (its Grove `VCC` feeds an on-module 3.3 V buck); the branch is switched from `+5V`, and its UART is 3.3 V. Not yet integrated — pins reserved only. The PIO transport leaves hardware UART1 free for the expansion connector (ADR-0021). Its UART is quiesced, its PIO state machines are dropped, and both pins are tri-stated before the branch is switched off (ADR-0023, ADR-0027).
- **Expansion** — The port for a second MCU on UART1, built as two JST-PH 2.0 mm connectors. `J9` (`EXP.PWR`) carries switched 5 V on pin 1 and ground on pin 2, from a TPS22917 high-side load switch enabled by `EXP_PWR` (GPIO32). `J10` (`EXP.DATA`) carries, in pin order, `EXP_TX` (GPIO36) and `EXP_RX` (GPIO37) through 100 Ω series resistors, then `EXP_EN` (GPIO34), `EXP_BOOT` (GPIO35) and `EXP_IRQ` (GPIO33) through 1 kΩ. The port is 5 V-powered and 3.3 V-logic; the expansion board regulates its own 3.3 V. Firmware support is not implemented. It is not hot-pluggable, and the signal lines have no ESD protection. Before the branch is switched off, UART1 is quiesced, `EXP_TX` is tri-stated, `EXP_EN` is held low and `EXP_BOOT` is left low or high-Z (ADR-0021, ADR-0023).
- **Load Switch** — TPS22917 high-side load switch used on each switched branch (5 V for the AI camera, LiDAR, expansion connector and panel). 1–5.5 V, 2 A, active-high enable, adjustable rise (`CT` to `VIN` through 1 nF on each branch), QOD, and true reverse current blocking; no current limit. Each branch has a 1 µF input capacitor and a pulldown on its enable (the TPS22917 also has a smart pulldown). See ADR-0010, ADR-0021, ADR-0023 and ADR-0027.
- **Switched Branch** — A load behind its own TPS22917: the LiDAR, expansion connector, panel and AI Cam on 5 V. Before a branch is powered down, its protocol is stopped, its UART is quiesced and deinitialized, and its MCU-side lines are tri-stated; only then is `*_PWR` deasserted. On power-up the branch is powered first, its rise time elapses, and then its UART is brought up and its control lines are driven. See ADR-0023.
- **Quiesce** — To stop a branch's protocol, drain the UART's software buffer, and wait for the hardware transmitter to go idle before removing the UART from its pins. Quiescing is not the same as dropping the UART object.
- **Tri-state** — To release an MCU pin to high impedance with no pull, so it cannot source current into an unpowered branch. A branch's UART lines are tri-stated rather than driven low; a driven low is a break condition.
- **Branch Off-state** — The state of a switched branch after its protocol is stopped, its UART is quiesced and deinitialized, its MCU-side lines are tri-stated, and its `*_PWR` enable is low. No MCU pin may source current into the branch in this state.
- **Front Rangefinder** — VL53L1X (TOF0400C) time-of-flight module at the front of the enclosure, angled down and forward, on dedicated I2C0 (GPIO16/17). Its `XSHUT` is GPIO1 and its `INT` is GPIO2; it runs from the unswitched `+3.3V` rail through a 6-pin JST-PH connector (ADR-0026). Detects floor drops and near-field obstacles ahead.
- **Rear Rangefinder** — VL53L1X (TOF0400C) time-of-flight module at the rear of the enclosure, angled down and backward, on dedicated I2C1 (GPIO26/27). Its `XSHUT` is GPIO3 and its `INT` is GPIO31; it has the same power and connector treatment as the front unit (ADR-0026). Detects floor drops and near-field obstacles behind when reversing.
- **Rangefinder Pair** — The front and rear VL53L1X modules together. Their buses are electrically separate, so both keep the default `0x29` address without XSHUT sequencing. The pair is a floor-drop/near-field sensor; feeding it into obstacle avoidance is deferred (ADR-0026). It is armed on demand, and both sensors must be **Armed** for motion (ADR-0048).
- **Panel** — The 2.8″ 240×320 (320×240 landscape) ST7789 TFT display module and its resistive touch layer, sharing a full-duplex SPI1 bus. Its 5 V branch is switched by a TPS22917 high-side load switch enabled by `PANEL_PWR` (GPIO0, ADR-0024). The robot's only input and output surface: the Display draws, the Touch Panel senses.
- **Display** — The Panel's drawing surface: a 320×240 landscape framebuffer of 4-bit palette indices (two pixels per byte), rendered to the ST7789 controller through the touch UI's 16-colour palette.
  _Avoid_: OLED, screen
- **Palette** — The fixed set of 16 colours the Display can show, owned by the touch UI. Index 0 is the background and is the fallback for any colour outside the set.
  _Avoid_: colour map, lookup table
- **RGB LED** — Common-cathode RGB LED. Indicates battery state (green → yellow → red) from pack voltage and obstacle alerts (flashing red).
- **Battery** — 2S LiPo (twin 18650, 8.4V max). Placed at the front to counterbalance the rear-mounted motors (~400g combined). Voltage read via ADC. Motors compensated to 6V target.
- **Pack Voltage** — The estimated pack-terminal voltage: the ADC divider directly measures the protected `+8V` rail, and the measurement adds the idle-load cable and reverse-polarity FET drop (`PACK_DROP_K / rail`, ADR-0019). Motor current adds further drop, so this is an estimate, not an independent terminal measurement. Drives the RGB LED's battery indication and the panel/Link telemetry.
- **Standby Pin** — Direct GPIO that enables/disables the TB6612FNG motor driver. Active high.
- **Pin Group** — The RP2350B GPIO assignment keeps each peripheral on a contiguous run of pins (motor 4–12, RGB 13–15, I2C0 16–17, IMU 18–22, camera 23–25, I2C1 26–27, LiDAR 28–30, expansion 32–37, touch 38–39, battery 40, display 41–47) so its harness leaves the package as one bundle; the panel power switch is the point-to-point exception on GPIO0 (ADR-0024), and the rangefinder `XSHUT`/`INT` lines are point-to-point on GPIO1–3 and GPIO31 (ADR-0026). No spare GPIOs remain. See ADR-0022.

### LiDAR

- **Spin** — The physical 360° revolution of the LiDAR: 400 points at the native 0.9° resolution. It is the revolution itself, distinct from the Snapshot that carries its captured data.
- **Snapshot** — The captured data for one Spin, as returned by `read_scan`: a single-revolution `Scan` value.
- **Point** — One LiDAR return, `{ angle_deg, distance_mm, intensity }` (bearing in degrees, range in millimetres as an `Option` — `None` means no return — and return strength 0–255).
- **Ring-start** — The packet flag (`T == 1`, the low bit of the `CT` byte) that delimits the start of a new spin.
- **Bucketise** — Reduce one Spin onto a fixed angular grid (the Cloud's 1° / 360 slots), keeping the nearest valid return per bucket. The live path's only post-processing step; it does no cross-Spin math.
  _Avoid_: aggregate, binning
- **Fusion** — Combine several Reductions on the same grid with a median/mean and a validity ratio. Optional and caller-composed; never used by the live path.
  _Avoid_: aggregation
- **Reduction** — The fixed-grid output of Bucketise or Fusion: one Bucket representative per angular bucket, carrying its effective `resolution_deg`.
- **Validity ratio** — A **Fusion** parameter: the minimum fraction of Spins that must report a valid (`distance_mm.is_some()`) sample at an angular bucket for that bucket to be kept; otherwise the bucket is emitted as a no-return. It is not a property of the live path, which bucketises one Spin.
- **Bin representative** — The single LiDAR return chosen to stand for the native samples that fall into one angular bucket, produced by **Bucketise**. It is the *nearest valid return*, so coarsening a bucket never hides a closer obstacle (not the first sample, strongest return, or a mean).
- **Aggregate** — Retired. The old one-call composite that resampled and fused several Spins; replaced by caller-composed **Bucketise** then **Fusion**, and preserved only as the `lidar-legacy-oracle` test/bench oracle.
  _Avoid_: aggregation, aggregate
- **Stationary Fusion** — Rejected. No decision is made while the robot is stationary, and fusing Spins captured while moving smears the scene.
- **Decision debounce** — The future false-positive mechanism: require N consecutive single-Spin frames to agree before a decision, and never fuse points while moving.
- **Warm-up** — The post-`start` phase during which revolutions are discarded until the rotor reaches steady-state speed. Settling is proxied by the per-revolution point count stabilising near the native 400 (as opposed to plateauing below it, or exhausting a spin budget).
- **Enabled** — The LiDAR's lifecycle state: `Off`, `Warming`, `Streaming` or `Failed`. A mode enables the sensor when it needs perception and disables it when it is done; at most one mode needs perception at a time, and the enabled sensor serves data to every reader.
- **No Return** — A bin for which no valid range was measured. It is not an obstacle, and it must not be read as a clear angle: gap selection never treats it as navigable.
- **Front Sector** — The angular window about dead ahead that the Coast-and-Avoid stop test sweeps: ±45° by default, with a 30 cm stop threshold.
- **Room Scan** — The operator-initiated mode that renders live Spins as a radar on the Display, for verifying the LiDAR and surveying a room. It does not drive.
- **Seen Polygon** — The region the scan measured: the star-shaped polygon from the scan pose out to every return, with a radial notch at each No Return. A Remote App display concept computed from the returns at render time.
  _Avoid_: visibility polygon, free space
- **Occlusion Shadow** — The region the scan cannot see: the complement of the Seen Polygon within the view. It is inferred, never measured; it is neither a No Return nor free space. The Remote App labels this layer _Unseen space_ in its legend and fills it with translucent red.
  _Avoid_: blind spot, no-visibility layer
- **Occlusion Edge** — A boundary of the Occlusion Shadow: a significant range step between adjacent returns, or the chord between the two returns that flank a No Return notch. The Remote App draws it dotted.
  _Avoid_: shadow line, ray, chord

### Rangefinder

- **Floor Drop** — The condition that the floor has dropped away beneath the
  front or rear sensor, derived from valid readings beyond the threshold and
  the fail-safe hold. It is not an obstacle; it raises its own
  `FloorDropDetected` edge. _Avoid_: ledge detection, cliff.
- **Rangefinder Reading** — One decoded reading from one VL53L1X: the
  classified reading, the decoded **Range Status**, the raw 8-bit code and the
  signal/ambient/SPAD diagnostics. There is no `8190` sentinel. _Avoid_: sample,
  measurement (ambiguous with the LiDAR **Snapshot**).
- **Range Status** — The VL53L1X's 8-bit completion code at the first byte of the
  `0x0089` result block; `9` with a non-zero stream count and `8` (min-range
  clipped) complete, and the other codes name conditions. It is not the ST PAL
  0–5 status. _Avoid_: quality, confidence.
- **Valid Reading** — A Rangefinder Reading with Range Status `9` and a non-zero
  stream count, or `8` (min-range clipped). There is no magic out-of-range
  distance. Only valid readings set or clear a floor decision; an invalid or
  no-target streak holds the last decision, then fails safe to **Drop** after the
  invalid hold.
- **No Target** — A status classification (`4`, `5`, `13`, and raw `9` with a
  zero stream count), not a magic distance. It is neither floor nor a valid far
  reading.
- **Invalid Reading** — A Rangefinder Reading whose Range Status is
  synchronization (`18`), no-update (`255`), a scene status (sigma, wrap or
  crosstalk) or a fault code; its range is not trusted.
- **Rangefinder Fault** — A status that may drive recovery: hardware,
  no-update and unknown. No-target, min-range, min-clip, no-wrap-check,
  synchronization, sigma, wrap and crosstalk hold the decision and fail safe
  but never reset a healthy sensor; a reset cannot change a scene condition
  (ADR-0052).
- **Floor-Drop Protection** — The pair's armed state: `Off`, `Arming`,
  `Armed`, `Degraded` or `Failed`. It is distinct from **Floor Drop**; motion
  requires `Armed`. _Avoid_: rangefinder state.
- **Floor-Drop Gate** — The drive pre-flight that arms the pair and requires
  `Armed` plus a clear `FLOOR_DROP` before the first motor command.
- **Rangefinder Test** — The panel-only Procedure that streams both sensors'
  seven-row readout, plus the pair state, aggregate floor state and threshold.
  Its readout never enters Activity State or the Link Protocol; the Procedure
  itself is an ordinary Activity with an identity and a running screen.
- **Rangefinder Test Readout** — The live two-column block inside the Rangefinder
  Test's running screen: per sensor, seven rows (protection state, range, status,
  signal, ambient, floor state and age) plus the pair/floor/threshold footer. The
  status row shows the decoded name and raw code; `Sig`/`Amb` show tenths of
  Mcps. It is not part of Activity State.

### Touch

- **Touch Panel** — The 2.8″ 240×320 SPI panel's resistive touch layer, and the robot's sole operator input. Its controller IC is unmarked; the XPT2046/TSC2046-class protocol is an assumption confirmed on the bench.
- **Touch Sample** — One raw reading from the touch panel: X, Y, and the two Z (pressure) channels in unfiltered 12-bit counts.
- **Touch Calibration** — The mapping from raw touch counts to screen pixels, measured at the panel's corners.
- **Reference Calibration** — The vendor reference board's raw endpoints, shipped as `Calibration::REFERENCE`; uncalibrated, and not measured on this robot's panel.
- **Measured Calibration** — This robot's panel raw endpoints, measured from the corner calibration targets and recorded as `Calibration::MEASURED`.
- **Calibration Target** — A marked point on the display at a known screen coordinate, touched during calibration to pair a raw reading with that coordinate.
- **Touch Pressure** — A position-independent resistance proxy derived from a touch sample's two Z channels, distinguishing a firm press from a light one; a proxy, not a calibrated physical pressure.
- **Touch IRQ** — The touch controller's active-low pen-down interrupt line (`PENIRQ`).
- **Shared SPI Bus** — One SPI bus carrying more than one device, arbitrated by chip select and per-device configuration (the Display and Touch Panel share SPI1). The touch header's `T_CLK`/`T_DIN`/`T_DO` are the shared `SPI1_SCK`/`SPI1_MOSI`/`SPI1_MISO` nets; only `T_CS` and `T_IRQ` (`PENIRQ`) are dedicated touch GPIOs.

### Menu

- **Menu Entry** — One entry of the Panel's menu tree, carrying its label, the screen it opens, and the screen the header Back returns to. An entry is a submenu, a Procedure, or a screen. Entries are named, not positioned, so reordering a menu cannot change what an entry starts.
  _Avoid_: option, row, index
- **Running Screen** — The Panel's status screen shown while an Activity State is live: the Activity's title, a Stop action, and either a phase body or a typed readout (**IMU Test Readout** or **Rangefinder Test Readout**). It becomes a Result Report on a successful or failed finish; an operator Stop clears the Activity and returns to the parent menu.

### System Info

- **System Info** — The Main Menu's read-only section menu and its detail pages. Its entries are **Firmware**, **Power**, **Calibration**, **Runtime** and **Sensors**; every page is data-only, fits the 12-row budget at an 11-pixel pitch and never scrolls. The same **SystemInfo** snapshot feeds the menu and every page (ADR-0062).
  _Avoid_: diagnostics screen, about page
- **Info Section** — One entry of the **System Info** section menu. `Firmware`, `Power`, `Runtime` and `Sensors` open a detail page; `Calibration` opens a nested submenu of **Motor Cal**, **Motor Curve**, **Distance**, **DMP**, **Attitude** and **Drive Tuning**. Back returns to the section menu, or from a calibration page to its submenu. There is no Link section: the Link screen is already the one Link view.
- **Runtime** — The **System Info** detail page for the running process: uptime, the boot-time reset cause, the version, the commit and the link-protocol version. The reset cause comes from the boot leaf, not a live read (ADR-0062).
- **Sensors** — The **System Info** detail page for the sensor lifecycle states: the LiDAR, the rangefinder pair and each sensor, and the IMU. It reads `—` for a sensor with no lifecycle accessor rather than inventing a state.

## Architecture

- **Core0** — Runs the orchestrator, drive subsystem, encoder reader, UI (Display, Touch Panel, RGB LED), IMU (SPI0), the two I2C buses (front and rear VL53L1X rangefinders) and their shared task, flash storage, and the main event loop.
- **Core1** — Runs the LiDAR task: the `coin-d6` driver, its on-demand high-side power lifecycle (including UART quiesce, TX/RX tri-state and UART deinit), and the spin-to-point-cloud mapping.
- **Local Operation** — The robot's behaviour with no Link Port power, no Bridge and no Wi-Fi: boot, every Procedure, every panel screen and every safety edge work; the Link Port is additive. A future Remote-only feature must not make a local safety or motion path depend on it. Floor-drop protection is local; if the pair cannot arm, motion is refused rather than run unprotected (ADR-0048).
  _Avoid_: offline mode, standalone mode
- **Orchestrator** — Central event loop. Waits for events from the system event channel and dispatches them: calibration events → initialization module, obstacle/battery events → behavior handlers, lifecycle events → UI subsystem, sensor events → logged or forwarded. Pure routing — no domain logic.
- **Event System** — Typed, multi-producer single-consumer event channel (capacity 64). Sensor tasks and input tasks raise events; the orchestrator consumes them. The seam between producers and consumers.
- **Behavior Handler** — A module under `task/behavior/` that reacts to specific event types. Domain logic lives here — obstacle fusion (perception atomics + EmergencyBrake interrupt), battery state updates, obstacle avoidance completion. Called by the orchestrator.
- **Task Spawn Order** (core0) — Tasks are spawned in dependency order: orchestrator → battery → rgb_led → motor_driver → encoders → drive_queue_executor → drive → panel → rangefinder → imu → remote_link → flash_storage → testing → calibration → startup. Core1 runs only the LiDAR task. Coast-and-avoid and the Room Scan are started on demand from the UI, not at boot.

### Message Passing

Three data flow patterns coexist, chosen by latency requirements:

- **Event bus** — Semantic events (obstacle detected, button pressed, calibration loaded) flow through `Events` channel → orchestrator → handlers. Used for state changes that multiple consumers may care about.
- **Direct channels** — High-frequency sensor data (encoder pulses, IMU orientation) flows point-to-point via dedicated `Channel`s directly into the drive subsystem, bypassing the event bus. Avoids event channel congestion.
- **Perception atomics** — `LIDAR_OBSTACLE` and the floor-drop atomics (`FLOOR_DROP` aggregate plus `FLOOR_DROP_FRONT`/`FLOOR_DROP_REAR`) provide lock-free reads on the hot path. The `LiDAR` task writes the obstacle flag and the rangefinder task writes the floor-drop flags; read by Drive Modes and the UI without acquiring a mutex. `FLOOR_DROP` is the OR of the pair's per-sensor states.

### Remote Link

- **Link Protocol** — The framed binary contract on UART1 between the robot and the Bridge, carried over the network to the Remote. Three consumers share it: the robot firmware, the Bridge firmware and the PC daemon. It carries frames, not domain objects. Since 2.2.0 it also carries each component's **Build Identity**: the robot answers `GET_IDENTITY` (`0x0008`) and the Bridge originates `BRIDGE_INFO` (control `0x0006`, stream `0x0008`) (ADR-0063). The 2.3.0 bump added the reverse Distance Calibration ProcedureId `0x0010` (ADR-0066). The 2.4.0 bump implemented the reserved `LOG` Stream (`0x0014`) for Firmware Logs (ADR-0070). The 3.0.0 major changed `LIDAR_CLOUD` from centimetres to millimetres (ADR-0071).
- **Link Port** — The connector and switched 5 V branch that carries the Link Protocol to the Bridge (`J9`/`J10`; firmware `RemoteLinkResources`). The PCB keeps its `EXP_*` net names.
- **Bridge** — The expansion board's role: network ⇄ UART1 translation. It parses the envelope (magic, class, id, length, CRC), forwards latest-wins per stream, synthesises flow-control hints, and is a peer for three control messages: it emits `THROTTLE`, consumes `BRIDGE_CONTROL`, and originates its own `BRIDGE_STATUS` snapshot (ADR-0042). It interprets no other payload. It is also the **network edge**: it broadcasts the **Discovery Beacon**, authenticates the one Remote against the **Pairing Token** before forwarding any frame, and enforces the single client (ADR-0037).
- **Bridge Presence** — The Bridge's assertion of `EXP_IRQ` high once its firmware and UART are ready. A level sampled after the branch is powered; it says the board is attached, not that a Remote is connected.
- **Bridge Status** — The Bridge's 1 Hz link and resilience snapshot: RSSI, channel, station state, setup/link flags, UART/watchdog counters and the **Station Network**'s SSID. The Bridge sends the same 61-byte payload to the robot as an unacknowledged control frame (`BRIDGE_STATUS`, `0x0005`) and to the daemon as a coalesced stream (`0x0007`); it is Bridge-originated in both directions and the robot does not relay it (ADR-0042, ADR-0050). It does not carry the build: the separate 16-byte `BRIDGE_INFO` (control `0x0006`, stream `0x0008`) carries the **Bridge Identity** every 10 s, so the 1 Hz snapshot keeps its shape (ADR-0062, ADR-0063).
- **Link Task** — The core0 task that owns the Link Port's power, UART1 and the robot side of the Link Protocol (the firmware's Link Task module). It samples the state modules for streams and forwards the curated events. It also publishes the Bridge Status snapshot (`LinkCore::bridge_status()`) into `state::link` for the panel.
- **Remote** — The PC-side client: a Rust daemon plus the **Remote App**. The daemon owns the Session and the protocol; the Remote App draws pixels.
- **Remote App** — The browser app the Remote serves at `/`: the operator's view and command surface over the **App Boundary**. It holds no robot authority; its state is a view of the **App Snapshot** and the live streams, never a second source of truth.
  _Avoid_: web app, SPA, frontend, UI (the panel is the UI)
- **Target Point** — A point in the **World Frame** that the **Remote App** has been asked to reach. The app turns it into a rotate and a drive leg and reports the outcome; it is not a planned route and carries no authority.
  _Avoid_: goal, destination, target pose
- **Relay** — The Remote's app-facing component: one JSON WebSocket and the Remote App, translating the Link Protocol into the versioned contract and retaining the latest snapshot and a bounded event replay. It owns no robot authority and names no process; a server implementing the same path, schema and semantics is interchangeable (ADR-0038, ADR-0039). It is one build with the app it embeds, so its **Relay Identity** is the daemon's compiled stamp, served at `/version.json`.
  _Avoid_: server, backend (they name a process)
- **App Snapshot** — The Relay's reload-safe retained state: the latest sample of each Stream, the last terminal Activity sample, a bounded Event replay, the Catalogue and the `identity` object naming the robot, Bridge and Relay **Build Identity**, sent on connect and whenever the robot Session is re-established (ADR-0039, ADR-0063). The JSON message is `snapshot`.
  _Avoid_: Snapshot (ambiguous with the LiDAR Snapshot), state dump, cache
- **App Boundary** — The versioned JSON contract between the Relay and the app: one `/ws` WebSocket, centimetres and counter-clockwise degrees (LiDAR scan ranges are millimetres, ADR-0071). Additive by default; a breaking field change replaces the field and bumps `hello.protocol` (ADR-0038, ADR-0039).
  _Avoid_: API, REST
- **Frame** — One Link Protocol unit: a fixed 12-byte header followed by up to 1024 payload bytes. The header skeleton is frozen across major versions; only flag meanings and payload semantics may change. The maximum frame is 1036 bytes robot→PC and 268 bytes PC→robot.
- **Stream** — A lossy, latest-wins robot→PC channel identified by a stream id. One pending snapshot per stream, sequence numbers for gap detection, no acknowledgement. A dropped snapshot is never retransmitted.
- **Command** — A reliable PC→robot request identified by a command id. Commands are absolute and idempotent by construction, sequenced per Session epoch, acknowledged, deduplicated and retried. An unacknowledged command is indeterminate, not failed.
- **Event** — A reliable, rare robot→PC edge notification identified by an event id and sequenced per Boot Id. The Remote acknowledges it and deduplicates by `(boot_id, seq)`.
- **Control** — A link-management frame: `HELLO`, `HELLO_ACK`, `PING`/reply and `THROTTLE`. Control frames are not domain data.
- **ACK** — The reply to a Command or Event: the same class, id and seq with the `IS_ACK` flag and a status byte. `IS_ACK` reverses the normal direction for commands and events.
- **Session** — The Remote's claim on the robot. On the wire it is a liveness lease: a `HELLO`/`HELLO_ACK` handshake carrying an epoch and capabilities, renewed by any valid PC→robot frame and expiring after 5 s. The daemon owns the Session; the robot keeps only link state and streams at baseline without one.
  _Avoid_: connection, login
- **Peer** — The Remote as the robot's link state sees it: the source of valid PC→robot frames, known only by the frame timestamp and the link state it carries. The robot keeps no object for it and grants it no authority. The Link Task tracks `NoPeer` (no valid frame since the link was enabled) and `PeerLive` (a frame within the Deadman); `peer_lost` is the one-shot edge out of `PeerLive`.
  _Avoid_: client, operator, user (the operator may be at the panel); attached (that is **Bridge Presence**); connected (that is the **Session**)
- **Epoch** — The 32-bit value a Remote chooses for its lifetime and sends in `HELLO`. A new epoch resets the robot's command dedupe state.
- **Boot Id** — The 32-bit value the robot returns in `HELLO_ACK`, minted for each powered link period. A change tells the Remote that its in-flight commands are void and lets the event sequence restart safely. A Bridge reset keeps it; a Link Port power-down mints a new one.
- **Throttle** — An advisory per-stream rate or pause hint sent by the Bridge or the daemon when a buffer is filling. The robot may ignore it; the link uses throttle hints, not credits.
- **Requested Rate** — The per-stream rate the Remote asks for in `HELLO`: which streams it wants and how often, lasting for the Session. It is a subscription, not a hint. A `Throttle` may lower or pause it temporarily; the robot applies the most restrictive of the two and reverts to the Requested Rate (or the baseline) when the hint expires.
  _Avoid_: subscription, preference (the wire field is a rate)
- **Capabilities (Caps)** — The 32-bit mode bitset exchanged in `HELLO`/`HELLO_ACK`: delta cloud, pose trail, map, fragmentation and throttle support. It negotiates optional behaviour, not individual streams, events or commands; unknown ids are handled by the ignore/reject rules.
- **Procedure Id** — The stable 16-bit wire identity of an Activity: `0` is idle, `1` is boot, `2..` name an Activity — the startable ones are Procedures, and `0x000D` is the Activity-only **Manual Drive**. Never reused; the firmware maps `Activity` onto it with an exhaustive match, so adding an Activity forces a wire decision (ADR-0031, ADR-0034).
- **Catalogue** — The robot's list of startable Procedures (id, label, flags and parameter schema) served by `GetCatalogue`. The Remote keeps no duplicate Procedure table. It lists startable Procedures only; **Manual Drive** is an Activity id, not a Catalogue entry.
- **Volatile Command** — A relative, non-idempotent command (`DriveDistance`, `RotateBy`). It is at-most-once within a Session epoch and is never auto-retried after a boot change or an indeterminate outcome; the operator re-issues it. Procedure start/stop and `StopMotion` are not volatile.
- **Deadman** — The robot's 2 s peer-silence failsafe: while a Remote-originated claim is live, 2 s without a valid PC→robot frame is a **Link Loss**, and the claim is stopped with `EmergencyBrake` through the one stop verb. Owned by the Link Task's `LinkCore::tick`, which moves from `NoPeer` to `PeerLive` on the first frame in a powered link period and back when the 5 s lease expires; `peer_lost` is the one-shot edge after 2 s of silence. It never uses Bridge Presence and never touches panel-originated work (ADR-0035).
- **Link Loss** — The Deadman's verdict: a Remote-originated claim is live and no frame has arrived for the deadman timeout. A `Procedure` records `Failed("Link lost")` so the panel holds a Result Report; a Manual Drive clears to Idle and reports through its completion event. The daemon sends `PING` at 1 Hz so a healthy but idle Session cannot look like a loss (ADR-0035).
- **Setup Mode** — The Bridge's bounded provisioning state: a WPA2 SoftAP `ExplorerRobot-XXXX` with a captive portal, raised when the credential record is missing, after 5 minutes without a station link, or when the panel asks, and expiring after 10 minutes. The setup AP serves the portal only; the Link Protocol listener binds to the station interface, so the robot is never commandable over it. The setup password is public by design; trust is the Remote's (ADR-0036).
- **Radio Session** — The Bridge's radio and provisioning state: whether it is provisioned, the **Station Network** it is joining or associated with, whether the **Setup Mode** window is open, and the portal's status. It is the state the Bridge's association, reconnect and provisioning decisions act on. It is not the Remote's **Session**.
  _Avoid_: Bridge session, radio connection, Wi-Fi session, connection state
- **Device Name** — The Bridge's operator-facing name, `ExplorerRobot-XXXX`, where `XXXX` is the last two bytes of the Wi-Fi station MAC in upper-case hex. The station interface uses the base MAC and the setup AP differs only in the first octet's local-admin bit, so both derive the same suffix. The name is sent as the DHCP hostname (option 12) and is the **Setup Mode** AP's SSID. The **Discovery Beacon**'s name field is 16 bytes and cannot hold all eighteen, so it carries the short form `Explorer-XXXX`: the same suffix, a shorter prefix.
  _Avoid_: SSID (that is the **Station Network**), hostname (one representation of the name)
- **Station Network** — The Wi-Fi network the Bridge joins as a station, identified by its SSID (1–32 bytes). The Bridge learns it from the **Credential Record**, not from a scan, so the Link screen and the Remote App can name it as soon as the Bridge has a station credential pair — including while the station is still connecting. The display is read-only. It is not the **Setup Mode** access point's own network.
  _Avoid_: network name, joined network, Wi-Fi name
- **Credential Record** — The Bridge's versioned, CRC-checked store of the station SSID, passphrase and the **Pairing Token**, written with `sequential-storage` to the dedicated `bridge_data` data partition. A missing record, wrong magic, wrong version, bad CRC, bad flags, an out-of-range credential field or an invalid token means unprovisioned and fails closed into **Setup Mode**. It survives an application firmware update but not a flash erase or a partition-layout change (ADR-0036).
- **Bridge Control** — The acked control frame `BRIDGE_CONTROL` (`0x0004`, robot → Bridge) that asks the Bridge to forget the network and enter **Setup Mode**. The Bridge consumes it instead of forwarding it and ACKs with a status plus the setup SSID and password, which the panel shows. It is local only; the Remote cannot send it (ADR-0036). Its reserved action byte also carries "show pairing code" (1) and "rotate pairing code" (2), which answer with the twelve-character code; action 0 clears the network and rotates the token, and action 2 drops any live authenticated session (ADR-0037).
- **Discovery Beacon** — The Bridge's 3-second UDP broadcast on the station interface: magic, protocol major, a MAC-derived device id, a display name, the Link Protocol port and flags. It carries no secret; the daemon listens, deduplicates by device id and caches the last endpoint. It is not Link Protocol traffic and the robot never sees it (ADR-0037).
- **Pairing Token** — One 60-bit secret per robot, generated from the hardware TRNG at first boot and stored as twelve unambiguous base32 characters (no `I`, `L`, `O` or `U`) in the **Credential Record**'s token slot. Those twelve characters' bytes are the HMAC key. The panel's `Link` screen displays the code in three groups of four; the operator types it into the app once and the daemon stores it. The token is never sent on the wire: the Bridge and the daemon prove knowledge of it in a mutual HMAC-SHA256 challenge-response before the first frame, so an unauthenticated client cannot reach the robot or keep its lease alive. Rotatable from the panel without a reflash (ADR-0037).

### Build Identity

- **Build Stamp** — The identity compiled into a deployed package: the package's manual version (`CARGO_PKG_VERSION`), the eight-character short commit, a dirty flag and the build time. There is no branch. The commit is authoritative, the version is a human label, the dirty bit stops an uncommitted build from claiming the commit, and the build time distinguishes two dirty builds. It is compiled in by the build script and never stored in flash (ADR-0062).
  _Avoid_: version (that is the label), tag (that is a distribution event)
- **Build Identity** — The neutral, copyable form of a **Build Stamp** that the panel, the link model and the App Boundary carry: version components, the optional short commit, the dirty flag and the build time. An unknown commit or an absent identity renders `—`, never a guessed value (ADR-0062, ADR-0063).
- **Robot Identity** — The robot firmware's **Build Identity**, read from its compiled stamp. The panel's Firmware page and the app's `identity.robot` show it; the daemon fills the app value from `GET_IDENTITY` (ADR-0063).
- **Bridge Identity** — The Bridge firmware's **Build Identity**, carried by `BRIDGE_INFO`. The robot retains it in **Link State** with its own freshness; the app's `identity.bridge` comes from the Bridge stream. On an old Bridge it is absent and reads `—` (ADR-0063).
- **Relay Identity** — The daemon's **Build Identity**, which is also the embedded app's because the daemon compiles the assets in. It is the app's `identity.relay` and the body of `/version.json` (ADR-0063).

## Firmware Logs

- **Firmware Log** — One diagnostic log record emitted by the robot firmware. High-rate Firmware Logs are compiled only under the `telemetry_logs` build feature; the default build is quiet. The orthogonal `remote_logging` feature sends Firmware Logs over the **Log Stream** instead of `defmt-rtt`, with no RTT tee. It is distinct from a telemetry **Stream** and from the Remote daemon's own diagnostics.
  _Avoid_: telemetry log
- **Log Stream** — The Link Protocol **Stream** (`0x0014`) that carries **Firmware Logs** from the robot to the Remote. Its baseline rate is zero; only a **Log Capture** requests it (10 Hz), and a published batch is emitted once rather than re-heartbeated.
- **Log Capture** — The Remote daemon's `--logs <ELF>` mode that requests the **Log Stream** and owns the **Session** without a **Remote App**, using the matching firmware ELF to decode **Firmware Logs** and both loss markers to stdout while diagnostics stay on stderr.
- **Log View** — The Remote App's live display of **Firmware Logs**; live-only and never part of the retained **App Snapshot** (planned, not yet built).

## Driving

The `drive` module tree owns all motion control. Commands flow through a thin dispatch that constructs the active **Drive Core** `Intent`; the **Drive Task** is the model's adapter. Two public entry points: `send_drive_command` (queue a command) and `send_drive_interrupt` (preempt).

- **SetTracks** — The primary motor command. Sets left and right track speeds (-100 to +100) under a track policy selecting the calibration layers and shaping. The normal (`TRIMMED`) policy applies the **Motor Calibration Curve** and **Direction Speed Trim**, then voltage compensation, before PWM output; the motor-only (`MOTOR_ONLY`) policy applies the curve with the trim skipped for measurement paths; and the raw (`RAW`) policy bypasses both the curve and the trim.
- **Forward / Reverse** — The two drive directions. Forward travels toward the front; reverse travels toward the rear. The Remote sends signed centimetres with forward positive, the Basic Motor Test's Test Legs use the same two words, and the motor driver's forward/backward direction pins are the electrical counterpart.
- **Manual Drive** — A transient Activity for one volatile Remote drive command (`DriveDistance` or `RotateBy`). It holds the **Active Claim** while it runs, appears in Activity State under the Activity-only id `0x000D` so the panel can follow and stop it, and leaves no Result Report; its outcome is the drive completion event. It is not a Procedure and is not in the Catalogue.
- **Drive Distance** — A `DriveAction` that commands travel of a specified distance: a straight leg or an arc (radius, arc length, **Turn Side**), forward or reverse. A straight leg holds its heading and lands through the shared **Travel Landing**; an arc closes its heading against centreline encoder progress and lands travel first, then heading; both complete only at **Braked Rest** with progress inside tolerance.
- **Rotate Exact** — A `DriveAction` that commands in-place rotation to a target angle using IMU feedback. Its main phase ends with an **Undershoot Handoff**; **Fine Correction** closes the remaining gap and accepts convergence only at **Braked Rest**.
- **Drift Compensation** — The in-flight correction that keeps a drive on its intended path: IMU yaw error against the heading reference on a straight drive, and the **Arc Heading Loop** on an arc. Handled by the drive intents in **Drive Core**.
- **Ramp-Down** — Progressive speed reduction as a distance or rotation command approaches its target. Prevents overshoot.
- **Voltage Compensation** — Scales PWM duty cycle to maintain 6V effective motor voltage as battery drains: `compensation = 6.0 / battery_voltage`.
- **Continuous Drive** — A drive intent that commands a speed and holds a heading until interrupted. It has no distance target, no ramp-down and no successful completion: it ends `Cancelled` on an operator stop or an obstacle/floor-drop brake, or `Failed` on stall, encoder loss or IMU loss. Used by **Coast-and-Avoid**'s forward phase.

### Drive Subsystem Internals

- **Drive Core** — The `drive-core` crate: the `no_std`, HAL-free model that owns the control law of every drive **Intent**. The **Drive Task** is its adapter: it supplies observations and executes the model's actions. The pure step boundary is ADR-0059. The model reads a resolved `DriveTuning` (the robot-intrinsic calibrated values) rather than compiled constants; `Intent::new` passes the compiled defaults and `Intent::new_with_tuning` takes the resolved value the adapter reads from Calibration State.
- **Drive Geometry** — The `drive-geometry` crate: the measured track width and sprocket circumference, shared by **Drive Core** and **Distance Calibration**'s counts-per-centimetre scale so the two cannot drift apart. The sprocket circumference turns revolutions into centimetres; the track width only supplies the arc's nominal inner/outer feed-forward ratio, never a calibrated turn radius.
- **Drive Queue** — A builder (`DriveQueueBuilder`) that accumulates `DriveCommand` steps and submits them for sequential execution. A single `drive_queue_executor` task runs one queue at a time, emitting one queue-level completion.
- **Drive Task** — The drive subsystem's adapter (`drive()`). Starts and stops sensors, feeds observations to **Drive Core**, executes its actions and **IntentTeardown**, owns the queue, epoch, interrupts and completions, and logs. Selects over the command queue, the interrupt signal, and the model's next wait.
- **Intent** — A state machine that owns a specific motion behaviour — `RotateExact`, `DriveDistance`, `DriveContinuous`, `BrakeCoast`, or `Idle`. Its control law lives in **Drive Core** as one `Intent` variant; the **Drive Task** holds the active one with its completion flag and teardown. Commands that complete instantly (e.g., `Differential`) are not intents; they are fire-and-forget.
- **Drive Fault** — The typed terminal cause of a failed **Intent**: encoder timeout, stall, encoder anomaly, rotation timeout, correction limit/timeout/exhaustion, or brake/coast settle timeout. It carries the operator-facing label used as the completion detail; it is not a Rust `Error`.
- **Dispatch** — The thin seam between the drive command queue and the control law. Routes incoming `DriveCommand` envelopes, constructs the active **Drive Core** `Intent`, handles standby wake-up, and executes `IntentTeardown` descriptors on completion or interrupt. Owns no per-intent control law.
- **IntentTeardown** — An enum declaring what sensor streams must be stopped when an intent completes or is interrupted. The active **Drive Task** wrapper carries its intent's teardown descriptor; the dispatch executes it. Keeps the dispatch thin — it knows to stop sensors but not which specific sensors each intent required. The floor-drop pair is not an `IntentTeardown`: it is armed by the **Floor-Drop Gate** and disarmed on an explicit `Idle`/`Standby` or the Activity's end (ADR-0048).
- **InterruptKind** — An enum (`EmergencyBrake`, `Stop`, `CancelCurrent`) that specifies how the drive subsystem preempts the active intent. Sent via `send_drive_interrupt`.
- **EmergencyBrake** — An `InterruptKind::EmergencyBrake` sent when the `LiDAR` reports an obstacle or a floor drop is detected, and by the **Deadman** on link loss. Causes immediate active motor braking, cancels the active intent, bumps the command epoch, and drains queued commands. Mode-agnostic — dispatched unconditionally on either the obstacle edge or the floor-drop edge, and conditionally for the Deadman (only a Remote-originated claim is in scope, because the drive queue is shared). The floor-drop gate refuses motion until the pair is armed and `FLOOR_DROP` is clear (ADR-0048).
- **Epoch** — A monotonic counter incremented on each interrupt. Queued commands stamped with an old epoch are discarded when dequeued, preventing stale commands from executing after an interrupt.

### Motor Start Shaping

- **Motor Inrush Guard** — The motor driver's open-loop shaping of applied duty: every upward change is a **Start Ramp** at the **Duty Slew Limit**, except a **Correction Step**, which bypasses it, and every direction change is a **Reversal Sequence**, so a start cannot reproduce the resistance-limited inrush. It bounds the trajectory, not the current under a true stall.
  _Avoid_: soft start, current limiter
- **Motor Output Stage** — The motor driver's pure output state for both tracks: it owns the **Motor Inrush Guard**, the **Latched Stop** and the caller-supplied elapsed advance, returns one **Shaped Track Output** per track, and exposes an explicit guard-bypassing **Correction Step** operation that applies requested logical duties immediately without a **Start Ramp** while ordinary `set_targets` commands stay guard-shaped. It also exposes the pure electrical-output mapping from a shaped output to a TB6612FNG direction state and per-mille PWM duty (left-motor inversion applied from the adapter's polarity; a **Short Brake** maps to full PWM duty because PWM low is high-impedance Stop). The driver task adapts it to the command channel, voltage compensation, motion state and pins.
  _Avoid_: motor controller, output controller, driver state
- **Shaped Track Output** — One track's output from the **Motor Output Stage**: either a signed duty or a **Short Brake**. A caller cannot observe a duty while the track is braking.
  _Avoid_: applied duty, track command
- **Start Ramp** — The motor driver's rate-limited rise of a commanded duty increase, so it reaches its target over a short interval rather than as a step. A start from rest is the extreme case.
  _Avoid_: soft start, ramp-up
- **Duty Slew Limit** — The maximum rate of change of applied duty, in per-mille per millisecond, that the motor driver enforces on an upward duty change.
  _Avoid_: ramp rate, slope
- **Reversal Sequence** — The motor driver's ordered handling of a commanded direction change: **Short Brake**, hold until the motor has stopped, then **Start Ramp** in the new direction.
  _Avoid_: brake-and-reverse, plugging
- **Latched Stop** — A **Short Brake** or **Coast** commanded by a safety path that the **Motor Output Stage** holds until a later track command (`SetTracks` under any track policy, including the guard-bypassing **Correction Step** policy) clears it; a shaping tick cannot undo it.
  _Avoid_: emergency stop (that is the interrupt), hard stop
- **Short Brake** — The motor driver state that electrically shorts both motor terminals to resist rotation. It is the brake a **Latched Stop** or **Reversal Sequence** uses; distinct from **Coast**.
  _Avoid_: electrical brake, hard stop
- **Coast** — The motor driver state with both outputs off, so the motor freewheels. It is the stop a normal zero command or a **Latched Stop** Coast uses; distinct from **Short Brake**.
  _Avoid_: freewheel state, high-Z
- **Start Slip** — At a commanded start, the track losing static grip so the sprocket turns without the robot advancing as commanded, or the robot creeps backward. It is distinct from the general slip in turns.
  _Avoid_: backslip, wheelspin
- **Backward Roll** — The robot moving backward on a gradient before the motors produce enough torque to hold or advance.
  _Avoid_: rollback, backdrift, backslip
- **Start Lurch** — The torque impulse at a start jerking the chassis, gear mesh or track, unsettling or dislodging the robot.
  _Avoid_: jerk, jolt, backslip

### Rotation Heading

- **Undershoot Handoff** — How a drive's main phase ends: deliberately short of the target and never reversing at speed, handing the remaining gap to **Fine Correction** (a turn) or to the travel **Correction Steps** (a **Travel Landing**). The gap is the **Predicted Rest** plus a margin, so the handoff is short on every surface.
  _Avoid_: coarse stop, hard stop
- **Main-phase Stall Boost** — A stationary Rotate Exact main-phase recovery that raises the ramp-down speed floor to 80 % after 250 ms without more than 0.2° of yaw progress. The boost clears once progress resumes, returning the normal ramp and its taper.
  _Avoid_: kick, speed boost
- **Fine Correction** — The heading-closing phase after an **Undershoot Handoff**, shared by **Rotate Exact** and by an arc's final heading landing: it closes the remaining heading gap with **Correction Steps**, adapts the next step's heading target and start effort from the measured **Step Response** of the last one, and accepts convergence only at **Braked Rest**.
  _Avoid_: correction pulses, pulse correction
- **Correction Step** — One short burst issued from rest at an adaptive start effort — initially the reliable breakaway effort; a floor whose **Step Response** lands close to prediction keeps it, while a skidding floor lowers the next step's start effort toward a bounded floor. It is either an in-place rotation in **Fine Correction** or a travel **Correction Step** in a **Travel Landing**. It ends when the **Predicted Rest** reaches the step's adaptive target, with motion onset as the minimum trigger. A step that does not break away within its stall window brakes and retries at a bounded higher effort from the adapted effort, keeping the same target; exhausting that ladder is a correction failure. It bypasses the **Motor Inrush Guard** through a dedicated action and motor command that ordinary `SetTracks*` commands cannot reach.
  _Avoid_: pulse, micro-pulse
- **Step Response** — The measured rest delta (heading or travel) of a **Correction Step** divided by its **Predicted Rest** delta. A value at or below the base gain means the floor stopped as predicted (high friction); a larger value means the floor skidded past prediction and drives both the adaptive target shortfall and the reduced start effort for the next step.
  _Avoid_: slip ratio, slip response (ambiguous with **Start Slip**)
- **Predicted Rest** — The heading or the travel distance the robot is expected to come to rest at if it brakes now, estimated from the current rate and the observed stop behaviour; used to time the **Undershoot Handoff** and the end of a **Correction Step**.
  _Avoid_: predicted stop, stopping point
- **Braked Rest** — The confirmed stationary state after a **Short Brake**: for a rotation, heading inside a small window for a hold period; for a travel, the body still by gravity-referenced accelerometer (gravity cancelled per sample from the DMP roll/pitch attitude, with sensor bias owned by the **DMP Bias Snapshot**) and quiet gyro. It is the only state where **Fine Correction** or a **Travel Landing** accepts convergence.
  _Avoid_: settle, settling (that is **DMP Settling**)
- **DMP Settling** — The DMP filter's start-up transient after a fresh start, which must pass before a heading is anchored or trusted.
  _Avoid_: IMU warm-up, settle (unqualified)

### Arc Heading

- **Arc Heading Loop** — The arc's in-flight heading law: the heading target is the start heading plus the centreline encoder progress divided by the arc radius, and a proportional-integral correction on the DMP yaw error adjusts the nominal-geometry track ratio. It holds the requested radius without a track-width calibration.
  _Avoid_: curve correction, encoder yaw expectation
- **Turn Side** — Left or right names the track on the inside of an arc — the shorter, slower track — in both travel directions, so a reverse left arc turns the robot clockwise.
  _Avoid_: clockwise or counter-clockwise arc, turn direction as a yaw sense
- **Arc Distance Scale** — The tuning constant that absorbs a systematic curved-travel bias in the **Arc Heading Loop**, measured from the half-circle diameter gate. It is a tuning value, not a calibration.
  _Avoid_: arc calibration, radius calibration

### Travel Landing

- **Travel Landing** — The shared end-of-drive phase of a straight or arc **Drive Distance**: a ramp-down to a low rolling speed, an **Undershoot Handoff**, an IMU-confirmed **Braked Rest**, a stop measured from the encoders with the IMU as motion and slip truth (the `slip` flag is a movement-vs-still disagreement; encoder stop travel and IMU displacement are logged separately), and travel **Correction Steps** until progress is inside tolerance. Gravity is cancelled per sample from the DMP attitude and sensor bias is owned by the **DMP Bias Snapshot**; the calibrated stillness thresholds are applied to that residual rather than to a per-stop static reference. It learns only the local per-stop **StopModel** and **Step Response** and carries nothing from an earlier drive.
  _Avoid_: arrival, auto-stop, position correction
- **Travel Correction Step** — A **Correction Step** in the direction of travel, both tracks moving together from rest; otherwise the same adaptive effort, stall-retry ladder, **Step Response** adaptation and **Braked Rest** acceptance as a rotation step.
  _Avoid_: creep, nudge

## Odometry

- **Odometry** — The self-contained estimate of the robot's pose and its change, from onboard sensing alone; any reference it aligns against is one it built itself.
  _Avoid_: position tracking, dead reckoning (that is the uncorrected subset)
- **Pose** — The robot's position and heading `(x, y, yaw)` in the World Frame.
  _Avoid_: position, location
- **World Frame** — The reference frame that pose is expressed in; its origin is the robot's pose at the start of a mission. Convention: `+x` forward, `+y` left, `yaw` counter-clockwise positive, degrees at the API boundary and radians internally.
- **Dead Reckoning** — Propagating pose from a motion model (encoders plus IMU) with no absolute correction, so error grows without bound.
  _Avoid_: inertial navigation
- **Scan Matching** — Estimating the rigid transform `(Δx, Δy, Δθ)` that best aligns one LiDAR spin with a reference, either the previous spin or the Odometry Grid.
  _Avoid_: registration, alignment
- **Odometry Grid** — The occupancy grid that scan matching aligns spins against. It is built from the robot's own scans and anchors the estimate to the world, bounding drift rather than merely slowing it.
  _Avoid_: map (reserved for the mission's map of the environment)
- **Scan Plane** — The plane swept by the LiDAR rotor over one spin. It is fixed to the chassis, so it tilts with the robot.
- **Flat-World Assumption** — The premise that every spin slices the world at a constant height and orientation. It is what makes 2D scan matching well-posed, and what terrain tilt violates.
- **Tilt Gate** — The IMU-driven admission test that admits or discards a scan-match pose according to roll and pitch.
- **Drift** — Unbounded growth of pose error under dead reckoning.
  _Avoid_: accumulated drift (that names the gap-analysis term **Leg Drift**)
- **Pose Confidence** — The system's uncertainty in the pose, raised by track slip and by tilt-gate closures.
- **Pose State** — The module holding the fused pose and its uncertainty, with lock-free mirrors for hot-path readers.
- **Estimation Error** — The difference between the robot's believed pose and its true pose. The error that odometry work is measured by.
- **Execution Error** — The difference between the robot's true pose and the pose the drive was commanded to reach, caused by slip, calibration and ramp-down overshoot. Odometry does not fix it.
- **Closure Error** — The pose discrepancy measured after the robot returns to its starting point, expressed as a fraction of the path length. The mission-level accuracy figure.

## State Modules

Lock order (documented in each module): **power → calibration → perception → motion → activity**.
`imu_test`, `dmp_cal`, `attitude_cal`, `rangefinder`, `rangefinder_test` and `motor_readout` are independent leaves that are never held with another state lock.

- **Power State** — Battery level (0–100%), pack voltage and motor rail voltage. Accessed via `power::get_battery_snapshot()` for level and pack voltage, and `power::try_get_rail_sample()` for the non-blocking hot-path rail sample.
- **Calibration State** — The load status of each calibration (the **Motor Calibration Curve**, the **Directional Distance Scale**, the **DMP Bias Snapshot**, the **Attitude Zero** and the **Drive Tuning Record**): `Loaded`, `Missing` or `Unknown` on the panel (internal `NotLoaded` is Unknown; `NotAvailable` is Missing). It carries the applied **Motor Calibration Curve** (`Option<Curve>`) and **Directional Distance Scale** (a per-direction pair of `DistanceScale` values, each independently measured or nominal) from the one Motor Calibration record, that record's **Calibration Run Id** (the code's `motor_run_id`), the applied **Attitude Zero** correction (`AttitudeZero`, the identity rotation when Missing or not yet loaded), and the **Drive Tuning Record** with its resolved applied `DriveTuning`. The curve and directional scales live only in this leaf: the motor driver reads the curve and scales when it resolves SetTracks (deriving the **Direction Speed Trim** from the scales), the drive path reads the direction's scale when it turns a distance into counts, and the panel readouts read the same leaf. A direction's scale is `None` until that direction's Distance Calibration has run, so boot does not report Distance Calibration as loaded unless both directions are measured. Saving a distance scale publishes the new scales and therefore the derived trim immediately after flash confirmation, without re-deriving the motor curve or altering its raw measurements or run id; a timed-out save leaves the applied scales unchanged. The applied `DriveTuning` is resolved from the **Drive Tuning Record** against the loaded motor run id and floor; a missing, corrupt or stale record resolves to the compiled defaults with the loaded floor's step ladder (`Loaded` only when a stored record matches the loaded motor run), and every drive intent receives that resolved value. A temporary verification override applies a candidate tuning for the Drive Tuning Calibration only and is always cleared. It also retains the **CalibrationSummary** leaf — the record format version, run id, Calibration Floor, per-leg Breakaways, the four powers' encoder counts and corrections, both direction scales with their measured flags and derived Direction Speed Trim, the DMP bias words, the **Attitude Zero** record version/pitch/roll and the **Drive Tuning** identity, applied source and resolved values — populated at boot load and on a successful save, so the UI tick never reads flash. Persisted to flash.
- **Procedure** — A long-running, operator-started, stoppable unit of work: a test mode, a calibration, or a **Drive Mode**. Identified by the Menu Entry that starts it, and it holds the **Active Claim** while it runs.
  _Avoid_: job, task (that names an embassy task), mode (that names a Drive Mode)
- **Active Claim** — The single exclusive right to be the robot's current Activity and to produce motion: held by the boot flow, one Procedure, one **Manual Drive**, or the Room Scan screen. A second claimant is `BUSY`; the holder is the only writer of a live Activity. Any operator may stop the holder; there is no owner, no takeover mode and no authority derived from the link lease (ADR-0034).
- **Claim Origin** — The transient `Panel` or `Remote` tag on an **Active Claim**, cleared with it. A `Drive` claim is always Remote and a `Procedure` takes the origin of its starter. It exists only so the **Deadman** can stop the Remote's work without touching the panel's; it is not authority and never reaches the wire (ADR-0035).
- **Activity State** — What the robot is currently doing: a Procedure, recorded by its identity, the boot flow, or a transient **Manual Drive**, with a small progress snapshot — phase and percent. Written by the **Active Claim**'s owner, read by the touch UI, which is the only thing that draws, and mirrored by the `ACTIVITY` stream. Live sensor data is not Activity State; an **IMU Test Readout**, a **Rangefinder Test Readout** or a **Basic Motor Test Readout** has its own telemetry. A finished Procedure is presented as a Result Report.
- **Result Report** — The status screen for a finished Activity State: it names the outcome, gives the reason on failure, and holds until the operator deliberately leaves it. A successful Procedure may return on its own; a failed one never does.
- **Perception State** — Dual-path architecture for obstacle detection. *Lock-free path:* the `LIDAR_OBSTACLE` and floor-drop (`FLOOR_DROP`, `FLOOR_DROP_FRONT`, `FLOOR_DROP_REAR`) atomic booleans for hot-path reads. *Detailed path:* a mutex-protected optional cloud (`lidar-cloud`'s `Cloud` — 360 one-degree slots of an optional distance in millimetres, with a sequence counter; ADR-0071). A slot is `None` for no return. The `LiDAR` task is the sole writer of the obstacle flag; the rangefinder task is the sole writer of the floor-drop flags (ADR-0015, ADR-0048, ADR-0051).
- **ObstacleSource** — Enum (`Lidar` only, for now) carried by `ObstacleDetected` events. Identifies which sensor triggered the detection. Only the LiDAR raises obstacle edges: the rangefinder pair is a floor-drop/near-field sensor and raises its own `FloorDropDetected` edge, which is never an obstacle. A rangefinder obstacle source remains deferred (ADR-0026).
- **ChangeDetected** — Enum returned by perception setters: `NoChange`, `ChangedToDetected`, `ChangedToCleared`. Enables edge-triggered reactions to obstacle state transitions without polling.
- **DMP Calibration Snapshot State** — The panel-only typed `DmpCalibrationSnapshot` a DMP Compass Calibration publishes at the panel's telemetry rate: the current Compass Step, heading, target, Compass Accuracy, hint and check outcome. It is an independent leaf and never enters Activity State or the Link Protocol.
- **Motion State** — Track speeds (left and right, -100 to +100) with lock-free atomic mirrors for high-frequency readers.
- **Link State** — The operator-facing snapshot of the link: **Bridge Presence**, **Peer** state, the latest **Bridge Status** and its freshness, the latest **Bridge Identity** with its own freshness, and the latest **Bridge Control** outcome. Written by the **Link Task**; read by the **Panel** and the PC app through their own adapters. It is not the wire `BRIDGE_STATUS` payload.

## Drive Modes

- **Drive Mode** — A drive behaviour that runs under the one Active Claim; the current set is below.
  _Avoid_: autonomous mode
- **Coast-and-Avoid** — Drive forward until the obstacle flag signals detection. Brake, back up, random-angle turn (±45°–180° via nanorand), resume forward. The flag comes from the LiDAR's Front Sector test; the mode reads only the pre-computed boolean, and refuses to run if the LiDAR cannot be enabled.
- **Avoidance Maneuver** — **Coast-and-Avoid**'s response to an obstacle or floor drop: brake, back up a fixed distance, then turn a random angle. It is one closed-loop drive queue, not a sequence of raw motor commands.
- **Reach Point** — A Drive Mode where the operator names a point a distance away and the robot uses the LiDAR to find a path there: it analyzes the point cloud for navigable gaps, picks a gap within the forward cone, rotates toward it, drives a **Leg**, and repeats until the target is reached or no forward path exists. It is also the per-leg primitive for remote drive paths, and is experimental. The deferred `attempt_straight_line` module is its unwired starting point. *(Deferred — UI integration pending.)*
  _Avoid_: attempt straight line, reach distance

### Gap Analysis

- **Gap** — A contiguous angular arc in the LiDAR point cloud where no obstacle return is within threshold (default 30 cm). A valid gap has sufficient width at its constriction depth, is flanked by obstacles, and lies within the forward cone.
- **Constriction Depth** — The minimum distance across the angles that make up a gap. Determines how far the robot can safely travel through that gap.
- **Leg** — One rotate-then-drive maneuver through a chosen gap. The leg length is the constriction depth minus a safety margin, or the remaining target distance if shorter.
- **Leg Drift** — The signed sum of deviation angles across all legs of a gap-following run. Later legs apply a correction toward the ideal straight line.
  _Avoid_: Accumulated Drift (that names the estimation concept **Drift**)
- **Correction Angle** — The gap midpoint angle that would cancel the current leg drift (= `-drift`). The gap closest to this angle is preferred.

## Calibration

- **Motor Calibration** — The bench Procedure that measures and saves the **Motor Calibration Curve**, run with the tracks free so it measures motor output in bench encoder speed and never consults the **Directional Distance Scale**. It uses the same measurement the Basic Motor Test displays: for each direction, ten Power Steps measured as simultaneous pairs, each starting from **Quiescence** and counted over a **Measurement Window**. Like the Basic Motor Test, it begins with a discarded 20-step raw pair warm-up so cold low-duty friction does not bias the pair.
- **Motor Calibration Curve** — The per-track, per-direction mapping from a requested speed to the raw command that produces the **Target Speed**, equalised across both tracks and both directions; it is motor-only and excludes ground track physics (**Direction Speed Trim**). It is derived by inverting each leg's measured (command, speed) points with piecewise-linear interpolation between them and a zero anchor; corrections never exceed `1.0`. It is stored as the raw measurements plus the derived corrections; the speed-versus-command response is nonlinear at low duty, so a linear speed-to-command ratio is not used.
  _Avoid_: linear correction, speed multiplier
- **Calibration Run Id** — The monotonic id of a Motor Calibration sweep, stored in the Motor Calibration record and in the Calibration State leaf (the code's `motor_run_id`). `0` means no sweep has produced the record (nothing loaded); a loaded v5 record always carries a non-zero id. The record builder and encoder reject a zero id as well as decode. A calibration adds one without wrapping to `0`, and the flash task publishes the stored id only after the record is durable, so it names the applied save rather than the save confirmation. It distinguishes a new record from the previous one; Distance Calibration neither creates nor changes it.
  _Avoid_: generation, version
- **Target Speed** — The bench encoder speed, in encoder counts per second, that a Motor Calibration corrects every **Test Leg** towards at a given Power Step: the slowest of the four Test Legs measured at that step, absent when any leg did not sustain motion there. It is motor output, not ground speed; **Direction Speed Trim** is applied later at runtime.
  _Avoid_: ground speed, direction target
- **Calibration Floor** — The lowest Power Step at which every leg moves when the pair is commanded. A Motor Calibration corrects nothing below it, and it is set by the slowest leg.
- **Distance Calibration** — The two independent panel Procedures under `Calibrate` — `Distance Fwd` and `Distance Rev` — that measure the **Forward Distance Scale** and **Reverse Distance Scale**. Each requires a loaded **Motor Calibration Curve** and fails fast without one; it drives a fixed 150 cm leg at speed 80 in its direction on the nominal scale through the motor curve with **Direction Speed Trim** skipped, and divides the accumulated encoder counts by the distance the operator tapes out. Each run updates only its own direction's scale and measured flag, saves with flash confirmation and holds a per-run Result Report; cancelling restores only that direction's previous scale. A save timeout matches the Motor and Attitude saves: the runtime applied scale is left unchanged and the Result Report reads `Unconfirmed: save timed out`, but the dispatched flash write may still land, so a reboot may load the new scale; only `QueueFull`, `WriteFailed` and `ReadFailed` prove nothing was written. It folds surface friction, track wear and the direction-specific sprocket engagement into the measured direction figure.
- **Distance Scale** — One direction's measured encoder scale: counts per real-world centimetre of travel, produced by that direction's Distance Calibration and stored in the Motor Calibration record (the code's `DistanceScale`). Counts per sprocket revolution is derived from it and the sprocket circumference rather than a hard-coded pulses-per-revolution constant; until that direction has been calibrated it falls back to the inferred nominal scale (330 counts per sprocket revolution over the 19.01 cm circumference).
  _Avoid_: distance factor, pulses per revolution
- **Directional Distance Scale** — The pair of direction-keyed Distance Scales, the **Forward Distance Scale** and the **Reverse Distance Scale**, each with its own measured flag. An unmeasured direction falls back to nominal and reports Missing; it never mirrors the other direction. The panel reports Distance calibration Loaded only when both directions are measured.
  _Avoid_: two distance factors, scale pair
- **Direction Speed Trim** — The runtime factor derived from the Directional Distance Scale that trims each direction's Target Speed so equal requested track speeds give equal ground speed. The larger direction scale (the slower ground direction, with more counts per centimetre) is the reference; each direction's trim is its scale divided by that reference, so trims are in `0..=1` and both are `1` when the scales are equal or nominal. An unmeasured direction contributes its nominal fallback to the reference and never borrows the other direction's measured scale. Normal `SetTracks` (`TRIMMED`) applies it to the common Target Speed before the curve's leg-speed inversion; the motor-only path (Basic Motor Test verification, bench precision regression and Distance Calibration legs) applies the curve with the trim skipped, and the raw policy bypasses both.
  _Avoid_: direction multiplier, reverse boost
- **Attitude Zero** — The stored proper-rotation correction for the robot's declared-flat pose, saved as its own versioned, checksummed flash record under the `AttitudeZero` key. It corrects roll and pitch only, leaving heading/yaw and compass mounting separate; a missing or invalid record is the identity rotation. _Avoid_: level offset, tilt offset, flat calibration.
- **Attitude Zero Calibration** — The operator-run panel Procedure under `Calibrate → Attitude` (titled **Attitude Zero Calibration**) that captures the **Uncorrected Orientation** over a continuous still window, rejects more than 10° of combined tilt, and saves the **Attitude Zero**. It is hands-on, panel-only, independent of the magnetometer and nine-axis readiness, and separate from the **DMP Compass Calibration** (ADR-0065).
- **Drive Tuning** — The robot-intrinsic, calibrated control-law values the drive model reads at runtime: stillness thresholds and rest yaw delta, stop-time default/limits and stop-observation gates, motion-onset gates and the straight heading loop gains. The Correction Step effort ladder is derived from the loaded **Motor Calibration Curve**'s **Calibration Floor** (`floor + 5`, `floor - 5`, `floor + 30`) rather than stored. Floor-dependent Directional Distance Scale and Direction Speed Trim, per-floor tables, stored stop/deceleration profiles and accelerometer calibration are excluded. The compiled constants in `drive-core`'s tuning module are the starting defaults used when no valid **Drive Tuning Record** applies (ADR-0075).
- **Drive Tuning Calibration** — The hands-on panel-only Procedure under `Calibrate → Drive Tuning` (titled **Drive Tuning Calibration**) that measures the **Drive Tuning** on a reference surface and saves the **Drive Tuning Record**. It requires a loaded **Motor Calibration Curve** and both measured Directional Distance Scales, fails fast without them, runs bounded static-rest, brake/stop, step/breakaway and heading-plant phases plus a short verification drive, and auto-saves with flash confirmation. Stop, abort or verification failure restores the previously applied tuning and writes nothing; a save timeout reports `Unconfirmed`. It has no wire `ProcedureId`, no Remote Catalogue entry and no Link change (ADR-0075).
- **Drive Tuning Record** — The versioned, checksummed per-robot flash record under the `DriveTuning` key holding the **Drive Tuning** identity (non-zero Calibration Run Id, non-zero source Motor Calibration Run Id and source Calibration Floor) and the calibrated robot-intrinsic values. It is validated on load; an absent, corrupt or implausible record, or one whose source motor run differs from the loaded **Calibration Run Id** (stale), resolves to the compiled defaults with an operator-visible state (`Missing` and an applied source of `Defaults` or `Stale motor`).
- **Uncorrected Orientation** — The DMP-derived orientation before the **Attitude Zero** is applied. The IMU snapshot carries both the Uncorrected Orientation and the corrected orientation; only the Attitude Zero Calibration reads the uncorrected value, so re-calibration never composes the previous zero. It is an orientation, not a sensor vector, and differs from **Raw Reading** (a sensor value before DMP correction).
- **DMP Compass Calibration** — A guided Procedure that walks the operator through a fixed sequence of movements, verifies the resulting magnetic heading at two known headings, and saves the ICM-20948 DMP's bias snapshot. Starting it does not start the DMP calibration engine; the engine runs continuously while nine-axis fusion is enabled, and the Procedure only guides the motion and snapshots the result. The DMP Compass Calibration and nine-axis branch are provisional and expected to change; **Attitude Zero** stays separate and integration/deduplication of the shared flat-still capture is deferred until the magnetometer/nine-axis work is revisited (ADR-0045, ADR-0065).
  _Avoid_: Mag Calibration, mag ceremony
- **Compass Step** — One instructed movement in a DMP Compass Calibration, advanced by the operator's Done action.
- **Compass Check** — The final two-heading verification of a DMP Compass Calibration: the robot's front is pointed at magnetic north and then east, and the displayed Compass Heading must agree within ±10° while the DMP reports Compass Accuracy 3 and the heading is stable. The stability window must be continuous: a gap in the IMU readings discards the evidence gathered so far.
- **Compass Heading** — The magnetic bearing derived from DMP yaw by the fixed mounting/sign conversion; it is magnetic north, not true north, and carries no declination.
- **Compass Accuracy** — The DMP's 0–3 confidence in its compass calibration, where 3 is most accurate; the final Compass Check requires 3.
- **DMP Bias Snapshot** — The nine raw DMP bias words (gyroscope, accelerometer and compass) saved to flash after a successful DMP Compass Calibration and restored to the DMP at boot. It does not include the DMP's internal accuracy/covariance state.
- **Boot Sequence** — On `Initialize`, the initialization module sends individual `GetData` commands to flash storage for the motor calibration curve, distance calibration data, DMP bias snapshot, **Attitude Zero** and **Drive Tuning**. Each response raises a `CalibrationDataLoaded` event. When all five queries have resolved (a loaded value or `NotAvailable`), the UI shows the main menu; a Missing Attitude Zero is an identity correction and never blocks boot, the main menu, test-mode gates or any operation, and a missing, corrupt or stale Drive Tuning record falls back to the compiled defaults without blocking them. The Attitude Zero and Drive Tuning queries are internal and are not forwarded as wire calibration kinds; Drive Tuning is resolved against the motor calibration loaded earlier in the sequence.
- **Flash Storage** — `sequential-storage` + `embedded-storage-async`. Saves one versioned, checksummed Motor Calibration record under the `MotorCurve` key (format version 5; version 4 is rejected, not migrated, and the robot must recalibrate): the two direction-keyed **Distance Scales** in counts per centimetre with a measured flag each (an unmeasured direction carries the inferred nominal fallback), the **Calibration Run Id**, every **Power Step**'s raw measurement for each track (command percent, encoder count, Measurement Window length, rail voltage, applied compensation and sustained-motion flag), the per-**Test Leg** Breakaway cache, the derived motor-only corrections cache and a CRC. A loaded v5 record always carries a Motor Calibration Curve; a curve-less record is not valid and reads as not calibrated. The **Direction Speed Trim** is derived at runtime and is not stored. The DMP Bias Snapshot (nine i32 plus version/checksum) is saved under the `DmpBias` key, the **Attitude Zero** (quaternion plus version/checksum) under its own `AttitudeZero` key, and the **Drive Tuning Record** (70 bytes: version, length, run id, source motor run id, source floor, fourteen calibrated `f32` fields and a CRC) under its own `DriveTuning` key, separate from each other and from the Motor Calibration record so saving one cannot disturb another. All four live in the dedicated FLASH_STORAGE region (last 8KB of flash); the retired motor and distance-factor keys are never read, written or reused. The **Build Stamp** is compiled into the binary and is never written here.
- **Follow-up** — The remaining cleanup of overloaded “level” and “calibration” vocabulary beyond the terms above is deferred maintenance work.

## IMU Test

- **IMU Test** — A Procedure that runs the IMU in isolation in six-axis or nine-axis fusion and streams its live readings to the panel and the log until the operator stops it.
- **IMU Test Readout** — The live block inside the IMU Test's running screen: Euler angles, raw accelerometer/gyroscope/magnetometer vectors, DMP-calibrated gyroscope and magnetometer vectors, the magnetometer norm and gate, the three headings, the per-plane heading remaps, and an IMU Test Health line. It is not part of Activity State.
- **IMU Test Telemetry** — The 10 Hz snapshot of the latest IMU readings and derived diagnostics behind an IMU Test Readout. It is panel-only and never reaches the Link Protocol.
- **Raw Reading** — A sensor value before DMP correction: raw accelerometer in `g`, raw gyroscope in `deg/s`, raw magnetometer in `µT`.
- **Calibrated Reading** — A sensor value after correction: the DMP bias-corrected gyroscope or magnetometer. The accelerometer has no calibrated form.
- **DMP-Calibrated Magnetometer** — The magnetometer vector after the DMP's internal compass bias correction, shown as `M dmp`; it is distinct from the raw `M raw` vector.
- **IMU Test Health** — Whether the IMU is producing samples during an IMU Test: `Waiting` before the first sample, `Live` while samples arrive, and **IMU Not Responding** after a sustained gap. The last state is shown in the readout rather than ending the Procedure. Every reading carries its acquisition time, so a value the driver stops updating reads as missing instead of staying `Live`.
- **Heading Remap** — A candidate magnetometer heading from one of eight axis-sign permutations of a magnetometer plane, used to diagnose the sensor's mounting and axis mapping; the nine-axis readout shows eight per plane for XY, XZ and YZ.

## Motor Test

- **Basic Motor Test** — A bench Procedure, run with the tracks free, that runs one raw cycle — twenty simultaneous-pair Power Steps covering four Test Legs — then, when a Motor Calibration Curve is loaded, two curve-applied verification cycles, and ends in a Result Report carrying the **Basic Motor Test Readout**. The raw cycle measures the drivetrain; the verification cycles measure what the curve actually produces and report the worst **Track Divergence** and **All-Leg Divergence** at 30–100 %. It never uses the **Directional Distance Scale**. It begins with a discarded 20-step raw pair warm-up so cold low-duty friction does not bias the pair. An operator Stop ends it early with no Result Report, and it does not cycle.
  _Avoid_: motor check, bench spin
- **Power Step** — One direction and one commanded power level within a Basic Motor Test, measured as a simultaneous pair: both tracks are commanded at the same requested power and both encoder deltas are taken over the same **Measurement Window**.
  _Avoid_: leg (one Test Leg holds ten Power Steps), speed (that names the commanded value, not the unit)
- **Pair** — The left and right tracks measured together in one Power Step. A **pair step** is one such simultaneous measurement; a Basic Motor Test cycle has twenty.
- **Test Leg** — One track and one direction within a Basic Motor Test — left forward, left reverse, right forward or right reverse — a group of ten Power Steps from 10 % to 100 %. A cycle covers all four; each simultaneous pair measures one Test Leg per track, so two are measured at a time.
  _Avoid_: leg (that names the Gap Analysis **Leg**), pass (that names the same Test Leg again)
- **Breakaway** — The lowest Power Step of a Test Leg whose Measurement Window showed sustained motion above the motion threshold. Shown as `--` when the leg did not move at any power up to 100 %. It is latched from the raw cycle only; a corrected pair never relabels it.
- **Track Divergence** — The corrected pair's `|left − right| / min(left, right)`, in percent, taken from the two tracks' Measurement Window counts. It is the residual the Motor Calibration leaves, not the raw drivetrain difference the raw counts show.
  _Avoid_: error, spread
- **All-Leg Divergence** — The `(max − min) / min` over the four corrected **Test Legs**' Measurement Window counts at a gated Power Step, in percent, averaged over the repeats. It measures whether the Motor Calibration equalised both tracks and both directions; it is motor-only and never uses the **Directional Distance Scale**. The Result Report footer reads the worst gated value with the direction of the slowest Test Leg at that Power Step, using each leg's mean count over the repeats (ties resolve left-forward, left-reverse, right-forward, right-reverse), e.g. `All-leg max 2.1% Fwd 80%`; it reads `All-leg max --` when a repeat is incomplete.
  _Avoid_: direction spread, cross error
- **Corrected Max** — The highest mean **Track Divergence** across the two curve-applied verification cycles over the gated powers (30–100 %), with the direction and power that produced it. The Result Report footer reads e.g. `Corr max 1.6% Fwd 90%`; it reads `No curve - run Motor` when no curve was loaded and `Corr max --` when the verification is incomplete — any gated point missing a repeat (a gated point measured only once, or not measured) — or when no gated mean exists. The next footer line carries the worst gated **All-Leg Divergence** as `All-leg max 2.1% Fwd 80%`.
- **Raw Spread** — The `(max − min) / min` over the four **raw** 100 % counts, including forward-versus-reverse. The Result Report line reads `Floor 20%  Raw spread 9%`; it is not the calibration error, and the corrected verification is what answers that question.
- **Quiescence** — The confirmed state of a track that has produced no encoder pulses for a hold window. It is the precondition for attributing a count to a command; a brake or a coast alone does not establish it.
- **Measurement Window** — The settle-excluded interval of a Power Step over which both tracks' encoder counts are taken. It starts after the commanded motion has settled and ends before the coast-down.
- **Basic Motor Test Readout** — The panel-only block inside the Basic Motor Test: the live running rows (the current pair's direction and power, both live encoder counts, the last completed pair with both counts, both Breakaways, the corrections applied to both tracks at the current pair as per-mille factors with three decimals, and the step index within the twenty-step cycle), and, in the Result Report, each Test Leg's Breakaway, its raw counts at 40, 60, 80 and 100 %, the corrections applied at those steps, the Calibration Floor together with the **Raw Spread**, and the `Corr max` and `All-leg max` footers. During the discarded warm-up stage the `Step` row reads `Warming up` and the other five rows are `--` while the progress bar advances; the first measured pair replaces it. One progress bar spans the whole run — the warm-up, the raw cycle and both corrected verification cycles — so it advances once rather than resetting per stage. During a corrected verification cycle the `Step` and `Last` rows carry a `Corr` prefix. It is not part of Activity State and never reaches the Link Protocol.

## Drive Test Modes

- **Straight Drive** — The Test Mode Procedure that drives a fixed straight leg forward and then the same leg in reverse, ending in a held Result Report of robot-estimated distance and heading for each leg. It judges nothing; ground truth is an external measurement of the robot's actual landing position.
  _Avoid_: straight-line test, distance test
- **Turns Test** — The Test Mode Procedure that turns four 90° steps in one direction, pauses, then turns four 90° steps in the other direction, ending in a held Result Report of robot-estimated heading error per block and versus the initial heading. It judges nothing; ground truth is an external measurement of the robot's actual heading.
  _Avoid_: rotation test, turn test
- **Arc Drive** — The Test Mode Procedure that drives one out-and-back circle at r = 70 cm and speed 80: forward-left 90° twice, reverse-left 90° twice, an in-place 180° turn, forward-right 90° twice and reverse-right 90° twice, with a 10 s pause holding **Short Brake** after each leg and after the turn so the operator can mark the floor. The markers give the quarter-circle heading, the half-circle diameter and the circle closure; it judges nothing, and ground truth is the external measurement while the held Result Report is robot-estimated only.
  _Avoid_: curve test, circle test

## Development Practices

- **No HIL (Hardware-in-the-Loop) rig** — The project has no automated hardware test rig. All tests that require physical hardware (sensors, motors) must be done manually on the target RP2350 board. `cargo check` and `cargo clippy` are the automated compile-time gates; the `coin-d6` crate additionally has host-side decoder/aggregation/warm-up tests run with `cargo test -p coin-d6 --features std --target x86_64-unknown-linux-gnu --tests` (the explicit host target is required because the default build target is `thumbv8m.main-none-eabihf`). Do not write `#[cfg(test)]` unit tests — they cannot exercise the real hardware and offer no value over compile-time checks. The `testmode` embassy tasks under `task/testmode/` serve as manual HIL verification procedures.
- **Hardware-tests crate** — `hardware-tests` is a workspace member for standalone, breadboard-scale HIL checks that exercise one or two sensors in isolation (e.g. the LiDAR→TFT radar), running as their own embassy binaries under `examples/`. Distinct from the in-firmware `testmode` tasks: these run outside the robot firmware, on a breadboard, rather than inside the running robot.
- **Testable logic in workspace crates** — Calculations that are hardware-independent (decoders, state machines, controllers, estimators) belong in `#![no_std]`, HAL-agnostic workspace crates that can be host-tested behind a `std` feature, as `coin-d6` does. This is the desired pattern. Older firmware code still performs such calculations inline, where they can only be verified by driving the robot, and extracting them is a standing refactoring opportunity.
- **Three workspaces** — The root is a virtual workspace manifest: `robot/` (package `explorer-robot`) plus the buckets `robot/crates/link/` (`link-protocol`, `link-core`), `robot/crates/drivers/` (`coin-d6`, `rangefinder`, `vl53l1x`, `st7789-async`, `touch-async`), `robot/crates/models/` (`attitude-cal`, `claim-slot`, `dmp-cal`, `drive-core`, `drive-geometry`, `indicator-led`, `lidar-cloud`, `link-state`, `motor-cal`, `motor-inrush-guard`, `motor-output-stage`, `touch-ui`) and `robot/crates/hardware-tests/`; `bridge/` is a separate RISC-V workspace (package `bridge-firmware` and `bridge-core`); `remote/` is a separate host workspace for `remote-daemon`, `bridge-net`, `robot-stub`, `bridge-stub` and the static `remote/app/`, and its name stays `remote/` because the glossary owns **Remote** for the PC-side client. Cargo reads `.cargo/config.toml` from the current directory upward, so host-workspace commands run from `remote/` — from the repo root, even with `--manifest-path`, the robot's `thumbv8m.main-none-eabihf` default applies. Shared crates are path dependencies only, and `link-protocol`'s version mirrors the wire version (ADR-0040).
