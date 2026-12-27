# Hardware

This is the mechanical and electrical source for explorer-robot: the SolidCraft
chassis and running gear, the KiCad board, and the assembly photos. It is the
hardware part of the repository, alongside the robot, Bridge and Remote
workspaces; the repo map is in [architecture.md](../docs/architecture.md) and
the [repository README](../README.md) is the front door.

## BOM / Parts required

Purchased:

- 2× JGB37-520 motors (with encoders)
- 2× matching motor brackets (often sold with the motors)
- 12× 6802-2RS ball bearings (6 per track)
- 8× M3 8 mm screws
- 8× M3 40 mm screws
- 16× M3 nuts

Printed:

- 1× chassis main part
- 2× inner track pod parts
- 2× outer track pod parts
- 2× driven sprockets
- 4× freewheeling sprockets
- 6× sprocket holders (one per sprocket)
- 64× track links (32 per track)
- 64× track link pins

The electronic BOM, with LCSC part numbers, is the KiCad production export:
[`eda/explorer-robot/production/bom.csv`](eda/explorer-robot/production/bom.csv).
The schematic, PCB and footprints are in the same KiCad project.

## Print notes

The chassis and running gear are my first CAD design at this level of
complexity. I expect to find reasons to change, add, or remove parts as I go. I
printed it in PLA on a 0.4 mm nozzle at variable layer height. After running the
motors for an hour straight on a riser, nothing looked worn or abraded, there
was no PLA dust anywhere, and all the track pins were still in place.

## Assembly

### Track assembly

![Track assembly](assembly/track_assembly.png)

### Track pod assembly

![Track pod assembly](assembly/track_pod_assembly.png)

### Overall assembly

![Track pods, motors and chassis](<assembly/track_pods_and_motors_and_chassis assembly.png>)

![Chassis and running gear, front view. No electronics mounted.](../docs/images/chassis.jpg)

![Chassis and running gear, rear view. No electronics mounted.](assembly/fully_assembled_rear.jpg)

The chassis photos above show the running gear before the electronics were
mounted. The assembled robot carries PCB v0.1, the touch panel, LiDAR,
rangefinders, IMU, RGB LED, battery and the C3 bridge; see the
[repository README](../README.md).

### Assembly tips

- The driven sprocket's D-shaft hole is a very tight fit on the motor's D-shaft.
  Push the sprocket onto the shaft at least once before final assembly — the real
  assembly later will be much easier.
- The bearings have to be pressed into the pod shells with some force. Keep them
  even, since everything is a tight fit. I used a rubber mallet, gently.
- After each step, check that the sprockets turn freely in the pod without
  scraping. The screws — combined with the pressure needed to fit the D-shaft —
  can introduce enough strain that something ends up slightly off, causing wobble
  and scraping. It does fit in the end, but takes a little patience.
- The 8 mm screws can be fiddly to get in — use tweezers. After a few minutes of
  colorful cursing they'll go in.

## Safety

- **Power source:** 2S LiPo, 8.4 V fully charged. Do not exceed 8.4 V.
- **Switched 5 V branch:** the LiDAR and the reserved AI-camera branch sit behind
  TPS22917 high-side load switches. The expansion connector is 5 V-powered and
  switched on `EXP_PWR`.
- **Bench supply:** about 320 mA is the measured baseline with the LiDAR
  spinning and the remote link up, and the motors, rangefinders, RGB LED and AI
  camera off. A weaker link can raise it slightly. Set the supply to at least
  500 mA; a 300 mA limit prevents the LiDAR from starting.
- **LiDAR harness:** `J7.1` is switched 5 V, `J7.2` GND, `J7.3` sensor RX /
  MCU TX, and `J7.4` sensor TX / MCU RX. Check the RX/TX pair before blaming
  the firmware; a swap leaves the branch powered but silent.
- **Logic levels:** all logic is 3.3 V. Never present 5 V to an RP2350 or Bridge
  GPIO.
- **No USB + J9:** never power from USB and `J9` at once. Most C3 dev boards tie
  VBUS to the 5 V pin, so both together back-feeds the switched 5 V rail and, with
  the robot off, back-powers the RP2350 through the Link Port's series resistors.

The bench procedure and the current wiring live in the
[bench page](../docs/components/bench.md); follow it there rather than from this
summary.

## Source files

- `cad/` — SolidCraft parts (`SolidCraft/*.sc`), assemblies (`*.scasm`), the
  exported PCB STEP and the print files under `print files/`.
- `eda/` — the KiCad project under `eda/explorer-robot/`: schematic sheets, PCB,
  footprints and 3D models.
- `assembly/` — the assembly photos and renderings used above.

The design files are under the repository's MIT licence
([ADR-0069](../docs/adr/0069-hardware-design-files-under-mit.md)); a release
attaches the generated fabrication artifacts (gerbers and drill, BOM, print
files, STEP) and no prebuilt software binaries.

## Third-party material

The `rp235xb` footprints and STEP models under `eda/explorer-robot/` are derived
from the Raspberry Pi RP2350B Minimal reference design. See
[THIRD_PARTY_LICENSES.md](../THIRD_PARTY_LICENSES.md) for the notice.
