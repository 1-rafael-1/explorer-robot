# Geometry-derived floor-drop thresholds, named readout and Floor-Drop Escape

The **Floor-Drop Threshold** was a single 400 mm value for both rangefinders,
never grounded in the pair's mounting. On a flat floor the **Front Rangefinder**
reads about 32 mm and the **Rear Rangefinder** reads about 7–10 mm. The front
beam is angled roughly 30° from vertical; the rear looks straight down from
about a quarter of the body length inboard of the rear edge. With that
geometry, 400 mm corresponds to a fall of roughly 32 cm at the front and 39 cm
at the rear — far beyond the 5–7 cm the robot can survive. A standard European
stair riser of about 18 cm produces a front reading of only about 240 mm, so the
old threshold would not trip at all on normal stairs.

The panel's **Rangefinder Test Readout** also did not name its two columns, so
the operator could not reliably tell which sensor was being watched near an
edge. Separately, when a **Floor Drop** did brake the robot — especially in
reverse, where the straight-down rear sensor sits inboard and gives no
look-ahead — the robot could come to rest still overhanging. The **Floor-Drop
Gate** correctly refused every movement while the drop was latched, including
the movement that would pull the robot back from the edge.

**Status:** accepted.

**Considered Options**

- **Keep the shared 400 mm threshold.** Rejected: it is not grounded in the
  mounting geometry, misses a normal European stair riser, and only trips well
  beyond the robot's survivable drop.
- **Use the geometry-ideal 90 mm front / 60 mm rear thresholds.** Rejected: a
  beam near an edge can see the inside of the edge or mix surfaces rather than
  the ideal lower tread. The tighter 70 mm / 45 mm values keep over 2× and 4×
  the flat-floor readings while still tripping well below the 6 cm design drop.
- **Use relative-to-baseline or auto-calibrated thresholds.** Rejected: the
  thresholds are fixed per-sensor policy constants; calibration would add state
  and drift for no benefit over the measured geometry.
- **Make the escape an operator or Remote command.** Rejected: it is a safety
  response to a floor-drop brake, not an operator gesture, and must work across
  every mode, stay panel-only and require no Link Protocol change.
- **Key the escape direction to the interrupted travel direction.** Rejected: a
  rotation or a non-leading sensor event could then move toward the drop. The
  direction is keyed to the dropped sensor instead.
- **Use the normal distance ramp-down for the escape.** Rejected: the normal
  drive ramps down to 40 % near its target; the escape needs the full 80 % pull
  to rescue a robot already hanging over an edge.
- **Retry the escape while the drop stays latched.** Rejected: one bounded move
  per drop event, with no creep loop. The operator recovers the robot by hand
  if the first move does not clear the drop.
- **Move away from the drop on any brake.** Rejected: obstacle brakes, operator
  Stops, deadman stops and other stops must never move the robot on their own.
- **Decide the escape from the held drop flags.** Rejected: a sensor in its
  invalid `Unknown` hold may still retain a held drop, but an unverified
  opposite side must not count as a confirmed `Floor`.
- **Re-engineer the rear mount and angle.** Rejected for this decision: the
  straight-down, inboard rear mount is a recorded hardware limitation. The
  escape mitigates the overhang risk but does not add reverse look-ahead.

**Decision**

*Per-sensor Floor-Drop Thresholds.*

The single shared 400 mm threshold becomes two fixed per-sensor policy values:
**70 mm** for the **Front Rangefinder** and **45 mm** for the **Rear
Rangefinder** (`FRONT_DROP_THRESHOLD_MM` and `REAR_DROP_THRESHOLD_MM`). A
**Rangefinder Reading** is a distance along the sensor's beam, not a physical
step height. The detector keeps its existing boundary rule: a valid reading
strictly above the sensor's threshold sets `Drop` immediately, and a reading
equal to the threshold stays `Floor`.

| Sensor | Mounting | Flat-floor reading | Beam look-ahead | Reading at 6 cm drop | Threshold | Trips at | Margin over floor |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Front | ~30° from vertical, ~28 mm sensor height | ~32 mm | ~16 mm | ~101 mm | 70 mm | ~3.3 cm | 38 mm (~2.2×) |
| Rear | Straight down, ~8 mm sensor height, ~¼ body length inboard | 7–10 mm (~8 mm) | none | ~68 mm | 45 mm | ~3.7 cm | ~37 mm (~4.6×) |

The 6 cm design drop sits inside the 5–7 cm survivable band. At the front, a
32 mm flat-floor beam at 30° from vertical corresponds to about 28 mm of sensor
height and 16 mm of horizontal look-ahead; a 6 cm drop gives a reading near
101 mm, and 70 mm trips after about 33 mm of drop. At the rear, the straight-down
beam reads about 8 mm on the floor, so a 6 cm drop gives about 68 mm and 45 mm
trips after about 37 mm. Choosing 70/45 mm rather than the ideal 90/60 mm keeps
the margins above flat-floor variation and accounts for the beam seeing an
edge's inside wall or mixed surfaces.

The detector state machine, pair lifecycle, **Range Status** rules and timings
are unchanged: one valid over-threshold reading sets `Drop`, two consecutive
valid floor readings clear it, invalid and **No Target** streaks hold for the
existing 200 ms invalid hold and then fail safe to `Drop`, and the 150 ms stale
watchdog, three reset attempts, 1 s gate timeout and 10 Hz test publish rate
stay as recorded in ADR-0048 and ADR-0052. Only the threshold input is
per-sensor. Both thresholds are carried through the panel-only rangefinder
telemetry so the readout can show the policy in force.

*Named Rangefinder Test Readout.*

The **Rangefinder Test Readout** names its two columns **`Front`** and
**`Rear`**, matching the **Front Rangefinder** / **Rear Rangefinder** and the
Remote App vocabulary. The names are a header row above the existing seven data
rows per column, whose labels and formats are unchanged: `St`, `Rng`, `Sts`,
`Sig`, `Amb`, `Flr` and `Age`. The footer carries the pair state, the aggregate
floor state and both thresholds:

```text
Pair <state>  Flr <DROP|CLEAR>  TH F70 R45
```

A sensor with no sample keeps its `--` placeholders, and the footer's threshold
text is static policy data rather than a sample. The header and seven data rows
share the readout height above the fixed footer band at an even pitch, and
every header, cell and footer remains inside the status panel. The telemetry
carries `front_threshold_mm` and `rear_threshold_mm` in place of the single
threshold. The readout stays panel-only: it never enters Activity State or the
Link Protocol, and the **Sensors** System Info page and the Remote App's
front/rear labelling are unchanged.

*Floor-Drop Escape.*

- **Brake cause.** The drive interrupt vocabulary gains
  `InterruptKind::FloorDropBrake`, distinct from `EmergencyBrake`. The
  floor-drop behaviour handler sends it when a floor drop is detected; obstacle
  brakes, operator Stops, deadman stops and other emergency brakes stay plain
  `EmergencyBrake` and never initiate an escape.
- **Direction policy.** The pure policy lives in the `rangefinder` crate as
  `escape_direction(FloorDropStatus)` and `escape_interlock(status, direction)`.
  It reads the coherent per-sensor reported `FloorState` and `PairState`
  snapshot, never a held drop flag, so a sensor reporting `Unknown` during an
  invalid hold never counts as a confirmed `Floor`.

  | Front | Rear | Pair | Escape |
  | --- | --- | --- | --- |
  | Drop | Floor | Armed | Reverse |
  | Floor | Drop | Armed | Forward |
  | any other combination | | | none |

  The direction is keyed to the sensor that dropped, not to the interrupted
  travel direction: reverse away from a front drop, forward away from a rear
  drop. Both dropped, an opposite sensor that is not currently `Floor`, or a
  pair that is not `Armed` chooses no escape.
- **Scope.** Every floor-drop-caused brake while the **Rangefinder Pair** is
  **Armed** triggers the escape decision, across all modes and motion states,
  including rotations and cases where the robot was already stationary. A
  pre-flight **Floor-Drop Gate** refusal is not a brake and does not initiate
  an escape. Normal operator and Procedure movement remains refused while the
  drop is latched.
- **Move.** The escape is a dedicated internal drive move
  (`IntentParams::FloorDropEscape` / `ActiveIntent::FloorDropEscape`), not an
  operator command and not a queued Drive Action. It is a straight closed-loop
  move to a 5 cm encoder target at a fixed 80 % requested speed for the whole
  move, with no distance ramp-down to 40 %. It uses the normal trimmed
  calibration path and the travel direction's measured-or-nominal scale, plus
  the usual stall (1.5 s) and encoder-timeout (300 ms) fault handling. It
  bypasses the **Floor-Drop Gate** pre-flight only after the policy and
  opposite-sensor interlock pass, and never re-arms the pair. An escape hold
  keeps the pair armed across the interrupted Activity's terminal disarm, so
  the sensors and drop latch survive mid-escape. The model emits `BrakeAll` on
  completion or fault, and the braking teardown stops the sensor streams on any
  end path.
- **Ongoing interlock.** Before every model step, the firmware re-checks
  `escape_interlock`: the pair must still be **Armed** and the opposite sensor
  must still read `Floor` (the front for a forward escape, the rear for a
  reverse escape). If either fails, the escape stops and the braking teardown
  stops the tracks.
- **One per event.** A monotonic floor-drop event counter increments on each
  aggregate `false → true` detected edge. The drive records the event as handled
  before deciding, so it requests at most one escape per event with no retry
  loop if the drop stays latched after the move. The drop latch still clears
  only through the normal two consecutive valid floor readings.
- **Preemption and outcome.** Any new interrupt during the escape — operator
  Stop, obstacle brake, another floor-drop brake or deadman — preempts it and
  brakes. The escape is internal, raises no completion event and produces no
  Result Report; the interrupted Procedure or test still observes its original
  intent as cancelled/stopped, so `Straight Drive` and the distance calibration
  do not save or report a result on a floor-drop stop.
- **Accepted limitation.** The straight-down, inboard rear sensor has no
  look-ahead. If the robot cannot stop or escape because that sensor triggers
  too late, the result is a hardware mounting limitation, not a firmware
  defect; the escape mitigates overhang after a reverse drop but does not
  remove it.

**Consequences**

- The shared 400 mm threshold is superseded. The thresholds are grounded in
  the mounting geometry, trip at roughly 3.3 cm front and 3.7 cm rear, respond
  to a standard stair riser, and retain more than 2× and 4× the flat-floor
  readings.
- ADR-0048 and ADR-0049 carry superseded-in-part pointer notes to this ADR for
  their shared-400 mm threshold statements; ADR-0048's note also covers the
  named readout, floor-drop brake cause and escape gate bypass.
- The panel's **Rangefinder Test** names its columns `Front` and `Rear` and shows
  both thresholds in the footer, so the operator can tell which sensor is being
  read and what policy is in force. No Link Protocol, Remote App, Bridge or
  daemon change follows: the readout and thresholds remain panel-only.
- A floor-drop brake can now make one bounded 5 cm move away from the dropped
  sensor before braking. Obstacle brakes, operator Stops and other stops still
  never move the robot, normal motion remains gated while the drop is latched,
  and the escape leaves no completion event or result. One move may still be
  insufficient if the overhang persists; the operator recovers the robot by
  hand.
- The robot package's manual version is bumped once for the feature; no Link
  Protocol, Remote, Bridge or daemon version changes.
- Manual stair verification uses `Straight Drive` forward and
  `Calibrate → Distance Rev` reverse with a catch: it checks that the
  `FloorDropBrake` stops the robot, the **Floor-Drop Escape** moves it 5 cm away
  from the dropped sensor, the panel shows the named columns and `TH F70 R45`,
  and no calibration is saved.

**References**

- [ADR-0026](0026-rangefinder-connectors-unswitched-3v3.md) — rangefinder connectors, power and GPIOs.
- [ADR-0048](0048-vl53l0x-rangefinder-driver-and-lifecycle.md) — lifecycle, detector, gate and test mode (thresholds, brake cause, readout and escape gate bypass superseded in part).
- [ADR-0049](0049-vl53l1x-async-driver.md) — VL53L1X driver (threshold values superseded in part).
- [ADR-0051](0051-per-sensor-floor-drop-on-the-perception-stream.md) — per-sensor floor-drop bits on the Perception stream.
- [ADR-0052](0052-scene-statuses-do-not-drive-recovery.md) — scene statuses do not drive recovery.
- [ADR-0062](0062-build-identity-at-compile-time.md) — build identity and the manual package version.
