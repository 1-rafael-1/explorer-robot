# Directional calibration separates motor behaviour from track physics

Straight Drive reverse legs consistently travelled 7–9 cm beyond the tape
estimate while forward was accurate, the effect followed the robot's reverse
direction across a 180° swap, raw encoder counts showed no undercount, and
reverse ran 11–12 % faster for the same commanded speed and distance. The
implied ground scale was about 17.6 counts/cm in reverse against 18.45
counts/cm forward (~4.5 %). In-place turns need equal-magnitude opposite track
speeds, so the fresh observation also exposed translation during Turns Test.

Motor Calibration and Basic Motor Test run on the bench with the tracks free,
so they observe encoder speed, not ground travel. The direction-specific
counts/cm is a ground-contact effect. The decision is therefore a two-layer
model: a motor-only bench curve that equalises encoder speed across all four
Test Legs, plus a runtime Direction Speed Trim derived from two independently
measured Directional Distance Scales. Motor output is known before track
physics is applied, Basic Motor Test stays independent of Distance
Calibration, and no motor-curve re-derivation is needed when a distance scale
changes.

**Status:** accepted. Partly supersedes ADR-0054 (the global-target rejection
and the per-direction Target Speed rule) and ADR-0056 (the Target Speed rule
and record version 4), and extends ADR-0057 (the verification now also reports
cross-direction equality).

**Considered Options**

- **Keep the forward-only Distance Scale and per-direction motor targets.**
  Rejected: reverse ground travel keeps its ~4.5 % scale error and a turn with
  equal-magnitude opposite tracks still translates.
- **Put physical cm/s Target Speed inside the Motor Calibration Curve using the
  Distance Scales.** Rejected after the bench clarification: the motor sweep runs
  with the tracks free, so using a ground-contact scale there conflates motor
  behaviour with track physics and makes Basic Motor Test depend on Distance
  Calibration.
- **Encoder-speed curve only, with no Direction Speed Trim.** Rejected: it
  equalises motor output but leaves the ~4.5 % ground-speed asymmetry in turns,
  so Requirement 2's physical-speed equality is not met.
- **Boost the faster leg up to a chosen target.** Rejected: the slowest leg
  still sets the top speed, and attenuation-only preserves the existing
  "corrections never exceed 1.0" rule.
- **One two-leg Distance Calibration run with an atomic save, or a direction
  choice step.** Rejected for workflow: two independent procedures add no
  steps to the familiar flow, allow one direction to be recalibrated alone, and
  make direction explicit in Activity State and logs.
- **Migrate a version 4 record into version 5.** Rejected: it mixes the old
  per-direction motor targets and a single forward-only scale with the new
  model; consistent with the version 3 → 4 policy, the robot recalibrates.
- **Keep a curve-less (scale-only) record valid defensively.** Rejected: the
  loaded-motor-curve gate means no Procedure can produce one, so it would be
  dead half-calibrated state.
- **Two layers with bench encoder speed and a runtime Direction Speed Trim.**
  Chosen.

**Decision**

- Consecutive calibrations are gated and ordered: **Motor Calibration** first;
  each **Distance Calibration** run (`Distance Fwd`, `Distance Rev`) then
  requires a loaded Motor Calibration Curve and fails fast with an
  operator-visible reason without one. Motor Calibration itself is allowed
  while both distance scales are unmeasured.
- **Motor Calibration Curve** is motor-only. Its **Target Speed** at each Power
  Step is the slowest of the four **Test Legs** in bench encoder counts per
  second, so corrections are attenuation-only (≤ 1.0). The **Calibration
  Floor** remains the highest **Breakaway** across all four Test Legs; requests
  below it pass through raw. If any Test Leg did not sustain motion at a step,
  there is no target at that step.
- **Distance Calibration** is two independent Procedures, one per travel
  direction. Each measures a 150 cm leg at speed 80 on the nominal scale,
  through the loaded motor curve with **Direction Speed Trim** skipped, divides
  the accumulated counts by the operator's taped distance, updates only its own
  direction's scale and measured flag, saves with flash confirmation, and holds
  a per-run Result Report. Cancel or rejection restores only that direction's
  previous scale. The overall Distance calibration reports Loaded only when
  both directions are measured.
- **Directional Distance Scale** is the pair of direction-keyed Distance Scales
  with per-direction measured flags. An unmeasured direction falls back to the
  nominal scale and reports Missing; it never mirrors the other direction. A
  direction's scale selects both the encoder target and the reported distance
  for travel in that direction, including curve/arc distance legs. Rotation and
  in-place turns do not use a distance scale for control; rotation telemetry
  may carry the Directional Distance Scale only to report accumulated track
  travel.
- **Direction Speed Trim** is derived at runtime from the Directional Distance
  Scale and trims each direction's Target Speed before inversion through the
  leg's measured speed series, so equal requested speeds give equal ground
  speed. The slower direction (larger counts/cm) is the reference, keeping
  every trim ≤ 1. Normal `SetTracks` applies it; **motor-only paths** —
  Basic Motor Test verification, the bench precision regression and Distance
  Calibration legs — skip it. Saving a distance scale updates the trim and
  never re-derives the Motor Calibration Curve.
- The **Motor Calibration record** moves to format version 5. It carries the
  Motor Calibration Curve, raw measurements, both direction scales and their
  measured flags, the motor-sweep-only **Calibration Run Id** (non-zero for any
  loaded record), breakaway and motor-correction caches and a CRC. Version 4
  records and curve-less records are rejected as not calibrated, not migrated.
  Saving a distance scale preserves the other direction and the curve.
- **Basic Motor Test** stays bench-only and independent of Distance
  Calibration. It keeps per-direction **Track Divergence** / **Corrected Max**
  and adds **All-Leg Divergence** over the four corrected Test Leg counts at
  each gated Power Step, reported as `All-leg max`. The bench regression gates
  All-Leg Divergence at 30–90 % with the existing < 5 % threshold; 20 % remains
  informational.
- The panel exposes `Distance Fwd` and `Distance Rev` as two Procedures under
  `Calibrate`. The existing wire `ProcedureId` `0x0004` remains Forward and the
  reverse procedure adds a new additive id `0x0010`. System Info's Distance
  page shows both direction rows plus the applied Direction Speed Trim; the
  Motor Cal page drops its single-scale rows.
- Confirming the track/cog seating mechanism is not a gate; the empirical
  direction-specific behaviour is sufficient, and the mechanism remains a
  diagnostic question.

**Consequences**

- A version 4 record boots as not calibrated: Motor and Distance both report
  Missing until Motor Calibration and both Distance Calibration runs complete.
- On a fresh robot the motor curve is first derived with nominal scales for
  both directions; after each direction scale is measured the Direction Speed
  Trim immediately reflects the best available scales. Ground-speed equality is
  exact only when both direction scales are measured; with one unmeasured the
  residual equals that direction's nominal-scale error.
- The common slowest Test Leg caps the target speed at each Power Step. In the
  observed robot reverse is faster, so forward is not capped; if a future
  drivetrain has reverse slower, forward top speed would be capped to match it.
- Basic Motor Test can prove the motor curve, not the ground Direction Speed
  Trim. The trim is validated on the floor by Turns Test translation and
  Straight Drive tape measurements.
- Normal `SetTracks` gains a second calibration layer and a motor-only variant;
  the motor driver reads the Directional Distance Scale as well as the curve.
  The pure resolution maths stays in the host-tested model crate.
- Adding the reverse procedure id requires a `link-protocol` minor bump; the
  `explorer-robot` package takes its usual feature patch bump.
