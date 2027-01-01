# Per-robot drive tuning is a stored calibration record produced by a panel-only Drive Tuning Calibration

The drive control law's capture-tuned constants lived in
`robot/crates/models/drive-core/src/tuning.rs` as compiled defaults. That is
workable for one robot measured on one bench, but a second prototype robot
cannot be commissioned without editing code, and tuning values learned on one
robot must not be recompiled into another. Physical dimensions stay fixed for
this robot model, so the gap is the **robot-intrinsic** control-law tuning:
stillness thresholds, stop-time and stop-observation gates, the fine-correction
effort ladder derived from the loaded motor curve, motion-onset gates and the
straight heading loop gains. Floor-dependent quantities are deliberately not
part of it.

The decision is a versioned per-robot **Drive Tuning record** stored in flash,
measured by a hands-on panel **Drive Tuning Calibration** on a reference
surface, resolved at boot against the loaded Motor Calibration, and falling
back to the compiled `tuning.rs` defaults with an operator-visible state when no
valid record applies.

**Status:** accepted; amends ADR-0074's no-new-calibration consequence for
robot-intrinsic drive tuning only; amended 2027-01-01 (body stillness is a
per-sample attitude-compensated threshold, not a locally learned static
reference).

**Considered Options**

- **Keep tuning as compiled constants edited per robot.** Rejected: a second
  prototype then needs a code change and a rebuild, and the robot's own measured
  tuning is not distinguishable from bench defaults.
- **A bench-only capture or build-time per-robot configuration.** Rejected: it
  moves the commissioning out of the robot and the panel, and a build-time
  configuration is still a code change per robot.
- **Store all tuning including floor-dependent values in a per-floor table.**
  Rejected: floor-dependent distance scales stay with Distance Calibration on
  the floor in use (ADR-0066), and a per-floor tuning table is a lookup table in
  disguise; surface-dependent constants should move to local learning instead.
- **Store a stop/deceleration profile or calibrate the accelerometer.** Rejected:
  the Travel Landing learns its stop locally at the stop where the robot is
  (ADR-0074), and accelerometer bias is handled by the DMP bias snapshot and
  Attitude Zero; a stored deceleration profile would be a per-floor constant.
- **Give the calibration a wire `ProcedureId` and Remote Catalogue entry.**
  Rejected: hands-on calibrations are Remote-refused, and Attitude Zero is the
  established panel-only precedent (ADR-0065); a wire change would require
  protocol and Bridge work for no operator benefit.
- **A stored versioned record resolved against the loaded motor calibration.**
  Chosen.

**Decision**

- **Drive Tuning record.** A fixed-length, versioned, checksummed binary record
  in its own flash key (`DriveTuning`): format version, declared length, a
  non-zero Calibration Run Id, the non-zero source Motor Calibration Run Id and
  source Calibration Floor, fourteen calibrated `f32` fields and a CRC. It is
  validated on build and load; malformed, unsupported, corrupt or implausible
  records are rejected rather than partially decoded. A later arc tuning section
  bumps the record version.
- **Robot-intrinsic scope and classification.** The record stores only the
  robot-intrinsic calibrated values: static body stillness thresholds and rest
  yaw delta, stop-time default/limits and stop-observation gates, motion-onset
  gates, and straight heading `KP/KI/KD`. The fine-correction effort ladder is
  derived from the loaded Motor Calibration Curve floor (`floor + 5`,
  `floor - 5`, `floor + 30`) from the record's source floor and re-derived from
  the loaded floor on resolution, so it is a derived value rather than stored
  constants. Every remaining `tuning.rs` constant is fixed design policy
  (timeouts, tolerances, ramp start, handoff margin, progress tolerances,
  deadbands, filter time constants, rate limits, clamps, iteration bounds,
  response-gain bounds, encoder anomaly/stall/timeout bounds and control
  intervals), inherited curve policy, or locally learned per stop (`StopModel`,
  Step Response adaptation and the static gravity/bias reference). The record
  excludes geometry (track width and sprocket circumference stay compile-time),
  floor-dependent Directional Distance Scale and Direction Speed Trim, any
  per-floor table, any stored stop/deceleration profile and accelerometer
  calibration.
- **Runtime plumbing and defaults fallback.** Firmware resolves the applied
  `DriveTuning` in calibration state from the stored record and the loaded Motor
  Calibration run id and floor, and passes it through `Intent::new_with_tuning`
  at every drive intent construction site. Absent, invalid or stale records
  apply `DriveTuning::DEFAULT` with the loaded motor floor's step ladder, so the
  compiled defaults remain the off-calibration behaviour and existing default
  tests and scenarios are unchanged. A stale record means its source Motor
  Calibration Run Id differs from the loaded one (or no motor calibration is
  loaded); a Motor Calibration re-run makes the stored record stale and falls
  back immediately without rewriting flash.
- **Panel-only Drive Tuning Calibration.** `Calibrate` lists a hands-on
  `Drive Tuning` entry (title **Drive Tuning Calibration**) opening the running
  screen, with a held Result Report and a System Info `Calibration → Drive
  Tuning` page. It has no wire `ProcedureId`, no Remote Catalogue entry and no
  Link Protocol, Bridge or Remote change; its boot load is panel-only and its
  `CalibrationDataLoaded` event is not forwarded on the wire. Preconditions are a
  loaded Motor Calibration Curve and both measured Directional Distance Scales;
  without them the procedure fails fast with a clear reason.
- **Commissioning sequence.** On a reference surface (hardwood is close to
  ideal) with the Floor-Drop Gate armed and the motor rail checked, the
  procedure runs bounded, stop-checked phases through the existing motor, drive
  and IMU seams: static rest capture (still thresholds and rest delta),
  brake/stop bursts (stop-time default/limits and observe gates), step/breakaway
  bursts at the floor-derived effort ladder (motion-onset gates), heading plant
  bursts while straight rolling with a known opposite differential (plant gain,
  conservative gains and the closed-loop verification predicate), then a short
  straight verification drive under the candidate tuning applied temporarily.
  The versioned record is built and validated, saved with the existing flash
  confirmation, timeout and restore semantics, and its Result Report is held
  until Back. A save timeout reports `Unconfirmed`; only queue-full and write
  failure prove nothing was written. Stop, abort or a verification failure
  restores the previously applied tuning and writes nothing.
- **Provisional formulas and cross-surface validation.** The derivation formulas,
  loop-shaping targets and plausibility bands are fixed provisional policy in the
  host-tested model (`drive_core::drive_tuning`). The procedure runs on the
  reference surface and its results are validated on the other surfaces; if a
  candidate proves surface-dependent it should move to local learning rather
  than become a per-floor tuning table.

**Consequences**

- Robot-intrinsic tuning becomes data: a second prototype is commissioned from
  the panel without editing code, while the compiled `tuning.rs` values remain
  the documented starting defaults and the fallback.
- A Motor Calibration re-run makes the stored Drive Tuning record stale until
  Drive Tuning is re-run; the applied tuning falls back to the defaults with
  `Missing` and an `Applied: Stale motor` page row rather than silently using
  mismatched tuning.
- Changing a floor's distance scales does not disturb the stored Drive Tuning
  record: distance scales remain the floor-in-use calibration, and Drive Tuning
  stores no floor-dependent value.
- The Drive Tuning Calibration moves the robot briefly on the reference surface
  (short rotation bursts, two straight rolling arcs and a 25 cm verification
  drive), so it needs clear space and an operator at the robot; it is
  hands-on and Remote-refused.
- No Link Protocol, Bridge or Remote change is introduced; the robot package
  version bumps with the feature under the normal versioning practice.

---

**Amendment (2027-01-01, gravity/bias classification).** The locally learned
per-stop state is the `StopModel` stopping time and Step Response adaptation;
there is no static gravity/bias reference. Gravity is cancelled per sample from
the DMP roll/pitch attitude (`body_motion`) and sensor bias is owned by the DMP
Bias Snapshot calibration, so the calibrated stillness thresholds in the
Drive Tuning record are applied to the per-sample attitude-compensated
residual and the quiet gyro. The record format, stored fields, runtime plumbing
and calibration phases are unchanged (the static-rest capture measures the
stillness thresholds it already stored).

**References**

- [ADR-0074](0074-straight-and-arc-share-a-travel-landing.md) — the Travel
  Landing's local stop learning and the original no-new-calibration consequence
  this decision amends for robot-intrinsic tuning.
- [ADR-0066](0066-directional-calibration-separates-motor-and-track.md) — the
  Directional Distance Scale and Direction Speed Trim that remain the
  floor-dependent Distance Calibration.
- [ADR-0065](0065-attitude-zero-stays-separate-from-dmp-compass-calibration.md) —
  the panel-only calibration precedent.
