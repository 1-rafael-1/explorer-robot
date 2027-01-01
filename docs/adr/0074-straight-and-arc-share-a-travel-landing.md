# Straight and arc share a Travel Landing that stops short, confirms rest with the IMU and closes with travel Correction Steps

Straight Drive accepts completion on a moving encoder sample with a 40 % ramp floor and coasts to
rest, so its < 1 cm floor result is tolerance plus stop scatter, not landing. Turns land on a
heading whose truth (DMP yaw) is measurable at rest, but a travelled position has no on-board rest
truth because the encoders can slip while braking, and the floor under a drive can change before
the stop, so a stop model carried across commands is stale. The decision is one shared **Travel
Landing** for straight and arc that learns only at the stop where the robot actually is: slow
approach, **Undershoot Handoff**, IMU-confirmed **Braked Rest**, a stop measured with the encoders
and cross-checked by IMU body motion, then travel **Correction Steps**. The final heading of an arc
stays a separate shared **Fine Correction** extracted from Rotate Exact.

**Status:** accepted; amended 2027-01-01 (straight rest heading landing); amended 2027-01-01
(straight in-flight heading loop quieted); amended 2027-01-01 (straight in-flight heading loop
integral action); amended 2027-01-01 (straight heading damping and per-handoff landing
tolerance); amended 2027-01-01 (straight fine landing resolution, fallback and short-step
stopping); amended 2027-01-01 (per-robot drive tuning calibration); amended 2027-01-01
(per-sample attitude gravity compensation, no per-stop static reference); amended 2027-01-01
(approach floor stall margin above the loaded calibration floor).

**Considered Options**

- Hard brake from drive speed and complete on a moving sample (straight today). Rejected: the stop
  distance is surface- and momentum-dependent and is neither predicted nor verified.
- Copy the turn's measure-at-rest-and-retry loop onto encoder position. Rejected: the rest
  measurement would be the same encoders that slip while braking; travel has no yaw-like ground
  truth at rest.
- A stop model persisted across commands or drives. Rejected: the floor under the robot can change
  along or between drives, so a learned stop distance from elsewhere is a per-floor lookup table
  in disguise. Local learning at the stop uses the one floor that is constant for the stop.
- Use the accelerometer as a distance sensor (double integration). Rejected: bias and tilt make it
  useless over a drive and unreliable as the loop's distance measure. It is the motion, stillness
  and slip truth and the deceleration observer only; encoders remain the distance measure.
- A stored IMU acceleration or deceleration-profile calibration. Rejected for now: sensor bias is
  already handled by the DMP bias snapshot and Attitude Zero, and a static reference taken at the
  first Braked Rest cancels the remaining gravity and bias; a stored deceleration profile would be
  a per-floor constant. Parameters stay explicit so a calibration can be added later on evidence.
- Separate stop mechanics for straight and arc. Rejected: both stop a scalar remaining distance
  with the same momentum, brake and floor physics; straight is the better place to tune it first
  because it has a working Test Mode and a measured baseline.
- An arc-specific final pose correction. Rejected: the final heading is the same landing turns
  already solve; extract and share Fine Correction instead.

**Decision**

*Travel Landing.* The straight and arc **Drive Distance** intents share one end-of-drive phase in
**Drive Core**:

1. ramp down along the remaining distance or angle to a low rolling speed (the drivetrain is
   already rolling, so the breakaway floor does not set the speed; the end speed is a tuning value
   from captures);
2. brake short through an **Undershoot Handoff**, using **Predicted Rest** from the current rate
   and the observed stop behaviour plus a margin;
3. confirm **Braked Rest** from the body, not the wheels: gravity-referenced accelerometer and
   quiet gyro (raw accelerometer and gyro are plumbed into the drive observation alongside the
   DMP yaw);
4. measure the stop from the encoder travel through the brake with the IMU as motion and slip
   truth; a disagreement is a slip flag and the accelerometer-derived displacement is logged, not
   used in the loop;
5. close the remaining gap with travel **Correction Steps** — both tracks in the direction of
   travel, guard-bypassing, the same adaptive effort, stall-retry ladder, bounded iterations and
   exhaustion faults as the rotation step — ending each step on **Predicted Rest**, confirming
   **Braked Rest**, and adapting the next step from the measured **Step Response**; reversal only
   after a genuine overshoot;
6. complete only at **Braked Rest** with encoder progress inside tolerance (arc initial ±2 cm,
   straight its own tuned value), otherwise fail with a reason.

Everything a Travel Landing learns is learned at that stop; nothing is carried across commands,
drives or floors. The drive owns its stop: straight and arc intents ramp, brake, confirm rest and
then report completion, so a Test Mode no longer wraps a drive leg in its own brake and rest.

*Shared Fine Correction.* The rotation **Fine Correction** phase is extracted from its `TurnFrame`
and `RotateExact` telemetry coupling into a heading-target landing phase seeded by the owning
phase's handoff, and used both by `RotateExact` and by an arc's final heading landing. An arc lands
travel first and then heading in place (the centre does not move), so the two landings cannot
disturb each other. Straight has no heading landing; its in-flight heading loop is unchanged and
the parked straight-wobble scope stays out of this work.

*Sequencing and validation.* The Travel Landing is introduced in **Drive Core** and tuned on
**Straight Drive** first, against its existing external baseline (< 1 cm along and cross-track per
leg, < 1 cm return-to-start on hardwood, tiles and carpet), because it has a working Test Mode and
a measured baseline; the arc then uses the same layer with its own progress tolerance and the
shared Fine Correction. Detailed landing trace is behind `telemetry_logs`; characterisation and
tuning use an untethered `telemetry_logs,remote_logging` build, not a probe. Host tests and the
bench simulation cover the pure model; a characterisation bench or a calibration is added only if
runtime captures cannot answer a question.

**Consequences**

- Straight completion changes from a moving encoder sample to confirmed rest with a progress gate;
  its separate brake and rest queue step in the Test Mode retires and the straight floor gate is
  re-run for the new stop.
- The drive observation grows the body-motion readings (raw accelerometer and gyro) from the IMU
  task; no wire change and no new sensor lifecycle.
- One generalized **Correction Step** action serves equal-and-opposite rotation and same-direction
  travel; the effort ladder, stall retry, iteration bound and faults are shared rather than
  duplicated.
- Position is never verified at rest: the delivery is a better prediction and a local correction
  loop, not a ground-truth measurement; the floor gates remain external.
- No new calibration Procedure, IMU calibration or deceleration calibration is introduced by this
  decision; the pure model keeps every floor-dependent value and learned state explicit. ADR-0075
  later adds a panel-only **Drive Tuning Calibration** for robot-intrinsic tuning only; the Travel
  Landing's local stop learning, the floor-dependent distance scales and the no-stored-profile
  rule below are unchanged.
- Robot package version bumps with the implementation; no Link Protocol, Bridge or Remote change.

---

**Amendment (2027-01-01, straight rest heading landing).** Straight **Drive Distance** now closes its
rest heading in place after the **Travel Landing** reaches **Braked Rest**, reusing the shared
**Fine Correction** phase. Braking and track slip leave a small rest yaw that the straight drive
never corrected; the heading landing aligns each leg to its captured reference heading and
completes only when both the travel progress gate and heading within ±0.5° are satisfied, failing
with its own reason otherwise. A straight drive that captured no yaw reference keeps the open-loop
encoder behaviour and completes at Braked Rest. The **Travel Landing** itself remains
heading-agnostic and shared, and the in-flight straight heading loop and the parked straight-wobble
scope stay unchanged. The overall heading-landing deadline fails with `HeadingTimeout`; existing
fault labels are unchanged and there is no wire, Bridge or Remote change.

---

**Amendment (2027-01-01, straight in-flight heading loop quieted).** The straight **target-drive**
in-flight heading correction now acts on a low-pass filtered heading error, rate-limits changes
in the commanded correction and uses a small hysteresis deadband, while keeping the
proportional law, the existing speed-scaled clamp and the captured heading reference. The first
untethered **Straight Drive** captures showed the P-only loop acting on raw, noisy 112 Hz DMP yaw
samples and commanding a sustained/dithering left/right differential that scrubbed the tracks
and biased straight and reverse travel. The trace keeps the raw heading error and yaw; only the
control correction is filtered. **Continuous drive** keeps its unchanged raw proportional
heading law. The **Travel Landing**, the **approach floor** clamp and the straight rest
heading landing are unchanged, and there is no wire, Bridge or Remote change.

---

**Amendment (2027-01-01, straight in-flight heading loop integral action).** The straight
**target-drive** in-flight heading correction is now proportional-integral on the filtered heading
error, matching the integral rationale of the arc heading loop in ADR-0073: the hardwood capture
after the quieting amendment still showed a sustained ~1° standing error in both legs holding a
~4–5 % left/right differential needed to counter a real drivetrain/traction asymmetry, and that
~1° over 150 cm is ≈2.6 cm of cross-track drift. The integral term (speed units) accumulates the
gated filtered error over fresh-sample time and carries the steady differential at near-zero
error; it is clamped to the correction clamp and stops integrating into saturation, and resets
when the heading reference is captured. The hysteresis deadband now gates the error input to both
the proportional term and the integrator update while the integral's held correction still
applies, so it neither zeroes the held differential nor creates a limit cycle. The low-pass
filter, correction rate limit, speed-scaled clamp, **approach floor** clamp, reverse sign and
no-yaw open-loop behaviour, **continuous drive**'s raw proportional law, the arc curve law, the
straight rest heading landing and the trace's raw yaw and heading error are unchanged. Constants
remain provisional capture-tuned values, and there is no wire, Bridge or Remote change.

---

**Amendment (2027-01-01, straight heading damping and per-handoff landing tolerance).** The
recalibrated hardwood capture after the integral amendment showed the straight target-drive
heading loop still underdamped: the 250 ms error filter, rate limit and integral action produced
an in-flight heading error of about ±0.6° SD (range −1.8…+1.0°) with a ±3 % differential
oscillation. The straight in-flight heading correction now adds derivative damping on the existing
filtered yaw-rate estimator (degrees per millisecond; its sign is the heading error's rate of
change) and halves the integral gain (`KI = 1`, `KP = 2`, `KD = 0.5` speed units per degree-second,
provisional). The derivative is gated by the same hysteresis deadband as the proportional and
integral error inputs, the estimator ignores stale, duplicate and gapped samples so the damping
does not advance on missing samples, and anti-windup accounts for the combined proportional,
integral and derivative command. The proportional term, 250 ms filter, rate limit, deadband-held
integral, correction clamp, **approach floor** clamp, reverse sign, no-yaw open-loop behaviour,
trace's raw yaw and heading error and **continuous drive**'s raw proportional law are unchanged.

Separately, the shared **Fine Correction** convergence tolerance is now supplied by each owning
phase's handoff rather than being a shared constant. **Rotate Exact** passes the existing 0.5°
tolerance, while the straight rest heading landing passes a tighter provisional 0.2° tolerance
(`150 cm × sin(0.2°) ≈ 0.52 cm` of cross-track budget at the 150 cm leg), so a leg cannot hand the
next leg a reference rotated by up to 0.5° (the forward leg had ended at +0.407°, rotating the
reverse reference by about 1 cm of cross-track). Convergence, completion and iteration entry use
the handoff tolerance; the shared Correction Step logic, fault labels, Procedure identity and wire
are unchanged.

---

**Amendment (2027-01-01, straight fine landing resolution, fallback and short-step stopping).**
The carpet **Straight Drive** capture exposed a failure that the tighter straight rest heading
tolerance alone could not avoid: on carpet a shared **Correction Step** at the 45 % effort floor
lands a physical quantum of about 0.9–1.25° of yaw, so the 0.2° target made the loop reverse every
step, oscillate, and exhaust its 15 iterations with `CorrectionExhausted` while travel had already
converged. Two things address it.

First, `Handoff` now carries a **Fine Landing Policy** whose default is the strict **Rotate
Exact** policy — no fallback, the 60 ms yaw-rate filter and the rotation stop-observation rate
gate — so rotation actions, outcomes and tests are unchanged. The straight rest heading landing
passes its 0.2° target tolerance with a bounded provisional **0.5° fallback** (the rotation
heading tolerance and the original straight heading tolerance). Before issuing another Correction
Step, and at the iteration bound, a landing with a fallback completes at the resting yaw when the
remaining error is no larger than half the last measured step rest delta
(`FINE_EARLY_STOP_STEP_FRACTION`, so another full step would likely worsen it) and inside the
fallback, respectively.
Every completion, including a fallback completion, is still accepted only at confirmed **Braked
Rest**; an error beyond the fallback still fails with `CorrectionExhausted`, and the timeout,
stall-retry and motion rules and fault labels are unchanged.

Second, the straight policy gates a more responsive short-step stopping mode: a 20 ms fine
yaw-rate filter (`FINE_STEP_RATE_FILTER_TAU_MS`) for motion onset and **Predicted Rest** instead of
60 ms, and a lower 0.001 °/ms stop-observation rate gate
(`FINE_STOP_OBSERVE_RATE_DEG_PER_MS`) so short-step stops below the rotation 0.01 °/ms gate still
teach the existing stop model. Both constants are provisional capture-diagnosed values documented
with provenance in the tuning module; the stop model itself and all rotation constants are
unchanged.

The cross-track trade-off is deliberate and bounded: the 0.2° target remains (`150 cm × sin(0.2°)
≈ 0.52 cm`), while the worst-case accepted fallback of 0.5° is `150 cm × sin(0.5°) ≈ 1.3 cm` of
cross-track over 150 cm, and is accepted only when the step quantum prevents a finer landing
(typical expected error ≤0.3°, about 0.8 cm). No wire, Bridge or Remote change is introduced.

---

**Amendment (2027-01-01, per-robot drive tuning calibration).** ADR-0075 adds a panel-only
**Drive Tuning Calibration** and a versioned per-robot **Drive Tuning record** for the
robot-intrinsic control-law tuning (static stillness thresholds and rest delta, stop-time and
stop-observation gates, motion-onset gates, the motor-floor-derived Correction Step effort ladder
and the straight heading gains), so the compiled `tuning.rs` values become hardwired starting
defaults used only when no valid record is loaded. This amends only the "no new calibration
Procedure" consequence above and leaves this decision's Travel Landing, local per-stop learning
and exclusions intact: there is still no geometry calibration, no per-floor table, no stored
stop/deceleration profile and no accelerometer calibration, and the floor-dependent Directional
Distance Scale + Direction Speed Trim stay with Distance Calibration on the floor in use. The
Drive Tuning Calibration is panel-only with no wire `ProcedureId`, Catalogue, Link Protocol,
Bridge or Remote change.

---

**Amendment (2027-01-01, per-sample attitude gravity compensation instead of a per-stop static
reference).** The considered option above mentions a static accelerometer reference taken at the
first **Braked Rest**; no such per-stop reference is implemented or needed. Gravity is cancelled
per sample from the DMP roll/pitch attitude in the body-motion conversion, and sensor bias is
owned by the DMP Bias Snapshot calibration (and Attitude Zero). **Braked Rest** stillness applies
the calibrated thresholds to that per-sample attitude-compensated residual and the quiet gyro.
The conversion stays pure and host-testable, no persistent or per-stop accelerometer calibration
is stored, and the rest checks were validated across floors; the Travel Landing's local
`StopModel` and Step Response learning and the no stored deceleration-profile rule are unchanged.
No control behaviour changes.

---

**Amendment (2027-01-01, the DMP Bias Snapshot does not bias-correct the body-motion path).** The
amendment above (and the considered option's "sensor bias is already handled by the DMP bias
snapshot and Attitude Zero") overstates the snapshot's role: only Attitude Zero is in the path.
The body-motion sample carries the raw, uncorrected accelerometer and gyroscope from the DMP
packet, and the snapshot's nine bias words only correct the DMP's own calibrated outputs and its
fusion (the calibrated gyro, and hence DMP yaw). Gravity cancellation uses the
Attitude-Zero-corrected DMP roll/pitch — a residual mounting tilt would otherwise inflate the
residual — while the static gyro and accelerometer offsets and any remaining attitude error are
absorbed into the calibrated stillness thresholds, which the Drive Tuning Calibration measures on
the same raw signal. No behaviour change.

---

**Amendment (2027-01-01, approach floor stall margin above the loaded calibration
floor).** The approach end speed and the heading-correction floor now hold a fixed
stall-safe margin above the loaded **Calibration Floor**
(`APPROACH_FLOOR_MARGIN = 5` percentage points, matching the Correction Step
derived start offset `floor + 5`). The floor is the highest **Breakaway** of the
four Motor Calibration Test Legs, so holding a rolling track exactly at it leaves
no stall margin: in the sixth Drive Tuning hardware capture the gen-3 verification
drive's approach held a track at the loaded 30 % floor while the other kept
moving for more than the 200 ms anomaly window (yaw error grew to −1.9° and the
drive faulted `EncoderAnomaly`). The margin is added only when the requested base
speed is at or above the floor, and the effective bound is capped at the current
requested base/command speed so the approach never lifts a drive above what it
asked for; a drive requested below the floor keeps the 15 % low rolling approach
and is not lifted to the floor plus margin. The heading-correction clamp keeps
its outer-track-rises-with-the-inner behaviour and ±100 bounds. `approach_end_speed`
(exported from `drive_core`) is shared by the ramp and the Drive Tuning
calibration's landing-like stop burst so the measured landing stop matches the
speed the Travel Landing's approach ends at. No wire, Bridge or Remote change.
