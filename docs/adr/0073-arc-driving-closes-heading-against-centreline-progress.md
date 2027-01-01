# Arc driving closes heading against centreline progress and lands travel before heading

The inherited arc code from simple-robot was never completed: it commands a fixed open-loop
inner/outer track ratio, nudges the ratio with encoder-derived expected yaw against accumulated IMU
yaw, completes on inner-track encoder revolutions while still moving with a 40 % ramp floor, and
never checks the IMU heading or comes to rest. It cannot land a quarter circle within ±0.5° of
heading or a full circle within 3 cm of its start. The decision is that an arc is its own
closed-loop drive in **Drive Core**: the heading target is tied to centreline encoder progress,
DMP yaw is the truth for heading, the travel lands through the shared **Travel Landing**, the final
heading lands in place through the shared **Fine Correction**, and convergence is accepted only at
**Braked Rest**; no track-width calibration is introduced.

**Status:** accepted.

**Considered Options**

- Keep the inherited ratio correction and only fix completion. Rejected: encoder-derived expected
  yaw is a second geometry model, the standing heading error of a proportional correction is a
  radius bias, and completion never checks the IMU heading.
- Open-loop arc with a calibrated track width. Rejected: the turn radius would depend on a stored
  constant and still ignore slip; the heading-vs-progress loop holds 1/R without one.
- Time- or yaw-rate-profile-based arc. Rejected: it ties curvature to time instead of distance;
  the landing quantity is distance along the arc, so progress is the natural reference.
- An arc-specific final pose correction. Rejected: closing the final heading is the same heading
  landing the turns already solve; it must be one shared implementation.
- Fine arc continuation at low speed for the last degrees. Rejected: low-speed arc motion inherits
  breakaway stiction; the slow approach and the shared correction step are the existing answer.
- Encoder-measured position correction at rest. Rejected: during braking and at rest the encoders
  may slip and there is no on-board ground truth for position; a travel Correction Step would
  measure its own error with the same encoders.
- Four Test Mode procedures (circle and 180°, left and right). Rejected: four separate footprints
  and four wire identities; one out-and-back sequence covers both turn sides and both travel
  directions on one r = 70 cm circle footprint with the existing Arc Drive Procedure identity.
- A perpendicular pose or heading measurement for the radius. Rejected: the DMP has no position;
  radius is judged externally at the half-circle diameter.

**Decision**

*Vocabulary.* The existing `DriveDistance` command and `DriveDistanceKind::CurveArc` vocabulary is
kept (radius, arc length, turn side, travel direction, speed, calibration path); its control law
is replaced, and the inherited curve code path and its host tests and bench scenario expectations
are retired. **Turn Side** names the inner-track side in both travel directions: left means the
left track travels the shorter arc, so a reverse left arc turns the robot clockwise.

*In-flight law.* At the start of a leg the DMP yaw is captured; centreline progress `s` is the
mean of the two tracks' encoder distance using the travel direction's measured distance scale.
The heading target is `yaw_start + σ·s/R`, with `σ` derived from travel direction and turn side so
the target is signed in the DMP's yaw sense. The loop is a proportional-integral correction on the
DMP yaw error applied as a curvature bias on the nominal-geometry inner/outer ratio
(`TRACK_WIDTH_CM` and `SPROCKET_CIRCUMFERENCE_CM` feed-forward only), with clamping and
anti-windup. The existing yaw-rate estimator is fed for the handoff prediction and the trace only.
The loop holds the requested radius without any track-width or turn-radius calibration; a
systematic curved-travel scale bias revealed by the diameter gate is absorbed by one tuning
constant, the **Arc Distance Scale**, not a calibration Procedure.

*End of arc.* The arc's travel is landed by the shared **Travel Landing** (ADR-0074), then its
remaining heading is closed in place by the shared **Fine Correction** extracted from Rotate Exact
(ADR-0074). Completion is accepted only at **Braked Rest** with heading within ±0.5° of the target
and encoder progress within tolerance of the arc length (initial ±2 cm, a tuning value), otherwise
the intent fails with its reason. The heading lander's in-place rotation does not move the centre;
a large residual would shorten the path by `R·θ`, which is why the travel landing hands off close
to the endpoint and the progress tolerance bounds the residual.

*Arc Drive Test Mode.* One Test Mode Procedure keeps `Procedure::ArcDrive`, the label `Arc Drive`
and wire `ProcedureId::ARC_DRIVE` (`0x000A`), so there is no Link, Bridge or Remote change. Its
sequence is one out-and-back circle at r = 70 cm, speed 80: forward-left 90°, forward-left 90°,
reverse-left 90°, reverse-left 90°, an in-place `RotateExact` 180° (direction immaterial), then
forward-right 90° twice and reverse-right 90° twice, with a 10 s pause holding **Short Brake**
after every leg and after the 180° turn for floor markers. The left block traces the circle
counter-clockwise and the right block retraces the same circle clockwise after the 180° turn, so
one 140 cm-diameter footprint carries start, east, north (the shared 180° point of both blocks)
and west markers. The running screen shows the phase and pause countdown; the held Result Report
carries robot-estimated per-leg heading error, revs and cumulative yaw; Stop cancels any phase;
ground truth is external measurement.

*Acceptance.* External measurement at rest on hardwood, tiles and carpet, with no per-floor table:
quarter-circle heading error within ±0.5°; half-circle start-to-180° distance 140 cm ± 2 cm;
full-circle resting position within 3 cm of the start mark. The gates assume a loaded **Motor
Calibration Curve** and measured forward and reverse **Distance Scales**; nominal fallbacks still
run untuned. Tuning is untethered through a `telemetry_logs,remote_logging` build, with detailed
arc traces behind `telemetry_logs`; no tethered probe is used for tuning.

**Consequences**

- The inherited curve control law, its encoder-based correction and its inner-track completion
  are removed; `DriveDistanceKind::CurveArc` and the drive queue surface stay.
- Arc completion depends on the Travel Landing and on Fine Correction being shared with Rotate
  Exact; the arc Test Mode and the host tests change together with the control law.
- The arc's radius is held by the heading loop, not by a stored geometry; the only new radius
  lever is the Arc Distance Scale tuning constant if the diameter gate shows a systematic bias.
- No wire change: `ARC_DRIVE` and the Procedure catalogue stay as they are; only the robot
  package version bumps with the implementation.
- The old Arc Drive test, its 360° single leg and its 10 s countdown, are replaced by the
  out-and-back sequence; the Straight Drive and Turns Test sequences are unchanged.
