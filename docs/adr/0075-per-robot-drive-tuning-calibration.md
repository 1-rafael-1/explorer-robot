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
reference); amended 2027-01-01 (the DMP Bias Snapshot does not bias-correct the
raw body-motion path); amended 2027-01-01 (commissioning retry, field-named
reasons, rest/rail freshness and shared motor-enable state after the first HIL
capture); amended 2027-01-01 (stillness thresholds derived at post-motion Braked
Rest, operating-speed heading plant and forward-then-reverse verification,
record format version 2); amended 2027-01-01 (bias-tolerant heading plant
identification and Braked-Rest-matched post-motion stillness sampling after the
fourth reference-surface capture; record version 2 unchanged); amended
2027-01-01 (stillness thresholds from the brake and step rests only, median
per-window settled peak, per-window motion-contamination rejection and live
trace yaw during a control stall after the fifth reference-surface capture;
record version 2 unchanged); amended 2027-01-01 (landing-like forward stop
burst as the primary stillness-threshold input after the sixth
reference-surface capture; record version 2 unchanged).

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

---

**Amendment (2027-01-01, the DMP Bias Snapshot does not bias-correct the raw
body-motion path).** The amendment above (and the rejected option's
"accelerometer bias is handled by the DMP bias snapshot and Attitude Zero")
states the bias ownership too strongly. The body-motion sample the stillness
check reads carries the raw, uncorrected accelerometer and gyroscope from the
DMP packet; the snapshot's nine bias words only apply to the DMP's own
calibrated outputs and its fusion (the calibrated gyro, and hence DMP yaw).
Attitude Zero is the one calibration in the path, because gravity is cancelled
from the Attitude-Zero-corrected roll/pitch. The static gyro and accelerometer
offsets are therefore not removed but absorbed into the calibrated stillness
thresholds, which the Drive Tuning Calibration's static-rest capture measures on
the same raw signal. The record format, stored fields, runtime plumbing and
calibration phases are unchanged; nothing in the calibration order changes and
the DMP Bias Snapshot remains the DMP yaw/fusion calibration.

---

**Amendment (2027-01-01, commissioning robustness after the first
reference-surface capture).** The commissioning phases keep their decisions and
the record format, stored fields and version are unchanged. Two capture-driven
fixes harden the procedure: a brake/stop burst with no measurable rotation is
retried once at the derived effort ladder's top effort and then fails as
`Brake burst did not move` instead of a generic out-of-range rejection, and
derivation failures name the offending measured or tuned field in their static
operator reason. The calibration's own yaw-rest check now uses a longer hold
and half the derived rest tolerance so creep is not accepted as rest, and its
in-run low-rail check ignores rail samples older than 1 s. The motor-driver
enable state is published by the motor driver task in a shared lock-free leaf
so the calibration's direct enable/disable toggles and the drive loop's standby
wake agree; the motor driver remains the sole owner of the standby pin.

---

**Amendment (2027-01-01, verification-drive IMU lifecycle and brake-burst
motion threshold after the second reference-surface capture).** The calibration
procedure now releases its IMU readings stream and restores the default fusion
mode before it submits the 25 cm verification drive, and waits for the IMU task
to acknowledge the stop, so the drive takes the normal pre-flight fresh-start
path (start, first sample, DMP Settling, drain) instead of finding the
procedure's stream already running with a feedback queue full of old samples.
Independently, the drive pre-flight's already-streaming path drains the IMU
feedback queue before returning, and the distance model ignores yaw samples
timestamped before the drive started, so a queued stale sample can never become
a heading reference. A brake burst must rotate at least 2° across its rate
window to count as measured: the capture's marginal 35 % burst crept about 1°
at -0.00517 deg/ms and produced a 7.4 ms stop time, while the 60 % retry
rotated about 10.8° at -0.054 deg/ms and produced 110.9 ms. A burst below the
threshold takes the bounded top-effort retry and fails as `Brake burst did not
move` if it still does not rotate measurably. The record format, stored fields,
version, operator phases and wire remain unchanged.

**Amendment (2027-01-01, post-motion rest thresholds, operating-speed
calibration and forward-then-reverse verification).** The static-rest capture is
a motors-off quiet window and under-measures a real Braked Rest after an 80 %
stop, so the stillness thresholds and rest yaw delta are now derived from
measured post-motion Braked Rest samples as well as the static lower bound.
After every brake, step and heading burst confirms rest, the procedure samples a
bounded post-motion rest window (four fresh samples at 50 ms cadence, yaw
relative to the window start, matching the drive's rest window); each sample
uses the same gravity-referenced body-motion residual and raw gyro signal the
drive's Braked Rest check reads. The per-field covering maximum of the static
and post-motion derivations becomes the stored `still_accel_residual_g`,
`still_gyro_dps` and `rest_delta_deg`; no compiled default is used as a floor
and every value remains measurement-derived.

The heading plant bursts now run at the 80 % operating speed with the same ±8
differential (tracks at 88 % / 72 %, well above the breakaway knee instead of
40 % base with the inner track at 32 %), and the plant derivation rejects an
opposite-differential pair whose responses are not antisymmetric within a
provisional ratio, so a stall-knee outlier cannot become bad heading gains. The
loop-shaping formulas, conservative clamps and closed-loop verification bounds
accept the operating-speed gains. The verification drive now runs forward then
reverse as two queued legs at 80 % over 80 cm each (a real cruise before the
ramp-down and two Braked Rest stops), both under the candidate tuning override;
any failure of either leg fails verification, and the drive teardown waits for
the IMU stop acknowledgement so both legs take their normal fresh-start path.

The record layout and fields are unchanged but the record format version is
bumped from 1 to 2: a version 1 record was derived with the static-only method,
so it must not load silently. Version 1 records are rejected on decode (internal
flash record only, no wire change) and the robot falls back to the compiled
defaults with `Missing` until Drive Tuning is re-run.

---

**Amendment (2027-01-01, bias-tolerant heading plant identification and
Braked-Rest-matched post-motion stillness sampling after the fourth
reference-surface capture).** The fourth capture showed two defects in the
procedure above and leaves the record layout, fields, version (still 2) and
wire unchanged.

*Bias-tolerant heading plant.* The robot has a standing yaw bias, so its
signed heading-burst rates pair as `plant × differential + bias` and the
magnitude ratio of the `+8` / `-8` responses is naturally 1.4–2.1. The previous
magnitude-ratio antisymmetry rejection therefore failed every re-run on this
robot after the first lucky pass. The plant is now the signed-response slope
`|r+ − r−| / |d+ − d−|` using each command sign's median signed rate and
command, and the implied bias `(r+ + r−) / 2` is exposed and logged in the
calibration's heading-plant line. For a symmetric pair the slope equals the
mean of the magnitudes, so accepted-pair gains and the stored heading gains
are unchanged; a single-sign measurement still falls back to the median of
`|yaw rate| / |differential|` with zero implied bias. The magnitude-ratio
constant is removed; the procedure still requires every sample to respond in
the same direction relative to its command and rejects a pair whose median
responses do not straddle zero (the bias dominates or one burst did not
respond in the opposite direction), with the operator reason renamed to
`heading bursts not opposite`. The plausibility band stays on the derived
slope.

*Braked-Rest-matched stillness sampling.* The drive's Braked Rest check reads
body motion from the brake command and must see 150 ms of continuous still
samples within its 500 ms timeout, so thresholds derived from the quiescent
tail after the calibration's own rest confirmation were marginal (capture 03
failed at 0.664 dps; capture 04 confirmed at 0.844 dps and 0.0735 g). The
procedure now samples the same body-motion signal from each burst's brake
command for 500 ms at the drive's 50 ms poll cadence, and the pure derivation
(`derive_post_motion_still_tuning`) ignores the braking transient (the first
250 ms, matching the second half of the drive's timeout and above the
capture's 222.5 ms maximum derived stop time) and derives the threshold from
the settled portion's peak residual with 25 % headroom, covering the settle the
rest check sees rather than only the quiet tail. The static lower bound is
still covered per field through `StillTuning::covering`; no compiled default is
used as a floor and the robust formula and plausibility bands are kept. A
settled peak above the plausibility ceiling after headroom is rejected as a
motion-dominated window instead of being clamped into a threshold that would
accept a moving robot. The 80 cm forward-then-reverse verification drive is
unchanged.

**Amendment (2027-01-01, moderate-stop still-threshold windows, per-window
contamination handling and live trace yaw during a control stall after the
fifth reference-surface capture).** The fifth capture let three of six runs
save generation 6/7/8 and confirmed the bias-tolerant heading plant (gain
0.89–1.51 °/s/unit, logged bias −5.84…+2.48 °/s, `kp` 0.75–1.26), with the
boot-loaded record and both post-save Straight Drive legs passing (Forward
150.03 cm, Reverse 150.01 cm, final heading −0.02°). Two runs failed from
operator interference (a carpet stall during the verification drive and a
hand-push during a step burst), but the applied thresholds exposed a
measurement defect: generation 6/7/8 applied accel 0.155/0.087/0.093 g and gyro
3.188/2.245/**6.195** dps, and the hand-contaminated failed run applied
11.75 dps. The first two captures showed a landing settle needs more than
0.664 dps (failed) and is met by 0.844 dps (passed). The root cause of the
loose thresholds was that the post-motion window ran after every burst type,
including the heading bursts that roll at 80 % and show body rocking (~6 dps)
during their 250–500 ms settle, and the derivation took the per-field maximum
across all windows, so one noisy or hand-nudged window dominated the stored
record.

*Window selection and statistic.* Post-motion stillness windows are now sampled
from the moderate-effort brake bursts and step bursts only (the closest analogue
to a drive's landing stop); the heading bursts still confirm rest but no longer
contribute window samples. The accel and gyro thresholds cover the **median of
the per-window settled peaks** times the existing 25 % headroom instead of the
per-field maximum over all windows, and at least two windows with settled
samples are required (`MIN_POST_MOTION_SETTLE_WINDOWS`); the rest yaw delta
keeps the pooled robust formula. The quiet static capture remains the lower
bound and the combined value remains the per-field covering maximum; nothing
is floored at the compiled `tuning.rs` defaults, and every value stays
measurement-derived and plausibility-banded. The capture's accepted
moderate-stop peaks were at most about 2.6 dps and 0.124 g (its 3.188/2.245 dps
and 0.155/0.087 g applied thresholds are those peaks with headroom), so the
median across the brake and step windows is expected to land near the typical
window (roughly 1–3 dps gyro, 0.08–0.15 g accel), still comfortably above the
0.664 dps that failed and the 0.844 dps that passed in captures 03/04 and thus
covering the drive's landing settle with margin.

*Per-window contamination handling.* A settled window whose peak gyro rate
exceeds 8 dps or whose peak accelerometer residual exceeds 0.25 g is motion,
not rest, and is rejected instead of being averaged in or clamped into a
threshold that accepts a moving robot
(`POST_MOTION_WINDOW_MAX_SETTLED_GYRO_DPS = 8.0`,
`POST_MOTION_WINDOW_MAX_SETTLED_ACCEL_RESIDUAL_G = 0.25`). The bounds come from
the captures: the hand-contaminated window recorded an 11.75 dps applied
threshold (about a 9.4 dps settled peak), the measured step-burst motion-onset
band is 4–8 dps (0.004–0.008 deg/ms), and the accepted moderate-stop settle
peaks were at most ~2.6 dps / ~0.124 g. A contaminated window **fails the whole
run** with the operator-visible reason `rest window gyro too high` or
`rest window accel too high` (rather than being excluded with a minimum
count): a hand-nudged or moving burst also contaminates that same burst's
brake/stop/step measurements, and the record persists across future drives, so
re-running the procedure on a clean floor is safer than accepting a record
partly measured under interference. The existing out-of-range rejection of the
final derived values remains, and a run that loses all settled windows still
fails (`not enough rest windows` / `Rest samples missing`). The post-motion log
line now also reports the contributing `windows=` count.

*Live trace yaw during a control stall.* The distance model's control tick
returned `WaitUntil` on `EncoderRead::NoUpdate` without updating its recorded
yaw, so during the capture's carpet stall (no encoder side effects for 1.5 s)
the `distance trace:` yaw/heading fields froze while the drive waited. The
wait paths now record the newest yaw for telemetry and the decision trace
(`EncoderRead::NoUpdate` and the pre-deadline control wait). The other early
return paths already folded yaw (terminal encoder fault, straight handoff,
curve completion, travel landing) or take it from the shared correction. Only
the diagnostic yaw is recorded on the wait paths, not fed into the heading-rate
estimator or the curve yaw accumulator, so the next control tick's commands are
unchanged (a host test asserts the trace yaw follows observations during
`NoUpdate` waits).

The record layout, fields and format version (still 2) are unchanged, and the
80 cm forward-then-reverse verification legs are not enlarged.

---

**Amendment (2027-01-01, landing-like forward stop window as the primary
stillness-threshold input after the sixth reference-surface capture).** The
sixth capture showed the heading plant derivation was fine (gain
1.15/1.02/1.21 °/s/unit, bias −3.74/−2.16/−2.14 °/s, `kp` 0.98/1.11/0.93) but
all three runs failed the 80 cm verification drive: two stuck in the **Travel
Landing Braked Rest** wait (`TravelTimeout`/`StallTimeout`) with applied
stillness thresholds of `0.056 g / 0.765 dps` and `0.066 g / 0.833 dps` (below
the capture-04 working record of `0.0735 g / 0.844 dps`), and one faulted
`EncoderAnomaly` at the low-duty approach (the approach-floor stall is an
ADR-0074 amendment, not this record). The cause of the low thresholds was the
window selection: the post-motion windows sampled after the in-place brake and
step bursts settle within the 250 ms guard and are as quiet as static rest
(~0.6 dps), so they add nothing, while the 80 % heading bursts stay excluded;
neither matches the **Travel Landing** stop, which is a forward brake from the
approach end speed near the loaded calibration floor.

*Landing-like stop burst.* The calibration now adds one bounded landing-like
forward stop burst after the heading plant bursts and before the final
stillness derivation: the tracks roll straight together (`TRIMMED`) at the
**Travel Landing's approach end speed** (the loaded Motor Calibration Curve
floor raised by ADR-0074's stall-safe margin) for 0.5 s (a few centimetres),
checking the Stop latch, Floor-Drop Gate and rail freshness every tick, then
brake and sample the existing post-motion window (250–500 ms after the brake,
same `PostRestSampler` signal and 50 ms cadence; always brakes on exit). Its
window is the **primary** input for the stillness thresholds
(`derive_landing_stop_still_tuning`), accepted with a single settled window
because the procedure measures one landing-like burst; the moderate brake and
step windows stay as supplementary input and the quiet static capture remains
the lower bound through the per-field covering maximum (`StillTuning::covering`).
The same settled-portion rule, 25 % peak headroom, per-window
motion-contamination ceiling (gyro > 8 dps or accel > 0.25 g fails the run),
plausibility bands and measurement-only derivation apply to the landing window;
nothing is floored at the compiled `tuning.rs` defaults. The expected thresholds
from the capture-06 numbers are documented with the amendment: the landing
window needs a settled peak above 0.059 g / 0.675 dps for the 25 % headroom to
clear capture-04's working record (0.0735 g / 0.844 dps), and a rolling forward
stop from the floor speed is expected to settle above the in-place brake/step
windows (capture-06 median settled peaks 0.045 g / 0.612 dps) with margin. The
logs add `Drive tuning landing: speed=…% duration=…ms` and
`Drive tuning rest landing: acc=… gyro=… rest_delta=… windows=`, while
`Drive tuning rest post-motion:` reports the covering combined post-motion
values and total settled window count. The 80 cm forward-then-reverse
verification drive at 80 % is unchanged as the acceptance gate, and the record
layout, fields and format version (still 2) are unchanged because the stored
values, their meaning and their provenance (static lower bound covered by
measured post-motion Braked Rest windows) are the same; only the calibration's
window selection changed.

**References**

- [ADR-0074](0074-straight-and-arc-share-a-travel-landing.md) — the Travel
  Landing's local stop learning and the original no-new-calibration consequence
  this decision amends for robot-intrinsic tuning.
- [ADR-0066](0066-directional-calibration-separates-motor-and-track.md) — the
  Directional Distance Scale and Direction Speed Trim that remain the
  floor-dependent Distance Calibration.
- [ADR-0065](0065-attitude-zero-stays-separate-from-dmp-compass-calibration.md) —
  the panel-only calibration precedent.
