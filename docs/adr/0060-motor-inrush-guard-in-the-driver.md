# The motor driver shapes every upward duty change

A 2026-11-26 current capture showed a 100 % cold start drawing 1.77 A against a 0.38 A steady
current — a 4.7× inrush that a loaded, track-laden robot would hold longer. The decision is to
put a **Motor Inrush Guard** in the motor driver task: a pure, `no_std` state machine that limits
every upward change of applied duty to 4 per-mille/ms, applies downward changes immediately, and
sequences a direction change through an immediate brake, a 120 ms hold and an upward ramp. The
guard is open loop and lives in the driver so the Drive Queue, Drive Core and every other caller
stay unaware of it. The pure model is a new `motor-inrush-guard` crate.

**Status:** accepted; amended by ADR-0067 (Correction Steps bypass the guard).

**Considered Options**

- Shape only starts and reversals. Rejected: a 30 → 100 % step is modelled at ~1.47 A, ~83 % of a
  cold start, because the back-EMF at 30 % is low.
- Shape in `drive-core` or in the sweep. Rejected: `drive-core` only sees intents, and the sweep
  covers only the bench; neither covers remote, differential or test-mode motion.
- A hardware current limit. Rejected for now: there is no shunt, and the TB6612FNG cannot
  regulate current; it would be a board change.
- Accept the spikes. Rejected: the owner wants the pack protection chip kept away from the
  transient and the start made smoother.
- A blocking ramp inside the driver. Rejected: it would stop draining the depth-16 command
  channel, delay `BrakeAll`, and stall the drive task's interrupt handling.
- A down-ramp before a reversal. Rejected: brake-mode current circulates through the motor and
  the H-bridge, not the pack, and the motor-lead TVS handles the inductive kick; the down-ramp
  only added latency.
- Coalescing pending motor commands. Rejected: unnecessary once the loop never blocks.

**Consequences**

- Every motor start and large speed increase gains up to ~190 ms of rise time, and a full
  reversal gains a 120 ms brake hold. The robot starts moving within ~37 ms at the 20 % floor, so
  encoder timeouts are unaffected.
- The Motor Calibration and Basic Motor Test measurement is unchanged: a ramp finishes inside the
  500 ms settle discard, and the 2 s window still starts settled.
- Heading-correction pulses lose ~8 % of their motion integral (a 35 % pulse ramps in ~65 ms of
  its 400 ms); the correction tests must be re-run, and the pulse speed or timeout retuned only
  if the iteration count degrades.
- The warm-up gains a permanent 30 → 100 % step probe in both directions, so the bench capture
  and the Basic Motor Test exercise the same-sign case. The warm-up is ≈56 s.
- There is still no current sensing: the guard bounds the trajectory, not the current under a
  true stall. A stalled motor still reaches `V/R`.
- The driver gains a 5 ms tick and a pure, unit-tested state machine; the safety paths
  (`BrakeAll`, `CoastAll`, floor drop, Stop) reset the guard and are never shaped.

The interface, the acceptance bar and the tests are defined by the
`motor-inrush-guard` crate and its host tests.
