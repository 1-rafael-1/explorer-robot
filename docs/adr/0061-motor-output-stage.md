# The Motor Output Stage owns the guard, the stop latch and the shaped output

The **Motor Inrush Guard** is a pure shaping law, but the motor driver task held its stop latch, its nominal tick and two read accessors: the “reset, latch and stop” invariant was repeated in three command arms, a tick could lag the wall clock, and a caller could read a duty and a brake separately. The decision is a pure `motor-output-stage` crate that owns the guard, a **Latched Stop** and the caller-supplied elapsed advance, and returns one **Shaped Track Output** per track (`Duty` or `Brake`). It also exposes an explicit guard-bypassing **Correction Step** operation that applies requested logical duties immediately without a **Start Ramp** (ADR-0067); ordinary `set_targets` stays guard-shaped. The motor driver task stays the adapter for the command channel, curve and voltage compensation, motion state, standby and pins; the pure electrical-output mapping in the stage boundary applies the left inversion from the adapter-supplied polarity and resolves each shaped output to a TB6612FNG direction state and PWM duty, so the driver task remains a thin hardware writer.

**Status:** accepted.

**Considered Options**

- Shape only the guard output and leave the latch and tick in the task. Rejected: the three reset/latch/write sequences and the nominal-tick lag remain.
- Put the stage in the motor driver task. Rejected: no host-test seam, and the task stops being a thin adapter.
- Extend `motor-inrush-guard` with the stage. Rejected: the guard crate stays the shaping law; the stop/latch policy gets its own crate and interface.
- A stage that also owns PWM and pins. Rejected: it becomes a hardware adapter and loses the host test.
- Keep the guard’s applied and braking accessors. Rejected: two homes for one decision; a caller can log a duty while the track brakes.
- Let the stage read a clock or own the hardware polarity. Rejected: the stage would no longer be pure; the task measures elapsed and passes its polarity constant into the pure electrical-output mapping.

**Consequences**

- A new `motor-output-stage` crate depends on `motor-inrush-guard`; the driver depends on the stage.
- `set_targets`, `correction_step`, `stop` and `advance` return the shaped pair; `advance` is a no-op while latched, so a tick cannot undo a stop. `correction_step` clears the latch like `set_targets` but applies its requested duties immediately.
- The task measures actual elapsed and the stage clamps a delayed step to 50 ms; the nominal 5 ms lag is gone.
- The guard’s interface is `set_targets`, `set_target`, `set_targets_unshaped`, `advance`, `outputs`, `reset` and `target_per_mille`; the applied and braking accessors go.
- The output adapter maps each shaped output through the pure `electrical_output` mapping using the adapter's hardware polarity, and the command log reads the same mapping's signed duty; the task only writes the direction state and PWM duty in the safe order. A **Short Brake** maps to full 1000 per-mille PWM duty, which is the H-bridge enable and is never voltage-compensated.
- The ordinary shaping law and ADR-0060 are unchanged; ADR-0067 adds the explicit Correction Step bypass. This is a structural change with no intended change to the ordinary shaping law: normal 5 ms ticks behave as before, while a command burst now advances the ramp by the real elapsed time rather than the nominal interval (the intended fix).
