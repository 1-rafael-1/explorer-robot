# Rotate Exact lands short and closes with Correction Steps

The Turns Test showed the main phase handing over on a moving sample inside tolerance and then coming to rest 2.8–5.7° away, while the earlier Correction Steps ran at a fixed 50–60 % duty until the target was crossed, so each step overshot by its stopping distance and the loop oscillated without converging. The decision is that **Rotate Exact** uses two layers: an **Undershoot Handoff**, in which the main phase never reverses at speed and brakes so **Predicted Rest** plus a margin leaves it short on any surface, and **Fine Correction**, in which one unified **Correction Step** controller closes the remaining gap from **Braked Rest**. **Predicted Rest** comes from a filtered yaw-rate estimate and the observed stop behaviour; convergence is accepted only at Braked Rest.

**Status:** accepted.

**Considered Options**

- Pre-calibrate a stopping point per floor. Rejected: a margin tuned on hardwood undershoots on carpet or overruns on a slicker surface.
- Aim the main phase directly at the target with a predictive stop. Rejected: a moving handoff plus a surface-dependent coast cannot guarantee the tolerance.
- Keep the fixed Correction Step ladder and terminate on target crossing. Rejected: crossing-based termination guarantees overshoot by the stopping distance; the loop is an undamped bang-bang.
- Predictive-stop medium Correction Steps followed by motion-onset micro-steps. Rejected: unnecessary once the handoff already lands short; one step controller is simpler.
- Motion-onset steps with no predicted-rest term. Rejected: they cannot size a step for a multi-degree gap; motion onset remains the minimum trigger inside the chosen controller.
- Lower the Correction Step duty or crawl at low speed. Rejected as a fixed policy: the ramp-down left yaw rate nearly unchanged, and below the **Calibration Floor** the drivetrain is stiction-limited; only a bounded adaptive reduction after a measured skidding **Step Response** is allowed.
- Add a per-turn bias table or external correction. Rejected for now: the cumulative four-turn check is an acceptance signal, not a per-floor control input.

**Consequences**

- The moving-sample main-phase completion and main-phase reversal at speed are retired; the correction phase is one step controller rather than a torque ladder.
- **Correction Steps** depend on the guard bypass in ADR-0067 and on a filtered yaw-rate estimate in Drive Core; each step's **Step Response** adapts the next step's heading target toward the approaching side and its start effort within a bounded breakaway band, a stalled step retries within a bounded effort ladder from the adapted effort, and new logging remains under `telemetry_logs`.
- The stationary main phase may raise its ramp-down floor after a stall window (**Main-phase Stall Boost**), clearing once progress resumes so the normal ramp-down remains for a non-stalled approach.
- Per-turn tolerance stays ±0.5°; the four-turn block versus initial-heading limit of ≤1° remains an acceptance/verification target that exposes systematic bias, alongside the external resting-heading measurement.
- Steady-state rate-versus-duty and short-step breakaway measurements run in a feature-gated bench harness before the step profile is tuned; no per-floor lookup table is added.
