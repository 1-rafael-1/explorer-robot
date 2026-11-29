# Bench current testing

Reusable lab-tool setup for bench electrical measurements. The workspace file is
**tooling**, not a result: raw captures live under `captures/`, which is
gitignored.

## `CurrentTesting.dwf3work`

An Analog Discovery / WaveForms workspace for current testing. It is deliberately
not motor-specific: it works for any load on the current-sense path, and the
motor-inrush investigation is one use among others. The same run also records the
supply rail, so the workspace is useful for slow rail/ADC voltage steps as well
as fast current transients.

Open it with Digilent WaveForms. Before trusting absolute amperes, check the
current channel's probe or shunt scaling in WaveForms against the probe actually
connected; the scaling is what turns the channel volts into amps. The 2026-11-26
Motor Inrush Guard capture used:

- **C2** — motor current;
- **C1** — supply rail (`+8V` / `VM`);
- about **606.8 Hz** sample rate over **26.4 s**.

Those channel choices are a record of that run, not fixed semantics of the
workspace.

## Using it as a template

Keep `CurrentTesting.dwf3work` clean:

1. Open the tracked workspace.
2. Use **Save As** for the run (or disable acquisition-data saving), so the last
   capture does not get written back into the tracked file.
3. Export the run's CSV and screenshot into `captures/` — for example
   `captures/2026-11-28-motor-inrush/`.
4. If a run finds a better trigger, range, probe scaling or channel layout, save
   that improvement back into `CurrentTesting.dwf3work` and commit it; a setup
   change is worth versioning, a capture is not.

`captures/` is ignored by `.gitignore`, so exports never appear in `git status`.
If a figure should be permanent documentation, commit it deliberately outside
`captures/` (for example next to this README) with the date and setup noted.

## Related

- The motor application and its acceptance bar: ADR-0060 and the local feature
  notes under `.scratch/motor-current-spikes/`.
- The motor HIL recipe and log parsing: [`docs/agents/motor-bench.md`](../../docs/agents/motor-bench.md).
