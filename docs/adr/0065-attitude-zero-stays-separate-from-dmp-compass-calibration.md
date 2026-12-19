# Attitude zero stays separate from DMP compass calibration

Attitude Zero Calibration and the existing **DMP Compass Calibration** both ask the operator to rest the robot still on a flat surface, so a shared capture mechanism is tempting. They solve different problems, however: Attitude Zero records the residual mounting/assembly tilt as a proper rotation that corrects roll and pitch for every orientation consumer, while the DMP Compass Calibration is the nine-axis magnetometer ceremony that saves the DMP's nine bias words. The magnetometer/nine-axis branch is itself provisional and expected to change, so merging their capture paths now would couple a settled gravity-only calibration to moving work.

**Status:** accepted.

**Considered Options**

- **Integrate Attitude Zero into the DMP Compass Calibration ceremony.** Rejected. It would make a gravity-only flatness calibration depend on a nine-axis magnetometer ceremony, and an unknown or failing magnetometer would block levelling the robot.
- **Deduplicate the shared flat-still capture immediately.** Rejected for now. The two calibrations still differ in their inputs (Uncorrected Orientation versus nine-axis motion samples), their outputs (a stored rotation versus DMP bias words), and their lifecycle; the magnetometer/nine-axis work is expected to revisit the calibration shape first.
- **Keep Attitude Zero in its own crate, flash record, status field and panel page.** Chosen. The separation matches the distinct stored values and lets Attitude Zero ship independently while the nine-axis branch stays untouched.

**Decision**

- **Attitude Zero** remains a separate calibration from the **DMP Compass Calibration** and from the nine-axis calibration branch. It has its own `attitude-cal` model crate, its own versioned/checksummed flash record under `StorageKey::AttitudeZero`, its own **Calibration State** status and applied rotation, its own System Info `Calibration → Attitude` page, and its own `Attitude` Procedure under `Calibrate`.
- Attitude Zero corrects roll and pitch only through a proper rotation applied at the IMU orientation seam; it does not write DMP bias words, DMP memory, the DMP Bias Snapshot or the hard-coded PCB axis conversion.
- The existing DMP Compass Calibration surface and nine-axis calibration branch are marked as provisional/expected to change in code comments. Their calibration integration and deduplication of the shared flat-still capture are deferred until the magnetometer/nine-axis work is revisited.
- The boot load of Attitude Zero is internal and panel-only: it is not exposed as a wire calibration kind, and the **Link Protocol** and **Remote** vocabulary are unchanged.
- The exact still-window constants and the 10° total-tilt limit live in `attitude-cal`; tuning them is a bench finding, not a schema change.

**Consequences**

- The two calibrations can evolve separately: the nine-axis branch can be reworked without changing the Attitude Zero record or its stored semantics.
- A future magnetometer/nine-axis revision may share the flat-still capture machinery behind the two model seams; that is deliberately deferred rather than implemented here.
- The operator sees two distinct calibration entries (`DMP Mag` and `Attitude`) and two distinct System Info calibration pages (`DMP` and `Attitude`).
- A Missing Attitude Zero is the identity correction and never gates boot, the main menu, test-mode gates or motion.

**References**

- [ADR-0045](0045-dmp-compass-calibration-replaces-host-mag-calibration.md) — the DMP Compass Calibration and DMP Bias Snapshot split that this decision keeps separate.
