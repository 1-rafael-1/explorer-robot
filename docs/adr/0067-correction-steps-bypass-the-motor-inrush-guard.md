# Correction steps bypass the Motor Inrush Guard

The **Motor Inrush Guard** shapes every upward duty change into a **Start Ramp** at the **Duty Slew Limit** (ADR-0060), and every **Correction Step** begins after a stop that resets the guard, so each one spends most of its short duration climbing to the breakaway duty before the robot moves. The guard was introduced to smooth voltage sag, capacitor wear and heating, not to enforce a pack limit: measured inrush peaks have stayed at or below about 2 A against the 3–4 A BMS cutoff. The decision is therefore that a **Correction Step** may bypass the guard through an explicit, dedicated action from **Fine Correction**, while every ordinary start, speed increase and **Reversal Sequence** keeps the guard; the step starts at a reliable breakaway duty. A bounded adaptive reduction of the start effort after a measured skidding **Step Response** is allowed; the stall-retry ladder raises effort from the adapted effort so a floor that needs more power recovers it. The path is a dedicated **Correction Step** action in **Drive Core**, a dedicated `CorrectionStep` motor command, and an unshaped `correction_step` operation on the **Motor Output Stage**; ordinary `SetTracks`, `SetTracksMotorOnly` and `SetTracksRaw` remain guard-shaped and cannot reach it.

**Status:** accepted.

**Considered Options**

- Raise the global **Duty Slew Limit** (or shorten the **Reversal Sequence** hold). Rejected: it changes every start and reversal to shorten one correction-only path.
- Keep the guard and compensate for the **Start Ramp** in the controller. Rejected: the ramp time and breakaway variation are the dominant uncertainty in a sub-degree step.
- Remove the **Motor Inrush Guard** entirely. Rejected: it still serves its original purpose for ordinary starts.
- Lower the step duty instead. Rejected as a fixed policy: below the **Calibration Floor** the drivetrain is stiction-limited and does not move reliably; the first step keeps a reliable breakaway duty and relies on timing for resolution, with only a bounded adaptive reduction after a measured skidding **Step Response** and the stall-retry ladder raising it again.

**Consequences**

- The guard-bypassing path is a dedicated Drive Core **Correction Step** action, a dedicated `MotorCommand::CorrectionStep`, and an unshaped `MotorOutputStage::correction_step` operation; ordinary `SetTracks*` paths stay shaped and cannot reach it by accident.
- The guard's existing 4 per-mille per millisecond and 120 ms host-test expectations stand; new tests cover the bypass path and confirm ordinary starts still ramp.
- Correction-step peak current is rechecked on the worst-case surface (carpet) before the step duty and retry ladder are fixed.
- ADR-0060's blanket "every upward change" statement is amended by this decision; safety stops remain unshaped as before.
