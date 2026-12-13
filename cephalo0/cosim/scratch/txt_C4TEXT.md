### 5.1  Notes to the C4 table (section 4.4)

What ran, what did not, and what the verdicts mean.  The task asked for these C4 cases: servo stall mid-deploy, no latch, ring BER 1e-4 and 1e-3, ring cut, one ESC CAN bus dropping, FAULT_N asserted, battery at 27 V, BMS UV trip in flight, NTC over-temperature, IMU fault, link loss, watchdog.

**Ran in flight (from the hover checkpoint, 12 cases plus the control):** ring BER 1e-4 and 1e-3, ring A cut, both rings cut for 100 ms, CAN A drop, FAULT_N low, battery at 27 V, BMS UV, FET NTC at 125 C and 135 C, IMU fault, watchdog, and the control case `none`.

**Ran in the deploy phase (from the armed checkpoint, `scen/c4_deploy_fault.py`, 6 cases):** five pass, one fails.

| case | injection | result | verdict |
|---|---|---|---|
| sel_dead | selector servo of arm 0 has no torque | sequencer failure DEAD at 0.3 s, HOLD_FAULT | pass |
| no_latch | lock bolt L2 of arm 0 stuck (plant fault `bolt_stuck`) | sequencer failure LOCK at 0.9 s, HOLD_FAULT | pass |
| crank_dead | crank servo of arm 2 has no torque | DEAD at 4.3 s (sequence step 5), HOLD_FAULT | pass |
| winch_dead | winch servo of arm 1 has no torque | DEAD at 16.0 s (step 13: the step runs until its own time-out), HOLD_FAULT | pass |
| ring_cut_deploy | ring A open from CMD_PROP + 3 s | LINK failure at 3.1 s, HOLD_FAULT | pass |
| servo_silent | servo id 1 on rotor A bus 0 stops answering at CMD_PROP + 3 s | HOLD_FAULT 0.27 s later, but the sequencer failure reads NONE | FAIL, criterion 2 (the stop reason is not in the sequencer log; the fault path that caused the stop was not traced) |

Rotors never turned, no board reset, no pack trip in any of them.  Limits of these six: (a) "dead" is the plant servo with no torque, it is not a jam.  The current and temperature part of criterion 3 is vacuous for it (0.02 A, 25 C).  A servo that is blocked and draws its stall current (the "servo stall" of the task list) was **not** run; the harness has no jam hook for the servos.  (b) The no-latch case is detected through the lock-sense bits, whose definition the harness had to invent (D3); the pass is only as good as that definition.

**Not run (gaps):**

1. **A blocked servo mid-deploy** (stall current, stall protection, temperature), and `ring_ber1e-3_deploy` (written, not sent).  Treat the servo stall protection as untested.
2. **Link loss (radio).**  There is no radio model.  Operator commands are events.  The firmware's `RADIO_LOSS` path was never exercised.
3. **`range_dead`** (ToF answers a bad status).  The hook `w.tof_fail` is in `cs/world.py`, but the running hover server was started before the hook existed and its forked children use the old class.  It needs a new `cp_server.py hover p2` (3.5 min) and is not in the table.
4. Only one injection time (the hover checkpoint, or CMD_PROP + 0 or 3 s) and one seed per case.  No sweeps.

**How to read the verdicts.**  Nine of the thirteen in-flight rows say FAIL (four pass: CAN A drop, FAULT_N, FET NTC at 135 C, watchdog).  Two causes are mixed in them, and the table does not separate them by itself.

- Cases with outcome criterion "hold hover" (control, ring BER 1e-4, 1e-3): the machine does not hold the hover, with no fault injected.  The control case `none` gives the same tilt (24.1 deg) and height error (0.39 m) as both BER cases.  This is D6 / D7, not a ring effect.  The BER numbers are under "Details" below.
- Cases with outcome criterion "land softly" (ring A cut, ring cut 100 ms, battery 27 V, IMU fail): the fault is detected and the FSM does what the fault matrix says (PROP_LAND within 0.1 s, in the IMU case within 11 ms).  The landing then tumbles (tilt 80 to 180 deg), so criterion 3 fails.  The tumble comes from the same unstable hover (D6, D7), not from the fault.  Whether the landing law itself works cannot be said from these runs.

**Details that matter.**

- Ring BER 1e-4: both rings together flipped or dropped 23 + 27 and 10 + 4 bytes, and 2 and 3 of about 2300 transactions failed, `RING_LINK` never set.  BER 1e-3: 170 of 2501 (6.8 percent) and 192 of 2322 (8.3 percent) transactions failed, still no `RING_LINK`.  The trajectory is the same as in the control, because in flight the flight loop's data comes over CAN and the sensor link, and the ring only carries servo traffic and status.  In ball mode and deploy the ring matters more (C1, C5 part B).
- Ring A cut: `RING_LINK` at 100.6 ms, PROP_LAND at 101 ms, SPINDOWN at 3.9 s.  The threshold is the firmware's link-down time of about 100 ms, so a 100 ms cut is exactly on the edge: the cut of 100 ms also set `RING_LINK` (criterion 1 and 2 of that case were written to expect no fault: FAIL as written, kept).
- CAN bus A open: ESC command timeout, outputs off at 18.6 ms, `ESC_LINK` 20.6 ms, KILLED at 21 ms, pack open at 40.6 ms.  With both rotors on one bus each, losing one bus kills both (policy D4 of the firmware document).  At 0.9 m this is a free fall of about 0.43 s [calc, g t^2/2 = 0.9 m].  Decision for the owner of the fault policy (see the decisions list).
- FAULT_N low: ESC outputs off 0.6 ms after, `KILL_LINE` 10.6 ms, KILLED 11 ms, pack open 20.6 ms (the DFETOFF of 20 ms [assumed]).
- Watchdog: the flight board hangs, the IWDG (100 ms) resets it after 109 ms, FAULT_N goes low and the ESC outputs go off 5.6 ms after the hang (the external watchdog toggle stops), the flight board is back in BOOT at 109 ms and KILLED at 117 ms.  This one passes all four criteria.
- BMS under-voltage: the pack did not open.  The flight firmware raised `BATT_WARN` at 40 ms and went into PROP_LAND at once, `BATT_CRIT` at 120 ms, SPINDOWN at 1.54 s, and probably the load fell before the 0.1 s trip delay of the BMS ended (not isolated).  The criterion (pack opens) fails as written.  The machine then flipped (tilt 180 deg).  The BMS trip itself is therefore not exercised in flight by this case.
- FET NTC at 125 C: no ESC fault (the limit is 130 C [repo]) and the case's expectation (KILLED) was written wrong; the verdict stays FAIL.  The run is not clean, though: LOCK_MISMATCH at 2.55 s and PROP_LAND after a loss of the hover.  The derate starts at 100 C [repo], so the 125 C reading may have reduced the motor current and thrust.  This was not isolated, only noted.  A 135 C case was added as a separate labelled line after this result and it passes: `ESC_FAULT` at 20.6 ms, KILLED at 21 ms, the ESC outputs off at 14.6 ms, pack open at 40.6 ms.

**Criteria and cases changed or added after a result was seen (each is a separate line, no criterion was changed to pass):**

| what | when | why |
|---|---|---|
| C1-11 added (sensor board flags 15, flow and ToF packets counted) | after C3 showed no range or flow | harness defect: the sensor board never found its sensors |
| C1-8b added as an information line (max gap <= 2.1 ms) | after C1 | C1-8 (gap under 1.2 ms) is ill-posed because the task period is 2 ms; C1-8 stays FAIL |
| C4 control case `none` added | after the first C4 results | to separate what comes from the injection from what comes from the hover |
| C4 `ntc_fet_135` added | after `ntc_fet_125` | the 125 C case was written wrong (limit 130 C); the 125 C verdict stays FAIL |
| harness lock-sense definition and leg end angles set from the measured plant stops | during C2 | D2 and D3; labelled in `S.changed` of C2 and C3 |
| X1 power-up pre-roll of 0.2 s and a convention scan of the angle offset and sign | after the first X1 replay | the replay started with the BMS switch open; labelled in `S.changed` of X1; X1-1 is still FAIL |
