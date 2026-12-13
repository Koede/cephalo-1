# Cephalo-0 power electronics (stage 2)

Written by `make_note.py` from the result files.  Re-run the scripts in `README.md`, then `python3 make_note.py`, and every number below follows.

Tags: **[CAD]** from the CAD or the body spec, **[calc]** computed here (`sizing.py`, `power_budget.py`), **[repo]** read from a file of the repo, **[sim]** result of a circuit simulation in this folder,
**[assumed]** my choice, not checked, **[recall]** from memory, a class of part, **not read from a datasheet**.  No datasheet was read in this session.  No part number below is a fact.

## 1. Outcome

1. The power electronics are designed as four real circuits (BMS, ESC, power board, rotor board).  Each has a KiCad 7 schematic, an ERC with 0 errors, a KiCad-versus-SPICE connectivity check that matches,
   a BOM and a PNG.  The ESC also has a pcbnew board with an own geometric DRC (0 violations).
2. The ESC does not fit its reserved box.  Reserved 40 x 34 mm; the parts need about 51.0 x 43.4 mm (fill 1.36 of the usable area at 40 x 34).  This is the biggest design problem.
3. The rotor board is 111 parts and needs 5.6 mm of height; 4 mm is reserved.  It fits in area (0.70) but not in height.
4. Hover at SOC 50 percent: pack current 42.3 A, bus power at the ESC inputs 628 + 561 W [sim, energy integrals inside the circuit run],
   shaft power 1026 W.  The sizing calculation gives 42.8 A [calc], a difference of -1.0 percent.  Both rotors hold the hover speed to better than 0.001 percent.
5. Hover time from the battery model is **3.10 min** (pack resistance 40 mohm [assumed]).  Body engineer: 2.99 min.  Flight study: 2.33 (60 Wh) and 2.94 min (80 Wh).
   The pack resistance decides this number: 3.35 min at 25 mohm, 2.52 min at 60 mohm, 1.49 min at 88 mohm.  Nobody has measured the pack.
6. The rotor board survives one stalled servo and a 1 ms ring dropout.  It does **not** survive all six servos stalled (3.3 V rail lost for 0.85 ms), a 10 ms dropout without load shedding,
   or a short on its 12 V rail.  The MCU supply is made from the 12 V servo rail.  This is the second biggest problem.
7. A BMS under-voltage cut-off at hover speed (S9) kills the ESC logic in 3.2 ms and it does not come back.  The rotors coast without control.  A flight policy must stop this.
8. A charge over-current trip of the BMS (S4, case b) lets the bus rise to 43.3 V.  The 50 V bank capacitors have 13 percent margin.  The coast command must follow within about 0.1 ms [assumed].
9. Found and fixed during this work: an extra bus-voltage factor in the switching-loss term of my averaged inverter model made every ESC dissipate about 38 W instead of 8 W.  The loss audit (`sims/s2_loss_audit.py`) found it.
   All inverter sims were re-run after the fix.  A unit test now guards it.

## 2. Decisions that are built in (and the ones for Forest)

Built in (details in `sizing.json`, from `sizing.py`):

| item | decision | basis |
|---|---|---|
| pack | 8S, 2.7 Ah, 29.6 V nominal, 26.4 V flight cut-off, 33.6 V full | [repo body_spec.json]; resistance 40 mohm total [assumed] |
| BMS | monitor-IC class (OV, UV, OC, SC); discharge switch of 4 parallel 80 V MOSFETs (1.89 mohm hot, 3.4 W at hover) and a charge switch of 4 (back to back), one precharge MOSFET, 0.5 mohm shunt (two 1 mohm in parallel), 100 A fuse | [calc]; trip levels: OCD 110 A, SCD 300 A (pack short circuit current 766 A [calc]) |
| precharge | 22 ohm, two resistors, tau 22.7 ms, peak 1.53 A, 0.58 J | [calc]; without it the closing current is limited only by the pack |
| ESC | FOC, three half-bridges of 80 V MOSFETs (12 in total, two in parallel per switch), 20 kHz, 1 mohm shunt per phase (two 2 mohm in parallel) with a x20 amplifier (full scale 82.5 A), 50 A peak phase current, 4 x 100 uF + 8 x 22 uF bank (497 uF effective [assumed derating]) | [calc]; ripple current need 14.6 A rms against 32 A rating |
| ESC loss | 7.6 W per ESC at hover (conduction 5.0, switching 1.1, logic 1.6) | [calc]; the circuit run gives 8.2 W [sim] |
| fixed rails | 12 V (5 A buck: two STS3215 steering servos, park solenoid pulse), 5 V (3 A: compute, camera, sensors, lock servo B), 3.3 V | [calc]; loads [repo actuators.json, sizing.json] |
| rotor boards | one per rotor, powered from 3 V+ rings and 3 GND rings; hot-swap 10 A, 12 V buck (6.5 A class), 6 V buck, 3.3 V LDO, 4 servo eFuses (5 A, 5 A, 1.5 A, 1.5 A), RS-485 to the avionics, two TTL servo buses, 242 uF input bank | [calc]; ring rating 2 A per ring [assumed, stage 1 README] |
| harness | pack to junction 8 AWG; junction to ESC 10 AWG; phase leads 10 AWG (12 AWG gives 63 K adiabatic rise in 3 min, 10 AWG 25 K); bore fill 0.37 against a 0.40 limit | [calc]; silicone insulation 0.5 mm [assumed] |
| slip rings | 15 mohm per ring [assumed]; one stalled servo gives 0.73 A per ring at three rings; all six stalled would give 2.44 A per ring [calc] against 2 A | serialisation rule needed: only one big servo may draw above 1 A at a time |

Open decisions for Forest are in the result of this task (`decisions_for_forest`) and listed in section 9.  The recommended option is built in for each.

## 3. Boards

One folder per board in `boards/`.  Each has `circuit.py` (the circuit), `<board>.kicad_sch`, `<board>.png` (look at this), `erc_report.txt`, `consistency_report.txt`,
`bom.csv`, `<board>_board_only.cir` (SPICE) and `build.py`.

| board | parts | ERC errors | KiCad = SPICE | area needed / usable (mm2) | fits area | height needed / reserved (mm) |
|---|---|---|---|---|---|---|
| BMS | 59 | 0 | yes | 1493 / 3274 | True | 4.3 / 8.0 |
| ESC | 130 | 0 | yes | 3258 / 2394 | **False** | 11.6 / 12.0 |
| power | 62 | 0 | yes | 1666 / 4400 | True | 7.4 / 8.0 |
| rotor | 111 | 0 | yes | 2411 / 3428 | True | **5.6** / 4.0 |

How the fit is computed (`boards/fitcheck.py`, a necessary condition and not a layout): the bounding box of every KiCad footprint (pcbnew) plus a 0.25 mm keep-out on each side is summed and compared with the usable area
(both sides populated, 12 percent lost to holes, connectors and the edge).  The tallest part plus a 1.6 mm board is compared with the reserved height.  Part heights are a table of typical values [recall, not from datasheets];
one inductor footprint is not in the KiCad library and is counted as 8 x 8 mm [assumed].  The BMS has no box in the body spec; its row is the need (62 x 30 x 8 mm), not a fit.

**ESC pcbnew board** (`boards/esc/esc.kicad_pcb`, made by `make_pcb.py`): footprints placed by a script, outline 51.0 x 43.4 mm (the smallest that holds the parts, not the reserved 40 x 34),
0 violations.  **What this DRC means:** it is my own geometric check (edge margin 0.3 mm, courtyard keep-out 0.25 mm, minimum gap between pads of different nets 0.2 mm;
smallest gap found 1.04 mm).  KiCad's own DRC engine was **not** run (`kicad_drc_engine_run` is false).  There are no tracks and no copper pours.
So it shows that the parts can be placed without overlap in that outline.  It does not show that the board can be routed, that the current paths are wide enough, or that it passes a manufacturer's rules.

Cosmetic problem: in the schematic PNGs of the rotor board (J1, J5) and the power board (J6) some GND pin labels overlap.  Connectivity is right (the consistency report matches); I did not fix the drawing.

## 4. Circuit simulations

How they run: the ESC electrical model is run in ngspice (libngspice bridge, `cosim/ngspice_bridge.py`) and the FOC firmware is Python code that follows what the MCU would do
(sample the phase currents and the encoder, run the current loop, write the duty cycles).  The entry point is `sims/plant.py`: `PowerTrain.advance(dt, inputs)` for the circuit
and `System.step(commands)` for circuit + firmware + rotor mechanics.  The motor is a circuit model (`BLDC_EXT`) whose speed and angle come from the mechanical side (rotor inertia and propeller torque),
so no part is turned by a script.  The rotor board runs in batch ngspice (`sims/rotor_deck.py`) with the servo loads as circuit loads.

### S1 power-up and precharge (6 of 6 criteria met)

Question: does the precharge limit the inrush into the bus bank, and do the ESC rails start cleanly?

| result | criterion |
|---|---|
| PASS | precharge peak current <= 2 A |
| PASS | main switch closed within 150 ms |
| PASS | peak current after close <= 15 A |
| PASS | ESC 12 V rail <= 13.5 V |
| PASS | ESC 3.3 V rail <= 3.6 V |
| PASS | energy per precharge resistor <= 0.3 J |

Result [sim]: main switch closes at 82.5 ms, precharge peak 1.41 A, peak after close 4.42 A, ESC 12 V rail peak 12.58 V, 3.3 V rail peak 3.39 V.

![S1](sims/out/s1_powerup.png)

### S2 hover steady state (5 of 5 criteria met)

Question: do both rotors hold hover speed and torque with the closed loop, what is the bus power and what modulation headroom is left?

| result | criterion |
|---|---|
| PASS | rotor speeds within 0.5 % of hover |
| PASS | torque within 3 % of the hover torque |
| PASS | duty headroom: modulation index <= 0.95 of the SVPWM limit |
| PASS | bus >= 26.4 V (flight cut-off) |
| PASS | pack current within 8 % of the sizing estimate |

Result [sim]: pack current 42.32 A (calc 42.76 A), pack terminal 28.96 V (open circuit 30.4 V, sag 1.44 V), modulation index 0.843 (B) and 0.745 (A).
Id is 0.0001 A and Iq 35.3 A.

Loss audit (`sims/s2_loss_audit.py`, energy integrals inside the circuit run, 0.2 s window): pack terminal 1194 W, ESC inputs 628 and 561 W,
ESC loss 8.2 W each (calculation 6.0 + logic 1.6 W), motor copper 78.6 W (calculation 78.4 W).
The simulated ESC input power is 628 + 561 W against 640 + 569 W calculated.  The sim motor has no iron loss (calculated: 6.0 + 4.9 W),
which explains most of the difference.  **Unexplained:** the electromagnetic power in the circuit (terminal power minus copper loss) is 541 W against 552 W at the shaft for rotor B (and 474 against 481 W for A):
a gap of about 2 percent that I did not trace.  The sampled product of the logged bus voltage and current (S2 csv) is 2.7 percent above the in-circuit integral at the pack terminal, so the csv is not used for power.

![S2](sims/out/s2_hover.png)

### S3 spool-up peak (7 of 8 criteria met)

Question: what is the peak pack current and the lowest bus voltage when both rotors run up from rest to hover speed (at SOC 90 percent and at SOC 15 percent), and does the current loop keep control?

| result | criterion |
|---|---|
| PASS | soc90: pack current peak <= 65 A (flight study peak 68 A at 27 V on 8S) |
| PASS | soc90: bus never below 26.4 V |
| PASS | soc90: modulation <= 1.0 (current loop not voltage-starved) |
| PASS | soc90: both rotors reach 95 % of hover speed within 4 s |
| PASS | soc15: pack current peak <= 65 A (flight study peak 68 A at 27 V on 8S) |
| **FAIL** | soc15: bus never below 26.4 V |
| PASS | soc15: modulation <= 1.0 (current loop not voltage-starved) |
| PASS | soc15: both rotors reach 95 % of hover speed within 4 s |

Result [sim]: SOC 90 percent: peak pack current 52.6 A, bus minimum 30.76 V, both rotors at 95 percent speed after 2.86 s.
SOC 15 percent: peak 51.0 A, bus minimum **26.392 V** (flight cut-off 26.4 V), modulation 0.94, 95 percent speed after 3.18 s.
The flight study peak is 68 A at 27 V [calc from repo]; the spool-up here stays below it because the firmware limits the q-axis current to 45 A [assumed].
The run is only stable at a 100 us step (10 kHz current loop).  At 200 us the loop became unstable above about 160 rad/s (kept as `s3_spoolup_dt200us_unstable.*`).  The real firmware loop must run at 10 kHz or faster.

![S3](sims/out/s3_spoolup.png)

### S4 fast decel with the BMS switch open: what clamps the bus (3 of 4 criteria met)

Question: a hard stop command from hover.  The rotors regenerate.  Case a: BMS closed (the pack takes the charge).  Case b: the BMS charge switch opens on a charge over-current (25 A) trip while braking.

| result | criterion |
|---|---|
| PASS | a_bms_closed: bus peak <= 36 V (TVS stand-off, below its 40 V breakdown) |
| PASS | a_bms_closed: bus peak <= 45 V (hard limit: 50 V bank capacitors with 10 percent margin, 80 V FETs) |
| **FAIL** | b_bms_charge_oc_trip_at_25A: bus peak <= 36 V (TVS stand-off, below its 40 V breakdown) |
| PASS | b_bms_charge_oc_trip_at_25A: bus peak <= 45 V (hard limit: 50 V bank capacitors with 10 percent margin, 80 V FETs) |

Result [sim]: case a: bus peak 33.8 V, pack charge current -32.4 A, 392 J returned to the pack in 0.6 s.
Case b: the BMS trips at 0.0659 s; the bus jumps to **43.3 V** within a millisecond.  The firmware coasts the bridge one simulation step (0.1 ms) after the trip.  That reaction time is the step size of the sim, not a measured value.
After that the bank (994 uF) and the TVS model hold the bus; it falls from 40 V to 36.8 V in 0.23 s.  I did not log the TVS current, so I cannot say how much of the energy the TVS took.
The 36 V criterion (TVS stand-off) is not met in case b; the hard limit of 45 V (50 V capacitors with 10 percent margin; 80 V MOSFETs) is met with 1.7 V to spare.
Without the 0.1 ms reaction the bus would go higher.  This needs a bench test of the real BMS reaction.

![S4](sims/out/s4_decel.png)

### S5 servo stall on the rotor board (5 of 8 criteria met)

Question: when servos stall on one rotor board, do the rails and the rotor MCU supply hold, and what current does a ring carry?  Each stalled servo is its stall resistance (STS3215 4.44 ohm, STS3250 2.86 ohm on 12 V, SCS0009 6.67 ohm on 6 V [repo actuators.json]) in series with 0.5 mH [assumed].

| result | criterion |
|---|---|
| PASS | idle: V12 within 11.4 to 12.6 V and 3.3 V rail within 3.2 to 3.4 V |
| **FAIL** | power-up: hot-swap inrush per ring <= 2 A (stiff source, 5 ms ring ramp, hot-swap limit 10 A) |
| PASS | one big stall: V12 >= 11.4 V |
| PASS | one big stall: 3.3 V >= 3.2 V |
| PASS | one big stall: current per ring <= 2 A |
| **FAIL** | six stalled: 3.3 V >= 3.0 V for the whole run (MCU stays up) |
| PASS | six stalled: current per ring <= 2 A |
| **FAIL** | six stalled: at least one eFuse trips within 40 ms |

Result [sim]: idle (servos holding) draws 0.109 A from the 29.6 V supply.  One STS3250 stalled: V12 minimum 11.82 V, source current 1.83 A (0.61 A per ring with three equal V+ rings; 1.83 A if one ring carried it all).
**All six stalled (the serialisation rule is broken):** the 12 V buck goes into its current limit and V12 falls to 4.08 V (settles at 4.76 V), V6 reaches -0.01 V and the 3.3 V rail is below 2.7 V for 0.85 ms.
The MCU would reset.  No eFuse trips, because the buck limits the current first (each eFuse sees below its 5 A limit).  So no fault flag is raised.  The ring current stays low (0.83 A per ring peak) for the same reason.
My earlier expectation that all six stalled would exceed 2 A per ring was wrong for this circuit: the 12 V buck limit protects the rings and kills the servos' voltage instead.
**Power-up inrush:** when the hot-swap closes into the empty 242 uF bank at about 6.6 V on the ring it passes its 10 A limit for 180 us: 3.36 A per ring with three rings.
That is above the 2 A ring rating.  The real part needs dV/dt (soft-start) control; the behavioural model has only the current limit.  The bench ramps the ring in 5 ms; the real bus ramps over about 80 ms (S1).  I expect the same pulse, because the hot-swap closes at the same ring voltage, but I did not run it.
Sensitivity: with an ideal 0.1 us stall step (no winding inductance) the 12 V dip is not converged: it was 11.28 V in the final run and between 9.4 and 11.35 V in other runs with different step limits.  The base case uses the inductance, which gives a converged answer (11.82 V at every step limit tested).

![S5](sims/out/s5_servo_stall.png)

### S6 slip ring dropout against the servo bus and the buck (19 of 20 criteria met)

Question: when all three V+ rings lose contact for 1 ms or 10 ms, do the 12 V rail, the 3.3 V rail and the buck survive, and how big is the recharge pulse?  Without and with load shedding (the rotor MCU opens the two 12 V eFuses within 100 us when the input falls below 20 V).

| result | criterion |
|---|---|
| PASS | 1ms_idle_noshed: 3.3 V stays >= 3.0 V |
| PASS | 1ms_idle_noshed: inrush after the contact returns <= 11 A |
| PASS | 1ms_idle_noshed: 12 V stays >= 11.0 V |
| PASS | 1ms_idle_shed: 3.3 V stays >= 3.0 V |
| PASS | 1ms_idle_shed: inrush after the contact returns <= 11 A |
| PASS | 1ms_idle_shed: 12 V stays >= 11.0 V |
| PASS | 1ms_one_noshed: 3.3 V stays >= 3.0 V |
| PASS | 1ms_one_noshed: inrush after the contact returns <= 11 A |
| PASS | 1ms_one_noshed: 12 V stays >= 11.0 V |
| PASS | 1ms_one_shed: 3.3 V stays >= 3.0 V |
| PASS | 1ms_one_shed: inrush after the contact returns <= 11 A |
| PASS | 1ms_one_shed: 12 V stays >= 11.0 V |
| PASS | 10ms_idle_noshed: 3.3 V stays >= 3.0 V |
| PASS | 10ms_idle_noshed: inrush after the contact returns <= 11 A |
| PASS | 10ms_idle_shed: 3.3 V stays >= 3.0 V |
| PASS | 10ms_idle_shed: inrush after the contact returns <= 11 A |
| **FAIL** | 10ms_one_noshed: 3.3 V stays >= 3.0 V |
| PASS | 10ms_one_noshed: inrush after the contact returns <= 11 A |
| PASS | 10ms_one_shed: 3.3 V stays >= 3.0 V |
| PASS | 10ms_one_shed: inrush after the contact returns <= 11 A |

Result [sim]: 1 ms: the bank holds; input minimum 20.6 V with one stalled servo, the 12 V rail stays above 11.96 V, the MCU rail is never disturbed.  Recharge pulse 10.2 A (the hot-swap limit).
10 ms, idle: the input falls to 24.7 V and everything holds.  10 ms with one stalled servo and **no shedding**: the input falls to 13.8 V, V12 collapses and the 3.3 V rail is lost (the board restarts when the contact returns).
With shedding the same event leaves V12 at 11.81 V minimum and the MCU running.  So the rotor MCU (or a comparator) must shed the servo load within about 100 us of an input collapse.  The servos then lose their holding for the time of the dropout.
The servo bus signals were not part of this run (S7 covers them).  The dropout is an ideal open of all three V+ rings; contact bounce shorter than a microsecond is not resolved.

![S6](sims/out/s6_ring_dropout.png)

### S7 servo and data bus signal integrity through a ring (6 of 6 criteria met)

Question: do the 1 Mbit/s RS-485 command link through the slip ring and the single-wire servo bus keep their levels and bits?

| result | criterion |
|---|---|
| PASS | RS-485 through the ring: 0 bit errors with ring noise and 2 A in the neighbouring power ring |
| PASS | RS-485 eye opening >= 400 mV at the receiver (2 x the 200 mV threshold) |
| PASS | TTL servo bus: high level at the far servo >= 0.7 Vcc (2.31 V) |
| PASS | TTL servo bus: low level at the far servo <= 0.3 Vcc (0.99 V) |
| PASS | TTL servo bus: 10-90 percent rise time <= 40 percent of a bit (400 ns) |
| PASS | TTL servo bus: 0 bit errors |

Result [sim]: RS-485 eye opening 2144 mV (clean), 2145 mV without ring noise, 0 bit errors in 127 bits.  A 2 us open of the data rings [assumed] costs 2 bit errors,
so the protocol needs a CRC and a retry.  The TTL servo bus: far-end high 3.30 V, low 4.4e-06 V, rise time 7 ns.
Lines are LC ladders (the ngspice lossless line element made the run 50 times slower).  No crosstalk from the motor phase wires and no real connector are modelled beyond a coupled noise source [assumed].

![S7](sims/out/s7_signal_integrity.png)

### S8 short on a servo supply (7 of 8 criteria met)

Question: what does a short on a servo supply do to the rails, the MCU and the rings, and who clears it?  10 mohm short with 1 uH of wiring [assumed].

| result | criterion |
|---|---|
| PASS | a_12V_connector: 3.3 V stays >= 3.0 V |
| PASS | a_12V_connector: the eFuse latches within 25 ms |
| PASS | a_12V_connector: current per ring <= 2 A after the latch |
| PASS | b_6V_connector: 3.3 V stays >= 3.0 V |
| PASS | b_6V_connector: the eFuse latches within 25 ms |
| PASS | b_6V_connector: current per ring <= 2 A after the latch |
| **FAIL** | c_12V_rail: 3.3 V stays >= 3.0 V (short in front of the eFuses) |
| PASS | c_12V_rail: current per ring <= 2 A |

Result [sim]: (a) 12 V connector short: the eFuse latches 19.7 ms after the short (its 20 ms timer), V12 dips to 11.30 V, the MCU never sees below 3.30 V, peak ring current 0.85 A per ring.
(b) 6 V connector: the eFuse latches 19.7 ms after the short; V6 dips to 5.71 V; the MCU holds.
(c) short on the board's own 12 V rail (in front of the eFuses): **nothing can clear it**.  The buck current-limits, the 12 V rail goes to 0.06 V and the 3.3 V rail, which is made from it, goes to zero.  The rotor MCU is dead until the short is removed.
The rails ring below ground (V12 -3.5 V, 3.3 V rail -1.2 V) because the models have no ESD or clamp diodes.  A real part would clamp these; I cannot say how.
The buck model has no hiccup and no thermal shutdown, so what happens after minutes in the short is not simulated.

![S8](sims/out/s8_short.png)

### S9 BMS cut-off at high rpm (3 of 5 criteria met)

Question: what happens to the bus, the ESC logic rails and the coasting motors when the BMS opens the discharge switch at hover speed (under-voltage trip at 3.45 V per cell, 12 percent SOC; the trip level is higher than the 3.3 V flight cut-off because a start at 5 percent SOC did not converge)?

| result | criterion |
|---|---|
| PASS | the BMS trips and opens the discharge switch |
| PASS | bus never above 40 V (regeneration into the open switch) |
| PASS | ESC 12 V rail never above 14 V after the trip |
| **FAIL** | after the trip the ESC logic keeps running or comes back (control is regained) |
| **FAIL** | after the restart of the MCU the current stays <= 50 A (flying start does not spike)  [NOT EVALUATED: no restart happened, so this counts as not met] |

Result [sim]: the BMS trips 0.050 s after the start of the hold (pack current before the trip 45.8 A).  The bus never exceeds 28.3 V.  After the trip the bus falls to 8.9 V,
the ESC 12 V rail to 1.8 V, and the 3.3 V rail is below the MCU brown-out level 3.2 ms after the trip.  The logic does **not** come back within 300 ms (the bus recovers only to 19.3 V from the rotors' back-EMF, below the 21 V turn-on level of the ESC 12 V buck enable divider [calc, `boards/esc/circuit.py`]).
Rotor B slows from 198 to 178 rad/s in that time with no control.  The MCU reset count is 2 per ESC.  The restart criterion cannot be evaluated because there is no restart; it is counted as not met.
The brown-out thresholds, the 10 ms boot time and the 5 ms flying-start estimate are [assumed].

![S9](sims/out/s9_bms_cutoff.png)

### S2b switching-level ESC (failed, no result)

S2b (the switching-level ESC at hover, `sims/switching.py`: the full 130-part ESC board with 12 MOSFETs, drivers, shunts, bank, motor on the mechanical side) **failed**.  I ran it once (14 ms requested).  ngspice did not find the DC operating point: 'dynamic gmin stepping failed, true gmin stepping failed, source stepping failed', with values near 1e255 in a behavioural source, and the bridge gave up after its 900 s stall timeout (`sims/out/log_s2b.txt`).  I did not find the cause and did not retry.  It was never run before this session's model edits either, so I cannot say whether they matter.  There is **no switching-level result** in this note.  What the averaged model leaves out (PWM ripple, dead time, shunt and amplifier at the PWM valley, bootstrap, board efficiency at PWM level) is therefore unchecked.

## 5. Power budget by phase and hover time

Source: `power_budget.py` -> `power_budget.json`.  Quasi-steady energy bookkeeping; rotor power from the sizing drive point scaled by the simulated-to-calculated loss ratio at hover (0.952, from the loss audit with the calculated iron loss added back);
the pack is the stage 1 equivalent circuit with 40 mohm [assumed].  Fixed loads from [repo electronics/sizing.json and actuators.json].

| phase | duration (s) | mean power at the pack terminal (W) | energy (Wh) | SOC after |
|---|---|---|---|---|
| ball_idle | 600 | 16.4 | 2.73 | 0.970 |
| deploy | 20 | 67.1 | 0.37 | 0.966 |
| spool | 7 | 425.7 | 0.83 | 0.956 |
| lift | 4.5 | 1039.3 | 1.30 | 0.941 |
| hover | 186 | 1229.5 | 63.52 | 0.127 |
| climb | 5 | 1426.6 | 1.98 | 0.917 |
| climb_peak_limit | 2 | 1589.9 | 0.88 | 0.907 |
| descent | 8 | 895.0 | 1.99 | 0.883 |
| landing | 4 | 895.0 | 0.99 | 0.872 |
| landing_brake | 6 | 21.5 | 0.04 | 0.871 |
| leg_stand_up | 10 | 87.1 | 0.24 | 0.869 |
| leg_stand | 600 | 18.9 | 3.14 | 0.833 |

Ball idle draws 16.4 W, so the pack is flat after 4.4 h.  The rotor boards cannot be switched off (no switch in the ring path) and are about 7.6 W of that.

Hover time: **3.10 min**, from SOC 0.941 to the 26.4 V cut-off under load, 63.5 Wh at the pack terminal.  Comparison:

| source | hover time (min) | basis |
|---|---|---|
| this design | 3.10 | simulated ESC efficiency, 40 mohm pack [assumed] |
| body engineer | 2.99 | 64 Wh usable (80 percent of 80 Wh) at 1285 W (efficiency 0.80), no pack resistance [repo body/cephalo0-body.md] |
| flight study, 60 Wh | 2.33 | [repo] |
| flight study, 80 Wh | 2.94 | [repo] |

Sensitivities: pack resistance 25 / 40 / 60 / 88 mohm gives 3.35 / 3.1 / 2.52 / 1.49 min.  The loss factor matters little (factor 0.95 gives 3.10 min, 1.43 gives 2.82 min).
The cut-off level matters: 24 V gives 3.47 min and 28 V gives 2.17 min.  Peak currents: max thrust at SOC 15 percent needs 61 A at 25.9 V (1561 W).
Climb: the 2060 rpm limit of rotor B gives 1.80 m/s2 against the 3.0 m/s2 the flight controller assumes [calc].

## 6. Problems, ranked

1. **The ESC board does not fit 40 x 34 x 12 mm** (needs about 51.0 x 43.4 mm).  Cheap options: enlarge the box, or use 6 FETs per ESC (more loss: see `sizing.json`).
2. **The pack resistance is unknown** and sets the hover time (3.35 to 1.49 min over 25 to 88 mohm) and the 26.4 V cut-off time.  Measure one pack.
3. **The rotor MCU is powered from the servo rail.**  Six stalled servos, a 10 ms ring dropout without shedding, or a short on the 12 V rail reset or kill it.  Give the MCU its own small buck from VIN_P and enforce the serialisation rule in hardware.
4. **Ring power-up inrush is 3.4 A per ring** (limit 2 A [assumed]).  Use a hot-swap with dV/dt control and a lower start-up current limit, or add rings.
5. **A BMS under-voltage trip in flight ends control** (S9).  Flight policy: land at 27 V; set the BMS UV trip below the flight cut-off or disable it in flight.
6. **Charge over-current trip during braking lets the bus reach 43.3 V** (S4).  Raise the BMS charge limit above the braking current, or brake with limited torque.
7. **At SOC 15 percent the bus is at the flight cut-off after spool-up** (26.392 V against 26.4 V, 8 mV below).  This is the end of the hover window itself (hover ends near SOC 0.13), so the usable window ends where the BMS and flight policy cut off.  Set the BMS UV trip with a delay and a level below the flight cut-off, and land before it.
8. **The rotor board is 5.6 mm high; 4 mm is reserved.**
9. **Climb acceleration is 1.80 m/s2 at the rotor limit**, not 3.0.  This is a matter for the flight controller and the aerodynamics, listed for completeness.
10. The BMS needs a box of 62 x 30 x 8 mm that is not in the body spec.

## 7. Untested hardware / unproven

Ranked by how much a wrong guess would hurt.

1. **Pack internal resistance and cell behaviour under 40 to 60 A pulses.**  Assumed 40 mohm.  Hover time, the 26.4 V cut-off and the bus sag all depend on it.
2. **Slip ring electrical behaviour**: contact resistance (15 mohm), current rating (2 A), dropout statistics, bounce, wear, noise.  S5, S6 and S7 depend on assumed values.  No real ring was measured.
3. **Rotor board supply chain**: the 3.3 V rail comes from the 12 V rail through the 6 V buck.  The behavioural bucks have no hiccup, no thermal shutdown and no vendor current-limit behaviour.  Real parts differ in what happens in an overload.
4. **ESC switching behaviour** on a real PCB: dead time, ringing, shoot-through, layout inductance, current-sense accuracy at the PWM valley, gate-drive bootstrap, thermal behaviour.  The averaged model has none of these.  S2b (switching-level) failed at the DC operating point, so there is no switching-level check at all.
5. **BMS monitor IC**: real trip delays, ALERT polarity, charge-over-current detection, balancing under load.  The model is behavioural with my thresholds.
6. **Firmware on a real MCU**: encoder resolution (the sims use 14 bit per electrical turn; the encoder is not chosen), ADC offset and noise, loop timing.  The simulated loop needs 10 kHz or faster.
7. **Regeneration into an open BMS switch**: the 0.1 ms firmware reaction and the TVS clamp behaviour.  The TVS is a behavioural diode, not a vendor model.
8. **Servo electrical behaviour**: stall current rise (0.5 mH [assumed]), the servo's own overload protection, back-EMF and regeneration into the 12 V rail.
9. **Thermal behaviour of everything.**  Nothing here is thermal.  The 22 K estimate for the MOSFETs is a calculation with an assumed thermal resistance.
10. **Part numbers.**  All are from memory and unverified: BQ76952, UCC27211, INA240A1, STM32G431CB, STM32G031K8, BSC030N08NS5, SMCJ36A, SN65HVD72, SN74LVC2G125, TPS25947, LT8640S, TPS54560B, LMR36006, NCP18XH103F03RB.
    The BOM gives the needed spec next to each.

## 8. Fidelity of each model

| model | what it is | what it leaves out |
|---|---|---|
| pack (`LIPACK`, stage 1) | open-circuit voltage by SOC, series resistance, one RC pair per cell | temperature, ageing, cell spread; resistance values are [assumed] |
| BMS (`CELL_MON`, `power_ext.lib`) | UV, OC, SC and charge-OC latches with delays, precharge path, back-to-back switch as a controlled switch | the real IC, its registers and timing; the ALERT polarity is a guess |
| ESC bridge, averaged (`INV3_AVG2`) | switch-averaged three-phase bridge with conduction resistance, body diodes (when disabled) and a linear switching loss | PWM ripple, dead time, shoot-through, layout, temperature |
| ESC bridge, full (`boards/esc/circuit.py`, S2b) | 12 MOSFET level-1 models, ideal dead-time driver, shunts, amplifiers.  **Never simulated successfully**: S2b failed at the DC operating point | vendor models, layout parasitics (1 mohm and 300 nH harness only) |
| motor (`BLDC_EXT`) | R, L, back-EMF, torque from the d-q currents | iron loss, cogging, saturation, temperature |
| rotor mechanics (`plant.Rotor`) | inertia, propeller torque proportional to speed squared | blade flexing, wind, thrust coupling to the body |
| FOC firmware (`plant.FocFirmware`) | Id = 0, PI current loops, min-max modulation, delay compensation, voltage limit | what the real firmware does besides this; it is Python, not the MCU code |
| MCU supply supervisor (`plant.System`) | reset below 2.7 V (3.3 V rail) or 8 V (12 V rail), 10 ms boot, 5 ms flying start | real thresholds and times [assumed] |
| bucks (`BUCKIC_AVG`) | averaged power stage with an integral controller and current limit | switching ripple, hiccup, thermal shutdown, vendor loop; step limits change the transient (see S5) |
| eFuse (`EFUSE`) | on-resistance, current limit region, 20 ms overload timer, latch | reverse blocking, dV/dt control, vendor behaviour |
| servo loads | stalled servo = resistor + 0.5 mH | the servo's own electronics, mechanics, thermal limits |
| slip ring | 15 mohm per ring, ideal open for dropouts, LC ladder lines and a noise source in S7 | wear, contact noise statistics, capacitive coupling between rings |
| power budget | quasi-steady energy bookkeeping, pack as the stage 1 model | thermal, wind, flight manoeuvres beyond the listed phases |

Known solver behaviour: ngspice's step control is not repeatable with these stiff behavioural models.  The same rotor-board run can stop at 'timestep too small' at one step limit and finish at another.
`sims/rotor_deck.py` therefore retries with other step limits and returns which attempt finished (`_attempt`).  At least one case in S5 (as requested) and several at 5 us
gave non-physical states (a stuck buck duty) that vanished at 20 us.  I use 20 us as the base and report where results depend on it.

## 9. Decisions for Forest

Each is in the result with a recommendation; the recommended option is what is built.

1. ESC box: 40 x 34 x 12 mm does not hold the ESC.  Recommend: enlarge to about 51 x 44 mm.  Alternative: 6 FETs per ESC.
2. Rotor board thickness: 4 mm is not enough (5.6 mm).  Recommend: 6 to 8 mm.
3. BMS box 62 x 30 x 8 mm (not in the body list).  Recommend: add it.
4. Climb acceleration 1.8 m/s2 against 3.0.  Recommend: tell the flight engineer; do not buy a bigger motor yet.
5. Phase leads: 10 AWG (bore fill 0.37).  Recommend: 10 AWG.
6. Ring rating and number: more rings or the serialisation rule plus a hot-swap with dV/dt control.  Recommend: both.
7. Data rings: differential RS-485 plus a rotor MCU.  Recommend: yes (done).
8. Separate MCU supply on the rotor board, from VIN_P.  Recommend: yes.
9. A switch or enable for the rotor boards (ball idle draws 16 W).  Recommend: add an enable on the hot-swap, driven from the avionics.
10. Flight policy: no BMS UV cut-off in flight, firmware over-voltage brake and coast thresholds lower.  Recommend: yes.
11. Pending from the task: steering = moving-mass pack (recommended, built in); leg shape = 12 degree curl per knuckle, no palm relief (recommended, no effect on the electronics).

## 10. Files

See `README.md` for the layout and the commands.  The interface to the avionics and ESC firmware is `hw_interface_power.json` (PWM, enables, faults, ADC scaling, encoder, bus pins, rates).
