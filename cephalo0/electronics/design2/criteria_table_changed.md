| sim | criterion | stage 6 | now (v3) | verdict |
|---|---|---|---|---|
| s1_powerup | main switch closed within 150 ms | pass (92.8 ms) | pass (129.9 ms) | pass, unchanged: still inside 150 ms [assumed]: the two 200 uF hold-up banks slow the precharge, 20 ms of margin are left |
| s1_powerup | peak current after close <= 15 A | pass (7.5 A) | pass (3.0 A) | pass, unchanged |
| s1_powerup | ESC 12 V rail <= 13.5 V | pass (12.58 V) | pass (12.61 V) | pass, unchanged |
| s1_powerup | ESC 3.3 V rail <= 3.6 V | pass (3.38 V) | pass (3.39 V) | pass, unchanged |
| s1_powerup | energy per precharge resistor <= 0.3 J | pass (0.189 J) | pass (0.259 J) | pass, unchanged: still inside 0.3 J [assumed pulse rating]: the hold-up banks add energy, 0.26 J of 0.3 J |
| s1_powerup_soc100 | main switch closed within 150 ms | pass (93.2 ms) | pass (130.5 ms) | pass, unchanged: same cause as S1 |
| s1_powerup_soc100 | peak current after close <= 15 A | pass (2.9 A) | pass (7.9 A) | pass, unchanged |
| s1_powerup_soc100 | energy per precharge resistor <= 0.3 J | pass (0.198 J) | pass (0.272 J) | pass, unchanged: same cause as S1: 0.27 J of 0.3 J |
| s1b_precharge_exit | VPRE_0.5: peak current after close <= 15 A and closed within 150 ms | pass | FAIL | REGRESSED in v3 |
| s4_decel | b_bms_charge_oc_trip_at_25A: bus peak <= 36 V (TVS stand-off, below its 40 V breakdown) | FAIL (43.3 V) | FAIL (42.0 V) | FAIL, unchanged |
| s5_servo_stall | power-up: hot-swap inrush per ring <= 2 A (stiff source, 5 ms ring ramp, hot-swap limit 5.5 A in v3, 10 A in stage 6) | FAIL (2.15 A per ring (peak)) | pass (1.83 A per ring (peak)) | FIXED in v3 (condition text changed: (stiff source, 5 ms ring ramp, hot-swap limit 5.5 A in v3, 10 A in stage 6)): FIXED only as a side effect: hot-swap limit now 5.5 A (was 10 A) clips the same model spike; the 1 ms mean (0.25 A) did not change |
| s5_servo_stall | one big stall: V12 >= 11.4 V | pass (11.82 V) | pass (11.92 V) | pass, unchanged |
| s9_bms_cutoff | after the trip the ESC logic keeps running or comes back (control is regained) | FAIL (logic outage 3.1 ms) | pass (logic outage 0.0 ms) | FIXED in v3: FIXED by the hold-up path (200 uF behind a diode); S9 itself runs a start SOC of 0.25 and a trip level of 3.5 V per cell as scenario knobs (see the parameter row) |
| s9_bms_cutoff | [new in v3, after the hold-up capacitors] no MCU reset after the trip (mcu_resets_* counts the power-up reset at t = 0 as one) | - | pass | new line in v3 (labelled, added after seeing a result): pass |
| s_ringfeed | ring-feed inrush per ring <= 2 A at 3 kV/s (stiff source, three V+ rings in parallel) | FAIL (2.40 A per ring (peak)) | pass (1.84 A per ring (peak)) | FIXED in v3: FIXED only as a side effect: the ring-feed limit is now 5.5 A (was 10 A) and it clips the 10 to 20 us turn-on spike of the behavioural eFuse (7.2 A); the 1 ms mean (0.25 A per ring) did not change |
| s_thermal (stage 6) -> s_thermal3 | hover: housing at 184 s at most 60 C (PLA class limit [assumed]) | pass | see s_thermal3 rows | superseded: s_thermal3 reproduces the stage 6 value and adds the body3 heat path |
| s_thermal (stage 6) -> s_thermal3 | hover: FET junction at 184 s at most 125 C | pass | see s_thermal3 rows | superseded: s_thermal3 reproduces the stage 6 value and adds the body3 heat path |
| s_thermal (stage 6) -> s_thermal3 | max thrust held for 184 s: housing at most 60 C | FAIL | see s_thermal3 rows | superseded: s_thermal3 reproduces the stage 6 value and adds the body3 heat path |
| s_thermal (stage 6) -> s_thermal3 | max thrust held for 184 s: FET junction at most 125 C | pass | see s_thermal3 rows | superseded: s_thermal3 reproduces the stage 6 value and adds the body3 heat path |
| s_thermal (stage 6) -> s_thermal3 | hover steady state (if it were held for ever): housing at most 60 C | FAIL | FAIL (same line kept in s_thermal3) | superseded: s_thermal3 reproduces the stage 6 value and adds the body3 heat path |
| s_sol (retired) | pull-in reaches 90 percent of V/R within 20 ms | pass | retired | RETIRED: body3 has no A solenoid, so there is nothing to simulate; this is NOT a pass (script and results are in baseline/) |
| s_sol (retired) | hold current mean within 0.20 to 0.30 A (set 0.25 A) [GAIN 1e4] | pass | retired | RETIRED: body3 has no A solenoid, so there is nothing to simulate; this is NOT a pass (script and results are in baseline/) |
| s_sol (retired) | hold heating at most 10 percent of the continuous full-voltage heating | pass | retired | RETIRED: body3 has no A solenoid, so there is nothing to simulate; this is NOT a pass (script and results are in baseline/) |
| s_sol (retired) | chopping frequency between 1 kHz and 20 kHz (audible and EMI limits [assumed]) [GAIN 1e4] | FAIL | retired | RETIRED: body3 has no A solenoid, so there is nothing to simulate; this is NOT a pass (script and results are in baseline/) |
| s_sol (retired) | Q1 hold dissipation at most 0.5 W (SOT-223, no heat sink [assumed limit]) [GAIN 1e4] | FAIL | retired | RETIRED: body3 has no A solenoid, so there is nothing to simulate; this is NOT a pass (script and results are in baseline/) |
| s_sol (retired) | coil current is zero 10 ms after EN_SOL falls | pass | retired | RETIRED: body3 has no A solenoid, so there is nothing to simulate; this is NOT a pass (script and results are in baseline/) |
| s_sol (retired) | SENSITIVITY with the soft default comparator (GAIN 100): chopping frequency between 1 kHz and 20 kHz | FAIL | retired | RETIRED: body3 has no A solenoid, so there is nothing to simulate; this is NOT a pass (script and results are in baseline/) |
| s_sol (retired) | SENSITIVITY with the soft default comparator (GAIN 100): Q1 hold dissipation at most 0.5 W | FAIL | retired | RETIRED: body3 has no A solenoid, so there is nothing to simulate; this is NOT a pass (script and results are in baseline/) |
| s_sol (retired) | REPORTED, not a pass criterion of the driver: the repo solenoid (8 x 5 mm, 6 g) can pull in over 9 mm: ampere-turns needed <= 100 (heating-limited) | FAIL | retired | RETIRED: body3 has no A solenoid, so there is nothing to simulate; this is NOT a pass (script and results are in baseline/) |
| s_standup_supply | budget_29.6V: V12 >= 11.4 V | - | pass | new: pass |
| s_standup_supply | budget_29.6V: 3.3 V rail >= 3.2 V | - | pass | new: pass |
| s_standup_supply | budget_29.6V: VIN_P >= 22 V (hardware shed does not act) | - | pass | new: pass |
| s_standup_supply | budget_29.6V: no arm eFuse fault | - | pass | new: pass |
| s_standup_supply | budget_29.6V: ring current <= 1.6 A per V+ ring (80 percent of the 2 A rating [assumed]) | - | pass | new: pass |
| s_standup_supply | plant_peak_29.6V: V12 >= 11.4 V | - | pass | new: pass |
| s_standup_supply | plant_peak_29.6V: 3.3 V rail >= 3.2 V | - | pass | new: pass |
| s_standup_supply | plant_peak_29.6V: VIN_P >= 22 V (hardware shed does not act) | - | pass | new: pass |
| s_standup_supply | plant_peak_29.6V: no arm eFuse fault | - | pass | new: pass |
| s_standup_supply | plant_peak_29.6V: ring current <= 1.6 A per V+ ring (80 percent of the 2 A rating [assumed]) | - | pass | new: pass |
| s_standup_supply | budget_26.4V: V12 >= 11.4 V | - | pass | new: pass |
| s_standup_supply | budget_26.4V: 3.3 V rail >= 3.2 V | - | pass | new: pass |
| s_standup_supply | budget_26.4V: VIN_P >= 22 V (hardware shed does not act) | - | pass | new: pass |
| s_standup_supply | budget_26.4V: no arm eFuse fault | - | pass | new: pass |
| s_standup_supply | budget_26.4V: ring current <= 1.6 A per V+ ring (80 percent of the 2 A rating [assumed]) | - | pass | new: pass |
| s_standup_supply | plant_peak_26.4V: V12 >= 11.4 V | - | pass | new: pass |
| s_standup_supply | plant_peak_26.4V: 3.3 V rail >= 3.2 V | - | pass | new: pass |
| s_standup_supply | plant_peak_26.4V: VIN_P >= 22 V (hardware shed does not act) | - | pass | new: pass |
| s_standup_supply | plant_peak_26.4V: no arm eFuse fault | - | pass | new: pass |
| s_standup_supply | plant_peak_26.4V: ring current <= 1.6 A per V+ ring (80 percent of the 2 A rating [assumed]) | - | pass | new: pass |
| s_uv_estimator | P0 (hardware only): at least 60 s from warning to trip in 99 percent of the packs | - | FAIL | new, comparison row: the policy is expected to FAIL (it is the reason for the estimator): FAIL |
| s_uv_estimator | P1 (fixed IR compensation 45 mohm): at least 60 s in 99 percent | - | FAIL | new, comparison row: the policy is expected to FAIL (it is the reason for the estimator): FAIL |
| s_uv_estimator | P2 (coulomb counter + R from the take-off step + table), T_WARN 110 s: at least 60 s in 99 percent | - | pass | new: pass |
| s_lockin | bolt in: pin below 0.3 Vdd within 100 us of the last chatter edge | - | pass | new: pass |
| s_lockin | bolt out: pin above 0.7 Vdd within 3 ms | - | pass | new: pass |
| s_lockin | 20 kHz noise through 5 pF: pin peak-to-peak under 0.2 Vdd | - | pass | new: pass |
| s_lockin | cut pigtail reads high (bolt NOT in): pin above 0.7 Vdd | - | pass | new: pass |
| s_lockin | signal wire shorted to ground reads LOW (bolt in): the bolt-out check of the firmware must catch it (reported, not judged as safe) | - | pass | new: pass |
| s_lockin | Hall supply wire shorted to ground: current under 40 mA | - | pass | new: pass |
| s_holdup | H1 replay of the stage 6 hard trip: the 3.3 V rail never below 2.7 V (no MCU reset) [reset level assumed] | - | pass | new: pass |
| s_holdup | H1 replay: the 12 V rail never below 8 V [assumed] | - | pass | new: pass |
| s_holdup | H2 bus collapses to 0 V: with the fitted 200 uF the 3.3 V rail holds above 2.7 V for at least 15 ms (safe-state write [assumed]) | - | pass | new: pass |
| s_holdup | H2: without the hold-up (0 uF, the stage 6 behaviour) the rail does NOT hold 15 ms: this shows the bench can detect the difference | - | pass | new: pass |
| s_holdup | hold-up charge current (peak through the 4.7 ohm at a 30 V step) at most 8 A, the Schottky surge class [assumed] | - | pass | new: pass |
| s_holdup | hold-up cans at the S4 TVS peak 43.3 V: at most 90 percent of the 50 V rating [assumed derating] | - | pass | new: pass |
| s_holdup | fitted 200 uF at least the sizing minimum (calc) | - | pass | new: pass |
| s_thermal3 | reproduction: design2 box with its own constants gives 63.2 C at max thrust held 184 s (stage 6 value) | - | pass | new: pass |
| s_thermal3 | reproduction: body3 one-node value 53.9 C for the v3 housing | - | pass | new: pass |
| s_thermal3 | reproduction: body3 two-node value 43.8 C for the v3 housing | - | pass | new: pass |
| s_thermal3 | max thrust held 184 s, v3 housing, one node: housing at most 60 C (the stage 6 criterion, kept) | - | pass | new: pass |
| s_thermal3 | max thrust held 184 s, v3 housing, two nodes: housing at most 60 C | - | pass | new: pass |
| s_thermal3 | [new in v3, stricter air rise] max thrust held 184 s, one node, robot loss scaled to max thrust: housing at most 60 C | - | pass | new, labelled (added in v3 after the first result or a bound, not a stage 6 line): pass |
| s_thermal3 | [new in v3, bound] max thrust held 184 s with NO heat path (adiabatic box): housing at most 75 C PETG class [recall] | - | pass | new, labelled (added in v3 after the first result or a bound, not a stage 6 line): pass |
| s_thermal3 | hover for the body3 length (164 s), v3 housing: housing at most 60 C | - | pass | new: pass |
| s_thermal3 | max thrust held 184 s: FET junction at most 125 C | - | pass | new: pass |
| s_thermal3 | hover held for ever (not a flight case): housing at most 60 C (stage 6 fail, kept) | - | FAIL | new: FAIL |
| s_thermal3 | reproduction: winding at the end of hover 101.5 C with R12 0.25 K/W (body3 thermal_v2) | - | pass | new: pass |
| s_thermal3 | winding at the end of hover below the 130 C NTC abort at R12 0.25 K/W [assumed] | - | pass | new: pass |
| s_thermal3 | [new in v3, margin] R12 that would reach 130 C at the end of hover is at least 4 x the assumed 0.25 K/W (1.0 K/W) | - | pass | new, labelled (added in v3 after the first result or a bound, not a stage 6 line): pass |
| s_thermal3 | [new in v3] max thrust held for the whole usable pack energy (about 145 s): winding below 130 C at R12 0.25 K/W [assumed] | - | pass | new, labelled (added in v3 after the first result or a bound, not a stage 6 line): pass |
| s_thermal3 | rotor board: 10 s at the 8.5 A budget then hover: board at most 85 C at the end of hover [assumed constants] | - | pass | new: pass |
| s_thermal3 | rotor board: burst of 30 s at the budget adds at most 20 K adiabatic [assumed mass] | - | pass | new: pass |
| s_thermal3 | BMS box at the end of hover at most 85 C [assumed constants] | - | pass | new: pass |
| s_thermal3 | BMS FET junction at the end of hover at most 125 C (FET to box 40 K/W [assumed]) | - | pass | new: pass |
| s_standup_current | plant peak 12 V current of rotor board A and B in the stand-up (reported, not judged; sync variant) | - | board A 7.00 A, board B 3.20 A peak (up) | new, information |
| s_budget | torque-limited budget 8.5 A against the two-arm sum at the limits (8.29 A), the buck (12 A), the ring (5.5 A hot-swap) | stall sum 13.8 A (stage 6: 11 A budget) | budget 8.5 A, margin over the sum at the limits only 2.5 % | new, information: the budget has almost no slack over two arms at their torque limit |
| pin_crosscheck | firmware pins against the schematic nets, 221 checks, 0 undocumented differences | 221 checks: 214 ok, 7 documented changes, 0 fail | 221 checks: 211 ok, 10 documented changes, 0 fail | pass: 3 more documented changes (EN_SOL, PARK_A_IN, PARK_A_OUT removed) |
| fitcheck | esc board area fits the volume: fill <= 1.0 (stage 6 pad rule) | FAIL (fill 1.059) | pass (fill 0.892) | FIXED in v3 by the larger box: body3 housing 58.5 x 49.9 x 14.6 mm minus 1.5 mm wall all round: board 55.5 x 46.9, 11.6 mm inside |
| fitcheck | esc board area, REFINED pad rule (28 AWG pigtails counted by their wire, not by a 1.27 mm pitch pad): fill <= 1.0 | - | pass (fill 0.878) | LABELLED CHANGE (method changed after seeing the result of the stage 6 rule; both numbers are shown above and here) |
| fitcheck | power board area, REFINED pad rule (28 AWG pigtails counted by their wire, not by a 1.27 mm pitch pad): fill <= 1.0 | - | pass (fill 0.387) | LABELLED CHANGE (method changed after seeing the result of the stage 6 rule; both numbers are shown above and here) |
| fitcheck | rotor board area fits the volume: fill <= 1.0 (stage 6 pad rule) | pass (fill 0.849) | FAIL (fill 1.104) | FAIL in v3: ring OD 71.2 mm, ID 52 mm; slot 8 mm in body3 (6 mm in body2), needed 5.6 mm (board 1.6 mm + parts 4.0 mm) |
| fitcheck | rotor board area, REFINED pad rule (28 AWG pigtails counted by their wire, not by a 1.27 mm pitch pad): fill <= 1.0 | - | pass (fill 0.942) | LABELLED CHANGE (method changed after seeing the result of the stage 6 rule; both numbers are shown above and here) |
| fit_body2 (body_housings copy) | lock-bolt housings of all four arms at least 10 mm from the ESC box; box far top corner at least 1 mm inside the shell 148.8 mm (body3); limits are my own [assumed] | pass at 14.6 mm (29.07 mm; 1.67 mm to the shell; 3.9 mm to the tray) | pass at 16.4 mm (29.07 mm; 1.35 mm to the shell; 2.1 mm to the tray) | pass, unchanged: the taller box eats 0.3 mm of the shell margin and 1.8 mm of the tray gap |
| fit_body2 (body_housings copy) | same, against the inner shell radius 148.3 mm that cephalo0-power2.md stage 6 used (info line, shell number of body2) | margin 1.17 mm | margin 0.85 mm | info: does NOT meet the 1 mm limit against 148.3 mm; body3 says 148.8 mm, the line above uses it |
| esc pcb (pcbnew) | ESC placement fits the reserved outline and has no own-DRC violations | FAIL (reserved outline too small: needed 55.5 x 46.9; 0 violations; shelf packer, one side, no tracks) | pass ([55.5, 46.9] mm, 167 parts, both sides, 0 violations) | FIXED in v3 by a placement on the real outline with keep-outs, in the 16.4 mm housing; in the 14.6 mm housing it does NOT fit (cases in drc_report.json); NO signal routing, the kicad DRC engine was not run |
| s1_powerup | PARAMETER (unchanged): BMS precharge-exit threshold VPRE 1.0 V | 1.0 V | 1.0 V | NOT CHANGED, but the close time moved: 130 ms (was 92.8) because of the 2 x 200 uF hold-up banks; at VPRE 1.0 V the close inrush at SOC 100 is 7.9 A; VPRE 0.5 V no longer closes within the 150 ms run (S1b FAIL); VPRE 1.5 V gives 25.0 A [sim] |
| s9_bms_cutoff | PARAMETER (scenario, not the BMS design level): start SOC and trip level per cell | SOC 0.3, 3.55 V | SOC 0.2, 3.45 V | scenario knob: the co-simulation stops at the BMS close for the first scenarios (ngspice); the trip level forces a hard trip at hover; the BMS design level is 2.8 V per cell loaded |
| s_pack / power board / flight board | DECISION (not a criterion): the UV warning | 27.04 V falling at the power board; proposal 28.0 V not built | 27.04 V hardware stays; flight-board estimate with T_WARN 110 s (first percentile 70 s) | CHANGED in v3: the 28 V proposal is dropped (a voltage-only threshold cannot give 60 s for every pack: s_uv_estimator P0 and P1 rows); the estimate gives up 94 s of flight on average [sim, sigmas assumed] |
