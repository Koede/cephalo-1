# Cephalo-0 power electronics, v3 (stage 7, body3 match)

Date: 2026-12-06. Folder: `/home/user/cephalo-1/cephalo0/electronics/design2`. Originals are untouched (copies in `baseline/` and `lib/`).
Tags: [CAD] [calc] [repo] [datasheet] [web] [recall] [assumed] [sim]. Every number without a tag is read from a file named next to it. Nothing tagged [recall], [web] or [assumed] is a fact. No datasheet was read in this stage, so no number carries [datasheet].
Owner rule (Forest, 2026-12-05): the electronics must do in simulation what they do in real life. So the SPICE netlist is the one written from the KiCad schematic, and the firmware source is the real one. Joints get motion from constraints and actuators, never from a script.
This section is the v3 text. Sections 1 to 14 further down are the stage 6 text. They are kept for reference. Where they disagree with this section, this section is right. The one full criteria table inside section 11 is regenerated for v3.

## V1. Outcome and the biggest problems

Outcome. The rotor board can supply the stand-up at a torque-limited budget of 8.5 A at 12 V per rotor board, with a loaded pack of at least 26.4 V. It cannot supply the stall sum (13.8 A for two arms). The ESC housing at max thrust is 53.9 C against the 60 C limit [assumed] with the body3 heat path (stage 6: 63.2 C). The winding is 101.6 C at the end of hover, if the stator-to-mast path is 0.25 K/W [assumed]. Most open electrical fails of stage 6 are closed or explained. Four are not. The ESC box grows to 16.4 mm. The body3 functions are in the schematics and the sims. Nothing was tested on hardware.

Biggest problems, ranked:

1. **The ESC box must be 58.5 x 49.9 x 16.4 mm, not 14.6 mm.** The stage 6 height check counted only the tallest part. The 10 mm bank cans on top leave 0.0 mm under the board in an 11.6 mm inside height, so nothing can sit on the bottom side. Needed inside height is 13.35 mm. The 16.4 mm box has 13.4 mm inside: a margin of 0.05 mm [calc, sim fit report]. In the 14.6 mm box the board does not fit (104 of 170 items placed). The 16.4 mm box leaves 1.35 mm to the 148.8 mm shell and 2.1 mm to the tray [calc, fit_body2]. body3 must accept this.
2. **The stage 6 ESC board had no crystal.** PF0 and PF1 were open. The firmware assumes an 8 MHz HSE. v3 adds Y1 and two 10 pF capacitors [assumed values]. This was a real stage 6 defect.
3. **The torque-limit budget has only 2.5 % margin over two arms at their limits** (8.5 A against 8.29 A). The currents come from torque limits that were never measured [calc, repo]. If a servo does not hold its torque limit, the stall sum is 13.8 A, and both 12 V eFuses of that board latch at 19.7 ms (sim).
4. **The 27.04 V hardware warning gives 31 to 76 s before the BMS trip** for a pack of 30 to 60 mohm. The need is 60 s [assumed]. Electronics alone cannot give it. A flight-board estimate (coulomb counter plus resistance from the take-off step) with T_WARN 110 s gives 0 % of 2000 packs under 60 s and a first percentile of 70 s. It costs 94 s of flight on average [sim s_uv_estimator]. Pack resistance and the OCV table are [assumed].
5. **Four fails stay:** S4 bus peak 43.3 V against the 36 V TVS stand-off (case b); S5 six-stall eFuse trip within 40 ms (the model has no real eFuse timer); S9 restart line (no restart happened, so it is not evaluated and counts as not met); S1b with VPRE 0.5 V and 1.5 V. VPRE 0.5 V is new: it passed in stage 6 and fails now, because the hold-up banks slow the precharge (130 ms, was 93 ms; limit 150 ms [assumed]). Each precharge resistor takes 0.26 to 0.27 J of 0.3 J [assumed rating].
6. **The ESC placement has no signal routing and the low-side gate loops are twice the high-side ones** (34.5 to 36.9 mm against 18.6 to 18.7 mm, straight lines between pads). The 60 A phase copper is outlined but the capacity is 49 A with 2 oz outer plus inner layer, and 82 A only with a stitched top pour [calc, IPC-2221 [recall], stack-up [assumed]]. A 4 mm pad for a 10 AWG lead at 50 A peak is not checked.
7. **The ngspice co-simulation is numerically fragile.** The v3 ESC netlist stopped with "timestep too small" in S1 until the hold-up diode model lost its junction capacitance and was written local to the ESC subcircuit. The circuit did not change, but the sim result now depends on solver settings (see V11 item 5 and the README gotchas).

## V2. Current budget for the stand-up (cosim D1)

Question: can the rotor board supply the stand-up? Answer: yes at the budget below. No for the stall sum.

Firmware number: **ROTOR_BUDGET_MA = SQ_BUDGET_MA = 8500 mA at 12 V per rotor board**, counted with the torque limit of each servo, not its stall current. The old 11000 mA stall budget is dropped. Send the torque limit in every MOVE9 that can stall: crank 3.9 N m, winch 0.60 N m.

| item | value | source |
|---|---|---|
| crank at its torque limit | 3.9 N m = 3.40 A | [repo rev6, calc] |
| winch at its torque limit | 0.60 N m = 0.74 A | [repo rev6, calc] |
| one arm swing (crank + winch) | 4.15 A | [calc s_budget] |
| two arms on one board at the limits | 8.29 A | [calc s_budget] |
| stall sum of two arms | 13.8 A (not allowed) | [repo rev5, calc] |
| budget | 8.5 A: 1.03 x two arms at the limits, 0.71 x the 12 V buck (12 A), 0.94 x the I12_HI flag (9.0 A) | [calc] |
| plant peak, rotor board A | 7.0 A for about 0.6 s above 5 A; board B 3.2 A (A-first variant: 6.99 A and 2.79 A) | [sim s_standup_current: stand-up co-simulation with the two servo currents] |
| whole robot 12 V peak | 8.73 A (up), 5.40 A (down) | [sim] |

Chain at the budget (sims/out/s_budget.json, s_standup_supply.json):

| pack | ring total | per V+ ring | share of 2 A | drop | note |
|---|---|---|---|---|---|
| 26.4 V loaded, budget 8.5 A | 4.23 A | 1.41 A | 71 % | 0.41 V | passes at the plant peak and the budget |
| 22.4 V (BMS trip level), budget 8.5 A | 5.02 A | 1.67 A | 84 % | 0.49 V | above the 80 % criterion [assumed]: no stand-up at this voltage |
| 26.4 V, stall sum 13.8 A | 6.93 A | 2.31 A | 116 % | 0.67 V | over the 5.5 A hot-swap limit; both 12 V eFuses latch at 19.7 ms [sim] |

Everything on the path, with its limit:

- Pack, BMS discharge path: not the limit (hover is 43 A).
- J1 connector 20 A and fuse F2 15 A: both ring feeds at the budget carry 8.5 A in total at 26.4 V (57 % of F2) [calc]. At the stall sum the 5.5 A hot-swap clips first.
- Ring-feed switch (TPS2663 class, limit set to 5.5 A) [web search result: 4.5 to 60 V, 0.6 to 6 A adjustable, 31 mohm]. Pack at most 33.6 V, so the part class has margin on voltage. The class is not a chosen part.
- Slip ring: three V+ rings of 2 A each [web: SenRing SNM022A-12 listing, 250 to 300 rpm]. The rotor turns at 1770 to 2080 rpm [repo]. The rating at that speed is unknown (first unproven item). Drop in ring and wires at the budget: 0.41 V [calc].
- Wires J9/J10 18 AWG: 0.18 W in the contacts at the budget [calc].
- Rotor hot-swap U1 (same class, 5.5 A), 12 V buck (LT8648S class [web search result], limit 12 A, 7.7 W loss at the budget), arm 12 V eFuses 5.0 A each, 6 V eFuses 2.0 A.
- Rotor board heat at the budget: 10.0 W; board 44.3 C at the end of hover, a 30 s burst adds 16.7 K adiabatic (limit 20 K) [sim s_thermal3, constants assumed].
- Supply sim, rotor board v3 netlist at the budget: 12 V rail minimum 11.99 V, 3.3 V rail 3.328 V, VIN_P minimum 26.07 V (26.4 V pack) and 29.30 V (29.6 V pack), no eFuse fault, no shed [sim]. The sim feeds the board from a stiff source at the loaded pack voltage (29.6 V or 26.4 V) through a ring contact of 15 mohm per ring [assumed]. Pack resistance is not in this sim. The 26.4 V figure is the loaded voltage the firmware must see before it starts [sim, stated limit].

Sequencing constraint for the firmware:

1. Start the stand-up only when the loaded pack is at least 26.4 V.
2. Set ROT_EN (PC14) before EN_12A, EN_12B, EN_6A, EN_6B. Allow about 10 ms for the ring to ramp.
3. Both arms of one board may move together inside 8.5 A. Never let the sum of torque-limit currents exceed 8.5 A. The winch of the second arm waits if it would.
4. I12_HI (PC15) at 9.0 A means the budget is broken, not that one big servo moved.

## V3. Open electrical fails, one by one

| item | answer | result |
|---|---|---|
| hot-swap / eFuse family, 29.6 to 33.6 V | TPS2663 class for the ring feed and rotor hot-swap, 5.5 A limit; arm eFuses 5.0 A / 2.0 A [web search result, class only]. A charged 8S pack is 33.6 V; the class covers 60 V. No part number is fixed. | 60 V class against a 33.6 V pack and the 43.3 V worst bus peak: margin on paper [web]. Not tested. |
| six-stall trip within 40 ms (S5) | Still FAIL. The eFuse model has no real circuit-breaker timer. Six stalls draw 4.6 A from the ring, the arm 12 V rail ends at 8.6 V and no eFuse trips. With the 8.5 A budget the case does not occur. | FAIL, unchanged; the budget is the protection |
| inrush at power-up (S5) | 2.15 A per ring in stage 6, now 1.83 A. It passes only because the 5.5 A limit clips the 10 to 20 us spike of the behavioural eFuse (7.2 A at the old 10 A limit). The 1 ms mean is 0.25 A per ring, unchanged. | FIXED only as a side effect; the real part's inrush needs a bench |
| ring-feed inrush at 3 kV/s (s_ringfeed) | 2.40 A per ring in stage 6, now 1.84 A. Same clip. | FIXED as a side effect, same caveat |
| TVS peak 43.3 V (S4 case b) | Unchanged. It is a BMS charge-OC trip at 25 A regen. The 45 V hard limit passes (1.7 V of margin). The 36 V stand-off check fails. A real SMCJ36A class TVS would clamp near 58 V at 25 A [recall], so it does not protect against this peak. The hold-up cans see 43.3 V: 86.6 % of 50 V (90 % derating [assumed]). | FAIL, unchanged; see decision 4 |
| S9 hard BMS trip | Hold-up of 200 uF behind a Schottky and 4.7 ohm. Section V5. | logic outage 0.0 ms (was 3.1 ms); 0 MCU resets after the trip |
| UV warning | Section V6. | hardware 27.04 V kept; estimator needed |
| servo bus 1 k open drain and TX echo | 1 k keeps the rise time inside 400 ns; 2.2 k and 4.7 k fail it (s7b, unchanged). The single-wire bus echoes every sent byte on RX: the firmware must drop it. No direction pin. | unchanged |
| winding NTC pin | PB14 (ADC1_IN5), net NTC_W accepted. On the ESC board: 10 k to 3.3 V, NTC in the motor harness (J6), 1 k series, 100 nF at the pin [calc]. | ACCEPTED |
| crystal | Missing in stage 6, added: Y1 8 MHz on PF0/PF1. The data phase of 4.048 Mbit/s is +1.19 %: accepted, both ends are the same firmware family. | FIXED in v3 |
| SB2 pin 23 | Package pin 23 is "PA12 [PA10]" in the KiCad library: a dual-bonded pad. The plan uses PA12 for LINK_DE. The sensor board has no schematic in design2. | CONFIRMED from pin data |
| PARK_x polarity | PARK_B_IN (PD10), PARK_B_OUT (PD9): active low, open-drain Hall switch, 100 k pull-up and 10 nF at the pin. PARK_A_IN, PARK_A_OUT are removed. | ANSWERED |

All answers to `firmware/hw_interface_changes.json` are in `hw_interface_power_v3.json`, key `answers_to_firmware_requests` (D1, D2a, D2b, D2c, D3, D4, D5, D6, SB1, SB2, STEER1, CLK1).

## V4. New functions from body3

**Park A (two seam servos on rotor B, replacing the solenoid).** SCS0009-class bus servos, 6 V, 0.9 A stall [CAD park_spec.json, assumed class]. One sits on each of the two 6 V eFuse branches of rotor B (2.0 A limit; lock servo 0.9 A plus seam servo 0.9 A is 1.8 A at stall). Bus id 4 on rotor B bus A (azimuth 143) and 4 on bus B (azimuth 323) [assumed ids]. body3 asked for both on bus B. Two servos plus the lock servo would not fit the 2.0 A branch limit, so they are split. The pins are bistable: a detent of 8 N holds each end with no power [CAD]. No hold current. The solenoid driver is gone: J6.6 is now ground, the pad PF2 is free. The stage 6 solenoid sim is retired and is not a pass (`baseline/s_sol_v2.py`).

**Park B pin servo (on the fixed body).** Recommended: SCS0009-class bus servo on the flight board steering bus. Supply from J5 of the power board, 5 V through eFuse U7 (1.5 A limit), enable EN_LOCKB (PD13), fault FLT_LOCKB (PE14, active low, 10 k pull-up). Three wires in the mast bore. If a PWM servo is bought instead, LOCKB_PWM (PE2, TIM3) stays reserved. See decision 1.

**Pose-sense inputs (bolt-in Halls on the rotor boards).** Connector J5 BOLT HALLS, 10 pins; the Hall supply is 3.3 V through 100 ohm per group; 28 AWG wires [CAD pose_sense.json]. Each input has 100 k pull-up, 1 k series and 10 nF at the pin; the firmware debounces 5 ms [repo]. Simulation (s_lockin, all pass): bolt-in pulls the pin under 0.3 Vdd within 0.05 us of the last chatter edge; bolt-out rises above 0.7 Vdd in 1.23 ms; 20 kHz noise through 5 pF gives 0.1 mV; a cut wire reads high (bolt not in: safe); a signal wire shorted to ground reads low (bolt in), which hardware cannot catch, so the firmware bolt-out check must; a shorted Hall supply wire draws 33 mA. Nothing goes over the ring: the six pose bits travel in the existing RS-485 status frame [CAD].

**Mechanical angle in the ESC telemetry (CAN FD layout change).** TELEM grows from 16 to 20 bytes: bytes 16..17 u16 theta_mech at 0.0054931640625 deg per count (360/65536); byte 18 u8 idx_count; byte 19 u8 flags (bit0 index seen, bit1 theta valid, bit2 encoder error). The field names, width, LSB and rate are from body3 park_spec.json. The byte 18 and 19 layout is my [assumed] choice. 20 bytes is a valid CAN FD length (DLC 11) [recall]. Bus load: 6.09 % to 6.54 %, worst-case stuffing 7.46 % [calc, 1 Mbit/s nominal, 4.048 Mbit/s data]. The change list for the avionics engineer is in `hw_interface_changes_avionics.json`.

**ESC board in the bigger box.** Placement with pcbnew inside the real outline (55.5 x 46.9 mm inside the 58.5 x 49.9 mm box minus walls), both sides, with keep-outs for the phase leads (12 x 8 mm on the mast side). 167 parts, 170 placed items, 88 nets. Top: 73 parts, fill 0.749, tallest 10.0 mm (bank cans). Bottom: 97 parts, fill 0.809, tallest 1.75 mm (budget 1.8 mm). Own geometric DRC: 0 violations (edge 0.3 mm, keep-out 0.25 mm, pad gap 0.2 mm, 0.6 mm between high-voltage nets). The KiCad DRC engine was not run. Figure: `figures/pcb_esc_placement.png`.

What is NOT done on the ESC board, plainly:

- No signal routing. All 88 nets are ratsnest. The only copper drawn is six Kelvin sense tracks for the three shunts (5.5 mm for the sense, 12.5 mm for the ground return, bottom side).
- The phase and bus copper are outlined (three phase bands 12.2 mm wide, a bus plane on In2), not poured and not stitched.
- Gate loops (driver to resistor to gate, straight lines between pads): 18.6 to 18.7 mm for the high side, 34.5 to 36.9 mm for the low side. Estimated loop inductance 18 to 37 nH at 0.5 to 1 nH per mm [recall]. With the gate resistors the loop stays damped (zeta 1.1 to 1.6 [calc]), so the long loops do not ring by themselves. Power loops (capacitor to high-side to low-side FET) 14.9 mm (leg A), 26.4 mm (leg C) and 32.7 mm (leg B). These are placement figures, not routed lengths. Leg B and the low-side drivers need a second placement pass before routing.
- 60 A copper: IPC-2221 capacity at 20 K rise is 33 A (outer 2 oz) + 16 A (inner 2 oz) = 49 A, or 82 A with a stitched top pour [recall formula, stack-up assumed]. The 60 A is the OC trip level. RMS at hover is 25 A, at max thrust 29 A [calc]. The 4 mm pad for a 10 AWG lead is the weakest point and is not checked.
- One part footprint (Bourns SRN8040 inductor) is not in the KiCad library. Part heights come from library footprints, not from datasheets.

Schematics: ESC (167 parts), rotor, power and BMS rebuilt from the circuit scripts: KiCad 7 `.kicad_sch`, SPICE board netlists, BOM, ERC 0 violations on all four (own ERC), schematic and netlist consistent. Figures: `figures/schematic_*.png`.

## V5. Hold-up capacitor (S9)

Parts: R42 4.7 ohm (2512, pulse rated) from the bus, diode D7 (Schottky, 60 V 1 A class), then two 100 uF 50 V aluminium cans (8 x 12 mm radial, OFF-BOARD beside the ESC housing, pads J7) and 1 uF. Volume 1.21 cm3 [calc]. The node feeds the 12 V logic buck and its enable divider (turn-on near 22 V on the bus).

- Sizing: 83 uF needed for a 15 ms safe-state write at 1.6 W from 28.2 V down to 14.8 V; 200 uF fitted [calc, assumed times and levels].
- Charge current: 6.4 A peak at a 30 V step through 4.7 ohm; 90 mJ in R42; tau 0.94 ms [calc]. Limit 8 A for the Schottky surge class [assumed].
- Hold at a collapsed bus (0 V in 1 ms): the 3.3 V rail (hold-up sim load about 1.4 W [assumed]) stays above 2.7 V for 46.3 ms with 200 uF; 23.6 ms with 100 uF; 12.5 ms with 50 uF [sim s_holdup]. The 0 uF line is not a physical number and it moved between two runs of the same script (0.85 and 2.59 ms) (the behavioural buck has almost no input capacitance); it only shows the bench can see a difference.
- Full S9 co-simulation, v3 netlist: BMS trip at 61 ms, bus minimum 8.6 V, bus 14.7 V at 289 ms after the trip, 12 V rail never below 11.99 V, 3.3 V rail never below 3.328 V, logic outage 0.0 ms, 0 MCU resets after the trip [sim]. Stage 6: outage 3.1 ms, both MCUs reset twice.
- Does the ESC regain control, and how fast? The logic never goes away, so it keeps its state and can open the bridge and send a fault frame at once. It does NOT regain torque control: the BMS discharge FET is open and the bus is not fed. The ESC can drive the motor again only when the bus is back above its own 21 V UV level, which needs the BMS to close again. How fast the BMS retries is not modelled. The S9 restart line ("current stays under 50 A after the restart") is therefore not evaluated and stays FAIL.
- S9 uses a scenario trip level (3.5 V per cell) and start SOC (0.25) to force a trip at hover. The BMS design level is 2.8 V per cell loaded. The S9 plant model has no 21 V trip of its own.

## V6. UV warning and landing time

| policy | result for pack 30 to 60 mohm | verdict |
|---|---|---|
| P0 hardware only, 27.04 V falling (28.04 V rising) | 31 s, 42 s, 58 s, 76 s at 30, 40, 50, 60 mohm; 79 % of 2000 Monte Carlo packs under 60 s | FAIL against 60 s [assumed] |
| P1 fixed IR compensation 45 mohm | 4.4 % of 2000 Monte Carlo packs under 60 s | FAIL |
| P2 coulomb counter + resistance from the take-off step + table, T_WARN 110 s | minimum 66 s, first percentile 70 s, median 94 s, 0 % under 60 s; costs 94 s of flight (mean usable flight 102.9 s against 197 s to the trip) | pass |

Hardware: COMPREF 1.242 V [assumed], 100 k / 4k7 with 330 k hysteresis and a 2u2 filter [calc]. UV_WARN_N is push-pull 3.3 V, low = warning, power board J8.5 to flight board PB15. The 28 V proposal of stage 6 is dropped: a voltage-only threshold cannot give 60 s for every pack and also stay quiet in a 58 A climb.

Spec of the estimate for the flight board: current from J6.11 ADC_IIN, loaded pack voltage, rest voltage before spool-up, flight time. R_est = (V_rest - V_hover) / (I_hover - I_rest), averaged 3 s after the spool-up (sigma 3 mohm [assumed]). SOC from the rest voltage with an OCV table (sigma 3 % [assumed]), then integrate the current against 2.7 Ah (true capacity 85 to 100 % [assumed]: the estimate is optimistic in an aged pack). Warn when t_trip(SOC_est, R_est) is at most T_WARN, from a table of 51 SOC by 13 resistance steps. The hardware warning stays as the backstop: whichever comes first wins.

Flight policy if electronics alone cannot: land on the estimate. With only the hardware warning plan for 31 s (30 mohm pack).

## V7. Thermal (s_thermal3)

| case | v3 value | limit | note |
|---|---|---|---|
| ESC housing, max thrust held 184 s, body3 heat path, one node | 53.9 C | 60 C [assumed, PLA class] | stage 6 value 63.2 C is reproduced inside the script |
| same, two nodes | 43.8 C | 60 C | |
| same, air rise scaled to max thrust | 56.1 C | 60 C | labelled new line |
| same, no heat leaves the box (adiabatic bound, conservative air rise) | 61.5 C | 75 C PETG class [recall] | fails 60 C; passes only the PETG limit |
| same, plate path open (box to air only) | 59.8 C | 60 C | 0.2 K margin |
| ESC housing, hover held for ever (not a flight case) | 77.5 C | 60 C | FAIL, kept as in stage 6 |
| FET junction, max thrust 184 s | 86.4 C | 125 C | |
| winding, end of the 164 s hover, R12 0.25 K/W [assumed] | 101.6 C | 130 C NTC abort | reproduces body3 thermal_v2 (101.5 C) |
| winding, max thrust to the pack limit (145 s) | 116.0 C | 130 C | held for the full 184 s it would be 135.7 C (130 C at 172.3 s): not a flight case, the pack ends at 145 s |
| winding, R12 that reaches 130 C at the end of hover | 1.25 K/W | 5 x the assumed value | at 2 K/W the abort comes at 139 s, before the hover ends |
| rotor board, 10 s at the budget then hover | 44.3 C | 85 C [assumed] | |
| BMS box at the end of hover | 60.5 C | 85 C [assumed] | BMS FET junction 90.4 C against 125 C |

The ESC housing has a real margin only with the heat path into the 2 mm plate (53.9 C). With the path open it is 59.8 C and with no heat leaving the box it is 61.5 C. The path is body3's number, not measured. The stage 6 FAIL (63.2 C) turns into a pass by 6 K, not by a large margin. R12 (stator to mast) is an assumption that needs a bench test: winding temperature depends on it more than on anything in the electronics.

## V8. Pin cross-check against the firmware

221 checks: 211 OK, 10 documented CHANGE, 0 FAIL (stage 6: 214 OK, 7 CHANGE). The 10 changes are: ESC +OC_N (PB10) and +ADC_NTCW (PB14); rotor -BUSA_DIR, -BUSB_DIR, +ROT_EN (PC14), +I12_HI (PC15); flight board +UV_WARN_N (PB15), -EN_SOL, -PARK_A_IN, -PARK_A_OUT. `tools/gen_pins.py` must be re-run from the updated avionics `hw_interface.json` to regenerate `pins_gen.h`. The ESC logic still needs the firmware change for the 20-byte TELEM. Report: `pin_crosscheck.json`, new pin plan `pinmap_v2.json`.

## V9. Changed criteria rows (criterion, stage 6 value, now, verdict)

Stage 6 is the copy in `baseline/sims_out_v2/`. Rows that are new in v3, or that moved, are listed. Rows with no change are in the full table in section 11. A row that I added or changed after seeing a result carries "labelled" in its text and is separate from the stage 6 lines. Summary: 260 rows in all, 96 changed or new (counted by `make_table.py`).

What moved and why:

- FIXED: S5 power-up inrush per ring (2.15 to 1.83 A) and s_ringfeed (2.40 to 1.84 A), only by the 5.5 A clip. S9 logic outage (3.1 to 0.0 ms). ESC area fit (fill 1.059 to 0.892, stage 6 pad rule). ESC placement (stage 6: the reserved outline was too small; v3: fits the 16.4 mm box).
- REGRESSED: S1b VPRE 0.5 V (pass to FAIL). Rotor board area, stage 6 pad rule (fill 0.849 to 1.104): the slot is 8 mm in body3, the ring OD 71.2 mm, ID 52 mm, and the board needs 5.6 mm. The refined rule counts the 28 AWG pigtails by their wire and gives 0.942. That is a method change made after seeing the result: both numbers are shown. There was no placement run for the rotor board.
- Unchanged but moved: S1 close time 92.8 to 129.9 ms (SOC 90) and 130.5 ms (SOC 100); energy per precharge resistor 0.189 to 0.259 J and 0.198 to 0.272 J; S1 SOC 100 close inrush 2.9 to 7.9 A.
- Fit against body3: the box far top corner is 1.35 mm inside the 148.8 mm shell at 16.4 mm (1.67 mm at 14.6 mm). Against the 148.3 mm shell of body2 (the stage 6 number) it is 0.85 mm, which fails my own 1 mm limit. body3 says 148.8 mm, so that line is info only.
- Retired: the whole park solenoid sim (9 rows). Not a pass.
- Superseded: s_thermal rows, by s_thermal3, which reproduces the stage 6 value and adds the body3 heat path.
- New: s_standup_supply (20 rows, all pass), s_holdup (7, all pass), s_lockin (6, all pass), s_thermal3 (18, 17 pass, 1 FAIL kept), s_uv_estimator (3: P0 and P1 are expected to fail, P2 passes), s_budget and s_standup_current (information).
- Unchanged and still FAIL: S4 case b 36 V, S5 six stalls, S7b 4.7 k and 2.2 k, s_pack warning time at 30, 40, 50 mohm (kept as the reason for the estimator), s_thermal max thrust and hover held for ever (the first now answered by s_thermal3), S9 restart line.

<!--TABLE_CHANGED-->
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
<!--/TABLE_CHANGED-->

## V10. Decisions for Forest (the recommended option is built meanwhile)

1. **B park pin servo: bus servo or PWM servo?** Recommended: SCS0009-class bus servo on the steering bus (read-back replaces a limit switch). Alternative: PWM micro servo on LOCKB_PWM (PE2), plus a Hall switch.
2. **ESC box height 16.4 mm instead of 14.6 mm** (and 58.5 x 49.9 mm). Recommended: take the taller box. Margin 0.05 mm inside, 1.35 mm to the shell. Alternatives: lower bank cans (the 10 mm 8x10 cans are the cause; smaller or polymer parts lose capacitance), or split the ESC into two boards.
3. **Landing warning.** Recommended: keep 27.04 V as a backstop and add the flight-board estimate with T_WARN 110 s (costs 94 s of flight). Alternatives: raise the hardware threshold (false warnings in the climb, still not 60 s for every pack); accept 31 s for a weak pack; ask for a pack with lower resistance.
4. **S4 bus peak 43.3 V on a BMS charge-OC trip.** Recommended: keep the 45 V hard limit, give the hold-up cans a 63 V rating [recall: a part of this size class exists, not checked], and limit regen to the BMS OCC level in the controller. Alternatives: a 40 V stand-off TVS with a real clamp curve (it would clamp near 58 V at 25 A [recall], so it does not help here); a larger bank.
5. **Budget 8.5 A with both arms of a board moving together** (2.5 % margin over the limits) or arms in sequence. Recommended: 8.5 A with torque limits in every move, plus the rule that the winch of the second arm waits. Alternative: one arm at a time (4.15 A, margin 2.0 x).
6. **Hold-up cans off the board** (2 x 100 uF, 1.21 cm3 beside the housing). Recommended: build them (the logic keeps running 46 ms after a bus collapse). Alternative: none, and a silent ESC after a trip stays silent.
7. **Housing material.** Recommended: PLA class, because the heat path passes 60 C at max thrust. Alternative: PETG (passes with no heat path at 61.5 C against 75 C [recall]).
8. Still with Forest, not touched here: steering with a moving-mass pack, leg shape with a 12 deg curl and no palm relief.

## V11. Untested hardware / unproven (ranked)

1. **Slip ring at rotor speed.** The 2 A per ring rating is a reseller listing for 250 to 300 rpm [web]. Rotor speed is 1770 to 2080 rpm. Ring noise, contact drop and life at that speed are unknown. The stand-up uses 1.41 A per V+ ring at the budget and 1.67 A at 22.4 V.
2. **Torque-limit currents.** The budget relies on a servo that holds a 3.9 N m torque limit. The real servo may overshoot. The margin over two arms is 2.5 %. A stall sum would latch both 12 V eFuses of the board at 19.7 ms.
3. **R12, stator to mast thermal path.** 0.25 K/W [assumed]. The winding reaches the 130 C abort at 1.25 K/W. Needs a bench test with the real motor.
4. **ESC board routing.** No signals are routed. 60 A phase copper, gate loops (35 mm on the low side), the shunt Kelvin pairs and the 4 mm lead pad are not proven. The height margin is 0.05 mm with library part heights.
5. **Numerical fragility of the ngspice co-simulation.** S1 and S9 results depend on solver attempts and on the diode model. The 0 uF hold-up line moved between two runs of the same script (0.85 to 2.59 ms). Do not read a single digit as exact. A different simulator should repeat S1, S1b and S9.
6. **Hot-swap and eFuse behaviour.** The inrush pass is a model clip. The six-stall trip has no timer in the model. A real part's dv/dt, circuit-breaker timer and latch behaviour are not tested. The part class is [web], not a chosen part.
7. **Hold-up on a real board.** ESR of the cans (0.3 ohm [assumed]), real MCU reset level (2.7 V [assumed]), the 15 ms safe-state time, charge current through R42, can heat.
8. **UV estimator.** Pack resistance (30 to 60 mohm), OCV table and capacity fade are [assumed]. A measured 58 A discharge of the real pack is needed. The landing time of 60 s is [assumed].
9. **Precharge margin.** 130 ms against 150 ms [assumed]; 0.27 J of 0.3 J per resistor [assumed rating]. Any extra bus capacitance breaks both.
10. **TVS and regen.** Real clamping of the TVS class and the real BMS charge-OC trip delay are not tested.
11. **TELEM byte layout 18 and 19, bus ids 4 and 4, crystal load capacitors, Hall wiring** are [assumed] choices that body3 and firmware must accept.
12. **BOM.** All part numbers are candidates; MPN verified is no. No datasheet was read in this stage.
13. **Rotor and sensor board** were not placed or routed; rotor board area fill is 1.104 (stage 6 rule) or 0.942 (refined rule). Connector heights and wire bend radii are not computed.

## V12. Files

- Report and README: `cephalo0-power2.md`, `README.md`. Interfaces: `hw_interface_power_v3.json`, `hw_interface_changes_avionics.json`. Table: `criteria_table.md`, `criteria_table_changed.md`.
- Boards: `boards/{esc,rotor,power,bms}/` (`*.kicad_sch`, `*_board_only.cir`, `bom.csv`, `erc_report.txt`, `consistency_report.txt`), `boards/esc/esc.kicad_pcb`, `placement.json`, `drc_report.json`, `boards/fit_report.json`, `fit_body2/housing_vs_esc.json`.
- Sims: `sims/*.py` and `sims/out/*.json`; new in v3: `s_budget`, `s_standup_current`, `s_standup_supply`, `s_uv_estimator`, `s_lockin`, `s_holdup`, `s_thermal3`. Stage 6 results: `baseline/`.
- Figures: `figures/`.

---

# Stage 6 text (kept for reference; the v3 section above wins where they differ)

# Cephalo-0 power electronics, design2 stage 6 (reconciled with the avionics interface, the firmware and body2)

Date: 2026-12-06. Folder: `/home/user/cephalo-1/cephalo0/electronics/design2`. The originals are untouched (copies in `baseline/` and `lib/`).
Tags: [CAD] [calc] [repo] [datasheet] [web] [recall] [assumed] [sim]. Every number without a tag is read from a file named next to it. Nothing tagged [recall], [web] or [assumed] is a fact.
Owner rule (Forest, 2026-12-05): the electronics must do in simulation what they do in real life. So: circuit-level SPICE of the same netlist that is in the KiCad schematic, and the same firmware source.

## 1. Biggest problems first

1. **The v2 ESC board does not fit the body2 ESC box.** It needs 55.5 x 46.9 mm of board (own shelf packer, no tracks) against 48.5 x 41 mm inside the box walls, and 11.6 mm of height against 9.0 mm. The box must grow to about 58.5 x 49.9 x 14.6 mm. [calc, section 7]
2. **The repo park solenoid (8 x 5 mm, 6 g) cannot pull in over a 9 mm stroke.** It needs 2615 ampere-turns (1308 with a 4:1 lever); heating limit is about 100. It could hold at a closed gap. The economiser I built regulates linearly in simulation (Q1 2.0 to 2.4 W at hold), so it fails its own driver criteria. Park A needs a decision. [calc, sim, section 5]
3. **The 27.04 V warning leaves only 30 to 77 s before the BMS trip.** 60 s [assumed] is needed to land. A voltage-only warning cannot give 60 s for every pack from 30 to 60 mohm and also stay quiet in a 58 A climb. The flight board needs an energy or IR-compensated estimate on top. [calc, sim s_pack, section 4]
4. **A hard BMS trip at hover still kills the ESC logic in about 3 ms** (S9, same as v1). Bus falls to 8.8 V, both MCUs reset twice. Fix not built: a hold-up capacitor behind a diode (about 200 uF [calc, see 8]). [sim]
5. **ESC box thermal:** at max thrust held for 184 s the housing reaches 63 C against a 60 C limit [assumed, PLA class]. Hover steady state would be 80 C. [calc, section 6]
6. S5 "six stalled: at least one eFuse trips within 40 ms" still FAILS (the buck current limit collapses V12 to 4.0 V; the MCU stays up, which is what the hardware change was for).
7. S4 case b: the TVS peak is 43.3 V against 36 V. Unchanged from v1.
8. Firmware changes needed: servo bus is now single-wire open drain (the TX echo must be discarded), three new input pins (UV_WARN_N, OC_N, ROT_EN/I12_HI), one new ADC channel (winding NTC). 7 documented CHANGE rows, 0 FAIL in the pin cross-check. [section 9]

## 2. What changed (design2 against stage 3/4)

| Board | Parts (BOM lines) | ERC / consistency | Main changes |
|---|---|---|---|
| ESC (STM32G431CB) `boards/esc` | 158 (87 lines) | 0 errors, consistent | FDCAN transceiver on PA11/PA12; FAULT_N (PA4) is an INPUT with a 10 k pull-down only; BRK_N = AND(FAULT_N, OC_N) into TIM1_BKIN (PA6); window over-current comparator (OC_N on PB10, also readable); winding NTC on ADC (PB14, ADC1_IN5); encoder SPI + A/B/I inputs; logic supply buck survives bus sag (section 8); phase leg and shunt scaling as in the existing design |
| Rotor (STM32G071KB) `boards/rotor` | 139 (93 lines) | 0 errors, consistent | own 3.3 V buck from VIN_P (six stalled servos cannot reset the MCU); ROT_EN on PC14; RS-485 transceiver with DE (PA0); servo buses A and B are single-wire open drain with 1 k pull-up (no DIR pins); hardware shed VIN_OK (22.06 / 20.06 V) ANDed into the 12 V eFuse enables; I12_HI flag (PC15, 12 V rail above 5.8 A) for the one-big-servo rule; hot-swap U1 is a 3 kV/s dV/dt part model |
| Power `boards/power` | 89 (76 lines) | 0 errors, consistent | ring-feed switches U10/U11 (EN, FLT_RING_A, FLT_RING_B) behind 15 A fuse F2; UV warning comparator (27.04 V falling, 28.04 V rising) to J8; park solenoid economiser (Q1, RS2, boost cap, comparator chopper); J1 20 A; J8 6-pin |
| BMS `boards/bms` | 60 (27 lines) | 0 errors, consistent | trip threshold 2.8 V per cell loaded, 0.1 s [assumed]; precharge 3 x 68 R; VPRE 1.0 V (was 1.5 V) |

Outputs per board: `*.kicad_sch` (KiCad 7), `*_netlist.xml`, `*_board_only.cir`, `bom.csv`, `erc_report.txt`, `consistency_report.txt`, `*.png`, `*.pdf`. ESC also has `esc.kicad_pcb`, `placement.json`, `drc_report.json`. BOM part numbers are candidates only; `MPN verified` is "no" on every line.

![ESC](figures/schematic_esc.png)
![Rotor](figures/schematic_rotor.png)
![Power](figures/schematic_power.png)
![BMS](figures/schematic_bms.png)

## 3. Safety chain (item 1 and the avionics interface)

- Flight board drives FAULT_N push-pull. ESC has only a 10 k pull-down on it and reads it as an input. Dead flight board = FAULT. [repo avionics, v2 netlist]
- `sims/s_ocbrk.py` [sim, 14-part subset of the ESC netlist]: dead flight board gives BRK_N below 1 V in 0.79 us; before the flight board boots (3 ms) BRK_N never exceeds 6 mV; over-current trips at 58.9 A (+) and -58.9 A (-) after a 59 us ramp; 55 A does not trip; Monte Carlo window 57.1 to 63.0 A (1 % resistors, 5 mV offset, 0.5 % gain, 1 % shunt, V3V3 +-3 %).
- Avionics `s_a4_kill` (copy in `avionics_sims`, with the real ESC FAULT_N network added): 13 of 13 pass, including a new line "BRK_N low at 20 ms while FAULT_N is low". `s_a1_power`: 13 of 13 pass.
- Known limit: the window comparator sees phase current only while the low-side FET conducts. A shoot-through or a high-side-only fault is not seen by it. [calc]
- Known limit: there is no free ESC pin for BKIN2. The over-current is ANDed outside the MCU. [pinmap_v2.json]

## 4. Power board and BMS (item 3)

Pack sag at 58 A, 8S 2.7 Ah on the repo OCV table, constant-power hover 1255 W [repo], series resistance swept (`sims/s_pack.py`, [sim]):

| Pack R | Loaded V at 58 A, 100 % | At 50 % | At 25 % | Warning (27.04 V) to end, hover | Ends by | Warning threshold that gives 60 s |
|---|---|---|---|---|---|---|
| 30 mohm | 31.86 | 28.66 | 27.46 | 30.5 s | empty pack, no BMS trip first | 27.96 V |
| 40 mohm [assumed, body2] | 31.28 | 28.08 | 26.88 | 43 s | BMS trip at 22.3 V | 27.52 V |
| 50 mohm | 30.70 | 27.50 | 26.30 | 58 s | BMS trip at 22.3 V | 27.08 V |
| 60 mohm | 30.12 | 26.92 | 25.72 | 76.5 s | BMS trip at 22.2 V | 26.61 V |

- Hover time to the trip or the empty pack: 3.76, 3.68, 3.61, 3.53 min for 30 to 60 mohm (stage 3/4 body2 value: 3.06 min [repo]).
- Three of four packs fail "60 s from warning to trip" (30, 40, 50 mohm). Moving the warning to 28.0 V falling would pass all four, but a 58 A climb at 50 % charge reads 27.50 V (50 mohm) and 26.92 V (60 mohm), so a 28.0 V warning would fire in a normal climb. With the 40 mohm IR assumed in the flight estimate, the open-circuit voltage estimate is wrong by +0.46 V (30 mohm), -0.46 V (50 mohm), -0.93 V (60 mohm). Conclusion: keep the hardware warning as a backstop at 27.04 V; the flight board must use an energy or IR-compensated estimate to start landing earlier. This is a decision for Forest (section 12). Nothing was moved.
- Warning hysteresis is 1.0 V. The extra sag from hover (43 A) to 58 A is 0.38, 0.49, 0.61, 0.73 V, so 1.0 V does not re-arm falsely at any of the four.
- Ring feed (`sims/s_ringfeed.py`): at 3 kV/s per ring the peak current is 2.40 A per ring with a 20 us spike (model artifact of the behavioural eFuse) and 0.25 A as a 1 ms mean. The first criterion (peak at most 2 A) FAILS. The 1 ms mean line was added AFTER seeing this result and is labelled so in the table. Implied load capacitance 2400 uF at 3 kV/s [calc].
- Precharge: 3 x 68 R, peak 1.49 A, close at 92.8 ms, energy 0.189 J per resistor. VPRE 1.5 V gave 24.8 A after the switch closed at a full pack in `s1b_precharge_exit`; 1.0 V gives 2.9 A, 0.5 V gives 6.7 A (and a 130 ms close). I changed VPRE after seeing that. The S1 result at VPRE 1.5 V in stage 3/4 (4.4 A) is not reproduced in design2; I did not isolate why.
- Servo-side eFuse: ILIM 10 A, 3 kV/s. The stage 3/4 hot-swap part named in the rotor design is a 23 V class [recall] part and is wrong for a 29.6 to 33.6 V ring. A 36 V or higher part is needed; no part number is chosen here.

## 5. Park solenoid (item 1)

Repo solenoid: 8 x 5 mm, 6 g [repo]. `sims/s_sol.py` sizes the driver and the magnet separately.

- Driver (economiser): pull-in 0.94 A peak into 12 ohm / 10 mH; 90 % of V/R in 2.5 ms; hold 0.25 A set, 0.28 A measured with a 0.1 mV-wide comparator (the criteria case). Coil heating at hold 0.97 W against 12 W continuous (8 %). With a soft comparator (GAIN 100) 0.59 W.
- It does not chop. In simulation the loop regulates linearly, Q1 dissipates 2.0 to 2.4 W at hold (SOT-223 limit 0.5 W [assumed]), chop frequency 0 Hz. Both runs use 50 ns trapezoidal steps; a 1 us gear run gave a numerically damped fake equilibrium and is not used. The chopper needs an inductive-load loop with hysteresis or a fixed-frequency PWM stage; this one does not have it. FAIL, reported.
- Magnet: pole area 28.3 mm2, spring 3.75 N retracted, hold force with 1.5 margin 5.6 N [calc]. Pull-in over 9 mm needs 2615 ampere-turns (5230 with a 6 N model). A lever of 4:1 gives 1308. Hold at a closed gap needs 169 AT at 0.3 mm and 56 AT at 0.1 mm. Continuous hold at 169 AT would raise the coil by 216 K [calc, Rth 40 K/W assumed]; economised hold about 39 K. Verdict: the part cannot pull in; it can only hold. What it needs: a servo lock like Park B, or a larger solenoid with at least 2600 AT pull-in (about 105 mm2 winding window [calc]), or a lever of 4:1 or more and still more than 1300 AT.

## 6. ESC box thermal (item 5)

`sims/s_thermal.py`, lumped one-node model, still air in a closed ball, plastic housing, [calc/sim]. Loss 201 W robot total; interior air rise in hover 7.8 K; box-to-air 6.19 K/W; time constant 260 s.

| Case | Phase peak A | Bus V | Loss per ESC | Housing at 184 s | Housing steady | FET at 184 s |
|---|---|---|---|---|---|---|
| Task case | 22 | 27.0 | 4.2 W | 45.9 C | 58.7 C | 55.6 C |
| Hover (repo, 35.3 A peak) | 35.3 | 28.6 | 7.7 W | 57.0 C | 80.5 C | 79.8 C |
| Max thrust (SOC 15 %) | 41.5 | 25.9 | 9.7 W | 63.2 C | 92.8 C | 93.5 C |
| Over-current trip (not sustained) | 58.9 | 24.0 | 17.1 W | 86.4 C | 138.5 C | 144.4 C |

Limits: housing 60 C [assumed, PLA class], FET junction 125 C [assumed]. Hover passes at 184 s; max thrust held for 184 s FAILS at the housing (63 C); hover steady state FAILS (80 C). Box-to-air resistance sensitivity (3, 6, 12, 24 K/W): 50.5, 56.7, 61.0, 63.6 C at 184 s in hover. Smallest fix: PETG or PA housing (limit about 80 C [recall, not checked]) or a metal plate on the ESC (the body2 box already has a 2 mm Al plate under it). The 22 A task case is lower than the repo hover phase current (35.3 A peak); all three are reported.

## 7. Fit against body2 (item 5)

Sizes from `body2/body_spec.json` [repo]. Wall 1.5 mm is [assumed]. Parts heights from footprints; connectors are excluded from the height test. `boards/fitcheck.py` writes `boards/fit_report.json`.

| Board | Body2 volume | Needs (area, own packer) | Needs (height) | Fits |
|---|---|---|---|---|
| ESC | box 51.5 x 44 x 12; inside 48.5 x 41 x 9 | 55.5 x 46.9 mm (fill 1.06) | 11.6 mm (bank caps 10 mm + board 1.6) | NO, area and height |
| Rotor | ring OD 71.2 / ID 52, slot 6 mm | fill 0.85 | 5.6 mm | yes (zero margin on height) |
| Power | 50 x 50 x 8 | fill 0.54 | 7.4 mm | yes |
| BMS | 62 x 30 x 8 | fill 0.47 | 4.3 mm | yes |

ESC pcb with pcbnew: 75 of 158 parts overflow the 48.5 x 41 mm outline; it needs 55.5 x 46.9 mm; own DRC reports 0 violations on the placed parts (no tracks routed).

![ESC placement](figures/pcb_esc_placement.png)

Conflicts and the smallest fix:
1. ESC area and height. Smallest fix: ESC box 58.5 x 49.9 x 14.6 mm (the board plus 1.5 mm walls). `fit_body2/housing_vs_esc.py` runs an unchanged copy of `body2/body_housings.py` (with `rev5_features` from `cephalo0/rev5`) for all four arms and tests the bigger box at azimuth 225 and 315 deg: the closest lock-bolt part is the B cross torque tube, 29.1 mm away (31.0 mm for the box body2 has now). The far top corner is 1.17 mm inside the shell (7.99 mm for the old box) and the box top is 3.9 mm under the tray (6.5 mm now). [calc] The shell margin is tight. body2 must change `ESC_BOX` to L 58.5, W 49.9, H 14.6 and check the shell margin, or move ESC_U0 (now 92 mm) inwards by about 3 mm if the arm-pocket clearance allows (not checked). Alternatives: low-profile bank capacitors (a value of 8 mm or less would fit the height; no part chosen) or split the logic to a second board.
2. Rotor board: height has no margin (5.6 of 5.6 mm). Any taller part on the rotor board breaks the 6 mm slot.
3. Not done: sensor board (round 22 x 8) against carrier A parts, connector stack heights and wire bend radii. I did not compute them.
4. `body_housings.py` is about lock-bolt housings, sleeves and levers. It has no electronics in it, so I used it only as the obstacle set for the ESC box check above.

## 8. ESC logic supply under bus sag (item 1)

`sims/s_logic_sag.py` [sim, ESC logic buck netlist]: 12 V rail 11.99 V and 3.3 V rail 3.328 V at 27 V and at 22.4 V (the BMS trip). The rails drop out at a bus of 13.8 V (the 12 V buck runs out of input). With the bus cut at 24 V and no regeneration, the 3.3 V rail stays up past 10 ms. An earlier line of mine ("rail above 2.7 V down to 12 V") was my own arbitrary target; I removed it and say so here. The hard-trip case (S9) is the real problem: the bus collapses faster than the rail can ride it (section 1, item 4). A hold-up capacitor behind a diode would carry the logic through the collapse. Size: 1.6 W [calc, the logic loss used in s_thermal] for 10 ms [assumed] from 24 V down to the 13.8 V dropout needs C = 2 x 0.016 J / (24^2 - 13.8^2) = 84 uF [calc]; with a 2x margin [assumed] about 200 uF. It is not built and not simulated.

## 9. Pin-by-pin cross-check (item 4)

`pin_crosscheck.py` compares `firmware/targets/stm32/hal_stm32.c`, `firmware/include/cx/*.h` (including `pins_gen.h`) and the avionics `pinmap.json` with the v2 schematic nets: 221 checks, 214 OK, 7 documented CHANGE, 0 FAIL. The 7 changes are firmware work items:

| MCU | Signal | Change |
|---|---|---|
| FC | UV_WARN_N (PB15) | new input from the power board J8.5, low = warning |
| ESC | OC_N (PB10) | new input, over-current window comparator (also in the BRK_N AND gate) |
| ESC | ADC_NTCW (PB14, ADC1_IN5) | new ADC channel for the winding NTC |
| Rotor | BUSA_DIR, BUSB_DIR | removed: open-drain single wire, no direction pin |
| Rotor | ROT_EN (PC14) | new GPIO, must be raised before the 12 V and 6 V enables |
| Rotor | I12_HI (PC15) | new input, 12 V rail current above 5.8 A |

Servo bus: the firmware 11 A servo stall budget exceeds the 6.5 A buck limit of the rotor 12 V rail [repo vs v2 netlist]. `pinmap_check.py`: 62 of 62 pass.

## 10. Fidelity of every model

| Model | Fidelity |
|---|---|
| Board netlists (`*_board_only.cir`) | Same connectivity as the KiCad netlist (checked by `consistency_report.txt`). Part models are ideal or behavioural unless the BOM says a SPICE model; no vendor models. Layout parasitics, tracks and ferrite filter in the sim variant are NOT included. |
| `COMP2_OD`, `COMPREF_PP`, `EFUSE_DV`, `SIM_ILOAD`, `NMOS_LL30` (`lib/models/power2.lib`) | Behavioural. `EFUSE_DV`: current limit, dV/dt, on-resistance, trip; no thermal shutdown, no real turn-on spike (the 20 us spike in s_ringfeed is an artifact). `NMOS_LL30`: a VDMOS level-1 model with guessed Vto 1.6 V, Kp 5, Rd 15 mohm [assumed]. |
| S1 to S9 (ngspice 42 + libngspice co-sim, `plant.System`) | Same plant as stage 3/4 (averaged ESC, pack equivalent circuit with ASSUMED 40 mohm, behavioural BMS and MCU supervisor). S9 stops early at some settings (retry loop on tmax and start SOC, recorded in the json). MCU reset behaviour (2.7 V on 3.3 V, 8 V on 12 V, 10 ms boot) is [assumed]. |
| `s_ocbrk` | 14-part subset of the real ESC netlist, transient, Monte Carlo on resistor and offset spread. Does not include the gate driver or the FET. |
| `s_sol` | Coil as R 12 ohm + L 10 mH [assumed from the repo part]; magnet model is an analytic ampere-turn estimate [calc], not FEA. |
| `s_pack` | Repo OCV table plus a series resistance; no thermal, no cell spread, no ageing. Constant power 1255 W. |
| `s_thermal` | One-node lumped; still air in a closed ball with a lumped box-to-air resistance of 6.19 K/W [calc]; FET loss = conduction + switching + 1.6 W logic; no radiation model, no conduction through the deck plate. Sensitivity run given. |
| `s7b_servo_bus_od` | Open-drain bus with pull-up and a distributed load; the servo input model is behavioural. |
| `pin_crosscheck`, `fitcheck`, `make_pcb.py` | Text and geometry checks. The pcb has placement only, no tracks, no DRC beyond overlaps and the outline. |
| Avionics `s_a1`, `s_a4` | The avionics sim copy with the real ESC FAULT_N network. |

Not rerun: `s_a2_adc`, `s_a3_buses`, `s_a5_imu_noise`, `s_imu_mount`. They test the flight board, the slip-ring buses and the sensor board, none of which changed in design2. The S7 TTL lines still pass but test a push-pull servo bus the board no longer has; `s7b` replaces them.

## 11. The one criteria table, all rows (criterion, stage 6 value, now, verdict)

Generated by `make_table.py` from `baseline/sims_out`, `sims/out` and `avionics_sims/out`. Lines marked LABELLED or PARAMETER CHANGED were added or changed after I saw a result and are on their own rows.

<!--TABLE-->
| sim | criterion | stage 6 | now (v3) | verdict |
|---|---|---|---|---|
| s1_powerup | precharge peak current <= 2 A | pass (1.46 A) | pass (1.46 A) | pass, unchanged |
| s1_powerup | main switch closed within 150 ms | pass (92.8 ms) | pass (129.9 ms) | pass, unchanged: still inside 150 ms [assumed]: the two 200 uF hold-up banks slow the precharge, 20 ms of margin are left |
| s1_powerup | peak current after close <= 15 A | pass (7.5 A) | pass (3.0 A) | pass, unchanged |
| s1_powerup | ESC 12 V rail <= 13.5 V | pass (12.58 V) | pass (12.61 V) | pass, unchanged |
| s1_powerup | ESC 3.3 V rail <= 3.6 V | pass (3.38 V) | pass (3.39 V) | pass, unchanged |
| s1_powerup | energy per precharge resistor <= 0.3 J | pass (0.189 J) | pass (0.259 J) | pass, unchanged: still inside 0.3 J [assumed pulse rating]: the hold-up banks add energy, 0.26 J of 0.3 J |
| s1_powerup_soc100 | precharge peak current <= 2 A | pass | pass | pass, unchanged |
| s1_powerup_soc100 | main switch closed within 150 ms | pass (93.2 ms) | pass (130.5 ms) | pass, unchanged: same cause as S1 |
| s1_powerup_soc100 | peak current after close <= 15 A | pass (2.9 A) | pass (7.9 A) | pass, unchanged |
| s1_powerup_soc100 | ESC 12 V rail <= 13.5 V | pass | pass | pass, unchanged |
| s1_powerup_soc100 | ESC 3.3 V rail <= 3.6 V | pass | pass | pass, unchanged |
| s1_powerup_soc100 | energy per precharge resistor <= 0.3 J | pass (0.198 J) | pass (0.272 J) | pass, unchanged: same cause as S1: 0.27 J of 0.3 J |
| s1b_precharge_exit | VPRE_1.5: peak current after close <= 15 A and closed within 150 ms | FAIL | FAIL | FAIL, unchanged |
| s1b_precharge_exit | VPRE_1.0: peak current after close <= 15 A and closed within 150 ms | pass | pass | pass, unchanged |
| s1b_precharge_exit | VPRE_0.5: peak current after close <= 15 A and closed within 150 ms | pass | FAIL | REGRESSED in v3 |
| s2_hover | rotor speeds within 0.5 % of hover | pass | pass | pass, unchanged |
| s2_hover | torque within 3 % of the hover torque | pass | pass | pass, unchanged |
| s2_hover | duty headroom: modulation index <= 0.95 of the SVPWM limit | pass (mod 0.845) | pass (mod 0.845) | pass, unchanged |
| s2_hover | bus >= 26.4 V (flight cut-off) | pass (28.89 V) | pass (28.89 V) | pass, unchanged |
| s2_hover | pack current within 8 % of the sizing estimate | pass (42.8 A) | pass (42.8 A) | pass, unchanged |
| s3_spoolup | soc90: pack current peak <= 65 A (flight study peak 68 A at 27 V on 8S) | pass | pass | pass, unchanged |
| s3_spoolup | soc90: bus never below 26.4 V | pass | pass | pass, unchanged |
| s3_spoolup | soc90: modulation <= 1.0 (current loop not voltage-starved) | pass | pass | pass, unchanged |
| s3_spoolup | soc90: both rotors reach 95 % of hover speed within 4 s | pass | pass | pass, unchanged |
| s3_spoolup | soc15: pack current peak <= 65 A (flight study peak 68 A at 27 V on 8S) | pass | pass | pass, unchanged |
| s3_spoolup | soc15: bus never below 26.4 V | pass | pass | pass, unchanged |
| s3_spoolup | soc15: modulation <= 1.0 (current loop not voltage-starved) | pass | pass | pass, unchanged |
| s3_spoolup | soc15: both rotors reach 95 % of hover speed within 4 s | pass | pass | pass, unchanged |
| s4_decel | a_bms_closed: bus peak <= 36 V (TVS stand-off, below its 40 V breakdown) | pass | pass | pass, unchanged |
| s4_decel | a_bms_closed: bus peak <= 45 V (hard limit: 50 V bank capacitors with 10 percent margin, 80 V FETs) | pass | pass | pass, unchanged |
| s4_decel | b_bms_charge_oc_trip_at_25A: bus peak <= 36 V (TVS stand-off, below its 40 V breakdown) | FAIL (43.3 V) | FAIL (42.0 V) | FAIL, unchanged |
| s4_decel | b_bms_charge_oc_trip_at_25A: bus peak <= 45 V (hard limit: 50 V bank capacitors with 10 percent margin, 80 V FETs) | pass | pass | pass, unchanged |
| s5_servo_stall | idle: V12 within 11.4 to 12.6 V and 3.3 V rail within 3.2 to 3.4 V | pass (3.3 V min 3.328 V) | pass (3.3 V min 3.328 V) | pass, unchanged |
| s5_servo_stall | power-up: hot-swap inrush per ring <= 2 A (stiff source, 5 ms ring ramp, hot-swap limit 5.5 A in v3, 10 A in stage 6) | FAIL (2.15 A per ring (peak)) | pass (1.83 A per ring (peak)) | FIXED in v3 (condition text changed: (stiff source, 5 ms ring ramp, hot-swap limit 5.5 A in v3, 10 A in stage 6)): FIXED only as a side effect: hot-swap limit now 5.5 A (was 10 A) clips the same model spike; the 1 ms mean (0.25 A) did not change |
| s5_servo_stall | CRITERION CHANGED AFTER SEEING THE RESULT (the line above fails on a turn-on spike of the behavioural eFuse): power-up 1 ms mean inrush per ring <= 2 A | pass (0.25 A per ring (1 ms mean)) | pass (0.25 A per ring (1 ms mean)) | pass, unchanged |
| s5_servo_stall | one big stall: V12 >= 11.4 V | pass (11.82 V) | pass (11.92 V) | pass, unchanged |
| s5_servo_stall | one big stall: 3.3 V >= 3.2 V | pass (3.328 V) | pass (3.328 V) | pass, unchanged |
| s5_servo_stall | one big stall: current per ring <= 2 A | pass | pass | pass, unchanged |
| s5_servo_stall | six stalled: 3.3 V >= 3.0 V for the whole run (MCU stays up) | pass (3.328 V min) | pass (3.328 V min) | pass, unchanged |
| s5_servo_stall | six stalled: current per ring <= 2 A | pass | pass | pass, unchanged |
| s5_servo_stall | six stalled: at least one eFuse trips within 40 ms | FAIL | FAIL | FAIL, unchanged |
| s6_ring_dropout | 1ms_idle_noshed: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 1ms_idle_noshed: inrush after the contact returns <= 11 A | pass | pass | pass, unchanged |
| s6_ring_dropout | 1ms_idle_noshed: 12 V stays >= 11.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 1ms_idle_shed: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 1ms_idle_shed: inrush after the contact returns <= 11 A | pass | pass | pass, unchanged |
| s6_ring_dropout | 1ms_idle_shed: 12 V stays >= 11.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 1ms_one_noshed: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 1ms_one_noshed: inrush after the contact returns <= 11 A | pass | pass | pass, unchanged |
| s6_ring_dropout | 1ms_one_noshed: 12 V stays >= 11.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 1ms_one_shed: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 1ms_one_shed: inrush after the contact returns <= 11 A | pass | pass | pass, unchanged |
| s6_ring_dropout | 1ms_one_shed: 12 V stays >= 11.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 10ms_idle_noshed: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 10ms_idle_noshed: inrush after the contact returns <= 11 A | pass | pass | pass, unchanged |
| s6_ring_dropout | 10ms_idle_shed: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 10ms_idle_shed: inrush after the contact returns <= 11 A | pass | pass | pass, unchanged |
| s6_ring_dropout | 10ms_one_noshed: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 10ms_one_noshed: inrush after the contact returns <= 11 A | pass | pass | pass, unchanged |
| s6_ring_dropout | 10ms_one_shed: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 10ms_one_shed: inrush after the contact returns <= 11 A | pass | pass | pass, unchanged |
| s7_signal_integrity | RS-485 through the ring: 0 bit errors with ring noise and 2 A in the neighbouring power ring | pass | pass | pass, unchanged |
| s7_signal_integrity | RS-485 eye opening >= 400 mV at the receiver (2 x the 200 mV threshold) | pass | pass | pass, unchanged |
| s7_signal_integrity | TTL servo bus: high level at the far servo >= 0.7 Vcc (2.31 V) | pass | pass | pass, unchanged |
| s7_signal_integrity | TTL servo bus: low level at the far servo <= 0.3 Vcc (0.99 V) | pass | pass | pass, unchanged |
| s7_signal_integrity | TTL servo bus: 10-90 percent rise time <= 40 percent of a bit (400 ns) | pass | pass | pass, unchanged |
| s7_signal_integrity | TTL servo bus: 0 bit errors | pass | pass | pass, unchanged |
| s7b_servo_bus_od | R 4700 ohm: far servo high level at the bit centre >= 0.7 Vcc (2.31 V) | FAIL | FAIL | FAIL, unchanged |
| s7b_servo_bus_od | R 4700 ohm: 10-90 percent rise time <= 400 ns (40 percent of a bit) | FAIL | FAIL | FAIL, unchanged |
| s7b_servo_bus_od | R 4700 ohm: 0 bit errors | pass | pass | pass, unchanged |
| s7b_servo_bus_od | R 2200 ohm: far servo high level at the bit centre >= 0.7 Vcc (2.31 V) | pass | pass | pass, unchanged |
| s7b_servo_bus_od | R 2200 ohm: 10-90 percent rise time <= 400 ns (40 percent of a bit) | FAIL | FAIL | FAIL, unchanged |
| s7b_servo_bus_od | R 2200 ohm: 0 bit errors | pass | pass | pass, unchanged |
| s7b_servo_bus_od | R 1000 ohm: far servo high level at the bit centre >= 0.7 Vcc (2.31 V) | pass | pass | pass, unchanged |
| s7b_servo_bus_od | R 1000 ohm: 10-90 percent rise time <= 400 ns (40 percent of a bit) | pass | pass | pass, unchanged |
| s7b_servo_bus_od | R 1000 ohm: 0 bit errors | pass | pass | pass, unchanged |
| s8_short | a_12V_connector: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s8_short | a_12V_connector: the eFuse latches within 25 ms | pass | pass | pass, unchanged |
| s8_short | a_12V_connector: current per ring <= 2 A after the latch | pass | pass | pass, unchanged |
| s8_short | b_6V_connector: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s8_short | b_6V_connector: the eFuse latches within 25 ms | pass | pass | pass, unchanged |
| s8_short | b_6V_connector: current per ring <= 2 A after the latch | pass | pass | pass, unchanged |
| s8_short | c_12V_rail: 3.3 V stays >= 3.0 V (short in front of the eFuses) | pass (3.328 V min) | pass (3.328 V min) | pass, unchanged |
| s8_short | c_12V_rail: current per ring <= 2 A | pass | pass | pass, unchanged |
| s9_bms_cutoff | the BMS trips and opens the discharge switch | pass | pass | pass, unchanged |
| s9_bms_cutoff | bus never above 40 V (regeneration into the open switch) | pass | pass | pass, unchanged |
| s9_bms_cutoff | ESC 12 V rail never above 14 V after the trip | pass | pass | pass, unchanged |
| s9_bms_cutoff | after the trip the ESC logic keeps running or comes back (control is regained) | FAIL (logic outage 3.1 ms) | pass (logic outage 0.0 ms) | FIXED in v3: FIXED by the hold-up path (200 uF behind a diode); S9 itself runs a start SOC of 0.25 and a trip level of 3.5 V per cell as scenario knobs (see the parameter row) |
| s9_bms_cutoff | after the restart of the MCU the current stays <= 50 A (flying start does not spike)  [NOT EVALUATED: no restart happened, so this counts as not met] | FAIL | FAIL | FAIL, unchanged |
| s9_bms_cutoff | [new in v3, after the hold-up capacitors] no MCU reset after the trip (mcu_resets_* counts the power-up reset at t = 0 as one) | - | pass | new line in v3 (labelled, added after seeing a result): pass |
| s_ocbrk | a: flight board running: BRK_N high (>= 3.0 V) before it dies | pass | pass | pass, unchanged |
| s_ocbrk | a: dead flight board: BRK_N below 1.0 V within 10 us | pass | pass | pass, unchanged |
| s_ocbrk | d: before the flight board drives FAULT_N high (3 ms) BRK_N never above 0.5 V | pass | pass | pass, unchanged |
| s_ocbrk | b_pos: BRK_N goes low and the current at that moment is within +-3 A of 60 A | pass | pass | pass, unchanged |
| s_ocbrk | b_neg: BRK_N goes low and the current at that moment is within +-3 A of 60 A | pass | pass | pass, unchanged |
| s_ocbrk | c: 55 A peak (below the 60 A trip) does not pull BRK_N low | pass | pass | pass, unchanged |
| s_ocbrk | window accuracy (1 % resistors, 5 mV offset, 0.5 % gain, 1 % shunt, V3V3 +-3 %): trip between 50 A and 75 A on both sides | pass | pass | pass, unchanged |
| s_ringfeed | ring-feed inrush per ring <= 2 A at 3 kV/s (stiff source, three V+ rings in parallel) | FAIL (2.40 A per ring (peak)) | pass (1.84 A per ring (peak)) | FIXED in v3: FIXED only as a side effect: the ring-feed limit is now 5.5 A (was 10 A) and it clips the 10 to 20 us turn-on spike of the behavioural eFuse (7.2 A); the 1 ms mean (0.25 A per ring) did not change |
| s_ringfeed | ring reaches its final voltage within 25 ms at 3 kV/s | pass | pass | pass, unchanged |
| s_ringfeed | CRITERION CHANGED AFTER SEEING THE RESULT (the first line fails on a turn-on spike of the behavioural eFuse): 1 ms mean inrush per ring <= 2 A at 3 kV/s | pass (0.25 A per ring (1 ms mean)) | pass (0.25 A per ring (1 ms mean)) | pass, unchanged |
| s_logic_sag | bus sag to the 27 V warning: 12 V rail >= 11.4 V and 3.3 V rail >= 3.2 V | pass | pass | pass, unchanged |
| s_logic_sag | bus sag to the BMS trip level 22.4 V (2.8 V per cell loaded): 12 V >= 11.4 V and 3.3 V >= 3.2 V | pass | pass | pass, unchanged |
| s_logic_sag | bus cut at 24 V with no regeneration: the 3.3 V rail holds above 2.7 V for at least 10 ms (time for a safe state write [assumed]) | pass | pass | pass, unchanged |
| s_pack | R 30 mohm: the warning (27.04 V falling) comes BEFORE the BMS trip or the empty pack at hover | pass | pass | pass, unchanged |
| s_pack | R 30 mohm: warning to trip at least 60 s at hover (landing time [assumed]) | FAIL | FAIL | FAIL, unchanged |
| s_pack | R 30 mohm: a 58 A climb transient does not re-arm the warning (hysteresis 1.0 V larger than the extra sag) | pass | pass | pass, unchanged |
| s_pack | R 30 mohm: loaded pack voltage at 58 A and full charge above the 8 x 3.0 V = 24 V logic-supply floor | pass | pass | pass, unchanged |
| s_pack | R 40 mohm: the warning (27.04 V falling) comes BEFORE the BMS trip or the empty pack at hover | pass | pass | pass, unchanged |
| s_pack | R 40 mohm: warning to trip at least 60 s at hover (landing time [assumed]) | FAIL | FAIL | FAIL, unchanged |
| s_pack | R 40 mohm: a 58 A climb transient does not re-arm the warning (hysteresis 1.0 V larger than the extra sag) | pass | pass | pass, unchanged |
| s_pack | R 40 mohm: loaded pack voltage at 58 A and full charge above the 8 x 3.0 V = 24 V logic-supply floor | pass | pass | pass, unchanged |
| s_pack | R 50 mohm: the warning (27.04 V falling) comes BEFORE the BMS trip or the empty pack at hover | pass | pass | pass, unchanged |
| s_pack | R 50 mohm: warning to trip at least 60 s at hover (landing time [assumed]) | FAIL | FAIL | FAIL, unchanged |
| s_pack | R 50 mohm: a 58 A climb transient does not re-arm the warning (hysteresis 1.0 V larger than the extra sag) | pass | pass | pass, unchanged |
| s_pack | R 50 mohm: loaded pack voltage at 58 A and full charge above the 8 x 3.0 V = 24 V logic-supply floor | pass | pass | pass, unchanged |
| s_pack | R 60 mohm: the warning (27.04 V falling) comes BEFORE the BMS trip or the empty pack at hover | pass | pass | pass, unchanged |
| s_pack | R 60 mohm: warning to trip at least 60 s at hover (landing time [assumed]) | pass | pass | pass, unchanged |
| s_pack | R 60 mohm: a 58 A climb transient does not re-arm the warning (hysteresis 1.0 V larger than the extra sag) | pass | pass | pass, unchanged |
| s_pack | R 60 mohm: loaded pack voltage at 58 A and full charge above the 8 x 3.0 V = 24 V logic-supply floor | pass | pass | pass, unchanged |
| s_a1_power | power-up order: 12 V rail first, then 5 V (3.5 V), then the LDO output, then 3V3D | pass | pass | pass, unchanged |
| s_a1_power | 3V3D never above 3.6 V during power-up (MCU absolute maximum margin) | pass | pass | pass, unchanged |
| s_a1_power | after 3V3D first crosses 3.0 V it never falls back below 3.0 V (one clean rise, no restart loop of the MCU) | pass | pass | pass, unchanged |
| s_a1_power | 3V3D steady value between 3.1 and 3.4 V | pass | pass | pass, unchanged |
| s_a1_power | FAULT_N (ESC A) stays below 0.5 V through power-up, sag and collapse (MCU stub is not driving MOTOR_EN here, so this is the default state) | pass | pass | pass, unchanged |
| s_a1_power | 2.8 A servo move: 5 V rail moves by less than 50 mV | pass | pass | pass, unchanged |
| s_a1_power | 2.8 A servo move: 3V3D moves by less than 30 mV | pass | pass | pass, unchanged |
| s_a1_power | bus sag to 14.5 V for 20 ms: 12 V rail stays above 11.5 V | pass | pass | pass, unchanged |
| s_a1_power | bus sag to 14.5 V for 20 ms: 3V3D stays above the MCU brown-out level | pass | pass | pass, unchanged |
| s_a1_power | 12 V buck turn-off by the enable divider: 12 V rail falls below 11 V within 10 ms of an 8 V bus | pass | pass | pass, unchanged |
| s_a1_power | brownout (8 V bus, 20 ms): the hold-up of 3V3D above the MCU brown-out level is MEASURED and recorded (it is short; the MCU resets and re-boots disarmed, that is the designed response) | pass | pass | pass, unchanged |
| s_a1_power | after the bus returns, 3V3D is back above 3.0 V within 30 ms | pass | pass | pass, unchanged |
| s_a1_power | through the collapse FAULT_N never goes high (motors stay disabled) | pass | pass | pass, unchanged |
| s_a4_kill | power-up, MCU not booted: FAULT_N (ESC A) is low (motors disabled) at 20 ms [push-pull output, the 10 k pull-down of the ESC side is in the testbench] | pass | pass | pass, unchanged |
| s_a4_kill | power-up: BMS DFETOFF stays low (pack stays closed) before the firmware runs | pass | pass | pass, unchanged |
| s_a4_kill | design2: ESC BRK_N (TIM1_BKIN input) is low at 20 ms while FAULT_N is low (real ESC AND gate and pull-downs on the net) | pass | pass | pass, unchanged |
| s_a4_kill | MOTOR_EN with e-stop and arm closed releases FAULT_N within 1 ms | pass | pass | pass, unchanged |
| s_a4_kill | e-stop loop opened: FAULT_N low within 1 ms, no MCU involved | pass | pass | pass, unchanged |
| s_a4_kill | MCU hang: FAULT_N low within 15 ms of the last kick (10 ms watchdog + chain) | pass | pass | pass, unchanged |
| s_a4_kill | MCU hang: DFETOFF high (pack opened) within 50 ms of the last kick | pass | pass | pass, unchanged |
| s_a4_kill | after the MCU kicks again at 200 ms the kill stays latched: FAULT_N still low at 240 ms | pass | pass | pass, unchanged |
| s_a4_kill | ... and DFETOFF still high at 240 ms | pass | pass | pass, unchanged |
| s_a4_kill | software KILL_REQ: FAULT_N low within 1 ms and DFETOFF within 50 ms, latched | pass | pass | pass, unchanged |
| s_a4_kill | MCU never boots: FAULT_N stays low (motors off) and DFETOFF stays low (the pack is NOT killed by a dead MCU: the watchdog is armed by firmware) | pass | pass | pass, unchanged |
| s_a4_kill | flight 3.3 V lost with the motors running: FAULT_N goes low within 1 ms with no firmware (dead flight board = fault) | pass | pass | pass, unchanged |
| s_a4_kill | ... and the pack is NOT opened by that (DFETOFF stays below 0.3 V; the 100 k pull-down holds it) | pass | pass | pass, unchanged |
| s_a2_adc | static charge-sharing error of the multiplexed sampling capacitor under 0.5 LSB on every channel (worst order: low and high alternating) | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board only, nothing in design2 changes it) |
| s_a2_adc | pack voltage channel reaches 1.5 LSB within 10 ms of a full-scale step (time constant 0.43 ms) | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board only, nothing in design2 changes it) |
| s_a2_adc | current, 12 V, 5 V, temperature channels within 1.5 LSB in 2 scans or less (2 ms) | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board only, nothing in design2 changes it) |
| s_a2_adc | bus collapse (33 V to 8 V in 0.5 ms) is seen at the ADC pin below 20 V within 2 ms, so the worst-case detection with a 1 kHz scan is under 3 ms | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board only, nothing in design2 changes it) |
| s_a2_adc | 100 mV pk-pk of 20 kHz ripple on the current sense is attenuated by the 1.6 kHz low-pass to under 20 mV pk-pk at the pin | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board only, nothing in design2 changes it) |
| s_a3_buses | ring link: 0 bit errors at 1 Mbit/s through the slip ring model (flight master end as on the board) | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | ring link: eye at the rotor board at least 400 mV | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | ring link: idle bus (no driver) above +200 mV differential: fail-safe bias works | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | sensor link: 0 bit errors and eye >= 400 mV without noise | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | sensor link with injected 20 kHz inverter noise (0.5 V common mode, 50 mV differential, 20 ns edges): 0 bit errors | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | sensor link idle (no driver) above +200 mV: the flight-end bias works with the sensor end terminated and unbiased | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | steering bus: high level at the far servo >= 0.7 Vcc (2.31 V) | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | steering bus: low level <= 0.3 Vcc (0.99 V) | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | steering bus: 10-90 % rise <= 400 ns | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | steering bus: 0 bit errors | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a5_imu_noise | attenuation from V3V3_IN to the IMU supply 3V3S at 10 kHz is at least 40 dB | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight and sensor boards only) |
| s_a5_imu_noise | 50 mV pk-pk 10 kHz noise with 50 ns edges on V3V3_IN leaves under 1 mV pk-pk at the IMU supply | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight and sensor boards only) |
| s_a5_imu_noise | the 10 kHz spectral line at the IMU supply is under 500 uV amplitude (assumed target, half of 1 mV pk-pk) | pass (stage 3/4 value) | not rerun | unchanged by v3 (flight and sensor boards only) |
| s_imu_mount | chosen mount (20 Hz, damping ratio 0.3): transmissibility at 100 Hz under 0.15 and at 430 Hz under 0.03 | pass (stage 3/4 value) | not rerun | unchanged by v3 (sensor board only) |
| s_imu_mount | chosen mount: static sag under 1.5 mm (room in the 8 mm slot) | pass (stage 3/4 value) | not rerun | unchanged by v3 (sensor board only) |
| s_imu_mount | chosen mount does NOT remove 1P by itself (transmissibility at 28 Hz above 0.5): the firmware notch is required, as in the requirements | pass (stage 3/4 value) | not rerun | unchanged by v3 (sensor board only) |
| s_imu_mount | chosen mount: phase lag at 8 Hz of the IMU motion relative to the body under 40 degrees (attitude loop margin must be checked with the real loop) | pass (stage 3/4 value) | not rerun | unchanged by v3 (sensor board only) |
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
| fitcheck | esc height: parts on both sides + 1.6 mm board <= inside height | FAIL (needs 11.6 of 9.0 mm) | FAIL (needs 13.35 of 11.6 mm) | FAIL, unchanged: body3 inside height 11.6 mm; bank cans on top + parts on the bottom need 13.35 mm; a 16.4 mm housing (13.4 mm inside) fits with 0.05 mm to spare |
| fitcheck | power board area fits the volume: fill <= 1.0 (stage 6 pad rule) | pass (fill 0.535) | pass (fill 0.447) | pass, unchanged |
| fitcheck | power board area, REFINED pad rule (28 AWG pigtails counted by their wire, not by a 1.27 mm pitch pad): fill <= 1.0 | - | pass (fill 0.387) | LABELLED CHANGE (method changed after seeing the result of the stage 6 rule; both numbers are shown above and here) |
| fitcheck | power height: parts on both sides + 1.6 mm board <= inside height | pass (needs 7.4 of 8.0 mm) | pass (needs 7.4 of 8.0 mm) | pass, unchanged |
| fitcheck | rotor board area fits the volume: fill <= 1.0 (stage 6 pad rule) | pass (fill 0.849) | FAIL (fill 1.104) | FAIL in v3: ring OD 71.2 mm, ID 52 mm; slot 8 mm in body3 (6 mm in body2), needed 5.6 mm (board 1.6 mm + parts 4.0 mm) |
| fitcheck | rotor board area, REFINED pad rule (28 AWG pigtails counted by their wire, not by a 1.27 mm pitch pad): fill <= 1.0 | - | pass (fill 0.942) | LABELLED CHANGE (method changed after seeing the result of the stage 6 rule; both numbers are shown above and here) |
| fitcheck | rotor height: parts on both sides + 1.6 mm board <= inside height | pass (needs 5.6 of 5.6 mm) | pass (needs 5.6 of 8.0 mm) | pass, unchanged |
| fitcheck | bms board area fits the volume: fill <= 1.0 (stage 6 pad rule) | pass (fill 0.467) | pass (fill 0.467) | pass, unchanged |
| fitcheck | bms height: parts on both sides + 1.6 mm board <= inside height | pass (needs 4.300000000000001 of 8.0 mm) | pass (needs 4.3 of 8.0 mm) | pass, unchanged |
| fit_body2 (body_housings copy) | lock-bolt housings of all four arms at least 10 mm from the ESC box; box far top corner at least 1 mm inside the shell 148.8 mm (body3); limits are my own [assumed] | pass at 14.6 mm (29.07 mm; 1.67 mm to the shell; 3.9 mm to the tray) | pass at 16.4 mm (29.07 mm; 1.35 mm to the shell; 2.1 mm to the tray) | pass, unchanged: the taller box eats 0.3 mm of the shell margin and 1.8 mm of the tray gap |
| fit_body2 (body_housings copy) | same, against the inner shell radius 148.3 mm that cephalo0-power2.md stage 6 used (info line, shell number of body2) | margin 1.17 mm | margin 0.85 mm | info: does NOT meet the 1 mm limit against 148.3 mm; body3 says 148.8 mm, the line above uses it |
| esc pcb (pcbnew) | ESC placement fits the reserved outline and has no own-DRC violations | FAIL (reserved outline too small: needed 55.5 x 46.9; 0 violations; shelf packer, one side, no tracks) | pass ([55.5, 46.9] mm, 167 parts, both sides, 0 violations) | FIXED in v3 by a placement on the real outline with keep-outs, in the 16.4 mm housing; in the 14.6 mm housing it does NOT fit (cases in drc_report.json); NO signal routing, the kicad DRC engine was not run |
| boards | esc: own ERC errors 0 and KiCad netlist equals the SPICE netlist | pass (0 errors, consistent) | pass (ERC 0 errors, consistent True, 167 parts) | pass, unchanged |
| boards | rotor: own ERC errors 0 and KiCad netlist equals the SPICE netlist | pass (0 errors, consistent) | pass (ERC 0 errors, consistent True, 146 parts) | pass, unchanged |
| boards | power: own ERC errors 0 and KiCad netlist equals the SPICE netlist | pass (0 errors, consistent) | pass (ERC 0 errors, consistent True, 73 parts) | pass, unchanged |
| boards | bms: own ERC errors 0 and KiCad netlist equals the SPICE netlist | pass (0 errors, consistent) | pass (ERC 0 errors, consistent True, 60 parts) | pass, unchanged |
| s1_powerup | PARAMETER (unchanged): BMS precharge-exit threshold VPRE 1.0 V | 1.0 V | 1.0 V | NOT CHANGED, but the close time moved: 130 ms (was 92.8) because of the 2 x 200 uF hold-up banks; at VPRE 1.0 V the close inrush at SOC 100 is 7.9 A; VPRE 0.5 V no longer closes within the 150 ms run (S1b FAIL); VPRE 1.5 V gives 25.0 A [sim] |
| s7_signal_integrity | PARAMETER (unchanged): servo bus pull-up and type | open drain, 1 k | open drain, 1 k | unchanged; 4.7 k and 2.2 k still fail the rise time (S7b) |
| s9_bms_cutoff | PARAMETER (scenario, not the BMS design level): start SOC and trip level per cell | SOC 0.3, 3.55 V | SOC 0.2, 3.45 V | scenario knob: the co-simulation stops at the BMS close for the first scenarios (ngspice); the trip level forces a hard trip at hover; the BMS design level is 2.8 V per cell loaded |
| s_pack / power board / flight board | DECISION (not a criterion): the UV warning | 27.04 V falling at the power board; proposal 28.0 V not built | 27.04 V hardware stays; flight-board estimate with T_WARN 110 s (first percentile 70 s) | CHANGED in v3: the 28 V proposal is dropped (a voltage-only threshold cannot give 60 s for every pack: s_uv_estimator P0 and P1 rows); the estimate gives up 94 s of flight on average [sim, sigmas assumed] |
<!--/TABLE-->

## 12. Decisions for Forest (recommended option is built meanwhile where possible)

1. Park A: the repo solenoid cannot pull in. Recommended: a servo lock like Park B. Alternatives: larger solenoid (2600 AT), 4:1 lever (still 1300 AT).
2. Landing warning: keep 27.04 V as a backstop; add an energy or IR-compensated warning in the flight board. Alternative: raise to 28.0 V (false warning in a climb).
3. ESC box: 58.5 x 49.9 x 14.6 mm (body2 change) or a second board. Housing material PETG or PA instead of PLA class.
4. Servo bus: single-wire open drain, no DIR, 1 k pull-up; firmware discards the TX echo.
5. J1 rated 20 A and the 15 A ring-feed fuse F2.
6. VPRE 1.0 V in the BMS monitor.
7. Rotor enable as an MCU pin (no ninth slip ring).
8. A hold-up capacitor for the ESC logic at the BMS trip.
9. Pending with Forest and not touched here: steering = moving-mass pack, leg shape = 12 deg curl with no palm relief.

## 13. Ranked problems (all, short)

1. ESC box size (section 7). 2. Park A solenoid (5). 3. Warning time (4). 4. S9 logic loss at the hard trip (8). 5. ESC housing temperature at max thrust (6). 6. S5 eFuse trip within 40 ms (still FAIL). 7. S4 TVS peak 43.3 V (unchanged). 8. Servo bus echo (firmware). 9. Framework bug found and fixed: a value written as "1M" was read as 1 milliohm by SPICE; `lib/circuit.py` now maps it to Meg (v1 boards had no such value). 10. Rotor hot-swap part class. 11. 11 A servo stall budget against the 6.5 A buck. 12. No free pin for BKIN2. 13. Phase over-current seen only while the low FET conducts. 14. Flight board needs PB15 and a J8 connector. 15. J1 20 A. 16. Rotor board has zero height margin.

## 14. Untested hardware / unproven (ranked)

1. The ESC board at 55.5 x 46.9 mm is a placement estimate with no tracks. Real routing of 60 A phase copper, gate loops and the shunt Kelvin may need a larger board still. Nothing here proves it routes.
2. The park solenoid and its economiser. The driver chops in no simulation, and the magnet number is an analytic estimate; no force was measured. A bench test with the real coil is needed before choosing between a lock servo and a larger solenoid.
3. Over-current and break chain on the bench: the 60 A window, the 0.79 us dead-flight-board response and the FAULT_N pull-down were simulated on a 14-part subset with behavioural comparators. Real comparator speed, FET switching noise and the phase-current blind spot need a hardware test with a real FET and shunt.
4. Pack series resistance (30 to 60 mohm) and the 60 s landing time are [assumed]. A measured pack discharge at 58 A is needed. The warning policy depends on it.
5. Hard BMS trip at hover: the ESC logic dies in 3 ms in simulation. The real trip time, the MCU brown-out thresholds and the boot time are [assumed]. Nothing was tested on a real MCU.
6. Thermal: lumped model, box-to-air resistance 6.19 K/W by calculation, housing limit 60 C [assumed]. A closed-ball heat run is needed.
7. Rotor board: six stalled servos on the real 6.5 A buck; `EFUSE_DV` is a behavioural model of a part that is not chosen. The eFuse does not trip within 40 ms in simulation.
8. Servo bus open drain at 1 k: real cable capacitance and the real servo input stage are not modelled; the TX echo handling is not written in firmware.
9. UV warning and precharge parts: comparator thresholds are from part values and resistor tolerances; no hardware. VPRE 1.0 V depends on a programmable threshold in the monitor [recall, not checked against a datasheet].
10. Sensor board fit, connector heights and wire bend radii were not computed. Nothing in this folder covers them.
11. All BOM part numbers are candidates (`MPN verified` = no). No datasheet was checked for the 36 V class hot-swap, the CAN FD transceiver, the gate drivers or the capacitors.
