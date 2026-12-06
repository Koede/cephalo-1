# Cephalo-0 power electronics, design2 (reconciled with the avionics interface, the firmware and body2)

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

## 11. The one criteria table (criterion, stage 3/4 value, now, verdict)

Generated by `make_table.py` from `baseline/sims_out`, `sims/out` and `avionics_sims/out`. Lines marked LABELLED or PARAMETER CHANGED were added or changed after I saw a result and are on their own rows.

<!--TABLE-->
| sim | criterion | stage 3/4 | now | verdict |
|---|---|---|---|---|
| s1_powerup | precharge peak current <= 2 A | pass (1.41 A) | pass (1.46 A) | pass, unchanged |
| s1_powerup | main switch closed within 150 ms | pass (82.5 ms) | pass (92.8 ms) | pass, unchanged |
| s1_powerup | peak current after close <= 15 A | pass (4.4 A) | pass (7.5 A) | pass, unchanged |
| s1_powerup | ESC 12 V rail <= 13.5 V | pass (12.58 V) | pass (12.58 V) | pass, unchanged |
| s1_powerup | ESC 3.3 V rail <= 3.6 V | pass (3.39 V) | pass (3.38 V) | pass, unchanged |
| s1_powerup | energy per precharge resistor <= 0.3 J | pass (0.283 J) | pass (0.189 J) | pass, unchanged |
| s2_hover | rotor speeds within 0.5 % of hover | pass | pass | pass, unchanged |
| s2_hover | torque within 3 % of the hover torque | pass | pass | pass, unchanged |
| s2_hover | duty headroom: modulation index <= 0.95 of the SVPWM limit | pass (mod 0.843) | pass (mod 0.845) | pass, unchanged |
| s2_hover | bus >= 26.4 V (flight cut-off) | pass (28.89 V) | pass (28.89 V) | pass, unchanged |
| s2_hover | pack current within 8 % of the sizing estimate | pass (42.3 A) | pass (42.8 A) | pass, unchanged |
| s3_spoolup | soc90: pack current peak <= 65 A (flight study peak 68 A at 27 V on 8S) | pass | pass | pass, unchanged |
| s3_spoolup | soc90: bus never below 26.4 V | pass | pass | pass, unchanged |
| s3_spoolup | soc90: modulation <= 1.0 (current loop not voltage-starved) | pass | pass | pass, unchanged |
| s3_spoolup | soc90: both rotors reach 95 % of hover speed within 4 s | pass | pass | pass, unchanged |
| s3_spoolup | soc15: pack current peak <= 65 A (flight study peak 68 A at 27 V on 8S) | pass | pass | pass, unchanged |
| s3_spoolup | soc15: bus never below 26.4 V | FAIL | pass | FIXED by design2 |
| s3_spoolup | soc15: modulation <= 1.0 (current loop not voltage-starved) | pass | pass | pass, unchanged |
| s3_spoolup | soc15: both rotors reach 95 % of hover speed within 4 s | pass | pass | pass, unchanged |
| s4_decel | a_bms_closed: bus peak <= 36 V (TVS stand-off, below its 40 V breakdown) | pass | pass | pass, unchanged |
| s4_decel | a_bms_closed: bus peak <= 45 V (hard limit: 50 V bank capacitors with 10 percent margin, 80 V FETs) | pass | pass | pass, unchanged |
| s4_decel | b_bms_charge_oc_trip_at_25A: bus peak <= 36 V (TVS stand-off, below its 40 V breakdown) | FAIL (43.3 V) | FAIL (43.3 V) | FAIL, unchanged |
| s4_decel | b_bms_charge_oc_trip_at_25A: bus peak <= 45 V (hard limit: 50 V bank capacitors with 10 percent margin, 80 V FETs) | pass | pass | pass, unchanged |
| s5_servo_stall | idle: V12 within 11.4 to 12.6 V and 3.3 V rail within 3.2 to 3.4 V | pass (3.3 V min 3.299 V) | pass (3.3 V min 3.328 V) | pass, unchanged |
| s5_servo_stall | power-up: hot-swap inrush per ring <= 2 A (stiff source, 5 ms ring ramp, hot-swap limit 10 A) | FAIL (3.36 A per ring (peak)) | FAIL (2.15 A per ring (peak)) | FAIL, unchanged |
| s5_servo_stall | one big stall: V12 >= 11.4 V | pass (11.82 V) | pass (11.82 V) | pass, unchanged |
| s5_servo_stall | one big stall: 3.3 V >= 3.2 V | pass (3.299 V) | pass (3.328 V) | pass, unchanged |
| s5_servo_stall | one big stall: current per ring <= 2 A | pass | pass | pass, unchanged |
| s5_servo_stall | six stalled: 3.3 V >= 3.0 V for the whole run (MCU stays up) | FAIL (-0.002 V min) | pass (3.328 V min) | FIXED by design2 |
| s5_servo_stall | six stalled: current per ring <= 2 A | pass | pass | pass, unchanged |
| s5_servo_stall | six stalled: at least one eFuse trips within 40 ms | FAIL | FAIL | FAIL, unchanged |
| s5_servo_stall | CRITERION CHANGED AFTER SEEING THE RESULT (the line above fails on a turn-on spike of the behavioural eFuse): power-up 1 ms mean inrush per ring <= 2 A | - | pass (0.25 A per ring (1 ms mean)) | LABELLED CHANGE: criterion added after seeing a result: pass |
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
| s6_ring_dropout | 10ms_one_noshed: 3.3 V stays >= 3.0 V | FAIL | pass | FIXED by design2 |
| s6_ring_dropout | 10ms_one_noshed: inrush after the contact returns <= 11 A | pass | pass | pass, unchanged |
| s6_ring_dropout | 10ms_one_shed: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s6_ring_dropout | 10ms_one_shed: inrush after the contact returns <= 11 A | pass | pass | pass, unchanged |
| s7_signal_integrity | RS-485 through the ring: 0 bit errors with ring noise and 2 A in the neighbouring power ring | pass | pass | pass, unchanged |
| s7_signal_integrity | RS-485 eye opening >= 400 mV at the receiver (2 x the 200 mV threshold) | pass | pass | pass, unchanged |
| s7_signal_integrity | TTL servo bus: high level at the far servo >= 0.7 Vcc (2.31 V) | pass | pass | pass, unchanged (but the v2 bus is open drain: see s7b) |
| s7_signal_integrity | TTL servo bus: low level at the far servo <= 0.3 Vcc (0.99 V) | pass | pass | pass, unchanged (but the v2 bus is open drain: see s7b) |
| s7_signal_integrity | TTL servo bus: 10-90 percent rise time <= 40 percent of a bit (400 ns) | pass | pass | pass, unchanged (but the v2 bus is open drain: see s7b) |
| s7_signal_integrity | TTL servo bus: 0 bit errors | pass | pass | pass, unchanged (but the v2 bus is open drain: see s7b) |
| s8_short | a_12V_connector: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s8_short | a_12V_connector: the eFuse latches within 25 ms | pass | pass | pass, unchanged |
| s8_short | a_12V_connector: current per ring <= 2 A after the latch | pass | pass | pass, unchanged |
| s8_short | b_6V_connector: 3.3 V stays >= 3.0 V | pass | pass | pass, unchanged |
| s8_short | b_6V_connector: the eFuse latches within 25 ms | pass | pass | pass, unchanged |
| s8_short | b_6V_connector: current per ring <= 2 A after the latch | pass | pass | pass, unchanged |
| s8_short | c_12V_rail: 3.3 V stays >= 3.0 V (short in front of the eFuses) | FAIL (-1.224 V min) | pass (3.328 V min) | FIXED by design2 |
| s8_short | c_12V_rail: current per ring <= 2 A | pass | pass | pass, unchanged |
| s9_bms_cutoff | the BMS trips and opens the discharge switch | pass | pass | pass, unchanged |
| s9_bms_cutoff | bus never above 40 V (regeneration into the open switch) | pass | pass | pass, unchanged |
| s9_bms_cutoff | ESC 12 V rail never above 14 V after the trip | pass | pass | pass, unchanged |
| s9_bms_cutoff | after the trip the ESC logic keeps running or comes back (control is regained) | FAIL (logic down 3.2 ms after the trip) | FAIL (logic down 3.1 ms after the trip) | FAIL, unchanged |
| s9_bms_cutoff | after the restart of the MCU the current stays <= 50 A (flying start does not spike)  [NOT EVALUATED: no restart happened, so this counts as not met] | FAIL | FAIL | FAIL, unchanged |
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
| s_a2_adc | static charge-sharing error of the multiplexed sampling capacitor under 0.5 LSB on every channel (worst order: low and high alternating) | pass | not rerun | unchanged by design2 (not rerun: flight board only, nothing in design2 changes it) |
| s_a2_adc | pack voltage channel reaches 1.5 LSB within 10 ms of a full-scale step (time constant 0.43 ms) | pass | not rerun | unchanged by design2 (not rerun: flight board only, nothing in design2 changes it) |
| s_a2_adc | current, 12 V, 5 V, temperature channels within 1.5 LSB in 2 scans or less (2 ms) | pass | not rerun | unchanged by design2 (not rerun: flight board only, nothing in design2 changes it) |
| s_a2_adc | bus collapse (33 V to 8 V in 0.5 ms) is seen at the ADC pin below 20 V within 2 ms, so the worst-case detection with a 1 kHz scan is under 3 ms | pass | not rerun | unchanged by design2 (not rerun: flight board only, nothing in design2 changes it) |
| s_a2_adc | 100 mV pk-pk of 20 kHz ripple on the current sense is attenuated by the 1.6 kHz low-pass to under 20 mV pk-pk at the pin | pass | not rerun | unchanged by design2 (not rerun: flight board only, nothing in design2 changes it) |
| s_a3_buses | ring link: 0 bit errors at 1 Mbit/s through the slip ring model (flight master end as on the board) | pass | not rerun | unchanged by design2 (not rerun: flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | ring link: eye at the rotor board at least 400 mV | pass | not rerun | unchanged by design2 (not rerun: flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | ring link: idle bus (no driver) above +200 mV differential: fail-safe bias works | pass | not rerun | unchanged by design2 (not rerun: flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | sensor link: 0 bit errors and eye >= 400 mV without noise | pass | not rerun | unchanged by design2 (not rerun: flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | sensor link with injected 20 kHz inverter noise (0.5 V common mode, 50 mV differential, 20 ns edges): 0 bit errors | pass | not rerun | unchanged by design2 (not rerun: flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | sensor link idle (no driver) above +200 mV: the flight-end bias works with the sensor end terminated and unbiased | pass | not rerun | unchanged by design2 (not rerun: flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | steering bus: high level at the far servo >= 0.7 Vcc (2.31 V) | pass | not rerun | unchanged by design2 (not rerun: flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | steering bus: low level <= 0.3 Vcc (0.99 V) | pass | not rerun | unchanged by design2 (not rerun: flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | steering bus: 10-90 % rise <= 400 ns | pass | not rerun | unchanged by design2 (not rerun: flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a3_buses | steering bus: 0 bit errors | pass | not rerun | unchanged by design2 (not rerun: flight board and the stage 1 slip-ring model; the rotor end is the behavioural model of S7) |
| s_a4_kill | power-up, MCU not booted: FAULT_N (ESC A) is low (motors disabled) at 20 ms [push-pull output, the 10 k pull-down of the ESC side is in the testbench] | pass | pass | pass, unchanged |
| s_a4_kill | power-up: BMS DFETOFF stays low (pack stays closed) before the firmware runs | pass | pass | pass, unchanged |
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
| s_a4_kill | design2: ESC BRK_N (TIM1_BKIN input) is low at 20 ms while FAULT_N is low (real ESC AND gate and pull-downs on the net) | - | pass | LABELLED CHANGE: criterion added after seeing a result: pass |
| s_a5_imu_noise | attenuation from V3V3_IN to the IMU supply 3V3S at 10 kHz is at least 40 dB | pass | not rerun | unchanged by design2 (not rerun: flight and sensor boards only) |
| s_a5_imu_noise | 50 mV pk-pk 10 kHz noise with 50 ns edges on V3V3_IN leaves under 1 mV pk-pk at the IMU supply | pass | not rerun | unchanged by design2 (not rerun: flight and sensor boards only) |
| s_a5_imu_noise | the 10 kHz spectral line at the IMU supply is under 500 uV amplitude (assumed target, half of 1 mV pk-pk) | pass | not rerun | unchanged by design2 (not rerun: flight and sensor boards only) |
| s_imu_mount | chosen mount (20 Hz, damping ratio 0.3): transmissibility at 100 Hz under 0.15 and at 430 Hz under 0.03 | pass | not rerun | unchanged by design2 (not rerun: sensor board only) |
| s_imu_mount | chosen mount: static sag under 1.5 mm (room in the 8 mm slot) | pass | not rerun | unchanged by design2 (not rerun: sensor board only) |
| s_imu_mount | chosen mount does NOT remove 1P by itself (transmissibility at 28 Hz above 0.5): the firmware notch is required, as in the requirements | pass | not rerun | unchanged by design2 (not rerun: sensor board only) |
| s_imu_mount | chosen mount: phase lag at 8 Hz of the IMU motion relative to the body under 40 degrees (attitude loop margin must be checked with the real loop) | pass | not rerun | unchanged by design2 (not rerun: sensor board only) |
| s1_powerup_soc100 | precharge peak current <= 2 A | - | pass | new, pass |
| s1_powerup_soc100 | main switch closed within 150 ms | - | pass | new, pass |
| s1_powerup_soc100 | peak current after close <= 15 A | - | pass | new, pass |
| s1_powerup_soc100 | ESC 12 V rail <= 13.5 V | - | pass | new, pass |
| s1_powerup_soc100 | ESC 3.3 V rail <= 3.6 V | - | pass | new, pass |
| s1_powerup_soc100 | energy per precharge resistor <= 0.3 J | - | pass | new, pass |
| s1b_precharge_exit | VPRE_1.5: peak current after close <= 15 A and closed within 150 ms | - | FAIL | new, FAIL |
| s1b_precharge_exit | VPRE_1.0: peak current after close <= 15 A and closed within 150 ms | - | pass | new, pass |
| s1b_precharge_exit | VPRE_0.5: peak current after close <= 15 A and closed within 150 ms | - | pass | new, pass |
| s_ocbrk | a: flight board running: BRK_N high (>= 3.0 V) before it dies | - | pass | new, pass |
| s_ocbrk | a: dead flight board: BRK_N below 1.0 V within 10 us | - | pass | new, pass |
| s_ocbrk | d: before the flight board drives FAULT_N high (3 ms) BRK_N never above 0.5 V | - | pass | new, pass |
| s_ocbrk | b_pos: BRK_N goes low and the current at that moment is within +-3 A of 60 A | - | pass | new, pass |
| s_ocbrk | b_neg: BRK_N goes low and the current at that moment is within +-3 A of 60 A | - | pass | new, pass |
| s_ocbrk | c: 55 A peak (below the 60 A trip) does not pull BRK_N low | - | pass | new, pass |
| s_ocbrk | window accuracy (1 % resistors, 5 mV offset, 0.5 % gain, 1 % shunt, V3V3 +-3 %): trip between 50 A and 75 A on both sides | - | pass | new, pass |
| s_ringfeed | ring-feed inrush per ring <= 2 A at 3 kV/s (stiff source, three V+ rings in parallel) | - | FAIL | new, FAIL |
| s_ringfeed | ring reaches its final voltage within 25 ms at 3 kV/s | - | pass | new, pass |
| s_ringfeed | CRITERION CHANGED AFTER SEEING THE RESULT (the first line fails on a turn-on spike of the behavioural eFuse): 1 ms mean inrush per ring <= 2 A at 3 kV/s | - | pass | labelled sensitivity or changed line: pass |
| s7b_servo_bus_od | R 4700 ohm: far servo high level at the bit centre >= 0.7 Vcc (2.31 V) | - | FAIL | new, FAIL |
| s7b_servo_bus_od | R 4700 ohm: 10-90 percent rise time <= 400 ns (40 percent of a bit) | - | FAIL | new, FAIL |
| s7b_servo_bus_od | R 4700 ohm: 0 bit errors | - | pass | new, pass |
| s7b_servo_bus_od | R 2200 ohm: far servo high level at the bit centre >= 0.7 Vcc (2.31 V) | - | pass | new, pass |
| s7b_servo_bus_od | R 2200 ohm: 10-90 percent rise time <= 400 ns (40 percent of a bit) | - | FAIL | new, FAIL |
| s7b_servo_bus_od | R 2200 ohm: 0 bit errors | - | pass | new, pass |
| s7b_servo_bus_od | R 1000 ohm: far servo high level at the bit centre >= 0.7 Vcc (2.31 V) | - | pass | new, pass |
| s7b_servo_bus_od | R 1000 ohm: 10-90 percent rise time <= 400 ns (40 percent of a bit) | - | pass | new, pass |
| s7b_servo_bus_od | R 1000 ohm: 0 bit errors | - | pass | new, pass |
| s_logic_sag | bus sag to the 27 V warning: 12 V rail >= 11.4 V and 3.3 V rail >= 3.2 V | - | pass | new, pass |
| s_logic_sag | bus sag to the BMS trip level 22.4 V (2.8 V per cell loaded): 12 V >= 11.4 V and 3.3 V >= 3.2 V | - | pass | new, pass |
| s_logic_sag | bus cut at 24 V with no regeneration: the 3.3 V rail holds above 2.7 V for at least 10 ms (time for a safe state write [assumed]) | - | pass | new, pass |
| s_pack | R 30 mohm: the warning (27.04 V falling) comes BEFORE the BMS trip or the empty pack at hover | - | pass | new, pass |
| s_pack | R 30 mohm: warning to trip at least 60 s at hover (landing time [assumed]) | - | FAIL | new, FAIL |
| s_pack | R 30 mohm: a 58 A climb transient does not re-arm the warning (hysteresis 1.0 V larger than the extra sag) | - | pass | new, pass |
| s_pack | R 30 mohm: loaded pack voltage at 58 A and full charge above the 8 x 3.0 V = 24 V logic-supply floor | - | pass | new, pass |
| s_pack | R 40 mohm: the warning (27.04 V falling) comes BEFORE the BMS trip or the empty pack at hover | - | pass | new, pass |
| s_pack | R 40 mohm: warning to trip at least 60 s at hover (landing time [assumed]) | - | FAIL | new, FAIL |
| s_pack | R 40 mohm: a 58 A climb transient does not re-arm the warning (hysteresis 1.0 V larger than the extra sag) | - | pass | new, pass |
| s_pack | R 40 mohm: loaded pack voltage at 58 A and full charge above the 8 x 3.0 V = 24 V logic-supply floor | - | pass | new, pass |
| s_pack | R 50 mohm: the warning (27.04 V falling) comes BEFORE the BMS trip or the empty pack at hover | - | pass | new, pass |
| s_pack | R 50 mohm: warning to trip at least 60 s at hover (landing time [assumed]) | - | FAIL | new, FAIL |
| s_pack | R 50 mohm: a 58 A climb transient does not re-arm the warning (hysteresis 1.0 V larger than the extra sag) | - | pass | new, pass |
| s_pack | R 50 mohm: loaded pack voltage at 58 A and full charge above the 8 x 3.0 V = 24 V logic-supply floor | - | pass | new, pass |
| s_pack | R 60 mohm: the warning (27.04 V falling) comes BEFORE the BMS trip or the empty pack at hover | - | pass | new, pass |
| s_pack | R 60 mohm: warning to trip at least 60 s at hover (landing time [assumed]) | - | pass | new, pass |
| s_pack | R 60 mohm: a 58 A climb transient does not re-arm the warning (hysteresis 1.0 V larger than the extra sag) | - | pass | new, pass |
| s_pack | R 60 mohm: loaded pack voltage at 58 A and full charge above the 8 x 3.0 V = 24 V logic-supply floor | - | pass | new, pass |
| s_sol | pull-in reaches 90 percent of V/R within 20 ms | - | pass | new, pass |
| s_sol | hold current mean within 0.20 to 0.30 A (set 0.25 A) [GAIN 1e4] | - | pass | new, pass |
| s_sol | hold heating at most 10 percent of the continuous full-voltage heating | - | pass | new, pass |
| s_sol | chopping frequency between 1 kHz and 20 kHz (audible and EMI limits [assumed]) [GAIN 1e4] | - | FAIL | new, FAIL |
| s_sol | Q1 hold dissipation at most 0.5 W (SOT-223, no heat sink [assumed limit]) [GAIN 1e4] | - | FAIL | new, FAIL |
| s_sol | coil current is zero 10 ms after EN_SOL falls | - | pass | new, pass |
| s_sol | SENSITIVITY with the soft default comparator (GAIN 100): chopping frequency between 1 kHz and 20 kHz | - | FAIL | labelled sensitivity or changed line: FAIL |
| s_sol | SENSITIVITY with the soft default comparator (GAIN 100): Q1 hold dissipation at most 0.5 W | - | FAIL | labelled sensitivity or changed line: FAIL |
| s_sol | REPORTED, not a pass criterion of the driver: the repo solenoid (8 x 5 mm, 6 g) can pull in over 9 mm: ampere-turns needed <= 100 (heating-limited) | - | FAIL | new, FAIL |
| s_thermal | hover: housing at 184 s at most 60 C (PLA class limit [assumed]) | - | pass | new, pass |
| s_thermal | hover: FET junction at 184 s at most 125 C | - | pass | new, pass |
| s_thermal | max thrust held for 184 s: housing at most 60 C | - | FAIL | new, FAIL |
| s_thermal | max thrust held for 184 s: FET junction at most 125 C | - | pass | new, pass |
| s_thermal | hover steady state (if it were held for ever): housing at most 60 C | - | FAIL | new, FAIL |
| pin_crosscheck | firmware pins against the schematic nets, 221 checks | - | 214 ok, 7 documented changes, 0 fail | new, pass |
| fitcheck | esc board area and height against the body2 volume (box 51.5 x 44 x 12 mm minus 1.5 mm wall all round (wall [assumed]): board 48.5 x 41, 9 mm inside) | - | area fill 1.059, tallest 10.0 + 1.6 mm vs 9.0 | new, FAIL |
| fitcheck | power board area and height against the body2 volume (50 x 50 mm, 8 mm high) | - | area fill 0.535, tallest 5.8 + 1.6 mm vs 8.0 | new, pass |
| fitcheck | rotor board area and height against the body2 volume (ring OD 71.2 mm, ID 52 mm; slot 6 mm, needed 5.6 mm (board 1.6 mm + parts 4.0 mm)) | - | area fill 0.849, tallest 4.0 + 1.6 mm vs 5.6 | new, pass |
| fitcheck | bms board area and height against the body2 volume (62 x 30 x 8 mm) | - | area fill 0.467, tallest 2.7 + 1.6 mm vs 8.0 | new, pass |
| fit_body2 (body_housings copy) | lock-bolt housings of all four arms are at least 10 mm from the ESC box body2_now_51.5x44x12; box far top corner at least 1 mm inside the shell | - | 31.04 mm to the closest housing part; 7.99 mm to the shell; 6.5 mm to the tray | new, pass (10 mm and 1 mm are my own limits [assumed]) |
| fit_body2 (body_housings copy) | lock-bolt housings of all four arms are at least 10 mm from the ESC box v2_needed_58.5x49.9x14.6; box far top corner at least 1 mm inside the shell | - | 29.07 mm to the closest housing part; 1.17 mm to the shell; 3.9 mm to the tray | new, pass (10 mm and 1 mm are my own limits [assumed]) |
| esc pcb (pcbnew) | ESC placement fits the reserved outline [48.5, 41.0] | - | needs [55.5, 46.9]; own DRC 0 violations | new, FAIL |
| boards | esc: own ERC errors 0 and KiCad netlist equals the SPICE netlist | - | ERC 0 errors, consistent True | new, pass |
| boards | rotor: own ERC errors 0 and KiCad netlist equals the SPICE netlist | - | ERC 0 errors, consistent True | new, pass |
| boards | power: own ERC errors 0 and KiCad netlist equals the SPICE netlist | - | ERC 0 errors, consistent True | new, pass |
| boards | bms: own ERC errors 0 and KiCad netlist equals the SPICE netlist | - | ERC 0 errors, consistent True | new, pass |
| s1_powerup | PARAMETER CHANGED: BMS precharge-exit threshold VPRE | 1.5 V | 1.0 V | CHANGED by design2 after s1b: at 1.5 V the current after the switch closes is 24.8 A, at 1.0 V 2.9 A, at 0.5 V 6.7 A [sim]; close time 82.5 -> 92.8 ms in S1 |
| s7_signal_integrity | PARAMETER CHANGED: servo bus pull-up and type | push-pull, 4.7 k [repo v1] | open drain, 1 k | CHANGED by design2 after s7b: 4.7 k and 2.2 k fail the 400 ns rise criterion, 1 k passes; the S7 TTL lines still pass but model the old push-pull bus |
| s9_bms_cutoff | PARAMETER CHANGED: scenario start SOC and trip level (not the BMS design level) | SOC 0.12, 3.45 V per cell | SOC 0.3, 3.55 V per cell | CHANGED by design2: the co-sim stops at the BMS close for the first scenario; the trip level is a scenario knob that forces a hard trip at hover, the BMS design level is 2.8 V per cell loaded |
| s_pack / power board | PARAMETER (proposal, not built): UV warning threshold | 27.04 V falling [v2 as built] | 28.0 V falling proposed | NOT CHANGED: decision for Forest, a voltage-only warning at 28 V fires on a 58 A climb at 50 percent charge for packs of 50 mohm and more [calc from s_pack.json] |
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
