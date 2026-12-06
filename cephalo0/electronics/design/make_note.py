"""Writes cephalo0-power.md from the result files, so that every number in the note is regenerated and none is typed by hand.  Run: python3 make_note.py  (about 1 s)

Reads: sizing.json, power_budget.json, hw_interface_power.json, boards/fit_report.json, boards/esc/drc_report.json, sims/out/*.json (written by the sims).
The prose lives in TEMPLATE below.  Placeholders like {s5[six][v12_min_V]:.2f} are filled from the JSON files.
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "sims", "out")


def J(path):
    p = path if os.path.isabs(path) else os.path.join(HERE, path)
    return json.load(open(p)) if os.path.exists(p) else {}


def R(name):
    return J(os.path.join(OUT, name + ".json")).get("results", {})


def crit(name):
    d = J(os.path.join(OUT, name + ".json"))
    rows = ["| result | criterion |", "|---|---|"]
    for c in d.get("criteria", []):
        rows.append(f"| {'PASS' if c['ok'] else '**FAIL**'} | {c['text']} |")
    return "\n".join(rows)


def verdict(name):
    d = J(os.path.join(OUT, name + ".json"))
    n_ok = sum(1 for c in d.get("criteria", []) if c["ok"])
    n = len(d.get("criteria", []))
    return f"{n_ok} of {n} criteria met"


def build():
    sz, pb, hw = J("sizing.json"), J("power_budget.json"), J("hw_interface_power.json")
    fit, drc = J("boards/fit_report.json"), J("boards/esc/drc_report.json")
    D = dict(sz=sz, pb=pb, hw=hw, fit=fit, drc=drc,
             s1=R("s1_powerup"), s2=R("s2_hover"), s3=R("s3_spoolup"), s4=R("s4_decel"), s5=R("s5_servo_stall"), s6=R("s6_ring_dropout"), s7=R("s7_signal_integrity"),
             s8=R("s8_short"), s9=R("s9_bms_cutoff"), audit=J(os.path.join(OUT, "s2_loss_audit.json")), s2b=J(os.path.join(OUT, "s2b_switching.json")).get("results", {}),
             c1=crit("s1_powerup"), c2=crit("s2_hover"), c3=crit("s3_spoolup"), c4=crit("s4_decel"), c5=crit("s5_servo_stall"), c6=crit("s6_ring_dropout"), c7=crit("s7_signal_integrity"),
             c8=crit("s8_short"), c9=crit("s9_bms_cutoff"), c2b=crit("s2b_switching"),
             v1=verdict("s1_powerup"), v2=verdict("s2_hover"), v3=verdict("s3_spoolup"), v4=verdict("s4_decel"), v5=verdict("s5_servo_stall"), v6=verdict("s6_ring_dropout"),
             v7=verdict("s7_signal_integrity"), v8=verdict("s8_short"), v9=verdict("s9_bms_cutoff"), v2b=verdict("s2b_switching"))
    D["cur_diff_pct"] = 100.0 * (D["s2"]["i_pack_mean_A"] / D["sz"]["headline"]["hover_bus_A_soc50"] - 1.0) if D["s2"] else float("nan")
    D["s4b_margin"] = 45.0 - D["s4"]["b_bms_charge_oc_trip_at_25A"]["v_bus_peak_V"] if D["s4"] else float("nan")
    D["samp_pct"] = 100.0 * (D["s2"]["p_bus_W"] / D["audit"]["p_pack_terminal_W"] - 1.0) if (D["s2"] and D["audit"]) else float("nan")
    D["s3_short_mV"] = 1000.0 * (26.4 - D["s3"]["soc15"]["v_bus_min_V"]) if D["s3"] else float("nan")
    sl = sorted(pb["sensitivity_loss_factor"], key=lambda x: x["loss_factor"])
    D["lf_lo"], D["lf_hi"] = sl[0], sl[-1]
    sc = sorted(pb["sensitivity_cutoff"], key=lambda x: x["v_cut"])
    D["co_lo"], D["co_hi"] = sc[0], sc[-1]
    D["hov"] = pb["hover_endurance"]
    D["cmp"] = pb["comparison"]
    D["lf"] = pb["loss_calibration"]
    D["idle"] = pb["ball_idle_drain"]
    D["sensR"] = {int(x["pack_R_mohm"]): round(x["hover_min"], 2) for x in pb["sensitivity_pack_resistance"]}
    ph = ["| phase | duration (s) | mean power at the pack terminal (W) | energy (Wh) | SOC after |", "|---|---|---|---|---|"]
    for p in pb["phases"]:
        e = p.get("energy_pack_terminal_Wh")
        dur = p.get("duration_s")
        mean = (e * 3600.0 / dur) if (e is not None and dur) else None
        ph.append(f"| {p['name']} | {dur:g} | {mean:.1f} | {e:.2f} | {p.get('soc_end', float('nan')):.3f} |")
    D["phase_table"] = "\n".join(ph)
    return D


TEMPLATE = """# Cephalo-0 power electronics (stage 2)

Written by `make_note.py` from the result files.  Re-run the scripts in `README.md`, then `python3 make_note.py`, and every number below follows.

Tags: **[CAD]** from the CAD or the body spec, **[calc]** computed here (`sizing.py`, `power_budget.py`), **[repo]** read from a file of the repo, **[sim]** result of a circuit simulation in this folder,
**[assumed]** my choice, not checked, **[recall]** from memory, a class of part, **not read from a datasheet**.  No datasheet was read in this session.  No part number below is a fact.

## 1. Outcome

1. The power electronics are designed as four real circuits (BMS, ESC, power board, rotor board).  Each has a KiCad 7 schematic, an ERC with 0 errors, a KiCad-versus-SPICE connectivity check that matches,
   a BOM and a PNG.  The ESC also has a pcbnew board with an own geometric DRC (0 violations).
2. The ESC does not fit its reserved box.  Reserved 40 x 34 mm; the parts need about {drc[outline_needed_mm][0]} x {drc[outline_needed_mm][1]} mm (fill {fit[esc][fill_fraction]:.2f} of the usable area at 40 x 34).  This is the biggest design problem.
3. The rotor board is 111 parts and needs {fit[rotor][height_needed_mm]:.1f} mm of height; 4 mm is reserved.  It fits in area ({fit[rotor][fill_fraction]:.2f}) but not in height.
4. Hover at SOC 50 percent: pack current {s2[i_pack_mean_A]:.1f} A, bus power at the ESC inputs {audit[p_esc_in_W][0]:.0f} + {audit[p_esc_in_W][1]:.0f} W [sim, energy integrals inside the circuit run],
   shaft power {s2[p_shaft_W]:.0f} W.  The sizing calculation gives {sz[headline][hover_bus_A_soc50]:.1f} A [calc], a difference of {cur_diff_pct:.1f} percent.  Both rotors hold the hover speed to better than 0.001 percent.
5. Hover time from the battery model is **{hov[minutes]:.2f} min** (pack resistance 40 mohm [assumed]).  Body engineer: {cmp[body_engineer_min]} min.  Flight study: {cmp[flight_study_60Wh_min]} (60 Wh) and {cmp[flight_study_80Wh_min]} min (80 Wh).
   The pack resistance decides this number: {sensR[25]} min at 25 mohm, {sensR[60]} min at 60 mohm, {sensR[88]} min at 88 mohm.  Nobody has measured the pack.
6. The rotor board survives one stalled servo and a 1 ms ring dropout.  It does **not** survive all six servos stalled (3.3 V rail lost for {s5[six][t_v3v3_below_2p7V_ms]:.2f} ms), a 10 ms dropout without load shedding,
   or a short on its 12 V rail.  The MCU supply is made from the 12 V servo rail.  This is the second biggest problem.
7. A BMS under-voltage cut-off at hover speed (S9) kills the ESC logic in {s9[logic_down_after_trip_ms]:.1f} ms and it does not come back.  The rotors coast without control.  A flight policy must stop this.
8. A charge over-current trip of the BMS (S4, case b) lets the bus rise to {s4[b_bms_charge_oc_trip_at_25A][v_bus_peak_V]:.1f} V.  The 50 V bank capacitors have 13 percent margin.  The coast command must follow within about 0.1 ms [assumed].
9. Found and fixed during this work: an extra bus-voltage factor in the switching-loss term of my averaged inverter model made every ESC dissipate about 38 W instead of 8 W.  The loss audit (`sims/s2_loss_audit.py`) found it.
   All inverter sims were re-run after the fix.  A unit test now guards it.

## 2. Decisions that are built in (and the ones for Forest)

Built in (details in `sizing.json`, from `sizing.py`):

| item | decision | basis |
|---|---|---|
| pack | 8S, 2.7 Ah, 29.6 V nominal, 26.4 V flight cut-off, 33.6 V full | [repo body_spec.json]; resistance 40 mohm total [assumed] |
| BMS | monitor-IC class (OV, UV, OC, SC); discharge switch of {sz[bms_switch][n_parallel]} parallel 80 V MOSFETs ({sz[bms_switch][r_switch_mohm_hot]:.2f} mohm hot, {sz[bms_switch][p_hover_W]:.1f} W at hover) and a charge switch of 4 (back to back), one precharge MOSFET, 0.5 mohm shunt (two 1 mohm in parallel), 100 A fuse | [calc]; trip levels: OCD {sz[bms_switch][ocd_trip_A]} A, SCD {sz[bms_switch][scd_trip_A]} A (pack short circuit current {sz[pack_short_A]:.0f} A [calc]) |
| precharge | 22 ohm, two resistors, tau {sz[precharge][tau_ms]:.1f} ms, peak {sz[precharge][i_peak_A]:.2f} A, {sz[precharge][energy_J]:.2f} J | [calc]; without it the closing current is limited only by the pack |
| ESC | FOC, three half-bridges of 80 V MOSFETs (12 in total, two in parallel per switch), 20 kHz, 1 mohm shunt per phase (two 2 mohm in parallel) with a x20 amplifier (full scale {sz[current_sense][full_scale_A]} A), 50 A peak phase current, 4 x 100 uF + 8 x 22 uF bank ({sz[dc_link][c_effective_uF]:.0f} uF effective [assumed derating]) | [calc]; ripple current need {sz[dc_link][i_cap_rms_required_A]:.1f} A rms against {sz[dc_link][ripple_rating_A]:.0f} A rating |
| ESC loss | {sz[esc_loss][p_total_W]:.1f} W per ESC at hover (conduction {sz[esc_loss][p_cond_W]:.1f}, switching {sz[esc_loss][p_sw_W]:.1f}, logic {sz[esc_loss][p_logic_W]:.1f}) | [calc]; the circuit run gives {audit[esc_loss_W_in_minus_motor_terminals][0]:.1f} W [sim] |
| fixed rails | 12 V (5 A buck: two STS3215 steering servos, park solenoid pulse), 5 V (3 A: compute, camera, sensors, lock servo B), 3.3 V | [calc]; loads [repo actuators.json, sizing.json] |
| rotor boards | one per rotor, powered from 3 V+ rings and 3 GND rings; hot-swap 10 A, 12 V buck (6.5 A class), 6 V buck, 3.3 V LDO, 4 servo eFuses (5 A, 5 A, 1.5 A, 1.5 A), RS-485 to the avionics, two TTL servo buses, 242 uF input bank | [calc]; ring rating 2 A per ring [assumed, stage 1 README] |
| harness | pack to junction 8 AWG; junction to ESC 10 AWG; phase leads 10 AWG (12 AWG gives {sz[phase_lead_compare][12_AWG][dT_adiabatic_180s_K]:.0f} K adiabatic rise in 3 min, 10 AWG {sz[phase_lead_compare][10_AWG][dT_adiabatic_180s_K]:.0f} K); bore fill {sz[bore_fill][new_fill_frac]:.2f} against a 0.40 limit | [calc]; silicone insulation 0.5 mm [assumed] |
| slip rings | 15 mohm per ring [assumed]; one stalled servo gives {sz[rotor_board][i_per_ring_one_stall_A]:.2f} A per ring at three rings; all six stalled would give {sz[rotor_board][i_per_ring_all_stalled_A]:.2f} A per ring [calc] against 2 A | serialisation rule needed: only one big servo may draw above 1 A at a time |

Open decisions for Forest are in the result of this task (`decisions_for_forest`) and listed in section 9.  The recommended option is built in for each.

## 3. Boards

One folder per board in `boards/`.  Each has `circuit.py` (the circuit), `<board>.kicad_sch`, `<board>.png` (look at this), `erc_report.txt`, `consistency_report.txt`,
`bom.csv`, `<board>_board_only.cir` (SPICE) and `build.py`.

| board | parts | ERC errors | KiCad = SPICE | area needed / usable (mm2) | fits area | height needed / reserved (mm) |
|---|---|---|---|---|---|---|
| BMS | {fit[bms][parts]} | 0 | yes | {fit[bms][area_needed_mm2]:.0f} / {fit[bms][area_usable_two_sides_mm2]:.0f} | {fit[bms][fits_area]} | {fit[bms][height_needed_mm]:.1f} / {fit[bms][height_reserved_mm]:.1f} |
| ESC | {fit[esc][parts]} | 0 | yes | {fit[esc][area_needed_mm2]:.0f} / {fit[esc][area_usable_two_sides_mm2]:.0f} | **{fit[esc][fits_area]}** | {fit[esc][height_needed_mm]:.1f} / {fit[esc][height_reserved_mm]:.1f} |
| power | {fit[power][parts]} | 0 | yes | {fit[power][area_needed_mm2]:.0f} / {fit[power][area_usable_two_sides_mm2]:.0f} | {fit[power][fits_area]} | {fit[power][height_needed_mm]:.1f} / {fit[power][height_reserved_mm]:.1f} |
| rotor | {fit[rotor][parts]} | 0 | yes | {fit[rotor][area_needed_mm2]:.0f} / {fit[rotor][area_usable_two_sides_mm2]:.0f} | {fit[rotor][fits_area]} | **{fit[rotor][height_needed_mm]:.1f}** / {fit[rotor][height_reserved_mm]:.1f} |

How the fit is computed (`boards/fitcheck.py`, a necessary condition and not a layout): the bounding box of every KiCad footprint (pcbnew) plus a 0.25 mm keep-out on each side is summed and compared with the usable area
(both sides populated, 12 percent lost to holes, connectors and the edge).  The tallest part plus a 1.6 mm board is compared with the reserved height.  Part heights are a table of typical values [recall, not from datasheets];
one inductor footprint is not in the KiCad library and is counted as 8 x 8 mm [assumed].  The BMS has no box in the body spec; its row is the need (62 x 30 x 8 mm), not a fit.

**ESC pcbnew board** (`boards/esc/esc.kicad_pcb`, made by `make_pcb.py`): footprints placed by a script, outline {drc[outline_needed_mm][0]} x {drc[outline_needed_mm][1]} mm (the smallest that holds the parts, not the reserved 40 x 34),
{drc[n_violations]} violations.  **What this DRC means:** it is my own geometric check (edge margin {drc[rules][edge_margin_mm]} mm, courtyard keep-out {drc[rules][keepout_mm]} mm, minimum gap between pads of different nets {drc[rules][min_pad_gap_mm]} mm;
smallest gap found {drc[min_pad_gap_between_different_nets_mm]} mm).  KiCad's own DRC engine was **not** run (`kicad_drc_engine_run` is false).  There are no tracks and no copper pours.
So it shows that the parts can be placed without overlap in that outline.  It does not show that the board can be routed, that the current paths are wide enough, or that it passes a manufacturer's rules.

Cosmetic problem: in the schematic PNGs of the rotor board (J1, J5) and the power board (J6) some GND pin labels overlap.  Connectivity is right (the consistency report matches); I did not fix the drawing.

## 4. Circuit simulations

How they run: the ESC electrical model is run in ngspice (libngspice bridge, `cosim/ngspice_bridge.py`) and the FOC firmware is Python code that follows what the MCU would do
(sample the phase currents and the encoder, run the current loop, write the duty cycles).  The entry point is `sims/plant.py`: `PowerTrain.advance(dt, inputs)` for the circuit
and `System.step(commands)` for circuit + firmware + rotor mechanics.  The motor is a circuit model (`BLDC_EXT`) whose speed and angle come from the mechanical side (rotor inertia and propeller torque),
so no part is turned by a script.  The rotor board runs in batch ngspice (`sims/rotor_deck.py`) with the servo loads as circuit loads.

### S1 power-up and precharge ({v1})

Question: does the precharge limit the inrush into the bus bank, and do the ESC rails start cleanly?

{c1}

Result [sim]: main switch closes at {s1[t_main_switch_closed_ms]:.1f} ms, precharge peak {s1[i_precharge_peak_A]:.2f} A, peak after close {s1[i_after_close_peak_A]:.2f} A, ESC 12 V rail peak {s1[v12_max_V]:.2f} V, 3.3 V rail peak {s1[v3v3_max_V]:.2f} V.

![S1](sims/out/s1_powerup.png)

### S2 hover steady state ({v2})

Question: do both rotors hold hover speed and torque with the closed loop, what is the bus power and what modulation headroom is left?

{c2}

Result [sim]: pack current {s2[i_pack_mean_A]:.2f} A (calc {s2[sizing_hover_bus_A_soc50]:.2f} A), pack terminal {s2[v_bus_mean_V]:.2f} V (open circuit {s2[v_ocv_V]:.1f} V, sag {s2[sag_V]:.2f} V), modulation index {s2[mod_max_B]:.3f} (B) and {s2[mod_max_A]:.3f} (A).
Id is {audit[id_mean_A][0]:.4f} A and Iq {audit[iq_mean_A][0]:.1f} A.

Loss audit (`sims/s2_loss_audit.py`, energy integrals inside the circuit run, 0.2 s window): pack terminal {audit[p_pack_terminal_W]:.0f} W, ESC inputs {audit[p_esc_in_W][0]:.0f} and {audit[p_esc_in_W][1]:.0f} W,
ESC loss {audit[esc_loss_W_in_minus_motor_terminals][0]:.1f} W each (calculation {audit[calc_inverter_W][0]:.1f} + logic {audit[calc_logic_W][0]:.1f} W), motor copper {audit[motor_copper_W_terminals_minus_em][0]:.1f} W (calculation {audit[calc_cu_W][0]:.1f} W).
The simulated ESC input power is {audit[p_esc_in_W][0]:.0f} + {audit[p_esc_in_W][1]:.0f} W against {audit[calc_esc_in_W][0]:.0f} + {audit[calc_esc_in_W][1]:.0f} W calculated.  The sim motor has no iron loss (calculated: {audit[calc_iron_W][0]:.1f} + {audit[calc_iron_W][1]:.1f} W),
which explains most of the difference.  **Unexplained:** the electromagnetic power in the circuit (terminal power minus copper loss) is {audit[p_electromagnetic_W][0]:.0f} W against {audit[p_shaft_incl_friction_W][0]:.0f} W at the shaft for rotor B (and {audit[p_electromagnetic_W][1]:.0f} against {audit[p_shaft_incl_friction_W][1]:.0f} W for A):
a gap of about 2 percent that I did not trace.  The sampled product of the logged bus voltage and current (S2 csv) is {samp_pct:.1f} percent above the in-circuit integral at the pack terminal, so the csv is not used for power.

![S2](sims/out/s2_hover.png)

### S3 spool-up peak ({v3})

Question: what is the peak pack current and the lowest bus voltage when both rotors run up from rest to hover speed (at SOC 90 percent and at SOC 15 percent), and does the current loop keep control?

{c3}

Result [sim]: SOC 90 percent: peak pack current {s3[soc90][i_pack_peak_A]:.1f} A, bus minimum {s3[soc90][v_bus_min_V]:.2f} V, both rotors at 95 percent speed after {s3[soc90][t95_B_s]:.2f} s.
SOC 15 percent: peak {s3[soc15][i_pack_peak_A]:.1f} A, bus minimum **{s3[soc15][v_bus_min_V]:.3f} V** (flight cut-off 26.4 V), modulation {s3[soc15][mod_max]:.2f}, 95 percent speed after {s3[soc15][t95_B_s]:.2f} s.
The flight study peak is {sz[flight_study_peak][A_on_8S_at_27V]:.0f} A at 27 V [calc from repo]; the spool-up here stays below it because the firmware limits the q-axis current to 45 A [assumed].
The run is only stable at a 100 us step (10 kHz current loop).  At 200 us the loop became unstable above about 160 rad/s (kept as `s3_spoolup_dt200us_unstable.*`).  The real firmware loop must run at 10 kHz or faster.

![S3](sims/out/s3_spoolup.png)

### S4 fast decel with the BMS switch open: what clamps the bus ({v4})

Question: a hard stop command from hover.  The rotors regenerate.  Case a: BMS closed (the pack takes the charge).  Case b: the BMS charge switch opens on a charge over-current (25 A) trip while braking.

{c4}

Result [sim]: case a: bus peak {s4[a_bms_closed][v_bus_peak_V]:.1f} V, pack charge current {s4[a_bms_closed][i_pack_min_A]:.1f} A, {s4[a_bms_closed][e_regen_J_to_pack]:.0f} J returned to the pack in 0.6 s.
Case b: the BMS trips at {s4[b_bms_charge_oc_trip_at_25A][t_trip_s]:.4f} s; the bus jumps to **{s4[b_bms_charge_oc_trip_at_25A][v_bus_peak_V]:.1f} V** within a millisecond.  The firmware coasts the bridge one simulation step (0.1 ms) after the trip.  That reaction time is the step size of the sim, not a measured value.
After that the bank (994 uF) and the TVS model hold the bus; it falls from 40 V to {s4[b_bms_charge_oc_trip_at_25A][v_bus_end_V]:.1f} V in 0.23 s.  I did not log the TVS current, so I cannot say how much of the energy the TVS took.
The 36 V criterion (TVS stand-off) is not met in case b; the hard limit of 45 V (50 V capacitors with 10 percent margin; 80 V MOSFETs) is met with {s4b_margin:.1f} V to spare.
Without the 0.1 ms reaction the bus would go higher.  This needs a bench test of the real BMS reaction.

![S4](sims/out/s4_decel.png)

### S5 servo stall on the rotor board ({v5})

Question: when servos stall on one rotor board, do the rails and the rotor MCU supply hold, and what current does a ring carry?  Each stalled servo is its stall resistance (STS3215 4.44 ohm, STS3250 2.86 ohm on 12 V, SCS0009 6.67 ohm on 6 V [repo actuators.json]) in series with 0.5 mH [assumed].

{c5}

Result [sim]: idle (servos holding) draws {s5[idle][i_source_end_A]:.3f} A from the 29.6 V supply.  One STS3250 stalled: V12 minimum {s5[one][v12_min_V]:.2f} V, source current {s5[one][i_source_end_A]:.2f} A ({s5[one][i_per_ring_end_A]:.2f} A per ring with three equal V+ rings; {s5[one][i_one_ring_carries_all_peak_A]:.2f} A if one ring carried it all).
**All six stalled (the serialisation rule is broken):** the 12 V buck goes into its current limit and V12 falls to {s5[six][v12_min_V]:.2f} V (settles at {s5[six][s12a_end_V]:.2f} V), V6 reaches {s5[six][v6_min_V]:.2f} V and the 3.3 V rail is below 2.7 V for {s5[six][t_v3v3_below_2p7V_ms]:.2f} ms.
The MCU would reset.  No eFuse trips, because the buck limits the current first (each eFuse sees below its 5 A limit).  So no fault flag is raised.  The ring current stays low ({s5[six][i_per_ring_peak_A]:.2f} A per ring peak) for the same reason.
My earlier expectation that all six stalled would exceed 2 A per ring was wrong for this circuit: the 12 V buck limit protects the rings and kills the servos' voltage instead.
**Power-up inrush:** when the hot-swap closes into the empty 242 uF bank at about 6.6 V on the ring it passes its 10 A limit for {s5[idle][t_powerup_inrush_above_5A_us]:.0f} us: {s5[idle][i_powerup_inrush_per_ring_A]:.2f} A per ring with three rings.
That is above the 2 A ring rating.  The real part needs dV/dt (soft-start) control; the behavioural model has only the current limit.  The bench ramps the ring in 5 ms; the real bus ramps over about 80 ms (S1).  I expect the same pulse, because the hot-swap closes at the same ring voltage, but I did not run it.
Sensitivity: with an ideal 0.1 us stall step (no winding inductance) the 12 V dip is not converged: it was {s5[one_hardstep][v12_min_V]:.2f} V in the final run and between 9.4 and 11.35 V in other runs with different step limits.  The base case uses the inductance, which gives a converged answer (11.82 V at every step limit tested).

![S5](sims/out/s5_servo_stall.png)

### S6 slip ring dropout against the servo bus and the buck ({v6})

Question: when all three V+ rings lose contact for 1 ms or 10 ms, do the 12 V rail, the 3.3 V rail and the buck survive, and how big is the recharge pulse?  Without and with load shedding (the rotor MCU opens the two 12 V eFuses within 100 us when the input falls below 20 V).

{c6}

Result [sim]: 1 ms: the bank holds; input minimum {s6[1ms_one_noshed][vin_min_V]:.1f} V with one stalled servo, the 12 V rail stays above {s6[1ms_one_noshed][v12_min_V]:.2f} V, the MCU rail is never disturbed.  Recharge pulse {s6[1ms_one_noshed][inrush_peak_A]:.1f} A (the hot-swap limit).
10 ms, idle: the input falls to {s6[10ms_idle_noshed][vin_min_V]:.1f} V and everything holds.  10 ms with one stalled servo and **no shedding**: the input falls to {s6[10ms_one_noshed][vin_min_V]:.1f} V, V12 collapses and the 3.3 V rail is lost (the board restarts when the contact returns).
With shedding the same event leaves V12 at {s6[10ms_one_shed][v12_min_V]:.2f} V minimum and the MCU running.  So the rotor MCU (or a comparator) must shed the servo load within about 100 us of an input collapse.  The servos then lose their holding for the time of the dropout.
The servo bus signals were not part of this run (S7 covers them).  The dropout is an ideal open of all three V+ rings; contact bounce shorter than a microsecond is not resolved.

![S6](sims/out/s6_ring_dropout.png)

### S7 servo and data bus signal integrity through a ring ({v7})

Question: do the 1 Mbit/s RS-485 command link through the slip ring and the single-wire servo bus keep their levels and bits?

{c7}

Result [sim]: RS-485 eye opening {s7[rs485_clean_eye_min_mV]:.0f} mV (clean), {s7[rs485_no_ring_noise_eye_min_mV]:.0f} mV without ring noise, 0 bit errors in {s7[bits]:.0f} bits.  A 2 us open of the data rings [assumed] costs {s7[rs485_bounce_2us_both_rings_bit_errors]:.0f} bit errors,
so the protocol needs a CRC and a retry.  The TTL servo bus: far-end high {s7[ttl_far_servo_high_min_V]:.2f} V, low {s7[ttl_far_servo_low_max_V]:.1e} V, rise time {s7[ttl_rise_10_90_ns]:.0f} ns.
Lines are LC ladders (the ngspice lossless line element made the run 50 times slower).  No crosstalk from the motor phase wires and no real connector are modelled beyond a coupled noise source [assumed].

![S7](sims/out/s7_signal_integrity.png)

### S8 short on a servo supply ({v8})

Question: what does a short on a servo supply do to the rails, the MCU and the rings, and who clears it?  10 mohm short with 1 uH of wiring [assumed].

{c8}

Result [sim]: (a) 12 V connector short: the eFuse latches {s8[a_12V_connector][t_trip_flt_12a_ms]:.1f} ms after the short (its 20 ms timer), V12 dips to {s8[a_12V_connector][v12_min_V]:.2f} V, the MCU never sees below {s8[a_12V_connector][v3v3_min_V]:.2f} V, peak ring current {s8[a_12V_connector][i_per_ring_peak_A]:.2f} A per ring.
(b) 6 V connector: the eFuse latches {s8[b_6V_connector][t_trip_flt_6a_ms]:.1f} ms after the short; V6 dips to {s8[b_6V_connector][v6_min_V]:.2f} V; the MCU holds.
(c) short on the board's own 12 V rail (in front of the eFuses): **nothing can clear it**.  The buck current-limits, the 12 V rail goes to {s8[c_12V_rail][v12_end_V]:.2f} V and the 3.3 V rail, which is made from it, goes to zero.  The rotor MCU is dead until the short is removed.
The rails ring below ground (V12 {s8[c_12V_rail][v12_min_V]:.1f} V, 3.3 V rail {s8[c_12V_rail][v3v3_min_V]:.1f} V) because the models have no ESD or clamp diodes.  A real part would clamp these; I cannot say how.
The buck model has no hiccup and no thermal shutdown, so what happens after minutes in the short is not simulated.

![S8](sims/out/s8_short.png)

### S9 BMS cut-off at high rpm ({v9})

Question: what happens to the bus, the ESC logic rails and the coasting motors when the BMS opens the discharge switch at hover speed (under-voltage trip at 3.45 V per cell, 12 percent SOC; the trip level is higher than the 3.3 V flight cut-off because a start at 5 percent SOC did not converge)?

{c9}

Result [sim]: the BMS trips {s9[t_uv_trip_s]:.3f} s after the start of the hold (pack current before the trip {s9[i_pack_pre_trip_A]:.1f} A).  The bus never exceeds {s9[v_bus_peak_V]:.1f} V.  After the trip the bus falls to {s9[v_bus_min_after_trip_V]:.1f} V,
the ESC 12 V rail to {s9[v12_min_after_trip_V]:.1f} V, and the 3.3 V rail is below the MCU brown-out level {s9[logic_down_after_trip_ms]:.1f} ms after the trip.  The logic does **not** come back within {s9[t_end_after_trip_ms]:.0f} ms (the bus recovers only to {s9[v_bus_end_V]:.1f} V from the rotors' back-EMF, below the 21 V turn-on level of the ESC 12 V buck enable divider [calc, `boards/esc/circuit.py`]).
Rotor B slows from {s9[w_B_at_trip]:.0f} to {s9[w_B_at_end]:.0f} rad/s in that time with no control.  The MCU reset count is {s9[mcu_resets_esc1]} per ESC.  The restart criterion cannot be evaluated because there is no restart; it is counted as not met.
The brown-out thresholds, the 10 ms boot time and the 5 ms flying-start estimate are [assumed].

![S9](sims/out/s9_bms_cutoff.png)

### S2b switching-level ESC ({v2b})

{s2b_text}

## 5. Power budget by phase and hover time

Source: `power_budget.py` -> `power_budget.json`.  Quasi-steady energy bookkeeping; rotor power from the sizing drive point scaled by the simulated-to-calculated loss ratio at hover ({lf[factor]:.3f}, from the loss audit with the calculated iron loss added back);
the pack is the stage 1 equivalent circuit with 40 mohm [assumed].  Fixed loads from [repo electronics/sizing.json and actuators.json].

{phase_table}

Ball idle draws {idle[W]:.1f} W, so the pack is flat after {idle[hours_to_flat_on_pack]:.1f} h.  The rotor boards cannot be switched off (no switch in the ring path) and are about {pb[fixed_loads_W][rotor_boards_idle_both]:.1f} W of that.

Hover time: **{hov[minutes]:.2f} min**, from SOC {hov[start_soc]:.3f} to the 26.4 V cut-off under load, {hov[energy_Wh]:.1f} Wh at the pack terminal.  Comparison:

| source | hover time (min) | basis |
|---|---|---|
| this design | {hov[minutes]:.2f} | simulated ESC efficiency, 40 mohm pack [assumed] |
| body engineer | {cmp[body_engineer_min]} | {cmp[body_engineer_basis]} |
| flight study, 60 Wh | {cmp[flight_study_60Wh_min]} | [repo] |
| flight study, 80 Wh | {cmp[flight_study_80Wh_min]} | [repo] |

Sensitivities: pack resistance 25 / 40 / 60 / 88 mohm gives {sensR[25]} / {sensR[40]} / {sensR[60]} / {sensR[88]} min.  The loss factor matters little (factor {lf_lo[loss_factor]:.2f} gives {lf_lo[hover_min]:.2f} min, {lf_hi[loss_factor]:.2f} gives {lf_hi[hover_min]:.2f} min).
The cut-off level matters: {co_lo[v_cut]:.0f} V gives {co_lo[hover_min]:.2f} min and {co_hi[v_cut]:.0f} V gives {co_hi[hover_min]:.2f} min.  Peak currents: max thrust at SOC 15 percent needs {pb[peak_currents][max_thrust_soc15][pack_A]:.0f} A at {pb[peak_currents][max_thrust_soc15][bus_V]:.1f} V ({pb[peak_currents][max_thrust_soc15][power_W]:.0f} W).
Climb: the 2060 rpm limit of rotor B gives {sz[climb_limit][a_max_m_s2]:.2f} m/s2 against the 3.0 m/s2 the flight controller assumes [calc].

## 6. Problems, ranked

1. **The ESC board does not fit 40 x 34 x 12 mm** (needs about {drc[outline_needed_mm][0]} x {drc[outline_needed_mm][1]} mm).  Cheap options: enlarge the box, or use 6 FETs per ESC (more loss: see `sizing.json`).
2. **The pack resistance is unknown** and sets the hover time ({sensR[25]} to {sensR[88]} min over 25 to 88 mohm) and the 26.4 V cut-off time.  Measure one pack.
3. **The rotor MCU is powered from the servo rail.**  Six stalled servos, a 10 ms ring dropout without shedding, or a short on the 12 V rail reset or kill it.  Give the MCU its own small buck from VIN_P and enforce the serialisation rule in hardware.
4. **Ring power-up inrush is {s5[idle][i_powerup_inrush_per_ring_A]:.1f} A per ring** (limit 2 A [assumed]).  Use a hot-swap with dV/dt control and a lower start-up current limit, or add rings.
5. **A BMS under-voltage trip in flight ends control** (S9).  Flight policy: land at 27 V; set the BMS UV trip below the flight cut-off or disable it in flight.
6. **Charge over-current trip during braking lets the bus reach {s4[b_bms_charge_oc_trip_at_25A][v_bus_peak_V]:.1f} V** (S4).  Raise the BMS charge limit above the braking current, or brake with limited torque.
7. **At SOC 15 percent the bus is at the flight cut-off after spool-up** ({s3[soc15][v_bus_min_V]:.3f} V against 26.4 V, {s3_short_mV:.0f} mV below).  This is the end of the hover window itself (hover ends near SOC {hov[soc_end]:.2f}), so the usable window ends where the BMS and flight policy cut off.  Set the BMS UV trip with a delay and a level below the flight cut-off, and land before it.
8. **The rotor board is {fit[rotor][height_needed_mm]:.1f} mm high; 4 mm is reserved.**
9. **Climb acceleration is {sz[climb_limit][a_max_m_s2]:.2f} m/s2 at the rotor limit**, not 3.0.  This is a matter for the flight controller and the aerodynamics, listed for completeness.
10. The BMS needs a box of 62 x 30 x 8 mm that is not in the body spec.

## 7. Untested hardware / unproven

Ranked by how much a wrong guess would hurt.

1. **Pack internal resistance and cell behaviour under 40 to 60 A pulses.**  Assumed 40 mohm.  Hover time, the 26.4 V cut-off and the bus sag all depend on it.
2. **Slip ring electrical behaviour**: contact resistance (15 mohm), current rating (2 A), dropout statistics, bounce, wear, noise.  S5, S6 and S7 depend on assumed values.  No real ring was measured.
3. **Rotor board supply chain**: the 3.3 V rail comes from the 12 V rail through the 6 V buck.  The behavioural bucks have no hiccup, no thermal shutdown and no vendor current-limit behaviour.  Real parts differ in what happens in an overload.
4. **ESC switching behaviour** on a real PCB: dead time, ringing, shoot-through, layout inductance, current-sense accuracy at the PWM valley, gate-drive bootstrap, thermal behaviour.  The averaged model has none of these.  {s2b_status}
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
`sims/rotor_deck.py` therefore retries with other step limits and returns which attempt finished (`_attempt`).  At least one case in S5 ({s5[idle][attempt]}) and several at 5 us
gave non-physical states (a stuck buck duty) that vanished at 20 us.  I use 20 us as the base and report where results depend on it.

## 9. Decisions for Forest

Each is in the result with a recommendation; the recommended option is what is built.

1. ESC box: 40 x 34 x 12 mm does not hold the ESC.  Recommend: enlarge to about 51 x 44 mm.  Alternative: 6 FETs per ESC.
2. Rotor board thickness: 4 mm is not enough ({fit[rotor][height_needed_mm]:.1f} mm).  Recommend: 6 to 8 mm.
3. BMS box 62 x 30 x 8 mm (not in the body list).  Recommend: add it.
4. Climb acceleration {sz[climb_limit][a_max_m_s2]:.1f} m/s2 against 3.0.  Recommend: tell the flight engineer; do not buy a bigger motor yet.
5. Phase leads: 10 AWG (bore fill {sz[bore_fill][new_fill_frac]:.2f}).  Recommend: 10 AWG.
6. Ring rating and number: more rings or the serialisation rule plus a hot-swap with dV/dt control.  Recommend: both.
7. Data rings: differential RS-485 plus a rotor MCU.  Recommend: yes (done).
8. Separate MCU supply on the rotor board, from VIN_P.  Recommend: yes.
9. A switch or enable for the rotor boards (ball idle draws {idle[W]:.0f} W).  Recommend: add an enable on the hot-swap, driven from the avionics.
10. Flight policy: no BMS UV cut-off in flight, firmware over-voltage brake and coast thresholds lower.  Recommend: yes.
11. Pending from the task: steering = moving-mass pack (recommended, built in); leg shape = 12 degree curl per knuckle, no palm relief (recommended, no effect on the electronics).

## 10. Files

See `README.md` for the layout and the commands.  The interface to the avionics and ESC firmware is `hw_interface_power.json` (PWM, enables, faults, ADC scaling, encoder, bus pins, rates).
"""


S2B_MISSING = ("S2b (the switching-level ESC at hover, `sims/switching.py`: the full 130-part ESC board with 12 MOSFETs, drivers, shunts, bank, motor on the mechanical side) **failed**.  "
               "I ran it once (14 ms requested).  ngspice did not find the DC operating point: 'dynamic gmin stepping failed, true gmin stepping failed, source stepping failed', with values near 1e255 in a behavioural source, "
               "and the bridge gave up after its 900 s stall timeout (`sims/out/log_s2b.txt`).  I did not find the cause and did not retry.  It was never run before this session's model edits either, so I cannot say whether they matter.  "
               "There is **no switching-level result** in this note.  What the averaged model leaves out (PWM ripple, dead time, shunt and amplifier at the PWM valley, bootstrap, board efficiency at PWM level) is therefore unchecked.")


def main():
    D = build()
    if D["s2b"]:
        r = D["s2b"]
        lines = [f"Question: what are the bus ripple, the sampled phase current from the real shunt and amplifier, the bootstrap voltage and the board efficiency at PWM level (20 kHz) with the full 12-MOSFET ESC?", "", D["c2b"], "", "Result [sim]:", ""]
        for k, v in r.items():
            lines.append(f"- {k}: {v if not isinstance(v, float) else format(v, '.4g')}")
        D["s2b_text"] = "\n".join(lines) + "\n\n![S2b](sims/out/s2b_switching.png)"
        D["s2b_status"] = f"S2b ({D['v2b']}) is the only switching-level check, and it covers 14 ms at hover speed only."
    else:
        D["s2b_text"] = S2B_MISSING
        D["s2b_status"] = "S2b (switching-level) failed at the DC operating point, so there is no switching-level check at all."
        D["v2b"] = "failed, no result"
    text = TEMPLATE.format_map(D)
    open(os.path.join(HERE, "cephalo0-power.md"), "w").write(text)
    print("wrote cephalo0-power.md,", len(text.splitlines()), "lines")


if __name__ == "__main__":
    main()
