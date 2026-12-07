"""Writes hw_interface_power_v3.json (every net that the firmware and the plant model see, with units, levels, pins and thresholds, plus the answer to each request of
firmware/hw_interface_changes.json) and hw_interface_changes_avionics.json (what the avionics board, the firmware tables and the firmware documents must change).
python3 make_interfaces.py   (reads pinmap_v2.json, the circuit json of each board, sims/out/*.json, pin_crosscheck.json, boards/esc/drc_report.json)
Provenance tags are in the strings: [calc] computed here from the part values of the schematics; [sim] from sims/out; [CAD] from body3; [repo] copied from a repo file; [web] public search
text only (no datasheet was opened); [recall] unverified memory; [assumed] assumption of this design.  Nothing here was checked on hardware.
hw_interface_power_v2.json (stage 6) is kept in baseline/ for comparison: python3 make_interfaces.py does not touch it."""
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
J = lambda *p: json.load(open(os.path.join(HERE, *p)))
pm = J("pinmap_v2.json")["mcus"]
circ = {b: J("boards", b, f"{b}_circuit.json")["parts"] for b in ("esc", "rotor", "power", "bms")}


def sim(n, key="results"):
    """the results block of sims/out/<n>.json; the older new-in-v3 sims (s_budget, s_standup_current) write their numbers at the top level"""
    f = os.path.join(HERE, "sims", "out", n + ".json")
    if not os.path.exists(f):
        return {}
    d = J("sims", "out", n + ".json")
    return d.get(key) if key in d else d


cross = J("pin_crosscheck.json")
drc = J("boards", "esc", "drc_report.json")
fit = J("boards", "fit_report.json")
hvs = J("fit_body2", "housing_vs_esc.json")
park = J("..", "..", "body3", "park_spec.json")
pose = J("..", "..", "body3", "pose_sense.json")


def parts_on(board, net):
    return [dict(ref=r, type=p["type"], value=p["value"]) for r, p in circ[board].items() if net in p["nets"].values() and not p["type"].startswith("MCU")]


def mcu_rows(key, board):
    rows = []
    for s in pm[key]["signals"]:
        rows.append(dict(signal=s["signal"], pad=s["pin"], pin_number=s["pin_number"], function=s["function"], direction=s["dir"], net=s["net"], note=s.get("note", ""),
                         level="3.3 V CMOS" if s["kind"] != "adc" else "0 to 3.3 V analog", parts_on_net=parts_on(board, s["net"])))
    return rows


def rnd(x, n=3):
    return None if x is None else round(float(x), n)


# ------------------------------------------------------------------------------------------------ CAN FD bit counts (calc)
def canfd_frame_us(nbytes, nominal=1e6, data=4.048e6, stuff=0.0):
    """Duration of one CAN FD frame with 11-bit identifier and bit rate switch.  Arbitration phase 17 bits (SOF, ID 11, RRS, IDE, FDF, res, BRS) and the tail ACK, ACK delimiter, EOF 7, IFS 3 = 12 bits
    at the nominal rate; data phase ESI, DLC 4, data, stuff count 4, CRC (17 bits up to 16 bytes, 21 above), fixed stuff bits in the CRC field (one per 4 bits), CRC delimiter at the data rate.
    stuff = extra fraction on the variable-stuffed bits (0.0 typical-random lower bound, 0.2 worst case)."""
    crc = 17 if nbytes <= 16 else 21
    arb = 17 * (1 + stuff) + 12
    dat = (1 + 4 + 8 * nbytes) * (1 + stuff) + 4 + crc + math.ceil((crc + 4) / 4) + 1
    return arb / nominal * 1e6 + dat / data * 1e6


can = {}
for nb in (8, 16, 20):
    can[f"{nb}_bytes_us"] = dict(typical=rnd(canfd_frame_us(nb), 1), worst_stuffing=rnd(canfd_frame_us(nb, stuff=0.2), 1))
load_old = (can["8_bytes_us"]["typical"] + can["16_bytes_us"]["typical"]) * 500 / 1e6
load_new = (can["8_bytes_us"]["typical"] + can["20_bytes_us"]["typical"]) * 500 / 1e6
load_new_w = (can["8_bytes_us"]["worst_stuffing"] + can["20_bytes_us"]["worst_stuffing"]) * 500 / 1e6

# ------------------------------------------------------------------------------------------------ simulation results used below
ocb = sim("s_ocbrk")
ringfeed = sim("s_ringfeed")
pack = sim("s_pack")
sag = sim("s_logic_sag")
bud = sim("s_budget")
sup = sim("s_standup_supply")
cur = sim("s_standup_current")
uv = sim("s_uv_estimator")
lockin = sim("s_lockin")
hold = sim("s_holdup")
th3 = sim("s_thermal3")
s1 = sim("s1_powerup")
s1b = sim("s1b_precharge_exit")
s5 = sim("s5_servo_stall")
s7b = sim("s7b_servo_bus_od")
s9 = sim("s9_bms_cutoff")


def chain_row(case, v):
    for r in bud.get("chain", []):
        if r["case"] == case and abs(r["v_pack"] - v) < 1e-6:
            return r
    return {}


b264 = chain_row("budget 8.5 A", 26.4)
b224 = chain_row("budget 8.5 A", 22.4)
st264 = chain_row("stall sum 13.8 A", 26.4)

esc_ntc = parts_on("esc", "NTC_W")
hw = {
    "meta": dict(file="hw_interface_power_v3.json", written_by="make_interfaces.py", supersedes="design2/baseline/hw_interface_power_v2.json (stage 6) and electronics/design/hw_interface_power.json (stage 3/4)",
                 tags="[calc] from part values, [sim] from sims/out, [CAD] body3, [repo] repo file, [web] public search text only, [recall] unverified memory, [assumed] design assumption; no datasheet was read; every part class is [recall] or [web]",
                 rules="Owner principle (Forest 2026-12-05): the electronics do in simulation what they do in real life; every threshold below is a part value of a schematic or a simulation result, not a script constant. Nothing was checked on hardware.",
                 pin_crosscheck=dict(checks=cross["n_checks"], ok=cross["n_ok"], documented_changes=cross["n_change"], fails=cross["n_fail"], script="design2/pin_crosscheck.py")),
    # ============================================================================================ answers to firmware/hw_interface_changes.json
    "answers_to_firmware_requests": {
        "D1": dict(status="ACCEPTED as proposed", answer="Winding NTC on PB14 (ADC1_IN5), net NTC_W, as requested. ESC board: the NTC is in the motor harness (connector J6 MOTOR NTC, 2 pins), the divider is on the board: " + ", ".join("%s %s %s" % (x["ref"], x["type"], x["value"]) for x in esc_ntc) +
                   " (3.3 V analog supply - 10 k - NTC - ground; 1 k series and 100 nF at the pin) [calc]. The 130 C abort and the 115 C derate stay in firmware.",
                   pad="PB14", pin_number=[s["pin_number"] for s in pm["ESC"]["signals"] if s["signal"] == "ADC_NTCW"][0],
                   thermal_note="winding at the end of the 164 s hover: %s C with R12 (stator to mast) 0.25 K/W [assumed]; it reaches the 130 C abort only if R12 >= %s K/W; max thrust held to the pack limit (about %s s) gives %s C [sim s_thermal3]. R12 needs a bench test: at 2 K/W the abort comes at %s s, before the hover ends." % (
                       rnd(th3.get("B_winding_end_of_hover_C"), 1), rnd(th3.get("B_R12_for_130C_at_end_of_hover_K_per_W"), 2), rnd(th3.get("B_max_thrust_pack_limited_duration_s"), 0), rnd(th3.get("B_max_thrust_pack_limited_winding_C_at_R12_0p25"), 0), rnd(th3.get("B_info_R12_2_time_to_130C_s"), 0))),
        "D2a": dict(status="OBSOLETE (the part is gone)", answer="body3 has no A solenoid: park A is two seam servos on rotor B that put pins into two lugs on rotor A [CAD body3 park_spec.json]. The power board no longer has a solenoid driver: J6.6 (EN_SOL) is GROUND, flight board pad PF2 is free. "
                   "The seam servos are bistable (detent 8 N holds each end with no power [CAD]); they are driven over the rotor B servo buses, so there is no hold current to answer. The questions about duty and a pull-in pulse disappear. "
                   "(The stage 6 power board could not pull the repo solenoid in over 9 mm: sims/s_sol.py, moved to baseline.)",
                   firmware_change="stop driving EN_SOL; park A = SERVO_MOVE of the two seam servos on rotor B (ids below)"),
        "D2b": dict(status="ANSWERED, one choice for Forest", answer="Recommended: the B park pin servo is an SCS0009-class BUS servo on the flight board steering bus (one more id; the position read-back replaces a limit switch). Supply: J5 of the power board, 5 V through the eFuse U7 "
                   "(limit 1.5 A, enable EN_LOCKB PD13, fault FLT_LOCKB PE14 active low, 10 k pull-up). One SCS0009-class servo stalls at 0.9 A at 6 V [CAD park_spec.json, recall]; 5 V gives less [recall]. "
                   "If the part is a PWM micro servo instead: LOCKB_PWM (PE2, TIM3, 50 Hz) stays; the pulse widths belong to the servo that is bought: 1000 / 2000 us are firmware [assumed] and stay until then. "
                   "Hold: the detent keeps each end with no power [CAD], so EN_LOCKB can drop about 1 s after each move (the firmware may keep it on: harmless, 0.9 A stall limit of the servo, 1.5 A eFuse). FLT_LOCKB is active low [calc: 10 k pull-up, eFuse pulls low].",
                   decision="bus servo or PWM servo (decisions_for_forest)"),
        "D2c": dict(status="ANSWERED", answer="PARK_A_IN (PE9) and PARK_A_OUT (PF10) are removed from the plan (no A pole pin on the fixed body); the pads are free. PARK_B_IN (PD10) and PARK_B_OUT (PD9) stay as inputs for a Hall switch on the B bracket "
                   "and a magnet in the pin (body3 suggestion, NOT drawn in body3 [assumed]): ACTIVE LOW (low = pin in that position), open-drain output, pull-up needed on the flight board: 100 k to 3.3 V with 10 nF at the pin "
                   "(same circuit as the rotor bolt-in inputs, sims/s_lockin.py); the firmware must set the internal pull-up (40 k [recall]) or the board gets the 100 k. The seam pins have no sensor: their state is the servo position read-back (bus id 4 on rotor B, below).",
                   polarity="active low, open drain, 100 k pull-up, 10 nF"),
        "D3": dict(status="NO ELECTRICAL ANSWER", answer="The scale of the SCS0009 is a bench fact (read the angle limit registers of the real servo). The boards do not depend on it. The pose windows of body3 are in counts at 0.0879 deg per count (4096 per turn); "
                   "with 0.293 deg per count (1024 over 300 deg) they are 3.3 times fewer counts: the crank window of the propeller pose would be about 7 counts instead of 24.6 [calc]."),
        "D4": dict(status="NO HARDWARE CHANGE", answer="The kill path stays: FAULT_N low (flight board or dead flight board, 10 k pull-down on the ESC) -> AND gate -> TIM1 break. With the 200 uF hold-up the ESC logic keeps running after a bus collapse "
                   "(%s ms at 0 V bus, 1.4 W [sim s_holdup]), so a silent ESC after a BMS trip is now an ESC that can still send its fault frame." % rnd(hold.get("H2_hold_time_200uF_ms"), 1)),
        "D5": dict(status="ANSWERED: the stall-sum budget is replaced", budget_mA_at_12V=8500,
                   answer="Set ROTOR_BUDGET_MA = SQ_BUDGET_MA = 8500 mA at 12 V, counted with the TORQUE LIMIT of each servo, not its stall current. Torque limits (body3, rev 6.1 [repo]): crank 3.9 N m = %s A, winch 0.60 N m = %s A, one arm swing %s A, two arms on one board %s A [calc s_budget]. "
                   "Margin: 8.5 A is %s x the two-arm sum at the limits (%s A), 0.71 x the 12 V buck limit (12 A), 0.94 x the I12_HI flag (9.0 A). The stall sum of two arms (13.8 A) is NOT allowed: it exceeds the buck and the ring (see below). MOVE9 must carry the torque limit "
                   "(%s) on every crank and winch move that can stall. At a pack of 26.4 V the ring carries %s A in total at the budget (%s %% of the 2 A of each of three V+ rings) [sim/calc s_budget]." % (
                       rnd(bud.get("current_at_limit_A", {}).get("crank"), 2), rnd(bud.get("current_at_limit_A", {}).get("winch"), 2), rnd(bud.get("arm_swing_at_limit_A"), 2), rnd(bud.get("board_two_arms_at_limit_A"), 2),
                       rnd(bud.get("budget_margin_over_two_arms_at_limit"), 2), rnd(bud.get("board_two_arms_at_limit_A"), 2), "crank 3.9 N m, winch 0.60 N m", rnd(b264.get("i_ring_total_A"), 2), rnd(b264.get("pct_of_2A"), 0)),
                   sequencing_constraint="stand-up only with the loaded pack above 26.4 V (the supply sim passes there at the budget and at the plant peak of 7.0 A); both arms of one rotor board may move together within 8.5 A; a plant peak of %s A for %s s above 5 A was measured on rotor board A [sim s_standup_current]" % (
                       rnd(bud.get("plant_peak_board_A", {}).get("sync"), 1), "about 0.6"),
                   hardware_if_ignored="stall sum 13.8 A at 26.4 V: both 12 V arm eFuses latch off at %s ms [sim s_standup_supply]; the servos lose power, the MCU (own 3.3 V buck) stays up" % rnd(sup.get("stall_sum_26.4V", {}).get("t_trip_flt_12a_ms"), 1)),
        "D6": dict(status="NO HARDWARE CHANGE", answer="none"),
        "SB1": dict(status="INFO, no hardware change", answer="The sensor board is not drawn in design2. The barometer is on the flight board (avionics hw_interface.json), as the firmware found. Nothing to change here."),
        "SB2": dict(status="CONFIRMED from the pin data", answer="Pin plan: SENSOR LINK_TX = %s, LINK_RX = %s, LINK_DE = %s (pad and package pin number from the KiCad symbol library [kicad-lib]). Package pin 23 is 'PA12 [PA10]' (dual-bonded pad, reset value of the remap bit selects PA12 [recall]); the plan uses PA12 for LINK_DE. "
                   "The sensor board has no schematic in design2: the avionics engineer must check the wire on the board." % tuple("%s (pin %s)" % (s["pin"], s["pin_number"]) for s in [t for n in ("LINK_TX", "LINK_RX", "LINK_DE") for t in pm["SENSOR"]["signals"] if t["signal"] == n])),
        "STEER1": dict(status="INFO", answer="No hardware change. The flight board steering bus is LPUART1 single wire with a tri-state buffer enabled by STEER_DIR (PB0); it hears its own transmission unless the buffer or the UART half-duplex mode blocks it: the master must drop the echo (as on the rotor buses)."),
        "CLK1": dict(status="ANSWERED; one finding", answer="The stage 6 ESC board had NO crystal: PF0 and PF1 were open (the MCU block left them unconnected). v3 adds Y1, 8 MHz, 3.2 x 2.5 mm, with 2 x 10 pF load capacitors [assumed values], on PF0/PF1: this is the HSE the firmware assumes. "
                     "The flight board is not in design2 (avionics engineer). The 4.048 Mbit/s data phase (+1.19 %) is accepted by the hardware: both ends of each ESC bus are the same firmware family at 85 MHz; the transceiver class is rated 5 Mbit/s [recall]. "
                     "Alternative for the firmware: a 20 MHz crystal gives exact 1 and 4 Mbit/s with the FDCAN clock taken from HSE and 170 MHz CPU [recall: clock tree not checked]; not built."),
    },
    # ============================================================================================ cosim D1: current budget
    "current_budget": dict(
        question="Can the rotor board supply the stand-up?  Answer: yes at the torque-limited budget of 8.5 A at 12 V per rotor board and a loaded pack of at least 26.4 V; no for the stall sum (13.8 A).",
        budget_A_at_12V=8.5, budget_mA_firmware=8500,
        servo_currents=dict(stall_A=bud.get("servo_stall_A"), torque_limit_Nm=bud.get("torque_limit_Nm"), current_at_limit_A=bud.get("current_at_limit_A"), arm_swing_at_limit_A=bud.get("arm_swing_at_limit_A"), two_arms_stall_sum_A=bud.get("board_two_arms_stall_sum_A"),
                            two_arms_at_limit_A=bud.get("board_two_arms_at_limit_A"), prov="[repo rev5/arms_actuators.json, rev6 torque limits] [calc]"),
        plant=dict(peak_board_A=bud.get("plant_peak_board_A"), peak_board_B=bud.get("plant_peak_board_B"), prov="[sim] s_standup_current.py (co-simulation of the stand-up with the two servo currents)"),
        chain_at_26p4V_budget=b264, chain_at_22p4V_budget=b224, chain_at_26p4V_stall_sum=st264,
        limits=dict(ring_per_V_plus_ring_A=2.0, ring_rating_prov="[web] SenRing SNM022A-12 reseller listing: 2 A per circuit, 250 to 300 rpm (NOT the rotor speed of 1770 to 2080 rpm: see unproven)",
                    hot_swap_U1=dict(part_class="TPS2663 family [web search result: 4.5 to 60 V, 31 mohm, 0.6 to 6 A adjustable]", limit_A=5.5, per_V_plus_ring_A=1.83),
                    buck_12V=dict(part_class="LT8648S family [web search result: 42 V, 15 A class]", limit_A=12.0, inductor_uH=4.7, shunt_mohm=3.0),
                    arm_efuse_A=5.0, six_V_efuse_A=2.0, I12_HI_flag_A=9.0, power_board_ring_feed=dict(limit_A=5.5, fuse_F2_A=15.0, J1_connector_A=20.0, both_feeds_A=11.0)),
        supply_sim=dict(budget_29p6V=sup.get("budget_29.6V"), budget_26p4V=sup.get("budget_26.4V"), plant_peak_26p4V=sup.get("plant_peak_26.4V"), stall_sum_26p4V=sup.get("stall_sum_26.4V"), prov="[sim] s_standup_supply.py"),
        thermal=dict(rotor_board_W=th3.get("C_rotor_losses"), board_C_end_hover=th3.get("C_hover_board_C_end"), burst_adiabatic_K=th3.get("C_burst_at_budget"), prov="[sim] s_thermal3.py, constants [assumed] (20 g, 18 J/K, 15 K/W)"),
        precharge_effect_of_holdup=dict(t_close_ms_soc90=rnd(s1.get("t_main_switch_closed_ms"), 1), t_close_ms_stage6=92.8, e_per_precharge_resistor_J=rnd(s1.get("e_per_resistor_J"), 3), limit_J=0.3,
                                        note="the two 200 uF hold-up banks slow the BMS precharge from 92.8 to about 130 ms and raise the energy in each of the three 68 ohm resistors to about 0.26 J of 0.3 J [sim s1_powerup]: the 150 ms limit [assumed] has 20 ms left"),
    ),
    # ============================================================================================ hold-up
    "holdup": dict(
        why="stage 6 S9: hard BMS trip at hover collapsed the bus in about 3 ms; the ESC logic died 3.1 ms after the trip and both MCUs reset twice",
        parts=dict(R42="4.7 ohm, 2512, 2 W class (pulse rated)", D7="Schottky 60 V 1 A class, model without junction capacitance", C47_C48="2 x 100 uF 50 V aluminium electrolytic, 8 x 12 mm radial, OFF-BOARD beside the ESC housing, pads J7", C49="1 uF 50 V ceramic",
                   volume_cm3=rnd(2 * math.pi * 0.4 ** 2 * 1.2, 2), prov="[calc]/[assumed] sizes; ESR 0.3 ohm [assumed]"),
        sizing=dict(C_needed_uF=rnd(hold.get("calc_C_needed_uF"), 0), C_fitted_uF=hold.get("calc_C_fitted_uF"), assumptions=hold.get("calc_assumptions")),
        charge=dict(peak_A_at_30V_step=rnd(hold.get("calc_charge_peak_A_at_30V_step"), 1), energy_in_R42_mJ=rnd(hold.get("calc_charge_energy_in_R_mJ_at_30V_step"), 0), tau_ms=rnd(hold.get("calc_tau_charge_ms"), 2),
                    can_voltage_fraction_at_43p3V=hold.get("calc_can_voltage_fraction_of_50V_rating_at_43p3V_S4_peak")),
        replay_of_stage6_s9=hold.get("H1_replay"), hold_time_vs_C_uF=hold.get("H2_collapse_to_0V_hold_time_vs_C_uF"), hold_time_200uF_ms=rnd(hold.get("H2_hold_time_200uF_ms"), 1),
        answer_does_the_ESC_regain_control="The logic never resets in the replay (3.3 V stays at 3.328 V, 12 V at 11.99 V). The ESC firmware sees its own UV trip at 21 V (cx_esc.c) and its safe-state write is inside the %s ms of hold at 0 V bus. "
                                          "It does not regain TORQUE control: the discharge FET of the BMS is open, the bus is not fed (the bus recovers to %s V in the replay from the motor and bank energy only). What it regains is the right to report: a fault frame and a safe state, no reset loop." % (
                                              rnd(hold.get("H2_hold_time_200uF_ms"), 1), rnd((hold.get("H1_replay") or {}).get("vbus_end_V"), 0)),
        limits="[sim] s_holdup.py is a REPLAY of the stage 6 S9 bus voltage into the new board netlist plus a collapse to 0 V test; the full S9 co-simulation with the v3 netlist runs now too (s9_bms_cutoff.json: logic outage 0.0 ms, 0 MCU resets after the trip, bus minimum 8.6 V, bus at 14.7 V 289 ms after the trip) [sim].",
    ),
    # ============================================================================================ UV warning
    "uv_warning": dict(
        hardware=dict(falling_V=27.04, rising_V=28.04, formula="COMPREF reference 1.242 V [assumed], 100 k / 4k7 with 330 k hysteresis, 2u2 filter [calc]", output="UV_WARN_N, push-pull 3.3 V, low = warning, power board J8.5 -> flight board PB15",
                      warn_to_trip_s_by_pack_R_mohm={"30": rnd(uv.get("nominal", {}).get("P0_R30", {}).get("warn_to_trip_s"), 0), "40": rnd(uv.get("nominal", {}).get("P0_R40", {}).get("warn_to_trip_s"), 0),
                                                     "50": rnd(uv.get("nominal", {}).get("P0_R50", {}).get("warn_to_trip_s"), 0), "60": rnd(uv.get("nominal", {}).get("P0_R60", {}).get("warn_to_trip_s"), 0)},
                      prov="[sim] s_uv_estimator.py (DC pack model, constant-power hover 1255 W, trip at 2.8 V per cell loaded)"),
        finding="Electronics alone cannot give 60 s [assumed landing time] for every pack: the voltage threshold at the power board gives 31 to 76 s for pack resistance 30 to 60 mohm. A fixed IR compensation (45 mohm) still leaves %s %% of the Monte Carlo packs under 60 s." % rnd(100 * uv.get("monte_carlo", {}).get("P1", {}).get("frac_below_60s", float("nan")), 1),
        flight_board_estimate_spec=dict(
            policy="P2: coulomb counter + resistance from the take-off current step + a table of the remaining hover time to the trip; warn when t_trip(SOC_est, R_est) <= T_WARN",
            T_WARN_s=uv.get("P2_T_WARN_s"), result=uv.get("monte_carlo", {}).get("P2"), first_percentile_s=rnd(uv.get("monte_carlo", {}).get("P2", {}).get("p01_s"), 0),
            flight_time_given_up_s=rnd(uv.get("flight_time_given_up_s"), 0),
            inputs="pack current (power board J6.11 ADC_IIN, scale from the current sensor), loaded pack voltage (flight board ADC), rest voltage before spool-up, flight time",
            R_est="R_est = (V_rest - V_hover) / (I_hover - I_rest), averaged 3 s after the spool-up, assumed error sigma 3 mohm (V noise 20 mV, I error 1 A) [assumed]",
            SOC_est="SOC from the rest voltage via the OCV table (error sigma 3 % SOC [assumed]); then SOC_est = SOC_rest_est - integral(I dt) / 2.7 Ah; the true capacity is 85 to 100 % of 2.7 Ah [assumed]: SOC_est is optimistic in an aged pack",
            table=dict(shape=uv.get("table_shape"), axes="SOC 0..1 in 51 steps, pack R 20..80 mohm in 13 steps, value = seconds of hover until the BMS trip at constant power [sim s_uv_estimator.table()]"),
            priority="the hardware warning stays as the backstop: whichever comes first wins",
            flight_policy_if_electronics_alone_cannot="land on the estimate; with only the 27.04 V hardware warning plan for 31 s (30 mohm pack)",
            prov="[sim] sigmas [assumed]"),
    ),
    # ============================================================================================ park servos and pose sense (body3)
    "park_and_pose": dict(
        seam_servos_A=dict(count=2, azimuth_deg=park["A_seam"]["az_deg"], model="SCS0009 class bus servo, 6 V, 0.9 A stall [CAD/assumed]", on="rotor B",
                           supply="6 V from the rotor B board: one seam servo on each of the two 6 V eFuse branches (2.0 A limit; lock servo 0.9 A + seam servo 0.9 A = 1.8 A at stall), arm-harness connector J11 (arm 1) and J12 (arm 3), pin 1 'S6x'",
                           bus_id="4 on rotor B bus A (seam servo 1, az 143) and 4 on rotor B bus B (seam servo 2, az 323) [assumed ids; body3 asked for both on bus B: the 2.0 A branch limit cannot carry three servos on one branch]",
                           current="0.9 A stall at 6 V each, one at a time in the sequence [CAD]; 6 V buck load rises by at most 0.9 A on one branch",
                           holding="none: bistable detent 8 N holds each end with no power [CAD]; the pins are retracted in flight"),
        B_pin_servo=dict(model="SCS0009 class", on="fixed body, flight board steering bus (recommended) or PWM", supply="5 V, power board J5 through eFuse U7 1.5 A, EN_LOCKB (PD13), FLT_LOCKB (PE14)", note="2 wires of J5 + the bus wire in the mast bore: 3 wires [CAD body3 changes_for_others.md item 3]"),
        pose_sense_inputs=dict(
            where="rotor board J5 BOLT HALLS, 10 pins: 1 HALL0 (3.3 V through 100 ohm for arm 0/1), 2 GND, 3 LOCK1, 4 LOCK2, 5 LOCK3, 6 HALL1 (3.3 V through 100 ohm for arm 2/3), 7 GND, 8 LOCK4, 9 LOCK5, 10 LOCK6; the wire is 28 AWG [CAD pose_sense.json]",
            per_pin="100 k pull-up to 3.3 V on the board, 1 k series, 10 nF to ground at the MCU pin (1 ms with the pull-up), MCU debounce 5 ms [repo]; Hall switch is omnipolar open drain: low = bolt in the jaw",
            use=dict(rotor_A="arm 0: LOCK1 (L2); arm 2: LOCK4 (L2); LOCK2, LOCK3, LOCK5, LOCK6 unused", rotor_B="arm 1: LOCK1 (L0), LOCK2 (L0n), LOCK3 (L1); arm 3: LOCK4, LOCK5, LOCK6", prov="[CAD pose_sense.json rotor_mcu_pins]"),
            ring_wires="none: the six pose bits go to the flight computer in the existing RS-485 status frame (masks 0x09 stow, 0x12 prop, 0x24 legs, unchanged) [CAD]",
            filter_sim=lockin, directions="open or cut wire reads HIGH = bolt not in = the stand-up faults LOCK (safe); signal shorted to ground reads LOW = bolt in: the firmware bolt-out check must catch it (not caught by hardware); Hall supply wire shorted: the 100 ohm limits it to about 33 mA [sim s_lockin]",
            prov="[sim] s_lockin.py"),
    ),
    # ============================================================================================ boards
    "esc": dict(
        mcu="STM32G431CBTx (LQFP-48) [kicad-lib], one per rotor", pins=mcu_rows("ESC", "esc"),
        pcb=dict(housing_recommended_mm="58.5 x 49.9 x 16.4 (body3: 14.6)", board_mm=drc["outline_needed_mm"], inside_height_mm=drc["housing_inner_height_mm"], own_drc_violations=drc["n_violations"], parts=drc["n_parts"], items_placed=drc["n_items_placed"],
                 fill_top=drc["fill_top"], fill_bottom=drc["fill_bottom"], bottom_height_budget_mm=drc["bottom_height_budget_mm"], bus_lead_keepout_mm="12 x 8 notch at the mast-side edge for the three phase leads (not in body3) [calc]",
                 body3_housing_14p6=drc["cases"]["body3_housing_14.6"]["verdict"], copper=drc["cases"].get("copper"),
                 unrouted="every signal net: the placement has pours as outlines and the Kelvin shunt tracks only; no routing, no impedance control, no real DRC (kicad DRC engine not available)"),
        housing_vs_body_check=hvs, fit=fit["esc"],
        safety_chain=dict(
            FAULT_N=dict(pad=[s["pin"] for s in pm["ESC"]["signals"] if s["signal"] == "FAULT_N"][0], direction="INPUT to the ESC MCU and to the AND gate", pull="10 k to ground ONLY (no pull-up): a dead or unpowered flight board reads LOW = FAULT",
                         level="high = run (the flight board drives it high push-pull), low = fault", prov="[calc] R33 10 k, [sim] s_a4_kill and s_ocbrk"),
            OC_N=dict(pad="PB10", direction="open drain, three window comparators wired-AND, 10 k pull-up to 3.3 V", level="low = phase current outside the window", trip_nominal_A=58.9,
                      trip_monte_carlo_A=[min(ocb["window_mc"]["hi_min"], ocb["window_mc"]["lo_min"]), max(ocb["window_mc"]["hi_max"], ocb["window_mc"]["lo_max"])] if ocb else None,
                      window="+-60 A about V3V3/2 at 1 mohm x 20 V/V = 0.02 V/A, ratiometric to V3V3 [calc]; comparator GAIN 100 (10 mV soft) [sim]",
                      limitation="the shunts are in the LOW sides: the comparator sees the phase current only while the low-side FET conducts"),
            BRK_N=dict(pad="PA6 TIM1_BKIN", drive="GATE_AND U14: BRK_N = FAULT_N AND OC_N, 100 k pull-down", trip_time_dead_flight_board_us=(ocb.get("a_dead_fc") or {}).get("t_brk_below_1V_after_death_us"), prov="[sim] s_ocbrk")),
        adc_scaling=dict(phase_current="V = V3V3/2 + 0.02 V/A x I (shunt 1 mohm, CSA x20, 47 R + filter); 12 bit ADC at 3.3 V: 1.65 V = 82.5 A full scale, 0.2 A per LSB [calc]; 60 A copper: the window trips at 58.9 A nominal",
                         ADC_VBUS=parts_on("esc", [s["net"] for s in pm["ESC"]["signals"] if s["signal"] == "ADC_VBUS"][0]), ADC_NTCW=dict(pad="PB14 ADC1_IN5", parts=esc_ntc)),
        encoder=dict(sck="PB3", miso="PB4", mosi="PB5", cs="PB12", a="PB6 TIM4_CH1", b="PB7 TIM4_CH2", index="PB13", series="33 R / 330 R and 100 pF on the connector side [calc]",
                     theta_mech="mechanical angle for the park: formed in firmware from the 14-bit chip angle (electrical, 14 pole pairs) and the index pulse; no new pin"),
        logic_supply=dict(ride_through=sag.get("caseA"), hold_up_after_cut=sag.get("caseB"), holdup="200 uF at VHU through 4.7 ohm and a Schottky (see holdup); 12 V logic buck input and its enable divider come from VHU: turn-on at about 22 V on the bus, drop 0.7 V at the logic current [calc]"),
        crystal=dict(part="Y1 8 MHz 3.2 x 2.5 mm, C50 C51 10 pF [assumed]", note="new in v3"),
        can=dict(transceiver="CAN FD transceiver class, 3.3 V logic, 5 Mbit/s [recall]; CMD_TX PA12 FDCAN1_TX, CMD_RX PA11 FDCAN1_RX", telemetry_frame="see hw_interface_changes_avionics.json: 16 -> 20 bytes (theta_mech u16, idx_count u8, flags u8)",
                 bus_load_percent=dict(stage6_16_byte_telem=rnd(100 * load_old, 2), v3_20_byte_telem=rnd(100 * load_new, 2), v3_worst_stuffing=rnd(100 * load_new_w, 2), basis="CMD 8 bytes + TELEM at 500 Hz each, 1 Mbit/s nominal, 4.048 Mbit/s data [calc canfd_frame_us]")),
        gate_drivers="unchanged from stage 3/4: 3 half-bridge drivers, 12 V from the buck, bootstrap 2.2 uF; PWM_xH/xL on TIM1_CH1..3 and CH1N..3N [repo]"),
    "rotor": dict(
        mcu="STM32G071KBUx (QFN-32) [kicad-lib]", pins=mcu_rows("ROTOR", "rotor"),
        own_mcu_buck="U5 3.3 V buck from VIN_P (behind the hot-swap and the ride-through bank): MCU alive while VIN_P > about 6.7 V [calc]; six stalled servos cannot reset it [sim] s5_servo_stall (V3V3 min %s V)" % (s5.get("six", {}).get("v3v3_min_V")),
        hot_swap=dict(part_class="TPS2663 family [web search result]", ILIM_A=5.5, DVDT_V_per_s=3000.0, enable="ring above about 6.7 V (100 k / 22 k on EN_IN) [calc]", note="v1 named a 23 V class part for a 29.6 to 33.6 V ring"),
        buck_12V=dict(part_class="LT8648S family [web search result]", ILIM_A=12.0, L_uH=4.7, shunt_mohm=3.0),
        shed=dict(VIN_OK_rising_V=22.06, VIN_OK_falling_V=20.06, effect="VIN_OK ANDed with EN_12A and EN_12B: the 12 V eFuses shed without the MCU", prov="[calc]; [sim] s6_ring_dropout"),
        rot_en=dict(pad="PC14", level="high = 12 V buck and 6 V buck may run, 100 k pull-down", note="no 9th slip ring: MCU GPIO; firmware raises it BEFORE EN_12x / EN_6x"),
        I12_HI=dict(pad="PC15", threshold_A=9.0, level="high = 12 V rail current above 9.0 A (v2: 5.8 A)", note="8.5 A budget + 0.5 A; the flag goes to the MCU"),
        servo_bus="single wire OPEN DRAIN per bus: GATE_OD driver (TX), pull-up 1 k to 3.3 V (4.7 k and 2.2 k fail the rise time at 1 Mbit/s: [sim] s7b), RX reads the bus through 1 k; no DIR pin; the TX ECHOES onto RX: the firmware must drop the echo of its own frame",
        arm_connectors="per arm two connectors (v3): power J2/J3 = 12 V, GND (20 AWG, 5 A eFuse, connector 6 A or more) and signal J11/J12 = 6 V, GND, bus data (24 AWG, 2 A)",
        rs485="RS-485 transceiver with DE tied to RE, DE on PA0 (RS485_DE), fail-safe bias 1 k on A [repo/own]"),
    "power": dict(
        connectors=dict(J1=dict(net="VBUS / GND", rating="20 A"),
                        J5=dict(net="LOCKB_P / GND", note="B park pin servo, 5 V through eFuse U7, 1.5 A"),
                        J6=dict(net="V5, V3V3, GND, EN_S1, EN_S2, GND (was EN_SOL), EN_LOCKB, FLT_S1, FLT_S2, FLT_LOCKB, ADC_IIN, V12_S, V5_S, GND", change="J6.6 is GROUND in v3 (the solenoid is gone)"),
                        J8=dict(net="EN_RING_A, EN_RING_B (inputs), FLT_RING_A, FLT_RING_B (outputs), UV_WARN_N (output, low = warning), GND"), J9="RING A: 18 AWG to the brush carrier of rotor A", J10="RING B"),
        ring_feed=dict(switch="two TPS2663-class switches (U10, U11) behind a 15 A fuse F2 and a 36 V TVS D4", ilim_A=5.5, dvdt_V_per_s=3000.0, inrush=ringfeed,
                       note="v3: the 5.5 A limit clips the 10 to 20 us turn-on spike of the behavioural eFuse model (7.2 A at the 10 A limit in stage 6); the 1 ms mean inrush per ring is 0.25 A in both. The stage 6 line 'peak per ring <= 2 A' passes now ONLY because of the clip."),
        hot_swap_inrush_S5=dict(per_ring_peak_A=(s5.get("six") or {}).get("i_powerup_inrush_per_ring_A"), per_ring_1ms_mean_A=(s5.get("six") or {}).get("i_powerup_per_ring_1ms_mean_A")),
        uv_warning="see uv_warning",
        precharge="three 68 R 1 W resistors in parallel (22.7 ohm) on the BMS; exit at VPRE 1.0 V across the main switch [sim] s1b; with the two 200 uF hold-up banks the close comes at about 130 ms (was 93 ms)"),
    "bms": dict(trip=dict(UVC_V_per_cell=2.8, UVC_delay_s=0.1, OVC=4.3, OCD_A=110.0, OCD_delay_s=0.05, SCD_A=300.0, SCD_delay_us=50, OCC_A=70.0, prov="[assumed] CELL_MON parameters in boards/bms/circuit.py"),
                precharge=dict(R_ohm="3 x 68 in parallel", VPRE_V=1.0, close_time_ms=dict(soc90=rnd(s1.get("t_main_switch_closed_ms"), 1), soc100=rnd(sim("s1_powerup_soc100").get("t_main_switch_closed_ms"), 1)),
                               close_inrush_A=dict(soc90=rnd(s1.get("i_after_close_peak_A"), 1), soc100=rnd(sim("s1_powerup_soc100").get("i_after_close_peak_A"), 1)), prov="[sim] s1_powerup, s1b_precharge_exit"),
                loss_W_at_hover={k: rnd(v, 2) for k, v in (th3.get("D_bms_loss_W") or {}).items()}),
    "thermal": dict(esc_housing=dict(max_thrust_184s_C=dict(one_node=rnd(th3.get("A_v3_one_node_C_body3_method"), 1), two_node=rnd(th3.get("A_v3_two_node_C_body3_method"), 1), conservative_air_rise_one_node=rnd(th3.get("A_one_node_conservative_air_C"), 1),
                                                           no_heat_path_bound=rnd(th3.get("A_no_heat_path_bound_C"), 1)), stage6_value_C=rnd(th3.get("A_reproduction_stage6_value_C"), 1), limit_C="60 [assumed, PLA class]; 75 PETG class [recall]", held_for_ever_hover_C=rnd(th3.get("A_hover_steady_held_for_ever_C"), 1),
                                plate_path_open_box_to_air_only_C=rnd([x for x in th3.get("A_sensitivity_plate_path", []) if x["R_plate_K_per_W"] == "open"][0]["T_max_thrust_184s_C"], 1),
                                note="53.9 C with the heat path into the 2 mm plate (one node); 59.8 C with the plate path open (box to air only, 0.2 K under the limit); 61.5 C if no heat left the box at all (adiabatic bound with the conservative air rise): the 60 C limit has margin only with the plate path [sim s_thermal3, constants assumed]"),
                    winding=dict(end_of_hover_C=rnd(th3.get("B_winding_end_of_hover_C"), 1), R12_for_130C_K_per_W=rnd(th3.get("B_R12_for_130C_at_end_of_hover_K_per_W"), 2), prov="[sim] s_thermal3.py, R12 0.25 K/W [assumed]"),
                    rotor_board_C_end_hover=rnd(th3.get("C_hover_board_C_end"), 1), bms_box_C_end_hover=rnd(th3.get("D_bms_box_C_end_hover"), 1) if th3.get("D_bms_box_C_end_hover") else None),
}
json.dump(hw, open(os.path.join(HERE, "hw_interface_power_v3.json"), "w"), indent=1, default=str)

# ================================================================================================================ changes for the avionics, firmware and body engineers
changes = {
    "meta": dict(file="hw_interface_changes_avionics.json", version="v3 (stage 7, 2026-12-06)", written_by="make_interfaces.py", for_=["avionics engineer", "firmware engineer", "body3 engineer"],
                 supersedes_for_these_items="firmware/hw_interface_changes.json and electronics/design/avionics/hw_interface.json; the stage 6 version of this file is kept in baseline/",
                 pin_crosscheck=dict(checks=cross["n_checks"], ok=cross["n_ok"], documented_changes=cross["n_change"], fails=cross["n_fail"], script="design2/pin_crosscheck.py")),
    "esc_can_frames_change": dict(
        frame="TELEM (id 0x180 + node), 500 Hz, from the ESC",
        old=dict(len=16, fields="f32 omega [rad/s], u16 angle [14-bit raw], i16 iq [0.01 A], u16 vbus [0.01 V], i16 ibus [0.01 A], u8 temp [degC + 40], u8 state, u8 seq_echo, u8 fault_bits"),
        new=dict(len=20, appended_fields="bytes 16..17: u16 theta_mech, LSB 0.0054931640625 deg (= 360 / 65536), little endian like the f32; byte 18: u8 idx_count (index pulses seen, modulo 256); byte 19: u8 flags "
                                         "(bit0 = index pulse seen since the last frame, bit1 = theta_mech valid (an index reference exists), bit2 = encoder chip error, bits 3..7 = 0) [assumed layout; body3 park_spec.json fixes only name, width, LSB, rate and the 16 -> 20 bytes]",
                 fdcan="payload 20 bytes is a valid CAN FD length (DLC 11) [recall]; the CMD frame (8 bytes) is unchanged"),
        why="the existing u16 angle is the 14-bit chip angle over one electrical turn (14 pole pairs): the park needs the mechanical angle to the bush [CAD park_spec.json telemetry]",
        resolution="LSB 0.0055 deg against the 0.15 deg torque-cut point and the 0.29 deg worst-case alignment budget of the B pin [CAD]",
        bus_load_percent=dict(old=rnd(100 * load_old, 2), new=rnd(100 * load_new, 2), new_worst_stuffing=rnd(100 * load_new_w, 2), prov="[calc] canfd_frame_us() in make_interfaces.py: CMD 8 bytes + TELEM at 500 Hz, 1 Mbit/s nominal, 4.048 Mbit/s data"),
        change_list=["electronics/design/avionics/hw_interface.json esc_can_frames.frames[TELEM]: len 16 -> 20 and the three new fields", "firmware include/cx pins and CAN tables: TELEM length, the parser on the flight board, the packer in cx_esc.c",
                     "flight board CAN receive filter and buffer: 20-byte frames", "controller park sequence: use theta_mech, not the 14-bit angle, for the creep and the 0.15 deg cut", "tests: the host co-simulation frame vectors"]),
    "flight_board": [
        dict(item="new input UV_WARN_N on PB15 (GPIO input, low = warning)", detail="from the power board J8.5; needs the 6-pin connector J8 on the flight board with EN_RING_A, EN_RING_B, FLT_RING_A, FLT_RING_B, UV_WARN_N, GND"),
        dict(item="EN_SOL (PF2), PARK_A_IN (PE9), PARK_A_OUT (PF10) removed", detail="no A solenoid, no A pole pin (body3); the power board J6.6 is ground; stop driving EN_SOL; the three pads are free"),
        dict(item="PARK_B_IN (PD10), PARK_B_OUT (PD9)", detail="active low, open-drain Hall switches (if the sensor is built), pull-up on the board or the internal pull-up enabled in firmware"),
        dict(item="B park pin servo", detail="recommended: SCS0009-class bus servo on the steering bus (one more id), 5 V from J5 via EN_LOCKB; the PWM pin LOCKB_PWM stays reserved"),
        dict(item="flight-time estimate", detail="the UV estimator: current and voltage sampling, resistance estimate, the table; T_WARN about %s s (cephalo0-power2.md, uv_warning in hw_interface_power_v3.json)" % uv.get("P2_T_WARN_s")),
        dict(item="FAULT_N drive", detail="push-pull, high = run: unchanged; the ESC holds it LOW with 10 k when the flight board is dead or unpowered"),
        dict(item="crystal", detail="the flight board is not in design2: check that an 8 MHz crystal is on PF0/PF1 (the ESC board now has one)")],
    "esc_board_vs_firmware": [
        dict(item="FAULT_N", detail="PA4 input, level meaning 'low = fault' unchanged; the stage 3/4 board pulled the line UP (a dead flight board read as RUN): fixed on the board"),
        dict(item="FAULT_BRK", detail="PA6 TIM1_BKIN now carries BRK_N = AND(FAULT_N, OC_N); break input active LOW as before"),
        dict(item="OC_N (new, PB10, GPIO input)", detail="open-drain wired-AND of the three window comparators; firmware may read it as a latched fault reason"),
        dict(item="ADC_NTCW (PB14, ADC1_IN5)", detail="winding NTC accepted (answer D1)"),
        dict(item="UV trip at 21 V", detail="cx_esc.c trips at 21 V on the bus; the hold-up keeps the logic alive for %s ms at a collapsed bus so the safe-state write and one CAN fault frame fit" % rnd(hold.get("H2_hold_time_200uF_ms"), 1)),
        dict(item="TELEM 20 bytes", detail="see esc_can_frames_change"),
        dict(item="regenerate pins_gen.h", detail="tools/gen_pins.py from an updated hw_interface.json: ESC +OC_N +ADC_NTCW, ROTOR -BUSA_DIR -BUSB_DIR +ROT_EN +I12_HI, FC +UV_WARN_N -EN_SOL -PARK_A_IN -PARK_A_OUT; the pin cross-check lists these %d as CHANGE" % cross["n_change"])],
    "rotor_board_vs_firmware": [
        dict(item="BUSA_DIR (PC14) and BUSB_DIR (PC15) removed", detail="the HAL already has no DIR pin for the servo buses (UDE = 0xFF in hal_stm32.c)"),
        dict(item="ROT_EN (new, PC14, GPIO output)", detail="must be set BEFORE EN_12A/EN_12B/EN_6A/EN_6B"),
        dict(item="I12_HI (new, PC15, GPIO input)", detail="12 V rail current above 9.0 A (was 5.8 A): the flag means the budget is exceeded, not 'one big servo'"),
        dict(item="servo bus echo", detail="the single-wire open-drain bus echoes every transmitted byte on RX: drop the echo of the own frame or use the UART single-wire mode"),
        dict(item="current budget", detail="ROTOR_BUDGET_MA = SQ_BUDGET_MA = 8500 (was 11000); count the torque-limit current of each servo (crank 3.4 A, winch 0.74 A), send the torque limit in every MOVE9 that can stall"),
        dict(item="LOCK1..LOCK6", detail="bolt-in Hall inputs, active low, 100 k pull-up, 10 nF: the firmware inverts, debounces 5 ms, and adds the bolt-out check (a signal shorted to ground reads 'bolt in')"),
        dict(item="seam servos", detail="bus id 4 on each rotor B bus (assumed); their 6 V comes from the rotor B arm-harness 6 V branches"),
        dict(item="shed thresholds", detail="20 V / 22 V in hardware (20.06 / 22.06 V calc); the firmware thresholds stay as a second layer")],
    "power_board": [
        dict(item="solenoid driver removed", detail="J6.6 is ground; EN_SOL no longer exists on the board"),
        dict(item="ring feed", detail="EN_RING_A/B and FLT_RING_A/B as before; the switches are now 5.5 A, 3 V/ms; allow about 10 ms for the ring to ramp before EN_12x"),
        dict(item="J1 20 A connector", detail="and a 15 A fuse in the ring feed path"),
        dict(item="warning to trip", detail="UV_WARN_N falls at 27.04 V (rising 28.04 V); it is the backstop of the flight-board estimate")],
    "firmware_documents": ["firmware/hw_interface_changes.json: answers are in hw_interface_power_v3.json answers_to_firmware_requests", "firmware/include/cx/pins_gen.h: regenerate", "firmware RECALL_LOG: the 8500 mA torque-limit budget replaces the 11 A stall budget",
                           "electronics/design/avionics/hw_interface.json and pinmap.json: take pinmap_v2.json and the TELEM change above"],
    "body3": [
        dict(item="ESC housing height", detail="the ESC needs 16.4 mm outer height (13.4 mm inside), not 14.6: the stage 6 height check ignored the bottom side; with 10 mm bank cans on top the clearance under the board is 0.0 mm in 11.6 mm inside, so nothing fits on the bottom (%s). 16.4 mm leaves %s mm to the inner shell (148.8 mm) and %s mm to the tray [calc housing_vs_esc.json]; alternatives: lower cans (8 mm) or a larger board" % (
            "boards/esc/drc_report.json cases", rnd(hvs["v3_recommended_58.5x49.9x16.4"]["margin_to_inner_shell_148.8_body3_mm"], 2), rnd(hvs["v3_recommended_58.5x49.9x16.4"]["gap_to_tray_z29.5_mm"], 1))),
        dict(item="bus-lead notch", detail="three phase leads and the bus leads need a 12 x 8 mm keep-out at the mast-side edge of the ESC housing; body3 has no notch"),
        dict(item="hold-up cans", detail="two 8 x 12 mm electrolytic cans (about 1.2 cm3 with leads) beside the ESC housing, wired to the pads J7 [CAD body3 asked for this room]"),
        dict(item="bolt-in Hall wires", detail="10 conductors on rotor B, 6 on rotor A, 28 AWG, no ring crossing: connector J5 BOLT HALLS 10 pins on each rotor board"),
        dict(item="rotor board slot", detail="fill is %s of the ring under the refined pad rule (%s under the stage 6 rule): no margin to add parts" % (rnd(fit["rotor"]["fill_fraction"], 2), rnd(fit["rotor"]["fill_fraction_stage6_pad_rule"], 2))),
        dict(item="ESC temperature", detail="housing 60 C limit at max thrust holds with the body3 plate path (%s C two-node, %s C one-node); with the plate path open it is about 59.8 C (0.2 K margin) and 61.5 C if no heat left the box at all; PETG class if the path is not built" % (
            rnd(th3.get("A_v3_two_node_C_body3_method"), 0), rnd(th3.get("A_v3_one_node_C_body3_method"), 0))),
        dict(item="J1 and ring wires", detail="J1 10 AWG pads 20 A; J9 and J10 18 AWG: bend radius at least 6 x the wire diameter [recall]"),
        dict(item="slip ring rating", detail="the ring is listed at 2 A per circuit and 250 to 300 rpm [web]; the rotors turn at 1770 to 2080 rpm: ask the supplier; this is the largest open risk of the ring chain")],
}
json.dump(changes, open(os.path.join(HERE, "hw_interface_changes_avionics.json"), "w"), indent=1, default=str)
print("written hw_interface_power_v3.json and hw_interface_changes_avionics.json; CAN load old %.2f %% new %.2f %% (worst %.2f %%)" % (100 * load_old, 100 * load_new, 100 * load_new_w))
