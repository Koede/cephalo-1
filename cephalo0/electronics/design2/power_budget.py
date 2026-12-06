"""Power budget by phase of Cephalo-0 and hover time on the battery model.  Writes power_budget.json.  Run: python3 power_budget.py  (about 2 s)

Order of work:
  1. Loads that do not depend on the rotors: avionics, power board, BMS, ESC logic, rotor boards, servos (from repo arms/actuators.json and sizing.json).
  2. Rotor drive power as a function of speed scale and acceleration: the sizing.py drive point (copper, iron, inverter conduction and switching, logic) -> bus power.
     If sims/out/s2_hover*.json exist (closed-loop circuit sims), the loss part is scaled by the simulated-to-calculated ratio at hover so the sim efficiency is used.
  3. Phases with duration and load -> energy at the pack terminal.  The pack is the stage 1 equivalent circuit: open-circuit voltage by SOC, 40 mohm total (ASSUMED).
  4. Hover time: step the pack from the SOC left after the pre-hover phases, constant bus power from the drive model at the present bus voltage, until the loaded terminal voltage
     reaches the flight cut-off (3.3 V per cell, 26.4 V).  Compared with the body engineer (2.99 min) and the flight study (2.33 and 2.94 min).
  5. Sensitivity to the pack resistance (25 to 88 mohm) and to a lower efficiency.
Tags: [calc], [sim] (from the circuit sims), [repo file], [assumed].
"""
import json
import math
import os

import sizing as Z
from common import *

OUTDIR = os.path.join(HERE, "sims", "out")


def load_json(name):
    p = os.path.join(OUTDIR, name)
    return json.load(open(p)) if os.path.exists(p) else None


S2 = load_json("s2_hover.json")
S2_90 = load_json("s2_hover_soc90.json")
S2_15 = load_json("s2_hover_soc15.json")
S3 = load_json("s3_spoolup.json")
S4 = load_json("s4_decel.json")
AUDIT = load_json("s2_loss_audit.json")

# --------------------------------------------------------------------------------------------------------------------------------
# 1. loads that do not depend on the rotors  (W at the bus unless stated)
# --------------------------------------------------------------------------------------------------------------------------------
V5, V12 = 5.0, 12.0
ETA_5 = 0.88                     # 29.6 V -> 12 V -> 5 V two stage conversion [assumed]
ETA_12 = Z.BUCK_ETA              # 0.92 [assumed, sizing.py]
R5 = FLIGHT_R5 = {"compute": 1.0, "camera": 0.4, "flight_controller_imu_baro": 0.15, "flow_tof": 0.12}      # A at 5 V [repo electronics sizing.json fixed_rails, assumed there]
P_AVIONICS_IDLE = (R5["compute"] + R5["flight_controller_imu_baro"] + R5["flow_tof"]) * V5 / (ETA_12 * ETA_5)     # camera off in ball idle
P_AVIONICS_FLIGHT = sum(R5.values()) * V5 / (ETA_12 * ETA_5)
P_STEER_HOLD = 2 * 0.15 * V12 / ETA_12                 # two steering servos, 0.15 A each when holding [assumed, sizing.py fixed_rails]
P_STEER_MOVE_PEAK = 2 * 2.7 * V12 / ETA_12             # both at stall (bounded by the 3 A eFuse)
P_STEER_FLIGHT_MEAN = 0.5 * (P_STEER_HOLD + 0.25 * P_STEER_MOVE_PEAK)     # the flight study quotes 3 W hold and 12 W peak for the slide; this is 25 percent of the time moving [assumed]
P_ESC_AUX_OFF = 2 * 0.27                               # ESC logic with the bridge off (plant.py p_aux_off) [sim input, assumed]
P_BMS = 0.15                                           # monitor IC, always on [assumed]
P_POWERBOARD_Q = 0.3                                   # quiescent of the three converters on the power board [assumed]
P_ROTOR_BOARDS_IDLE = 2 * Z.rb["p_idle_W"]             # both rotor boards, powered whenever the bus is on (no switch in the ring path) [calc, sizing.json]
P_ROTOR_BOARDS_ONE_STALL_EACH = 2 * Z.rb["p_one_stall_W"]

P_BALL_IDLE = P_AVIONICS_IDLE + P_ESC_AUX_OFF + P_BMS + P_POWERBOARD_Q + P_ROTOR_BOARDS_IDLE


# --------------------------------------------------------------------------------------------------------------------------------
# 2. rotor drive power
# --------------------------------------------------------------------------------------------------------------------------------
def loss_factor():
    """Ratio of simulated to calculated losses at hover (1.0 if no sim result exists).  Compared at the ESC input power for the same rotor torque and bus voltage.
    Source: sims/s2_loss_audit.py, which integrates the power inside the circuit simulation (exact averages).  The sampled V*I of the S2 csv was 2.7 percent higher (sampling at the
    10 kHz control rate aliases the ripple) and is NOT used.  The sim motor has no iron loss, so the calculated iron loss is added back to the simulated power (pessimistic, [calc])."""
    if not AUDIT:
        return 1.0, None
    p_sim = sum(AUDIT["p_esc_in_W"]) + sum(AUDIT["calc_iron_W"])
    p_calc = sum(AUDIT["calc_esc_in_W"])
    p_shaft = Q_HOVER * (OM_A + OM_B)
    f = (p_sim - p_shaft) / (p_calc - p_shaft)
    return f, dict(p_calc_esc_W=p_calc, p_sim_esc_W_with_iron_added=p_sim, p_sim_esc_W_as_simulated=sum(AUDIT["p_esc_in_W"]), p_shaft_W=p_shaft, loss_calc_W=p_calc - p_shaft, loss_sim_W=p_sim - p_shaft,
                   note="sim motor model has no iron loss: calculated iron loss added; 10 W per rotor unexplained gap between circuit electromagnetic power and te*w is NOT corrected")


LF, LF_DETAIL = loss_factor()


def rotor_power(scale, domega_dt_scale=0.0, vbus=29.0, lf=1.0):
    """Electrical power at the two ESC inputs (W) for both rotors at speed scale s (1 = hover) and the acceleration ds/dt (1/s).  lf scales the loss part (sim calibration)."""
    tot = 0.0
    shaft = 0.0
    for om, J in ((OM_A, J_A), (OM_B, J_B)):
        w = om * scale
        tau = Q_HOVER * scale ** 2 + J * om * domega_dt_scale             # aero torque + inertia torque [N m]
        d = Z.drive_point(w, max(tau, 0.0), vbus)
        p_loss = d["p_dc"] - d["p_shaft"]
        # the shaft power into the inertia is part of p_shaft here (tau * w), so inertia energy is included
        tot += d["p_shaft"] + lf * p_loss
        shaft += d["p_shaft"]
    return tot, shaft


def bus_state(p_load, soc, r_extra=0.0, r_pack=None):
    return Z.pack_state(p_load, soc, r_pack=PACK_R_TOTAL if r_pack is None else r_pack, extra_r=r_extra)


# --------------------------------------------------------------------------------------------------------------------------------
# 3. phases
# --------------------------------------------------------------------------------------------------------------------------------
CAP_WH_AT = lambda soc: 0.0
Q_AH = PACK_CELL["CAPAH"]


def step_phase(name, duration, p_fn, soc, dt=0.05, r_pack=None):
    """Integrate a phase: p_fn(t, vbus) -> W at the bus; returns energy at the pack terminal (Wh), pack-internal loss (Wh), new soc, stats."""
    t = 0.0
    e_term = e_loss = 0.0
    imax = pmax = 0.0
    vmin = 1e9
    n = max(1, int(round(duration / dt)))
    dt = duration / n
    v = bus_state(0.0, soc, r_pack=r_pack)["v"]
    for k in range(n):
        tt = (k + 0.5) * dt
        for _ in range(3):
            p = p_fn(tt, v)
            st = bus_state(p, soc, r_pack=r_pack)
            v = st["v"]
        if st["collapse"]:
            raise RuntimeError(f"pack cannot supply {p:.0f} W in phase {name} at SOC {soc:.2f}")
        i = st["i"]
        e_term += st["v"] * i * dt / 3600.0
        e_loss += i * i * ((PACK_R_TOTAL if r_pack is None else r_pack)) * dt / 3600.0
        soc -= i * dt / (Q_AH * 3600.0)
        imax, pmax, vmin = max(imax, i), max(pmax, p), min(vmin, v)
    return dict(energy_at_bus_Wh=None, energy_pack_terminal_Wh=e_term, pack_loss_Wh=e_loss, soc_end=soc, i_pack_peak_A=imax, p_bus_peak_W=pmax, v_bus_min_V=vmin)


def phase_table(soc0=1.0, r_pack=None, lf=None, eta_note=""):
    lf = LF if lf is None else lf
    rows = []
    soc = soc0
    spool_t, lift_t = FLIGHT["controller"]["constants"]["T_SPOOL"], None
    sc_spool = FLIGHT["controller"]["constants"]["SC_SPOOL"]
    lift_rate = FLIGHT["controller"]["constants"]["LIFT_RATE"]
    t_lift = (0.97 - sc_spool) / lift_rate                         # collective from the spool level to 0.97 at 0.02 per s (flight study take-off lift stage)

    def add(name, dur, p_fn, descr, tag, dt=0.05):
        nonlocal soc
        r = step_phase(name, dur, p_fn, soc, dt=dt, r_pack=r_pack)
        r.update(name=name, duration_s=dur, description=descr, prov=tag, soc_start=soc,
                 mean_bus_power_W=r["energy_pack_terminal_Wh"] * 3600.0 / dur if dur else 0.0)
        rows.append(r)
        soc = r["soc_end"]

    rotors_off = P_BALL_IDLE
    add("ball_idle", 600.0, lambda t, v: P_BALL_IDLE, "rolling or waiting as a ball: compute and IMU on, camera off, steering servos unpowered, rotor boards powered (no switch in the ring path), ESC logic off. 10 minutes shown; the idle drain is per hour in the notes.",
        "[calc] loads; duration [assumed]", dt=5.0)
    # deploy: arms deploy by spin (200 rpm) and cord payout, one servo above 1 A at a time per rotor (serialisation rule)
    w200 = 200 * 2 * math.pi / 60
    e_spin = 0.5 * J_A * w200 ** 2 + 0.5 * J_B * w200 ** 2
    winch_A = 0.24 + (2.7 - 0.24) * 0.77             # cord force 227 N of 294 N at 200 rpm rotor A [repo arms/cephalo0-arms.md]
    winch_B = 0.24 + (2.7 - 0.24) * 0.35
    p_deploy_servo = 2 * (winch_A + winch_B) / 2 * 12.0 / Z.BUCK_ETA          # one winch per rotor moving at a time, mean of A and B, both rotors
    p_deploy = P_BALL_IDLE + P_AVIONICS_FLIGHT - P_AVIONICS_IDLE + P_STEER_HOLD + p_deploy_servo + (e_spin / 10.0) / 0.8
    add("deploy", 20.0, lambda t, v: p_deploy, "arms deployed by spin to 200 rpm and cord payout: 4 winch moves in turn (about 3 s each), rotor spin-up energy in 10 s, steering servos holding",
        "[calc] winch loads from repo arms notes (227 N / 103 N cord force of 294 N stall); durations [assumed]", dt=0.5)
    # spool: scale 0 -> sc_spool in T_SPOOL, then lift stage to 0.97
    def p_spool(t, v):
        s = sc_spool * t / spool_t
        p, _ = rotor_power(s, sc_spool / spool_t, v, lf)
        return p + P_AVIONICS_FLIGHT + P_STEER_FLIGHT_MEAN + P_BMS + P_POWERBOARD_Q + P_ROTOR_BOARDS_IDLE
    add("spool", spool_t, p_spool, f"both rotors from 0 to {sc_spool:.2f} of hover speed in {spool_t:.0f} s (linear speed ramp, flight controller constants)", "[calc] drive model; ramp [repo flight_params.json controller constants]", dt=0.05)

    def p_lift(t, v):
        s = sc_spool + lift_rate * t
        p, _ = rotor_power(s, lift_rate, v, lf)
        return p + P_AVIONICS_FLIGHT + P_STEER_FLIGHT_MEAN + P_BMS + P_POWERBOARD_Q + P_ROTOR_BOARDS_IDLE
    add("lift", t_lift, p_lift, f"collective from {sc_spool:.2f} to 0.97 at {lift_rate} per s until the robot leaves the floor", "[calc]; rates [repo flight_params.json]", dt=0.05)
    return rows, soc, t_lift


def hover_endurance(soc_start, r_pack=None, lf=None, v_cut=BUS_CUT, soc_floor=0.0, scale=1.0, p_extra=None):
    """Hover (speed scale 1) until the loaded bus voltage reaches v_cut.  Returns minutes, energy at the terminal (Wh), SOC at the end."""
    lf = LF if lf is None else lf
    p_extra = (P_AVIONICS_FLIGHT + P_STEER_FLIGHT_MEAN + P_BMS + P_POWERBOARD_Q + P_ROTOR_BOARDS_IDLE) if p_extra is None else p_extra
    soc, t, e = soc_start, 0.0, 0.0
    dt = 0.5
    v = bus_state(0.0, soc, r_pack=r_pack)["v"]
    while soc > soc_floor:
        for _ in range(3):
            p, _ = rotor_power(scale, 0.0, v, lf)
            st = bus_state(p + p_extra, soc, r_pack=r_pack)
            if st["collapse"]:
                return dict(minutes=t / 60.0, energy_Wh=e, soc_end=soc, limit="collapse")
            v = st["v"]
        if v < v_cut:
            return dict(minutes=t / 60.0, energy_Wh=e, soc_end=soc, limit=f"bus {v:.1f} V < cut-off {v_cut} V", v_end=v, i_end=st["i"])
        i = st["i"]
        e += v * i * dt / 3600.0
        soc -= i * dt / (Q_AH * 3600.0)
        t += dt
    return dict(minutes=t / 60.0, energy_Wh=e, soc_end=soc, limit="soc floor")


def flight_phases(soc, r_pack=None, lf=None):
    """The part of a flight after hover: climb, descent, landing, braking, leg stand.  Returns rows."""
    lf = LF if lf is None else lf
    rows = []
    fixed = P_AVIONICS_FLIGHT + P_STEER_FLIGHT_MEAN + P_BMS + P_POWERBOARD_Q + P_ROTOR_BOARDS_IDLE

    def add(name, dur, p_fn, descr, tag, dt=0.1):
        nonlocal soc
        r = step_phase(name, dur, p_fn, soc, dt=dt, r_pack=r_pack)
        r.update(name=name, duration_s=dur, description=descr, prov=tag, soc_start=soc, mean_bus_power_W=r["energy_pack_terminal_Wh"] * 3600.0 / dur)
        rows.append(r)
        soc = r["soc_end"]
    s_cap = OM_MAX_B / OM_B
    add("climb", 5.0, lambda t, v: rotor_power(1.05, 0.0, v, lf)[0] + fixed, "climb at speed scale 1.05 (thrust x 1.10, about 1 m/s2 of 1.8 m/s2 available at the 2060 rpm cap), 5 s",
        "[calc]; scale and duration [assumed]; the flight study's 3 m/s2 is NOT reachable (see sizing.json climb_limit)")
    add("climb_peak_limit", 2.0, lambda t, v: rotor_power(s_cap, 0.0, v, lf)[0] + fixed, f"the extreme: rotor B at the 2060 rpm cap (scale {s_cap:.3f}), 2 s, for the peak current",
        "[calc]; this is the worst steady current the bus must carry")
    add("descent", 8.0, lambda t, v: rotor_power(0.90, 0.0, v, lf)[0] + fixed, "descent at speed scale 0.90 (flight study landing_final_descent), 8 s", "[calc]; scale [repo flight_params.json]; duration [assumed]")
    add("landing", 4.0, lambda t, v: rotor_power(0.90, 0.0, v, lf)[0] + fixed, "last metres with ground effect: same drive power (ground effect helps thrust, not modelled in the drive)", "[calc]; duration [assumed]")
    # braking: rotor energy 1375 J. Dissipative aerodynamic braking: the pack gets nothing back; the electrical share is only the logic and the boards.
    add("landing_brake", 6.0, lambda t, v: P_AVIONICS_FLIGHT + P_BMS + P_POWERBOARD_Q + P_ROTOR_BOARDS_IDLE + 2 * 1.6, "rotors brake to rest by drag and phase-short braking (flight study assumption); only logic draws from the pack",
        "[repo flight_params.json landing_brake] [assumed there]; the regeneration option is simulated in S4 and is NOT used here")
    # leg stand: stand-up lifts a quarter of the weight on each leg, 4 legs, then the over-centre toggle holds (servo unpowered)
    i_sl = 0.3 + (4.2 - 0.3) * (2.91 / 4.9)
    add("leg_stand_up", 10.0, lambda t, v: P_BALL_IDLE + P_AVIONICS_FLIGHT - P_AVIONICS_IDLE + 2 * (i_sl * 12.0 / Z.BUCK_ETA), "stand-up from the belly: the two swing servos per rotor lift in turn (one at a time per rotor), 59 percent of stall each",
        "[calc]; servo torque fraction from repo arms notes (2.91 of 4.9 N m); duration [assumed]")
    add("leg_stand", 600.0, lambda t, v: P_BALL_IDLE + P_AVIONICS_FLIGHT - P_AVIONICS_IDLE, "standing on the legs, over-centre toggle holds, servos unpowered but the boards are on; 10 minutes shown", "[calc] loads; duration [assumed]", dt=5.0)
    return rows, soc


def regen_energy_J():
    if not S4:
        return None
    return {k: v.get("e_regen_J_to_pack") for k, v in S4["results"].items()}


def main():
    out = {"meta": dict(file="power_budget.json", written_by="power_budget.py", tags="[calc] [sim] [repo file] [assumed], see each entry",
                        fidelity="Quasi-steady energy bookkeeping. Rotor power from the sizing.py drive point (Id = 0 FOC, copper, iron, inverter conduction and switching, logic) with the loss part scaled by the "
                                 "simulated/calculated loss ratio of sim S2 (if sims/out/s2_hover.json exists). Pack: stage 1 equivalent circuit, DC resistance only (the 2 s RC pair is not stepped), no temperature, "
                                 "no ageing. Durations of the non-flight phases are assumed. No aerodynamic model: speed scales come from the flight study.")}
    out["loss_calibration"] = dict(factor=LF, detail=LF_DETAIL, note="1.0 means the sizing.py calculation is used unchanged; the factor is simulated loss divided by calculated loss at hover (sim S2 at SOC 50 percent)")
    out["fixed_loads_W"] = dict(avionics_idle=P_AVIONICS_IDLE, avionics_flight=P_AVIONICS_FLIGHT, steering_hold=P_STEER_HOLD, steering_move_peak=P_STEER_MOVE_PEAK, steering_flight_mean=P_STEER_FLIGHT_MEAN,
                                esc_logic_bridge_off_both=P_ESC_AUX_OFF, bms=P_BMS, power_board_quiescent=P_POWERBOARD_Q, rotor_boards_idle_both=P_ROTOR_BOARDS_IDLE,
                                rotor_boards_one_stall_each_both=P_ROTOR_BOARDS_ONE_STALL_EACH, ball_idle_total=P_BALL_IDLE,
                                prov="[calc] from repo arms/actuators.json currents, sizing.json fixed rails; converter efficiencies and quiescent currents [assumed]")
    out["ball_idle_drain"] = dict(W=P_BALL_IDLE, hours_to_flat_on_pack=PACK["Wh"] * 0.9 / P_BALL_IDLE, note="rotor boards cannot be switched off (no switch between the rings and the bus); 80 Wh pack, 90 percent usable")
    # phases from a full pack
    rows, soc_hover, t_lift = phase_table(soc0=1.0)
    hov = hover_endurance(soc_hover)
    out["hover_endurance"] = dict(start_soc=soc_hover, **hov)
    after_rows, soc_end = flight_phases(soc_hover - 0.0)          # flown after the hover from the start-of-hover SOC (for the energy figures only)
    # Hover itself as a phase row
    p_h = hover_endurance(soc_hover)
    hover_row = dict(name="hover", duration_s=hov["minutes"] * 60, energy_pack_terminal_Wh=hov["energy_Wh"], soc_start=soc_hover, soc_end=hov["soc_end"],
                     mean_bus_power_W=hov["energy_Wh"] * 3600.0 / max(hov["minutes"] * 60, 1e-9), description="hover at speed scale 1 until the loaded bus reaches 26.4 V (3.3 V per cell)", prov="[calc] + [sim] loss factor")
    out["phases"] = rows + [hover_row] + after_rows
    # check the energy balance: total pack energy drawn from 100 percent SOC to the cut-off cannot exceed the cell energy
    out["usable_energy_Wh"] = dict(nominal_pack_Wh=PACK["Wh"], to_26p4V_loaded_hover=sum(r["energy_pack_terminal_Wh"] for r in rows) + hov["energy_Wh"],
                                   note="terminal energy from full to the flight cut-off while hovering; not the cell energy: the pack resistance loss is separate")
    # hover time comparison
    b = PACK
    cmp = {
        "this_design_min": hov["minutes"],
        "this_design_hover_electrical_W_at_start": None,
        "body_engineer_min": 2.99, "body_engineer_basis": "64 Wh usable (80 percent of 80 Wh) at 1285 W (efficiency 0.80), no pack resistance [repo body/cephalo0-body.md]",
        "flight_study_60Wh_min": FLIGHT["mass_loop"]["hover_time_min_60Wh"], "flight_study_80Wh_min": FLIGHT["mass_loop"]["hover_time_min_80Wh_pack"],
        "flight_study_basis": "efficiency 0.72 at 21 V (6S), 80 percent usable, mass 4.75 / 4.93 kg [repo flight/cephalo0-flight.md]",
    }
    p0, sh0 = rotor_power(1.0, 0.0, 29.5, LF)
    cmp["this_design_hover_electrical_W_at_start"] = p0 + P_AVIONICS_FLIGHT + P_STEER_FLIGHT_MEAN + P_BMS + P_POWERBOARD_Q + P_ROTOR_BOARDS_IDLE
    cmp["this_design_shaft_W"] = sh0
    cmp["this_design_system_efficiency_shaft_to_pack_terminal_at_start"] = sh0 / cmp["this_design_hover_electrical_W_at_start"]
    out["comparison"] = cmp
    # sensitivities: pack resistance and loss factor.  All with the same pre-hover phases.
    sens = []
    for r_mohm in (25.0, 40.0, 60.0, 88.0):
        _, soc_h, _ = phase_table(soc0=1.0, r_pack=r_mohm * 1e-3)
        h = hover_endurance(soc_h, r_pack=r_mohm * 1e-3)
        sens.append(dict(pack_R_mohm=r_mohm, soc_at_hover_start=soc_h, hover_min=h["minutes"], limit=h["limit"], soc_end=h["soc_end"]))
    out["sensitivity_pack_resistance"] = sens
    out["sensitivity_loss_factor"] = [dict(loss_factor=f, hover_min=hover_endurance(soc_hover, lf=f)["minutes"]) for f in (1.0, LF, 1.5 * LF)]
    out["sensitivity_cutoff"] = [dict(v_cut=v, hover_min=hover_endurance(soc_hover, v_cut=v)["minutes"]) for v in (24.0, 26.4, 28.0)]
    # peak currents for the BMS, fuse and wiring
    pk = {}
    for soc in (0.9, 0.15):
        p, _ = rotor_power(OM_MAX_B / OM_B, 0.0, 29.0, LF)
        st = bus_state(p + P_AVIONICS_FLIGHT + P_STEER_FLIGHT_MEAN + P_BMS + P_POWERBOARD_Q + P_ROTOR_BOARDS_IDLE, soc)
        pk[f"max_thrust_soc{int(soc * 100)}"] = dict(bus_V=st["v"], pack_A=st["i"], power_W=p)
    out["peak_currents"] = pk
    out["regen_energy_J_returned_to_pack_S4"] = regen_energy_J()
    out["sim_links"] = dict(s2=bool(S2), s3=bool(S3), s4=bool(S4))
    jdump(out, os.path.join(HERE, "power_budget.json"))
    # print
    print(f"loss factor sim/calc at hover: {LF:.3f}")
    print(f"ball idle {P_BALL_IDLE:.1f} W ({out['ball_idle_drain']['hours_to_flat_on_pack']:.1f} h to flat)")
    for r in out["phases"]:
        print(f"  {r['name']:<18s} {r['duration_s']:8.1f} s  mean {r['mean_bus_power_W']:7.1f} W  {r['energy_pack_terminal_Wh']:7.3f} Wh  soc {r['soc_start']:.3f}->{r['soc_end']:.3f}")
    print(f"hover endurance {hov['minutes']:.2f} min, ends at SOC {hov['soc_end']:.3f} ({hov['limit']})")
    print("sensitivity R:", [(s["pack_R_mohm"], round(s["hover_min"], 2)) for s in sens])
    print("sensitivity loss factor:", [(round(s["loss_factor"], 2), round(s["hover_min"], 2)) for s in out["sensitivity_loss_factor"]])
    print("comparison:", {k: v for k, v in cmp.items() if isinstance(v, (int, float))})


if __name__ == "__main__":
    main()
