"""Cephalo-0 body3 (version 3): the flight mass loop re-run with the real body3 mass list (rev 6 arm lumps, park, boards, straps, housings drawn), trim at 16 deg blade incidence (rev 6), ESC loss 8.2 W, pack model with 40 mohm).   python3 body_mass_loop.py   (about 1 minute)
A copy of body/body_mass_loop.py (v1) with: the arm placeholders replaced by the rev 5 arm lumps inside the parts list (A 410 g and B 346 g each, with inertia tensors);
the flat ESC efficiency 0.97 replaced by the power design ESC loss (8.2 W each at the power study hover point, scaled with torque squared); the ring loss replaced by the 2 mohm
harness; the fixed loads taken from electronics/design/power_budget.json; and the hover time found with the power design pack model (8S, 2.7 Ah, OCV table of the repo cell,
40 mohm total [assumed there]) from SOC 0.941 (where the power study starts hover) down to the 26.4 V cut-off under load.  Ballast on rotor B is recomputed so that I_A om_A = I_B om_B.
Tags: [calc] computed here, [CAD] body_design.py, [repo] flight/*, [assumed] chosen here.   Output: out/body_mass_loop.json and out/body_mass_loop_out.txt
"""
import os, sys, math, json
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
FLIGHT = os.path.join(os.path.dirname(HERE), "flight")
sys.path.insert(0, FLIGHT)
from body_params import *
import body_design as BD
import aero
import mass_loop as ML
import params as PR

PITCH_DEG = 16.0         # [repo rev6 INTERFACE / inc_sweep.json] blade incidence of rev 6 (body2 used the flight default 18)
REF_V6 = dict(mass_kg=5.26, rpmA=1743.936, rpmB=2045.105, Q=2.742755)   # [sim, rev6/phys6/out/inc_sweep.json, inc 16, weight 51.602 N]
_CAL = {}
def trim16(m, plan):
    """Hover trim at 16 deg incidence.  The flight aero model (aero.Pair, pitch_deg=16) is run at the mass m and scaled by the ratio rev6 phys6 sim / flight model at 5.26 kg (rpm A 0.968, rpm B 0.989, Q 0.950),
    so that 5.26 kg gives exactly the rev 6 sim value.  [calc: scale factors from two models; the sim number is [sim]]"""
    def raw(mm):
        P = aero.Pair(n_sub=10, polar=plan, tip_scale=aero.HINGE_SCALE, pitch_deg=PITCH_DEG)
        T = mm * ML.G * 1.03
        omA, omB, a, b = P.trim(T, 0.7)
        return omA, omB, a, b, P
    if not _CAL:
        omA, omB, a, b, P = raw(REF_V6["mass_kg"])
        _CAL.update(rpmA=REF_V6["rpmA"] / (omA * 30 / math.pi), rpmB=REF_V6["rpmB"] / (omB * 30 / math.pi), Q=REF_V6["Q"] / a["Q"], raw=dict(rpmA=omA * 30 / math.pi, rpmB=omB * 30 / math.pi, Q=a["Q"]))
    omA, omB, a, b, P = raw(m)
    omA *= _CAL["rpmA"]; omB *= _CAL["rpmB"]; Q = a["Q"] * _CAL["Q"]
    return dict(m=m, rpmA=omA * 30 / math.pi, rpmB=omB * 30 / math.pi, Q=Q, P_shaft=Q * (omA + omB), TA=a["T"], TB=b["T"], share=a["T"] / (a["T"] + b["T"]))

MARGIN = 1.05            # [assumed] on the drawn masses: 5 % for what is not drawn (the flight study used 1.08 on a coarse list)
F_FE = 6.0               # W per motor, iron + bearing + windage at hover speed [assumed]
ESC_ETA = 0.97           # [assumed] 8S FOC drive, conduction + switching
R_RING = 0.040           # ohm per rotor, wire + slip ring pair contact [assumed]
P_AVIONICS = 0.0         # replaced by P_FIXED (power_budget.json fixed loads)
V_LOAD = 8 * 3.7         # V under load [assumed; sag at 30 A: 8 x 4 mohm x 30 A = 1 V]

POWER_DIR = POWER
sys.path.insert(0, POWER_DIR)
FIXED_LOADS = json.load(open(os.path.join(POWER_DIR, "power_budget.json")))["fixed_loads_W"]
P_FIXED = FIXED_LOADS["avionics_flight"] + FIXED_LOADS["steering_flight_mean"] + FIXED_LOADS["rotor_boards_idle_both"] + FIXED_LOADS["bms"] + FIXED_LOADS["power_board_quiescent"]   # W [repo power_budget.json]
Q_REF_ESC = 2.7628148500425778        # N m: torque of the power study hover point, where the circuit run gave 8.2 W per ESC [repo sizing.json operating_points]
OCV_TABLE = [(0.0, 3.00), (0.02, 3.30), (0.10, 3.52), (0.25, 3.65), (0.50, 3.80), (0.75, 3.98), (0.90, 4.10), (1.0, 4.20)]      # [repo electronics/design/common.py]
SOC_HOVER_START = 0.9410216368987      # [repo power_budget.json hover_endurance.start_soc]
V_CUT = 26.4                           # V [repo]

def esc_loss(Q):
    """ESC loss in W: 8.2 W at the power study hover torque (circuit run), split 1.6 W logic + the rest scaling with torque squared (conduction) [calc, scaling assumed]"""
    x = Q / Q_REF_ESC
    return 8.2 * (1.6 + 6.02 * x * x) / 7.62

def ocv_pack(soc):
    for (a, va), (b, vb) in zip(OCV_TABLE[:-1], OCV_TABLE[1:]):
        if soc <= b: return 8 * (va + (vb - va) * (max(soc, a) - a) / (b - a))
    return 8 * OCV_TABLE[-1][1]

def hover_endurance(P_load, r_pack=PACK_R_TOTAL, soc0=SOC_HOVER_START, dt=0.1):
    """constant electrical power P_load at the bus from the pack (OCV table, resistance r_pack) until the bus falls to 26.4 V; returns minutes, Wh, current at the end"""
    soc, t, E = soc0, 0.0, 0.0
    cap = PACK["cap_Ah"] * 3600.0
    while soc > 0.0 and t < 3600:
        V0 = ocv_pack(soc)
        disc = V0 * V0 - 4 * r_pack * P_load
        if disc <= 0: break
        I = (V0 - math.sqrt(disc)) / (2 * r_pack); V = V0 - I * r_pack
        if V < V_CUT: break
        soc -= I * dt / cap; E += V * I * dt / 3600.0; t += dt
    return dict(minutes=t / 60.0, Wh_at_terminal=E, soc_end=soc, I_end=I, V_end=V)

def spin_inertias(parts):
    """I about the mast axis (kg m2) for rotors A and B, fixed body, and masses (kg), from the CAD solids and the real rev 5 arm lumps (inertia tensors)."""
    out = {o: [0.0, 0.0] for o in ("A", "B", "body")}
    for p in parts:
        m, c, I, V = p.props()
        o = p.owner if p.owner in ("A", "B") else "body"
        Izz = (I[2][2] if np.ndim(I) == 2 and np.any(I) else 0.0) + m * (c[0] ** 2 + c[1] ** 2)
        out[o][0] += m * 1e-3; out[o][1] += Izz * 1e-9
    return out

def drive(Q, om, fe=F_FE):
    """electrical power for one rotor: motor copper + iron, ESC (8.2 W class), harness; and the phase current, from the RO80 constants [calc]"""
    Iq = Q / MOTOR["KT_sine_per_Apk"]
    P_sh = Q * om
    P_cu = 1.5 * Iq ** 2 * MOTOR["R_phase"]
    P_motor_in = P_sh + P_cu + fe
    P_esc = esc_loss(Q)
    P_dc = P_motor_in + P_esc
    I_dc = P_dc / V_LOAD
    P_ring = I_dc ** 2 * 0.002          # 2 mohm harness [repo sizing.json harness_r_mohm]
    return dict(Iq_pk=Iq, I_rms=Iq / math.sqrt(2), P_shaft=P_sh, P_cu=P_cu, P_fe=fe, P_esc=P_esc, P_ring=P_ring, P_in=P_dc + P_ring, I_dc=I_dc,
                eta=P_sh / (P_dc + P_ring))

def main():
    parts, sh = BD.build()
    SI = spin_inertias(parts)
    raw = sum(v[0] for v in SI.values())
    plan, tgt = ML.calibrate_plan()
    lines = [f"planning polar cd0 {plan['cd0']:.3f}  [repo flight/mass_loop.py calibrate_plan]"]
    lines.append(f"CAD mass list: A {SI['A'][0]*1e3:.0f} g, B {SI['B'][0]*1e3:.0f} g, fixed body {SI['body'][0]*1e3:.0f} g (real rev 6 arm lumps inside), raw {raw*1e3:.0f} g, x{MARGIN} = {raw*MARGIN*1e3:.0f} g")
    m = raw * MARGIN; ballast = 0.0; r_b = 0.32; side = "B"
    for it in range(8):
        r = trim16(m, plan)
        omA, omB = r["rpmA"] * math.pi / 30, r["rpmB"] * math.pi / 30
        # ballast of mass `ballast` at the blade tip radius 0.32 m on the rotor with the smaller angular momentum, so that I_A om_A = I_B om_B
        need = SI["A"][1] * omA / omB - SI["B"][1]                    # > 0: ballast on B;  < 0: on A
        if need >= 0: side, b_new = "B", need / r_b ** 2
        else: side, b_new = "A", (SI["B"][1] * omB / omA - SI["A"][1]) / r_b ** 2
        I_A = SI["A"][1] + (b_new * r_b ** 2 if side == "A" else 0.0); I_B = SI["B"][1] + (b_new * r_b ** 2 if side == "B" else 0.0)
        m_new = raw * MARGIN + b_new
        lines.append(f"  iter {it}: m {m:.4f} kg -> rpm A {r['rpmA']:.0f} B {r['rpmB']:.0f}, Q {r['Q']:.3f} N m, ballast on {side} {b_new*1e3:.1f} g at r {r_b} m")
        if abs(m_new - m) < 5e-4 and abs(b_new - ballast) < 5e-4: break
        m, ballast = m_new, b_new
    QA = QB = r["Q"]
    dA, dB = drive(QA, omA), drive(QB, omB)
    P_el = dA["P_in"] + dB["P_in"] + P_FIXED
    I_bus = P_el / V_LOAD
    usable = PACK["Wh"] * 0.8
    he = hover_endurance(P_el); hover_min = he["minutes"]; hover_min_simple = usable / P_el * 60
    ther = dict(Q_hover=QA, Q_rated=MOTOR["rated_torque"], ratio=QA / MOTOR["rated_torque"], P_cu_each_W=dA["P_cu"],
                tau_s=MOTOR["therm_cap_J_per_K"] * MOTOR["Rth_K_per_W"], dT_steady_K=(dA["P_cu"] + F_FE) * MOTOR["Rth_K_per_W"])
    tau = ther["tau_s"]; dT_allow = 95.0
    ther["time_to_120C_s"] = (-tau * math.log(1 - dT_allow / ther["dT_steady_K"])) if ther["dT_steady_K"] > dT_allow else float("inf")
    # headroom: phase voltage needed at hover against the SVPWM limit Vbus/sqrt(3)
    def vq(Q, om): return MOTOR["Ke_phase_sine"] * om + (Q / MOTOR["KT_sine_per_Apk"]) * MOTOR["R_phase"]
    vlim = V_LOAD / math.sqrt(3)
    head = dict(Vq_A=vq(QA, omA), Vq_B=vq(QB, omB), Vlim=vlim, util_A=vq(QA, omA) / vlim, util_B=vq(QB, omB) / vlim,
                noload_rad_s_8S=vlim / MOTOR["Ke_phase_sine"], noload_rad_s_6S=(6 * 3.7 / math.sqrt(3)) / MOTOR["Ke_phase_sine"])
    lines += ["", f"closed loop: m {m:.3f} kg (flight study design case 4.746 kg), rpm A {omA*30/math.pi:.0f} B {omB*30/math.pi:.0f}, Q each {QA:.3f} N m (flight 2.51), shaft {dA['P_shaft']+dB['P_shaft']:.0f} W",
              f"per rotor A: Iq {dA['Iq_pk']:.1f} A pk ({dA['I_rms']:.1f} A rms), copper {dA['P_cu']:.0f} W, eta {dA['eta']:.2f};  B: Iq {dB['Iq_pk']:.1f} A pk, copper {dB['P_cu']:.0f} W, eta {dB['eta']:.2f}",
              f"electrical {P_el:.0f} W incl. fixed loads {P_FIXED:.1f} W, bus {I_bus:.1f} A at {V_LOAD:.1f} V; pack model (8S 2.7 Ah, {PACK_R_TOTAL*1e3:.0f} mohm [assumed]) from SOC {SOC_HOVER_START:.3f} to the 26.4 V cut-off: hover {hover_min:.2f} min, {he['Wh_at_terminal']:.1f} Wh at the terminal, end current {he['I_end']:.1f} A "
              f"(simple 80 % of 80 Wh: {hover_min_simple:.2f} min; flight study 2.33 min on 60 Wh, 2.94 min on 80 Wh; body v1 2.99 min; power study 3.10 min at its 5.2 kg mass)",
              f"drive efficiency bus to shaft {(dA['P_shaft']+dB['P_shaft'])/P_el:.2f} (flight study assumed 0.72); ESC loss {dA['P_esc']:.1f} W each at this torque (8.2 W at the power study torque {Q_REF_ESC:.2f} N m)",
              f"thermal RO80: hover torque {QA:.2f} N m is {ther['ratio']:.1f}x the rated {MOTOR['rated_torque']} N m; copper {dA['P_cu']:.0f} W each; steady rise {ther['dT_steady_K']:.0f} K at Rth {MOTOR['Rth_K_per_W']} K/W [assumed]; "
              f"time to +95 K {ther['time_to_120C_s']:.0f} s (tau {tau:.0f} s) [assumed constants]",
              f"voltage headroom 8S: need Vq {head['Vq_A']:.1f} / {head['Vq_B']:.1f} V of {head['Vlim']:.1f} V ({head['util_A']*100:.0f} / {head['util_B']*100:.0f} %); no-load speed 8S {head['noload_rad_s_8S']:.0f} rad/s, 6S {head['noload_rad_s_6S']:.0f} rad/s vs hover {omA:.0f} / {omB:.0f} rad/s"]
    # envelope around the closed-loop mass
    env = []
    for mm in (m - 0.4, m - 0.2, m, m + 0.2, m + 0.4):
        e = trim16(mm, plan)
        eA, eB = e["rpmA"] * math.pi / 30, e["rpmB"] * math.pi / 30
        dd = drive(e["Q"], eA), drive(e["Q"], eB)
        e["P_el"] = dd[0]["P_in"] + dd[1]["P_in"] + P_FIXED; e["hover_min"] = hover_endurance(e["P_el"])["minutes"]; e["Iq_pk"] = dd[0]["Iq_pk"]
        e["Vq_B"] = vq(e["Q"], eB); env.append(e)
        lines.append(f"envelope m {mm:.2f} kg: rpm {e['rpmA']:.0f}/{e['rpmB']:.0f}, Q {e['Q']:.2f} N m, Iq {e['Iq_pk']:.1f} A, electrical {e['P_el']:.0f} W, hover {e['hover_min']:.2f} min, Vq_B {e['Vq_B']:.1f} V")
    kqA, kqB = QA / omA ** 2, QB / omB ** 2
    out = dict(mass_raw_kg=raw, mass_kg=m, margin=MARGIN, ballast_g=ballast * 1e3, ballast_side=side, ballast_B_g=(ballast * 1e3 if side == "B" else 0.0), ballast_A_g=(ballast * 1e3 if side == "A" else 0.0), ballast_radius_m=r_b, I_A=I_A, I_B=I_B,
               I_body_z=SI["body"][1] * MARGIN, rpmA=omA * 30 / math.pi, rpmB=omB * 30 / math.pi, omA=omA, omB=omB, Q=QA, kQ_A=kqA, kQ_B=kqB, T_total=r["TA"] + r["TB"],
               P_shaft=dA["P_shaft"] + dB["P_shaft"], P_el=P_el, I_bus=I_bus, hover_min=hover_min, hover_min_simple=hover_min_simple, hover_pack=he, P_fixed_W=P_FIXED, pack_usable_Wh=usable, driveA=dA, driveB=dB, thermal=ther, headroom=head, envelope=env,
               body2=dict(mass_kg=5.260, hover_min=3.06, Q=2.78, source='[repo body2/cephalo0-body2.md]'), rev6_sim_ref=REF_V6, trim_scale=dict(rpmA=_CAL['rpmA'], rpmB=_CAL['rpmB'], Q=_CAL['Q'], flight_model_5p26_pitch16=_CAL['raw']), pitch_deg=PITCH_DEG, flight_design_case=dict(mass_kg=4.746, rpmA=1575, rpmB=1805, Q=2.51, hover_min=2.33), body_v1=dict(mass_kg=5.224, hover_min=2.99, Q=2.763, P_el=1284.7), power_study=dict(hover_min=3.10, P_bus_W=1229.5, shaft_W=1026.0), masses_g={o: SI[o][0] * 1e3 for o in SI})
    json.dump(out, open(os.path.join(HERE, "out", "body_mass_loop.json"), "w"), indent=1, default=float)
    open(os.path.join(HERE, "out", "body_mass_loop_out.txt"), "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))

if __name__ == "__main__":
    main()
