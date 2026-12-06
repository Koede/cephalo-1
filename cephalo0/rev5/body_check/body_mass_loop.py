"""Cephalo-0 body: the flight mass loop re-run with the real body mass list.   python3 body_mass_loop.py   (about 1 minute)
A copy of flight/mass_loop.py with the motors fixed at the real RO80 (352 g, not sized from a scaling law), the pack at 8S 2.7 Ah,
the drive efficiency computed from the motor constants instead of the flat 0.72, and the mass taken from the CAD parts list
(body_design.py) plus the arm placeholders (20 g per segment plus servos, flight/params.py).  The spin inertias come from the CAD
solids.  Ballast on rotor B is recomputed so that I_A om_A = I_B om_B.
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

MARGIN = 1.05            # [assumed] on the drawn masses: 5 % for what is not drawn (the flight study used 1.08 on a coarse list)
F_FE = 6.0               # W per motor, iron + bearing + windage at hover speed [assumed]
ESC_ETA = 0.97           # [assumed] 8S FOC drive, conduction + switching
R_RING = 0.040           # ohm per rotor, wire + slip ring pair contact [assumed]
P_AVIONICS = 18.0        # W, flight controller + radio + camera + servo holding [assumed]
V_LOAD = 8 * 3.7         # V under load [assumed; sag at 30 A: 8 x 4 mohm x 30 A = 1 V]

def spin_inertias(parts):
    """I about the mast axis (kg m2) for rotors A and B, fixed body, and masses (kg), from the CAD solids; arms from the placeholders."""
    out = {o: [0.0, 0.0] for o in ("A", "B", "body")}
    for p in parts:
        m, c, I, V = p.props()
        o = p.owner if p.owner in ("A", "B") else "body"
        Izz = (I[2][2] if np.ndim(I) == 2 and np.any(I) else 0.0) + m * (c[0] ** 2 + c[1] ** 2)
        out[o][0] += m * 1e-3; out[o][1] += Izz * 1e-9
    for n, grp, m, c in BD.lumped_arms("propeller"):
        out[grp][0] += m * 1e-3; out[grp][1] += m * 1e-3 * (c[0] ** 2 + c[1] ** 2) * 1e-6
    return out

def drive(Q, om):
    """electrical power for one rotor: motor copper + iron, ESC, wiring; and the phase current, from the RO80 constants [calc]"""
    Iq = Q / MOTOR["KT_sine_per_Apk"]
    P_sh = Q * om
    P_cu = 1.5 * Iq ** 2 * MOTOR["R_phase"]
    P_motor_in = P_sh + P_cu + F_FE
    P_dc = P_motor_in / ESC_ETA
    I_dc = P_dc / V_LOAD
    P_ring = I_dc ** 2 * R_RING
    return dict(Iq_pk=Iq, I_rms=Iq / math.sqrt(2), P_shaft=P_sh, P_cu=P_cu, P_fe=F_FE, P_esc=P_dc - P_motor_in, P_ring=P_ring, P_in=P_dc + P_ring, I_dc=I_dc,
                eta=P_sh / (P_dc + P_ring))

def main():
    parts, sh = BD.build()
    SI = spin_inertias(parts)
    raw = sum(v[0] for v in SI.values())
    plan, tgt = ML.calibrate_plan()
    lines = [f"planning polar cd0 {plan['cd0']:.3f}  [repo flight/mass_loop.py calibrate_plan]"]
    lines.append(f"CAD mass list: A {SI['A'][0]*1e3:.0f} g, B {SI['B'][0]*1e3:.0f} g, fixed body {SI['body'][0]*1e3:.0f} g (arms as placeholders), raw {raw*1e3:.0f} g, x{MARGIN} = {raw*MARGIN*1e3:.0f} g")
    m = raw * MARGIN; ballast = 0.0; r_b = 0.32
    for it in range(8):
        r = ML.trim_at(m, plan, tip_scale=aero.HINGE_SCALE)
        omA, omB = r["rpmA"] * math.pi / 30, r["rpmB"] * math.pi / 30
        I_A = SI["A"][1]; I_B = SI["B"][1] + ballast * r_b ** 2      # CAD inertias without the margin (the margin has no known distribution)
        need = I_A * omA / omB - SI["B"][1]
        b_new = max(need / r_b ** 2, 0.0)
        m_new = (raw + b_new) * MARGIN if False else raw * MARGIN + b_new
        lines.append(f"  iter {it}: m {m:.4f} kg -> rpm A {r['rpmA']:.0f} B {r['rpmB']:.0f}, Q {r['Q']:.3f} N m, ballast on B {b_new*1e3:.1f} g at r {r_b} m")
        if abs(m_new - m) < 5e-4 and abs(b_new - ballast) < 5e-4: break
        m, ballast = m_new, b_new
    QA = QB = r["Q"]
    dA, dB = drive(QA, omA), drive(QB, omB)
    P_el = dA["P_in"] + dB["P_in"] + P_AVIONICS
    I_bus = P_el / V_LOAD
    usable = PACK["Wh"] * 0.8
    hover_min = usable / P_el * 60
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
              f"electrical {P_el:.0f} W incl. avionics {P_AVIONICS:.0f} W, bus {I_bus:.1f} A at {V_LOAD:.1f} V; usable {usable:.0f} Wh -> hover {hover_min:.2f} min (flight study 2.33 min on 60 Wh, 80 Wh case 2.94 min)",
              f"drive efficiency pack to shaft {(dA['P_shaft']+dB['P_shaft'])/P_el:.2f} (flight study assumed 0.72)",
              f"thermal RO80: hover torque {QA:.2f} N m is {ther['ratio']:.1f}x the rated {MOTOR['rated_torque']} N m; copper {dA['P_cu']:.0f} W each; steady rise {ther['dT_steady_K']:.0f} K at Rth {MOTOR['Rth_K_per_W']} K/W [assumed]; "
              f"time to +95 K {ther['time_to_120C_s']:.0f} s (tau {tau:.0f} s) [assumed constants]",
              f"voltage headroom 8S: need Vq {head['Vq_A']:.1f} / {head['Vq_B']:.1f} V of {head['Vlim']:.1f} V ({head['util_A']*100:.0f} / {head['util_B']*100:.0f} %); no-load speed 8S {head['noload_rad_s_8S']:.0f} rad/s, 6S {head['noload_rad_s_6S']:.0f} rad/s vs hover {omA:.0f} / {omB:.0f} rad/s"]
    # envelope around the closed-loop mass
    env = []
    for mm in (m - 0.4, m - 0.2, m, m + 0.2, m + 0.4):
        e = ML.trim_at(mm, plan, tip_scale=aero.HINGE_SCALE)
        eA, eB = e["rpmA"] * math.pi / 30, e["rpmB"] * math.pi / 30
        dd = drive(e["Q"], eA), drive(e["Q"], eB)
        e["P_el"] = dd[0]["P_in"] + dd[1]["P_in"] + P_AVIONICS; e["hover_min"] = usable / e["P_el"] * 60; e["Iq_pk"] = dd[0]["Iq_pk"]
        e["Vq_B"] = vq(e["Q"], eB); env.append(e)
        lines.append(f"envelope m {mm:.2f} kg: rpm {e['rpmA']:.0f}/{e['rpmB']:.0f}, Q {e['Q']:.2f} N m, Iq {e['Iq_pk']:.1f} A, electrical {e['P_el']:.0f} W, hover {e['hover_min']:.2f} min, Vq_B {e['Vq_B']:.1f} V")
    kqA, kqB = QA / omA ** 2, QB / omB ** 2
    out = dict(mass_raw_kg=raw, mass_kg=m, margin=MARGIN, ballast_B_g=ballast * 1e3, ballast_radius_m=r_b, I_A=SI["A"][1], I_B=SI["B"][1] + ballast * r_b ** 2,
               I_body_z=SI["body"][1] * MARGIN, rpmA=omA * 30 / math.pi, rpmB=omB * 30 / math.pi, omA=omA, omB=omB, Q=QA, kQ_A=kqA, kQ_B=kqB, T_total=r["TA"] + r["TB"],
               P_shaft=dA["P_shaft"] + dB["P_shaft"], P_el=P_el, I_bus=I_bus, hover_min=hover_min, pack_usable_Wh=usable, driveA=dA, driveB=dB, thermal=ther, headroom=head, envelope=env,
               flight_design_case=dict(mass_kg=4.746, rpmA=1575, rpmB=1805, Q=2.51, hover_min=2.33), masses_g={o: SI[o][0] * 1e3 for o in SI})
    json.dump(out, open(os.path.join(HERE, "out", "body_mass_loop.json"), "w"), indent=1, default=float)
    open(os.path.join(HERE, "out", "body_mass_loop_out.txt"), "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))

if __name__ == "__main__":
    main()
