"""Close the mass loop: motors sized from the torque the rotors need, mass iterated until consistent.  python3 mass_loop.py
Outputs mass_loop_out.txt (printed), mass_loop.json.  About 2 minutes.
Model: aero.Pair (blade element, coaxial wake kappa 0.7, 3 % thrust margin as the repo study), trimmed to equal torques.
Two polars: 'BEMT' = the study's own polar (FM 0.66, optimistic for a printed blade), 'plan' = the same lift, profile drag raised until the
shaft power at 3.82 kg equals the study's planning figure (ideal coaxial power / FM 0.45 = 630 W)."""
import sys, os, math, json
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import aero, params as PR
G, RHO = 9.81, 1.225

def trim_at(m, polar, kappa=0.7, tip_scale=1.0, n_sub=10, extra_T=1.03):
    P = aero.Pair(n_sub=n_sub, polar=polar, tip_scale=tip_scale)
    T = m * G * extra_T
    omA, omB, a, b = P.trim(T, kappa)
    Psh = a["Q"] * omA + b["Q"] * omB
    return dict(m=m, rpmA=omA * 30 / math.pi, rpmB=omB * 30 / math.pi, Q=a["Q"], P_shaft=Psh, TA=a["T"], TB=b["T"], share=a["T"] / (a["T"] + b["T"]),
                tipA=omA * P.A.R, tipB=omB * P.B.R, vi=float(np.mean(np.r_[a["v_ring"], b["v_ring"]])), area=P.A.area)

def ideal_power(m, area, kint=1.16):
    T = m * G * 1.03
    return kint * T * math.sqrt(T / (2 * RHO * area))

def calibrate_plan():
    base = dict(aero.POLAR_STUDY)
    area = aero.Rotor("A").area
    target = ideal_power(3.82, area) / 0.45
    lo, hi = 0.045, 0.30
    for _ in range(14):
        mid = 0.5 * (lo + hi)
        p = dict(base, cd0=mid)
        if trim_at(3.82, p)["P_shaft"] < target: lo = mid
        else: hi = mid
    return dict(base, cd0=0.5 * (lo + hi)), target

def loop(polar, label, tip_scale=1.0, fixed_drive_g=None, steer_g=0.0, pack_wh=PR.PACK_WH, verbose=True, extra=None):
    m = 3.82; hist = []
    for it in range(14):
        r = trim_at(m, polar, tip_scale=tip_scale)
        if fixed_drive_g is None:
            L = PR.build(Q_each=r["Q"], steer_g=steer_g, pack_wh=pack_wh, extra=extra)
        else:
            L = PR.build(motor_kg=fixed_drive_g / 2e3, steer_g=steer_g, pack_wh=pack_wh, extra=extra)
        t = PR.totals(L)
        hist.append((m, r["Q"], r["P_shaft"], t["m"]))
        if verbose: print(f"  [{label}] iter {it}: m {m:.3f} kg  Q each {r['Q']:.3f} N m  shaft {r['P_shaft']:.0f} W  -> list mass {t['m']:.3f} kg")
        if abs(t["m"] - m) < 0.0005: break
        m = t["m"]
    P_el = r["P_shaft"] / PR.DRIVE_ETA
    out = dict(label=label, m=m, rpmA=r["rpmA"], rpmB=r["rpmB"], Q=r["Q"], P_shaft=r["P_shaft"], P_el=P_el, I_bus=P_el / 21.0,
               hover_min=pack_wh * PR.PACK_USE / P_el * 60, share=r["share"], tipA=r["tipA"], tipB=r["tipB"],
               motor_g_each=(PR.motor_mass_for_torque(r["Q"]) * 1e3 if fixed_drive_g is None else fixed_drive_g / 2), hist=hist, totals=t)
    return out

if __name__ == "__main__":
    plan, tgt = calibrate_plan()
    print(f"calibrated planning polar: cd0 = {plan['cd0']:.3f} gives {tgt:.0f} W shaft at 3.82 kg [calc]")
    res = {}
    BAL = [("ballast on rotor B (h = 0)", 25, 0.0, 0.32 ** 2, "B")]
    res["study_published_planning_173g"] = loop(plan, "study as published (planning power, 173 g drives)", fixed_drive_g=173)
    res["study_BEMT_173g"] = loop(aero.POLAR_STUDY, "BEMT power, 173 g drives", fixed_drive_g=173)
    res["study_BEMT_real_motors"] = loop(aero.POLAR_STUDY, "BEMT power, motors sized")
    res["plan_real_motors"] = loop(plan, "planning power, motors sized, mockup radii")
    res["plan_real_motors_hingescale"] = loop(plan, "planning power, motors sized, real hinges (tip 0.972)", tip_scale=aero.HINGE_SCALE)
    res["design"] = loop(plan, "DESIGN: + steering 150 g + ballast 25 g", tip_scale=aero.HINGE_SCALE, steer_g=150, extra=BAL)
    res["design_80Wh"] = loop(plan, "design with an 80 Wh pack", tip_scale=aero.HINGE_SCALE, steer_g=150, extra=BAL, pack_wh=80.0)
    print()
    print(f"{'case':58s} {'m kg':>6s} {'rpm A':>6s} {'rpm B':>6s} {'Q N m':>6s} {'shaft W':>8s} {'elec W':>7s} {'bus A':>6s} {'motor g':>8s} {'hover min':>9s}")
    for k, r in res.items():
        print(f"{r['label']:58s} {r['m']:6.2f} {r['rpmA']:6.0f} {r['rpmB']:6.0f} {r['Q']:6.2f} {r['P_shaft']:8.0f} {r['P_el']:7.0f} {r['I_bus']:6.1f} {r['motor_g_each']:8.0f} {r['hover_min']:9.2f}")
    # pack needed for 5 min of hover on the planning case
    # envelope vs mass (design polar, real hinges, fixed motors)
    env = []
    for m in (3.8, 4.0, 4.25, 4.5, 4.75, 5.0):  # envelope on the design polar
        e = trim_at(m, plan, tip_scale=aero.HINGE_SCALE)
        e["P_el"] = e["P_shaft"] / PR.DRIVE_ETA; e["I_bus"] = e["P_el"] / 21.0
        env.append(e)
        print(f"envelope m {m:.2f}: rpm A {e['rpmA']:.0f} B {e['rpmB']:.0f}  Q {e['Q']:.2f}  shaft {e['P_shaft']:.0f} W  bus {e['I_bus']:.1f} A  tip {e['tipA']:.0f}/{e['tipB']:.0f} m/s")
    json.dump(dict(plan_polar=plan, cases={k: {kk: vv for kk, vv in v.items() if kk != "totals"} for k, v in res.items()}, totals_final=res["design"]["totals"], envelope=env),
              open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "mass_loop.json"), "w"), indent=1, default=float)
