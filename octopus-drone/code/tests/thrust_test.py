"""hand3 thrust test: full-throttle thrust of the finger rotor of a design folder, with the knuckle drag taken directly from
the finger solids (no 0.965 shortcut).  ESTIMATE: blade-element momentum + NeuralFoil polars; no CFD, no spin test.

    python3 thrust_test.py <design_folder> [--out <json path>] [--no-write] [--min-low 20.0] [--body-r <mm>]

<design_folder> must hold hand3_design.py and hand3_finger.py (e.g. a copy of hand3c).  The thrust model is the project's
claude/code/hand3_thrust.py, unchanged (looked for beside this file, then in ./model).  Steps:
  1  knuckle frontal area beyond the clean airfoil, measured on the solids as check 9 of hand3_cad_checks.py (knuckle_area.py)
  2  plan D (the design file's finger) with that area x Cd 0.5 as drag at K1, K2, K3; low and high section data
  3  full throttle on the SE 2816 810KV / 6S motor line, 11 N and 13.9 N hover points, rotor q/T
Prints PASS / FAIL:  low-estimate full-throttle thrust >= 20.0 N,  motor current <= I_max and electrical power <= P_max.
The motor line of hand3_thrust.py holds the current at I_max (an ESC current limit), so the motor check passes by construction
whenever a full-throttle point exists; what it guards is the thrust quoted under that limit.  A note is printed when the rotor
would draw more than I_max at full voltage without the limit (the limit then has to be set in the ESC).
Speeds are printed against the design speed (hand3_design.RPM_MAX, 12,400 rpm) and the proof speed (1.15 x).
Writes hand3_thrust_cad.json (same keys as the project's file, plus extras) into the design folder unless --out / --no-write.
Exit code 0 = PASS, 1 = FAIL.

low  = NeuralFoil with transition forced at 5 % chord, lift x 0.9, drag x 1.3 + 0.004 (gaps, pad seams, layer lines)
high = NeuralFoil with early natural transition (n_crit 4), clean
Both: torque x 1.17 (calibrated on the maker's 10x5x3 point), no lift over 2.4 mm at each knuckle, download on the body
under the rotor as in hand3_thrust.py (DRUM_R 51 mm: the rev C drum; kept so the numbers compare with rev C / rev D).
--body-r <mm> changes that radius (e.g. 41 for the hub C body: rings and yokes inside dia 72, rod tabs to dia 82); the
PASS / FAIL in the report was set with the default.
"""
import sys, os, json, importlib, importlib.util
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import knuckle_area as KA

CD_KNUCKLE = 0.5            # on the CAD frontal area (as the rev C / rev D hand3_thrust_cad.json)
ETA_EL = 0.80               # shaft -> electrical at part throttle, as thrust_d.py (P_el = P_shaft / 0.8)
PLAN = "D thin airfoil finger"


def load_model(H):
    """The project's hand3_thrust.py, imported fresh against this design's hand3_design module."""
    for p in (os.path.join(HERE, "hand3_thrust.py"), os.path.join(HERE, "model", "hand3_thrust.py")):
        if os.path.exists(p): break
    else:
        raise SystemExit("hand3_thrust.py not found beside thrust_test.py or in ./model")
    sys.modules["hand3_design"] = H
    spec = importlib.util.spec_from_file_location("hand3_thrust", p); TH = importlib.util.module_from_spec(spec)
    sys.modules["hand3_thrust"] = TH; spec.loader.exec_module(TH)
    return TH


def polar_tabs(TH, chord=None, tc=None, camber=None):
    """low / high polar tables [section, alpha] for plan D, or for a changed chord(r) [m], t/c(r), camber."""
    if chord is None and camber is None:
        return {k: TH.polar_tables(PLAN, s)[:2] for k, s in (("low", "nf_trip"), ("high", "nf_turb"))}
    import aerosandbox as asb
    H = sys.modules["hand3_design"]; P = TH.PLANS[PLAN]
    chord = chord or P["chord"]; tc = tc or P["tc"]; camber = H.CAMBER if camber is None else camber; out = {}
    for k, src in (("low", "nf_trip"), ("high", "nf_turb")):
        cl = np.zeros((len(TH.R_SEC), len(TH.ALPHAS))); cd = cl.copy()
        for i, r in enumerate(TH.R_SEC):
            V = P["rpm_ref"] * 2 * np.pi / 60 * r
            kw = dict(n_crit=4.0) if src == "nf_turb" else dict(xtr_upper=0.05, xtr_lower=0.05)
            a = asb.Airfoil(name="s", coordinates=TH.naca4(camber, H.CAMBER_X, tc(r))).get_aero_from_neuralfoil(
                alpha=TH.ALPHAS, Re=V * chord(r) / TH.NU, mach=min(V / TH.A_SND, 0.6), model_size="xlarge", **kw)
            cl[i], cd[i] = a["CL"], a["CD"]
        if src == "nf_trip": cl *= 0.9; cd = cd * 1.3 + 0.004
        out[k] = (cl, cd)
    return out


H_RPM = [None]              # design speed, set by evaluate(): thrust is also given with the speed capped there


def motor_point(TH, rpm, Q):
    """Current, applied voltage and electrical power of the motor model at a shaft point."""
    I = Q / TH.KT + TH.I0; V = rpm / TH.KV + I * TH.R_EFF
    return I, V, I * V


def operating_points(TH, chord, pitch_fn, tabs, prot, hover=(11.0, 13.9)):
    """Full throttle and hover points for the low and high section data.  prot: [(radius m, drag area m2 per blade)]."""
    out = {}
    for key in ("low", "high"):
        cl, cd = tabs[key]
        run = lambda rpm: TH.bemt(rpm, chord, pitch_fn, cl, cd, prot=prot, gaps=TH.GAPS)
        rf = TH.full_throttle(run); b = run(rf); T = TH.net_thrust(b); I, V, Pel = motor_point(TH, rf, b["Q"])
        ru = TH.full_throttle(run, i_lim=1e9); bu = run(ru)          # what the rotor would ask for at full voltage with no current limit
        d = dict(T_max=float(T), rpm=float(rf), P_shaft=float(b["P"]), Q=float(b["Q"]), qT=float(b["Q"] / T), I=float(I), V=float(V), P_el=float(Pel),
                 tip_speed=float(rf * 2 * np.pi / 60 * TH.R), download=float(b["T"] - T), alpha75=float(np.interp(0.75 * TH.R, b["rr"], b["alpha"])),
                 T_at_design_rpm=float(TH.net_thrust(run(min(rf, H_RPM[0])))) if H_RPM[0] else None,
                 I_no_limit=float(motor_point(TH, ru, bu["Q"])[0]), P_el_no_limit=float(motor_point(TH, ru, bu["Q"])[2]), T_no_limit=float(TH.net_thrust(bu)), rpm_no_limit=float(ru),
                 limit="current" if rf < (TH.V_FULL - TH.I_MAX * TH.R_EFF) * TH.KV else "voltage")
        for Tw in hover:
            if T >= Tw:
                rp = TH.rpm_for(run, Tw); bb = run(rp); Ih, Vh, Ph = motor_point(TH, rp, bb["Q"])
                d[f"hover{Tw}"] = dict(rpm=float(rp), P_shaft=float(bb["P"]), P_el=float(bb["P"] / ETA_EL), P_el_motor_model=float(Ph), I=float(Ih), qT=float(bb["Q"] / Tw))
            else: d[f"hover{Tw}"] = None
        out[key] = d
    return out


def evaluate(folder, areas=None, cd=CD_KNUCKLE, body_r=None):
    H, F = KA.load(folder); TH = load_model(H); H_RPM[0] = H.RPM_MAX
    if body_r is not None: TH.DRUM_R = body_r * 1e-3
    if areas is None: areas = KA.frontal_areas(H, F)
    prot = [(rk * 1e-3, a * 1e-6 * cd) for rk, a in zip(H.KN, areas)]
    P = TH.PLANS[PLAN]
    res = operating_points(TH, P["chord"], lambda r: H.PITCH, polar_tabs(TH), prot)
    return H, TH, areas, res


def report(H, TH, areas, res, cd=CD_KNUCKLE, min_low=20.0):
    P_MAX, I_MAX = H.MOTOR["P_max"], H.MOTOR["I_max"]; rpm_d = H.RPM_MAX; rpm_p = 1.15 * rpm_d
    tip_d = rpm_d * 2 * np.pi / 60 * TH.R
    print(f"design: R {H.R_TIP} mm, knuckles {H.KN}, chord {H.CHORD}, thick {H.THICK} + pad {H.PAD_T}, camber {H.CAMBER}, pitch {H.PITCH} deg, levers {H.LEVER}")
    print(f"knuckle frontal area beyond the airfoil (K1, K2, K3): {areas} mm2, Cd {cd}; body under the rotor r {TH.DRUM_R * 1e3:.0f} mm (download)")
    ok = True; lines = []
    for key in ("low", "high"):
        d = res[key]; h = d["hover11.0"]
        print(f"{key:4s}: full throttle {d['T_max']:.2f} N at {d['rpm']:.0f} rpm ({d['limit']}-limited), shaft {d['P_shaft']:.0f} W, {d['I']:.1f} A, "
              f"{d['P_el']:.0f} W electrical, q/T {d['qT']:.4f} m, download {d['download']:.2f} N"
              + (f" | 11 N hover: {h['rpm']:.0f} rpm, {h['P_el']:.0f} W electrical" if h else " | cannot hover 11 N"))
        print(f"      speed: {d['rpm'] / rpm_d:.3f} x design ({rpm_d:.0f} rpm), {d['rpm'] / rpm_p:.3f} x proof ({rpm_p:.0f} rpm); tip {d['tip_speed']:.0f} m/s "
              f"(design {tip_d:.0f} m/s, Mach {d['tip_speed'] / TH.A_SND:.2f})"
              + (f"   <-- ABOVE THE DESIGN SPEED; capped at {rpm_d:.0f} rpm: {d['T_at_design_rpm']:.2f} N" if d["rpm"] > rpm_d else ""))
        c_I = d["I"] <= I_MAX + 0.05; c_P = d["P_el"] <= P_MAX + 1.0
        lines.append((f"{key}: motor current {d['I']:.1f} A <= {I_MAX} A", c_I)); lines.append((f"{key}: electrical power {d['P_el']:.0f} W <= {P_MAX:.0f} W", c_P))
        ok &= c_I and c_P
    c_T = res["low"]["T_max"] >= min_low; ok &= c_T
    lines.insert(0, (f"low-estimate full-throttle thrust {res['low']['T_max']:.2f} N >= {min_low} N (margin {100 * (res['low']['T_max'] / min_low - 1):+.1f} %)", c_T))
    for txt, c in lines: print(("  ok   " if c else "  FAIL ") + txt)
    for k in ("low", "high"):
        d = res[k]
        if d["I_no_limit"] > I_MAX + 0.05:
            print(f"  note: {k}: these figures rely on the ESC holding the current at {I_MAX} A; at full voltage with no limit the rotor would draw "
                  f"{d['I_no_limit']:.1f} A / {d['P_el_no_limit']:.0f} W ({d['T_no_limit']:.2f} N at {d['rpm_no_limit']:.0f} rpm)")
    over = [k for k in ("low", "high") if res[k]["rpm"] > rpm_d]
    if over: print(f"  note: full throttle is above the {rpm_d:.0f} rpm design speed on the {' and '.join(over)} estimate (not a pass criterion; proof is {rpm_p:.0f} rpm)")
    print("PASS" if ok else "FAIL")
    return bool(ok)


def to_json(H, areas, res, ok, cd=CD_KNUCKLE, min_low=20.0, body_r=None):
    def blk(d):
        o = dict(T_max=round(d["T_max"], 2), rpm=round(d["rpm"]), P_shaft=round(d["P_shaft"]), qT=round(d["qT"], 4),
                 hover11_P_el=round(d["hover11.0"]["P_el"]) if d["hover11.0"] else None, hover13_9_P_el=round(d["hover13.9"]["P_el"]) if d["hover13.9"] else None)
        o.update(I_A=round(d["I"], 1), P_el=round(d["P_el"]), tip_speed=round(d["tip_speed"], 1), limit=d["limit"], T_at_design_rpm=round(d["T_at_design_rpm"], 2),
                 I_no_limit_A=round(d["I_no_limit"], 1), P_el_no_limit=round(d["P_el_no_limit"]),
                 hover11_rpm=round(d["hover11.0"]["rpm"]) if d["hover11.0"] else None)
        return o
    k = res["low"]["hover13.9"]
    return dict(note=f"R {H.R_TIP} mm, pitch {H.PITCH} deg, levers {H.LEVER}: BEMT + NeuralFoil plan D at full throttle with the knuckle drag computed directly "
                     f"from the finger solids (frontal area beyond the airfoil x Cd {cd}); no 0.965 shortcut. Estimate, no spin test. thrust_test.py",
                knuckle_area_mm2=areas, cd=cd, low=blk(res["low"]), high=blk(res["high"]),
                K_W_per_N15=round(k["P_el"] / 13.9 ** 1.5, 2) if k else None,
                check=dict(result="PASS" if ok else "FAIL", min_low_N=min_low, body_r_mm=body_r if body_r is not None else 51.0, rpm_design=H.RPM_MAX, rpm_proof=round(1.15 * H.RPM_MAX), I_max=H.MOTOR["I_max"], P_max=H.MOTOR["P_max"]))


if __name__ == "__main__":
    a = sys.argv[1:]
    if not a or a[0].startswith("-"): raise SystemExit(__doc__)
    folder = a[0]; out = os.path.join(folder, "hand3_thrust_cad.json"); min_low = 20.0; body_r = None
    if "--body-r" in a: body_r = float(a[a.index("--body-r") + 1])
    if "--out" in a: out = a[a.index("--out") + 1]
    if "--no-write" in a: out = None
    if "--min-low" in a: min_low = float(a[a.index("--min-low") + 1])
    H, TH, areas, res = evaluate(folder, body_r=body_r)
    ok = report(H, TH, areas, res, min_low=min_low)
    if out:
        json.dump(to_json(H, areas, res, ok, min_low=min_low, body_r=body_r), open(out, "w"), indent=1); print("wrote", out)
    sys.exit(0 if ok else 1)
