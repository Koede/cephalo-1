#!/usr/bin/env python3
"""Common-basis scoring of the eight Cephalo-0 concepts (C1..C8).

Run:  python3 scoring.py     (writes scores.json next to this file)

Every input carries a tag in the TAGS dict or in a comment:
  [calc] derived here, [repo] from the project files, [looked-up] sweep value,
  [guessed] estimate with no source.  Nothing here is a measured value.

Common basis (see NORMALISATION notes in the JSON):
  battery 60 Wh usable [repo], bus eff 0.83 + 30 W avionics [sweep],
  rho 1.2, g 9.81, ball radius 0.15, Crr 0.01, 0.7 usable pendulum fraction,
  mu 0.5, I_c 0.164, STS3215 2.94 N m / 62 g, STS3250 4.9 N m / 75 g (unverified),
  repo motor class 3.6 N m ESC limit (85 % usable) for direct drive.
"""
import json
import math
import os
import random

G = 9.81
RHO = 1.2
RB = 0.15            # ball radius
ETA_BUS = 0.83       # motor+ESC+bus [sweep]
P_AVIONICS = 30.0    # W [sweep]
E_WH = 60.0          # usable pack Wh [repo]
BASE_MASS = 5.30     # kg [repo, approx]
CRR = 0.01           # [guessed, sweep]
MU = 0.5
I_C = 0.164
USABLE = 0.7         # pendulum usable fraction [guessed, sweep]
GRIP_CAP = MU * G * I_C / RB          # 5.36 N m
STS3215, STS3250 = 2.94, 4.9          # N m stall [looked-up sweep], [repo]
Q_DIRECT = 0.85 * 3.6                 # N m per rotor, repo ESC limit
Q_GEARED = 0.85 * 1.2 * 4.5 * 0.95    # N m, guessed 1.2 N m motor, 4.5:1, 0.95 belt (C5, C8)
CT_SIGMA = 0.10                       # [guessed]

WEIGHTS = {
    "rolling": 0.18, "walking": 0.18, "hover": 0.15, "control": 0.12,
    "transform": 0.12, "hinge": 0.08, "mass": 0.07, "build": 0.10,
}

# ---------------------------------------------------------------- concept data
# mass: rough = agent central, lo/hi = agent range, adj = my normalisation items.
# adj items: (kg, tag, text).
SLIP = (-0.08, "[guessed]", "remove slip ring (no spinning electronics); boards are already inside the 0.511 kg rotor-group remainder")
YAW = (-0.052, "[looked-up+guessed]", "4 hip-yaw servos STS3215 62 g instead of STS3250 75 g (yaw load 0.5-0.7 N m, TM >4)")
WIRE = (0.05, "[guessed]", "leg-servo harness, same 0.05 kg every concept has to carry")

CONCEPTS = {
    "C1-current": dict(
        name="Rev 6.1 arms-as-blades + 4 root-yaw servos",
        mass=dict(rough=5.68, lo=5.56, hi=5.87, adj=[]),
        hover=dict(R=0.33, FM=0.45, k=1.0, eta_tr=1.0, fm_lo=0.35, fm_hi=0.50, coax=False),
        rotor=dict(kind="repo_scaled", Q_ref=2.74, T_ref=51.6, rpm_A_ref=1744, q_lim=Q_DIRECT),
        walk=dict(dof=2, joints=[(STS3250, 3.08), (STS3215, 0.70)], M_ref=5.68,
                  ssm=24.6, step=0.08, cycle=2.2),
        roll=dict(kind="stops"),
        s_f_seam=0.05, m_add_roll=0.0,
        ctrl=dict(m_ctrl=0.44 * G * 0.030, landing=0, yaw=1),
        trans=dict(n_act=22, n_pass=1, n_slide=2, n_index=1, n_cross=0),
        hinge=dict(m=0.165, r=0.274, ded_path=2, ded_elec=2),
        build=[("machined Al doublers / steel plates", 1), ("CFRP ribs", 1),
               ("arms-as-blades spin rig", 2), ("custom coax+moving-mass firmware", 1)],
    ),
    "C2-umbrella-pendulum-core": dict(
        name="Umbrella mast rotor + five-bar legs + pendulum core",
        mass=dict(rough=5.99, lo=5.44, hi=6.68, adj=[YAW, SLIP, WIRE]),
        hover=dict(R=0.40, FM=0.65, k=1.14, eta_tr=1.0, coax=True),
        rotor=dict(kind="sigma", n=2, sigma=2 * 0.05 / (math.pi * 0.40), q_lim=Q_DIRECT),
        walk=dict(dof=3, joints=[(STS3250, 1.43), (STS3215, 0.57)], M_ref=5.99,
                  ssm=24.9, step=0.11, cycle=2.2),
        roll=dict(kind="pendulum", shell=1.0, e=0.035, v=0.94, steer=0.7),
        s_f_seam=0.144, m_add_roll=0.87,
        ctrl=dict(m_ctrl="legs", leg_m=0.30 - 0.013, stroke=0.045, landing=2, yaw=1),
        trans=dict(n_act=17, n_pass=3, n_slide=1, n_index=1, n_cross=0),
        hinge=dict(m=0.070, r=0.21, ded_path=0, ded_elec=0),
        build=[("CFRP spar", 1), ("machined hub lugs", 1),
               ("passive two-segment blades spin rig", 2), ("leg-as-mass firmware", 1)],
    ),
    "C3-hemisphere-two-wheeler": dict(
        name="Hemisphere two-wheeler, hub-motor rotors",
        mass=dict(rough=5.80, lo=5.33, hi=6.39,
                  adj=[YAW, (0.06, "[repo]", "undo double count: rotor boards (2x30 g) already inside the 0.511 kg remainder"), WIRE]),
        hover=dict(R=0.37, FM=0.65, k=1.14, eta_tr=1.0, coax=True),
        rotor=dict(kind="sigma", n=2, sigma=2 * 0.06 / (math.pi * 0.37), q_lim=Q_DIRECT),
        walk=dict(dof=3, joints=[(STS3250, 1.68), (STS3215, 0.65)], M_ref=5.80,
                  ssm=24.9, step=0.11, cycle=2.2),
        roll=dict(kind="shifter", m_e=0.55 * 0.090, v=2.04, steer=0.7),
        s_f_seam=0.128, m_add_roll=0.12,
        ctrl=dict(m_ctrl=0.55 * G * 0.045, landing=0, yaw=1),
        trans=dict(n_act=18, n_pass=0, n_slide=1, n_index=1, n_cross=1),
        hinge=dict(m=0.060, r=0.26, ded_path=0, ded_elec=0),
        build=[("machined Al rim tie rings / lugs", 1),
               ("CFRP blades (same duty as C2/C6; added for consistency)", 1),
               ("hemisphere rotor with bolt-locked folding blades spin rig", 2),
               ("coax + moving-mass firmware", 1)],
    ),
    "C4-tape-rotor-omni-cart": dict(
        name="Rolled-strip coax rotor + omni-cart + five-bar legs",
        mass=dict(rough=6.32, lo=5.83, hi=6.99,
                  adj=[YAW, (0.01, "[guessed]", "slip ring only 0.08 (was 0.09 incl. a board)")]),
        hover=dict(R=0.65, FM=0.62, k=1.14, eta_tr=1.0, coax=True),
        rotor=dict(kind="sigma", n=2, sigma=2 * 0.035 / (math.pi * 0.65), q_lim=Q_DIRECT),
        walk=dict(dof=3, joints=[(STS3250, 1.51), (STS3215, 0.60)], M_ref=6.32,
                  ssm=24.9, step=0.11, cycle=2.2),
        roll=dict(kind="pendulum", shell=0.78, e=0.040 * math.sin(math.radians(60)),
                  v=0.76, steer=1.0),
        s_f_seam=0.122, m_add_roll=0.46,
        ctrl=dict(m_ctrl="legs", leg_m=0.23 - 0.013, stroke=0.045, landing=2, yaw=1),
        trans=dict(n_act=19, n_pass=3, n_slide=1, n_index=1, n_cross=0),
        hinge=dict(strip=(0.0405, 0.355), tip=(0.010, 0.65), ded_path=0, ded_elec=0),
        build=[("spring-steel strips", 1), ("machined steel lugs / hub seats / pawls", 1),
               ("flexible rolled blades spin rig", 2), ("leg-as-mass firmware", 1)],
    ),
    "C5-band-single-rotor-monowheel": dict(
        name="Single rotor on spinning band, legs as stator",
        mass=dict(rough=5.35, lo=4.87, hi=6.00, adj=[SLIP, WIRE]),
        hover=dict(R=0.45, FM=0.60, k=1.0, eta_tr=0.95, coax=False),
        rotor=dict(kind="sigma", n=1, sigma=3 * 0.05 / (math.pi * 0.45), q_lim=Q_GEARED),
        walk=dict(dof=3, joints=[(STS3250, 1.28), (STS3215, 0.51)], M_ref=5.35,
                  ssm=24.9, step=0.11, cycle=2.2),
        roll=dict(kind="shifter", m_e=0.44 * 0.040, v=2.04, steer=0.7),
        s_f_seam=0.025, m_add_roll=0.18,
        ctrl=dict(m_ctrl=0.56, landing=2, yaw=1),   # vane moment net of anti-torque [calc, C5 file]
        trans=dict(n_act=16, n_pass=3, n_slide=1, n_index=0, n_cross=0),
        hinge=dict(m=0.070, r=0.295, ded_path=0, ded_elec=0),
        build=[("CFRP blade spars / hoop", 1), ("machined root lugs", 1),
               ("280 mm guide-roller ring (bearing >100 mm)", 1),
               ("passive Z-fold blades spin rig", 2), ("leg-vane stator thrust rig", 2),
               ("single-rotor H 4.8 N m s firmware", 1)],
    ),
    "C6-eighths-bulge-roller": dict(
        name="Orange-peel eighths bulge roller + 2-DOF legs",
        mass=dict(rough=5.47, lo=4.99, hi=6.18, adj=[YAW, SLIP]),
        hover=dict(R=0.40, FM=0.65, k=1.14, eta_tr=1.0, coax=True),
        rotor=dict(kind="sigma", n=2, sigma=2 * 0.05 / (math.pi * 0.40), q_lim=Q_DIRECT),
        walk=dict(dof=2, joints=[(STS3250, 2.43), (STS3215, 0.54)], M_ref=5.47,
                  ssm=25.0, step=0.085, cycle=2.2),   # step 0.137 -> 0.085: foot-arc scuff (C6 file)
        roll=dict(kind="bulge", d=0.0055, v=0.13, steer=0.7),
        s_f_seam=0.03, m_add_roll=0.35,
        ctrl=dict(m_ctrl="legs", leg_m=0.375, stroke=0.040, landing=2, yaw=1),
        trans=dict(n_act=15, n_pass=2, n_slide=1, n_index=1, n_cross=0),
        hinge=dict(m=0.070, r=0.21, ded_path=0, ded_elec=0),
        build=[("CFRP blade spars", 1), ("machined hub lugs", 1),
               ("passive two-segment blades spin rig", 2), ("bulge roller bench rig", 2),
               ("custom leg mixing firmware", 1)],
    ),
    "C7-pole-to-pole-clean-ball": dict(
        name="Telescoping blades + leadscrew legs + rolling band",
        mass=dict(rough=6.11, lo=5.49, hi=7.30, adj=[SLIP]),
        hover=dict(R=0.50, FM=0.55, k=1.14, eta_tr=1.0, coax=True),
        rotor=dict(kind="sigma", n=2, sigma=2 * 0.045 / (math.pi * 0.50), q_lim=Q_DIRECT),
        walk=dict(dof=3, joints=[(STS3250, 3.13)], M_ref=6.11,
                  ssm=25.0, step=0.12, cycle=4.2),
        roll=dict(kind="shifter", m_e=0.44 * 0.060 + 0.92 * 0.030, v=0.94, steer=0.7),
        s_f_seam=0.011, m_add_roll=0.46,
        ctrl=dict(m_ctrl="tilt", h=0.34, tilt_deg=3.0, leg_swing=0.24, landing=2, yaw=1),
        trans=dict(n_act=23, n_pass=2, n_slide=21, n_index=1, n_cross=0),
        hinge=dict(m=0.090, r=0.22, ded_path=0, ded_elec=0),
        build=[("CFRP 4-section telescoping blades", 1),
               ("two ~190 mm band bearings", 2),
               ("telescoping blades spin rig", 2), ("head-tilt + leg-swing control firmware", 1)],
    ),
    "C8-popup-hoop-duct": dict(
        name="Single rotor in pop-up spring-steel hoop",
        mass=dict(rough=5.91, lo=5.22, hi=6.81, adj=[SLIP, WIRE]),
        hover=dict(R=0.38, FM=0.60, k=1.0, eta_tr=0.95, coax=False),
        rotor=dict(kind="sigma", n=1, sigma=3 * 0.05 / (math.pi * 0.38), q_lim=Q_GEARED),
        walk=dict(dof=3, joints=[(STS3250, 1.31), (STS3215, 0.56)], M_ref=5.91,
                  ssm=24.9, step=0.11, cycle=2.2),
        roll=dict(kind="pendulum", shell=1.0, e=0.030, v=0.94, steer=0.7),
        s_f_seam=0.20, m_add_roll=0.77,
        ctrl=dict(m_ctrl=0.49 + 0.13, landing=2, yaw=1),
        trans=dict(n_act=24, n_pass=3, n_slide=1, n_index=1, n_cross=1),
        hinge=dict(m=0.070, r=0.205, ded_path=0, ded_elec=0),
        build=[("spring-steel hoops", 1), ("CFRP blade spars", 1), ("machined hub lugs", 1),
               ("pop-up hoop rig", 2), ("passive two-segment blades spin rig", 2),
               ("fabric-fin stator thrust rig", 2),
               ("single-rotor + flap/pack mixing firmware (stock SingleCopter unverified, so deducted)", 1)],
    ),
}

# --------------------------------------------------------------------- helpers
def clip(x, lo=0.0, hi=10.0):
    return max(lo, min(hi, x))


def mass_values(c, add_scale=1.0):
    m = c["mass"]
    adj = sum(a[0] for a in m["adj"])
    out = {}
    for key in ("rough", "lo", "hi"):
        v = m[key] + adj
        out[key] = BASE_MASS + (v - BASE_MASS) * add_scale
    return out["rough"], out["lo"], out["hi"]


def hover_calc(M, h, fm_scale=1.0, k=None, fm=None, R=None):
    R = h["R"] if R is None else R
    k = h["k"] if k is None else k
    fm = (h["FM"] if fm is None else fm) * fm_scale
    T = M * G
    A = math.pi * (R ** 2 - RB ** 2)
    p_ideal = T ** 1.5 / math.sqrt(2 * RHO * A)
    p_shaft = k * p_ideal / fm
    p_bus = p_shaft / h["eta_tr"] / ETA_BUS + P_AVIONICS
    t = E_WH * 60.0 / p_bus
    return dict(T=T, A=A, p_ideal=p_ideal, p_shaft=p_shaft, p_bus=p_bus, t=t)


def rotor_state(c, M, hv):
    """Return omega (rad/s), Q per rotor (N m), q_lim."""
    r = c["rotor"]
    T = M * G
    if r["kind"] == "repo_scaled":
        omega = r["rpm_A_ref"] * math.sqrt(T / r["T_ref"]) * 2 * math.pi / 60
        Q = r["Q_ref"] * T / r["T_ref"]
        return omega, Q, r["q_lim"]
    n, sigma, R = r["n"], r["sigma"], c["hover"]["R"]
    Tr = T / n
    omr2 = Tr / (RHO * math.pi * R ** 2 * sigma * CT_SIGMA)
    omega = math.sqrt(omr2) / R
    Q = hv["p_shaft"] / n / omega
    return omega, Q, r["q_lim"]


def ctrl_moment(c, M):
    cc = c["ctrl"]
    mc = cc["m_ctrl"]
    if mc == "legs":
        return 4 * cc["leg_m"] * G * cc["stroke"] * math.cos(math.radians(45))
    if mc == "tilt":
        return M * G * cc["h"] * math.sin(math.radians(cc["tilt_deg"])) + cc["leg_swing"]
    return mc


# ------------------------------------------------------------ criterion scores
def score_rolling(c, M, rule_bulge=False, detail=None):
    r = c["roll"]
    MgR = M * G * RB
    if r["kind"] == "stops":
        T = 0.0
    elif r["kind"] == "pendulum":
        T = (M - r["shell"]) * G * r["e"] * USABLE
    elif r["kind"] == "shifter":
        T = r["m_e"] * G * USABLE
    elif r["kind"] == "bulge":
        d = r["d"]
        if rule_bulge:     # rubric formula T = M g R sin(beta)
            beta = math.acos(1 - d / RB)
            T = MgR * math.sin(beta)
        else:              # rigid eighth moves as one piece: T <= M g d  [calc, C6 physics check]
            T = M * G * d
    T = min(T, GRIP_CAP)
    arg = (T - CRR * MgR) / MgR if T > 0 else -1
    slope = math.degrees(math.asin(max(0.0, min(1.0, arg)))) if arg > 0 else 0.0
    v = 0.0 if r["kind"] == "stops" else r["v"]
    steer = 0.0 if r["kind"] == "stops" else r["steer"]
    s = 1 - min(c["s_f_seam"] / 0.3, 1)
    madd = c["m_add_roll"]
    sc = (5 * min(slope / 10, 1) + 2 * min(v / 1.0, 1) + steer + s
          + (1 - min(madd / 0.3, 1)))
    if detail is not None:
        detail.update(T_drive=T, slope_deg=slope, v_top=v, steer=steer, s=s, m_add=madd)
    return sc


def score_walking(c, M, servo_scale=1.0, detail=None):
    w = c["walk"]
    tm = min(st * servo_scale / (tau * M / w["M_ref"]) for st, tau in w["joints"])
    v = w["step"] / w["cycle"]
    if w["dof"] < 2 or w["ssm"] <= 0:
        sc = 0.0
    else:
        sc = (3 * min(tm / 2.0, 1) + 3 * min(w["ssm"] / 30, 1)
              + 2 * min(w["dof"] / 3, 1) + 2 * min(v / 0.10, 1))
    if detail is not None:
        detail.update(DOF=w["dof"], TM=tm, SSM_mm=w["ssm"], v=v)
    return sc


def score_hover(c, M, fm_scale=1.0, detail=None):
    h = c["hover"]
    hv = hover_calc(M, h, fm_scale)
    sc = 10 * min(hv["t"] / 8.0, 1)
    if detail is not None:
        detail.update(t_min=hv["t"], P_ideal=hv["p_ideal"], P_shaft=hv["p_shaft"], P_bus=hv["p_bus"])
    return sc, hv


def score_control(c, M, hv, detail=None):
    omega, Q, qlim = rotor_state(c, M, hv)
    tw = qlim / Q
    mc = ctrl_moment(c, M)
    cc = c["ctrl"]
    sc = clip(4 * min(mc / 0.44, 1) + 3 * min(max(tw - 1, 0) / 0.5, 1) + cc["yaw"] + cc["landing"])
    if detail is not None:
        detail.update(M_ctrl=mc, TW=tw, Q_hover=Q, rpm=omega * 60 / (2 * math.pi), yaw=cc["yaw"], landing=cc["landing"])
    return sc, omega


def score_transform(c, detail=None):
    t = c["trans"]
    raw = (10 - 0.3 * max(t["n_act"] - 10, 0) - 1.0 * t["n_pass"] - 1.5 * t["n_slide"]
           - 1.0 * t["n_index"] - 2.0 * t["n_cross"])
    if detail is not None:
        detail.update(t, raw=raw)
    return clip(raw)


def score_hinge(c, omega, detail=None):
    h = c["hinge"]
    if "strip" in h:
        F = sum(m * omega ** 2 * r for m, r in (h["strip"], h["tip"]))
    else:
        F = h["m"] * omega ** 2 * h["r"]
    sc = clip(10 * (1 - F / 3000) - 2 * (h["ded_path"] > 0) - 2 * (h["ded_elec"] > 0))
    if detail is not None:
        detail.update(F_cf=F, ded_path=h["ded_path"], ded_elec=h["ded_elec"])
    return sc


def score_mass(M):
    return clip(10 * (6.0 - M) / 1.2)


def score_build(c, detail=None):
    ded = sum(n for _, n in c["build"])
    if detail is not None:
        detail.update(deductions=c["build"], total_deducted=ded)
    return clip(10 - ded)


def evaluate(cid, c, fm_scale=1.0, add_scale=1.0, servo_scale=1.0, rule_bulge=False,
             full=False, R_override=None):
    Mc, Mlo, Mhi = mass_values(c, add_scale)
    d = {k: {} for k in WEIGHTS}
    cc = c
    if R_override:
        cc = dict(c)
        cc["hover"] = dict(c["hover"], R=R_override)
        if cc["rotor"]["kind"] == "sigma":
            cc["rotor"] = dict(c["rotor"])
    sc = {}
    sc["rolling"] = score_rolling(cc, Mc, rule_bulge, d["rolling"])
    sc["walking"] = score_walking(cc, Mc, servo_scale, d["walking"])
    sc["hover"], hv = score_hover(cc, Mc, fm_scale, d["hover"])
    sc["control"], omega = score_control(cc, Mc, hv, d["control"])
    sc["transform"] = score_transform(cc, d["transform"])
    sc["hinge"] = score_hinge(cc, omega, d["hinge"])
    sc["mass"] = score_mass(Mc)
    sc["build"] = score_build(cc, d["build"])
    d["mass"] = dict(M=Mc, lo=Mlo, hi=Mhi)
    total = sum(WEIGHTS[k] * sc[k] for k in WEIGHTS)
    out = dict(scores=sc, total=total, mass=Mc)
    if full:
        out["detail"] = d
        # hover range: worst = M_hi, FM-0.10 (C1: repo 0.35), k 1.28 (coax only)
        h = c["hover"]
        if h.get("coax"):
            lo = hover_calc(Mhi, h, fm_scale, k=1.28, fm=h["FM"] - 0.10)["t"]
            hi = hover_calc(Mlo, h, fm_scale, k=1.0, fm=h["FM"] + 0.03)["t"]
        elif "fm_lo" in h:   # C1 repo
            lo = hover_calc(Mhi, h, fm_scale, fm=h["fm_lo"])["t"]
            hi = hover_calc(Mlo, h, fm_scale, fm=h["fm_hi"])["t"]
        else:                # single rotor: k stays 1.0
            lo = hover_calc(Mhi, h, fm_scale, fm=h["FM"] - 0.10)["t"]
            hi = hover_calc(Mlo, h, fm_scale, fm=h["FM"] + 0.03)["t"]
        d["hover"]["t_range"] = [round(lo, 2), round(hi, 2)]
    return out


def rank(res):
    return sorted(res, key=lambda k: -res[k]["total"])


def run_all(weights=None, **kw):
    global WEIGHTS
    old = WEIGHTS
    if weights:
        WEIGHTS = weights
    try:
        return {cid: evaluate(cid, c, **kw) for cid, c in CONCEPTS.items()}
    finally:
        WEIGHTS = old


def reweight(key, factor):
    w = dict(WEIGHTS)
    new = w[key] * factor
    rest = 1 - WEIGHTS[key]
    for k in w:
        w[k] = w[k] * (1 - new) / rest if k != key else new
    return w


def main():
    central = {cid: evaluate(cid, c, full=True) for cid, c in CONCEPTS.items()}
    rk = rank(central)
    out = dict(
        weights=WEIGHTS,
        central={cid: dict(total=round(v["total"], 3), mass=round(v["mass"], 3),
                           scores={k: round(x, 2) for k, x in v["scores"].items()},
                           detail=v["detail"]) for cid, v in central.items()},
        ranking=rk,
    )
    # ---- sensitivity: one at a time
    sens = {}

    def rec(label, res):
        r = rank(res)
        sens[label] = dict(ranking=r, totals={k: round(res[k]["total"], 2) for k in r},
                           top3=r[:3], top3_same_as_central=set(r[:3]) == set(rk[:3]),
                           order_same_as_central=r == rk)

    rec("central", run_all())
    for wk in ("rolling", "walking"):
        for f in (0.7, 1.3):
            rec(f"weight {wk} x{f}", run_all(weights=reweight(wk, f)))
    for f in (0.7, 1.3):
        rec(f"figure of merit x{f}", run_all(fm_scale=f))
        rec(f"added mass x{f}", run_all(add_scale=f))
        rec(f"servo torque x{f}", run_all(servo_scale=f))
    rec("worst combo: FM x0.7, added mass x1.3, servo x0.7", run_all(fm_scale=0.7, add_scale=1.3, servo_scale=0.7))
    rec("best combo: FM x1.3, added mass x0.7, servo x1.3", run_all(fm_scale=1.3, add_scale=0.7, servo_scale=1.3))
    rec("C6 rolling by rubric bulge formula (not physics check)", run_all(rule_bulge=True))
    # C5 fallback: blades fit unfolded, R 0.32 (C5 file)
    saved = CONCEPTS["C5-band-single-rotor-monowheel"]["hover"]["R"]
    CONCEPTS["C5-band-single-rotor-monowheel"]["hover"]["R"] = 0.32
    rec("C5 fallback R 0.32 (blades do not fit)", run_all())
    CONCEPTS["C5-band-single-rotor-monowheel"]["hover"]["R"] = saved
    # C3 coax spacing 40 mm -> k 1.28
    saved = CONCEPTS["C3-hemisphere-two-wheeler"]["hover"]["k"]
    CONCEPTS["C3-hemisphere-two-wheeler"]["hover"]["k"] = 1.28
    rec("C3 k 1.28 (40 mm spacing)", run_all())
    CONCEPTS["C3-hemisphere-two-wheeler"]["hover"]["k"] = saved
    out["sensitivity"] = sens

    # ---- Monte Carlo: every uncertain figure +-30 % uniform
    random.seed(7)
    N = 3000
    cnt_top3 = {k: 0 for k in CONCEPTS}
    cnt_top1 = {k: 0 for k in CONCEPTS}
    cnt_rank = {k: [0] * 8 for k in CONCEPTS}
    for _ in range(N):
        res = {}
        for cid, c in CONCEPTS.items():
            res[cid] = evaluate(cid, c, fm_scale=random.uniform(0.7, 1.3),
                                add_scale=random.uniform(0.7, 1.3),
                                servo_scale=random.uniform(0.7, 1.3))
        r = rank(res)
        for i, cid in enumerate(r):
            cnt_rank[cid][i] += 1
        for cid in r[:3]:
            cnt_top3[cid] += 1
        cnt_top1[r[0]] += 1
    out["monte_carlo_independent_per_concept"] = dict(
        n=N, note="FM, added mass and servo torque drawn independently per concept, uniform +-30 %",
        p_top3={k: round(v / N, 3) for k, v in cnt_top3.items()},
        p_rank1={k: round(v / N, 3) for k, v in cnt_top1.items()})
    # common-mode draw (one factor for all concepts) is the one-at-a-time test above.

    out["top_three"] = rk[:3]
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, "scores.json"), "w") as f:
        json.dump(out, f, indent=1, default=str)

    # print summary
    crit = list(WEIGHTS)
    print("%-34s" % "concept", " ".join("%8s" % k[:8] for k in crit), " total  M(kg)")
    for cid in rk:
        v = central[cid]
        print("%-34s" % cid, " ".join("%8.2f" % v["scores"][k] for k in crit),
              "%6.2f" % v["total"], "%6.3f" % v["mass"])
    print()
    for label, s in sens.items():
        print("%-62s %s %s" % (label, s["top3"], "" if s["order_same_as_central"] else " <-- order changes"))
    print()
    print("MC p_top3 ", out["monte_carlo_independent_per_concept"]["p_top3"])
    print("MC p_rank1", out["monte_carlo_independent_per_concept"]["p_rank1"])
    for cid in rk:
        d = central[cid]["detail"]
        print(cid, "hover", {k: round(v, 3) if isinstance(v, float) else v for k, v in d["hover"].items()},
              "ctrl", {k: round(v, 3) for k, v in d["control"].items()})


if __name__ == "__main__":
    main()
