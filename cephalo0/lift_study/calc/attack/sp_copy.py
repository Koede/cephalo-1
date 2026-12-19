#!/usr/bin/env python3
"""Common-basis scoring of the eight Cephalo-0 PEEL-DOWN concepts (C1 non-peel baseline, C2..C8).

Run:  python3 -I scoring_peel.py        (standard library only; writes scores_peel.json next to this file)

NOTE ON FILE NAMES.  scoring.py / scores.json in this folder belong to an EARLIER study (different concept
set, imported by scoring_r2.py).  They are not edited.  This study writes scoring_peel.py / scores_peel.json.

Tags: [calc] derived here, [repo] from the project files, [looked-up] none used, [guessed] no source.
Nothing here is measured.  Inputs lifted from the eight rough.py scripts carry their agent's tag.

COMMON BASIS (what was changed against the separate rough estimates) is listed in NORMALISATION below.
"""
import json, math, os, random

G, RHO, RB = 9.81, 1.2, 0.15
ETA_BUS, P_AV, E_WH = 0.83, 30.0, 60.0          # [criteria] same for every concept
P_BUS_MAX = 2106.0                              # W, 8S 2.7 Ah at 30 C, 26 V loaded [guessed, from C4]
P_SH_MAX = (P_BUS_MAX - P_AV) * ETA_BUS         # shaft power the pack can feed [calc] = 1723 W
Q_REPO, W_REPO = 3.6, 215.0                     # repo motor spec: 3.6 N m peak, 215 rad/s, 365 g [repo stage1 flight.md]
P_REPO = Q_REPO * W_REPO                        # 774 W per motor [calc]
SERVO_RATED, SERVO_STALL = 0.98, 2.94           # STS3215 [criteria]
CRR, R_REQ = 0.01, 0.3
FM_UP = 0.60                                    # upside scenario for every concept
CYCLE = 3.2                                     # s, one-leg crawl 4 x (0.5 swing + 0.3 shift) [guessed, C4's, applied to all]
E_MAX = 0.10                                    # m, cap on pendulum offset of any element [guessed]

WEIGHTS = {"walk": 0.17, "hover": 0.15, "ctrl": 0.13, "roll": 0.14, "hinge": 0.10,
           "risk": 0.13, "mass": 0.09, "build": 0.09}
CRIT = {"walk": "Walking", "hover": "Hover min", "ctrl": "Thrust/ctrl", "roll": "Rolling",
        "hinge": "Hinge loads", "risk": "Transform risk", "mass": "Mass", "build": "Build effort"}

# ---------------------------------------------------------------------------- concept inputs
# mass: stated M, then my corrections (kg, tag, why).  m_add = rolling hardware + leg hardware, used for the +-30 % test.
C = {
"C1-current": dict(
    peel=False, name="Arms-as-legs-and-blades (non-peel baseline)",
    M_stated=6.10, M_corr=[], m_add=1.35,
    A=math.pi*0.33**2, k=1.28, fm_central=0.45, fm_stated=0.45, n_rot=2, rpm_ref=1895, M_ref=5.26,
    Qlim=3.6, Plim=P_REPO, pack_cap=True,
    dof=1, rf=0.22, d=0.10, h=0.21, relief="none", stride=0.0, split=1.0,
    roll_auth=0.129, yaw="coax", crossings=4, loops=3,
    me=0.1096, v=2.0, rt=2.2, m_roll=0.80,
    F=3013, F_M=6.10, srv_pen=0.0,
    act=21, unproven=8, rotfr=14, single=8,
    parts=60, em=5, bench=7, tight=5),
"C2-sepfold-coax": dict(
    peel=True, name="Dome blade-garage coax, legs-only eighths",
    M_stated=6.29, M_corr=[], m_add=2.02,
    A=math.pi*0.40**2, k=1.28, fm_central=0.50, fm_stated=0.65, n_rot=2, rpm_ref=1865, M_ref=6.29,
    Qlim=3.6, Plim=P_REPO, pack_cap=True,
    dof=3, rf=0.206, d=0.056, h=0.22, relief="spring", stride=0.100, split=1.0,
    roll_auth=0.259, yaw="coax", crossings=0, loops=3,
    me=0.44*0.06+0.5*E_MAX, v=1.9, rt=0.6, m_roll=1.01,
    F=490, F_M=6.29, srv_pen=0.0,
    act=22, unproven=6, rotfr=0, single=8,
    parts=34, em=4, bench=5, tight=5),
"C3-single-rotor-vane-eighths": dict(
    peel=True, name="Single rotor, eighths as swirl vanes (doubling)",
    M_stated=5.32, M_corr=[], m_add=1.68,
    A=math.pi*0.45**2, k=1.0, fm_central=0.50, fm_stated=0.60, n_rot=1, rpm_ref=1557, M_ref=5.32,
    Qlim=3.6, Plim=P_REPO, pack_cap=True,
    dof=3, rf=0.23, d=0.08, h=0.15, relief="gear", gear=2.5, stride=0.119, split=1.0,
    roll_auth=0.259, yaw="none", crossings=0, loops=3,
    me=0.0846, v=2.5, rt=1.0, m_roll=0.72,
    F=339, F_M=5.32, srv_pen=0.0,
    act=19, unproven=5, rotfr=0, single=7,
    parts=70, em=3, bench=5, tight=5),
"C4-quad-elbow-pods": dict(
    peel=True, name="Quad pods on leg elbows, eighths hang as gear (doubling)",
    M_stated=5.779, M_corr=[(-0.060, "[calc]", "12 servos at 55 g [repo servos.py via C2] not 60 g")], m_add=2.44,
    A=4*math.pi*0.1524**2, k=1.0, fm_central=0.50, fm_stated=0.60, n_rot=4, rpm_ref=6692, M_ref=5.779,
    Qlim=None, Plim=400.0, pack_cap=True,
    dof=3, rf=0.31, d=0.16, h=0.25, relief="spring", stride=0.12, split=1.0,
    roll_auth="diff", yaw="diff", crossings=0, loops=1,
    me=0.44*0.08+0.5*E_MAX+0.22*0.09, v=1.07, rt=0.0, m_roll=0.86,
    F=413, F_M=5.779, srv_pen=1.5,
    act=23, unproven=6, rotfr=0, single=8,
    parts=30, em=3, bench=5, tight=4),
"C5-umbrella-spars": dict(
    peel=True, name="Legs as rotor spars (doubling)",
    M_stated=6.144, M_corr=[(-0.084, "[calc]", "12 servos at 55 g not 62 g")], m_add=2.10,
    A=math.pi*0.50**2, k=1.28, fm_central=0.55, fm_stated=0.55, n_rot=2, rpm_ref=1150, M_ref=6.144,
    Qlim=Q_REPO*2.0*0.95, Plim=P_REPO*0.95, pack_cap=True,
    dof=3, rf=0.22, d=0.12, h=0.22, relief="none", stride=0.08, split=1.0,
    roll_auth=0.129, yaw="coax", crossings=0, loops=3,
    me=0.094, v=2.0, rt=1.1, m_roll=0.72,
    F=1072, F_M=6.144, srv_pen=1.5,
    act=22, unproven=7, rotfr=12, single=14,
    parts=42, em=3, bench=6, tight=5),
"C6-flower-gore-rotors": dict(
    peel=True, name="Eight gores open as two coax petal rotors (full doubling)",
    M_stated=5.944, M_corr=[], m_add=1.58,
    A=math.pi*0.29**2, k=1.28, fm_central=0.50, fm_stated=0.45, n_rot=2, rpm_ref=1334, M_ref=5.944,
    Qlim=3.6, Plim=P_REPO, pack_cap=True,
    dof=3, rf=0.27, d=0.12, h=0.25, relief="spring", stride=0.15, split=1.0,
    roll_auth=0.129, yaw="coax", crossings=0, loops=3,
    me=0.0846, v=2.0, rt=0.8, m_roll=0.60,
    F=578, F_M=5.944, srv_pen=0.5,
    act=25, unproven=5, rotfr=20, single=11,
    parts=28, em=2, bench=5, tight=4),
"C7-slow-wings-belt": dict(
    peel=True, name="Long slow coax wings, belt drive, swashplate, legs-only eighths",
    M_stated=5.146, M_corr=[(-0.234, "[calc]", "contingency 10 % -> common 5 %: 4.678 x 0.05 less")], m_add=1.26,
    A=math.pi*0.50**2, k=1.28, fm_central=0.55, fm_stated=0.70, n_rot=2, rpm_ref=979, M_ref=5.146,
    Qlim=Q_REPO*4.0*0.97, Plim=P_REPO*0.97, pack_cap=True,
    dof=3, rf=0.23, d=0.08, h=0.219, relief="none", stride=0.092, split=0.845,
    roll_auth=2.64, yaw="coax", crossings=0, loops=2,
    me=0.044, v=0.71, rt=1.1, m_roll=0.10,
    F=290, F_M=5.146, srv_pen=0.0,
    act=18, unproven=5, rotfr=0, single=12,
    parts=94, em=3, bench=5, tight=6),
"C8-rim-shroud-fan": dict(
    peel=True, name="Equator band opens as shroud, rim-driven fan, legs-only eighths",
    M_stated=5.96, M_corr=[], m_add=1.94,
    A=1.1*math.pi*0.22**2, k=1.0, fm_central=0.50, fm_stated=0.55, n_rot=1, rpm_ref=4775, M_ref=5.96,
    Qlim=2.8, Plim=None, pack_cap=True,
    dof=3, rf=0.24, d=0.09, h=0.24, relief="toggle", stride=0.103, split=1.0,
    roll_auth=0.684, yaw="fixed", yaw_val=0.084, crossings=1, loops=3,
    me=1.09*0.06, v=2.5, rt=0.49, m_roll=0.62,
    F=812, F_M=5.96, srv_pen=0.5,
    act=33, unproven=8, rotfr=0, single=14,
    parts=30, em=3, bench=6, tight=5),
}
MARGIN_FIX = {  # concepts whose stated mass carries no 5 % margin: multiplier on the (corrected) mass, [repo body2 convention]
    "C3-single-rotor-vane-eighths": 1.05, "C5-umbrella-spars": 1.05, "C6-flower-gore-rotors": 1.05,
    "C7-slow-wings-belt": 1.05, "C8-rim-shroud-fan": 1.05}
# C4: margin only on the added items (core 5.3 kg already carries the repo margin): +0.05 x (4.320 - 0.060)
M_EXTRA = {"C4-quad-elbow-pods": 0.05 * (4.320 - 0.060)}
# C7 contingency was removed in M_corr above; its 5 % is then applied by MARGIN_FIX on the 4.678 kg raw (5.146-0.468 = 4.678).
M_BASE_OVERRIDE = {"C7-slow-wings-belt": 4.678}

def mass_norm(cid, c, p=None):
    if cid in M_BASE_OVERRIDE:
        m = M_BASE_OVERRIDE[cid] * MARGIN_FIX[cid]
    else:
        m = c["M_stated"] + sum(x[0] for x in c["M_corr"])
        m = m * MARGIN_FIX.get(cid, 1.0) + M_EXTRA.get(cid, 0.0)
    if p: m += (p["mass"] - 1.0) * c["m_add"]
    return m

def clip(x, lo=0.0, hi=10.0): return max(lo, min(hi, x))
def lin(x, x0, x1, s0=0.0, s1=10.0):
    if x1 == x0: return s1
    return clip(s0 + (s1 - s0) * (x - x0) / (x1 - x0), min(s0, s1), max(s0, s1))

# ---------------------------------------------------------------------------- criterion models
def hover_block(cid, c, M, fm):
    T = M * G
    Pid = T ** 1.5 / math.sqrt(2 * RHO * c["A"])
    Psh = Pid * c["k"] / fm
    Pbus = Psh / ETA_BUS + P_AV
    om = c["rpm_ref"] * 2 * math.pi / 60 * math.sqrt(M / c["M_ref"])
    Qh = Psh / (c["n_rot"] * om)
    caps = {}
    if c["Qlim"]: caps["torque"] = c["Qlim"] / Qh
    if c["Plim"]: caps["power"] = (c["Plim"] / (Psh / c["n_rot"])) ** (2 / 3)
    if c["pack_cap"]: caps["pack30C"] = (P_SH_MAX / Psh) ** (2 / 3)
    tw = min(caps.values())
    return dict(T=T, Pid=Pid, Psh=Psh, Pbus=Pbus, minutes=E_WH * 60 / Pbus, min100=100 * 60 / Pbus,
                Qh=Qh, rpm=om * 60 / (2 * math.pi), caps=caps, tmax_w=tw, limit=min(caps, key=caps.get),
                tmax_52=tw * T / 52.0)

def hover_k_fm(cid, c, M):
    out = {}
    for tag, k, fm in (("k1.12", 1.12, None), ("k1.28", 1.28, None)):
        pass
    res = {}
    for fm in (0.45, 0.60):
        T = M * G; Pid = T ** 1.5 / math.sqrt(2 * RHO * c["A"])
        kk = c["k"]
        res["FM%.2f" % fm] = E_WH * 60 / (Pid * kk / fm / ETA_BUS + P_AV)
    if c["k"] > 1.0:
        T = M * G; Pid = T ** 1.5 / math.sqrt(2 * RHO * c["A"])
        res["k1.12_at_central"] = E_WH * 60 / (Pid * 1.12 / c["fm_central"] / ETA_BUS + P_AV)
    return res

def walk_block(c, M, srv):
    W = M * G
    if c["dof"] < 2:
        return dict(score=0.0, gate="fewer than 2 DOF", dof=c["dof"], tau=None, ratio=None, stall=None, cu=None, margin=40.0, speed=0.0)
    Fw = 0.5 * W * (1 - 0.04 / c["rf"])            # worst-leg load, CG shifted 40 mm toward support centre [calc]
    lev = c["d"] + 0.3 * c["h"]
    tau3 = Fw * lev
    tau4 = (W / 4) * lev
    rel = c["relief"]
    if rel in ("spring", "toggle"):
        s = min(1.0, tau3 / (2 * tau4)); tau = tau3 - s * tau4      # best spring split between stance and swing leg (C2 formula)
    elif rel == "gear":
        tau = tau3 / c["gear"]
    else:
        tau = tau3
    tau *= c["split"]
    rated, stall = SERVO_RATED * srv, SERVO_STALL * srv
    ratio, sratio = tau / rated, tau / stall
    cu = (tau / (1.09 * srv)) ** 2 * 4.44
    margin = 40.0
    speed = c["stride"] / CYCLE * 1000.0
    s_tau = lin(ratio, 3.0, 0.8)                       # 10 at <=0.8 x rated, 0 at >=3.0 x rated (= stall)
    s_dof = 10.0 if c["dof"] >= 3 else 6.0
    s_mar = lin(margin, 0, 40)
    s_spd = lin(speed, 0, 30)
    score = 0.15 * s_dof + 0.55 * s_tau + 0.20 * s_mar + 0.10 * s_spd
    return dict(score=score, gate=None, dof=c["dof"], F=Fw, tau_raw=tau3, tau=tau, ratio=ratio, stall=sratio, cu=cu,
                margin=margin, speed=speed, stride=c["stride"] * 1000, cycle=CYCLE)

def ctrl_block(cid, c, M, hv):
    W = M * G
    tw = hv["tmax_w"]
    if c["roll_auth"] == "diff":
        roll = 0.20 * W * 0.219
    else:
        roll = c["roll_auth"]
    Qh = hv["Qh"]
    if c["yaw"] == "coax":
        head = (c["Qlim"] / Qh - 1) / 0.21 if c["Qlim"] else 1.0
        head = min(1.0, max(0.0, head))
        head = min(head, max(0.0, (hv["tmax_w"] ** 1.5 - 1) / (1.21 ** 1.5 - 1)))   # power headroom for the +10 % rotor
        yaw = 0.4 * Qh * head
    elif c["yaw"] == "diff":
        yaw = 0.24 * (M / 5.779) ** 1.5
    elif c["yaw"] == "fixed":
        yaw = c["yaw_val"]
    else:
        yaw = 0.0
    ratios = {"roll_pitch": roll / R_REQ, "yaw": yaw / R_REQ}
    s1 = lin(tw, 1.0, 1.3)
    s2 = 10.0 * min(1.0, min(ratios.values()))
    s3 = clip(10 - 2.5 * c["crossings"])
    s4 = clip(10 - 2.0 * c["loops"])
    score = 0.35 * s1 + 0.35 * s2 + 0.15 * s3 + 0.15 * s4
    if tw < 1.0: score = min(score, 0.15 * s3 + 0.15 * s4)    # cannot hover at all at this FM
    return dict(score=score, tmax_w=tw, limit=hv["limit"], tmax_52=hv["tmax_52"], roll_pitch_Nm=roll, yaw_Nm=yaw,
                ratios=ratios, cg_tol_mm=roll / W * 1000, crossings=c["crossings"], loops=c["loops"], feasible=tw >= 1.0)

def roll_block(c, M):
    x = c["me"] / (M * RB)
    th = math.asin(min(1.0, x / math.sqrt(1 + CRR ** 2))) - math.atan(CRR)
    slope = math.degrees(th)
    T = c["me"] * G
    rt = c["rt"]
    if rt is None: st = 1.0
    elif rt <= 0.5: st = 10.0
    elif rt <= 0.8: st = 8.0
    elif rt <= 1.2: st = 6.0
    elif rt <= 2.5: st = 4.0
    else: st = 1.0
    s_slope = 10 * min(1.0, max(0.0, slope) / 8.0)
    s_speed = 10 * min(1.0, c["v"] / 2.0)
    s_mass = 10 * max(0.0, 1 - c["m_roll"] / 1.2)
    score = 0.35 * s_slope + 0.20 * s_speed + 0.20 * st + 0.25 * s_mass
    return dict(score=score, torque=T, slope=slope, v=c["v"], turn_r=c["rt"], m_roll=c["m_roll"])

def hinge_block(c, M):
    F = c["F"] * M / c["F_M"]          # F = m w^2 r, w^2 proportional to T proportional to M at fixed blades [calc]
    s = clip(10 * (1000 - F) / 700.0) if F > 300 else 10.0
    s = clip(s - c["srv_pen"])
    return dict(score=s, F=F, ratio=F / 1000.0, pin_MPa=F / 2 / 12.6, servo_penalty=c["srv_pen"])

def risk_block(c):
    idx = c["act"] + 3 * c["unproven"] + 3 * c["rotfr"] + 2 * c["single"]
    return dict(score=lin(idx, 125, 25), index=idx, act=c["act"], unproven=c["unproven"], rotfr=c["rotfr"], single=c["single"])

def mass_block(M):
    return dict(score=lin(M, 6.6, 4.8), M=M, delta=M - 5.3, hover_delta_min=-1.19 * (M - 5.3))

def build_block(c):
    idx = c["parts"] / 10 + 3 * c["em"] + 2 * c["bench"] + c["tight"]
    return dict(score=lin(idx, 45, 15), index=idx)

def evaluate(cid, p=None):
    p = p or dict(fm=1.0, mass=1.0, servo=1.0, fmmode="central")
    c = C[cid]
    M = mass_norm(cid, c, p)
    fm = (FM_UP if p.get("fmmode") == "up" else c["fm_central"]) * p["fm"]
    hv = hover_block(cid, c, M, fm)
    out = dict(M=M, fm=fm, hover=hv)
    hv["score"] = 0.0 if hv["tmax_w"] < 1.0 else lin(hv["minutes"], 0, 5)
    out["walk"] = walk_block(c, M, p["servo"])
    out["ctrl"] = ctrl_block(cid, c, M, hv)
    out["roll"] = roll_block(c, M)
    out["hinge"] = hinge_block(c, M)
    out["risk"] = risk_block(c)
    out["mass"] = mass_block(M)
    out["build"] = build_block(c)
    return out

def totals(res, w):
    return {cid: sum(w[k] * r[k]["score"] for k in w) for cid, r in res.items()}

def run(p=None, w=None):
    res = {cid: evaluate(cid, p) for cid in C}
    t = totals(res, w or WEIGHTS)
    return res, t

def rank(t): return sorted(t, key=lambda k: -t[k])

def scaled_weights(key, f):
    w = dict(WEIGHTS); w[key] *= f
    s = sum(w.values())
    return {k: v / s for k, v in w.items()}

def main():
    base_p = dict(fm=1.0, mass=1.0, servo=1.0)
    res, tot = run(base_p)
    rk = rank(tot)
    # --- sensitivity
    sens = {}
    def rec(name, p=None, w=None):
        r, t = run(p or base_p, w)
        blocked = [k for k in r if (not r[k]["ctrl"]["feasible"]) or r[k]["ctrl"]["ratios"]["yaw"] < 0.05]
        gated = [k for k in rank(t) if k not in blocked][:3]   # concepts that cannot hover or have zero yaw authority are excluded
        sens[name] = dict(rank=rank(t), top3=rank(t)[:3], gated_top3=gated, blocked=blocked, totals={k: round(v, 3) for k, v in t.items()})
    rec("base")
    top_key = max(WEIGHTS, key=WEIGHTS.get)
    for f in (0.7, 1.3): rec("weight_%s_x%.1f" % (top_key, f), w=scaled_weights(top_key, f))
    for f in (0.7, 1.3): rec("FM_x%.1f" % f, p=dict(fm=f, mass=1.0, servo=1.0))
    for f in (0.7, 1.3): rec("added_mass_x%.1f" % f, p=dict(fm=1.0, mass=f, servo=1.0))
    for f in (0.7, 1.3): rec("servo_torque_x%.1f" % f, p=dict(fm=1.0, mass=1.0, servo=f))
    rec("FM_upside_0.60_all", p=dict(fm=1.0, mass=1.0, servo=1.0, fmmode="up"))
    rec("all_adverse(FM0.7,mass1.3,servo0.7)", p=dict(fm=0.7, mass=1.3, servo=0.7))
    rec("all_favourable(FM1.3,mass0.7,servo1.3)", p=dict(fm=1.3, mass=0.7, servo=1.3))
    for k in WEIGHTS:
        for f in (0.7, 1.3): rec("w_%s_x%.1f" % (k, f), w=scaled_weights(k, f))
    base_top3 = set(rk[:3])
    changes = {n: v["top3"] for n, v in sens.items() if set(v["top3"]) != base_top3}
    gated_changes = {n: v["gated_top3"] for n, v in sens.items() if set(v["gated_top3"]) != base_top3}
    # --- Monte Carlo: FM, added mass, servo torque each U(0.7,1.3), every weight U(0.7,1.3) renormalised
    rng = random.Random(20260617)
    N = 2000
    cnt3 = {k: 0 for k in C}; cnt1 = {k: 0 for k in C}; rank_sum = {k: 0 for k in C}
    for _ in range(N):
        p = dict(fm=rng.uniform(0.7, 1.3), mass=rng.uniform(0.7, 1.3), servo=rng.uniform(0.7, 1.3))
        w = {k: v * rng.uniform(0.7, 1.3) for k, v in WEIGHTS.items()}; s = sum(w.values()); w = {k: v / s for k, v in w.items()}
        _, t = run(p, w); r = rank(t)
        cnt1[r[0]] += 1
        for i, k in enumerate(r):
            rank_sum[k] += i + 1
            if i < 3: cnt3[k] += 1
    mc = {k: dict(top3_freq=cnt3[k] / N, top1_freq=cnt1[k] / N, mean_rank=rank_sum[k] / N) for k in C}
    # --- extra figures
    extra = {}
    for cid, c in C.items():
        M = res[cid]["M"]
        extra[cid] = dict(
            hover_other=hover_k_fm(cid, c, M),
            hover_at_stated_FM_min=E_WH * 60 / ((M * G) ** 1.5 / math.sqrt(2 * RHO * c["A"]) * c["k"] / c["fm_stated"] / ETA_BUS + P_AV),
            M_stated=c["M_stated"], M_norm=M, fm_central=c["fm_central"], fm_stated=c["fm_stated"], peel=c["peel"], name=c["name"])
    out = dict(
        note="scoring_peel.py output; earlier scoring.py/scores.json belong to a different study and are untouched",
        weights=WEIGHTS, normalisation=NORMALISATION, results=res, totals={k: round(v, 3) for k, v in tot.items()},
        ranking=rk, top_three=rk[:3], sensitivity=sens, top3_changes=changes, gated_top3_changes=gated_changes, monte_carlo=mc, extra=extra)
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, "attack_scores_copy.json"), "w") as f: json.dump(out, f, indent=1, default=str)
    # --- console report
    print("%-30s %6s %7s " % ("id", "M", "fm") + " ".join("%7s" % CRIT[k][:7] for k in WEIGHTS) + "   TOTAL")
    for cid in rk:
        r = res[cid]
        print("%-30s %6.2f %7.2f " % (cid, r["M"], r["fm"]) + " ".join("%7.1f" % r[k]["score"] for k in WEIGHTS) + "   %.3f" % tot[cid])
    print()
    for cid in C:
        r = res[cid]; h = r["hover"]; w = r["walk"]; cc = r["ctrl"]; ro = r["roll"]; hg = r["hinge"]
        print(cid, "M %.3f" % r["M"], "| hover %.2f min (100Wh %.2f) Psh %.0f W Qh %.2f Nm rpm %.0f Tmax/W %.2f [%s] caps %s" % (
            h["minutes"], h["min100"], h["Psh"], h["Qh"], h["rpm"], h["tmax_w"], h["limit"], {k: round(v, 2) for k, v in h["caps"].items()}))
        if w["tau"] is not None:
            print("   walk F %.1f tau_raw %.2f tau %.2f (%.2fx rated, %.2fx stall, Cu %.1f W) speed %.0f mm/s" % (w["F"], w["tau_raw"], w["tau"], w["ratio"], w["stall"], w["cu"], w["speed"]))
        print("   ctrl roll %.3f yaw %.3f Nm ratios %s cgtol %.1f mm" % (cc["roll_pitch_Nm"], cc["yaw_Nm"], {k: round(v, 2) for k, v in cc["ratios"].items()}, cc["cg_tol_mm"]),
              "| roll slope %.1f deg T %.2f" % (ro["slope"], ro["torque"]), "| hinge F %.0f N" % hg["F"],
              "| risk %d | build %.1f" % (r["risk"]["index"], r["build"]["index"]))
        print("   hover other:", {k: round(v, 2) for k, v in extra[cid]["hover_other"].items()}, "stated-FM min %.2f" % extra[cid]["hover_at_stated_FM_min"])
    print("\nTop3:", rk[:3])
    for n, v in sens.items(): print("%-42s" % n, v["rank"][:4])
    print("top-3 set changes:", changes)
    print("gated top-3 set changes:", gated_changes)
    print("blocked at base:", sens["base"]["blocked"])
    print("MC:", {k: (round(v["top3_freq"], 2), round(v["top1_freq"], 2), round(v["mean_rank"], 2)) for k, v in mc.items()})

NORMALISATION = [
 "Battery 60 Wh, bus eff 0.83 + 30 W, rho 1.2, g 9.81, k 1.28 coax / 1.0 else: already the same in all eight (checked).",
 "Rotor area: gross disc pi R^2 for every rotor (C1 FM 0.45 was calibrated on a gross disc); C2 had used an annulus, put back to gross. C8 keeps its 1.1 shroud factor, r 0.22.",
 "FM: stated values ranged 0.45 to 0.70 with no whirl test; only 0.45 is anchored [repo]. Common rule [guessed]: 0.45 flat printed arms, +0.05 twisted foil or catalogue prop, +0.05 more if tip speed < 65 m/s. Stated FM and FM 0.60 kept as upside scenarios.",
 "Motor class: repo spec 3.6 N m peak, 215 rad/s, 365 g, so 774 W per motor [repo]. C2 had used 2053 rpm as a hard speed cap and C1/C3/C5/C6/C7 had not; the 2053 rpm is a design requirement, not a hardware limit, so all use torque AND power limit. Belt concepts get torque x ratio but the same 774 W (C5 2:1 [guessed], C7 4:1 [guessed]). C4 small motors 400 W each [guessed, 600 W was generous]. C8 custom rim motor keeps its 2.8 N m.",
 "Pack cap added to all: 8S 2.7 Ah at 30 C, 26 V loaded = 2106 W bus [guessed, from C4].",
 "Servo class: STS3215 0.98 / 2.94 N m rated/stall at 55 g for all; C4 (60 g) and C5 (62 g) corrected to 55 g. C1 keeps its STS3250 crank servos as stated.",
 "Mass margin: repo x1.05; C3, C5, C6, C7, C8 had none or 10 %; C4 margin on added items only. C7 contingency 10 % -> 5 %.",
 "Spring relief: C2 used the optimum split (servo = tau3/2), C4 assumed 80 %, C6 60 %. All spring or toggle concepts now use the same C2 optimum. C8 toggle is treated as spring-equivalent (loaded transitions still pass mid-stroke) [guessed rule].",
 "Walking cycle 3.2 s and 40 mm shift for every concept; foot radius, thigh offset and hip height are each concept's own geometry.",
 "Pendulum offset capped at e <= 0.10 m for every element (C2, C4 slugs were 0.11).",
 "Single-point flight failures recounted by one rule: each motor+ESC chain, each blade hinge/pawl, each load-holding lock or latch, belt, swash servo, slip ring, stage, shell-core lock. C6 gets +1 unproven (fresh sprung leg missing from its list). C1, C3, C6 get +1 custom electromechanical part (repo direct-drive hub motor is not a catalogue part); C8 +1 (custom ESC).",
]

if __name__ == "__main__":
    main()
