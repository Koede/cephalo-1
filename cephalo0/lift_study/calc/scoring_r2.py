#!/usr/bin/env python3
"""ROUND 2 scoring of the eight Cephalo-0 concepts after the attacks on C2, C4, C5.

Run:  python3 -I scoring_r2.py      (needs only the standard library; writes scores_r2.json)

Does NOT edit scoring.py. It imports it, deep-copies its concept table, applies the
accepted attack findings and the common-basis changes listed in CHANGES below, and
re-runs the same rubric. Tags: [calc], [repo], [looked-up], [guessed]. Nothing is measured.

Common-basis changes applied to ALL concepts (so no concept is flattered):
  H1  Hover uses an EFFECTIVE merit eff = P_ideal(single disc, annulus) / P_shaft.
      Central eff = 0.46 for every open-rotor concept (the repo-calibrated 0.45 [repo]
      is the only anchored value; C2 attack finding 3). C4 uses 0.42 (its own attack).
      The round-1 guessed values (FM/k) are kept as an "upside" scenario.
  W1  Walking SSM capped at 20 mm for every concept: the gait search found no feasible
      gait above about 21 mm [C2 attack finding 8, calc]. Cycle 3.0 s for five-bar
      concepts (swing 0.40 s + body shift 0.35 s, four legs [C2 refine]).
  M1  +0.15 kg [guessed] for every concept with fresh legs that lands on them:
      0.06 compliant foot (shock path) + 0.09 yaw thrust/moment bearing
      (C2 attack findings 1 and 2; the same Cephalo-3 lesson applies to all fresh legs).
      C3 cannot land on its legs: +0.09 only. C5 already has two ab/ad bearings: +0.06 + 0.08 STS3250 upgrade.
"""
import copy, importlib.util, json, math, os, random

here = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("scoring", os.path.join(here, "scoring.py"))
S = importlib.util.module_from_spec(spec)
spec.loader.exec_module(S)

G, RHO, RB = S.G, S.RHO, S.RB

# ------------------------------------------------------------------ hover model
def hover_calc(M, h, fm_scale=1.0, k=None, fm=None, R=None):
    R = h["R"] if R is None else R
    k = h["k"] if k is None else k
    eff = (h["FM"] if fm is None else fm) * fm_scale          # here FM holds the effective merit
    tf = h.get("tf", 1.0)                                     # extra thrust for download [calc]
    T = M * G * tf
    A = math.pi * (R ** 2 - RB ** 2)
    p_ideal = T ** 1.5 / math.sqrt(2 * RHO * A)
    p_shaft = k * p_ideal / eff
    p_bus = p_shaft / h["eta_tr"] / S.ETA_BUS + S.P_AVIONICS
    t = S.E_WH * 60.0 / p_bus
    return dict(T=T, A=A, p_ideal=p_ideal, p_shaft=p_shaft, p_bus=p_bus, t=t)

S.hover_calc = hover_calc

def score_hinge(c, omega, detail=None):
    h = c["hinge"]
    if "F" in h:
        F = h["F"]
    elif "strip" in h:
        F = sum(m * omega ** 2 * r for m, r in (h["strip"], h["tip"]))
    else:
        F = h["m"] * omega ** 2 * h["r"]
    sc = S.clip(10 * (1 - F / 3000) - 2 * (h["ded_path"] > 0) - 2 * (h["ded_elec"] > 0))
    if detail is not None:
        detail.update(F_cf=F, ded_path=h["ded_path"], ded_elec=h["ded_elec"])
    return sc
S.score_hinge = score_hinge

_orig_ctrl = S.score_control
def score_control(c, M, hv, detail=None):
    cc = c["ctrl"]
    if "tw" in cc:
        omega, Q, qlim = S.rotor_state(c, M, hv)
        tw = cc["tw"]
        mc = S.ctrl_moment(c, M)
        sc = S.clip(4 * min(mc / 0.44, 1) + 3 * min(max(tw - 1, 0) / 0.5, 1) + cc["yaw"] + cc["landing"])
        if detail is not None:
            detail.update(M_ctrl=mc, TW=tw, Q_hover=Q, rpm=omega * 60 / (2 * math.pi), yaw=cc["yaw"], landing=cc["landing"])
        return sc, omega
    return _orig_ctrl(c, M, hv, detail)
S.score_control = score_control

# ------------------------------------------------------------------ concept table
C = copy.deepcopy(S.CONCEPTS)
EFF0 = 0.46                      # repo-calibrated effective merit [repo 0.45; C2 attack 0.46]
UPSIDE = {}                      # round-1 effective merit = FM/k, for the upside scenario

def hov(cid, R, eff, eta=1.0, tf=1.0, k=1.0):
    c = C[cid]
    UPSIDE[cid] = S.CONCEPTS[cid]["hover"]["FM"] / S.CONCEPTS[cid]["hover"]["k"]
    c["hover"] = dict(R=R, FM=eff, k=k, eta_tr=eta, tf=tf, coax=c["hover"].get("coax", False))

def mass(cid, central, lo, hi):
    C[cid]["mass"] = dict(rough=central, lo=lo, hi=hi, adj=[])

# ---- C1 (baseline, not attacked this round): same numbers, SSM 20, cycle 3.0
C["C1-current"]["hover"] = dict(R=0.33, FM=0.45, k=1.0, eta_tr=1.0, fm_lo=0.35, fm_hi=0.50, coax=False)
UPSIDE["C1-current"] = 0.45
C["C1-current"]["walk"].update(ssm=20.0, cycle=3.0)

# ---- C2: refined (6.44 kg) + accepted attack items
mass("C2-umbrella-pendulum-core", 6.44 + 0.06 + 0.09 + 0.02, 5.81 + 0.17, 7.24 + 0.17)
hov("C2-umbrella-pendulum-core", 0.40, EFF0, tf=1.034)        # ball download 3.4 % [calc, C2 refine]
c = C["C2-umbrella-pendulum-core"]
c["walk"] = dict(dof=3, joints=[(4.9, 1.86), (4.9, 0.91)], M_ref=6.44, ssm=20.0, step=0.11, cycle=3.0)
c["roll"] = dict(kind="pendulum", shell=1.0, e=0.015, v=0.82, steer=0.7)   # e 24 -> 15 mm (attack 5)
c["s_f_seam"] = 0.24          # lid 110 -> 150 mm (attack 9); extrapolated from 0.144 (90 mm) and 0.177 (110 mm) [calc]
c["m_add_roll"] = 0.77
c["ctrl"] = dict(m_ctrl=1.13, landing=2, yaw=1)   # head tilt h 0.25 m, 4 deg [calc, C2 refine]
c["trans"] = dict(n_act=20, n_pass=3, n_slide=1, n_index=1, n_cross=0)  # 19 + shell lock pin
c["hinge"] = dict(F=479.0, ded_path=0, ded_elec=0)
c["build"] = [("CFRP spar", 1), ("machined hub lugs / pitch stops", 1),
              ("passive two-segment blades spin rig", 2), ("leg-as-mass + head-tilt firmware", 1),
              ("sprung foot + leg weight-support spring (custom, undesigned)", 1)]

# ---- C3: unattacked; scoring.py numbers + M1 + common basis
S3 = S.CONCEPTS["C3-hemisphere-two-wheeler"]["mass"]
C["C3-hemisphere-two-wheeler"]["mass"] = dict(rough=5.857 + 0.09, lo=5.30 + 0.09, hi=6.35 + 0.09, adj=[])
hov("C3-hemisphere-two-wheeler", 0.37, EFF0)
C["C3-hemisphere-two-wheeler"]["walk"].update(ssm=20.0, cycle=3.0)

# ---- C4: refined (7.21 kg) + attack items
mass("C4-tape-rotor-omni-cart", 7.21 + 0.15, 6.50 + 0.15, 7.60 + 0.15)
hov("C4-tape-rotor-omni-cart", 0.70, 0.42)     # attack: FM 0.47 above best measured 0.42 [calc interpolation]
c = C["C4-tape-rotor-omni-cart"]
c["rotor"] = dict(kind="sigma", n=2, sigma=2 * 0.040 / (math.pi * 0.70), q_lim=S.Q_DIRECT)
c["walk"] = dict(dof=3, joints=[(4.9, 2.41), (4.9, 1.10)], M_ref=7.21, ssm=20.0, step=0.06, cycle=1.6)
c["roll"] = dict(kind="pendulum", shell=0.84, e=0.0322, v=0.76, steer=1.0)
c["s_f_seam"] = 0.145
c["m_add_roll"] = 0.46
c["ctrl"] = dict(m_ctrl=0.42, landing=2, yaw=1, tw=1.09)    # legs 0.20 + battery stage 0.22; TW 1.04-1.14 (attack 2)
c["trans"] = dict(n_act=22, n_pass=3, n_slide=1, n_index=1, n_cross=0)
c["hinge"] = dict(F=291.0, ded_path=0, ded_elec=0)
c["build"] = [("spring-steel strips", 1), ("machined steel lugs / hub seats / pawls", 1),
              ("flexible rolled blades spin rig", 2), ("leg-as-mass firmware", 1),
              ("custom planetary stage in each motor bell + tuned tip body", 1)]

# ---- C5: refined (6.06 kg) + attack items
mass("C5-band-single-rotor-monowheel", 6.06 + 0.08 + 0.06, 5.49 + 0.14, 6.85 + 0.14)
hov("C5-band-single-rotor-monowheel", 0.42, EFF0, eta=0.96, tf=66.0 / 59.5)   # stow limit R_max 0.437 (attack 6); vane download 10.9 % [calc, C5 refine]
c = C["C5-band-single-rotor-monowheel"]
c["rotor"] = dict(kind="sigma", n=1, sigma=3 * 0.05 / (math.pi * 0.42), q_lim=S.Q_GEARED)
c["walk"] = dict(dof=3, joints=[(4.9, 2.49), (4.9, 2.82)], M_ref=6.06, ssm=20.0, step=0.11, cycle=3.0)
c["roll"] = dict(kind="stops")           # axial CG 32 mm below centre: cannot lie on the band (attack 1, calc)
c["ctrl"] = dict(m_ctrl=0.20 + 0.13, landing=0, yaw=1, tw=1.0)   # vanes 0.20 (attack 3) + pack 0.13; TW ~1.0 on pack limit (attack 4); take-off slip (attack 7)
c["trans"] = dict(n_act=17, n_pass=3, n_slide=1, n_index=0, n_cross=0)
c["hinge"] = dict(F=800.0, ded_path=0, ded_elec=0)

# ---- C6, C7, C8: unattacked; scoring.py normalised masses + M1 + common basis
def shift(cid, add):
    m = S.mass_values(S.CONCEPTS[cid])
    C[cid]["mass"] = dict(rough=m[0] + add, lo=m[1] + add, hi=m[2] + add, adj=[])
shift("C6-eighths-bulge-roller", 0.15); hov("C6-eighths-bulge-roller", 0.40, EFF0)
C["C6-eighths-bulge-roller"]["walk"].update(ssm=20.0, cycle=3.0)
shift("C7-pole-to-pole-clean-ball", 0.15); hov("C7-pole-to-pole-clean-ball", 0.50, EFF0)
C["C7-pole-to-pole-clean-ball"]["walk"].update(ssm=20.0)
shift("C8-popup-hoop-duct", 0.15); hov("C8-popup-hoop-duct", 0.38, EFF0, eta=0.95)
C["C8-popup-hoop-duct"]["walk"].update(ssm=20.0, cycle=3.0)

# C1 mass: no adj change
S.CONCEPTS = C        # evaluate() reads the module-level table through its argument, but keep in step

WEIGHTS = S.WEIGHTS

def evalr2(c, **kw):
    return S.evaluate("x", c, **kw)

def run_all(weights=None, upside=False, **kw):
    old = S.WEIGHTS
    if weights:
        S.WEIGHTS = weights
    try:
        res = {}
        for cid, c in C.items():
            cc = c
            if upside:
                cc = copy.deepcopy(c)
                cc["hover"]["FM"] = UPSIDE[cid]
            res[cid] = S.evaluate(cid, cc, **kw)
        return res
    finally:
        S.WEIGHTS = old

def hover_range(cid, c):
    h = c["hover"]
    Mc, Mlo, Mhi = S.mass_values(c)
    lo = hover_calc(Mhi, h, fm=max(h["FM"] - 0.08, 0.30))["t"]
    hi = hover_calc(Mlo, h, fm=UPSIDE[cid])["t"]
    up = hover_calc(Mc, h, fm=UPSIDE[cid])["t"]
    return round(lo, 2), round(hi, 2), round(up, 2)

def main():
    central = {cid: S.evaluate(cid, c, full=True) for cid, c in C.items()}
    rk = S.rank(central)
    r1 = json.load(open(os.path.join(here, "scores.json")))["central"]
    out = dict(weights=WEIGHTS, ranking=rk, concepts={})
    crit = list(WEIGHTS)
    print("%-32s" % "concept", " ".join("%8s" % k[:8] for k in crit), " total  r1tot   M(kg)  hover(min) [range]  upside")
    for cid in rk:
        v = central[cid]
        hr = hover_range(cid, C[cid])
        d = v["detail"]
        out["concepts"][cid] = dict(total=round(v["total"], 3), round1_total=r1[cid]["total"], mass=round(v["mass"], 3),
                                    scores={k: round(x, 2) for k, x in v["scores"].items()},
                                    hover_range=hr[:2], hover_upside=hr[2],
                                    detail={k: {a: (round(b, 3) if isinstance(b, float) else b) for a, b in dd.items() if not isinstance(b, list)} for k, dd in d.items()})
        print("%-32s" % cid, " ".join("%8.2f" % v["scores"][k] for k in crit),
              "%6.2f %6.2f %7.3f  %5.2f [%.2f-%.2f]  %5.2f" % (v["total"], r1[cid]["total"], v["mass"], d["hover"]["t_min"], hr[0], hr[1], hr[2]))
    print()
    for cid in rk:
        d = central[cid]["detail"]
        print(cid)
        for k in ("rolling", "walking", "hover", "control", "transform", "hinge"):
            print("   ", k, {a: (round(b, 3) if isinstance(b, float) else b) for a, b in d[k].items() if not isinstance(b, list)})

    sens = {}
    def rec(label, res):
        r = S.rank(res)
        sens[label] = dict(ranking=r, totals={k: round(res[k]["total"], 2) for k in r}, top3=r[:3])
        print("%-60s %s" % (label, [(k.split("-")[0], round(res[k]["total"], 2)) for k in r[:4]]))
    print()
    rec("central", run_all())
    rec("upside: round-1 guessed FM/k", run_all(upside=True))
    for wk in ("rolling", "walking", "hover"):
        for f in (0.7, 1.3):
            rec("weight %s x%s" % (wk, f), run_all(weights=S.reweight(wk, f)))
    for f in (0.7, 1.3):
        rec("figure of merit x%s" % f, run_all(fm_scale=f))
        rec("added mass x%s" % f, run_all(add_scale=f))
        rec("servo torque x%s" % f, run_all(servo_scale=f))
    rec("worst combo", run_all(fm_scale=0.7, add_scale=1.3, servo_scale=0.7))
    rec("best combo", run_all(fm_scale=1.3, add_scale=0.7, servo_scale=1.3))
    rec("C6 rolling by rubric bulge formula", run_all(rule_bulge=True))
    # C2 with e = 24 mm (refine value, attack 5 rejected)
    sv = C["C2-umbrella-pendulum-core"]["roll"]["e"]; C["C2-umbrella-pendulum-core"]["roll"]["e"] = 0.024
    rec("C2 rolling e 24 mm (attack 5 not accepted)", run_all())
    C["C2-umbrella-pendulum-core"]["roll"]["e"] = sv
    # C5 rolling rescued by 1.7 kg ballast in the dome: mass +1.7, rolling as round 1 (0.12 N m pack pendulum -> slope ~0.3 deg)
    cs = copy.deepcopy(C["C5-band-single-rotor-monowheel"])
    cs["mass"] = dict(rough=cs["mass"]["rough"] + 1.7, lo=cs["mass"]["lo"] + 1.7, hi=cs["mass"]["hi"] + 1.7, adj=[])
    cs["roll"] = dict(kind="shifter", m_e=0.44 * 0.040, v=2.04, steer=0.7)
    r = S.evaluate("C5", cs); print("C5 with 1.7 kg ballast and pack-pendulum rolling: total %.2f" % r["total"])
    out["C5_ballast_case_total"] = round(r["total"], 2)

    random.seed(11)
    N = 3000
    top1 = {k: 0 for k in C}; top2 = {k: 0 for k in C}
    for _ in range(N):
        res = {cid: S.evaluate(cid, c, fm_scale=random.uniform(0.7, 1.3), add_scale=random.uniform(0.7, 1.3),
                               servo_scale=random.uniform(0.7, 1.3)) for cid, c in C.items()}
        r = S.rank(res)
        top1[r[0]] += 1
        for x in r[:2]: top2[x] += 1
    print("MC p_rank1", {k.split("-")[0]: round(v / N, 3) for k, v in top1.items()})
    print("MC p_top2 ", {k.split("-")[0]: round(v / N, 3) for k, v in top2.items()})
    out["sensitivity"] = sens
    out["mc"] = dict(n=N, p_rank1={k: round(v / N, 3) for k, v in top1.items()}, p_top2={k: round(v / N, 3) for k, v in top2.items()})
    with open(os.path.join(here, "scores_r2.json"), "w") as f:
        json.dump(out, f, indent=1, default=str)

if __name__ == "__main__":
    main()
