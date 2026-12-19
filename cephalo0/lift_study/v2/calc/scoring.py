"""Cephalo-0 lift study v2: common-basis scoring of variants V1-V8.

Reads nothing at run time from the variant scripts (they are not re-run, so their outputs stay as written).
The per-variant inputs below are copied from each V*/rough_out.* file [calc in that file] and are tagged.
This script:
  1. fixes the common assumptions (air, battery, drive, motor limit, servo ratings, prices),
  2. recomputes C1 for every variant with ONE hover function (the v2 arm_form_sweep method),
  3. scores C2-C8 from the reported measured terms with the criteria rules (not the variant's own score),
  4. applies the weights, ranks, and runs the sensitivity cases.
Output: scores.json and a printout (scores_out.txt via tee).
"""
import json, math, copy, os

HERE = os.path.dirname(os.path.abspath(__file__))

# ---------------------------------------------------------------- common basis [criteria] unless tagged
RHO, G, E_WH, ETA, P_FIX = 1.2, 9.81, 60.0, 0.83, 30.0
CL = 0.538            # blade Cl calibrated on rev6 rotor A [repo v2 arm_form_sweep]
K_COAX = 1.28         # coax induced-power factor [criteria]
Q_LIM_RO80 = 3.6      # N m per rotor, RO80 + ESC [repo rev6]
RS = 0.150            # sphere radius [repo]
CONT = {"STS3215": 2.94 / 3, "STS3250": 4.9 / 3, "STS3032": 0.441 / 3, "SCS0009": 0.226 / 3}  # stall/3 [criteria]
PRICE = {  # one price per part across all variants (USD)
    "RO80": (137.99, "[repo-web buy-sheet: openelab https://openelab.io/a/s/products/cubemars-ro80-kv105-hall]"),
    "FOC": (110.0, "[guessed] shelf FOC driver (VESC / moteus class)"),
    "STS3250": (99.0, "[repo joint-study catalog: openelab EUR 93.45; v2 legs_sweep USD 99]"),
    "SCS0009": (16.0, "[repo joint-study catalog: EUR 14.65 openelab, approx_price_usd 16]"),
    "STS3215": (22.0, "[repo-web buy-sheet Seeed]"),
    "STS3032": (41.66, "[repo-web RobotShop, v2 arm_form search summary]"),
}
W = {"C1": 0.18, "C2": 0.18, "C3": 0.11, "C4": 0.15, "C5": 0.12, "C6": 0.12, "C7": 0.09, "C8": 0.05}

def clamp(x, lo=0.0, hi=1.0):
    return max(lo, min(hi, x))

def fm_rule(tc):  # [guessed rule, v2]
    return 0.45 if tc <= 0.24 else (0.40 if tc <= 0.30 else 0.33)

# ---------------------------------------------------------------- per-variant inputs
# rotor: R tip, r0 blade root, c mean chord, nb blades [calc in each V*/rough.py]
# hold: rotor-side (and swash) hold power in flight, W total; all use 0.96 W per idle STS3215/3250,
#       0.30 W per idle STS3032, 3.6 W per loaded feather servo [guessed, v2 convention; V1 15.4 W repo winch]
V = {
 "V1": dict(name="rev6.1 baseline (cord-curled plate arms, cap + band coax, canted hinge, battery slide)",
    M=5.30, tc=0.18, FM=0.45, hold=15.4, eta_x=1.0, qlim=Q_LIM_RO80,
    rot={"A": (0.3635, 0.14, 0.080, 2), "B": (0.3314, 0.14, 0.080, 2)},
    c2=dict(margin=-1.5, worst=2.01, dof="1"),
    c3=dict(auth=0.129, coll=False, err_worst=3.0, cup_free=False),
    c4=dict(bom=1481.0, price_fix={"RO80": (2, 115.0), "STS3250": (4, 74.0), "SCS0009": (7, 9.0)},
            non_shelf=3, tight=1, oversize=3, act=19),
    c5=dict(not_individual=True, env_fail=False, g_out=584,
            joints=[("swing crank STS3250", 0.78, True), ("knuckle winch STS3215", 0.30, True)]),
    c6=dict(over_rpm=2, sf_land=1.73, fuse=False, lug=26.3, pull=1639, land_gears=True),
    c7=8, c8=dict(step=0.13, detent=True, tau=0.129)),
 "V2": dict(name="Feather-yoke quad (tapered hybrid arms, root roll = feather = leg ab/ad, pogo, Hirth)",
    M=6.134, tc=0.256, FM=0.40, hold=31.7, eta_x=1.0, qlim=Q_LIM_RO80,
    rot={"A": (0.3544, 0.1364, 0.06846, 2), "B": (0.3300, 0.1520, 0.06924, 2)},
    c2=dict(margin=22.9, worst=1.18, dof="3lat"),
    c3=dict(auth=0.305, coll=True, err_worst=0.5, cup_free=False),
    c4=dict(bom=1735.35, price_fix={}, non_shelf=0, tight=0, oversize=0, act=27),
    c5=dict(not_individual=False, env_fail=True, g_out=1714,
            joints=[("hip pitch", 0.28, True), ("roll/feather", 0.19, True), ("knee", 0.39, True), ("K2-K4 STS3032", 0.11, False)]),
    c6=dict(over_rpm=0, sf_land=3.9, fuse=True, lug=34.6, pull=3112, land_gears=True),
    c7=10, c8=dict(step=0.77, detent=True, tau=0.305)),
 "V3": dict(name="Twin-band symmetric quad (fixed caps, yaw turret legs, pushrod knee, bushed canted pitch)",
    M=5.869, tc=0.238, FM=0.45, hold=15.1, eta_x=1.0, qlim=Q_LIM_RO80,
    rot={"A": (0.3599, 0.1599, 0.065, 2), "B": (0.3599, 0.1599, 0.065, 2)},
    c2=dict(margin=22.9, worst=0.92, dof="3lat", as_specified_zero=True),
    c3=dict(auth=0.259, coll=False, err_worst=0.72, cup_free=True),
    c4=dict(bom=1910.0, price_fix={"RO80": (2, 115.0), "FOC": (2, 100.0), "SCS0009": (10, 9.0)},
            non_shelf=0, tight=0, oversize=0, oversize_reported=2, act=38),
    c5=dict(not_individual=False, env_fail=True, g_out=1479,
            joints=[("yaw", 0.10, True), ("hip", 0.27, True), ("knee", 0.31, True), ("K2-K3", 0.10, False)]),
    c6=dict(over_rpm=0, sf_land=1.73, fuse=True, lug=32.4, pull=2467, land_gears=True),
    c7=10, c8=dict(step=1.0, detent=True, tau=0.259)),
 "V4": dict(name="Hexapod 3+3 tripod (6 arms, root roll feather, each rotor's 3 legs = one tripod)",
    M=6.854, tc=0.291, FM=0.40, hold=44.6, eta_x=1.0, qlim=Q_LIM_RO80,
    rot={"A": (0.3174, 0.1364, 0.060, 3), "B": (0.3409, 0.1599, 0.060, 3)},
    c2=dict(margin=72.5, worst=0.97, dof="3lat"),
    c3=dict(auth=0.305, coll=True, err_worst=0.5, cup_free=False),
    c4=dict(bom=1788.51, price_fix={"SCS0009": (6, 9.0)}, non_shelf=0, tight=0, oversize=0, act=35),
    c5=dict(not_individual=False, env_fail=True, g_out=1529,
            joints=[("hip pitch", 0.30, True), ("roll", 0.15, True), ("knee", 0.32, True), ("K2-K3", 0.13, False)]),
    c6=dict(over_rpm=0, sf_land=3.9, fuse=True, lug=25.6, pull=2544, land_gears=True),
    c7=10, c8=dict(step=0.69, detent=True, tau=0.305)),
 "V5": dict(name="BOLD swashplate cyclic, wide thin cambered blades",
    M=6.8725, tc=0.151, FM=0.45, hold=42.96, eta_x=1.0, qlim=Q_LIM_RO80,
    rot={"A": (0.33817, 0.1082, 0.110, 2), "B": (0.37436, 0.1444, 0.110, 2)},
    c2=dict(margin=22.9, worst=0.93, dof="3lat"),
    c3=dict(auth=2.64, coll=True, err_worst=0.5, cup_free=True),
    c4=dict(bom=1971.27, price_fix={"SCS0009": (4, 9.0)}, non_shelf=0, tight=0, oversize=0, act=35),
    c5=dict(not_individual=True, env_fail=True, g_out=1050,
            joints=[("swash servos (A feather)", 0.56, True), ("B feather", 0.28, True), ("yaw", 0.17, True),
                    ("hip", 0.21, True), ("knee", 0.31, True), ("K2-K4", 0.11, False)]),
    c6=dict(over_rpm=0, sf_land=1.88, fuse=False, lug=25.2, pull=2860, land_gears=True),
    c7=10, c8=dict(step=0.92, detent=True, tau=0.0)),
 "V6": dict(name="Minimal rotor-yaw shuffle quad (2-DOF radial legs, rotors yaw the leg pairs, cam wedge lock)",
    M=5.7588, tc=0.267, FM=0.40, hold=12.0, eta_x=1.0, qlim=Q_LIM_RO80,
    rot={"A": (0.31635, 0.1364, 0.06833, 2), "B": (0.33203, 0.1520, 0.06833, 2)},
    c2=dict(margin=31.0, worst=0.94, dof="2coll"),
    c3=dict(auth=0.259, coll=False, err_worst=0.72, cup_free=False),
    c4=dict(bom=2279.0, price_fix={}, non_shelf=0, tight=0, oversize=0, act=24),
    c5=dict(not_individual=False, env_fail=True, g_out=1723,
            joints=[("hip STS3250", 0.31, True), ("knee STS3250", 0.25, True), ("K2-K3", 0.11, False)]),
    c6=dict(over_rpm=0, sf_land=3.0, fuse=False, lug=30.6, pull=3059, land_gears=True),
    c7=10, c8=dict(step=0.53, detent=True, tau=0.259)),
 "V7": dict(name="Worm-lock belt-drive quad (N20 worm knuckles, wedge-stop feather, nothing powered on the rotor)",
    M=6.505, tc=0.224, FM=0.45, hold=0.0, eta_x=0.97, qlim=5.95,
    rot={"A": (0.3544, 0.1364, 0.0685, 2), "B": (0.3700, 0.1520, 0.0685, 2)},
    c2=dict(margin=22.9, worst=1.83, dof="3lat"),
    c3=dict(auth=0.305, coll=False, err_worst=0.76, cup_free=False),
    c4=dict(bom=1386.0, price_fix={"SCS0009": (2, 9.0)}, non_shelf=0, tight=0, oversize=0, act=30),
    c5=dict(not_individual=False, env_fail=True, g_out=1549,
            joints=[("hip", 0.15, True), ("roll 1:1", 0.61, True), ("knee 1:1", 0.59, True), ("K2-K4 N20", 0.21, False)]),
    c6=dict(over_rpm=0, sf_land=1.00, fuse=False, lug=26.2, pull=3230, land_gears=True),
    c7=10, c8=dict(step=1.10, detent=True, tau=0.305)),
 "V8": dict(name="Flight-first thin quad with 2-axis knee knuckle (knee yaw lateral DOF, FOC drives)",
    M=5.473, tc=0.253, FM=0.40, hold=13.28, eta_x=1.0, qlim=Q_LIM_RO80,
    rot={"A": (0.3544, 0.1364, 0.0685, 2), "B": (0.3700, 0.1520, 0.0685, 2)},
    c2=dict(margin=22.9, worst=9.7, dof="3lat"),
    c3=dict(auth=0.259, coll=False, err_worst=0.72, cup_free=False),
    c4=dict(bom=1986.0, price_fix={"FOC": (2, 120.0)}, non_shelf=0, tight=0, oversize=0, act=31),
    c5=dict(not_individual=False, env_fail=True, g_out=1303,
            joints=[("hip", 0.27, True), ("knee pitch", 0.50, True), ("knee yaw STS3032", 3.25, True), ("K2-K4", 0.22, False)]),
    c6=dict(over_rpm=0, sf_land=1.73, fuse=True, lug=22.2, pull=2670, land_gears=True),
    c7=10, c8=dict(step=0.56, detent=True, tau=0.259)),
}
REPORTED = {  # variant's own rough scores [calc in V*/rough_out]
 "V1": dict(C1=5.44, C2=0, C3=1.16, C4=0, C5=5, C6=6, C7=8, C8=5.38, total=3.42, hover=2.59),
 "V2": dict(C1=0, C2=5.51, C3=6.72, C4=9, C5=8, C6=8, C7=10, C8=6.36, total=6.22, hover=1.82),
 "V3": dict(C1=4.04, C2=6.64, C3=3.31, C4=5, C5=8, C6=8, C7=10, C8=6.15, total=6.16, hover=2.31),
 "V4": dict(C1=0, C2=8.89, C3=6.72, C4=8, C5=7, C6=8, C7=10, C8=6.16, total=6.55, hover=1.48),
 "V5": dict(C1=0, C2=6.57, C3=10, C4=7, C5=4, C6=8, C7=10, C8=5, total=5.92, hover=1.79),
 "V6": dict(C1=2.07, C2=5.45, C3=2.31, C4=7, C5=7, C6=8, C7=10, C8=6.18, total=5.67, hover=1.91),
 "V7": dict(C1=2.28, C2=4.15, C3=2.72, C4=10, C5=6, C6=6, C7=10, C8=3.25, total=5.46, hover=1.96),
 "V8": dict(C1=3.98, C2=4.15, C3=2.31, C4=7, C5=6, C6=8, C7=10, C8=6.27, total=5.66, hover=2.30),
}

# ---------------------------------------------------------------- criterion functions
def score_c1(v, fm_mult=1.0, qlim=None, eta_x=None):
    T = v["M"] * G
    RA, RB = v["rot"]["A"][0], v["rot"]["B"][0]
    A_full = math.pi * (RA ** 2 + RB ** 2) / 2
    A_ann = A_full - math.pi * RS ** 2
    fm = v["FM"] * fm_mult
    ex = v["eta_x"] if eta_x is None else eta_x
    out = {}
    for lab, A in (("full", A_full), ("annulus", A_ann)):
        Ps = T ** 1.5 / math.sqrt(2 * RHO * A) * K_COAX / fm
        Pb = Ps / (ETA * ex) + P_FIX + v["hold"]
        out[lab] = dict(A=A, P_shaft=Ps, bus=Pb, t=E_WH * 60 / Pb)
    rpm, Q, QR = {}, {}, {}
    ql = v["qlim"] if qlim is None else qlim
    for g, (R, r0, c, nb) in v["rot"].items():
        om = math.sqrt((T / 2) / (0.5 * RHO * CL * nb * c * (R ** 3 - r0 ** 3) / 3))
        rpm[g] = om * 60 / (2 * math.pi)
        Q[g] = out["full"]["P_shaft"] / 2 / om
        QR[g] = Q[g] / ql
    worst = max(QR.values())
    t = out["full"]["t"]
    s = 10 * clamp((t - 1.5) / 2.0)
    if worst > 1.0:
        s = 0.0
    elif worst > 0.90:
        s = min(s, 3.0)
    return dict(score=s, M=v["M"], A_full=A_full, A_ann=A_ann, FM=fm, bus_full=out["full"]["bus"],
                bus_ann=out["annulus"]["bus"], t_full=t, t_ann=out["annulus"]["t"], rpm=rpm, Q=Q, QR=QR, worst=worst)

def score_c2(v, torque_mult=1.0):
    d = v["c2"]
    m_pts = 4 * clamp(d["margin"] / 80.0)
    r = d["worst"] * torque_mult
    t_pts = 3.0 if r <= 0.8 else 3.0 * clamp((1.5 - r) / 0.7)
    dof_pts = {"3lat": 3.0, "2coll": 1.5, "1": 0.0}[d["dof"]]
    return dict(score=m_pts + t_pts + dof_pts, margin_pts=m_pts, torque_pts=t_pts, dof_pts=dof_pts, worst_ratio=r)

def score_c3(v, err_mult=1.0):
    d = v["c3"]
    a = 5 * clamp(d["auth"] / 0.56)
    p1 = 0.27 * d["err_worst"] * err_mult
    p1_ok = p1 < 0.5 * d["auth"]
    s = a + (2 if d["coll"] else 0) + (2 if p1_ok else 0) + (1 if d["cup_free"] else 0)
    return dict(score=s, auth_pts=a, P1_Nm=p1, half_auth=0.5 * d["auth"], P1_ok=p1_ok, coll=d["coll"], cup_free=d["cup_free"])

def score_c4(v):
    d = v["c4"]
    bom = d["bom"]
    fixes = {}
    for part, (qty, old) in d["price_fix"].items():
        delta = qty * (PRICE[part][0] - old)
        bom += delta
        fixes[part] = round(delta, 2)
    cost_ded = max(0, math.floor((bom - 1200) / 300)) if bom > 1200 else 0
    act_ded = 1 if d["act"] > 30 else 0
    s = max(0, 10 - 2 * d["non_shelf"] - d["tight"] - d["oversize"] - cost_ded - act_ded)
    return dict(score=s, bom=bom, price_fixes=fixes, non_shelf=d["non_shelf"], tight=d["tight"],
                oversize=d["oversize"], cost_ded=cost_ded, act=d["act"], act_ded=act_ded)

def score_c5(v, torque_mult=1.0):
    d = v["c5"]
    s = 10.0
    ded = {}
    if d["not_individual"]:
        s -= 4; ded["not individually motored"] = -4
    over = [j for j, x, held in d["joints"] if x * torque_mult > 1.0]
    mid = [j for j, x, held in d["joints"] if held and 0.6 <= x * torque_mult <= 1.0]
    if over:
        s -= 2 * len(over); ded["> stall: " + ", ".join(over)] = -2 * len(over)
    if mid:
        s -= len(mid); ded["0.6-1.0 stall held: " + ", ".join(mid)] = -len(mid)
    if d["env_fail"]:
        s -= 1; ded["envelope fail"] = -1
    gd = max(0, math.floor((d["g_out"] - 500) / 500))
    if gd:
        s -= gd; ded[f"outer motor {d['g_out']} g"] = -gd
    return dict(score=max(0.0, s), deductions=ded)

def score_c6(v):
    d = v["c6"]
    s = 10.0; ded = {}
    if d["over_rpm"]:
        s -= 3 * d["over_rpm"]; ded["parts over rpm rating"] = -3 * d["over_rpm"]
    if d["sf_land"] < 1.5 and not d["fuse"]:
        s -= 2; ded["landing lock SF < 1.5, no fuse"] = -2
    if d["lug"] > 39:
        s -= 2; ded["lug bearing > 39 MPa"] = -2
    if d["pull"] > 2000:
        s -= 1; ded["root pull > 2 kN"] = -1
    if d["land_gears"]:
        s -= 1; ded["landing moment into servo gears"] = -1
    return dict(score=max(0.0, s), deductions=ded, root_pull_N=d["pull"], sf_land=d["sf_land"])

def score_c8(v):
    d = v["c8"]
    clos = 5 if (d["step"] <= 1.0 and d["detent"]) else (2 if d["step"] <= 3.0 else 0)
    x = d["tau"] / (v["M"] * G * RS)
    slope = max(0.0, math.degrees(math.asin(min(1.0, x))) - math.degrees(0.01)) if d["tau"] > 0 else 0.0
    return dict(score=clos + 5 * clamp(slope / 5.0), closure_pts=clos, slope_deg=slope)

def score_all(fm_mult=1.0, err_mult=1.0, torque_mult=1.0, weights=None, override=None):
    weights = weights or W
    res = {}
    for k, v0 in V.items():
        v = copy.deepcopy(v0)
        if override and k in override:
            override[k](v)
        c = dict(C1=score_c1(v, fm_mult), C2=score_c2(v, torque_mult), C3=score_c3(v, err_mult),
                 C4=score_c4(v), C5=score_c5(v, torque_mult), C6=score_c6(v),
                 C7=dict(score=float(v["c7"])), C8=score_c8(v))
        tot = sum(weights[n] * c[n]["score"] for n in weights)
        res[k] = dict(detail=c, scores={n: round(c[n]["score"], 2) for n in c}, total=tot)
    rank = sorted(res, key=lambda k: -res[k]["total"])
    return res, rank

def reweight(top, mult):
    w = dict(W)
    new = W[top] * mult
    rest = 1 - W[top]
    for n in w:
        w[n] = new if n == top else W[n] * (1 - new) / rest
    return w

# ---------------------------------------------------------------- run
base, rank = score_all()
lines = []
def P(*a):
    s = " ".join(str(x) for x in a); print(s); lines.append(s)

P("== common basis: rho 1.2, g 9.81, 60 Wh, drive 0.83, 30 W fixed, Cl 0.538, coax k 1.28, RO80 3.6 N m, servo cont = stall/3")
P("== C1 recomputed with one hover function (variant's own figure in brackets)")
for k in V:
    c = base[k]["detail"]["C1"]
    P(f"{k}: M {c['M']:.3f} kg, A {c['A_full']:.4f}/{c['A_ann']:.4f} m2, FM {c['FM']:.2f}, bus {c['bus_full']:.0f} W, "
      f"t {c['t_full']:.2f} min [{REPORTED[k]['hover']}] / ann {c['t_ann']:.2f}, rpm A {c['rpm']['A']:.0f} B {c['rpm']['B']:.0f}, "
      f"Q ratio A {c['QR']['A']:.3f} B {c['QR']['B']:.3f} -> C1 {c['score']:.2f} [{REPORTED[k]['C1']}]")
P("\n== scores (common basis) vs reported")
hdr = "id   " + " ".join(f"{n:>5}" for n in W) + "  total  (reported total)"
P(hdr)
for k in rank:
    s = base[k]["scores"]
    P(f"{k}   " + " ".join(f"{s[n]:5.2f}" for n in W) + f"  {base[k]['total']:5.2f}  ({REPORTED[k]['total']})")
P("rank:", rank)

# changes vs reported
changes = {}
for k in V:
    ch = {n: (REPORTED[k][n], base[k]["scores"][n]) for n in W if abs(REPORTED[k][n] - base[k]["scores"][n]) > 0.05}
    changes[k] = ch
P("\n== criterion scores that moved vs the variant's own estimate:", json.dumps(changes))

# ---------------------------------------------------------------- sensitivity
sens = {}
def run_case(label, **kw):
    r, rk = score_all(**kw)
    sens[label] = dict(rank=rk, totals={k: round(r[k]["total"], 2) for k in rk}, top3=rk[:3])
    P(f"{label:42s} rank {rk}  top3 {rk[:3]}  " + " ".join(f"{k} {r[k]['total']:.2f}" for k in rk[:4]))

P("\n== sensitivity (+-30 %)")
run_case("base")
for top in ("C1", "C2"):   # C1 and C2 tie for the top weight (0.18)
    for m in (0.7, 1.3):
        run_case(f"weight {top} x{m} (others rescaled)", weights=reweight(top, m))
for m in (0.7, 1.3):
    run_case(f"FM x{m}", fm_mult=m)
for m in (0.7, 1.3):
    run_case(f"pitch error x{m}", err_mult=m)
for m in (0.7, 1.3):
    run_case(f"servo torque demand/rating x{m}", torque_mult=m)
# extra checks named in the corrections
def v3_spec(v): v["c2"]["margin"] = 0.0; v["c2"]["worst"] = 9.9; v["c2"]["dof"] = "1"
run_case("V3 as specified (upper legs miss floor, C2 0)", override={"V3": v3_spec})
def v7_ro80(v): v["qlim"] = Q_LIM_RO80; v["eta_x"] = 1.0
run_case("V7 on the 3.6 N m limit, no belt loss", override={"V7": v7_ro80})
def v4_scs9(v): v["c4"]["price_fix"] = {}
run_case("SCS0009 at 9 USD (V4 C4 back to 8)", override={"V4": v4_scs9})

# hard flight gate: only variants with C1 > 0 (worst torque ratio <= 1.00) [check, not a criteria rule]
fly = [k for k in rank if base[k]["detail"]["C1"]["score"] > 0]
P("flight-gated rank (C1 > 0 only):", [(k, round(base[k]["total"], 2)) for k in fly])
sens["flight gate (C1 > 0 only)"] = dict(rank=fly, totals={k: round(base[k]["total"], 2) for k in fly}, top3=fly[:3])

# stability of the top three
top_sets = {lab: tuple(sorted(d["top3"])) for lab, d in sens.items()}
base_set = tuple(sorted(rank[:3]))
changed = [lab for lab, s in top_sets.items() if s != base_set]
order_changed = [lab for lab, d in sens.items() if d["rank"][:3] != rank[:3]]
P("\nbase top three:", rank[:3])
P("cases where the top-three SET changes:", changed)
P("cases where the top-three ORDER changes:", order_changed)

out = dict(
    common_basis=dict(rho=RHO, g=G, E_Wh=E_WH, eta=ETA, P_fix_W=P_FIX, Cl=CL, k_coax=K_COAX, Q_lim_RO80=Q_LIM_RO80,
                      servo_cont_Nm={k: round(x, 3) for k, x in CONT.items()}, prices={k: dict(usd=p, tag=t) for k, (p, t) in PRICE.items()}),
    weights=W,
    variants={k: dict(name=V[k]["name"], scores=base[k]["scores"], total=round(base[k]["total"], 3),
                      reported=REPORTED[k],
                      C1=dict(M_kg=V[k]["M"], A_full_m2=round(base[k]["detail"]["C1"]["A_full"], 4),
                              A_ann_m2=round(base[k]["detail"]["C1"]["A_ann"], 4), FM=V[k]["FM"],
                              bus_W=round(base[k]["detail"]["C1"]["bus_full"]), t_full_min=round(base[k]["detail"]["C1"]["t_full"], 2),
                              t_ann_min=round(base[k]["detail"]["C1"]["t_ann"], 2),
                              rpm={g: round(x) for g, x in base[k]["detail"]["C1"]["rpm"].items()},
                              torque_ratio={g: round(x, 3) for g, x in base[k]["detail"]["C1"]["QR"].items()}),
                      C2={n: round(x, 2) if isinstance(x, float) else x for n, x in base[k]["detail"]["C2"].items()},
                      C3={n: round(x, 3) if isinstance(x, float) else x for n, x in base[k]["detail"]["C3"].items()},
                      C4={n: (round(x, 2) if isinstance(x, float) else x) for n, x in base[k]["detail"]["C4"].items()},
                      C5=base[k]["detail"]["C5"], C6=base[k]["detail"]["C6"],
                      C8={n: round(x, 2) for n, x in base[k]["detail"]["C8"].items()})
              for k in V},
    rank=rank, top_three=rank[:3], changes_vs_reported=changes, sensitivity=sens,
    top3_set_changes=changed, top3_order_changes=order_changed)
json.dump(out, open(os.path.join(HERE, "scores.json"), "w"), indent=1)
open(os.path.join(HERE, "scores_out.txt"), "w").write("\n".join(lines) + "\n")
