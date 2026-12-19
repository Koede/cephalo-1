#!/usr/bin/env python3
"""Cephalo-0 lift study v2, ROUND 2 REFINEMENT of variant V4:
Hexapod 3+3 tripod (6 arms, 3 per rotor at 120 deg, A/B interleaved 60 deg, root roll = feather = leg roll,
each rotor's 3 legs form one tripod).

Run:  python3 -I refine.py      (numpy only; imports ../legs/legs_sweep.py read-only, no bytecode written)
Writes refine_out.txt and refine.json next to this file.  Reads rough.json for the "changed from rough" table.

Tags:
  [calc]           computed here, formula and inputs in the line
  [repo]           project or repo file
  [repo-web]       a spec or price that a repo/project file quotes from search-result text (URL as that file gives it)
  [search-summary] web search result text read in THIS session (2026-12-17); the page itself was NOT opened:
                   store.tmotor.com, sites.utexas.edu and www.feetechrc.com fail DNS from this session, so
                   nothing in this file is [looked-up]
  [guessed]        no source
Nothing is measured.  Method and shared items follow ../V2/refine.py so the refinements compare like for like.
"""
import importlib.util, json, math, os, sys, itertools
sys.dont_write_bytecode = True
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = []
def P(*a):
    s = " ".join(str(x) for x in a); OUT.append(s); print(s)

# =============================================================== 0. constants and sources
G, RHO, RS, NU = 9.81, 1.2, 0.150, 1.5e-5        # task; nu air [guessed textbook]
ETA, P_FIX, E_WH = 0.83, 30.0, 60.0               # task
K_COAX = 1.28                                     # coax induced factor [criteria]
KAPPA = 1.15                                      # single-rotor induced factor [guessed textbook value]
CL_REF = 0.538                                    # [repo v2 arm_form_sweep, calibrated on rev6 rotor A]
FM_REF = 0.40                                     # study rule at the rough t/c 0.291 [repo v2 scoring, guessed rule]
def fm_rule(tc):                                  # [repo v2 scoring.py fm_rule, guessed rule]
    return 0.45 if tc <= 0.24 else (0.40 if tc <= 0.30 else 0.33)
FM_CITED = 0.42   # 6-inch micro-rotor, 8 % cambered curved-plate blades, Re about 3e4: max FM 42 %
                  # [search-summary this session: Bohorquez et al. 2003, https://sites.utexas.edu/sirohi/files/2017/07/004_bohorquez_03_jimss.pdf ;
                  # same search: optimised thin cambered plates reach 0.65-0.67 (UMD dissertation, https://drum.lib.umd.edu/)]
CL_HOVER_MAX = 0.65                               # hover Cl cap, 15 % margin to 0.75 [guessed, as V2 refine]
PETG, SKIN, RIB = 1.27e3, 1.2e-3, 1.45            # [repo rev6], [criteria rule], [criteria rule]
HW_KN, WIRE, TOGGLE, L0 = 4.0e-3, 1.5e-3, 8.0e-3, 0.015   # [criteria rule/guessed], [repo v2 locks O7 guessed], [repo v2 arm_form]
CORE_REPO = 3.50 * 1.05                           # kg body without arms incl. 2 RO80 [repo, criteria C1 rule]
NB = 3                                            # blades (arms) per rotor [variant]

SRC = {
 "STS3215": "[search-summary (V2 refine session) and repo-web: 30 kg cm stall, 10 kg cm rated at 12 V, 2.7 A stall, 55 g, 45.2 x 24.7 x 35 mm; "
            "https://www.seeedstudio.com/STS3215-30KG-Serial-Servo-p-6340.html USD 22.00]",
 "STS3032": "[repo-web v2 arm_form_sweep: 4.5 kg cm stall at 6 V, 1.2 A stall, 20 g, 23.2 x 12.1 x 28.5 mm; RobotShop USD 41.66]",
 "SCS0009": "[repo-web v2 arm_form_sweep: 2.3 kg cm stall, 13.2 g, 23.2 x 12.1 x 25.25 mm; USD 16 common-basis price, repo joint-study catalog]",
 "RO80": "[search-summary V2 refine: RO80 KV105 continuous 1.3 N m, peak 4 N m, 352 g; https://www.cubemars.com/goods-1158-RO80+KV105-Standard-with-hall.html]",
 "MN6007II": "[search-summary this session: T-Motor MN6007II KV320, 6S rated, 44.2 A peak and 1040 W for 180 s, 161 g, 47.5 mOhm; "
             "https://store.tmotor.com/goods.php?id=1113 and https://robotshop.com/products/tmotor-uav-brushless-motor-antigravity-mn6007ii-kv320 "
             "(older MN6007 listings give 936 W / 180 g)]",
 "MN7005": "[search-summary this session: T-Motor MN7005 KV230, peak 28 A, 700 W, 188 g (one reseller); "
           "https://store.tmotor.com/product/mn7005-kv230-motor-antigravity-type.html] -> weaker than MN6007II, not carried",
}
MOT = {
 "STS3215": dict(m=0.055, stall=2.94, I_stall=2.7, V=12.0, dims=(45.2, 24.7, 35.0), usd=22.00),
 "STS3032": dict(m=0.020, stall=0.441, I_stall=1.2, V=6.0, dims=(23.2, 12.1, 28.5), usd=41.66),
 "SCS0009": dict(m=0.0132, stall=0.2256, I_stall=0.8, V=6.0, dims=(23.2, 12.1, 25.25), usd=16.0),   # I_stall [guessed]
 "STS3250": dict(m=0.0745, stall=4.90, I_stall=3.0, V=12.0, dims=None, usd=99.0),   # [repo v2 legs_sweep: search summary openelab, repo actuators.json]; I_stall [guessed]
}
for v in MOT.values():
    v["cont"] = v["stall"] / 3.0          # [repo v2 convention] = vendor rated torque
S_PER_60 = 0.222                          # s per 60 deg no load, STS3215 12 V [repo v2 legs_sweep, search summary]
SPEED_DERATE = 0.7                        # loaded / no-load speed [guessed]

# =============================================================== 1. geometry, arms, masses
MAST_KEEP = 25.0          # deg from the top pole kept for the mast and eye [repo v2 arm_form, guessed]
LAND = 0.006              # m land between two slots [guessed]
T1, TT = 0.029, 0.0165    # REFINED thickness: seg 1 and thin segments pass the motor envelope (24.7 + 4, 12.1 + 4) [calc]
S1 = 0.062                # REFINED seg-1 pitch 55 -> 62 mm so the knee servo clears the knuckle relief (section 2b) [design]
SB = 0.040                # B thin-segment pitch: 42 -> 40 mm so the longer seg 1 still stows [design]

def arm_def(c, s_thin, c1=None):
    c1 = c if c1 is None else c1
    return [(S1, c1, T1, "STS3215"), (s_thin, c, TT, "STS3032"), (s_thin, c, TT, "SCS0009"), (s_thin, c, TT, None)]

def seg_mass(s, c, t, mot, knuckle_out, extra=0.0):
    frame = (2 * c * s + 2 * s * t + c * t) * SKIN * PETG * RIB
    return frame + HW_KN + WIRE + (MOT[mot]["m"] if mot else 0.0) + (TOGGLE if knuckle_out else 0.0) + extra

KNEE_GEAR_M = 0.012       # GT2 2:1 knee belt: 15T + 30T pulleys, belt, idler, 2 MR bearings [guessed, V2 refine]
BUCK6_M = 0.003           # 6 V 3 A buck in seg 2 for the STS3032 + SCS0009 rail [guessed]
def arm_masses(segs):
    return [seg_mass(*sg, knuckle_out=i < len(segs) - 1, extra=(KNEE_GEAR_M if i == 0 else 0) + (BUCK6_M if i == 1 else 0))
            for i, sg in enumerate(segs)]

ROOT = {  # kg per arm, rides on its rotor at the hinge radius [V2 refine list, guessed items]
 "hip pitch STS3215": 0.055, "hip roll / feather STS3215": 0.055,
 "root fitting + lock bolt hw": 0.035, "roll yoke: 51100 + 2 radial bearings + housing": 0.045,
 "printed hip-pitch 2.5:1 + 3:1 feather gear pairs": 0.030, "root over-centre toggle": 0.008,
 "centrifugal min-pitch pawl (flyweight + spring)": 0.006,
}
M_ROOT = sum(ROOT.values())

SHELL = {  # kg, shell-side and body additions beyond the repo core (V2 refine list)
 "rotor packs 2 x 2S 300 mAh LiPo": 0.040, "rotor 12 V boost + ORing, 2 rotors": 0.024,
 "rotor ESP32 + half-duplex bus adapter, 2 rotors": 0.016, "rotor balance masses opposite the packs": 0.020,
 "pogo blocks on the Hirth collars, 2 interfaces": 0.040, "body 12 V 20 A buck feeding the pogo rail": 0.030,
 "Hirth: 2 sliding collars + 2 hub tooth rings [repo v2 locks O2 19.2 g each]": 4 * 0.0192,
 "Hirth engage: 1 STS3215 + over-centre cam + push rod in the mast + springs": 0.055 + 0.020,
 "fixed pole foot ring on the mast end (TPU pad)": 0.025,
 "Cardan gimbal: 2 STS3215 + ring + 4 bearings": 0.110 + 0.070,
}
M_SHELL = sum(SHELL.values())

DRIVE = {  # per rotor; D0 is inside CORE_REPO
 "D0 RO80 KV105 hub, direct, 8S": dict(m=0.352, KV=105, I=None, Qlim=3.6, cells=8, eta=1.0, n_mot=1,
     note="Q limit 3.6 N m = ESC limit [repo rev6]; " + SRC["RO80"]),
 "D1 MN6007II KV320 + HTD3M belt, 8S": dict(m=0.161 + 0.079, KV=320, I=44.2, cells=8, eta=0.96, n_mot=1,
     note=SRC["MN6007II"] + "; belt, pulleys, mount, AS5047 encoder 79 g [guessed]; 8S is above its 6S rating"),
 "D3 2 x MN6007II KV320 on one HTD3M rotor pulley, 8S": dict(m=2 * 0.161 + 0.079 + 0.030, KV=320, I=2 * 44.2, cells=8, eta=0.96,
     n_mot=2, note="two D1 motors per rotor on one printed rotor pulley, 2 ESCs, second pulley + mount 30 g [guessed]"),
}
V_CELL_LOAD, MOD = 3.5, 0.95              # V per cell under load, usable modulation [guessed, V2]
RPM_USE = 0.75                            # hover rpm / loaded no-load rpm [V2 refine]
TM_MIN = 1.25                             # required thrust margin T at the drive torque limit / W [guessed design rule]
GAP_MIN, STRIKE_MIN = 0.008, 8.0          # A/B blade gap at hover pitch + 4 deg; blade-tip floor strike tilt [guessed design rules]

def stow_ok(polar, segs):
    arc = RS * math.radians(180 - MAST_KEEP - polar)
    return arc - (L0 + sum(s[0] for s in segs))

def slot_fit(pA, pB, armA, armB, c):
    """least spare width (m) of a stowed arm in its meridian slot; 6 slots where both arm sets lie, else 3 [calc]."""
    tipA = pA + math.degrees((L0 + sum(s[0] for s in armA)) / RS)
    tipB = pB + math.degrees((L0 + sum(s[0] for s in armB)) / RS)
    worst = 9.0
    for th in np.arange(min(pA, pB), max(tipA, tipB) + 0.1, 0.5):
        n = (1 if pA <= th <= tipA else 0) * 3 + (1 if pB <= th <= tipB else 0) * 3
        if n == 0:
            continue
        worst = min(worst, 2 * math.pi * RS * math.sin(math.radians(th)) / n - LAND - c)
    return worst, tipA, tipB

# =============================================================== 2. rotor model (BEM-lite, V2 refine method, Nb = 3)
def rotor_geom(segs, polar):
    r0 = RS * math.sin(math.radians(polar)) + L0
    st, r = [], r0
    for s, c, t, mot in segs:
        st.append((r, r + s, c, t)); r += s
    R = r
    S3 = sum(c * (b ** 3 - a ** 3) / 3 for a, b, c, t in st)
    S4 = sum(c * (b ** 4 - a ** 4) / 4 for a, b, c, t in st)
    cbar = sum(c * (b - a) for a, b, c, t in st) / (R - r0)
    tc = sum((b ** 3 - a ** 3) * t / c for a, b, c, t in st) / sum(b ** 3 - a ** 3 for a, b, c, t in st)
    rr = np.arange(r0, R, 0.001)
    cc = np.array([next(c for a, b, c, t in st if a <= x <= b + 1e-9) for x in rr])
    tt = np.array([next(t for a, b, c, t in st if a <= x <= b + 1e-9) for x in rr])
    return dict(r0=r0, R=R, S3=S3, S4=S4, cbar=cbar, st=st, A=math.pi * R ** 2, tc=tc, polar=polar, rr=rr, cc=cc, tt=tt,
                sigma=NB * cbar * (R - r0) / (math.pi * R ** 2))

def cd_of(cl, cd_ref):
    return cd_ref * (0.65 + 0.35 * (cl / CL_REF) ** 2)      # profile split 65 % constant, 35 % ~Cl^2 [guessed, V2]

def rotor_perf(g, T, cl, cd_ref):
    om = math.sqrt(T / (NB * 0.5 * RHO * cl * g["S3"]))
    Pi = math.sqrt(2) * K_COAX * KAPPA * T ** 1.5 / math.sqrt(2 * RHO * g["A"])
    P0 = NB * 0.5 * RHO * cd_of(cl, cd_ref) * om ** 3 * g["S4"]
    return dict(om=om, rpm=om * 60 / 2 / math.pi, Pi=Pi, P0=P0, P=Pi + P0, Q=(Pi + P0) / om, T=T, cl=cl)

def cd_for_fm(cd_ref, fm):
    """profile Cd that turns the study anchor FM_REF into fm (V2 refine mapping, 1/FM = kappa + P0/(K Pideal)) [calc]."""
    return cd_ref * ((1 / fm - KAPPA) / (1 / FM_REF - KAPPA))

def calibrate(gA, gB, M):
    T = M * G
    target = T ** 1.5 / math.sqrt(2 * RHO * (gA["A"] + gB["A"]) / 2) * K_COAX / FM_REF
    lo, hi = 1e-4, 1.0
    for _ in range(80):
        mid = (lo + hi) / 2
        p = rotor_perf(gA, T / 2, CL_REF, mid)["P"] + rotor_perf(gB, T / 2, CL_REF, mid)["P"]
        lo, hi = (mid, hi) if p < target else (lo, mid)
    return (lo + hi) / 2

def trim_cands(gA, gB, M, cdA, cdB, step=0.01):
    """all coax trims on the Cl grid: T_A + T_B = Mg, Q_A = Q_B, Cl <= cap; sorted by shaft power [calc]."""
    T = M * G; out = []
    for clA in np.arange(0.30, CL_HOVER_MAX + 1e-9, step):
        for clB in np.arange(0.30, CL_HOVER_MAX + 1e-9, step):
            lo, hi = 0.25, 0.75
            dq = lambda s: rotor_perf(gA, s * T, clA, cdA)["Q"] - rotor_perf(gB, (1 - s) * T, clB, cdB)["Q"]
            if dq(lo) * dq(hi) > 0:
                continue
            for _ in range(36):
                mid = (lo + hi) / 2
                lo, hi = (mid, hi) if dq(lo) * dq(mid) > 0 else (lo, mid)
            s = (lo + hi) / 2
            a = rotor_perf(gA, s * T, clA, cdA); b = rotor_perf(gB, (1 - s) * T, clB, cdB)
            out.append(dict(sA=s, A=a, B=b, P=a["P"] + b["P"], Q=a["Q"]))
    return sorted(out, key=lambda x: x["P"])

def drive_limits(dk, rpm_hover):
    d = DRIVE[dk]
    v_load = d["cells"] * V_CELL_LOAD * MOD
    if d["I"] is None:
        return dict(ratio=1.0, Qlim=d["Qlim"], use=rpm_hover / (d["KV"] * v_load), kt=None, v_load=v_load)
    kt = 9.549 / d["KV"] * 0.96           # 0.96 = RO80 listed Kt 0.087 / ideal 9.549/105 [calc from search-summary, V2]
    nl = d["KV"] * v_load
    ratio = math.floor(RPM_USE * nl / rpm_hover * 10) / 10
    return dict(ratio=ratio, Qlim=d["I"] * kt * ratio * d["eta"], use=rpm_hover * ratio / nl, kt=kt, v_load=v_load)

def rotor_hold_W(tau_feather_servo):
    """rotor-side servo power in flight, both rotors [calc]: per rotor 6 idle STS3215 (hip pitch, knee) x 0.08 A x 12 V [repo v2 guessed],
    6 idle 6 V servos (K2, K3) x 0.05 A x 6 V [guessed], 3 feather servos at 0.1 A + 2.6 A x tau/stall x 12 V [guessed linear]"""
    i_f = 0.1 + 2.6 * tau_feather_servo / MOT["STS3215"]["stall"]
    return 2 * (6 * 0.08 * 12 + 6 * 0.05 * 6 + 3 * i_f * 12)

def theta75(cl, T_rot, R, om):
    """geometric pitch at 0.75 R: alpha0 + Cl / a + inflow angle [calc]; a = 0.538 / (16 - (-3.9) - 5.9) deg fitted on rev6 rotor A
    (16 deg, Cl 0.538, 26 N, R 363.5 mm, 1744 rpm -> inflow 5.9 deg) [repo rev6, calc]; alpha0 -3.9 deg [repo v2 pitch_mech, guessed];
    coax inflow taken as 1.28 x the single-rotor value [calc, criteria factor]"""
    vi = K_COAX * math.sqrt(T_rot / (2 * RHO * math.pi * R ** 2))
    return -3.9 + cl / (0.538 / (16 - (-3.9) - 5.9)) + math.degrees(math.atan(vi / (0.75 * om * R)))

def blade_gap(gA, gB, thA, thB, betaA, betaB):
    """least vertical gap between the A and B blade envelopes where their radii overlap; box section c x t pitched
    theta about the span axis; each plane at its hinge height, coned beta (+ = tip up) [calc]."""
    zA0 = -RS * math.cos(math.radians(gA["polar"])); zB0 = -RS * math.cos(math.radians(gB["polar"]))
    rhA, rhB = gA["r0"] - L0, gB["r0"] - L0
    r = np.arange(max(gA["r0"], gB["r0"]), min(gA["R"], gB["R"]), 0.001)
    if len(r) == 0:
        return 9.0, None
    def env(g, th):
        c = np.interp(r, g["rr"], g["cc"]); t = np.interp(r, g["rr"], g["tt"])
        return 0.5 * (c * math.sin(math.radians(th)) + t * math.cos(math.radians(th)))
    zA = zA0 + (r - rhA) * math.tan(math.radians(betaA)); zB = zB0 + (r - rhB) * math.tan(math.radians(betaB))
    gap = (zB - env(gB, thB)) - (zA + env(gA, thA))
    i = int(np.argmin(gap))
    return float(gap[i]), float(r[i])

FOOT_R, FOOT_P = 0.025, 0.003      # fixed pole foot on the mast end: TPU ring radius, proud height [V2 refine design]
def strike_deg(g, beta, th):
    """tilt about the pole-foot edge at which the lowest blade-tip corner touches the floor [calc]."""
    z_root = -RS * math.cos(math.radians(g["polar"])); rh = g["r0"] - L0
    x_t = rh + (g["R"] - rh) * math.cos(math.radians(beta)); z_t = z_root + (g["R"] - rh) * math.sin(math.radians(beta))
    z_t -= 0.5 * (g["st"][-1][2] * math.sin(math.radians(th)) + TT * math.cos(math.radians(th)))
    return math.degrees(math.atan2(z_t + (RS + FOOT_P), x_t - FOOT_R))

CONES = [(a, b) for a in (0, 3, 6) for b in (0, 4, 8)]

# =============================================================== 2b. knuckle curl capacity (2-D polygon sweep, V2 method)
def poly_in(poly, pts):
    inside = np.ones(len(pts), bool)
    for i in range(len(poly)):
        p0, p1_ = np.array(poly[i]), np.array(poly[(i + 1) % len(poly)])
        e = p1_ - p0; n = np.array([-e[1], e[0]])
        inside &= (pts - p0) @ n > 1e-9
    return inside
def ccw(p):
    a_ = sum(p[i][0] * p[(i + 1) % len(p)][1] - p[(i + 1) % len(p)][0] * p[i][1] for i in range(len(p)))
    return p if a_ > 0 else p[::-1]
def max_curl(t1, t2, l1, l2, yp, c1, c2):
    """seg 1 behind the pin (x < 0), seg 2 ahead; outer (sphere) face y = 0; pin at depth yp; palm-side relief chamfers
    from the pin height to the inner face, c1 / c2 mm long. Largest curl (deg) before the solids touch [calc]."""
    s1 = ccw([(-l1, 0), (0, 0), (0, yp), (-c1, t1), (-l1, t1)])
    s2 = ccw([(0, 0), (l2, 0), (l2, t2), (c2, t2), (0, yp)])
    X, Y = np.meshgrid(np.linspace(0, l2, 100), np.linspace(0, t2, 50))
    pts = np.c_[X.ravel(), Y.ravel()]; pts = pts[poly_in(s2, pts)]
    best_ = 0
    for b_ in range(0, 181):
        th = math.radians(b_)
        Rm = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
        q = (pts - np.array([0, yp])) @ Rm.T + np.array([0, yp])
        if poly_in(s1, q).any():
            break
        best_ = b_
    return best_
def servo_clear(l1, yp, c1, t1):
    """knee STS3215 at the hip end of seg 1 (45.2 long, 24.7 thick centred in t1): depth the relief chamfer cuts into it, mm [calc]."""
    x0 = -(l1 * 1e3 - 45.2)
    if c1 <= 0 or -x0 >= c1:
        return 0.0
    y_ch = yp + (t1 - yp) * (-x0) / c1
    return max(0.0, (t1 + 24.7) / 2 - y_ch)
P("== KNEE KNUCKLE CURL CAPACITY (seg 1 x 29 mm, seg 2 x 16.5 mm, pin depth yp under the outer face, palm-side reliefs c1 / c2)")
KC = {}
for l1 in (0.055, 0.062):
    for yp in (7, 9):
        for c1, c2 in ((0, 12), (8, 16), (12, 18), (16, 20), (20, 22), (25, 20)):
            KC[(l1, yp, c1, c2)] = (max_curl(29, 16.5, l1 * 1e3, SB * 1e3, yp, c1, c2), servo_clear(l1, yp, c1, 29))
P("  (seg-1 pitch mm, pin depth, c1, c2): (curl cap deg, relief cut into the knee servo body mm):",
  {f"({k[0]*1e3:.0f},{k[1]},{k[2]},{k[3]})": (v[0], round(v[1], 1)) for k, v in KC.items()}, "[calc]")
okk = {k: v for k, v in KC.items() if k[0] == S1 and v[1] <= 0.5}
KK = max(okk, key=lambda k: okk[k][0]); KNEE_MAX = KC[KK][0]
P(f"design knee: seg 1 {S1*1e3:.0f} mm, pin {KK[1]} mm under the outer face (own CF then acts anti-curl into the back stop), reliefs c1 {KK[2]} / c2 {KK[3]} mm "
  f"-> {KNEE_MAX} deg with no cut into the servo. At the rough 55 mm seg 1 the same relief cuts {servo_clear(0.055, KK[1], KK[2], 29):.1f} mm into it [calc]")
DIST_MAX = max_curl(16.5, 16.5, SB * 1e3, SB * 1e3, 5, 8, 8)
P(f"distal knuckles (16.5 mm both sides, pin 5 mm deep, 8 mm reliefs): {DIST_MAX} deg vs stow curl {math.degrees(SB/RS):.1f} + toe 40 [calc]")

def tibia(s, mode):
    """tibia from the knee pin to the contact pin: straight (K2, K3 on back stops) or curled (K2, K3 on their curled-end toggles = the ball
    pose, each turned s / R): chord minus the 8 mm tip radius, and the turn the knee no longer has to make [calc]."""
    if mode == "straight":
        return 3 * s - 0.008, 0.0
    cu = s / RS
    vx = s * (1 + math.cos(cu) + math.cos(2 * cu)); vy = -s * (math.sin(cu) + math.sin(2 * cu))
    return math.hypot(vx, vy) - 0.008, -math.degrees(math.atan2(vy, vx))

# =============================================================== 3. leg model (legs_sweep, read-only)
spec = importlib.util.spec_from_file_location("legs_sweep", os.path.join(HERE, "..", "legs", "legs_sweep.py"))
LS = importlib.util.module_from_spec(spec); spec.loader.exec_module(LS)

def set_hips(pA, pB):
    LS.HIPS = {"A": LS.hip(pA), "B": LS.hip(pB)}

def leg_detail(samples, az_deg, g, W, a, b, clear):
    """roll-yoke leg (legs_sweep kind 'roll') with lever arms, joint angles and tibia direction [calc, as V2 refine]."""
    hr, hz = LS.HIPS[g]
    zf = -(RS + clear)
    u = np.array([math.cos(math.radians(az_deg)), math.sin(math.radians(az_deg))]); v = np.array([-u[1], u[0]])
    dz_pin = zf + LS.BARREL - hz
    o = dict(hip=(0, None), knee=(0, None), lat=(0, None), q1=[999, -999], q2=[999, -999], roll=[999, -999], reach=True, cos_tib_min=9.0)
    for (x, y, f) in samples:
        p = np.array([x, y]) - hr * u
        rad, tan = float(p @ u), float(p @ v)
        F = f * W
        lat_ang = math.degrees(math.atan2(tan, -dz_pin)); dzz = -math.hypot(tan, dz_pin)
        s = LS.ik2(rad, dzz, a, b)
        if s is None:
            o["reach"] = False; continue
        q1, q2, kx = s
        hip_t = F * rad * math.cos(math.radians(lat_ang))
        knee_t = F * (rad - kx)
        lat_t = F * abs(tan) + LS.LAT_MU * F * abs(dz_pin)
        for key, val, lev in (("hip", abs(hip_t), rad), ("knee", abs(knee_t), rad - kx), ("lat", lat_t, abs(tan))):
            if val > o[key][0]:
                o[key] = (val, dict(F=F, lever=lev, q1=math.degrees(q1), q2=math.degrees(q2), roll=lat_ang))
        o["q1"] = [min(o["q1"][0], math.degrees(q1)), max(o["q1"][1], math.degrees(q1))]
        o["q2"] = [min(o["q2"][0], math.degrees(q2)), max(o["q2"][1], math.degrees(q2))]
        o["roll"] = [min(o["roll"][0], lat_ang), max(o["roll"][1], lat_ang)]
        o["cos_tib_min"] = min(o["cos_tib_min"], math.cos(q1 + q2))
    return o

_TRI = {}
def tripod2(rfA, rfB, S, beta=0.5):
    """legs_sweep.tripod_hex with a foot radius per tripod (A feet at 30/150/270, B at 90/210/330 deg) [calc]."""
    key = (rfA, rfB, S, beta)
    if key in _TRI:
        return _TRI[key]
    az = {f"A{i}": 120 * i + 30 for i in range(3)}; az.update({f"B{i}": 120 * i + 90 for i in range(3)})
    nom = {k: np.array([(rfA if k[0] == "A" else rfB) * math.cos(math.radians(a)), (rfA if k[0] == "A" else rfB) * math.sin(math.radians(a))])
           for k, a in az.items()}
    mins, fmax, samples = 1e9, 0, {k: [] for k in az}
    for t in np.linspace(0, 1, 120, endpoint=False):
        feet, names = [], []
        for k in az:
            ph = (t - (0.0 if k[0] == "A" else 0.5)) % 1.0
            if ph < beta:
                feet.append([nom[k][0] + S / 2 - S * ph / beta, nom[k][1]]); names.append(k)
        mins = min(mins, LS.margin_poly(feet)); f = LS.loads(feet, (0, 0), 1.0); fmax = max(fmax, f.max())
        for k, p, fi in zip(names, feet, f):
            samples[k].append((p[0], p[1], fi))
    _TRI[key] = dict(margin=mins, fmax=fmax, samples=samples, az=az, nom=nom)
    return _TRI[key]

HIP_G, ROLL_G, KNEE_G, GEAR_ETA = 2.5, 3.0, 2.0, 0.95     # printed spur (hip, roll), GT2 belt (knee) [design]; eta [guessed]
A_FEM = L0 + S1                                          # hip pin -> knee pin [calc]
HIP_SPAN_MAX = 350.0                                     # usable servo degrees of the 360 deg position range [guessed]
def legs_eval(pA, pB, sA, W, rfA, rfB, clear, S, modeA, modeB, hip_mot="STS3215"):
    set_hips(pA, pB); LS.Z_FLOOR = -(RS + clear)
    tib = {"A": tibia(sA, modeA), "B": tibia(SB, modeB)}
    tri = tripod2(rfA, rfB, S)
    legs = {k: leg_detail(tri["samples"][k], az, k[0], W, A_FEM, tib[k[0]][0], clear) for k, az in tri["az"].items()}
    worst = {k: max((l[k] for l in legs.values()), key=lambda x: x[0]) for k in ("hip", "knee", "lat")}
    srv = {f"hip pitch ({HIP_G}:1)": worst["hip"][0] / HIP_G / GEAR_ETA, f"hip roll ({ROLL_G:.0f}:1)": worst["lat"][0] / ROLL_G / GEAR_ETA,
           f"knee ({KNEE_G:.0f}:1 belt)": worst["knee"][0] / KNEE_G / GEAR_ETA}
    ratio = {k: x / MOT[hip_mot if k.startswith("hip pitch") else "STS3215"]["cont"] for k, x in srv.items()}
    reach = all(l["reach"] for l in legs.values())
    out = dict(tri=tri, legs=legs, worst=worst, srv=srv, ratio=ratio, margin=tri["margin"] - 0.0015, reach=reach, tib=tib,
               cos_tib=min(l["cos_tib_min"] for l in legs.values()), wr=max(ratio.values()))
    if not reach:
        out.update(knee=999, least=99, hip_span=999, roll_span=999, lift=None); return out
    rf = {"A": rfA, "B": rfB}; kn, le, lift = {}, {}, {}
    for g in ("A", "B"):
        q2min = min(l["q2"][0] for k, l in legs.items() if k[0] == g); q2max = max(l["q2"][1] for k, l in legs.items() if k[0] == g)
        lift[g] = LS.foot_lift(g, rf[g] - LS.HIPS[g][0], A_FEM, tib[g][0], lift=0.030)
        kn[g] = abs(q2min) - tib[g][1] + (abs(lift[g][1]) if lift[g] else 99)
        le[g] = q2max + tib[g][1]
    q1lo = min(l["q1"][0] for l in legs.values())
    stow = max(p + math.degrees((L0 + S1 / 2) / RS) for p in (pA, pB))
    rolls = [min(l["roll"][0] for l in legs.values()), max(l["roll"][1] for l in legs.values())]
    out.update(knee=max(kn.values()), knee_g=kn, least=max(le.values()), hip_span=stow - min(q1lo, 0.0), roll_span=rolls[1] - rolls[0],
               rolls=rolls, lift=lift, q1=[q1lo, max(l["q1"][1] for l in legs.values())])
    return out

def c2pts(m, w):
    return 4 * min(1, max(0, m * 1e3 / 80)) + (3.0 if w <= 0.8 else 3.0 * min(1, max(0, (1.5 - w) / 0.7))) + 3.0

def leg_ok(x):
    return (x["reach"] and x["wr"] <= 0.85 and x["knee"] <= KNEE_MAX and x["least"] <= -2 and HIP_G * x["hip_span"] <= HIP_SPAN_MAX
            and x["roll_span"] <= 80)

# =============================================================== 4. build one configuration
def build(c, sA, pA, pB, dk, c1=None, hip_mot="STS3215"):
    arms = {"A": arm_def(c, sA, c1), "B": arm_def(c, SB, c1)}
    ms = {g: arm_masses(arms[g]) for g in arms}
    m_arm = {g: sum(ms[g]) + M_ROOT + MOT[hip_mot]["m"] - MOT["STS3215"]["m"] for g in arms}
    core = CORE_REPO - 2 * DRIVE["D0 RO80 KV105 hub, direct, 8S"]["m"] + 2 * DRIVE[dk]["m"]
    M = core + 3 * m_arm["A"] + 3 * m_arm["B"] + M_SHELL
    gA, gB = rotor_geom(arms["A"], pA), rotor_geom(arms["B"], pB)
    return dict(arms=arms, ms=ms, m_arm=m_arm, core=core, M=M, gA=gA, gB=gB, c=c, c1=c if c1 is None else c1, sA=sA, pA=pA, pB=pB, dk=dk, hip_mot=hip_mot)

ROUGH = json.load(open(os.path.join(HERE, "rough.json")))
_r = [(0.055, 0.060, 0.028, 1), (0.042, 0.060, 0.0155, 1), (0.042, 0.060, 0.0155, 1), (0.042, 0.060, 0.0155, 0)]
RG = {"A": rotor_geom(_r, 54.0), "B": rotor_geom(_r, 75.0)}
CD_REF = calibrate(RG["A"], RG["B"], ROUGH["M"])
P("\n== CALIBRATION")
chk = rotor_perf(RG["A"], ROUGH["M"] * G / 2, CL_REF, CD_REF)
P(f"Cd_ref {CD_REF:.4f}: rough geometry (chord 60, 28 / 15.5 mm, polars 54 / 75), equal split, Cl {CL_REF}, M {ROUGH['M']:.3f} kg reproduces the study "
  f"method at FM {FM_REF} (rough t/c {(RG['A']['tc']+RG['B']['tc'])/2:.3f}); rotor A {chk['rpm']:.0f} rpm (rough 2319), profile {chk['P0']/chk['P']*100:.0f} % [calc]")
P("FM by t/c follows the study rule (0.45 / 0.40 / 0.33 at t/c <= 0.24 / <= 0.30 / above) through Cd; the cited low-Re plate value 0.42 is run as a case [calc]")

def hover_numbers(cfg, tr, hold_W):
    T = cfg["M"] * G
    Pideal = T ** 1.5 / math.sqrt(2 * RHO * (cfg["gA"]["A"] + cfg["gB"]["A"]) / 2)
    bus = tr["P"] / ETA + P_FIX + hold_W
    return dict(FM_eff=K_COAX * Pideal / tr["P"], bus=bus, t=E_WH * 60 / bus, t_main=E_WH * 60 / (tr["P"] / ETA + P_FIX), Pideal=Pideal)

def c1_score(t, qr):
    s = 10 * min(1, max(0, (t - 1.5) / 2.0))
    return 0.0 if qr > 1.0 else (min(s, 3.0) if qr > 0.9 else s)

def evaluate(cfg, fm_mode="rule", step=0.01, need_tm=True, cone=None):
    """trim, then take the lowest-power trim that keeps the A/B gap, the tip-strike angle and (need_tm) the thrust margin [calc]."""
    if fm_mode == "rule":
        cdA, cdB = cd_for_fm(CD_REF, fm_rule(cfg["gA"]["tc"])), cd_for_fm(CD_REF, fm_rule(cfg["gB"]["tc"]))
    else:
        cdA = cdB = cd_for_fm(CD_REF, fm_mode)
    cands = trim_cands(cfg["gA"], cfg["gB"], cfg["M"], cdA, cdB, step)
    pick_, flags = None, []
    for level in (("gap", "strike", "tm"), ("gap", "strike"), ()):
        for tr in cands:
            lim = drive_limits(cfg["dk"], max(tr["A"]["rpm"], tr["B"]["rpm"]))
            tm = lim["Qlim"] / tr["Q"]
            if "tm" in level and need_tm and tm < TM_MIN:
                continue
            thA = theta75(tr["A"]["cl"], tr["A"]["T"], cfg["gA"]["R"], tr["A"]["om"]); thB = theta75(tr["B"]["cl"], tr["B"]["T"], cfg["gB"]["R"], tr["B"]["om"])
            ok_cone = None
            for cn in (CONES if cone is None else [cone]):
                gp, _ = blade_gap(cfg["gA"], cfg["gB"], thA + 4, thB + 4, cn[0], cn[1])
                sk = min(strike_deg(cfg["gA"], cn[0], thA), strike_deg(cfg["gB"], cn[1], thB))
                if ("gap" not in level or gp >= GAP_MIN) and ("strike" not in level or sk >= STRIKE_MIN):
                    ok_cone = (cn, gp, sk); break
            if ok_cone:
                pick_ = (tr, lim, tm, thA, thB, ok_cone); break
        if pick_:
            flags = [f for f in ("gap", "strike", "tm") if f not in level]
            break
    tr, lim, tm, thA, thB, (cn, gp, sk) = pick_
    hold = rotor_hold_W(0.65)
    h = hover_numbers(cfg, tr, hold)
    return dict(tr=tr, qlim=lim["Qlim"], qr=tr["Q"] / lim["Qlim"], tm=tm, h=h, hold=hold, lA=lim, cd=(cdA, cdB), thA=thA, thB=thB,
                cone=cn, gap=gp, strike=sk, flags=flags, C1=c1_score(h["t"], tr["Q"] / lim["Qlim"]), P_free=cands[0]["P"])

# =============================================================== 5. option sweep: stage 1 legs and geometry, stage 2 blade and drive
P("\n== STAGE 1: HIP POLARS AND A SEGMENT PITCH THAT LET THE TRIPOD WALK (W = 7.0 kg x g, stride 60 mm)")
P("A hinge polar pA moves down to open the A/B blade spacing; B hinge polar pB; A thin-segment pitch sA; per tripod foot radius rfA / rfB;")
P("belly clearance; tibia straight or pre-curled per group. Pass: reach, servo <= 0.85 rated, knee <= cap, least bend <= -2, hip servo <= 350 deg, roll span <= 80; hip-pitch motor STS3215 first, STS3250 if needed")
W1 = 7.0 * G
GEO = {}
for pA, pB, sA in itertools.product((54.0, 50.0, 46.0, 42.0), (72.0, 75.0, 78.0), (0.040, 0.050, 0.060)):
    best_ = None; n_ok = 0
    for hm in ("STS3215", "STS3250"):
        for rfA, rfB, clear, mA, mB in itertools.product((0.170, 0.190, 0.210, 0.230, 0.250), (0.170, 0.190, 0.210, 0.230, 0.250), (0.040, 0.060, 0.080),
                                                        ("straight", "curled"), ("straight", "curled")):
            x = legs_eval(pA, pB, sA, W1, rfA, rfB, clear, 0.060, mA, mB, hm)
            if not leg_ok(x):
                continue
            n_ok += 1
            key = (round(c2pts(x["margin"], x["wr"]), 2), -x["wr"])
            if best_ is None or key > best_[0]:
                best_ = (key, dict(rfA=rfA, rfB=rfB, clear=clear, mA=mA, mB=mB, margin=x["margin"], wr=x["wr"], knee=x["knee"], c2=key[0], hm=hm))
        if best_:
            break
    stA = stow_ok(pA, arm_def(0.08, sA)); stB = stow_ok(pB, arm_def(0.08, SB))
    GEO[(pA, pB, sA)] = dict(n_ok=n_ok, best=best_[1] if best_ else None, stowA=stA, stowB=stB)
    b_ = GEO[(pA, pB, sA)]["best"]
    P(f"pA {pA:.0f} pB {pB:.0f} sA {sA*1e3:.0f}: stow A {stA*1e3:.0f} B {stB*1e3:.0f} mm; leg rows passing {n_ok}" +
      (f"; best rfA {b_['rfA']*1e3:.0f} rfB {b_['rfB']*1e3:.0f} belly {b_['clear']*1e3:.0f} tibia {b_['mA']}/{b_['mB']}: margin {b_['margin']*1e3:.1f} mm, "
       f"servo {b_['wr']:.2f}, knee {b_['knee']:.0f} deg, C2 {b_['c2']:.2f}, hip motor {b_['hm']}" if b_ else "") + " [calc]")
GOOD = {k: v for k, v in GEO.items() if v["best"] and v["stowA"] >= 0.005 and v["stowB"] >= 0.005}
P(f"geometries with a walking stance and both stow margins >= 5 mm: {len(GOOD)} of {len(GEO)}")

P("\n== STAGE 2: BLADE CHORD, ROOT CHORD AND DRIVE on those geometries (trimmed coax: T_A + T_B = Mg, Q_A = Q_B, per-rotor collective;")
P(f"take the lowest-power trim with A/B gap >= {GAP_MIN*1e3:.0f} mm at hover pitch + 4 deg, tip strike >= {STRIKE_MIN:.0f} deg, thrust margin >= {TM_MIN}, cone pairs {CONES})")
rows = []
for (pA, pB, sA), gv in GOOD.items():
    for c, c1f, dk in itertools.product((0.070, 0.080, 0.090), ("same", 0.060), list(DRIVE)[1:]):
        c1 = c if c1f == "same" else c1f
        if sA >= c:
            continue
        cfg = build(c, sA, pA, pB, dk, c1, gv["best"]["hm"])
        sl, _, _ = slot_fit(pA, pB, cfg["arms"]["A"], cfg["arms"]["B"], c)
        if sl < 0:
            continue
        ev = evaluate(cfg, "rule", 0.025)
        r = dict(pA=pA, pB=pB, sA=sA, c=c, c1=c1, dk=dk, M=cfg["M"], t=ev["h"]["t"], Q=ev["tr"]["Q"], qlim=ev["qlim"], qr=ev["qr"], tm=ev["tm"],
                 C1=ev["C1"], flags=ev["flags"], cone=ev["cone"], gap=ev["gap"], strike=ev["strike"], thA=ev["thA"], thB=ev["thB"],
                 clA=ev["tr"]["A"]["cl"], clB=ev["tr"]["B"]["cl"], RA=cfg["gA"]["R"], RB=cfg["gB"]["R"], tc=(cfg["gA"]["tc"] + cfg["gB"]["tc"]) / 2,
                 slot=sl, legC2=gv["best"]["c2"], hm=gv["best"]["hm"], t_free=E_WH * 60 / (ev["P_free"] / ETA + P_FIX + ev["hold"]))
        r["score"] = 0.18 * r["C1"] + 0.18 * r["legC2"] if not r["flags"] else -1
        rows.append(r)
        P(f"pA {pA:.0f} pB {pB:.0f} sA {sA*1e3:.0f} c {c*1e3:.0f} root c {c1*1e3:.0f} {dk[:2]} | M {r['M']:.3f} | R {r['RA']*1e3:.0f}/{r['RB']*1e3:.0f} t/c {r['tc']:.3f} | "
          f"Cl {r['clA']:.2f}/{r['clB']:.2f} pitch {r['thA']:.1f}/{r['thB']:.1f} | Q {r['Q']:.2f}/{r['qlim']:.2f} TM {r['tm']:.2f} | hover {r['t']:.2f} min "
          f"(unconstrained trim {r['t_free']:.2f}) | cone {r['cone']} gap {r['gap']*1e3:.0f} mm strike {r['strike']:.1f} | C1 {r['C1']:.2f} legs C2 {r['legC2']:.2f}"
          f"{' | FAILS ' + ','.join(r['flags']) if r['flags'] else ''} [calc]")
okr = [r for r in rows if not r["flags"]]
P(f"\nrows meeting gap, strike and thrust margin: {len(okr)} of {len(rows)}")
best = max(okr, key=lambda r: (round(r["score"], 3), -r["M"])) if okr else max(rows, key=lambda r: (-len(r["flags"]), r["t"]))
P(f"PICK: pA {best['pA']:.0f}, pB {best['pB']:.0f}, sA {best['sA']*1e3:.0f} mm, chord {best['c']*1e3:.0f} (root {best['c1']*1e3:.0f}) mm, {best['dk']}, hip pitch {best['hm']} -> "
  f"hover {best['t']:.2f} min, TM {best['tm']:.2f} (sweep grid; final trim below), C1 {best['C1']:.2f}, legs C2 {best['legC2']:.2f}, M {best['M']:.3f} kg "
  f"[calc: max 0.18 C1 + 0.18 C2 among rows meeting every rule, then mass]")
for lab, pred in (("best single MN6007II per rotor (D1)", lambda r: r["dk"].startswith("D1") and not r["flags"]),
                  ("best D1 if the thrust-margin rule is dropped", lambda r: r["dk"].startswith("D1") and set(r["flags"]) <= {"tm"})):
    cand = [r for r in rows if pred(r)]
    if cand:
        b_ = max(cand, key=lambda r: (round(r["C1"], 2), -r["M"]))
        P(f"{lab}: pA {b_['pA']:.0f} pB {b_['pB']:.0f} sA {b_['sA']*1e3:.0f} c {b_['c']*1e3:.0f}/{b_['c1']*1e3:.0f}: hover {b_['t']:.2f} min, TM {b_['tm']:.2f}, "
          f"Q ratio {b_['qr']:.2f}, C1 {b_['C1']:.2f} [calc]")
    else:
        P(f"{lab}: none [calc]")
# the RO80 (rev6 drive) at the picked geometry
c0 = build(best["c"], best["sA"], best["pA"], best["pB"], "D0 RO80 KV105 hub, direct, 8S", best["c1"], best["hm"])
e0 = evaluate(c0, "rule", 0.025, need_tm=False)
P(f"RO80 (rev6 drive) at the picked geometry: M {c0['M']:.3f} kg, Q {e0['tr']['Q']:.2f} vs 3.6 N m -> {e0['qr']:.2f}, TM {e0['tm']:.2f}, hover {e0['h']['t']:.2f} min [calc]")

PA, PB, SA, C, C1C, DK, HM = best["pA"], best["pB"], best["sA"], best["c"], best["c1"], best["dk"], best["hm"]
cfg = build(C, SA, PA, PB, DK, C1C, HM)
M, T = cfg["M"], cfg["M"] * G
EV = evaluate(cfg, "rule", 0.01)
tr, QLIM, hv, CONE = EV["tr"], EV["qlim"], EV["h"], EV["cone"]
thA, thB = EV["thA"], EV["thB"]
set_hips(PA, PB)

# =============================================================== 6. mass budget
P("\n== MASS BUDGET (refined)")
P(f"core: repo 3.50 x 1.05 = {CORE_REPO:.3f} kg [repo] - 2 x RO80 0.352 [search-summary] + 2 x drive {DRIVE[DK]['m']:.3f} = {cfg['core']:.3f} kg [calc]")
for g in ("A", "B"):
    P(f"arm {g} (x3): segments {[round(x*1e3,1) for x in cfg['ms'][g]]} g + root group {M_ROOT*1e3:.0f} g + hip motor swap {(MOT[HM]['m']-MOT['STS3215']['m'])*1e3:+.1f} g = {cfg['m_arm'][g]*1e3:.0f} g "
      f"[calc: skin 1.2 mm x 1.45 PETG + 4 g hw + 1.5 g wire + motor + 8 g toggle per knuckle; knee belt 12 g; 6 V buck 3 g]")
P("root group per arm:", {k: round(v * 1e3) for k, v in ROOT.items()}, "[V2 refine list, guessed items]")
P("shell/body additions:", {k: round(v * 1e3, 1) for k, v in SHELL.items()}, f"sum {M_SHELL*1e3:.0f} g [guessed items unless tagged]")
P(f"M = {M:.3f} kg, W = {T:.1f} N [calc]  (rough {ROUGH['M']:.3f} kg)")
m_6arms = 3 * cfg["m_arm"]["A"] + 3 * cfg["m_arm"]["B"]
P(f"segments: seg 1 {S1*1e3:.0f} x {C1C*1e3:.0f} x {T1*1e3:.0f} mm, thin A {SA*1e3:.0f} / B {SB*1e3:.0f} x {C*1e3:.0f} x {TT*1e3:.1f} mm (pitch x width x thickness) [design]")
P(f"six arms {m_6arms:.3f} kg = {m_6arms/M*100:.0f} % of M; of which 30 joint motors {6*(2*0.055+0.055+0.020+0.0132):.3f} kg [calc]")

# =============================================================== 7. blade sizing and hover
P("\n== BLADE AND ROTOR (refined, trimmed)")
for g, gg, rr in (("A", cfg["gA"], tr["A"]), ("B", cfg["gB"], tr["B"])):
    vt = rr["om"] * gg["R"]; re75 = 0.75 * vt * gg["cbar"] / NU
    P(f"rotor {g}: hinge polar {gg['polar']:.0f}, r_root {gg['r0']*1e3:.1f} mm, R {gg['R']*1e3:.1f} mm, blade {1e3*(gg['R']-gg['r0']):.0f} mm, chord {C1C*1e3:.0f} (seg 1) / {C*1e3:.0f} mm (mean {gg['cbar']*1e3:.0f}), "
      f"3 blades, solidity {gg['sigma']:.3f}, t/c {gg['tc']:.3f} -> FM rule {fm_rule(gg['tc'])}; thrust {rr['T']:.1f} N; Cl {rr['cl']:.2f}; {rr['rpm']:.0f} rpm, "
      f"tip {vt:.1f} m/s (Mach {vt/343:.2f}), Re(0.75R) {re75/1e3:.0f}k; P {rr['P']:.0f} W (profile {rr['P0']/rr['P']*100:.0f} %); Q {rr['Q']:.2f} N m [calc]")
P(f"total shaft {tr['P']:.0f} W, FM_eff {hv['FM_eff']:.3f}; rotor-side hold {EV['hold']:.1f} W; bus {hv['bus']:.0f} W; hover {hv['t']:.2f} min on 60 Wh "
  f"(main pack only {hv['t_main']:.2f}) [calc]")
P(f"Q {tr['Q']:.2f} N m vs drive limit {QLIM:.2f} -> {tr['Q']/QLIM:.2f}; thrust margin (T at the torque limit, same Cl) {EV['tm']:.2f} W; T share A {tr['sA']:.3f} [calc]")
P(f"the lowest-power trim (Cl at the 0.65 cap) would give {E_WH*60/(EV['P_free']/ETA+P_FIX+EV['hold']):.2f} min but breaks the blade gap or the thrust margin;"
  f" the picked trim runs Cl {tr['A']['cl']:.2f}/{tr['B']['cl']:.2f} [calc]")
FMCASE = {}
for fmx in (FM_CITED, 0.40, 0.33):
    e2 = evaluate(cfg, fmx, 0.02, need_tm=False, cone=CONE)
    FMCASE[fmx] = e2
    P(f"  FM anchor {fmx} on both rotors: hover {e2['h']['t']:.2f} min, Q {e2['tr']['Q']:.2f} N m ({e2['qr']:.2f} of limit), TM {e2['tm']:.2f}, C1 {e2['C1']:.2f}"
      f"{' (fails ' + ','.join(e2['flags']) + ')' if e2['flags'] else ''} [calc, Cd scaled]")
# drive comparison at the picked geometry
P("\n== DRIVE (no slip ring: the rotor motors sit in the fixed body and drive the rotor hubs; rotor-side electronics run on rotor packs in flight)")
for dk in DRIVE:
    c2_ = build(C, SA, PA, PB, dk, C1C, HM); e2 = evaluate(c2_, "rule", 0.02, need_tm=False, cone=CONE)
    extra = ""
    if DRIVE[dk]["I"] is not None:
        Im = e2["tr"]["Q"] / (e2["lA"]["kt"] * e2["lA"]["ratio"] * DRIVE[dk]["eta"]) / DRIVE[dk]["n_mot"]
        Pm = e2["tr"]["A"]["P"] / DRIVE[dk]["n_mot"] / DRIVE[dk]["eta"]
        extra = f"; per motor at hover {Im:.1f} A of 44.2 A (180 s), {Pm:.0f} W of 1040 W (180 s) {SRC['MN6007II'][:16]}...]"
    P(f"{dk}: M {c2_['M']:.3f} kg, belt ratio {e2['lA']['ratio']}, Q limit {e2['qlim']:.2f} N m, Q {e2['tr']['Q']:.2f} -> {e2['qr']:.2f}, hover rpm / loaded no-load "
      f"{e2['lA']['use']:.2f}, hover {e2['h']['t']:.2f} min, TM {e2['tm']:.2f}, C1 {e2['C1']:.2f}{extra}. {DRIVE[dk]['note']} [calc]")
Q13 = tr["Q"] * 1.3
P(f"+30 % thrust (climb, gust): Q {Q13:.2f} N m vs limit {QLIM:.2f} -> {Q13/QLIM:.2f} [calc]")
I_bus = hv["bus"] / (8 * 3.5)
P(f"main pack: 8S, 60 Wh usable; hover bus {hv['bus']:.0f} W = {I_bus:.0f} A at 28 V; a 2.7 Ah 8S pack runs at {I_bus/2.7:.0f} C -> needs a >= 45 C rated pack [calc; C rating guessed]")
belt_F = tr["Q"] / (DRIVE[DK]["eta"] * EV["lA"]["ratio"]) / 0.0095 / DRIVE[DK]["n_mot"] if DRIVE[DK]["I"] else 0
P(f"belt: HTD 3M 15 mm, 20T motor pulley(s) (pitch r 9.5 mm), {20*EV['lA']['ratio']:.0f}T rotor pulley printed on the hub; tight-side pull {belt_F:.0f} N per motor at hover "
  f"[calc; belt rating not looked up]")

# =============================================================== 8. blade clearance and coning
P("\n== A/B BLADE CLEARANCE (box section c x t pitched about the span axis; A plane z {:.0f} mm, B {:.0f} mm, spacing {:.0f} mm)".format(
  -RS * math.cos(math.radians(PA)) * 1e3, -RS * math.cos(math.radians(PB)) * 1e3, RS * (math.cos(math.radians(PA)) - math.cos(math.radians(PB))) * 1e3))
P(f"hover collective at 0.75 R: A {thA:.1f} deg, B {thB:.1f} deg (Cl {tr['A']['cl']:.2f} / {tr['B']['cl']:.2f}) [calc]")
GAPS = {}
for cn in CONES:
    g0, r0_ = blade_gap(cfg["gA"], cfg["gB"], thA + 4, thB + 4, cn[0], cn[1])
    sk = (strike_deg(cfg["gA"], cn[0], thA), strike_deg(cfg["gB"], cn[1], thB))
    GAPS[cn] = (g0, sk)
    P(f"  cone A {cn[0]:+d} deg, B {cn[1]:+d} deg: least gap at hover pitch + 4 deg {g0*1e3:.1f} mm at r {r0_*1e3:.0f} mm; tip strike tilt A {sk[0]:.1f} / B {sk[1]:.1f} deg [calc]")
P(f"PICK cone A {CONE[0]:+d} / B {CONE[1]:+d} deg (the hip-pitch flight toggle sets it): gap {EV['gap']*1e3:.1f} mm (rule {GAP_MIN*1e3:.0f}), strike {EV['strike']:.1f} deg "
  f"(rule {STRIKE_MIN:.0f}) [calc]")
P(f"rough geometry for comparison (chord 60, A polar 54, pitch about 22 deg): gap {blade_gap(RG['A'], RG['B'], 26, 25.4, 0, 0)[0]*1e3:.0f} mm at 0 cone: the rough "
  f"variant's A and B blades would touch near the B root [calc]")
P(f"thrust cost of the cone: cos {max(abs(CONE[0]),abs(CONE[1]))} deg = {math.cos(math.radians(max(abs(CONE[0]),abs(CONE[1]))))*100:.2f} % (ignored) [calc]")

# =============================================================== 9. centrifugal and blade loads
P("\n== CENTRIFUGAL AND BLADE LOADS (hover; x1.30 at +30 % thrust)")
struct = {}
for g, rr in (("A", tr["A"]), ("B", tr["B"])):
    gg = cfg["g" + g]; om = rr["om"]
    F, F1, mot_g = 0.0, 0.0, []
    for i, ((a, b, c, t), m, sg) in enumerate(zip(gg["st"], cfg["ms"][g], cfg["arms"][g])):
        rm = (a + b) / 2; f = m * om ** 2 * rm
        F += f; F1 += f if i >= 1 else 0.0
        if sg[3]:
            mot_g.append((sg[3], round(om ** 2 * rm / G)))
    rr_h = gg["r0"] - L0
    F_feather = F + (MOT["STS3215"]["m"] + 0.030 + 0.035) * om ** 2 * rr_h
    I_ch = sum(m * (c ** 2 - t ** 2) / 12 for (a, b, c, t), m in zip(gg["st"], cfg["ms"][g]))
    th = math.radians(thA if g == "A" else thB)
    Mprop = om ** 2 * I_ch * math.sin(th) * math.cos(th)
    CM = 0.10        # |Cm c/4| of the thick cambered box [guessed, V2]
    Maero = sum(0.5 * RHO * om ** 2 * CM * c ** 2 * (b ** 3 - a ** 3) / 3 for a, b, c, t in gg["st"])
    M_flap = rr["T"] / NB * (gg["S4"] / gg["S3"] - gg["r0"])
    struct[g] = dict(F=F, F1=F1, F_feather=F_feather, mot_g=mot_g, Mprop=Mprop, Maero=Maero, M_flap=M_flap, I_ch=I_ch)
    P(f"rotor {g}: root pull {F:.0f} N (x1.3 {1.3*F:.0f}), knuckle-1 pull {F1:.0f} N, feather thrust bearing {F_feather:.0f} N vs 51100 C0 14 kN "
      f"[repo v2 pitch_mech] SF {14000/F_feather:.1f}; motor g-levels {mot_g}; flap moment at the root {M_flap:.2f} N m per blade (into the over-centre toggle); "
      f"propeller moment {Mprop:.2f} + aero {Maero:.2f} N m per blade [calc]")
Fmax = max(s["F"] for s in struct.values()); F1max = max(s["F1"] for s in struct.values())
LUG = {}
for nm, F_, d, tl in (("root pin d6 (304 dowel), lugs 2 x 12 mm", Fmax, 6.0, 24.0), ("knuckle-1 pin d5, lugs 2 x 10 mm", F1max, 5.0, 20.0),
                      ("knuckle-2/3 pin d4, lugs 2 x 8 mm", F1max * 0.7, 4.0, 16.0)):
    tau = F_ / (2 * math.pi * d ** 2 / 4); sb = F_ / (d * tl); LUG[nm] = sb
    P(f"  {nm}: shear {tau:.0f} MPa vs 0.6 x 205 = 123 [guessed 304 yield]; lug bearing {sb:.1f} MPa vs PETG 39 [repo v2 locks] [calc]")
P("  knuckle-2/3 pull taken as 0.7 x knuckle-1 [calc approx: outer three segments carry about 70 % of the arm CF]")
P("  lift bends the blade tips up (anti-curl): it loads the hand3-style back stops, not the knuckle servos; the toggles at the straight end hold"
  " the stops closed before spin-up [design, repo cephalo2 hand3 back stop]")

# =============================================================== 10. feather
P("\n== FEATHER (root roll STS3215 through a printed 3:1, 51100 + 2 radial bearings)")
for g in ("A", "B"):
    s = struct[g]
    s["tau_feather"] = (s["Mprop"] + s["Maero"]) / ROLL_G / 0.90
    P(f"rotor {g}: hold {s['Mprop']+s['Maero']:.2f} N m per blade -> servo {s['tau_feather']:.2f} N m = {s['tau_feather']/MOT['STS3215']['cont']:.2f} x rated, "
      f"{s['tau_feather']/MOT['STS3215']['stall']:.2f} x stall [calc]")
EV["hold"] = rotor_hold_W(max(struct[g]["tau_feather"] for g in struct))
hv = hover_numbers(cfg, tr, EV["hold"])
P(f"rotor-side hold with these feather loads: {EV['hold']:.1f} W -> hover {hv['t']:.2f} min [calc]")
err = dict(encoder=0.088 / ROLL_G, deadband=2 * 0.088 / ROLL_G, servo_comp=0.3 / ROLL_G, gear_flex=0.10, bench_trim=0.15)
err_rss = math.sqrt(sum(x ** 2 for x in err.values())); err_sum = sum(err.values())
P(f"blade-to-blade pitch error budget (deg): {{{', '.join(f'{k} {v:.3f}' for k, v in err.items())}}} -> RSS {err_rss:.2f}, sum {err_sum:.2f} [calc, V2 items]")
P("prop and Cm moments push every blade toward flat pitch, so the 3:1 backlash sits on one flank: a fixed offset trimmed on the bench [calc sign]")
STOP = 8.0
P(f"CF min-pitch pawl at {STOP} deg (75 % R geometric) on each root: a feather brown-out leaves about {(STOP+3.9)/(thA+3.9)*100:.0f} % of hover lift slope -> "
  f"fast descent, not a flip (linear in angle of attack, inflow ignored) [calc approx]")
dQdth = {}
for g in ("A", "B"):
    gg = cfg["g" + g]; rr = tr[g]
    p1 = rotor_perf(gg, rr["T"], rr["cl"] + 0.02, EV["cd"][0 if g == "A" else 1])
    dQdth[g] = (p1["Q"] - rr["Q"]) / 0.02 * 0.0384 * 0.5
P(f"yaw by differential collective: dQ/dtheta A {dQdth['A']:.3f}, B {dQdth['B']:.3f} N m/deg at constant thrust (Cl slope 0.0384/deg x 0.5 inflow feedback) [calc]")
P(f"yaw by differential rpm: +1 % rpm on one rotor -> +{tr['Q']*0.02:.3f} N m and +2 % of its thrust [calc]")

# =============================================================== 11. flight control
P("\n== FLIGHT CONTROL (2-axis Cardan chassis gimbal under the mast)")
m_c, Lc, dl = 1.2, 0.100, 15.0     # chassis mass, lever, tilt [repo v2 option 5, guessed]
auth = m_c * G * Lc * math.sin(math.radians(dl))
p1 = 0.27 * (2 / 3) * err_sum      # 0.27 N m/deg for a 2-blade rotor [repo]; one blade of three carries 2/3 the thrust of one of two [calc]
Vg = 3.0
Mg = {}
for g in ("A", "B"):
    gg = cfg["g" + g]; rr = tr[g]
    Mg[g] = NB * 0.5 * RHO * gg["cbar"] * rr["cl"] * rr["om"] * Vg * (gg["R"] ** 3 - gg["r0"] ** 3) / 3 * 0.5   # 1/rev average of a 3-blade rotor = Nb/2 x one-blade peak [calc]
res_g = abs(Mg["A"] - Mg["B"])
drag_g = 0.5 * RHO * Vg ** 2 * 0.5 * math.pi * RS ** 2 * 0.06
mis = 0.10 * Mg["A"]
I_rot = {g: NB * sum(m * ((a + b) / 2) ** 2 for (a, b, c, t), m in zip(cfg["g" + g]["st"], cfg["ms"][g])) + NB * M_ROOT * (cfg["g" + g]["r0"] - L0) ** 2
         + (0.20 if g == "A" else 0.15) * RS ** 2 * 0.6 for g in ("A", "B")}
H = {g: I_rot[g] * tr[g]["om"] for g in I_rot}; Hnet = abs(H["A"] - H["B"])
need = 0.10 + mis + drag_g
P(f"authority {auth:.3f} N m per axis ({m_c} kg x {Lc*1e3:.0f} mm x sin {dl}); gimbal servo hold {auth:.2f} N m = {auth/MOT['STS3215']['cont']:.2f} x rated [calc]")
P(f"steady CG error 0.10 N m (= {0.1/T*1e3:.1f} mm at {T:.0f} N) -> {0.1/auth*100:.0f} % of authority [calc]")
P(f"1P from blade pitch scatter: {p1:.3f} N m at {tr['A']['rpm']/60:.0f}/{tr['B']['rpm']/60:.0f} Hz (vibration; 3P is the main hub frequency of a 3-blade rotor) [calc]")
P(f"3 m/s edgewise gust: rotor moment A {Mg['A']:.2f}, B {Mg['B']:.2f} N m; counter-rotation leaves {res_g:.3f} N m; body drag {drag_g:.3f} N m; "
  f"with a 10 % A/B mismatch {mis:.3f} N m [calc; rigid rotor, inflow gradient NOT modelled]")
P(f"CG 0.10 + gust (10 % mismatch) + drag = {need:.3f} N m vs {auth:.3f} -> margin {auth/need:.2f}x; linear gust limit {Vg*(auth-0.10)/(mis+drag_g):.1f} m/s [calc]")
P(f"rotor inertia A {I_rot['A']:.3f}, B {I_rot['B']:.3f} kg m2; H A {H['A']:.1f}, B {H['B']:.1f}, net {Hnet:.1f} N m s; full authority precesses the net "
  f"momentum at {auth/max(Hnet,1e-6):.2f} rad/s: feed-forward the cross axis [calc]")
P("yaw: differential collective (fast, rotor radio link) + differential rpm (FOC); thrust: collective + rpm [design]")

# take-off on the fixed pole foot
CG_Z = -0.060; FOOT_R, FOOT_P = 0.025, 0.003
h_cg = RS + FOOT_P + CG_Z
strike = {}
for g, beta_c in (("A", CONE[0]), ("B", CONE[1])):
    gg = cfg["g" + g]
    z_root = -RS * math.cos(math.radians(gg["polar"])); rh = gg["r0"] - L0
    x_t = rh + (gg["R"] - rh) * math.cos(math.radians(beta_c)); z_t = z_root + (gg["R"] - rh) * math.sin(math.radians(beta_c))
    th_ = math.radians(thA if g == "A" else thB)
    z_t -= 0.5 * (gg["st"][-1][2] * math.sin(th_) + TT * math.cos(th_))   # lower trailing corner [calc]
    zf = -(RS + FOOT_P)
    strike[g] = math.degrees(math.atan2(z_t - zf, x_t - FOOT_R))
P(f"\nTAKE-OFF / LANDING on the fixed pole foot (TPU ring r {FOOT_R*1e3:.0f} mm on the mast end): CG {h_cg*1e3:.0f} mm above the floor; foot tip angle "
  f"{math.degrees(math.atan(FOOT_R/h_cg)):.1f} deg; static hold {M*G*FOOT_R:.2f} N m; blade-tip floor strike if tilted past A {strike['A']:.1f} / B {strike['B']:.1f} deg [calc]")
LANDC = {}
for lab, v_, s_ in (("normal 0.5 m/s", 0.5, 0.008), ("hard 1.5 m/s", 1.5, 0.008), ("motor cut 1 m drop", math.sqrt(2 * G), 0.008)):
    a_ = v_ ** 2 / (2 * s_)
    m_rA = 0.20 + NB * cfg["m_arm"]["A"]
    LANDC[lab] = dict(g=a_ / G, F=M * a_, rotorA=m_rA * a_)
    P(f"landing {lab}: {a_/G:.1f} g, foot -> mast {M*a_:.0f} N; rotor A ({m_rA:.2f} kg) axial into its mast bearing {m_rA*a_:.0f} N; "
      f"arm root flap moment {cfg['m_arm']['A']*a_*0.10:.1f} N m per arm into the root toggle [calc, 8 mm TPU crush guessed]")
P("landing never loads the Hirth: the rotors still turn on their bearings at touch-down; the lock engages after spin-down [design]")

# =============================================================== 13. legs: tripod, refined at the final mass
P("\n== LEGS (3 driven stance DOF per leg: hip roll = feather yoke, hip pitch, knee; alternating tripod, refined lever arms)")
for g, s_ in (("A", SA), ("B", SB)):
    bS, _ = tibia(s_, "straight"); bC, dC = tibia(s_, "curled")
    P(f"tibia {g}: straight {bS*1e3:.0f} mm; pre-curled (K2, K3 on their curled-end toggles = the ball pose) {bC*1e3:.0f} mm, turned {dC:.1f} deg; femur (hip pin -> knee pin) "
      f"{A_FEM*1e3:.0f} mm [calc]")
LEGSW = []
for rfA, rfB, clear, S_, mA, mB in itertools.product((0.180, 0.190, 0.200, 0.210, 0.220, 0.230, 0.240), (0.180, 0.190, 0.200, 0.210, 0.220, 0.230, 0.240),
                                                    (0.040, 0.050, 0.060, 0.070, 0.080), (0.060, 0.080), ("straight", "curled"), ("straight", "curled")):
    x = legs_eval(PA, PB, SA, T, rfA, rfB, clear, S_, mA, mB, HM)
    LEGSW.append(dict(rfA=rfA, rfB=rfB, clear=clear, S=S_, mA=mA, mB=mB, ok=leg_ok(x), margin=x["margin"], wr=x["wr"], knee=x["knee"],
                      least=x["least"], hip_span=x["hip_span"], roll_span=x["roll_span"], c2=c2pts(x["margin"], x["wr"])))
okL = [x for x in LEGSW if x["ok"]]
P(f"stance sweep at M {M:.3f} kg: rfA, rfB 180-240, belly 40-80, stride 60/80, tibia straight/curled per group: {len(okL)} of {len(LEGSW)} rows pass "
  f"(reach, servo <= 0.85 rated, knee <= {KNEE_MAX} deg, least bend <= -2, hip servo <= {HIP_SPAN_MAX:.0f} deg, roll span <= 80) [calc]")
for S_ in (0.060, 0.080):
    sub = [x for x in okL if x["S"] == S_]
    if sub:
        b_ = max(sub, key=lambda x: (round(x["c2"], 2), -x["wr"]))
        P(f"  best at stride {S_*1e3:.0f}: rfA {b_['rfA']*1e3:.0f} rfB {b_['rfB']*1e3:.0f} belly {b_['clear']*1e3:.0f} tibia {b_['mA']}/{b_['mB']}: margin {b_['margin']*1e3:.1f} mm, "
          f"servo {b_['wr']:.2f}, knee {b_['knee']:.0f}, C2 {b_['c2']:.2f} [calc]")
if not okL:
    okL = [min([x for x in LEGSW if x["knee"] < 900], key=lambda x: (x["knee"] - KNEE_MAX if x["knee"] > KNEE_MAX else 0, x["wr"]))]
    P("  none pass: taking the closest row")
pickL = max(okL, key=lambda x: (round(x["c2"], 1), x["S"], -x["wr"]))
RFA, RFB, CLEAR, STRIDE, MA, MB = pickL["rfA"], pickL["rfB"], pickL["clear"], pickL["S"], pickL["mA"], pickL["mB"]
L = legs_eval(PA, PB, SA, T, RFA, RFB, CLEAR, STRIDE, MA, MB, HM)
LS.Z_FLOOR = -(RS + CLEAR)
wv = LS.wave(6, min(RFA, RFB), STRIDE, 5 / 6)
P(f"PICK rfA {RFA*1e3:.0f} / rfB {RFB*1e3:.0f} mm, belly {CLEAR*1e3:.0f} mm, stride {STRIDE*1e3:.0f} mm, tibia A {MA} / B {MB}: tripod margin {L['margin']*1e3:.1f} mm "
  f"(after 1.5 mm CG tol), peak foot {L['tri']['fmax']*T:.1f} N ({L['tri']['fmax']:.3f} W); 5-feet-down wave gait at rf {min(RFA,RFB)*1e3:.0f}: margin "
  f"{(wv['margin']-0.0015)*1e3:.1f} mm [calc]")
for k in ("hip", "knee", "lat"):
    v, d = L["worst"][k]
    P(f"  worst {k}: joint {v:.2f} N m = foot {d['F']:.1f} N x lever {d['lever']*1e3:.0f} mm (pose hip {d['q1']:.0f}, knee {d['q2']:.0f}, roll {d['roll']:.0f} deg) [calc]")
P(f"  hip pitch motor {HM} (rated {MOT[HM]['cont']:.2f} N m); servo torque (N m) and x rated:", {k: (round(float(v), 2), round(float(L['ratio'][k]), 2)) for k, v in L["srv"].items()}, "[calc, gear eta 0.95]")
P(f"  three legs carry the robot in each tripod phase: per-leg hip pitch servo {L['srv'][f'hip pitch ({HIP_G}:1)']:.2f} N m on a {L['worst']['hip'][1]['lever']*1e3:.0f} mm "
  f"lever, knee {L['srv'][f'knee ({KNEE_G:.0f}:1 belt)']:.2f}, roll {L['srv'][f'hip roll ({ROLL_G:.0f}:1)']:.2f} N m [calc]")
lean = max(0.0, -L["cos_tib"]) * 0.100
M_k2 = L["tri"]["fmax"] * T * lean
P(f"  distal knuckles: min cos(tibia) {L['cos_tib']:.2f}; foot-inboard curl moment at K2 up to {M_k2:.2f} N m -> K2/K3 stand on toggles (dead-centre crank-rockers) "
  f"at either end of their travel, servo sees about {M_k2*math.sin(math.radians(3))*0.5:.3f} N m; without the toggle {M_k2/MOT['STS3032']['stall']:.1f} x STS3032 stall [calc]")
stowq1 = {g: (PA if g == "A" else PB) + math.degrees((L0 + S1 / 2) / RS) for g in ("A", "B")}
P(f"  hip pitch (femur elevation): stance {L['q1'][0]:.0f} to {L['q1'][1]:.0f} deg; +30 mm lift adds (hip, knee) {L['lift']}; flight cone A {CONE[0]:+d} / B {CONE[1]:+d}; "
  f"stow A {stowq1['A']:.0f} / B {stowq1['B']:.0f} -> joint span {L['hip_span']:.0f} deg x {HIP_G} = {HIP_G*L['hip_span']:.0f} deg of the servo's 360 [calc]")
P(f"  knee: needs {L['knee']:.0f} deg in the curl sense (A {L['knee_g']['A']:.0f}, B {L['knee_g']['B']:.0f}; stance + 30 mm lift, net of the pre-curl) vs {KNEE_MAX} cap; "
  f"x {KNEE_G:.0f} belt = {KNEE_G*L['knee']:.0f} deg servo; flight 0 on the back stop; stow curl {math.degrees((S1+SB)/2/RS):.0f} [calc]")
P(f"  hip roll: stance {L['rolls'][0]:.0f} to {L['rolls'][1]:.0f} deg; flight feather -4 to +{max(thA,thB)+6:.0f}; x {ROLL_G:.0f} = "
  f"{ROLL_G*(max(L['rolls'][1], max(thA,thB)+6) - min(L['rolls'][0], -4)):.0f} deg servo [calc]")
dz_typ = {g: abs(-(RS + CLEAR) + LS.BARREL - LS.HIPS[g][1]) for g in ("A", "B")}
P(f"  step: stride {STRIDE*1e3:.0f} mm; the A feet (30/150/270 deg) and B feet (90/210/330 deg) need up to {STRIDE*1e3:.0f} mm across their leg plane, which the roll "
  f"gives as {math.degrees(math.atan(STRIDE/2/dz_typ['B'])):.0f} deg at B (pin {dz_typ['B']*1e3:.0f} mm below the hip) and "
  f"{math.degrees(math.atan(STRIDE/2/dz_typ['A'])):.0f} deg at A ({dz_typ['A']*1e3:.0f} mm) [calc]")
tl = {g: max(HIP_G * abs(L["lift"][g][0]), KNEE_G * abs(L["lift"][g][1])) / 60 * S_PER_60 / SPEED_DERATE for g in ("A", "B")}
t_lift = max(tl.values())
t_roll = ROLL_G * L["roll_span"] * 0.6 / 60 * S_PER_60 / SPEED_DERATE
t_sw = max(2 * t_lift, t_roll) + 0.05
T_cyc = 2 * t_sw
v_walk = STRIDE / T_cyc
P(f"  swing: lift + lower {2*t_lift:.2f} s, roll return ({0.6*L['roll_span']:.0f} deg joint) {t_roll:.2f} s, overlapped -> swing {t_sw:.2f} s; tripod cycle "
  f"{T_cyc:.2f} s (duty 0.5); step {STRIDE*1e3:.0f} mm; speed {v_walk*1e3:.0f} mm/s ({v_walk*3.6:.2f} km/h) [calc, loaded speed 0.7 x no-load guessed]")
P(f"  turning in place: tangential foot moves of +-{STRIDE/2*1e3:.0f} mm at rf {min(RFA,RFB)*1e3:.0f} -> {math.degrees(STRIDE/min(RFA,RFB)):.0f} deg per cycle [calc]")
def five_leg(dead, beta):
    tri = L["tri"]; keys = [k for k in tri["az"] if k != dead]; nom = tri["nom"]; best_ = -9.0
    for perm in itertools.permutations(range(5)):
        off = {k: perm[i] / 5 for i, k in enumerate(keys)}; mins = 9.0
        for t in np.linspace(0, 1, 100, endpoint=False):
            feet = [[nom[k][0] + STRIDE / 2 - STRIDE * ((t - off[k]) % 1) / beta, nom[k][1]] for k in keys if (t - off[k]) % 1 < beta]
            mins = min(mins, LS.margin_poly(feet) if len(feet) >= 3 else -1)
            if mins < best_:
                break
        best_ = max(best_, mins)
    return best_
m5 = {b_: five_leg("B2", b_) for b_ in (0.8, 0.85, 0.9)}
P(f"  one leg dead (B2 held in stow), 5-leg ripple gait: margin by duty {({k: round(float(v-0.0015)*1e3, 1) for k, v in m5.items()})} mm [calc]; a dead knee alone: "
  f"lock that leg straight on its back stop and walk it as a 2-DOF strut (roll + hip pitch) [design]")
def static_stand(clear_):
    o = {}
    for g in ("A", "B"):
        hr, hz = LS.HIPS[g]; b_ = L["tib"][g][0]; rf_ = RFA if g == "A" else RFB
        s = LS.ik2(rf_ - hr, -(RS + clear_) + LS.BARREL - hz, A_FEM, b_)
        if s is None:
            o[g] = None; continue
        q1, q2, kx = s; F = T / 6
        o[g] = dict(hip=F * (rf_ - hr) / HIP_G / GEAR_ETA, knee=F * (rf_ - hr - kx) / KNEE_G / GEAR_ETA, q1=math.degrees(q1), q2=math.degrees(q2))
    return o
for clr in (0.004, 0.020, CLEAR):
    s6 = static_stand(clr)
    P(f"  6-foot stand-up at belly {clr*1e3:.0f} mm (W/6 per foot): " + ", ".join(
        f"{g}: " + ("no reach" if v is None else f"hip servo {v['hip']:.2f}, knee servo {v['knee']:.2f} N m (q1 {v['q1']:.0f}, q2 {v['q2']:.0f})") for g, v in s6.items()) + " [calc]")
P("  stow arcs: " + ", ".join(f"{g} {stow_ok(PA if g=='A' else PB, cfg['arms'][g])*1e3:.0f} mm" for g in ("A", "B")) +
  f"; slot spare width {slot_fit(PA, PB, cfg['arms']['A'], cfg['arms']['B'], C)[0]*1e3:.0f} mm at the tightest latitude [calc]")
RF = min(RFA, RFB)

# =============================================================== 14. locks
P("\n== LOCKS AND PARK")
r_d, N_t, fw, flank = 0.040, 24, 6.0, 15.0
Tcap = (N_t / 3) * ((2 * math.pi * r_d * 1000 / N_t) / 2 * fw * 0.5 * 39) * r_d
mu = 0.15
yaw_walk = 3 * 0.6 * (L["tri"]["fmax"] * T * 1.5) * RF / 3 * 2     # 3 feet x mu 0.6 x dyn foot, net 2/3 of the sum adds as torque [calc approx]
yaw_fall = 3 * 0.6 * (M * 12 * G / 6) * RF                        # 12 g leg drop shared by 6 feet, one rotor takes 3 [repo v2 locks 12 g]
sep = lambda Q: Q / r_d * math.tan(math.radians(flank) - math.atan(mu))
P(f"Hirth 24 T, r 40, face 6 mm, PETG: capacity {Tcap:.0f} N m [repo v2 locks model]; tripod walk yaw {yaw_walk:.1f} N m (SF {Tcap/yaw_walk:.0f}), "
  f"12 g drop on the feet {yaw_fall:.1f} N m (SF {Tcap/yaw_fall:.1f}) [calc]")
P(f"flank separation: walk {sep(yaw_walk):.0f} N, drop {sep(yaw_fall):.0f} N -> over-centre cam preload 60 N holds walking; a hard drop slips it (fuse) [calc, preload guessed]")
P(f"vertical leg load path: each tripod carries the full {T:.0f} N while the other swings -> cap A or band B -> its thin-section rotor bearing "
  f"-> mast; the Hirth carries only yaw [design]")
t_spin = {g: I_rot[g] * tr[g]["om"] / (tr["Q"] + QLIM) for g in I_rot}
P(f"spin-down: KE A {0.5*I_rot['A']*tr['A']['om']**2:.0f} J, B {0.5*I_rot['B']*tr['B']['om']**2:.0f} J; aero {tr['Q']:.1f} + regen {QLIM:.1f} N m -> about "
  f"{max(t_spin.values()):.1f} s [calc]")
P("index: 3 arms per rotor must meet their 3 body slots (and A meets the notches in band B): 3 valid park positions per rotor, 120 deg apart = "
  "every 8th tooth; FOC + encoder parks to +-7 deg, the Hirth flanks centre the rest [calc]")

# =============================================================== 15. per-joint motors, fit, wiring
P("\n== PER-JOINT MOTORS (5 per arm, 30 joint motors)")
def fit(mot, seg):
    Lm, Wm, Hm = MOT[mot]["dims"]; s, c, t, _ = seg
    return (f"through-thickness {Wm}+4 = {Wm+4:.1f} mm vs {t*1e3:.1f} {'OK' if Wm + 4 <= t * 1e3 + 0.05 else 'FAIL'}; length {Lm} vs pitch {s*1e3:.0f}; "
            f"shaft-axis {Hm}+8 horn vs width {c*1e3:.0f} {'OK' if Hm + 8 <= c * 1e3 else 'FAIL'}")
fA, fB = struct["A"], struct["B"]
JT = [("hip roll / feather", "STS3215", L["srv"][f"hip roll ({ROLL_G:.0f}:1)"], max(fA["tau_feather"], fB["tau_feather"]), "root yoke on the rotor shell"),
      ("hip pitch", HM, L["srv"][f"hip pitch ({HIP_G}:1)"], 0.0, "root yoke; flight flap load in the over-centre toggle"),
      ("knee K1", "STS3215", L["srv"][f"knee ({KNEE_G:.0f}:1 belt)"], 0.0, "seg 1, hip end, GT2 2:1 to the pin: " + fit("STS3215", cfg["arms"]["A"][0])),
      ("K2", "STS3032", 0.0, 0.0, "seg 2, distal end, direct: " + fit("STS3032", cfg["arms"]["B"][1])),
      ("K3", "SCS0009", 0.0, 0.0, "seg 3, distal end, direct: " + fit("SCS0009", cfg["arms"]["B"][2]))]
for nm, mot, st, fl, where in JT:
    m_ = MOT[mot]
    P(f"{nm}: {mot} ({m_['m']*1e3:.1f} g); stance {st:.2f} N m ({st/m_['cont']:.2f} x rated, {st/m_['stall']:.2f} x stall); flight hold {fl:.2f} N m; {where} [calc]")
stow_curl = 0.030 * 9.81 * 0.06 + 0.008
P(f"K2/K3 duty: stow curl and toe curl only, worst about {stow_curl:.3f} N m (30 g outer chain on 60 mm + friction) = {stow_curl/MOT['STS3032']['cont']:.2f} x "
  f"STS3032 rated, {stow_curl/MOT['SCS0009']['cont']:.2f} x SCS0009 rated (on the ground, arm horizontal) [calc approx]")
g_out = max(max(x[1] for x in s["mot_g"]) for s in struct.values())
P(f"motor g-levels in hover: A {fA['mot_g']}, B {fB['mot_g']}; worst {g_out} g on the outermost servo [calc]")
n50 = 6 if HM == "STS3250" else 0
n15 = 6 * 3 + 2 + 1 - n50; n32 = 6; n09 = 6
act = n15 + n50 + n32 + n09 + 2 * DRIVE[DK]["n_mot"]
P(f"motor count: {n15} STS3215 ({18-n50} leg, 2 gimbal, 1 Hirth) + {n50} STS3250 (hip pitch) + {n32} STS3032 + {n09} SCS0009 + {2*DRIVE[DK]['n_mot']} rotor motors = {act} actuators; joint motors 30 [calc]")
I_root = 3 * 2.7 + 1.2 * 0.5 + 0.8 * 0.5
P(f"bus per arm: 3-wire Feetech TTL bus (12 V, GND, data) daisy-chained through the root slip-free hinge and every knuckle; the 6 V buck in seg 2 feeds K2/K3 "
  f"(SCS0009 shares the half-duplex line, SCS protocol); worst arm current {I_root:.1f} A -> 20 AWG silicone to K1, 22 AWG beyond; 1.5-turn flex coil "
  f"beside each pin (bend r >= 6 mm) [calc, guessed wire rules]")
n_bus = 15
loop = ((4 + n_bus * 3) * 10 / 1e6 + n_bus * ((8 + 15) * 10 / 1e6 + 1e-4)) * 1e3
P(f"buses: one per rotor ({n_bus} servos each, all on the rotor) + body bus (gimbal x2, Hirth); 1 Mbps sync-write + status reads -> {loop:.1f} ms loop, "
  f"{1000/loop:.0f} Hz [calc, legs_sweep bus timing rule, guessed bytes]")
hold_r = EV["hold"] / 2
E_rotor = hold_r * (hv["t"] + 1.0) / 60
P(f"rotor-side flight power {hold_r:.1f} W per rotor; energy per flight (hover + 1 min spin) {E_rotor:.2f} Wh vs 2S 300 mAh 2.22 Wh x 0.8 x boost 0.88 "
  f"= {2.22*0.8*0.88:.2f} Wh [calc]")
I_walk = 3 * (3 * (0.1 + 2.6 * max(L['ratio'].values()) / 3)) + 6 * 0.1
P(f"pogo in leg mode: a stance tripod draws about {I_walk:.1f} A at 12 V on its rotor -> 16-way block, 6 x V+ and 6 x GND at about 2 A per pin, 2 data, 2 spare "
  f"[calc, 2 A per pin guessed]")
P(f"rotor pack at r 25 mm sees {tr['A']['om']**2*0.025/G:.0f} g (A) in flight: potted pouch in a printed pocket, tabs inboard [calc]")

# =============================================================== 16. BOM
P("\n== BOM (bought)")
nm_ = DRIVE[DK]["n_mot"]
BOM = [
 ("T-Motor MN6007II KV320", 2 * nm_, 95.0, "[guessed price; spec search-summary]") if not DK.startswith("D0") else ("CubeMars RO80 KV105 Hall", 2, 137.99, "[repo-web openelab]"),
 ("shelf FOC ESC (VESC-class) with SPI encoder input, 8S, >= 50 A", 2 * nm_, 110.0, "[guessed]"),
 ("AS5047P encoder board + diametric magnet", 2, 15.0, "[guessed]"),
 ("HTD 3M 15 mm belt + 20T aluminium pulley(s) + idler bearings", 2, 18.0 + 8.0 * (nm_ - 1), "[guessed]"),
 ("Feetech STS3215 12 V", n15, 22.00, "[repo-web Seeed buy-sheet]"),
 ("Feetech STS3250 12 V (hip pitch)", n50, 99.00, "[repo joint-study catalog / v2 legs_sweep, openelab search summary]"),
 ("Feetech STS3032 6 V", n32, 41.66, "[repo-web RobotShop]"),
 ("Feetech SCS0009 6 V", n09, 16.0, "[repo joint-study catalog, common-basis price]"),
 ("Waveshare bus servo adapter", 3, 4.99, "[repo-web buy-sheet]"),
 ("ESP32 dev board (2 rotor + 1 body)", 3, 8.0, "[guessed]"),
 ("2S 300 mAh LiPo (2 + 2 spare)", 4, 7.0, "[guessed]"),
 ("12 V 3 A boost module per rotor + spare", 3, 6.0, "[guessed]"),
 ("6 V 3 A mini buck per arm + spare", 7, 3.0, "[guessed]"),
 ("12 V 20 A buck (body pogo rail)", 1, 20.0, "[guessed]"),
 ("pogo pin connector pairs, 16-way", 2, 10.0, "[guessed]"),
 ("51100 thrust bearing", 6, 2.0, "[guessed]"),
 ("6800ZZ radial bearing", 12, 1.5, "[guessed]"),
 ("MR63/MR85-class knuckle bearings", 2 * 18 + 12, 0.6, "[guessed]"),
 ("flanged polymer bushes", 36, 0.5, "[guessed]"),
 ("GT2 6 mm belt + 15T/30T pulleys (knee)", 6, 4.0, "[guessed]"),
 ("steel dowel pins 4-6 mm assortment", 1, 15.0, "[guessed]"),
 ("ball spring plungers (detents)", 30, 0.8, "[guessed]"),
 ("main pack 8S 60 Wh usable class, >= 45 C", 2, 55.0, "[guessed]"),
 ("flight controller with IMU", 1, 40.0, "[guessed]"),
 ("rotor main bearings, thin-section 6806/6808 class", 4, 6.0, "[guessed]"),
 ("gimbal bearings 688ZZ", 4, 1.0, "[guessed]"),
 ("Hirth cam springs, push rod, hardware", 1, 8.0, "[guessed]"),
 ("TPU filament 0.5 kg (pole foot, toe pads)", 1, 20.0, "[guessed]"),
 ("fasteners + heat-set inserts kit", 1, 30.0, "[guessed]"),
 ("wire (20/22 AWG silicone), connectors", 1, 30.0, "[guessed]"),
 ("PETG filament 2 kg", 2, 20.0, "[guessed]"),
]
tot = 0.0; nb_ = 0
for name, q, u, tag in BOM:
    if q == 0:
        continue
    tot += q * u; nb_ += q
    P(f"  {q:3d} x {name}: {u:.2f} -> {q*u:.2f} USD {tag}")
P(f"bought BOM {tot:.0f} USD, {nb_} bought items; every item is a catalogue part, the rest is FDM PETG/TPU [calc]")
P("print fit: 300 mm sphere sections split in 2 per section (fits a 256 mm bed class printer [guessed bed]); arm segments <= 62 x 90 mm [design]")

# =============================================================== 17. full cycle
P("\n== FULL CYCLE (actuator, numbers, failure)")
t_ext = HIP_G * max(stowq1.values()) / 60 * S_PER_60 / SPEED_DERATE
t_up = max(I_rot[g] * tr[g]["om"] / (QLIM - 0.5 * tr["Q"]) for g in I_rot)
s6lo = static_stand(0.004)
step_ = SB * math.sin(math.radians(0.18)) * 1e3 + 0.3 + C / 2 * math.sin(math.radians(err_sum)) * 1e3
travel = RS * math.radians(2 * dl)
CYC = [
 ("1 ball, rest", "none powered: Hirth cam over-centre, knuckles on curled-end toggles + detents, feather detents at 0, pogo mated",
  f"closure step {step_:.2f} mm", "drop: Hirth flanks slip (fuse), index lost -> FOC re-index"),
 ("2 extend arms", f"6 hip-pitch {HM} (2.5:1) open the arms; K1-K3 servos drive their toggles to the straight end (back stops closed)",
  f"hip {max(stowq1.values()):.0f} deg joint in about {t_ext:.1f} s; arms reach flight pose with cone A {CONE[0]:+d} / B {CONE[1]:+d} deg",
  "a toggle short of dead centre lets a tip droop -> servo position + current check before unlock"),
 ("3 unlock", "Hirth STS3215 cam pulls both collars; pogo opens with them; rotor buses switch to the 2S packs + ESP32 radio",
  "cam stroke about 3 mm [guessed]", "radio link or rotor pack unhealthy -> abort, re-lock (pogo restores power)"),
 ("4 spin up", f"{2*nm_} MN6007II via belts, FOC, counter-rotating, torque-matched; feather -4 deg (zero thrust) then hover collective",
  f"about {t_up:.1f} s to {tr['A']['rpm']:.0f}/{tr['B']['rpm']:.0f} rpm; CF pawls set the {STOP:.0f} deg minimum; tips strike only past {min(strike.values()):.0f} deg tilt",
  "one ESC trips -> the other rotor's torque spins the body on its foot: both brake at once"),
 ("5 fly", "gimbal (2 STS3215) pitch/roll; differential collective + rpm for yaw; collective + rpm for thrust",
  f"authority {auth:.3f} N m vs CG 0.10 + gust {mis+drag_g:.3f}; hover {hv['t']:.2f} min; Q {tr['Q']:.2f}/{QLIM:.2f} N m",
  "feather brown-out -> pawls, fast descent; a gimbal servo loss = no attitude control (single point)"),
 ("6 land, spin down", "descend 0.5 m/s onto the fixed pole foot; collective to the pawl, regen brake; pawls drop out at low rpm",
  f"{LANDC['normal 0.5 m/s']['g']:.1f} g, {LANDC['normal 0.5 m/s']['F']:.0f} N into the mast; never through the Hirth",
  f"tilt > {min(strike.values()):.0f} deg at touch-down strikes a tip; a 1 m motor-cut drop is {LANDC['motor cut 1 m drop']['F']/1e3:.1f} kN (crash case)"),
 ("7 lock", "FOC parks each rotor at one of its 3 slot positions (+-7 deg), Hirth cam engages, flanks centre, pogo mates",
  f"stop in about {max(t_spin.values()):.1f} s", "tooth-on-tooth: cam stalls -> nudge 7 deg, retry"),
 ("8 legs down, stand", "feathers to 0 (roll joint now a leg joint), K2+K3 to their curled-end toggles, hip pitch down + knee curl until 6 feet touch, then lift",
  f"from the foot: hip servo {s6lo['A']['hip']:.2f} / {s6lo['B']['hip']:.2f} N m, knee {s6lo['A']['knee']:.2f} / {s6lo['B']['knee']:.2f} N m (A / B); to belly {CLEAR*1e3:.0f} mm",
  "6 feet over-constrain: level by servo current (a 0.5 mm height error unloads feet [repo rev6])"),
 ("9 walk", "3 driven joints per leg; alternating tripod (cap A tripod / band B tripod), wave gait with 5 feet down on rough ground",
  f"margin {L['margin']*1e3:.1f} mm (wave {(wv['margin']-0.0015)*1e3:.1f}), servos <= {max(L['ratio'].values()):.2f} x rated, {v_walk*1e3:.0f} mm/s",
  "a stumble puts landing moments into the knee and hip gears; one dead leg -> 5-leg ripple"),
 ("10 fold and clasp", "sit on the pole foot, lift legs, hip pitch to stow, knuckles to curled-end toggles, detents click",
  f"stow margins A {stow_ok(PA, cfg['arms']['A'])*1e3:.0f} / B {stow_ok(PB, cfg['arms']['B'])*1e3:.0f} mm; hip servo {HIP_G*L['hip_span']:.0f} of 360 deg",
  "B tip strikes the mast keep-out if the hinge stack-up eats the B margin"),
 ("11 roll", "gimbal bob tilts the chassis 15 deg in the locked ball", f"{auth:.3f} N m, about {travel*1e3:.0f} mm then it stops",
  "no continuous rolling: the bob turns with the shell (ball rolling stays one scored line)"),
]
for st_, a_, n_, f_ in CYC:
    P(f"{st_}: {a_}. Numbers: {n_}. Failure: {f_} [calc/design]")

# =============================================================== 18. scores (criteria rules of v2 scoring.py)
P("\n== SCORES (criteria rules of v2 scoring.py)")
C1 = c1_score(hv["t"], tr["Q"] / QLIM)
wr = max(L["ratio"].values())
C2 = c2pts(L["margin"], wr)
C3 = 5 * min(1, auth / 0.56) + 2 + (2 if p1 < 0.5 * auth else 0) + 1
C4 = max(0, 10 - max(0, math.floor((tot - 1200) / 300)) - (1 if act > 30 else 0))
held = [("feather", float(max(fA["tau_feather"], fB["tau_feather"]) / 2.94)), ("hip pitch", float(L["srv"][f"hip pitch ({HIP_G}:1)"] / MOT[HM]["stall"])),
        ("knee", float(L["srv"][f"knee ({KNEE_G:.0f}:1 belt)"] / 2.94)), ("roll", float(L["srv"][f"hip roll ({ROLL_G:.0f}:1)"] / 2.94))]
C5 = 10 - len([1 for n, x in held if 0.6 <= x <= 1.0]) - 2 * len([1 for n, x in held if x > 1.0]) - max(0, math.floor((g_out - 500) / 500))
lug_max = max(LUG.values())
C6 = 10 - (1 if Fmax > 2000 else 0) - (2 if lug_max > 39 else 0) - 1
C7 = 10
tau_roll = auth
slope = math.degrees(math.asin(tau_roll / (M * G * RS))) - math.degrees(0.01)
C8_rule = (5 if step_ <= 1.0 else 2) + 5 * min(1, max(0, slope / 5))
C8 = (5 if step_ <= 1.0 else 2) + 0.0
P(f"C1 {C1:.2f} (hover {hv['t']:.2f} min, Q ratio {tr['Q']/QLIM:.3f})")
P(f"C2 {C2:.2f} (margin {L['margin']*1e3:.1f} mm; worst servo {wr:.2f} x rated; 3 lateral-capable DOF)")
P(f"C3 {C3:.2f} (authority {auth:.3f}; collective yes; 1P {p1:.3f} < {0.5*auth:.3f}; no cup: fixed pole foot)")
P(f"C4 {C4} (BOM {tot:.0f} USD, {act} actuators)")
P(f"C5 {C5} (held ratios to stall {[(n, round(x, 2)) for n, x in held]}; outer motor {g_out} g; envelope passes at 29 / 16.5 mm)")
P(f"C6 {C6} (root pull {Fmax:.0f} N {'> 2 kN: -1' if Fmax > 2000 else 'ok'}; lug {lug_max:.1f} MPa; stumble moments into knee/hip gears: -1; no part over its rpm; landing on the foot)")
P(f"C7 {C7} (segments {S1*1e3:.0f} x {C*1e3:.0f} and {SB*1e3:.0f}/{SA*1e3:.0f} x {C*1e3:.0f} mm: all wider than long)")
P(f"C8 {C8:.2f} by the honest reading (closure step {step_:.2f} mm; the bob tilts the locked ball about {travel*1e3:.0f} mm then stops); criteria formula "
  f"{C8_rule:.2f} (slope {slope:.2f} deg)")
W_ = {"C1": 0.18, "C2": 0.18, "C3": 0.11, "C4": 0.15, "C5": 0.12, "C6": 0.12, "C7": 0.09, "C8": 0.05}
sc = dict(C1=C1, C2=C2, C3=C3, C4=C4, C5=C5, C6=C6, C7=C7, C8=C8)
total = sum(W_[k] * sc[k] for k in W_)
total_rule = total - W_["C8"] * C8 + W_["C8"] * C8_rule
P(f"weighted total {total:.2f} (criteria C8 formula {total_rule:.2f}); rough 6.55 [calc]")

# =============================================================== 19. changed from rough
P("\n== CHANGED FROM ROUGH")
RSc = ROUGH["scores"]
chg = [("mass kg", ROUGH["M"], M), ("hover min (60 Wh)", ROUGH["hover_min"], hv["t"]), ("FM (rule / eff)", ROUGH["FM"], hv["FM_eff"]),
       ("t/c mean", ROUGH["tc"], (cfg["gA"]["tc"] + cfg["gB"]["tc"]) / 2), ("rotor Q N m (worst/balanced)", max(ROUGH["Q"].values()), tr["Q"]),
       ("Q limit N m", 3.6, QLIM), ("Q ratio", max(ROUGH["QR"].values()), tr["Q"] / QLIM), ("rpm A", ROUGH["rpm"]["A"], tr["A"]["rpm"]),
       ("rpm B", ROUGH["rpm"]["B"], tr["B"]["rpm"]), ("chord mm", 60, C * 1e3), ("R_A mm", 317.4, cfg["gA"]["R"] * 1e3), ("R_B mm", 340.9, cfg["gB"]["R"] * 1e3),
       ("tripod margin mm", ROUGH["margin_mm"], L["margin"] * 1e3), ("hip pitch servo N m", ROUGH["hip_servo"], L["srv"][f"hip pitch ({HIP_G}:1)"]),
       ("worst stance servo x rated", max(ROUGH["ratios"].values()), wr), ("root pull N", ROUGH["root_pull"], Fmax),
       ("outer motor g", ROUGH["g_out"], g_out), ("BOM USD", ROUGH["bom"], tot), ("actuators", ROUGH["act"], act),
       ("C1", RSc["C1"], C1), ("C2", RSc["C2"], C2), ("C3", RSc["C3"], C3), ("C4", RSc["C4"], C4), ("C5", RSc["C5"], C5), ("C6", RSc["C6"], C6),
       ("C8", RSc["C8"], C8), ("weighted", ROUGH["weighted"], total)]
for n, a_, b_ in chg:
    P(f"  {n}: {a_:.3f} -> {b_:.3f}")

summary = dict(pick=dict(chord=C, sA=SA, polarA=PA, polarB=PB, drive=DK, cone=CONE, rf=RF, belly=CLEAR, stride=STRIDE, tibia=(MA, MB), rfA=RFA, rfB=RFB, chord_root=C1C),
               M=M, hover_min=hv["t"], hover_main_only=hv["t_main"], FM_eff=hv["FM_eff"], fm_cases={str(k): v["h"]["t"] for k, v in FMCASE.items()},
               fm_cases_qr={str(k): v["qr"] for k, v in FMCASE.items()},
               rpm={g: tr[g]["rpm"] for g in ("A", "B")}, cl={g: tr[g]["cl"] for g in ("A", "B")}, R={g: cfg["g" + g]["R"] for g in ("A", "B")},
               tip_speed={g: tr[g]["om"] * cfg["g" + g]["R"] for g in ("A", "B")}, tc={g: cfg["g" + g]["tc"] for g in ("A", "B")},
               Q=tr["Q"], Q_lim=QLIM, Q_ratio=tr["Q"] / QLIM, theta75={"A": thA, "B": thB}, blade_gap_mm=EV["gap"] * 1e3, strike_deg=EV["strike"],
               margin_mm=L["margin"] * 1e3, wave_margin_mm=(wv["margin"] - 0.0015) * 1e3, five_leg_margin_mm=(max(m5.values()) - 0.0015) * 1e3,
               servo=L["srv"], servo_ratio=L["ratio"], knee_need=L["knee"], knee_cap=KNEE_MAX, speed_mm_s=v_walk * 1e3,
               root_pull=Fmax, k1_pull=F1max, g_out=g_out, bom=tot, actuators=act, auth=auth, gust_need=need, scores=sc, total=total,
               total_rule_C8=total_rule, rows=rows, legs_sweep=LEGSW, Cd_ref=CD_REF, rotor_ro80_qr=e0["qr"], fm_cases_tm={str(k): v["tm"] for k, v in FMCASE.items()}, thrust_margin=EV["tm"], five_leg=m5)
with open(os.path.join(HERE, "refine.json"), "w") as f:
    json.dump(json.loads(json.dumps(summary, default=lambda o: float(o) if isinstance(o, (np.floating, np.integer)) else str(o)).replace("NaN","null")), f, indent=1)
with open(os.path.join(HERE, "refine_out.txt"), "w") as f:
    f.write("\n".join(OUT) + "\n")
