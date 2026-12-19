#!/usr/bin/env python3
"""Cephalo-0 arm-frame study v2, ROUND 2 (final): apply the accepted attack findings, rebuild the leaders,
re-score all 8 variants on one basis, run sensitivity, and write the numbers the report and figures use.

Run: python3 -I final_round2.py > final_round2_out.txt   (numpy only; about 1-2 min)
Reads (read-only): ../calc/scoring.py (criteria functions and V1-V8 inputs, top part only, exec'd without its run block),
                   ../calc/legs/legs_sweep.py (crawl, tripod, IK, joint torques), no other file.
Writes: final_round2.json in this folder.
Tags in comments and printout: [repo] project files, [repo-V*] v2 refine/attack outputs, [calc] here,
[guessed] no source, [search-summary] web-search text with URL, page not opened. Nothing is [looked-up]:
vendor hosts are refused by this session's network settings.
"""
import json, math, os, sys, copy
import numpy as np

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
CALC = os.path.normpath(os.path.join(HERE, "..", "calc"))

# ------------------------------------------------------------------ reuse the v2 criteria functions (no run block)
_src = open(os.path.join(CALC, "scoring.py")).read().split("# ---------------------------------------------------------------- run")[0]
SC = {"__file__": os.path.join(CALC, "scoring.py"), "__name__": "scoring_top"}
exec(compile(_src, "scoring_top", "exec"), SC)
sys.path.insert(0, os.path.join(CALC, "legs"))
import legs_sweep as LS   # main block is guarded; import runs no sweep

OUT = []
def P(*a):
    s = " ".join(str(x) for x in a); print(s); OUT.append(s)

RHO, G, ETA, P_FIX, CL, K_COAX, RS = 1.2, 9.81, 0.83, 30.0, 0.538, 1.28, 0.150   # [criteria]
L0 = 0.015               # hinge to first segment [repo v2 refine]
MAST_KEEP = 25.0         # deg kept clear at the top pole [repo v2 arm_form, guessed]
E_BASE = 60.0            # Wh usable [criteria]
PACK_WH_PER_KG = 60.0 / 0.44   # usable Wh per kg: 60 Wh on the 0.44 kg rev6 pack [calc on repo]
ETA_BELT = 0.96          # HTD belt stage [guessed, V2 refine]
fm_rule = SC["fm_rule"]
CONT = SC["CONT"]; STALL = {k: v * 3 for k, v in CONT.items()}

# ------------------------------------------------------------------ drive D3: 2 x MN6007II KV320 per rotor on one belt
KV = 320.0; KT = 60 / (2 * math.pi * KV)           # N m/A [calc]
I_180S = 44.2                                      # A, 180 s rating with prop airflow [search-summary store.tmotor.com id=1113]
I_CONT = 0.60 * I_180S                             # continuous in a closed sphere [guessed: no continuous rating found]
R_M = 0.0475                                       # ohm phase-phase [repo-V4 attack, guessed]
V_SAG = 8 * 3.3                                    # V, 8S loaded near end of flight [guessed]
M_MOTOR = 0.161                                    # kg [search-summary]

def geom(segs, polar):
    """segs: (length, chord, thickness) from the first segment out [design]."""
    r0 = RS * math.sin(math.radians(polar)) + L0
    st, r = [], r0
    for s, c, t in segs:
        st.append((r, r + s, c, t)); r += s
    R = r
    rr = np.arange(r0, R, 0.001)
    cc = np.array([next(c for a, b, c, t in st if a <= x <= b + 1e-9) for x in rr])
    tt = np.array([next(t for a, b, c, t in st if a <= x <= b + 1e-9) for x in rr])
    tc = sum((b ** 3 - a ** 3) * t / c for a, b, c, t in st) / sum(b ** 3 - a ** 3 for a, b, c, t in st)
    cbar = sum(c * (b - a) for a, b, c, t in st) / (R - r0)
    return dict(r0=r0, R=R, st=st, rr=rr, cc=cc, tt=tt, polar=polar, tc=tc, cbar=cbar, z=-RS * math.cos(math.radians(polar)))

def stow_margin(polar, segs):
    return RS * math.radians(180 - MAST_KEEP - polar) - (L0 + sum(s[0] for s in segs))

def theta75(cl, T_rot, R, om):
    """geometric pitch at 0.75 R [repo-V4 refine method: alpha0 -3.9 deg, slope fitted on rev6 A, coax inflow x1.28]."""
    vi = K_COAX * math.sqrt(T_rot / (2 * RHO * math.pi * R ** 2))
    return -3.9 + cl / (0.538 / 14.0) + math.degrees(math.atan(vi / (0.75 * om * R)))

def blade_gap(gA, gB, thA, thB, bA, bB):
    """least vertical gap between A and B box envelopes where radii overlap [repo-V4 refine blade_gap, re-coded]."""
    rhA, rhB = gA["r0"] - L0, gB["r0"] - L0
    r = np.arange(max(gA["r0"], gB["r0"]), min(gA["R"], gB["R"]), 0.001)
    env = lambda g, th: 0.5 * (np.interp(r, g["rr"], g["cc"]) * math.sin(math.radians(th)) + np.interp(r, g["rr"], g["tt"]) * math.cos(math.radians(th)))
    zA = gA["z"] + (r - rhA) * math.tan(math.radians(bA)); zB = gB["z"] + (r - rhB) * math.tan(math.radians(bB))
    gp = (zB - env(gB, thB)) - (zA + env(gA, thA)); i = int(np.argmin(gp))
    return float(gp[i]), float(r[i])

# ------------------------------------------------------------------ the two rebuilt leaders
# Q = V2-R2 feather-yoke quad; H = V4-R2 hexapod. Both carry every accepted fix (see FIXES).
SEG1_T, THIN_T = 0.030, 0.0165     # thickness: STS3215 24.7 + 2x2 walls = 28.7 < 30; STS3032 12.1 + 4 = 16.1 < 16.5 [calc, repo servo dims]
CHORD = 0.090                      # every segment 90 mm wide (wider than long, t/c ~0.20 -> FM 0.45 by the rule) [design]
CAND = {
 "Q": dict(name="V2-R2 feather-yoke quad (4 arms, 2 per rotor, 90 mm wide stubby segments)", nb=2, n_arm=4,
           # seg 2 lengthened 40 -> 56 mm: full-thickness length 56 - 20 (knee palm relief) - 8 (K2 relief) = 28 mm >= STS3032 23.2 + 2 x 2.4 walls (V2 attack item 9) [calc]
           segA=[(0.066, CHORD, SEG1_T), (0.056, CHORD, THIN_T)] + [(0.040, CHORD, THIN_T)] * 3,     # seg1, seg2, seg3, seg4, tip (A)
           segB=[(0.066, CHORD, SEG1_T), (0.056, CHORD, THIN_T), (0.040, CHORD, THIN_T), (0.024, CHORD, THIN_T)],   # B tip 30 -> 24 mm keeps the B length (stow at polar 75)
           # segment masses g [repo-V2 refine: A 116.2/53/50/50/22, B tip 16.6] + 90 mm chord skin (+3.5 seg1, +4.4 thin) [calc] + 30 mm seg1 (+1.5) [calc]
           mA=[121.2, 64.8, 54.4, 54.4, 24.4], mB=[121.2, 64.8, 54.4, 16.0],   # seg 2 +7.4 g for +16 mm, B tip 20 x 24/30 [calc]
           motor_seg_A=3, motor_seg_B=2,          # index of the segment that carries the outermost knuckle motor
           root=0.2535, ratio=3.0, hold=41.5,     # root group kg [repo-V2 refine] + STS3250 hip swap 19.5 g [repo-V4 refine]; belt 60T/20T (3.0 balances
                                                  # the voltage and torque margins, round-2 fix); rotor-side hold W [repo-V2 refine]
           shell=0.527,                           # shell/body additions [repo-V2 refine, guessed items]
           fixes={"steel hub tie / spider per rotor (2 roots)": 0.045 * 2, "hard cone stops on steel pins": 0.004 * 4,
                  "second bus adapter per rotor (feathers on their own bus)": 0.005 * 2, "2S charger + fuel gauge per rotor": 0.006 * 2,
                  "wider pole foot ring r 50 mm": 0.015, "second MN6007II per rotor (D3) + its ESC share [in drive]": 0.0,
                  "telescoping pole foot, 40 mm stroke, spring out, pulled in by the Hirth push rod [guessed]": 0.020},
           drive_kg_per_rotor=0.431,              # D3: 2 motors + pulleys + belt + mount + encoder [repo-V4 refine, guessed]
           hips={"A": None, "B": 75.0}, femur=0.081, tibA=0.1327, tibB=0.120, precurl=13.5,   # tibia A = segs 2-4 (56/40/40) with K2, K3 at the 15.3 deg stow curl: chord 132.7 mm turned 13.5 deg; B = 56+40+24 straight [calc]
           knee_cap=None,                         # set by knee_design() below [calc]
           hip_mot="STS3250", g_hip=2.5, g_roll=3.0, g_knee=2.0),
 "H": dict(name="V4-R2 hexapod (6 arms, 3 per rotor, 90 mm wide stubby segments)", nb=3, n_arm=6,
           segA=[(0.064, CHORD, SEG1_T)] + [(0.050, CHORD, THIN_T)] * 3,     # seg 1 62 -> 64 mm so the 20/22 mm reliefs clear the knee servo
           segB=[(0.064, CHORD, SEG1_T)] + [(0.040, CHORD, THIN_T)] * 3,
           # [repo-V4 refine: A 108.7/63.3/53.5/32.3, B 108.7/58.6/48.8/27.6] + seg1 widened 60 -> 90 mm (+12.6 g) [calc] + 30 mm (+1.5)
           mA=[123.8, 63.3, 53.5, 32.3], mB=[123.8, 58.6, 48.8, 27.6],
           motor_seg_A=2, motor_seg_B=2,
           root=0.2535, ratio=3.7, hold=63.7, shell=0.527,     # root incl. STS3250 swap [repo-V4 refine]
           fixes={"steel hub tie / spider per rotor (3 roots)": 0.060 * 2, "hard cone stops on steel pins": 0.004 * 6,
                  "second bus adapter per rotor": 0.005 * 2, "2S charger + fuel gauge per rotor": 0.006 * 2,
                  "wider pole foot ring r 50 mm": 0.015, "second MN6007II per rotor (D3) [in drive]": 0.0,
                  "telescoping pole foot, 40 mm stroke [guessed]": 0.020},
           drive_kg_per_rotor=0.431,
           hips={"A": None, "B": 75.0}, femur=0.079, tibA=0.136, tibB=0.112, precurl=19.0,
           knee_cap=None,                         # set by knee_design() below [calc]
           hip_mot="STS3250", g_hip=2.5, g_roll=3.0, g_knee=2.0),
}
CORE_BASE = 3.50 * 1.05 - 2 * 0.352      # repo core x1.05 minus 2 RO80 [repo, search-summary 352 g]
GAP_RULE = 15.0                           # mm at hover pitch +6 deg with cone tolerance +1/-1 deg (hard steel stops); 15 mm per the V4 attack aim [design rule, guessed]
CONE_NAT = 0.5                            # deg, coning held at the CF equilibrium by the hip pitch servo [calc approx, repo-V2 attack 0.43]

def mass_budget(c):
    arms = sum(c["mA"]) / 1e3 + c["root"], sum(c["mB"]) / 1e3 + c["root"]
    nA = nB = c["n_arm"] // 2
    m_arms = nA * arms[0] + nB * arms[1]
    fixes = sum(c["fixes"].values())
    core = CORE_BASE + 2 * c["drive_kg_per_rotor"]
    return dict(core=core, armA=arms[0], armB=arms[1], arms=m_arms, shell=c["shell"], fixes=fixes,
                M=core + m_arms + c["shell"] + fixes)

def hover(c, gA, gB, M, fm_mult=1.0, pack_wh=E_BASE):
    """common v2 C1 method [criteria] with the belt stage and the chosen pack; pack mass change is added to M."""
    dm = (pack_wh - E_BASE) / PACK_WH_PER_KG
    M = M + dm
    T = M * G
    tc = (gA["tc"] + gB["tc"]) / 2
    fm = fm_rule(tc) * fm_mult
    A_full = math.pi * (gA["R"] ** 2 + gB["R"] ** 2) / 2
    res = {}
    for lab, A in (("full", A_full), ("annulus", A_full - math.pi * RS ** 2)):
        Ps = T ** 1.5 / math.sqrt(2 * RHO * A) * K_COAX / fm
        bus = Ps / (ETA * ETA_BELT) + P_FIX + c["hold"]
        res[lab] = dict(A=A, Ps=Ps, bus=bus, t=pack_wh * 60 / bus)
    rot = {}
    for g, gg in (("A", gA), ("B", gB)):
        S3 = sum(cc * (b ** 3 - a ** 3) / 3 for a, b, cc, t in gg["st"])
        om = math.sqrt((T / 2) / (0.5 * RHO * CL * c["nb"] * S3))
        Q = res["full"]["Ps"] / 2 / om
        q_cont = 2 * I_CONT * KT * c["ratio"] * ETA_BELT
        q_burst = 2 * I_180S * KT * c["ratio"] * ETA_BELT
        I_mot = Q / (2 * c["ratio"] * ETA_BELT * KT)
        n_max = KV * (0.95 * V_SAG - 1.3 * I_mot * R_M)
        rot[g] = dict(rpm=om * 60 / (2 * math.pi), om=om, Q=Q, q_cont=q_cont, q_burst=q_burst, QR=Q / q_cont,
                      I_mot=I_mot, cu_W=I_mot ** 2 * R_M, n_mot=om * 60 / (2 * math.pi) * c["ratio"], n_max=n_max, TM_q=q_burst / Q, TM_v=(n_max / (om * 60 / (2 * math.pi) * c["ratio"])) ** 2,
                      theta=theta75(CL, T / 2, gg["R"], om))
    # pack current limit: 8S, 45 C [guessed rating], capacity from usable Wh / 0.8 / 29.6 V
    ah = pack_wh / 0.8 / 29.6
    P_bus_max = 45 * ah * V_SAG
    Ps_max = (P_bus_max - P_FIX - c["hold"]) * ETA * ETA_BELT
    TM_pack = (Ps_max / res["full"]["Ps"]) ** (2 / 3)
    TM = min(min(r["TM_q"] for r in rot.values()), min(r["TM_v"] for r in rot.values()), TM_pack)
    worst = max(r["QR"] for r in rot.values())
    t = res["full"]["t"]
    s = 10 * SC["clamp"]((t - 1.5) / 2.0)
    if worst > 1.0: s = 0.0
    elif worst > 0.9: s = min(s, 3.0)
    return dict(M=M, T=T, tc=tc, FM=fm, res=res, rot=rot, TM=TM, TM_pack=TM_pack, worst=worst, C1=s, pack_wh=pack_wh,
                pack_C_at_1p3=(1.3 ** 1.5 * res["full"]["Ps"] / (ETA * ETA_BELT) + P_FIX + c["hold"]) / V_SAG / ah)

def cf_loads(c, g, gg, masses, om, mseg):
    rc = [(a + b) / 2 for a, b, cc, t in gg["st"]]
    F = [m / 1e3 * om ** 2 * r for m, r in zip(masses, rc)]
    pull = sum(F); k1 = sum(F[1:])
    r_hinge = gg["r0"] - L0
    root_F = c["root"] * om ** 2 * r_hinge
    gout = om ** 2 * rc[mseg] / G
    return dict(pull=pull, k1=k1, shell_radial=pull + root_F, gout=gout,
                pin_shear=pull / (2 * math.pi * 0.003 ** 2) / 1e6, lug=pull / (0.006 * 0.024) / 1e6,
                k1_shear=k1 / (2 * math.pi * 0.0025 ** 2) / 1e6, k1_lug=k1 / (0.005 * 0.020) / 1e6)

def wake_skew(c, gA, gB, h, V, a):
    """rigid-rotor longitudinal inflow-gradient pitch moment, both rotors same sign [repo-V2 attack formula, Coleman kx]."""
    tot = 0.0
    for g, gg in (("A", gA), ("B", gB)):
        Trot = h["T"] / 2; vi = math.sqrt(Trot / (2 * RHO * math.pi * gg["R"] ** 2))
        kx = math.tan(math.atan(V / vi) / 2)
        tot += (c["nb"] / 2) * 0.5 * RHO * h["rot"][g]["om"] * gg["cbar"] * a * kx * vi / gg["R"] * (gg["R"] ** 4 - gg["r0"] ** 4) / 4
    return tot

# ------------------------------------------------------------------ legs (legs_sweep model with the R2 hips)
def legs(c, pA, W, kind, belly_list=(0.040, 0.050, 0.060), rf_list=(0.190, 0.200, 0.210, 0.220, 0.230), S=0.060):
    LS.HIPS = {"A": LS.hip(pA), "B": LS.hip(c["hips"]["B"])}
    best = None; rows = []
    a = c["femur"]
    for rf in rf_list:
        sim = LS.crawl_quad(rf, S, beta=0.85, sway_max=0.060) if kind == "quad" else LS.tripod_hex(rf, S)
        for belly in belly_list:
            LS.Z_FLOOR = -(RS + belly)
            ok = True; hip = knee = lat = 0.0; need = 0.0; rng = {}
            for leg, az in sim["az"].items():
                g = sim["grp"][leg] if kind == "quad" else leg[0]
                b = c["tibA"] if g == "A" else c["tibB"]
                tq = LS.leg_torques("roll", sim["samples"][leg], az, g, W, a, b, rf)
                if not tq["reach_ok"]:
                    ok = False; break
                hip, knee, lat = max(hip, tq["hip"]), max(knee, tq["knee"]), max(lat, tq["lat"])
                lift = LS.foot_lift(g, rf - LS.HIPS[g][0], a, b, 0.030)
                if lift is None:
                    ok = False; break
                bend = max(abs(tq["q2"][0]), abs(tq["q2"][1])) + max(0.0, -lift[1]) - (c["precurl"] if g == "A" else 0.0)
                need = max(need, bend)
                prev = rng.get(g)
                if prev is None or bend > prev["need"][0]:
                    rng[g] = dict(q1=tq["q1"], q2=tq["q2"], roll=tq["yaw_rng"], need=[bend, bend])
            if not ok:
                rows.append((rf, belly, "reach fail")); continue
            srv = dict(hip=hip / c["g_hip"] / CONT[c["hip_mot"]], roll=lat / c["g_roll"] / CONT["STS3215"], knee=knee / c["g_knee"] / CONT["STS3215"])
            worst = max(srv.values())
            margin = sim["margin"] * 1e3 - 1.5
            row = dict(rf=rf, belly=belly, margin=margin, fmax=sim["fmax"] * W, hipJ=hip, kneeJ=knee, rollJ=lat,
                       hip_srv=hip / c["g_hip"], knee_srv=knee / c["g_knee"], roll_srv=lat / c["g_roll"], srv=srv, worst=worst,
                       knee_need=need, knee_ok=need <= c["knee_cap"] - 10.0, rng=rng)
            rows.append((rf, belly, round(float(margin), 1), {k: round(float(v), 2) for k, v in srv.items()}, round(need), {g: round(v["need"][0]) for g, v in rng.items()}))
            if row["knee_ok"] and worst <= 0.85:
                key = (round(margin), -worst)
                if best is None or key > (best["margin"], -best["worst"]):
                    best = row
    return best, rows

# ------------------------------------------------------------------ evaluate one candidate at one A polar
def evaluate(key, pA, fm_mult=1.0, pack_wh=E_BASE, legs_on=True):
    c = CAND[key]
    gA, gB = geom(c["segA"], pA), geom(c["segB"], c["hips"]["B"])
    mb = mass_budget(c)
    h = hover(c, gA, gB, mb["M"], fm_mult, pack_wh)
    th = (h["rot"]["A"]["theta"], h["rot"]["B"]["theta"])
    gaps = {
        "hover, nominal cone": blade_gap(gA, gB, th[0], th[1], CONE_NAT, CONE_NAT)[0] * 1e3,
        "hover +6 deg, cone A+1/B-1": blade_gap(gA, gB, th[0] + 6, th[1] + 6, CONE_NAT + 1, CONE_NAT - 1)[0] * 1e3,
        "hover +10 deg, cone A+1/B-1": blade_gap(gA, gB, th[0] + 10, th[1] + 10, CONE_NAT + 1, CONE_NAT - 1)[0] * 1e3,
        "hover +6 deg, cone A+2/B-2": blade_gap(gA, gB, th[0] + 6, th[1] + 6, CONE_NAT + 2, CONE_NAT - 2)[0] * 1e3,
    }
    out = dict(key=key, pA=pA, gA=gA, gB=gB, mb=mb, h=h, gaps=gaps,
               stow=(stow_margin(pA, c["segA"]) * 1e3, stow_margin(c["hips"]["B"], c["segB"]) * 1e3))
    cf = {}
    for g, gg, ms, mi in (("A", gA, c["mA"], c["motor_seg_A"]), ("B", gB, c["mB"], c["motor_seg_B"])):
        cf[g] = cf_loads(c, g, gg, ms, h["rot"][g]["om"], mi)
    out["cf"] = cf
    if legs_on:
        out["legs"], out["leg_rows"] = legs(c, pA, h["T"], "quad" if c["nb"] == 2 else "hex")
    return out

# ================================================================== RUN
P("== ROUND 2 FINAL: common basis rho 1.2, g 9.81, 60 Wh usable, drive 0.83 x belt 0.96, 30 W fixed, Cl 0.538, coax 1.28 [criteria]")
P("drive D3 (both candidates): 2 x T-Motor MN6007II KV320 per rotor on one HTD 3M belt, 8S. Kt %.4f N m/A [calc 60/(2 pi KV)]." % KT)
P("torque gate uses a CONTINUOUS limit = 0.60 x the 180-s current (%.1f A per motor) [guessed: no continuous rating found] (V2 attack fix); burst %.1f A [search-summary]" % (I_CONT, I_180S))

# 1. choose the A hinge polar per candidate: largest disc that passes the blade-gap rule
SEL = {}
for key in ("Q", "H"):
    c = CAND[key]
    P(f"\n== {key}: {c['name']}")
    P("A-polar scan (B at 75 deg): disc, gap at hover+6 with cone +1/-1 (rule >= %.0f mm), stow margins, hover [calc]" % GAP_RULE)
    chosen = None
    for pA in (46, 44, 42, 40, 38, 36, 34, 32):
        e = evaluate(key, pA, legs_on=False)
        g6 = e["gaps"]["hover +6 deg, cone A+1/B-1"]
        P(f"  pA {pA}: R_A {e['gA']['R']*1e3:.0f} R_B {e['gB']['R']*1e3:.0f} mm, plane spacing {(e['gB']['z']-e['gA']['z'])*1e3:.1f} mm, "
          f"gap {g6:.1f} mm, stow A {e['stow'][0]:.0f} / B {e['stow'][1]:.0f} mm, hover {e['h']['res']['full']['t']:.2f} min, "
          f"theta75 {e['h']['rot']['A']['theta']:.1f}/{e['h']['rot']['B']['theta']:.1f} deg")
        if chosen is None and g6 >= GAP_RULE and min(e["stow"]) >= 5:
            chosen = pA
    SEL[key] = chosen
    P(f"  chosen A hinge polar: {chosen} deg (largest disc that keeps >= {GAP_RULE:.0f} mm) [calc]")

# ------------------------------------------------------------------ knee knuckle curl cap (2-D polygon sweep, re-coded from repo-V2 refine.py max_curl)
def _poly_in(poly, pts):
    inside = np.ones(len(pts), bool)
    for i in range(len(poly)):
        p0, p1 = np.array(poly[i]), np.array(poly[(i + 1) % len(poly)])
        e_ = p1 - p0; n_ = np.array([-e_[1], e_[0]])
        inside &= (pts - p0) @ n_ > 1e-9
    return inside
def _ccw(p):
    a_ = sum(p[i][0] * p[(i + 1) % len(p)][1] - p[(i + 1) % len(p)][0] * p[i][1] for i in range(len(p)))
    return p if a_ > 0 else p[::-1]
def max_curl(t1, t2, l1, l2, yp, c1, c2):
    """seg 1 behind the pin, seg 2 ahead, outer face y = 0, pin at depth yp, palm reliefs c1 / c2 (mm). Largest curl before the solids touch [calc, repo-V2 method]."""
    s1 = _ccw([(-l1, 0), (0, 0), (0, yp), (-c1, t1), (-l1, t1)])
    s2 = _ccw([(0, 0), (l2, 0), (l2, t2), (c2, t2), (0, yp)])
    X, Y = np.meshgrid(np.linspace(0, l2, 120), np.linspace(0, t2, 60))
    pts = np.c_[X.ravel(), Y.ravel()]; pts = pts[_poly_in(s2, pts)]
    best = 0
    for b_ in range(0, 181):
        th = math.radians(b_)
        Rm = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
        q = (pts - np.array([0, yp])) @ Rm.T + np.array([0, yp])
        if _poly_in(s1, q).any():
            break
        best = b_
    return best
SERVO_L, SERVO_T, WALL = 45.2, 24.7, 2.0      # knee STS3215 body in seg 1 [repo actuators.json dims], 2 mm walls [guessed]
MICRO_L = 23.2                                # STS3032 / SCS0009 body length [search-summary dims]
def knee_design(c):
    """pick pin depth and palm reliefs: seg-1 knee servo corner clear of the relief, seg 2 keeps >= micro servo + 2 x 2.4 mm full-thickness length,
    pin depth <= 12 mm (back-stop load), largest curl wins [calc]."""
    t1, t2 = c["segA"][0][2] * 1e3, c["segA"][1][2] * 1e3
    l1, l2 = c["segA"][0][0] * 1e3, c["segA"][1][0] * 1e3
    best = None; rows = []
    for yp in (9, 10, 11, 12):
        for c1 in (18, 20, 22, 25):
            c2 = min(20.0, l2 - 8.0 - (MICRO_L + 4.8))
            x0 = l1 - WALL - SERVO_L                      # servo end nearest the knee pin
            clr = yp + (t1 - yp) * x0 / c1 - (WALL + SERVO_T) if x0 < c1 else 99.0
            if c2 < 8 or clr < 0:
                continue
            cap = max_curl(t1, t2, l1, l2, yp, c1, c2)
            rows.append((yp, c1, c2, cap, round(clr, 1)))
            if best is None or cap > best[3]:
                best = (yp, c1, c2, cap, round(clr, 1))
    return best, rows
KNEE = {}
for key in ("Q", "H"):
    kb, krows = knee_design(CAND[key])
    KNEE[key] = dict(pin=kb[0], c1=kb[1], c2=kb[2], cap=kb[3], servo_clr=kb[4], seg2_full=CAND[key]["segA"][1][0] * 1e3 - kb[2] - 8.0)
    CAND[key]["knee_cap"] = float(kb[3])
    P(f"\n{key} knee knuckle (seg 1 {CAND[key]['segA'][0][0]*1e3:.0f} x {CAND[key]['segA'][0][2]*1e3:.0f} mm, seg 2 {CAND[key]['segA'][1][0]*1e3:.0f} x {CAND[key]['segA'][1][2]*1e3:.1f} mm): "
      f"options (pin depth, relief 1, relief 2, curl cap deg, servo corner clearance mm) {krows}")
    P(f"  pick: pin {kb[0]} mm under the outer face, reliefs {kb[1]}/{kb[2]:.0f} mm -> curl cap {kb[3]} deg; knee servo clears the relief by {kb[4]} mm; "
      f"seg 2 full-thickness length {KNEE[key]['seg2_full']:.0f} mm vs {MICRO_L} + 4.8 [calc]")

RES = {}
for key in ("Q", "H"):
    c = CAND[key]; e = evaluate(key, SEL[key]); RES[key] = e
    mb, h = e["mb"], e["h"]
    P(f"\n== {key} at pA {e['pA']} / pB 75: MASS [calc; items tagged in the script]")
    P(f"  core {mb['core']:.3f} kg (repo 3.675 - 2 RO80 0.704 + 2 x D3 drive {c['drive_kg_per_rotor']}), arm A {mb['armA']*1e3:.0f} g, arm B {mb['armB']*1e3:.0f} g "
      f"(x{c['n_arm']//2} each), shell/body {mb['shell']*1e3:.0f} g, round-2 fixes {mb['fixes']*1e3:.0f} g -> M {mb['M']:.3f} kg, W {mb['M']*G:.1f} N")
    P(f"  fixes: {c['fixes']}")
    P("  ROTORS: R A %.0f / B %.0f mm, r0 %.0f / %.0f mm, chord 90 mm, t/c %.3f / %.3f -> FM %.2f (rule), Nb %d" % (
        e["gA"]["R"] * 1e3, e["gB"]["R"] * 1e3, e["gA"]["r0"] * 1e3, e["gB"]["r0"] * 1e3, e["gA"]["tc"], e["gB"]["tc"], h["FM"], c["nb"]))
    f, an = h["res"]["full"], h["res"]["annulus"]
    P(f"  HOVER: A {f['A']:.4f} m2 (annulus {an['A']:.4f}), shaft {f['Ps']:.0f} W, bus {f['bus']:.0f} W, t {f['t']:.2f} min full / {an['t']:.2f} annulus on 60 Wh [calc]")
    for g in ("A", "B"):
        r = h["rot"][g]
        P(f"  rotor {g}: {r['rpm']:.0f} rpm, Q {r['Q']:.2f} N m vs continuous {r['q_cont']:.2f} ({r['QR']:.2f}) / burst {r['q_burst']:.2f}; "
          f"motor {r['I_mot']:.1f} A each ({r['I_mot']/I_180S*100:.0f} % of 180-s), copper {r['cu_W']:.0f} W each; theta75 {r['theta']:.1f} deg; "
          f"TM torque {r['TM_q']:.2f}, TM voltage {r['TM_v']:.2f} [calc]")
    P(f"  thrust margin min(torque, voltage, pack 45 C) = {h['TM']:.2f} (pack limit {h['TM_pack']:.2f}); pack C at +30 % thrust {h['pack_C_at_1p3']:.0f} C; C1 {h['C1']:.2f} [calc]")
    P(f"  A/B blade gaps (mm): " + ", ".join(f"{k} {v:.1f}" for k, v in e["gaps"].items()) + " [calc]")
    P(f"  stow margins A {e['stow'][0]:.0f} / B {e['stow'][1]:.0f} mm [calc]")
    for g in ("A", "B"):
        x = e["cf"][g]
        P(f"  CF {g}: root-pin pull {x['pull']:.0f} N (x1.3 {x['pull']*1.3:.0f}), knuckle-1 {x['k1']:.0f} N, shell radial incl. root group {x['shell_radial']:.0f} N "
          f"(into the hub tie, not the printed rim); d6 pin {x['pin_shear']:.0f} MPa shear, lug 2x12 mm {x['lug']:.1f} MPa; d5 K1 pin {x['k1_shear']:.0f} MPa, "
          f"lug 2x10 {x['k1_lug']:.1f} MPa (PETG 39 [repo]); outer motor {x['gout']:.0f} g [calc]")
    sk = {V: (wake_skew(c, e["gA"], e["gB"], h, V, 2.07), wake_skew(c, e["gA"], e["gB"], h, V, math.pi)) for V in (0.5, 1.0, 2.0, 3.0)}
    e["skew"] = sk
    P("  wake-skew pitch moment, both rotors (a 2.07 / pi): " + ", ".join(f"{V} m/s {a:.2f}/{b:.2f} N m" for V, (a, b) in sk.items()) +
      " vs gimbal 0.305 - CG 0.10 = 0.205 N m [calc, repo-V2 attack method]")
    vlim = None
    for V in np.arange(0.1, 3.0, 0.05):
        if wake_skew(c, e["gA"], e["gB"], h, V, 2.07) > 0.205:
            vlim = V; break
    e["v_lim"] = vlim
    P(f"  -> steady relative air speed limit for attitude hold about {vlim:.2f} m/s (still-air, indoor hover and slow translation only) [calc]")
    kn = KNEE[key]; off = kn["pin"] - CAND[key]["segA"][1][2] * 1e3 / 2
    for g in ("A", "B"):
        Mbs = e["cf"][g]["k1"] * off / 1e3; Fbs = Mbs / (kn["pin"] / 1e3)
        e["cf"][g]["k1_stop"] = dict(M=Mbs, F=Fbs, p=Fbs / (90 * 4.0))
    P(f"  K1 back stop: CF line {off:.2f} mm outboard of the pin -> anti-curl {e['cf']['A']['k1_stop']['M']:.1f} / {e['cf']['B']['k1_stop']['M']:.1f} N m (A/B), "
      f"stop force {e['cf']['A']['k1_stop']['F']:.0f} / {e['cf']['B']['k1_stop']['F']:.0f} N on a 90 x 4 mm face = {e['cf']['A']['k1_stop']['p']:.1f} / {e['cf']['B']['k1_stop']['p']:.1f} MPa vs PETG 39 [calc; 4 mm contact band guessed]")
    L = e["legs"]
    P("  LEGS grid (rf, belly, margin mm, worst servo x rated, knee bend needed deg): " + str(e["leg_rows"]))
    if L:
        P(f"  pick: rf {L['rf']*1e3:.0f} mm, belly {L['belly']*1e3:.0f} mm, static margin {L['margin']:.1f} mm (after 1.5 mm CG), peak foot {L['fmax']:.1f} N")
        P(f"  joint torques: hip {L['hipJ']:.2f} N m -> {c['hip_mot']} {L['hip_srv']:.2f} N m via {c['g_hip']}:1 ({L['srv']['hip']:.2f} x rated); "
          f"knee {L['kneeJ']:.2f} -> {L['knee_srv']:.2f} via 2:1 ({L['srv']['knee']:.2f}); roll {L['rollJ']:.2f} -> {L['roll_srv']:.2f} via 3:1 ({L['srv']['roll']:.2f}) [calc]")
        r24 = 24 * 2.0 / (2 * math.pi) / 1e3; od24 = (24 * 2.0 / math.pi - 0.508) / 2
        L["belt_pull"] = L["kneeJ"] / r24
        P(f"  knee belt (V2 attack item 9: a 32T pulley pokes out of seg 1): GT2 24T pitch r {r24*1e3:.2f} mm, outer r {od24:.2f} mm vs pin depth {KNEE[key]['pin']} mm -> {KNEE[key]['pin']-od24:.1f} mm skin to the outer face, {od24+KNEE[key]['pin']-CAND[key]['segA'][1][2]*1e3:.1f} mm proud of the seg 2 palm face inside the side pocket; "
          f"peak belt pull {L['belt_pull']:.0f} N (= knee joint torque / r24) on a 9 mm GT2 belt [calc; belt rating not looked up]")
        P(f"  knee bend needed {L['knee_need']:.0f} deg vs curl cap {c['knee_cap']:.0f} (10 deg margin rule) ; ranges {json.dumps({g: {k: [round(v[0]), round(v[1])] for k, v in d.items()} for g, d in L['rng'].items()})}")
        swing = (c["mA"][1] + c["mA"][2] + c["mA"][3]) / 1e3 / mb["M"] * 30.0
        robust = L["margin"] - (5.0 - 1.5) - swing - (4.0 if c["nb"] == 3 else 0.0)
        L["robust"] = robust; L["swing_shift"] = swing
        P(f"  robust margin: CG error 5 mm instead of 1.5, swing-leg CG shift {swing:.1f} mm{', walking toward a tripod edge -4 mm [repo-V4 attack]' if c['nb']==3 else ''} -> {robust:.1f} mm [calc]")
        # speed
        sw = 2 * 0.222 * 1.3 + 0.2
        cyc = sw / (1 - 0.85) if c["nb"] == 2 else 2 * sw
        L["speed"] = 60.0 / cyc
        L["swing_s"] = sw; L["cycle_s"] = cyc
        P(f"  swing {sw:.2f} s (2 x 0.222 s/60 deg x 1.3 load derate + 0.2 s settle [search-summary, guessed]), cycle {cyc:.2f} s, speed {L['speed']:.0f} mm/s [calc]")
    else:
        P("  no stance passes the leg rules [calc]")

# ------------------------------------------------------------------ BOM of each rebuilt candidate (prices: none [looked-up])
def bom(key):
    c = CAND[key]; n = c["n_arm"]
    n3215 = (3 * n if c["hip_mot"] == "STS3215" else 2 * n) + 2 + 1   # roll+hip+knee per arm (hip may be STS3250), gimbal 2, Hirth 1
    n3250 = n if c["hip_mot"] == "STS3250" else 0
    n3032 = (3 + 2) if key == "Q" else 2 * n // 2 + 0   # Q: A arms 3 (K2-K4) x2, B arms 2 (K2,K3) x2 -> 10
    if key == "Q":
        n3032, n0009 = 10, 0
    else:
        n3032, n0009 = 6, 6
    L = [
     ("T-Motor MN6007II KV320 (2 per rotor)", 4, 95.0, "[guessed; spec search-summary https://store.tmotor.com/goods.php?id=1113]"),
     ("FOC ESC, VESC class, 8S, >= 50 A, encoder input", 4, 110.0, "[guessed]"),
     ("AS5047P encoder board + magnet", 2, 15.0, "[guessed]"),
     ("HTD 3M 15 mm belt + 2 x 20T alu pulleys + idler", 2, 26.0, "[guessed]"),
     ("Feetech STS3215 12 V bus servo", n3215, 22.0, "[guessed; repo buy-sheet quotes Seeed https://www.seeedstudio.com/STS3215-30KG-Serial-Servo-p-6340.html]"),
     ("Feetech STS3250 12 V bus servo (hip pitch)", n3250, 99.0, "[guessed; search-summary openelab.io/products/feetech-sts3250-c001-ttl-servo]"),
     ("Feetech STS3032 6 V micro bus servo", n3032, 41.66, "[guessed; search-summary https://www.robotshop.com/products/feetech-6v-45-kg-serial-bus-servo]"),
     ("Feetech SCS0009 6 V micro bus servo", n0009, 16.0, "[guessed; repo joint-study catalog EUR 14.65]"),
     ("Waveshare / Feetech bus servo adapter", 5, 4.99, "[guessed; repo buy-sheet]"),
     ("ESP32 dev board (2 rotor + 1 body)", 3, 8.0, "[guessed]"),
     ("2S 300 mAh LiPo (2 + 2 spare)", 4, 7.0, "[guessed]"),
     ("2S charger IC board + fuel gauge per rotor", 2, 6.0, "[guessed]"),
     ("12 V 3 A boost module", 3, 6.0, "[guessed]"),
     ("6 V 3 A mini buck (one per arm + spare)", n + 1, 3.0, "[guessed]"),
     ("12 V 20 A buck for the pogo rail", 1, 20.0, "[guessed]"),
     ("16-way pogo pin connector pair, concentric pads", 2, 10.0, "[guessed]"),
     ("51100 thrust bearing (feather yoke)", n, 2.0, "[guessed]"),
     ("6800ZZ radial bearing (feather yoke)", 2 * n, 1.5, "[guessed]"),
     ("MR63/MR85 knuckle bearings", 10 * n, 0.6, "[guessed]"),
     ("flanged polymer bushes", 6 * n, 0.5, "[guessed]"),
     ("GT2 9 mm belt + 12T/24T pulleys (knee; 24T fits under the 12 mm pin depth)", n, 5.0, "[guessed]"),
     ("telescoping pole foot: compression spring, PTFE bush, steel guide pin", 1, 6.0, "[guessed]"),
     ("steel dowel pins 3-6 mm, hard cone-stop pins", 1, 20.0, "[guessed]"),
     ("M4 steel tie rods + nuts (hub spider)", 2, 6.0, "[guessed]"),
     ("ball spring plungers (detents)", 5 * n, 0.8, "[guessed]"),
     ("main pack 8S, 60 Wh usable class, >= 45 C (two 4S packs in series)", 2, 55.0, "[guessed]"),
     ("flight controller with IMU", 1, 40.0, "[guessed]"),
     ("rotor main bearings, 6806/6808 thin section", 4, 6.0, "[guessed; 61806 search-summary USD 6.45 zoro.com]"),
     ("gimbal bearings 688ZZ", 4, 1.0, "[guessed]"),
     ("Hirth cam springs, push rod, hardware", 1, 8.0, "[guessed]"),
     ("TPU filament 0.5 kg (foot ring, toe pads)", 1, 20.0, "[guessed]"),
     ("PETG filament 1 kg spools", 3, 20.0, "[guessed]"),
     ("fasteners + heat-set inserts kit", 1, 30.0, "[guessed]"),
     ("silicone wire 20/22 AWG, connectors, polyfuses per arm", 1, 35.0, "[guessed]"),
    ]
    L = [x for x in L if x[1] > 0]
    tot = sum(q * p for _, q, p, _ in L)
    act = n3215 + n3250 + n3032 + n0009 + 4
    return L, tot, act

for key in ("Q", "H"):
    L, tot, act = bom(key)
    RES[key]["bom"] = dict(lines=L, total=tot, act=act)
    P(f"\n== BOM {key}: {len(L)} lines, total {tot:.0f} USD, actuators {act} (joint servos + gimbal 2 + Hirth 1 + 4 rotor motors) [calc on guessed prices]")
    for name, q, p, tag in L:
        P(f"   {q:3d} x {name}: {p:.2f} -> {q*p:.2f} USD {tag}")

# ------------------------------------------------------------------ scores for the rebuilt candidates
def score_candidate(key, fm_mult=1.0, pack_wh=E_BASE, w=None):
    e = RES[key] if (fm_mult == 1.0 and pack_wh == E_BASE) else evaluate(key, SEL[key], fm_mult, pack_wh, legs_on=False)
    c = CAND[key]; Lg = RES[key]["legs"]; h = e["h"]
    v = dict(M=h["M"], c2=dict(margin=Lg["margin"], worst=Lg["worst"], dof="3lat"),
             c3=dict(auth=0.305, coll=True, err_worst=0.5, cup_free=False),
             c4=dict(bom=RES[key]["bom"]["total"], price_fix={}, non_shelf=0, tight=0, oversize=0, act=RES[key]["bom"]["act"]),
             c5=dict(not_individual=False, env_fail=False, g_out=max(RES[key]["cf"][g]["gout"] for g in "AB"),
                     joints=[("hip", Lg["hip_srv"] / STALL[c["hip_mot"]], True), ("roll", Lg["roll_srv"] / STALL["STS3215"], True),
                             ("knee", Lg["knee_srv"] / STALL["STS3215"], True), ("distal", 0.13, False)]),
             c6=dict(over_rpm=0, sf_land=3.9, fuse=True, lug=max(RES[key]["cf"][g]["lug"] for g in "AB"),
                     pull=max(RES[key]["cf"][g]["pull"] for g in "AB"), land_gears=True),
             c8=dict(step=0.77, detent=True, tau=0.0))
    s = dict(C1=h["C1"], C2=SC["score_c2"](v)["score"], C3=SC["score_c3"](v)["score"], C4=SC["score_c4"](v)["score"],
             C5=SC["score_c5"](v)["score"], C6=SC["score_c6"](v)["score"], C7=10.0, C8=SC["score_c8"](v)["score"])
    return s, h

# V3 corrected by its attack (killed): fixed numbers from the refine and attack outputs, tagged
V3K = dict(C1=1.49,   # [repo-V3 refine: 1.80 min, Q 0.94 of rated]; at risk: stall at 18 deg, copper 75 W [repo-V3 attack]
           C2=3.7,    # turret is an abduction axis: STS3215 at 2.08 x continuous [repo-V3 attack]
           C3=5 * SC["clamp"](0.807 * G * 0.030 / 0.56) + 1,   # slide fits only about +-30 mm [repo-V3 attack fit, guessed travel]; 1P 0.142 > half auth; no collective; fixed pad
           C4=3.0,    # refine 5; frameless RO100 + ODrive Pro is not a hobby part: -2 [repo-V3 attack]
           C5=8.0,    # refine 9; turret servo 0.69 x stall held: -1 [repo-V3 attack]
           C6=9.0, C7=10.0, C8=5.0)

def honest_c8(k):
    """closure points only: no variant rolls continuously as designed (bob nudge or blocked shell drive) [repo-V* attacks]."""
    step = SC["V"][k]["c8"]["step"]
    return 5.0 if step <= 1.0 else (2.0 if step <= 3.0 else 0.0)

def table(fm_mult=1.0, pack_wh=E_BASE, w=None, gate=False):
    w = w or SC["W"]
    rows = {}
    for k in ("V1", "V5", "V6", "V7", "V8"):
        v = copy.deepcopy(SC["V"][k])
        s = dict(C1=SC["score_c1"](v, fm_mult)["score"], C2=SC["score_c2"](v)["score"], C3=SC["score_c3"](v)["score"],
                 C4=SC["score_c4"](v)["score"], C5=SC["score_c5"](v)["score"], C6=SC["score_c6"](v)["score"], C7=float(v["c7"]), C8=honest_c8(k))
        rows[k] = s
    rows["V3"] = dict(V3K)
    if fm_mult != 1.0:
        rows["V3"]["C1"] = 0.0 if fm_mult < 1 else 3.0     # FM x0.85: Q 1.1 of rated -> 0 [repo-V3 attack trend]; x1.15: capped 3 (Q 0.82, t 2.07)
    rows["V2"], _ = score_candidate("Q", fm_mult, pack_wh)
    rows["V4"], _ = score_candidate("H", fm_mult, pack_wh)
    tot = {k: sum(w[n] * s[n] for n in w) for k, s in rows.items()}
    rank = sorted(tot, key=lambda k: -tot[k])
    if gate:
        rank = [k for k in rank if rows[k]["C1"] > 0]
    return rows, tot, rank

rows, tot, rank = table()
P("\n== ROUND 2 SCORES (V2 and V4 are the rebuilt R2 versions, V3 is corrected by its attack, others common-basis rough; C8 = closure only)")
P("id     C1    C2    C3    C4    C5    C6    C7    C8   total")
for k in rank:
    s = rows[k]
    P(f"{k}  " + " ".join(f"{s[n]:5.2f}" for n in SC["W"]) + f"  {tot[k]:5.2f}")
P("rank:", rank)
_, _, grank = table(gate=True)
P("flight gate (C1 > 0, i.e. > 1.5 min on 60 Wh within the continuous torque limit):", grank)

SENS = {}
def case(label, **kw):
    r, t, rk = table(**kw)
    SENS[label] = dict(rank=rk, totals={k: round(t[k], 2) for k in rk}, C1={k: round(r[k]["C1"], 2) for k in rk})
    P(f"{label:38s} " + " ".join(f"{k} {t[k]:.2f}" for k in rk[:5]) + ("" if not kw.get("gate") else "  (gated)"))
P("\n== SENSITIVITY")
case("base")
for top in ("C1", "C2"):
    for m in (0.7, 1.3):
        case(f"weight {top} x{m}", w=SC["reweight"](top, m))
for fm in (0.85, 1.15):
    case(f"FM x{fm}", fm_mult=fm)
for wh in (80.0, 100.0):
    case(f"pack {wh:.0f} Wh (+{(wh-60)/PACK_WH_PER_KG*1e3:.0f} g)", pack_wh=wh)
case("flight gate", gate=True)
case("flight gate, pack 80 Wh", gate=True, pack_wh=80.0)

# hover detail for the candidates under FM and pack cases
HOV = {}
for key in ("Q", "H"):
    HOV[key] = {}
    for lab, fm, wh in (("FM 0.33 equiv (x0.73)", 0.73, 60), ("FM rule", 1.0, 60), ("FM x1.15", 1.15, 60), ("pack 80 Wh", 1.0, 80), ("pack 100 Wh", 1.0, 100)):
        e = evaluate(key, SEL[key], fm, wh, legs_on=False)
        HOV[key][lab] = dict(t=e["h"]["res"]["full"]["t"], t_ann=e["h"]["res"]["annulus"]["t"], QR=e["h"]["worst"], TM=e["h"]["TM"], M=e["h"]["M"])
        P(f"  {key} {lab:22s}: M {e['h']['M']:.2f} kg, hover {e['h']['res']['full']['t']:.2f} min (annulus {e['h']['res']['annulus']['t']:.2f}), "
          f"Q/continuous {e['h']['worst']:.2f}, thrust margin {e['h']['TM']:.2f} [calc]")

# ------------------------------------------------------------------ write json for the report and figures
def strip(e):
    o = {k: v for k, v in e.items() if k not in ("gA", "gB", "leg_rows")}
    o["geomA"] = {k: e["gA"][k] for k in ("r0", "R", "polar", "tc", "cbar", "z")}; o["geomA"]["st"] = e["gA"]["st"]
    o["geomB"] = {k: e["gB"][k] for k in ("r0", "R", "polar", "tc", "cbar", "z")}; o["geomB"]["st"] = e["gB"]["st"]
    o["skew"] = {str(k): v for k, v in e["skew"].items()}
    return o
J = dict(knee=KNEE, selected_polar=SEL, cand={k: strip(RES[k]) for k in RES}, scores=rows, totals=tot, rank=rank, gate_rank=grank,
         sensitivity=SENS, hover_cases=HOV, cand_def={k: {kk: vv for kk, vv in CAND[k].items()} for k in CAND},
         v3_corrected=V3K)
json.dump(J, open(os.path.join(HERE, "final_round2.json"), "w"), indent=1, default=lambda o: float(o) if isinstance(o, (np.floating, np.integer)) else str(o))
P("\nwrote final_round2.json")
