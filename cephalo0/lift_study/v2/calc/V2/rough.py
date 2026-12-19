#!/usr/bin/env python3
"""Cephalo-0 lift study v2, ROUGH ESTIMATE of variant V2:
Feather-yoke quad (tapered hybrid arms, root roll = blade feather = leg ab/ad, pogo power, Hirth park).

Run: python3 rough.py   (numpy; imports ../legs/legs_sweep.py read-only for the crawl model)
Writes rough_out.txt and rough.json next to this file.

Tags: [repo] project or repo file, [repo-web] price or spec that a repo/project file quotes from
search-result text (the URL is the one that file gives; this session could not open vendor pages:
seeedstudio.com and cubemars.com fail DNS here), [calc] computed here, [guessed] no source.
Nothing is measured.
"""
import importlib.util, json, math, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = []
def P(*a):
    s = " ".join(str(x) for x in a); OUT.append(s); print(s)

# ------------------------------------------------------------------ constants [criteria]
G, RHO, RS = 9.81, 1.2, 0.150
ETA, P_FIX, E_WH = 0.83, 30.0, 60.0
Q_LIM = 3.6                 # N m ESC limit per rotor [repo rev6]
CL = 0.538                  # [repo v2 arm_form_sweep, calibrated on rev6 rotor A]
CORE = 3.50 * 1.05          # kg [repo, criteria C1 rule]
PETG = 1.27e3               # kg/m3 [repo rev6]
SKIN = 1.2e-3               # m [criteria rule]
RIB = 1.45                  # skin x 1.45 [criteria rule]
HW_KN, WIRE = 4.0e-3, 1.5e-3   # kg per segment [criteria rule, guessed]
TOGGLE = 8.0e-3             # kg per knuckle toggle crank-rocker [repo v2 locks O7, guessed]
L0 = 0.015                  # m root hinge to first segment [repo v2 arm_form, guessed]

# motors: mass kg, stall N m, size (L, W along shaft?, H) mm per arm_form; price USD
MOT = {
 "STS3215": dict(m=0.055, stall=2.94, thick=24.7, length=45.2, width=35.0, usd=22.00,
     src="[repo-web buy-sheet: Seeed USD 22.00 https://www.seeedstudio.com/STS3215-30KG-Serial-Servo-p-6340.html ; 45.2x24.7x35 mm, 55 g, 12 V, stall 2.7 A]"),
 "STS3032": dict(m=0.020, stall=0.441, thick=12.1, length=23.2, width=28.5, usd=41.66,
     src="[repo v2 arm_form_sweep search summary: RobotShop USD 41.66, 20 g, 4.5 kg.cm at 6 V, 23.2x12.1x28.5 mm]"),
}
for v in MOT.values(): v["cont"] = v["stall"] / 3.0      # [repo v2 convention]

# ------------------------------------------------------------------ geometry
# Primary geometry G1: rev6.1 hinge polars A 54, B 66 deg from the bottom pole [repo legs_up], the same hips
# the legs_sweep model uses.  All four arms stow UP toward the mast (4 slots), B up through the upper body.
# Check geometry G2 (the variant as written, arm_form layout): A 60 up, B 90 down to the pole.
GEOM = {"G1": {"A": 54.0, "B": 66.0, "B_dir": "up"}, "G2": {"A": 60.0, "B": 90.0, "B_dir": "down"}}
MAST_KEEP = 25.0            # deg from the top pole [repo v2 arm_form, guessed]
CLEAR = 0.040               # belly clearance [repo v2 legs_sweep, guessed]

SEG1 = (0.058, 0.078, 0.028, "STS3215")        # variant: 58 x 78 x 28, knee motor
SEGT = (0.040, 0.065, 0.0155, "STS3032")       # variant: 40 x 65 x 15.5
SEGE = (0.040, 0.065, 0.0155, None)            # tip segment, no motor
ARMS = {"A": [SEG1, SEGT, SEGT, SEGT, SEGE],   # L 218, knuckles: knee + 3 distal
        "B": [SEG1, SEGT, SEGT, SEGE]}         # L 178, one distal segment dropped -> knee + 2 distal

def seg_mass(s, c, t, mot, knuckle_out):
    area = 2 * c * s + 2 * s * t + c * t
    frame = area * SKIN * PETG * RIB
    m = frame + HW_KN + WIRE + (MOT[mot]["m"] if mot else 0.0) + (TOGGLE if knuckle_out else 0.0)
    return m, frame

# root group per arm (rides on the rotor at about the root radius)
ROOT = {  # kg
 "hip pitch STS3215": MOT["STS3215"]["m"],
 "hip roll / feather STS3215": MOT["STS3215"]["m"],
 "root fitting + lock bolt hw [repo v2 arm_form ROOT_FIT, guessed]": 0.035,
 "roll yoke: 51100 + 2 radial bearings + housing [repo v2 legs_sweep YOKE_HW, guessed]": 0.045,
 "printed 2:1 (pitch) + 3:1 (feather) gear pairs [repo v2 legs_sweep 2 x GEAR_HW, guessed]": 0.030,
 "root over-centre toggle [repo v2 locks O7, guessed]": 0.008,
 "min-pitch stop + detent [guessed]": 0.004,
}
M_ROOT = sum(ROOT.values())

SHELL = {  # kg, every shell-side or body addition beyond rev-core (tagged)
 "rotor packs 2 x 2S 300 mAh LiPo [guessed 20 g each]": 0.040,
 "rotor 12 V boost + 6 V buck + ORing, 2 rotors [guessed 12 g each]": 0.024,
 "rotor ESP32 + half-duplex bus adapter, 2 rotors [guessed 8 g each]": 0.016,
 "rotor balance masses opposite the packs [guessed 10 g each]": 0.020,
 "pogo blocks, rotor + body halves, 2 interfaces [guessed 10 g each half]": 0.040,
 "body 12 V 20 A buck feeding the pogo rail [guessed]": 0.030,
 "Hirth face clutch: 4 printed rings [repo v2 locks O2 ring 19.2 g each]": 4 * 0.0192,
 "Hirth engage: 1 STS3215 + cam + springs [guessed design completion]": 0.055 + 0.015,
 "centrifugal ratchet pawl backup [repo v2 locks O8, guessed 45 g]": 0.045,
 "Cardan gimbal: 2 STS3215 + ring + 4 bearings [55 g each looked-up via repo; 70 g guessed]": 0.110 + 0.070,
}
M_SHELL = sum(SHELL.values())

def arm_detail(name):
    segs = ARMS[name]
    ms, frames = [], []
    for i, (s, c, t, mot) in enumerate(segs):
        knuckle_out = i < len(segs) - 1
        m, f = seg_mass(s, c, t, mot, knuckle_out); ms.append(m); frames.append(f)
    return ms

m_segs = {g: arm_detail(g) for g in ARMS}
m_arm = {g: sum(m_segs[g]) + M_ROOT for g in ARMS}
M = CORE + 2 * m_arm["A"] + 2 * m_arm["B"] + M_SHELL
T = M * G
P("== MASS BUDGET")
P(f"core 3.50 x 1.05 = {CORE:.3f} kg [repo]")
for g in ARMS:
    P(f"arm {g}: segments {[round(x*1e3,1) for x in m_segs[g]]} g, root group {M_ROOT*1e3:.0f} g, arm total {m_arm[g]*1e3:.0f} g [calc rule]")
P("root group per arm:", {k: round(v * 1e3) for k, v in ROOT.items()})
P("shell/body additions:", {k: round(v * 1e3, 1) for k, v in SHELL.items()}, f"sum {M_SHELL*1e3:.0f} g")
P(f"M = {M:.3f} kg, T = {T:.1f} N [calc]")

# ------------------------------------------------------------------ C1 hover
def tc_weighted(segs, r0):
    num = den = 0.0; rc = r0
    for s, c, t, _ in segs:
        w = (rc + s) ** 3 - rc ** 3; num += w * t / c; den += w; rc += s
    return num / den

def fm_of(tc):
    return 0.45 if tc <= 0.24 else (0.40 if tc <= 0.30 else 0.33)

def rotor(gname, polar):
    segs = ARMS[gname]
    rr = RS * math.sin(math.radians(polar)); r0 = rr + L0
    L = sum(s[0] for s in segs); R = r0 + L
    c_mean = sum(s[0] * s[1] for s in segs) / L
    Tr = T / 2
    om = math.sqrt(Tr / (0.5 * RHO * CL * 2 * c_mean * (R ** 3 - r0 ** 3) / 3))
    # centrifugal: root pin carries all segments; knuckle-1 pin carries segments 2..n
    rc, F, F1, g_out, r_out = r0, 0.0, 0.0, 0.0, 0.0
    for i, ((s, c, t, mot), m) in enumerate(zip(segs, m_segs[gname])):
        rmid = rc + s / 2
        F += m * om ** 2 * rmid
        if i >= 1: F1 += m * om ** 2 * rmid
        if mot: g_out, r_out = om ** 2 * rmid / G, rmid
        rc += s
    # feather thrust bearing also carries the hip-pitch servo + gear riding on the yoke (r ~ rr) [calc]
    F_feather = F + (MOT["STS3215"]["m"] + 0.015 + 0.035) * om ** 2 * rr
    # propeller (tennis racket) moment about the feather axis at 16 deg [calc as arm_form]
    I_ch = sum(m * (c ** 2 - t ** 2) / 12 for (s, c, t, _), m in zip(segs, m_segs[gname]))
    Mprop = om ** 2 * I_ch * math.sin(math.radians(16)) * math.cos(math.radians(16))
    return dict(rr=rr, r0=r0, R=R, L=L, om=om, rpm=om * 60 / 2 / math.pi, F_root=F, F_k1=F1,
                F_feather=F_feather, g_out=g_out, r_out=r_out, Mprop=Mprop, tc=tc_weighted(segs, r0))

def hover(rot):
    Rs = [rot["A"]["R"], rot["B"]["R"]]
    A_full = math.pi * (Rs[0] ** 2 + Rs[1] ** 2) / 2
    A_ann = A_full - math.pi * RS ** 2
    tc = (rot["A"]["tc"] + rot["B"]["tc"]) / 2
    fm = fm_of(tc)
    # rotor-side hold power in flight (drawn from the rotor packs, counted on the bus per the method):
    # idle bus servos 0.08 A x 12 V each [repo v2 shell_drive guessed]; feather servo 0.3 A x 12 V each [repo v2 pitch_mech guessed]
    n_idle = {"A": 2 * (len(ARMS["A"]) - 1 + 1), "B": 2 * (len(ARMS["B"]) - 1 + 1)}   # hip pitch + knuckles per arm
    hold = {g: n_idle[g] * 0.08 * 12 + 2 * 0.3 * 12 for g in ("A", "B")}
    res = {}
    for lab, A in (("full", A_full), ("annulus", A_ann)):
        Pi = T ** 1.5 / math.sqrt(2 * RHO * A)
        Ps = Pi * 1.28 / fm
        Pb = Ps / ETA + P_FIX + hold["A"] + hold["B"]
        res[lab] = dict(A=A, Pi=Pi, Ps=Ps, Pb=Pb, t=E_WH * 60 / Pb)
    Q = {g: res["full"]["Ps"] / 2 / rot[g]["om"] for g in ("A", "B")}
    return res, fm, tc, Q, hold

results = {}
for gname, gg in GEOM.items():
    rot = {"A": rotor("A", gg["A"]), "B": rotor("B", gg["B"])}
    h, fm, tc, Q, hold = hover(rot)
    results[gname] = (rot, h, fm, tc, Q, hold)

rot, h, fm, tc, Q, hold = results["G1"]
P("\n== C1 HOVER (G1 primary)")
P(f"R_tip A {rot['A']['R']*1e3:.1f} mm, B {rot['B']['R']*1e3:.1f} mm; r_root A {rot['A']['r0']*1e3:.1f}, B {rot['B']['r0']*1e3:.1f} [calc]")
P(f"A full = {h['full']['A']:.4f} m2, annulus {h['annulus']['A']:.4f} m2 [calc]")
P(f"thrust-weighted t/c A {rot['A']['tc']:.3f}, B {rot['B']['tc']:.3f} -> FM {fm} [calc + guessed rule]")
P(f"rotor-side hold power A {hold['A']:.1f} W, B {hold['B']:.1f} W [calc, guessed currents]")
for lab in ("full", "annulus"):
    x = h[lab]; P(f"{lab}: P_ideal {x['Pi']:.0f} W, P_shaft {x['Ps']:.0f} W, bus {x['Pb']:.0f} W, hover {x['t']:.2f} min [calc]")
P(f"rpm A {rot['A']['rpm']:.0f}, B {rot['B']['rpm']:.0f}; tip speed A {rot['A']['om']*rot['A']['R']:.1f}, B {rot['B']['om']*rot['B']['R']:.1f} m/s [calc]")
QR = {g: Q[g] / Q_LIM for g in Q}
P(f"Q A {Q['A']:.2f} N m ({QR['A']:.2f} of 3.6), B {Q['B']:.2f} N m ({QR['B']:.2f}) [calc]")
t_min = h["full"]["t"]
c1 = 10 * min(1, max(0, (t_min - 1.5) / 2.0))
worst_q = max(QR.values())
if worst_q > 1.0: c1 = 0.0
elif worst_q > 0.9: c1 = min(c1, 3.0)
P(f"C1 score {c1:.2f} (worst torque ratio {worst_q:.4f}; rule: 0 if > 1.00, cap 3 if > 0.90)")
P(f"  knife edge: at ratio <= 1.00 the score would be min(3, {10*min(1,max(0,(t_min-1.5)/2)):.2f}) = {min(3.0, 10*min(1,max(0,(t_min-1.5)/2))):.2f} [calc]")
# what it takes: mass at which worst Q = 1.0 and 0.9 (Q ~ M^1.5 / Omega, Omega ~ M^0.5 -> Q ~ M) [calc]
P(f"  Q scales ~ M (P~M^1.5, Omega~M^0.5): M for Q_worst 1.00 -> {M/worst_q:.2f} kg, 0.90 -> {M*0.9/worst_q:.2f} kg [calc]")
r2 = results["G2"]
P(f"G2 check (variant as written, A 60 / B 90): hover {r2[1]['full']['t']:.2f} min, Q A {r2[4]['A']:.2f} B {r2[4]['B']:.2f} N m [calc]")

# ------------------------------------------------------------------ stow arcs
P("\n== STOW ARCS")
import math as _m
for gname, gg in GEOM.items():
    cmax = 0.078
    n_up = 4 if gg["B_dir"] == "up" else 2
    phi_top = max(MAST_KEEP, _m.degrees(_m.asin(n_up * cmax / (2 * _m.pi * RS))))
    arcA = RS * _m.radians(180 - phi_top - gg["A"])
    if gg["B_dir"] == "up":
        arcB = RS * _m.radians(180 - phi_top - gg["B"])
    else:
        phi_bot = _m.degrees(_m.asin(2 * cmax / (2 * _m.pi * RS)))
        arcB = RS * _m.radians(gg["B"] - phi_bot)
    needA = 0.218 + L0; needB = 0.178 + L0
    P(f"{gname}: arc A {arcA*1e3:.0f} vs need {needA*1e3:.0f} -> margin {(arcA-needA)*1e3:.0f} mm; arc B ({gg['B_dir']}) {arcB*1e3:.0f} vs {needB*1e3:.0f} -> {(arcB-needB)*1e3:.0f} mm [calc]")

# ------------------------------------------------------------------ C2 legs (legs_sweep model)
spec = importlib.util.spec_from_file_location("legs_sweep", os.path.join(HERE, "..", "legs", "legs_sweep.py"))
LS = importlib.util.module_from_spec(spec); spec.loader.exec_module(LS)
W = T
RF, STRIDE = 0.185, 0.060          # [repo v2 legs_sweep design choice]
crawl = LS.crawl_quad(RF, STRIDE, beta=0.85, sway=True, sway_max=0.045)
margin = crawl["margin"] - 0.0015
P("\n== C2 WALKING (legs_sweep crawl, duty 0.85, sway cap 45 mm, rf 185, stride 60)")
P(f"sim margin {crawl['margin']*1e3:.1f} mm, sway used {crawl['sway']*1e3:.0f} mm, minus CG tol 1.5 -> {margin*1e3:.1f} mm; fmax {crawl['fmax']:.3f} W = {crawl['fmax']*W:.1f} N [calc]")
a_f = 0.058
b_g = {"A": 0.120, "B": 0.112}     # A: segs 2-4 to knuckle-4 pin (seg 5 is the toe); B: tip contact, 8 mm barrel back off [calc approx]
leg_res = {}
for gname, gg in GEOM.items():
    LS.HIPS = {"A": LS.hip(gg["A"]), "B": LS.hip(gg["B"])}
    legs = {}
    for leg, az in crawl["az"].items():
        grp = crawl["grp"][leg]
        legs[leg] = LS.leg_torques("roll", crawl["samples"][leg], az, grp, W, a_f, b_g[grp], RF)
    hipJ = max(l["hip"] for l in legs.values()); knee = max(l["knee"] for l in legs.values()); lat = max(l["lat"] for l in legs.values())
    reach = {k: l["reach_ok"] for k, l in legs.items()}
    lift = {g2: LS.foot_lift(g2, RF - LS.HIPS[g2][0], a_f, b_g[g2]) for g2 in ("A", "B")}
    leg_res[gname] = dict(hipJ=hipJ, knee=knee, lat=lat, reach=reach, lift=lift,
                          ranges={k: dict(lat=[round(x) for x in l["yaw_rng"]], q1=[round(x) for x in l["q1"]], q2=[round(x) for x in l["q2"]]) for k, l in legs.items()})
    P(f"{gname}: hip pitch joint {hipJ:.2f} N m, knee {knee:.2f}, roll {lat:.2f}; reach {reach}; 30 mm foot lift (hip, knee deg) {lift} [calc]")
# G2 reach with lower belly clearance
for clr in (0.040, 0.030, 0.020):
    LS.Z_FLOOR = -(RS + clr); LS.HIPS = {"A": LS.hip(60.0), "B": LS.hip(90.0)}
    hr, hz = LS.HIPS["B"]; dz = LS.Z_FLOOR + LS.BARREL - hz
    d = math.hypot(RF - hr, dz)
    P(f"G2 B leg (root polar 90): belly {clr*1e3:.0f} mm needs reach {d*1e3:.0f} mm vs a+b {(a_f+b_g['B'])*1e3:.0f} mm; 30 mm lift {LS.foot_lift('B', RF-hr, a_f, b_g['B'])} [calc]")
LS.Z_FLOOR = -(RS + CLEAR)
L1 = leg_res["G1"]
servo = {"hip pitch (STS3215, 2:1)": float(L1["hipJ"]) / 2, "hip roll (STS3215, 3:1)": float(L1["lat"]) / 3, "knee (STS3215, 1:1)": float(L1["knee"])}
ratios = {k: v / MOT["STS3215"]["cont"] for k, v in servo.items()}
P("servo torque N m:", {k: round(v, 2) for k, v in servo.items()})
P("ratio to continuous (stall/3 = 0.98):", {k: round(v, 2) for k, v in ratios.items()})
P("distal STS3032 knuckles: on their back stops in stance -> 0 [criteria rule]; if the stop sense is wrong: "
  f"{W*crawl['fmax']*0.15*0.065:.2f} N m = {W*crawl['fmax']*0.15*0.065/MOT['STS3032']['cont']:.2f} x cont [calc, arm_form 0.15 x 65 mm lever, guessed]")
worst = max(ratios.values())
tq_pts = 3.0 if worst <= 0.8 else max(0.0, 3.0 * (1.5 - worst) / 0.7)
mg_pts = 4 * min(1, max(0, margin / 0.080))
dof_pts = 3.0
c2 = mg_pts + tq_pts + dof_pts
# speed: swing = lift+lower by hip pitch (30 deg joint = 60 deg servo at 2:1 each) + roll reposition
roll_rng = max(l["lat"][1] - l["lat"][0] for l in L1["ranges"].values())
t_roll = roll_rng * 3 / 60 * 0.222
sw_seq = 2 * 0.222 + t_roll; sw_ovl = max(2 * 0.222, t_roll) + 0.1
v_seq = STRIDE / (sw_seq / (1 - 0.85)); v_ovl = STRIDE / (sw_ovl / (1 - 0.85))
P(f"roll range {roll_rng} deg -> {t_roll:.2f} s at 3:1; swing {sw_seq:.2f} s (sequential) / {sw_ovl:.2f} s (overlapped); speed {v_seq*1e3:.1f}-{v_ovl*1e3:.1f} mm/s [calc, 0.222 s/60 deg search summary]")
P(f"C2 score {c2:.2f} = margin {mg_pts:.2f} + torque {tq_pts:.2f} (worst {worst:.2f}) + DOF {dof_pts}")

# ------------------------------------------------------------------ C3 flight control
P("\n== C3 FLIGHT CONTROL")
m_c, Lc, dl = 1.2, 0.100, 15.0      # chassis kg, pivot-CG m, tilt deg [repo v2 flight_control_rolling option 5, guessed]
auth = T * (m_c / M) * Lc * math.sin(math.radians(dl))
hold_deg = math.degrees(auth / 4.2)
err = (0.3, 0.5)                    # encoder feather category [repo v2 pitch sweep]; bushed bore 0.14-0.72 shown too
oneP = [0.27 * e for e in err]
P(f"gimbal authority {auth:.3f} N m per axis ({m_c} kg x {Lc*1e3:.0f} mm x sin {dl}); gimbal servo hold {m_c*G*Lc*math.sin(math.radians(dl)):.2f} N m vs STS3215 cont 0.98 [calc]")
P(f"take-off hold angle {hold_deg:.2f} deg (needs 5; sits on spinning cap A, so no fixed pad) [calc]")
P(f"1P moment {oneP[0]:.3f}-{oneP[1]:.3f} N m (encoder feather 0.3-0.5 deg) vs 0.5 x authority {0.5*auth:.3f}; with bushed-bore 0.72 deg: {0.27*0.72:.3f} [calc]")
P("collective: yes (per-blade feather servo); yaw: diff rpm 0.13 N m per 1 % [repo] + differential collective")
# differential collective yaw: dQ/dtheta ~ 2 Q/theta around 16 deg? use torque ~ theta^1.5 for induced-dominated [guessed]
dQ = 1.5 * Q["A"] / 16.0
P(f"differential collective yaw ~ {dQ:.2f} N m per deg per rotor (Q ~ theta^1.5, guessed scaling)")
c3 = 5 * min(1, auth / 0.56) + 2 + (2 if oneP[1] < 0.5 * auth else 0) + (1 if hold_deg >= 5 else 0)
P(f"C3 score {c3:.2f}")

# ------------------------------------------------------------------ C4 BOM
P("\n== C4 BOM (bought)")
n15 = 4 * 3 + 2 + 1        # hip pitch, roll, knee per arm + 2 gimbal + 1 Hirth cam
n32 = 2 * 3 + 2 * 2
n_kn = 2 * 4 + 2 * 3
BOM = [
 ("CubeMars RO80 KV105 Hall", 2, 137.99, "[repo-web buy-sheet: openelab https://openelab.io/a/s/products/cubemars-ro80-kv105-hall ; CubeMars USD 104.90 sold out]"),
 ("Shelf FOC ESC with Hall input, 8S, >= 50 A peak (VESC-class)", 2, 110.0, "[guessed]"),
 ("Feetech STS3215 12 V", n15, 22.00, MOT["STS3215"]["src"]),
 ("Feetech STS3032 6 V", n32, 41.66, MOT["STS3032"]["src"]),
 ("Waveshare bus servo adapter", 3, 4.99, "[repo-web buy-sheet https://waveshare.com/bus-servo-adapter-a.htm]"),
 ("ESP32 dev board (2 rotor + 1 body)", 3, 8.0, "[guessed]"),
 ("2S 300 mAh LiPo (2 + 2 spare)", 4, 7.0, "[guessed]"),
 ("12 V boost 3 A + 6 V buck 5 A modules per rotor", 4, 6.0, "[guessed]"),
 ("12 V 20 A buck (body, pogo rail)", 1, 20.0, "[guessed]"),
 ("pogo pin connector pairs, 16-way", 2, 10.0, "[guessed]"),
 ("51100 thrust bearing (C0 14 kN per v2 pitch_mech)", 4, 2.0, "[guessed price]"),
 ("6800ZZ radial bearing", 8, 1.5, "[guessed]"),
 ("MR63-class knuckle bearings", 2 * n_kn, 0.6, "[guessed]"),
 ("flanged bronze/polymer bushes", 24, 0.5, "[guessed]"),
 ("steel dowel pin assortment 3-5 mm", 1, 15.0, "[guessed]"),
 ("ball spring plungers (detents)", 20, 0.8, "[guessed]"),
 ("main pack 2 x 4S 2700 mAh in series (60 Wh usable class)", 2, 45.0, "[guessed]"),
 ("flight controller with IMU", 1, 40.0, "[guessed]"),
 ("rotor main bearings, thin-section", 4, 12.0, "[guessed]"),
 ("gimbal bearings 688ZZ", 4, 1.0, "[guessed]"),
 ("Hirth/pawl springs and cam hardware", 1, 5.0, "[guessed]"),
 ("fasteners + heat-set inserts kit", 1, 30.0, "[guessed]"),
 ("wire, connectors", 1, 25.0, "[guessed]"),
 ("PETG filament 2 kg", 2, 20.0, "[guessed]"),
]
tot = 0.0; n_bought = 0
for name, q, u, tag in BOM:
    tot += q * u; n_bought += q
    P(f"  {q:3d} x {name}: {u:.2f} -> {q*u:.2f} USD {tag}")
P(f"bought BOM {tot:.0f} USD, {n_bought} bought items [calc]")
printed = dict(shell_sections_split_2_each=6, mast_eye_body=4, segments=2 * 5 + 2 * 4, root_yokes_fittings=4 * 3, gears=4 * 4,
               toggles=n_kn + 4, hirth_rings=4, pawl=2, gimbal_parts=4, chassis_trays=2, pogo_blocks=4, rotor_elec_trays=2)
n_print = sum(printed.values())
act = 2 * 6 + 2 * 5 + 2 + 1 + 2
P(f"printed parts ~{n_print} {printed} [guessed count]; total parts ~{n_bought + n_print}; actuators {act} (22 arm + 2 gimbal + 1 Hirth + 2 RO80)")
ded_ns, ded_fit, ded_big = 0, 0, 0
ded_cost = max(0, int((tot - 1200) // 300))
c4 = max(0, 10 - 2 * ded_ns - ded_fit - ded_big - ded_cost - (1 if act > 30 else 0))
P(f"deductions: non-shelf {ded_ns}, tight-fit {ded_fit}, oversize {ded_big} (shells assumed split in 2 per section; -3 if printed whole), cost {ded_cost}; C4 score {c4}")

# ------------------------------------------------------------------ C5 per joint
P("\n== C5 MOTOR AT EVERY JOINT")
g_out = rot["A"]["g_out"]
mprop_A = rot["A"]["Mprop"]
rows = [
 ("hip pitch", "STS3215 via 2:1", servo["hip pitch (STS3215, 2:1)"] / 2.94, "flight: root toggle on the CF line takes the flap moment", 24.7, 45.2, None, None),
 ("hip roll / feather", "STS3215 via 3:1", max(servo["hip roll (STS3215, 3:1)"], mprop_A / 3) / 2.94,
  f"flight hold {mprop_A:.2f} N m prop moment /3 = {mprop_A/3:.2f} N m continuous", 24.7, 45.2, None, None),
 ("knee (knuckle 1)", "STS3215 1:1 in seg 1", servo["knee (STS3215, 1:1)"] / 2.94, "flight: straight-end toggle + back stop", 24.7, 45.2, 28.0, 58.0),
 ("knuckles 2-4 (A) / 2-3 (B)", "STS3032 in segs 2-4", 0.0, "stance on back stop; stow curl ~0.05 N m = 0.11 stall", 12.1, 23.2, 15.5, 40.0),
]
env_fail = False
for j, mot, r_st, note, th, ln, seg_t, seg_l in rows:
    env = "in shell/yoke (not in a segment)" if seg_t is None else (
        f"thick {th}+4 = {th+4:.1f} vs {seg_t*1:.1f} mm -> {'OK' if th + 4 <= seg_t + 1e-9 else 'FAIL'}; length {ln} vs {seg_l:.0f}+lug OK")
    if seg_t is not None and th + 4 > seg_t: env_fail = True
    P(f"  {j}: {mot}; design torque {r_st:.2f} x stall; {note}; envelope {env}")
P(f"mass per joint incl. structure: A arm {m_arm['A']*1e3:.0f} g / 6 = {m_arm['A']*1e3/6:.0f} g; B {m_arm['B']*1e3:.0f} g / 5 = {m_arm['B']*1e3/5:.0f} g [calc]")
P(f"outer rotor-borne motor (A seg 4 STS3032 at r {rot['A']['r_out']*1e3:.0f} mm): {g_out:.0f} g at hover; B {rot['B']['g_out']:.0f} g [calc]")
c5 = 10 - (1 if env_fail else 0) - int(max(0, g_out - 500) // 500)
P(f"C5 score {c5} (envelope fail {env_fail}: fix by 28.7 / 16.1 mm segments; g steps {int(max(0, g_out-500)//500)})")

# ------------------------------------------------------------------ C6 loads
P("\n== C6 LOADS")
Froot = max(rot["A"]["F_root"], rot["B"]["F_root"]); Fk1 = max(rot["A"]["F_k1"], rot["B"]["F_k1"])
Ff = max(rot["A"]["F_feather"], rot["B"]["F_feather"])
P(f"root pull A {rot['A']['F_root']:.0f} N, B {rot['B']['F_root']:.0f} N; knuckle-1 pull {Fk1:.0f} N; feather bearing {Ff:.0f} N vs 51100 C0 14 kN -> SF {14000/Ff:.1f} [calc; C0 repo v2 pitch_mech]")
Y_DOWEL = 205.0     # MPa, 304 stainless dowel yield, conservative [guessed]
for nm, F, d, tl in (("root pin d5, lugs 2 x 10 mm", Froot, 5.0, 20.0), ("knuckle-1 pin d4, lugs 2 x 8 mm", Fk1, 4.0, 16.0)):
    tau = F / (2 * math.pi * d ** 2 / 4); sb = F / (d * tl)
    P(f"  {nm}: shear {tau:.0f} MPa vs 0.6 x {Y_DOWEL:.0f} = {0.6*Y_DOWEL:.0f}; lug bearing {sb:.1f} MPa vs 39 [calc]")
# Hirth = locks_sweep O2 face dog model, 24 teeth r 40 face 6 [repo v2 locks]
r_d, N_t, fw = 0.040, 24, 6.0
pitch = 2 * math.pi * r_d * 1000 / N_t
Tcap = (N_t / 3) * (pitch / 2 * fw * 0.5 * 39) * r_d
phi = math.degrees(math.atan(0.15))
sepL = 49.8 / r_d * math.tan(math.radians(15 - phi)); sepW = 8.3 / r_d * math.tan(math.radians(15 - phi))
P(f"Hirth capacity {Tcap:.0f} N m: SF walk {Tcap/8.3:.1f}, landing {Tcap/49.8:.1f}; axial separation at 15 deg flank: walk {sepW:.0f} N, landing {sepL:.0f} N -> spring preload sets a slip torque (fuse) [calc]")
P("knuckle landing path: distal knuckles and straight/curled ends -> toggles/stops (yes); knee and hip pitch in the bent stance pose -> servo gears (landing knee moment 18.7-37.4 N m [repo v2 locks] = 6-13 x stall)")
P("rpm parts: no slip ring; pogo pins disengaged in flight; Hirth disengaged; pawl held out by CF above catch speed; feather bearings oscillate only; RO80 no-load 5040 rpm [repo review] vs ~2000 -> none over rating")
P(f"rotor pack g-level at r 40 mm: {rot['B']['om']**2*0.04/G:.0f} g (LiPo pouch under sustained g: risk, not scored)")
c6 = 10 - (1 if Froot > 2000 else 0) - 1
P(f"C6 score {c6} (root pull > 2 kN: {Froot>2000}; knee landing to gears: yes)")

# ------------------------------------------------------------------ C7, C8
P("\n== C7 SKETCH FIT: 10/10 checklist items (see report)")
P("\n== C8 BALL CLOSURE AND ROLLING")
step = 0.040 * math.sin(math.radians(0.18)) * 1e3 + 0.3 + 0.039 * math.sin(math.radians(0.5)) * 1e3
P(f"closure step ~{step:.2f} mm: knuckle toggle 0.18 deg over 40 mm + 0.3 mm print tol + feather backlash 0.5 deg over 39 mm half chord [repo rev6 toggle play, guessed]")
tau = m_c * G * Lc * math.sin(math.radians(dl))
slope = math.degrees(math.asin(tau / (M * G * RS))) - math.degrees(0.01)
c8 = (5 if step <= 1.0 else 2 if step <= 3 else 0) + 5 * min(1, max(0, slope / 5))
P(f"rolling torque {tau:.3f} N m (gimbal bob); slope {slope:.2f} deg; C8 {c8:.2f}")
P("note: A arms stow up across band B into the fixed upper body, so the hub motors cannot turn A+B against the body in ball mode; only the gimbal bob rolls")

summary = dict(M=M, hover_min=t_min, hover_ann=h["annulus"]["t"], Q=Q, QR=QR, rpm={g: rot[g]["rpm"] for g in rot}, C1=c1, C2=c2,
               margin_mm=margin * 1e3, hip_servo=servo["hip pitch (STS3215, 2:1)"], C3=c3, C4=c4, bom=tot, C5=c5, g_out=g_out,
               C6=c6, root_pull=Froot, C7=10, C8=c8, actuators=act)
with open(os.path.join(HERE, "rough.json"), "w") as f: json.dump(summary, f, indent=1, default=float)
with open(os.path.join(HERE, "rough_out.txt"), "w") as f: f.write("\n".join(OUT) + "\n")
