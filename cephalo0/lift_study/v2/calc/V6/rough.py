#!/usr/bin/env python3
"""Cephalo-0 lift study v2, ROUGH ESTIMATE of variant V6:
Minimal rotor-yaw shuffle quad. 4 arms x 4 segments (fat root 60 x 75 x 30 with an STS3250 knee,
3 thin 40 x 65 x 15.5 with STS3032 in knuckles 2-3), hip pitch STS3250 via 2:1 in the shell.
A pair and B pair each collinear. Cap A and band B coax on RO80 hubs. Pogo power at park + small
rotor packs. One STS3215 pinion per rotor on a printed ring gear (cam-disengaged in flight) yaws the
parked rotor and so its leg pair. Canted exit hinge 16 deg, bushed, boss stop (O1b). Cam ring with
self-locking 8 deg wedge keys (locks O3), one STS3215 per rotor. Battery 2-axis slide +-60 mm.

Run: python3 rough.py   (numpy; imports ../legs/legs_sweep.py read-only for ik2 and margin_poly)
Writes rough_out.txt and rough_out.json next to this file.

Tags: [repo] repo or project file, [repo-web] a price or spec that a repo/project file quotes from a
vendor page or search summary (URL as that file gives it; vendor hosts are blocked from this session:
openelab.io, seeedstudio.com, cubemars.com refused by the proxy on 2026-12-17, so NOTHING here is
[looked-up] by this agent), [calc] computed here, [guessed] no source. Nothing is measured.
Method copied from ../V3/rough.py and ../V4/rough.py so the variants score on the same rules.
"""
import importlib.util, json, math, os

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = []
def P(*a):
    s = " ".join(str(x) for x in a); OUT.append(s); print(s)
def clamp(x, a=0.0, b=1.0):
    return max(a, min(b, x))

# ------------------------------------------------------------------ constants [criteria]
G, RHO, RS = 9.81, 1.2, 0.150
ETA, P_FIX, E_WH = 0.83, 30.0, 60.0
Q_LIM = 3.6                 # N m per rotor, RO80 + ESC limit [repo rev6]
CL = 0.538                  # [repo v2 arm_form_sweep, calibrated on rev6 rotor A]
CORE = 3.50 * 1.05          # kg [repo, criteria C1 rule]
PETG = 1.27e3               # kg/m3 [repo rev6]
SKIN, RIB = 1.2e-3, 1.45    # [criteria rule]
HW_KN, WIRE = 4.0e-3, 1.5e-3   # kg per segment [criteria rule, guessed]
DETENT = 2.0e-3             # kg ball-plunger detent per knuckle [guessed, v2 locks O6 "2-4 g"]
L0 = 0.015                  # m root hinge to first segment [repo v2 arm_form, guessed]
NB = 2                      # arms per rotor [variant]

CAT = "[repo joint-study/catalog/servo_and_tip_sources.json]"
MOT = {
 "STS3250": dict(m=0.0745, stall=4.903, thick=24.72, length=45.22, shaft=35.0, usd=99.0,
     src="[repo-web v2 legs_sweep: openelab search summary USD 99; catalog lists openelab EUR 93.45 "
         "https://openelab.io/products/feetech-sts3250-c002-servo-12v and rcdrone USD 125; 74.5 g, 45.22x24.72x35 mm, 12 V " + CAT + "]"),
 "STS3215": dict(m=0.055, stall=2.942, thick=24.7, length=45.2, shaft=35.0, usd=22.0,
     src="[repo-web v2 V2/V4: Seeed USD 22.00 https://www.seeedstudio.com/STS3215-30KG-Serial-Servo-p-6340.html ; 55 g, 45.2x24.7x35 mm " + CAT + "]"),
 "STS3032": dict(m=0.020, stall=0.441, thick=12.1, length=23.2, shaft=28.5, usd=41.66,
     src="[repo-web v2 arm_form_sweep: RobotShop USD 41.66; 20 g, 23.2x12.1x28.5 mm, 6 V " + CAT + "]"),
}
for v in MOT.values():
    v["cont"] = v["stall"] / 3.0      # continuous = stall/3 [criteria]

# ------------------------------------------------------------------ geometry [variant / repo]
POLAR = {"A": 54.0, "B": 66.0}   # hinge polar from the bottom pole: rev6.1 A exit hinge, B body hinge [repo legs_up via v2 legs_sweep]
MAST_KEEP = 25.0                 # deg from the top pole [repo v2 arm_form, guessed]
CLEAR = 0.040                    # belly clearance standing [repo v2 legs_sweep, guessed]
SEG1 = (0.060, 0.075, 0.030, "STS3250")      # fat root segment, knee motor (knuckle 1) [variant]
SEG2 = (0.040, 0.065, 0.0155, "STS3032")     # knuckle 2 motor [variant]
SEG3 = (0.040, 0.065, 0.0155, "STS3032")     # knuckle 3 motor [variant]
SEG4 = (0.040, 0.065, 0.0155, None)          # tip / toe, no motor [variant]
ARM = [SEG1, SEG2, SEG3, SEG4]
L_ARM = sum(s[0] for s in ARM)               # 0.180 m [calc]

def seg_mass(s, c, t, mot, knuckle_out):
    area = 2 * c * s + 2 * s * t + c * t                      # two plan faces, two side walls, one end wall [v2 rule]
    frame = area * SKIN * PETG * RIB
    return frame + HW_KN + WIRE + (MOT[mot]["m"] if mot else 0.0) + (DETENT if knuckle_out else 0.0)

ROOT = {  # kg per arm at the hip, rides on the rotor at about r 0.09-0.12 m
 "hip pitch STS3250 (2:1) [repo catalog 74.5 g]": MOT["STS3250"]["m"],
 "printed 2:1 spur pair + shaft + 2 bearings [repo v2 legs_sweep GEAR_HW, guessed]": 0.015,
 "root fitting at the canted exit hinge [repo v2 arm_form ROOT_FIT, guessed]": 0.035,
 "2 flanged bronze bushes + boss stop (O1b) [guessed 2 g each + 4 g]": 0.008,
 "arm-root wedge key with 2 steel dowel faces [guessed]": 0.012,
}
M_ROOT = sum(ROOT.values())

SHELL = {  # kg, shell-side or body additions beyond the core
 "rotor packs 2 x 2S 300 mAh LiPo [guessed 20 g each]": 0.040,
 "rotor boards 2 x (ESP32 + bus adapter + 12 V boost / 6 V buck) [guessed 15 g each]": 0.030,
 "pogo blocks 2 rotors, pins on rotor + PCB ring track on body, cam-lifted [guessed 16 g each]": 0.032,
 "body 12 V 20 A buck feeding the pogo rail [guessed, V2/V4 value 30 g; 20 g here]": 0.020,
 "index drive 2 x (STS3215 + pinion + printed ring gear) [repo v2 legs_sweep SHELL_INDEX 75 g]": 2 * 0.075,
 "pinion disengage cam + spring, 2 rotors [guessed 10 g each]": 0.020,
 "cam ring + 2 wedge keys per rotor [repo v2 locks_sweep O3 60 g]": 2 * 0.060,
 "cam-ring STS3215 per rotor [repo-web 55 g; counted separately in case the 60 g excludes it]": 2 * MOT["STS3215"]["m"],
 "battery slide 2nd axis + longer travel: MGN7 rail, carriage, STS3215 [V3 value 75 g + 10 g guessed]": 0.085,
}
M_SHELL = sum(SHELL.values())

m_segs = [seg_mass(*sg, knuckle_out=(i < len(ARM) - 1)) for i, sg in enumerate(ARM)]
m_arm_out = sum(m_segs)
m_arm = m_arm_out + M_ROOT
M = CORE + 4 * m_arm + M_SHELL
T = M * G
P("== MASS BUDGET (C1 step 1)")
P(f"core 3.50 x 1.05 = {CORE:.3f} kg [repo]")
P(f"segments {[round(x*1e3,1) for x in m_segs]} g (frame = area x 1.2 mm x 1270 x 1.45, +4 g hw +1.5 g wire +2 g detent, + motor) [calc rule]")
P(f"arm outboard {m_arm_out*1e3:.0f} g + root group {M_ROOT*1e3:.0f} g = {m_arm*1e3:.0f} g per arm, x4 = {4*m_arm*1e3:.0f} g [calc]")
P("root group per arm (g):", {k: round(v * 1e3, 1) for k, v in ROOT.items()})
P("shell/body additions (g):", {k: round(v * 1e3, 1) for k, v in SHELL.items()}, f"sum {M_SHELL*1e3:.0f} g")
P(f"M = {M:.3f} kg, T = {T:.1f} N [calc]  (rev6.1 park pins / slip rings in the core NOT subtracted: conservative)")

# ------------------------------------------------------------------ C1 hover
def tc_weighted(r0):
    num = den = 0.0; rc = r0
    for s, c, t, _ in ARM:
        w = (rc + s) ** 3 - rc ** 3; num += w * t / c; den += w; rc += s
    return num / den

def fm_of(tc):
    return 0.45 if tc <= 0.24 else (0.40 if tc <= 0.30 else 0.33)   # [guessed rule, v2]

def rotor(polar, Mtot):
    rr = RS * math.sin(math.radians(polar)); r0 = rr + L0; R = r0 + L_ARM
    c_mean = sum(s[0] * s[1] for s in ARM) / L_ARM
    Tr = Mtot * G / 2
    om = math.sqrt(Tr / (0.5 * RHO * CL * NB * c_mean * (R ** 3 - r0 ** 3) / 3))
    rc, F, Fk1, g_out, r_out = r0, 0.0, 0.0, 0.0, 0.0
    for i, ((s, c, t, mot), m) in enumerate(zip(ARM, m_segs)):
        rmid = rc + s / 2
        F += m * om ** 2 * rmid
        if i >= 1: Fk1 += m * om ** 2 * rmid
        if mot: g_out, r_out = om ** 2 * rmid / G, rmid
        rc += s
    # lift moment and natural coning at knuckles 1-3 if free [calc, v2 arm_form method]
    Tb = Tr / NB; kl = Tb / ((R ** 3 - r0 ** 3) / 3)
    kn = {}
    rk = r0
    for j in range(3):
        rk += ARM[j][0]
        Ml = 0.0; n = 300; dr = (R - rk) / n
        for i in range(n):
            r = rk + (i + 0.5) * dr; Ml += kl * r ** 2 * (r - rk) * dr
        Mc = 0.0; rc = r0
        for (s, c, t, mot), m in zip(ARM, m_segs):
            rm = rc + s / 2
            if rm > rk: Mc += m * om ** 2 * rm * (rm - rk)
            rc += s
        kn[f"K{j+1}"] = dict(r=rk, M_lift=Ml, M_cf_per_rad=Mc, coning_deg=math.degrees(math.atan(Ml / Mc)))
    return dict(rr=rr, r0=r0, R=R, om=om, rpm=om * 60 / 2 / math.pi, F_root=F, F_k1=Fk1, g_out=g_out, r_out=r_out,
                tc=tc_weighted(r0), c=c_mean, kn=kn)

# rotor-side hold power in flight: idle bus servo 0.08 A x 12 V (STS3250, STS3215) and 0.05 A x 6 V (STS3032) [guessed currents, V3/V4]
HOLD_ROTOR = NB * (2 * 0.08 * 12 + 2 * 0.05 * 6) + 1 * 0.08 * 12      # 2 arms + the cam-ring servo [calc]

def hover(Mtot, hold=2 * HOLD_ROTOR, fm_force=None):
    rot = {g: rotor(POLAR[g], Mtot) for g in POLAR}
    Tt = Mtot * G
    A_full = math.pi * (rot["A"]["R"] ** 2 + rot["B"]["R"] ** 2) / 2
    A_ann = A_full - math.pi * RS ** 2
    tc = (rot["A"]["tc"] + rot["B"]["tc"]) / 2
    fm = fm_force or fm_of(tc)
    res = {}
    for lab, A in (("full", A_full), ("annulus", A_ann)):
        Pi = Tt ** 1.5 / math.sqrt(2 * RHO * A)
        Ps = Pi * 1.28 / fm
        Pb = Ps / ETA + P_FIX + hold
        res[lab] = dict(A=A, Pi=Pi, Ps=Ps, Pb=Pb, t=E_WH * 60 / Pb)
    Q = {g: res["full"]["Ps"] / 2 / rot[g]["om"] for g in ("A", "B")}
    return rot, res, fm, tc, Q

rot, h, fm, tc, Q = hover(M)
P("\n== C1 HOVER (criteria steps 2-7)")
P(f"R_tip A {rot['A']['R']*1e3:.1f} mm, B {rot['B']['R']*1e3:.1f} mm; r_root A {rot['A']['r0']*1e3:.1f}, B {rot['B']['r0']*1e3:.1f}; mean chord {rot['A']['c']*1e3:.1f} mm, 2 blades per rotor [calc]")
P(f"A full = {h['full']['A']:.4f} m2, annulus {h['annulus']['A']:.4f} m2 [calc]")
P(f"thrust-weighted t/c A {rot['A']['tc']:.3f}, B {rot['B']['tc']:.3f}, mean {tc:.3f} -> FM {fm} [calc + guessed rule]")
P(f"rotor-side hold power {HOLD_ROTOR:.1f} W per rotor = 2 arms x (2 STS3250 x 0.96 W + 2 STS3032 x 0.30 W) + cam servo 0.96 W [calc, guessed idle currents]")
for lab in ("full", "annulus"):
    x = h[lab]; P(f"{lab}: P_ideal {x['Pi']:.0f} W, P_shaft {x['Ps']:.0f} W, bus {x['Pb']:.0f} W, hover {x['t']:.2f} min [calc]")
P(f"rpm A {rot['A']['rpm']:.0f}, B {rot['B']['rpm']:.0f}; tip speed A {rot['A']['om']*rot['A']['R']:.1f}, B {rot['B']['om']*rot['B']['R']:.1f} m/s [calc]")
QR = {g: Q[g] / Q_LIM for g in Q}
P(f"Q A {Q['A']:.2f} N m ({QR['A']:.2f} of 3.6), B {Q['B']:.2f} N m ({QR['B']:.2f}) [calc]")
t_min = h["full"]["t"]; worst_q = max(QR.values())
c1_raw = 10 * clamp((t_min - 1.5) / 2.0)
c1 = 0.0 if worst_q > 1.0 else (min(c1_raw, 3.0) if worst_q > 0.9 else c1_raw)
P(f"C1 score {c1:.2f} (raw {c1_raw:.2f}; worst torque ratio {worst_q:.3f}: 0 if > 1.00, cap 3 if > 0.90)")
P(f"  torque headroom: Q ~ M^1.5 at fixed geometry -> worst ratio 0.90 at M = {M*(0.90/worst_q)**(2/3):.2f} kg, 1.00 at {M*(1.0/worst_q)**(2/3):.2f} kg [calc]")
sens = {}
_, hs, _, _, Qs = hover(M - 2 * 0.060 - 2 * 0.075 + 0.0)   # if the cam 60 g includes its servo and the index drive replaces the rev6 park pins (97 g) [calc]
sens["lean shell (-0.27 kg: cam servo inside 60 g, index replaces repo park pins)"] = (round(hs["full"]["t"], 2), round(max(Qs.values()) / Q_LIM, 3))
_, hs, _, _, Qs = hover(M, fm_force=0.40)
ARM_SAVE = list(ARM)
ARM[:] = [SEG1] + [(s, c, 0.0161, m) for (s, c, t, m) in ARM_SAVE[1:]]     # envelope-fixed thin segments 16.1 mm [calc]
_, hs2, fm2, tc2, Qs2 = hover(M)
ARM[:] = ARM_SAVE
sens["thin segments 16.1 mm to fit STS3032 (t/c)"] = (round(tc2, 3), fm2, round(hs2["full"]["t"], 2))
_, hs, _, _, Qs = hover(M + 0.3)
sens["M +0.3 kg"] = (round(hs["full"]["t"], 2), round(max(Qs.values()) / Q_LIM, 3))
_, hs, _, _, Qs = hover(M, hold=0.0)
sens["no rotor hold power"] = round(hs["full"]["t"], 2)
P("  sensitivity:", sens)

# ------------------------------------------------------------------ stow arcs
P("\n== STOW ARCS (all 4 arms stow UP toward the mast; down to the bottom pole is too short)")
need = L_ARM + L0
stow = {}
for g in POLAR:
    up = RS * math.radians(180 - MAST_KEEP - POLAR[g]); down = RS * math.radians(POLAR[g] - math.degrees(math.asin(2 * 0.075 / (2 * math.pi * RS))))
    stow[g] = round((up - need) * 1e3)
    P(f"{g}: up arc {up*1e3:.0f} mm vs need {need*1e3:.0f} -> margin {(up-need)*1e3:.0f} mm; down arc {down*1e3:.0f} mm (short) [calc]")
circ = 2 * math.pi * RS * math.sin(math.radians(MAST_KEEP))
P(f"slot convergence at the 25 deg mast keep-out: circumference {circ*1e3:.0f} mm vs 4 x 75 = 300 mm -> OK [calc]")

# ------------------------------------------------------------------ C2 walking: collinear pair shuffle
spec = importlib.util.spec_from_file_location("legs_sweep", os.path.join(HERE, "..", "legs", "legs_sweep.py"))
LS = importlib.util.module_from_spec(spec); spec.loader.exec_module(LS)
W = T
HIPS = {g: (RS * math.sin(math.radians(POLAR[g])), -RS * math.cos(math.radians(POLAR[g]))) for g in POLAR}
Z_FLOOR = -(RS + CLEAR); BARREL = LS.BARREL
RF, S = 0.185, 0.060                  # foot radius and stride along the pair line [repo v2 legs_sweep design point]
FOOT_W = 0.075                        # barrel-line foot width [variant]
a_f = L0 + SEG1[0]                    # hip pin -> knee pin 75 mm [calc]
cases = {"contact on K3 barrel (b 80, toe seg 4 curled)": 0.080, "contact at the tip (b 120)": 0.120}
fmax = W * (RF + S / 2) / (2 * RF)    # near foot when the CG is S/2 off centre along the line [repo v2 legs_sweep O3 formula]
P("\n== C2 WALKING (collinear pair shuffle, legs_sweep O3 model with V6 hips)")
P(f"hips A r {HIPS['A'][0]*1e3:.1f} z {HIPS['A'][1]*1e3:.1f} mm, B r {HIPS['B'][0]*1e3:.1f} z {HIPS['B'][1]*1e3:.1f} mm [calc]; floor {Z_FLOOR*1e3:.0f} mm")
P(f"peak foot load {fmax:.1f} N = {fmax/W:.3f} W (W/2 = {W/2:.1f} N) [calc]")
legres = {}
for name, b in cases.items():
    r = {}
    for g in POLAR:
        hr, hz = HIPS[g]; dz = Z_FLOOR + BARREL - hz
        pk_h = pk_k = 0.0; q1s = []; ok = True
        for i in range(21):
            rad = RF - hr - S / 2 + S * i / 20
            sol = LS.ik2(rad, dz, a_f, b)
            if sol is None: ok = False; continue
            q1, q2, kx = sol
            pk_h = max(pk_h, fmax * rad); pk_k = max(pk_k, abs(fmax * (rad - kx))); q1s.append((math.degrees(q1), math.degrees(q2)))
        r[g] = dict(reach_ok=ok, hip=pk_h, knee=pk_k, q1=[min(x[0] for x in q1s), max(x[0] for x in q1s)] if q1s else None,
                    q2=[min(x[1] for x in q1s), max(x[1] for x in q1s)] if q1s else None)
    legres[name] = r
    P(f"  {name}: " + "; ".join(f"{g} reach {v['reach_ok']}, hip {v['hip']:.2f} N m, knee {v['knee']:.2f} N m, q1 {[round(x) for x in v['q1']]}, q2 {[round(x) for x in v['q2']]}" for g, v in r.items()))
design = "contact on K3 barrel (b 80, toe seg 4 curled)"
dr = legres[design]
hipJ = max(v["hip"] for v in dr.values()); kneeJ = max(v["knee"] for v in dr.values())
hip_servo = hipJ / 2.0; knee_servo = kneeJ
r_hip = hip_servo / MOT["STS3250"]["cont"]; r_knee = knee_servo / MOT["STS3250"]["cont"]
worst = max(r_hip, r_knee)
margin = FOOT_W / 2 - 0.005 - 0.0015          # [criteria: half foot line width - 5 mm - 1.5 mm CG tol]
margin65 = 0.065 / 2 - 0.005 - 0.0015
tip_deg = math.degrees(math.atan2(FOOT_W / 2 - 0.005, RS + CLEAR))
mg_pts = 4 * clamp(margin / 0.080)
tq_pts = 3.0 if worst <= 0.8 else 3.0 * clamp((1.5 - worst) / 0.7)
dof_pts = 1.5
c2 = mg_pts + tq_pts + dof_pts
# 3-leg reference case (one leg lifted from 4, W/2 on the worst foot per the criteria quad rule) [calc]
hip3 = max((W / 2) * (RF - HIPS[g][0] + S / 2) for g in POLAR) / 2
# speed: per half cycle the stance pair pushes the body S while the other pair lifts, swings S, lowers [calc]
q1_rng = max(v["q1"][1] - v["q1"][0] for v in dr.values())
q2_rng = max(v["q2"][1] - v["q2"][0] for v in dr.values())
t_shift = max(2 * q1_rng, q2_rng) / 60 * 0.222   # 2:1 hip (servo turns 2 x joint range) or 1:1 knee, slower one [calc, 0.222 s/60 deg criteria]
t_lift = 2 * 15 / 60 * 0.222                  # 15 deg joint lift at 2:1 = 30 deg servo [guessed lift angle]
half = 2 * t_lift + t_shift + 0.2             # lift + swing/shift + lower + 0.2 s settle on the 2-foot line [guessed]
speed = S / half
# turning: STS3215 pinion 15T on a printed 120T ring (m 1.5, 8:1) [design choice, guessed]
GR_IDX = 8.0
turn_rate = 60 / 0.222 / GR_IDX               # deg/s of rotor yaw [calc]
P(f"design: {design}; hip joint {hipJ:.2f} N m -> servo {hip_servo:.2f} N m via 2:1 = {r_hip:.2f} x cont (1.63); knee {kneeJ:.2f} N m = {r_knee:.2f} x cont [calc]")
P(f"knuckles K2 (tibia, on back stop) and K3 (at the contact pin) carry 0 in stance [criteria rule]; if K2's stop sense is wrong: {fmax*0.040:.2f} N m = {fmax*0.040/MOT['STS3032']['cont']:.1f} x STS3032 cont [calc, 40 mm lever]")
P(f"stability: collinear stance, foot line {FOOT_W*1e3:.0f} mm -> margin {FOOT_W/2*1e3:.1f} - 5 - 1.5 = {margin*1e3:.1f} mm; tip angle {tip_deg:.1f} deg across the line; if the K3 barrel stays 65 wide: {margin65*1e3:.1f} mm [calc]")
P(f"reference 3-leg case (W/2 on one foot): hip servo {hip3:.2f} N m = {hip3/MOT['STS3250']['cont']:.2f} x STS3250 cont [calc]")
P(f"speed: hip range {q1_rng:.1f} deg (servo {2*q1_rng:.0f}), knee range {q2_rng:.1f} deg over the 60 mm stride -> shift {t_shift:.2f} s; half cycle {half:.2f} s (lift {t_lift:.2f} x 2 + shift + 0.2 settle); {speed*1e3:.0f} mm/s [calc]; fully sequential 4-phase value from legs_sweep: 25 mm/s [repo v2]")
P(f"turning: rotor yaw via 8:1 index -> {turn_rate:.0f} deg/s; a 30 deg heading change per pair swap [calc]")
P(f"C2 score {c2:.2f} = margin {mg_pts:.2f} + torque {tq_pts:.2f} (worst {worst:.2f} of cont) + DOF {dof_pts} (2-DOF radial, collinear stance + rotor-yaw turning, no lateral DOF)")

# ------------------------------------------------------------------ C3 flight control
P("\n== C3 FLIGHT CONTROL")
m_b, e_b = 0.44, 0.060                        # battery 0.44 kg [repo rev6.1], +-60 mm [variant]
auth = m_b * G * e_b                          # = T x (m_b e_b / M) at hover [calc]
hold_deg = math.degrees(auth / 4.2)
p1p = (0.27 * 0.14, 0.27 * 0.72)              # bushed bore 0.14-0.72 deg [v2 pitch sweep]
c3 = 5 * clamp(auth / 0.56) + 0 + (2 if p1p[1] < 0.5 * auth else 0) + (1 if hold_deg >= 5 else 0)
P(f"authority {auth:.3f} N m per axis (corrected for the moving mass x (1 - m/M): {auth*(1-m_b/M):.3f}); hold angle {hold_deg:.2f} deg (< 5: launch cup kept) [calc]")
P(f"1P moment {p1p[0]:.3f}-{p1p[1]:.3f} N m (bushed bore) vs 0.5 x authority {0.5*auth:.3f}: fails at the worst bore [calc]")
P("collective: no (fixed 16 deg); yaw: differential rpm 0.13 N m per 1 % [repo]")
P(f"C3 score {c3:.2f}")

# ------------------------------------------------------------------ C6 loads (before C5, C5 reuses)
P("\n== C6 LOADS")
Froot = max(rot["A"]["F_root"], rot["B"]["F_root"]); Fk1 = max(rot["A"]["F_k1"], rot["B"]["F_k1"])
om_max = max(rot["A"]["om"], rot["B"]["om"])
F_hipservo = (MOT["STS3250"]["m"] + 0.015) * om_max ** 2 * 0.095      # hip servo + gear on the rotor at r 95 mm [guessed r]
Y_DOWEL = 600.0                               # MPa, shelf hardened dowel ISO 8734 class [guessed low]
pins = []
for nm, F, d, tl, bush_od in (("root pin d5, 2 lugs x 10 mm, flanged bushes OD 8", Froot, 5.0, 20.0, 8.0),
                              ("knee pin d4, 2 lugs x 8 mm, MR63-class bearings OD 6 / bushes", Fk1, 4.0, 16.0, 6.0)):
    tau = F / (2 * math.pi * d ** 2 / 4); sb_pin = F / (d * tl); sb_bush = F / (bush_od * tl)
    pins.append(dict(name=nm, F=F, tau=tau, sb_pin=sb_pin, sb_bush=sb_bush))
    P(f"  {nm}: F {F:.0f} N; double shear {tau:.0f} MPa vs 0.6 x {Y_DOWEL:.0f} = {0.6*Y_DOWEL:.0f}; lug bearing {sb_pin:.1f} MPa on the pin, {sb_bush:.1f} MPa on the bush OD, vs 39 [calc]")
lug_max = max(p["sb_bush"] for p in pins)
P(f"root pull A {rot['A']['F_root']:.0f} N, B {rot['B']['F_root']:.0f} N (> 2.0 kN: {Froot > 2000}); hip servo + gear mount on the rotor {F_hipservo:.0f} N [calc]")
# cam ring + wedge keys (locks O3): r 40 mm, 2 keys, 6 x 8 mm key face, PETG 39 MPa bearing limit [repo v2 locks_sweep]
r_k, nk, A_key = 0.040, 2, 6 * 8
T_cap_petg = nk * 39 * A_key * r_k
P(f"rotor park lock (cam wedge, 8 deg < friction angle 11.3 deg: self-locking [repo locks O3]): capacity {T_cap_petg:.0f} N m on 39 MPa printed key faces [calc]; SF walk {T_cap_petg/8.3:.1f}, landing {T_cap_petg/49.8:.1f}; no fuse in series")
# index pinion holding (rotor unlocked while turning)
m_g, b_g, Y_L, r_ring = 1.5, 10.0, 0.30, 0.090
F_tooth = 39 * b_g * m_g * Y_L                # Lewis, PETG 39 MPa [calc, guessed Y]
T_ring = F_tooth * r_ring
T_pin_stall = MOT["STS3215"]["stall"] * GR_IDX
P(f"index ring gear m1.5 x 10 mm, r 90 mm: tooth cap {F_tooth:.0f} N -> {T_ring:.1f} N m; STS3215 x 8 = {T_pin_stall:.1f} N m stall, {MOT['STS3215']['cont']*GR_IDX:.1f} cont; walking slip 8.3 N m -> tooth SF {T_ring/8.3:.2f}, servo cont SF {MOT['STS3215']['cont']*GR_IDX/8.3:.2f} [calc]")
P("  -> land and stand with the wedge keys IN (notched ring, 24 notches, 15 deg) [guessed design]; the pinion holds only during a yaw step")
P("knuckle landing path: K2 on its back stop (yes), K3 at the contact pin (yes); hip (2:1) and knee (direct STS3250) carry the landing moment into servo gears")
land_hip = 156 * (hipJ / fmax) / 2; land_knee = 156 * (kneeJ / fmax)
P(f"  landing 0.3 m on 4 feet (156 N each [repo v2 locks]): hip servo {land_hip:.2f} N m = {land_hip/4.9:.2f} x stall, knee {land_knee:.2f} N m = {land_knee/4.9:.2f} x stall [calc]")
P("rpm parts across the rotor joint: RO80 bell ~2400 rpm vs no-load 5040 [repo review] OK; hub ball bearings far below rating [guessed] OK; "
  "no slip ring; pogo pins cam-lifted off the PCB ring track in flight (0 rpm contact) OK; index pinion cam-disengaged, ring gear spins free OK; "
  "cam ring rides with its rotor OK; wedge keys retracted, retained against CF by the cam [design]")
c6 = 10 - 0 - (2 if T_cap_petg / 49.8 < 1.5 else 0) - (2 if lug_max > 39 else 0) - (1 if Froot > 2000 else 0) - 1
P(f"C6 score {c6} (rpm 0, lock SF ok, lug ok, root pull > 2 kN -1, landing into hip/knee gears -1)")

# ------------------------------------------------------------------ C5 per joint
P("\n== C5 MOTOR AT EVERY JOINT")
knA = rot["A"]["kn"]
stow_k2 = (m_segs[2] * 0.06 + m_segs[3] * 0.10) * G          # lift segs 3-4 horizontal during the stow curl [calc rough]
stow_k3 = m_segs[3] * 0.02 * G
rows = [
 ("hip pitch (exit hinge)", "STS3250 via printed 2:1, in the shell", hip_servo / MOT["STS3250"]["stall"],
  "flight: arm-root wedge key + boss stop, servo 0", None, None, "STS3250"),
 ("knee K1", "STS3250 1:1 in seg 1", knee_servo / MOT["STS3250"]["stall"],
  f"flight: free coning {knA['K1']['coning_deg']:.1f} deg, lift {knA['K1']['M_lift']:.2f} N m balanced by CF [calc]; else needs a stop", 30.0, 60.0, "STS3250"),
 ("K2", "STS3032 in seg 2", stow_k2 / MOT["STS3032"]["stall"],
  f"stance on back stop 0; stow curl {stow_k2:.3f} N m; flight coning {knA['K2']['coning_deg']:.1f} deg, lift {knA['K2']['M_lift']:.2f} N m = {knA['K2']['M_lift']/0.441:.1f} x stall if held straight", 15.5, 40.0, "STS3032"),
 ("K3", "STS3032 in seg 3", stow_k3 / MOT["STS3032"]["stall"],
  f"stance at the contact pin 0; toe curl small; flight coning {knA['K3']['coning_deg']:.1f} deg", 15.5, 40.0, "STS3032"),
]
env_fail = False; c5_ded = 0; c5_rows = []
for j, mot, r_st, note, seg_t, seg_l, mname in rows:
    if seg_t is None:
        env = "in the shell, room OK [guessed]"
    else:
        mm = MOT[mname]
        ok_t = mm["thick"] + 4 <= seg_t; ok_l = mm["length"] <= seg_l; ok_w = mm["shaft"] + 8 <= (75 if mname == "STS3250" else 65)
        env_fail |= not (ok_t and ok_l and ok_w)
        env = (f"thick {mm['thick']}+4 = {mm['thick']+4:.1f} vs {seg_t} {'OK' if ok_t else 'FAIL'}; length {mm['length']} vs {seg_l:.0f} "
               f"{'OK' if ok_l else 'FAIL'}; shaft axis {mm['shaft']}+8 vs width {'OK' if ok_w else 'FAIL'}")
    if r_st > 1.0: c5_ded += 2
    elif r_st > 0.6: c5_ded += 1
    c5_rows.append(dict(joint=j, motor=mot, design_x_stall=round(r_st, 2), note=note, envelope=env))
    P(f"  {j}: {mot}; design torque {r_st:.2f} x stall; {note}; envelope {env}")
P(f"mass per joint incl. structure: {m_arm*1e3:.0f} g / 4 = {m_arm*1e3/4:.0f} g [calc]")
g_out = max(rot["A"]["g_out"], rot["B"]["g_out"])
P(f"outer rotor-borne motor (STS3032 in seg 3): A {rot['A']['g_out']:.0f} g at r {rot['A']['r_out']*1e3:.0f} mm, B {rot['B']['g_out']:.0f} g at r {rot['B']['r_out']*1e3:.0f} mm; hip STS3250 ~{om_max**2*0.095/G:.0f} g [calc]")
g_ded = int(max(0, g_out - 500) // 500)
c5 = max(0, 10 - c5_ded - (1 if env_fail else 0) - g_ded)
P(f"C5 score {c5} (torque deductions {c5_ded}, envelope fail {env_fail} (STS3032 needs 16.1 mm in a 15.5 mm segment), g steps {g_ded})")

# ------------------------------------------------------------------ C4 BOM
P("\n== C4 BOM (bought)")
BOM = [
 ("CubeMars RO80 KV105 Hall (hub motor, cap A and band B)", 2, 137.99, "[repo-web V2/V4: openelab https://openelab.io/a/s/products/cubemars-ro80-kv105-hall ; CubeMars USD 104.90 sold out]"),
 ("shelf FOC driver with Hall/encoder input (VESC-class)", 2, 110.0, "[guessed]"),
 ("Feetech STS3250 12 V (hip pitch + knee x 4)", 8, MOT["STS3250"]["usd"], MOT["STS3250"]["src"]),
 ("Feetech STS3032 6 V (K2, K3 x 4)", 8, MOT["STS3032"]["usd"], MOT["STS3032"]["src"]),
 ("Feetech STS3215 12 V (2 index pinions, 2 cam rings, 2 slide axes)", 6, MOT["STS3215"]["usd"], MOT["STS3215"]["src"]),
 ("Waveshare bus servo adapter", 3, 4.99, "[repo-web V4: https://waveshare.com/bus-servo-adapter-a.htm]"),
 ("ESP32 dev board (2 rotor + 1 body)", 3, 8.0, "[guessed]"),
 ("2S 300 mAh LiPo rotor pack (2 + 2 spare)", 4, 7.0, "[guessed]"),
 ("12 V boost + 6 V buck modules per rotor", 4, 6.0, "[guessed]"),
 ("12 V 20 A buck (body, pogo rail)", 1, 20.0, "[guessed]"),
 ("spring pogo-pin blocks (5-6 pin, 2 A per pin)", 4, 6.0, "[guessed]"),
 ("small PCB ring track for the pogo pins (JLC-class order)", 1, 15.0, "[guessed]"),
 ("main pack 2 x 4S 2700 mAh in series (60 Wh class)", 2, 45.0, "[guessed]"),
 ("flight controller + IMU", 1, 40.0, "[guessed]"),
 ("rotor main thin-section bearings", 4, 12.0, "[guessed]"),
 ("hip 2:1 gear shaft bearings 6800ZZ class", 8, 1.5, "[guessed]"),
 ("MR63-class knuckle bearings (3 knuckles x 4 arms x 2)", 24, 0.6, "[guessed]"),
 ("flanged bronze bushes (canted exit hinges, O1b)", 16, 0.5, "[guessed]"),
 ("hardened dowel assortment 3-5 mm (pins, key faces)", 1, 15.0, "[guessed]"),
 ("ball spring plungers (knuckle and root detents)", 20, 0.8, "[guessed]"),
 ("MGN7 rail + carriage (2-axis battery slide)", 2, 12.0, "[guessed]"),
 ("springs for cams, wedge keys, pinion disengage", 1, 8.0, "[guessed]"),
 ("fasteners + heat-set inserts kit", 1, 30.0, "[guessed]"),
 ("wire, connectors", 1, 30.0, "[guessed]"),
 ("PETG + nylon filament", 2, 20.0, "[guessed]"),
]
bom = 0.0; n_bought = 0
for name, q, u, tag in BOM:
    bom += q * u; n_bought += q
    P(f"  {q:3d} x {name}: {u:.2f} -> {q*u:.2f} USD {tag}")
bom_lo = bom - 8 * (99.0 - 74.0)
P(f"bought BOM {bom:.0f} USD ({bom_lo:.0f} USD if STS3250 at the 73.99 search price V1 quotes) [calc]; {n_bought} bought items")
printed = dict(shell_sections_split=6, mast_eye_body=4, segments=16, root_fittings=4, hip_gears=8, ring_gears_split=4, pinions=2,
               cam_rings=2, wedge_keys=8, pogo_blocks=4, rotor_elec_trays=2, slide_parts=3, chassis_trays=2)
n_print = sum(printed.values())
act = 16 + 2 + 2 + 2 + 2
P(f"printed parts ~{n_print} {printed} [guessed count]; total parts ~{n_bought + n_print}")
P(f"actuators {act} = 16 joint (4 per arm) + 2 index pinions + 2 cam rings + 2 slide + 2 RO80 [calc]")
non_shelf = []; tight = []
oversize = []   # cap/band shells split into bolted sections < 250 mm; ring gear r 90 mm printed in 2 halves [design]
d_bom = max(0, int((bom - 1200) // 300))
c4 = max(0, 10 - 2 * len(non_shelf) - len(tight) - len(oversize) - d_bom - (1 if act > 30 else 0))
P(f"deductions: non-shelf 0, tight-fit 0 (bushes/bearings everywhere, keys on steel dowel faces), oversize 0 (shells split), cost -{d_bom}, actuators > 30: {act > 30}; C4 score {c4}")

# ------------------------------------------------------------------ C7, C8
C7 = {"1 segments wider than long (60 x 75, 40 x 65)": 1, "2 >= 3 segments (4)": 1,
      "3 hand3 knuckles: curl one way, back stop, detents (palm relief assumed)": 1, "4 no eighths / Z-fold / C3 chain": 1,
      "5 extended arms are the blades": 1, "6 blades on spinning cap A and band B": 1, "7 upper body + eye still on the mast": 1,
      "8 same arms are the legs": 1, "9 arms fold up and clasp (cam keys + detents), up-stow arcs fit": 1,
      "10 skin: no added holes or vanes; index gear, pogo and cam inside": 1}
c7 = sum(C7.values())
P(f"\n== C7 SKETCH FIT {c7}/10")
step = 0.040 * math.sin(math.radians(0.18)) * 1e3 + 0.3 + 0.1      # knuckle detent play 0.18 deg x 40 mm + 0.3 mm print + 0.1 mm root key [repo rev6 play, guessed]
tau = m_b * G * e_b
slope = math.degrees(math.asin(tau / (M * G * RS))) - math.degrees(0.01)
c8 = (5 if step <= 1.0 else 2 if step <= 3 else 0) + 5 * clamp(slope / 5)
P(f"== C8 closure step ~{step:.2f} mm, detents + cam keys hold with servos off; rolling tau {tau:.3f} N m (battery bob), slope {slope:.2f} deg net of Crr; C8 {c8:.2f}")

W8 = dict(C1=0.18, C2=0.18, C3=0.11, C4=0.15, C5=0.12, C6=0.12, C7=0.09, C8=0.05)
Sc = dict(C1=c1, C2=c2, C3=c3, C4=c4, C5=c5, C6=c6, C7=c7, C8=c8)
wsum = sum(W8[k] * Sc[k] for k in W8)
P(f"\nweighted total {wsum:.2f} / 10: " + ", ".join(f"{k} {v:.2f}" for k, v in Sc.items()))

summary = dict(M=M, arm_g=m_arm * 1e3, seg_g=[x * 1e3 for x in m_segs], root_g=M_ROOT * 1e3, shell_g=M_SHELL * 1e3,
               hover_min=t_min, hover_ann=h["annulus"]["t"], Pbus=h["full"]["Pb"], Pbus_ann=h["annulus"]["Pb"], FM=fm, tc=tc,
               A_full=h["full"]["A"], A_ann=h["annulus"]["A"], Q=Q, QR=QR, rpm={g: rot[g]["rpm"] for g in rot},
               R_tip={g: rot[g]["R"] for g in rot}, sens=sens, stow_margin_mm=stow,
               margin_mm=margin * 1e3, margin65_mm=margin65 * 1e3, tip_deg=tip_deg, fmax_N=fmax,
               hip_joint=hipJ, hip_servo=hip_servo, knee=kneeJ, ratios=dict(hip=r_hip, knee=r_knee), hip3_servo=hip3,
               speed_mm_s=speed * 1e3, turn_deg_s=turn_rate, auth=auth, hold_deg=hold_deg,
               bom=bom, bom_lo=bom_lo, act=act, n_parts=n_bought + n_print, g_out=g_out, root_pull=Froot, k1_pull=Fk1,
               pins=pins, lug_max=lug_max, lock_cap=T_cap_petg, index_tooth_SF=T_ring / 8.3, land=dict(hip=land_hip, knee=land_knee),
               c5_rows=c5_rows, coning={g: {k: v["coning_deg"] for k, v in rot[g]["kn"].items()} for g in rot},
               step=step, slope=slope, scores=Sc, weighted=wsum)
with open(os.path.join(HERE, "rough_out.json"), "w") as f: json.dump(summary, f, indent=1, default=float)
with open(os.path.join(HERE, "rough_out.txt"), "w") as f: f.write("\n".join(OUT) + "\n")
