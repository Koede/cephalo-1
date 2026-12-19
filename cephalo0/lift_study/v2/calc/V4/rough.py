#!/usr/bin/env python3
"""Cephalo-0 lift study v2, ROUGH ESTIMATE of variant V4:
Hexapod 3+3 tripod (6 arms, 3 per rotor at 120 deg, A/B interleaved 60 deg, root roll feather,
each rotor's 3 legs form one tripod).

Run: python3 rough.py   (numpy; imports ../legs/legs_sweep.py read-only for the tripod/wave model)
Writes rough_out.txt and rough.json next to this file.

Tags: [repo] project or repo file, [repo-web] price or spec that a repo/project file quotes from a
search summary (vendor pages fail DNS from this session: www.seeedstudio.com tried 2026-12-17),
[calc] computed here, [guessed] no source.  Nothing is measured.
Method and conventions copied from ../V2/rough.py so the variants score on the same rules.
"""
import importlib.util, json, math, os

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
TOGGLE = 8.0e-3             # kg per knuckle toggle [repo v2 locks O7, guessed]
L0 = 0.015                  # m root hinge to first segment [repo v2 arm_form, guessed]
NB = 3                      # blades (arms) per rotor [variant]

MOT = {
 "STS3215": dict(m=0.055, stall=2.94, thick=24.7, length=45.2, shaft=35.0, usd=22.00,
     src="[repo-web: Seeed USD 22.00 https://www.seeedstudio.com/STS3215-30KG-Serial-Servo-p-6340.html ; 45.2x24.7x35 mm, 55 g, 30 kg.cm at 12 V]"),
 "STS3032": dict(m=0.020, stall=0.441, thick=12.1, length=23.2, shaft=28.5, usd=41.66,
     src="[repo-web v2 arm_form_sweep search summary: RobotShop USD 41.66, 20 g, 4.5 kg.cm at 6 V, 23.2x12.1x28.5 mm]"),
 "SCS0009": dict(m=0.0132, stall=0.2256, thick=12.1, length=23.2, shaft=25.25, usd=9.00,
     src="[repo-web v2 arm_form_sweep search summary: Seeed USD 9 (others USD 19), 13.2 g, 2.3 kg.cm, 23.2x12.1x25.25 mm]"),
}
for v in MOT.values(): v["cont"] = v["stall"] / 3.0      # [repo v2 convention]

# ------------------------------------------------------------------ geometry [variant]
POLAR = {"A": 54.0, "B": 75.0}   # deg from the bottom pole: A = rev6.1 exit hinge [repo legs_up]; B moved down to 75 [variant]
MAST_KEEP = 25.0                 # deg from the top pole [repo v2 arm_form, guessed]
CLEAR = 0.040                    # belly clearance [repo v2 legs_sweep, guessed]
SEG1 = (0.055, 0.060, 0.028, "STS3215")      # 55 long x 60 wide x 28 thick, knee motor (knuckle 1)
SEG2 = (0.042, 0.060, 0.0155, "STS3032")     # knuckle 2 motor
SEG3 = (0.042, 0.060, 0.0155, "SCS0009")     # knuckle 3 motor
SEG4 = (0.042, 0.060, 0.0155, None)          # tip, no motor
ARM = [SEG1, SEG2, SEG3, SEG4]               # both rotors use the same arm [variant]
L_ARM = sum(s[0] for s in ARM)

def seg_mass(s, c, t, mot, knuckle_out):
    area = 2 * c * s + 2 * s * t + c * t
    frame = area * SKIN * PETG * RIB
    return frame + HW_KN + WIRE + (MOT[mot]["m"] if mot else 0.0) + (TOGGLE if knuckle_out else 0.0)

ROOT = {  # kg per arm, rides on the rotor at about the root radius (same items as V2)
 "hip pitch STS3215 (2:1)": MOT["STS3215"]["m"],
 "hip roll / feather STS3215 (3:1)": MOT["STS3215"]["m"],
 "root fitting + lock bolt hw [repo v2 arm_form ROOT_FIT, guessed]": 0.035,
 "roll yoke: 51100 + 2 radial bearings + housing [repo v2 legs_sweep YOKE_HW, guessed]": 0.045,
 "printed 2:1 + 3:1 gear pairs [repo v2 legs_sweep 2 x GEAR_HW, guessed]": 0.030,
 "root over-centre toggle [repo v2 locks O7, guessed]": 0.008,
 "min-pitch stop + detent [guessed]": 0.004,
}
M_ROOT = sum(ROOT.values())

SHELL = {  # kg, every shell-side or body addition beyond the core (same set as V2)
 "rotor packs 2 x 2S 300 mAh LiPo [guessed 20 g each]": 0.040,
 "rotor 12 V boost + 6 V buck + ORing, 2 rotors [guessed 12 g each]": 0.024,
 "rotor ESP32 + bus adapter, 2 rotors [guessed 8 g each]": 0.016,
 "rotor balance masses opposite the packs [guessed 10 g each]": 0.020,
 "pogo blocks, rotor + body halves, 2 interfaces [guessed 10 g each half]": 0.040,
 "body 12 V 20 A buck feeding the pogo rail [guessed]": 0.030,
 "Hirth face clutch: 4 printed rings [repo v2 locks O2 ring 19.2 g each]": 4 * 0.0192,
 "Hirth engage: 1 STS3215 + cam + springs [guessed]": 0.055 + 0.015,
 "centrifugal ratchet pawl backup [repo v2 locks O8, guessed 45 g]": 0.045,
 "Cardan gimbal: 2 STS3215 + ring + 4 bearings [55 g each repo; 70 g guessed]": 0.110 + 0.070,
}
M_SHELL = sum(SHELL.values())

m_segs = [seg_mass(*sg, knuckle_out=(i < len(ARM) - 1)) for i, sg in enumerate(ARM)]
m_arm = sum(m_segs) + M_ROOT
M = CORE + 6 * m_arm + M_SHELL
T = M * G
P("== MASS BUDGET")
P(f"core 3.50 x 1.05 = {CORE:.3f} kg [repo]")
P(f"segments {[round(x*1e3,1) for x in m_segs]} g (sum {sum(m_segs)*1e3:.0f} g), root group {M_ROOT*1e3:.0f} g, arm {m_arm*1e3:.0f} g, x6 = {6*m_arm*1e3:.0f} g [calc rule]")
P("root group per arm:", {k: round(v * 1e3) for k, v in ROOT.items()})
P("shell/body additions:", {k: round(v * 1e3, 1) for k, v in SHELL.items()}, f"sum {M_SHELL*1e3:.0f} g")
P(f"M = {M:.3f} kg, T = {T:.1f} N [calc]")

# ------------------------------------------------------------------ C1 hover
def tc_weighted(r0):
    num = den = 0.0; rc = r0
    for s, c, t, _ in ARM:
        w = (rc + s) ** 3 - rc ** 3; num += w * t / c; den += w; rc += s
    return num / den

def fm_of(tc):
    return 0.45 if tc <= 0.24 else (0.40 if tc <= 0.30 else 0.33)

def rotor(polar, Mtot):
    rr = RS * math.sin(math.radians(polar)); r0 = rr + L0
    R = r0 + L_ARM
    c_mean = sum(s[0] * s[1] for s in ARM) / L_ARM
    Tr = Mtot * G / 2
    om = math.sqrt(Tr / (0.5 * RHO * CL * NB * c_mean * (R ** 3 - r0 ** 3) / 3))
    rc, F, F1, g_out, r_out = r0, 0.0, 0.0, 0.0, 0.0
    for i, ((s, c, t, mot), m) in enumerate(zip(ARM, m_segs)):
        rmid = rc + s / 2
        F += m * om ** 2 * rmid
        if i >= 1: F1 += m * om ** 2 * rmid
        if mot: g_out, r_out = om ** 2 * rmid / G, rmid
        rc += s
    F_feather = F + (MOT["STS3215"]["m"] + 0.015 + 0.035) * om ** 2 * rr   # hip-pitch servo + gear + fitting on the yoke [calc as V2]
    I_ch = sum(m * (c ** 2 - t ** 2) / 12 for (s, c, t, _), m in zip(ARM, m_segs))
    Mprop = om ** 2 * I_ch * math.sin(math.radians(16)) * math.cos(math.radians(16))
    return dict(rr=rr, r0=r0, R=R, om=om, rpm=om * 60 / 2 / math.pi, F_root=F, F_k1=F1, F_feather=F_feather,
                g_out=g_out, r_out=r_out, Mprop=Mprop, tc=tc_weighted(r0), c=c_mean)

# rotor-side hold power in flight: idle bus servo 0.08 A x 12 V each [repo v2 shell_drive guessed] for hip pitch + 3 knuckles,
# feather servo 0.3 A x 12 V [repo v2 pitch_mech guessed]; 3 arms per rotor
HOLD = NB * (4 * 0.08 * 12 + 0.3 * 12)

def hover(Mtot):
    rot = {g: rotor(POLAR[g], Mtot) for g in POLAR}
    Tt = Mtot * G
    A_full = math.pi * (rot["A"]["R"] ** 2 + rot["B"]["R"] ** 2) / 2
    A_ann = A_full - math.pi * RS ** 2
    tc = (rot["A"]["tc"] + rot["B"]["tc"]) / 2
    fm = fm_of(tc)
    res = {}
    for lab, A in (("full", A_full), ("annulus", A_ann)):
        Pi = Tt ** 1.5 / math.sqrt(2 * RHO * A)
        Ps = Pi * 1.28 / fm
        Pb = Ps / ETA + P_FIX + 2 * HOLD
        res[lab] = dict(A=A, Pi=Pi, Ps=Ps, Pb=Pb, t=E_WH * 60 / Pb)
    Q = {g: res["full"]["Ps"] / 2 / rot[g]["om"] for g in ("A", "B")}
    return rot, res, fm, tc, Q

rot, h, fm, tc, Q = hover(M)
P("\n== C1 HOVER")
P(f"R_tip A {rot['A']['R']*1e3:.1f} mm, B {rot['B']['R']*1e3:.1f} mm; r_root A {rot['A']['r0']*1e3:.1f}, B {rot['B']['r0']*1e3:.1f}; chord {rot['A']['c']*1e3:.0f} mm, 3 blades [calc]")
P(f"A full = {h['full']['A']:.4f} m2, annulus {h['annulus']['A']:.4f} m2 [calc]")
P(f"thrust-weighted t/c A {rot['A']['tc']:.3f}, B {rot['B']['tc']:.3f}, mean {tc:.3f} -> FM {fm} [calc + guessed rule]")
P(f"rotor-side hold power {HOLD:.1f} W per rotor (12 idle servos x 0.96 W + 3 feather x 3.6 W) [calc, guessed currents]")
for lab in ("full", "annulus"):
    x = h[lab]; P(f"{lab}: P_ideal {x['Pi']:.0f} W, P_shaft {x['Ps']:.0f} W, bus {x['Pb']:.0f} W, hover {x['t']:.2f} min [calc]")
P(f"rpm A {rot['A']['rpm']:.0f}, B {rot['B']['rpm']:.0f}; tip speed A {rot['A']['om']*rot['A']['R']:.1f}, B {rot['B']['om']*rot['B']['R']:.1f} m/s [calc]")
QR = {g: Q[g] / Q_LIM for g in Q}
P(f"Q A {Q['A']:.2f} N m ({QR['A']:.2f} of 3.6), B {Q['B']:.2f} N m ({QR['B']:.2f}) [calc]")
t_min = h["full"]["t"]
worst_q = max(QR.values())
c1_raw = 10 * min(1, max(0, (t_min - 1.5) / 2.0))
c1 = 0.0 if worst_q > 1.0 else (min(c1_raw, 3.0) if worst_q > 0.9 else c1_raw)
P(f"C1 score {c1:.2f} (raw {c1_raw:.2f}, worst torque ratio {worst_q:.3f}; 0 if > 1.00, cap 3 if > 0.90)")
P(f"  Q ~ M: M for Q_worst 1.00 -> {M/worst_q:.2f} kg, 0.90 -> {M*0.9/worst_q:.2f} kg [calc]")
# sensitivity: what the variant brief assumed (no yoke/gears/toggles at the root, 145 g root) [calc]
M_lean = M - 6 * (M_ROOT - (0.035 + 2 * 0.055))
rl, hl, fml, tcl, Ql = hover(M_lean)
P(f"  sensitivity, lean root (fitting + 2 servos only, 145 g): M {M_lean:.2f} kg, hover {hl['full']['t']:.2f} min, Q A {Ql['A']:.2f} B {Ql['B']:.2f} N m [calc]")
# envelope-fixed segments (29 / 16.5 mm) shift t/c [calc]
ARM_SAVE = list(ARM)
ARM[:] = [(0.055, 0.060, 0.029, "STS3215")] + [(s, c, 0.0165, m) for (s, c, t, m) in ARM_SAVE[1:]]
rf_, hf_, fmf, tcf, Qf = hover(M)
P(f"  sensitivity, envelope-fixed thickness 29 / 16.5 mm: t/c {tcf:.3f} -> FM {fmf}, hover {hf_['full']['t']:.2f} min, Q A {Qf['A']:.2f} B {Qf['B']:.2f} N m [calc, mass change ignored]")
ARM[:] = ARM_SAVE

# ------------------------------------------------------------------ stow arcs
P("\n== STOW ARCS (all 6 arms stow UP toward the mast)")
cmax = 0.060
phi_top = max(MAST_KEEP, math.degrees(math.asin(6 * cmax / (2 * math.pi * RS))))
circ_keep = 2 * math.pi * RS * math.sin(math.radians(MAST_KEEP))
need = L_ARM + L0
stow = {}
for g in POLAR:
    arc = RS * math.radians(180 - phi_top - POLAR[g]); stow[g] = arc - need
    P(f"{g}: root polar {POLAR[g]:.0f}, arc {arc*1e3:.0f} vs need {need*1e3:.0f} mm -> margin {(arc-need)*1e3:.0f} mm [calc]")
P(f"slot convergence at the mast keep-out (25 deg): circumference {circ_keep*1e3:.0f} mm vs 6 x 60 = 360 mm -> {(circ_keep-0.36)/6*1e3:.1f} mm land per slot [calc]")

# ------------------------------------------------------------------ C2 legs (legs_sweep tripod model)
spec = importlib.util.spec_from_file_location("legs_sweep", os.path.join(HERE, "..", "legs", "legs_sweep.py"))
LS = importlib.util.module_from_spec(spec); spec.loader.exec_module(LS)
LS.HIPS = {g: LS.hip(POLAR[g]) for g in POLAR}
LS.Z_FLOOR = -(RS + CLEAR)
W = T
RF, STRIDE = 0.200, 0.060          # [repo v2 legs_sweep O7 choice]
a_f = L0 + SEG1[0]                 # root hinge -> knee pin, 70 mm [calc]
b_t = 3 * 0.042 - 0.008            # knee -> equivalent contact pin, tibia straight on back stops, 8 mm tip radius [calc, guessed radius]
tri = LS.tripod_hex(RF, STRIDE)
wav = LS.wave(6, RF, STRIDE, 5 / 6)
margin = tri["margin"] - 0.0015
P("\n== C2 WALKING (legs_sweep tripod_hex, duty 0.5, rf 200, stride 60; A feet at 30/150/270, B at 90/210/330)")
P(f"tripod sim margin {tri['margin']*1e3:.1f} mm minus CG tol 1.5 -> {margin*1e3:.1f} mm; fmax {tri['fmax']:.3f} W = {tri['fmax']*W:.1f} N [calc]")
P(f"wave gait (5 feet down, duty 5/6): margin {wav['margin']*1e3:.1f} mm, fmax {wav['fmax']*W:.1f} N [calc]")
legs = {}
for leg, az in tri["az"].items():
    legs[leg] = LS.leg_torques("roll", tri["samples"][leg], az, leg[0], W, a_f, b_t, RF)
hipJ = max(l["hip"] for l in legs.values()); knee = max(l["knee"] for l in legs.values()); lat = max(l["lat"] for l in legs.values())
reach = {k: l["reach_ok"] for k, l in legs.items()}
lift = {g: LS.foot_lift(g, RF - LS.HIPS[g][0], a_f, b_t) for g in POLAR}
P(f"hip pitch joint {hipJ:.2f} N m, knee {knee:.2f}, roll {lat:.2f}; reach {reach}; 30 mm lift (hip, knee deg) {lift} [calc]")
for g in POLAR:
    hr, hz = LS.HIPS[g]; dz = LS.Z_FLOOR + LS.BARREL - hz
    P(f"  {g} hip at r {hr*1e3:.0f}, z {hz*1e3:.0f} mm; hip->foot {math.hypot(RF-hr, dz)*1e3:.0f} mm vs a+b {(a_f+b_t)*1e3:.0f} mm [calc]")
hipJ, knee, lat = float(hipJ), float(knee), float(lat)
servo = {"hip pitch (STS3215, 2:1)": hipJ / 2, "hip roll (STS3215, 3:1)": lat / 3, "knee (STS3215, 1:1)": knee}
ratios = {k: v / MOT["STS3215"]["cont"] for k, v in servo.items()}
P("servo torque N m:", {k: round(v, 2) for k, v in servo.items()})
P("ratio to continuous (0.98 N m):", {k: round(v, 2) for k, v in ratios.items()})
F_pk = tri["fmax"] * W
k2_wrong = F_pk * 0.15 * 0.060
P(f"knuckles 2-3 on back stops in stance -> 0 [criteria rule]; if the stop sense is wrong: k2 {k2_wrong:.2f} N m = {k2_wrong/MOT['STS3032']['cont']:.1f} x STS3032 cont [calc, 0.15 x 60 mm lever guessed]")
worst = max(ratios.values())
tq_pts = 3.0 if worst <= 0.8 else max(0.0, 3.0 * (1.5 - worst) / 0.7)
mg_pts = 4 * min(1, max(0, margin / 0.080))
dof_pts = 3.0
c2 = mg_pts + tq_pts + dof_pts
roll_rng = max(l["yaw_rng"][1] - l["yaw_rng"][0] for l in legs.values())
t_roll = roll_rng * 3 / 60 * 0.222
sw_seq = 2 * 0.222 + t_roll; sw_ovl = max(2 * 0.222, t_roll) + 0.1
v_seq = STRIDE / (sw_seq / 0.5); v_ovl = STRIDE / (sw_ovl / 0.5)
P(f"roll range {roll_rng:.0f} deg -> {t_roll:.2f} s at 3:1; swing {sw_seq:.2f} / {sw_ovl:.2f} s; speed {v_seq*1e3:.0f}-{v_ovl*1e3:.0f} mm/s [calc, 0.222 s/60 deg search summary]")
P(f"C2 score {c2:.2f} = margin {mg_pts:.2f} + torque {tq_pts:.2f} (worst {worst:.2f}) + DOF {dof_pts} (roll + pitch + knee in stance)")

# ------------------------------------------------------------------ C3 flight control
P("\n== C3 FLIGHT CONTROL")
m_c, Lc, dl = 1.2, 0.100, 15.0      # [repo v2 flight_control_rolling option 5, guessed]
auth = T * (m_c / M) * Lc * math.sin(math.radians(dl))
hold_deg = math.degrees(auth / 4.2)
oneP = [0.27 * e for e in (0.3, 0.5)]
c3 = 5 * min(1, auth / 0.56) + 2 + (2 if oneP[1] < 0.5 * auth else 0) + (1 if hold_deg >= 5 else 0)
P(f"gimbal authority {auth:.3f} N m per axis; take-off hold {hold_deg:.2f} deg (needs 5) [calc]")
P(f"1P moment {oneP[0]:.3f}-{oneP[1]:.3f} N m (encoder feather 0.3-0.5 deg) vs 0.5 x authority {0.5*auth:.3f} [calc]")
P(f"collective yes (6 feather servos); yaw diff rpm 0.13 N m per 1 % [repo] + diff collective ~{1.5*Q['A']/16:.2f} N m/deg per rotor [guessed scaling]")
P(f"C3 score {c3:.2f}")

# ------------------------------------------------------------------ C4 BOM
P("\n== C4 BOM (bought)")
n15 = 6 * 3 + 2 + 1
n32, n09 = 6, 6
n_kn = 6 * 3
BOM = [
 ("CubeMars RO80 KV105 Hall", 2, 137.99, "[repo-web: openelab https://openelab.io/a/s/products/cubemars-ro80-kv105-hall]"),
 ("Shelf FOC ESC with Hall input, 8S, >= 50 A peak (VESC-class)", 2, 110.0, "[guessed]"),
 ("Feetech STS3215 12 V", n15, 22.00, MOT["STS3215"]["src"]),
 ("Feetech STS3032 6 V", n32, 41.66, MOT["STS3032"]["src"]),
 ("Feetech SCS0009 6 V", n09, 9.00, MOT["SCS0009"]["src"]),
 ("Waveshare bus servo adapter", 3, 4.99, "[repo-web https://waveshare.com/bus-servo-adapter-a.htm]"),
 ("ESP32 dev board (2 rotor + 1 body)", 3, 8.0, "[guessed]"),
 ("2S 300 mAh LiPo (2 + 2 spare)", 4, 7.0, "[guessed]"),
 ("12 V boost + 6 V buck modules per rotor", 4, 6.0, "[guessed]"),
 ("12 V 20 A buck (body, pogo rail)", 1, 20.0, "[guessed]"),
 ("pogo pin connector pairs, 16-way", 2, 10.0, "[guessed]"),
 ("51100 thrust bearing", 6, 2.0, "[guessed price]"),
 ("6800ZZ radial bearing", 12, 1.5, "[guessed]"),
 ("MR63-class knuckle bearings", 2 * n_kn, 0.6, "[guessed]"),
 ("flanged bronze/polymer bushes", 36, 0.5, "[guessed]"),
 ("steel dowel pin assortment 3-5 mm", 1, 15.0, "[guessed]"),
 ("ball spring plungers (detents)", 30, 0.8, "[guessed]"),
 ("main pack 2 x 4S 2700 mAh in series (60 Wh class)", 2, 45.0, "[guessed]"),
 ("flight controller with IMU", 1, 40.0, "[guessed]"),
 ("rotor main bearings, thin-section", 4, 12.0, "[guessed]"),
 ("gimbal bearings 688ZZ", 4, 1.0, "[guessed]"),
 ("Hirth/pawl springs and cam hardware", 1, 5.0, "[guessed]"),
 ("fasteners + heat-set inserts kit", 1, 30.0, "[guessed]"),
 ("wire, connectors", 1, 30.0, "[guessed]"),
 ("PETG filament 2 kg", 2, 20.0, "[guessed]"),
]
tot = 0.0; n_bought = 0
for name, q, u, tag in BOM:
    tot += q * u; n_bought += q
    P(f"  {q:3d} x {name}: {u:.2f} -> {q*u:.2f} USD {tag}")
P(f"bought BOM {tot:.0f} USD, {n_bought} bought items [calc]")
printed = dict(shell_sections_split_2_each=6, mast_eye_body=4, segments=6 * 4, root_yokes_fittings=6 * 3, gears=6 * 4,
               toggles=n_kn + 6, hirth_rings=4, pawl=2, gimbal_parts=4, chassis_trays=2, pogo_blocks=4, rotor_elec_trays=2)
n_print = sum(printed.values())
act_joint = 6 * 5
act = act_joint + 2 + 1 + 2
P(f"printed parts ~{n_print} [guessed count]; total parts ~{n_bought + n_print}; actuators {act} ({act_joint} joint + 2 gimbal + 1 Hirth + 2 RO80)")
ded_cost = max(0, int((tot - 1200) // 300))
c4 = max(0, 10 - 0 - 0 - 0 - ded_cost - (1 if act > 30 else 0))
P(f"deductions: non-shelf 0, tight-fit 0, oversize 0 (shells split in 2 per section), cost {ded_cost}, actuators > 30: {act > 30}; C4 score {c4}")

# ------------------------------------------------------------------ C5 per joint
P("\n== C5 MOTOR AT EVERY JOINT")
mA = rot["A"]["Mprop"]
rows = [
 ("hip pitch", "STS3215 via 2:1", servo["hip pitch (STS3215, 2:1)"] / 2.94, "flight: root toggle on the CF line", None, None),
 ("hip roll / feather", "STS3215 via 3:1", max(servo["hip roll (STS3215, 3:1)"], mA / 3) / 2.94, f"flight hold prop moment {mA:.2f} N m /3 = {mA/3:.2f} N m", None, None),
 ("knee (knuckle 1)", "STS3215 1:1 in seg 1", servo["knee (STS3215, 1:1)"] / 2.94, "flight: toggle + back stop", 28.0, 55.0),
 ("knuckle 2", "STS3032 in seg 2", 0.0, "stance on back stop; stow curl ~0.05 N m = 0.11 stall [repo v2 guessed]", 15.5, 42.0),
 ("knuckle 3", "SCS0009 in seg 3", 0.0, "stance on back stop; stow curl ~0.03 N m = 0.13 stall [guessed]", 15.5, 42.0),
]
mot_of = {"knee (knuckle 1)": "STS3215", "knuckle 2": "STS3032", "knuckle 3": "SCS0009"}
env_fail = False; c5_ded = 0
for j, mot, r_st, note, seg_t, seg_l in rows:
    if seg_t is None:
        env = "in shell/yoke"
    else:
        mm = MOT[mot_of[j]]
        ok_t = mm["thick"] + 4 <= seg_t; ok_l = mm["length"] <= seg_l; ok_w = mm["shaft"] + 8 <= 60
        env_fail |= not (ok_t and ok_l and ok_w)
        env = f"thick {mm['thick']}+4 = {mm['thick']+4:.1f} vs {seg_t} -> {'OK' if ok_t else 'FAIL'}; length {mm['length']} vs {seg_l:.0f} {'OK' if ok_l else 'FAIL'}; shaft-axis {mm['shaft']}+8 horn vs 60 wide {'OK' if ok_w else 'FAIL'}"
    if r_st > 1.0: c5_ded += 2
    elif r_st > 0.6: c5_ded += 1
    P(f"  {j}: {mot}; design torque {r_st:.2f} x stall; {note}; envelope {env}")
P(f"mass per joint incl. structure: {m_arm*1e3:.0f} g / 5 = {m_arm*1e3/5:.0f} g [calc]")
g_out = max(rot["A"]["g_out"], rot["B"]["g_out"])
P(f"outer rotor-borne motor (SCS0009 seg 3): A {rot['A']['g_out']:.0f} g at r {rot['A']['r_out']*1e3:.0f} mm, B {rot['B']['g_out']:.0f} g at r {rot['B']['r_out']*1e3:.0f} mm [calc]")
g_ded = int(max(0, g_out - 500) // 500)
c5 = max(0, 10 - c5_ded - (1 if env_fail else 0) - g_ded)
P(f"C5 score {c5} (torque deductions {c5_ded}, envelope fail {env_fail}, g steps {g_ded})")

# ------------------------------------------------------------------ C6 loads
P("\n== C6 LOADS")
Froot = max(rot["A"]["F_root"], rot["B"]["F_root"]); Fk1 = max(rot["A"]["F_k1"], rot["B"]["F_k1"])
Ff = max(rot["A"]["F_feather"], rot["B"]["F_feather"])
P(f"root pull A {rot['A']['F_root']:.0f} N, B {rot['B']['F_root']:.0f} N; knuckle-1 pull {Fk1:.0f} N; feather bearing {Ff:.0f} N vs 51100 C0 14 kN -> SF {14000/Ff:.1f} [calc; C0 repo v2 pitch_mech]")
Y_DOWEL = 205.0     # MPa, 304 stainless dowel yield [guessed]
lug_max = 0
for nm, F, d, tl in (("root pin d5, lugs 2 x 10 mm", Froot, 5.0, 20.0), ("knuckle-1 pin d4, lugs 2 x 8 mm", Fk1, 4.0, 16.0)):
    tau = F / (2 * math.pi * d ** 2 / 4); sb = F / (d * tl); lug_max = max(lug_max, sb)
    P(f"  {nm}: double shear {tau:.0f} MPa vs 0.6 x {Y_DOWEL:.0f} = {0.6*Y_DOWEL:.0f}; lug bearing {sb:.1f} MPa vs 39 [calc]")
r_d, N_t, fw = 0.040, 24, 6.0
pitch = 2 * math.pi * r_d * 1000 / N_t
Tcap = (N_t / 3) * (pitch / 2 * fw * 0.5 * 39) * r_d
P(f"Hirth capacity {Tcap:.0f} N m [calc as V2 / locks_sweep O2]: SF walk {Tcap/8.3:.1f}, landing {Tcap/49.8:.1f}; spring preload slip = fuse")
P("knuckle landing path: knuckles 2-3 -> toggles/stops (yes); knee and hip pitch in the bent stance pose -> servo gears (6-13 x stall [repo v2 locks])")
P("rpm parts: no slip ring; pogo pins open in flight; Hirth open; pawl held out by CF; feather bearings oscillate only; RO80 no-load 5040 rpm [repo review] vs ~2000 -> none over rating")
P(f"rotor pack g-level at r 40 mm: {max(rot['A']['om'],rot['B']['om'])**2*0.04/G:.0f} g [calc]")
c6 = max(0, 10 - (1 if Froot > 2000 else 0) - (2 if lug_max > 39 else 0) - 1)
P(f"C6 score {c6}")

# ------------------------------------------------------------------ C7, C8
P("\n== C7 SKETCH FIT: 10/10 (seg 1 is 55 long x 60 wide, only 5 mm wider than long)")
P("\n== C8 BALL CLOSURE AND ROLLING")
step = 0.042 * math.sin(math.radians(0.18)) * 1e3 + 0.3 + 0.030 * math.sin(math.radians(0.5)) * 1e3
tau = m_c * G * Lc * math.sin(math.radians(dl))
slope = math.degrees(math.asin(tau / (M * G * RS))) - math.degrees(0.01)
c8 = (5 if step <= 1.0 else 2 if step <= 3 else 0) + 5 * min(1, max(0, slope / 5))
P(f"closure step ~{step:.2f} mm (toggle 0.18 deg x 42 mm + 0.3 mm print + feather 0.5 deg x 30 mm half chord) [repo rev6 toggle play, guessed]; detents hold")
P(f"rolling torque {tau:.3f} N m (gimbal bob); slope {slope:.2f} deg; C8 {c8:.2f}")

W8 = dict(C1=0.18, C2=0.18, C3=0.11, C4=0.15, C5=0.12, C6=0.12, C7=0.09, C8=0.05)
S = dict(C1=c1, C2=c2, C3=c3, C4=c4, C5=c5, C6=c6, C7=10, C8=c8)
wsum = sum(W8[k] * S[k] for k in W8)
P(f"\nweighted total {wsum:.2f} / 10: " + ", ".join(f"{k} {v:.2f}" for k, v in S.items()))

summary = dict(M=M, arm_g=m_arm * 1e3, hover_min=t_min, hover_ann=h["annulus"]["t"], Pbus=h["full"]["Pb"], FM=fm, tc=tc,
               A_full=h["full"]["A"], Q=Q, QR=QR, rpm={g: rot[g]["rpm"] for g in rot},
               hover_lean=hl["full"]["t"], Q_lean=Ql, M_lean=M_lean,
               margin_mm=margin * 1e3, wave_margin_mm=wav["margin"] * 1e3, hip_servo=servo["hip pitch (STS3215, 2:1)"],
               servo=servo, ratios=ratios, speed_mm_s=[v_seq * 1e3, v_ovl * 1e3], auth=auth, bom=tot, act=act,
               g_out=g_out, root_pull=Froot, k1_pull=Fk1, lug_max=lug_max, stow_margin=stow, step=step, slope=slope,
               scores=S, weighted=wsum)
with open(os.path.join(HERE, "rough.json"), "w") as f: json.dump(summary, f, indent=1, default=float)
with open(os.path.join(HERE, "rough_out.txt"), "w") as f: f.write("\n".join(OUT) + "\n")
