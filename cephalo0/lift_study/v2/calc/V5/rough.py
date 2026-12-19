#!/usr/bin/env python3
"""Cephalo-0 lift study v2, ROUGH ESTIMATE of variant V5:
BOLD: swashplate cyclic on rotor A with wide thin cambered blades (real flight control, no CG trim).

Run: python3 rough.py   (numpy; imports ../legs/legs_sweep.py read-only for the quad crawl model)
Writes rough_out.txt and rough.json next to this file.

Tags: [repo] project or repo file, [repo-web] price or spec that a repo/project file quotes from a
search summary with the URL that file gives (vendor pages are blocked from this session:
seeedstudio.com, openelab.io and robotshop.com were refused by the proxy on 2026-12-17),
[calc] computed here, [guessed] no source.  Nothing is measured.
Method and conventions follow ../V4/rough.py and ../V2/rough.py so the variants score on the same rules.

Interpretation of the variant text (my reading, stated because the text is short):
 * 4 arms, 2 per rotor (A = bottom cap, B = band), coax, CubeMars RO80 hub motors (rev6.1 drive).
 * Chain from the shell: yaw turret (STS3215, shell side) -> hip pitch pin (STS3215 via printed 2:1
   + parallel torsion spring) -> hip yoke with the feather bearing (51100 + 2 radial) -> ROOT HOUSING
   (the femur, 50 x 110 x 29 mm, holds the knee STS3215 that drives knuckle 1 through a pushrod)
   -> knuckle 1 (knee) -> seg 1 -> K2 -> seg 2 -> K3 -> seg 3 -> K4 -> seg 4 (tip).
   Segments 45 long x 110 wide x 15.5 thick.  STS3032 for K2, K3, K4 (in segs 1, 2, 3).
 * Rotor A feather: swashplate (3 STS3215 on the fixed mast) -> pitch links -> horns.  Locked at
   0 deg by a small servo pin (SCS0009) in leg and ball mode.  Rotor B feather: 1 STS3215 per blade
   through a printed 3:1 gear (collective only, differential collective for yaw).
"""
import importlib.util, json, math, os

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = []
def P(*a):
    s = " ".join(str(x) for x in a); OUT.append(s); print(s)

# ------------------------------------------------------------------ constants [criteria]
G, RHO, RS = 9.81, 1.2, 0.150
ETA, P_FIX, E_WH = 0.83, 30.0, 60.0
Q_LIM = 3.6                 # N m motor/ESC limit per rotor [repo rev6]
CL = 0.538                  # [repo v2 arm_form_sweep, calibrated on rev6 rotor A]
CORE = 3.50 * 1.05          # kg [repo, criteria C1 rule]
PETG = 1.27e3               # kg/m3 [repo rev6]
SKIN = 1.2e-3               # m [criteria rule]
RIB = 1.45                  # skin x 1.45 [criteria rule]
HW_KN, WIRE = 4.0e-3, 1.5e-3   # kg per segment [criteria rule, guessed]
TOGGLE = 8.0e-3             # kg per knuckle toggle [repo v2 locks O7, guessed]
NB = 2                      # blades (arms) per rotor [variant: 4 arms, 2 rotors]
THETA = 16.0                # deg hover pitch used for the propeller moment [repo rev6 choice]

MOT = {
 "STS3215": dict(m=0.055, stall=2.94, thick=24.7, length=45.2, shaft=35.0, usd=22.00,
     src="[repo-web: Seeed USD 22.00 https://www.seeedstudio.com/STS3215-30KG-Serial-Servo-p-6340.html ; 45.2x24.7x35 mm, 55 g, 30 kg.cm at 12 V]"),
 "STS3032": dict(m=0.020, stall=0.441, thick=12.1, length=23.2, shaft=28.5, usd=41.66,
     src="[repo-web v2 arm_form_sweep search summary: RobotShop USD 41.66, 20 g, 4.5 kg.cm at 6 V, 23.2x12.1x28.5 mm]"),
 "SCS0009": dict(m=0.0132, stall=0.2256, thick=12.1, length=23.2, shaft=25.25, usd=9.00,
     src="[repo-web v2 arm_form_sweep search summary: Seeed USD 9, 13.2 g, 2.3 kg.cm, 23.2x12.1x25.25 mm]"),
}
for v in MOT.values(): v["cont"] = v["stall"] / 3.0      # [repo v2 convention]

# ------------------------------------------------------------------ geometry [variant + my choices]
# exit (hip pin) polar angles from the bottom pole.  Chosen so that (1) the 250 mm arm stows up toward
# the mast inside the arc and (2) the two rotor planes are as far apart as the stow allows [calc below].
POLAR = {"A": 36.0, "B": 56.0}          # [design choice here; rev6.1 uses A 54 / B 66 repo legs_up]
MAST_KEEP = 25.0                        # deg from the top pole [repo v2 arm_form, guessed]
CLEAR = 0.040                           # belly clearance [repo v2 legs_sweep, guessed]
L_YOKE = 0.020                          # hip pin -> root housing (feather bearing stack) [guessed]
CH = 0.110                              # chord = segment width [variant]
ROOTH = (0.050, CH, 0.029, "STS3215")   # root housing = femur, 50 long, 29 thick for the knee STS3215 (24.7 + 2 x 2) [variant + calc]
SEG = (0.045, CH, 0.0155)               # 45 long x 110 wide x 15.5 thick [variant]
SEG_MOT = ["STS3032", "STS3032", "STS3032", None]   # seg 1-3 carry the K2-K4 motors, seg 4 is the tip
L_ARM = ROOTH[0] + 4 * SEG[0]           # root housing + 4 segments, 230 mm [calc]

def frame(s, c, t):
    area = 2 * c * s + 2 * s * t + c * t
    return area * SKIN * PETG * RIB     # [criteria rule]

ROD_HW = 0.008                          # M3 pushrod + 2 rod ends + horn [repo v2 legs_sweep, guessed]
# outboard of the hip pin, in order (name, length, chord, thick, mass)
def arm_parts(g):
    parts = []
    yoke = 0.045 + (0.0132 + 0.005 + 0.008 if g == "A" else 0.055 + 0.015)
    # A: feather stack 45 g [repo v2 legs_sweep YOKE_HW, guessed] + lock pin SCS0009 + pin hw 5 g + horn 8 g [guessed]
    # B: feather stack 45 g + feather STS3215 + printed 3:1 gear 15 g [repo v2 GEAR_HW guessed]
    parts.append(("hip yoke + feather", L_YOKE, 0.040, 0.030, yoke))
    s, c, t, _ = ROOTH
    parts.append(("root housing (femur, knee STS3215)", s, c, t,
                  frame(s, c, t) + MOT["STS3215"]["m"] + ROD_HW + HW_KN + WIRE + TOGGLE))
    for i, mot in enumerate(SEG_MOT):
        s, c, t = SEG
        m = frame(s, c, t) + HW_KN + WIRE + (MOT[mot]["m"] + TOGGLE if mot else 0.0)
        parts.append((f"seg {i+1}" + (f" ({mot})" if mot else " (tip)"), s, c, t, m))
    return parts

SHELL_ROOT = {  # per arm, on the rotor shell inboard of the hip pin (r ~ rr)
 "yaw turret STS3215": MOT["STS3215"]["m"],
 "turret hw: thin-section bearing + ring + lock pin [repo v2 legs_sweep TURRET_HW, guessed]": 0.040,
 "hip pitch STS3215": MOT["STS3215"]["m"],
 "printed 2:1 pair [repo v2 GEAR_HW, guessed]": 0.015,
 "torsion spring + cam [repo v2 SPRING_HW, guessed]": 0.012,
 "root fitting + lock bolt hw [repo v2 arm_form ROOT_FIT, guessed]": 0.035,
}
M_SROOT = sum(SHELL_ROOT.values())

SHELL = {  # kg, every shell-side or body addition beyond the core
 "rotor packs 2 x 2S 300 mAh LiPo [guessed 20 g each]": 0.040,
 "rotor 12 V boost + 6 V buck + ORing, 2 rotors [guessed 12 g each]": 0.024,
 "rotor ESP32 + bus adapter, 2 rotors [guessed 8 g each]": 0.016,
 "rotor balance masses opposite the packs [guessed 10 g each]": 0.020,
 "pogo blocks, rotor + body halves, 2 interfaces [guessed 10 g each half]": 0.040,
 "body 12 V 20 A buck feeding the pogo rail [guessed]": 0.030,
 "ratchet ring + centrifugal pawl, 2 rotors [repo v2 locks O8, guessed 45 g each]": 0.090,
 "servo pawl (other sense): SCS0009 + 10 g hw, 2 rotors [guessed hw]": 2 * (0.0132 + 0.010),
 "swashplate: 3 STS3215 on the mast": 3 * MOT["STS3215"]["m"],
 "swashplate: thin-section bearing ~60 mm bore [guessed 90 g]": 0.090,
 "swashplate: printed inner + outer ring, servo mounts, anti-rotation guide [guessed]": 0.060,
 "swashplate: 2 pitch links M3 + 4 ball links [guessed]": 0.015,
}
M_SHELL = sum(SHELL.values())

PARTS = {g: arm_parts(g) for g in ("A", "B")}
m_out = {g: sum(p[4] for p in PARTS[g]) for g in PARTS}   # outboard of the hip pin
m_arm = {g: m_out[g] + M_SROOT for g in PARTS}
M = CORE + 2 * m_arm["A"] + 2 * m_arm["B"] + M_SHELL
T = M * G
P("== MASS BUDGET")
P(f"core 3.50 x 1.05 = {CORE:.3f} kg [repo]")
for g in ("A", "B"):
    P(f"arm {g} outboard of hip pin: " + ", ".join(f"{n} {m*1e3:.1f} g" for n, s, c, t, m in PARTS[g]) + f" -> {m_out[g]*1e3:.0f} g [calc rule]")
P("shell-side root group per arm:", {k: round(v * 1e3, 1) for k, v in SHELL_ROOT.items()}, f"sum {M_SROOT*1e3:.0f} g")
P(f"arm totals A {m_arm['A']*1e3:.0f} g, B {m_arm['B']*1e3:.0f} g; 4 arms {2*(m_arm['A']+m_arm['B'])*1e3:.0f} g [calc]")
P("shell/body additions:", {k: round(v * 1e3, 1) for k, v in SHELL.items()}, f"sum {M_SHELL*1e3:.0f} g")
P(f"M = {M:.3f} kg, T = {T:.1f} N [calc]")

# ------------------------------------------------------------------ C1 hover
def rotor(g, Mtot):
    rr = RS * math.sin(math.radians(POLAR[g]))       # hip pin radius; arm horizontal in flight
    r0 = rr + L_YOKE                                  # blade (root housing) starts here
    R = r0 + L_ARM
    Tr = Mtot * G / 2
    blade = [p for p in PARTS[g] if p[0] != "hip yoke + feather"]
    c_mean = sum(p[1] * p[2] for p in blade) / L_ARM
    om = math.sqrt(Tr / (0.5 * RHO * CL * NB * c_mean * (R ** 3 - r0 ** 3) / 3))
    rc, F, Ffe, Fk1, g_out, r_out, num, den, I_ch = rr, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    for i, (n, s, c, t, m) in enumerate(PARTS[g]):
        rmid = rc + s / 2
        f = m * om ** 2 * rmid
        F += f
        if i >= 1:
            Ffe += f
            w = (rc + s) ** 3 - rc ** 3; num += w * t / c; den += w
            I_ch += m * (c ** 2 - t ** 2) / 12
        if i >= 2: Fk1 += f
        if "STS3032" in n: g_out, r_out = om ** 2 * rmid / G, rmid
        rc += s
    Mprop = om ** 2 * I_ch * math.sin(math.radians(THETA)) * math.cos(math.radians(THETA))
    return dict(rr=rr, r0=r0, R=R, om=om, rpm=om * 60 / 2 / math.pi, F_root=F, F_feather=Ffe, F_k1=Fk1,
                g_out=g_out, r_out=r_out, tc=num / den, c=c_mean, I_ch=I_ch, Mprop=Mprop)

IDLE, ACT = 0.08 * 12, 0.3 * 12     # W idle bus servo, W holding servo [repo v2 shell_drive / pitch_mech, guessed currents]
HOLD = {"A": NB * 7 * IDLE,                       # turret, hip, knee, K2-K4, lock pin idle
        "B": NB * (6 * IDLE + ACT),               # 6 idle + feather servo holding
        "swash (fixed side, on the bus)": 3 * ACT}
P_HOLD = sum(HOLD.values())

def fm_rule(tc):
    return 0.45 if tc <= 0.24 else (0.40 if tc <= 0.30 else 0.33)

def hover(Mtot, fm_override=None):
    rot = {g: rotor(g, Mtot) for g in ("A", "B")}
    Tt = Mtot * G
    A_full = math.pi * (rot["A"]["R"] ** 2 + rot["B"]["R"] ** 2) / 2
    A_ann = A_full - math.pi * RS ** 2
    tc = (rot["A"]["tc"] + rot["B"]["tc"]) / 2
    fm = fm_override if fm_override else fm_rule(tc)
    res = {}
    for lab, A in (("full", A_full), ("annulus", A_ann)):
        Pi = Tt ** 1.5 / math.sqrt(2 * RHO * A)
        Ps = Pi * 1.28 / fm
        Pb = Ps / ETA + P_FIX + P_HOLD
        res[lab] = dict(A=A, Pi=Pi, Ps=Ps, Pb=Pb, t=E_WH * 60 / Pb)
    Q = {g: res["full"]["Ps"] / 2 / rot[g]["om"] for g in ("A", "B")}
    return rot, res, fm, tc, Q

rot0, h0, fm0, tc, Q0 = hover(M)
FM_THIN = 0.45 * 1.31     # [guessed: v2 pitch-sweep ratio thin_flat/repo_plan 0.426/0.325 = 1.31, allowed only if t/c <= 0.15]
thin_ok = tc <= 0.15
rot, h, fm, _, Q = hover(M, FM_THIN if thin_ok else None)
P("\n== C1 HOVER")
P(f"exit polar A {POLAR['A']:.0f}, B {POLAR['B']:.0f} deg; hip pin r A {rot['A']['rr']*1e3:.1f}, B {rot['B']['rr']*1e3:.1f} mm; "
  f"rotor plane gap {RS*(math.cos(math.radians(POLAR['A']))-math.cos(math.radians(POLAR['B'])))*1e3:.1f} mm [calc]")
P(f"R_tip A {rot['A']['R']*1e3:.1f} mm, B {rot['B']['R']*1e3:.1f} mm; blade root r0 A {rot['A']['r0']*1e3:.1f}, B {rot['B']['r0']*1e3:.1f}; chord {CH*1e3:.0f} mm, {NB} blades per rotor [calc]")
P(f"A full = {h['full']['A']:.4f} m2, annulus {h['annulus']['A']:.4f} m2 [calc]")
P(f"thrust-weighted t/c A {rot['A']['tc']:.3f}, B {rot['B']['tc']:.3f}, mean {tc:.3f} (root housing 29/110 = {0.029/0.110:.3f}, segments 15.5/110 = {0.0155/0.110:.3f}) [calc]")
P(f"FM: rule gives {fm0} for t/c {tc:.3f}; thin-skin x1.31 allowed only if t/c <= 0.15 -> {'YES' if thin_ok else 'NO'}; used FM {fm:.3f} [guessed rule]")
P(f"in-flight hold power {P_HOLD:.1f} W: " + ", ".join(f"{k} {v:.1f} W" for k, v in HOLD.items()) + " [calc, guessed currents]")
for lab in ("full", "annulus"):
    x = h[lab]; P(f"{lab}: P_ideal {x['Pi']:.0f} W, P_shaft {x['Ps']:.0f} W, bus {x['Pb']:.0f} W, hover {x['t']:.2f} min [calc]")
P(f"rpm A {rot['A']['rpm']:.0f}, B {rot['B']['rpm']:.0f}; tip speed A {rot['A']['om']*rot['A']['R']:.1f}, B {rot['B']['om']*rot['B']['R']:.1f} m/s [calc]")
QR = {g: Q[g] / Q_LIM for g in Q}
P(f"Q A {Q['A']:.2f} N m ({QR['A']:.2f} of 3.6), B {Q['B']:.2f} N m ({QR['B']:.2f}) [calc]")
t_min = h["full"]["t"]
worst_q = max(QR.values())
c1_raw = 10 * min(1, max(0, (t_min - 1.5) / 2.0))
c1 = 0.0 if worst_q > 1.0 else (min(c1_raw, 3.0) if worst_q > 0.9 else c1_raw)
thrust_margin = (1 / worst_q - 1) * 100       # fixed pitch: T ~ Q at constant pitch [calc]
P(f"C1 score {c1:.2f} (raw {c1_raw:.2f}; worst torque ratio {worst_q:.3f}); thrust margin at 3.6 N m, fixed pitch: {thrust_margin:.0f} % [calc]")
P(f"  conservative FM 0.45 (no thin-skin credit): bus {h0['full']['Pb']:.0f} W, hover {h0['full']['t']:.2f} min (annulus {h0['annulus']['t']:.2f}), Q A {Q0['A']:.2f} B {Q0['B']:.2f} N m [calc]")
rT, hT, _, _, QT = hover(M, FM_THIN)
P(f"  sensitivity, thin-skin credit FM {FM_THIN:.3f} given anyway (t/c misses 0.15 by {tc-0.15:.3f}) [guessed]: bus {hT['full']['Pb']:.0f} W, hover {hT['full']['t']:.2f} min, Q A {QT['A']:.2f} ({QT['A']/Q_LIM:.2f}) B {QT['B']:.2f} ({QT['B']/Q_LIM:.2f}) N m [calc]")
P(f"  Q ~ M at fixed FM (P ~ M^1.5, rpm ~ M^0.5): M for worst ratio 1.00 -> {M/worst_q:.2f} kg, 0.90 -> {M*0.9/worst_q:.2f} kg [calc]")
# sensitivity: envelope-fixed segment thickness 16.5 mm (STS3032 12.1 + 2 x 2 walls = 16.1) [calc]
SEG_SAVE = SEG
SEG = (0.045, CH, 0.0165); PARTS = {g: arm_parts(g) for g in ("A", "B")}
rf_, hf_, fmf, tcf, Qf = hover(M)
thin_f = tcf <= 0.15
rf2, hf2, _, _, Qf2 = hover(M, FM_THIN if thin_f else None)
P(f"  sensitivity, segments 16.5 mm thick (envelope fix): t/c {tcf:.3f} -> thin credit {'YES' if thin_f else 'NO'}, hover {hf2['full']['t']:.2f} min [calc, mass change ignored]")
SEG = SEG_SAVE; PARTS = {g: arm_parts(g) for g in ("A", "B")}

# ------------------------------------------------------------------ stow arcs
P("\n== STOW ARCS (4 arms stow UP toward the mast)")
phi_top = max(MAST_KEEP, math.degrees(math.asin(4 * CH / (2 * math.pi * RS))))
need = L_YOKE + L_ARM
stow = {}
for g in POLAR:
    arc = RS * math.radians(180 - phi_top - POLAR[g]); stow[g] = arc - need
    P(f"{g}: exit polar {POLAR[g]:.0f}, arc to the mast keep-out ({phi_top:.1f} deg) {arc*1e3:.0f} vs need {need*1e3:.0f} mm -> margin {(arc-need)*1e3:.0f} mm [calc]")
P(f"max exit polar for this arm length: {180 - phi_top - math.degrees(need/RS):.1f} deg; rev6.1 B at 66 deg would miss by {(need - RS*math.radians(180-phi_top-66))*1e3:.0f} mm [calc]")
P("NOTE: a stowed arm runs from its exit (polar 36 / 56) to polar ~150, so it lies across band B and the fixed upper body [calc]")

# ------------------------------------------------------------------ C2 legs (legs_sweep crawl model)
spec = importlib.util.spec_from_file_location("legs_sweep", os.path.join(HERE, "..", "legs", "legs_sweep.py"))
LS = importlib.util.module_from_spec(spec); spec.loader.exec_module(LS)
LS.HIPS = {g: LS.hip(POLAR[g]) for g in POLAR}
LS.Z_FLOOR = -(RS + CLEAR)
W = T
STRIDE = 0.060                       # [repo v2 legs_sweep]
a_f = L_YOKE + ROOTH[0]              # hip pin -> knee pin 70 mm [calc]
b_t = 3 * SEG[0] - 0.008             # knee -> contact on the K4 barrel: segs 1-3 straight on back stops, seg 4 curled up as a toe
                                     # (a straight 4-segment tibia, b 172 mm, fails the 30 mm foot lift on B and needs 4.3 N m at the knee) [calc, 8 mm barrel repo joints doc]
KNEE_LEVER = 1.5                     # pushrod horn ratio knee horn / servo horn (20 / 13.3 mm) [design choice]
best = None
for RF in (0.170, 0.185, 0.200, 0.215):
    cr = LS.crawl_quad(RF, STRIDE, beta=0.85, sway=True, sway_max=0.045)
    legs = {leg: LS.leg_torques("yaw", cr["samples"][leg], az, cr["grp"][leg], W, a_f, b_t, RF) for leg, az in cr["az"].items()}
    hipJ = max(l["hip"] for l in legs.values()); knee = max(l["knee"] for l in legs.values()); lat = max(l["lat"] for l in legs.values())
    ok = all(l["reach_ok"] for l in legs.values()) and all(LS.foot_lift(g, RF - LS.HIPS[g][0], a_f, b_t) for g in POLAR)
    wr = max(hipJ / 4, knee / KNEE_LEVER, lat) / MOT["STS3215"]["cont"]
    P(f"rf {RF*1e3:.0f}: sim margin {cr['margin']*1e3:.1f} mm (sway {cr['sway']*1e3:.0f}), fmax {cr['fmax']*W:.1f} N, hip {hipJ:.2f}, knee {knee:.2f}, yaw {lat:.2f} N m, reach+lift {ok}, worst servo/cont {wr:.2f} [calc]")
    if ok and (best is None or wr < best[6]):
        best = (RF, cr, legs, hipJ, knee, lat, wr)
RF, crawl, legs, hipJ, knee, lat, _ = best
hipJ, knee, lat = float(hipJ), float(knee), float(lat)
margin = crawl["margin"] - 0.0015
P(f"\n== C2 WALKING (legs_sweep crawl_quad, duty 0.85, sway cap 45 mm, rf {RF*1e3:.0f}, stride 60; A legs LF/RH, B legs LH/RF)")
P(f"sim margin {crawl['margin']*1e3:.1f} mm minus CG tol 1.5 -> {margin*1e3:.1f} mm; peak foot load {crawl['fmax']:.3f} W = {crawl['fmax']*W:.1f} N [calc]")
for g in POLAR:
    hr, hz = LS.HIPS[g]; dz = LS.Z_FLOOR + LS.BARREL - hz
    P(f"  {g} hip at r {hr*1e3:.0f}, z {hz*1e3:.0f} mm; hip->foot {math.hypot(RF-hr, dz)*1e3:.0f} mm vs a+b {(a_f+b_t)*1e3:.0f} mm; 30 mm lift (hip, knee deg) {LS.foot_lift(g, RF-hr, a_f, b_t)} [calc]")
spring = hipJ / 2                              # parallel torsion spring set to half the peak hip moment [repo v2 legs_sweep O4 rule]
servo = {"hip pitch (STS3215, 2:1 + spring)": max(hipJ - spring, spring) / 2,
         "knee (STS3215 via pushrod 1.5:1)": knee / KNEE_LEVER,
         "yaw turret (STS3215, 1:1)": lat}
ratios = {k: v / MOT["STS3215"]["cont"] for k, v in servo.items()}
P(f"joint peaks: hip {hipJ:.2f}, knee {knee:.2f}, yaw {lat:.2f} N m; spring {spring:.2f} N m [calc]")
P("servo torque N m:", {k: round(v, 2) for k, v in servo.items()})
P("ratio to continuous (stall/3 = 0.98 N m):", {k: round(v, 2) for k, v in ratios.items()})
P(f"  knee at 1:1 pushrod would be {knee/MOT['STS3215']['cont']:.2f} x cont [calc]")
P("distal knuckles K2-K3 on their back stops in stance -> 0 [criteria rule]; K4 holds the curled toe (seg 4, 34 g) only; contact load goes through the K4 pin")
worst = max(ratios.values())
tq_pts = 3.0 if worst <= 0.8 else max(0.0, 3.0 * (1.5 - worst) / 0.7)
mg_pts = 4 * min(1, max(0, margin / 0.080))
dof_pts = 3.0
c2 = mg_pts + tq_pts + dof_pts
yaw_rng = max(l["yaw_rng"][1] - l["yaw_rng"][0] for l in legs.values())
t_yaw = yaw_rng / 60 * 0.222
sw_seq = 2 * 0.222 + t_yaw; sw_ovl = max(2 * 0.222, t_yaw) + 0.1
v_seq = STRIDE / (sw_seq / (1 - 0.85)); v_ovl = STRIDE / (sw_ovl / (1 - 0.85))
P(f"yaw range {yaw_rng:.0f} deg -> {t_yaw:.2f} s at 1:1; swing {sw_seq:.2f} / {sw_ovl:.2f} s; speed {v_seq*1e3:.1f}-{v_ovl*1e3:.1f} mm/s [calc, 0.222 s/60 deg search summary, V2 speed formula]")
P(f"C2 score {c2:.2f} = margin {mg_pts:.2f} + torque {tq_pts:.2f} (worst {worst:.2f}) + DOF {dof_pts} (yaw + hip pitch + knee in stance)")

# ------------------------------------------------------------------ C3 flight control
P("\n== C3 FLIGHT CONTROL")
k_sw, cyc = 0.44, 6.0                     # N m per deg on rotor A, +-6 deg [repo v2 flight_control_rolling]
auth = k_sw * cyc
hold_deg = math.degrees(auth / 4.2)
err = (0.3, 0.5)                          # deg: threaded ball links trimmed 1/8 turn (0.0625 mm / 20 mm horn = 0.18 deg) + servo step -> encoder-feather class [v2 pitch sweep class, guessed fit]
oneP = [0.27 * e for e in err]
c3 = 5 * min(1, auth / 0.56) + 2 + (2 if oneP[1] < 0.5 * auth else 0) + (1 if hold_deg >= 5 else 0)
P(f"swashplate authority {auth:.2f} N m per axis at +-{cyc:.0f} deg; take-off hold {hold_deg:.0f} deg (needs 5) [repo k, calc]")
P(f"1P moment {oneP[0]:.3f}-{oneP[1]:.3f} N m (pitch error {err[0]}-{err[1]} deg) vs 0.5 x authority {0.5*auth:.2f} [calc]")
P(f"collective yes (swash on A, 2 feather servos on B): thrust dump and zero-pitch spin-up")
P(f"yaw: diff rpm 0.13 N m per 1 % [repo] + B differential collective ~{1.5*Q['B']/THETA:.2f} N m per deg [guessed scaling as V4]")
P(f"CG offset the swash can trim: 1 deg cyclic = {k_sw:.2f} N m = {k_sw/T*1e3:.1f} mm of CG at hover [calc]")
P(f"C3 score {c3:.2f}")

# swash and B feather loads
Mp = max(rot["A"]["Mprop"], rot["B"]["Mprop"])
F_link = rot["A"]["Mprop"] / 0.020
T_swash = 2 * F_link / 3 * 0.015
T_Bfeather = rot["B"]["Mprop"] / 3
P(f"propeller moment per blade at {THETA:.0f} deg: A {rot['A']['Mprop']:.2f}, B {rot['B']['Mprop']:.2f} N m (chordwise inertia A {rot['A']['I_ch']*1e4:.2f}, B {rot['B']['I_ch']*1e4:.2f} kg cm2) [calc]")
P(f"A pitch link {F_link:.0f} N on a 20 mm horn; swash servo {T_swash:.2f} N m on 15 mm arm (3 share 2 links) = {T_swash/2.94:.2f} x stall [calc as flight_control_rolling]")
P(f"B feather servo through 3:1: {T_Bfeather:.2f} N m = {T_Bfeather/2.94:.2f} x stall, held all flight [calc]")

# ------------------------------------------------------------------ C4 BOM
P("\n== C4 BOM (bought)")
n15 = 4 * 3 + 2 + 3              # turret, hip, knee per arm + 2 B feather + 3 swash
n32 = 4 * 3
n09 = 2 + 2                      # A feather lock pins + servo pawls
n_kn = 4 * 4                     # K1-K4 per arm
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
 ("51100 thrust bearing (feather, 4 blades)", 4, 2.0, "[guessed price]"),
 ("6800ZZ radial bearing (feather 2 per blade)", 8, 1.5, "[guessed]"),
 ("thin-section ball bearing ~60 mm bore (swashplate, 618xx/61812 class)", 1, 15.0, "[guessed]"),
 ("rotor main bearings, thin-section", 4, 12.0, "[guessed]"),
 ("turret thin-section bearings", 4, 8.0, "[guessed]"),
 ("M3 ball links (RC heli type), pack of 10", 1, 8.0, "[guessed]"),
 ("MR63-class knuckle bearings", 2 * n_kn, 0.6, "[guessed]"),
 ("flanged bronze/polymer bushes", 32, 0.5, "[guessed]"),
 ("steel dowel pin assortment 3-5 mm", 1, 15.0, "[guessed]"),
 ("torsion springs (hip, 4) + pawl springs", 1, 12.0, "[guessed]"),
 ("ball spring plungers (detents)", 24, 0.8, "[guessed]"),
 ("main pack 2 x 4S 2700 mAh in series (60 Wh class)", 2, 45.0, "[guessed]"),
 ("flight controller with IMU", 1, 40.0, "[guessed]"),
 ("fasteners + heat-set inserts kit", 1, 30.0, "[guessed]"),
 ("wire, connectors", 1, 30.0, "[guessed]"),
 ("PETG filament 2 kg", 2, 20.0, "[guessed]"),
]
tot = 0.0; n_bought = 0
for name, q, u, tag in BOM:
    tot += q * u; n_bought += q
    P(f"  {q:3d} x {name}: {u:.2f} -> {q*u:.2f} USD {tag}")
P(f"bought BOM {tot:.0f} USD, {n_bought} bought items [calc]")
printed = dict(shell_sections_split=6, mast_eye_body=4, segments=4 * 4, root_housings=4, hip_yokes_feather_housings=4,
               turrets=4, gears=4 + 2, toggles=n_kn, pushrods_horns=4, swash_rings_mounts=5, pitch_horns=2,
               ratchet_rings_pawls=6, lock_pins=2, chassis_trays=2, pogo_blocks=4, rotor_elec_trays=2)
n_print = sum(printed.values())
act_joint = 4 * 6
act = act_joint + 2 + 2 + 3 + 2 + 2
P(f"printed parts ~{n_print} [guessed count]; total parts ~{n_bought + n_print}")
P(f"actuators {act}: {act_joint} leg/arm joint (turret, hip, knee, K2-K4 x 4) + 2 B feather + 2 A feather lock pins + 3 swash + 2 servo pawls + 2 RO80")
ded_cost = max(0, int((tot - 1200) // 300))
tight = 0   # swash rings ride on a bought bearing, links are bought ball links, feather on bought bearings
c4 = max(0, 10 - 0 - tight - 0 - ded_cost - (1 if act > 30 else 0))
P(f"deductions: non-shelf 0, tight-fit 0 (swash on bought bearing + ball links), oversize 0 (shells split), cost {ded_cost}, actuators > 30: {act > 30}; C4 score {c4}")

# ------------------------------------------------------------------ C5 per joint
P("\n== C5 MOTOR AT EVERY JOINT")
rows = [
 ("A feather", "swash-coupled (3 shared STS3215) + SCS0009 lock pin", T_swash / 2.94, "flight: swash servos hold the propeller moment", None),
 ("B feather", "STS3215 via 3:1", T_Bfeather / 2.94, "flight: holds the propeller moment all flight", None),
 ("yaw turret", "STS3215 1:1 (shell)", servo["yaw turret (STS3215, 1:1)"] / 2.94, "stance", None),
 ("hip pitch", "STS3215 2:1 + spring (shell)", servo["hip pitch (STS3215, 2:1 + spring)"] / 2.94, "stance", None),
 ("knee K1", "STS3215 in root housing via pushrod 1.5:1", servo["knee (STS3215 via pushrod 1.5:1)"] / 2.94, "stance; flight on toggle + back stop", ("STS3215", ROOTH[2], ROOTH[0])),
 ("K2", "STS3032 in seg 1", 0.05 / 0.441, "stance on back stop; stow curl ~0.05 N m [repo v2 guessed]", ("STS3032", SEG[2], SEG[0])),
 ("K3", "STS3032 in seg 2", 0.05 / 0.441, "same", ("STS3032", SEG[2], SEG[0])),
 ("K4", "STS3032 in seg 3", 0.03 / 0.441, "same, lighter tip", ("STS3032", SEG[2], SEG[0])),
]
env_fail = False; c5_ded = 0
for j, mot, r_st, note, env in rows:
    if env is None:
        es = "in shell / yoke / mast"
    else:
        mm = MOT[env[0]]
        ok_t = mm["thick"] + 4 <= env[1] * 1e3 + 1e-9; ok_l = mm["length"] <= env[2] * 1e3; ok_w = mm["shaft"] + 8 <= CH * 1e3
        env_fail |= not (ok_t and ok_l and ok_w)
        es = (f"thick {mm['thick']}+4 = {mm['thick']+4:.1f} vs {env[1]*1e3:.1f} {'OK' if ok_t else 'FAIL'}; "
              f"length {mm['length']} vs {env[2]*1e3:.0f} {'OK' if ok_l else 'FAIL'}; shaft-axis {mm['shaft']}+8 vs {CH*1e3:.0f} wide {'OK' if ok_w else 'FAIL'}")
    if r_st > 1.0: c5_ded += 2
    elif r_st > 0.6: c5_ded += 1
    P(f"  {j}: {mot}; design torque {r_st:.2f} x stall; {note}; envelope {es}")
per_joint = (m_arm["A"] + m_arm["B"]) / 2 / 6
P(f"mass per joint incl. structure: arm {(m_arm['A']+m_arm['B'])/2*1e3:.0f} g / 6 joints = {per_joint*1e3:.0f} g (+ swash {sum(v for k,v in SHELL.items() if 'swash' in k)*1e3:.0f} g for rotor A pitch) [calc]")
g_out = max(rot["A"]["g_out"], rot["B"]["g_out"])
P(f"outer rotor-borne motor (STS3032 in seg 3): A {rot['A']['g_out']:.0f} g at r {rot['A']['r_out']*1e3:.0f} mm, B {rot['B']['g_out']:.0f} g at r {rot['B']['r_out']*1e3:.0f} mm [calc]")
g_ded = int(max(0, g_out - 500) // 500)
coupled = True   # A feather is swash-coupled, not individually motored [variant says so]
c5 = max(0, 10 - (4 if coupled else 0) - c5_ded - (1 if env_fail else 0) - g_ded)
P(f"C5 score {c5} (coupled A feather -4, torque deductions {c5_ded}, envelope fail {env_fail} (STS3032 needs 16.1 mm, seg 15.5), g steps {g_ded})")

# ------------------------------------------------------------------ C6 loads
P("\n== C6 LOADS")
Froot = max(rot["A"]["F_root"], rot["B"]["F_root"]); Ffe = max(rot["A"]["F_feather"], rot["B"]["F_feather"])
Fk1 = max(rot["A"]["F_k1"], rot["B"]["F_k1"])
P(f"root (hip pin) pull A {rot['A']['F_root']:.0f} N, B {rot['B']['F_root']:.0f} N; feather bearing A {rot['A']['F_feather']:.0f}, B {rot['B']['F_feather']:.0f} N "
  f"vs 51100 C0 14 kN -> SF {14000/Ffe:.1f} [calc; C0 repo v2 pitch_mech]; knee K1 pull {Fk1:.0f} N")
Y_DOWEL = 205.0     # MPa, 304 stainless dowel yield [guessed, as V2/V4]
lug_max = 0
for nm, F, d, tl in (("hip pin d5, lugs 2 x 12 mm", Froot, 5.0, 24.0), ("knee K1 pin d4, lugs 2 x 10 mm", Fk1, 4.0, 20.0)):
    tau = F / (2 * math.pi * d ** 2 / 4); sb = F / (d * tl); lug_max = max(lug_max, sb)
    P(f"  {nm}: double shear {tau:.0f} MPa vs 0.6 x {Y_DOWEL:.0f} = {0.6*Y_DOWEL:.0f}; lug bearing {sb:.1f} MPa vs 39 [calc]")
# ratchet + centrifugal pawl [repo v2 locks O8: r_p 50 mm, 36 teeth]; my pawl 12 mm wide on a 4 mm steel pin
r_p, w_p, d_p = 0.050, 12.0, 4.0
lock = {}
for case, Tq in (("walk", 8.3), ("landing", 49.8)):
    F = Tq / r_p; sb = F / (d_p * w_p); lock[case] = 39.0 / sb
    P(f"  ratchet pawl {case} {Tq} N m: F {F:.0f} N, pin/lug bearing {sb:.1f} MPa vs 39 -> SF {39/sb:.2f}; tooth flank 4 x 12 mm same [calc]")
P(f"  (locks_sweep O8 as swept, 4 x 8 mm pawl: landing 31.1 MPa -> SF {39/31.1:.2f}) [repo v2 locks]; no slip or fuse element in series")
P(f"  centrifugal release: spring 0.49 N at 60 rad/s = {60*60/2/math.pi:.0f} rpm [repo v2 locks O8]; hover A {rot['A']['om']:.0f} rad/s -> CF margin {(rot['A']['om']/60)**2:.1f} x")
P("knuckle landing path: K2-K4 into toggles / back stops (yes); knee via pushrod and hip pitch in the bent stance -> servo gears (hip has a parallel spring, still geared)")
P(f"rpm parts: no slip ring; pogo pins open in flight; ratchet pawl held out by CF; swash bearing ~{rot['A']['rpm']:.0f} rpm vs ~8000 rpm typical limiting speed [guessed]; "
  "ball links oscillate at 1P; feather bearings oscillate; RO80 no-load 5040 rpm [repo review] -> none over rating")
P(f"rotor pack g-level at r 40 mm: {max(rot['A']['om'],rot['B']['om'])**2*0.04/G:.0f} g [calc]")
c6_ded = (1 if Froot > 2000 else 0) + (2 if lug_max > 39 else 0) + (2 if lock["landing"] < 1.5 else 0) + 1
c6 = max(0, 10 - c6_ded)
P(f"C6 score {c6} (root > 2 kN: {Froot > 2000}, lug > 39: {lug_max > 39}, landing lock SF {lock['landing']:.2f}, knuckle landing to gears -1)")

# ------------------------------------------------------------------ C7, C8
P("\n== C7 SKETCH FIT: 10/10 (segments 45 long x 110 wide; root housing 50 x 110; 4 segments; hand3 knuckles; "
  "blades on spinning cap A and band B; body + eye still on the mast; same arms are legs; fold flush; pitch horn folds into the slot)")
P("\n== C8 BALL CLOSURE AND ROLLING")
stepA = SEG[0] * math.sin(math.radians(0.18)) * 1e3 + 0.3 + CH / 2 * math.sin(math.radians(0.19)) * 1e3
stepB = SEG[0] * math.sin(math.radians(0.18)) * 1e3 + 0.3 + CH / 2 * math.sin(math.radians(0.5)) * 1e3
step = max(stepA, stepB)
P(f"closure step A {stepA:.2f} mm (toggle 0.18 deg x 45 + 0.3 print + lock pin 0.05/15 mm = 0.19 deg x 55 half chord), "
  f"B {stepB:.2f} mm (3:1 gear backlash 0.5 deg at the blade x 55) [repo rev6 toggle play, guessed]; detents hold K1-K4; B feather needs a detent with servos off")
m_rot = 2 * (m_arm["A"] + m_arm["B"]) + 0.6        # arms + shells/rotor parts that turn [0.6 kg guessed]
m_body = M - m_rot
e_body = 0.010                                     # body CG offset from the axis the swash would trim [guessed design choice]
tau_free = m_body * G * e_body
slope_free = math.degrees(math.asin(tau_free / (M * G * RS))) - math.degrees(0.01)
P(f"rolling: stowed arms run from polar {POLAR['A']:.0f}/{POLAR['B']:.0f} to ~150, across band B and the fixed body, so the locked shells cannot turn against the body "
  f"-> shell-drive torque 0, slope 0 [calc]")
P(f"  if the shells were free: hanging body {m_body:.2f} kg x e {e_body*1e3:.0f} mm = {tau_free:.3f} N m -> slope {slope_free:.2f} deg; "
  "and on its side the 58 mm axial CG tips it back with 3.02 N m [repo v2 flight_control_rolling]")
slope = 0.0
c8 = (5 if step <= 1.0 else 2 if step <= 3 else 0) + 5 * min(1, max(0, slope / 5))
P(f"C8 {c8:.2f} (closure {step:.2f} mm with detents, slope {slope:.1f} deg)")

W8 = dict(C1=0.18, C2=0.18, C3=0.11, C4=0.15, C5=0.12, C6=0.12, C7=0.09, C8=0.05)
S = dict(C1=c1, C2=c2, C3=c3, C4=c4, C5=c5, C6=c6, C7=10, C8=c8)
wsum = sum(W8[k] * S[k] for k in W8)
P(f"\nweighted total {wsum:.2f} / 10: " + ", ".join(f"{k} {v:.2f}" for k, v in S.items()))

summary = dict(M=M, arm_g={g: m_arm[g] * 1e3 for g in m_arm}, hover_min=t_min, hover_ann=h["annulus"]["t"],
               hover_fm045=h0["full"]["t"], hover_fm045_ann=h0["annulus"]["t"], Pbus=h["full"]["Pb"], FM=fm, tc=tc,
               A_full=h["full"]["A"], A_ann=h["annulus"]["A"], Q=Q, QR=QR, Q_fm045=Q0, rpm={g: rot[g]["rpm"] for g in rot},
               R_tip={g: rot[g]["R"] for g in rot}, thrust_margin_pct=thrust_margin, hold_W=P_HOLD,
               rf=RF, margin_mm=margin * 1e3, fmax_N=crawl["fmax"] * W, joint=dict(hip=hipJ, knee=knee, yaw=lat),
               servo=servo, ratios=ratios, speed_mm_s=[v_seq * 1e3, v_ovl * 1e3], auth=auth, hold_deg=hold_deg,
               Mprop=Mp, F_link=F_link, T_swash=T_swash, T_Bfeather=T_Bfeather, bom=tot, act=act, n_parts=n_bought + n_print,
               g_out=g_out, root_pull=Froot, feather_F=Ffe, k1_pull=Fk1, lug_max=lug_max, lock_SF=lock, stow_margin=stow,
               step=step, slope=slope, scores=S, weighted=wsum)
with open(os.path.join(HERE, "rough.json"), "w") as f: json.dump(summary, f, indent=1, default=float)
with open(os.path.join(HERE, "rough_out.txt"), "w") as f: f.write("\n".join(OUT) + "\n")
