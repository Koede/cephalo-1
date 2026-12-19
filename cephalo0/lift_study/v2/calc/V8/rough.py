#!/usr/bin/env python3
"""Cephalo-0 lift study v2, ROUGH ESTIMATE of variant V8:
Flight-first thin quad with a 2-axis knee knuckle. 4 arms x 5 segments. Seg 1 58 x 78 x 28 mm with an
STS3215 knee pitch; knuckle 1 also has a yaw STS3032 whose axis is normal to the segment face.
Segs 2-5 40 x 65 x 15.5 mm, STS3032 in knuckles 2-4. Root: hip pitch STS3215 via 2:1 in the shell.
Cap A and band B coax on RO80 hubs with moteus-class FOC drivers. Pogo power at park + rotor packs.
Canted exit hinge 16 deg, bushed, boss stop (O1b). Tapered servo park pins + shear fuse.
Battery 2-axis slide +-60 mm. Rolling on its side with the shells driven against the body.

Run: python3 rough.py   (numpy; imports ../legs/legs_sweep.py read-only for crawl_quad, ik2, margin_poly)
Writes rough_out.txt and rough_out.json next to this file.

Tags: [repo] repo or project file; [repo-web] a price or spec that a repo/project file quotes from a vendor
page or search summary (URL as that file gives it); [calc] computed here; [guessed] no source.
Nothing is [looked-up] by this agent: mjbots.com did not resolve from this session (2026-12-17), and
V6 reports openelab / seeedstudio / cubemars refused. Nothing is measured.
Method copied from ../V6/rough.py (same rules) so the variants score alike. The 3-DOF leg (hip pitch,
knee pitch, knee yaw) is new here: a 3D IK and joint torques tau = axis . (r x f) on the legs_sweep
crawl samples.
"""
import importlib.util, json, math, os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = []
def P(*a):
    s = " ".join(str(x) for x in a); OUT.append(s); print(s)
def clamp(x, a=0.0, b=1.0):
    return max(a, min(b, x))

# ------------------------------------------------------------------ constants [criteria]
G, RHO, RS = 9.81, 1.2, 0.150
ETA, P_FIX, E_WH = 0.83, 30.0, 60.0
Q_LIM = 3.6                 # N m per rotor, RO80 + drive limit [repo rev6]; RO80 rated 1.3 N m, peak 4 N m [repo review F03 web]
CL = 0.538                  # [repo v2 arm_form_sweep, calibrated on rev6 rotor A]
CORE = 3.50 * 1.05          # kg [repo, criteria C1 rule]
PETG = 1.27e3               # kg/m3 [repo rev6]
SKIN, RIB = 1.2e-3, 1.45    # [criteria rule]
HW_KN, WIRE = 4.0e-3, 1.5e-3   # kg per segment [criteria rule, guessed]
DETENT = 2.0e-3             # kg ball-plunger detent per knuckle [guessed, v2 locks O6 "2-4 g"]
YOKE = 10.0e-3              # kg 2-axis knuckle-1 yoke: printed cross piece + 2 flanged bushes + d5 pivot pin [guessed]
L0 = 0.015                  # m root hinge to first segment [repo v2 arm_form, guessed]
NB = 2                      # arms per rotor [variant]

CAT = "[repo joint-study/catalog/servo_and_tip_sources.json]"
MOT = {
 "STS3215": dict(m=0.055, stall=2.942, thick=24.7, length=45.2, shaft=35.0, usd=22.0,
     src="[repo-web v2 V2/V4/V6: Seeed USD 22.00 https://www.seeedstudio.com/STS3215-30KG-Serial-Servo-p-6340.html ; 55 g, 45.2x24.7x35 mm, 0.222 s/60 deg " + CAT + "]"),
 "STS3032": dict(m=0.020, stall=0.441, thick=12.1, length=23.2, shaft=28.5, usd=41.66,
     src="[repo-web v2 arm_form_sweep: RobotShop USD 41.66; 20 g, 23.2x12.1x28.5 mm, 6 V, 0.09 s/60 deg " + CAT + "]"),
 "SCS0009": dict(m=0.0132, stall=0.2256, usd=16.0, src="[repo catalog: EUR 14.65 openelab https://openelab.io/products/feetech-scs0009-ultra-compact-servo]"),
}
for v in MOT.values():
    v["cont"] = v["stall"] / 3.0      # continuous = stall/3 [criteria]

# ------------------------------------------------------------------ geometry [variant / repo]
POLAR = {"A": 54.0, "B": 66.0}   # hinge polar from the bottom pole, rev6.1 [repo legs_up via v2 legs_sweep]
MAST_KEEP = 25.0                 # deg from the top pole [repo v2 arm_form, guessed]
CLEAR = 0.040                    # belly clearance standing [repo v2 legs_sweep, guessed]
# (length s, width c, thickness t, motors in this segment)
SEG1 = (0.058, 0.078, 0.028, ["STS3215", "STS3032"])   # knee pitch + knee yaw (knuckle 1) [variant]
SEGT = (0.040, 0.065, 0.0155, ["STS3032"])             # knuckles 2-4 [variant]
SEG5 = (0.040, 0.065, 0.0155, [])                      # tip, no motor [variant]
ARM = [SEG1, SEGT, SEGT, SEGT, SEG5]
L_ARM = sum(s[0] for s in ARM)                         # 0.218 m [calc]

def seg_mass(s, c, t, mots, knuckle_out, extra=0.0):
    area = 2 * c * s + 2 * s * t + c * t               # two plan faces, two side walls, one end wall [v2 rule]
    frame = area * SKIN * PETG * RIB
    return frame + HW_KN + WIRE + sum(MOT[m]["m"] for m in mots) + (DETENT if knuckle_out else 0.0) + extra

ROOT = {  # kg per arm at the hip, rides on the rotor at about r 0.09-0.12 m
 "hip pitch STS3215 (2:1) [repo catalog 55 g]": MOT["STS3215"]["m"],
 "printed 2:1 spur pair + shaft + 2 bearings [repo v2 legs_sweep GEAR_HW, guessed]": 0.015,
 "root fitting at the canted exit hinge [repo v2 arm_form ROOT_FIT, guessed]": 0.035,
 "2 flanged bronze bushes + boss stop (O1b) [guessed 2 g each + 4 g]": 0.008,
}
M_ROOT = sum(ROOT.values())

SHELL = {  # kg, shell-side or body additions beyond the core (core keeps rev6.1 park pins, ESCs, slip rings: conservative)
 "rotor packs 2 x 2S 300 mAh LiPo [guessed 20 g each, as V6]": 0.040,
 "rotor boards 2 x (ESP32 + bus adapter + 12 V boost / 6 V buck) [guessed 15 g each, as V6]": 0.030,
 "pogo blocks 2 rotors, pins on the body lifted by the park-pin servo, pads on the rotor [guessed 16 g each]": 0.032,
 "body 12 V 20 A buck feeding the pogo rail [guessed, as V6]": 0.020,
 "moteus-class FOC drivers, extra over the rev6.1 ESC boards (heat spreader, encoder wiring) [guessed 10 g each]": 0.020,
 "shear fuse in the park-pin bracket, 2 rotors [guessed 3 g each]": 0.006,
 "battery slide 2nd axis + longer travel: MGN7 rail, carriage, STS3215 [V3/V6 value 85 g, guessed]": 0.085,
}
M_SHELL = sum(SHELL.values())

m_segs = [seg_mass(s, c, t, mo, knuckle_out=(i < len(ARM) - 1), extra=(YOKE if i == 0 else 0.0))
          for i, (s, c, t, mo) in enumerate(ARM)]
m_arm_out = sum(m_segs)
m_arm = m_arm_out + M_ROOT
M = CORE + 4 * m_arm + M_SHELL
T = M * G
P("== MASS BUDGET (C1 step 1)")
P(f"core 3.50 x 1.05 = {CORE:.3f} kg [repo]")
P(f"segments {[round(x*1e3,1) for x in m_segs]} g (frame = area x 1.2 mm x 1270 x 1.45, +4 g hw +1.5 g wire +2 g detent, + motors; seg 1 + 10 g 2-axis yoke) [calc rule]")
P(f"arm outboard {m_arm_out*1e3:.0f} g + root group {M_ROOT*1e3:.0f} g = {m_arm*1e3:.0f} g per arm, x4 = {4*m_arm*1e3:.0f} g [calc]")
P("root group per arm (g):", {k: round(v * 1e3, 1) for k, v in ROOT.items()})
P("shell/body additions (g):", {k: round(v * 1e3, 1) for k, v in SHELL.items()}, f"sum {M_SHELL*1e3:.0f} g")
P(f"M = {M:.3f} kg, T = {T:.1f} N [calc]  (rev6.1 slip rings / ESC boards in the core NOT subtracted: conservative)")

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
    rmid_l = []
    for i, ((s, c, t, mot), m) in enumerate(zip(ARM, m_segs)):
        rmid = rc + s / 2; rmid_l.append(rmid)
        F += m * om ** 2 * rmid
        if i >= 1: Fk1 += m * om ** 2 * rmid
        if mot: g_out, r_out = om ** 2 * rmid / G, rmid
        rc += s
    # lift moment and natural coning at knuckles 1-4 if free [calc, v2 arm_form / V6 method]
    Tb = Tr / NB; kl = Tb / ((R ** 3 - r0 ** 3) / 3)
    kn = {}; rk = r0
    for j in range(4):
        rk += ARM[j][0]
        Ml = 0.0; n = 300; dr = (R - rk) / n
        for i in range(n):
            r = rk + (i + 0.5) * dr; Ml += kl * r ** 2 * (r - rk) * dr
        Mc = sum(m * om ** 2 * rm * (rm - rk) for m, rm in zip(m_segs, rmid_l) if rm > rk)
        kn[f"K{j+1}"] = dict(r=rk, M_lift=Ml, M_cf_per_rad=Mc, coning_deg=math.degrees(math.atan(Ml / Mc)))
    return dict(rr=rr, r0=r0, R=R, om=om, rpm=om * 60 / 2 / math.pi, F_root=F, F_k1=Fk1, g_out=g_out, r_out=r_out,
                tc=tc_weighted(r0), c=c_mean, kn=kn, rmid=rmid_l)

# rotor-side hold power in flight: idle bus servo 0.08 A x 12 V (STS3215) and 0.05 A x 6 V (STS3032) [guessed currents, V3/V4/V6];
# the knee-yaw STS3032 "held stiff" against lag transients: 0.5 W [guessed]
HOLD_ARM = 2 * 0.08 * 12 + 0.5 + 3 * 0.05 * 6
HOLD_ROTOR = NB * HOLD_ARM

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
P(f"thrust-weighted t/c A {rot['A']['tc']:.3f}, B {rot['B']['tc']:.3f}, mean {tc:.3f} -> FM {fm} (seg 1 t/c {28/78:.3f}, thin {15.5/65:.3f}) [calc + guessed rule]")
P(f"rotor-side hold power {HOLD_ROTOR:.2f} W per rotor = 2 arms x (2 STS3215 x 0.96 W + knee yaw 0.5 W + 3 STS3032 x 0.30 W) [calc, guessed idle currents]")
for lab in ("full", "annulus"):
    x = h[lab]; P(f"{lab}: P_ideal {x['Pi']:.0f} W, P_shaft {x['Ps']:.0f} W, bus {x['Pb']:.0f} W, hover {x['t']:.2f} min [calc]")
P(f"rpm A {rot['A']['rpm']:.0f}, B {rot['B']['rpm']:.0f}; tip speed A {rot['A']['om']*rot['A']['R']:.1f}, B {rot['B']['om']*rot['B']['R']:.1f} m/s [calc]")
QR = {g: Q[g] / Q_LIM for g in Q}
P(f"Q A {Q['A']:.2f} N m ({QR['A']:.3f} of 3.6), B {Q['B']:.2f} N m ({QR['B']:.3f}) [calc]")
t_min = h["full"]["t"]; worst_q = max(QR.values())
c1_raw = 10 * clamp((t_min - 1.5) / 2.0)
c1 = 0.0 if worst_q > 1.0 else (min(c1_raw, 3.0) if worst_q > 0.9 else c1_raw)
P(f"C1 score {c1:.2f} (raw {c1_raw:.2f}; worst torque ratio {worst_q:.3f}: 0 if > 1.00, cap 3 if > 0.90)")
P(f"  torque headroom: Q ~ M^1.5 at fixed geometry -> worst ratio 0.90 at M = {M*(0.90/worst_q)**(2/3):.2f} kg, 1.00 at {M*(1.0/worst_q)**(2/3):.2f} kg [calc]")
P(f"  RO80 rated 1.3 N m continuous, peak 4 N m [repo review F03, web]: hover Q is {max(Q.values())/1.3:.1f} x rated; the 3-min thermal case is the repo's open F03 item")
sens = {}
_, hs, _, _, Qs = hover(M, fm_force=0.45)
sens["if FM 0.45 (t/c <= 0.24: needs seg 1 thinner or shorter)"] = (round(hs["full"]["t"], 2), round(max(Qs.values()) / Q_LIM, 3))
_, hs, _, _, Qs = hover(M + 0.3)
sens["M +0.3 kg"] = (round(hs["full"]["t"], 2), round(max(Qs.values()) / Q_LIM, 3))
_, hs, _, _, Qs = hover(M, hold=0.0)
sens["no rotor hold power"] = round(hs["full"]["t"], 2)
P("  sensitivity (min, worst torque ratio):", sens)
P("  the variant's claim 'about 3.0 min at 65-70 % torque' is not reproduced by the common method [calc]")

# ------------------------------------------------------------------ stow arcs
P("\n== STOW ARCS (arms stow UP toward the mast; down to the bottom pole is too short)")
need = L_ARM + L0
stow = {}
for g in POLAR:
    up = RS * math.radians(180 - MAST_KEEP - POLAR[g])
    stow[g] = round((up - need) * 1e3, 1)
    P(f"{g}: up arc {up*1e3:.1f} mm vs need {need*1e3:.0f} -> margin {(up-need)*1e3:.1f} mm [calc]")
P(f"B has no margin: its tip reaches the 25 deg mast keep-out line [calc]. Fix: B hinge 2 deg lower or tip seg 5 at 35 mm (cost ~{5/218*100:.0f} % of B blade span)")
circ = 2 * math.pi * RS * math.sin(math.radians(MAST_KEEP))
P(f"slot convergence at the 25 deg keep-out: circumference {circ*1e3:.0f} mm vs 4 x 65 = 260 mm -> OK [calc]")

# ------------------------------------------------------------------ C2 walking: 3-DOF crawl, knee yaw for sway
spec = importlib.util.spec_from_file_location("legs_sweep", os.path.join(HERE, "..", "legs", "legs_sweep.py"))
LS = importlib.util.module_from_spec(spec); spec.loader.exec_module(LS)
W = T
HIPS = LS.HIPS                         # A (121.4, -88.2) mm, B (137.0, -61.0) mm [repo via legs_sweep]
Z_PIN = LS.Z_FLOOR + LS.BARREL         # contact pin height [repo legs_sweep]
RF, S = 0.185, 0.060                   # foot circle and stride [repo v2 legs_sweep design point]
A_FEM = L0 + SEG1[0]                   # hip pin -> knee pin 73 mm [calc]
LAT_MU = LS.LAT_MU                     # 0.2 lateral / vertical design foot force [repo legs_sweep, guessed]
Vv = np.array([0.0, 1.0, 0.0])

def rodrigues(x, k, th):
    k = k / np.linalg.norm(k)
    return x * math.cos(th) + np.cross(k, x) * math.sin(th) + k * (k @ x) * (1 - math.cos(th))

def fk(q, b, order):
    """leg frame (u radial, v tangential, z up), hip at origin. q = (q1 femur elevation, q2 knee bend, psi knee yaw).
    order 'PY': knee pitch then yaw about the tibia face normal; 'YP': yaw about the femur face normal, then pitch.
    returns foot, knee, and the 3 joint axes."""
    q1, q2, ps = q
    d1 = np.array([math.cos(q1), 0.0, math.sin(q1)]); n1 = np.array([-math.sin(q1), 0.0, math.cos(q1)])
    K = A_FEM * d1
    if order == "PY":
        t0 = np.array([math.cos(q1 + q2), 0.0, math.sin(q1 + q2)]); n2 = np.array([-math.sin(q1 + q2), 0.0, math.cos(q1 + q2)])
        t = t0 * math.cos(ps) + Vv * math.sin(ps)
        axes = (Vv, Vv, n2)
    else:
        d1p = rodrigues(d1, n1, ps); vp = rodrigues(Vv, n1, ps)
        t = rodrigues(d1p, vp, -q2)
        axes = (Vv, vp, n1)
    return K + b * t, K, axes

def ik3(target, b, order, q0):
    q = np.array(q0, float)
    for _ in range(60):
        f0 = fk(q, b, order)[0] - target
        if np.linalg.norm(f0) < 1e-6: break
        J = np.zeros((3, 3))
        for i in range(3):
            dq = np.zeros(3); dq[i] = 1e-6
            J[:, i] = (fk(q + dq, b, order)[0] - fk(q, b, order)[0]) / 1e-6
        try: q = q - np.linalg.solve(J, f0)
        except np.linalg.LinAlgError: return None
    if np.linalg.norm(fk(q, b, order)[0] - target) > 5e-4: return None
    return q

def leg_eval(crawl, b, order, Wt):
    pk = dict(hip=0.0, knee=0.0, yaw=0.0, yaw_vert=0.0); rng = dict(q1=[99, -99], q2=[99, -99], psi=[99, -99]); ok = True
    for leg, az in crawl["az"].items():
        g = crawl["grp"][leg]; hr, hz = HIPS[g]
        u = np.array([math.cos(math.radians(az)), math.sin(math.radians(az))]); v = np.array([-u[1], u[0]])
        q_prev = None
        for (x, y, f) in crawl["samples"][leg]:
            p = np.array([x, y]) - hr * u
            tgt = np.array([float(p @ u), float(p @ v), Z_PIN - hz])
            if q_prev is None:
                s = LS.ik2(math.hypot(tgt[0], tgt[1]), tgt[2], A_FEM, b)
                if s is None: ok = False; continue
                q_prev = [s[0], s[1], math.atan2(tgt[1], tgt[0])]
            q = ik3(tgt, b, order, q_prev)
            if q is None or abs(q[2]) > math.radians(70): ok = False; continue
            q_prev = q
            foot, K, (e_h, e_k, e_y) = fk(q, b, order)
            F = f * Wt
            for d in (0.0, LAT_MU, -LAT_MU):
                fv = np.array([0.0, d * F, F])
                th = abs(e_h @ np.cross(foot, fv)); tk = abs(e_k @ np.cross(foot - K, fv)); ty = abs(e_y @ np.cross(foot - K, fv))
                if d == 0.0:
                    pk["hip"] = max(pk["hip"], th); pk["knee"] = max(pk["knee"], tk); pk["yaw_vert"] = max(pk["yaw_vert"], ty)
                pk["yaw"] = max(pk["yaw"], ty)
            for k_, val in (("q1", q[0]), ("q2", q[1]), ("psi", q[2])):
                rng[k_] = [min(rng[k_][0], math.degrees(val)), max(rng[k_][1], math.degrees(val))]
    return pk, rng, ok

P("\n== C2 WALKING (legs_sweep crawl_quad, duty 0.85, rf 185, stride 60; 3D IK of the 3-DOF leg)")
P(f"femur a = {A_FEM*1e3:.0f} mm (hip pin -> knee pin); hips A r {HIPS['A'][0]*1e3:.1f} z {HIPS['A'][1]*1e3:.1f}, B r {HIPS['B'][0]*1e3:.1f} z {HIPS['B'][1]*1e3:.1f} mm [repo]")
P("knee yaw orders: PY = pitch then yaw about the tibia face normal (tibia swings in its own plane, full lateral reach);"
  " YP = yaw about the femur face normal, then pitch")
SWAYS = (0.0, 0.010, 0.020, 0.030, 0.045)
crawls = {sw: LS.crawl_quad(RF, S, sway=(sw > 0), sway_max=sw if sw > 0 else None) for sw in SWAYS}
table = []
for sw in SWAYS:
    cr = crawls[sw]
    for order in ("PY", "YP"):
        for b in (0.120, 0.160):
            pk, rng, ok = leg_eval(cr, b, order, W)
            hip_s = pk["hip"] / 2.0
            rr = dict(hip=hip_s / MOT["STS3215"]["cont"], knee=pk["knee"] / MOT["STS3215"]["cont"], yaw=pk["yaw"] / MOT["STS3032"]["cont"])
            worst = max(rr.values())
            margin = cr["margin"] - 0.0015
            mg = 4 * clamp(margin / 0.080); tq = 3.0 if worst <= 0.8 else 3.0 * clamp((1.5 - worst) / 0.7)
            dof = 3.0 if (ok and sw > 0) else 1.5
            sc = mg + tq + dof
            row = dict(sway_mm=sw * 1e3, order=order, b_mm=b * 1e3, reach_ok=ok, margin_mm=round(margin * 1e3, 1), fmax_xW=round(cr["fmax"], 3),
                       hip_joint=round(pk["hip"], 2), hip_servo=round(hip_s, 2), knee=round(pk["knee"], 2), yaw=round(pk["yaw"], 3),
                       yaw_vert_only=round(pk["yaw_vert"], 3), ratios={k: round(v, 2) for k, v in rr.items()},
                       ranges={k: [round(x) for x in v] for k, v in rng.items()}, score=round(sc, 2), pts=(round(mg, 2), round(tq, 2), dof))
            table.append(row)
            P(f"  sway {sw*1e3:4.0f} {order} b {b*1e3:.0f}: reach {ok}, margin {margin*1e3:5.1f} mm, hip servo {hip_s:.2f} ({rr['hip']:.2f} cont), "
              f"knee {pk['knee']:.2f} ({rr['knee']:.2f}), knee yaw {pk['yaw']:.3f} N m ({rr['yaw']:.1f} x STS3032 cont; vertical load alone {pk['yaw_vert']:.3f}), "
              f"psi {[round(x) for x in rng['psi']]} deg -> C2 {sc:.2f}")
best = max([r for r in table if r["reach_ok"]], key=lambda r: r["score"])
spec45 = [r for r in table if r["sway_mm"] == 45 and r["reach_ok"]]
best45 = min(spec45, key=lambda r: r["ratios"]["yaw"]) if spec45 else None
P(f"best C2 design point: sway {best['sway_mm']:.0f} mm, {best['order']}, b {best['b_mm']:.0f} -> C2 {best['score']:.2f} = margin {best['pts'][0]} + torque {best['pts'][1]} + DOF {best['pts'][2]}")
if best45:
    P(f"as the variant states it (sway 45 mm from the knee yaw), lightest yaw load: {best45['order']} b {best45['b_mm']:.0f}: yaw {best45['yaw']:.2f} N m = "
      f"{best45['ratios']['yaw']:.1f} x STS3032 cont = {best45['yaw']/MOT['STS3032']['stall']:.1f} x stall -> C2 {best45['score']:.2f}")
P("why: a vertical foot load F at lateral offset y from the knee-yaw axis gives F x y x sin(elevation of the lever) [calc];"
  " the tibia runs steeply down to the floor, so the lever is near vertical and the yaw axis sees close to F x y.")
P(f"  e.g. F = W/2 = {W/2:.1f} N, y = 20 mm: {W/2*0.020:.2f} N m against STS3032 cont {MOT['STS3032']['cont']:.3f} N m [calc]")
c2 = best["score"]; c2_row = best
# speed for the design point: swing = lift + carry + lower; hip at 2:1 doubles servo travel [criteria 0.222 s/60 deg]
fl = LS.foot_lift("A", RF - HIPS["A"][0], A_FEM, best["b_mm"] / 1e3)
dq1_l, dq2_l = (abs(fl[0]), abs(fl[1])) if fl else (15.0, 25.0)
r_ = best["ranges"]
t_lift = max(2 * dq1_l, dq2_l) / 60 * 0.222
t_carry = max(2 * (r_["q1"][1] - r_["q1"][0]), (r_["q2"][1] - r_["q2"][0])) / 60 * 0.222
t_swing = 2 * t_lift + t_carry
T_cyc = t_swing / (1 - LS.BETA)
speed = S / T_cyc
P(f"speed: lift {dq1_l:.1f}/{dq2_l:.1f} deg hip/knee, swing {t_swing:.2f} s -> cycle {T_cyc:.2f} s, {speed*1e3:.1f} mm/s [calc]")
P("turning: the crawl can place feet on a rotated pattern with the knee yaw; rotor yaw on FOC with pins out is a trim only (locks O5: SF 0.43 at walking slip) [repo v2 locks]")

# ------------------------------------------------------------------ C3 flight control
P("\n== C3 FLIGHT CONTROL")
m_b, e_b = 0.44, 0.060                        # battery 0.44 kg [repo rev6.1], +-60 mm [variant]
auth = m_b * G * e_b
hold_deg = math.degrees(auth / 4.2)
p1p = (0.27 * 0.14, 0.27 * 0.72)              # bushed bore 0.14-0.72 deg [v2 pitch sweep]
c3 = 5 * clamp(auth / 0.56) + 0 + (2 if p1p[1] < 0.5 * auth else 0) + (1 if hold_deg >= 5 else 0)
P(f"authority {auth:.3f} N m per axis (moving-mass corrected {auth*(1-m_b/M):.3f}); hold angle {hold_deg:.2f} deg (< 5: launch cup kept) [calc]")
P(f"1P moment {p1p[0]:.3f}-{p1p[1]:.3f} N m (bushed bore) vs 0.5 x authority {0.5*auth:.3f}: fails at the worst bore [calc]")
P("collective: no (fixed 16 deg); yaw: differential rpm 0.13 N m per 1 % [repo]; FOC gives a tighter rpm loop, not more authority")
# lead-lag at knee yaw in flight (axis normal to the blade face = lag hinge) [calc]
lag = {}
for g in ("A", "B"):
    rg = rot[g]; om = rg["om"]; rk = rg["kn"]["K1"]["r"]; r0, R = rg["r0"], rg["R"]
    Qb = Q[g] / NB
    I3 = (R ** 4 - r0 ** 4) / 4
    Md = Qb / I3 * ((R ** 4 - rk ** 4) / 4 - rk * (R ** 3 - rk ** 3) / 3)     # drag moment at K1, in-plane load ~ r^2 [calc]
    Sg = sum(m * (rm - rk) for m, rm in zip(m_segs[1:], rg["rmid"][1:])); Ig = sum(m * (rm - rk) ** 2 for m, rm in zip(m_segs[1:], rg["rmid"][1:]))
    nu = math.sqrt(rk * Sg / Ig)
    zeta = math.degrees(Md / (om ** 2 * rk * Sg))
    F_imb = om ** 2 * Sg * math.radians(0.5)
    lag[g] = dict(M_drag=Md, nu=nu, zeta_free_deg=zeta, F_1P_per_0p5deg=F_imb)
    P(f"  lag hinge {g}: drag moment at K1 {Md:.2f} N m = {Md/MOT['STS3032']['stall']:.1f} x STS3032 stall -> must sit on the printed lag stop; "
      f"free lag nu {nu:.2f}/rev, CF-balanced lag {zeta:.2f} deg; 0.5 deg blade-to-blade lag mismatch -> {F_imb:.0f} N rotating 1P force ({F_imb/T*100:.0f} % of W) [calc]")
P(f"C3 score {c3:.2f}")

# ------------------------------------------------------------------ C6 loads
P("\n== C6 LOADS")
Froot = max(rot["A"]["F_root"], rot["B"]["F_root"]); Fk1 = max(rot["A"]["F_k1"], rot["B"]["F_k1"])
Y_DOWEL = 600.0                               # MPa, shelf hardened dowel [guessed low, as V6]
pins = []
for nm, F, d, tl, bush_od in (("root pin d5, 2 lugs x 10 mm, flanged bushes OD 8", Froot, 5.0, 20.0, 8.0),
                              ("knee pitch pin d4, 2 lugs x 8 mm, bushes OD 6", Fk1, 4.0, 16.0, 6.0),
                              ("knee yaw pivot d5 normal to the face, 2 lugs x 5 mm in 15.5 mm seg 2 root, bushes OD 8", Fk1, 5.0, 10.0, 8.0)):
    tau = F / (2 * math.pi * d ** 2 / 4); sb_pin = F / (d * tl); sb_bush = F / (bush_od * tl)
    pins.append(dict(name=nm, F=F, tau=tau, sb_pin=sb_pin, sb_bush=sb_bush))
    P(f"  {nm}: F {F:.0f} N; double shear {tau:.0f} MPa vs 0.6 x {Y_DOWEL:.0f} = {0.6*Y_DOWEL:.0f}; lug bearing {sb_pin:.1f} MPa on the pin, {sb_bush:.1f} MPa on the bush OD, vs 39 [calc]")
lug_max = max(p["sb_bush"] for p in pins)
P(f"root pull A {rot['A']['F_root']:.0f} N, B {rot['B']['F_root']:.0f} N (> 2.0 kN: {Froot > 2000}) [calc]")
T_cap = 86.1                                  # tapered pin capacity [repo v2 locks_sweep O1, body3 pin r 33 mm, 2610 N]
P(f"rotor park lock: tapered pins (locks O1) capacity {T_cap} N m [repo v2]; SF walk {T_cap/8.3:.1f}, landing {T_cap/49.8:.2f}; shear fuse in series (yes) [variant]")
P("  FOC position hold alone: SF 0.43 at walking slip (locks O5) [repo v2]: index and trim only, pins carry the stance")
land_hip = 156 * (c2_row["hip_joint"] / (c2_row["fmax_xW"] * W)) / 2
land_knee = 156 * (c2_row["knee"] / (c2_row["fmax_xW"] * W))
P(f"knuckle landing path: K2-K4 on back stops / toggles (yes); hip (2:1) and knee pitch (direct) carry it into servo gears:"
  f" 0.3 m landing on 4 feet (156 N each [repo v2 locks]) -> hip servo {land_hip:.2f} N m = {land_hip/2.942:.2f} x stall, knee {land_knee:.2f} = {land_knee/2.942:.2f} x stall;"
  f" knee yaw sees the lateral landing load ({0.2*156*c2_row['b_mm']/1e3:.2f} N m at mu 0.2 = {0.2*156*c2_row['b_mm']/1e3/0.441:.0f} x stall) [calc]")
P("rpm parts across the rotor joint: RO80 bell ~2000 rpm vs no-load 5040 [repo review] OK; stator on the body, FOC wires do not cross; hub bearings far below rating [guessed] OK;"
  " no slip ring (pogo pins lifted by the park-pin servo in flight, rotor packs + ESP-NOW radio on the rotor) OK")
c6 = 10 - 0 - (2 if T_cap / 49.8 < 1.5 else 0) - (2 if lug_max > 39 else 0) - (1 if Froot > 2000 else 0) - 1
P(f"C6 score {c6} (rpm 0, lock SF {T_cap/49.8:.2f} with fuse, lug max {lug_max:.1f} MPa, root pull > 2 kN -1, landing into hip/knee gears -1)")

# ------------------------------------------------------------------ C5 per joint
P("\n== C5 MOTOR AT EVERY JOINT")
knA = rot["A"]["kn"]
r_ = c2_row["ratios"]
stow_k2 = (m_segs[2] * 0.06 + m_segs[3] * 0.10 + m_segs[4] * 0.14) * G     # lift segs 3-5 horizontal in the stow curl [calc rough]
stow_k3 = (m_segs[3] * 0.02 + m_segs[4] * 0.06) * G
stow_k4 = m_segs[4] * 0.02 * G
rows = [
 ("hip pitch (exit hinge)", "STS3215 via printed 2:1, in the shell", c2_row["hip_servo"] / 2.942, "flight: boss stop + CF, servo idle", None, None, None),
 ("knee pitch K1", "STS3215 1:1 in seg 1", c2_row["knee"] / 2.942,
  f"flight flap: free coning {knA['K1']['coning_deg']:.1f} deg, lift {knA['K1']['M_lift']:.2f} N m balanced by CF", "STS3215", 28.0, 58.0),
 ("knee yaw K1y", "STS3032, axis normal to the face", c2_row["yaw"] / 0.441,
  f"flight lag: drag {lag['A']['M_drag']:.2f} N m on a printed lag stop", "STS3032y", 28.0, 58.0),
 ("K2", "STS3032 in seg 2", stow_k2 / 0.441,
  f"stance on back stop 0; stow curl {stow_k2:.3f} N m; flight coning {knA['K2']['coning_deg']:.1f} deg, lift {knA['K2']['M_lift']:.2f} N m", "STS3032", 15.5, 40.0),
 ("K3", "STS3032 in seg 3", stow_k3 / 0.441, f"stance on back stop 0; flight lift {knA['K3']['M_lift']:.2f} N m", "STS3032", 15.5, 40.0),
 ("K4", "STS3032 in seg 4", stow_k4 / 0.441, "contact on the K4 barrel (b 120) or toe; toe curl small", "STS3032", 15.5, 40.0),
]
env_fail = []; c5_ded = 0; c5_rows = []
for j, mot, r_st, note, mname, seg_t, seg_l in rows:
    if mname is None:
        env = "in the shell, room OK [guessed]"
    elif mname == "STS3032y":
        mm = MOT["STS3032"]; ok_t = mm["shaft"] + 4 <= seg_t
        env = f"shaft normal to the face: height {mm['shaft']}+4 = {mm['shaft']+4:.1f} vs {seg_t*1:.1f} (seg 1) / 15.5 (seg 2) {'OK' if ok_t else 'FAIL'}"
        if not ok_t: env_fail.append(j)
    else:
        mm = MOT[mname]; ok_t = mm["thick"] + 4 <= seg_t; ok_l = mm["length"] <= seg_l
        env = f"thick {mm['thick']}+4 = {mm['thick']+4:.1f} vs {seg_t} {'OK' if ok_t else 'FAIL'}; length {mm['length']} vs {seg_l*1:.0f} {'OK' if ok_l else 'FAIL'}"
        if not (ok_t and ok_l): env_fail.append(j)
    if r_st > 1.0: c5_ded += 2
    elif r_st > 0.6: c5_ded += 1
    c5_rows.append(dict(joint=j, motor=mot, design_x_stall=round(r_st, 2), note=note, envelope=env))
    P(f"  {j}: {mot}; design torque {r_st:.2f} x stall; {note}; envelope {env}")
P(f"note: seg 1 holds STS3215 (45.2 long) + STS3032 yaw (23.2) = {45.2+23.2:.1f} mm in a 58 mm segment if in line: side by side across the 78 mm width instead [guessed layout]")
P(f"mass per joint incl. structure: {m_arm*1e3:.0f} g / 6 = {m_arm*1e3/6:.0f} g [calc]")
g_out = max(rot["A"]["g_out"], rot["B"]["g_out"])
P(f"outer rotor-borne motor (STS3032 K4 in seg 4): A {rot['A']['g_out']:.0f} g at r {rot['A']['r_out']*1e3:.0f} mm, B {rot['B']['g_out']:.0f} g at r {rot['B']['r_out']*1e3:.0f} mm [calc]")
g_ded = int(max(0, g_out - 500) // 500)
c5 = max(0, 10 - c5_ded - (1 if env_fail else 0) - g_ded)
P(f"C5 score {c5} (torque deductions {c5_ded}, envelope fails {env_fail}, g steps {g_ded})")

# ------------------------------------------------------------------ C4 BOM
P("\n== C4 BOM (bought)")
BOM = [
 ("CubeMars RO80 KV105 Hall (hub motor, cap A and band B)", 2, 137.99, "[repo-web V2/V4/V6: openelab https://openelab.io/a/s/products/cubemars-ro80-kv105-hall ; CubeMars USD 104.90 sold out]"),
 ("moteus-class FOC driver (r4.11 class, 8S input, Hall/encoder input)", 2, 120.0, "[guessed: mjbots.com did not resolve from this session]"),
 ("Feetech STS3215 12 V (hip + knee pitch x 4, 2 slide axes)", 10, MOT["STS3215"]["usd"], MOT["STS3215"]["src"]),
 ("Feetech STS3032 6 V (knee yaw + K2-K4 x 4)", 16, MOT["STS3032"]["usd"], MOT["STS3032"]["src"]),
 ("Feetech SCS0009 (tapered park pins, body3 design)", 3, MOT["SCS0009"]["usd"], MOT["SCS0009"]["src"]),
 ("Waveshare bus servo adapter", 3, 4.99, "[repo-web V4: https://waveshare.com/bus-servo-adapter-a.htm]"),
 ("ESP32 dev board (2 rotor + 1 body)", 3, 8.0, "[guessed]"),
 ("2S 300 mAh LiPo rotor pack (2 + 2 spare)", 4, 7.0, "[guessed]"),
 ("12 V boost + 6 V buck modules per rotor", 4, 6.0, "[guessed]"),
 ("12 V 20 A buck (body, pogo rail)", 1, 20.0, "[guessed]"),
 ("spring pogo-pin blocks (5-6 pin, 2 A per pin)", 4, 6.0, "[guessed]"),
 ("small PCB pad ring for the pogo pins (JLC-class order)", 1, 15.0, "[guessed]"),
 ("main pack 2 x 4S 2700 mAh in series (60 Wh class)", 2, 45.0, "[guessed]"),
 ("flight controller + IMU", 1, 40.0, "[guessed]"),
 ("rotor main thin-section bearings", 4, 12.0, "[guessed]"),
 ("hip 2:1 gear shaft bearings 6800ZZ class", 8, 1.5, "[guessed]"),
 ("flanged bronze bushes (exit hinge 2, K1 pitch 2, K1 yaw 2, K2-K4 6 per arm)", 48, 0.5, "[guessed]"),
 ("hardened dowel assortment 3-5 mm", 1, 15.0, "[guessed]"),
 ("brass shear-fuse pins (pack)", 1, 5.0, "[guessed]"),
 ("ball spring plungers (knuckle, yaw and root detents)", 24, 0.8, "[guessed]"),
 ("MGN7 rail + carriage (2-axis battery slide)", 2, 12.0, "[guessed]"),
 ("springs (pogo lift, pin return)", 1, 8.0, "[guessed]"),
 ("fasteners + heat-set inserts kit", 1, 30.0, "[guessed]"),
 ("wire, connectors", 1, 30.0, "[guessed]"),
 ("PETG + nylon filament", 2, 20.0, "[guessed]"),
]
bom = 0.0; n_bought = 0
for name, q, u, tag in BOM:
    bom += q * u; n_bought += q
    P(f"  {q:3d} x {name}: {u:.2f} -> {q*u:.2f} USD {tag}")
P(f"bought BOM {bom:.0f} USD [calc]; {n_bought} bought items")
printed = dict(shell_sections_split=6, mast_eye_body=4, segments=20, knee_yokes=4, lag_stops=4, root_fittings=4, hip_gears=8,
               pin_brackets=2, pogo_blocks=4, rotor_elec_trays=2, slide_parts=3, chassis_trays=2)
n_print = sum(printed.values())
act = 24 + 2 + 3 + 2
P(f"printed parts ~{n_print} {printed} [guessed count]; total parts ~{n_bought + n_print}")
P(f"actuators {act} = 24 joint (6 per arm) + 2 RO80 + 3 park-pin servos [repo body3] + 2 slide [calc]")
non_shelf = []   # moteus guessed at 120 USD (< 150); if it is > 150 it counts as 2 non-shelf items
tight = []; oversize = []
d_bom = max(0, int((bom - 1200) // 300))
c4 = max(0, 10 - 2 * len(non_shelf) - len(tight) - len(oversize) - d_bom - (1 if act > 30 else 0))
P(f"deductions: non-shelf 0 (moteus price guessed < 150 USD; -4 if it is not), tight-fit 0 (bushes at every pin), oversize 0 (shells split),"
  f" cost -{d_bom}, actuators > 30: {act > 30} (-1); C4 score {c4}")

# ------------------------------------------------------------------ C7, C8
C7 = {"1 segments wider than long (58 x 78, 40 x 65)": 1, "2 >= 3 segments (5)": 1,
      "3 hand3 knuckles K2-K4; K1 adds a yaw axis but keeps the pitch curl and back stop": 1, "4 no eighths / Z-fold / C3 chain": 1,
      "5 extended arms are the blades": 1, "6 blades on spinning cap A and band B": 1, "7 upper body + eye still on the mast": 1,
      "8 same arms are the legs": 1, "9 arms fold up and clasp: B stow margin ~0 mm (needs the small fix)": 1,
      "10 skin: no added holes; yaw servo bulge 4.5 mm placed inward": 1}
c7 = sum(C7.values())
P(f"\n== C7 SKETCH FIT {c7}/10 {list(C7.keys())}")
step_r = 0.040 * math.sin(math.radians(0.18)) * 1e3 + 0.3 + 0.1     # knuckle detent play + print + root [repo rev6 play, guessed, as V6]
step_y = 0.160 * math.sin(math.radians(0.2)) * 1e3                   # 0.2 deg knee-yaw detent play over the 160 mm tibia [guessed]
step = max(step_r, step_y)
tau = m_b * G * e_b
slope = math.degrees(math.asin(tau / (M * G * RS))) - math.degrees(0.01)
c8 = (5 if step <= 1.0 else 2 if step <= 3 else 0) + 5 * clamp(slope / 5)
P(f"== C8 closure step ~{step:.2f} mm (radial {step_r:.2f}, lateral from yaw play {step_y:.2f}), detents hold with servos off;"
  f" on-side rolling: shells on FOC against the body, torque limited by the body bob = battery slide {tau:.3f} N m -> slope {slope:.2f} deg net of Crr; C8 {c8:.2f}")
P("   condition: axial CG within 2.5 mm of the centre to stay on its side; the repo CG is 58 mm below the centre (tip-back 3.02 N m) [repo v2 flight_control_rolling]: as built it will not stay on its side")

W8 = dict(C1=0.18, C2=0.18, C3=0.11, C4=0.15, C5=0.12, C6=0.12, C7=0.09, C8=0.05)
Sc = dict(C1=c1, C2=c2, C3=c3, C4=c4, C5=c5, C6=c6, C7=c7, C8=c8)
wsum = sum(W8[k] * Sc[k] for k in W8)
P(f"\nweighted total {wsum:.2f} / 10: " + ", ".join(f"{k} {v:.2f}" for k, v in Sc.items()))

summary = dict(M=M, arm_g=m_arm * 1e3, seg_g=[x * 1e3 for x in m_segs], root_g=M_ROOT * 1e3, shell_g=M_SHELL * 1e3,
               hover_min=t_min, hover_ann=h["annulus"]["t"], Pbus=h["full"]["Pb"], Pbus_ann=h["annulus"]["Pb"], FM=fm, tc=tc,
               A_full=h["full"]["A"], A_ann=h["annulus"]["A"], Q=Q, QR=QR, rpm={g: rot[g]["rpm"] for g in rot},
               R_tip={g: rot[g]["R"] for g in rot}, sens=sens, stow_margin_mm=stow, c2_table=table, c2_best=best, c2_45=best45,
               speed_mm_s=speed * 1e3, auth=auth, hold_deg=hold_deg, lag=lag,
               bom=bom, act=act, n_parts=n_bought + n_print, g_out=g_out, root_pull=Froot, k1_pull=Fk1,
               pins=pins, lug_max=lug_max, lock_cap=T_cap, land=dict(hip=land_hip, knee=land_knee),
               c5_rows=c5_rows, coning={g: {k: v["coning_deg"] for k, v in rot[g]["kn"].items()} for g in rot},
               step=step, slope=slope, scores=Sc, weighted=wsum)
with open(os.path.join(HERE, "rough_out.json"), "w") as f: json.dump(summary, f, indent=1, default=float)
with open(os.path.join(HERE, "rough_out.txt"), "w") as f: f.write("\n".join(OUT) + "\n")
