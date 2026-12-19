#!/usr/bin/env python3
"""Cephalo-0 lift study v2, sub-function WALKING LEGS WITH REAL CONTROL (motor at every joint).

Run: python3 -I legs_sweep.py   (numpy only).  Writes legs_sweep.json and prints legs_sweep_out.txt content.

Tags in comments: [repo] project files, [looked-up] page read or search summary (named in the report),
[guessed] no source, [calc] derived here.  Nothing is measured.
"""
import json, math, os
import numpy as np

G = 9.81
M0 = 5.30                       # kg starting mass [repo task frame]
W0 = M0 * G
R = 0.150                       # sphere radius [repo]
CG_ERR = 0.0015                 # m, CG must be within ~1.5 mm [repo rev6.1]
ARM_REV6 = (355.8 + 348.2) / 2 / 1000   # kg per rev6 arm incl. its 3 servos, cord, crank [repo rev6/parts_list.csv]
CORE = M0 - 4 * ARM_REV6        # kg, body without arms [calc]

# motors: mass kg, stall N m, continuous = stall/3 (repo convention), price USD
MOT = {
    "STS3215": dict(m=0.055, stall=2.94, usd=22.0),   # [looked-up search summary Seeed 108090003; repo actuators.json]
    "STS3250": dict(m=0.0745, stall=4.90, usd=99.0),  # [looked-up search summary openelab; repo actuators.json]
    "STS3032": dict(m=0.020, stall=0.441, usd=41.7),  # [repo v2 arm_form_sweep.py, search summary]
    "SCS0009": dict(m=0.0132, stall=0.2256, usd=9.0), # [repo v2 arm_form_sweep.py]
}
for v in MOT.values():
    v["cont"] = v["stall"] / 3.0

# segment structure masses (no motor) [calc: rev6 thin segment ~25 g at 31 mm pitch, 80 wide, repo parts_list; scaled]
SEG_THIN = 0.025 * 40 / 31          # 40 mm pitch, 15.5 mm thick
SEG_FAT = 0.025 * 55 / 31 * 1.5     # 55 mm pitch, 28 mm thick (x1.5 for depth) [guessed factor]
HW_KN = 0.004                       # pins, bushes, horn coupler per knuckle [guessed, same as v2 arm_form]
WIRE_SEG = 0.0015                   # bus wire + flex loop per segment [guessed]
TURRET_HW = 0.040                   # thin-section bearing + printed ring + lock pin [guessed]
YOKE_HW = 0.045                     # roll yoke: thrust bearing + radial bearing + housing [guessed]
GEAR_HW = 0.015                     # printed 2:1 spur pair + shaft + 2 bearings [guessed]
SPRING_HW = 0.012                   # torsion spring + cam engagement [guessed]
ROD_HW = 0.008                      # M3 pushrod + 2 rod ends + idler horn [guessed]
SHELL_INDEX = 0.075                 # STS3215 + pinion + ring gear segment per rotor [guessed]

# hips [repo legs_up: A exit hinge polar 54 deg, B body hinge polar 66 deg from the bottom pole]
def hip(polar_deg):
    p = math.radians(polar_deg)
    return R * math.sin(p), -R * math.cos(p)
HIPS = {"A": hip(54.0), "B": hip(66.0)}
CLEAR = 0.040                       # belly clearance target [guessed design choice; rev6 has 60 mm]
Z_FLOOR = -(R + CLEAR)
BARREL = 0.008                      # contact line 8 mm below the last pin (barrel radius) [repo joints doc]

def margin_poly(pts, c=(0.0, 0.0)):
    """signed min distance from c to edges of convex polygon pts (CCW sorted inside)."""
    pts = np.asarray(pts, float)
    if len(pts) < 3:
        return -1.0
    cen = pts.mean(axis=0)
    ang = np.arctan2(pts[:, 1] - cen[1], pts[:, 0] - cen[0])
    P = pts[np.argsort(ang)]
    m = 1e9
    for i in range(len(P)):
        a, b = P[i], P[(i + 1) % len(P)]
        e = b - a
        n = np.array([e[1], -e[0]]) / np.linalg.norm(e)   # outward for CCW
        d = -np.dot(np.asarray(c) - a, n)
        m = min(m, d)
    return m

def loads(pts, c, W):
    """vertical foot loads, rigid body, min-norm for >3 feet [calc]."""
    pts = np.asarray(pts, float)
    A = np.vstack([np.ones(len(pts)), pts[:, 0], pts[:, 1]])
    b = np.array([W, W * c[0], W * c[1]])
    f, *_ = np.linalg.lstsq(A, b, rcond=None)
    return f

def ik2(rho, dz, a, b):
    """planar 2-link, knee up.  rho horizontal (>0 outward), dz vertical (<0 down) hip->contact.
    returns q1 (femur elevation), knee bend (0 straight), knee rho."""
    d = math.hypot(rho, dz)
    if d > a + b - 1e-4 or d < abs(a - b) + 1e-4:
        return None
    phi = math.atan2(dz, rho)
    cos_al = (a * a + d * d - b * b) / (2 * a * d)
    q1 = phi + math.acos(max(-1, min(1, cos_al)))          # knee above the line
    kx, kz = a * math.cos(q1), a * math.sin(q1)
    q2 = math.atan2(dz - kz, rho - kx) - q1               # tibia relative to femur
    return q1, q2, kx

# ---------------------------------------------------------------- gait simulators
BETA = 0.85         # duty factor: > 0.75 so the CG can cross the diagonal while 4 feet are down [calc: at 0.75 the sim margin is 0 at every lift-off]

SWAY_MAX = 0.045    # body sway cap [guessed design choice; sets yaw range]

def crawl_quad(rf, S, beta=BETA, sway=True, sway_max=None):
    """continuous crawl, legs at 45/135/225/315 deg to the walking axis x, order LH LF RH RF [calc].
    returns min margin over 3-foot phases, peak foot load factor, and the stance samples per leg."""
    az = {"LF": 45, "LH": 135, "RH": 225, "RF": 315}
    off = {"LH": 0.25, "LF": 0.5, "RH": 0.75, "RF": 0.0}   # touchdown phase; lift order LH LF RH RF
    grp = {"LF": "A", "RH": "A", "LH": "B", "RF": "B"}
    nom = {k: np.array([rf * math.cos(math.radians(a)), rf * math.sin(math.radians(a))]) for k, a in az.items()}
    best = None
    sm = SWAY_MAX if sway_max is None else sway_max
    amps = np.linspace(0, sm, 10) if sway else [0.0]
    for A_s in amps:
        for psi in (np.linspace(0, 2 * math.pi, 24, endpoint=False) if sway else [0.0]):
            mins, fmax, samples = 1e9, 0, {k: [] for k in az}
            for t in np.linspace(0, 1, 200, endpoint=False):
                ycg = A_s * math.tanh(3 * math.sin(2 * math.pi * t + psi)) / math.tanh(3)   # rounded square sway [calc]
                feet, names = [], []
                for k in az:
                    ph = (t - off[k]) % 1.0
                    if ph < beta:
                        x = nom[k][0] + S / 2 - S * ph / beta
                        feet.append([x, nom[k][1]]); names.append(k)
                m = margin_poly(feet, (0.0, ycg))
                mins = min(mins, m)
                f = loads(feet, (0.0, ycg), 1.0)
                fmax = max(fmax, f.max())
                for k, p, fi in zip(names, feet, f):
                    samples[k].append((p[0], p[1] - ycg, fi))   # foot rel. to CG-centred body
            if best is None or mins > best[0]:
                best = (mins, fmax, A_s, psi, samples)
    return dict(margin=best[0], fmax=best[1], sway=best[2], samples=best[4], az=az, grp=grp)

def tripod_hex(rf, S, beta=0.5):
    az = {f"A{i}": 120 * i + 30 for i in range(3)}
    az.update({f"B{i}": 120 * i + 90 for i in range(3)})
    nom = {k: np.array([rf * math.cos(math.radians(a)), rf * math.sin(math.radians(a))]) for k, a in az.items()}
    mins, fmax = 1e9, 0
    samples = {k: [] for k in az}
    for t in np.linspace(0, 1, 200, endpoint=False):
        feet, names = [], []
        for k in az:
            ph = (t - (0.0 if k[0] == "A" else 0.5)) % 1.0
            if ph < beta:
                feet.append([nom[k][0] + S / 2 - S * ph / beta, nom[k][1]]); names.append(k)
        mins = min(mins, margin_poly(feet)); f = loads(feet, (0, 0), 1.0); fmax = max(fmax, f.max())
        for k, p, fi in zip(names, feet, f):
            samples[k].append((p[0], p[1], fi))
    return dict(margin=mins, fmax=fmax, samples=samples, az=az)

def wave(n, rf, S, beta):
    az = {i: 360.0 / n * i + 180.0 / n for i in range(n)}
    # wave gait: phase offsets back-to-front on each side
    order = sorted(az, key=lambda i: -math.cos(math.radians(az[i])))
    off = {}
    for j, i in enumerate(order):
        off[i] = (j / n) if math.sin(math.radians(az[i])) > 0 else ((j / n + 0.5) % 1)
    nom = {k: np.array([rf * math.cos(math.radians(a)), rf * math.sin(math.radians(a))]) for k, a in az.items()}
    mins, fmax = 1e9, 0
    samples = {k: [] for k in az}
    for t in np.linspace(0, 1, 400, endpoint=False):
        feet, names = [], []
        for k in az:
            ph = (t - off[k]) % 1.0
            if ph < beta:
                feet.append([nom[k][0] + S / 2 - S * ph / beta, nom[k][1]]); names.append(k)
        if len(feet) < 3:
            mins = -1; continue
        mins = min(mins, margin_poly(feet)); f = loads(feet, (0, 0), 1.0); fmax = max(fmax, f.max())
        for k, p, fi in zip(names, feet, f):
            samples[k].append((p[0], p[1], fi))
    return dict(margin=mins, fmax=fmax, samples=samples, az=az)

# ---------------------------------------------------------------- joint torques from stance samples
LAT_MU = 0.2     # design lateral foot force / vertical, for yaw and roll holding [guessed]

def leg_torques(kind, samples, az_deg, g, W, a, b, rf):
    """kind: 'yaw' (vertical turret axis), 'roll' (horizontal radial axis), 'radial' (no lateral DOF),
    'para' (yaw + parallelogram knee: hip carries femur moment only).  Returns dict of peak |torque| and ranges."""
    hr, hz = HIPS[g]
    u = np.array([math.cos(math.radians(az_deg)), math.sin(math.radians(az_deg))])
    v = np.array([-u[1], u[0]])
    out = dict(hip=0.0, knee=0.0, lat=0.0, yaw_rng=[0, 0], q1=[9, -9], q2=[9, -9], reach_ok=True)
    dz = Z_FLOOR + BARREL - hz        # hip -> contact line height (contact on the floor, pin BARREL above)
    dz_pin = dz                        # the last pin is BARREL above the floor; tibia b ends at the pin
    for (x, y, f) in samples:
        p = np.array([x, y]) - hr * u
        rad, tan = float(p @ u), float(p @ v)
        F = f * W
        if kind in ("yaw", "para"):
            rho = math.hypot(rad, tan); lat_ang = math.degrees(math.atan2(tan, rad)); dzz = dz_pin
        elif kind == "roll":
            rho = rad; lat_ang = math.degrees(math.atan2(tan, -dz_pin)); dzz = -math.hypot(tan, dz_pin)
        else:
            rho = rad; lat_ang = 0.0; dzz = dz_pin
        s = ik2(rho, dzz, a, b)
        if s is None:
            out["reach_ok"] = False; continue
        q1, q2, kx = s
        hip_t = F * (kx if kind == "para" else rho) * (math.cos(math.radians(lat_ang)) if kind == "roll" else 1)
        knee_t = F * (rho - kx)
        if kind == "yaw" or kind == "para":
            lat_t = LAT_MU * F * rho
        elif kind == "roll":
            lat_t = F * abs(tan) + LAT_MU * F * abs(dz_pin)
        else:
            lat_t = 0.0
        out["hip"] = max(out["hip"], abs(hip_t)); out["knee"] = max(out["knee"], abs(knee_t)); out["lat"] = max(out["lat"], lat_t)
        out["yaw_rng"] = [min(out["yaw_rng"][0], lat_ang), max(out["yaw_rng"][1], lat_ang)]
        out["q1"] = [min(out["q1"][0], math.degrees(q1)), max(out["q1"][1], math.degrees(q1))]
        out["q2"] = [min(out["q2"][0], math.degrees(q2)), max(out["q2"][1], math.degrees(q2))]
    return out

def foot_lift(g, rf_rho, a, b, lift=0.030):
    """can the foot rise by `lift` at the neutral radius?  returns hip and knee angle change (deg) [calc]."""
    hr, hz = HIPS[g]
    dz = Z_FLOOR + BARREL - hz
    s0 = ik2(rf_rho, dz, a, b); s1 = ik2(rf_rho, dz + lift, a, b)
    if s0 is None or s1 is None:
        return None
    return round(math.degrees(s1[0] - s0[0]), 1), round(math.degrees(s1[1] - s0[1]), 1)

# ---------------------------------------------------------------- options
def arm_mass(n_fat, n_thin, knuckle_mots, extra=0.0):
    m = n_fat * SEG_FAT + n_thin * SEG_THIN + (n_fat + n_thin) * WIRE_SEG
    m += sum(MOT[k]["m"] + HW_KN for k in knuckle_mots)
    return m + extra

def report():
    out = {}
    S = 0.060          # stride [guessed design choice]
    # ---- r_f sweep for the quad crawl with lateral DOF (sway on)
    sweep = []
    for rf in (0.160, 0.170, 0.185, 0.200, 0.220):
        c = crawl_quad(rf, S, sway=True); c0 = crawl_quad(rf, S, sway=False)
        hipA = max(f for (_, _, f) in c["samples"]["LF"]) * W0 * math.hypot(rf - HIPS["A"][0], S / 2)
        extra = {f"margin_sway{int(v*1e3)}_mm": round(crawl_quad(rf, S, sway=True, sway_max=v)["margin"] * 1e3, 1) for v in (0.030, 0.060, 0.090)}
        extra.update({f"margin_beta{b}_sway45_mm": round(crawl_quad(rf, S, beta=b, sway=True)["margin"] * 1e3, 1) for b in (0.80, 0.90)})
        sweep.append(dict(rf_mm=rf * 1e3, **extra, margin_sway_mm=round(c["margin"] * 1e3, 1), sway_mm=round(c["sway"] * 1e3),
                          margin_nosway_mm=round(c0["margin"] * 1e3, 1), fmax_xW=round(c["fmax"], 3),
                          hipA_rough_Nm=round(hipA, 2), static_incentre_mm=round(0.4142 * rf * 1e3, 1)))
    out["rf_sweep"] = sweep
    rf = 0.185
    crawl = crawl_quad(rf, S, sway=True)
    # leg build per group: femur a = 55 fat segment; tibia = thin segments to the contact pin
    a = 0.055
    bA, bB = 0.120, 0.120          # tibia = 3 thin segments on both groups (A at 2 segments fails reach with sway) [calc design]
    opts = {}

    def quad_option(name, kind, gear_hip, hip_mot, extra_shell, knee_mot, n_thin_A, extra_arm=0.0, spring=0.0,
                    extra_lat_mot="STS3215", knuckle_micro="STS3032", note=""):
        res = dict(name=name, kind=kind)
        legs = {}
        for leg, az in crawl["az"].items():
            g = crawl["grp"][leg]
            b = bA if g == "A" else bB
            legs[leg] = leg_torques(kind, crawl["samples"][leg], az, g, W0, a, b, rf)
        hip_pk = max(l["hip"] for l in legs.values()); knee_pk = max(l["knee"] for l in legs.values())
        lat_pk = max(l["lat"] for l in legs.values())
        hip_servo = max(hip_pk - spring, spring) / gear_hip
        res["hip_at_W3_neutral_Nm"] = {g: round(W0 / 3 * (rf - HIPS[g][0]), 2) for g in HIPS}
        res["reach_fail_legs"] = [k for k, l in legs.items() if not l["reach_ok"]]
        res.update(margin_mm=round(crawl["margin"] * 1e3, 1), sway_mm=round(crawl["sway"] * 1e3), fmax_N=round(crawl["fmax"] * W0, 1),
                   hip_joint_Nm=round(hip_pk, 2), hip_servo_Nm=round(hip_servo, 2), hip_mot=hip_mot, gear_hip=gear_hip,
                   hip_x_cont=round(hip_servo / MOT[hip_mot]["cont"], 2),
                   knee_Nm=round(knee_pk, 2), knee_mot=knee_mot, knee_x_cont=round(knee_pk / MOT[knee_mot]["cont"], 2),
                   lat_Nm=round(lat_pk, 2), lat_x_cont=round(lat_pk / MOT[extra_lat_mot]["cont"], 2) if extra_lat_mot else None,
                   reach_ok=all(l["reach_ok"] for l in legs.values()),
                   ranges={k: dict(lat=[round(x) for x in l["yaw_rng"]], q1=[round(x) for x in l["q1"]], q2=[round(x) for x in l["q2"]]) for k, l in legs.items()},
                   lift_A=foot_lift("A", rf - HIPS["A"][0], a, bA), lift_B=foot_lift("B", rf - HIPS["B"][0], a, bB))
        # motors per arm: shell: hip (+lateral); arm: knee + micro knuckles (tibia joint, contact joint, toe joint)
        shell_mots = [hip_mot] + ([extra_lat_mot] if extra_lat_mot else [])
        arm_mots = ([knee_mot] if kind != "para" else []) + [knuckle_micro] * (n_thin_A + 1)   # tibia knuckles + contact + toe
        if kind == "para":
            shell_mots.append(knee_mot)
        n_thin = n_thin_A + 2      # tibia + toe segments (toe: 2 thin segments, the last one has no motor)
        mA = arm_mass(0 if kind == "para" else 1, n_thin + (1 if kind == "para" else 0), arm_mots, extra_arm)
        m_shell = sum(MOT[k]["m"] for k in shell_mots) + extra_shell
        per_leg = mA + m_shell
        M = CORE + 4 * per_leg
        res.update(motors_per_leg=len(shell_mots) + len(arm_mots), motors_total=4 * (len(shell_mots) + len(arm_mots)),
                   arm_g=round(mA * 1e3), shell_side_g=round(m_shell * 1e3), M_kg=round(M, 3),
                   usd_motors=round(4 * sum(MOT[k]["usd"] for k in shell_mots + arm_mots)), note=note)
        # re-scale torques for mass change
        k = M / M0
        for key in ("hip_joint_Nm", "hip_servo_Nm", "knee_Nm", "lat_Nm"):
            res[key] = round(res[key] * k, 2)
        res["hip_x_cont"] = round(res["hip_servo_Nm"] / MOT[hip_mot]["cont"], 2)
        res["knee_x_cont"] = round(res["knee_Nm"] / MOT[knee_mot]["cont"], 2)
        if extra_lat_mot:
            res["lat_x_cont"] = round(res["lat_Nm"] / MOT[extra_lat_mot]["cont"], 2)
        return res

    opts["O1 turret 3-DOF"] = quad_option("O1", "yaw", 2.0, "STS3215", TURRET_HW + GEAR_HW, "STS3215", 3,
                                          note="hip pitch STS3215 via printed 2:1 spur")
    opts["O2 roll-yoke 3-DOF"] = quad_option("O2", "roll", 2.0, "STS3215", YOKE_HW + 2 * GEAR_HW, "STS3215", 3, note="roll also via printed 2:1 (lat_x_cont shown direct; halve it)")
    o1 = opts["O1 turret 3-DOF"]
    opts["O4 turret + spring hip"] = quad_option("O4", "yaw", 1.0, "STS3215", TURRET_HW + SPRING_HW, "STS3215", 3,
                                                 spring=o1["hip_joint_Nm"] / 2,
                                                 note="torsion spring = half the peak hip moment, engaged only in leg range")
    opts["O5 turret + parallelogram knee"] = quad_option("O5", "para", 2.0, "STS3215", TURRET_HW + GEAR_HW + ROD_HW, "STS3215", 3)
    # O6: all-active chain: tibia knuckles also STS3215 (fat segments)
    r6 = quad_option("O6", "yaw", 2.0, "STS3215", TURRET_HW + GEAR_HW, "STS3215", 3, knuckle_micro="STS3215")
    extra_fat = 3 * (SEG_FAT - SEG_THIN)
    r6["arm_g"] = round(r6["arm_g"] + extra_fat * 1e3); r6["M_kg"] = round(r6["M_kg"] + 4 * extra_fat, 3)
    opts["O6 all-knuckles-active"] = r6

    # ---- O3: shell-yaw pairs, radial legs, pair shuffle on two collinear line feet
    pad_w = 0.080
    s3 = 0.060
    e = CG_ERR + 0.005             # CG error + line-contact edge compliance [guessed 5 mm]
    o3 = dict(name="O3")
    o3["margin_mm"] = round((pad_w / 2 - e) * 1e3, 1)
    fmax = W0 * (rf + s3 / 2) / (2 * rf)
    o3["fmax_N"] = round(fmax, 1)
    t = {}
    for g, b in (("A", bA), ("B", bB)):
        hr, hz = HIPS[g]
        pk_h = pk_k = 0
        rng = []
        for rad in np.linspace(rf - hr - s3 / 2, rf - hr + s3 / 2, 21):
            sol = ik2(rad, Z_FLOOR + BARREL - hz, a, b)
            if sol is None:
                continue
            q1, q2, kx = sol
            pk_h = max(pk_h, fmax * rad); pk_k = max(pk_k, abs(fmax * (rad - kx))); rng.append((math.degrees(q1), math.degrees(q2)))
        t[g] = dict(hip=round(pk_h, 2), knee=round(pk_k, 2),
                    q1=[round(min(r[0] for r in rng)), round(max(r[0] for r in rng))],
                    q2=[round(min(r[1] for r in rng)), round(max(r[1] for r in rng))])
    o3["legs"] = t
    hip3 = max(v["hip"] for v in t.values()); knee3 = max(v["knee"] for v in t.values())
    arm_mots = ["STS3250"] + ["STS3032"] * 4
    mA = arm_mass(1, 5, arm_mots)
    m_shell = MOT["STS3250"]["m"] + GEAR_HW
    M3 = CORE + 4 * (mA + m_shell) + 2 * SHELL_INDEX
    k = M3 / M0
    o3.update(hip_joint_Nm=round(hip3 * k, 2), hip_servo_Nm=round(hip3 * k / 2, 2), hip_x_cont_STS3250=round(hip3 * k / 2 / MOT["STS3250"]["cont"], 2),
              knee_Nm=round(knee3 * k, 2), knee_x_cont_STS3250=round(knee3 * k / MOT["STS3250"]["cont"], 2),
              tip_angle_deg=round(math.degrees(math.atan2(pad_w / 2 - e, R + CLEAR)), 1),
              motors_total=4 * 6 + 2, M_kg=round(M3, 3), arm_g=round(mA * 1e3),
              usd_motors=round(4 * (99 + 99 + 4 * 41.7) + 2 * 22))
    # shell-yaw torque to turn with one pair lifted: bearing friction + leg inertia [guessed small]; holding in flight not needed
    opts["O3 shell-yaw pair shuffle"] = o3

    # ---- O7 hexapod tripod, O8 octopod wave: 2-DOF in gait (yaw + pitch), knee held near-constant
    def multi(name, sim, n, a_, b_, hip_polar):
        hr, hz = hip(hip_polar)
        M = None
        pk_h = pk_y = pk_k = 0
        for leg, az in sim["az"].items():
            u = np.array([math.cos(math.radians(az)), math.sin(math.radians(az))]); v = np.array([-u[1], u[0]])
            for (x, y, f) in sim["samples"][leg]:
                p = np.array([x, y]) - hr * u
                rho = float(np.hypot(p @ u, p @ v))
                F = f * W0
                pk_h = max(pk_h, F * rho); pk_y = max(pk_y, LAT_MU * F * rho)
        return pk_h, pk_y
    rf6 = 0.200
    hexs = tripod_hex(rf6, S)
    h6, y6 = multi("O7", hexs, 6, 0.045, 0.090, 60.0)
    arm6 = arm_mass(1, 3, ["STS3215", "STS3032", "STS3032", "SCS0009"]) * 0.80   # narrower 60 mm arms [guessed scale]
    shell6 = 2 * MOT["STS3215"]["m"] + TURRET_HW
    M6 = CORE + 6 * (arm6 + shell6) - 0.0
    opts["O7 hexapod tripod"] = dict(name="O7", margin_mm=round(hexs["margin"] * 1e3, 1), fmax_N=round(hexs["fmax"] * W0 * M6 / M0, 1),
                                     hip_joint_Nm=round(h6 * M6 / M0, 2), hip_x_cont=round(h6 * M6 / M0 / MOT["STS3215"]["cont"], 2),
                                     lat_Nm=round(y6 * M6 / M0, 2), motors_total=6 * 6, M_kg=round(M6, 3), arm_g=round(arm6 * 1e3),
                                     usd_motors=round(6 * (2 * 22 + 22 + 2 * 41.7 + 9)), rf_mm=rf6 * 1e3)
    hexw = wave(6, rf6, S, 5 / 6)
    opts["O7 hexapod tripod"]["wave_margin_mm"] = round(hexw["margin"] * 1e3, 1)
    opts["O7 hexapod tripod"]["wave_fmax_N"] = round(hexw["fmax"] * W0 * M6 / M0, 1)
    rf8 = 0.200
    octw = wave(8, rf8, S, 0.75)
    h8, y8 = multi("O8", octw, 8, 0.040, 0.090, 60.0)
    arm8 = arm_mass(0, 4, ["STS3032", "STS3032", "SCS0009"]) * 0.62     # 48 mm wide arms [guessed scale]
    shell8 = 2 * MOT["STS3215"]["m"] + TURRET_HW
    M8 = CORE + 8 * (arm8 + shell8)
    opts["O8 octopod wave"] = dict(name="O8", margin_mm=round(octw["margin"] * 1e3, 1), fmax_N=round(octw["fmax"] * W0 * M8 / M0, 1),
                                   hip_joint_Nm=round(h8 * M8 / M0, 2), hip_x_cont=round(h8 * M8 / M0 / MOT["STS3215"]["cont"], 2),
                                   lat_Nm=round(y8 * M8 / M0, 2), motors_total=8 * 5, M_kg=round(M8, 3), arm_g=round(arm8 * 1e3),
                                   usd_motors=round(8 * (2 * 22 + 2 * 41.7 + 9)), rf_mm=rf8 * 1e3)
    out["options"] = opts

    # ---- shared figures
    sh = {}
    sh["W0_N"] = round(W0, 2); sh["F_W3_N"] = round(W0 / 3, 2); sh["F_W4_N"] = round(W0 / 4, 2)
    sh["core_kg"] = round(CORE, 3)
    sh["hips_mm"] = {g: [round(v * 1e3, 1) for v in HIPS[g]] for g in HIPS}
    sh["hip_height_above_floor_mm"] = {g: round((HIPS[g][1] - Z_FLOOR) * 1e3, 1) for g in HIPS}
    sh["quad_90deg_one_leg_lift_margin_mm_no_shift"] = round(margin_poly([[rf, 0], [0, rf], [-rf, 0]]) * 1e3, 2)
    sh["quad_incentre_margin_mm_rf185"] = round(margin_poly([[rf, 0], [0, rf], [-rf, 0]], (0, rf * (math.sqrt(2) - 1))) * 1e3, 1)
    sh["cg_shift_needed_mm_rf185"] = round(rf * (math.sqrt(2) - 1) * 1e3, 1)
    sh["battery_shift_cg_mm"] = round(0.44 * 0.030 / M0 * 1e3, 2)   # 0.44 kg +-30 mm [repo rev6.1]
    sh["stow_curl_deg"] = dict(thin40=round(math.degrees(0.040 / R), 1), fat55=round(math.degrees(0.055 / R), 1))
    sh["slot_arc_deg"] = dict(A=round(math.degrees((0.055 + 4 * 0.040) / R), 1), B=round(math.degrees((0.055 + 5 * 0.040) / R), 1))
    sh["band_arc_mm_repo_seams"] = round(R * math.radians(86.6 - 63.8) * 1e3, 1)
    # bus timing: sync write 1 packet + one read per servo (8 B request + 15 B reply, 10 bit/byte, 1 Mbps, 0.1 ms turnaround) [guessed bytes]
    for n in (16, 20, 24, 36, 40):
        sh[f"bus_loop_ms_{n}_servos_1bus"] = round((4 + n * 3) * 10 / 1e6 * 1e3 + n * ((8 + 15) * 10 / 1e6 + 1e-4) * 1e3, 1)
    # speed
    sh["sts3215_s_per_60deg"] = 0.222   # [looked-up search summary Waveshare/DFRobot]
    sw = 0.222 * 2 * (60 / 60) + 0.3    # 2:1 hip: lift+lower 2 x 30 deg at half speed, plus yaw 0.3 s [guessed]
    T = sw / (1 - BETA)
    sh["crawl_cycle_s"] = round(T, 2); sh["crawl_speed_mm_s"] = round(S * 1e3 / T, 1)
    # flight-side loads on new joints
    om = 2045 * 2 * math.pi / 60
    sh["pushrod_cf_N"] = round(0.005 * 0.16 * om ** 2, 1)
    sh["pushrod_horn_Nm_12mm"] = round(0.005 * 0.16 * om ** 2 * 0.012, 2)
    sh["yaw_hold_in_flight_Nm"] = round(2.74 / 2, 2)    # rotor torque per blade [repo rev6.1 2.74 N m per rotor]
    # extra hand numbers [calc]
    for name, Mk in (("O1", 6.119), ("O3", 6.045), ("O5", 5.998), ("O6", 7.09), ("O7", 6.201), ("O8", 6.085)):
        sh[f"hover_power_factor_{name}"] = round((Mk / M0) ** 1.5, 3)          # induced power ~ T^1.5 at fixed disk
    sh["spring_rate_O4_Nm_per_rad_90deg_preload"] = round(0.95 / math.radians(90), 3)
    E, d, L = 200e9, 2.5e-3, 0.055                                            # M3 steel rod root dia, 55 mm [guessed]
    sh["pushrod_force_N_knee0p81"] = round(0.81 / 0.012, 1)
    sh["pushrod_euler_N"] = round(math.pi ** 2 * E * (math.pi * d ** 4 / 64) / L ** 2)
    sh["stand_4feet_margin_mm_rf185"] = round(0.185 / math.sqrt(2) * 1e3, 1)
    sh["tip_angle_deg_O1"] = round(math.degrees(math.atan2(0.0244, R + CLEAR)), 1)
    sw_t = 0.222 * 2 + 0.3
    sh["tripod_cycle_s"] = round(sw_t / 0.5, 2); sh["tripod_speed_mm_s"] = round(60 / (sw_t / 0.5), 1)
    sh["shuffle_cycle_s"] = round(4 * 0.6, 1); sh["shuffle_speed_mm_s"] = round(60 / 2.4, 1)     # 4 phases x 0.6 s [guessed]
    sh["wave8_cycle_s"] = round(sw_t / 0.25, 2); sh["wave8_speed_mm_s"] = round(60 / (sw_t / 0.25), 1)
    sh["cf_root_N_note"] = "1967-2404 N at the arm root [repo v2 arm_form_sweep_out.txt]"
    out["shared"] = sh
    return out

if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    r = report()
    with open(os.path.join(here, "legs_sweep.json"), "w") as f:
        json.dump(r, f, indent=1, default=float)
    print("shared:", json.dumps(r["shared"], indent=1))
    print("rf sweep:")
    for s in r["rf_sweep"]:
        print("  ", s)
    for k, v in r["options"].items():
        print("==", k)
        for kk, vv in v.items():
            print("  ", kk, ":", vv)
