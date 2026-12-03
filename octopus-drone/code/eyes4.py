"""Cephalo-1 eyestalks (proposed 2026-11-11): 4 crab/snail-style eyes, one per side, each on its own pan/tilt.

Single source of truth for the eyestalk geometry, parts, masses, limits and checks.
  python3 eyes4.py            -> report + eyes4.json (clearance envelope, loads, mass / thrust effect)

Layout (body frame, metres; body origin = centre of the plate underside, +z up):
  * stalk k sits at azimuth 90 k deg (front, left, back, right), midway between arms 2k-1 and 2k
  * eye socket = a notch in the dome: flat shelf at z = 112 mm, pan axis vertical at r = 80 mm
  * pan servo (Feetech STS3032) under the shelf, shaft up; its horn carries a printed yoke with the tilt servo
    (STS3032), tilt axis horizontal 16 mm above the shelf (z = 128 mm)
  * stalk = printed TPU 95A tube OD 14 / ID 9 (cable inside), 90 mm from the tilt axis to the eye centre
  * eye = printed PETG ball OD 36 holding a Seeed XIAO ESP32S3 Sense (21 x 17.8 mm, OV3660 camera), looking along the stalk
Angles: pan = rotation about body z from the stalk's own radial direction (+ = counter-clockwise seen from above);
elev = stalk elevation above the body's horizontal plane.  Tuck = stalk swung round and laid against the dome.
Masses marked (est.) are estimates.  Servo speed and TPU modulus are assumptions to be bench-checked.
"""
import json, sys
import numpy as np
import cephalo4 as C
from geom import frustum, sphere, torus, box

DEG = np.pi / 180
N_EYE = 4
AZ = np.radians([0.0, 90.0, 180.0, 270.0])
PIV_R, SHELF_Z, TILT_Z = 0.080, 0.112, 0.128
L_STALK = 0.090                  # tilt axis -> eye centre
L_FREE = 0.068                   # free TPU length (yoke clamp at 12 mm, eye collar from 80 mm)
R_STALK, R_EYE = 0.007, 0.018
TPU_OD, TPU_ID, TPU_E = 0.014, 0.009, 26e6      # E of TPU 95A: assumed 26 MPa (vendor range 26-50)
SERVO = "STS3032"                # same bus protocol as the rest of the robot, position feedback, 6-7.4 V rail
SV_SPEED = 300 * DEG             # assumed no-load slew used for motion planning (check the datasheet at 7.4 V)
EYE_RATE, EYE_ACC = 240 * DEG, 2400 * DEG       # planning limits (rad/s, rad/s^2)
FOV = 66 * DEG                   # stock lens diagonal field of view (est.; unverified for the OV3660 module)

# adopted limits (from the envelope below; elev limits are mechanical stops on the yoke)
PAN_LIM = np.radians([-135.0, 135.0])
ELEV_LIM = np.radians([-15.0, 95.0])           # mechanical stops on the yoke
REST = np.radians([0.0, 35.0])                 # "awake" default: out and 35 deg up
TUCK = np.radians([130.0, 42.0])               # pinwheel tuck: every stalk swings back the same way and lies along the
                                               # dome flank, the whole stalk inside the plate footprint


def elev_min(pan):
    """Lowest allowed elevation at a pan angle (firmware limit): the stalk must rise as it swings round the dome.
    Fitted to the envelope: clip(|pan| - 80 deg, -15, 40)."""
    return np.clip(np.abs(pan) - 80 * DEG, ELEV_LIM[0], 40 * DEG)


PAIR_SUM = 130 * DEG      # interlock: (stalk k swung +) + (stalk k+1 swung -) <= 130 deg, or they meet in their shared quadrant


def pair_clip(ang):
    """Apply the neighbour interlock to ang[4, 2] (pan, elev): both stalks give way in proportion."""
    ang = np.array(ang, float)
    for k in range(N_EYE):
        a, b = max(ang[k, 0], 0.0), max(-ang[(k + 1) % N_EYE, 0], 0.0)
        if a + b > PAIR_SUM:
            f = PAIR_SUM / (a + b)
            ang[k, 0] = a * f; ang[(k + 1) % N_EYE, 0] = -b * f
    for k in range(N_EYE):
        ang[k] = clip_angles(*ang[k])
    return ang


def clip_angles(pan, elev):
    pan = np.clip(pan, *PAN_LIM)
    return np.array([pan, np.clip(elev, elev_min(pan), ELEV_LIM[1])])

# ------------------------------------------------------------------ masses (kg, est.)
M_PARTS = [("2 x STS3032 (pan + tilt)", 2 * C.SV[SERVO][2]),
           ("yoke + horn bracket (PETG)", 0.007),
           ("socket insert: shelf + servo pocket (PETG, net of the dome cut-out)", 0.008),
           ("TPU stalk tube 78 mm", 0.0082),
           ("eye ball shell + collar (PETG)", 0.007),
           ("XIAO ESP32S3 Sense + camera + antenna", 0.009),
           ("4-wire cable + JST, M2 screws", 0.005),
           ("TPU brow guard", 0.005)]
M_STALK = sum(m for _, m in M_PARTS)
M_EYE_TIP = 0.007 + 0.009 + 0.002               # at the eye centre
M_TUBE = 0.0082 + 0.002                         # tube + cable, at mid-length


# ------------------------------------------------------------------ kinematics
def pivot(k):
    return np.array([PIV_R * np.cos(AZ[k]), PIV_R * np.sin(AZ[k]), TILT_Z])


def direction(k, pan, elev):
    h = AZ[k] + pan
    return np.array([np.cos(elev) * np.cos(h), np.cos(elev) * np.sin(h), np.sin(elev)])


def eye_fk(k, pan, elev, p=np.zeros(3), R=np.eye(3)):
    """World (pivot, unit stalk direction, eye centre)."""
    d = R @ direction(k, pan, elev)
    pv = p + R @ pivot(k)
    return pv, d, pv + d * L_STALK


def look_at(k, target_body):
    """Pan/elev that point the stalk (= camera axis) at a body-frame point, clipped to the limits.
    The eye sits L_STALK out along the gaze line, so pointing the stalk at the target points the camera at it."""
    v = np.asarray(target_body, float) - pivot(k)
    h = np.arctan2(v[1], v[0]) - AZ[k]
    h = (h + np.pi) % (2 * np.pi) - np.pi
    e = np.arctan2(v[2], np.hypot(v[0], v[1]))
    return clip_angles(h, e)


def stalk_points(k, pan, elev, n=6, s0=0.034):
    """Body-frame check spheres: stalk from s0 (beyond the socket/yoke) to the eye, then the eye ball."""
    d = direction(k, pan, elev); pv = pivot(k)
    ss = np.linspace(s0, L_STALK - R_EYE, n)
    P = pv[None] + d[None] * ss[:, None]
    return np.vstack([P, pv + d * L_STALK]), np.append(np.full(n, R_STALK), R_EYE)


# ------------------------------------------------------------------ what the stalks must clear
POSES = {"stand": [-11.7, 0, 39.2, 0, 64.0, 0, -1.5, 0], "flight (tulip)": [-6.9, 0, -25.8, 0, -57.0, 0, -0.3, 0],
         "quad candle": [5.6, 0, -63.4, 0, -45.1, 0, 12.9, 0], "spider (inverted walk)": [43, 0, -71, 0, -80, 0, 18, 0],
         "lying (arms flat)": [0, 0, 0, 0, 0, 0, 0, 0]}
FLYING = ("flight (tulip)", "quad candle")


def arm_cloud(q_deg, flying, arms=(6, 7, 0, 1)):
    """Body-frame spheres (points, radii) of the arms near stalk 0, incl. pods and (when flying) the prop discs."""
    Ps, rs = [], []
    for i in arms:
        P, r, (Rt, pt) = C.arm_capsules(i, np.radians(q_deg), np.zeros(3))
        u = Rt[:, 0]
        pod = pt + u * np.array([0.0, 0.015, 0.03])[:, None]
        Ps += [P, pod]; rs += [r, np.full(3, 0.016)]
        if flying:
            hub = pt + u * C.BLADE_OFF
            a = np.linspace(0, 2 * np.pi, 24, endpoint=False)
            for rad in (C.CLAW_R, C.CLAW_R * 0.6):
                Ps.append(hub + rad * (np.cos(a)[:, None] * Rt[:, 1] + np.sin(a)[:, None] * Rt[:, 2])); rs.append(np.full(24, 0.006))
    return np.vstack(Ps), np.concatenate(rs)


def pose_samples(seed=1, n_rand=150):
    """Arm configurations the stalks are checked against: the named poses, stand <-> flight blends (unfurl),
    root yaw (j1) swept over its full +-30 deg, and random +-12 deg perturbations on every joint (gait, vectoring)."""
    rng = np.random.default_rng(seed)
    lo, hi = np.degrees(C.LIM).T
    out = []
    for name, q in POSES.items():
        q = np.array(q, float); fl = name in FLYING
        out.append((name, q, fl))
        for y in (-30, -15, 15, 30):
            qq = q.copy(); qq[1] = y; out.append((name, qq, fl))
        for _ in range(n_rand):
            out.append((name, np.clip(q + rng.uniform(-12, 12, 8), lo, hi), fl))
    a, b = np.array(POSES["stand"]), np.array(POSES["flight (tulip)"])
    for w in np.linspace(0.1, 0.9, 9):
        q = (1 - w) * a + w * b
        out.append(("unfurl", q, w > 0.5))
        for _ in range(40):
            out.append(("unfurl", np.clip(q + rng.uniform(-12, 12, 8), lo, hi), w > 0.5))
    return out


def build_clouds():
    reach = L_STALK + R_EYE + 0.06
    pv = pivot(0)
    clouds = {}
    for name, q, fl in pose_samples():
        P, r = arm_cloud(q, fl)
        near = np.linalg.norm(P - pv, axis=1) - r < reach
        if near.any():
            a, b = clouds.setdefault(name, ([], []))
            a.append(P[near]); b.append(r[near])
    return {k: (np.vstack(a), np.concatenate(b)) for k, (a, b) in clouds.items()}


def clearance(pan, elev, clouds):
    """(min gap to any arm/pod/prop over all sampled configurations, name of the worst pose, gap to the dome)."""
    P, r = stalk_points(0, pan, elev)
    best, who = 9.0, "-"
    for name, (Q, rq) in clouds.items():
        d = (np.linalg.norm(P[:, None] - Q[None], axis=2) - r[:, None] - rq[None]).min()
        if d < best:
            best, who = d, name
    dome = C.body_clearance(P, r, np.zeros(3)).min()
    return best, who, dome


def envelope(clouds, step=5):
    pans = np.arange(-180, 181, step); els = np.arange(-30, 121, step)
    A = np.zeros((len(els), len(pans))); D = np.zeros_like(A)
    for a, e in enumerate(els):
        for b, pn in enumerate(pans):
            A[a, b], _, D[a, b] = clearance(pn * DEG, e * DEG, clouds)
    return pans, els, A, D


# ------------------------------------------------------------------ loads
def loads():
    stall, rated = C.SV[SERVO][1], C.SV[SERVO][0]
    t_g = C.G * (M_EYE_TIP * L_STALK + M_TUBE * L_STALK / 2)               # tilt, stalk horizontal, 1 g
    I_tilt = M_EYE_TIP * L_STALK ** 2 + M_TUBE * L_STALK ** 2 / 3
    t_acc = I_tilt * EYE_ACC
    I_area = np.pi / 64 * (TPU_OD ** 4 - TPU_ID ** 4)
    k = 3 * TPU_E * I_area / L_FREE ** 3
    return dict(tilt_static=t_g, tilt_static_x_stall=t_g / stall, tilt_static_x_rated=t_g / rated,
                tilt_accel=t_acc, tilt_peak_x_stall=(t_g + t_acc) / stall, g_to_stall=stall / (t_g / C.G) / C.G,
                stalk_k=k, stalk_sag_mm=M_EYE_TIP * C.G / k * 1e3, stalk_f1_hz=np.sqrt(k / (M_EYE_TIP + 0.24 * M_TUBE)) / (2 * np.pi))


def thrust_effect(n=N_EYE):
    m = C.M_ROBOT + n * M_STALK
    W = m * C.G
    out = dict(mass_added=n * M_STALK, robot=m)
    for c, f in C.FAN_MAX.items():
        out[c] = dict(tw=(C.EDF_MAX + 8 * f) / W, tw_before=C.tw(c), six_fan_load=(W - C.EDF_MAX) / (6 * f),
                      six_fan_load_before=(C.W_ROBOT - C.EDF_MAX) / (6 * f))
    return out


# ------------------------------------------------------------------ mesh
TPU_COL = [0.93, 0.47, 0.20]; SOCKET = [0.20, 0.21, 0.23]; SERVO_COL = [0.16, 0.17, 0.20]; EYE_COL = [0.96, 0.96, 0.94]
IRIS = [0.15, 0.62, 0.72]


def eye_mesh(S, k, pan, elev, p, R, iris=IRIS):
    def T(v):
        return p + R @ np.asarray(v, float)
    az = AZ[k]; rad = np.array([np.cos(az), np.sin(az), 0.0]); zb = R[:, 2]
    ax0 = np.array([PIV_R * np.cos(az), PIV_R * np.sin(az), 0.0])
    # socket: shelf disc + rim, TPU brow guard on the tuck side
    S.add(frustum(T(ax0 + [0, 0, SHELF_Z - 0.014]), T(ax0 + [0, 0, SHELF_Z]), 0.026, 0.024, SOCKET, n=24))
    S.add(torus(T(ax0 + [0, 0, SHELF_Z]), zb, 0.024, 0.003, [0.55, 0.57, 0.60], ref=R[:, 0]), same=True)
    tb = AZ[k] + 62 * DEG
    S.add(sphere(T([0.092 * np.cos(tb), 0.092 * np.sin(tb), 0.112]), 0.012, TPU_COL, n=12, m=8))
    # pan turret + yoke with the tilt servo
    h = az + pan
    f = R @ np.array([np.cos(h), np.sin(h), 0.0]); s = np.cross(zb, f)
    S.add(frustum(T(ax0 + [0, 0, SHELF_Z]), T(ax0 + [0, 0, SHELF_Z + 0.004]), 0.012, 0.012, [0.70, 0.72, 0.75], n=16))
    pv, d, eye = eye_fk(k, pan, elev, p, R)
    Lb, Wb, Hb = np.array(C.SV[SERVO][3:]) * 1e-3
    S.add(box(pv - f * 0.004 - s * 0.003, np.stack([f, zb, s], 1), [Lb, Wb + 0.004, Hb * 0.9], SERVO_COL))      # tilt servo, shaft along s
    for sg in (-1, 1):
        S.add(box(pv + s * sg * (Hb * 0.45 + 0.002) - zb * 0.006, np.stack([f, s, zb], 1), [0.016, 0.003, 0.026], EYE_COL), same=sg > 0)
    # TPU stalk (ringed, like a snail's), eye collar, eye ball, iris + pupil
    n_seg = 9
    for j in range(n_seg):
        a0 = 0.008 + (L_STALK - R_EYE - 0.006) * j / n_seg; a1 = 0.008 + (L_STALK - R_EYE - 0.006) * (j + 1) / n_seg
        col = TPU_COL if j % 2 == 0 else [0.86, 0.40, 0.16]
        S.add(frustum(pv + d * a0, pv + d * a1, TPU_OD / 2, TPU_OD / 2, col, n=12, caps=False), same=j > 0)
    S.add(frustum(pv + d * (L_STALK - R_EYE - 0.008), pv + d * (L_STALK - R_EYE + 0.004), 0.0095, 0.012, SOCKET, n=14))
    S.add(sphere(eye, R_EYE, EYE_COL, n=20, m=12))
    S.add(frustum(eye + d * (R_EYE * 0.80), eye + d * (R_EYE * 0.93), 0.0118, 0.0095, iris, n=18))
    S.add(frustum(eye + d * (R_EYE * 0.90), eye + d * (R_EYE * 0.99), 0.0062, 0.0058, [0.04, 0.04, 0.05], n=14))


# ------------------------------------------------------------------ report
def report():
    clouds = build_clouds()
    pans, els, A, D = envelope(clouds)
    ok = (A >= 0.010) & (D >= 0.004)
    res = dict(limits=dict(pan=np.degrees(PAN_LIM).tolist(), elev=np.degrees(ELEV_LIM).tolist()))
    inlim = (np.abs(pans[None]) <= np.degrees(PAN_LIM[1])) & (els[:, None] <= np.degrees(ELEV_LIM[1])) & \
            (els[:, None] >= np.degrees(elev_min(pans[None] * DEG)))
    print(f"envelope grid {len(pans)} x {len(els)}: {ok.mean()*100:.0f} % of all pan/elev clear (arms >= 10 mm, dome >= 4 mm)")
    print("clear pan range per elevation (deg), '#' = blocked inside the adopted limits:")
    for a in range(len(els) - 1, -1, -1):
        row = "".join("." if ok[a, b] else ("#" if inlim[a, b] else "x") for b in range(len(pans)))
        print(f"  elev {els[a]:4d}  {row}")
    print("        pan  -180" + " " * (len(pans) - 9) + "+180")
    bad = inlim & ~ok
    res["blocked_inside_limits"] = int(bad.sum())
    # worst clearances inside the adopted limits, per pose, on a finer grid
    worst = {}
    wd = (9.0, None)
    for pn in np.arange(np.degrees(PAN_LIM[0]), np.degrees(PAN_LIM[1]) + 0.1, 2.5):
        for e in np.arange(np.degrees(elev_min(pn * DEG)), np.degrees(ELEV_LIM[1]) + 0.1, 2.5):
            P, r = stalk_points(0, pn * DEG, e * DEG)
            for name, (Q, rq) in clouds.items():
                d = (np.linalg.norm(P[:, None] - Q[None], axis=2) - r[:, None] - rq[None]).min()
                if d < worst.get(name, (9.0,))[0]:
                    worst[name] = (float(d), float(pn), float(e))
            dd = C.body_clearance(P, r, np.zeros(3)).min()
            if dd < wd[0]:
                wd = (float(dd), (float(pn), float(e)))
    print("\nworst gap inside the adopted limits (any stalk angle x any sampled arm configuration):")
    for name, (d, pn, e) in worst.items():
        print(f"  {name:24s} {d*1000:6.1f} mm at pan {pn:+.0f}, elev {e:+.0f}")
    print(f"  {'dome':24s} {wd[0]*1000:6.1f} mm at pan {wd[1][0]:+.0f}, elev {wd[1][1]:+.0f}")
    res["worst_arm_gap_mm"] = {k: round(v[0] * 1000, 1) for k, v in worst.items()}; res["worst_dome_gap_mm"] = round(wd[0] * 1000, 1)
    for nm, (pn, e) in (("rest", REST), ("tuck", TUCK)):
        g, who, dm = clearance(pn, e, clouds)
        print(f"  {nm}: pan {np.degrees(pn):+.0f}, elev {np.degrees(e):+.0f}: arms {g*1000:.0f} mm ({who}), dome {dm*1000:.1f} mm")
        res[nm] = dict(arm_gap_mm=round(g * 1000, 1), dome_gap_mm=round(dm * 1000, 1))
    # neighbouring stalks under the interlock rule (stalk 0 swinging +, stalk 1 swinging - share a quadrant)
    pa = np.arange(0, 136, 5)
    def _pts(k, pn):
        return [stalk_points(k, pn, e, s0=0.0) for e in np.linspace(elev_min(pn), ELEV_LIM[1], 14)]
    S0 = [_pts(0, v * DEG) for v in pa]; S1 = [_pts(1, -v * DEG) for v in pa]
    gmin = 9.0
    for i in range(len(pa)):
        for j in range(len(pa)):
            if (pa[i] + pa[j]) * DEG > PAIR_SUM + 1e-9:
                continue
            for P, r in S0[i]:
                for Q, rq in S1[j]:
                    gmin = min(gmin, (np.linalg.norm(P[:, None] - Q[None], axis=2) - r[:, None] - rq[None]).min())
    P, r = stalk_points(0, *TUCK, s0=0.0); Q, rq = stalk_points(1, *TUCK, s0=0.0)
    gt = (np.linalg.norm(P[:, None] - Q[None], axis=2) - r[:, None] - rq[None]).min()
    print(f"  stalk-to-stalk with the interlock (pan_k+ + pan_k+1- <= {np.degrees(PAIR_SUM):.0f} deg): {gmin*1000:.0f} mm; all tucked: {gt*1000:.0f} mm")
    res["stalk_to_stalk_mm"] = round(gmin * 1000, 1); res["tuck_to_tuck_mm"] = round(gt * 1000, 1)
    L = loads()
    print(f"\nmass per eyestalk {M_STALK*1000:.0f} g (est.):")
    for k, v in M_PARTS:
        print(f"   {k:70s} {v*1000:5.1f} g")
    print(f"tilt servo: static {L['tilt_static']*1000:.1f} mN m = {L['tilt_static_x_stall']:.2f} x stall ({L['tilt_static_x_rated']:.2f} x rated); "
          f"with {np.degrees(EYE_ACC):.0f} deg/s^2: {L['tilt_peak_x_stall']:.2f} x stall; back-drives above {L['g_to_stall']:.0f} g")
    print(f"TPU stalk: {L['stalk_k']:.0f} N/m, sag {L['stalk_sag_mm']:.2f} mm at 1 g sideways, first bending mode {L['stalk_f1_hz']:.0f} Hz (E assumed)")
    T = thrust_effect()
    print(f"robot {C.M_ROBOT:.2f} -> {T['robot']:.2f} kg (+{T['mass_added']*1000:.0f} g)")
    for c in C.FAN_MAX:
        print(f"  {c:5s} T/W {T[c]['tw_before']:.2f} -> {T[c]['tw']:.2f} | load on 6 claw-props {T[c]['six_fan_load_before']*100:.0f} % -> {T[c]['six_fan_load']*100:.0f} %")
    # looking geometry
    e0 = eye_fk(0, 45 * DEG, 20 * DEG)[2]; e1 = eye_fk(1, -45 * DEG, 20 * DEG)[2]
    print(f"stereo: eyes 0 and 1 both looking along 45 deg azimuth: baseline {np.linalg.norm(e0 - e1)*1000:.0f} mm")
    res.update(loads={k: float(v) for k, v in L.items()}, mass_per_stalk_g=round(M_STALK * 1000, 1),
               thrust={k: (v if not isinstance(v, dict) else {a: float(b) for a, b in v.items()}) for k, v in T.items()},
               stereo_baseline_mm=round(float(np.linalg.norm(e0 - e1)) * 1000, 1))
    json.dump(res, open("eyes4.json", "w"), indent=1)
    return res


if __name__ == "__main__":
    report()
