"""Cephalo-1 tentacle-tip cameras (proposed 2026-11-12): one camera in every tip bay, so the robot still sees when
its own arms stand between an eyestalk and the scene.

  python3 tipcams4.py            -> coverage report + tipcams4.json
  python3 tipcams4.py figure     -> cephalo1_tipcams.png (flight-pose render with the view cones + coverage maps)

Part: the tip bay's existing XIAO node becomes a Seeed XIAO ESP32S3 Sense (same 21 x 17.8 mm footprint) with its
camera on the arm's ventral ("sucker") face at s = 466 mm, looking out of that face (arm-local -z) tilted 35 deg
toward the arm root, through a 120 deg wide lens.
Method: 4000 directions on the sphere.  A camera "sees" a direction when it lies inside the camera's cone and the ray
from the lens runs 1.5 m without touching an arm, a pod, the dome, the plate or the EDF can.  An eyestalk may first
turn toward the direction (inside its pan/tilt limits); a tip camera is fixed to its arm.  Spinning props are treated
as see-through.  Cones are circular approximations of the lens field of view (est.).
"""
import json, sys
import numpy as np
import cephalo4 as C
import eyes4 as E

DEG = np.pi / 180
S_CAM = 0.466                    # arc position of the lens (middle of the tip bay, 454-478 mm)
CAM_OUT = 0.018                  # lens above the arm centre line (a 4 mm bump proud of the tip-bay skin)
CAM_TILT = 35 * DEG              # lens axis tilted toward the arm root: 0 / 15 / 25 / 35 / 45 deg were compared (tipcams.md)
FACES = {"ventral": -1.0, "dorsal": +1.0}      # sign of arm-local z
CONE = {"stock": 24 * DEG, "wide": 55 * DEG}   # half-angles: stock lens (66 deg diagonal, est.), 120 deg wide lens (est.)
CONE_STALK = 24 * DEG
M_TIPCAM = 0.004                 # added per tip: camera daughter-board + lens window (est.; the XIAO is already there)
RAY = 1.5
# "guard" pose (lying on the EDF bumper, arms closed over the dome in two tiers like a bud; stalks tucked inside).
# Found by grid search for the smallest hub radius with >= 12 mm to the dome and the tucked stalks, >= 10 mm arm to arm
# (folded claw as a 45 mm sphere); static servo load 0.21 x stall.  Even arms / odd arms, degrees j0..j7:
GUARD_EVEN = [-17, 0, -100, 0, -10, 0, 10, 0]
GUARD_ODD = [-11, 0, -50, 0, -90, 0, -10, 0]
GUARD = np.array([GUARD_EVEN if i % 2 == 0 else GUARD_ODD for i in range(8)], float)


def sphere_dirs(n=4000):
    i = np.arange(n) + 0.5
    z = 1 - 2 * i / n; a = np.pi * (1 + 5 ** 0.5) * i
    r = np.sqrt(1 - z * z)
    return np.stack([r * np.cos(a), r * np.sin(a), z], 1)


def tip_cam(i, q, face="ventral"):
    """Body-frame lens position and optical axis of arm i's tip camera."""
    segs, _ = C.arm_fk(i, q)
    p, R = C.at_s(segs, S_CAM)
    n = FACES[face] * R[:, 2]
    return p + n * CAM_OUT, np.cos(CAM_TILT) * n - np.sin(CAM_TILT) * R[:, 0]


def robot_spheres(q_all):
    Ps, rs, own = [], [], []
    for i in range(8):
        P, r = E.arm_cloud(np.degrees(q_all[i]), False, arms=(i,))
        Ps.append(P); rs.append(r); own.append(np.full(len(P), i))
    return np.vstack(Ps), np.concatenate(rs), np.concatenate(own)


def blocked(o, D, P, r, skip=None):
    """For rays o + t D (D: n x 3 unit, 0 < t < RAY): True where the ray touches a sphere or the body."""
    hit = np.zeros(len(D), bool)
    if skip is not None:
        P, r = P[~skip], r[~skip]
    v = P[None] - o[None, None]                      # 1 x m x 3
    t = np.clip(np.einsum("mk,nk->nm", v[0], D), 0.0, RAY)
    d2 = ((v - t[..., None] * D[:, None, :]) ** 2).sum(-1)
    hit |= (d2 < r[None] ** 2).any(1)
    ts = np.linspace(0.02, RAY, 75)
    Q = o[None, None] + ts[None, :, None] * D[:, None, :]
    cl = C.body_clearance(Q.reshape(-1, 3), 0.0, np.zeros(3)).reshape(len(D), -1)
    return hit | (cl < 0).any(1)


def stalk_sees(k, D, P, r):
    """(reachable, clear): can stalk k aim its cone at each direction, and is the line of sight then free?"""
    reach = np.zeros(len(D), bool); clear = np.zeros(len(D), bool)
    pv = E.pivot(k)
    for j, d in enumerate(D):
        h = (np.arctan2(d[1], d[0]) - E.AZ[k] + np.pi) % (2 * np.pi) - np.pi
        pan, el = E.clip_angles(h, np.arcsin(np.clip(d[2], -1, 1)))
        g = E.direction(k, pan, el)
        if g @ d < np.cos(CONE_STALK):
            continue
        reach[j] = True
        o = pv + g * E.L_STALK + d * E.R_EYE
        clear[j] = not blocked(o, d[None], P, r)[0]
    return reach, clear


def stalk_fixed(k, pan, el, D, P, r):
    """Stalk k held at one gaze (e.g. tucked): which directions does its cone see?"""
    g = E.direction(k, pan, el)
    inside = D @ g >= np.cos(CONE_STALK)
    out = np.zeros(len(D), bool)
    if inside.any():
        out[inside] = ~blocked(E.pivot(k) + g * (E.L_STALK + E.R_EYE), D[inside], P, r)
    return inside, out


def tip_sees(i, q_all, D, P, r, own, face, cone):
    o, n = tip_cam(i, q_all[i], face)
    inside = D @ n >= np.cos(cone)
    out = np.zeros(len(D), bool)
    if inside.any():
        near = (own == i) & (np.linalg.norm(P - o, axis=1) < 0.045)       # the tip bay the lens sits on
        out[inside] = ~blocked(o + n * 0.006, D[inside], P, r, skip=near)
    return out


def coverage(q_deg, D, faces=("ventral",), tucked=False):
    q_all = np.tile(np.radians(q_deg), (8, 1)) if np.ndim(q_deg) == 1 else np.radians(q_deg)
    P, r, own = robot_spheres(q_all)
    reach = np.zeros(len(D), bool); st = np.zeros(len(D), bool)
    for k in range(4):
        a, b = stalk_fixed(k, *E.TUCK, D, P, r) if tucked else stalk_sees(k, D, P, r)
        reach |= a; st |= b
    out = dict(stalk_reach=reach, stalk=st)
    for face in faces:
        for lens, cone in CONE.items():
            t = np.zeros(len(D), bool)
            for i in range(8):
                t |= tip_sees(i, q_all, D, P, r, own, face, cone)
            out[f"tip_{face}_{lens}"] = t
    return out


def pct(m, sel=None):
    return 100.0 * (m.mean() if sel is None else m[sel].mean())


def report():
    D = sphere_dirs()
    el = np.degrees(np.arcsin(D[:, 2]))
    bands = {"whole sphere": np.ones(len(D), bool), "horizon band (+-30 deg)": np.abs(el) <= 30, "below -30 deg": el < -30}
    res = {}
    for name, q, tucked in (("stand", E.POSES["stand"], False), ("flight (tulip)", E.POSES["flight (tulip)"], False),
                            ("guard (arms closed over the dome, stalks tucked)", GUARD, True)):
        cv = coverage(q, D, faces=("ventral", "dorsal"), tucked=tucked)
        res[name] = {}
        print(f"\n{name}")
        print(f"  stalk directions lost to the robot's own arms/body: {pct(cv['stalk_reach'] & ~cv['stalk']) :.1f} % of the sphere "
              f"({pct(~cv['stalk'], cv['stalk_reach']):.1f} % of what the stalks can aim at)")
        for b, sel in bands.items():
            row = {"stalks": pct(cv["stalk"], sel)}
            for key in cv:
                if key.startswith("tip_"):
                    row[key] = pct(cv[key], sel); row["stalks+" + key] = pct(cv["stalk"] | cv[key], sel)
            both = cv["tip_ventral_wide"] | cv["tip_dorsal_wide"]
            row["stalks+both_wide"] = pct(cv["stalk"] | both, sel); row["tips_only_ventral_wide"] = pct(cv["tip_ventral_wide"], sel)
            res[name][b] = {k: round(float(v), 1) for k, v in row.items()}
            print(f"  {b:26s} stalks {row['stalks']:5.1f} % | + ventral stock {row['stalks+tip_ventral_stock']:5.1f} | + ventral wide {row['stalks+tip_ventral_wide']:5.1f}"
                  f" | + dorsal wide {row['stalks+tip_dorsal_wide']:5.1f} | + both wide {row['stalks+both_wide']:5.1f} | tips alone (ventral wide) {row['tips_only_ventral_wide']:5.1f}")
        lost = cv["stalk_reach"] & ~cv["stalk"]
        if lost.any():
            print(f"  of the directions the arms hide from the stalks, tip cameras (ventral, wide) see {pct(cv['tip_ventral_wide'], lost):.0f} %, "
                  f"stock lens {pct(cv['tip_ventral_stock'], lost):.0f} %, dorsal wide {pct(cv['tip_dorsal_wide'], lost):.0f} %")
            res[name]["hidden_recovered_pct"] = {"ventral_wide": round(pct(cv["tip_ventral_wide"], lost), 1), "ventral_stock": round(pct(cv["tip_ventral_stock"], lost), 1),
                                                 "dorsal_wide": round(pct(cv["tip_dorsal_wide"], lost), 1)}
        res[name]["hidden_pct_of_sphere"] = round(pct(lost), 1)
    res["mass_added_g"] = 8 * M_TIPCAM * 1000
    json.dump(res, open("tipcams4.json", "w"), indent=1)
    print(f"\nmass: +{M_TIPCAM*1000:.0f} g per tip, +{8*M_TIPCAM*1000:.0f} g on the robot (est.)")
    return res


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "figure":
        import tipcams_fig
        tipcams_fig.main()
    else:
        report()
