"""Cephalo-0 legs-up study: shared CAD helpers (rev 6.1 geometry, read only).

Everything here imports the rev 6.1 CAD of record from ../rev6 (rev6_joints, rev6_features) and poses the segments about their REAL pin axes
(rev6_joints.poses_from, canted exit hinge included).  Nothing in ../rev6 is edited and no bytecode is written there.
Frame: mm, +z up, arm 0 (group A) on +x, arm 1 (group B) on +y.  The functions work in the stowed frame of one arm (azimuth 0); `place` rotates a solid to the arm's azimuth.
Delta convention of rev 6 (pose_table.json): delta_j = rotation of joint j about its pin from the stowed pose, right-handed about axis_dir (swings negative).
Knuckle: delta 0 = stowed curl (+12 deg of relative heading, end faces seated = flexion stop), delta -12 = straight (propeller), CAD stops -12.5 .. +0.5.
"""
import os, sys, math, json
sys.dont_write_bytecode = True
os.environ.setdefault("PYTHONDONTWRITEBYTECODE", "1")
REV6 = "/home/user/cephalo-1/cephalo0/rev6"
sys.path.insert(0, REV6)
import numpy as np
import manifold3d as mf
import rev6_joints as J0
import rev6_features as F
C = J0.C
J0.install()
R = C.P["R"]
SEG = C.P["seg_deg"]            # 12 deg: stowed relative heading of two neighbouring segments
Z_FLOOR = -210.15               # rev 6.1 lowest point of the leg stance [CAD, rev6/cephalo0_joints.json leg_lowest_z_mm]
BELLY_Z = -150.0                # ball resting on the floor: bottom pole
SPHERE = mf.Manifold.sphere(R, 128)

GRP = {"A": dict(g=0, root=2, knuckles=list(range(3, 10)), arms=(0, 2)),     # exit hinge = joint 2 (polar 54 deg), knuckles 3..9 (7)
       "B": dict(g=1, root=0, swing=1, knuckles=list(range(2, 7)), arms=(1, 3))}   # leg root = body hinge joint 0 (proud pin), swing hinge joint 1 (locked in leg mode), knuckles 2..6 (5)


def Pa(g):
    return F.Pa_of(g)


_SEGS = {}


def segs_of(g):
    if g not in _SEGS:
        s, hw, info, H = J0.build_group(Pa(g))
        _SEGS[g] = (s, hw, info, H)
    return _SEGS[g]


def deltas(g, root_swing, r_rel=SEG, swing_hinge=0.0):
    """Delta vector.  root_swing: delta of the leg root (A: exit hinge j2, B: body hinge j0).  r_rel: relative heading of neighbouring free segments (deg):
    12 = stowed curl (the only curl direction the rev 6 knuckles close to), 0 = straight, negative = bent the OTHER way (not possible with the rev 6 knuckles: back stop at -0.5)."""
    P = Pa(g); n = P["n_seg"]; d = [0.0] * n; G = GRP[g]
    d[G["root"]] = root_swing
    if g == "B": d[G["swing"]] = swing_hinge
    for j in G["knuckles"]: d[j] = r_rel - SEG
    return d


def posed(g, d, only=None):
    """list of posed segment manifolds in the arm's own stowed frame (azimuth 0)."""
    s = segs_of(g)[0]; M = J0.poses_from(d, Pa(g))
    return [s[i].transform(M[i][:3]) for i in range(len(s)) if only is None or i in only]


def verts(m):
    return C.verts(m)


def centerline(g, d):
    """joint points of the posed arm (3-vectors, stowed frame) and the heading of every segment chord in the x-z plane (deg, ccw from +x toward +z).
    Joint i+1 rides on segment i, so its posed position is M_i applied to the stowed joint point."""
    P = Pa(g); pins = J0.pin_points(P); M = J0.poses_from(d, P); n = P["n_seg"]
    stowed = [np.array([p[0], 0.0, p[1]]) for p in pins] + [np.array([C.sk(P, C.joint_phis(P)[n])[0], 0.0, C.sk(P, C.joint_phis(P)[n])[1]])]
    pts = [stowed[0]]
    for i in range(n): pts.append((M[i] @ np.append(stowed[i + 1], 1.0))[:3])
    pts = np.array(pts)
    hd = [math.degrees(math.atan2(pts[i + 1][2] - pts[i][2], pts[i + 1][0] - pts[i][0])) for i in range(n)]
    return pts, hd


def metrics(g, d):
    """lowest z, foot (x, y), max radius, overlap with the ball (mm3) of the posed arm; each segment separately for the overlap."""
    ms = posed(g, d); V = np.concatenate([verts(m) for m in ms]); zk = float(V[:, 2].min())
    near = V[V[:, 2] < zk + 0.5]; foot = near[:, :2].mean(0)
    ov = sum((m ^ SPHERE).volume() for m in ms)
    return dict(zmin=zk, foot_x=float(foot[0]), foot_y=float(foot[1]), foot_r=float(np.hypot(*foot)), rmax=float(np.hypot(V[:, 0], V[:, 1]).max()), ball_overlap_mm3=float(ov))


def place(m, k):
    return C.place(m, k, C.P)


def stance_metrics(dA, dB):
    """leg_metrics-style numbers for the four arms (arms 0, 2 = A pose dA, arms 1, 3 = B pose dB)."""
    parts = {}
    for k in range(4):
        g = "A" if k % 2 == 0 else "B"; d = dA if g == "A" else dB
        parts[k] = [place(m, k) for m in posed(g, d)]
    feet = []; zs = []
    for k in range(4):
        V = np.concatenate([verts(m) for m in parts[k]]); zk = float(V[:, 2].min()); zs.append(zk)
        feet.append(V[V[:, 2] < zk + 0.5][:, :2].mean(0))
    feet = np.array(feet); zmin = min(zs); rc = np.hypot(feet[:, 0], feet[:, 1])
    ang = np.arctan2(feet[:, 1], feet[:, 0]); poly = feet[np.argsort(ang)]
    margin = min(abs((b - a)[0] * (-a)[1] - (b - a)[1] * (-a)[0]) / np.linalg.norm(b - a) for a, b in zip(poly, np.roll(poly, -1, 0)))
    clear = -zmin - R
    Vall = np.concatenate([verts(m) for k in parts for m in parts[k]])
    return dict(lowest_z=zmin, level_spread=max(zs) - zmin, belly_clear=clear, foot_r=[float(x) for x in rc], foot_r_mean=float(rc.mean()),
                tip_margin=float(margin), tip_angle_deg=math.degrees(math.atan2(margin, R + clear)), reach=float(np.hypot(Vall[:, 0], Vall[:, 1]).max()), feet=feet.tolist())


def solve_root_for_floor(g, r_rel, z_target=Z_FLOOR, lo=-179.0, hi=40.0, n=181):
    """root swing (deg) at which the lowest point of the arm is z_target, for the given relative heading r_rel.  Scans, then bisects the sign change.  Returns a list of roots."""
    xs = np.linspace(lo, hi, n); zs = []
    for x in xs:
        V = np.concatenate([verts(m) for m in posed(g, deltas(g, x, r_rel))]); zs.append(V[:, 2].min() - z_target)
    roots = []
    for i in range(len(xs) - 1):
        if zs[i] * zs[i + 1] < 0:
            a, b = xs[i], xs[i + 1]; fa = zs[i]
            for _ in range(30):
                m = 0.5 * (a + b)
                V = np.concatenate([verts(mm) for mm in posed(g, deltas(g, m, r_rel))]); fm = V[:, 2].min() - z_target
                if fa * fm <= 0: b = m
                else: a = m; fa = fm
            roots.append(0.5 * (a + b))
    return roots, xs, np.array(zs) + z_target
