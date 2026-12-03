"""Cephalo-1 rev 4 single source of truth (local working copy: geometry, servos, clutches, masses, thrust, FK/IK,
clearance helpers; identical values to the project's claude/code/cephalo4.py).
Frames: body origin = centre of the plate underside, +z up, metres.  Arm i root at azimuth 22.5 + 45 i deg.
Positive pitch = tip DOWN.  (est.) = estimate."""
import os
import numpy as np
from scipy.optimize import least_squares

G = 9.81
DEG = np.pi / 180
MM = 1e-3
ROOT_R, ROOT_Z = 104 * MM, 39 * MM
S_J = (50 + 56 * np.arange(8)) * MM
TYP = "pypypypy"
RG = 0.0
SPIGOT = 478 * MM
NJ = 8
LIM = np.radians([[-59, 55], [-30, 30]] + [[-100, 100]] * 6)
CLAW_R = float(os.environ.get("CEPH_CLAW_R", 0.0762))   # 6 in claw-prop; the XL 7.5 in is 0.0953 (power4.PROPS)
BLADE_OFF = 0.036
FOLD_STAND = 60 * DEG

SV = {"STS3215": (0.981, 2.94, 0.055, 45.2, 24.7, 35.0),
      "STS3250": (1.63, 4.90, 0.0745, 45.2, 24.7, 35.0),
      "STS3032": (0.147, 0.441, 0.020, 23.2, 12.1, 28.5)}
SERVO = ["STS3250"] + ["STS3215"] * 7
if os.environ.get("CEPH_J1") == "STS3250":
    SERVO[1] = "STS3250"
N_DRIVE = np.ones(8)
STALL_S = np.array([SV[n][1] for n in SERVO]); RATED_S = np.array([SV[n][0] for n in SERVO])
STALL = STALL_S * N_DRIVE
RATED = RATED_S * N_DRIVE
CLUTCH_FRAC = np.array([1.2, 0.0, 0.9, 0.9, 0.9, 0.9, 0.9, 0.9])
CLUTCH_TRAVEL = np.radians([25, 0, 40, 40, 40, 40, 40, 40])
T_LINE = {"soft": 25.0, "firm": 60.0, "tight": 150.0}
T_FIRM = 60.0
ARMATURE_S = np.array([0.02] + [0.012] * 7)
ARMATURE = ARMATURE_S * N_DRIVE ** 2
GEAR_LIMIT = 3.0 * STALL

M_HINGE_J = np.full(8, 0.012)
M_HINGE = float(M_HINGE_J.mean())
M_CLUTCH = {"STS3215": 0.0238, "STS3250": 0.038}
LAM = 0.070
M_TIPBAY = 0.020
M_POD = 0.115
M_LINE = 0.013
M_WINCH = 0.024
M_BODY = 2.62


def arm_mass_table():
    rows = []
    for k, n in enumerate(SERVO):
        rows.append((f"j{k} {n}", SV[n][2]))
    rows.append(("joint shells/bosses/pins x8", float(M_HINGE_J.sum())))
    rows.append(("clutches (j0 root, j2-j7)", sum(M_CLUTCH[SERVO[k]] for k in range(NJ) if CLUTCH_FRAC[k] > 0)))
    rows.append(("link structure", LAM * SPIGOT))
    rows.append(("tip bay", M_TIPBAY)); rows.append(("pod (2207 + 6 in claw)", M_POD)); rows.append(("line/spring/pins", M_LINE))
    return rows


M_ARM = sum(v for _, v in arm_mass_table())
M_ROBOT = M_BODY + 8 * (M_ARM + M_WINCH)
W_ROBOT = M_ROBOT * G
EDF_MAX = 42.2
FAN_MAX = {"pess": 7.8 * 1.30, "mid": 0.5 * (7.8 * 1.30 + 10.8 * 1.40), "opt": 10.8 * 1.40}


def arm_base(i, body_p=np.zeros(3), body_R=np.eye(3)):
    a = np.radians(22.5 + 45 * i)
    x = np.array([np.cos(a), np.sin(a), 0]); y = np.array([-np.sin(a), np.cos(a), 0]); z = np.array([0, 0, 1.0])
    return body_R @ np.stack([x, y, z], 1), body_p + body_R @ (ROOT_R * x + ROOT_Z * z)


def _rot(ax, ang):
    c, s = np.cos(ang), np.sin(ang)
    if ax == "p":
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def arm_fk(i, q, body_p=np.zeros(3), body_R=np.eye(3), clutch=None):
    R, p = arm_base(i, body_p, body_R)
    segs, s = [], 0.0
    for k in range(NJ):
        c = 0.0 if clutch is None else clutch[k]
        sa = S_J[k] - RG
        segs.append((s, sa, R.copy(), p.copy())); p = p + R[:, 0] * (sa - s)
        R = R @ _rot(TYP[k], q[k] / 2 + c)
        segs.append((sa, sa + 2 * RG, R.copy(), p.copy())); p = p + R[:, 0] * 2 * RG
        R = R @ _rot(TYP[k], q[k] / 2)
        s = sa + 2 * RG
    segs.append((s, SPIGOT, R.copy(), p.copy())); p = p + R[:, 0] * (SPIGOT - s)
    return segs, (R, p)


def at_s(segs, s):
    for s0, s1, R, p0 in segs:
        if s <= s1 + 1e-12:
            return p0 + R[:, 0] * (s - s0), R
    s0, s1, R, p0 = segs[-1]
    return p0 + R[:, 0] * (s - s0), R


def joint_frames(segs):
    out = []
    for k in range(NJ):
        c, R = at_s(segs, S_J[k])
        out.append((c, R[:, 1] if TYP[k] == "p" else R[:, 2], R))
    return out


def foot_drop(fold=FOLD_STAND):
    return BLADE_OFF + CLAW_R * np.sin(fold) + 0.004


def tip_point(i, q, body_p, body_R=np.eye(3), lead=None):
    _, (R, p) = arm_fk(i, q, body_p, body_R)
    return p + R[:, 0] * (foot_drop() if lead is None else lead), R[:, 0]


def ik(i, target, axis, q0, q_nom, body_p, body_R=np.eye(3), lead=None, w_ax=0.3, w_reg=0.02, lim=None):
    lo, hi = (LIM if lim is None else lim).T
    def res(q):
        f, u = tip_point(i, q, body_p, body_R, lead)
        r = [(f - target) * 10]
        if axis is not None:
            r.append((u - axis) * w_ax)
        r.append(w_reg * (q - q_nom))
        return np.concatenate(r)
    sol = least_squares(res, np.clip(q0, lo + 1e-6, hi - 1e-6), bounds=(lo, hi), xtol=1e-12, ftol=1e-12, max_nfev=300)
    return sol.x


def body_clearance(P, r, body_p):
    q = P - body_p
    e = np.sqrt((q[:, 0] ** 2 + q[:, 1] ** 2) / 0.125 ** 2 + np.clip(q[:, 2] - 0.006, 0, None) ** 2 / 0.150 ** 2)
    d_dome = (e - 1) * 0.125
    rr = np.hypot(q[:, 0], q[:, 1])
    d_plate = np.where((q[:, 2] > -0.004) & (q[:, 2] < 0.010), rr - 0.125, np.hypot(np.clip(rr - 0.125, 0, None), np.minimum(np.abs(q[:, 2] - 0.003) - 0.003, 1)))
    d_edf = np.where((q[:, 2] < 0) & (q[:, 2] > -0.095), rr - 0.056, 1.0)
    return np.minimum(np.minimum(d_dome, d_plate), d_edf) - r
