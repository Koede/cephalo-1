"""Hop pose design: flyer hub arrangements (claw axes vertical) and tucked / landing leg poses, solved by IK in the
body frame; prints the CoM and whether the flying group can balance the robot (thrust centroid vs CoM)."""
import os
for k, v in dict(CEPH_PROP="xl", CEPH_PACKS="1", CEPH_J1="STS3250", CEPH_CLAW_R="0.0953").items(): os.environ.setdefault(k, v)
import numpy as np, mujoco, json
from scipy.optimize import lsq_linear
import cephalo4 as C, sim4 as S4, body4 as B4
Z = np.array([0, 0, 1.0]); O = np.zeros(3); I3 = np.eye(3)
FRONT, REAR = [6, 7, 0, 1], [2, 3, 4, 5]
MIR = {0: 7, 1: 6, 2: 5, 3: 4}          # mirror about the x axis (y -> -y)


def pol(r, az, z): a = np.radians(az); return np.array([r * np.cos(a), r * np.sin(a), z])


def solve_hub(i, tgt, q0=None, nom=None):
    q = (B4.Q_FLY if q0 is None else q0).copy(); nom = B4.Q_FLY if nom is None else nom
    for _ in range(60): q = B4.ik(i, tgt, Z, q, nom, O, I3, lead=C.BLADE_OFF, w_ax=6.0, w_reg=0.05)
    h, ax = B4.foot(i, q, O, I3, lead=C.BLADE_OFF)
    return q, np.linalg.norm(h - tgt), np.degrees(np.arccos(np.clip(ax[2], -1, 1)))


def solve_foot(i, tgt, q0=None, axis=B4.DOWN, nom=None):
    q = (B4.Q_STAND if q0 is None else q0).copy(); nom = B4.Q_STAND if nom is None else nom
    for _ in range(60): q = B4.ik(i, tgt, axis, q, nom, O, I3)
    return q, np.linalg.norm(B4.foot(i, q, O, I3)[0] - tgt)


def mirror_q(q): return q * np.array([1, -1, 1, -1, 1, -1, 1, -1])


P = json.load(open("hop_spec.json")) if os.path.exists("hop_spec.json") else dict(
    ff={0: [0.24, 35, 0.33], 1: [0.30, 95, 0.35]},          # front flyers (air arrangement)
    rf={3: [0.24, 145, 0.33], 2: [0.30, 85, 0.35]},         # rear flyers (air arrangement), mirror-image of the front
    tuck={2: [0.06, 0.20, -0.25], 3: [-0.02, 0.12, -0.27]}, # rear legs tucked under the body after the push (body frame)
    land={0: [0.30, 22.5, -0.28], 1: [0.30, 67.5, -0.28]})  # front landing legs (feet below / ahead of the front arms)


def build_all():
    Q = {}
    for name, grp in (("ff", P["ff"]), ("rf", P["rf"])):
        Qg = {}
        for i, (r, az, z) in grp.items():
            i = int(i); q, e, a = solve_hub(i, pol(r, az, z)); Qg[i] = q
            j = MIR[i] if i in MIR else [k for k, v in MIR.items() if v == i][0]
            Qg[j] = mirror_q(q)
            print(f"{name} arm {i}: hub err {e*1000:.1f} mm, axis {a:.1f} deg, q {np.round(np.degrees(q),1)}")
        Q[name] = Qg
    for name, grp in (("tuck", P["tuck"]), ("land", P["land"])):
        Qg = {}
        for i, v in grp.items():
            i = int(i)
            tgt = np.array(v) if name == "tuck" else pol(*v)
            q, e = solve_foot(i, tgt); Qg[i] = q
            j = MIR[i] if i in MIR else [k for k, vv in MIR.items() if vv == i][0]
            Qg[j] = mirror_q(q)
            print(f"{name} arm {i}: foot err {e*1000:.1f} mm, q {np.round(np.degrees(q),1)}")
        Q[name] = Qg
    return Q


B = None
def com_of(Qarms):
    global B
    if B is None: B = B4.Body()
    m, d = B.m, B.d
    d.qpos[:3] = [0, 0, 1]; d.qpos[3:7] = [1, 0, 0, 0]
    for i in range(8):
        for k in range(8): d.qpos[B.ja[i, k]] = Qarms[i][k] / 2; d.qpos[B.jb[i, k]] = Qarms[i][k] / 2
    mujoco.mj_forward(m, d); c = d.subtree_com[B.torso].copy(); c[2] -= 1; return c


def balance(Qarms, flyers, edf=38.0, fmax=27.0):
    c = com_of(Qarms); W = C.W_ROBOT
    A = np.zeros((3, len(flyers))); b = np.array([W - edf, -edf * (0 - c[1]) * 0, 0.0])
    for j, i in enumerate(flyers):
        h = B4.foot(i, Qarms[i], O, I3, lead=C.BLADE_OFF)[0] - c
        A[:, j] = [1.0, h[1], -h[0]]                   # Fz, Mx = y Fz, My = -x Fz
    b = np.array([W - edf, -edf * (0 - c[1]), edf * (0 - c[0])])  # EDF on the body axis (x=y=0)
    b[1] *= -1; b[2] *= -1
    F = lsq_linear(A, b, bounds=(0, fmax)).x
    return c, F, A @ F - b


if __name__ == "__main__":
    Q = build_all()
    QS = {i: B4.Q_STAND for i in range(8)}
    A = {**QS, **{i: Q["ff"][i] for i in FRONT}, **{i: Q["tuck"][i] for i in REAR}}
    Bq = {**QS, **{i: Q["rf"][i] for i in REAR}, **{i: Q["land"][i] for i in FRONT}}
    for nm, QQ, fl in (("solo front (rear tucked)", A, FRONT), ("solo rear (front landing legs)", Bq, REAR)):
        c, F, r = balance(QQ, fl)
        print(f"{nm}: CoM {np.round(c*1000,0)} mm | thrusts {np.round(F,1)} N | residual {np.round(r,2)}")
    np.savez("hop_poses.npz", **{f"{k}{i}": v for k, g in Q.items() for i, v in g.items()})
