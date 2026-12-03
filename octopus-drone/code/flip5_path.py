"""Mid-air flip for docking: the body rolls 180 deg about the horizontal axis through arms 0 and 4 while every arm
keeps its claw-prop pointing up (tentacle gimbal), from the upright flight pose (dock_pose qA) to the inverted docking
pose (dock_pose qB).  Rolling about that axis turns a drone with A's heading into exactly the docking attitude
rotz(45 deg) @ RX, so B only has to match A's heading before it flips.

Per roll step (K steps) and per arm, a least-squares IK from the previous step: prop axis = world up (expressed in the
body frame), continuity, a prior that blends qA -> qB, body clearance >= 25 mm (mantle + turret profile) and hub at least
0.22 m out from the COM in plan.  Arms whose axis cannot stay within 35 deg of vertical are gated off in flight
(flip5_tables: per step axis error).  python3 flip5_path.py -> flip5_path.npz (+ printed table)
"""
import json
import numpy as np
from scipy.optimize import least_squares
import cephalo4 as C
import dock_pose as DP

K = 72
POSE = json.load(open("dock_pose.json"))
QA, QB = np.radians(POSE["qA"]), np.radians(POSE["qB"])
E = np.array([np.cos(np.radians(22.5)), np.sin(np.radians(22.5)), 0.0])          # roll axis (through arms 0 and 4)
COM_B = np.array([0, 0, 0.087])                                                    # body-frame COM of the drone (dock4)


def rot(ax, a):
    ax = ax / np.linalg.norm(ax); Kx = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + np.sin(a) * Kx + (1 - np.cos(a)) * Kx @ Kx


def rotz(a):
    return rot(np.array([0, 0, 1.0]), a)


def hub(i, q):
    segs, (R, p) = C.arm_fk(i, q)
    return p + R[:, 0] * C.BLADE_OFF, R[:, 0]


PERP = np.cross(E, [0, 0, 1.0])
ORDER = {1: 0, 5: 1, 2: 2, 6: 3, 3: 4, 7: 5}                                      # one arm at a time crosses the roll axis


def perp_target(i, phi, d0, d1):
    """Plan offset of hub i across the roll axis: the six side arms cross one at a time (1, 5, 2, 6, 3, 7), so at every
    moment at least two hubs push on each side of the axis (roll authority)."""
    if i not in ORDER:
        return None
    a0 = np.radians(8 + 27 * ORDER[i]); w = np.radians(34)
    x = np.clip((phi - a0) / w, 0, 1); x = x * x * (3 - 2 * x)
    return d0 + (d1 - d0) * x


def solve_arm(i, phi, q_prev, s, w_end, others, odiscs=(), qtgt=None, skip_axis=False, dperp=None, csum=None):
    """csum: sum of the other flying arms' hub offsets from the COM (world, horizontal) -> centroid term."""
    """others: list of (P, r) capsules of the other arms (body frame) to keep 30 mm clear of."""
    Rr = rot(E, phi)
    u = Rr.T @ np.array([0, 0, 1.0])                                             # world up, in the body frame
    qb = QA + (QB - QA) * s if qtgt is None else qtgt
    lo, hi = C.LIM.T
    OP = np.vstack([P for P, r in others]) if others else np.zeros((0, 3)); OR = np.concatenate([r for P, r in others]) if others else np.zeros(0)

    def res(q):
        h, a = hub(i, q)
        P, r, _ = C.arm_capsules(i, q, np.zeros(3), n=16)
        cl = DP.mantle_clear(P, r, np.zeros(3), np.eye(3))
        hw = Rr @ (h - COM_B)
        aa = (np.linalg.norm(P[:, None] - OP[None], axis=2) - r[:, None] - OR[None]).min() if len(OR) else 1.0
        dp = DP.disc_pts(h, a, n=18, rings=(1.0, 0.55))
        dd = min(DP.mantle_clear(dp, np.zeros(len(dp)), np.zeros(3), np.eye(3)), (np.linalg.norm(dp[:, None] - OP[None], axis=2) - OR[None]).min() if len(OR) else 1.0)
        if len(odiscs):
            dd = min(dd, (np.linalg.norm(odiscs[:, None] - P[None, :-5], axis=2) - r[None, :-5]).min())
        hw3 = Rr @ (h - COM_B)
        pt = [] if dperp is None else [(hw3 @ PERP - dperp) * 5]
        if csum is not None:
            pt = pt + list(((csum + hw3)[:2] / 8.0) * 120)
        return np.concatenate([pt, (a - u) * (0.5 if skip_axis else 20), (q - q_prev) * 4, (q - qb) * (0.4 + w_end),
                               [max(0.0, 0.025 - cl) * 300, max(0.0, 0.22 - np.hypot(hw[0], hw[1])) * 50, max(0.0, 0.015 - aa) * 300, max(0.0, 0.020 - dd) * 300]])
    sol = least_squares(res, np.clip(q_prev, lo + 1e-4, hi - 1e-4), bounds=(lo, hi), max_nfev=200)
    h, a = hub(i, sol.x)
    P, r, _ = C.arm_capsules(i, sol.x, np.zeros(3), n=40)
    return sol.x, float(np.degrees(np.arccos(np.clip(a @ u, -1, 1)))), float(DP.mantle_clear(P, r, np.zeros(3), np.eye(3)))


def main():
    phis = np.linspace(0, np.pi, K + 1)
    Q = np.zeros((K + 1, 8, 8)); ERR = np.zeros((K + 1, 8)); CL = np.zeros((K + 1, 8))
    Q[0] = QA
    for k, phi in enumerate(phis):
        if k == 0:
            continue
        s_ = 0.5 - 0.5 * np.cos(np.pi * k / K)
        w_end = 6.0 * max(0.0, (k / K - 0.6) / 0.4) ** 2
        Q[k] = Q[k - 1]
        for sweep in range(3):
            for i in range(8):
                others = [C.arm_capsules(j, Q[k, j], np.zeros(3), n=16)[:2] for j in range(8) if j != i]
                od = np.vstack([DP.disc_pts(*DP.hub(j, Q[k, j]), n=18, rings=(1.0, 0.55)) for j in range(8) if j != i])
                d0 = (DP.hub(i, QA)[0] - COM_B) @ PERP; d1 = (rot(E, np.pi) @ (DP.hub(i, QB)[0] - COM_B)) @ PERP
                cs = sum(rot(E, phi) @ (DP.hub(j, Q[k, j])[0] - COM_B) for j in range(8) if j != i)
                Q[k, i], ERR[k, i], CL[k, i] = solve_arm(i, phi, Q[k, i] if sweep else Q[k - 1, i], s_, w_end, others, od, dperp=perp_target(i, phi, d0, d1), csum=cs)
        if k % 6 == 0:
            print(f"step {k}/{K}: max axis error {ERR[k].max():4.1f} deg, min body clearance {CL[k].min()*1e3:5.1f} mm", flush=True)
    for i in range(8):
        print(f"arm {i}: max axis error {ERR[:, i].max():5.1f} deg (steps > 35 deg: {(ERR[:, i] > 35).sum()}), min body clearance {CL[1:, i].min()*1e3:5.1f} mm, end vs qB {np.degrees(np.abs(Q[-1, i] - QB)).max():4.1f} deg", flush=True)
    # arm-arm clearance along the path
    mind = 1e9
    for k in range(0, K + 1, 3):
        caps = [C.arm_capsules(i, Q[k, i], np.zeros(3), n=24)[:2] for i in range(8)]
        for i in range(8):
            for j in range(i + 1, 8):
                (P1, r1), (P2, r2) = caps[i], caps[j]
                mind = min(mind, (np.linalg.norm(P1[:, None] - P2[None], axis=2) - r1[:, None] - r2[None]).min())
    print(f"min arm-arm clearance along the roll: {mind*1e3:.1f} mm")
    np.savez("flip5_path.npz", phi=phis, Q=Q, err=ERR, clear=CL, arm_arm=mind)


def settle(Q0, QT, phi, n=36, name="settle", hands=(0,)):
    """Collision-aware path from arm poses Q0 to QT at a fixed body attitude (roll phi): the prior moves to QT.
    QT[0] is the clasp arm: its prop is stopped, so its axis is free (skip_axis)."""
    Q = np.zeros((n + 1, 8, 8)); Q[0] = Q0; ERR = np.zeros((n + 1, 8))
    for k in range(1, n + 1):
        s_ = 0.5 - 0.5 * np.cos(np.pi * k / n)
        Q[k] = Q[k - 1]
        for sweep in range(3):
            for i in range(8):
                others = [C.arm_capsules(j, Q[k, j], np.zeros(3), n=16)[:2] for j in range(8) if j != i]
                od = np.vstack([DP.disc_pts(*DP.hub(j, Q[k, j]), n=18, rings=(1.0, 0.55)) for j in range(8) if j != i and j not in hands])
                qt = Q0[i] + (QT[i] - Q0[i]) * s_
                Q[k, i], ERR[k, i], _ = solve_arm(i, phi, Q[k, i] if sweep else Q[k - 1, i], 0, 2.0 + 6.0 * s_, others, od if i not in hands else (), qtgt=qt, skip_axis=(i in hands))
    print(name, "end vs target (deg):", [round(float(np.degrees(np.abs(Q[-1, i] - QT[i])).max()), 1) for i in range(8)], "| max axis error (flying arms):", ERR[:, [j for j in range(8) if j not in hands]].max().round(1))
    return Q


if __name__ == "__main__":
    main()
