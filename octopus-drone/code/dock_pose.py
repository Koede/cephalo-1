"""Docked flight pose for two Cephalo-1 drones joined belly to belly (Scabbard dock).

Drone A is upright on top; drone B is inverted underneath, turned 45 deg.  Both sets of arm roots then sit at the same
azimuths, so each drone yaws its arms 11.25 deg the opposite way (j1, limit 30 deg): 16 arms, 22.5 deg apart.  The 16
claw-props fly in two rings with no plan-view overlap: A's 8 on an outer ring above the pair, B's 8 on an inner ring
near the joint plane, thrust axes turned to point up (B's own -z).
python3 dock_pose.py  ->  dock_pose.json   (IK on the rev 4 arm, clearances on FK capsules, static servo loads)
"""
import json, itertools
import numpy as np
from scipy.optimize import least_squares
import cephalo4 as C
import scabbard as S

C.M_POD = 0.115 + S.XL["POD_EXTRA"]
R_DISC = S.XL["R"]
D = C.DEG
RX = np.diag([1.0, -1.0, -1.0])
c45 = np.cos(np.pi / 4)
RB = np.array([[c45, -c45, 0], [c45, c45, 0], [0, 0, 1.0]]) @ RX      # drone B body -> drone A frame
PB = np.array([0, 0, -S.GAP * 1e-3])
YAW = 11.25 * D
SEEDS = [np.radians(s) for s in ([-6.9, 0, -25.8, 0, -57.0, 0, -0.3, 0], [5.6, 0, -63.4, 0, -45.1, 0, 12.9, 0],
                                 [50, 0, 40, 0, -90, 0, -90, 0], [30, 0, -20, 0, -40, 0, -60, 0], [55, 0, 80, 0, -100, 0, -100, 0],
                                 [20, 0, 60, 0, 60, 0, -50, 0], [-20, 0, 70, 0, 70, 0, -30, 0], [10, 0, 45, 0, 45, 0, 0, 0],
                                 [-30, 0, 90, 0, 60, 0, -30, 0], [0, 0, 30, 0, 60, 0, 0, 0])]


def hub(i, q, bp=np.zeros(3), bR=np.eye(3)):
    _, (R, p) = C.arm_fk(i, q, bp, bR)
    return p + R[:, 0] * C.BLADE_OFF, R[:, 0]


def solve(r, z, daz, axis, lim=None):
    """Arm 0 joint angles with the hub at radius r, height z (own body frame), azimuth 22.5 deg + daz, thrust axis
    `axis`, with the lowest static servo load in hover found from the seeds (load is part of the IK residual)."""
    a = np.radians(22.5) + daz
    tgt = np.array([r * np.cos(a), r * np.sin(a), z])
    lo, hi = (C.LIM if lim is None else lim).T
    T = S.docked_flight()["T_each"]
    best = None
    for s in SEEDS:
        s = s.copy(); s[1] = np.clip(daz, lo[1], hi[1])
        def res(q):
            h, u = hub(0, q)
            tau = C.joint_torques(0, q, np.zeros(3), np.eye(3), (T * u)[None, :], h[None, :], acc=-C.G * axis)
            return np.concatenate([(h - tgt) * 200, (u - axis) * 20, tau / C.STALL])
        sol = least_squares(res, np.clip(s, lo + 1e-4, hi - 1e-4), bounds=(lo, hi), max_nfev=600)
        h, u = hub(0, sol.x)
        err = np.linalg.norm(h - tgt), np.degrees(np.arccos(np.clip(u @ axis, -1, 1)))
        if err[0] < 0.004 and err[1] < 2.0:
            cost = load(sol.x, axis)[0]
            if best is None or cost < best[0]:
                best = (cost, sol.x, err)
    return best


def load(q, axis, T=None):
    """Worst static servo load (fraction of stall) hovering: gravity along -axis (in the arm's own body frame) and
    thrust T along the hub axis plus the prop's reaction torque taken as a force pair (ignored: 0.27 N m)."""
    T = S.docked_flight()["T_each"] if T is None else T
    h, u = hub(0, q)
    tau = C.joint_torques(0, q, np.zeros(3), np.eye(3), (T * u)[None, :], h[None, :], acc=-C.G * axis)
    f = np.abs(tau) / C.STALL
    return float(f.max()), int(f.argmax()), tau


def capsules(qA, qB):
    out = []
    for i in range(8):
        P, r, _ = C.arm_capsules(i, qA, np.zeros(3)); out.append(("A", i, P, r, hub(i, qA)))
    for i in range(8):
        P, r, _ = C.arm_capsules(i, qB, PB, RB); out.append(("B", i, P, r, hub(i, qB, PB, RB)))
    return out


def disc_pts(h, u, n=36, rings=(1.0, 0.6, 0.25)):
    a = np.cross(u, [1, 0, 0]); a = a / np.linalg.norm(a) if np.linalg.norm(a) > 0.1 else np.array([0, 1.0, 0]); b = np.cross(u, a)
    th = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.vstack([h + R_DISC * f * (np.outer(np.cos(th), a) + np.outer(np.sin(th), b)) for f in rings])


def mantle_clear(P, r, bp, bR):
    """Arm points against a body's mantle with turret (revolved profile) and its plate / hub."""
    q = (P - bp) @ bR
    prof = S.mantle_profile(True) * 1e-3
    rr = np.hypot(q[:, 0], q[:, 1]); zz = q[:, 2]
    d = np.full(len(P), 1e9)
    pts = np.vstack([prof, [[0.125, 0.0], [0.080, 0.0], [0.080, -0.034], [0.0, -0.034]]])
    for (r0, z0), (r1, z1) in zip(pts[:-1], pts[1:]):
        ax, az = r1 - r0, z1 - z0
        tt = np.clip(((rr - r0) * ax + (zz - z0) * az) / (ax * ax + az * az + 1e-12), 0, 1)
        d = np.minimum(d, np.hypot(rr - r0 - tt * ax, zz - z0 - tt * az))
    return (d - r).min()


def check(qA, qB):
    caps = capsules(qA, qB)
    res = dict(arm_arm=1e9, arm_body=1e9, disc_arm=1e9, disc_disc_plan=1e9, disc_body=1e9)
    for (n1, i1, P1, r1, h1), (n2, i2, P2, r2, h2) in itertools.combinations(caps, 2):
        d = np.linalg.norm(P1[:, None, :] - P2[None, :, :], axis=2) - r1[:, None] - r2[None, :]
        res["arm_arm"] = min(res["arm_arm"], d.min())
        res["disc_disc_plan"] = min(res["disc_disc_plan"], np.linalg.norm(h1[0][:2] - h2[0][:2]) - 2 * R_DISC)
    for n1, i1, P1, r1, (h1, u1) in caps:
        res["arm_body"] = min(res["arm_body"], mantle_clear(P1, r1, np.zeros(3), np.eye(3)), mantle_clear(P1, r1, PB, RB))
        dp = disc_pts(h1, u1)
        res["disc_body"] = min(res["disc_body"], mantle_clear(dp, np.zeros(len(dp)), np.zeros(3), np.eye(3)), mantle_clear(dp, np.zeros(len(dp)), PB, RB))
        for n2, i2, P2, r2, _ in caps:
            if (n1, i1) == (n2, i2):
                P2, r2 = P2[:-6], r2[:-6]                    # own arm: skip the pod region next to the hub
            d = np.linalg.norm(dp[:, None, :] - P2[None, :, :], axis=2) - r2[None, :]
            res["disc_arm"] = min(res["disc_arm"], d.min())
    return {k: float(v) for k, v in res.items()}


def lens(d, R=R_DISC):
    """Overlap area of two discs of radius R whose centres are d apart (plan view), as a fraction of one disc."""
    if d >= 2 * R:
        return 0.0
    return (2 * R * R * np.arccos(d / (2 * R)) - d / 2 * np.sqrt(4 * R * R - d * d)) / (np.pi * R * R)


def main():
    up = np.array([0, 0, 1.0])
    cand = []
    for rA, zA in itertools.product((0.36, 0.38, 0.40), (0.14, 0.22)):
        a = solve(rA, zA, +YAW, up)
        if a is None:
            continue
        for rB, zB in itertools.product((0.28, 0.30), (-0.08, -0.04, 0.0)):
            b = solve(rB, zB, +YAW, -up)       # B's +daz in its own frame is -daz in A's frame (B is mirrored)
            if b is None:
                continue
            ck = check(a[1], b[1])
            hA, hB = hub(0, a[1])[0], hub(0, b[1], PB, RB)[0]
            dz = min(abs(hub(i, a[1])[0][2] - hub(j, b[1], PB, RB)[0][2]) for i in range(8) for j in range(8))
            ok = ck["arm_arm"] > 0.012 and ck["arm_body"] > 0.010 and ck["disc_arm"] > 0.015 and ck["disc_body"] > 0.015 and \
                (ck["disc_disc_plan"] > 0.0 or dz > 0.10)
            la = np.abs(load(a[1], up)[2]) / C.RATED; lb = np.abs(load(b[1], -up)[2]) / C.RATED
            cand.append((max(la.max(), lb.max()), ok, (rA, zA, rB, zB), a, b, ck, dz))
            print(f"A r {rA:.2f} z {zA:.2f} x rated {la.max():.2f} | B r {rB:.2f} z {zB:+.2f} x rated {lb.max():.2f} | " +
                  " ".join(f"{k} {v*1000:5.0f}" for k, v in ck.items()) + f" dz {dz*1000:4.0f}" + ("  OK" if ok else ""))
    good = [c for c in cand if c[1]]
    if not good:
        print("no pose passes every clearance"); return
    best = min(good, key=lambda c: c[0] - 2.0 * min(c[5]["disc_disc_plan"], 0.0))
    cost, ok, (rA, zA, rB, zB), a, b, ck, dz = best
    la, lb = load(a[1], up), load(b[1], -up)
    ov = lens(ck["disc_disc_plan"] + 2 * R_DISC)
    out = dict(rA=rA, zA=zA, rB=rB, zB=zB, qA=np.degrees(a[1]).round(2).tolist(), qB=np.degrees(b[1]).round(2).tolist(),
               loadA_stall=la[0], loadA_joint=la[1], loadA_rated=float((np.abs(la[2]) / C.RATED).max()),
               loadB_stall=lb[0], loadB_joint=lb[1], loadB_rated=float((np.abs(lb[2]) / C.RATED).max()),
               clear_mm={k: round(v * 1000, 1) for k, v in ck.items()}, ring_dz_mm=round(dz * 1000, 1),
               plan_overlap_each_pair=ov, plan_overlap_of_B_disc=2 * ov,
               hubsA=[hub(i, a[1])[0].tolist() for i in range(8)], hubsB=[hub(i, b[1], PB, RB)[0].tolist() for i in range(8)],
               T_each=S.docked_flight()["T_each"])
    json.dump(out, open("dock_pose.json", "w"), indent=1)
    print("\nchosen:", json.dumps({k: v for k, v in out.items() if not k.startswith("hubs")}, indent=1))


if __name__ == "__main__":
    main()
