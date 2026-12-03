"""Checks along the flip and settle paths: spinning discs against every arm (own pod excluded) and the body, arm-arm,
arm-body.  A prop whose disc comes within 5 mm of anything is gated off at that step.
python3 flip5_check.py -> flip5_gate.npz (gate per step and arm for flip, settleA, settleB)"""
import numpy as np, cephalo4 as C, dock_pose as DP


def check(Q, stopped=()):
    K = len(Q); gate = np.ones((K, 8)); dmin = np.full((K, 8), 1e9); aa = 1e9; ab = 1e9
    for k in range(K):
        caps = [C.arm_capsules(i, Q[k, i], np.zeros(3), n=30)[:2] for i in range(8)]
        for i in range(8):
            ab = min(ab, DP.mantle_clear(*caps[i], np.zeros(3), np.eye(3)))
            for j in range(i + 1, 8):
                (P1, r1), (P2, r2) = caps[i], caps[j]; aa = min(aa, (np.linalg.norm(P1[:, None] - P2[None], axis=2) - r1[:, None] - r2[None]).min())
            if i in stopped:
                gate[k, i] = 0; continue
            h, u = DP.hub(i, Q[k, i]); dp = DP.disc_pts(h, u)
            d = DP.mantle_clear(dp, np.zeros(len(dp)), np.zeros(3), np.eye(3))
            for j in range(8):
                P, r = caps[j]
                if j == i:
                    P, r = P[:-8], r[:-8]
                d = min(d, (np.linalg.norm(dp[:, None] - P[None], axis=2) - r[None]).min())
            dmin[k, i] = d; gate[k, i] = 1.0 if d > 0.005 else 0.0
    return gate, dmin, aa, ab


if __name__ == "__main__":
    import sys
    two = len(sys.argv) > 1 and sys.argv[1] == "2"                    # python3 flip5_check.py 2 -> the two-hand settles
    hands = (0, 4) if two else (0,)
    z = np.load("flip5_path.npz"); st = np.load("flip5_settle2.npz" if two else "flip5_settle.npz")
    out = {}
    for name, Q, stp in (("flip", z["Q"], ()), ("settleA", st["A"], hands), ("settleB", st["B"], hands)):     # arm 0 is the hand during the settles (its prop is stopped before they start)
        g, d, aa, ab = check(Q, stp)
        if stp:
            g[:, list(stp)] = 1.0                             # the flight code stops the hand props itself, before the settle
        out[name] = g; out[name + "_disc"] = d
        print(f"{name}: arm-arm {aa*1e3:5.1f} mm, arm-body {ab*1e3:5.1f} mm, disc min per arm {(np.where(d < 1e8, d, np.nan).min(0)*1e3).round(1)}, gated steps {(g == 0).sum(0)}, min props on {int(g.sum(1).min())}")
    np.savez("flip5_gate2.npz" if two else "flip5_gate.npz", **out)
