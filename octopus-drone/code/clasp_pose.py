"""Hand-clasp docking: poses of the two clasping arms of each drone (Forest's idea, 2026-11-12).

Two opposite arms of each drone (arms 0 and 4) stop their claw-props, reach into the gap between the bellies and take
hold of the partner's arm.  The grip is wrist to wrist (the acrobat's catch): each hand wraps the other arm's tip
section, a round bar of the size the hand-prop grasp bench was run on, so the two tip sections lie side by side,
45 mm apart, pointing opposite ways.  The arms then pull the bodies together and turn them to the 45 deg docking
offset.  Both drones use the same joint angles in their own frames (B is A mirrored).

python3 clasp_pose.py  ->  clasp_pose.json
  * q(sep): arm 0 joint angles for plate separations 200 .. 68 mm (hub at r 0.48 m, 33 mm past the mid-plane, tip
    axis along the body's -z)
  * clearances of the 4 clasping arms against the 12 flying arms and their discs, both bodies, at every separation
  * how hard a hand can pull before its worst servo reaches 0.6 x stall (the clutches slip at 0.9)
"""
import json, itertools
import numpy as np
from scipy.optimize import least_squares
import cephalo4 as C
import scabbard as S
import dock_pose as DP

R_C = 0.48                  # clasp radius: the arm reaches straight out and turns its last pitch joint down (scan 0.36-0.48: the only clean pose)
PAST = 0.033                # each hub passes the mid-plane by this much (hand on the partner's wrist)
SIDE = 0.045                # the two tip sections lie this far apart, side by side
DAZ = np.arcsin(SIDE / 2 / R_C)
CLASP = (0, 4)
POSE = json.load(open("dock_pose.json"))
QA, QB = np.radians(POSE["qA"]), np.radians(POSE["qB"])
DOWN = np.array([0, 0, -1.0])
SEPS = np.linspace(0.200, S.GAP * 1e-3, 12)


def solve(sep, q0, seeds):
    """Arm 0 at plate separation sep.  With q0 (the previous separation) the solution stays close to it; without,
    every seed is tried and the pose whose weakest pull direction is strongest is kept."""
    a = np.radians(22.5) + DAZ
    tgt = np.array([R_C * np.cos(a), R_C * np.sin(a), -sep / 2 - PAST])
    lo, hi = C.LIM.T
    best = None
    for s in ([q0] if q0 is not None else seeds):
        def res(q):
            h, u = DP.hub(0, q)
            tau = C.joint_torques(0, q, np.zeros(3), np.eye(3), np.zeros((1, 3)), h[None, :])
            return np.concatenate([(h - tgt) * 200, (u - DOWN) * 20, 0.6 * tau / C.STALL, (0.25 if q0 is not None else 0.03) * (q - s)])
        sol = least_squares(res, np.clip(s, lo + 1e-4, hi - 1e-4), bounds=(lo, hi), max_nfev=500)
        h, u = DP.hub(0, sol.x)
        e = np.linalg.norm(h - tgt), np.degrees(np.arccos(np.clip(u @ DOWN, -1, 1)))
        if e[0] < 0.004 and e[1] < 3.0:
            cap = capacity(sol.x, np.array([0, 0, 1.0]))
            score = min(cap["radial"], cap["tangential"], cap["axial"]) - 3.0 * (np.abs(sol.x) > np.abs(C.LIM).max(1) - 0.03).sum()
            if best is None or score > best[0]:
                best = (score, sol.x, e)
    return best


def capacity(q, up):
    """Largest hand force (N) in each direction with the worst servo at 0.6 x stall; `up` = which way is up in the
    arm's own body frame (+z for drone A, -z for drone B)."""
    h, u = DP.hub(0, q)
    tau0 = C.joint_torques(0, q, np.zeros(3), np.eye(3), np.zeros((1, 3)), h[None, :], acc=-C.G * up)
    a = np.radians(22.5) + DAZ
    dirs = dict(radial=np.array([np.cos(a), np.sin(a), 0]), tangential=np.array([-np.sin(a), np.cos(a), 0]), axial=np.array([0, 0, 1.0]))
    out = dict(gravity_only=float((np.abs(tau0) / C.STALL).max()))
    for name, d in dirs.items():
        caps = []
        for sgn in (1, -1):
            t1 = C.joint_torques(0, q, np.zeros(3), np.eye(3), (sgn * d)[None, :], h[None, :], acc=-C.G * up) - tau0
            with np.errstate(divide="ignore", invalid="ignore"):
                f = np.where(np.abs(t1) > 1e-9, np.maximum((0.6 * C.STALL - np.sign(t1) * tau0) / np.abs(t1), 0), 1e9)
            caps.append(f.min())
        out[name] = float(min(caps))
    return out


def clear(qc, sep):
    """Clearances (m) of the 4 clasping arms at plate separation sep against everything else."""
    RB = DP.RB; PBv = np.array([0, 0, -sep])
    fly, cl = [], []
    for i in range(8):
        for name, q, bp, bR in (("A", QA, np.zeros(3), np.eye(3)), ("B", QB, PBv, RB)):
            qq = qc if i in CLASP else q
            P, r, _ = C.arm_capsules(i, qq, bp, bR)
            (cl if i in CLASP else fly).append((name, i, P, r, DP.hub(i, qq, bp, bR)))
    res = dict(clasp_to_flying_arm=1e9, clasp_to_disc=1e9, clasp_to_body=1e9, clasp_to_other_clasp_pair=1e9, partner_wrist_gap=1e9)
    for n1, i1, P1, r1, _ in cl:
        res["clasp_to_body"] = min(res["clasp_to_body"], DP.mantle_clear(P1, r1, np.zeros(3), np.eye(3)), DP.mantle_clear(P1, r1, PBv, RB))
        for n2, i2, P2, r2, (h2, u2) in fly:
            d = np.linalg.norm(P1[:, None] - P2[None], axis=2) - r1[:, None] - r2[None]
            res["clasp_to_flying_arm"] = min(res["clasp_to_flying_arm"], d.min())
            dp = DP.disc_pts(h2, u2)
            res["clasp_to_disc"] = min(res["clasp_to_disc"], (np.linalg.norm(dp[:, None] - P1[None], axis=2) - r1[None]).min())
        for n2, i2, P2, r2, _ in cl:
            if (n1, i1) >= (n2, i2):
                continue
            d = (np.linalg.norm(P1[:, None] - P2[None], axis=2) - r1[:, None] - r2[None]).min()
            if i1 == i2:
                res["partner_wrist_gap"] = min(res["partner_wrist_gap"], d)          # the two arms of one clasp: side by side, touching at the grip
            else:
                res["clasp_to_other_clasp_pair"] = min(res["clasp_to_other_clasp_pair"], d)
    return {k: float(v) for k, v in res.items()}


def main():
    seeds = [np.radians(v) for v in ([-20, 4, 30, 0, 40, 0, 40, 0], [0, 4, 0, 0, 45, 0, 45, 0], [-40, 4, 40, 0, 45, 0, 45, 0], [20, 4, -30, 0, 50, 0, 50, 0],
                                     [-30, 4, 60, 0, 60, 0, 0, 0], [10, 4, 20, 0, 30, 0, 30, 0], [-10, 4, 10, 0, 20, 0, 70, 0], [-30, 4, 20, 0, 50, 0, 50, 0])] + [QB] + DP.SEEDS
    out = dict(R_C=R_C, PAST=PAST, SIDE=SIDE, seps=SEPS.tolist(), q=[], clear=[], capA=[], capB=[], err=[])
    q0 = None
    for sep in SEPS:
        b = solve(sep, q0, seeds)
        if b is None:
            print(f"sep {sep*1000:.0f} mm: no solution"); return
        q0 = b[1]
        ck = clear(q0, sep); ca = capacity(q0, np.array([0, 0, 1.0])); cb = capacity(q0, np.array([0, 0, -1.0]))
        out["q"].append(np.degrees(q0).round(2).tolist()); out["clear"].append(ck); out["capA"].append(ca); out["capB"].append(cb); out["err"].append([float(b[2][0]), float(b[2][1])])
        print(f"sep {sep*1000:4.0f} mm  q {np.degrees(q0).round(0)}  clear(mm) " + " ".join(f"{k.split('_to_')[-1][:12]} {v*1000:5.0f}" for k, v in ck.items()) +
              f" | hold x stall A {ca['gravity_only']:.2f} B {cb['gravity_only']:.2f} | pull N A r{ca['radial']:.0f} t{ca['tangential']:.0f} a{ca['axial']:.0f}  B r{cb['radial']:.0f} t{cb['tangential']:.0f} a{cb['axial']:.0f}")
    # joint travel from the flight pose to the first clasp pose
    out["reach_travel_deg_A"] = float(np.abs(np.degrees(QA) - np.array(out["q"][0])).max()); out["reach_travel_deg_B"] = float(np.abs(np.degrees(QB) - np.array(out["q"][0])).max())
    out["min_clear_mm"] = {k: round(min(c[k] for c in out["clear"]) * 1000, 1) for k in out["clear"][0]}
    out["min_pull_N"] = {k: round(min(min(c[k] for c in out["capA"]), min(c[k] for c in out["capB"])), 1) for k in ("radial", "tangential", "axial")}
    m = S.robot_mass()[0]
    out["six_prop_hover_N"] = m * C.G / 6; out["six_prop_frac"] = m * C.G / 6 / S.XL["T_MAX"]
    json.dump(out, open("clasp_pose.json", "w"), indent=1)
    print("min clearances (mm):", out["min_clear_mm"], "| min pull (N):", out["min_pull_N"], f"| 6-prop hover {out['six_prop_hover_N']:.1f} N = {100*out['six_prop_frac']:.0f} %",
          f"| reach travel A {out['reach_travel_deg_A']:.0f} deg, B {out['reach_travel_deg_B']:.0f} deg")


if __name__ == "__main__":
    main()
