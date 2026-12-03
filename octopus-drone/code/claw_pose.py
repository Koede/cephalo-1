"""Claw-to-claw docking clasp: arm poses (2026-11-12, v4).

Each clasp is the two EXISTING claw-props of arms 0 (and 4) of the two drones, props stopped, pointing at each other on
one vertical axis: each claw's three fingers fold round the other's motor head, finger between finger (claw_test.py).
The rotor is indexed 60 deg by its own motor, so the arm's roll about the tip axis is free.
Both drones use the same pose in their own frames: tip section pointing at the mid-plane (own -z), hub mid-plane
13.5 mm from it when clasped (27 mm between the two hubs: the palm towers touch).
Flying arms as in dock_pose.json.

python3 claw_pose.py [R_X | scan] -> claw_pose.json
"""
import json, sys
import numpy as np
from scipy.optimize import least_squares
import cephalo4 as C
import scabbard as S
import dock_pose as DP

G_C = 0.027                # hub mid-plane to hub mid-plane, clasped (palm towers touching: 2 x 10.4 mm x 1.25 + margin)
R_FIST = 0.065             # the two closed claws stay inside a ball of this radius round the mid-point (fingers 95 mm long, folded)
C.M_POD = 0.115 + S.XL["POD_EXTRA"]
POSE = json.load(open("dock_pose.json"))
QFA, QFB = np.radians(POSE["qA"]), np.radians(POSE["qB"])     # flying arms (dock_pose.py): B's tips are turned over so its props push up
SEPS = np.linspace(0.200, S.GAP * 1e-3, 12)
AZ0 = np.radians(22.5)
RH = np.array([np.cos(AZ0), np.sin(AZ0), 0.0]); TH = np.array([-np.sin(AZ0), np.cos(AZ0), 0.0]); ZH = np.array([0, 0, 1.0])


def frame(q, i=0):
    _, (R, p) = C.arm_fk(i, q)
    return R, p


def hub(q):
    R, p = frame(q)
    return p + C.BLADE_OFF * R[:, 0], R


def residual(q, c, qref, w):
    h, R = hub(q)
    return np.concatenate([(h - c) * 200, (R[:, 0] + ZH) * 20, w * (q - qref)])


def capacity(q):
    """Largest force (N) at the hub in each direction with the worst servo at 0.6 x stall; hold = worst servo
    load just holding the arm out (prop stopped, hand on), as a fraction of stall."""
    pt, R = hub(q)
    tau0 = C.joint_torques(0, q, np.zeros(3), np.eye(3), np.zeros((1, 3)), pt[None, :], acc=-C.G * ZH)
    out = dict(hold=float((np.abs(tau0) / C.STALL).max()))
    for name, d in (("radial", RH), ("tangential", TH), ("axial", ZH)):
        caps = []
        for sgn in (1, -1):
            t1 = C.joint_torques(0, q, np.zeros(3), np.eye(3), (sgn * d)[None, :], pt[None, :], acc=-C.G * ZH) - tau0
            with np.errstate(divide="ignore", invalid="ignore"):
                f = np.where(np.abs(t1) > 1e-9, np.maximum((0.6 * C.STALL - np.sign(t1) * tau0) / np.abs(t1), 0), 1e9)
            caps.append(f.min())
        out[name] = float(min(caps))
    return out


def solve(r_x, sep, q0=None):
    c = r_x * RH + (-sep / 2 + G_C / 2) * ZH
    lo, hi = C.LIM.T
    best = None
    for s in ([q0] if q0 is not None else []) + SEEDS:
        sol = least_squares(residual, np.clip(s, lo + 1e-4, hi - 1e-4), bounds=(lo, hi), args=(c, s, 0.25 if s is q0 else 0.03), max_nfev=300)
        r = residual(sol.x, c, sol.x, 0.0)
        if np.linalg.norm(r[:3]) / 200 < 0.003 and np.linalg.norm(r[3:6]) / 20 < 0.06:
            cap = capacity(sol.x); ck = clear(sol.x, sep)
            score = min(cap["radial"], cap["tangential"], cap["axial"]) - 3.0 * (np.abs(sol.x) > np.abs(C.LIM).max(1) - 0.03).sum() \
                - 300 * max(0.0, 0.015 - ck["to_body"]) - 300 * max(0.0, 0.03 - ck["to_flying_arm"]) - 300 * max(0.0, 0.02 - ck["to_disc"]) \
                - 300 * max(0.0, 0.02 - ck["fist_to_disc"]) - 300 * max(0.0, 0.015 - ck["fist_to_arm"]) - (6.0 * np.abs(sol.x - q0).max() if q0 is not None else 0.0)
            if best is None or score > best[0]:
                best = (score, sol.x)
    return best


def clear(q, sep):
    """Clearances (m) of the four clasping arms and the two closed fists against the 12 flying arms, their discs and both bodies."""
    RB = DP.RB; PBv = np.array([0, 0, -sep])
    fly, cl = [], []
    for i in range(8):
        for name, bp, bR in (("A", np.zeros(3), np.eye(3)), ("B", PBv, RB)):
            qq = q if i in (0, 4) else (QFA if name == "A" else QFB)
            P, r, _ = C.arm_capsules(i, qq, bp, bR)
            (cl if i in (0, 4) else fly).append((name, i, P, r, DP.hub(i, qq, bp, bR)))
    res = dict(to_flying_arm=1e9, to_disc=1e9, to_body=1e9, fist_to_disc=1e9, fist_to_arm=1e9, fist_to_body=1e9)
    for n1, i1, P1, r1, (h1, u1) in cl:
        res["to_body"] = min(res["to_body"], DP.mantle_clear(P1, r1, np.zeros(3), np.eye(3)), DP.mantle_clear(P1, r1, PBv, RB))
        fc = (h1 + 0.5 * G_C * u1)[None, :]                         # mid-point of the clasp
        res["fist_to_body"] = min(res["fist_to_body"], DP.mantle_clear(fc, np.array([R_FIST]), np.zeros(3), np.eye(3)), DP.mantle_clear(fc, np.array([R_FIST]), PBv, RB))
        for n2, i2, P2, r2, (h2, u2) in fly:
            res["to_flying_arm"] = min(res["to_flying_arm"], (np.linalg.norm(P1[:, None] - P2[None], axis=2) - r1[:, None] - r2[None]).min())
            res["fist_to_arm"] = min(res["fist_to_arm"], (np.linalg.norm(P2 - fc, axis=1) - r2).min() - R_FIST)
            dp = DP.disc_pts(h2, u2)
            res["to_disc"] = min(res["to_disc"], (np.linalg.norm(dp[:, None] - P1[None], axis=2) - r1[None]).min())
            res["fist_to_disc"] = min(res["fist_to_disc"], np.linalg.norm(dp - fc, axis=1).min() - R_FIST)
    return {k: float(v) for k, v in res.items()}


SEEDS = [np.radians(v) for v in ([0, 0, 45, 0, 45, 0, 0, 0], [30, 0, 30, 0, 30, 0, 0, 0], [-30, 0, 60, 0, 60, 0, 0, 0], [50, 0, -40, 0, 80, 0, 0, 0], [0, 0, 0, 0, 90, 0, 0, 0],
                                 [-40, 0, 40, 0, 40, 0, 50, 0], [40, 0, -60, 0, 60, 0, 50, 0], [-59, 0, 100, 0, 49, 0, 0, 0], [20, 0, 70, 0, -60, 0, 60, 0], [55, 0, -100, 0, 100, 0, 35, 0],
                                 [0, 20, 45, 20, 45, 0, 0, 0], [0, -20, 45, -20, 45, 0, 0, 0], [-20, 0, -40, 0, 100, 0, 50, 0])]


def sweep(r_x, verbose=False):
    out = dict(R_X=r_x, G_C=G_C, seps=SEPS.tolist(), q=[], clear=[], cap=[])
    q = None
    for sep in SEPS:
        g = solve(r_x, sep, q)
        if g is None:
            return None
        q = g[1]; ck = clear(q, sep); cp = capacity(q)
        out["q"].append(np.degrees(q).round(2).tolist()); out["clear"].append(ck); out["cap"].append(cp)
        if verbose:
            print(f"sep {sep*1000:4.0f} q {np.degrees(q).round(0)} | " + " ".join(f"{k[:9]} {v*1000:4.0f}" for k, v in ck.items()) + f" | hold {cp['hold']:.2f} pull r{cp['radial']:.1f} t{cp['tangential']:.1f} a{cp['axial']:.1f}")
    out["min_clear_mm"] = {k: round(min(c[k] for c in out["clear"]) * 1000, 1) for k in out["clear"][0]}
    out["min_pull_N"] = {k: round(min(c[k] for c in out["cap"]), 1) for k in ("radial", "tangential", "axial")}
    out["max_hold"] = round(max(c["hold"] for c in out["cap"]), 2)
    return out


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "scan":
        for r in (0.26, 0.30, 0.34, 0.38, 0.42):
            o = sweep(r)
            print(r, None if o is None else (o["min_clear_mm"], o["min_pull_N"], o["max_hold"]))
    else:
        o = sweep(float(sys.argv[1]) if len(sys.argv) > 1 else 0.34, True)
        json.dump(o, open("claw_pose.json", "w"), indent=1)
        print("min clearances (mm):", o["min_clear_mm"], "| min pull (N):", o["min_pull_N"], "| hold x stall:", o["max_hold"])
