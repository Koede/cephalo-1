"""Hand-to-hand docking grab, no added parts: arm poses for two fiddlehead hands hooking each other (2026-11-12, v3).

Each clasp is two EXISTING fiddlehead hands (hands.md) crossed at right angles, pad faces together, each crossing the
other 25 mm from its root (the handle point the hand was designed for).  Both cables pull: each tentacle curls around
the other's root section (hook_test.py).  Nothing is added to the arm.
Geometry from hands.py: tentacle root front 32.3 mm behind the connector axis (s = 433.7 mm on the arm), backbone face
44.35 mm below the arm axis, pad face 19 mm further (17 mm segment + 2 mm pads): arm axis 63.9 mm from the mid-plane.
Both drones use the SAME pose in their own frames: the tip section is level and points 45 deg off radial.  With drone B
inverted and turned 45 deg that puts the two tip sections at right angles.  Clasps on arms 0 and 4 of both drones.
Flying arms as in dock_pose.json (drone B's tips turned over so that its props push up).

python3 hook_pose.py -> hook_pose.json
"""
import json, sys
import numpy as np
from scipy.optimize import least_squares
import cephalo4 as C
import scabbard as S
import dock_pose as DP

S_ROOT = 0.4337            # tentacle root front, arc length on the arm
S_X = S_ROOT - 0.025       # crossing point (25 mm along the tentacle)
Z_BACK = 0.04435           # arm axis to the tentacle's backbone face
ZOFF = Z_BACK + 0.019 + 0.0005   # arm axis to the mid-plane (pad faces 1 mm apart)
M_HAND = 0.157
C.M_POD = 0.115 + S.XL["POD_EXTRA"] + M_HAND
POSE = json.load(open("dock_pose.json"))
QFA, QFB = np.radians(POSE["qA"]), np.radians(POSE["qB"])     # flying arms (dock_pose.py): B's tips are turned over so its props push up
SEPS = np.linspace(0.200, S.GAP * 1e-3, 12)
AZ0 = np.radians(22.5)
RH = np.array([np.cos(AZ0), np.sin(AZ0), 0.0]); TH = np.array([-np.sin(AZ0), np.cos(AZ0), 0.0]); ZH = np.array([0, 0, 1.0])
SGN = -1.0                                     # -1: the two winch carriers end up on opposite sides of the crossing (+1: they overlap 11 mm)
DIR = (RH + SGN * TH) / np.sqrt(2)             # tip section direction (own frame)


def frame(q, i=0):
    _, (R, p) = C.arm_fk(i, q)
    return R, p


def residual(q, c, qref, w):
    R, p = frame(q)
    pt = p - (C.SPIGOT - S_X) * R[:, 0]
    return np.concatenate([(pt - c) * 200, (R[:, 0] - DIR) * 20, (R[:, 2] - ZH) * 20, w * (q - qref)])


def capacity(q):
    """Largest force (N) at the crossing point in each direction with the worst servo at 0.6 x stall; hold = worst servo
    load just holding the arm out (prop stopped, hand on), as a fraction of stall."""
    R, p = frame(q)
    pt = p - (C.SPIGOT - S_X) * R[:, 0]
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
    c = r_x * RH + (-sep / 2 + ZOFF) * ZH
    lo, hi = C.LIM.T
    best = None
    for s in ([q0] if q0 is not None else []) + SEEDS:
        sol = least_squares(residual, np.clip(s, lo + 1e-4, hi - 1e-4), bounds=(lo, hi), args=(c, s, 0.25 if s is q0 else 0.03), max_nfev=300)
        r = residual(sol.x, c, sol.x, 0.0)
        if np.linalg.norm(r[:3]) / 200 < 0.003 and np.linalg.norm(r[3:9]) / 20 < 0.06:
            cap = capacity(sol.x); ck = clear(sol.x, sep, discs=False)
            score = min(cap["radial"], cap["tangential"], cap["axial"]) - 3.0 * (np.abs(sol.x) > np.abs(C.LIM).max(1) - 0.03).sum() \
                - 300 * max(0.0, 0.012 - ck["own_tentacle"]) - 300 * max(0.0, 0.085 - ck["crossing_axes"]) - 300 * max(0.0, 0.025 - ck["tentacle_to_partner_arm"]) \
                - 300 * max(0.0, 0.015 - ck["to_body"]) - 300 * max(0.0, 0.03 - ck["to_flying_arm"]) - 300 * max(0.0, 0.02 - ck["hook_to_disc"]) - 300 * max(0.0, 0.02 - ck["tentacle_to_disc"]) - (300 * max(0.0, 0.02 - clear(sol.x, sep)["to_disc"]) if q0 is None else 0.0) - (6.0 * np.abs(sol.x - q0).max() if q0 is not None else 0.0)
            if best is None or score > best[0]:
                best = (score, sol.x)
    return best


def own_tentacle(q):
    """Clearance between the arm and its own unfurled tentacle (a straight strip from the root, 230 mm back)."""
    segs, (R, p) = C.arm_fk(0, q)
    root = p - (C.SPIGOT - S_ROOT) * R[:, 0] - Z_BACK * R[:, 2]
    tl = root[None, :] - np.linspace(0.03, 0.23, 21)[:, None] * R[:, 0][None, :]          # backbone face line
    ss = np.linspace(0.10, S_ROOT - 0.03, 40); P = np.array([C.at_s(segs, s)[0] for s in ss]); r = np.interp(ss, [0, 0.2, C.SPIGOT], [0.027, 0.025, 0.020])
    return float((np.linalg.norm(P[:, None] - tl[None], axis=2) - r[:, None]).min())


def clear(q, sep, discs=True):
    """Clearances (m) of the four clasping arms against the 12 flying arms, their discs, both bodies and each other."""
    RB = DP.RB; PBv = np.array([0, 0, -sep])
    fly, cl = [], []
    for i in range(8):
        for name, bp, bR in (("A", np.zeros(3), np.eye(3)), ("B", PBv, RB)):
            qq = q if i in (0, 4) else (QFA if name == "A" else QFB)
            P, r, _ = C.arm_capsules(i, qq, bp, bR)
            (cl if i in (0, 4) else fly).append((name, i, P, r, DP.hub(i, qq, bp, bR)))
    res = dict(to_flying_arm=1e9, to_disc=1e9, to_body=1e9, crossing_axes=1e9, own_tentacle=own_tentacle(q), hook_to_disc=1e9, tentacle_to_disc=1e9)
    dps = [DP.disc_pts(h2, u2) for _, _, _, _, (h2, u2) in fly]
    for n1, i1, P1, r1, _ in cl:
        res["to_body"] = min(res["to_body"], DP.mantle_clear(P1, r1, np.zeros(3), np.eye(3)), DP.mantle_clear(P1, r1, PBv, RB))
        for n2, i2, P2, r2, (h2, u2) in fly:
            res["to_flying_arm"] = min(res["to_flying_arm"], (np.linalg.norm(P1[:, None] - P2[None], axis=2) - r1[:, None] - r2[None]).min())
            if discs:
                dp = DP.disc_pts(h2, u2)
                res["to_disc"] = min(res["to_disc"], (np.linalg.norm(dp[:, None] - P1[None], axis=2) - r1[None]).min())
        for n2, i2, P2, r2, _ in cl:
            if n1 < n2 and i1 == i2:
                res["crossing_axes"] = min(res["crossing_axes"], np.linalg.norm(P1[:, None] - P2[None], axis=2).min())     # design: 2 x ZOFF = 127.8 mm
    # unfurled tentacles (straight strips, 28 x 17 mm) against the partner's clasp arm and both bodies
    res["tentacle_to_partner_arm"] = 1e9; res["tentacle_to_body"] = 1e9
    for name, bp, bR in (("A", np.zeros(3), np.eye(3)), ("B", PBv, RB)):
        for i in (0, 4):
            _, (R, p) = C.arm_fk(i, q, bp, bR)
            root = p - (C.SPIGOT - S_ROOT) * R[:, 0] - (Z_BACK + 0.0085) * R[:, 2]
            tl = root[None, :] - np.linspace(0.0, 0.23, 24)[:, None] * R[:, 0][None, :]
            xc = root - 0.025 * R[:, 0] - 0.0105 * R[:, 2]                      # crossing point on the mid-plane: the hooked pair of coils stays inside a 55 mm ball around it
            for dp in dps:
                res["hook_to_disc"] = min(res["hook_to_disc"], np.linalg.norm(dp - xc, axis=1).min() - 0.055)
                if sep > 0.19:                                                    # the tentacles are straight only before the hook (plates 200 mm apart)
                    res["tentacle_to_disc"] = min(res["tentacle_to_disc"], (np.linalg.norm(dp[:, None] - tl[None], axis=2) - 0.016).min())
            res["tentacle_to_body"] = min(res["tentacle_to_body"], DP.mantle_clear(tl, np.full(len(tl), 0.016), np.zeros(3), np.eye(3)), DP.mantle_clear(tl, np.full(len(tl), 0.016), PBv, RB))
            for n2, i2, P2, r2, _ in cl:
                if n2 != name and i2 == i:
                    res["tentacle_to_partner_arm"] = min(res["tentacle_to_partner_arm"], (np.linalg.norm(tl[:, None] - P2[None], axis=2) - 0.016 - r2[None]).min())
    return {k: float(v) for k, v in res.items()}


SEEDS = [np.radians(v) * np.array([1, -1, 1, -1, 1, -1, 1, -1]) ** k for k in (0, 1) for v in ([0, 20, 0, 20, 0, 5, 0, 0], [0, 0, 0, 0, 0, 45, 0, 0], [5, 10, -5, 15, 5, 20, 0, 0], [0, 30, 0, 15, 0, 0, 0, 0], [20, 0, 20, 45, -40, 0, 0, 0],
                                 [0, 0, 0, 20, 0, 25, 0, 0], [30, 10, -20, 20, -10, 15, 0, 0], [-20, 10, 40, 20, -20, 15, 0, 0], [0, 15, 30, 15, -30, 15, 0, 0],
                                 [40, 0, -40, 45, 0, 0, 0, 0], [0, -20, 0, 30, 0, 35, 0, 0], [10, 0, 60, 0, -70, 45, 0, 0], [0, 25, 0, 0, 0, 20, 0, 0])]


def sweep(r_x, verbose=False):
    out = dict(R_X=r_x, SGN=SGN, ZOFF=ZOFF, S_X=S_X, S_ROOT=S_ROOT, Z_BACK=Z_BACK, seps=SEPS.tolist(), q=[], clear=[], cap=[])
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
        for r in (0.34, 0.37, 0.40, 0.43, 0.46):
            o = sweep(r)
            print(r, None if o is None else (o["min_clear_mm"], o["min_pull_N"], o["max_hold"]))
    else:
        o = sweep(float(sys.argv[1]) if len(sys.argv) > 1 else 0.40, True)
        json.dump(o, open("hook_pose.json", "w"), indent=1)
        print("min clearances (mm):", o["min_clear_mm"], "| min pull (N):", o["min_pull_N"], "| hold x stall:", o["max_hold"])
