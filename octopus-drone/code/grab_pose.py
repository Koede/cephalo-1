"""Real hand grab for docking: arm poses for one fiddlehead tentacle wrapping the partner's wrist (2026-11-12).

A fiddlehead tentacle wraps a round bar that lies ACROSS it (fiddlehead-hand.md: the bar is the spiral's core, 25 mm
from the tentacle root).  It cannot wrap a bar that runs alongside it, so the two wrists must cross at a right angle:
  * the HELD arm reaches straight out; its wrist (a dia 32 round grip section) lies radially, level;
  * the GRIPPING arm turns its last 150 mm sideways (j5), level, crossing 48.5 mm above the held wrist; its tentacle
    runs back along the underside of that section, so the held wrist sits under it, 25 mm from the tentacle root.
Each drone grips once and is held once: clasp 1 (azimuth 22.5 deg) drone A's arm 0 grips drone B's arm 0; clasp 2
(202.5 deg) drone B's arm 4 grips drone A's arm 4.  In its own frame every arm is on its own drone's side of the
mid-plane (z = -sep/2 + 24.25 mm), so both drones use the same two poses.

python3 grab_pose.py -> grab_pose.json: joint angles of both roles against plate separation, clearances, pull capacity.
"""
import json
import numpy as np
from scipy.optimize import least_squares
import cephalo4 as C
import scabbard as S
import dock_pose as DP

R_X = 0.49                 # crossing radius (scan 0.40-0.49: the only one where the held arm's last 150 mm can be straight)
ZOFF = 0.02425             # link axis above the mid-plane (own frame): bar r 16 + 1 mm gap + tentacle 15.5 + link r 16 = 48.5 between axes
S_BAR = 0.012              # held: crossing point this far behind the spigot (middle of the grip section)
S_GRIP = 0.037             # gripper: crossing point behind the spigot (tentacle root at 12 mm + 25 mm)
TSIGN = -1.0               # the gripping section points along -tangential (clockwise): keeps the arm off its neighbour's disc
M_HAND = 0.157             # fiddlehead hand on the connector (hands.md)
C.M_POD = 0.115 + S.XL["POD_EXTRA"] + M_HAND
POSE = json.load(open("dock_pose.json"))
QA, QB = np.radians(POSE["qA"]), np.radians(POSE["qB"])
SEPS = np.linspace(0.200, S.GAP * 1e-3, 12)
AZ0 = np.radians(22.5)
STRAIGHT = 6.0             # held arm: keeps j6 and j7 at zero, so its last 150 mm (from j5) is one straight radial section


def frame(q, i=0):
    _, (R, p) = C.arm_fk(i, q)
    return R, p


def target(sep, daz=0.0, dz=0.0, dr=0.0, i=0):
    a = np.radians(22.5 + 45 * i) + daz
    rh = np.array([np.cos(a), np.sin(a), 0.0]); th = np.array([-np.sin(a), np.cos(a), 0.0])
    return (R_X + dr) * rh + np.array([0, 0, -sep / 2 + ZOFF + dz]), rh, th


def residual(q, role, c, rh, th, qref, w=0.05):
    R, p = frame(q)
    if role == "H":
        pt = p - S_BAR * R[:, 0]
        return np.concatenate([(pt - c) * 200, (R[:, 0] - rh) * 20, [(R[2, 2] - 1.0) * 3], w * (q - qref), STRAIGHT * q[6:8]])
    pt = p - S_GRIP * R[:, 0]
    return np.concatenate([(pt - c) * 200, (R[:, 0] - TSIGN * th) * 20, (R[:, 2] - np.array([0, 0, 1.0])) * 20, w * (q - qref)])


def solve(role, sep, q0=None, daz=0.0, dz=0.0, dr=0.0, seeds=None):
    c, rh, th = target(sep, daz, dz, dr)
    lo, hi = C.LIM.T
    best = None
    for s in ([q0] if q0 is not None else seeds):
        sol = least_squares(residual, np.clip(s, lo + 1e-4, hi - 1e-4), bounds=(lo, hi), args=(role, c, rh, th, s, 0.25 if q0 is not None else 0.03), max_nfev=300)
        r = residual(sol.x, role, c, rh, th, sol.x, 0.0)
        err = np.linalg.norm(r[:3]) / 200
        ang = np.linalg.norm(r[3:6]) / 20
        if err < 0.003 and ang < 0.06 and (role == "G" or np.abs(sol.x[6:8]).max() < np.radians(3.0)):
            cap = capacity(sol.x, role)
            score = min(cap["radial"], cap["tangential"], cap["axial"]) - 3.0 * (np.abs(sol.x) > np.abs(C.LIM).max(1) - 0.03).sum()
            if best is None or score > best[0]:
                best = (score, sol.x, err)
    return best


def capacity(q, role, up=np.array([0, 0, 1.0])):
    """Largest force (N) at the crossing point in each direction with the worst servo at 0.6 x stall."""
    R, p = frame(q)
    pt = p - (S_BAR if role == "H" else S_GRIP) * R[:, 0]
    tau0 = C.joint_torques(0, q, np.zeros(3), np.eye(3), np.zeros((1, 3)), pt[None, :], acc=-C.G * up)
    out = dict(hold=float((np.abs(tau0) / C.STALL).max()))
    for name, d in (("radial", np.array([np.cos(AZ0), np.sin(AZ0), 0])), ("tangential", np.array([-np.sin(AZ0), np.cos(AZ0), 0])), ("axial", np.array([0, 0, 1.0]))):
        caps = []
        for sgn in (1, -1):
            t1 = C.joint_torques(0, q, np.zeros(3), np.eye(3), (sgn * d)[None, :], pt[None, :], acc=-C.G * up) - tau0
            with np.errstate(divide="ignore", invalid="ignore"):
                f = np.where(np.abs(t1) > 1e-9, np.maximum((0.6 * C.STALL - np.sign(t1) * tau0) / np.abs(t1), 0), 1e9)
            caps.append(f.min())
        out[name] = float(min(caps))
    return out


def clear(qG, qH, sep):
    """Clearances (m) of the four clasping arms against the 12 flying arms, their discs and both bodies."""
    RB = DP.RB; PBv = np.array([0, 0, -sep])
    role = {("A", 0): qG, ("A", 4): qH, ("B", 0): qH, ("B", 4): qG}
    fly, cl = [], []
    for i in range(8):
        for name, q, bp, bR in (("A", QA, np.zeros(3), np.eye(3)), ("B", QB, PBv, RB)):
            qq = role.get((name, i), q)
            P, r, _ = C.arm_capsules(i, qq, bp, bR)
            (cl if (name, i) in role else fly).append((name, i, P, r, DP.hub(i, qq, bp, bR)))
    res = dict(to_flying_arm=1e9, to_disc=1e9, to_body=1e9, to_other_clasp=1e9, crossing_axes=1e9)
    for n1, i1, P1, r1, _ in cl:
        res["to_body"] = min(res["to_body"], DP.mantle_clear(P1, r1, np.zeros(3), np.eye(3)), DP.mantle_clear(P1, r1, PBv, RB))
        for n2, i2, P2, r2, (h2, u2) in fly:
            res["to_flying_arm"] = min(res["to_flying_arm"], (np.linalg.norm(P1[:, None] - P2[None], axis=2) - r1[:, None] - r2[None]).min())
            dp = DP.disc_pts(h2, u2)
            res["to_disc"] = min(res["to_disc"], (np.linalg.norm(dp[:, None] - P1[None], axis=2) - r1[None]).min())
        for n2, i2, P2, r2, _ in cl:
            if (n1, i1) >= (n2, i2):
                continue
            d = np.linalg.norm(P1[:, None] - P2[None], axis=2)
            if i1 == i2:
                res["crossing_axes"] = min(res["crossing_axes"], d.min())          # centre lines of the two crossed wrists (design: 48.5 mm)
            else:
                res["to_other_clasp"] = min(res["to_other_clasp"], (d - r1[:, None] - r2[None]).min())
    return {k: float(v) for k, v in res.items()}


SEEDS = [np.radians(v) for v in ([0, -20, 0, 0, 0, 90, 0, 0], [0, 20, 0, 0, 0, -90, 0, 0], [5, -15, 5, 0, 5, 100, 0, 0], [-5, -25, 0, -10, 10, 95, 0, 0],
                                 [0, 0, 0, 0, 0, 0, 0, 0], [5, 0, -5, 0, 5, 0, 0, 0], [0, 10, 0, -20, 0, 10, 0, 0], [10, -30, -10, 30, 0, 90, 0, 0],
                                 [0, -30, 0, 60, 0, 60, 0, 0], [0, 30, 0, -60, 0, -60, 0, 0], [0, -10, 0, 20, 0, 80, 0, 0])]


def main():
    out = dict(R_X=R_X, ZOFF=ZOFF, S_BAR=S_BAR, S_GRIP=S_GRIP, TSIGN=TSIGN, seps=SEPS.tolist(), qG=[], qH=[], clear=[], capG=[], capH=[])
    qg = qh = None
    for sep in SEPS:
        g = solve("G", sep, qg, seeds=SEEDS); h = solve("H", sep, qh, seeds=SEEDS)
        if g is None or h is None:
            print(f"sep {sep*1000:.0f}: no solution ({'G' if g is None else ''}{'H' if h is None else ''})"); return
        qg, qh = g[1], h[1]
        ck = clear(qg, qh, sep); cg, ch = capacity(qg, "G"), capacity(qh, "H")
        out["qG"].append(np.degrees(qg).round(2).tolist()); out["qH"].append(np.degrees(qh).round(2).tolist()); out["clear"].append(ck); out["capG"].append(cg); out["capH"].append(ch)
        print(f"sep {sep*1000:4.0f}  G {np.degrees(qg).round(0)}  H {np.degrees(qh).round(0)} | " + " ".join(f"{k[3:9]} {v*1000:4.0f}" for k, v in ck.items()) +
              f" | G hold {cg['hold']:.2f} pull r{cg['radial']:.0f} t{cg['tangential']:.0f} a{cg['axial']:.0f} | H hold {ch['hold']:.2f} pull r{ch['radial']:.0f} t{ch['tangential']:.0f} a{ch['axial']:.0f}")
    out["min_clear_mm"] = {k: round(min(c[k] for c in out["clear"]) * 1000, 1) for k in out["clear"][0]}
    out["min_pull_N"] = {r: {k: round(min(c[k] for c in out["cap" + r]), 1) for k in ("radial", "tangential", "axial")} for r in "GH"}
    out["max_hold"] = {r: round(max(c["hold"] for c in out["cap" + r]), 2) for r in "GH"}
    json.dump(out, open("grab_pose.json", "w"), indent=1)
    print("min clearances (mm):", out["min_clear_mm"], "| min pull (N):", out["min_pull_N"], "| hold x stall:", out["max_hold"])


if __name__ == "__main__":
    main()
