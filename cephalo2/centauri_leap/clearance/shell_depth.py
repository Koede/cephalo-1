#!/usr/bin/env python3
"""How deep the moving rev C leg parts go into the chassis v4 shell, and when.  The shell is the C4.shell_points()
grid (44 sections x 48 points, superellipse sections along x); a leg-mesh vertex is inside when it lies inside the
(y, z) section polygon interpolated at its x.  Depth = distance to that polygon's edge (a lower bound on the true
3D depth, exact for a shell wall parallel to x).  Also the static body-side leg hardware (rocker, cradle, yoke).

    python3 shell_depth.py [case] -> shell_depth_<case>.json"""
import os, sys, json, re, io, contextlib
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
OD = os.environ.get("OCTODRONE", "/home/claude/octodrone"); os.environ.setdefault("EQUO_S", "0.75")
sys.path[:0] = [HERE, OD, OD + "/centaur"]
from matplotlib.path import Path
import leap_clearance as LC
import mujoco
with contextlib.redirect_stdout(io.StringIO()):
    import chassis_v4 as C4
SH = C4.shell_points()                                # (NX, NA + 1, 3)
XS = SH[:, :-1, 0].mean(1)


def depth(P):
    """penetration (m, >0 inside) of points P (n, 3) into the shell; 0 outside"""
    out = np.zeros(len(P))
    i = np.clip(np.searchsorted(XS, P[:, 0]), 1, len(XS) - 1)
    for j in np.unique(i):
        sel = np.where(i == j)[0]
        w = np.clip((P[sel, 0] - XS[j - 1]) / (XS[j] - XS[j - 1]), 0, 1)
        inr = (P[sel, 0] >= XS[0]) & (P[sel, 0] <= XS[-1])
        poly = SH[j - 1, :-1, 1:] * (1 - w.mean()) + SH[j, :-1, 1:] * w.mean()
        q = P[sel][:, 1:]; ins = Path(poly).contains_points(q) & inr
        if not ins.any(): continue
        a, b = poly, np.roll(poly, -1, 0)
        for k in np.where(ins)[0]:
            t = np.clip(np.einsum("ij,ij->i", q[k] - a, b - a) / np.einsum("ij,ij->i", b - a, b - a), 0, 1)
            out[sel[k]] = np.min(np.linalg.norm(a + t[:, None] * (b - a) - q[k], axis=1))
    return out


def main(case="baseline"):
    legs = LC.load_legs(); sim, o = LC.rollout(case); m, d = sim.m, sim.d
    res = dict(case=case, static={}, moving={})
    for tag in LC.S.TAGS:
        k = tag[:4]; s = 1.0 if tag.endswith("L") else -1.0
        V, _ = legs[(k, "torso")]; P = V * [1, s, 1] + LC.PIV[k] * [1, s, 1]; dp = depth(P)
        res["static"][tag] = dict(max_depth_mm=round(dp.max() * 1e3, 1), deepest_at_mm=(P[dp.argmax()] * 1e3).round().tolist(),
                                  vertices_inside_pct=round(100 * (dp > 0).mean(), 1))
    tid = m.body("torso").id
    for r in o["rec"][::2]:                                            # 2 ms
        d.qpos[:] = r["qpos"]; mujoco.mj_kinematics(m, d)
        Rt = LC.quat_R(d.xquat[tid]); pt = d.xpos[tid]
        for tag in ("foreL", "hindL"):                                 # the pair mirrors (same commands, symmetric shell)
            k = tag[:4]
            for p in ("upper", "middle", "lower", "hoof"):
                b = m.body("%s_%s" % (tag, p)).id; Rb = Rt.T @ LC.quat_R(d.xquat[b]); pb = Rt.T @ (d.xpos[b] - pt)
                V, _ = legs[(k, p)]; P = V @ Rb.T + pb; dp = depth(P)
                e = res["moving"].setdefault(f"{k} {p}", dict(max_depth_mm=0.0, t_s=None, at_mm=None, phase=None, inside_ms=0))
                if dp.max() > 0: e["inside_ms"] += 2
                if dp.max() * 1e3 > e["max_depth_mm"]:
                    e.update(max_depth_mm=round(dp.max() * 1e3, 1), t_s=round(r["t"], 3), at_mm=(P[dp.argmax()] * 1e3).round().tolist(),
                             phase="%s/%s" % (r["ph"]["fore"], r["ph"]["hind"]))
    json.dump(res, open(os.path.join(HERE, "shell_depth_%s.json" % re.sub(r"\W+", "_", case)), "w"), indent=1)
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "baseline")
