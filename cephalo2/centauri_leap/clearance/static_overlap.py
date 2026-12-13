#!/usr/bin/env python3
"""The rev C body-side leg hardware (sling rocker, cradle, yoke: the 'torso' group of leg_meshes.json, fixed to the
body) against the docked Cephalo-2 (body CAD and the eight arms with hand3) and the neck receiver.  These do not move
in the leap, so one check covers every frame.  Leg-hardware surface points (20 000 per leg) are tested for being inside
each closed Cephalo-2 solid (watertight components only) and inside the receiver (chassis_v3.recv_sdf); depth is the
distance to that solid's surface.   python3 static_overlap.py -> static_overlap.json"""
import os, sys, json, io, contextlib
import numpy as np, trimesh
HERE = os.path.dirname(os.path.abspath(__file__))
OD = os.environ.get("OCTODRONE", "/home/claude/octodrone"); os.environ.setdefault("EQUO_S", "0.75")
sys.path[:0] = [HERE, OD, OD + "/centaur"]
import leap_clearance as LC
with contextlib.redirect_stdout(io.StringIO()):
    import chassis_v3 as C3
body = LC.load_body(); legs = LC.load_legs(); res = {}
for tag in ("foreL", "hindL"):                     # right side mirrors
    k = tag[:4]; V, F = legs[(k, "torso")]
    tm = trimesh.Trimesh(V + LC.PIV[k], F, process=False)
    P = np.vstack([trimesh.sample.sample_surface(tm, 20000, seed=0)[0], tm.vertices])
    out = {}
    sd = np.array([C3.recv_sdf(p) for p in P]); ins = sd < 0
    out["receiver"] = dict(points_inside=int(ins.sum()), max_depth_mm=round(-sd.min() * 1e3, 1) if ins.any() else 0.0,
                           deepest_at_mm=(P[sd.argmin()] * 1e3).round().tolist() if ins.any() else None)
    for n in ["c2_body"] + [f"arm{i}" for i in range(8)]:
        comps = [c for c in body[n].split(only_watertight=False) if c.is_watertight]
        ins = np.zeros(len(P), bool); dep = np.zeros(len(P))
        for c in comps:
            lo, hi = c.bounds; cand = np.all((P >= lo) & (P <= hi), axis=1)
            if not cand.any(): continue
            idx = np.where(cand)[0]; inside = c.contains(P[idx])
            if inside.any():
                ii = idx[inside]; _, dd, _ = trimesh.proximity.closest_point(c, P[ii])
                ins[ii] = True; dep[ii] = np.maximum(dep[ii], dd)
        out[n] = dict(points_inside=int(ins.sum()), max_depth_mm=round(dep.max() * 1e3, 1),
                      deepest_at_mm=(P[dep.argmax()] * 1e3).round().tolist() if ins.any() else None,
                      watertight_parts=f"{len(comps)} of {len(body[n].split(only_watertight=False))}")
    res[tag] = out
json.dump(res, open(os.path.join(HERE, "static_overlap.json"), "w"), indent=1)
print(json.dumps(res, indent=1))
