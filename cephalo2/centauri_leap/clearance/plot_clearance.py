#!/usr/bin/env python3
"""Side and front views of the body-side geometry with the rev C legs at chosen instants of the bound (the worst ones
from clearance_<case>.json by default).   python3 plot_clearance.py [case] -> clearance_<case>.png"""
import os, sys, json, re
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import leap_clearance as LC
import mujoco

CASE = sys.argv[1] if len(sys.argv) > 1 else "baseline"
RES = json.load(open(os.path.join(HERE, "clearance_%s.json" % re.sub(r"\W+", "_", CASE))))
COLS = dict(shell="#9aa7b4", trim="#9aa7b4", receiver="#7b8794", frame="#6f7c8a", c2_body="#d9b38c")
body = LC.load_body(); legs = LC.load_legs()
sim, o = LC.rollout(CASE); m, d = sim.m, sim.d
rec = {round(r["t"], 3): r for r in o["rec"]}

# instants: the worst moment against each body part that comes within 30 mm, plus the stand
inst = [(None, "stand (t 0)")]
mov = {}
for r in RES["all"]:
    if r["t_s"] is not None and (r["body_part"] not in mov or r["min_mm"] < mov[r["body_part"]]["min_mm"]): mov[r["body_part"]] = r
for n, r in sorted(mov.items(), key=lambda kv: kv[1]["min_mm"]):
    if r["t_s"] and r["min_mm"] < 30 and all(t is None or abs(r["t_s"] - t) > 0.05 for t, _ in inst):
        inst.append((r["t_s"], f"t {r['t_s']:.3f} s ({r['phase']}): {r['leg']} {r['leg_part']} to {n} {r['min_mm']:.0f} mm"))
_sd = os.path.join(HERE, "shell_depth_%s.json" % re.sub(r"\W+", "_", CASE))
if os.path.exists(_sd):                     # deepest moving-leg entry into the shell
    e = max(json.load(open(_sd))["moving"].items(), key=lambda kv: kv[1]["max_depth_mm"])
    if e[1]["t_s"]: inst.append((e[1]["t_s"], f"t {e[1]['t_s']:.3f} s ({e[1]['phase']}): {e[0]} {e[1]['max_depth_mm']:.1f} mm into the shell"))
inst = sorted(inst[:5], key=lambda it: -1 if it[0] is None else it[0])


def leg_tris(t):
    r = rec[0.0] if t is None else rec[t]
    d.qpos[:] = r["qpos"]; mujoco.mj_kinematics(m, d)
    tid = m.body("torso").id; Rt = LC.quat_R(d.xquat[tid]); pt = d.xpos[tid]
    out = []
    for tag in LC.S.TAGS:
        k = tag[:4]; s = 1.0 if tag.endswith("L") else -1.0
        V, F = legs[(k, "torso")]; out.append((tag, (V * [1, s, 1] + LC.PIV[k] * [1, s, 1])[F]))
        for p in ("upper", "middle", "lower", "hoof"):
            b = m.body("%s_%s" % (tag, p)).id
            Rb = Rt.T @ LC.quat_R(d.xquat[b]); pb = Rt.T @ (d.xpos[b] - pt)
            V, F = legs[(k, p)]; out.append((tag, ((V * [1, s, 1]) @ Rb.T + pb)[F]))
    return out


rng = np.random.default_rng(0)
def body_pts(n, view):
    t = body[n]; P = t.vertices if len(t.vertices) < 40000 else t.vertices[rng.choice(len(t.vertices), 40000, replace=False)]
    return P[:, view]

fig, axes = plt.subplots(len(inst), 2, squeeze=False, figsize=(12, 4.4 * len(inst)), gridspec_kw=dict(width_ratios=[1.75, 1]))
for row, (t, title) in enumerate(inst):
    LT = leg_tris(t)
    for col, (view, lab) in enumerate((([0, 2], "side (x, z), left legs"), ([1, 2], "front (y, z), fore legs"))):
        ax = axes[row, col]
        for n in ("shell", "receiver"):
            T = body[n].vertices[body[n].faces][:, :, view] * 1e3
            ax.add_collection(PolyCollection(T, facecolor=COLS[n], edgecolor="none", alpha=0.06 if n == "shell" else 0.15))
        for n in body:
            if n in ("frame", "shell", "receiver", "trim"): continue
            P = body_pts(n, view); ax.scatter(P[:, 0] * 1e3, P[:, 1] * 1e3, s=0.2, c=COLS.get(n, "#c98a4a" if n.startswith("arm") else "#888"), alpha=0.25, lw=0)
        for tag, T in LT:
            if col == 0 and not tag.endswith("L"): continue
            if col == 1 and not tag.startswith("fore"): continue
            ax.add_collection(PolyCollection(T[:, :, view] * 1e3, facecolor="#2a5fb0" if tag.startswith("fore") else "#2e9e5b", edgecolor="none", alpha=0.5))
        ax.set_aspect("equal"); ax.grid(alpha=0.3); ax.set_xlabel(lab + " mm")
        if col == 0: ax.set_xlim(-450, 750); ax.set_title(title, loc="left", fontsize=10)
        else: ax.set_xlim(-350, 350)
        ax.set_ylim(-80, 1100)
fig.suptitle(f"Centauri-1 bound ({CASE}): rev C legs against the v4 shell, neck receiver, Cephalo-2 and its arms (body frame)", fontsize=12)
fig.tight_layout(); fig.savefig(os.path.join(HERE, "clearance_%s.png" % re.sub(r"\W+", "_", CASE)), dpi=90)
print("saved")
