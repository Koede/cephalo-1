"""Step 1: geometry of the up-bend leg on the rev 6.1 CAD.  Writes results/s1_geometry.json.   python3 s1_geometry.py   (about 3 min)

Questions answered from the posed CAD solids (pins, canted exit hinge, real stops), not by hand:
 a) which way does the knuckle curl turn, relative to the body, in the stowed, propeller and leg poses (headings of every segment chord)?
 b) for every root swing and every curl the knuckles can hold, how low does the arm get, and where is the foot?  (native curl: relative heading 12 .. -0.5 deg per knuckle)
 c) the same with the curl turned the other way (relative heading down to -12 deg): not possible with the rev 6 knuckles (back stop -0.5 deg), computed to see what it would take;
 d) the stance numbers, the relief volume the reverse bend needs, and the path of every segment against the real rev 6 body solids, the floor and the other arms.
"""
import os, sys, json, math, time
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import manifold3d as mf
import legs_lib as L

OUT = os.path.join(HERE, "results"); os.makedirs(OUT, exist_ok=True)
t0 = time.time()
res = {}
G = L.GRP


def r3(x, n=1):
    return None if x is None else round(float(x), n)


# ------------------------------------------------------------------ a) sign of the curl, from the CAD frames
sign = {}
for g in "AB":
    P = L.Pa(g); root = G[g]["root"]
    for name, mode in (("stowed", "ball"), ("propeller", "propeller"), ("leg", "leg")):
        d = list(L.J0.deltas(mode, P)); pts, hd = L.centerline(g, d)
        free = list(range(root, P["n_seg"]))
        rel = [round(hd[i + 1] - hd[i], 1) for i in range(root, P["n_seg"] - 1)]
        sign[f"{g}_{name}"] = dict(delta=[r3(x, 2) for x in d], heading_free_segments=[r3(hd[i]) for i in free], relative_heading=rel,
                                   joint_x=[r3(p[0]) for p in pts], joint_z=[r3(p[2]) for p in pts])
# knuckle limits from the CAD (rev6_joints.J): groove ends
sign["knuckle_range_delta_deg"] = dict(dmin=-(L.SEG + L.J0.J["stop_deg"]), dmax=2 * L.J0.J["relief_deg"] + L.J0.J["stop_deg"], note="CAD groove ends of the knuckle back stop; delta 0 = stowed curl = end faces seated")
res["sign"] = sign

# ------------------------------------------------------------------ b) and c) sweeps: root swing x curl
body_parts, eye = L.J0.body(L.C.P)
BODY = list(body_parts.values()) + [eye]
print("body built", round(time.time() - t0), "s", flush=True)


def body_overlap(g, ms):
    k = 0 if g == "A" else 1
    return float(sum((L.place(m, k) ^ b).volume() for m in ms for b in BODY))


def free_posed(g, d):
    root = G[g]["root"]; return L.posed(g, d, only=list(range(root, L.Pa(g)["n_seg"])))


swings = list(range(10, -181, -5))
curls = [12.0, 9.0, 6.0, 3.0, 0.0, -0.5]
sweep = {}
for g in "AB":
    tab = {}
    for r in curls + [-6.0, -12.0]:
        rows = []
        for x in swings:
            d = L.deltas(g, float(x), r); ms = L.posed(g, d); V = np.concatenate([L.verts(m) for m in ms])
            pts, hd = L.centerline(g, d)
            rows.append(dict(swing=x, zmin=r3(V[:, 2].min()), rmax=r3(np.hypot(V[:, 0], V[:, 1]).max()), h0=r3(hd[G[g]["root"]]), tip_z=r3(pts[-1][2]), tip_x=r3(pts[-1][0])))
        tab[str(r)] = rows
    sweep[g] = tab
res["sweep"] = sweep
print("sweeps done", round(time.time() - t0), "s", flush=True)

# root swings that put the lowest point at the floor line of the rev 6.1 stance (z = -210.15), per curl
roots = {}
for g in "AB":
    roots[g] = {}
    for r in (12.0, 9.0, 6.0, 3.0, 0.0, -0.5, -3.0, -6.0, -9.0, -12.0, -15.0, -18.0):
        rts, xs, zs = L.solve_root_for_floor(g, r, n=91)
        ent = []
        for x in rts:
            d = L.deltas(g, x, r); pts, hd = L.centerline(g, d); m = L.metrics(g, d)
            ent.append(dict(swing=r3(x, 2), h0=r3(hd[G[g]["root"]]), foot_r=r3(m["foot_r"]), foot_y=r3(m["foot_y"]), rmax=r3(m["rmax"]),
                            body_overlap_mm3=r3(body_overlap(g, free_posed(g, d)), 2)))
        roots[g][str(r)] = ent
res["roots"] = roots
print("roots done", round(time.time() - t0), "s", flush=True)

# the best the native curl can do while leaving UP (first free segment heading > 0): lowest z over swings with h0 > 0
best_up = {}
for g in "AB":
    best = None
    for r in (12.0, 6.0, 0.0, -0.5):
        for x in np.arange(10.0, -179.0, -1.0):
            d = L.deltas(g, float(x), r); pts, hd = L.centerline(g, d)
            if hd[G[g]["root"]] <= 0.0: break
            V = np.concatenate([L.verts(m) for m in L.posed(g, d)]); z = V[:, 2].min()
            if best is None or z < best["zmin"]: best = dict(curl=r, swing=float(x), h0=r3(hd[G[g]["root"]]), zmin=r3(z), rmax=r3(np.hypot(V[:, 0], V[:, 1]).max()))
    best_up[g] = best
res["best_native_leaving_up"] = best_up
print("best up", best_up, flush=True)

# ------------------------------------------------------------------ d) variant R (reverse-bend knuckles, A only works): stance, relief, path
R_ROOT = {g: roots[g]["-12.0"] for g in "AB"}
a_r = [e for e in R_ROOT["A"] if e["h0"] > 0][0]; b_r = [e for e in R_ROOT["B"]][0]
res["variant_R_pick"] = dict(A=a_r, B=b_r)
dA_R = L.deltas("A", a_r["swing"], -12.0); dB_R = L.deltas("B", b_r["swing"], -12.0)
dA_T = list(L.J0.deltas("leg", L.Pa("A"))); dB_T = list(L.J0.deltas("leg", L.Pa("B")))
stance = dict(today=L.stance_metrics(dA_T, dB_T), A_R_B_today=L.stance_metrics(dA_R, dB_T), A_R_B_R=L.stance_metrics(dA_R, dB_R))
res["stance"] = stance
for k, v in stance.items(): print(k, {a: (r3(b, 2) if not isinstance(b, list) else [r3(x, 1) for x in b if not isinstance(x, list)]) for a, b in v.items() if a != "feet"}, flush=True)

# relief the reverse bend needs: overlap between neighbouring free segments, and between a segment and its own hardware, at relative heading -12
relief = {}
for g in ("A",):
    P = L.Pa(g); root = G[g]["root"]
    for r in (0.0, -0.5, -3.0, -6.0, -9.0, -12.0):
        d = L.deltas(g, a_r["swing"], r); ms = L.posed(g, d); ov = []
        for i in range(root, P["n_seg"] - 1): ov.append(r3((ms[i] ^ ms[i + 1]).volume(), 2))
        relief[str(r)] = ov
res["relief_overlap_neighbours_A_mm3"] = relief
print("relief", relief, flush=True)

# path of variant R for A, two orders: (1) swing then reverse the knuckles, (2) reverse the knuckles first, then swing
OTHER = {}   # other arms stowed inside the ball (the body overlap covers them: stowed arms are in the slots), and the other A arm (arm 2) mirrors arm 0
def path_check(g, steps, label):
    rows = []; zmin_all = 1e9; bmax = 0.0
    for d in steps:
        ms = L.posed(g, d); V = np.concatenate([L.verts(m) for m in ms]); z = float(V[:, 2].min())
        bo = body_overlap(g, free_posed(g, d)); bmax = max(bmax, bo); zmin_all = min(zmin_all, z)
        rows.append((r3(z, 2), r3(bo, 2)))
    return dict(label=label, n=len(steps), lowest_z_on_path=r3(zmin_all, 2), max_body_overlap_mm3=r3(bmax, 2), rows=rows[:: max(1, len(rows) // 24)])

root_end = a_r["swing"]
st1 = [L.deltas("A", float(x), 12.0) for x in np.linspace(0, root_end, 19)] + [L.deltas("A", root_end, float(r)) for r in np.linspace(12.0, -12.0, 25)[1:]]
st2 = [L.deltas("A", 0.0, float(r)) for r in np.linspace(12.0, -12.0, 25)] + [L.deltas("A", float(x), -12.0) for x in np.linspace(0, root_end, 19)[1:]]
paths = dict(swing_then_reverse=path_check("A", st1, "swing 0 -> %.1f with curl, then knuckles 12 -> -12" % root_end),
             reverse_then_swing=path_check("A", st2, "knuckles 12 -> -12 in the slot, then swing"))
# today's leg path for reference (same checker, same body solids)
st0 = [L.deltas("A", float(x), 12.0) for x in np.linspace(0, -134.515, 28)]
paths["today_leg_swing"] = path_check("A", st0, "today: swing 0 -> -134.5, curl 12")
res["paths_A"] = paths
for k, v in paths.items(): print(k, v["label"], "lowest z", v["lowest_z_on_path"], "max body overlap", v["max_body_overlap_mm3"], flush=True)

# 4-arm stance: arm against arm overlap and arm against body at the end pose
def four_arm_overlap(dA, dB):
    arms = {}
    for k in range(4):
        g = "A" if k % 2 == 0 else "B"; arms[k] = [L.place(m, k) for m in L.posed(g, dA if g == "A" else dB)]
    out = {}
    for i in range(4):
        for j in range(i + 1, 4):
            v = sum((a ^ b).volume() for a in arms[i] for b in arms[j]); out[f"{i}-{j}"] = r3(v, 2)
    return out
res["four_arm_overlap"] = dict(A_R_B_today=four_arm_overlap(dA_R, dB_T), today=four_arm_overlap(dA_T, dB_T))
print("four arm", res["four_arm_overlap"], flush=True)

json.dump(res, open(os.path.join(OUT, "s1_geometry.json"), "w"), indent=1, default=float)
print("done", round(time.time() - t0), "s")
