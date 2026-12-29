#!/usr/bin/env python3
"""Body, neck receiver, Cephalo-2 and the eight arms for the ravine walk: collision solids for MuJoCo (body_geoms.xml, convex hulls)
and light meshes for the page (body_meshes.npz).  Arms in the tucked pose of arm_tuck.json (or raised as fans with --fans).
Also the exact mesh check of the tucked pose (FCL): arm to arm, arm to shell, dome and legs hardware -> arm_tuck_check.json"""
import os, sys, json, numpy as np, trimesh
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import arm_tuck as A
from lite import thin
Z = A.Z; T = json.load(open(os.path.join(HERE, "arm_tuck.json")))
Q = {int(k): np.radians(v["q_deg"]) for k, v in T.items()}; MIR = np.array([1, -1, 1, -1, 1, -1, 1, -1])
for i in range(4): Q[7 - i] = Q[i] * MIR
QF = {i: A.D_([-35, 0, -85, 0, 90, 0, -50, 0]) for i in range(1, 7)}; QF[0] = A.T4; QF[7] = A.T4 * MIR
arms = {i: A.arm_mesh(i, Q[i]) for i in range(8)}
base = {n: trimesh.Trimesh(Z[n + "_v"], Z[n + "_f"], process=True) for n in ("shell", "trim", "receiver", "c2_body")}

_n = os.path.join(HERE, "../shell_v41/shell_v41.npz")                  # shell v4.1 (no front hip pod) when it is there
if os.path.exists(_n): N = np.load(_n); base["shell"] = trimesh.Trimesh(N["v"].astype(float), N["f"], process=True); base["trim"] = trimesh.Trimesh(N["trim_v"].astype(float), N["trim_f"], process=True)


def links(q, i):
    """arm i as (rigid link meshes, colour): the 9 straight links plus the hand, for hulls and drawing."""
    segs, (Rt, pt) = A.CE.arm_fk(i, q, A.bp, A.bR); return segs, Rt, pt


def check():
    out = {}; cm = trimesh.collision.CollisionManager(); [cm.add_object("arm%d" % i, arms[i]) for i in range(8)]
    d, n = cm.min_distance_internal(return_names=True); out["arm_arm_mm"] = round(float(d) * 1e3, 2); out["arm_arm_pair"] = sorted(n)
    for b in ("shell", "receiver", "c2_body"):
        for i in range(4):
            # the arm root is bolted into the dome: leave out the first 115 mm for the fixed parts
            m = arms[i]; r0 = A.bp + A.bR @ np.array([0, 0, .039]); keep = np.linalg.norm(m.triangles_center - r0, axis=1) > .104 + .075; mm = m.submesh([np.where(keep)[0]], append=True)
            c = trimesh.collision.CollisionManager(); c.add_object("b", base[b]); out["arm%d_%s_mm" % (i, b)] = round(float(c.min_distance_single(mm)) * 1e3, 1)
    P = np.vstack([arms[i].vertices for i in range(8)]); out["arms_box_mm"] = [(P.min(0) * 1e3).round().tolist(), (P.max(0) * 1e3).round().tolist()]
    return out


def hull_xml(name, P, n=40):
    h = trimesh.convex.convex_hull(P); v = h.vertices
    if len(v) > n: v = v[np.random.default_rng(0).choice(len(v), n, replace=False)] if False else trimesh.convex.convex_hull(np.vstack([v[np.argmax(v @ d)] for d in trimesh.creation.icosphere(1).vertices])).vertices
    return '<mesh name="%s" vertex="%s"/>' % (name, " ".join("%.4f" % a for a in np.ravel(v))), '<geom name="%s" class="body" type="mesh" mesh="%s"/>' % (name, name)


def geoms():
    M, G = [], []
    def add(n, P): a, b = hull_xml(n, P); M.append(a); G.append(b)
    sh = base["shell"].vertices; xs = np.linspace(sh[:, 0].min(), sh[:, 0].max(), 5)
    for k in range(4): add("b_shell%d" % k, sh[(sh[:, 0] >= xs[k] - .02) & (sh[:, 0] <= xs[k + 1] + .02)])
    add("b_receiver", base["receiver"].vertices); add("b_dome", base["c2_body"].vertices)
    for i in range(8):
        P = arms[i].vertices; segs, Rt, pt = links(Q[i], i); hand = P[(P - pt) @ Rt[:, 0] > -.01]; hand = hand[np.linalg.norm(hand - pt, axis=1) < .2]
        add("b_hand%d" % i, hand)
        for k, (sa, sb, R, p) in enumerate(segs):
            if sb - sa < .02 or sa < .06: continue
            q = p + R[:, 0] * (sb - sa); G.append('<geom name="b_arm%d_%d" class="body" type="capsule" size="0.029" fromto="%s"/>' % (i, k, " ".join("%.4f" % v for v in np.r_[p, q])))
    z = np.load(os.path.join(HERE, "leg_meshes_revD.npz")); meta = json.loads(str(z["meta"])); I = json.load(open(os.path.join(HERE, "robot_info.json")))
    for k in ("fore", "hind"):
        P = np.vstack([z["v%d" % i] * 1e-3 + (np.array(I["legs"][k]["org"][m["body"]]) if m["body"] != "torso" else 0) * 1e-3 for i, m in enumerate(meta) if m["kind"] == k and m["body"] in ("torso", "cradle", "yoke")]) + np.array(I["legs"][k]["pivot"]) * 1e-3
        for s, n in ((1, "L"), (-1, "R")): add("b_%ship%s" % (k, n), P * [1, s, 1])
    open(os.path.join(HERE, "body_geoms.xml"), "w").write("\n".join(M) + "\n|\n" + "\n".join(G)); print(len(G), "body collision solids")


def envelope():
    """back and belly profile of the whole body with tucked arms, 60 mm steps along x, and its half width."""
    P = np.vstack([arms[i].vertices for i in range(8)] + [m.vertices for m in base.values()]); top, bel = [], []
    for x in np.arange(-.30, .60, .06):
        s = P[np.abs(P[:, 0] - x) < .035]
        if len(s): top.append((round(float(x), 3), round(float(s[:, 2].max()), 4))); c = s[np.abs(s[:, 1]) < .16]; bel.append((round(float(x), 3), round(float((c if len(c) else s)[:, 2].min()), 4)))
    json.dump(dict(top=top, belly=bel, half_width=round(float(np.abs(P[:, 1]).max()), 4), top_max=round(float(P[:, 2].max()), 4)), open(os.path.join(HERE, "body_envelope.json"), "w"))


def visual(q, tag):
    out = {}
    def put(n, m, faces):
        m = trimesh.Trimesh(m.vertices, m.faces, process=True); v, f = m.vertices.astype(np.float32), m.faces.astype(np.int32)
        if n.startswith("arm"):
            pr = []; cs = [c for c in trimesh.Trimesh(v, f, process=False).split(only_watertight=False) if np.ptp(c.vertices, axis=0).max() > .020]; tot = sum(c.area ** .5 for c in cs)
            for c in cs:
                t = max(8, int(faces * c.area ** .5 / tot)); cv, cf = np.asarray(c.vertices, np.float32), np.asarray(c.faces, np.int32)
                if len(cf) > t:
                    h = c.convex_hull; cv, cf = (np.asarray(h.vertices, np.float32), np.asarray(h.faces, np.int32)) if h.volume < 1.6 * abs(c.volume) + 1e-9 or np.ptp(c.vertices, axis=0).max() < .045 else (cv, cf)
                    if len(cf) > t: cv, cf = thin(cv, cf, t)
                pr.append((cv, cf))
            k = np.cumsum([0] + [len(p[0]) for p in pr]); v = np.vstack([p[0] for p in pr]); f = np.vstack([p[1] + k[i] for i, p in enumerate(pr)])
        elif len(f) > faces: v, f = thin(v, f, faces)
        out[n + "_v"], out[n + "_f"] = np.round(v * 1e3, 1).astype(np.float32), f
    put("shell", base["shell"], 2600); put("receiver", base["receiver"], 500); put("dome", base["c2_body"], 3600); put("trim", base["trim"], 1500)
    for i in range(4): put("arm%d" % i, A.arm_mesh(i, q[i]), 2200)
    np.savez_compressed(os.path.join(HERE, "body_meshes_%s.npz" % tag), **out); print(tag, {k: len(v) for k, v in out.items() if k.endswith("_f")})


if __name__ == "__main__":
    c = check(); print(c); json.dump(c, open(os.path.join(HERE, "arm_tuck_check.json"), "w"), indent=1); envelope(); geoms(); visual(Q, "tuck"); visual(QF, "fans")
