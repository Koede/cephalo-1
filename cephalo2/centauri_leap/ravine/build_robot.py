#!/usr/bin/env python3
"""Centauri-1 as a full 3D MuJoCo robot for the ravine walk: free body and four independent legs on the rev D leg CAD.

Same mass rules as ../build_model.py (every leg body from the CAD solids; body with Cephalo-2 docked 24.18 kg).  Joints, per leg:
  powered (all in the rev D CAD): abd  abduction, RobStride 06 fore / 02 hind, direct, +-10 deg
                                  yaw  RobStride 02 through the 28T:56T belt, +-25 deg
                                  q0   pivot, RobStride 03 fore / 06 hind;  q1 flex, RobStride 04 + 46:22 belt fore / 06 hind
                                  fold carpus (fore only): STS3215 servo and toggle, 0..120 deg, locked straight in stance
  slaved:  sl  elbow / hock (crossed tendon, equality constraint)      passive: hp, hr hoof ball +-15 deg
  locked:  front sling, fetlock buffer (1.2 to 1.7 deg at walking load in legs_motion_test)
    python3 build_robot.py  ->  robot_body.xml (the torso subtree), robot_actuators.xml, robot_equality.xml, robot_info.json
    python3 build_robot.py --mesh  ->  leg_meshes_revD.npz (per body, per colour; for the viewer)"""
import os, sys, json
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); os.environ["CENT_LEGS"] = "D"
sys.path.insert(0, os.path.dirname(HERE))
import build_model as B
C, V, D2R = B.C, B.V, np.pi / 180
KINDS, SIDES = B.KINDS, B.SIDES
GROUP = {"rocker": "torso", "cradle": "cradle", "yoke": "yoke", "upper": "upper", "drive": "upper", "rodn": "upper", "middle": "middle",
         "lower": "lower", "cannon": "cannon", "pastern": "cannon", "hoofp": "hoof", "hoof": "hoof"}
ORDER = ("cradle", "yoke", "upper", "middle", "lower", "cannon", "hoof")
NODE = {"cradle": "cradle", "yoke": "yoke", "upper": "upper", "middle": "middle", "lower": "lower", "cannon": "cannon", "hoof": "hoofp"}
EXTRA_LEG = B.EXTRA_LEG
BELT = C.S.BELT_EFF
#            motor, joint/motor torque ratio, efficiency
ACT = dict(fore=dict(abd=("RobStride 06", 1.0, 1.0), yaw=("RobStride 02", 2.0, BELT), q0=("RobStride 03", 1.0, 1.0), q1=("RobStride 04", 22 / 46, BELT)),
           hind=dict(abd=("RobStride 02", 1.0, 1.0), yaw=("RobStride 02", 2.0, BELT), q0=("RobStride 06", 1.0, 1.0), q1=("RobStride 06", 1.0, 1.0)))
fmt = B.fmt


def groups(kind):
    L = C.FORE if kind == "fore" else C.HIND; N = C.TREE[kind]; T0 = C.fk(N, {})
    g_of = lambda nd: "lower" if (kind == "hind" and GROUP[nd] == "cannon") else GROUP[nd]
    acc = {}; parts = {}
    for p in L.parts:
        g = g_of(p["node"]); R = T0[p["node"]][:3, :3]; t = T0[p["node"]][:3, 3]; parts.setdefault(g, []).append((p, R, t))
        m, c, I = B.part_props(p)
        if m > 0: acc.setdefault(g, []).append((m, R @ c + t, R @ I @ R.T))
    acc["upper"].append((EXTRA_LEG, np.array([0., 0., -100.]), np.zeros((3, 3))))
    out = {}
    for g, it in acc.items():
        m, c, I = B.combine(it)
        org = np.zeros(3) if g == "torso" else (T0[NODE[g]] @ np.r_[np.asarray(N[NODE[g]][1], float), 1.0])[:3]
        out[g] = dict(m=m, c=c, I=I, org=org)
    Rh = T0["hoofp"][:3, :3]; const = float(np.degrees(np.arctan2(Rh[0, 2], Rh[0, 0])))
    return out, parts, const


def build():
    info = dict(legs={}, act={}, gas={}); G = {}
    for k in KINDS:
        g, parts, const = groups(k); G[k] = g; L = C.FORE if k == "fore" else C.HIND
        info["gas"][k] = B.gas_table(L)
        r = {a: list(map(float, b)) for a, b in V.RANGE[k].items()}
        info["legs"][k] = dict(range=r, pivot=C.LEG[k]["pivot"].tolist(), org={a: b["org"].tolist() for a, b in g.items()}, hoof_const=const, delta=float(C.LEG[k]["delta"]),
                               masses={a: round(b["m"], 4) for a, b in g.items()}, stand={a: float(b) for a, b in C.STAND[k].items()}, hoof_h=C.HOOF_H)
        A = C.S.ACT
        info["act"][k] = {j: dict(name=n, ratio=ra, eff=ef, peak_m=A[n]["peak"], rated_m=A[n]["rated"], kt=A[n]["kt"] or 2.4, rl=A[n]["r_ll"] or 0.25, w_free_48=A[n]["w_free_48"],
                                  armature=A[n]["j_rotor"] * A[n]["gear"] ** 2 * ra ** 2) for j, (n, ra, ef) in ACT[k].items()}
    # torso inertial: fixed body + the four rocker groups
    items = [(B.M_BODY_FIXED, B.C_BODY_FIXED.copy(), np.diag([0.8e6, 1.4e6, 1.4e6]))]
    for k in KINDS:
        v = G[k]["torso"]; piv = C.LEG[k]["pivot"]
        for s in SIDES:
            I = v["I"].copy()
            if s < 0: I[0, 1] = I[1, 0] = -I[0, 1]; I[1, 2] = I[2, 1] = -I[1, 2]
            items.append((v["m"], v["c"] * [1, s, 1] + [piv[0], s * piv[1], piv[2]], I))
    m, c, I = B.combine(items); ix = ([0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2])
    X = ['<inertial pos="%s" mass="%.5f" fullinertia="%s"/>' % (fmt(c * 1e-3), m, fmt(I[ix] * 1e-6))]
    acts, eq = [], []; mt = m
    for k in KINDS:
        g = G[k]; r = info["legs"][k]["range"]; piv = C.LEG[k]["pivot"]; const = info["legs"][k]["hoof_const"]
        order = [o for o in ORDER if o in g]
        for s in SIDES:
            tag = k + ("L" if s > 0 else "R"); ax = lambda v: "%g %g %g" % (s * v[0], v[1], s * v[2])     # mirrored rotation axis
            depth = 0; prev = None
            for o in order:
                b = g[o]; org = b["org"]; rel = (org - (g[prev]["org"] if prev else 0)) if prev else org + piv
                I = b["I"].copy()
                if s < 0: I[0, 1] = I[1, 0] = -I[0, 1]; I[1, 2] = I[2, 1] = -I[1, 2]
                pad = " " * depth; mt += b["m"]
                X.append(pad + '<body name="%s_%s" pos="%s">' % (tag, o, fmt(rel * [1, s, 1] * 1e-3)))
                X.append(pad + ' <inertial pos="%s" mass="%.5f" fullinertia="%s"/>' % (fmt((b["c"] - org) * [1, s, 1] * 1e-3), b["m"], fmt(np.maximum(I[ix], [1, 1, 1, -1e9, -1e9, -1e9]) * 1e-6)))
                arm = lambda j: info["act"][k][j]["armature"]
                J = lambda n, a, rg, extra: X.append(pad + ' <joint name="%s_%s" axis="%s" range="%g %g" solreflimit="0.005 1" %s/>' % (tag, n, ax(a), rg[0], rg[1], extra))
                if o == "cradle": J("abd", (1, 0, 0), r["abd"], 'armature="%.5f" damping="0.2"' % arm("abd"))
                if o == "yoke": J("yaw", (0, 0, 1), r["yaw"], 'armature="%.5f" damping="0.2"' % arm("yaw"))
                if o == "upper": J("q0", (0, -1, 0), r["q0"], 'armature="%.5f"' % arm("q0"))
                if o == "middle": J("q1", (0, 1, 0), r["q1"], 'armature="%.5f"' % arm("q1"))
                if o == "lower":
                    X.append(pad + ' <joint name="%s_sl" axis="0 -1 0" range="-200 200" damping="0.02"/>' % tag)
                    eq.append('<joint name="%s_tendon" joint1="%s_sl" joint2="%s_q1" polycoef="0 1 0 0 0" solref="0.004 1"/>' % (tag, tag, tag))
                if o == "cannon": J("fold", (0, 1, 0), r["fold"], 'armature="0.004" damping="0.05"')
                if o == "hoof":
                    J("hp", (0, 1, 0), r["hp"], 'damping="0.05" stiffness="0.4"'); J("hr", (1, 0, 0), r["hr"], 'damping="0.05" stiffness="0.4"')
                    sole = C.HOOF_H * 1e-3; cst = const * D2R; hz = -sole + 0.006
                    X.append(pad + ' <geom name="%s_sole" class="foot" type="box" size="0.026 0.022 0.006" pos="%s" euler="0 %.4f 0"/>' % (tag, fmt([np.sin(cst) * hz, 0, np.cos(cst) * hz]), const))
                    X.append(pad + ' <site name="%s_foot" pos="%s"/>' % (tag, fmt([-np.sin(cst) * sole, 0, -np.cos(cst) * sole])))
                # collision capsules along the segments (radii from the CAD boxes); struts of the leg that could strike rock
                O = lambda n: (g[n]["org"] - org) * [1, s, 1] * 1e-3
                cap = lambda n, a, b_, rad: X.append(pad + ' <geom name="%s_%s" class="limb" type="capsule" size="%g" fromto="%s"/>' % (tag, n, rad, fmt(np.r_[a, b_])))
                if o == "upper": cap("c_upper", np.array([0, s * .02, 0.]), O("middle") + [0, s * .02, 0], 0.045)
                if o == "middle": cap("c_middle", np.zeros(3), O("lower"), 0.030)
                if o == "lower":
                    if k == "fore": cap("c_lower", np.zeros(3), O("cannon"), 0.022)
                    else: cap("c_lower", np.zeros(3), O("hoof") * .85, 0.020)
                if o == "cannon": cap("c_cannon", np.zeros(3), O("hoof") * .75, 0.018)
                depth += 1; prev = o
            for i in range(len(order)): X.append(" " * (depth - 1 - i) + "</body>")
            for j in ("abd", "yaw", "q0", "q1"):
                a = info["act"][k][j]; pk = a["peak_m"] * a["ratio"] * a["eff"]; a["peak"] = pk; a["rated"] = a["rated_m"] * a["ratio"] * a["eff"]
                a["w_free"] = a["w_free_48"] * 2 * np.pi / 60 * 39.6 / 48 / a["ratio"]
                acts.append('<motor name="%s_%s_m" joint="%s_%s" ctrlrange="%.3f %.3f"/>' % (tag, j, tag, j, -pk, pk))
            if k == "fore": eq.append('<joint name="%s_lock" joint1="%s_fold" polycoef="0 0 0 0 0" solref="0.004 1"/>' % (tag, tag))       # carpus toggle, over centre in stance
            if k == "fore": acts.append('<position name="%s_fold_m" joint="%s_fold" kp="60" kv="1.5" forcerange="-8 8" ctrlrange="0 %.4f"/>' % (tag, tag, 120 * D2R))
    info["m_total"] = mt
    open(os.path.join(HERE, "robot_body.xml"), "w").write("<!-- Centauri-1, rev D legs, from build_robot.py -->\n" + "\n".join(X))
    json.dump(info, open(os.path.join(HERE, "robot_info.json"), "w"), indent=1, default=float)
    open(os.path.join(HERE, "robot_actuators.xml"), "w").write("\n".join(acts)); open(os.path.join(HERE, "robot_equality.xml"), "w").write("\n".join(eq))
    return info


def meshes():
    import fast_simplification as FS
    out = {}; meta = []; n0 = n1 = 0
    for k in KINDS:
        g, parts, _ = groups(k)
        for o, lst in parts.items():
            org = g[o]["org"]; cols = {}
            for p, R, t in lst:
                v, f = C.mesh_of(p["solid"]); v = v @ R.T + t - org; ext = np.ptp(v, axis=0).max(); n0 += len(f)
                if ext < 9 or (ext < 26 and not p["printed"] and p["mass"] is not None and p["mass"] < .006): continue        # screws, inserts, clips
                tgt = int(np.clip(ext * 3.2, 60, 700))
                if len(f) > tgt: v, f = FS.simplify(v.astype(np.float32), f.astype(np.int32), target_count=tgt, agg=5)
                cols.setdefault(p["col"], []).append((v, f)); n1 += len(f)
            for c, l in cols.items():
                vs, fs, n = [], [], 0
                for v, f in l: vs.append(v); fs.append(f + n); n += len(v)
                i = len(meta); meta.append(dict(kind=k, body=o, col=c)); out["v%d" % i] = np.round(np.vstack(vs), 1).astype(np.float32); out["f%d" % i] = np.vstack(fs).astype(np.int32)
    out["meta"] = np.array(json.dumps(meta)); np.savez_compressed(os.path.join(HERE, "leg_meshes_revD.npz"), **out)
    print("leg meshes: %d -> %d triangles in %d groups" % (n0, n1, len(meta)))


if __name__ == "__main__":
    inf = build(); print("total %.2f kg" % inf["m_total"]); [print(k, inf["legs"][k]["masses"], {j: (round(a["peak"], 1), round(a["rated"], 1), round(a["w_free"] * 57.3)) for j, a in inf["act"][k].items()}) for k in KINDS]
    if "--mesh" in sys.argv: meshes()
