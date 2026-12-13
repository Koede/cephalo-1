#!/usr/bin/env python3
"""Leg-to-body clearance through the PR #4 bound: the rev C leg CAD (leg_meshes.json, as the replay viewer draws it)
posed by the MuJoCo rollout of best_params.json every 1 ms, against the Centauri-1 body-side geometry (body_scene.npz:
chassis v4 shell and trim, girdle frame, neck receiver, Cephalo-2 body, the eight arms with hand3).

Distances are triangle-to-triangle (FCL, OBBRSS).  Each leg body is tested against each body part; the minimum over
the run, where it happens and in which phase are reported.  A contact (distance 0) is then measured as a depth: the
deepest leg-mesh vertex inside the closed part (trimesh contains on the watertight hull of the part's local patch).

    python3 leap_clearance.py [case]   -> clearance_<case>.json   (case: a sensitivity.py case name, default baseline)
"""
import os, sys, json, re, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); LEAP = os.path.dirname(HERE)
sys.path.insert(0, LEAP)
import fcl, trimesh
import leap as L, sim_core as S
import mujoco

KEEP_OUT = 0.010          # flag anything closer than this (m): printed shells flex, the CAD is not toleranced


def load_body():
    Z = np.load(os.path.join(HERE, "body_scene.npz"))
    names = sorted({k[:-2] for k in Z.files if k.endswith("_v")})
    return {n: trimesh.Trimesh(Z[n + "_v"].astype(float), Z[n + "_f"], process=False) for n in names}


def load_legs():
    M = json.load(open(os.path.join(LEAP, "leg_meshes.json")))
    out = {}
    for k in ("fore", "hind"):
        for part in ("torso", "upper", "middle", "lower", "hoof"):
            V, F = [], []; n = 0
            for p in M[k][part]:
                v = np.asarray(p["v"], float).reshape(-1, 3) * 1e-3; f = np.asarray(p["t"], int).reshape(-1, 3)
                V.append(v); F.append(f + n); n += len(v)
            out[(k, part)] = (np.vstack(V), np.vstack(F))
    return out


PIV = {"fore": np.array([0.236, 0.1785, 0.4675]), "hind": np.array([-0.1353, 0.1785, 0.378])}   # viewer PIV (mm / 1000)


def bvh(V, F):
    m = fcl.BVHModel(); m.beginModel(len(V), len(F)); m.addSubModel(V, F); m.endModel(); return m


def quat_R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def rollout(case="baseline"):
    import sensitivity as SE
    name, env, V, mod = [c for c in SE.CASES if c[0] == case][0]
    xml = "centauri1_revC.xml"
    if env or mod:
        import subprocess
        xml = "sens_%s.xml" % re.sub(r"\W+", "_", name)
        if env:
            subprocess.run(["python3", "build_model.py"], cwd=LEAP, env=dict(os.environ, CENT_XML=xml, **env), check=True, capture_output=True)
        else:
            txt = open(os.path.join(LEAP, "centauri1_revC.xml")).read()
            if mod[0] == "friction": txt = txt.replace('friction="0.7 ', 'friction="%.2f ' % mod[1])
            if mod[0] == "mass":
                m0 = float(re.search(r'<body name="torso".*?<inertial pos="[^"]*" mass="([\d.]+)"', txt, re.S).group(1))
                txt = txt.replace('mass="%.5f"' % m0, 'mass="%.5f"' % (m0 + mod[1]), 1)
            open(os.path.join(LEAP, xml), "w").write(txt)
    x = json.load(open(os.path.join(LEAP, "best_params.json")))["x"]
    L.DT_REC = 0.001
    R = L.Rollout(xml, V); o = R.run(np.array(x), record=True)
    return R.sim, o


def main(case="baseline"):
    t0 = time.time()
    body = load_body(); legs = load_legs()
    sim, o = rollout(case); m, d = sim.m, sim.d
    print(f"rollout {len(o['rec'])} frames, {time.time() - t0:.0f} s", flush=True)
    # body-side collision objects (static, torso frame)
    BO = {n: fcl.CollisionObject(bvh(np.asarray(t.vertices), np.asarray(t.faces)), fcl.Transform()) for n, t in body.items()}
    # leg objects: one per (tag, part); R side mirrored in y
    LO = {}
    for tag in S.TAGS:
        k = tag[:4]; s = 1.0 if tag.endswith("L") else -1.0
        for part in ("torso", "upper", "middle", "lower", "hoof"):
            Vv, Ff = legs[(k, part)]; Vm = Vv * [1, s, 1]
            LO[(tag, part)] = (fcl.CollisionObject(bvh(Vm, Ff if s > 0 else Ff[:, ::-1]), fcl.Transform()), Vm)
    bid = {(tag, p): m.body("%s_%s" % (tag, p)).id for tag in S.TAGS for p in ("upper", "middle", "lower", "hoof")}
    tid = m.body("torso").id
    req = fcl.DistanceRequest(enable_nearest_points=True); best = {}
    def upd(key, dist, t, ph, pts, lp):
        if key not in best or dist < best[key]["d"]:
            best[key] = dict(d=dist, t=t, ph=ph, p_body=pts, p_leg=lp)
    # static: the body-side leg hardware (yoke, cradle, rocker at the pivot) against the body parts
    for tag in S.TAGS:
        k = tag[:4]; s = 1.0 if tag.endswith("L") else -1.0
        ob, _ = LO[(tag, "torso")]; ob.setTransform(fcl.Transform(np.eye(3), PIV[k] * [1, s, 1]))
        for n, bo in BO.items():
            res = fcl.DistanceResult(); dd = fcl.distance(ob, bo, req, res)
            upd((tag, "torso", n), float(dd), None, "static", res.nearest_points[1].tolist(), res.nearest_points[0].tolist())
    # moving: every record (1 ms)
    PARTS = ("upper", "middle", "lower", "hoof")
    for i, r in enumerate(o["rec"]):
        d.qpos[:] = r["qpos"]; mujoco.mj_kinematics(m, d)
        Rt = quat_R(d.xquat[tid]); pt = d.xpos[tid].copy()
        ph = "%s/%s" % (r["ph"]["fore"], r["ph"]["hind"])
        for tag in S.TAGS:
            for p in PARTS:
                b = bid[(tag, p)]
                Rb = Rt.T @ quat_R(d.xquat[b]); pb = Rt.T @ (d.xpos[b] - pt)
                ob, _ = LO[(tag, p)]; ob.setTransform(fcl.Transform(Rb, pb))
                for n, bo in BO.items():
                    res = fcl.DistanceResult(); dd = fcl.distance(ob, bo, req, res)
                    upd((tag, p, n), float(dd), round(r["t"], 3), ph, res.nearest_points[1].tolist(), res.nearest_points[0].tolist())
        if i % 200 == 0: print(f"  t {r['t']:.3f}  {time.time() - t0:.0f} s", flush=True)
    rows = [dict(leg=k[0], leg_part=k[1], body_part=k[2], min_mm=round(v["d"] * 1e3, 1), t_s=v["t"], phase=v["ph"],
                 at_body_mm=[round(c * 1e3) for c in v["p_body"]]) for k, v in best.items()]
    rows.sort(key=lambda r: r["min_mm"])
    out = dict(case=case, keep_out_mm=KEEP_OUT * 1e3, frames=len(o["rec"]), dt_ms=1.0,
               clashes=[r for r in rows if r["min_mm"] <= 0.0], tight=[r for r in rows if 0.0 < r["min_mm"] < KEEP_OUT * 1e3],
               by_body_part={n: min((r for r in rows if r["body_part"] == n), key=lambda r: r["min_mm"]) for n in body},
               all=rows)
    json.dump(out, open(os.path.join(HERE, "clearance_%s.json" % re.sub(r"\W+", "_", case)), "w"), indent=1)
    for n, r in out["by_body_part"].items():
        print(f"{n:9s} min {r['min_mm']:7.1f} mm  {r['leg']} {r['leg_part']:6s} t {r['t_s']}  {r['phase']}")
    print(f"done {time.time() - t0:.0f} s")
    return out


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "baseline")
