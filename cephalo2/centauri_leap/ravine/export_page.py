#!/usr/bin/env python3
"""Page data for the ravine replay: course solids, robot meshes + joint tree, and the walk (joint angles, forces, gaps), as base64
typed arrays in JSON.   python3 export_page.py PARAMS.json RUN.npz(optional) -> viewer/ravine_{course,robot,walk}.json"""
import os, sys, json, base64, numpy as np
from scipy.spatial import ConvexHull
HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.join(HERE, "viewer"); os.makedirs(OUT, exist_ok=True); sys.path.insert(0, HERE)
b64 = lambda a: base64.b64encode(np.ascontiguousarray(a).tobytes()).decode()
KIND = ["ground", "ledge", "rock", "fin", "roof", "wall", "loose"]


import walker as W


def course(c):
    V, F, P, L, nv = [], [], [], [], 0
    for p in c.p:
        v = np.asarray(p["v"]); h = ConvexHull(v); f = h.simplices.copy(); n = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]]); flip = np.einsum("ij,ij->i", n, h.equations[:, :3]) < 0; f[flip] = f[flip][:, ::-1]
        P.append([KIND.index(p["kind"]), round(p["tone"], 3), nv, len(v), len(f)]); V.append(np.round(v * (1e4 if p["kind"] == "loose" else 1e3))); F.append(f); nv += len(v)
        if p["kind"] == "loose": L.append(p["pos"])
    o = dict(kinds=KIND, pieces=P, v=b64(np.vstack(V).astype("<i2")), f=b64(np.vstack(F).astype("u1")), loose=L, sections=c.sections, squeeze=c.squeeze, holes=c.holes, profile=c.profile)
    json.dump(o, open(os.path.join(OUT, "ravine_course.json"), "w"), separators=(",", ":")); return o


def robot():
    I = json.load(open(os.path.join(HERE, "robot_info.json"))); z = np.load(os.path.join(HERE, "leg_meshes_revD.npz")); meta = json.loads(str(z["meta"])); V, F, M = [], [], []; nv = nf = 0
    def put(name, col, v, f):
        nonlocal nv, nf
        M.append(dict(n=name, c=col, v=[nv, len(v)], f=[nf, len(f)])); V.append(np.round(np.asarray(v) * 10)); F.append(f); nv += len(v); nf += len(f)
    for i, m in enumerate(meta): put(m["kind"] + "_" + m["body"], m["col"], z["v%d" % i], z["f%d" % i])
    COL = dict(shell="#e9e4da", trim="#23282c", receiver="#7d8890", dome="#1f8a8f", arm="#2a9a9c")
    for tag in ("tuck", "fans"):
        b = np.load(os.path.join(HERE, "body_meshes_%s.npz" % tag))
        for k in ("shell", "trim", "receiver", "dome") if tag == "tuck" else (): put("body_" + k, COL[k], b[k + "_v"], b[k + "_f"])
        for i in range(4): put("%s_arm%d" % (tag, i), COL["arm"], b["arm%d_v" % i], b["arm%d_f" % i])
    o = dict(legs={k: dict(piv=v["pivot"], org=v["org"]) for k, v in I["legs"].items()}, meshes=M, v=b64(np.vstack(V).astype("<i2")), f=b64(np.vstack(F).astype("<u2")), nv=nv, nf=nf)
    json.dump(o, open(os.path.join(OUT, "ravine_robot.json"), "w"), separators=(",", ":")); return o


def gaps(w, frames, nq):
    """smallest distance from the body (shell, dome, arms, hips) to the rock of the fins and roofs, by MuJoCo's convex distance."""
    import mujoco
    m, d = w.m, w.d; kind = {i: p["kind"] for i, p in enumerate(w.c.p)}; rock = [m.geom("tg%d" % i).id for i, k in kind.items() if k in ("roof", "fin")]; body = [g for g in range(m.ngeom) if m.geom(g).name.startswith("b_")]
    V = {g: (w.c.p[int(m.geom(g).name[2:])]["v"][:, 0].min(), w.c.p[int(m.geom(g).name[2:])]["v"][:, 0].max(), kind[int(m.geom(g).name[2:])]) for g in rock}; out = np.full((len(frames), 2), 999.0); ft = np.zeros(6)
    for i, f in enumerate(frames):
        X = f[1]
        near = [g for g in rock if V[g][0] < X + .62 and V[g][1] > X - .42]
        if not near: continue
        d.qpos[:] = f[1:1 + nq]; mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d)
        for g in near:
            for b in body:
                if d.geom_xpos[b][0] - m.geom_rbound[b] > V[g][1] + .05 or d.geom_xpos[b][0] + m.geom_rbound[b] < V[g][0] - .05: continue
                k = 0 if V[g][2] == "roof" else 1; r = mujoco.mj_geomDistance(m, d, b, g, .12, ft); out[i, k] = min(out[i, k], r * 1e3)
    return out


def walk(w, r, plan, before=None, extra=None, fps=25, name="ravine_walk.json", shoves=None):
    nq = w.m.nq; fr = np.array(w.frames); n = len(fr); g = gaps(w, fr, nq); np.save("/tmp/gaps.npy", g); q = fr[:, 1:1 + nq]
    LEGS = ("foreL", "foreR", "hindL", "hindR"); J = [w.ji[l][j][0] for l in LEGS for j in ("abd", "yaw", "q0", "q1", "sl", "hp", "hr") + (("fold",) if l[:4] == "fore" else ())]; root = w.m.joint("root").qposadr[0]
    A = np.c_[(q[:, root:root + 3] - [4, 0, 0]) * 5e3, q[:, root + 3:root + 7] * 3e4, q[:, J] * 1e4]; wl = [["hindL", "foreL", "hindR", "foreR"].index(l) for l in LEGS]
    fc = fr[:, 1 + nq:5 + nq][:, wl]; tq = (np.abs(fr[:, 5 + nq:21 + nq]).reshape(-1, 4, 4) / w.pk)[:, wl].reshape(n, 16)
    st = []
    for i, p in enumerate([p for p in w.c.p if p["kind"] == "loose"]):
        a = w.m.body("loose%d" % [k for k, pp in enumerate(w.c.p) if pp["kind"] == "loose"][i]).jntadr[0]; a = w.m.jnt_qposadr[a]; Q = q[:, a:a + 7]; key = [0]
        for k in range(1, n):
            if np.abs(Q[k, :3] - Q[key[-1], :3]).max() > .0015 or np.abs(Q[k, 3:] - Q[key[-1], 3:]).max() > .012: 
                if key[-1] != k - 1: key.append(k - 1)
                key.append(k)
        st.append(dict(k=key, q=np.c_[np.round(Q[key][:, :3] * 1e4), np.round(Q[key][:, 3:] * 1e4)].astype(int).ravel().tolist()))
    clean = lambda o: {k: (float(v) if isinstance(v, np.floating) else v) for k, v in o.items()}
    ev = [[["hindL", "foreL", "hindR", "foreR"].index(W.LEGS[j]), round(a, 3), round(b, 3), round(float(x), 3), round(float(y), 3), round(float(z), 3)] for j, a, b, x, y, z in w.landed]           # where and when each hoof really landed
    o = dict(n=n, dt=float(fr[1, 0] - fr[0, 0]), legs=LEGS, stride=A.shape[1], a=b64(np.clip(np.round(A), -32767, 32767).astype("<i2")), force=b64(np.clip(fc, 0, 32767).astype("<i2")), load=b64(np.clip(tq * 200, 0, 255).astype("u1")), gap=b64(np.clip(np.nan_to_num(g, nan=999), -99, 999).astype("<i2")), steps=ev, stones=st, res=clean(r), extra=extra or {}, **(dict(shoves=shoves) if shoves else {}))
    json.dump(o, open(os.path.join(OUT, name), "w"), separators=(",", ":"), default=float); return o, g


if __name__ == "__main__":
    import course as CO, walker as W, time
    P = dict(W.P0, stride=.18, Ts=.5, Td=.15); P.update(json.load(open(sys.argv[1])) if len(sys.argv) > 1 else {}); c = CO.ravine(); T = CO.Terrain(c); pl = W.Plan(T, P, x_goal=8.0, body=W.body_env(c)); w = W.Walk(c, pl, P); w.c = c; r = w.run(); print({k: v for k, v in r.items() if not k.endswith("_all")})
    if "hard" in sys.argv:                                                       # the same ravine, planned on a map 10 mm wrong, with a shove of 8 N s every 8 s
        g_ = np.random.default_rng(903); T = CO.Terrain(c).misread(.010, g_); ang = g_.uniform(0, 2 * np.pi, 40); pl = W.Plan(T, P, x_goal=8.0, body=W.body_env(c))
        def kick(t, d): k = int(t // 8); f = 40. if t > 4 and t % 8 < .2 else 0.; d.xfrc_applied[1, 0] = f * np.cos(ang[k]); d.xfrc_applied[1, 1] = f * np.sin(ang[k])
        w = W.Walk(c, pl, P, kick=kick); w.c = c; r = w.run(); print({k: v for k, v in r.items() if not k.endswith("_all")})
        o, g = walk(w, r, pl, name="ravine_hard.json", shoves=[[8. * k, round(float(ang[k]), 2)] for k in range(1, int(r["T"] // 8) + 1)], extra=dict(walknote="The same ravine, planned on a map that is 10 mm wrong, standing in for a camera's, with a shove of 8 N s every 8 seconds from a random side. The label on the picture says what the robot is dealing with.")); print("tightest roof / side mm", g.min(0)); sys.exit()
    course(c); robot(); o, g = walk(w, r, pl, extra=json.load(open(os.path.join(HERE, "page_extra.json"))) if os.path.exists(os.path.join(HERE, "page_extra.json")) else None); print("tightest roof / side mm", g.min(0)); [print(f, os.path.getsize(os.path.join(OUT, f)) // 1024, "KB") for f in sorted(os.listdir(OUT))]
