#!/usr/bin/env python3
"""Exact clearance (FCL, CAD meshes) of the moving legs over a whole recorded walk: to the tucked arms, shell, neck and dome, leg to leg.
The physics only collides the robot with the rock, so this closes the robot-against-itself half.   python3 leg_clear.py -> leg_clear.json"""
import os, json, base64, numpy as np, trimesh, mujoco
HERE = os.path.dirname(os.path.abspath(__file__)); import walker as W
wk = json.load(open(os.path.join(HERE, "viewer/ravine_walk.json"))); A = np.frombuffer(base64.b64decode(wk["a"]), "<i2").reshape(wk["n"], -1); Q = {}; k = 7
for l in wk["legs"]: n = 8 if l[:4] == "fore" else 7; Q[l] = A[:, k:k + n] * 1e-4; k += n
z = np.load(os.path.join(HERE, "leg_meshes_revD.npz")); meta = json.loads(str(z["meta"])); b = np.load(os.path.join(HERE, "body_meshes_tuck.npz"))
m = mujoco.MjModel.from_xml_string(W.scene_xml(None)); d = mujoco.MjData(m); ji = W.joint_index(m); d.qpos[3] = 1; MOV = ("upper", "middle", "lower", "cannon", "hoof")
def leg_mesh(l, B):
    s = W.SGN[l]; out = [trimesh.Trimesh(z["v%d" % i] * 1e-3 * [1, s, 1], z["f%d" % i], process=False) for i, q in enumerate(meta) if q["kind"] == l[:4] and q["body"] == B]; return trimesh.util.concatenate(out) if out else None
CM = {}; H = {}
for l in W.LEGS:
    CM[l] = trimesh.collision.CollisionManager()
    for B in MOV:
        g = leg_mesh(l, B)
        if g is not None: CM[l].add_object(B, g); H[l, B] = m.body(l + "_" + B).id
def grp(names):
    c = trimesh.collision.CollisionManager()
    for n in names: c.add_object(n, trimesh.Trimesh(b[n + "_v"] * (1e-3 if np.abs(b[n + "_v"]).max() > 10 else 1), b[n + "_f"], process=False))
    return c
right = trimesh.collision.CollisionManager()
fix = dict(arms=grp(["arm%d" % i for i in range(4)]), body=grp(["shell", "receiver", "dome"]))
for i in range(4): v = b["arm%d_v" % i] * (1e-3 if np.abs(b["arm%d_v" % i]).max() > 10 else 1) * [1, -1, 1]; fix["arms"].add_object("arm%d" % (7 - i), trimesh.Trimesh(v, b["arm%d_f" % i][:, ::-1], process=False))
out = {}
def note(k, v, n, t):
    if k not in out or v < out[k]["mm"]: out[k] = dict(mm=round(v, 1), parts=list(n), t=round(t, 2))
idx = set(range(0, wk["n"], 12))
for l in wk["legs"]:
    for j in range(5): idx |= {int(Q[l][:, j].argmin()), int(Q[l][:, j].argmax())}
for f in sorted(idx):
    for l in wk["legs"]:
        for j, v in zip(("abd", "yaw", "q0", "q1", "sl", "hp", "hr", "fold"), Q[l][f]): d.qpos[ji[l][j][0]] = v
    mujoco.mj_kinematics(m, d)
    for (l, B), i in H.items(): T = np.eye(4); T[:3, :3] = d.xmat[i].reshape(3, 3); T[:3, 3] = d.xpos[i] - d.xpos[1]; CM[l].set_transform(B, T)
    t = f * wk["dt"]
    for l in wk["legs"]:
        for g, c in fix.items(): v, n = CM[l].min_distance_other(c, return_names=True); note("%s to %s" % (l[:4], g), v * 1e3, n, t)
    for a, c in (("foreL", "hindL"), ("foreR", "hindR"), ("foreL", "foreR"), ("hindL", "hindR")): v, n = CM[a].min_distance_other(CM[c], return_names=True); note("%s to %s" % (a, c), v * 1e3, n, t)
print(len(idx), "poses"); [print(k, v) for k, v in out.items()]; json.dump(dict(poses=len(idx), min=out), open(os.path.join(HERE, "leg_clear.json"), "w"), indent=1)
