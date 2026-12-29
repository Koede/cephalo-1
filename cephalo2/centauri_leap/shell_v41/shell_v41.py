#!/usr/bin/env python3
"""Equo-1 / Hippos-1 body shell v4.1: the v4 shell without the old front hip pods.

chassis_v4 swells over the legs_v2 front hip actuator at (219, 368) mm.  Rev C / rev D legs have no actuator there (their fore pivot is
at (236, 468)), and the fore middle links run 5 to 11 mm into that bulge.  v4.1 drops the front pod (sideways bulge and the part that
reaches down) and keeps everything else of v4: spine profile, neck collar, rear pods, seams, wall.

Checks, all by exact mesh distance (FCL): shell wall to the frame / packs inside, shell to the moving legs over the joint ranges a walk
and a deep crouch use, to the tucked and raised arms, and every panel against the 256 mm print bed.
    python3 shell_v41.py    (needs the workspace of ../clearance/setup_workspace.sh)  ->  shell_v41.npz, checks.json"""
import os, sys, io, json, contextlib
os.environ.setdefault("EQUO_S", "0.75"); HERE = os.path.dirname(os.path.abspath(__file__)); OD = os.environ.get("OCTODRONE", "/home/claude/octodrone")
sys.path[:0] = [os.path.join(HERE, "../ravine"), OD + "/ceph2", OD, OD + "/centaur", OD + "/centaur/legs_v2", OD + "/hippos"]
import numpy as np, trimesh, mujoco, sk3d
with contextlib.redirect_stdout(io.StringIO()): import chassis_v3 as C3, chassis_v4 as C4
import walker as W


@contextlib.contextmanager
def no_front_pod():
    keep = (C4.HIPF, C4.PODS)
    try: C4.PODS = [p for p in C4.PODS if p[0] is not keep[0]]; C4.HIPF = np.array([9.0, keep[0][1]]); yield      # the downward reach is centred on HIPF[0]
    finally: C4.HIPF, C4.PODS = keep


def points(front_pod=False):
    """C4.shell_points, with the front pod's sideways bulge and downward reach switched off."""
    if front_pod: return C4.shell_points()
    with no_front_pod(): return C4.shell_points()


def trim(P):
    """seams, rear pod caps and the dock LED ring on the new surface."""
    sc = sk3d.Scene(); T = []
    if not hasattr(sc, "polys"): sc.polys = []
    sc.poly = lambda pts, *a, **k: T.append(np.asarray(pts, float))
    with no_front_pod(): C4.shell_trim(sc, P)
    tri = np.array([[p[0], p[i], p[i + 1]] for p in T for i in range(1, len(p) - 1)]).reshape(-1, 3); return trimesh.Trimesh(tri, np.arange(len(tri)).reshape(-1, 3), process=True)


def mesh(P):
    """same faces as C4.shell: open at the neck cup, closed at rump and chest."""
    V, F = [], []
    def quad(*p): n = len(V); V.extend(p); F.extend([[n, n + 1, n + 2], [n, n + 2, n + 3]] if len(p) == 4 else [[n, n + 1, n + 2]])
    for i in range(C4.NX - 1):
        for k in range(C4.NA):
            q = P[i, k], P[i, k + 1], P[i + 1, k + 1], P[i + 1, k]
            if not C4.in_cup(sum(q) / 4): quad(*q)
    for i in (0, C4.NX - 1):
        for k in range(C4.NA): quad(P[i, :-1].mean(0), P[i, k], P[i, k + 1])
    return trimesh.Trimesh(np.array(V), np.array(F), process=True)


def dist(a, b):
    c = trimesh.collision.CollisionManager(); c.add_object("a", a)
    hit, data = c.in_collision_single(b, return_data=True)
    return -round(max(k.depth for k in data) * 1e3, 1) if hit else round(float(c.min_distance_single(b)) * 1e3, 1)


def legs_vs(shell):
    """left legs (the robot is mirror-symmetric) over pivot, flex, abduction and yaw; hind too; worst case per link."""
    z = np.load(os.path.join(HERE, "../ravine/leg_meshes_revD.npz")); meta = json.loads(str(z["meta"])); m = mujoco.MjModel.from_xml_string(W.scene_xml(None)); d = mujoco.MjData(m); ji = W.joint_index(m); d.qpos[3] = 1
    c = trimesh.collision.CollisionManager(); c.add_object("s", shell); out = {}
    M = {}
    for i, q in enumerate(meta):
        if q["body"] in ("upper", "middle", "lower", "cannon", "hoof"): M.setdefault((q["kind"], q["body"]), []).append(trimesh.Trimesh(z["v%d" % i] * 1e-3, z["f%d" % i], process=False))
    M = {k: trimesh.util.concatenate(v) for k, v in M.items()}
    for kind, q0s, q1s in (("fore", np.arange(0, 61, 10), np.arange(45, 141, 10)), ("hind", np.arange(-10, 56, 10), np.arange(30, 131, 10))):
        for q0 in q0s:
            for q1 in q1s:
                for ab in (-10, 0, 10):
                    for yaw in ((-8, 0, 8) if ab == 0 else (0,)):
                        W.set_leg(d, ji[kind + "L"], np.radians([ab, yaw, q0, q1, 0])); mujoco.mj_kinematics(m, d)
                        for (k, b), g in M.items():
                            if k != kind: continue
                            i = m.body(k + "L_" + b).id; T = np.eye(4); T[:3, :3] = d.xmat[i].reshape(3, 3); T[:3, 3] = d.xpos[i]
                            hit, data = c.in_collision_single(g, T, return_data=True); v = -max(x.depth for x in data) * 1e3 if hit else c.min_distance_single(g, T) * 1e3
                            if (k + " " + b) not in out or v < out[k + " " + b][0]: out[k + " " + b] = [round(float(v), 1), [int(ab), int(yaw), int(q0), int(q1)]]
    return out


if __name__ == "__main__":
    Z = np.load(os.path.join(HERE, "../clearance/body_scene.npz"), allow_pickle=True); part = lambda n: trimesh.Trimesh(Z[n + "_v"], Z[n + "_f"], process=True)
    old, new = mesh(points(True)), mesh(points()); res = {}
    fr = part("frame"); P = points()
    for tag, s in (("v4", old), ("v4.1", new)):
        A = s.area; r = dict(area_dm2=round(float(A) * 100, 1), wall_mass_kg=round(float(A) * C4.WALL * 1180, 3), box_mm=(s.bounds * 1e3).round().tolist(), to_frame_mm=dist(s, fr), to_receiver_mm=dist(s, part("receiver")), legs=legs_vs(s)); res[tag] = r; print(tag, r, flush=True)
    res["panels_mm"] = [[n, e.tolist()] for n, e in C4.panels(P)]; res["largest_panel_mm"] = max(max(e) for _, e in res["panels_mm"]); print("largest panel", res["largest_panel_mm"], "bed", C4.BED * 1e3)
    tr = trim(P); print("trim", len(tr.faces), "faces", (tr.bounds * 1e3).round().tolist()); np.savez_compressed(os.path.join(HERE, "shell_v41.npz"), v=new.vertices.astype("f4"), f=new.faces.astype("i4"), trim_v=tr.vertices.astype("f4"), trim_f=tr.faces.astype("i4")); json.dump(res, open(os.path.join(HERE, "checks.json"), "w"), indent=1, default=float)
