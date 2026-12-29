#!/usr/bin/env python3
"""Find a tucked arm pose for Centauri-1 so it can use tight holes and crawl-throughs (pose only, no CAD change).

The eight Cephalo-2 arms are normally raised as fans (robot 808 mm wide, 1084 mm tall).  The legs are 527 mm wide and the
Cephalo-2 dome tops out at 782 mm, so the arms set the size of the hole.  This searches the real joint limits of the arms
(cephalo4: j0 -59..55, j1 +-30, the rest +-100 deg) for a pose inside |y| <= 262 mm and z <= 800 mm that keeps a gap to the shell, the
dome, the leg hardware, the volume the legs swing through and the other arms, at a static servo load the servos can hold.
Mesh points against KD-trees of the body meshes (clearance/body_scene.npz).  -> arm_tuck.json
    (run clearance/setup_workspace.sh and clearance/body_scene.py first)"""
import sys, os, io, json, contextlib
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); OD = os.environ.get("OCTODRONE", "/home/claude/octodrone")
os.environ.setdefault("EQUO_S", "0.75")
sys.path[:0] = [HERE, OD + "/ceph2", OD, OD + "/centaur", OD + "/centaur/legs_v2", OD + "/centaur/arms_scale", OD + "/hippos"]
os.chdir(OD + "/ceph2")
import trimesh
from scipy.spatial import cKDTree
from scipy.optimize import least_squares
with contextlib.redirect_stdout(io.StringIO()):
    import chassis_v3 as C3, arm_scale_study as AS
import sff_core as SFF, cephalo4 as CE, viz4_arm as VA, hand3_mesh as H3M
from geom import Scene
with contextlib.redirect_stdout(io.StringIO()):
    _T, Hh = AS.tasks(C3.S)
bp, bR = Hh["oct_p"], Hh["oct_R"]
LEN_BASE = (-SFF.P["flange_bot"] + SFF.P["gap"]) * 1e-3
FOLD = (28, 40, 35)
rng = np.random.default_rng(0)
def man_tm(man):
    me = man.to_mesh(); return trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3] * 1e-3, np.asarray(me.tri_verts), process=False)
SOCK, BASE = man_tm(SFF.arm_socket()), man_tm(SFF.hand_base())
HAND = [m for m, _ in H3M.hand(lag=0.0, fold=FOLD)]


def arm_mesh(i, q):
    asc = Scene(); segs, (Rt, pt) = VA.arm_body(asc, i, bp, bR, q); u = Rt[:, 0]; out = []
    T4 = np.eye(4); T4[:3, :3] = np.stack([Rt[:, 1], np.cross(-u, Rt[:, 1]), -u], 1); T4[:3, 3] = pt
    for mm in (SOCK, BASE): m = mm.copy(); m.apply_transform(T4); out.append(m)
    Th = np.eye(4); Th[:3, :3] = np.stack([Rt[:, 1], Rt[:, 2], u], 1); Th[:3, 3] = pt + u * LEN_BASE; Th = Th @ np.diag([1e-3, 1e-3, 1e-3, 1.0])
    for m in HAND: m = m.copy(); m.apply_transform(Th); out.append(m)
    for V, F, Cc, _ in asc.prims: out.append(trimesh.Trimesh(V, F, process=False))
    return trimesh.util.concatenate(out)


# hand points in the tip frame, arm as spheres along the centre line (capsule radius as in arm_scale_study)
_hv = np.vstack([m.vertices for m in HAND]) * 1e-3
_hv = _hv[rng.choice(len(_hv), 160, replace=False)]
def _links():
    """mesh points of every rigid arm link in its own frame (from the arm mesh at the straight pose), 9 mm voxels."""
    q0 = np.zeros(8); m = arm_mesh(1, q0); segs, _ = CE.arm_fk(1, q0, bp, bR); V = np.asarray(trimesh.sample.sample_surface(m, 60000, seed=0)[0])
    R0, p0 = segs[0][2], segs[0][3]; ax = (V - p0) @ R0[:, 0]; out = []
    main = [k for k, (sa, sb, R, p) in enumerate(segs) if sb - sa > .02 or k == len(segs) - 1]
    lim = [segs[k][0] - .004 for k in main] + [9.]
    for n, k in enumerate(main):
        sa, sb, R, p = segs[k]; sel = (ax >= lim[n]) & (ax < lim[n + 1]); L = (V[sel] - p) @ R; _, u = np.unique((L / .009).round().astype(int), axis=0, return_index=True); L = L[u]
        if sa < .115: L = L[(L[:, 0] + sa) > .115]
        # outermost points only: those with the largest radius in their (axial, angle) bin
        ang = (np.arctan2(L[:, 2], L[:, 1]) / (np.pi / 6)).round(); bn = np.c_[(L[:, 0] / .010).round(), ang]; r = np.hypot(L[:, 1], L[:, 2]); o = np.lexsort((-r, bn[:, 1], bn[:, 0])); _, f = np.unique(bn[o], axis=0, return_index=True); L = L[o[f]]; out.append((k, np.vstack([L, L * [1, -1, 1]])))           # both hands: the right arms carry the same hand, so its mirror image counts too
    return out
LINKS = None
def points(i, q):
    global LINKS
    if LINKS is None: LINKS = _links(); print("arm points", sum(len(l) for _, l in LINKS), "largest radius mm", [round(float(np.hypot(l[:, 1], l[:, 2]).max() * 1e3)) for _, l in LINKS if len(l)], flush=True)
    segs, _ = CE.arm_fk(i, q, bp, bR); P = np.vstack([l @ segs[k][2].T + segs[k][3] for k, l in LINKS if len(l)]); return P, np.full(len(P), 0.0005)


Z = np.load(os.path.join(HERE, "../clearance/body_scene.npz"), allow_pickle=True)
def surf(name, n):
    m = trimesh.Trimesh(Z[name + "_v"], Z[name + "_f"], process=False); return np.asarray(trimesh.sample.sample_surface(m, n, seed=0)[0])
OBST = np.vstack([surf("shell", 14000), surf("trim", 3000), surf("c2_body", 9000), surf("receiver", 2500)])
# the legs themselves: rev D CAD mesh points of every leg body over the poses a walk uses (pivot, flex and abduction swept)
import walker as W
def leg_cloud():
    z = np.load(os.path.join(HERE, "leg_meshes_revD.npz")); meta = json.loads(str(z["meta"])); I = W.INFO; out = []; D2 = np.pi / 180
    mv = {}
    for i, m in enumerate(meta): mv.setdefault((m["kind"], m["body"]), []).append(z["v%d" % i] * 1e-3)
    import mujoco
    m = mujoco.MjModel.from_xml_string(W.scene_xml(None, "|")); d = mujoco.MjData(m); ji = W.joint_index(m); r = np.random.default_rng(1)
    for q0 in (12, 24, 36, 48):
        for q1 in (55, 75, 95, 115, 135):
            for ab in (-6, 6):
                if q0 > 30 and q1 < 60: continue
                d.qpos[:] = 0; d.qpos[3] = 1
                for l in ("foreL", "hindL"): W.set_leg(d, ji[l], np.array([ab, 0, q0, q1, 0]) * D2)
                mujoco.mj_kinematics(m, d)
                for k in ("fore", "hind"):
                    for b_ in ("cradle", "yoke", "upper", "middle", "lower", "cannon"):
                        if (k, b_) not in mv: continue
                        v = np.vstack(mv[(k, b_)]); v = v[r.choice(len(v), min(len(v), 260), replace=False)]; bi = m.body(k + "L_" + b_).id
                        out.append(v @ d.xmat[bi].reshape(3, 3).T + d.xpos[bi])
    for k in ("fore", "hind"): v = np.vstack(mv[(k, "torso")]); out.append(v + np.array(I["legs"][k]["pivot"]) * 1e-3)
    P = np.vstack(out); _, u = np.unique((P / .006).round().astype(int), axis=0, return_index=True); return P[u]
LEGP = leg_cloud(); LEGP = LEGP[LEGP[:, 2] > .28]; OBST = np.vstack([OBST, LEGP, LEGP * [1, -1, 1]])
TREE = cKDTree(OBST)
BOX = [((0.236 - .06, .150, .30), (0.236 + .06, .235, .55)), ((-.135 - .06, .150, .30), (-.135 + .06, .235, .45))]      # solid cores, so a link cannot sit inside a leg
def inside_boxes(P):
    d = np.zeros(len(P))
    for a, b in BOX:
        q = np.c_[P[:, 0], np.abs(P[:, 1]), P[:, 2]]; m = np.minimum(q - a, np.array(b) - q).min(1); d = np.maximum(d, np.maximum(m, 0))
    return d
SH = trimesh.Trimesh(Z["shell_v"], Z["shell_f"], process=True)
def core(P):          # depth into the barrel (shell + dome) by simple solids: ellipse tube and the dome cylinder
    e = 1 - np.sqrt((P[:, 1] / .148) ** 2 + ((P[:, 2] - .43) / .14) ** 2); e = np.where((P[:, 0] > -.32) & (P[:, 0] < .30), e, 0) * .14
    c = .118 - np.hypot(P[:, 0] - (.164 + .22 * (P[:, 2] - .547)), P[:, 1]); c = np.where((P[:, 2] > .56) & (P[:, 2] < .78), c, 0)
    return np.maximum(np.maximum(e, c), 0)
YM, ZM, CL = 0.262, 0.795, 0.009
def solve(i, trees, xlim, starts, n=36, zmax=ZM):
    lo, hi = CE.LIM.T; lo = lo + 1e-4; hi = hi - 1e-4
    def res(q, full=False):
        P, r = points(i, q)
        d = TREE.query(P)[0] - r - CL
        for t in trees: d = np.minimum(d, t.query(P)[0] - r - CL)
        dep = np.maximum(inside_boxes(P), core(P))
        d = np.where(dep > 0, -dep - r, d)
        own = -np.sign(P[len(P) // 3:, 1].mean() + 1e-9)
        side = 1 if i <= 3 else -1
        mid = np.minimum(side * P[:, 1] - r - 0.004, 0)
        ld = np.abs(CE.joint_torques(i, q, bp, bR, (0.426, 0.0689))) / CE.RATED
        out = np.maximum(np.abs(P[:, 1]) + r - YM, 0); top = np.maximum(P[:, 2] + r - zmax, 0); bot = np.maximum(.33 - P[:, 2] + r, 0)
        xx = np.maximum(P[:, 0] + r - xlim[1], 0) + np.maximum(xlim[0] - P[:, 0] + r, 0)
        if full: return dict(gap=float((d + CL).min()), y=float((np.abs(P[:, 1]) + r).max()), z=float((P[:, 2] + r).max()), x=(float((P[:, 0] - r).min()), float((P[:, 0] + r).max())), load=float(ld.max()), mid=float((side * P[:, 1] - r).min()))
        return np.r_[np.minimum(d, 0) * 30, mid * 30, out * 30, top * 30, bot * 20, xx * 20, np.maximum(ld - .9, 0) * .8, 0.002 * q]
    best = None
    for st in starts + [rng.uniform(lo, hi) * rng.uniform(.3, .9) for _ in range(n)]:
        s = least_squares(res, np.clip(st, lo, hi), bounds=(lo, hi), max_nfev=60, diff_step=1e-3)
        if best is None or s.cost < best[0]: best = (s.cost, s.x)
    s = least_squares(res, best[1], bounds=(lo, hi), max_nfev=300, diff_step=1e-4)
    return s.x, float(s.cost), res(s.x, True)


T4 = np.radians([-59.0, 30.0, 4.4, 77.8, 98.4, 62.3, 32.9, -42.5])     # today's "hands meet" pose of the front pair
D_ = np.radians
STARTS = {3: [D_([-10, 0, 20, 0, -10, 0, 0, 0]), D_([-25, 20, 20, 10, 5, 0, 0, 0])], 2: [D_([-59, 20, -30, 80, 20, 40, 0, 0]), D_([-40, 30, -40, 90, 40, 20, 30, 0])],
          0: [T4, D_([-30, -10, 60, 0, 60, 0, 40, 0])], 1: [D_([-59, -20, 40, -60, 20, -20, 20, 0]), D_([-45, -30, 20, -80, 40, 20, 40, 0])]}
for _f in (0,):
    _p = os.path.join(HERE, "arm_tuck.json")
    if os.path.exists(_p):
        for _k, _v in json.load(open(_p)).items(): STARTS[int(_k)].append(D_(_v["q_deg"]))
XL = {3: (-.80, .20), 2: (-.72, .35), 1: (-.4, .66), 0: (0.0, .66)}
if __name__ == "__main__":
    # one seed per process: python3 arm_tuck.py SEED -> arm_tuck_SEED.json; "pick" keeps the best
    if sys.argv[1] == "pick":
        import glob
        c = sorted((sum(v["cost"] for v in json.load(open(f)).values()), f) for f in glob.glob(os.path.join(HERE, "arm_tuck_[0-9]*.json")) if len(json.load(open(f))) == 4)
        print(c[:4]); json.dump(json.load(open(c[0][1])), open(os.path.join(HERE, "arm_tuck.json"), "w"), indent=1); sys.exit()
    seed = int(sys.argv[1]); rng = np.random.default_rng(seed); order = [[3, 2, 0, 1], [3, 0, 1, 2], [3, 1, 2, 0], [3, 2, 1, 0]][seed % 4]
    q = {}; cloud = {}
    def cl(i): m = arm_mesh(i, q[i]); return cKDTree(np.asarray(trimesh.sample.sample_surface(m, 9000, seed=0)[0]))
    info = {}; cost = {}
    for i in order:
        q[i], cost[i], info[i] = solve(i, [cloud[j] for j in cloud], XL[i], STARTS[i], n=12); cloud[i] = cl(i); print(seed, "arm", i, "%.4f" % cost[i], flush=True)
    for it in range(4):                                       # every arm again, against all the others
        for i in sorted(order, key=lambda k: -cost[k]):
            x, c, inf = solve(i, [cloud[j] for j in cloud if j != i], XL[i], [q[i], q[i] + rng.normal(0, .2, 8), q[i] + rng.normal(0, .5, 8)], n=2)
            if c <= cost[i] or it == 3: q[i], cost[i], info[i] = x, c, inf; cloud[i] = cl(i)
        json.dump({str(i): dict(q_deg=np.degrees(q[i]).round(2).tolist(), cost=cost[i], **info[i]) for i in q}, open(os.path.join(HERE, "arm_tuck_%d.json" % seed), "w"), indent=1)
        print(seed, "pass", it, {i: round(cost[i], 4) for i in q}, {i: round(info[i]["gap"] * 1e3, 1) for i in q}, "z", round(max(v["z"] for v in info.values()), 3), "y", round(max(v["y"] for v in info.values()), 3), flush=True)
        if max(cost.values()) < 1e-3: break
