"""Centauri-1 body-side geometry for the leap clearance check, in the body (torso) frame of the leap model (metres,
x forward, y left, z up, origin on the floor under the body in the stand pose; front hip of the old legs at (219, 368)).

Built exactly as project-docs/claude/code/centaur_render_scene2.py builds the render scene (EQUO_S = 0.75), minus the
old legs_v2 legs (the rev C legs replace them):
  * shell     chassis v4 body shell (C4.shell)                        * trim   seams, pod caps, LED ring (C4.shell_trim)
  * receiver  neck receiver cartridge (crown, throat, sheath block), horns, grab and rim posts (C3.girdle, 'neck receiver')
  * frame     girdle cross tube, struts, keel tubes, packs, controller deck (inside the shell)
  * c2_body   Cephalo-2 turret, plate, cage, rotor in "bars" mode, camera bays, ports (cephalo2 CAD, docked)
  * arm0..7   Cephalo-2 arms with connector and hand3: front pair (0, 7) in the re-solved T4 "hands meet" pose,
              the six raised as fans (Q_GUARD), as in render_scene2.py.  The repo's hand3_mesh.py has no parked-rotor
              angle, so the six fans are drawn at spin 0 (render: 10..35 deg); the front pair is at spin 0 in both.
The tail is left out: its pose comes from tailarm_checks.json, which is not in the repo.

python3 body_scene.py  (after ./setup_workspace.sh)  ->  body_scene.npz  (per part: <name>_v, <name>_f)"""
import sys, os, io, contextlib
os.environ.setdefault("EQUO_S", "0.75")
HERE = os.path.dirname(os.path.abspath(__file__))
OD = os.environ.get("OCTODRONE", "/home/claude/octodrone")
sys.path[:0] = [OD + "/ceph2", OD, OD + "/centaur", OD + "/centaur/legs_v2", OD + "/centaur/arms_scale", OD + "/hippos"]
import numpy as np
import trimesh
import sk3d
with contextlib.redirect_stdout(io.StringIO()):
    import chassis_v3 as C3, chassis_v4 as C4, legs_v2_study as LS, arm_scale_study as AS
import sff_core as SFF
os.chdir(OD + "/ceph2")                     # xlclaw_cad cache lives there
import cephalo4 as CE, viz4_arm as VA, scabbard as SB, turretcams as TC, hand3_mesh as H3M
from geom import Scene, frustum
# xlpod4 (the XL claw-prop pods) is not needed: every arm carries hand3
S = C3.S
assert abs(S - 0.75) < 1e-9, S


class Rec(sk3d.Scene):
    """records polygons with the current part name (sc.part) so each body part becomes its own mesh"""
    def __init__(s):
        super().__init__(); s.part = "frame"; s.parts = []; s._grp = None
    def poly(s, pts, fc="#888888", alpha=1.0, ec=None, shade=True):
        s.polys.append(np.asarray(pts, float)); s.cols.append((fc, alpha)); s.parts.append(s._grp or s.part)
    def group(s, name): s._grp = "receiver" if name == "neck receiver" else None
    def ungroup(s): s._grp = None


sc = Rec()
PACK_X = -0.104                                              # as render_scene2.py
_zlo = C4.sections()[0]; PACK_Z = float(max(np.interp(xx, C4.XS, _zlo) for xx in np.linspace(PACK_X - 0.08, PACK_X + 0.08, 9))) + 0.054
C3.GIRDLE_W, C3.GIRDLE_Y, C3.PACK_Z, C3.KEEL_TAIL, C3.PACK_X = 0.118 * S, C3.Y_LEG_F - C3.ACT_OUT_IN - C3.HIPF_L, PACK_Z, 0.012, PACK_X
C3.DECK_X, C3.DECK_Z = PACK_X, PACK_Z + 0.037
# girdle: everything is frame except the receiver group; the horns / posts are drawn after ungroup, tag them by colour
n0 = len(sc.polys); C3.girdle(sc)
for i in range(n0, len(sc.polys)):
    if sc.parts[i] == "frame" and sc.cols[i][0] in ("#c9661f", "#7b8794", C3.GRAB_POST_COL): sc.parts[i] = "receiver"
sc.part = "shell"; C4.shell(sc, rings=False)
sc.part = "trim"; C4.shell_trim(sc)

PARTS = {}
def add(name, m):
    PARTS.setdefault(name, []).append(m)
for name in sorted(set(sc.parts)):
    tris = []
    for pts, p in zip(sc.polys, sc.parts):
        if p != name or len(pts) < 3: continue
        for i in range(1, len(pts) - 1): tris.append([pts[0], pts[i], pts[i + 1]])
    t = np.asarray(tris).reshape(-1, 3)
    add(name, trimesh.Trimesh(t, np.arange(len(t)).reshape(-1, 3), process=True))

def man_tm(man, scale=1e-3):
    me = man.to_mesh()
    return trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3] * scale, np.asarray(me.tri_verts), process=False)

# ------------------------------------------------------------------ Cephalo-2 body CAD, docked (render_scene2.py)
with contextlib.redirect_stdout(io.StringIO()):
    _T, Hh = AS.tasks(S)
bp, bR = Hh["oct_p"], Hh["oct_R"]
TB = np.eye(4); TB[:3, :3] = bR; TB[:3, 3] = bp
def body(man):
    m = man_tm(man); m.apply_transform(TB); add("c2_body", m)
body(TC.shell_with_windows()); body(SB.plate_solid()); body(SB.cage_solid()); body(SB.motor_solid())
body(SB.four(SB.latch_pin(0.0), 45.0))
A = TC.assembly()
for key in ("cradle", "bridge", "bezel", "board", "module", "heatsink", "disc"):
    ms = [v for k, v in A.items() if k.endswith("_" + key)]
    if ms: body(SB.union(ms))
rot = SB.rotating(SB.BETA_H, SB.U_DOCK, psi=0.0)
body(rot.pop("hub")); body(SB.union([v for k, v in rot.items() if k.startswith("barrel")]))
body(SB.union([v for k, v in rot.items() if k.startswith("blade")]))
rods, zt = SB.rods_solid(SB.BETA_H); body(rods + SB.fold_ring(zt)); body(SB.elevator_solid(SB.U_DOCK))
psc = Scene()
for i in range(8):
    a = np.radians(22.5 + 45 * i); d = np.array([np.cos(a), np.sin(a), 0])
    psc.add(frustum(d * 0.100 + [0, 0, 0.039], d * 0.110 + [0, 0, 0.039], 0.031, 0.031, (0.2, 0.2, 0.2), n=40))
for V, F, Cc, _ in psc.prims:
    m = trimesh.Trimesh(V, F, process=False); m.apply_transform(TB); add("c2_body", m)

# ------------------------------------------------------------------ arms, connectors, hand3 (render_scene2.py, unchanged)
AS.LEAD = 0.0099 + 0.120
_chest = Hh["sh"][:, :, 0].max(); T4Y = float(os.environ.get("T4Y", "0.080"))
with contextlib.redirect_stdout(io.StringIO()):
    _t4 = AS.solve(Hh, AS.AZ_R, np.array([_chest + 0.20, T4Y, Hh["oct_p"][2] - 0.15]), S)
assert _t4["ok"], _t4
from scipy.optimize import least_squares
POD_H3 = (0.426, 0.0099 + 0.059)
def _load(q): return np.abs(CE.joint_torques(0, q, bp, bR, POD_H3)) / CE.RATED
_tgt = np.array([_chest + 0.20, T4Y, Hh["oct_p"][2] - 0.15]); _lo, _hi = AS.LIM.T
_HV = np.vstack([m.vertices for m, _ in H3M.hand(lag=0.0, fold=(28, 40, 35))]) * 1e-3
_HV = _HV[np.random.default_rng(0).choice(len(_HV), 600, replace=False)]
def _hand_pts(q):
    _segs, (Rt, pt) = CE.arm_fk(0, q, bp, bR); u = Rt[:, 0]
    return _HV @ np.stack([Rt[:, 1], Rt[:, 2], u], 1).T + pt + u * (-SFF.P["flange_bot"] + SFF.P["gap"]) * 1e-3
def _res(q, w):
    pts, hand, _R = AS.arm_fk(AS.AZ_R, q, bp, bR); P_, r_ = AS.capsules(pts)
    cl = np.minimum(AS.shell_dist(Hh, P_), AS.leg_dist(Hh, P_, 0.045 * S)) - r_ - AS.CLEAR
    hy = np.r_[_hand_pts(q)[:, 1] - 0.005, P_[:, 1] - r_ - 0.015]
    return np.concatenate([(hand - _tgt) * 10, np.minimum(cl, 0) * 20, np.minimum(hy, 0) * 40, w * np.maximum(_load(q) - 0.80, 0), 0.003 * q])
_best = None
for _st in [_t4["q"], np.radians([-55, 0, 40, 0, 20, 0, 30, 0]), np.radians([-59, 10, 60, -10, 30, 0, 20, 0]), np.radians([-40, 0, 0, 0, 60, 0, 40, 0])]:
    for _w in (1.0, 3.0):
        _s = least_squares(lambda q: _res(q, _w), np.clip(_st, _lo + 1e-6, _hi - 1e-6), bounds=(_lo, _hi), max_nfev=400)
        pts, hand, _R = AS.arm_fk(AS.AZ_R, _s.x, bp, bR); P_, r_ = AS.capsules(pts)
        _cl = min((AS.shell_dist(Hh, P_) - r_).min(), (AS.leg_dist(Hh, P_, 0.045 * S) - r_).min()); _err = np.linalg.norm(hand - _tgt)
        if _err < 0.005 and _cl >= AS.CLEAR - 0.002 and _hand_pts(_s.x)[:, 1].min() >= 0.004 and (_best is None or _load(_s.x).max() < _best[0]): _best = (_load(_s.x).max(), _s.x)
q4 = _best[1]
Q_GUARD = np.radians([-35, 0, -85, 0, 90, 0, -50, 0])
ARM_Q = {0: q4, 7: q4 * np.array([1, -1, 1, -1, 1, -1, 1, -1])}
for i in range(1, 7): ARM_Q[i] = Q_GUARD
SPIN = [float(x) for x in os.environ.get("H3_SPIN", "0,10,30,15,35,20,5,0").split(",")]
LEN_BASE = (-SFF.P["flange_bot"] + SFF.P["gap"]) * 1e-3
SOCK, BASE = man_tm(SFF.arm_socket()), man_tm(SFF.hand_base())
for i in range(8):
    asc = Scene()
    segs, (Rt, pt) = VA.arm_body(asc, i, bp, bR, ARM_Q[i])
    u = Rt[:, 0]
    Rc = np.stack([Rt[:, 1], np.cross(-u, Rt[:, 1]), -u], 1)
    T4 = np.eye(4); T4[:3, :3] = Rc; T4[:3, 3] = pt
    for mm in (SOCK, BASE): m = mm.copy(); m.apply_transform(T4); add(f"arm{i}", m)
    p0 = pt + u * LEN_BASE
    Th = np.eye(4); Th[:3, :3] = np.stack([Rt[:, 1], Rt[:, 2], u], 1); Th[:3, 3] = p0
    Th = Th @ np.diag([1e-3, 1e-3, 1e-3, 1.0])
    fold = (28, 40, 35) if i in (0, 7) else (0, 0, 0)
    for m, c in H3M.hand(lag=0.0, fold=fold):     # the repo's hand3_mesh has no parked-rotor `spin` (front pair: spin 0 anyway)
        m = m.copy(); m.apply_transform(Th); add(f"arm{i}", m)
    for V, F, Cc, _ in asc.prims: add(f"arm{i}", trimesh.Trimesh(V, F, process=False))

out = {}
for name, lst in PARTS.items():
    m = trimesh.util.concatenate(lst)
    out[name + "_v"] = np.asarray(m.vertices, np.float32); out[name + "_f"] = np.asarray(m.faces, np.int32)
out["_meta"] = np.array([f"EQUO_S={S}", f"oct_p={bp.tolist()}", f"q4_deg={np.degrees(q4).round(1).tolist()}"])
np.savez_compressed(os.path.join(HERE, "body_scene.npz"), **out)
print("parts:", {k: len(v) for k, v in PARTS.items()})
print("triangles:", sum(len(out[k]) for k in out if k.endswith("_f")))
