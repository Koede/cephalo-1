#!/usr/bin/env python3
"""Rev A export: mechanism joint limits fed back into the leg study and the motions, shoulder / hip pods sized from the
CAD envelope, and the viewer data (parts in rest coords, joint tree, per-frame joint parameters).
    python3 legs_cad_export.py -> viewer/legs_data.js, legs_cad_summary.json"""
import os, sys, io, json, contextlib
import numpy as np
os.environ.setdefault("EQUO_S", "0.75")
sys.path[:0] = ["/home/claude/octodrone", "/home/claude/octodrone/centaur"]
import hippos_legs_cad as C
HERE = os.path.dirname(os.path.abspath(__file__)); D = 180 / np.pi
LIM = dict(fore=dict(q1=132.0, fold=140.0), hind=dict(q1=146.0))            # from legs_cad_checks (>= 2 mm everywhere)
CADM = json.load(open(os.path.join(HERE, "legs_cad.json")))
with contextlib.redirect_stdout(io.StringIO()):
    import legs_v3_frames as FR
    import chassis_v3 as C3, chassis_v4 as C4
S = FR.S

def r_at(m, q1_deg):
    return float(np.hypot(*m.foot(np.array([0.0, q1_deg / D]))))
_old = S.h_min
def h_min(m):
    lim = LIM["fore"]["q1"] if m.l2 < 0.125 else LIM["hind"]["q1"]
    return max(_old(m), r_at(m, lim))
S.h_min = h_min
# the built configuration, checked at the CAD mass (not re-picked): RS03 fore pivots, RS06 elsewhere, 36T:54T shoulder belt, 1:1 stifle rod
ACTS = dict(hip={"front": "RobStride 03", "rear": "RobStride 06"}, knee={"front": "RobStride 06", "rear": "RobStride 06"},
            abd={"front": "RobStride 06", "rear": "RobStride 02"}, ratio={"front": 1.5, "rear": 1.0})
M_OTHER = 33.4 - S.M_LEGS_NOW                                  # everything but the legs (octopus, body, packs, tail), est.
def evaluate(acts, m_legs, rear_hip=None):
    acts = json.loads(json.dumps(acts))
    if rear_hip: acts["hip"]["rear"] = rear_hip
    S.M_TOTAL["B"] = M_OTHER + m_legs
    rows = []
    for leg in ("front", "rear"):
        S.RATIO_NOW[("B", leg)] = acts["ratio"][leg]
        for case, (rms, pk) in S.joint_cases("B", leg, acts).items():
            for j, jn in enumerate(("hip", "knee")):
                a = S.ACT[acts[jn][leg]]; ratio = acts["ratio"][leg] if jn == "knee" else 1.0; eff = S.BELT_EFF if ratio > 1 else 1.0
                m = min(a["rated"] * ratio * eff / max(rms[j], 1e-6) / 1.2 if case in S.CORE else 99, a["peak"] * ratio * eff / max(pk[j], 1e-6) / 1.1)
                rows.append((round(float(m), 2), leg, case, "pivot" if jn == "hip" else "joint", round(float(rms[j]), 1), round(float(pk[j]), 1)))
    rows.sort()
    return dict(total=S.M_TOTAL["B"], worst=rows[:6], jump_mm=S.max_jump("B", acts)[0] * 1e3, fails=[r for r in rows if r[0] < 1.0])
with contextlib.redirect_stdout(io.StringIO()):
    R = S.study(); FR.RES = R
O = S.OPT["B"]
ev = evaluate(ACTS, CADM["four_legs"])
ev03 = evaluate(ACTS, CADM["four_legs"] + 2 * (0.880 - 0.621), rear_hip="RobStride 03")
S.h_min = _old; ev_nolim = evaluate(ACTS, CADM["four_legs"]); S.h_min = h_min
S.M_TOTAL["B"] = ev["total"]; FR.RES["B"]["jump"] = S.max_jump("B", ACTS)
summ = dict(mass_total=ev["total"], four_legs=CADM["four_legs"], acts=ACTS, jump_mm=ev["jump_mm"], jump_mm_without_flex_limit=ev_nolim["jump_mm"], worst=ev["worst"], fails=ev["fails"],
            with_rs03_rear_hips=dict(total=ev03["total"], worst=ev03["worst"][:3], fails=ev03["fails"], jump_mm=ev03["jump_mm"]),
            limits=LIM, kneel_pivot_mm={l: S.kneel_height("B", l) * 1e3 for l in ("front", "rear")})
print(json.dumps(summ, indent=1, default=float))

# ---------------------------------------------------------------- motions within the limits
PH = {"trot": (0.0, 0.5, 0.5, 0.0), "walk": (0.0, 0.5, 0.75, 0.25)}
_kn = FR.kneel
MOT = dict(stand=FR.stand("B"), walk=FR.gait("B", "walk", PH["walk"]), trot=FR.gait("B", "trot", PH["trot"]), gallop=FR.best_gallop("B"),
           jump=FR.jump("B"), rear=FR.rear("B"), kneel=FR.kneel("B"))
def ang(v): return np.degrees(np.arctan2(v[0], -v[1]))
frames = {}; over = {}
for mot, frs in MOT.items():
    out = []
    for fr in frs[::2] if len(frs) > 1 else frs:
        th = np.degrees(fr["body"][2]); legs = []
        for i, pts in enumerate(fr["legs"]):
            kind = "fore" if i < 2 else "hind"
            P = np.array([[p[0], p[2]] for p in pts]); s = [ang(P[k + 1] - P[k]) for k in range(len(P) - 1)]
            q0, q1 = s[0] - th, s[0] - s[1]; fold = (s[2] - s[3]) if kind == "fore" else 0.0
            fold = min(fold, LIM["fore"]["fold"])
            if q1 > LIM[kind]["q1"] + 0.5: over[(mot, kind)] = max(over.get((mot, kind), 0), q1)
            q1 = min(q1, LIM[kind]["q1"])
            legs.append([round(q0, 2), round(q1, 2), round(fold, 2), int(P[-1][1] < 0.006)])
        out.append(dict(b=[round(fr["body"][0] * 1e3, 1), round(fr["body"][1] * 1e3, 1), round(th, 2)], l=legs))
    frames[mot] = out
print("frames over the flex limit (clamped):", {f"{k[0]} {k[1]}": round(v) for k, v in over.items()})
summ["clamped"] = {f"{k[0]} {k[1]}": round(v) for k, v in over.items()}

# ---------------------------------------------------------------- pods from the CAD envelope
N_EXP, WALL = 6.0, 6.5
def pod_for(kind):
    L = C.FORE if kind == "fore" else C.HIND; piv = C.LEG[kind]["pivot"]
    pts = []
    for yaw in np.linspace(-25, 25, 7):
        for abd in np.linspace(-10, 10, 5):
            T = C.fk(C.TREE[kind], dict(yaw=yaw, abd=abd, q0=30.0, q1=85.0))
            for p in L.parts:
                if p["node"] in ("cradle", "yoke") or "joint motor" in p["name"] or "bracket, front" in p["name"]:
                    V, _ = C.mesh_of(p["solid"]); V = V[::3]
                    pts.append((np.c_[V, np.ones(len(V))] @ T[p["node"]].T)[:, :3])
            a = np.linspace(0, 2 * np.pi, 24, endpoint=False)                     # the upper segment's disc at the pivot, r 50
            disc = np.array([[50 * np.cos(t), y, 50 * np.sin(t), 1.0] for t in a for y in (-19, 21)])
            pts.append((disc @ T["yoke"].T)[:, :3])
    P = np.vstack(pts) + piv
    lo, hi = P.min(0) - WALL, P.max(0) + WALL; c = (lo + hi) / 2; A = (hi - lo) / 2
    for _ in range(300):
        if np.sum(np.abs((P - c) / A) ** N_EXP, 1).max() <= 1: break
        A = A * 1.01
    return c, A, P
pods = {}
blk_hw = C3.SHEATH_HW * 1e3
def blk_x(z):
    t = (C3.cc[1] * 1e3 - z) / C3.n_up[1]; ax = C3.cc[0] * 1e3 - C3.n_up[0] * t
    return ax - blk_hw / C3.n_up[1], ax + blk_hw / C3.n_up[1]
npz = "/home/claude/octodrone/centaur/scene2_notail.npz"; OCT = None
if os.path.exists(npz):
    Dz = np.load(npz); OCT = np.vstack([Dz[k] for k in Dz.files if k.startswith("o") and k.endswith("_v")]) * 1e3
for kind in ("fore", "hind"):
    c, A, P = pod_for(kind)
    info = dict(centre=c.round(1).tolist(), semi=A.round(1).tolist(), size=(2 * A).round(0).tolist(), top=round(float(c[2] + A[2]), 1), width_over=round(float(2 * (c[1] + A[1]))),
                inner_y=round(float(c[1] - A[1]), 1), x=(round(float(c[0] - A[0])), round(float(c[0] + A[0]))))
    if kind == "fore":
        # neck sheath block (box +-74 in y along the collar axis): pod inner face against it, over the pod's height
        zs = np.linspace(c[2] - A[2], min(c[2] + A[2], C3.cc[1] * 1e3), 25)
        overlap_x = [z for z in zs if z > (C3.cc[1] - C3.SHEATH_L * C3.n_up[1]) * 1e3 and blk_x(z)[1] > c[0] - A[0] and blk_x(z)[0] < c[0] + A[0]]
        info["to_neck_block"] = round(float((c[1] - A[1]) - blk_hw), 1) if overlap_x else None
        if OCT is not None:
            best = 1e9
            for side in (1, -1):
                v = np.sum(np.abs((OCT - c * [1, side, 1]) / A) ** N_EXP, 1) ** (1 / N_EXP)
                best = min(best, float((v.min() - 1) * A.min()))
            info["to_octopus"] = round(best, 1)
    if kind == "fore":
        L = C.FORE; piv = C.LEG[kind]["pivot"]; g = 1e9
        for p in L.parts:
            if p["node"] == "rocker":
                bb = p["solid"].bounding_box(); lo = np.array(bb[:3]) + piv; hi = np.array(bb[3:]) + piv
                for z in np.linspace(lo[2], hi[2], 9):
                    if z < (C3.cc[1] - C3.SHEATH_L * C3.n_up[1]) * 1e3 or z > C3.cc[1] * 1e3: continue
                    x0, x1 = blk_x(z); dx = max(x0 - hi[0], 0, lo[0] - x1); dy = max(lo[1] - blk_hw, 0)
                    g = min(g, np.hypot(dx, dy) if (dx > 0 or dy > 0) else -1.0)
        info["abduction_motor_and_brackets_to_neck_block"] = round(float(g), 1)
    # direct clearances of the swept parts themselves (the pod is only their cover): box intervals for the neck block,
    # nearest-point distance to the Cephalo-2 render meshes
    if kind == "fore":
        zb0, zb1 = (C3.cc[1] - C3.SHEATH_L * C3.n_up[1]) * 1e3, C3.cc[1] * 1e3
        Q = P[(P[:, 2] > zb0) & (P[:, 2] < zb1)]
        bx = np.array([blk_x(z) for z in Q[:, 2]])
        dx = np.maximum.reduce([bx[:, 0] - Q[:, 0], np.zeros(len(Q)), Q[:, 0] - bx[:, 1]]); dy = np.maximum(np.abs(Q[:, 1]) - blk_hw, 0)
        info["parts_to_neck_block"] = round(float(np.hypot(dx, dy).min()), 1)
        if OCT is not None:
            from scipy.spatial import cKDTree
            d = min(cKDTree(OCT).query(P * [1, sgn, 1])[0].min() for sgn in (1, -1))
            info["parts_to_octopus"] = round(float(d), 1)
    pods[kind] = info
    print(kind, "pod", info)
summ["pods"] = pods
gap_x = pods["fore"]["x"][0] - pods["hind"]["x"][1]; summ["pod_to_pod_x"] = gap_x
json.dump(summ, open(os.path.join(HERE, "legs_cad_summary.json"), "w"), indent=1, default=float)

# ---------------------------------------------------------------- viewer data
def pack(m):
    V, F = C.mesh_of(m)
    return dict(v=np.round(V, 2).ravel().tolist(), f=F.ravel().tolist())
data = dict(rev="A", kinds={}, frames=frames, stand=C.STAND, pods=pods, limits=LIM, summary=summ)
for kind, L in (("fore", C.FORE), ("hind", C.HIND)):
    data["kinds"][kind] = dict(pivot=C.LEG[kind]["pivot"].tolist(), delta=C.LEG[kind]["delta"],
                               nodes={n: dict(parent=v[0], o=v[1], axis=v[2], coef=v[3], const=v[4]) for n, v in C.TREE[kind].items()},
                               parts=[dict(name=p["name"], node=p["node"], group=p["group"], col=p["col"], **pack(p["solid"])) for p in L.parts],
                               struts=[dict(name=s["name"], a=[s["a"][0], [float(x) for x in s["a"][1]]], b=[s["b"][0], [float(x) for x in s["b"][1]]], r=s["r"], col=s["col"]) for s in L.struts],
                               toggles=[dict(name=t["name"], a=[t["a"][0], t["a"][1]], b=[t["b"][0], t["b"][1]], l=t["l"], r=t["r"], col=t["col"], side=t["side"]) for t in L.toggles])
Pg = C4.shell_points() * 1e3; nx, na = Pg.shape[:2]
F = []
for i in range(nx - 1):
    for k in range(na - 1):
        a, b, c_, d = i * na + k, i * na + k + 1, (i + 1) * na + k + 1, (i + 1) * na + k
        F += [a, b, c_, a, c_, d]
data["shell"] = dict(v=np.round(Pg.reshape(-1, 3), 1).ravel().tolist(), f=F)
data["octo"] = dict(c=((np.array(C3.cc) + np.array(C3.n_up) * 0.10) * 1e3).tolist(), r=120.0)
data["ref"] = [S.X_COM * 1e3, 300.0]
os.makedirs(os.path.join(HERE, "viewer"), exist_ok=True)
js = "window.LEGS = " + json.dumps(data, separators=(",", ":")) + ";"
open(os.path.join(HERE, "viewer", "legs_data.js"), "w").write(js)
print("legs_data.js", round(len(js) / 1e6, 2), "MB")
