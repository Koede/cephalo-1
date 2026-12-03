"""Grip-point reach search for the shovel (as shovel_search.py) with an arm-load score.
For each candidate pair of grip points (upper on arm 2, lower on arm 6, body frame) both arms track the dig cycle by IK with
the grip axis on the shaft; we record the worst joint range use (|q| / limit) and the static load rms / rated of every arm joint
over the cycle (gravity on the arm, the hand (mass, COM), and 0.3 kg of shovel at each grip point: calibrated on the
hand3e baseline run, arm 2 j5 static 1.45 vs 1.42 logged).
Objective: minimise the worst static load ratio of the two arms (arm 2 j5 is the flagged one) with every joint inside 80 % of
its range and the IK errors small.
usage: H3_CLOCK=45 N=150 python3 shovel_search2.py <out.json> [seed]"""
import os, sys, runpy, json, numpy as np
OUT = sys.argv[1]; SEED = int(sys.argv[2]) if len(sys.argv) > 2 else 2
os.environ.update(CEPH_MONITOR="0", H3_FINGERS="1", QUAD_FILE=f"_ss2_stub_{os.getpid()}.py", H3_SPIN="opp", Q_TASK="shovel", SS2_OUT=OUT, SS2_SEED=str(SEED))
open(os.environ["QUAD_FILE"], "w").write(r'''
import runpy, numpy as np, os, json, time
ns = runpy.run_path('quad4r.py', run_name='notmain')
C = ns['C']; ik_g = ns['ik_g']; err = ns['ik_g_err']; Z0 = ns['Z0']; az = ns['az']; kf = ns['kf']; HM = ns['HM']
import hand3_params as HP
bp = np.array([0, 0, Z0]); lead = HM.seat(0.014) + 0.0005; LIMA = np.abs(C.LIM).max(1); g = np.array([0, 0, -C.G])
M_SH = float(os.environ.get("SS2_MSH", "0.3")); CL_MIN = float(os.environ.get("SS2_CLEAR", "22"))
def offs(out_az):
    down = np.array([0, 0, -0.08]); out = 0.05 * az(out_az); up = np.array([0, 0, 0.06]); side = 0.08 * az(out_az + 90)
    keys = [(0.0, np.zeros(3)), (1.2, down), (2.0, down + out), (2.9, up + out), (3.5, up + side), (4.2, np.zeros(3))]
    return [kf(c, keys) for c in np.arange(0, 4.2, 0.07)]
def load(i, q):
    _, (Rt, pt) = C.arm_fk(i, q, bp, np.eye(3))
    tau = C.joint_torques(i, q, bp, np.eye(3), HP.M_HAND * g, pt + Rt[:, 0] * HP.COM)
    tau -= C.joint_torques(i, q, bp, np.eye(3), C.M_POD * g, pt + Rt[:, 0] * 0.024, acc=np.zeros(3))
    tau += C.joint_torques(i, q, bp, np.eye(3), M_SH * g, pt + Rt[:, 0] * lead, acc=np.zeros(3))
    return tau / C.RATED
import states4 as ST
QF = ns['B4'].Q_FLY; ARMS_FLY = {i: ST.arm_pts(i, bp, np.eye(3), QF, np.zeros(8)) for i in range(8) if i not in (2, 6)}
HR, HL_ = float(os.environ.get("H3C_R", "0.055")), float(os.environ.get("H3C_L", "0.110"))
def seg_pt(a, b, P):
    ab = b - a; s = np.clip(((P - a) @ ab) / (ab @ ab), 0, 1); return np.linalg.norm(P - (a + s[:, None] * ab), axis=1)
def clear(i, q):
    """hand_clear.py's hand-to-arm clearance (hand body as a cylinder on the wrist) against the flyer arms in their flight pose."""
    _, (Rt, pt) = C.arm_fk(i, q, bp, np.eye(3)); a, b = pt, pt + Rt[:, 0] * HL_
    return min(float((seg_pt(a, b, P) - r - HR).min()) for P, r, _ in ARMS_FLY.values())
def score(U, L, nstart=8):
    ex = (L - U) / np.linalg.norm(L - U); haz = np.degrees(np.arctan2(ex[1], ex[0])); O = offs(haz + 66)
    info = {}
    for i, G in ((2, U), (6, L)):
        best = None; rng = np.random.default_rng(i)
        for s in range(nstart):
            q = np.radians([-40, 0, 40, 0, 20, 0, 0, 0]) + (rng.normal(0, 0.5, 8) if s else 0)
            for _ in range(120): q = ik_g(i, G + bp, ex, q, q, bp, np.eye(3), lead, w_reg=0.002)
            q0 = q.copy(); rngu = 0; e0 = 0; e1 = 0; T = []; cl = 9.0
            for o in O:
                for _ in range(4): q = ik_g(i, G + o + bp, ex, q, q, bp, np.eye(3), lead)
                e = err(i, q, G + o + bp, ex, bp, np.eye(3), lead)
                rngu = max(rngu, np.abs(q / LIMA).max()); e0 = max(e0, e[0]); e1 = max(e1, e[1]); T.append(load(i, q)); cl = min(cl, clear(i, q))
            th = np.sqrt((np.array(T) ** 2).mean(0))
            w = rngu + 20 * e0 + 0.1 * e1
            if best is None or w < best[0]: best = (w, dict(range=float(rngu), err_mm=float(e0 * 1e3), err_deg=float(e1), th=[float(x) for x in th], clear_mm=float(cl * 1e3), q0=q0.tolist()))
        info[i] = best[1]
    th_max = max(max(info[2]["th"]), max(info[6]["th"]))
    rng_max = max(info[2]["range"], info[6]["range"]); e_mm = max(info[2]["err_mm"], info[6]["err_mm"]); e_deg = max(info[2]["err_deg"], info[6]["err_deg"])
    cl_min = min(info[2]['clear_mm'], info[6]['clear_mm'])
    pen = 10 * max(rng_max - 0.80, 0) + 0.5 * max(e_mm - 2, 0) + 0.2 * max(e_deg - 2, 0) + 0.05 * max(CL_MIN - cl_min, 0)
    return th_max + pen, dict(th_max=th_max, clear_mm=cl_min, j5_arm2=info[2]["th"][5], range=rng_max, err_mm=e_mm, err_deg=e_deg, haz=float(haz), arms={str(k): v for k, v in info.items()})
ex_z = lambda U, L: ((L - U) / np.linalg.norm(L - U))[2]
def valid(U, L):
    Ls = np.linalg.norm(L - U)
    if not 0.30 <= Ls <= 0.50 or L[2] > U[2] - 0.08 or L[2] + ex_z(U, L) * 0.38 + Z0 < 0.08: return False
    ex = (L - U) / Ls; s = np.linspace(-0.06, Ls + 0.38, 60); P = U + s[:, None] * ex
    return np.min(np.linalg.norm(P[:, :2], axis=1)[(P[:, 2] > -0.45)]) >= 0.085
rng = np.random.default_rng(int(os.environ["SS2_SEED"])); res = []; out = os.environ["SS2_OUT"]
def rec(U, L, tag):
    sc, inf = score(U, L); res.append(dict(score=sc, U=U.tolist(), L=L.tolist(), tag=tag, **inf))
    print(tag, round(sc, 3), "j5a2", round(inf["j5_arm2"], 2), "clr", round(inf["clear_mm"], 1), "rng", round(inf["range"], 2), "err", round(inf["err_mm"], 1), round(inf["err_deg"], 1), np.round(U, 3), np.round(L, 3), flush=True)
    res.sort(key=lambda r: r["score"]); json.dump(dict(clock=float(os.environ.get("H3_CLOCK", "45")), res=res[:12]), open(out, "w"), indent=1)
U0 = np.array([0.1374, 0.1792, -0.0850]); L0 = np.array([0.1614, -0.1208, -0.2876])
rec(U0, L0, "current")
for k, (u, l) in enumerate(json.loads(os.environ.get("SS2_SEEDS", "[]"))): rec(np.array(u), np.array(l), f"seed{k}")
for n in range(int(os.environ.get('N', '100'))):
    U = rng.uniform(0.20, 0.50) * az(90 + rng.uniform(-60, 60)) + np.array([0, 0, rng.uniform(-0.45, -0.05)])
    L = rng.uniform(0.20, 0.50) * az(270 + rng.uniform(-60, 60)) + np.array([0, 0, rng.uniform(-0.60, -0.20)])
    if valid(U, L): rec(U, L, f"r{n}")
for it in range(int(os.environ.get('NL', '60'))):                      # local refinement around the best few
    b = res[min(int(rng.integers(0, 3)), len(res) - 1)]; sig = 0.03 if it < 30 else 0.015
    U = np.array(b["U"]) + rng.normal(0, sig, 3); L = np.array(b["L"]) + rng.normal(0, sig, 3)
    if valid(U, L): rec(U, L, f"l{it}")
print("BEST", json.dumps({k: res[0][k] for k in ("score", "U", "L", "j5_arm2", "range", "err_mm", "err_deg", "haz")}))
''')
sys.argv = ["quad_h3.py", "low", "quad4_g.json"]
try: runpy.run_path("quad_h3.py", run_name="__main__")
finally: os.remove(os.environ["QUAD_FILE"])
