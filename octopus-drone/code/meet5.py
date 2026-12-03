"""'Connect' from any state: two Cephalo-1 drones meet in mid-air, one flips upside down on the way (2026-11-12).

python3 meet5.py <case> [seed]   -> meet5_<case>.npz / .json, and claw5_init_<case>.json (the hand-over to claw5.py)
   cases: show (A hovering, B below and to the side, climbing at 0.6 m/s, tilted 20 deg), or rand<k> (random start)

Physics (numpy rigid bodies, 2 ms steps): both drones are free rigid bodies; mass 12.81 kg, COM and inertia follow the
arm configuration (tables from the solved paths: upright pose qA, the gimballed flip flip5_path.npz, the settle paths
into the docking layout flip5_settle.npz).  16 claw-props: thrust along each pod's axis from the arm pose, 60 ms lag,
0.3 .. 26.5 N, rotor reaction torque; a prop is gated off where its disc would pass within 10 mm of an arm or the body
(flip5_gate.npz).  Horizontal force by a common lean of the pod axes (<= 25 deg, the arm tips), yaw by a tangential
lean (<= 8 deg), as in the project's flight controller.  Gusts 0.5 N rms on each drone.
Not modelled: the reaction of the moving arms on the body (only their effect on COM and inertia), the time derivative
of the inertia, rotor wakes on each other, the battery.

The 'connect' planner (one call, from whatever state the two are in):
  1  roles: the lower drone becomes B (it flips and docks from below); A is the host
  2  both level out and kill their velocity along smooth (quintic) paths that start from their measured velocity
  3  A brakes to a hover point; B flies a single smooth path to a staging point 0.8 m under A's docking point,
     turns to A's heading and does the gimballed flip on the way (3.6 s, roll about its arm 0-4 axis), then climbs
     without stopping to the docking start (plates 200 mm apart, 45 deg turned): the climb blends into the stage end
  4  in the last 2.2 s both settle into the docking layout (7 props re-fanned, arm 0 out as a hand, prop stopped)
  5  the hand-over state goes to claw5.py (the claw clasp, reel-in and blade lock)
"""
import sys, json, os
import numpy as np
from scipy.optimize import lsq_linear
import cephalo4 as C
import scabbard as S
import dock_pose as DP
import refan as RF

DT = 0.002
G = 9.81
M = S.robot_mass()[0]
T_CEIL, T_MIN, TAU_T, QT = S.XL["T_MAX"], 0.3, 0.060, S.XL["Q_PER_T"]
SPIN = np.array([1, -1] * 4, float)
E_ROLL = np.array([np.cos(np.radians(22.5)), np.sin(np.radians(22.5)), 0.0])
RX = np.diag([1.0, -1.0, -1.0])
GAP0 = 0.200                                   # plate gap at the docking start (claw5)
LEAN_MAX, YAW_LEAN = np.radians(25), np.radians(8)
HANDS = int(os.environ.get("HANDS", 1))           # 2: arms 0 and 4 both become hands (frame lock), 6 props each
SUF = "" if HANDS == 1 else "2"
HAND_ARMS = [0] if HANDS == 1 else [0, 4]
F_GUST = 0.5


def rot(ax, a):
    ax = np.asarray(ax, float) / np.linalg.norm(ax); K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


def rotz(a):
    return rot([0, 0, 1.0], a)


def vee(M_):
    return np.array([M_[2, 1], M_[0, 2], M_[1, 0]])


def yaw_of(R):
    return float(np.arctan2(R[1, 0], R[0, 0]))


# ---------------------------------------------------------------- configuration tables
def config_table(Qpath, gate):
    """Per step: COM (body), inertia about COM (body), hub positions and axes (body), gate."""
    out = dict(com=[], I=[], hub=[], ax=[], gate=gate)
    for qs in Qpath:
        m, com, I = RF.drone_mass(list(qs))
        hubs = np.array([DP.hub(i, qs[i])[0] for i in range(8)]); axs = np.array([DP.hub(i, qs[i])[1] for i in range(8)])
        out["com"].append(com); out["I"].append(I + np.diag([0.012, 0.012, 0.010])); out["hub"].append(hubs); out["ax"].append(axs)
    return {k: np.array(v) for k, v in out.items()}


def build_tables():
    z = np.load("flip5_path.npz"); st = np.load(f"flip5_settle{SUF}.npz"); gt = np.load(f"flip5_gate{SUF}.npz")
    qA = np.tile(np.radians(json.load(open("dock_pose.json"))["qA"]), (8, 1))
    T = dict(up=config_table(qA[None], np.ones((1, 8))), flip=config_table(z["Q"], gt["flip"]),
             settleA=config_table(st["A"], gt["settleA"]), settleB=config_table(st["B"], gt["settleB"]))
    np.savez(f"meet5_tables{SUF}.npz", **{f"{k}_{kk}": v for k, d in T.items() for kk, v in d.items()})
    return T


def load_tables():
    try:
        z = np.load(f"meet5_tables{SUF}.npz")
    except FileNotFoundError:
        return build_tables()
    T = {}
    for k in z.files:
        a, b = k.split("_", 1); T.setdefault(a, {})[b] = z[k]
    return T


def interp(tab, s):
    n = len(tab["com"]) - 1; x = np.clip(s, 0, 1) * n; i = int(min(np.floor(x), n - 1)) if n > 0 else 0; f = x - i if n > 0 else 0.0
    j = min(i + 1, n)
    L = lambda a: a[i] * (1 - f) + a[j] * f
    ax = L(tab["ax"]); ax = ax / np.linalg.norm(ax, axis=1)[:, None]
    g = np.minimum(tab["gate"][i], tab["gate"][j]) if n > 0 else tab["gate"][0]
    return L(tab["com"]), L(tab["I"]), L(tab["hub"]), ax, g


# ---------------------------------------------------------------- smooth paths
class Quintic:
    """Per-axis quintic from (p0, v0, a0) to (p1, v1, a1) over T."""
    def __init__(self, t0, T, p0, v0, a0, p1, v1, a1):
        self.t0, self.T = t0, T
        p0, v0, a0, p1, v1, a1 = map(lambda x: np.atleast_1d(np.asarray(x, float)), (p0, v0, a0, p1, v1, a1))
        A = np.array([[1, 0, 0, 0, 0, 0], [0, 1, 0, 0, 0, 0], [0, 0, 2, 0, 0, 0],
                      [1, T, T ** 2, T ** 3, T ** 4, T ** 5], [0, 1, 2 * T, 3 * T ** 2, 4 * T ** 3, 5 * T ** 4], [0, 0, 2, 6 * T, 12 * T ** 2, 20 * T ** 3]])
        self.c = np.linalg.solve(A, np.vstack([p0, v0, a0, p1, v1, a1]))

    def __call__(self, t):
        x = np.clip(t - self.t0, 0, self.T)
        b = np.array([[1, x, x ** 2, x ** 3, x ** 4, x ** 5], [0, 1, 2 * x, 3 * x ** 2, 4 * x ** 3, 5 * x ** 4], [0, 0, 2, 6 * x, 12 * x ** 2, 20 * x ** 3]])
        out = b @ self.c
        if t - self.t0 > self.T:
            out[1:] = 0.0
        return out


class Chain:
    def __init__(self, segs):
        self.segs = segs

    def __call__(self, t):
        for s in self.segs:
            if t < s.t0 + s.T:
                return s(t)
        return self.segs[-1](t)


def smooth(x):
    x = np.clip(x, 0, 1); return x * x * x * (10 - 15 * x + 6 * x * x)


# ---------------------------------------------------------------- one drone
class Drone:
    def __init__(self, name, p_body, v, R, w, tabs):
        self.n = name; self.tabs = tabs
        self.cfg = ("up", 0.0)
        com, I, _, _, _ = interp(tabs["up"], 0)
        self.R = R.copy(); self.w = w.copy()                       # w: body frame
        self.p = p_body + R @ com; self.v = v.copy()                # COM state
        self.T = np.full(8, M * G / 8); self.ei = 0.0; self.ou = np.zeros(3)
        self.T_cmd = self.T.copy(); self.lean = np.zeros(3); self.tz_lean = 0.0; self.gate = np.ones(8)
        self.stop0 = 0.0                                            # 1 = prop 0 stopped (hand)

    def geom(self):
        tab, s = self.cfg
        com, I, hub, ax, g = interp(self.tabs[tab], s)
        return com, I, hub, ax, g

    def body_origin(self):
        com, *_ = self.geom()
        return self.p - self.R @ com

    def control(self, p_d, v_d, a_d, R_d, w_d=np.zeros(3)):
        com, I, hub, ax, g = self.geom()
        g = g.copy(); g[HAND_ARMS] *= (1 - self.stop0)
        self.gate += (g - self.gate) * min(1.0, DT / 0.25)               # props fade in/out over ~0.25 s
        kp, kd = np.array([4.0, 4.0, 5.0]), np.array([3.6, 3.6, 4.2])
        e, ev = p_d - self.p, v_d - self.v
        self.ei = float(np.clip(self.ei + e[2] * DT, -0.1, 0.1))
        F = M * (a_d + kp * e + kd * ev + np.array([0, 0, G + 1.0 * self.ei]))
        F[:2] = np.clip(F[:2], -M * 3.0, M * 3.0)
        # attitude: geometric PD (body frame)
        eR = 0.5 * vee(R_d.T @ self.R - self.R.T @ R_d)
        tau_b = I @ (-np.array([60.0, 60.0, 20.0]) * eR - np.array([14.0, 14.0, 7.0]) * (self.w - self.R.T @ R_d @ w_d)) + np.cross(self.w, I @ self.w)
        tau = self.R @ tau_b
        # common lean of the pod axes for the horizontal force
        Fz = max(F[2], 1.0)
        ell = F[:2] / Fz; nl = np.linalg.norm(ell)
        if nl > np.tan(LEAN_MAX):
            ell *= np.tan(LEAN_MAX) / nl
        self.lean = np.array([ell[0], ell[1], 0.0])
        A_w = self.R @ ax.T                                                       # world axes (3 x 8)
        U = A_w + self.lean[:, None]; U /= np.linalg.norm(U, axis=0)
        r = (self.R @ (hub - com).T)                                               # hub positions from the COM, world
        on = self.gate > 0.05
        hi = T_CEIL * np.clip(self.gate, 0, 1); lo = np.where(on, np.minimum(T_MIN, hi), 0.0)
        A = np.vstack([U[2], np.cross(r.T, U.T).T[:2], np.cross(r.T, U.T).T[2] + QT * SPIN * U[2]])
        b = np.array([Fz, tau[0], tau[1], tau[2]])
        W = np.diag([1.0, 6.0, 6.0, 0.0])
        Aa = np.vstack([W @ A, 0.02 * np.eye(8)]); bb = np.concatenate([W @ b, 0.02 * np.where(on, Fz / max(on.sum(), 1), 0.0)])
        sol = lsq_linear(Aa, bb, bounds=(lo, np.maximum(hi, lo + 1e-6)), method="bvls", max_iter=40)
        Tc = sol.x
        # yaw from a tangential lean of the active pods
        rh = r.copy(); rh[2] = 0
        arm = np.linalg.norm(rh, axis=0)
        auth = np.sin(YAW_LEAN) * (Tc * arm).sum()
        tz_res = tau[2] - (A[3] @ Tc)
        self.tz_lean = float(np.clip(tz_res, -auth, auth))
        self.T_cmd = Tc
        return U, r

    def step(self, F_ext=np.zeros(3)):
        com, I, hub, ax, g = self.geom()
        self.T += (self.T_cmd - self.T) * DT / TAU_T
        A_w = self.R @ ax.T; U = A_w + self.lean[:, None]; U /= np.linalg.norm(U, axis=0)
        r = self.R @ (hub - com).T
        F = (U * self.T).sum(1) + np.array([0, 0, -M * G]) + F_ext
        tau = np.cross(r.T, (U * self.T).T).sum(0) + (QT * SPIN * self.T * U).sum(1) + np.array([0, 0, self.tz_lean])
        self.v += F / M * DT; self.p += self.v * DT
        tb = self.R.T @ tau
        self.w += np.linalg.solve(I, tb - np.cross(self.w, I @ self.w)) * DT
        th = np.linalg.norm(self.w) * DT
        if th > 0:
            self.R = self.R @ rot(self.w, th)
        U_, s_, Vt = np.linalg.svd(self.R); self.R = U_ @ Vt


# ---------------------------------------------------------------- the connect manoeuvre
def plan(dA, dB):
    """Everything is planned once, at the 'connect' command, from the measured states."""
    yA = yaw_of(dA.R if dA.R[2, 2] > 0 else dA.R @ RX)
    T_stop = 3.0
    hA = dA.body_origin() + dA.v * 0.5 * T_stop                                    # A brakes to here (smoothly)
    hA[2] = max(hA[2], dB.p[2] + 0.5, 1.2)
    RA_end = rotz(yA)
    comA_end = interp(dA.tabs["settleA"], 1.0)[0]
    pA_goal = hA + RA_end @ comA_end
    RB_end = rotz(yA) @ rotz(np.radians(45)) @ RX                                  # B's docking attitude (claw5: rotz(45) @ RX in A's frame)
    oB_end = hA + RA_end @ np.array([0, 0, -GAP0])                                 # B's body origin at the docking start
    comB_end = interp(dB.tabs["settleB"], 1.0)[0]
    pB_goal = oB_end + RB_end @ comB_end
    stage = pB_goal + np.array([0, 0, -0.8])
    d_tr = np.linalg.norm(stage - dB.p)
    T_tr = float(np.clip(1.6 + d_tr / 0.55, 5.8, 9.0))                               # transit (contains the flip)
    T_cl = 3.4                                                                     # climb from the stage point
    vs = np.array([0, 0, 0.30])                                                    # through the stage point without stopping
    pathA = Quintic(0.0, max(T_stop, T_tr + T_cl - 0.5), dA.p, dA.v, np.zeros(3), pA_goal, np.zeros(3), np.zeros(3))
    pathB = Chain([Quintic(0.0, T_tr, dB.p, dB.v, np.zeros(3), stage, vs, np.zeros(3)),
                   Quintic(T_tr, T_cl, stage, vs, np.zeros(3), pB_goal, np.zeros(3), np.zeros(3))])
    yB0 = yaw_of(dB.R if dB.R[2, 2] > 0 else dB.R @ RX)
    dy = (yA - yB0 + np.pi) % (2 * np.pi) - np.pi
    t_flip0 = 1.0; T_flip = float(os.environ.get("T_FLIP", 4.2))
    t_end = T_tr + T_cl
    t_settle = t_end - 2.2
    assert t_settle - 0.8 > t_flip0 + T_flip
    return dict(yA=yA, yB0=yB0, dyaw=dy, pathA=pathA, pathB=pathB, t_flip0=t_flip0, T_flip=T_flip, T_tr=T_tr, T_cl=T_cl, t_end=t_end,
                t_settle=t_settle, RA_end=RA_end, RB_end=RB_end, hA=hA, oB_end=oB_end)


def run(case, seed=0):
    tabs = load_tables()
    rng = np.random.default_rng(seed)
    if case == "show":
        A0 = dict(p=np.array([0.0, 0.0, 1.6]), v=np.zeros(3), R=rotz(np.radians(20)), w=np.zeros(3))
        B0 = dict(p=np.array([1.3, -0.9, 0.7]), v=np.array([-0.1, 0.1, 0.6]), R=rotz(np.radians(-70)) @ rot([1, 0.3, 0], np.radians(20)), w=np.array([0, 0.2, 0]))
    else:
        def rnd_state(z_lo, z_hi):
            ax = rng.normal(size=3); ax[2] = 0
            return dict(p=np.r_[rng.uniform(-1.2, 1.2, 2), rng.uniform(z_lo, z_hi)], v=np.r_[rng.uniform(-0.8, 0.8, 2), rng.uniform(-0.6, 0.6)],
                        R=rotz(rng.uniform(-np.pi, np.pi)) @ rot(ax, np.radians(rng.uniform(0, 25))), w=np.radians(rng.uniform(-30, 30, 3)))
        while True:
            A0, B0 = rnd_state(0.8, 2.2), rnd_state(0.8, 2.2)
            if np.linalg.norm(A0["p"][:2] - B0["p"][:2]) > 1.2:
                break
    d1 = Drone("1", A0["p"], A0["v"], A0["R"], A0["w"], tabs); d2 = Drone("2", B0["p"], B0["v"], B0["R"], B0["w"], tabs)
    dA, dB = (d1, d2) if d1.p[2] >= d2.p[2] else (d2, d1)                         # the lower one flips and docks from below
    dA.n, dB.n = "A", "B"
    P = plan(dA, dB)
    log = {k: [] for k in ("t", "pA", "RA", "pB", "RB", "cfgA", "cfgB", "TA", "TB", "gA", "gB", "phase", "eA", "eB", "leanA", "leanB")}
    n = int((P["t_end"] + 0.3) / DT)
    for k in range(n):
        t = k * DT
        # B: heading turns to A's during the first part of the transit, flip in the middle, settle at the end
        sf = smooth((t - P["t_flip0"]) / P["T_flip"])
        yB = P["yB0"] + P["dyaw"] * smooth(t / (P["t_flip0"] + 0.6 * P["T_flip"]))
        RdB = rotz(yB) @ rot(E_ROLL, np.pi * sf)
        if t < P["t_flip0"]:
            dB.cfg = ("up", 0.0)
        elif sf < 1.0:
            dB.cfg = ("flip", sf)
        else:
            dB.cfg = ("settleB", smooth((t - P["t_settle"]) / 2.2) if t > P["t_settle"] else 0.0)
        dA.cfg = ("settleA", smooth((t - P["t_settle"]) / 2.2)) if t > P["t_settle"] else ("up", 0.0)
        for d_ in (dA, dB):
            d_.stop0 = smooth((t - P["t_settle"] + 0.8) / 0.7)        # prop 0 spins down first, then arm 0 swings out as the hand
        RdA = rotz(P["yA"])
        pa, pb = P["pathA"](t), P["pathB"](t)
        dA.control(pa[0], pa[1], pa[2], RdA)
        xf = np.clip((t - P["t_flip0"]) / P["T_flip"], 0, 1)
        phidot = np.pi * 30 * xf ** 2 * (1 - xf) ** 2 / P["T_flip"]
        xy = np.clip(t / (P["t_flip0"] + 0.6 * P["T_flip"]), 0, 1)
        psidot = P["dyaw"] * 30 * xy ** 2 * (1 - xy) ** 2 / (P["t_flip0"] + 0.6 * P["T_flip"])
        dB.control(pb[0], pb[1], pb[2], RdB, phidot * E_ROLL + RdB.T @ np.array([0, 0, psidot]))
        for d_ in (dA, dB):
            d_.ou += (-d_.ou / 0.5) * DT + F_GUST * np.sqrt(2 * DT / 0.5) * rng.standard_normal(3)
            d_.step(d_.ou)
        if k % 10 == 0:
            ph = "LEVEL OUT, CLOSE IN" if t < P["t_flip0"] else ("FLIP ON THE WAY" if sf < 1 else ("RISE UNDER THE HOST" if t < P["t_settle"] else ("SETTLE: HANDS OUT, 7 PROPS" if HANDS == 1 else "SETTLE: TWO HANDS OUT, 6 PROPS")))
            log["t"].append(t); log["phase"].append(ph)
            for nm, d_, pp in (("A", dA, pa), ("B", dB, pb)):
                log["p" + nm].append(d_.body_origin()); log["R" + nm].append(d_.R.copy()); log["T" + nm].append(d_.T.copy()); log["g" + nm].append(d_.gate.copy())
                log["cfg" + nm].append([("up", "flip", "settleA", "settleB").index(d_.cfg[0]), d_.cfg[1]]); log["e" + nm].append(np.linalg.norm(pp[0] - d_.p))
                log["lean" + nm].append(np.degrees(np.arctan(np.linalg.norm(d_.lean))))
        if not np.isfinite(dA.p).all() or not np.isfinite(dB.p).all():
            print("diverged", t); break
    o = {k: np.array(v) for k, v in log.items()}
    # hand-over to claw5: B relative to A, in A's frame (claw5 puts A at the origin, level, heading 0)
    RA, RB = dA.R, dB.R
    oA, oB = dA.body_origin(), dB.body_origin()
    rel = RA.T @ (oB - oA); Rrel = RA.T @ RB @ (rotz(np.radians(45)) @ RX).T
    tiltA = np.degrees(np.arccos(np.clip(RA[2, 2], -1, 1)))
    hand = dict(dx=float(rel[0]), dy=float(rel[1]), dz=float(rel[2] + GAP0), yaw_deg=float(np.degrees(yaw_of(Rrel))),
                tilt_rel_deg=float(np.degrees(np.arccos(np.clip(Rrel[2, 2], -1, 1)))), tiltA_deg=float(tiltA),
                vA=(RA.T @ dA.v).tolist(), vB=(RA.T @ dB.v).tolist(), yawA_deg=float(np.degrees(yaw_of(RA))), oA=oA.tolist())
    dmin = float(np.min(np.linalg.norm(o["pA"] - o["pB"], axis=1)[o["t"] < P["t_settle"]]))
    T = np.concatenate([o["TA"], o["TB"]], 1)
    res = dict(case=case, seed=seed, start=dict(A=dict(p=A0["p"].tolist(), v=A0["v"].tolist()), B=dict(p=B0["p"].tolist(), v=B0["v"].tolist()),
               tilt_deg=[float(np.degrees(np.arccos(np.clip(x["R"][2, 2], -1, 1)))) for x in (A0, B0)]),
               t_end=P["t_end"], T_flip=P["T_flip"], handover=hand,
               max_track_err_m=dict(A=float(o["eA"].max()), B=float(o["eB"].max())), peak_thrust_frac=float(T.max() / T_CEIL),
               min_props_on=dict(A=int((o["gA"] > 0.5).sum(1).min()), B=int((o["gB"] > 0.5).sum(1).min())),
               min_body_distance_before_settle_m=dmin, max_lean_deg=float(max(o["leanA"].max(), o["leanB"].max())))
    np.savez_compressed(f"meet5_{case}{SUF}.npz", **o, t_flip0=P["t_flip0"], T_flip=P["T_flip"], t_settle=P["t_settle"], t_end=P["t_end"])
    json.dump(res, open(f"meet5_{case}{SUF}.json", "w"), indent=1)
    json.dump(hand, open(f"claw5_init_{case}{SUF}.json", "w"), indent=1)
    print(json.dumps(res, indent=1))
    return res


if __name__ == "__main__":
    run(sys.argv[1] if len(sys.argv) > 1 else "show", int(sys.argv[2]) if len(sys.argv) > 2 else 0)
