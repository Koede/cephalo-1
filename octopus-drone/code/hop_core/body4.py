"""Cephalo-1 rev 4 'one body' controller (local working copy of the parts of the project's body4.py that hop4 uses:
robot configuration (XL claw-props, packs, prop torque), Quintic references, the fast analytic-Jacobian FK/IK, the
model set-up, the senses and the spinal tracker).  See body-controller.md for the full intent-level controller."""
import os, numpy as np, mujoco
import cephalo4 as C
import sim4 as S4
import power4 as PW

D = C.DEG
PACKS = int(os.environ.get("CEPH_PACKS", "1")); SOC0 = float(os.environ.get("CEPH_SOC", "1.0"))
XMASS = (PACKS - 1) * PW.M_PACK
if XMASS:
    S4.M_TORSO += XMASS; C.M_ROBOT += XMASS; C.W_ROBOT = C.M_ROBOT * C.G
PROP = os.environ.get("CEPH_PROP", "std")
PROP_P = PW.PROPS[PROP]
if PROP_P["dM_pod"]:
    C.M_POD += PROP_P["dM_pod"]; C.M_ROBOT += 8 * PROP_P["dM_pod"]; C.W_ROBOT = C.M_ROBOT * C.G
F_MAX = PW.claw_max(PROP, PW.V_REF) if PROP != "std" else C.FAN_MAX["mid"]
SPIN = np.array([1, -1, -1, 1, 1, -1, -1, 1], float)
DT = S4.DT
CTRL_DT = 0.01
Q_STAND, Q_FLY, H_STAND = S4.Q_STAND, S4.Q_FLY, S4.H_STAND
LEAD = C.foot_drop()
DOWN = np.array([0, 0, -1.0])
V_LOAD, A_LOAD = 120 * D, 800 * D
V_FREE, A_FREE = 180 * D, 1200 * D
W_SPINE = 16.0
W_NOLOAD = np.radians([451.0] + [270.0] * 7)
FOOT_N = 3.0
CDA, RHO = 0.10, 1.2


def mj(u):
    u = np.clip(u, 0, 1); return u ** 3 * (10 - 15 * u + 6 * u * u)


def sstep(u):
    u = np.clip(u, 0, 1); return u * u * (3 - 2 * u)


def Rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


class Quintic:
    """x(t) from (x0, v0, a0) at t0 to (x1, 0, 0) at t0 + T; vector-valued."""

    def __init__(self, t0, T, x0, x1, v0=None, a0=None, v1=None):
        self.scalar = np.ndim(x1) == 0
        x0 = np.atleast_1d(np.asarray(x0, float)); x1 = np.atleast_1d(np.asarray(x1, float))
        v0 = np.zeros_like(x0) if v0 is None else np.atleast_1d(np.asarray(v0, float))
        a0 = np.zeros_like(x0) if a0 is None else np.atleast_1d(np.asarray(a0, float))
        v1 = np.zeros_like(x0) if v1 is None else np.atleast_1d(np.asarray(v1, float))
        self.v1 = v1
        self.t0, self.T = t0, max(T, 1e-3)
        T = self.T
        M = np.array([[T ** 3, T ** 4, T ** 5], [3 * T ** 2, 4 * T ** 3, 5 * T ** 4], [6 * T, 12 * T ** 2, 20 * T ** 3]])
        rhs = np.stack([x1 - x0 - v0 * T - a0 * T * T / 2, v1 - v0 - a0 * T, -a0])
        c345 = np.linalg.solve(M, rhs)
        self.c = np.vstack([x0, v0, a0 / 2, c345])

    def at(self, t):
        s = np.clip(t - self.t0, 0, self.T)
        c = self.c
        x = c[0] + c[1] * s + c[2] * s ** 2 + c[3] * s ** 3 + c[4] * s ** 4 + c[5] * s ** 5
        v = c[1] + 2 * c[2] * s + 3 * c[3] * s ** 2 + 4 * c[4] * s ** 3 + 5 * c[5] * s ** 4
        a = 2 * c[2] + 6 * c[3] * s + 12 * c[4] * s ** 2 + 20 * c[5] * s ** 3
        if t - self.t0 >= self.T:
            x = x + self.v1 * (t - self.t0 - self.T); v = self.v1.copy(); a = np.zeros_like(a)
        if self.scalar: return float(x[0]), float(v[0]), float(a[0])
        return x, v, a

    def done(self, t):
        return t - self.t0 >= self.T


ROOT = [C.arm_base(i) for i in range(8)]
_PITCH = np.array([t == "p" for t in C.TYP])


def fk(i, q, bp, bR):
    R0, p0 = ROOT[i]
    R = bR @ R0; p = bp + bR @ p0
    cs = np.zeros((8, 3)); ax = np.zeros((8, 3)); s = 0.0
    for k in range(8):
        p = p + R[:, 0] * (C.S_J[k] - s); s = C.S_J[k]
        cs[k] = p; ax[k] = R[:, 1] if _PITCH[k] else R[:, 2]
        c, sn = np.cos(q[k]), np.sin(q[k])
        Rk = np.array([[c, 0, sn], [0, 1, 0], [-sn, 0, c]]) if _PITCH[k] else np.array([[c, -sn, 0], [sn, c, 0], [0, 0, 1]])
        R = R @ Rk
    p = p + R[:, 0] * (C.SPIGOT - s)
    return cs, ax, R, p


def foot(i, q, bp, bR, lead=LEAD):
    _, _, R, p = fk(i, q, bp, bR)
    return p + R[:, 0] * lead, R[:, 0]


def ik(i, target, axis, q0, q_nom, bp, bR, lead=LEAD, iters=3, w_ax=0.3, w_reg=0.02):
    q = q0.copy(); lo, hi = C.LIM[:, 0], C.LIM[:, 1]
    for _ in range(iters):
        cs, ax, R, p = fk(i, q, bp, bR)
        u = R[:, 0]; f = p + u * lead
        Jf = np.cross(ax, f - cs).T
        Ju = np.cross(ax, u).T
        rows = [10 * (f - target)]; Js = [10 * Jf]
        if axis is not None:
            rows.append(w_ax * (u - axis)); Js.append(w_ax * Ju)
        rows.append(w_reg * (q - q_nom)); Js.append(w_reg * np.eye(8))
        r = np.concatenate(rows); J = np.vstack(Js)
        dq = -np.linalg.solve(J.T @ J + 1e-6 * np.eye(8), J.T @ r)
        q = np.clip(q + np.clip(dq, -0.3, 0.3), lo, hi)
    return q


F_STAND = np.array([foot(i, Q_STAND, np.array([0, 0, H_STAND]), np.eye(3))[0] for i in range(8)])


class Body(S4.Sim):
    def __init__(self):
        self.m = S4.build(); self.d = mujoco.MjData(self.m)
        m, d = self.m, self.d
        self.ja = np.array([[m.joint(f"q{i}_{k}a").qposadr[0] for k in range(C.NJ)] for i in range(8)])
        self.jb = np.array([[m.joint(f"q{i}_{k}b").qposadr[0] for k in range(C.NJ)] for i in range(8)])
        self.da = np.array([[m.joint(f"q{i}_{k}a").dofadr[0] for k in range(C.NJ)] for i in range(8)])
        self.cq = {}; self.cd = {}
        for i in range(8):
            for k in range(C.NJ):
                if C.CLUTCH_FRAC[k] > 0:
                    self.cq[i, k] = m.joint(f"c{i}_{k}").qposadr[0]; self.cd[i, k] = m.joint(f"c{i}_{k}").dofadr[0]
        self.cj_ids = {(i, k): m.joint(f"c{i}_{k}").id for (i, k) in self.cq}
        self.pod = [m.body(f"pod{i}").id for i in range(8)]
        self.torso = m.body("torso").id
        self.imp_q = m.joint("impj").qposadr[0]; self.imp_d = m.joint("impj").dofadr[0]
        self.toe = {m.geom(f"toe{i}_{f}").id: i for i in range(8) for f in range(3)}
        self.floor = m.geom("floor").id
        self.ground_ids = {self.floor}
        self.belly_ids = {m.geom("edf").id, m.geom("plate").id}
        for i in range(8):
            g = m.geom(f"prop{i}").id; m.geom_contype[g] = 0; m.geom_conaffinity[g] = 0
        q0 = Q_STAND
        for i in range(8):
            for k in range(C.NJ):
                d.qpos[self.ja[i, k]] = q0[k] / 2; d.qpos[self.jb[i, k]] = q0[k] / 2
        d.qpos[2] = H_STAND + 0.002; d.qpos[self.imp_q:self.imp_q + 3] = [0, 0, -5]
        d.ctrl[:] = np.tile(q0, 8)
        mujoco.mj_forward(m, d)
        self.q_cmd = np.tile(q0, (8, 1)); self.qd_cmd = np.zeros((8, 8)); self.goal = self.q_cmd.copy(); self.goal_prev = self.goal.copy()
        self.q_ik = self.q_cmd.copy()
        self.foot_f = np.zeros(8); self.belly_f = 0.0; self.load = np.zeros((8, 8))
        self.lim_v = np.full(8, np.nan); self.lim_a = np.full(8, np.nan)       # per-arm overrides of the spinal limits

    def sense(self):
        m, d = self.m, self.d
        f = np.zeros(8); belly = 0.0; out = np.zeros(6)
        for j in range(d.ncon):
            c = d.contact[j]
            g1, g2 = c.geom1, c.geom2
            if g1 in self.ground_ids: g = g2
            elif g2 in self.ground_ids: g = g1
            else: continue
            if g in self.toe or g in self.belly_ids:
                mujoco.mj_contactForce(m, d, j, out)
                if g in self.toe: f[self.toe[g]] += abs(out[0])
                else: belly += abs(out[0])
        self.foot_f = f; self.belly_f = belly
        self.load = np.abs(d.actuator_force.reshape(8, C.NJ)) / C.STALL
        self.q_meas = 2 * d.qpos[self.ja]

    def body_pose(self):
        d = self.d
        R = d.xmat[self.torso].reshape(3, 3)
        return d.xpos[self.torso].copy(), float(np.arctan2(R[1, 0], R[0, 0])), R

    def measured_feet(self):
        p, yaw, R = self.body_pose()
        return np.array([foot(i, self.q_meas[i], p, R)[0] for i in range(8)])

    def spine(self, dt):
        gd = (self.goal - self.goal_prev) / dt
        gd = np.clip(gd, -V_FREE * 1.5, V_FREE * 1.5)
        self.goal_prev = self.goal.copy()
        loaded = self.foot_f > FOOT_N
        V = np.where(loaded, V_LOAD, V_FREE); A = np.where(loaded, A_LOAD, A_FREE)
        V = np.where(np.isnan(self.lim_v), V, self.lim_v)[:, None]; A = np.where(np.isnan(self.lim_a), A, self.lim_a)[:, None]
        acc = W_SPINE ** 2 * (self.goal - self.q_cmd) + 2 * W_SPINE * (gd - self.qd_cmd)
        acc = np.clip(acc, -A, A)
        self.qd_cmd = np.clip(self.qd_cmd + acc * dt, -V, V)
        self.q_cmd = np.clip(self.q_cmd + self.qd_cmd * dt, C.LIM[:, 0], C.LIM[:, 1])
