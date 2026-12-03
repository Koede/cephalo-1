"""Hop: Cephalo-1 leaps off its four rear feet and lands on its four front feet.

Robot as for the flip and the falls: body4 model (full MuJoCo, battery sag, prop reaction torque, detent clutches,
spinal tracker) with the XL claw-props (7.5 in on 28xx, CEPH_PROP=xl, also the XL finger geometry for the toes), one
pack and an STS3250 at j1.  Travel is +x.  Rear arms 2, 3, 4, 5 (feet at x < 0); front arms 6, 7, 0, 1.

The roles swap in mid-air: the front claw-props are the thrusters at launch and the feet at landing, the rear
claw-props are the feet at launch and the thrusters at landing.
  1 STAND        8 feet, EDF spools up.
  2 FRONT UP     front pairs unfurl (0+7, then 1+6 once 0+7 carry: their feet are unloaded first, sensed); the
                 front claw-props hold the nose up while the robot balances on its 4 rear feet (thrust from the moment
                 balance about the rear-foot centroid, feet carry the rest).  Flyer hubs take the 'front flyer'
                 arrangement (hop_poses.py): 1/6 swung back over the shoulders, 0/7 pulled in over the dome, so 4
                 claw-props + EDF can hold the robot in the air with the rear legs hanging.
  3 CROUCH       body sinks on the rear legs and pitches nose-up.
  4 PUSH         rear legs extend (servo-limited, faster spinal limits) while the front claw-props and the EDF surge:
                 legs + thrust accelerate the body up and forward.  Lift-off is sensed (rear foot force).
  5 AIR          CoM follows a ballistic-looking minimum-jerk arc (quintic with end velocity) to the landing spot.
                 Rear legs tuck, then unfurl into the flight pose curling outward (clear of 1/6); as they come in the
                 front hubs move back to the tulip; then the front arms fold down into landing legs while the rear
                 hubs take the mirrored 'rear flyer' arrangement; body pitch goes nose-up -> nose-down.
  6 TOUCHDOWN    the front feet are felt (contact force; real robot: servo load + tip IMU / ToF) and latched where
                 they touched; the body keeps sinking 3 cm and slows forward (absorption in the legs + clutches);
                 the rear claw-props carry the back.
  7 SETTLE       rear arms swing down onto their stand spots (IK-guided at the end), body levels and rises to stand
                 height, claw-props and EDF spool down.
python3 hop4.py [dx]   -> hop4.npz / hop4.json
"""
import os, sys, json, time
for _k, _v in dict(CEPH_PROP="xl", CEPH_PACKS="1", CEPH_J1="STS3250", CEPH_CLAW_R="0.0953").items():
    os.environ.setdefault(_k, _v)
import numpy as np, mujoco
from scipy.optimize import lsq_linear
import cephalo4 as C
import sim4 as S4
import body4 as B4
import power4 as PW
import hop_poses as HP

D = C.DEG; mj = B4.mj; Z = np.array([0, 0, 1.0])
FRONT, REAR = [6, 7, 0, 1], [2, 3, 4, 5]
PAIR_A, PAIR_B = (0, 7), (1, 6)
DX = float(sys.argv[1]) if (__name__ == "__main__" and len(sys.argv) > 1) else float(os.environ.get("HOP_DX", 0.9))
EDF_HOP = 33.0                       # EDF command (the sagged pack caps it near this anyway)
T_SW = S4.T_SW                       # 1.55 s v7 unfurl at the airborne limits
T_CROUCH, T_PUSH = 0.7, float(os.environ.get('HOP_TPUSH', 0.45))
CROUCH_DZ, PUSH_DZ, PUSH_DX = 0.07, 0.17, 0.08
PITCH_LAUNCH, PITCH_LAND = -10.0, float(os.environ.get("HOP_PLAND", 12.0))
PITCH_REAR = float(os.environ.get("HOP_PREAR", -25.0))  # body rears nose-up while the rear arms rise (their mass goes back)
K_LEAN_P, K_LEAN_I, K_LEAN_D = float(os.environ.get("HOP_KLP", 1.2)), float(os.environ.get("HOP_KLI", 3.0)), 0.0   # deg about +y (negative = nose up)
V_LAUNCH = np.array([0.45, 0.0, 0.60])  # body velocity at the end of the push plan
PUSH_BOOST = float(os.environ.get("HOP_BOOST", 0.25))
PUSH_SHARE = float(os.environ.get("HOP_SHARE", 0.85))   # thrust carries this share of the push load; the legs the rest  # extra thrust during the push, x weight
T_AIR = float(os.environ.get("HOP_TAIR", 2.9))
APEX_DZ = float(os.environ.get("HOP_APEX", 0.12))   # CoM apex above the lift-off CoM height
V_TD_X, V_TD_Z = 0.15, -0.25
LAND_DZ = 0.03                                       # body this far above stand height when legs 0 + 7 reach the floor
T_TUCK, T_RU, T_FD = 0.45, float(os.environ.get('HOP_TRU', 1.75)), 1.25
V_PUSH, A_PUSH = float(os.environ.get('HOP_VPUSH', 130)) * D, 1500 * D   # push / tuck limits (0.85 x STS3215 no-load line; checked against the torque-speed line after)
V_AIR, A_AIR = float(os.environ.get("HOP_VAIR", 150)) * D, float(os.environ.get("HOP_AAIR", 700)) * D
CURL_OUT = np.radians([0, 0, 0, 18, 0, 12, 0, 0])   # outward curl of the rising rear arms (away from 1 / 6)
TAU_MAX = float(os.environ.get("HOP_TAU", 0.33))   # largest common claw lean (tan), ~18 deg
T_RD = float(os.environ.get('HOP_TRD', 2.1))      # swing-down time for legs onto the floor (torque-speed line)
TIP_FIRST = bool(int(os.environ.get('HOP_TIPFIRST', 1)))
I_PITCH = 0.45                       # robot pitch inertia for the feed-forward (kg m^2, est.)


def Ry(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def vee(M): return np.array([M[2, 1], M[0, 2], M[1, 0]])


def side(i): return 1.0 if np.sin(np.radians(22.5 + 45 * i)) > 0 else -1.0


class Ref3:
    """CoM reference: x/y from one quintic, z from the latest of a list of quintics."""
    def __init__(self, xy, z): self.xy, self.z = xy, z

    def at(self, t):
        p, v, a = self.xy.at(t); zp, zv, za = self.z.at(t)
        return np.array([p[0], p[1], zp[0]]), np.array([v[0], v[1], zv[0]]), np.array([a[0], a[1], za[0]])


class QV:
    """Quintic from (x0, v0, a0) to (x1, v1, 0) over T, then constant velocity v1."""
    def __init__(self, t0, T, x0, x1, v0=None, a0=None, v1=None):
        x0 = np.atleast_1d(np.asarray(x0, float)); x1 = np.atleast_1d(np.asarray(x1, float)); n = len(x0)
        v0 = np.zeros(n) if v0 is None else np.atleast_1d(np.asarray(v0, float))
        a0 = np.zeros(n) if a0 is None else np.atleast_1d(np.asarray(a0, float))
        v1 = np.zeros(n) if v1 is None else np.atleast_1d(np.asarray(v1, float))
        self.t0, self.T, self.v1, self.sc = t0, max(T, 1e-3), v1, np.ndim(x1) == 0
        T = self.T
        M = np.array([[T ** 3, T ** 4, T ** 5], [3 * T ** 2, 4 * T ** 3, 5 * T ** 4], [6 * T, 12 * T ** 2, 20 * T ** 3]])
        rhs = np.stack([x1 - x0 - v0 * T - a0 * T * T / 2, v1 - v0 - a0 * T, -a0])
        self.c = np.vstack([x0, v0, a0 / 2, np.linalg.solve(M, rhs)])

    def at(self, t):
        e = t - self.t0; s = np.clip(e, 0, self.T); c = self.c
        x = c[0] + c[1] * s + c[2] * s ** 2 + c[3] * s ** 3 + c[4] * s ** 4 + c[5] * s ** 5
        v = c[1] + 2 * c[2] * s + 3 * c[3] * s ** 2 + 4 * c[4] * s ** 3 + 5 * c[5] * s ** 4
        a = 2 * c[2] + 6 * c[3] * s + 12 * c[4] * s ** 2 + 20 * c[5] * s ** 3
        if e > self.T: x = x + self.v1 * (e - self.T); v = self.v1.copy(); a = np.zeros_like(a)
        if e < 0: v = c[1].copy(); a = 2 * c[2]
        return x, v, a


# ---------------------------------------------------------------- poses (hop_poses.py)
_Q = HP.build_all()
Q_FF = {i: _Q["ff"][i] for i in FRONT}            # front flyers, air arrangement
Q_RF = {i: _Q["rf"][i] for i in REAR}             # rear flyers, air arrangement (mirror image)
Q_TUCK = {i: _Q["tuck"][i] for i in REAR}         # rear legs tucked under the body after the push
Q_FLY, Q_STAND, H_STAND = B4.Q_FLY, B4.Q_STAND, B4.H_STAND


def _path_tip_first(u):
    """v7 unfurl with the unfold wave reversed (tip joints first): the arm curls compact and turns its claw up before
    the root swings it out, so the heavy XL pod is carried on a short lever (used in the air)."""
    span = 1 - S4.UNFOLD_AT7 - 3 * S4.DELAY
    unf = np.array([S4.trap((u - S4.UNFOLD_AT7 - S4.DELAY * (3 - r)) / span) for r in S4._RANK])
    curl = S4.CURL * np.sin(np.pi * np.clip((u - 0.10) / 0.80, 0, 1)) ** 2
    return Q_STAND + (S4.Q_LIFT - Q_STAND) * mj(u / S4.LIFT_WIN7) + (Q_FLY - S4.Q_LIFT) * unf + curl


def path_up(i, u, qs, qe, curl=True, curl_extra=None, win=0.3, tip_first=False):
    """Leg -> flyer: the v7 unfurl (foot lift, root-to-tip unfold, spiral curl mirrored per side) re-based on the
    actual start pose qs and ending on the flyer pose qe."""
    base = _path_tip_first(u) if tip_first else S4._path_v7(u)
    cv = base[[3, 5]].copy() * (side(i) if curl else 0.0)
    base[[3, 5]] = cv
    if curl_extra is not None:
        base = base + side(i) * curl_extra * np.sin(np.pi * np.clip(u, 0, 1)) ** 2
    return base + (qs - Q_STAND) * (1 - mj(u / win)) + (qe - Q_FLY) * mj(u)


class Hop(B4.Body):
    def __init__(self):
        super().__init__()
        m, d = self.m, self.d
        self.bat = PW.Battery(B4.PACKS, B4.SOC0)
        self.fmax_eff = B4.F_MAX; self.edf_cap = C.EDF_MAX
        self.fan = np.zeros(8); self.edf = 0.0; self.edf_target = 0.0; self.fans_on = True
        self.gate = np.ones(8); self.gate_s = np.ones(8); self.t_in = [None] * 8; self.wgt = np.zeros(8)
        self.T_line = self.winch_target = C.T_LINE["tight"]
        self.iatt = np.zeros(3); self.att_err = 0.0; self.sat = 0
        self.phase = "stand"; self.label = "STAND on 8 feet"
        p, yaw, R = self.body_pose()
        self.bp = p.copy(); self.bpitch = 0.0
        self.sense(); self.feet = self.measured_feet(); self.feet[:, 2] = 0.0
        self.stance = np.ones(8, bool)
        self.q_nom = {}                      # flyer arm -> nominal pose for the gimbal
        self.lean_xy = np.zeros(2)
        self.ref = None                      # air CoM plan (QV, 3d)
        self.pitch_plan = None               # (t0, T, p0, p1)
        self.axy = np.zeros(2)
        self.lim_v = np.full(8, np.nan); self.lim_a = np.full(8, np.nan)
        self.u = np.zeros(8); self.t_ph = 0.0; self.ev = {}; self.phim = 0.0; self.ip = 0.0
        self.Fz_p = 0.0; self.F_feet_plan = 0.0; self.c_feet = np.zeros(3); self.mode = "ground"
        self.M = dict(servo={}, slip={}, sat={}, att={}, gear={}, fan=0.0, vmin=99.0, belly=0.0, tilt_err={})
        self.qa_prev = d.qvel.copy()

    # ---------------------------------------------------------------- helpers
    def R_plan(self):
        return Ry(np.radians(self.bpitch))

    def hub(self, i, q, p, R):
        _, _, Rt, pt = B4.fk(i, q, p, R); return pt + Rt[:, 0] * C.BLADE_OFF

    def stance_ik(self, arms):
        R = self.R_plan()
        for i in arms:
            self.q_ik[i] = B4.ik(i, self.feet[i], B4.DOWN, self.q_ik[i], Q_STAND, self.bp, R)
            self.goal[i] = self.q_ik[i]

    def gimbal(self, arms, wax=30.0):
        """Flyer arms: hub where the nominal pose puts it on the actual body, claw axis vertical + lean for xy and yaw
        (tentacle steering)."""
        d = self.d
        p = d.xpos[self.torso].copy(); R = d.xmat[self.torso].reshape(3, 3); com = d.subtree_com[self.torso]
        for i in arms:
            rr = self.hub(i, self.q_cmd[i], p, R)[:2] - com[:2]
            tn = np.array([-rr[1], rr[0]]) / max(np.linalg.norm(rr), 1e-6)
            lean = self.axy / C.G + tn * np.clip(getattr(self, "Mz_dem", 0.0), -3, 3) * 0.02
            if self.lean_x is not None: lean[0] = self.lean_x
            ln = np.linalg.norm(lean)
            if ln > np.sin(25 * D): lean *= np.sin(25 * D) / ln
            ax = np.array([lean[0], lean[1], np.sqrt(max(1 - lean @ lean, 0.0))])
            qn = self.q_nom[i]
            tgt = self.hub(i, qn, p, R)
            q = self.goal[i].copy()
            for _ in range(3): q = B4.ik(i, tgt, ax, q, qn, p, R, lead=C.BLADE_OFF, w_ax=wax, w_reg=1.0, iters=1)
            self.goal[i] = q

    def choose_lean(self, t):
        d = self.d
        com = d.subtree_com[self.torso]; on = [i for i in range(8) if self.wgt[i] > 0.05]
        if not on: return None
        hubs = np.array([d.xpos[self.pod[i]] + d.xmat[self.pod[i]].reshape(3, 3)[:, 0] * C.BLADE_OFF for i in on]) - com
        ly = float(np.clip(self.axy[1] / C.G, -0.3, 0.3)); want = float(self.axy[0] / C.G)
        b = self.b_last; Wr = np.array([1.0, 3.0, 3.0, 0.15]); fmax = self.fmax_eff * self.wgt[on]
        best = None
        for tau in np.arange(-TAU_MAX, TAU_MAX + 1e-4, 0.03):
            ax = np.array([tau, ly, 1.0]); ax /= np.linalg.norm(ax)
            A = np.zeros((4, len(on)))
            for j, i in enumerate(on):
                mo = np.cross(hubs[j], ax) - B4.PROP_P["q_per_T"] * B4.SPIN[i] * ax
                A[:, j] = [ax[2], mo[0], mo[1], mo[2]]
            F = lsq_linear(Wr[:, None] * A, Wr * b, bounds=(np.zeros(len(on)), np.maximum(fmax, 1e-6)), method="bvls").x
            cost = float(np.sum((Wr * (A @ F - b)) ** 2)) + 40.0 * (tau - want) ** 2
            if best is None or cost < best[0]: best = (cost, tau)
        self.tau_f = getattr(self, "tau_f", want) + float(np.clip((best[1] - getattr(self, "tau_f", want)) * 0.15, -0.012, 0.012))
        return float(np.clip(self.tau_f, -TAU_MAX, TAU_MAX))

    def latch(self, arms):
        fm = self.measured_feet()
        for i in arms: self.feet[i] = fm[i]; self.feet[i][2] = max(fm[i][2], 0.0)

    def spine(self, dt):
        gd = np.clip((self.goal - self.goal_prev) / dt, -B4.V_FREE * 1.5, B4.V_FREE * 1.5)
        self.goal_prev = self.goal.copy()
        loaded = self.foot_f > B4.FOOT_N
        V = np.where(loaded, B4.V_LOAD, B4.V_FREE); A = np.where(loaded, B4.A_LOAD, B4.A_FREE)
        V = np.where(np.isnan(self.lim_v), V, self.lim_v)[:, None]; A = np.where(np.isnan(self.lim_a), A, self.lim_a)[:, None]
        acc = B4.W_SPINE ** 2 * (self.goal - self.q_cmd) + 2 * B4.W_SPINE * (gd - self.qd_cmd)
        acc = np.clip(acc, -A, A)
        self.qd_cmd = np.clip(self.qd_cmd + acc * dt, -V, V)
        self.q_cmd = np.clip(self.q_cmd + self.qd_cmd * dt, C.LIM[:, 0], C.LIM[:, 1])

    def pitch_ref(self, t):
        if self.pitch_plan is None: return self.bpitch, 0.0, 0.0
        t0, T, p0, p1 = self.pitch_plan
        u = np.clip((t - t0) / T, 0, 1)
        p = p0 + (p1 - p0) * mj(u)
        v = (p1 - p0) * 30 * u * u * (1 - u) ** 2 / T if 0 < u < 1 else 0.0
        a = (p1 - p0) * (60 * u - 180 * u * u + 120 * u ** 3) / T ** 2 if 0 < u < 1 else 0.0
        return p, v, a

    def set_pitch(self, t, T, p1):
        p, _, _ = self.pitch_ref(t); self.pitch_plan = (t, T, p, p1)

    # ---------------------------------------------------------------- control tick (100 Hz)
    def control(self, t, dt):
        d = self.d
        self.sense()
        self.bat.step(self.edf, self.fan, self.load, dt, k_claw=B4.PROP_P["K"])
        self.fmax_eff = PW.claw_max(B4.PROP, self.bat.V); self.edf_cap = min(C.EDF_MAX, self.bat.edf_max())
        self.bpitch = self.pitch_ref(t)[0]
        com = d.subtree_com[self.torso]
        # pitch by thrust vectoring: when the flying group alone cannot hold the pitch (its thrust centroid is ahead of
        # / behind the CoM), the claw axes lean together: a forward lean (a forward pull at hub height, above the CoM)
        # pitches the nose down and accelerates the robot - the leap; leaning back brakes and pitches the nose up - the
        # landing.  The common lean is chosen with the thrust split (grid over the lean, bounded least squares each).
        self.lean_x = None
        if self.phase == "air" and getattr(self, "b_last", None) is not None and not hasattr(self, "t_land"):
            self.lean_x = self.choose_lean(t)
        if self.ref is not None:
            x, v, a = self.ref.at(t)
            e = x[:2] - com[:2]; ev = v[:2] - d.qvel[:2]
            acc = a[:2] + 3.0 * e + 3.5 * ev
            n = np.linalg.norm(acc)
            if n > 2.5: acc *= 2.5 / n
            self.axy = acc
        elif self.phase in ("touch", "settle") and hasattr(self, "hold_xy"):
            e = self.hold_xy - com[:2]; acc = 2.0 * e - 2.5 * d.qvel[:2]; n = np.linalg.norm(acc)
            self.axy = acc * (1.5 / n if n > 1.5 else 1.0)
        else:
            self.axy = np.zeros(2)
        ph = self.phase; e = t - self.t_ph
        fl = []                                            # gimballed flyers this tick
        if ph == "stand":
            self.edf_target = EDF_HOP * mj((t - 0.2) / 0.6)
            self.stance_ik(range(8)); self.label = "STAND: EDF spools up"
            if t >= 0.9: self.go("front_a", t)
        elif ph in ("front_a", "front_b"):
            # pair A (0+7) unfurls first while 6 feet stand; pair B (1+6) once A carries and B's feet are unloaded
            self.winch_target = C.T_LINE["tight"] + (C.T_LINE["firm"] - C.T_LINE["tight"]) * mj(e / 0.5)
            tA = self.ev["front_a"]
            for i in PAIR_A:
                self.u[i] = min((t - tA) / T_SW, 1.0)
                self.goal[i] = path_up(i, self.u[i], Q_STAND, Q_FF[i])
                if self.u[i] > 0.12: self.stance[i] = False
            if ph == "front_a" and self.u[0] >= 0.85 and self.wgt[list(PAIR_A)].min() > 0.9:
                self.go("front_b", t)
            if ph == "front_b":
                tB = self.ev["front_b"]
                unload = min(self.foot_f[list(PAIR_B)]) < 12.0 or t - tB > 0.6
                if "lift_b" not in self.ev and unload: self.ev["lift_b"] = t
                for i in PAIR_B:
                    if "lift_b" in self.ev:
                        self.u[i] = min((t - self.ev["lift_b"]) / T_SW, 1.0)
                        self.goal[i] = path_up(i, self.u[i], Q_STAND, Q_FF[i])
                        if self.u[i] > 0.12: self.stance[i] = False
            for i in FRONT:
                if self.u[i] >= 1.0: self.q_nom[i] = Q_FF[i]; fl.append(i)
            sb = mj(e / 1.5) if ph == "front_a" else 1.0
            self.bp[0] = self.bp0[0] - 0.03 * sb
            st = [i for i in range(8) if self.stance[i]]
            self.stance_ik(st)
            self.label = ("FRONT ARMS UP: 0 + 7 unfurl, 6 feet down" if ph == "front_a" else
                          "FRONT ARMS UP: 1 + 6 unfurl, robot balances on the 4 rear feet")
            if ph == "front_b" and min(self.u[i] for i in FRONT) >= 1.0 and self.wgt[FRONT].min() > 0.95:
                self.go("crouch", t)
        elif ph == "crouch":
            self.bp = self.crouch.at(t)[0]
            self.stance_ik(REAR); self.q_nom.update(Q_FF); fl = FRONT
            self.label = "CROUCH on the rear legs, nose up"
            if e >= T_CROUCH: self.go("push", t)
        elif ph == "push":
            self.bp = self.push.at(t)[0]
            self.stance_ik(REAR); fl = FRONT
            self.label = "PUSH: rear legs extend, claw-props + EDF surge"
            fz = self.foot_f[REAR].sum()
            if e > 0.12 and fz < 8.0:
                self.calm = getattr(self, "calm", 0) + 1
            else:
                self.calm = 0
            if self.calm >= 2 or e > T_PUSH + 0.25: self.go("air", t)
        elif ph == "air":
            fl = list(self.air_arms(t))
        elif ph == "touch":
            self.touchdown(t, dt)
        elif ph == "settle":
            self.settle(t, dt)
        if fl: self.gimbal(fl)
        self.spine(dt)
        d.ctrl[:] = self.q_cmd.ravel()
        self.T_line += (self.winch_target - self.T_line) * min(1, dt / 0.15)

    def go(self, ph, t):
        d = self.d
        self.phase = ph; self.t_ph = t; self.ev[ph] = t
        print(f"  {t:6.2f} s  -> {ph}")
        if ph == "front_a":
            self.bp0 = self.bp.copy()
        elif ph == "crouch":
            p0 = self.bp.copy(); p1 = p0 + np.array([-0.02, 0, -CROUCH_DZ])
            self.crouch = QV(t, T_CROUCH, p0, p1); self.set_pitch(t, T_CROUCH, PITCH_LAUNCH * 0.6)
            self.winch_target = C.T_LINE["tight"]
        elif ph == "push":
            p0 = self.bp.copy(); p1 = p0 + np.array([PUSH_DX, 0, PUSH_DZ])
            self.push = QV(t, T_PUSH, p0, p1, v1=V_LAUNCH); self.set_pitch(t, T_PUSH, PITCH_LAUNCH)
            for i in REAR: self.lim_v[i] = V_PUSH; self.lim_a[i] = A_PUSH
        elif ph == "air":
            com = d.subtree_com[self.torso].copy(); v = d.qvel[:3].copy()
            self.x_td = np.array([self.bp0[0] + DX, com[1], 0.0])
            z_td = H_STAND + 0.085                     # CoM height when the front feet touch (body nose-down)
            self.x_td[2] = z_td
            # x: one smooth glide to the landing spot; z: decelerating rise to a low apex, hold while the roles swap,
            # then the descent (set when the front arms start folding)
            self.ref = Ref3(QV(t, T_AIR, com[:2], self.x_td[:2], v0=v[:2], v1=np.array([V_TD_X, 0.0])),
                            QV(t, 0.7, [com[2]], [com[2] + APEX_DZ], v0=[v[2]]))
            self.z_apex = com[2] + APEX_DZ
            self.q_lo = {i: self.q_cmd[i].copy() for i in REAR}
            self.stance[REAR] = False
            self.label = "AIRBORNE"
        elif ph == "touch":
            pass

    # ---------------------------------------------------------------- air
    def air_arms(self, t):
        e = t - self.t_ph; fl = []
        # rear: tuck, then unfurl (curling outward), then mirror arrangement once the front arms fold
        for i in REAR:
            if e < T_TUCK:
                self.goal[i] = self.q_lo[i] + (Q_TUCK[i] - self.q_lo[i]) * mj(e / T_TUCK)
                self.lim_v[i] = V_PUSH; self.lim_a[i] = A_PUSH
            else:
                self.lim_v[i] = V_AIR; self.lim_a[i] = A_AIR
                u = min((e - T_TUCK) / T_RU, 1.0); self.u[i] = u
                if not hasattr(self, "t_rear"):
                    self.t_rear = t; self.set_pitch(t, 0.5 * T_RU, PITCH_REAR)
                if u < 1.0:
                    self.goal[i] = path_up(i, u, Q_TUCK[i], Q_FLY, curl_extra=CURL_OUT, win=0.8, tip_first=TIP_FIRST)
                else:
                    self.q_nom[i] = Q_FLY
                    fl.append(i)
        # front: hubs back to the tulip once the rear claw-props come in; then all 8 glide down to the landing height
        rear_in = self.wgt[REAR].min()
        if not hasattr(self, "t_tulip") and min(self.u[i] for i in REAR) > 0.75:
            self.t_tulip = t; self.set_pitch(t, 0.8, 0.0); self.ev["tulip"] = t
            d = self.d; c = d.subtree_com[self.torso].copy(); v = d.qvel[:3].copy()
            # the landing spot follows from the speed the vectoring gave: a natural minimum-jerk stop (peak decel
            # ~1.5 m/s^2), while the robot sinks to the height where legs 0 + 7 reach the floor
            Tx = float(np.clip(np.sqrt(5.77 * np.linalg.norm(v[:2]) * 0.5 / 1.5) * 1.6, 2.0, 3.2))
            self.x_td[:2] = c[:2] + v[:2] * Tx * 0.5
            self.com_off = c[2] - d.xpos[self.torso][2]
            self.z_land = H_STAND + LAND_DZ + self.com_off
            self.ref.xy = QV(t, Tx, c[:2], self.x_td[:2], v0=v[:2])
            zr, zv, za = self.ref.z.at(t)
            self.ref.z = QV(t, Tx, zr, [self.z_land], v0=zv, a0=za)
            self.t_land = t + Tx
        if hasattr(self, "t_land") and not hasattr(self, "t_fa") and t >= self.t_land - 0.8 * T_RD and rear_in > 0.9:
            self.t_fa = t; self.ev["reach"] = t
            self.q_fs = {i: self.q_cmd[i].copy() for i in FRONT}
            self.land_q = self.landing_pose(t); self.ik_air = {}
        for i in FRONT:
            if hasattr(self, "t_fa") and i in PAIR_A:
                u = min((t - self.t_fa) / T_RD, 1.0); self.u[i] = 1 - u
                self.gate[i] = 0.0 if u > 0.12 else 1.0
                self.lim_v[i] = V_AIR; self.lim_a[i] = A_AIR
                self.reach_air(i, u, self.q_fs[i])
            else:
                w = mj((t - self.t_tulip) / 0.6) if hasattr(self, "t_tulip") else 0.0
                self.q_nom[i] = Q_FF[i] + (Q_FLY - Q_FF[i]) * w
                fl.append(i)
        if hasattr(self, "t_fa"):
            self.label = "AIR: legs 0 + 7 reach down for the floor"
            ua = 1 - self.u[0]
            if ua > 0.6 and self.foot_f[list(PAIR_A)].max() > B4.FOOT_N:
                self.go("touch", t); self.start_touch(t)
            elif ua >= 1.0 and self.ref.z.at(t)[1][0] > -0.01 and t > self.t_land:   # floor not there yet: keep sinking
                zr = self.ref.z.at(t)[0]; self.ref.z = QV(t, 0.3, zr, zr - 0.015, v1=[-0.05])
        elif hasattr(self, "t_tulip"):
            self.label = "AIR: rear claw-props in, all 8 glide down"
        elif e < T_TUCK:
            self.label = "AIR: lift-off, rear legs tuck"
        else:
            self.label = "AIR: rear legs unfurl into thrusters"
        return fl

    def reach_air(self, i, u, q0):
        """Landing leg in the air: the take-off unfurl reversed, then IK-guided (last 40 %) onto the stand spot under
        wherever the body actually is, 1 cm into the floor (the touch is felt, not timed)."""
        p, yaw, R = self.body_pose()
        qp = path_up(i, 1 - u, Q_STAND, q0)
        if u >= 0.6:
            if i not in self.ik_air: self.ik_air[i] = qp.copy()
            spot = np.array([B4.F_STAND[i][0] + p[0], B4.F_STAND[i][1] + p[1], -0.01])
            self.ik_air[i] = B4.ik(i, spot, B4.DOWN, self.ik_air[i], Q_STAND, p, R)
            w = mj((u - 0.6) / 0.4); self.goal[i] = qp * (1 - w) + self.ik_air[i] * w
        else:
            self.goal[i] = qp

    def landing_pose(self, t):
        """Landing legs 0 + 7: feet on their stand spots around the planned landing body pose (level)."""
        bp = np.array([self.x_td[0], self.x_td[1], H_STAND + LAND_DZ]); self.bp_td = bp
        out = {}
        for i in PAIR_A:
            f = B4.F_STAND[i].copy(); f[:2] += bp[:2]; f[2] = -0.012
            q = Q_STAND.copy()
            for _ in range(15): q = B4.ik(i, f, B4.DOWN, q, Q_STAND, bp, np.eye(3))
            out[i] = q
        return out

    # ---------------------------------------------------------------- touchdown and settle
    def start_touch(self, t):
        d = self.d
        p, yaw, R = self.body_pose()
        self.touched = np.zeros(8, bool)
        self.bp = p.copy()
        v = d.qvel[:3].copy()
        # absorption: the body keeps sinking 2 cm and its remaining speed fades over 0.4 s (legs + clutches take it)
        self.absorb = QV(t, 0.4, p, p + np.array([v[0] * 0.15, v[1] * 0.15, -0.02]), v0=v)
        self.ref = None; self.hold_xy = d.subtree_com[self.torso][:2] + v[:2] * 0.15
        self.winch_target = C.T_LINE["firm"]
        self.spots = {i: np.array([B4.F_STAND[i][0] + self.x_td[0], B4.F_STAND[i][1] + self.x_td[1], 0.0]) for i in range(8)}
        self.ik_on = {}

    def reach_down(self, i, u, q0, R, g0=1.0):
        """Swing arm i from its flying pose q0 down onto its stand spot (IK-guided over the last 30 %)."""
        self.lim_v[i] = np.nan; self.lim_a[i] = np.nan
        self.gate[i] = 0.0 if u > 0.12 else g0
        qp = path_up(i, 1 - u, Q_STAND, q0)
        if u >= 0.7:
            if i not in self.ik_on: self.ik_on[i] = qp.copy()
            tgt = self.spots[i] + np.array([0, 0, 0.05 * (1 - mj((u - 0.7) / 0.3)) - 0.004])
            self.ik_on[i] = B4.ik(i, tgt, B4.DOWN, self.ik_on[i], Q_STAND, self.bp, R)
            w = mj((u - 0.7) / 0.3); self.goal[i] = qp * (1 - w) + self.ik_on[i] * w
        else:
            self.goal[i] = qp
        if u > 0.8 and (self.foot_f[i] > B4.FOOT_N or u >= 1.0):
            self.stance[i] = True; self.latch([i]); self.q_ik[i] = self.goal[i].copy()

    def touchdown(self, t, dt):
        """Legs 0 + 7 down: their feet are latched where they touched, the body sinks 2 cm into them; then 1 + 6 swing
        down onto their spots; the rear claw-props (and 1 + 6 until they fold) carry the rest."""
        e = t - self.t_ph
        for i in PAIR_A:
            if not self.touched[i] and (self.foot_f[i] > B4.FOOT_N or e > 0.3):
                self.touched[i] = True; self.latch([i]); self.stance[i] = True; self.q_ik[i] = self.q_cmd[i].copy()
                self.lim_v[i] = np.nan; self.lim_a[i] = np.nan
        self.bp = self.absorb.at(t)[0]
        R = self.R_plan()
        self.stance_ik([i for i in range(8) if self.stance[i]])
        for i in PAIR_A:
            if not self.touched[i]: self.goal[i] = self.land_q[i]
        fl = list(REAR); self.q_nom.update({i: Q_FLY for i in REAR})
        if "fold_b" not in self.ev and e >= 0.35 and self.touched[list(PAIR_A)].all():
            self.ev["fold_b"] = t; self.q_fb = {i: self.q_cmd[i].copy() for i in PAIR_B}
            pm = self.body_pose()[0]
            for i in PAIR_B: self.spots[i] = np.array([B4.F_STAND[i][0] + pm[0], B4.F_STAND[i][1] + pm[1], 0.0])
        for i in PAIR_B:
            if "fold_b" in self.ev:
                if not self.stance[i]: self.reach_down(i, min((t - self.ev["fold_b"]) / T_RD, 1.0), self.q_fb[i], R)
            else:
                fl.append(i)
        self.gimbal(fl)
        n = int(self.stance[FRONT].sum())
        self.label = (f"TOUCHDOWN: legs 0 + 7 felt the floor, body sinks into them" if "fold_b" not in self.ev else
                      f"LANDING: legs 1 + 6 swing down ({n} front feet down)")
        if self.stance[FRONT].all():
            self.go("settle", t)
            self.q_rs = {i: self.q_cmd[i].copy() for i in REAR}
            p = self.body_pose()[0]; p[2] = self.bp[2]; self.bp = p.copy()
            for i in REAR: self.spots[i] = np.array([B4.F_STAND[i][0] + p[0], B4.F_STAND[i][1] + p[1], 0.0])
            self.set_pitch(t, 1.0, 0.0)
            self.zs = QV(t, 2.0, p, np.array([p[0], p[1], H_STAND - 0.02]))

    def settle(self, t, dt):
        e = t - self.t_ph
        self.bp = self.zs.at(t)[0] if not hasattr(self, "rise") else self.rise.at(t)[0]
        self.stance_ik([i for i in range(8) if self.stance[i]])
        R = self.R_plan()
        rearflyers = []
        for k, pr in enumerate(((2, 5), (3, 4))):          # 2+5 first (3+4, furthest back, hold the tail up), then 3+4
            t_un = 0.15 + 1.4 * k                            # each pair first hands its load to the feet (0.5 s), then swings
            for i in pr:
                if self.stance[i]: continue
                ee = e - t_un
                if ee < 0.5:
                    self.gate[i] = 1.0 - 0.85 * mj(ee / 0.5) if ee > 0 else 1.0
                    rearflyers.append(i); continue
                u = min((ee - 0.5) / T_RD, 1.0); self.u[i] = 1 - u
                self.reach_down(i, u, self.q_rs[i], R, g0=0.15)
                if u <= 0.02: self.q_rs[i] = self.q_cmd[i].copy()
        if rearflyers: self.gimbal(rearflyers)
        n = int(self.stance.sum())
        self.label = f"SETTLE: rear legs swing down ({n} feet down)"
        if n == 8 and not hasattr(self, "rise"):
            self.t_all = t
            self.rise = QV(t, 1.0, self.bp, np.array([self.bp[0], self.bp[1], H_STAND]))
        if hasattr(self, "rise"):
            ea = t - self.t_all
            self.edf_target = EDF_HOP * (1 - mj((ea - 0.2) / 1.0))
            self.prop_fade = 1 - mj(ea / 0.8)
            self.winch_target = C.T_LINE["firm"] + (C.T_LINE["tight"] - C.T_LINE["firm"]) * mj((ea - 0.4) / 0.5)
            self.label = "STAND: weight on 8 feet, claw-props + EDF spool down"
            if ea >= 1.0: self.fans_on = False
            if ea >= 1.8: self.phase = "done"

    # ---------------------------------------------------------------- thrust (every physics step)
    def ground_wrench(self, t, ph, st, on, wgt, hubs, com, pb, ez, edf):
        """Claw-prop collective and feed-forward moment while feet are on the floor (None in the air)."""
        if not (ph in ("stand", "front_a", "front_b", "crouch", "push", "touch", "settle") and len(st) > 0): return None
        Mt = C.M_ROBOT
        az = 0.0
        if ph == "push": az = self.push.at(t)[2][2]
        if ph == "touch": az = self.absorb.at(t)[2][2]
        Weff = Mt * (C.G + az) + (PUSH_BOOST * Mt * C.G * mj((t - self.t_ph) / 0.1) if ph == "push" else 0.0)
        fm = self.feet[st]; xf = fm.mean(0)
        hc = (hubs * wgt[on, None]).sum(0) / max(wgt[on].sum(), 1e-6)
        dirv = com[:2] - xf[:2]; L = np.linalg.norm(dirv)
        u2 = dirv / L if L > 1e-3 else np.array([1.0, 0])
        xc, xh, xb = (com[:2] - xf[:2]) @ u2, (hc[:2] - xf[:2]) @ u2, (pb[:2] - xf[:2]) @ u2
        # how far the CoM is outside the stance polygon along u2 decides how much the claw-props must lift
        spread = max((fm[:, :2] - xf[:2]) @ u2) if len(st) > 1 else 0.0
        lever = xc - min(spread * 0.6, xc) if len(st) >= 5 else xc
        if xh > 0.05:
            Tb = (Weff * lever - edf * ez[2] * (xb - min(spread * 0.6, xb) if len(st) >= 5 else xb)) / xh
        else:
            Tb = Weff - edf * ez[2]
        if ph == "push": Tb = max(Tb, Weff * PUSH_SHARE - edf * ez[2])
        Tb = float(np.clip(Tb, 3.0 * len(on), self.fmax_eff * wgt[on].sum()))
        Tb *= getattr(self, "prop_fade", 1.0)
        Fz = Tb
        Ff = max(Weff - edf * ez[2] - Fz, 0.0)
        Mff = -np.cross(xf - com, np.array([0, 0, Ff]))
        kp, kd, ki = 40.0, 7.0, 4.0
        return Fz, Mff, kp, kd, ki

    def thrust(self, t):
        m, d = self.m, self.d
        Rb = d.xmat[self.torso].reshape(3, 3); pb = d.xpos[self.torso]; com = d.subtree_com[self.torso].copy()
        wW = Rb @ d.qvel[3:6]
        self.edf += (min(self.edf_target, self.edf_cap) - self.edf) * min(1, B4.DT / 0.08); edf = self.edf
        d.xfrc_applied[:] = 0
        ez = Rb[:, 2]
        if edf > 1e-3:
            d.xfrc_applied[self.torso, :3] += edf * ez
            d.xfrc_applied[self.torso, 3:] += np.cross(pb - d.xipos[self.torso], edf * ez)
        v = d.qvel[0:3]; drag = -0.5 * B4.RHO * B4.CDA * np.linalg.norm(v) * v
        d.xfrc_applied[self.torso, :3] += drag
        if not self.fans_on:
            self.fan *= np.exp(-B4.DT / 0.1); self.sat = 0
            for i in range(8):
                if self.fan[i] > 1e-2:
                    R = d.xmat[self.pod[i]].reshape(3, 3); d.xfrc_applied[self.pod[i], :3] = self.fan[i] * R[:, 0]
            return
        # attitude
        pr, prd, prdd = self.pitch_ref(t)
        R_ref = Ry(np.radians(pr)); w_ref = np.array([0, np.radians(prd), 0]); al_ref = np.array([0, np.radians(prdd), 0])
        Re = R_ref.T @ Rb; eR = 0.5 * vee(Re - Re.T); eW = Rb @ eR
        self.att_err = float(np.degrees(np.arccos(np.clip((np.trace(Re) - 1) / 2, -1, 1))))
        # claw-prop permission: axis within 25 -> 40 deg of vertical, 0.3 s spin-up, per-arm gate
        cz = np.array([d.xmat[self.pod[i]].reshape(3, 3)[2, 0] for i in range(8)])
        w_ax = np.clip((cz - np.cos(40 * D)) / (np.cos(25 * D) - np.cos(40 * D)), 0, 1)
        self.gate_s += (self.gate - self.gate_s) * min(1, B4.DT / 0.12)
        wgt = w_ax * self.gate_s
        for i in range(8):
            if wgt[i] > 1e-3:
                if self.t_in[i] is None: self.t_in[i] = t
                wgt[i] *= mj((t - self.t_in[i]) / 0.3)
            else:
                self.t_in[i] = None
        self.wgt = wgt
        on = [i for i in range(8) if wgt[i] > 1e-3]
        cmd = np.zeros(8)
        if on:
            Mt = C.M_ROBOT
            ph = self.phase
            hubs = np.array([d.xpos[self.pod[i]] + d.xmat[self.pod[i]].reshape(3, 3)[:, 0] * C.BLADE_OFF for i in on])
            st = [i for i in range(8) if self.stance[i]]
            gw = self.ground_wrench(t, ph, st, on, wgt, hubs, com, pb, ez, edf)
            ground = gw is not None
            if ground:
                Fz, Mff, kp, kd, ki = gw
            else:
                zr = self.ref.at(t) if self.ref is not None else (com, np.zeros(3), np.zeros(3))
                x, vr, ar = zr
                Fz = Mt * (C.G + ar[2] + 6.0 * (x[2] - com[2]) + 3.5 * (vr[2] - d.qvel[2])) - edf * ez[2]
                Mff = np.zeros(3); kp, kd, ki = 40.0, 7.0, 6.0
            self.Fz_p = Fz
            if self.sat == 0: self.iatt = np.clip(self.iatt + ki * eW * B4.DT, -3.0, 3.0)
            Mw = -kp * eW - kd * (wW - Rb @ w_ref * 0 - w_ref) - self.iatt + I_PITCH * al_ref + Mff
            self.Mz_dem = float(Mw[2])
            M_edf = np.cross(pb - com, edf * ez)
            A = np.zeros((4, len(on))); fmax = self.fmax_eff * wgt[on]
            for j, i in enumerate(on):
                ax = d.xmat[self.pod[i]].reshape(3, 3)[:, 0]; r = hubs[j] - com
                mo = np.cross(r, ax) - B4.PROP_P["q_per_T"] * B4.SPIN[i] * ax
                A[:, j] = [ax[2], mo[0], mo[1], mo[2]]
            b = np.array([Fz, Mw[0] - M_edf[0], Mw[1] - M_edf[1], Mw[2]]); self.b_last = b.copy()
            Wr = np.array([0.4 if ground else 1.0, 3.0, 3.0, 0.15])
            AA = np.vstack([Wr[:, None] * A, 0.02 * np.eye(len(on))]); bb = np.concatenate([Wr * b, np.zeros(len(on))])
            F = lsq_linear(AA, bb, bounds=(np.zeros(len(on)), np.maximum(fmax, 1e-6)), method="bvls").x
            for j, i in enumerate(on): cmd[i] = F[j]
        self.fan += (cmd - self.fan) * min(1.0, B4.DT / 0.04)
        self.sat = int(np.sum((cmd >= self.fmax_eff - 1e-6) & (wgt > 0.99)))
        for i in range(8):
            if self.fan[i] > 1e-3:
                R = d.xmat[self.pod[i]].reshape(3, 3); f = self.fan[i] * R[:, 0]
                d.xfrc_applied[self.pod[i], :3] = f
                d.xfrc_applied[self.pod[i], 3:] = np.cross(R[:, 0] * C.BLADE_OFF + d.xpos[self.pod[i]] - d.xipos[self.pod[i]], f)
                d.xfrc_applied[self.pod[i], 3:] -= B4.PROP_P["q_per_T"] * B4.SPIN[i] * self.fan[i] * R[:, 0]

    # ---------------------------------------------------------------- run
    def run(self, t_end=16.0):
        m, d = self.m, self.d
        frames = []; nxt = 0.0; t_ctrl = -1.0; M = self.M; qv_prev = d.qvel.copy(); dense = False
        while d.time < t_end:
            t = d.time
            if t - t_ctrl >= B4.CTRL_DT - 1e-9:
                self.control(t, B4.CTRL_DT); t_ctrl = t
                if self.phase == "done": break
            d.qfrc_applied[:] = 0
            self.clutch(self.T_line)
            self.thrust(t)
            d.qfrc_applied[self.imp_d + 2] += 0.2 * C.G
            mujoco.mj_step(m, d)
            if not np.isfinite(d.qpos).all():
                print("NaN at", t); break
            qacc = (d.qvel - qv_prev) / B4.DT; qv_prev = d.qvel.copy()
            frc = np.abs(d.actuator_force.reshape(8, C.NJ))
            self.qa_hist = (getattr(self, "qa_hist", []) + [qacc[self.da]])[-5:]
            gear = (frc + C.ARMATURE * np.abs(np.mean(self.qa_hist, axis=0)) * 2) / C.GEAR_LIMIT
            self.gear_acc = np.maximum(getattr(self, "gear_acc", gear * 0), gear)
            # dense recording (300 fps) around push-off and touchdown, for the slow-motion replays
            dense = self.phase in ("push", "touch") or (self.phase == "air" and t - self.t_ph < 0.25) or (self.phase == "crouch" and t - self.t_ph > T_CROUCH - 0.15)
            if t >= nxt - 1e-9:
                Rb = d.xmat[self.torso].reshape(3, 3)
                slip = np.zeros((8, C.NJ))
                for (i, k), qa in self.cq.items(): slip[i, k] = abs(np.degrees(d.qpos[qa]))
                ph = self.phase
                M["servo"][ph] = max(M["servo"].get(ph, 0), float(self.load.max()))
                M["gear"][ph] = max(M["gear"].get(ph, 0), float(self.gear_acc.max()))
                M["slip"][ph] = max(M["slip"].get(ph, 0), float(slip.max()))
                M["sat"][ph] = M["sat"].get(ph, 0) + (1 if self.sat > 0 else 0) / (300 if dense else 30)
                M["att"][ph] = max(M["att"].get(ph, 0), self.att_err)
                M["fan"] = max(M["fan"], float(self.fan.max())); M["vmin"] = min(M["vmin"], self.bat.V); M["belly"] = max(M["belly"], self.belly_f)
                pitch = float(np.degrees(np.arctan2(-Rb[2, 0], Rb[2, 2])))
                frames.append(dict(t=t, qpos=d.qpos.copy(), fan=self.fan.copy(), edf=self.edf, servo_arm=self.load.max(1), slip_arm=slip.max(1),
                                   pitch=pitch, pitch_ref=self.pitch_ref(t)[0], att=self.att_err, foot=self.foot_f.copy(), V=self.bat.V, I=self.bat.I,
                                   soc=self.bat.soc, fmax=self.fmax_eff, com=d.subtree_com[self.torso].copy(), vel=d.qvel[:3].copy(),
                                   label=self.label, phase=ph, sat=self.sat, belly=self.belly_f, load=self.load.copy(), qcmd=self.q_cmd.copy(),
                                   qdcmd=self.qd_cmd.copy(), qdm=2 * d.qvel[self.da].copy(), gear=float(self.gear_acc.max()), T=self.T_line,
                                   dense=dense, wgt=self.wgt.copy(), lean=(self.lean_x if self.lean_x is not None else 0.0),
                                   cz=np.array([d.xmat[self.pod[i]].reshape(3, 3)[2, 0] for i in range(8)]), goal=self.goal.copy()))
                self.gear_acc = self.gear_acc * 0
                nxt += 1 / 300 if dense else 1 / 30
        return frames


if __name__ == "__main__":
    t0 = time.time(); H = Hop()
    print(f"robot {C.M_ROBOT:.2f} kg, W {C.W_ROBOT:.1f} N, claw-prop max {B4.F_MAX:.1f} N (XL), hop {DX:.2f} m")
    fr = H.run(float(os.environ.get("HOP_T", 16)))
    print(f"sim {H.d.time:.1f} s in {time.time() - t0:.0f} s wall | end phase {H.phase}")
    M = H.M
    for ph in M["servo"]:
        print(f"  {ph:8s} servo {M['servo'][ph]:.2f} x stall | gear {M['gear'][ph]:.2f} | slip {M['slip'][ph]:4.1f} deg | "
              f"att err {M['att'].get(ph, 0):5.1f} deg | claw-props saturated {M['sat'][ph]:.2f} s")
    com = np.array([f["com"] for f in fr])
    print(f"  apex CoM {com[:, 2].max():.3f} m | travel {com[-1, 0] - com[0, 0]:.3f} m | min pack {M['vmin']:.1f} V | max claw-prop {M['fan']:.1f} N | belly {M['belly']:.0f} N")
    print("  events:", {k: round(v, 2) for k, v in H.ev.items()})
    keys = [k for k in fr[0] if k not in ("label", "phase")]
    np.savez_compressed("hop4.npz", **{k: np.array([f[k] for f in fr]) for k in keys}, label=np.array([f["label"] for f in fr]),
                        phase=np.array([f["phase"] for f in fr]))
    json.dump(dict(M=M, ev=H.ev, end=H.phase, dx=DX), open("hop4.json", "w"), indent=1)
