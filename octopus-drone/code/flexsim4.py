"""Flex flight in the full-robot MuJoCo model: one continuous flight that morphs through the uneven-height modes of
flex4.py, two dynamic modes (a precessing wedge and a travelling wave), a pass through a 0.75 m gap in the NARROW mode
(tour), rotor failures with the robot re-posing itself (dead arms tuck, live arms close the gap; fail), and an EDF
failure followed by a rotor failure (edf).

Built on body4 (same model, power model with battery sag, prop reaction torque, spinal tracker, thrust law).
Robot: rev 4 + XL claw-props + 2 packs.  What is added on top of body4:
  * the base flight pose of every arm is a function of time (flex4 height track / special poses); tentacle steering
    leans the thrust axes around that moving base, including bases that are not vertical ("deep" arms lean out 20 deg)
  * per-rotor thrust ceilings from the arm's own static limit in its current pose (flex4.thrust_window, 0.75 x stall),
    and a wake loss on a rotor under a higher rotor (est.)
  * rotor / EDF failures: thrust is cut at once, the controller learns of it DETECT s later (ESC rpm telemetry, est.),
    stops allocating to that rotor, raises the EDF to 100 % and looks up a recovery pose (flex4.best_recovery)
python3 flexsim4.py [tour|fail|edf]   -> flexsim_<tag>.npz / .json
"""
import os, sys, json, time
os.environ.setdefault("CEPH_PROP", "xl"); os.environ.setdefault("CEPH_PACKS", "2")
import numpy as np, mujoco
from scipy.optimize import lsq_linear
import cephalo4 as C
import sim4 as S4
import body4 as B4
import power4 as PW
import flex4 as F
import states4 as ST

D = C.DEG
Z0 = 1.00
SOC = float(os.environ.get("CEPH_SOC", "1.0"))
DETECT = 0.15
EDF_CRUISE = 0.80
KI_PSI = 4.0                              # yaw integral (N m / rad s): trims the reaction torque left unbalanced by a dead rotor
GAINS = dict(kp_xy=2.87, kd_xy=7.27, ki_xy=0.54, a_max=2.43, lean_max=np.radians(30), kp_att=40.5, kd_att=6.8, ki_att=8.7,
             kp_z=6.7, kd_z=2.3, kp_psi=7.5, kd_psi=4.0, tau_scale=1.02, mz_alloc=0.47)      # quad4 trained gains, lean 30 deg
if os.environ.get("FLEX_GAINS"): GAINS.update(json.loads(os.environ["FLEX_GAINS"]))
GAP_Y, GAP_W = 1.30, 0.75                # two posts the NARROW mode flies between (drawn; clearance checked, no contact model)


def mj5(u):
    u = np.clip(u, 0, 1); return u ** 3 * (10 - 15 * u + 6 * u * u)


def as_q(spec):
    return spec if isinstance(spec, np.ndarray) else F.pose_q(spec)


class Morph:
    """Per-arm pose plan from spec a to spec b.  Two track heights morph along the track (the hub stays on it);
    anything else blends in joint space.  Arms start `stagger` s apart so the change runs around the body as a wave."""

    def __init__(self, t0, T, A, B, stagger=0.0, order=None):
        self.t0, self.T, self.A, self.B = t0, T, list(A), list(B)
        self.delay = np.array([stagger * (order.index(i) if order else i) for i in range(8)])
        self.qa = [None if (isinstance(a, float) and isinstance(b, float)) else as_q(a) for a, b in zip(A, B)]
        self.qb = [None if q is None else as_q(b) for q, b in zip(self.qa, B)]
        self.t1 = t0 + T + self.delay.max()

    def q(self, t):
        out = np.zeros((8, 8))
        for i in range(8):
            u = mj5((t - self.t0 - self.delay[i]) / self.T)
            if self.qa[i] is None: out[i] = F.q_track(self.A[i] + (self.B[i] - self.A[i]) * u)
            else: out[i] = self.qa[i] + (self.qb[i] - self.qa[i]) * u
        return out

    def axes(self, t):
        """Thrust axes to hold during the morph: straight from the start pose's axis to the end pose's axis.  (A blend
        in joint space between two poses with bent yaw joints tilts the axes on the way; with 8 arms tilting in the
        same sense that is a yaw torque larger than the yaw control has.)"""
        out = np.zeros((8, 3))
        for i in range(8):
            u = mj5((t - self.t0 - self.delay[i]) / self.T)
            a0 = F.hub_of(i, as_q(self.A[i]))[1]; a1 = F.hub_of(i, as_q(self.B[i]))[1]
            a = a0 + (a1 - a0) * u; out[i] = a / np.linalg.norm(a)
        return out

    def end_specs(self):
        return list(self.B)


class Dynamic:
    """Heights as a function of time on the track: z_i(t) = z0 + amp(t) * cos(lobes * az_i - phase(t))."""

    def __init__(self, t0, T, z0, amp, lobes, turns, ramp=1.2, zs0=None):
        self.t0, self.T, self.z0, self.amp, self.lobes, self.turns, self.ramp = t0, T, z0, amp, lobes, turns, ramp
        self.zs0 = np.full(8, z0) if zs0 is None else np.asarray(zs0, float)       # heights the arms start from
        self.t1 = t0 + T

    def z(self, t):
        s = t - self.t0
        env = mj5(s / self.ramp) * (1 - mj5((s - (self.T - self.ramp)) / self.ramp))
        ph = 2 * np.pi * self.turns * mj5(s / self.T) if self.turns < 1.01 else 2 * np.pi * self.turns * s / self.T
        zb = self.zs0 + (self.z0 - self.zs0) * mj5(s / self.ramp)
        return [float(np.clip(zb[i] + env * self.amp * np.cos(self.lobes * F.az_of(i) - ph), F.Z_LO, 0.43)) for i in range(8)]

    def q(self, t):
        return np.array([F.q_track(z) for z in self.z(t)])

    def end_specs(self):
        return [float(self.z0)] * 8


class ZRef:
    """Altitude reference with a feed-forward for arm motion: the loop holds the plate height, so when the arms move
    their mass up or down the rotors must supply M x (acceleration of the COM relative to the plate)."""

    def __init__(self, plan, S):
        self.plan, self.S = plan, S

    def at(self, t):
        z, v, a = self.plan.at(t)
        return z, v, a + self.S.a_rel

    def done(self, t):
        return self.plan.done(t)


class Flex(B4.Body):
    def __init__(self, Z0=Z0):
        super().__init__([], start="stand")
        self.Z0 = Z0
        m, d = self.m, self.d
        self.bat = PW.Battery(B4.PACKS, SOC)
        for i in range(8):
            g = m.geom(f"prop{i}").id; m.geom_contype[g] = 0; m.geom_conaffinity[g] = 0
        d.qpos[:] = 0; d.qvel[:] = 0; d.qpos[3] = 1.0; d.qpos[2] = Z0
        d.qpos[self.imp_q:self.imp_q + 3] = [0, 0, -5]; d.qpos[self.imp_q + 3] = 1
        self.specs = list(F.MODES["TULIP"]["specs"]); self.mode = "TULIP"
        q = F.config(self.specs)
        for i in range(8):
            for k in range(8):
                d.qpos[self.ja[i, k]] = q[i, k] / 2; d.qpos[self.jb[i, k]] = q[i, k] / 2
        self.q_base = q.copy(); self.q_cmd = q.copy(); self.goal = q.copy(); self.goal_prev = q.copy(); self.q_ik = q.copy()
        self.q_geo = q.copy(); self.dq_air = np.zeros((8, 8))
        d.ctrl[:] = q.ravel(); mujoco.mj_forward(m, d)
        self.edf = EDF_CRUISE * C.EDF_MAX; self.edf_target = self.edf
        self.fan[:] = (C.W_ROBOT - self.edf) / 8
        self.fans_on = True; self.air = 1.0; self.airborne = True; self.steering = True; self.steer_w = 1.0; self.t_steer = -10
        self.gate = np.ones(8); self.gate_s = np.ones(8); self.t_in = [-1.0] * 8
        p = d.subtree_com[self.torso][:2].copy()
        self.xyplan = B4.Quintic(0, 1e-3, p, p); self.zplan = ZRef(B4.Quintic(0, 1e-3, Z0, Z0), self); self.yawplan = B4.Quintic(0, 1e-3, 0.0, 0.0)
        self.a_rel = 0.0; self.cz_hist = []; self.Ipsi = 0.0
        self.T_line = C.T_LINE["firm"]; self.winch_target = self.T_line
        self.g.update(GAINS)
        self.plan = None; self.lean_next = self.g["lean_max"]
        self.breath = 1.0                                 # scale of the idle breathing wave (tight poses turn it down)
        self.hold_axis = False                            # True: morphs hold interpolated thrust axes (flexoddsim4)
        self.dead = {}; self.known = set(); self.edf_dead = None; self.edf_known = False
        self.capfrac = np.ones(8); self.wake = np.zeros(8); self.cap = np.full(8, 28.0)
        self.label = "TULIP"; self.sub = F.MODES["TULIP"]["text"]; self.note = ""
        self.events = []

    # ---- base pose
    def set_plan(self, plan):
        self.plan = plan

    def base(self, t):
        if self.plan is None: return self.q_base
        q = self.plan.q(t)
        if t >= self.plan.t1:
            self.specs = self.plan.end_specs(); self.plan = None
            self.g["lean_max"] = self.lean_next
        return q

    def cur_specs(self, t):
        """Where the arms are now, as specs a new plan can start from (track heights if at rest on the track)."""
        if self.plan is None: return list(self.specs)
        if isinstance(self.plan, Dynamic): return self.plan.z(t)
        return [self.q_base[i].copy() for i in range(8)]

    def morph_to(self, t, specs, T=1.8, stagger=0.06, order=None):
        self.set_plan(Morph(t, T, self.cur_specs(t), specs, stagger, order))

    # ---- tentacle steering around a moving, possibly tilted base axis (body4.fly_arms with a base axis)
    def fly_arms(self, t, dt):
        d = self.d
        Rb = d.xmat[self.torso].reshape(3, 3); com = d.subtree_com[self.torso]
        p, v, a = self.xyplan.at(t)
        e = p - com[:2]
        g_ = self.g
        self.I = np.clip(self.I + g_["ki_xy"] * e * dt, -1.0, 1.0)
        vel = d.qvel[0:2]
        acc = a + g_["kp_xy"] * e + g_["kd_xy"] * (v - vel) + self.I + 0.5 * B4.RHO * B4.CDA * np.linalg.norm(vel) * vel / C.M_ROBOT
        n = np.linalg.norm(acc)
        if n > g_["a_max"]: acc *= g_["a_max"] / n
        Fh = (C.M_ROBOT + self.payload) * acc
        wW = Rb @ d.qvel[3:6]
        yr, vyr, _ = self.yawplan.at(t)
        yaw = float(np.arctan2(Rb[1, 0], Rb[0, 0]))
        epsi = B4.wrap(yr - yaw)
        self.Ipsi = float(np.clip(self.Ipsi + KI_PSI * epsi * dt, -2.0, 2.0))
        Mz = float(np.clip(g_["kp_psi"] * epsi + g_["kd_psi"] * (vyr - wW[2]) + self.Ipsi, -B4.MZ_MAX, B4.MZ_MAX))
        self.Mz_dem = Mz
        hub = np.array([d.xpos[self.pod[i]] + d.xmat[self.pod[i]].reshape(3, 3)[:, 0] * C.BLADE_OFF for i in range(8)])
        r = hub[:, :2] - com[:2]; rn = np.linalg.norm(r, axis=1); rh = r / rn[:, None]
        tan = np.stack([-rh[:, 1], rh[:, 0]], 1)
        f = np.maximum(self.fan, 2.0)
        g = self.live_mask().astype(bool)
        Fn = np.linalg.norm(Fh)
        u = Fh / Fn if Fn > 1e-6 else np.zeros(2)
        w = (np.clip(-(rh @ u), 0, 1) ** 1.5 + 0.05) * g
        lean = (w / max((f * w).sum(), 1e-6))[:, None] * Fh[None, :]
        lean = lean + (tan * Mz * (1 - g_["mz_alloc"]) / max((f * rn * g).sum(), 1e-6)) * g[:, None]
        ln = np.linalg.norm(lean, axis=1)
        lean *= (np.minimum(ln, np.sin(g_["lean_max"])) / np.maximum(ln, 1e-9))[:, None]
        self.lean = np.degrees(np.arcsin(np.minimum(np.linalg.norm(lean, axis=1), 1)))
        ph = 2 * np.pi * t / B4.BREATH_T
        for i in range(8):
            if self.override[i] is not None:
                self.q_geo[i] = self.override[i]; self.dq_air[i] = 0.0; self.goal[i] = self.override[i]
                continue
            lb = Rb.T @ np.array([lean[i, 0], lean[i, 1], 0.0])
            s = np.linalg.norm(lb[:2])
            a_des = np.array([lb[0], lb[1], np.sqrt(max(1 - s * s, 0))]) + (self.a_base[i] - F.UP)
            a_des /= np.linalg.norm(a_des)
            q = self.q_geo[i]
            a0, J, Jp = self.axis_jac(i, q)
            JW = J @ self.Wd
            step = self.Wd @ J.T @ np.linalg.solve(JW @ J.T + 1e-3 * np.eye(3), a_des - a0)
            br = self.breath * B4.BREATH_AMP * np.sin(ph - 2 * np.pi * i / 8 - 0.7 * np.arange(8))
            Nn = np.eye(8) - self.Wd @ J.T @ np.linalg.pinv(JW @ J.T, rcond=1e-4) @ J
            self.q_geo[i] = np.clip(q + np.clip(step, -0.15, 0.15), C.LIM[:, 0], C.LIM[:, 1])
            tgt = self.q_geo[i] + Nn @ br
            qb = self.q_base[i]
            self.dq_air[i] += (tgt - qb - self.dq_air[i]) * np.minimum(1, dt / (B4.TAU_J * g_["tau_scale"]))
            self.goal[i] = qb + self.dq_air[i]

    def allocate_n(self, A, b, w, fmax):
        """body4's attitude-first mixer, with a bounded least-squares fallback.  With rotors lost on one side the
        min-norm 'pure collective' direction of the body4 mixer gets negative entries and it then drops the collective
        to zero (all rotors off); whenever its answer misses the demand, solve instead
        min |W (A f - b)|, 0 <= f <= fmax with roll/pitch weighted 25x and yaw 4x against lift.
        After a rotor loss the spin directions no longer pair up, so the yaw row is dropped: yaw then goes entirely
        to tentacle lean (mz_alloc = 0) and the leftover reaction torque is trimmed by the yaw integral."""
        if self.known and len(b) == 4:
            A, b = A[:3], b[:3]
        F0 = B4.Body.allocate_n(A, b, w, fmax)
        r = A @ F0 - b
        if abs(r[0]) < 0.5 + 0.02 * abs(b[0]) and np.abs(r[1:3]).max() < 0.3:
            return F0
        sw = np.array([1.0, 25.0, 25.0, 4.0][:len(b)])
        Aw = np.vstack([A * sw[:, None], 0.02 * np.diag(1 / np.maximum(w, 1e-3))])
        bw = np.concatenate([b * sw, np.zeros(len(w))])
        return lsq_linear(Aw, bw, bounds=(np.zeros(len(w)), np.maximum(fmax, 1e-6)), method="bvls").x

    def live_mask(self):
        return np.array([0.0 if i in self.known else 1.0 for i in range(8)])

    # ---- failures
    def kill(self, t, rotor=None, edf=False):
        if rotor is not None: self.dead[rotor] = t
        if edf: self.edf_dead = t

    def detect(self, t):
        """Controller side: notice dead rotors DETECT s after they stop, then pick the response."""
        new = [i for i, td in self.dead.items() if i not in self.known and t - td >= DETECT]
        new_edf = self.edf_dead is not None and not self.edf_known and t - self.edf_dead >= DETECT
        if not new and not new_edf: return
        self.known |= set(new); self.edf_known = self.edf_known or new_edf
        self.edf_target = 0.0 if self.edf_known else C.EDF_MAX
        self.g["mz_alloc"] = 0.0
        self.winch_target = C.T_LINE["tight"]             # emergency: clutches tight so loaded arms cannot fold
        dead = tuple(sorted(self.known))
        if not dead: self.note = "EDF lost: 8 rotors carry everything"; return
        specs = list(F.MODES[self.mode]["specs"])          # recovery is looked up from the mode's own pose + all dead rotors
        r0, r1 = F.best_recovery(specs, dead, not self.edf_known, self.bat.soc)
        choice, name = r1, self.mode
        if r1["grade"] < 1:                               # this mode cannot hover at all any more: take the mode with the most authority left
            best = None
            for nm in F.ORDER:
                _, rr = F.best_recovery(F.MODES[nm]["specs"], dead, not self.edf_known, self.bat.soc)
                if best is None or (rr["grade"], rr["auth"]) > (best[1]["grade"], best[1]["auth"]): best = (nm, rr)
            name, choice = best
        self.events.append(dict(t=float(t), dead=list(dead), edf_out=bool(self.edf_known), asis_grade=int(r0["grade"]), asis_util=float(min(r0["util"], 9.99)),
                                asis_auth=float(r0["auth"]), mode=name, how=choice["how"], grade=int(choice["grade"]), util=float(choice["util"]), auth=float(choice["auth"])))
        self.mode = name
        if choice["how"] != "as-is":
            self.target_specs = choice["specs"]
            self.morph_to(t, choice["specs"], T=1.3, stagger=0.0)
            self.note = f"rotor{'s' if len(dead) > 1 else ''} {' + '.join(map(str, dead))} out: dead arm{'s' if len(dead) > 1 else ''} tuck, live arms close the gap ({name})"
        else:
            self.note = f"rotor{'s' if len(dead) > 1 else ''} {' + '.join(map(str, dead))} out: {name} still flyable as it is"

    # ---- per-rotor ceilings (arm static limit in the current pose, wake)
    def update_caps(self):
        Q = self.q_cmd
        hubs = np.array([F.hub_of(i, Q[i])[0] for i in range(8)])
        wake = np.zeros(8)
        for i in range(8):
            for j in range(8):
                if i == j or i in self.dead or j in self.dead or hubs[j, 2] <= hubs[i, 2] + 0.02: continue
                dd = np.linalg.norm(hubs[i, :2] - hubs[j, :2])
                if dd < 2 * F.R_DISC:
                    a = 2 * F.R_DISC ** 2 * np.arccos(dd / (2 * F.R_DISC)) - 0.5 * dd * np.sqrt(4 * F.R_DISC ** 2 - dd * dd)
                    wake[i] = max(wake[i], a / (np.pi * F.R_DISC ** 2))
        self.wake = wake
        self.cap = np.minimum(F.caps_of(Q), self.fmax_eff)
        self.capfrac = np.clip(self.cap / self.fmax_eff, 0.05, 1.0)

    def thrust(self, t):
        super().thrust(t)
        d = self.d
        for i in range(8):
            if i in self.dead:
                d.xfrc_applied[self.pod[i]] = 0.0; self.fan[i] = 0.0
            elif self.wake[i] > 0:
                d.xfrc_applied[self.pod[i]] *= (1 - F.WAKE_LOSS * self.wake[i])
        if self.edf_dead is not None:                     # EDF thrust gone at once (super() already applied self.edf)
            Rb = d.xmat[self.torso].reshape(3, 3); ez = Rb[:, 2]; pb = d.xpos[self.torso]
            d.xfrc_applied[self.torso, :3] -= self.edf * ez
            d.xfrc_applied[self.torso, 3:] -= np.cross(pb - d.xipos[self.torso], self.edf * ez)

    # ---- run
    def run(self, script, t_end, fps=30):
        """script: list of (t, fn(self, t)) executed once when the time comes."""
        m, d = self.m, self.d
        script = sorted(script, key=lambda s: s[0]); si = 0
        frames = []; nxt = 0.0; t_ctrl = -1.0; k_ctrl = 0
        stats = {}
        t0w = time.time()
        while d.time < t_end:
            t = d.time
            if t - t_ctrl >= B4.CTRL_DT - 1e-9:
                while si < len(script) and t >= script[si][0] - 1e-9:
                    script[si][1](self, t); si += 1
                self.sense()
                fan_true = np.array([0.0 if i in self.dead else self.fan[i] for i in range(8)])
                self.bat.step(0.0 if self.edf_dead is not None else self.edf, fan_true, self.load, B4.CTRL_DT, k_claw=B4.PROP_P["K"])
                self.fmax_eff = PW.claw_max(B4.PROP, self.bat.V); self.edf_cap = min(C.EDF_MAX, self.bat.edf_max())
                self.detect(t)
                qb = self.base(t)
                self.q_geo += qb - self.q_base; self.q_base = qb.copy()
                if self.hold_axis and self.plan is not None and hasattr(self.plan, "axes"): self.a_base = self.plan.axes(t)
                else: self.a_base = np.array([F.hub_of(i, qb[i])[1] for i in range(8)])
                self.override = [None] * 8
                self.fly_arms(t, B4.CTRL_DT)
                if k_ctrl % 5 == 0: self.update_caps()
                self.gate = self.capfrac * self.live_mask()
                self.spine(B4.CTRL_DT)
                if os.environ.get("FLEX_FF", "1") == "1":       # COM-shift feed-forward from the commanded joint angles
                    self.cz_hist = (self.cz_hist + [float(C.robot_com(self.q_cmd, F.Z3)[2])])[-3:]
                    if len(self.cz_hist) == 3:
                        raw = (self.cz_hist[2] - 2 * self.cz_hist[1] + self.cz_hist[0]) / B4.CTRL_DT ** 2
                        self.a_rel += (float(np.clip(raw, -6, 6)) - self.a_rel) * min(1, B4.CTRL_DT / 0.04)
                d.ctrl[:] = self.q_cmd.ravel()
                self.T_line += (self.winch_target - self.T_line) * min(1, B4.CTRL_DT / 0.15)
                t_ctrl = t; k_ctrl += 1
            d.qfrc_applied[:] = 0
            self.clutch(self.T_line)
            self.thrust(t)
            d.qfrc_applied[self.imp_d + 2] += 0.2 * C.G
            mujoco.mj_step(m, d)
            if not np.isfinite(d.qpos).all() or d.qpos[2] < 0.30:
                print(f"CRASH at t {t:.2f} ({self.label})"); stats["crash"] = float(t); break
            if t >= nxt - 1e-9:
                Rb = d.xmat[self.torso].reshape(3, 3)
                tilt = float(np.degrees(np.arccos(np.clip(Rb[2, 2], -1, 1)))); yaw = float(np.degrees(np.arctan2(Rb[1, 0], Rb[0, 0])))
                com = d.subtree_com[self.torso].copy(); ref = self.xyplan.at(t)[0].copy()
                slip = np.zeros(8)
                for (i, k), qa in self.cq.items(): slip[i] = max(slip[i], abs(np.degrees(d.qpos[qa])))
                fan_true = np.array([0.0 if i in self.dead else self.fan[i] * (1 - F.WAKE_LOSS * self.wake[i]) for i in range(8)])
                frames.append(dict(t=t, qpos=d.qpos.copy(), fan=fan_true, edf=0.0 if self.edf_dead is not None else self.edf, tilt=tilt, yaw=yaw,
                                   com=com, xyref=ref, zerr=float(d.qpos[2] - self.zplan.at(t)[0]), V=self.bat.V, I=self.bat.I, soc=self.bat.soc,
                                   fmax=self.fmax_eff, cap=self.cap.copy(), servo_arm=self.load.max(1), slip_arm=slip, sat=self.sat,
                                   dead=np.array([i in self.dead for i in range(8)]), edf_dead=self.edf_dead is not None,
                                   lean=self.lean.copy(), T=self.T_line, label=self.label, sub=self.sub, note=self.note))
                if self.label != getattr(self, "_lab", None): self._lab = self.label; self._seg = getattr(self, "_seg", 0) + 1
                s = stats.setdefault(f"{self._seg:02d} {self.label}", dict(t0=float(t), t1=float(t), exy=0.0, ez=0.0, tilt=0.0, yaw=0.0, servo=0.0, slip=0.0, sat=0,
                                                      fan_min=99.0, fan_max=0.0, vmin=99.0, imax=0.0, n=0, exy_sum=0.0))
                exy = float(np.linalg.norm(com[:2] - ref)); live = [i for i in range(8) if i not in self.dead]
                s["t1"] = float(t); s["exy"] = max(s["exy"], exy); s["exy_sum"] += exy; s["n"] += 1; s["ez"] = max(s["ez"], abs(frames[-1]["zerr"]))
                s["tilt"] = max(s["tilt"], tilt); s["yaw"] = max(s["yaw"], abs(B4.wrap(np.radians(yaw) - self.yawplan.at(t)[0]) / D))
                s["servo"] = max(s["servo"], float(self.load.max())); s["slip"] = max(s["slip"], float(slip.max())); s["sat"] = max(s["sat"], int(self.sat))
                s["fan_min"] = min(s["fan_min"], float(fan_true[live].min())); s["fan_max"] = max(s["fan_max"], float(fan_true[live].max()))
                s["vmin"] = min(s["vmin"], float(self.bat.V)); s["imax"] = max(s["imax"], float(self.bat.I))
                nxt += 1 / fps
        print(f"sim {d.time:.1f} s in {time.time() - t0w:.0f} s wall | battery {self.bat.soc * 100:.0f} % left, {self.bat.ah:.2f} Ah used")
        return frames, stats


# ---------------------------------------------------------------- scripts
def set_label(label, sub="", note=None):
    def f(S, t):
        S.label, S.sub = label, sub
        if note is not None: S.note = note
    return f


def go_mode(name, T=1.8, stagger=0.06):
    def f(S, t):
        S.mode = name; S.label = name; S.sub = F.MODES[name]["text"]; S.note = ""
        sp = F.MODES[name]["specs"]
        if S.known: sp = F.best_recovery(sp, tuple(sorted(S.known)), not S.edf_known, S.bat.soc)[1]["specs"]
        S.target_specs = sp
        S.lean_next = np.radians(F.MODES[name].get("lean", F.LEAN_DEFAULT))      # tight modes lean less: discs sit close to arms
        S.g["lean_max"] = min(S.g["lean_max"], S.lean_next)
        S.morph_to(t, sp, T, stagger)
    return f


def go_dynamic(label, sub, T, z0, amp, lobes, turns):
    def f(S, t):
        S.label, S.sub, S.note = label, sub, ""
        zs0 = S.cur_specs(t)
        assert all(isinstance(z, float) for z in zs0), "dynamic modes start from a pose on the height track"
        S.set_plan(Dynamic(t, T, z0, amp, lobes, turns, zs0=zs0)); S.mode = "TULIP"; S.lean_next = np.radians(F.LEAN_DEFAULT)
    return f


def fly(dx, dy, T, dz=0.0):
    def f(S, t):
        p, v, a = S.xyplan.at(t); S.xyplan = B4.Quintic(t, T, p, p + np.array([dx, dy]), v, a)
        if dz:
            z, vz, az = S.zplan.plan.at(t); S.zplan = ZRef(B4.Quintic(t, T, z, z + dz, vz, az), S)
    return f


def kill(rotor=None, edf=False):
    def f(S, t):
        S.kill(t, rotor, edf)
        S.note = (f"ROTOR {rotor} FAILS" if rotor is not None else "EDF FAILS")
    return f


def tour_script():
    s = []; t = 1.5
    HOLD, MOR = 2.2, 1.8
    for name in ["CANDLE", "CROWN", "HANG + 2 LOW", "DOUBLE HELIX", "STAIRCASE", "WEDGE"]:
        s.append((t, go_mode(name, MOR))); t += MOR + 0.5 + HOLD
    s.append((t, go_mode("TULIP", 1.4))); t += 2.1
    s.append((t, go_dynamic("PRECESSING WEDGE", "the slanted rotor plane swings once around the body in 5 s", 7.0, 0.21, 0.20, 1, 1.0))); t += 7.2
    s.append((t, go_dynamic("TRAVELLING WAVE", "a two-lobed height wave runs around the arms (jellyfish)", 6.0, 0.22, 0.18, 2, 2.0))); t += 6.2
    s.append((t, go_mode("LOPSIDED", MOR))); t += MOR + 0.5 + HOLD
    s.append((t, go_mode("NARROW", MOR))); t += MOR + 0.9
    s.append((t, set_label("NARROW: through the gap", F.MODES["NARROW"]["text"], f"posts {GAP_W:.2f} m apart"))); s.append((t, fly(0.0, 2 * GAP_Y, 8.0))); t += 8.4
    s.append((t, go_mode("TULIP", MOR))); t += MOR + 1.2
    return s, t, 1.0


def fail_script(t0=0.0):
    s = []; t = t0 + 1.2
    s.append((t, kill(rotor=3))); t += 2.6
    s.append((t, go_mode("CROWN", 1.8))); t += 3.6
    s.append((t, go_mode("TULIP", 1.6))); t += 2.4
    s.append((t, kill(rotor=4))); t += 4.2
    s.append((t, go_mode("STAIRCASE", 1.8))); t += 3.8
    s.append((t, go_mode("TULIP", 1.6))); t += 2.6
    s.append((t, kill(rotor=5))); t += 6.5
    return s, t, 2.5


def edf_script(t0=0.0):
    s = []; t = t0 + 1.0
    s.append((t, go_mode("HANG + 2 LOW", 1.8))); t += 3.0
    s.append((t, kill(edf=True))); t += 3.5
    s.append((t, go_mode("WEDGE", 1.8))); t += 3.5
    s.append((t, kill(rotor=6))); t += 4.5
    return s, t, 1.5


def save(frames, stats, S, tag):
    keys = [k for k in frames[0] if k not in ("label", "sub", "note")]
    np.savez_compressed(f"flexsim_{tag}.npz", **{k: np.array([f[k] for f in frames]) for k in keys},
                        label=np.array([f["label"] for f in frames]), sub=np.array([f["sub"] for f in frames]), note=np.array([f["note"] for f in frames]))
    for s in stats.values():
        if isinstance(s, dict): s["exy_mean"] = s.pop("exy_sum") / max(s["n"], 1)
    json.dump(dict(stats=stats, events=S.events, gains={k: float(v) for k, v in S.g.items()}, soc0=SOC, soc1=S.bat.soc, ah=S.bat.ah),
              open(f"flexsim_{tag}.json", "w"), indent=1)


if __name__ == "__main__":
    which = sys.argv[1] if len(sys.argv) > 1 else "tour"
    script, t_end, z0 = dict(tour=tour_script, fail=fail_script, edf=edf_script)[which]()
    S = Flex(z0)
    frames, stats = S.run(script, t_end)
    for k, s in stats.items():
        if not isinstance(s, dict): continue
        print(f"{k:17s} {s['t0']:5.1f}-{s['t1']:5.1f} s | pos err mean {s['exy_sum'] / max(s['n'], 1) * 100:4.1f} max {s['exy'] * 100:4.1f} cm | alt {s['ez'] * 100:4.1f} cm | tilt {s['tilt']:4.1f} | yaw {s['yaw']:4.1f} | "
              f"rotors {s['fan_min']:4.1f}..{s['fan_max']:4.1f} N sat {s['sat']} | servo {s['servo']:.2f} | slip {s['slip']:.1f} | {s['vmin']:.1f} V {s['imax']:.0f} A")
    for e in S.events: print(e)
    save(frames, stats, S, which)
