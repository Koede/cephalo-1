"""Cephalo-0 plant for co-simulation:  RobotPlant.reset(seed), RobotPlant.step(dt, commands) -> sensors.  Deterministic for a given seed.
Full description of every command and sensor field: plant_interface.json (written by write_interface.py) and cephalo0-physics.md section 3.

What the plant is.  The assembled MuJoCo robot (mjcf/cephalo0_phys.xml: fixed body, two rotors on the mast, stage, four arms with their hinges, cord, winch, crank-rocker,
lock bolts, park pins) plus the parts of the electronics that a physics engine cannot hold, written as behavioural models that match the repo interface files:
  * 12 arm servos (STS3215 winch, STS3250 crank, SCS0009 selector with a cam) and 2 steering servos: each has its own position loop, speed and torque register, supply voltage,
    count quantisation, load read-back, a thermal state.  Commands are goal positions, as on the real Feetech bus.
  * 2 ESCs with the CAN CMD / TELEM content of electronics/design/avionics/hw_interface.json (mode, omega_cmd, torque_limit, arm) and a motor model (esc.py).
  * 2 park pin pullers, 8 lock sense switches [proposed in rev 5 E5, not designed], a baro, an IMU, an optical flow sensor and a range sensor with delays and noise.
  * Aerodynamics (aero_mj.py): flight/aero.py blade-element loads on the real blade segment bodies, if aero=True.
Nothing here sets a joint angle.  Joints move from servo/ESC torque, loads and stops.  Bus voltages come in through commands["supply"]; bus currents go out in sensors["power"].
"""
import os, sys, math, json, copy
import numpy as np
import mujoco
PHYS = os.path.dirname(os.path.abspath(__file__))
if PHYS not in sys.path: sys.path.insert(0, PHYS)
import esc as ESCM
import aero_mj

G = 9.81
R_BALL = 0.150
SPOOL_R = 0.010                 # m [repo rev5 mjcf_gen SPOOL_R, assumed there]
COUNT_DEG = 360.0 / 4096        # 0.088 deg per servo count [recall: STS family, repo body_spec]
SERVO = {   # [repo rev5/arms_common.py SERVO table: joint-study servos.py]
    "STS3215": dict(stall=2.94, I_st=2.7, I_nl=0.24, V=12.0, w_nl=4.72, dps=270.0),
    "STS3250": dict(stall=4.90, I_st=4.2, I_nl=0.30, V=12.0, w_nl=5.24, dps=300.0),
    "SCS0009": dict(stall=0.23, I_st=0.9, I_nl=0.10, V=6.0, w_nl=8.0, dps=460.0),   # [assumed] no-load speed; stall and current from the repo electronics notes
}
KP_V_PER_RAD = 12.0 / math.radians(5.0)     # servo position loop: full voltage at 5 deg error [repo arms_sim.py, assumed there]
CAM_FORCE_N = 8.0                           # N at the bolt from the SCS0009 through the cam, 0.23 N m x 0.5 eff / (8 mm per 25 deg) [calc, cam not designed]
SEL_GOALS = {"A": {"locked": 0.0, "retract": 90.0}, "B": {"locked": 0.0, "L1": 90.0, "L0": 170.0}}   # selector angle (deg) for each state


def smooth(x):
    x = min(1.0, max(0.0, x)); return x * x * (3 - 2 * x)


def cam_fraction(group, bolt, th):
    """fraction of the stroke (0 = in the jaw, 1 = retracted) that the cam gives at selector angle th (deg).  A: one bolt.  B: L1 out near 90, L0 and L0n out near 170."""
    if group == "A": return smooth((th - 20.0) / 25.0)
    if bolt == "L1":                          # rev 6: L1 stays retracted from 70 deg up to 180 deg (rev 5: back in the jaw at 170).  The canted L1 bolt of B (cant -14.3 deg) has its tail 10 mm nearer to the root segment,
        return smooth((th - 45.0) / 25.0)     # whose L0 jaw sweeps into it at -20 deg of body-hinge swing (S2 first run: stuck at -19.6 deg).  The cam of body2 needs the same profile.
    return smooth((th - 135.0) / 25.0)


class Servo:
    """One smart servo (Feetech-like): goal, speed, acceleration, torque limit, enable.  The position loop and the DC motor are in the model; this is the register level."""
    def __init__(self, name, kind, supply_key="v12"):
        self.name = name; self.kind = kind; self.sp = SERVO[kind]; self.supply_key = supply_key
        self.goal = 0.0; self.speed = self.sp["dps"]; self.acc = 2000.0; self.torque_frac = 1.0; self.enable = True
        self.cmd = 0.0; self.cmd_v = 0.0; self.v_out = 0.0; self.load = 0.0; self.temp = 25.0; self.I = 0.0; self.meas = 0.0; self.dead = False; self.moving = False

    def update(self, h, meas_deg, supply, tau_out):
        """h: control period.  meas_deg: servo angle (output shaft), tau_out: output torque (N m, signed).  Returns the voltage command."""
        self.meas = round(meas_deg / COUNT_DEG) * COUNT_DEG
        if self.dead: self.v_out = 0.0; self.enable = False
        if not self.enable:
            self.cmd = self.meas; self.cmd_v = 0.0; self.v_out = 0.0; self.moving = False
        else:
            # trapezoidal goal profile with speed and acceleration registers
            err = self.goal - self.cmd
            vmax = max(self.speed, 1e-3)
            v_des = max(-vmax, min(vmax, err / max(h, 1e-6) * 0.5))
            dv = max(-self.acc * h, min(self.acc * h, v_des - self.cmd_v))
            # braking distance limit
            if abs(err) < self.cmd_v ** 2 / (2 * self.acc) + abs(self.cmd_v) * h: v_des = 0.0; dv = max(-self.acc * h, min(self.acc * h, -self.cmd_v))
            self.cmd_v += dv; self.cmd += self.cmd_v * h
            if abs(self.goal - self.cmd) < 0.5 * COUNT_DEG and abs(self.cmd_v) < 1.0: self.cmd = self.goal; self.cmd_v = 0.0
            e = self.cmd - self.meas
            if abs(e) < 0.5 * COUNT_DEG: e = 0.0
            self.v_out = max(-supply, min(supply, KP_V_PER_RAD * math.radians(e)))
            self.moving = abs(self.cmd_v) > 0.5 or abs(e) > 1.5
        tf = abs(tau_out) / self.sp["stall"] * (self.sp["V"] / max(supply, 1.0))
        self.load = 1000.0 * tau_out / self.sp["stall"]
        self.I = (self.sp["I_nl"] + (self.sp["I_st"] - self.sp["I_nl"]) * min(tf, 1.0)) if self.enable else 0.02
        R_eq = self.sp["V"] / self.sp["I_st"]
        P = self.I ** 2 * R_eq
        self.temp += h * (P - (self.temp - 25.0) / 8.0) / 12.0         # 8 K/W, 12 J/K [assumed]
        return self.v_out


# ---------------------------------------------------------------------------------------------------- rev 6: passive stow detent
# A detent is a passive joint torque that holds a joint at its stowed angle without servo power: a spring-loaded ball or ramp pawl in a seat.  Torque profile about the stowed angle q (deg):
#   |q| <= qs : T = -Th * q / qs                      (ramps up to the hold torque over the seat half width)
#   qs < |q| < qe : T = -Th * sign(q) * (qe - |q|) / (qe - qs)    (falls to zero on the exit ramp, so the servo and cord only have to beat Th)
#   |q| >= qe : 0
# DETENTS: list of (arm group "A" or "B" or "*", joint index, Th N m, qs deg, qe deg).  Set from the environment REV6_DETENT="A:2:0.8:0.3:3,B:0:2.0:0.3:3" or from code (PL.DETENTS = [...]).
def _env_detents():
    v = os.environ.get("REV6_DETENT", "").strip()
    out = []
    for item in [x for x in v.split(",") if x]:
        g, j, th, qs, qe = item.split(":"); out.append((g, int(j), float(th), float(qs), float(qe)))
    return out


# Stage 6: the rev 6 stow detent set "dA" (the weakest set that passes S1, rev6/cephalo0-rev6.md section 4) is the default.  REV6_DETENT="" in the environment would leave it at the default;  REV6_DETENT="none" switches the detents off.
DETENTS_DA = [("A", 2, 0.30, 0.3, 3.0), ("B", 0, 0.60, 0.3, 3.0), ("B", 1, 0.30, 0.3, 3.0), ("A", 3, 0.05, 0.3, 3.0), ("B", 2, 0.05, 0.3, 3.0)]
DETENTS = [] if os.environ.get("REV6_DETENT", "").strip().lower() == "none" else (_env_detents() or list(DETENTS_DA))


class RobotPlant:
    def __init__(self, xml=None, dt=2.0e-4, mu=0.6, aero=False, incidence_deg=-1.0, imbalance=True, aero_every=5, gyro_bias=(0.006, -0.008, 0.004), extra_mass_kg=0.0, polar=None, aero_opts=None, sensor_opts=None):
        self.xml = xml or os.path.join(PHYS, "mjcf", "cephalo0_phys.xml")
        self.m = mujoco.MjModel.from_xml_path(self.xml); self.m.opt.timestep = dt; self.dt = dt
        self.mu = mu; self.use_aero = aero; self.incidence_deg = incidence_deg; self.aero_every = aero_every
        self.d = mujoco.MjData(self.m)
        self.gyro_bias0 = np.array(gyro_bias)
        self._index()
        if extra_mass_kg:                         # body2 closed-loop margin (x1.05, 5.26 kg): the missing mass is added to the fixed body, its inertia scaled with it [assumed]
            f = (self.m.body_mass[self.bF] + extra_mass_kg) / self.m.body_mass[self.bF]
            self.m.body_mass[self.bF] *= f; self.m.body_inertia[self.bF] *= f
            self.m.body_subtreemass[0] += extra_mass_kg; self.m.body_subtreemass[self.bF] += extra_mass_kg
        self.extra_mass_kg = extra_mass_kg
        self.detent_dofs = []
        if os.environ.get("REV6_L1OFF"):          # experiment (rev 6 S2 diagnosis): switch the B L1 bolt contacts off to see whether the canted L1 bolt is what stops the body-hinge swing
            for gi_ in range(self.m.ngeom):
                if (mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_GEOM, gi_) or "").endswith("boltg_L1"): self.m.geom_contype[gi_] = 0; self.m.geom_conaffinity[gi_] = 0
        for (g_, j_, Th_, qs_, qe_) in DETENTS:
            for k_ in range(4):
                if g_ not in ("*", self.group[k_]) or j_ not in self.arms[k_]["joints"]: continue
                jid = self.arms[k_]["joints"][j_]
                self.detent_dofs.append((int(self.m.jnt_dofadr[jid]), int(self.m.jnt_qposadr[jid]), Th_, math.radians(qs_), math.radians(qe_), k_, j_))
        # stage 6 additions (backward compatible: defaults reproduce the stage 5 sensor model).
        #   aero_opts   dict for AeroMJ: kappa (coax wake factor, 0.7), enable_ground (True), inc_offset_deg (0), inflow ("dynamic" | "static" | "none"), kmin
        #   sensor_opts dict, also settable at run time as plant.sopt[...]: gyro_noise / accel_noise (scale, 1.0 = 0.004 rad/s and 0.15 m/s2 per sample), flow_delay_n (flow samples of delay, 2 = 40 ms),
        #               flow_noise (scale), flow_scale (1.03), range_drop (probability that a 30 Hz range sample is reported invalid), range_burst (None or (period s, duration s) of range outages)
        self.sopt = dict(gyro_noise=1.0, accel_noise=1.0, flow_delay_n=2, flow_noise=1.0, flow_scale=1.03, range_drop=0.0, range_burst=None, flow_min_m=0.10)      # stage 7: flow_min_m = lowest belly height at which the flow is valid (default 0.10 as in stage 6; the co-simulation sets 0.08, the 80 mm minimum tracking range of the PMW3901 [web docs.px4.io PMW3901 page])
        if sensor_opts: self.sopt.update(sensor_opts)
        self.aero = aero_mj.AeroMJ(self.m, incidence_deg=incidence_deg, polar=polar, **(aero_opts or {})) if aero else None
        self.reset(0)

    # ------------------------------------------------------------------ names
    def _index(self):
        m = self.m
        J = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
        A = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
        S = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SENSOR, n)
        B = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
        self.jn = J; self.an = A; self.sn = S
        self.q_adr = lambda n: m.jnt_qposadr[J(n)]; self.d_adr = lambda n: m.jnt_dofadr[J(n)]
        self.group = {0: "A", 1: "B", 2: "A", 3: "B"}
        self.bF = B("F")
        self.rotor = {"A": dict(joint="hingeA", act=A("motorA"), pin="slideLA", pull=A("pullA"), sign=1.0), "B": dict(joint="hingeB", act=A("motorB"), pin="slideLB", pull=A("pullB"), sign=-1.0)}
        self.steer = {"x": dict(joint="hingeCX", act=A("servoX")), "y": dict(joint="hingeCY", act=A("servoY"))}
        self.arms = {}
        for k in range(4):
            g = self.group[k]; arm = dict(group=g)
            arm["winch"] = dict(act=A(f"a{k}_winch_motor"), joint=f"a{k}_winch")
            arm["crank"] = dict(act=A(f"a{k}_crank_motor"), joint=f"a{k}_crank")
            bn = ["L2"] if g == "A" else ["L0", "L0n", "L1"]
            arm["bolts"] = {b: dict(act=A(f"a{k}_bolt_{b}_act"), joint=f"a{k}_bolt_{b}") for b in bn}
            arm["joints"] = {int(self.m.joint(i).name.split("_j")[1]): i for i in range(m.njnt) if self.m.joint(i).name.startswith(f"a{k}_j")}
            arm["cord"] = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_TENDON, f"a{k}_cord")
            self.arms[k] = arm
        # stroke of every bolt
        for k, arm in self.arms.items():
            for b, bd in arm["bolts"].items(): bd["stroke"] = float(m.actuator_ctrlrange[bd["act"]][1])
        self.q0_crank = {k: float(self.m.qpos0[self.q_adr(f"a{k}_crank")]) for k in range(4)}
        self.foot_geoms = [g for g in range(m.ngeom) if "_foot_" in (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "")]
        self.ball_geoms = [g for g in range(m.ngeom) if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith("ball_")]
        self.floor_geom = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
        self.pad_geom = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor_pad")          # launch cup or landing bowl height field (pads.py), -1 on the plain floor
        self.s_gyro = m.sensor_adr[S("imu_gyro")]; self.s_acc = m.sensor_adr[S("imu_acc")]
        self.s_F = {}   # pin force sensors
        for k, arm in self.arms.items():
            arm["F"] = {j: m.sensor_adr[S(f"a{k}_F{j}")] for j in arm["joints"] if S(f"a{k}_F{j}") >= 0}

    # ------------------------------------------------------------------ reset
    def reset(self, seed=0, mu=None):
        mujoco.mj_resetData(self.m, self.d)
        self.rng = np.random.default_rng(seed)
        if mu is not None: self.mu = mu
        if not hasattr(self, "_fl0"): self._fl0 = self.m.dof_frictionloss.copy(); self._fr0 = self.m.actuator_forcerange.copy()
        else: self.m.dof_frictionloss[:] = self._fl0; self.m.actuator_forcerange[:] = self._fr0           # the servo and bush ticks write these: a reset starts from the model values
        self._set_friction()
        self.t = 0.0; self.nstep = 0
        self.servos = {}
        for k, arm in self.arms.items():
            self.servos[f"a{k}.winch"] = Servo(f"a{k}.winch", "STS3215"); self.servos[f"a{k}.crank"] = Servo(f"a{k}.crank", "STS3250")
            self.servos[f"a{k}.sel"] = Servo(f"a{k}.sel", "SCS0009", "v6")
        self.servos["steer.x"] = Servo("steer.x", "STS3215"); self.servos["steer.y"] = Servo("steer.y", "STS3215")
        self.sel_pos = {k: 0.0 for k in range(4)}          # selector (cam) angle, deg
        self.esc = {"A": ESCM.ESC("A", spin_sign=1.0), "B": ESCM.ESC("B", spin_sign=-1.0)}
        self.esc_torque_override = {"A": None, "B": None}
        self.faults = dict(bolt_stuck=set(), esc_gain={"A": 1.0, "B": 1.0})
        self.pin_cmd = {"A": 0.0, "B": 0.0}
        self.supply = dict(v12=12.0, v6=6.0, vbus=29.6)
        self.wind = np.zeros(3)
        self.omega_f = {"A": 0.0, "B": 0.0}
        self.ext_force = np.zeros(3); self.ext_torque = np.zeros(3)
        self._friction_init()
        # sensor state
        self.imu_t = -1.0; self.imu = dict(gyro=np.zeros(3), acc=np.array([0, 0, G]))
        self.gbias = self.gyro_bias0 * 1.0; self.abias = self.rng.normal(0, 0.03, 3)
        self.flow_buf = [(0.0, 0.0)] * (int(self.sopt["flow_delay_n"]) + 1); self.rng_buf = [0.0] * 2; self.flow_hold = (0.0, 0.0); self.range_hold = 0.0; self.range_ok = True
        self.baro_hold = 101325.0; self.vib_phase = 0.0
        self.last_tau = {"A": 0.0, "B": 0.0}
        self.aero_out = {}
        for key in ("_t_flow", "_t_rng", "_t_baro"):                # sensor sample clocks restart with the plant clock
            if hasattr(self, key): delattr(self, key)
        if self.aero is not None: self.aero.v_state = {"A": None, "B": None}
        mujoco.mj_forward(self.m, self.d)
        for k in range(4):                                  # servos start by holding the position they are in
            self._sync_servo_goals(k)
        return self.sensors()

    def kick(self, dv=(0, 0, 0), dw_body=(0, 0, 0)):
        """velocity step on the fixed body: dv world (m/s), dw_body body-frame angular rate (rad/s).  A tap, as the flight study sim.py kick (a disturbance, not a robot command)."""
        da = self.d_adr("Ffree"); self.d.qvel[da:da + 3] += np.asarray(dv, float); self.d.qvel[da + 3:da + 6] += np.asarray(dw_body, float)

    def set_cg_error(self, dx, dy):
        """shift the whole-vehicle centre of gravity by (dx, dy) m in body axes (a mass-balance error, as sim.py cg_off): the fixed body's inertial frame moves by dx m_total / m_F"""
        f = float(self.m.body_subtreemass[0]) / float(self.m.body_mass[self.bF])
        if not hasattr(self, "_ipos0"): self._ipos0 = self.m.body_ipos[self.bF].copy()
        self.m.body_ipos[self.bF] = self._ipos0 + np.array([dx * f, dy * f, 0.0])
        d = self.d; keep = (d.qpos.copy(), d.qvel.copy(), d.act.copy(), d.qacc_warmstart.copy())            # mj_setConst puts qpos back to qpos0: keep the state
        mujoco.mj_setConst(self.m, d)
        d.qpos[:], d.qvel[:], d.act[:], d.qacc_warmstart[:] = keep; mujoco.mj_forward(self.m, d)

    def hold(self, on):
        """test stand: weld the fixed body to the world at its start pose (S3).  The weld force is the load cell."""
        i = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_EQUALITY, "stand"); self.d.eq_active[i] = 1 if on else 0

    def stand_force(self):
        """force (world x, y, z, N) the test stand weld carries: the load cell reading of the S3 held tests"""
        d = self.d; ie = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_EQUALITY, "stand"); rows = [i for i in range(d.nefc) if d.efc_type[i] == mujoco.mjtConstraint.mjCNSTR_EQUALITY and d.efc_id[i] == ie]
        if len(rows) < 3 or not d.eq_active[ie]: return np.zeros(3)
        return np.array([d.efc_force[r] for r in rows[:3]])

    def bolt_forces(self):
        """sum of the contact normal forces on every lock bolt capsule (N): what the jaws push on the bolts"""
        m, d = self.m, self.d
        if not hasattr(self, "_bolt_geoms"):
            self._bolt_geoms = {g: mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) for g in range(m.ngeom) if "boltg_" in (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "")}
        out = {n: 0.0 for n in self._bolt_geoms.values()}; f6 = np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            for gg in (c.geom1, c.geom2):
                if gg in self._bolt_geoms:
                    mujoco.mj_contactForce(m, d, i, f6); out[self._bolt_geoms[gg]] += abs(f6[0])
        return out

    def limit_forces(self):
        """constraint force of every joint limit (N m or N), by joint name"""
        d = self.d; out = {}
        for i in range(d.nefc):
            if d.efc_type[i] == mujoco.mjtConstraint.mjCNSTR_LIMIT_JOINT:
                n = mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_JOINT, int(d.efc_id[i])); out[n] = out.get(n, 0.0) + float(d.efc_force[i])
        return out

    def coupler_force(self, k):
        """constraint force (N) in the crank-rocker coupler pin of arm k (equality connect)"""
        d = self.d; ie = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_EQUALITY, f"a{k}_coupler_pin")
        if ie < 0: return 0.0
        rows = [i for i in range(d.nefc) if d.efc_type[i] == mujoco.mjtConstraint.mjCNSTR_EQUALITY and d.efc_id[i] == ie]
        return float(np.linalg.norm([d.efc_force[r] for r in rows])) if rows else 0.0

    def cord_tension(self, k):
        m = self.m; t = self.arms[k]["cord"]
        return float(m.tendon_stiffness[t]) * max(0.0, float(self.d.ten_length[t]) - float(m.tendon_lengthspring[t, 1]))

    def _set_friction(self):
        m = self.m
        if self.floor_geom >= 0: m.geom_friction[self.floor_geom, 0] = self.mu
        if getattr(self, 'pad_geom', -1) >= 0: m.geom_friction[self.pad_geom, 0] = self.mu
        for g in list(self.foot_geoms) + list(self.ball_geoms): m.geom_friction[g, 0] = self.mu       # MuJoCo takes the larger of the two friction values of a pair: all three are set to mu

    def _friction_init(self):
        """Bush friction on every pin and gear-train friction of the unpowered servos, [assumed] values, see cephalo0-physics.md section 2."""
        m = self.m
        self.bush_dofs = []
        for k, arm in self.arms.items():
            for j, jid in arm["joints"].items():
                self.bush_dofs.append((m.jnt_dofadr[jid], k, j))
            m.dof_frictionloss[self.d_adr(f"a{k}_coupler")] = 1.2e-3              # mu 0.15 x 1.5 mm x 5 N
            m.dof_frictionloss[self.d_adr(f"a{k}_crank")] = 0.10                   # N m at the output: geartrain breakaway of an unpowered 1:345 train [assumed]
            m.dof_frictionloss[self.d_adr(f"a{k}_winch")] = 4.0                    # N at the cord (0.04 N m at the spool) [assumed]
        for s in ("hingeCX", "hingeCY"): m.dof_frictionloss[self.d_adr(s)] = 0.12  # STS3215 breakaway at the output [assumed], see body2 T2
        for k, arm in self.arms.items():
            for b, bd in arm["bolts"].items():
                m.actuator_forcerange[bd["act"]] = [-CAM_FORCE_N, CAM_FORCE_N]

    def _sync_servo_goals(self, k):
        for key in ("winch", "crank"):
            s = self.servos[f"a{k}.{key}"]; ang = self._servo_angle(k, key)
            s.goal = s.cmd = ang; s.meas = ang
        self.servos[f"a{k}.sel"].goal = 0.0; self.servos[f"a{k}.sel"].cmd = 0.0
        for st, nm in (("x", "steer.x"), ("y", "steer.y")):
            s = self.servos[nm]; ang = math.degrees(self.d.qpos[self.q_adr(self.steer[st]["joint"])]); s.goal = s.cmd = ang

    def _servo_angle(self, k, key):
        d = self.d
        if key == "winch": return -d.qpos[self.q_adr(f"a{k}_winch")] / SPOOL_R * 180.0 / math.pi
        if key == "crank": return math.degrees(d.qpos[self.q_adr(f"a{k}_crank")] - self.q0_crank[k])
        raise KeyError(key)

    # ------------------------------------------------------------------ commands
    def _apply_commands(self, c):
        if not c: return
        if "supply" in c: self.supply.update(c["supply"])
        if "wind" in c: self.wind = np.asarray(c["wind"], float)
        for nm, v in c.get("servo", {}).items():
            s = self.servos[nm]
            for key, attr in (("goal_deg", "goal"), ("speed_dps", "speed"), ("acc_dps2", "acc"), ("torque_frac", "torque_frac"), ("enable", "enable")):
                if key in v: setattr(s, attr, v[key])
        for nm, v in c.get("selector", {}).items():          # nm "a0": goal angle of the cam selector (deg)
            self.servos[f"{nm}.sel"].goal = float(v)
        if "ext" in c:                                       # test disturbance on the fixed body (not a robot command): force (N, world) and torque (N m, world)
            e = c["ext"]; self.ext_force = np.asarray(e.get("force", (0, 0, 0)), float); self.ext_torque = np.asarray(e.get("torque", (0, 0, 0)), float)
        for g, v in c.get("esc", {}).items(): self.esc[g].command(self.t, **v)
        for g, v in c.get("esc_torque", {}).items(): self.esc_torque_override[g] = v
        for g, v in c.get("pin", {}).items(): self.pin_cmd[g] = float(v)
        f = c.get("faults")
        if f:
            for nm in f.get("servo_dead", []): self.servos[nm].dead = True
            for nm in f.get("servo_alive", []): self.servos[nm].dead = False
            for nm in f.get("bolt_stuck", []): self.faults["bolt_stuck"].add(nm)
            if "esc_gain" in f: self.faults["esc_gain"].update(f["esc_gain"])
            if "esc_reset" in f: self.esc[f["esc_reset"]].fault = 0

    # ------------------------------------------------------------------ one control tick (1 kHz): servos, ESC speed telemetry
    def _servo_tick(self, h):
        m, d = self.m, self.d
        for k, arm in self.arms.items():
            for key, adr_key in (("winch", "winch"), ("crank", "crank")):
                s = self.servos[f"a{k}.{key}"]; ch = arm[adr_key]
                sp = s.sp; act = ch["act"]
                supply = self.supply["v12"]
                tau = d.actuator_force[act] * (-SPOOL_R if key == "winch" else 1.0)       # servo-angle sign: payout (x < 0) is positive
                v = s.update(h, self._servo_angle(k, key), supply, tau)
                d.ctrl[act] = -v if key == "winch" else v
                lim = s.torque_frac * sp["stall"] * (supply / sp["V"]) / (SPOOL_R if key == "winch" else 1.0)
                m.actuator_forcerange[act] = [-lim, lim]
            s = self.servos[f"a{k}.sel"]
            sel = self.sel_pos[k]
            s.update(h, sel, self.supply["v6"], 0.0)
            # selector angle follows the goal at its speed (the cam drive is ideal; its force is capped at the bolt)
            sel += max(-s.sp["dps"] * h, min(s.sp["dps"] * h, s.goal - sel)) if s.enable and not s.dead else 0.0
            self.sel_pos[k] = sel
            for b, bd in arm["bolts"].items():
                frac = cam_fraction(arm["group"], b, sel)
                stuck = f"a{k}.{b}" in self.faults["bolt_stuck"]
                if not stuck: d.ctrl[bd["act"]] = frac * bd["stroke"]
        for st, nm in (("x", "steer.x"), ("y", "steer.y")):
            s = self.servos[nm]; ch = self.steer[st]
            tau = d.actuator_force[ch["act"]]
            ang = math.degrees(d.qpos[self.q_adr(ch["joint"])])
            s.update(h, ang, self.supply["v12"], tau)
            lim = math.radians(49.6)
            d.ctrl[ch["act"]] = max(-lim, min(lim, math.radians(s.cmd))) if s.enable else d.qpos[self.q_adr(ch["joint"])]
            m.actuator_forcerange[ch["act"]] = [-s.torque_frac * 2.94, s.torque_frac * 2.94]
        for g in "AB":
            d.ctrl[self.rotor[g]["pull"]] = self.pin_cmd[g]
        # bush friction proportional to the pin reaction (mu 0.15, pin radius 1.5 mm), as rev5 arms_sim.py
        for dof, k, j in self.bush_dofs:
            adr = self.arms[k]["F"].get(j)
            if adr is None: continue
            Fn = float(np.linalg.norm(d.sensordata[adr:adr + 3]))
            m.dof_frictionloss[dof] = 0.15 * 1.5e-3 * Fn + 2e-4

    # ------------------------------------------------------------------ step
    def step(self, dt, commands=None):
        self._apply_commands(commands)
        n = max(1, int(round(dt / self.dt)))
        m, d = self.m, self.d
        for i in range(n):
            if self.nstep % 5 == 0: self._servo_tick(5 * self.dt)
            # ESCs every physics step
            for g in "AB":
                r = self.rotor[g]; jq = self.d_adr(r["joint"])
                w = float(d.qvel[jq]); self.omega_f[g] += (w - self.omega_f[g]) * (1 - math.exp(-self.dt / 1e-3))
                if self.esc_torque_override[g] is not None: tau = float(self.esc_torque_override[g])
                else: tau = self.esc[g].step(self.t, self.dt, self.omega_f[g], self.supply["vbus"]) * self.faults["esc_gain"][g]
                d.ctrl[r["act"]] = tau; self.last_tau[g] = tau
            d.xfrc_applied[self.bF, :3] = self.ext_force; d.xfrc_applied[self.bF, 3:] = self.ext_torque
            for (da_, qa_, Th_, qs_, qe_, k_, j_) in self.detent_dofs:
                q_ = float(d.qpos[qa_]); aq = abs(q_)
                d.qfrc_applied[da_] = -Th_ * q_ / qs_ if aq <= qs_ else (-Th_ * math.copysign(1.0, q_) * (qe_ - aq) / (qe_ - qs_) if aq < qe_ else 0.0)
            if self.aero is not None:
                if self.nstep % self.aero_every == 0:
                    self.aero_out = self.aero.apply(d, d.qvel[self.d_adr("hingeA")], d.qvel[self.d_adr("hingeB")], self.wind, dt=self.aero_every * self.dt, z_floor=0.0)
            mujoco.mj_step(m, d)
            self.t += self.dt; self.nstep += 1
        return self.sensors()

    # ------------------------------------------------------------------ sensors
    def truth(self):
        d = self.d; qa = self.q_adr("Ffree")
        pos = d.qpos[qa:qa + 3].copy(); quat = d.qpos[qa + 3:qa + 7].copy()
        R = np.zeros(9); mujoco.mju_quat2Mat(R, quat); R = R.reshape(3, 3)
        da = self.d_adr("Ffree")
        vlin = d.qvel[da:da + 3].copy(); w_b = d.qvel[da + 3:da + 6].copy()           # MuJoCo free joint: linear in world, angular in body
        return dict(pos=pos, quat=quat, R=R, v_world=vlin, w_body=w_b, thA=float(d.qpos[self.q_adr("hingeA")]), thB=float(d.qpos[self.q_adr("hingeB")]),
                    wA=float(d.qvel[self.d_adr("hingeA")]), wB=float(d.qvel[self.d_adr("hingeB")]))

    def sensors(self):
        d = self.d; tr = self.truth(); R = tr["R"]; t = self.t
        out = dict(t=t, truth=tr)
        # ---- IMU (2 kHz data-ready, noise [assumed ICM-42688 class values from flight/sim.py: gyro 0.004 rad/s, accel 0.15 m/s2], bias, vibration at the rotor speeds)
        if t - self.imu_t >= 0.5e-3 - 1e-12:
            self.imu_t = t
            vib = 0.0
            wA, wB = tr["wA"], tr["wB"]
            self.vib_phase += 0.5e-3
            vA = 0.25 * np.array([math.cos(wA * t), math.sin(wA * t), 0.3 * math.cos(2 * wA * t)]) if abs(wA) > 5 else np.zeros(3)     # rotor imbalance, 0.25 m/s2 [assumed]
            vB = 0.25 * np.array([math.cos(wB * t + 1.0), math.sin(wB * t + 1.0), 0.3 * math.cos(2 * wB * t)]) if abs(wB) > 5 else np.zeros(3)
            gyro = d.sensordata[self.s_gyro:self.s_gyro + 3] + self.gbias + self.rng.normal(0, 0.004 * self.sopt["gyro_noise"], 3) + 0.002 * (vA + vB)
            acc = d.sensordata[self.s_acc:self.s_acc + 3] + self.abias + self.rng.normal(0, 0.15 * self.sopt["accel_noise"], 3) + vA + vB
            self.imu = dict(gyro=gyro.copy(), acc=acc.copy())
            self.gbias += self.rng.normal(0, 2e-6, 3)                                   # random walk 2e-6 rad/s per sample [assumed]
        out["imu"] = dict(gyro=self.imu["gyro"].copy(), accel=self.imu["acc"].copy(), rate_Hz=2000)
        # ---- belly range, optical flow, baro
        zc = tr["pos"][2]; tilt = max(R[2, 2], 0.5)
        belly = (zc - R_BALL) / tilt
        if not hasattr(self, "_t_flow") or t - self._t_flow >= 0.020 - 1e-12:
            self._t_flow = t
            psi = math.atan2(R[1, 0], R[0, 0]); vw = tr["v_world"]
            vyaw = np.array([math.cos(psi) * vw[0] + math.sin(psi) * vw[1], -math.sin(psi) * vw[0] + math.cos(psi) * vw[1]])
            self.flow_buf.append(tuple(self.sopt["flow_scale"] * vyaw + self.rng.normal(0, 0.03 * self.sopt["flow_noise"], 2)))      # scale 1.03, 0.03 m/s [repo flight/sim.py], delay 40 ms = 2 samples
            nb = int(self.sopt["flow_delay_n"]) + 1
            while len(self.flow_buf) > nb: self.flow_buf.pop(0)
            while len(self.flow_buf) < nb: self.flow_buf.insert(0, self.flow_buf[0])
            self.flow_hold = self.flow_buf[0]
        if not hasattr(self, "_t_rng") or t - self._t_rng >= 1 / 30.0 - 1e-12:
            self._t_rng = t
            self.rng_buf.append(belly + self.rng.normal(0, 0.004)); self.rng_buf.pop(0)                         # 4 mm, delay 30 ms about 1 sample
            self.range_hold = max(self.rng_buf[0], 0.0)
            drop = self.rng.random() < self.sopt["range_drop"] if self.sopt["range_drop"] > 0 else False
            rb = self.sopt["range_burst"]
            if rb is not None and (t % rb[0]) < rb[1]: drop = True
            self.range_ok = not drop
        if not hasattr(self, "_t_baro") or t - self._t_baro >= 0.02 - 1e-12:
            self._t_baro = t
            self.baro_hold = 101325.0 * (1 - 2.2557e-5 * zc) ** 5.2559 + self.rng.normal(0, 1.0)             # 1 Pa [assumed BMP388 class, recall]
        out["flow"] = dict(v_body=self.flow_hold, valid=bool(self.sopt["flow_min_m"] < belly < 4.0), rate_Hz=50, delay_s=0.04)
        out["range"] = dict(m=self.range_hold, valid=getattr(self, "range_ok", True), rate_Hz=30, delay_s=0.03)
        out["baro"] = dict(Pa=self.baro_hold, rate_Hz=50)
        # ---- rotor encoders (14 bit, index at hinge angle 0 = park notch), ESC telemetry
        out["rotor"] = {}
        for g in "AB":
            r = self.rotor[g]; th = float(d.qpos[self.q_adr(r["joint"])]); wv = float(d.qvel[self.d_adr(r["joint"])])
            raw = int(round((th % (2 * math.pi)) / ESCM.ENC_LSB)) & 0x3FFF
            tel = self.esc[g].telem(th); tel["omega"] = wv * r["sign"]; tel["pin_pos_mm"] = float(d.qpos[self.q_adr(r["pin"])]) * 1e3
            tel["pin_in"] = bool(d.qpos[self.q_adr(r["pin"])] * (1.0 if g == "A" else -1.0) > 0.0002); tel["angle_raw"] = raw      # pin engaged: A toward +y (slideLA near +0.5 mm), B toward -y (slideLB near -0.5 mm)
            tel["index"] = bool(abs((th + math.pi) % (2 * math.pi) - math.pi) < 0.5 * ESCM.ENC_LSB * 4)
            tel["angle_rad"] = raw * ESCM.ENC_LSB
            out["rotor"][g] = tel
        # ---- servos
        out["servo"] = {}
        for nm, s in self.servos.items():
            if nm.endswith(".sel"):
                k = int(nm[1]); out["servo"][nm] = dict(pos_deg=self.sel_pos[k], load_permille=0.0, temp_C=s.temp, current_A=s.I, moving=s.moving)
                continue
            if nm.startswith("a"):
                k = int(nm[1]); key = nm.split(".")[1]; pos = self._servo_angle(k, key)
                act = self.arms[k][key]["act"]; tau = d.actuator_force[act] * (-SPOOL_R if key == "winch" else 1.0)
            else:
                st = nm.split(".")[1]; pos = math.degrees(d.qpos[self.q_adr(self.steer[st]["joint"])]); tau = d.actuator_force[self.steer[st]["act"]]
            out["servo"][nm] = dict(pos_deg=round(pos / COUNT_DEG) * COUNT_DEG, load_permille=1000.0 * tau / s.sp["stall"], temp_C=s.temp, current_A=s.I, moving=s.moving,
                                    goal_deg=s.goal, enable=s.enable)
        # ---- lock sense (a reed or tact switch per bolt, proposed in rev 5 E5) and pins
        out["lock"] = {}
        for k, arm in self.arms.items():
            for b, bd in arm["bolts"].items():
                x = float(d.qpos[self.q_adr(bd["joint"])])
                out["lock"][f"a{k}.{b}"] = dict(x_mm=x * 1e3, in_jaw=bool(x < 0.4e-3), retracted=bool(x > bd["stroke"] - 0.4e-3))
        # ---- power
        iesc = {g: self.esc[g].i_bus for g in "AB"}
        iserv = sum(s.I for nm, s in self.servos.items() if not nm.endswith(".sel") and s.enable) if False else sum(s.I * (1.0 if s.sp["V"] == 12.0 else 0.5) for s in self.servos.values() if s.enable)
        out["power"] = dict(ibus_esc_A=iesc["A"], ibus_esc_B=iesc["B"], iservo_12V=sum(s.I for nm, s in self.servos.items() if s.sp["V"] == 12.0), iservo_6V=sum(s.I for s in self.servos.values() if s.sp["V"] == 6.0),
                            vbus=self.supply["vbus"], pack_I=iesc["A"] + iesc["B"])
        out["aero"] = self.aero_out
        return out

    # ------------------------------------------------------------------ snapshots (a state that came out of the simulation, to restart scenarios without re-deploying)
    def snapshot(self):
        return dict(qpos=self.d.qpos.copy(), qvel=self.d.qvel.copy(), act=self.d.act.copy(), ctrl=self.d.ctrl.copy(), qacc_warmstart=self.d.qacc_warmstart.copy(), time=self.d.time, t=self.t, nstep=self.nstep,
                    py=copy.deepcopy(dict(servos=self.servos, sel_pos=self.sel_pos, esc=self.esc, faults=self.faults, pin_cmd=self.pin_cmd, supply=self.supply, omega_f=self.omega_f,
                                          v_state=(self.aero.v_state if self.aero else None))), fr=self.m.dof_frictionloss.copy(), frange=self.m.actuator_forcerange.copy())

    def restore(self, snap, seed=0):
        d = self.d
        d.qpos[:] = snap["qpos"]; d.qvel[:] = snap["qvel"]; d.act[:] = snap["act"]; d.ctrl[:] = snap["ctrl"]; d.qacc_warmstart[:] = snap["qacc_warmstart"]; d.time = snap["time"]
        self.t = snap["t"]; self.nstep = snap["nstep"]
        py = copy.deepcopy(snap["py"])
        for k in ("servos", "sel_pos", "esc", "faults", "pin_cmd", "supply", "omega_f"): setattr(self, k, py[k])
        if self.aero is not None: self.aero.v_state = py["v_state"]
        self.m.dof_frictionloss[:] = snap["fr"]; self.m.actuator_forcerange[:] = snap["frange"]
        self.rng = np.random.default_rng(seed); self.esc_torque_override = {"A": None, "B": None}
        self.flow_buf = [(0.0, 0.0)] * (int(self.sopt["flow_delay_n"]) + 1); self.rng_buf = [0.0] * 2
        mujoco.mj_forward(self.m, self.d)
        for key in ("_t_flow", "_t_rng", "_t_baro"):
            if hasattr(self, key): delattr(self, key)
        return self.sensors()
