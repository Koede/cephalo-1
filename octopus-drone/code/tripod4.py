"""Tripod take-off: Cephalo-1 stands on its folded Trivet rotor, lifts off on the 8 claw-props alone, unfolds the belly
rotor in the air and spins it up to share the hover.  Full-robot MuJoCo bench.

python3 tripod4.py [base|pess|soc60|std]   -> tripod4_<case>.npz / .json and a phase summary
  base  : XL claw-props (7.5 in Snap-Digit, 26.5 N at 21.3 V, est.), Trivet rotor as designed, 1 fresh 6S pack
  pess  : claw-prop ceilings and rotor thrust both at 80 % of base
  soc60 : base hardware, pack at 60 % charge
  std   : 6 in claw-props: the pre-flight thrust check refuses (printed, no sim)

Model (estimates unless noted):
  * arms, servos, clutches, winch: the sim4 rev 4 arm model (arm_xml copied from sim4.py), pods 190 g (XL).
  * torso: rev 4 body without the EDF, plus the Trivet stationary parts (mast, cage, motor stator ~60 %, hardware).
  * rotor: a body on a free spin joint 142 mm below the plate (hub, runner, links, shaft, motor bell 308 g) and three
    blades on flap hinges at r 34 mm (two capsules each, 66 g, CoM 82 mm from the hinge as in the CAD), TPU toe spheres
    that touch the floor.  The screw/toggle linkage is a stiff position servo on each flap joint whose target is set
    by the rotor's turns on the mast thread (trivet.beta_of_drop): the linkage is treated as rigid and the tiny screw
    torque is not fed back into the spin joint.  Off the thread the blades hang at the thread-start droop until
    centrifugal force seats them (120-320 rpm ramp).
  * rotor aero: thrust k w^2 along the spin axis (trivet.thrust_at), drag torque P_mech / w (trivet.power).  The motor
    (T-Motor MN605-S KV320, Kt 0.0298 N m/A, 55 A, est.) is a torque source on the spin joint driven by an encoder
    speed/position loop; its reaction acts on the torso, so yaw disturbance and gyroscopic moments are physical.
  * claw-props: force along each pod axis with a 60 ms lag (XL, est.), ceilings from power4.claw_max at the sagged
    pack voltage, reaction torque 0.0173 m x T with spin pattern [+,-,-,+,+,-,-,+].
  * control: attitude PD + integral, altitude PD with feed-forward, xy hold by body tilt (sim4 style), attitude-first
    mixing (sim4 allocate).  Yaw: every claw axis leans tangentially through j7 (1:1, measured by FK) by the angle that
    makes the yaw moment = motor torque (feed-forward) + heading PD.
  * lift-off is sensed here from the toe contact force; the real robot would see it in the body IMU's vertical speed
    and the downward ToF.
"""
import os, sys, json, time, numpy as np, mujoco
import cephalo4 as C
import power4 as PW

CASE = sys.argv[1] if len(sys.argv) > 1 else "base"
PROP = "std" if CASE == "std" else "xl"
C.M_POD = 0.115 + PW.PROPS[PROP]["dM_pod"]
C.CLAW_R = PW.PROPS[PROP]["R"]
import trivet as T

D = C.DEG
DT = 0.0004
Q_FLY = np.radians([-6.9, 0, -25.8, 0, -57.0, 0, -0.3, 0])
SOC0 = 0.6 if CASE == "soc60" else 1.0
K_CLAW = 0.8 if CASE == "pess" else 1.0
K_ROTOR = 0.8 if CASE == "pess" else 1.0
DIRS = np.array([1, -1, -1, 1, 1, -1, -1, 1])
TAU_CLAW = 0.060
KT, I_PH, I_BAT, R_MOT = 60 / (2 * np.pi * T.KV), 80.0, 55.0, 0.021     # VESC-class phase limit (est.); MN605-S 55 A 180 s (battery side)

# ------------------------------------------------------------------ masses
_rows, _mp = T.masses()
_rm = dict(_rows)
M_BLADE = _mp["blade"]; X_CG = _mp["x_cg"] * 1e-3
M_ROT = (_rm["runner (PETG)"] + _rm["hub core + boss (PA-CF)"] + _rm["hub spider plate 2.5 mm + clevises (aluminium)"]
         + _rm["links (aluminium plates) x3"] + _rm["shaft 8 mm steel"] + 0.4 * T.MOTOR[T.MOTOR_SEL]["m"])
M_TRI = sum(_rm.values())
M_STATIC = M_TRI - 3 * M_BLADE - M_ROT
M_TORSO = C.M_BODY + 8 * C.M_WINCH - T.EDF_MASS + M_STATIC
M_ARM = sum(v for _, v in C.arm_mass_table())
M_TOT = M_TORSO + M_ROT + 3 * M_BLADE + 8 * M_ARM
W = M_TOT * C.G
# blade as two capsules: shank 0-95 mm and airfoil 95-243 mm, split so the CoM sits at X_CG
L_FOOT = (T.L_BLADE + T.TOE - 6.0) * 1e-3
_c1, _c2 = 0.0475, (0.095 + L_FOOT) / 2
M_B2 = M_BLADE * (X_CG - _c1) / (_c2 - _c1); M_B1 = M_BLADE - M_B2
K_THR = K_ROTOR * T.K_SOLIDITY * T.T_REF / (T.RPM_REF * 2 * np.pi / 60) ** 2      # rotor thrust per (rad/s)^2
W_HOVER = np.sqrt(46.0 / (K_THR / K_ROTOR))                                          # rad/s for 46 N at base k

# ------------------------------------------------------------------ timeline (s; lift-off and the end of the thread are sensed)
T_IDLE, T_UNLOAD = 0.8, 2.2          # rest, then (after the arm unfurl) the claw collective ramps to 1.04 W over T_UNLOAD
T_SW, STAG = 2.0, 0.30               # arm unfurl swing and the delay between pairs 1+5 -> 2+6 -> 3+7 -> 0+4
WAVE = {1: 0, 5: 0, 2: 1, 6: 1, 3: 2, 7: 2, 0: 3, 4: 3}
CURL = np.radians([0, 0, 0, 9, 0, 6, 0, 0])
CLIMB1, T_CLIMB1 = 0.40, 2.2         # first climb (m, s) after lift-off: toes 40 cm clear before anything moves
T_UNFOLD = 2.6                       # 5.6 forward turns
T_SPIN = 2.6                         # spin-up to the hover share
T_HOVER = 2.0
CLIMB2, T_CLIMB2 = 0.50, 2.6
T_TAIL = 1.6

CAPSULE_R = lambda s: float(np.interp(s, [0, 0.2, C.SPIGOT], [0.024, 0.022, 0.017]))


def v2s(v):
    return " ".join(f"{x:.6f}" for x in v)


def q2s(R):
    q = np.zeros(4); mujoco.mju_mat2Quat(q, np.asarray(R, float).ravel()); return v2s(q)


def arm_xml(i):
    """sim4.arm_xml (rev 4 arm: servo half-joints A/B, clutch dofs, link capsules, pod, fingertips)."""
    R0, p0 = C.arm_base(i)
    ax = lambda k: "0 1 0" if C.TYP[k] == "p" else "0 0 1"
    x = [f'<body name="arm{i}" pos="{v2s(p0)}" quat="{q2s(R0)}">']
    sa0 = C.S_J[0] - C.RG
    x.append(f'<geom type="capsule" fromto="0 0 0 {sa0:.4f} 0 0" size="0.022" mass="{C.SV[C.SERVO[0]][2] + C.M_CLUTCH[C.SERVO[0]]:.4f}" '
             f'contype="0" conaffinity="0"/>')
    depth = 1; s_prev = 0.0
    for k in range(C.NJ):
        sa = C.S_J[k] - C.RG
        lim = np.degrees(C.LIM[k]) / 2
        x.append(f'<body name="a{i}_{k}" pos="{sa - s_prev:.5f} 0 0">'
                 f'<joint name="q{i}_{k}a" axis="{ax(k)}" range="{lim[0] - 1:.2f} {lim[1] + 1:.2f}" damping="0.03" armature="{4 * C.ARMATURE[k]:.4f}"/>'
                 f'<geom type="sphere" size="0.006" mass="0.002" contype="0" conaffinity="0"/>')
        depth += 1
        if C.CLUTCH_FRAC[k] > 0:
            tr = np.degrees(C.CLUTCH_TRAVEL[k])
            x.append(f'<body name="c{i}_{k}"><joint name="c{i}_{k}" axis="{ax(k)}" range="{-tr:.1f} {tr:.1f}" damping="0.02" '
                     f'armature="0.0005" stiffness="0"/>')
            depth += 1
        x.append(f'<geom type="sphere" size="0.012" mass="{C.M_HINGE_J[k] / 2:.4f}" contype="0" conaffinity="0"/>')
        x.append(f'<body name="b{i}_{k}" pos="{2 * C.RG:.5f} 0 0"><joint name="q{i}_{k}b" axis="{ax(k)}" range="{lim[0] - 1:.2f} {lim[1] + 1:.2f}" damping="0.01"/>')
        depth += 1
        s0 = C.S_J[k] + C.RG
        s1 = C.S_J[k + 1] - C.RG if k + 1 < C.NJ else C.SPIGOT
        L = s1 - s0
        m_link = C.M_HINGE_J[k] / 2 + (C.LAM * C.SPIGOT + C.M_LINE) * L / C.SPIGOT
        if k + 1 < C.NJ:
            n = C.SERVO[k + 1]
            m_link += C.SV[n][2] + (C.M_CLUTCH[n] if C.CLUTCH_FRAC[k + 1] > 0 else 0)
        x.append(f'<geom type="capsule" fromto="0 0 0 {L:.4f} 0 0" size="{CAPSULE_R(s0):.4f}" mass="{m_link:.4f}" contype="0" conaffinity="0"/>')
        s_prev = s0
    x.append(f'<body name="pod{i}" pos="{C.SPIGOT - s_prev:.5f} 0 0">'
             f'<geom type="box" pos="-0.012 0 0" size="0.012 0.012 0.008" mass="{C.M_TIPBAY:.4f}" contype="0" conaffinity="0"/>'
             f'<geom type="cylinder" fromto="0 0 0 0.030 0 0" size="0.0145" mass="{C.M_POD * 0.8:.4f}" contype="0" conaffinity="0"/>'
             f'<geom name="prop{i}" type="cylinder" fromto="{C.BLADE_OFF - 0.002:.4f} 0 0 {C.BLADE_OFF + 0.002:.4f} 0 0" size="{C.CLAW_R:.4f}" '
             f'mass="{C.M_POD * 0.2:.4f}" contype="0" conaffinity="0"/>')
    for f in range(3):
        a = f * 2 * np.pi / 3
        rr = C.CLAW_R * np.cos(C.FOLD_STAND); xx = C.BLADE_OFF + C.CLAW_R * np.sin(C.FOLD_STAND)
        x.append(f'<geom name="toe{i}_{f}" type="sphere" pos="{xx:.4f} {rr * np.cos(a):.4f} {rr * np.sin(a):.4f}" size="0.004" '
                 f'mass="0.0001" contype="1" conaffinity="1" friction="1.0 0.01 0.001"/>')
    x.append('<site name="tip%d" pos="0 0 0"/></body>' % i)
    x += ["</body>"] * depth
    return "\n".join(x)


def rotor_xml():
    zh = T.Z_HINGE * 1e-3; rh = T.R_H * 1e-3
    x = [f'<body name="rotor" pos="0 0 {zh:.4f}"><joint name="spin" type="hinge" axis="0 0 1" limited="false" damping="0.0002"/>'
         f'<geom type="cylinder" fromto="0 0 -0.012 0 0 0.060" size="0.022" mass="{M_ROT:.4f}" contype="0" conaffinity="0"/>']
    for k in range(3):
        a = 2 * np.pi * k / 3
        x.append(f'<body name="bl{k}" pos="{rh * np.cos(a):.5f} {rh * np.sin(a):.5f} 0" axisangle="0 0 1 {120 * k}">'
                 f'<joint name="flap{k}" axis="0 1 0" range="-3 45" armature="0.001" damping="0.002"/>'
                 f'<geom type="capsule" fromto="0 0 0 0.095 0 0" size="0.009" mass="{M_B1:.5f}" contype="0" conaffinity="0"/>'
                 f'<geom type="capsule" fromto="0.095 0 0 {L_FOOT:.4f} 0 0" size="0.005" mass="{M_B2:.5f}" contype="0" conaffinity="0"/>'
                 f'<geom name="foot{k}" type="sphere" pos="{L_FOOT:.4f} 0 0" size="0.006" mass="0.0003" contype="1" conaffinity="1" '
                 f'friction="1.0 0.01 0.001" solref="0.006 1"/></body>')
    x.append("</body>")
    return "\n".join(x)


def build():
    arms = "\n".join(arm_xml(i) for i in range(8))
    eq = "".join(f'<joint joint1="q{i}_{k}b" joint2="q{i}_{k}a" polycoef="0 1 0 0 0" solref="0.002 1"/>' for i in range(8) for k in range(C.NJ))
    act = "".join(f'<position name="s{i}_{k}" joint="q{i}_{k}a" gear="2" kp="{C.STALL[k] / (2 * D):.2f}" kv="{C.STALL[k] / (2 * D) * 0.02:.3f}" '
                  f'forcerange="{-C.STALL[k]} {C.STALL[k]}" forcelimited="true" ctrlrange="-3.2 3.2"/>' for i in range(8) for k in range(C.NJ))
    act += "".join(f'<position name="flap{k}" joint="flap{k}" kp="1000" kv="10" forcerange="-200 200" forcelimited="true" ctrlrange="-0.1 0.8"/>'
                   for k in range(3))
    act += '<motor name="spin" joint="spin" gear="1" ctrlrange="-2 2" ctrllimited="true"/>'
    xml = f"""<mujoco model="cephalo1_tripod">
<option timestep="{DT}" gravity="0 0 -9.81" integrator="implicitfast"/>
<default><geom solref="0.004 1" solimp="0.9 0.95 0.001" friction="0.8 0.01 0.001"/><joint limited="true"/></default>
<worldbody>
<geom name="floor" type="plane" size="20 20 0.1" contype="1" conaffinity="1" friction="1.0 0.01 0.001"/>
<body name="torso" pos="0 0 0.3"><freejoint name="root"/>
<inertial pos="0 0 0.03" mass="{M_TORSO:.4f}" diaginertia="0.020 0.020 0.022"/>
<geom name="plate" type="cylinder" fromto="0 0 0 0 0 0.006" size="0.125" mass="0" contype="1" conaffinity="1"/>
{rotor_xml()}
{arms}
</body>
</worldbody>
<equality>{eq}</equality>
<actuator>{act}</actuator>
</mujoco>"""
    return mujoco.MjModel.from_xml_string(xml)


def mj(u):
    u = np.clip(u, 0, 1); return u ** 3 * (10 - 15 * u + 6 * u * u)


def rest_pose(h):
    """Arms resting: toes on the floor where the stand puts them (the floor carries the arms), body on the tripod."""
    Q_ST = np.radians([-11.7, 0, 39.2, 0, 64.0, 0, -1.5, 0])
    f, _ = C.tip_point(0, Q_ST, np.array([0, 0, 0.300]))
    tgt = np.array([f[0], f[1], 0.004 - 0.001])          # toes resting on the floor (1 mm pre-press), arms unloaded
    return C.ik(0, tgt, np.array([0, 0, -1.0]), Q_ST, Q_ST, np.array([0, 0, h]))


def lift_pose(q_rest, h):
    f, _ = C.tip_point(0, q_rest, np.array([0, 0, h]))
    return C.ik(0, f + [0, 0, 0.07], np.array([0, 0, -1.0]), q_rest, q_rest, np.array([0, 0, h]))


def unfurl(q0, q_lift, q1, u):
    """Take-off v7 leg path without the sideways curl (on the tripod its yaw reaction has only 3 toes to push on):
    the 70 mm foot lift (first 30 %) overlaps the root-to-tip unfold (each pitch joint 6 % later), no pauses."""
    span = 1 - 0.08 - 3 * 0.06
    unf = np.array([mj((u - 0.08 - 0.06 * (k // 2)) / span) for k in range(8)])
    return q0 + (q_lift - q0) * mj(u / 0.30) + (q1 - q_lift) * unf


def mj_d(u):
    u = np.clip(u, 0, 1); return 30 * u * u * (1 - u) ** 2


def mj_dd(u):
    u = np.clip(u, 0, 1); return 60 * u * (1 - u) * (1 - 2 * u)


def allocate(A, b, w, fmax):
    """sim4.Sim.allocate: attitude-first mixing (collective gives way before the roll/pitch moments)."""
    Wd = np.diag(np.maximum(w, 1e-3))
    P = Wd @ np.linalg.pinv(A @ Wd)
    u = P @ np.array([1.0, 0, 0]); Fm = P @ np.array([0.0, b[1], b[2]])

    def c_range(al):
        lo, hi = -np.inf, np.inf
        for ui, fi, mx in zip(u, al * Fm, fmax):
            if abs(ui) < 1e-9:
                if fi < -1e-9 or fi > mx + 1e-9: return None
                continue
            a1, a2 = (0 - fi) / ui, (mx - fi) / ui
            lo, hi = max(lo, min(a1, a2)), min(hi, max(a1, a2))
        return (lo, hi) if lo <= hi else None
    al, r = 1.0, c_range(1.0)
    if r is None:
        a_lo, a_hi = 0.0, 1.0
        for _ in range(20):
            m = 0.5 * (a_lo + a_hi)
            if c_range(m) is None: a_hi = m
            else: a_lo = m
        al, r = a_lo, c_range(a_lo)
    if r is None:
        return np.clip(b[0] * u, 0, fmax)
    c = float(np.clip(b[0], r[0], r[1]))
    return np.clip(c * u + al * Fm, 0, fmax)


PHASES = ["RESTING ON THE TRIPOD", "ARMS UNFURL", "CLAW-PROPS UNLOAD THE TRIPOD", "LIFT-OFF, CLIMB 40 CM", "ROTOR UNFOLDS: 5.6 FORWARD TURNS",
          "ROTOR SPINS UP, TAKES ITS SHARE", "HOVER: ROTOR + 8 CLAW-PROPS", "CLIMB 50 CM", "HOVER"]


class Sim:
    def __init__(self):
        m = self.m = build(); d = self.d = mujoco.MjData(m)
        self.ja = np.array([[m.joint(f"q{i}_{k}a").qposadr[0] for k in range(C.NJ)] for i in range(8)])
        self.jb = np.array([[m.joint(f"q{i}_{k}b").qposadr[0] for k in range(C.NJ)] for i in range(8)])
        self.cq, self.cd, self.cid = {}, {}, {}
        for i in range(8):
            for k in range(C.NJ):
                if C.CLUTCH_FRAC[k] > 0:
                    j = m.joint(f"c{i}_{k}"); self.cq[i, k] = j.qposadr[0]; self.cd[i, k] = j.dofadr[0]; self.cid[i, k] = j.id
        self.pod = [m.body(f"pod{i}").id for i in range(8)]
        self.torso = m.body("torso").id; self.rotor = m.body("rotor").id
        self.sq = m.joint("spin").qposadr[0]; self.sd = m.joint("spin").dofadr[0]
        self.fq = [m.joint(f"flap{k}").qposadr[0] for k in range(3)]
        self.foot = [m.geom(f"foot{k}").id for k in range(3)]
        self.na = 64
        h0 = -T.Z_HINGE * 1e-3 + L_FOOT * np.sin(T.BETA_L * D) + 0.006
        self.q_rest = rest_pose(h0); self.q_lift = lift_pose(self.q_rest, h0)
        for i in range(8):
            for k in range(C.NJ):
                d.qpos[self.ja[i, k]] = self.q_rest[k] / 2; d.qpos[self.jb[i, k]] = self.q_rest[k] / 2
        for k in range(3):
            d.qpos[self.fq[k]] = T.BETA_L * D
        d.qpos[2] = h0 + 0.0005
        d.ctrl[:64] = np.tile(self.q_rest, 8); d.ctrl[64:67] = T.BETA_L * D
        mujoco.mj_forward(m, d)
        self.I_rot = float(m.body_inertia[self.rotor][2] + sum(  # spin inertia from the model (rotor + blades about the axis)
            0 for _ in range(1)))
        mujoco.mj_forward(m, d)
        self.bat = PW.Battery(packs=1, soc=SOC0)
        self.fan = np.zeros(8); self.ph = 0; self.t_ph = 0.0
        self.Fc = 0.0; self.z0 = None; self.xy_ref = None; self.psi_ref = 0.0; self.iatt = np.zeros(2)
        self.phi0 = None; self.w_ref = 0.0; self.tau = 0.0; self.Tr = 0.0; self.lean = 0.0; self.lo_cnt = 0
        self.legF = 0.0; self.zr = 0.0; self.Q_aero = 0.0; self.ipsi = 0.0

    def spin_inertia(self):
        """Rotor + blades moment of inertia about the spin axis (from the model's current configuration)."""
        m, d = self.m, self.d
        I = 0.0
        for b in [self.rotor] + [m.body(f"bl{k}").id for k in range(3)]:
            R = d.ximat[b].reshape(3, 3); Ib = R @ np.diag(m.body_inertia[b]) @ R.T
            r = d.xipos[b] - d.xpos[self.rotor]; ax = d.xmat[self.rotor].reshape(3, 3)[:, 2]
            rp = r - ax * (r @ ax)
            I += ax @ Ib @ ax + m.body_mass[b] * rp @ rp
        return I

    def clutch(self, Tl):
        m, d = self.m, self.d
        for (i, k), qa in self.cq.items():
            tb = C.CLUTCH_FRAC[k] * C.STALL[k] * Tl / C.T_FIRM
            kc = tb / (0.3 * D)
            m.jnt_stiffness[self.cid[i, k]] = kc
            phi = d.qpos[qa]
            if kc * abs(phi) > tb:
                d.qfrc_applied[self.cd[i, k]] += np.sign(phi) * (kc * abs(phi) - tb)

    def leg_force(self):
        d = self.d; f = 0.0; c6 = np.zeros(6)
        for j in range(d.ncon):
            con = d.contact[j]
            if con.geom1 in self.foot or con.geom2 in self.foot:
                mujoco.mj_contactForce(self.m, d, j, c6); f += c6[0]
        return f

    def flap_targets(self, t, w):
        """Blade droop set by the screw (rotor turns past phi0 on the thread) or, off the thread, by centrifugal seating."""
        if self.ph < 4 or self.phi0 is None:
            return T.BETA_L
        turns = (self.d.qpos[self.sq] - self.phi0) / (2 * np.pi)
        s = T.TRAVEL - turns * T.LEAD
        if s > T.THREAD_CLR:
            return T.beta_of_drop(s)[0]
        rpm = abs(w) * 60 / (2 * np.pi)
        return T.BETA_ENG + (T.BETA_F - T.BETA_ENG) * float(np.clip((rpm - 120) / 200, 0, 1))

    def step_control(self, t):
        m, d = self.m, self.d
        Rb = d.xmat[self.torso].reshape(3, 3); pb = d.xpos[self.torso].copy(); ez = Rb[:, 2]
        com = d.subtree_com[self.torso].copy()
        wW = Rb @ d.qvel[3:6]
        w = d.qvel[self.sd]
        # ---------------- phase logic (sensed transitions)
        self.legF = self.leg_force()
        if self.ph == 0 and t >= T_IDLE:
            self.ph, self.t_ph = 1, t; self.t_unf = t
        elif self.ph == 1 and t >= self.t_ph + 3 * STAG + T_SW:
            self.ph, self.t_ph = 2, t
        elif self.ph == 2:
            self.lo_cnt = self.lo_cnt + 1 if self.legF < 0.03 * W else 0
            if self.lo_cnt * DT >= 0.05:
                self.ph, self.t_ph = 3, t; self.z0 = pb[2]; self.xy_ref = com[:2].copy()
        elif self.ph == 3 and t >= self.t_ph + T_CLIMB1:
            self.ph, self.t_ph = 4, t; self.phi0 = d.qpos[self.sq]
        elif self.ph == 4 and (d.qpos[self.sq] - self.phi0) / (2 * np.pi) >= T.TURNS:
            self.ph, self.t_ph = 5, t; self.w0 = w
        elif self.ph == 5 and t >= self.t_ph + T_SPIN:
            self.ph, self.t_ph = 6, t
        elif self.ph == 6 and t >= self.t_ph + T_HOVER:
            self.ph, self.t_ph = 7, t
        elif self.ph == 7 and t >= self.t_ph + T_CLIMB2:
            self.ph, self.t_ph = 8, t
        # ---------------- rotor: motor torque from an encoder loop
        I_r = self.spin_inertia()
        Tr_raw = K_THR * w * w
        P_mech = (Tr_raw / K_ROTOR) ** 1.5 / (np.sqrt(2 * T.RHO * T.A_EFF) * T.FM)
        Q_aero = P_mech / max(abs(w), 1.0) * np.sign(w) if abs(w) > 1 else 0.0
        self.Q_aero = Q_aero
        beta_mean = np.mean([d.qpos[q] for q in self.fq])
        self.Tr = Tr_raw * np.cos(beta_mean) ** 2
        if self.ph == 4:
            u = (t - self.t_ph) / T_UNFOLD
            ang = T.TURNS * 2 * np.pi * 1.002
            phr = self.phi0 + ang * mj(u); wr = ang * mj_d(u) / T_UNFOLD; ar = ang * mj_dd(u) / T_UNFOLD ** 2
            tau = I_r * ar + I_r * 900 * (phr - d.qpos[self.sq]) + I_r * 2 * 0.9 * 30 * (wr - w)
        elif self.ph >= 5:
            u = (t - self.t_ph) / T_SPIN if self.ph == 5 else 1.0
            wr = self.w0 + (W_HOVER - self.w0) * mj(u); ar = (W_HOVER - self.w0) * mj_d(u) / T_SPIN if self.ph == 5 else 0.0
            tau = I_r * ar + Q_aero + I_r * 20 * (wr - w)
        else:
            tau = I_r * 900 * (0 - 0) - 0.02 * w
        back = abs(w) / (2 * np.pi * T.KV / 60)
        t_lim = KT * min(I_PH, max((self.bat.V - back) / R_MOT, 0.0))
        if abs(w) > 1:
            t_lim = min(t_lim, 0.92 * I_BAT * self.bat.V / abs(w))
        tau = float(np.clip(tau, -t_lim, t_lim))
        self.tau = tau
        d.ctrl[67] = tau
        d.ctrl[64:67] = self.flap_targets(t, w) * D
        # ---------------- claw-prop ceilings from the sagged pack voltage
        fmax_all = K_CLAW * PW.claw_max(PROP, self.bat.V)
        # ---------------- collective and moments
        roll_err, pitch_err = -ez[1], ez[0]
        tx = ty = 0.0
        if self.ph <= 1:
            F_need = 0.0
        elif self.ph == 2:
            F_need = 1.04 * W * mj((t - self.t_ph) / T_UNLOAD)
        else:
            if self.ph == 3:
                u = (t - self.t_ph) / T_CLIMB1
                zr = self.z0 + CLIMB1 * mj(u); vzr = CLIMB1 * mj_d(u) / T_CLIMB1; azr = CLIMB1 * mj_dd(u) / T_CLIMB1 ** 2
            elif self.ph == 7:
                u = (t - self.t_ph) / T_CLIMB2
                zr = self.z0 + CLIMB1 + CLIMB2 * mj(u); vzr = CLIMB2 * mj_d(u) / T_CLIMB2; azr = CLIMB2 * mj_dd(u) / T_CLIMB2 ** 2
            else:
                zr = self.z0 + CLIMB1 + (CLIMB2 if self.ph == 8 else 0.0); vzr = azr = 0.0
            self.zr = zr
            exy = self.xy_ref - com[:2]; vxy = d.qvel[0:2]
            tx = np.clip(0.30 * exy[0] - 0.45 * vxy[0], -0.10, 0.10); ty = np.clip(0.30 * exy[1] - 0.45 * vxy[1], -0.10, 0.10)
            F_need = M_TOT * (C.G + azr + 4.0 * (zr - pb[2]) + 3.5 * (vzr - d.qvel[2])) / max(ez[2], 0.7)
        F_claw_need = max(F_need - self.Tr, 0.0)
        airborne = self.ph >= 3
        if airborne:
            self.iatt += DT * np.array([roll_err + ty, pitch_err - tx]); self.iatt = np.clip(self.iatt, -0.05, 0.05)
        kp, kd, ki = 40.0, 7.0, (8.7 if airborne else 0.0)
        Mx = -kp * (roll_err + ty) - kd * wW[0] - ki * self.iatt[0]
        My = -kp * (pitch_err - tx) - kd * wW[1] - ki * self.iatt[1]
        # ---------------- yaw: tangential lean through j7 (feed-forward = motor torque)
        psi = np.arctan2(Rb[1, 0], Rb[0, 0])
        if airborne:
            self.ipsi = float(np.clip(self.ipsi + DT * (psi - self.psi_ref), -0.2, 0.2))
        Mz = self.tau + (-7.5 * (psi - self.psi_ref) - 4.0 * wW[2] - 2.0 * self.ipsi if airborne else 0.0)
        cmd = np.zeros(8)
        if self.ph >= 2:
            A = np.zeros((3, 8))
            for i in range(8):
                Rp = d.xmat[self.pod[i]].reshape(3, 3); ax = Rp[:, 0]
                r = d.xpos[self.pod[i]] + ax * C.BLADE_OFF - com
                mo = np.cross(r, ax); A[:, i] = [ax[2], mo[0], mo[1]]
            cmd = allocate(A, np.array([F_claw_need, Mx, My]), np.ones(8), np.full(8, fmax_all))
            rsum = sum(cmd[i] * np.hypot(*(d.xpos[self.pod[i]][:2] - com[:2])) for i in range(8))
            want = float(np.clip(Mz / max(rsum, 1.0), -0.15, 0.15)) if (rsum > 5.0 and airborne) else 0.0
            self.lean += float(np.clip(want - self.lean, -1.0 * DT, 1.0 * DT))       # <= 57 deg/s on j7
        self.fan += (cmd - self.fan) * min(1.0, DT / TAU_CLAW)
        self.sat = int(np.sum(cmd >= fmax_all - 1e-6)); self.fmax = fmax_all
        # arm targets: tulip + tangential lean on j7
        if self.ph == 0:
            q = np.tile(self.q_rest, (8, 1))
        elif self.ph == 1:
            q = np.array([unfurl(self.q_rest, self.q_lift, Q_FLY, (t - self.t_unf - STAG * WAVE[i]) / T_SW) for i in range(8)])
        else:
            q = np.tile(Q_FLY, (8, 1))
        q[:, 7] += self.lean
        d.ctrl[:64] = q.ravel()
        # ---------------- apply forces
        d.xfrc_applied[:] = 0
        q_per_T = PW.PROPS[PROP]["q_per_T"]
        for i in range(8):
            if self.fan[i] > 1e-3:
                Rp = d.xmat[self.pod[i]].reshape(3, 3); ax = Rp[:, 0]
                f = self.fan[i] * ax
                d.xfrc_applied[self.pod[i], :3] = f
                d.xfrc_applied[self.pod[i], 3:] = np.cross(ax * C.BLADE_OFF + d.xpos[self.pod[i]] - d.xipos[self.pod[i]], f) - DIRS[i] * q_per_T * self.fan[i] * ax
        ax_r = d.xmat[self.rotor].reshape(3, 3)[:, 2]
        d.xfrc_applied[self.rotor, :3] = self.Tr * ax_r
        d.xfrc_applied[self.rotor, 3:] = -self.Q_aero * ax_r          # drag on the air, not through the motor
        # ---------------- battery
        P = PW.PROPS[PROP]["K"] * np.sum(np.clip(self.fan, 0, None) ** 1.5)
        P += max(self.tau * w, 0.0) / 0.92 + (self.tau / KT) ** 2 * R_MOT
        P += 12.0 * np.sum(PW.I_SERVO_IDLE + PW.I_SERVO_STALL * np.clip(np.abs(d.actuator_force[:64]) / np.tile(C.STALL, 8), 0, 1)) / PW.BUS_EFF + PW.P_AVIONICS
        E = self.bat.ocv(); disc = E * E - 4 * P * self.bat.R
        V = (E + np.sqrt(max(disc, 0))) / 2
        self.bat.V, self.bat.P, self.bat.I = V, P, P / V
        self.bat.soc = max(self.bat.soc - self.bat.I * DT / 3600 / self.bat.cap, 0.0)

    def run(self, fps=30):
        m, d = self.m, self.d
        frames = []; nxt = 0.0
        acc = {p: dict(servo=0.0, servo_at="", rms=np.zeros((8, C.NJ)), n=0, slip=0.0, tilt=0.0, yaw=0.0, sat=0, fan=0.0,
                       flap=0.0, tau=0.0, Vmin=99.0, Imax=0.0, zerr=0.0, dur=0.0, lean=0.0, legF=0.0) for p in range(len(PHASES))}
        t0 = time.time(); t_end = None
        while True:
            t = d.time
            d.qfrc_applied[:] = 0
            self.clutch(C.T_LINE["firm"])
            self.step_control(t)
            mujoco.mj_step(m, d)
            if self.ph == 8 and t_end is None:
                t_end = t + T_TAIL
            if (t_end is not None and t >= t_end) or t > 40:
                break
            frc = np.abs(d.actuator_force[:64].reshape(8, C.NJ)); servo = frc / C.STALL
            Rb = d.xmat[self.torso].reshape(3, 3)
            tilt = np.degrees(np.arccos(np.clip(Rb[2, 2], -1, 1)))
            yaw = np.degrees(np.arctan2(Rb[1, 0], Rb[0, 0]))
            slip = max((abs(d.qpos[qa]) for qa in self.cq.values()), default=0.0)
            a = acc[self.ph]
            if servo.max() > a["servo"]:
                i, k = np.unravel_index(servo.argmax(), servo.shape); a["servo"] = float(servo.max()); a["servo_at"] = f"arm{i} j{k}"
            a["rms"] += (frc / C.RATED) ** 2; a["n"] += 1; a["dur"] += DT
            a["slip"] = max(a["slip"], np.degrees(slip)); a["tilt"] = max(a["tilt"], tilt); a["yaw"] = max(a["yaw"], abs(yaw))
            a["sat"] = max(a["sat"], self.sat); a["fan"] = max(a["fan"], float(self.fan.max() / self.fmax))
            a["flap"] = max(a["flap"], float(np.abs(d.actuator_force[64:67]).max())); a["tau"] = max(a["tau"], abs(self.tau))
            a["Vmin"] = min(a["Vmin"], self.bat.V); a["Imax"] = max(a["Imax"], self.bat.I); a["lean"] = max(a["lean"], abs(np.degrees(self.lean)))
            a["legF"] = max(a["legF"], self.legF)
            if self.ph >= 3:
                a["zerr"] = max(a["zerr"], abs(self.zr - d.xpos[self.torso][2]))
            if t >= nxt - 1e-9:
                q = np.array([[d.qpos[self.ja[i, k]] + d.qpos[self.jb[i, k]] for k in range(C.NJ)] for i in range(8)])
                c = np.zeros((8, C.NJ))
                for (i, k), qa in self.cq.items():
                    c[i, k] = d.qpos[qa]
                frames.append(dict(t=t, p=d.xpos[self.torso].copy(), R=Rb.copy(), q=q, c=c, phi=d.qpos[self.sq] - d.qpos[3] * 0,
                                   psi_rel=d.qpos[self.sq], beta=np.degrees([d.qpos[f] for f in self.fq]), fan=self.fan.copy(),
                                   Tr=self.Tr, rpm=d.qvel[self.sd] * 60 / (2 * np.pi), V=self.bat.V, I=self.bat.I, ph=self.ph,
                                   servo=float(servo.max()), tilt=tilt, yaw=yaw, lean=np.degrees(self.lean), tau=self.tau,
                                   legF=self.legF, feet_z=np.array([d.geom_xpos[g][2] for g in self.foot]), soc=self.bat.soc,
                                   fmax=self.fmax, servo_arm=servo.max(1)))
                nxt += 1 / fps
        print(f"sim {d.time:.1f} s in {time.time() - t0:.0f} s wall")
        return frames, acc


def precheck():
    """body4-style self-check: the claw-props alone must carry the robot at <= 92 % of their sagged ceiling."""
    bat = PW.Battery(packs=1, soc=SOC0)
    for _ in range(30):
        f = np.full(8, W / 8)
        bat.step(0.0, f, np.full(64, 0.3), 0.0, k_claw=PW.PROPS[PROP]["K"])
    ceil = K_CLAW * PW.claw_max(PROP, bat.V)
    return W / (8 * ceil), bat.V, ceil


if __name__ == "__main__":
    frac, Vs, ceil = precheck()
    print(f"case {CASE}: robot {M_TOT:.2f} kg (torso {M_TORSO:.2f}, rotor {M_ROT*1000:.0f} g + 3 x {M_BLADE*1000:.0f} g blades, arms 8 x {M_ARM*1000:.0f} g)"
          f" | W {W:.1f} N | claw-props only: {8*ceil:.0f} N at {Vs:.1f} V -> load {frac*100:.0f} %")
    if frac > 0.92:
        print("TAKE-OFF REFUSED: the claw-props alone cannot lift the robot off the tripod with margin (> 92 % of their sagged ceiling).")
        json.dump(dict(case=CASE, refused=True, load=frac, W=W, ceiling=ceil, V=Vs, m=M_TOT), open(f"tripod4_{CASE}.json", "w"), indent=1)
        sys.exit(0)
    S = Sim()
    frames, acc = S.run()
    rows = []
    for p, a in acc.items():
        if a["n"] == 0:
            continue
        rms = float(np.sqrt(a["rms"] / a["n"]).max())
        rows.append(dict(phase=PHASES[p], dur=a["dur"], servo=a["servo"], servo_at=a["servo_at"], rms_rated=rms, slip=a["slip"],
                         tilt=a["tilt"], yaw=a["yaw"], sat=a["sat"], fan_frac=a["fan"], flap_Nm=a["flap"], tau=a["tau"],
                         Vmin=a["Vmin"], Imax=a["Imax"], zerr=a["zerr"], lean=a["lean"], legF=a["legF"]))
        print(f"{PHASES[p]:34s} {a['dur']:4.1f}s servo {a['servo']:.2f} ({a['servo_at']:8s}) rms/rated {rms:.2f} | slip {a['slip']:.1f} | "
              f"tilt {a['tilt']:.1f} yaw {a['yaw']:.1f} lean {a['lean']:.1f} | claw {a['fan']*100:.0f}% sat {a['sat']} | flap {a['flap']:.1f} N m | "
              f"motor {a['tau']:.2f} N m | V {a['Vmin']:.1f} I {a['Imax']:.0f} A | z err {a['zerr']*100:.1f} cm | legs {a['legF']:.0f} N")
    fr = frames
    np.savez_compressed(f"tripod4_{CASE}.npz", **{k: np.array([f[k] for f in fr]) for k in fr[0]})
    json.dump(dict(case=CASE, m=M_TOT, W=W, load=frac, V=Vs, ceiling=ceil, rows=rows, t_end=fr[-1]["t"]), open(f"tripod4_{CASE}.json", "w"), indent=1, default=float)
