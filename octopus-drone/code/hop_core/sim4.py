"""Full-robot MuJoCo model of Cephalo-1 rev 4 (local working copy of the parts of the project's sim4.py that body4 and
hop4 use: build(), the v7 leg path, the clutch model and attitude-first allocation; the fixed-timeline mission is not
included here).  Model and assumptions as documented in sim4.py / cephalo1-rev4-integrated.md."""
import os, json, numpy as np, mujoco
import cephalo4 as C

D = C.DEG
PZ = json.load(open("poses4.json"))
Q_STAND = np.radians(PZ["stand"]); Q_FLY = np.radians(PZ["flight"]); H_STAND = PZ["stand_h"]
M_TORSO = C.M_BODY + 8 * C.M_WINCH
DT = 0.0004
TORSO_XML = ""
EXTRA_XML = ""


def v2s(v):
    return " ".join(f"{x:.6f}" for x in v)


def q2s(R):
    q = np.zeros(4); mujoco.mju_mat2Quat(q, np.asarray(R, float).ravel()); return v2s(q)


def arm_xml(i):
    R0, p0 = C.arm_base(i)
    ax = lambda k: "0 1 0" if C.TYP[k] == "p" else "0 0 1"
    x = [f'<body name="arm{i}" pos="{v2s(p0)}" quat="{q2s(R0)}">']
    sa0 = C.S_J[0] - C.RG
    x.append(f'<geom type="capsule" fromto="0 0 0 {sa0:.4f} 0 0" size="0.022" mass="{C.SV[C.SERVO[0]][2] + C.M_CLUTCH[C.SERVO[0]]:.4f}" '
             f'contype="0" conaffinity="0"/>')
    depth = 1; s_prev = 0.0
    CAPSULE_R = lambda s: float(np.interp(s, [0, 0.2, C.SPIGOT], [0.024, 0.022, 0.017]))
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
             f'mass="{C.M_POD * 0.2:.4f}" contype="2" conaffinity="2"/>')
    for f in range(3):
        a = f * 2 * np.pi / 3
        rr = C.CLAW_R * np.cos(C.FOLD_STAND); xx = C.BLADE_OFF + C.CLAW_R * np.sin(C.FOLD_STAND)
        x.append(f'<geom name="toe{i}_{f}" type="sphere" pos="{xx:.4f} {rr * np.cos(a):.4f} {rr * np.sin(a):.4f}" size="0.004" '
                 f'mass="0.0001" contype="1" conaffinity="1" friction="1.0 0.01 0.001"/>')
    x.append('<site name="tip%d" pos="0 0 0"/></body>' % i)
    x += ["</body>"] * depth
    return "\n".join(x)


def build():
    arms = "\n".join(arm_xml(i) for i in range(8))
    eq = "".join(f'<joint joint1="q{i}_{k}b" joint2="q{i}_{k}a" polycoef="0 1 0 0 0" solref="0.002 1"/>' for i in range(8) for k in range(C.NJ))
    act = "".join(f'<position name="s{i}_{k}" joint="q{i}_{k}a" gear="2" kp="{C.STALL[k] / (2 * D):.2f}" kv="{C.STALL[k] / (2 * D) * 0.02:.3f}" '
                  f'forcerange="{-C.STALL[k]} {C.STALL[k]}" forcelimited="true" ctrlrange="-3.2 3.2"/>' for i in range(8) for k in range(C.NJ))
    xml = f"""<mujoco model="cephalo1_rev4">
<option timestep="{DT}" gravity="0 0 -9.81" integrator="implicitfast"/>
<default><geom solref="0.004 1" solimp="0.9 0.95 0.001" friction="0.8 0.01 0.001"/><joint limited="true"/></default>
<worldbody>
<geom name="floor" type="plane" size="20 20 0.1" contype="1" conaffinity="1" friction="1.0 0.01 0.001"/>
<body name="torso" pos="0 0 {H_STAND:.4f}"><freejoint name="root"/>
<inertial pos="0 0 0.05" mass="{M_TORSO:.4f}" diaginertia="0.020 0.020 0.022"/>
<geom name="edf" type="cylinder" fromto="0 0 -0.004 0 0 -0.092" size="0.055" mass="0" contype="1" conaffinity="1"/>
<geom name="plate" type="cylinder" fromto="0 0 0 0 0 0.006" size="0.125" mass="0" contype="1" conaffinity="1"/>
{TORSO_XML}
{arms}
</body>
<body name="imp" pos="0 0 -5"><freejoint name="impj"/>
<geom name="imp" type="sphere" size="0.02" mass="0.2" contype="2" conaffinity="2" rgba="0.85 0.15 0.1 1"/></body>
{EXTRA_XML}
</worldbody>
<equality>{eq}</equality>
<actuator>{act}</actuator>
</mujoco>"""
    return mujoco.MjModel.from_xml_string(xml)


def mj(u):
    u = np.clip(u, 0, 1); return u ** 3 * (10 - 15 * u + 6 * u * u)


def trap(u, r=0.25):
    u = np.clip(u, 0, 1); vmax = 1.0 / (1 - r)
    if u < r:
        return vmax * (u / 2 - r / (2 * np.pi) * np.sin(np.pi * u / r))
    if u > 1 - r:
        return 1 - trap(1 - u, r)
    return vmax * (r / 2 + (u - r))


_F0 = C.tip_point(0, Q_STAND, np.array([0, 0, H_STAND]))[0]
Q_LIFT = C.ik(0, _F0 + [0, 0, 0.07], np.array([0, 0, -1.0]), Q_STAND, Q_STAND, np.array([0, 0, H_STAND]))
DELAY, CURL = 0.06, np.radians([0, 0, 0, 9, 0, 6, 0, 0])
LIFT_WIN7, UNFOLD_AT7 = 0.30, 0.08
_RANK = np.array([0, 0, 1, 1, 2, 2, 3, 3])


def _path_v7(u):
    span = 1 - UNFOLD_AT7 - 3 * DELAY
    unf = np.array([trap((u - UNFOLD_AT7 - DELAY * r) / span) for r in _RANK])
    curl = CURL * np.sin(np.pi * np.clip((u - 0.10) / 0.80, 0, 1)) ** 2
    return Q_STAND + (Q_LIFT - Q_STAND) * mj(u / LIFT_WIN7) + (Q_FLY - Q_LIFT) * unf + curl


_uu = np.linspace(0, 1, 2001); _qq = np.degrees(np.array([_path_v7(u) for u in _uu]))
_dq = np.gradient(_qq, _uu, axis=0); _ddq = np.gradient(_dq, _uu, axis=0)
T_SW = float(np.ceil(20 * max(np.abs(_dq).max() / 180.0, np.sqrt(np.abs(_ddq).max() / 1200.0))) / 20)


class Sim:
    def clutch(self, T):
        m, d = self.m, self.d
        for (i, k), qa in self.cq.items():
            tb = C.CLUTCH_FRAC[k] * C.STALL[k] * T / C.T_FIRM
            kc = tb / (0.3 * D)
            m.jnt_stiffness[self.cj_ids[i, k]] = kc
            phi = d.qpos[qa]
            if kc * abs(phi) > tb:
                d.qfrc_applied[self.cd[i, k]] += np.sign(phi) * (kc * abs(phi) - tb)
