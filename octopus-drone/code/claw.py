"""Claw-prop fingers as a MuJoCo sub-model, for claw-to-claw clasps (2026-11-12).

Dimensions and mechanics are those of the Snap-Digit claw-prop (snapdigit.py, grasp_sim.py, clawblade.py: 3 two-phalanx
blades, root flap pin, tape-spring knuckle, one tendon per blade from a skirt slider pulled by an STS3032), retyped here
as a self-contained model and scaled 1.25 x in length for the XL (7.5 in) claw-prop of quad-mode-and-power.md.
snapdigit.py stays the source of truth for the 6 in part; the XL claw itself has not been redesigned yet.
Simplifications (as in grasp_sim.py): blades are pitched boxes, the tape fold is one pivot, tendon friction is a 0.75
efficiency on the servo force.  Pod frame: z = pod axis (+z = thrust = the side the fingers fold to), hub mid-plane z = 0.
"""
import numpy as np
import mujoco

SC = 1.25                         # XL claw-prop: 7.5 in
MM = 1e-3 * SC
R_TIP, R_PIN, Z_PIN = 76.2, 13.0, 1.5
R_K0, R_K1 = 44.0, 61.0
PRECONE, FOLD1_MAX, FOLD2_MAX = 2.0, 85.0, 80.0
HUB_R, HUB_Z = 18.5, (-3.0, 3.0)
BELL_R, BELL_Z = 13.95, (-17.0, -3.2)
POST_R, POST_Z = 7.9, 8.5
HOLE = (15.6, 6.0)
SKIRT = dict(ri=14.5, ro=17.5, h=6.0, travel=20.0)
SKIRT_TOP_OPEN = -7.0
ANCHOR_R, FL_H, AN_H = R_K1 + 3.5, 3.0, 2.8
PIV_T, PIV_N = 8.5, 1.21
STALL, HORN, EFF = 0.441, 8.0e-3, 0.75                 # STS3032, horn radius, tendon efficiency (est.)
F_SLIDER = STALL / HORN * EFF                          # 41 N
M_TAPE_PEAK, M_TAPE = 0.0166, 0.0111                   # N m: tape-spring knuckle, snap peak and steady (est., snap-digit-clawprop.md)


def pitch(r):
    return np.arctan(101.6 / (2 * np.pi * max(r, 10.0)))


def chord(r):
    c = np.interp(r, [13.0, 30.0, 76.2], [17.0, 16.0, 10.0])
    tip = np.clip((R_TIP - r) / 4.0, 0, 1)
    return c * (0.45 + 0.55 * np.sqrt(tip))


def thick(r):
    return np.interp(r, [13.0, 30.0, 45.0, 76.2], [4.0, 2.8, 2.2, 1.4])


def top_z(r):
    return 0.5 * max(thick(r), 1.2) + 0.12 + 0.04 * chord(r)


def nrm_at(r):
    ph = pitch(r)
    return np.array([0, -np.sin(ph), np.cos(ph)])


def fence_pt(r, h):
    ph = pitch(r)
    return np.array([r, 0, 0]) + np.array([0, np.cos(ph), np.sin(ph)]) * (-0.5 * chord(r) + 1.3) + nrm_at(r) * (top_z(r) - 0.3 + h)


def rotm(ax, a):
    ax = np.asarray(ax, float) / np.linalg.norm(ax); K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


def v(x):
    return " ".join(f"{float(a):.6g}" for a in x)


def quat(R):
    q = np.zeros(4); mujoco.mju_mat2Quat(q, np.asarray(R, float).ravel()); return q


N_K = nrm_at(R_K0)
P_K0 = np.array([R_K0, 0, 0]) + N_K * top_z(R_K0)
PIV = P_K0 + PIV_T * np.array([1.0, 0, 0]) + PIV_N * N_K
AX_K = np.cross([1.0, 0, 0], N_K)


def _box(cls, r0, r1, z_off, th, width, pr, origin=None):
    R = rotm([1, 0, 0], pitch(pr))
    c = np.array([0.5 * (r0 + r1), 0, 0]) + nrm_at(pr) * z_off
    if origin is not None:
        c = c - origin
    return f'<geom class="{cls}" type="box" pos="{v(c * MM)}" quat="{v(quat(R))}" size="{v(np.array([0.5 * (r1 - r0), 0.5 * width, 0.5 * th]) * MM)}"/>'


def finger_xml(n, k, cls):
    q = quat(rotm([0, 0, 1], np.radians(120 * k)))
    pg = "".join(_box(cls, a, b, top_z(0.5 * (a + b)) - 1.1, 2.2, chord(0.5 * (a + b)), 0.5 * (a + b)) for a, b in ((19, 27), (27, 35), (35, 44)))
    pg += f'<geom class="{cls}" type="box" pos="{v(np.array([15, 0, 1]) * MM)}" size="{v(np.array([5.5, 4, 2]) * MM)}" contype="0" conaffinity="0"/>'
    pg += _box(cls, R_K0 - 1, R_K1 - 0.4, top_z(R_K0) - 1.27, 2.0, 7.5, 0.5 * (R_K0 + R_K1))
    dg = _box(cls, R_K1 + 0.3, 68, top_z(65) - 1.0, 1.9, chord(65), 65, PIV) + _box(cls, 68, R_TIP - 0.5, top_z(72) - 0.9, 1.6, chord(72) * 0.85, 72, PIV)
    fl = fence_pt(R_K0 - 4.0, FL_H); an = fence_pt(ANCHOR_R, AN_H) - PIV
    return f'''<body name="{n}f{k}" quat="{v(q)}"><body name="{n}prox{k}" pos="{v(np.array([R_PIN, 0, Z_PIN]) * MM)}">
      <joint name="{n}r{k}" type="hinge" axis="0 -1 0" range="{PRECONE} {FOLD1_MAX}" limited="true" damping="4e-5" stiffness="0.002" springref="-1.5" armature="3e-7" solreflimit="0.0006 1"/>
      <frame pos="{v(np.array([-R_PIN, 0, -Z_PIN]) * MM)}">
        <inertial pos="{v(np.array([32, 0, 0.5]) * MM)}" mass="0.0041" diaginertia="5e-8 1.2e-6 1.2e-6"/>{pg}
        <site name="{n}fl{k}" pos="{v(fl * MM)}" size="0.0006"/>
        <body name="{n}dist{k}" pos="{v(PIV * MM)}">
          <joint name="{n}k{k}" type="hinge" axis="{v(AX_K)}" range="{PRECONE} {FOLD2_MAX}" limited="true" damping="4e-5" armature="3e-7" solreflimit="0.0006 1"/>
          <inertial pos="{v((np.array([66, 0, 0.5]) - PIV) * MM)}" mass="0.0012" diaginertia="1.2e-8 1.2e-7 1.2e-7"/>{dg}
          <site name="{n}an{k}" pos="{v(an * MM)}" size="0.0006"/>
        </body>
      </frame></body></body>'''


def claw_xml(n, cls):
    """Body content (to put inside a body whose frame is the pod frame), tendons, actuator.  n = unique prefix."""
    sites = ""; tend = ""; ss = ""
    for k in range(3):
        Rz = rotm([0, 0, 1], np.radians(120 * k))
        p1 = Rz @ [HOLE[0], HOLE[1], HUB_Z[1] + 1.4]; p2 = Rz @ [HOLE[0] - 1.6, HOLE[1], HUB_Z[1] + 2.0]; p3 = Rz @ [POST_R, 0, POST_Z + 0.9]
        sites += f'<site name="{n}h{k}" pos="{v(p1 * MM)}"/><site name="{n}t{k}" pos="{v(p2 * MM)}"/><site name="{n}po{k}" pos="{v(p3 * MM)}"/>'
        ss += f'<site name="{n}s{k}" pos="{v(Rz @ [HOLE[0], HOLE[1], 0.6] * MM)}"/>'
        tend += (f'<spatial name="{n}ten{k}" limited="true" range="0 1" width="0.0004" solreflimit="-250000 -150" solimplimit="0.99 0.999 0.0001">'
                 f'<site site="{n}s{k}"/><site site="{n}h{k}"/><site site="{n}t{k}"/><site site="{n}po{k}"/><site site="{n}fl{k}"/><site site="{n}an{k}"/></spatial>')
    tw = "".join(f'<geom class="{cls}" type="box" pos="{v(rotm([0, 0, 1], np.radians(120 * k)) @ [7.7, 0, 7.0] * MM)}" quat="{v(quat(rotm([0, 0, 1], np.radians(120 * k))))}" size="{v(np.array([2.1, 3.2, 3.4]) * MM)}"/>' for k in range(3))
    body = (f'<geom class="{cls}" type="cylinder" size="{HUB_R * MM} {3 * MM}"/>'                                              # hub
            f'<geom class="{cls}" type="cylinder" size="{11.5 * MM} {1 * MM}" pos="0 0 {4 * MM}"/>{tw}'                          # palm cap + the three post towers
            f'<geom class="{cls}" type="cylinder" size="{BELL_R * MM} {13.4 * MM}" pos="0 0 {-16.6 * MM}"/>'                     # motor bell + stator
            f'{sites}'
            f'<body name="{n}slider" pos="0 0 {SKIRT_TOP_OPEN * MM}"><joint name="{n}slide" type="slide" axis="0 0 1" range="{-SKIRT["travel"] * MM} 0" limited="true" damping="2"/>'
            f'<inertial pos="0 0 0" mass="0.005" diaginertia="2e-7 2e-7 2e-7"/>'
            f'<geom class="{cls}" type="cylinder" size="{SKIRT["ro"] * MM} {SKIRT["h"] / 2 * MM}" pos="0 0 {-SKIRT["h"] / 2 * MM}"/>{ss}</body>'
            + "".join(finger_xml(n, k, cls) for k in range(3)))
    act = f'<position name="{n}servo" joint="{n}slide" kp="100000" forcerange="{-F_SLIDER} {F_SLIDER}" ctrlrange="{-SKIRT["travel"] * MM} 0"/>'
    return body, tend, act


class Claw:
    """Run-time handle: knuckle tape torque, command, joint read-out."""
    def __init__(self, m, n):
        self.n = n
        self.jr = [m.joint(f"{n}r{k}").qposadr[0] for k in range(3)]
        self.jk = [m.joint(f"{n}k{k}").qposadr[0] for k in range(3)]
        self.dk = [m.joint(f"{n}k{k}").dofadr[0] for k in range(3)]
        self.act = m.actuator(f"{n}servo").id
        self.ten = [m.tendon(f"{n}ten{k}").id for k in range(3)]
        self.js = m.joint(f"{n}slide").qposadr[0]

    def init(self, m, d):
        for a in self.jr + self.jk:
            d.qpos[a] = np.radians(PRECONE)

    def set_cables(self, m, d):          # after mj_forward at the open state: cables have their open length
        for t in self.ten:
            m.tendon_range[t] = [0, d.ten_length[t] + 2e-5]

    def tape(self, d):                   # straightening moment of the tape knuckles (equal-sense fold curve, est.)
        for a, dof in zip(self.jk, self.dk):
            th = np.degrees(d.qpos[a]) - PRECONE
            M = 0.0 if th <= 0 else (M_TAPE_PEAK * th / 2.5 if th < 2.5 else (M_TAPE_PEAK + (M_TAPE - M_TAPE_PEAK) * (th - 2.5) / 4.5 if th < 7.0 else M_TAPE))
            d.qfrc_applied[dof] = -M

    def cmd(self, m, d, u, frac=1.0):    # u in 0..1 = slider travel; frac = servo torque limit
        d.ctrl[self.act] = -SKIRT["travel"] * MM * u
        m.actuator_forcerange[self.act] = [-F_SLIDER * frac, F_SLIDER * frac]

    def angles(self, d):
        return [float(np.degrees(d.qpos[a])) for a in self.jr], [float(np.degrees(d.qpos[a])) for a in self.jk]
