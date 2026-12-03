"""XL claw-prop (7.5 in Snap-Digit on a T-Motor F90 2806.5): sim model, render meshes, scaled load check (2026-11-12).

The 6 in Snap-Digit (snapdigit.py, snap-digit-clawprop.md) is scaled 1.25x in every blade and hub dimension, so the
blade stays geometrically similar: at the same tip speed every stress ratio stays the same, and the seats (centrifugal
lock vs thrust moment) keep exactly their 6 in margins.  What does NOT scale is bought: the motor (T-Motor F90 2806.5,
33.4 x 34.7 mm, 46.6 g, 19 x 19 M3), the tape (tape-measure steel), the dowels and the servo.  Those are re-picked here
and checked.  Proof speed: 1.15 x the rpm at 26.5 N with C_T 0.12 (the 6 in basis) = 25,800 rpm (tip 257 m/s).

Clasp use (docking): two stopped claws face each other, rotors 60 deg apart; each claw's fingers fold round the other
claw's hub and motor bell.  What the clasp really rests on is the partner's motor bell and skirt (claw_test.py).

python3 xlclaw.py  -> load table + masses (xlclaw.json)
"""
import json
import numpy as np
import mujoco

SC = 1.25
MM = 1e-3 * SC                          # model lengths are the 6 in numbers in mm, times SC
R_TIP, R_PIN, Z_PIN = 76.2, 13.0, 1.5
R_K0, R_K1 = 44.0, 61.0
PRECONE, FOLD1_MAX, FOLD2_MAX = 2.0, 85.0, 80.0
HUB_R, HUB_Z = 18.5, (-3.0, 3.0)
POST_R, POST_Z = 7.9, 8.5
HOLE = (15.6, 6.0)
SKIRT = dict(ri=14.5, ro=17.5, h=6.0, travel=20.0)
SKIRT_TOP_OPEN = -7.0
ANCHOR_R, FL_H, AN_H = R_K1 + 3.5, 3.0, 2.8
PIV_T, PIV_N = 8.5, 1.21
# ---- bought parts (true mm)
MOTOR = dict(name="T-Motor F90 2806.5 1300KV", d=33.4, L=34.7, m=46.6, mount="19 x 19 mm, 4 x M3", shaft=4.0)
SERVO = dict(name="Feetech STS3032", stall=0.441, m=20.0, horn=6.0e-3)       # 6 mm spool on the horn: 25 mm travel = 239 deg (the STS3032 turns 360); 55 N at the slider
TAPE = dict(name="2 plies of 1/2 in tape-measure blade, waist 7.5 mm", t=0.12, w=7.5, plies=2, R=12.0)
F_SLIDER = SERVO["stall"] / SERVO["horn"] * 0.75          # tendon efficiency 0.75 (est., as 6 in) -> 55 N (the 2-ply tape needs it: 41 N leaves the knuckles open)
M_TAPE_PEAK, M_TAPE = 0.0166 * SC * 2, 0.0111 * SC * 2     # two plies, 1.25x waist (est.)
# bell top (rotor side) at z -4 mm under the hub, stator base at -38.7: the F90 is 34.7 mm long
BELL_Z = (-38.7, -4.0)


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


# ------------------------------------------------------------------ MuJoCo model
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
      <joint name="{n}r{k}" type="hinge" axis="0 -1 0" range="{PRECONE} {FOLD1_MAX}" limited="true" damping="4e-5" stiffness="0.003" springref="-1.5" armature="3e-7" solreflimit="0.0006 1"/>
      <frame pos="{v(np.array([-R_PIN, 0, -Z_PIN]) * MM)}">
        <inertial pos="{v(np.array([32, 0, 0.5]) * MM)}" mass="0.0041" diaginertia="5e-8 1.2e-6 1.2e-6"/>{pg}
        <site name="{n}fl{k}" pos="{v(fl * MM)}" size="0.0006"/>
        <body name="{n}dist{k}" pos="{v(PIV * MM)}">
          <joint name="{n}k{k}" type="hinge" axis="{v(AX_K)}" range="{PRECONE} {FOLD2_MAX}" limited="true" damping="4e-5" armature="3e-7" solreflimit="0.0006 1"/>
          <inertial pos="{v((np.array([66, 0, 0.5]) - PIV) * MM)}" mass="0.0012" diaginertia="1.2e-8 1.2e-7 1.2e-7"/>{dg}
          <site name="{n}an{k}" pos="{v(an * MM)}" size="0.0006"/>
        </body>
      </frame></body></body>'''


def claw_xml(n, cls, rotor_free=False):
    """Body content for a body whose frame is the pod frame (z = pod axis, +z = thrust = the side the fingers fold to),
    tendons, actuator.  rotor_free: the rotor (hub, fingers) turns on a hinge about z with friction (motor unpowered)."""
    sites = ""; tend = ""; ss = ""
    for k in range(3):
        Rz = rotm([0, 0, 1], np.radians(120 * k))
        p1 = Rz @ [HOLE[0], HOLE[1], HUB_Z[1] + 1.4]; p2 = Rz @ [HOLE[0] - 1.6, HOLE[1], HUB_Z[1] + 2.0]; p3 = Rz @ [POST_R, 0, POST_Z + 0.9]
        sites += f'<site name="{n}h{k}" pos="{v(p1 * MM)}"/><site name="{n}t{k}" pos="{v(p2 * MM)}"/><site name="{n}po{k}" pos="{v(p3 * MM)}"/>'
        ss += f'<site name="{n}s{k}" pos="{v(Rz @ [HOLE[0], HOLE[1], 0.6] * MM)}"/>'
        tend += (f'<spatial name="{n}ten{k}" limited="true" range="0 1" width="0.0004" solreflimit="-250000 -150" solimplimit="0.99 0.999 0.0001">'
                 f'<site site="{n}s{k}"/><site site="{n}h{k}"/><site site="{n}t{k}"/><site site="{n}po{k}"/><site site="{n}fl{k}"/><site site="{n}an{k}"/></spatial>')
    tw = "".join(f'<geom class="{cls}" type="box" pos="{v(rotm([0, 0, 1], np.radians(120 * k)) @ [7.7, 0, 7.0] * MM)}" quat="{v(quat(rotm([0, 0, 1], np.radians(120 * k))))}" size="{v(np.array([2.1, 3.2, 3.4]) * MM)}"/>' for k in range(3))
    bl = 1e-3 * (BELL_Z[1] - BELL_Z[0]) / 2; bz = 1e-3 * (BELL_Z[1] + BELL_Z[0]) / 2
    stator = f'<geom class="{cls}" type="cylinder" size="{MOTOR["d"] / 2e3} {bl}" pos="0 0 {bz}"/>'          # F90 motor body (bell + stator base)
    rot_j = f'<joint name="{n}rot" type="hinge" axis="0 0 1" damping="0.002" frictionloss="0.004" armature="2e-6"/>' if rotor_free else ""
    rotor = (f'<body name="{n}rotor">{rot_j}<inertial pos="0 0 0" mass="0.030" diaginertia="8e-6 8e-6 1.4e-5"/>'
             f'<geom class="{cls}" type="cylinder" size="{HUB_R * MM} {3 * MM}"/>'
             f'<geom class="{cls}" type="cylinder" size="{11.5 * MM} {1 * MM}" pos="0 0 {4 * MM}"/>{tw}{sites}'
             f'<body name="{n}slider" pos="0 0 {SKIRT_TOP_OPEN * MM}"><joint name="{n}slide" type="slide" axis="0 0 1" range="{-SKIRT["travel"] * MM} 0" limited="true" damping="2"/>'
             f'<inertial pos="0 0 0" mass="0.006" diaginertia="2e-7 2e-7 2e-7"/>'
             f'<geom class="{cls}" type="cylinder" size="{SKIRT["ro"] * MM} {SKIRT["h"] / 2 * MM}" pos="0 0 {-SKIRT["h"] / 2 * MM}"/>{ss}</body>'
             + "".join(finger_xml(n, k, cls) for k in range(3)) + '</body>')
    act = f'<position name="{n}servo" joint="{n}slide" kp="100000" forcerange="{-F_SLIDER} {F_SLIDER}" ctrlrange="{-SKIRT["travel"] * MM} 0"/>'
    return stator + rotor, tend, act


class Claw:
    def __init__(self, m, n):
        self.n = n
        self.jr = [m.joint(f"{n}r{k}").qposadr[0] for k in range(3)]
        self.jk = [m.joint(f"{n}k{k}").qposadr[0] for k in range(3)]
        self.dk = [m.joint(f"{n}k{k}").dofadr[0] for k in range(3)]
        self.act = m.actuator(f"{n}servo").id
        self.ten = [m.tendon(f"{n}ten{k}").id for k in range(3)]
        self.js = m.joint(f"{n}slide").qposadr[0]
        self.bodies = [f"{n}rotor", f"{n}slider"] + [f"{n}prox{k}" for k in range(3)] + [f"{n}dist{k}" for k in range(3)]

    def init(self, m, d):
        for a in self.jr + self.jk:
            d.qpos[a] = np.radians(PRECONE)

    def set_cables(self, m, d):
        for t in self.ten:
            m.tendon_range[t] = [0, d.ten_length[t] + 2e-5]

    def tape(self, d):
        for a, dof in zip(self.jk, self.dk):
            th = np.degrees(d.qpos[a]) - PRECONE
            M = 0.0 if th <= 0 else (M_TAPE_PEAK * th / 2.5 if th < 2.5 else (M_TAPE_PEAK + (M_TAPE - M_TAPE_PEAK) * (th - 2.5) / 4.5 if th < 7.0 else M_TAPE))
            d.qfrc_applied[dof] = -M

    def cmd(self, m, d, u, frac=1.0):
        d.ctrl[self.act] = -SKIRT["travel"] * MM * u
        m.actuator_forcerange[self.act] = [-F_SLIDER * frac, F_SLIDER * frac]

    def angles(self, d):
        return [float(np.degrees(d.qpos[a])) for a in self.jr], [float(np.degrees(d.qpos[a])) for a in self.jk]


# ------------------------------------------------------------------ render meshes (in each body's own frame, metres)
def _airfoil(r, n=14):
    """Cambered section at radius r (blade frame, mm): points around the chord, pitched."""
    c, t, ph = chord(r), max(thick(r), 1.0), pitch(r)
    x = 0.5 * (1 - np.cos(np.linspace(0, np.pi, n)))
    yt = 5 * 0.12 * (0.2969 * np.sqrt(x) - 0.126 * x - 0.3516 * x ** 2 + 0.2843 * x ** 3 - 0.1015 * x ** 4) * (t / c / 0.12)
    yc = 0.04 * (1 - (2 * x - 1) ** 2)
    up = np.c_[(0.5 - x) * c, (yc + yt) * c]; lo = np.c_[(0.5 - x) * c, (yc - yt) * c]
    pts = np.vstack([up, lo[::-1][1:-1]])
    R = rotm([1, 0, 0], ph)
    zc = top_z(r) - 0.5 * t
    return np.array([np.array([r, 0, 0]) + R @ np.array([0, p[0], p[1]]) + nrm_at(r) * (zc - 0.04 * c) for p in pts])


def _loft(rs, origin):
    S = [(_airfoil(r) - origin) * MM for r in rs]
    tris = []
    m = len(S[0])
    for a, b in zip(S[:-1], S[1:]):
        for i in range(m):
            j = (i + 1) % m
            tris += [[a[i], b[i], b[j]], [a[i], b[j], a[j]]]
    for s, flip in ((S[0], True), (S[-1], False)):
        c = s.mean(0)
        for i in range(m):
            j = (i + 1) % m
            tris.append([c, s[j], s[i]] if flip else [c, s[i], s[j]])
    return np.array(tris)


def meshes():
    """Triangles per body type in that body's frame: 'prox', 'dist', 'rotor', 'slider', 'stator'."""
    import mesh3d as M3
    pin = np.array([R_PIN, 0, Z_PIN])
    prox = _loft(np.r_[np.linspace(19, 44.5, 9)], pin)
    lug = M3.box(((np.array([15, 0, 1.0]) - pin) * MM), np.eye(3), np.array([5.5, 4, 2]) * MM)
    tape = M3.box(((np.array([0.5 * (R_K0 + R_K1), 0, top_z(R_K0) + 0.2]) - pin) * MM), rotm([1, 0, 0], pitch(R_K0)), np.array([0.5 * (R_K1 - R_K0), 3.75 / SC, 0.25]) * MM)
    dist = _loft(np.linspace(R_K1 + 0.3, R_TIP - 0.3, 7), PIV)
    rotor = [M3.tube(np.array([[0, 0, -3 * MM], [0, 0, 3 * MM]]), HUB_R * MM, 28), M3.disc(np.array([0, 0, 3 * MM]), np.array([0, 0, 1.0]), HUB_R * MM, 28),
             M3.disc(np.array([0, 0, -3 * MM]), np.array([0, 0, -1.0]), HUB_R * MM, 28), M3.tube(np.array([[0, 0, 3 * MM], [0, 0, 5 * MM]]), 11.5 * MM, 20),
             M3.disc(np.array([0, 0, 5 * MM]), np.array([0, 0, 1.0]), 11.5 * MM, 20), M3.tube(np.array([[0, 0, 5 * MM], [0, 0, 11 * MM]]), 2.5 * MM, 10)]   # hub, palm cap, M5 nut
    for k in range(3):
        Rz = rotm([0, 0, 1], np.radians(120 * k))
        rotor.append(M3.box(Rz @ np.array([7.7, 0, 7.0]) * MM, Rz, np.array([2.1, 3.2, 3.4]) * MM))
    slider = [M3.tube(np.array([[0, 0, -SKIRT["h"] * MM], [0, 0, 0]]), SKIRT["ro"] * MM, 28), M3.disc(np.array([0, 0, 0]), np.array([0, 0, 1.0]), SKIRT["ro"] * MM, 28)]
    st = [M3.tube(np.array([[0, 0, BELL_Z[0] * 1e-3], [0, 0, BELL_Z[1] * 1e-3]]), MOTOR["d"] / 2e3, 30), M3.disc(np.array([0, 0, BELL_Z[1] * 1e-3]), np.array([0, 0, 1.0]), MOTOR["d"] / 2e3, 30)]
    for a in np.radians([45, 135, 225, 315]):                        # cooling slots on the bell (dark stripes are painted by colour in the video)
        e = np.array([np.cos(a), np.sin(a), 0])
        st.append(M3.box(e * (MOTOR["d"] / 2e3 + 0.0004) + np.array([0, 0, -0.012]), np.c_[e, np.cross([0, 0, 1.0], e), [0, 0, 1.0]], np.array([0.0006, 0.004, 0.006])))
    return dict(prox=np.concatenate([prox, lug, tape]), dist=dist, rotor=np.concatenate(rotor), slider=np.concatenate(slider), stator=np.concatenate(st))


# ------------------------------------------------------------------ scaled load check
def loads():
    rpm6 = 60 * np.sqrt(12.6 / (0.12 * 1.2 * 0.1524 ** 4)) * 1.15            # 6 in proof (snap-digit-clawprop.md: 27,800)
    rpmX = 60 * np.sqrt(26.5 / (0.12 * 1.2 * 0.1905 ** 4)) * 1.15
    kF = SC ** 3 * SC * (rpmX / rpm6) ** 2                                   # centrifugal force: mass x radius x omega^2
    tape_F = 265.0 * kF; root_F = 827.0 * kF
    A_tape = TAPE["plies"] * TAPE["w"] * TAPE["t"]
    out = dict(rpm_hover_26N=round(rpmX / 1.15), rpm_proof=round(rpmX), tip_speed_proof_m_s=round(rpmX / 60 * 2 * np.pi * 0.09525),
               force_ratio=round(kF, 2),
               tape=dict(F_N=round(tape_F), stress_MPa=round(tape_F / A_tape), SF_1600MPa=round(1600 / (tape_F / A_tape), 1), part=TAPE["name"]),
               root_pin=dict(F_N=round(root_F), part="M3 x 12 hardened dowel (ISO 8734) in a 4 x 3 x 10 mm brass bushing",
                             double_shear_MPa=round(root_F / (2 * np.pi * 1.5 ** 2)), lug_bearing_MPa=round(root_F / (4.0 * 10.0)),
                             six_inch_bearing_MPa=34),
               seats=dict(note="geometric similarity at equal tip-speed ratio: both the centrifugal seat moment and the thrust moment scale by SC^4 (omega^2 SC^2 vs T SC); margins unchanged",
                          knuckle_ratio=2.3, root_ratio=3.0),
               snap=dict(tape_peak_Nmm=round(M_TAPE_PEAK * 1e3, 1), tape_steady_Nmm=round(M_TAPE * 1e3, 1), slider_force_N=round(F_SLIDER, 1),
                         tendon_each_N=round(F_SLIDER / 3, 1)),
               motor=MOTOR)
    m = dict(motor=46.6, blades=3 * 2.58 * SC ** 3, hub_aluminium=12.0 * SC ** 3, printed=6.3 * SC ** 3, bearing_6708ZZ=21.0, servo=20.0, rods_pins_tendons=7.0, mount=10.0)
    out["pod_mass_g"] = {k: round(x, 1) for k, x in m.items()}; out["pod_mass_g"]["total"] = round(sum(m.values()), 1); out["pod_mass_g"]["budget_in_power4"] = 190
    return out


if __name__ == "__main__":
    L = loads()
    json.dump(L, open("xlclaw.json", "w"), indent=1)
    print(json.dumps(L, indent=1))
