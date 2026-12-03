"""Chilo-1: single source of truth (centipede sibling of Cephalo-1).  SI metres; mm in docs.

6 segments, 5 spine joints (yaw + pitch), 12 three-joint legs (coxa yaw, femur pitch, tibia pitch).
Zigzag group A (L1 R2 L3 R4 L5 R6) carries XL Snap-Digit pods and walks on the folded claw; group B has plain feet.
Frames: segment origin = box centre, x forward, z up.  Leg frame: x outward, z up; positive pitch moves the tip down.
Masses are the plan estimates (chilo1-plan.md); servo data from the Feetech datasheets (STS3250 rated = stall/3, est.).
"""
import numpy as np
import mujoco

NSEG = 6
PITCH = 0.120                       # segment pitch
SEG = (0.084, 0.120, 0.060)         # segment box
Y_COXA = 0.060                      # coxa axis from the centreline
L1, L2, L3 = 0.050, 0.110, 0.150    # coxa, femur, tibia (to the floor contact point)
H_STAND = 0.140                     # segment centre above the floor (belly 110 mm)
Y_FOOT = 0.200                      # foot from the centreline in the stand
R_FOOT_B, R_FOOT_A = 0.012, 0.014
#          rated  stall  mass    armature (reflected rotor inertia, est.)
SV = {"STS3215": (0.981, 2.94, 0.055, 0.012), "STS3250": (1.63, 4.90, 0.0745, 0.020)}
SERVO_OF = {"cx": "STS3215", "fm": "STS3250", "tb": "STS3215", "sy": "STS3215", "sp": "STS3250"}
SBOX = (0.0452, 0.0247, 0.035)      # STS3215/3250 body: length, width, height (height = shaft axis)
SHAFT = 0.0114                      # shaft from the output end
M_SHELL, M_ELEC, M_PACK, M_SPINE = 0.120, 0.350 / 6, 0.810, 0.170
M_CX, M_FM, M_TB, M_POD = 0.030, 0.025, 0.030, 0.190
PACK_SEGS = (2, 3)                  # NOTE: a 6S 5000 mAh pack (~155 mm) is longer than one segment: packaging open
D2 = np.radians(2.0)
DT = 0.001


def is_flyer(i, s):
    """Group A: left legs of even segments, right legs of odd segments (0 = head)."""
    return (i % 2 == 0) == (s > 0)


def leg_name(i, s):
    return f"{'L' if s > 0 else 'R'}{i + 1}"


# ------------------------------------------------------------------ kinematics
def leg_R(s):
    """Leg frame axes in the segment frame (columns ex, ey, ez)."""
    return np.array([[0, -s, 0], [s, 0, 0], [0, 0, 1.0]])


def leg_ik(p, s):
    """Foot contact point p (segment frame) -> (coxa yaw, femur pitch, tibia pitch); knee up."""
    l = leg_R(s).T @ (np.asarray(p, float) - np.array([0, s * Y_COXA, 0]))
    psi = np.arctan2(l[1], l[0])
    rho = np.hypot(l[0], l[1]) - L1
    D = min(np.hypot(rho, l[2]), L2 + L3 - 1e-4)
    c2 = np.clip((D * D - L2 * L2 - L3 * L3) / (2 * L2 * L3), -1, 1)
    t2 = np.arccos(c2)
    t1 = np.arctan2(-l[2], rho) - np.arctan2(L3 * np.sin(t2), L2 + L3 * np.cos(t2))
    return np.array([psi, t1, t2])


def leg_fk(q, s):
    psi, t1, t2 = q
    r = L1 + L2 * np.cos(t1) + L3 * np.cos(t1 + t2)
    z = -L2 * np.sin(t1) - L3 * np.sin(t1 + t2)
    return np.array([0, s * Y_COXA, 0]) + leg_R(s) @ np.array([r * np.cos(psi), r * np.sin(psi), z])


def foot_home(s):
    return np.array([0.0, s * Y_FOOT, -H_STAND])


def foot_on_arc(p0, adv, kappa):
    """Foot target in the segment frame when the segment has advanced `adv` along a path of curvature kappa (left +)."""
    if abs(kappa) < 1e-6:
        return p0 - np.array([adv, 0, 0])
    c = np.array([0, 1.0 / kappa, 0]); a = -adv * kappa
    R = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1.0]])
    return R @ (p0 - c) + c


def spine_yaw(kappa):
    """Yaw of each spine joint (child = the segment behind) for a body lying on an arc."""
    return -2 * np.arctan(kappa * PITCH / 2)


# ------------------------------------------------------------------ gait: metachronal wave
def seg_poses(kappa):
    """Planned (x, y, heading) of every segment centre for a body lying on an arc, in the frame of the middle spine
    pivot (between segments 2 and 3).  Used to move planted feet with the body when the curvature changes."""
    d = 2 * np.arctan(kappa * PITCH / 2); h = PITCH / 2
    out = [None] * NSEG
    for sgn, idx in ((1, range(NSEG // 2 - 1, -1, -1)), (-1, range(NSEG // 2, NSEG))):
        p = np.zeros(2); th = sgn * d / 2
        for n, i in enumerate(idx):
            if n: p = p + sgn * h * np.array([np.cos(th), np.sin(th)]); th += sgn * d
            p = p + sgn * h * np.array([np.cos(th), np.sin(th)])
            out[i] = (p[0], p[1], th)
    return out


def _T(pose):
    x, y, th = pose
    return np.array([[np.cos(th), -np.sin(th), x], [np.sin(th), np.cos(th), y], [0, 0, 1.0]])


class Wave:
    """Metachronal wave: neighbouring legs on a side `lag` of a cycle apart, left/right in antiphase.
    lag < 0: the wave runs head -> tail (the front leg of a neighbouring pair lifts first; chosen by the clearance check).
    Stance feet are integrated in the segment frame (body advance + spine shape change), so planted feet are never
    asked to slide; a swing goes from where the foot actually lifted to the nominal touchdown point."""
    def __init__(self, T=1.8, duty=2 / 3, stride=0.080, lift=0.035, lag=-1 / 6):
        self.T, self.duty, self.stride, self.lift, self.lag = T, duty, stride, lift, lag
        self.legs = [(i, s) for i in range(NSEG) for s in (1, -1)]
        self.reset()

    def reset(self):
        self.clock = 0.0; self.kappa = 0.0
        self.p = [foot_home(s) for _, s in self.legs]; self.lo = [p.copy() for p in self.p]; self.sw = [False] * 12

    def offset(self, i, s):
        return (i * self.lag + (0.0 if s > 0 else 0.5)) % 1.0

    def speed(self, a=1.0):
        return a * self.stride / (self.duty * self.T)

    def step(self, dt, a, kappa):
        """Advance the gait by dt with amplitude a (0..1) and path curvature kappa.  Returns foot targets, swing flags."""
        if kappa != self.kappa:                                   # spine shape change: keep planted feet where they are
            P0, P1 = seg_poses(self.kappa), seg_poses(kappa)
            for li, (i, s) in enumerate(self.legs):
                M = np.linalg.inv(_T(P1[i])) @ _T(P0[i])
                for q in (self.p[li], self.lo[li]):
                    q[:2] = (M @ np.array([q[0], q[1], 1.0]))[:2]
            self.kappa = kappa
        if a > 0: self.clock += dt / self.T
        dadv = self.speed(a) * dt
        for li, (i, s) in enumerate(self.legs):
            ph = (self.clock + self.offset(i, s)) % 1.0
            if ph < self.duty or a <= 0:
                self.sw[li] = False
                self.p[li] = foot_on_arc(self.p[li], dadv, kappa); self.p[li][2] = -H_STAND
            else:
                if not self.sw[li]: self.lo[li] = self.p[li].copy(); self.sw[li] = True
                u = (ph - self.duty) / (1 - self.duty)
                h = u * u * u * (10 - 15 * u + 6 * u * u)
                td = foot_on_arc(foot_home(s), -a * self.stride / 2, kappa)
                self.p[li] = self.lo[li] + (td - self.lo[li]) * h
                self.p[li][2] = -H_STAND + a * self.lift * 16 * u * u * (1 - u) * (1 - u)
        return self.p, self.sw


# ------------------------------------------------------------------ MuJoCo model
BODY = "0.13 0.30 0.33 1"; PLATE = "0.20 0.47 0.48 1"; SERVO = "0.10 0.10 0.11 1"; LINK = "0.93 0.49 0.13 1"
LINKA = "0.96 0.72 0.18 1"; RUBBER = "0.07 0.07 0.08 1"; MOTOR = "0.55 0.57 0.60 1"; BLADE = "0.90 0.90 0.86 1"
HEAD = "0.95 0.35 0.15 1"


def _g(name, typ, size, rgba, pos=None, fromto=None, mass=0.0, col=False, extra=""):
    p = f'fromto="{fromto}"' if fromto else f'pos="{pos}"'
    c = 'contype="0" conaffinity="1" friction="1.0 0.01 0.001"' if col else 'contype="0" conaffinity="0"'
    return f'<geom name="{name}" type="{typ}" size="{size}" {p} rgba="{rgba}" mass="{mass:.5f}" {c} {extra}/>'


def _joint(name, axis, lo, hi, kind, pos="0 0 0"):
    return (f'<joint name="{name}" type="hinge" axis="{axis}" pos="{pos}" range="{lo} {hi}" '
            f'armature="{SV[SERVO_OF[kind]][3]}" damping="0.02"/>')


def leg_xml(i, s):
    n = leg_name(i, s); A = is_flyer(i, s); col = LINKA if A else LINK
    hx, hy, hz = SBOX[0] / 2, SBOX[2] / 2, SBOX[1] / 2                     # servo lying with its shaft along leg-y
    x = [f'<body name="{n}_cx" pos="0 {s * Y_COXA} 0" euler="0 0 {s * np.pi / 2:.6f}">', _joint(f"{n}_cx", "0 0 1", -0.9, 0.9, "cx"),
         _g(f"{n}_cxb", "capsule", "0.011", col, fromto=f"0 0 0 {L1 - 0.02} 0 0", mass=M_CX),
         _g(f"{n}_cxs", "box", f"{hx} {hy} {hz}", SERVO, pos=f"{L1 - hx + SHAFT} 0 0", mass=SV["STS3250"][2]),
         f'<body name="{n}_fm" pos="{L1} 0 0">', _joint(f"{n}_fm", "0 1 0", -1.6, 1.6, "fm"),
         _g(f"{n}_fmb", "capsule", "0.010", col, fromto=f"0.016 0 0 {L2 - 0.03} 0 0", mass=M_FM),
         _g(f"{n}_fms", "box", f"{hx} {hy} {hz}", SERVO, pos=f"{L2 - hx + SHAFT} 0 0", mass=SV["STS3215"][2]),
         f'<body name="{n}_tb" pos="{L2} 0 0">', _joint(f"{n}_tb", "0 1 0", 0.0, 2.7, "tb")]
    if A:
        x += [_g(f"{n}_tbb", "capsule", "0.008", col, fromto=f"0.016 0 0 0.070 0 0", mass=M_TB),
              _g(f"{n}_mot", "cylinder", "0.017", MOTOR, fromto="0.070 0 0 0.092 0 0", mass=M_POD),
              _g(f"{n}_hub", "cylinder", "0.010", SERVO, fromto="0.092 0 0 0.100 0 0")]
        for k in range(3):                                                   # folded finger-blades = the foot
            a = 2 * np.pi * k / 3 + 0.5
            x.append(_g(f"{n}_bl{k}", "capsule", "0.0035", BLADE,
                        fromto=f"0.098 {0.012 * np.cos(a):.4f} {0.012 * np.sin(a):.4f} {L3 - 0.012} {0.004 * np.cos(a):.4f} {0.004 * np.sin(a):.4f}"))
        x.append(_g(f"{n}_ft", "sphere", f"{R_FOOT_A}", RUBBER, pos=f"{L3 - R_FOOT_A} 0 0", col=True))
    else:
        x += [_g(f"{n}_tbb", "capsule", "0.008", col, fromto=f"0.016 0 0 {L3 - R_FOOT_B} 0 0", mass=M_TB),
              _g(f"{n}_ft", "sphere", f"{R_FOOT_B}", RUBBER, pos=f"{L3 - R_FOOT_B} 0 0", col=True)]
    x += ["</body>"] * 3
    return "\n".join(x)


def seg_xml(i):
    m = M_SHELL + M_ELEC + (M_PACK if i in PACK_SEGS else 0.0)
    x = [_g(f"s{i}_shell", "box", f"{SEG[0] / 2} {SEG[1] / 2 - 0.004} {SEG[2] / 2}", BODY, pos="0 0 0", mass=m, col=True),
         _g(f"s{i}_plate", "box", f"0.054 {SEG[1] / 2 + 0.008} 0.003", PLATE, pos="-0.004 0 0.033")]
    for s in (1, -1):                                                        # coxa servos, shaft vertical on the wall
        x.append(_g(f"s{i}_cs{'L' if s > 0 else 'R'}", "box", f"{SBOX[1] / 2} {SBOX[0] / 2} {SBOX[2] / 2}", SERVO,
                    pos=f"0 {s * (Y_COXA - SBOX[0] / 2 + SHAFT)} 0", mass=SV["STS3215"][2]))
    for e, has in ((1, i > 0), (-1, i < NSEG - 1)):                          # half of each spine joint's hardware
        if has:
            x.append(_g(f"s{i}_sp{e}", "box", "0.011 0.024 0.019", SERVO, pos=f"{e * 0.049} 0 0", mass=M_SPINE / 2))
    if i == 0:
        x += [_g("face", "box", "0.004 0.040 0.018", HEAD, pos="0.046 0 0.004"),
              _g("eyeL", "sphere", "0.009", SERVO, pos="0.050 0.024 0.012"), _g("eyeR", "sphere", "0.009", SERVO, pos="0.050 -0.024 0.012")]
    x += [leg_xml(i, 1), leg_xml(i, -1)]
    return "\n".join(x)


def chain_xml(i):
    if i == 0:
        head = f'<body name="seg0" pos="0 0 {H_STAND}"><freejoint name="root"/>'
    else:
        head = (f'<body name="seg{i}" pos="{-PITCH} 0 0">' + _joint(f"sy{i}", "0 0 1", -0.6, 0.6, "sy", f"{PITCH / 2} 0 0")
                + _joint(f"sp{i}", "0 1 0", -0.6, 0.6, "sp", f"{PITCH / 2} 0 0")
                + _g(f"s{i}_ball", "sphere", "0.016", MOTOR, pos=f"{PITCH / 2} 0 0"))
    return head + "\n" + seg_xml(i) + "\n" + (chain_xml(i + 1) if i < NSEG - 1 else "") + "</body>"


def joint_list():
    """(joint name, kind) in actuator order."""
    out = []
    for i in range(1, NSEG):
        out += [(f"sy{i}", "sy"), (f"sp{i}", "sp")]
    for i in range(NSEG):
        for s in (1, -1):
            n = leg_name(i, s)
            out += [(f"{n}_cx", "cx"), (f"{n}_fm", "fm"), (f"{n}_tb", "tb")]
    return out


def build():
    act = ""
    for j, k in joint_list():
        st = SV[SERVO_OF[k]][1]; kp = st / D2
        act += (f'<position name="a_{j}" joint="{j}" kp="{kp:.2f}" kv="{kp * 0.02:.3f}" forcerange="{-st} {st}" '
                f'forcelimited="true" ctrlrange="-3.2 3.2"/>')
    xml = f"""<mujoco model="chilo1">
<compiler angle="radian"/>
<option timestep="{DT}" gravity="0 0 -9.81" integrator="implicitfast"/>
<default><geom solref="0.004 1" solimp="0.9 0.95 0.001"/><joint limited="true"/></default>
<worldbody>
<geom name="floor" type="plane" size="20 20 0.1" contype="1" conaffinity="1" friction="1.0 0.01 0.001" rgba="0 0 0 0"/>
{chain_xml(0)}
</worldbody>
<actuator>{act}</actuator>
</mujoco>"""
    return mujoco.MjModel.from_xml_string(xml)


def stand_q():
    return {s: leg_ik(foot_home(s), s) for s in (1, -1)}


if __name__ == "__main__":
    m = build(); d = mujoco.MjData(m)
    print("bodies %d  joints %d  actuators %d  mass %.3f kg" % (m.nbody, m.njnt, m.nu, m.body_subtreemass[1]))
    q = stand_q()[1]
    print("stand leg angles deg (coxa, femur, tibia):", np.degrees(q).round(1), " fk check", (leg_fk(q, 1) * 1e3).round(1))
    w = Wave()
    print("seg poses kappa 1.25:", [tuple(np.round(x, 3)) for x in seg_poses(1.25)])
    print("wave: T %.2f s, duty %.2f, stride %.0f mm, speed %.1f cm/s, swing %.2f s" % (w.T, w.duty, w.stride * 1e3, w.speed() * 100, w.T * (1 - w.duty)))
