"""Claw-to-claw docking clasp (MuJoCo), v5 (optimised): ONE clasp, 7 props per drone, shorter timeline.

python3 claw5.py [base|rough|rough3|pess]  ->  claw5_<case>.npz / .json
   env: CLAW_N=2 (two clasps, arms 0 and 4, as v4), REFAN=0 (flying arms left in the docked pose), GRAB_OFF=1 (claws
        never close), FAST=0 (v4 timeline)

v5 changes against claw4.py:
  * the claws are the refactored XL claw-props (xlclaw.py: full 7.5 in scale, T-Motor F90 motor, 2-ply tape, 55 N
    slider), and the rotors turn freely while the claws close (motor off), so the two claws index themselves; the
    sim starts drone B's rotor INDEX_ERR (25) deg away from the ideal 60 deg;
  * one clasp (arm 0 of each drone): each drone stops ONE claw-prop instead of two;
  * the 7 flying arms are re-fanned (refan.py -> refan_pose.json) so 7 props share the weight evenly; with the arms
    left where they are a single stopped prop costs as much as two;
  * timeline: approach, clasp and untwist shortened; blades pre-extend during the reel-in to just short of the
    sockets, so the stroke after seating is 75 mm instead of 108 mm.
Everything else as in claw4.py: claw.py fingers (Snap-Digit x 1.25), force-limited Cartesian wrists (arm joints not
simulated), dock4.py drones, props, lean yaw, cones, blade stroke and lock joint.
"""
import os
if os.environ.get("HOOK_SYM"):          # experiment: drone B in the same arm pose as A, its props under it running in reverse
    os.environ["DOCK_SYM"] = "1"
import os, sys, json, time
import numpy as np
import mujoco
import scabbard as S
import dock4 as D
import claw_pose as HP
import xlclaw as CL
import cephalo4 as C
HPJ = json.load(open("claw_pose.json")); R_X = HPJ["R_X"]; G_C = HPJ["G_C"]

INIT = json.load(open(os.environ["CLAW_INIT"])) if os.environ.get("CLAW_INIT") else None      # hand-over state from meet5.py
CASE = "v6_" + D.CASE + (("_" + os.environ["CLAW_TAG"]) if os.environ.get("CLAW_TAG") else "") + ("_nograb" if os.environ.get("GRAB_OFF") else "") + ("_norefan" if os.environ.get("REFAN") == "0" else "") + ("_2clasps" if os.environ.get("CLAW_N") == "2" else "")
GRAB = not os.environ.get("GRAB_OFF")
MM = 1e-3
MU_BAR = 0.4
DT = 0.0002; NSUB = int(os.environ.get('GRAB_NSUB', 5)); DTC = DT * NSUB
GAP, STROKE = D.GAP, D.STROKE
YAW_OFF = np.radians(float(os.environ.get("GRAB_YAW", 8.0)))
F_LIM = (6.0, 6.0, 6.0)          # along the wrist body's x (radial), y (tangential), z (axial); claw_pose.py allows 9.6 / 10.8 / 10.3 N at 0.6 x stall
NCL = int(os.environ.get("CLAW_N", 1))
WR = ("A0", "B0") if NCL == 1 else ("A0", "A4", "B0", "B4")
ARMS = (0,) if NCL == 1 else (0, 4)
STOP = [0] if NCL == 1 else [0, 4]
FAST = os.environ.get("FAST", "1") == "1"
INDEX_ERR = float(os.environ.get("INDEX_ERR", 25.0))         # rotor index error at the start (deg)
PRE_EXT = 0.033 if FAST else 0.0                     # blade pre-extension during the reel-in (tips 5 mm short of the socket mouths at the docked gap)
if os.environ.get("REFAN", "1") == "1" and NCL == 1:              # flying arms re-fanned for the stopped prop(s): new masses, COM, inertia, hubs
    import refan as RFN
    import dock_pose as DPO
    _RF = json.load(open("refan_pose.json"))
    _qcl = np.radians(np.array(HPJ["q"][len(HPJ["q"]) // 2]))
    for _dn in "AB":
        _qs = [np.radians(np.array(q)) for q in _RF[_dn]]
        for _a in ARMS:
            _qs[_a] = _qcl
        _m, _com, _I = RFN.drone_mass(_qs)
        setattr(D, "m" + _dn, _m); setattr(D, "com" + _dn, _com); setattr(D, "I" + _dn, _I)
        setattr(D, "hubs" + _dn, np.array([DPO.hub(i, _qs[i])[0] for i in range(8)]))
    QFLY = {_dn: _RF[_dn] for _dn in "AB"}
else:
    QFLY = {"A": [list(np.degrees(D.qA))] * 8, "B": [list(np.degrees(D.qB))] * 8}
U_PRE, HOLD = 0.2, 0.6           # slider travel for the open tulip (roots at 40 deg); servo torque limit once closed
M_WRIST = 0.30
KP_W = float(os.environ.get('GRAB_KP', 800)); KV_W = float(os.environ.get('GRAB_KV', 40)); FS = float(os.environ.get('GRAB_FS', 1.0))


def wrist_frames(arm, sep=0.20):
    """Wrist body pose in its drone's own frame: origin = hub centre of the claw-prop, z = pod axis (toward the partner
    = own down), x radial, y = z cross x."""
    a = np.radians(22.5 + 45 * arm); rh = np.array([np.cos(a), np.sin(a), 0]); th = np.array([-np.sin(a), np.cos(a), 0]); z = np.array([0, 0, 1.0])
    c = R_X * rh + (-sep / 2 + G_C / 2) * z
    return c, np.stack([rh, -th, -z], 1), th


def quat(M):
    q = np.zeros(4); mujoco.mju_mat2Quat(q, M.flatten()); return q


# ---------------------------------------------------------------- v6: the hand IS the arm's own claw-prop on its real arm
# The arm is cephalo4's 8 servo-in-link joints (p-y-p-y-p-y-p-y at s = 50..442 mm; STS3250 root, 7 x STS3215), each a
# position servo limited to its stall torque.  The pod on the spigot is the same F90 + XL claw-prop the drone flies on;
# its rotor turns freely while the fingers close.  No positioner, no extra link: the arm's servos do the steering.
STALL_DEG = float(os.environ.get("SERVO_STALL_DEG", 3.0))      # P-only servo: full stall torque at this position error (est.)
SOFT_KP = float(os.environ.get("SOFT_KP", 0.15)); SOFT_TQ = float(os.environ.get("SOFT_TQ", 0.4))
REEL_KP = float(os.environ.get("REEL_KP", 0.5)); REEL_TQ = float(os.environ.get("REEL_TQ", 0.8))      # arms during the reel-in
CLOSE_T = float(os.environ.get("CLOSE_T", 0.35))
T_CLASP = float(os.environ.get("T_CLASP", 0.6))          # fingers closing before the untwist / reel-in starts (s)
MAX_RETRY = int(os.environ.get("RETRY", 2))              # a missed clasp or seat: open, back off to the stand-off, line up again          # hands close in from the stand-off once lined up (s)     # hand arms after the clasp
M_POD_MOUNT = 0.156 - 0.052                                    # pod 156 g (xl-claw.md) minus the simulated rotor, slider and fingers
QPRIOR = np.radians(np.array(HPJ["q"])); SEPS = np.array(HPJ["seps"])


def q_prior(sep):
    """claw_pose.py's collision-checked clasp pose at this body separation (same in both drones' own frames)."""
    return np.array([np.interp(sep, SEPS[::-1], QPRIOR[::-1, j]) for j in range(8)])


def pod_fk(arm, q):
    segs, (R, p) = C.arm_fk(arm, q)
    return segs, R, p + C.BLADE_OFF * R[:, 0]


def ik(arm, q, p_des, R_des, qp, iters=1, rfix=None, lam=0.02, wrot=0.25, kn=0.03):
    """Damped least squares on the arm's own kinematics (what the arm firmware runs): pod hub to p_des and the pod frame
    (tip frame @ rfix) to R_des, or only the pod axis (tip x) to R_des[:, 2] if rfix is None.  Nullspace pull to qp."""
    lo, hi = C.LIM.T
    for _ in range(iters):
        segs, R, h = pod_fk(arm, q)
        jf = C.joint_frames(segs)
        Jv = np.stack([np.cross(ax, h - c) for c, ax, _ in jf], 1); Jw = np.stack([ax for _, ax, _ in jf], 1)
        if rfix is None:
            ew = np.cross(R[:, 0], R_des[:, 2])
        else:
            Re = R_des @ (R @ rfix).T; ew = 0.5 * np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
        J = np.vstack([Jv, wrot * Jw]); e = np.concatenate([p_des - h, wrot * ew])
        Jp = J.T @ np.linalg.inv(J @ J.T + lam ** 2 * np.eye(6))
        q = np.clip(q + Jp @ e + (np.eye(8) - Jp @ J) @ (kn * (qp - q)), lo + 1e-3, hi - 1e-3)
    return q


def pod_target(arm, cmd):
    """Pod hub and pod frame wanted in the drone's own frame for a wrist command (x, y, z in the nominal pod frame)."""
    p, M, _ = wrist_frames(arm)
    return p + M @ cmd, M


RFIX = {}
for _a in (0, 4):
    _p, _M = pod_target(_a, np.zeros(3))
    _q = ik(_a, q_prior(0.20).copy(), _p, _M, q_prior(0.20), iters=200)
    _, _R, _h = pod_fk(_a, _q)
    RFIX[_a] = _R.T @ _M                       # pod frame on the tip: z = tip x (motor axis), roll as the clasp pose has it
    assert np.linalg.norm(_h - _p) < 1e-4 and abs(RFIX[_a][0, 2] - 1) < 1e-3, (np.linalg.norm(_h - _p), RFIX[_a])


def v2s(x):
    return " ".join(f"{float(a):.6f}" for a in x)


def arm_chain_xml(dn, arm):
    """The hand arm as MuJoCo bodies under the drone: root bracket fixed, 8 hinge joints, links with servo, clutch,
    structure and line masses, tip bay, then the pod (named like the old wrist so the rest of the code is unchanged)."""
    n = f"{dn}{arm}"; R0, p0 = C.arm_base(arm)
    cap = lambda s: float(np.interp(s, [0, 0.2, C.SPIGOT], [0.024, 0.022, 0.017]))
    x = f'<body name="{n}_root" pos="{v2s(p0)}" quat="{v2s(quat(R0))}">'
    s_prev = 0.0; close = "</body>"
    for k in range(C.NJ):
        sa = C.S_J[k]; s_next = C.S_J[k + 1] if k + 1 < C.NJ else C.SPIGOT
        L = s_next - sa; sv = C.SERVO[k]
        m = C.SV[sv][2] + C.M_HINGE_J[k] + (C.M_CLUTCH[sv] if C.CLUTCH_FRAC[k] > 0 else 0) + C.LAM * L + C.M_LINE / 8 + (C.M_TIPBAY if k == C.NJ - 1 else 0)
        ax = "0 1 0" if C.TYP[k] == "p" else "0 0 1"
        lim = np.degrees(C.LIM[k])
        geom = (f'<geom name="{n}_l{k}" class="h{dn}" type="capsule" fromto="0.012 0 0 {L - 0.004:.4f} 0 0" size="{cap(sa + L / 2):.4f}"/>' if k >= 3 else
                f'<geom name="{n}_l{k}" type="capsule" fromto="0.012 0 0 {L - 0.004:.4f} 0 0" size="{cap(sa + L / 2):.4f}" contype="0" conaffinity="0"/>')
        x += (f'<body name="{n}_j{k}" pos="{sa - s_prev:.5f} 0 0"><joint name="{n}_q{k}" axis="{ax}" range="{lim[0]:.1f} {lim[1]:.1f}" damping="0.03" armature="{C.ARMATURE[k]:.4f}"/>'
              f'<inertial pos="{0.45 * L:.4f} 0 0" mass="{m:.4f}" diaginertia="{m * 2e-4:.6f} {m * (L * L / 12 + 2e-4):.6f} {m * (L * L / 12 + 2e-4):.6f}"/>{geom}')
        s_prev = sa; close += "</body>"
    cb, ten, act = CL.claw_xml(f"c{n}", f"h{dn}", rotor_free=True)
    x += (f'<body name="{n}" pos="{C.SPIGOT - s_prev + C.BLADE_OFF:.5f} 0 0" quat="{v2s(quat(RFIX[arm]))}">'
          f'<inertial pos="0 0 -0.022" mass="{M_POD_MOUNT:.4f}" diaginertia="4e-5 4e-5 3e-5"/>'
          f'<body name="c{n}" euler="0 0 {60 + INDEX_ERR if dn == "B" else 0}">{cb}</body></body>')        # rotor indexed by its own motor: 60 deg between the two claws
    act += "".join(f'<position name="{n}_sv{k}" joint="{n}_q{k}" kp="{C.STALL[k] / np.radians(STALL_DEG):.2f}" kv="{0.25 * C.STALL[k] / np.radians(STALL_DEG) ** 0 :.3f}" '
                   f'forcerange="{-C.STALL[k]:.3f} {C.STALL[k]:.3f}" ctrlrange="{C.LIM[k, 0]:.4f} {C.LIM[k, 1]:.4f}"/>' for k in range(C.NJ))
    return x + close, ten, act


def wrist_xml(dn, arm):
    return arm_chain_xml(dn, arm)


def _arm_mass_com():
    """Mass of one simulated hand arm (joints 0-7 + pod + claw) and its COM in the drone frame at the start pose."""
    out = {}
    for a in (0, 4):
        b, t, ac = arm_chain_xml("A", a)
        m = mujoco.MjModel.from_xml_string(f'<mujoco><default><default class="hA"><geom/></default><default class="hB"><geom/></default></default>'
                                           f'<worldbody>{b}</worldbody><tendon>{t}</tendon><actuator>{ac}</actuator></mujoco>')
        d = mujoco.MjData(m)
        for k in range(8):
            d.qpos[m.joint(f"A{a}_q{k}").qposadr[0]] = START_Q[a][k]
        mujoco.mj_forward(m, d)
        r = m.body(f"A{a}_j0").id
        out[a] = (float(m.body_subtreemass[r]), d.subtree_com[r].copy())
    return out[0][0], {a: out[a][1] for a in out}


START_RETRACT = 0.045 if FAST else 0.030
START_Q = {}
for _a in (0, 4):
    _p, _M = pod_target(_a, np.array([0, 0, -START_RETRACT]))
    START_Q[_a] = ik(_a, q_prior(0.20).copy(), _p, _M, q_prior(0.20), iters=200, rfix=RFIX[_a])
ARM_MC = None


def xml():
    def body(name, pos, m, com, I, roles):
        bl = ""
        for k in range(4):
            a = np.pi / 2 * k
            bl += (f'<body name="{name}_bl{k}" pos="{0.07*np.cos(a):.4f} {0.07*np.sin(a):.4f} 0.085"><joint name="{name}_sl{k}" type="slide" axis="0 0 -1" range="0 0.2" damping="20"/>'
                   f'<inertial pos="0 0 0" mass="{D.M_BLADE:.4f}" diaginertia="2.5e-4 2.5e-4 1e-5"/></body>')
        wx = ""; tens = ""; acts = ""
        for arm in roles:
            w, t, a_ = wrist_xml(name, arm); wx += w; tens += t; acts += a_
        return (f'<body name="{name}" pos="{pos[0]} {pos[1]} {pos[2]}"><freejoint name="{name}_free"/>'
                f'<inertial pos="{com[0]:.5f} {com[1]:.5f} {com[2]:.5f}" mass="{m:.4f}" fullinertia="{I[0,0]:.5f} {I[1,1]:.5f} {I[2,2]:.5f} {I[0,1]:.5f} {I[0,2]:.5f} {I[1,2]:.5f}"/>'
                f'<geom name="{name}_pad" type="cylinder" size="0.0475 0.003" pos="0 0 -0.031" contype="16" conaffinity="16" friction="0.8 0.01 0.001" solref="0.004 1"/>'
                f'{bl}{wx}</body>'), tens, acts
    # body mass and COM such that body + the simulated hand arms make the drone's mass and COM (arms at the start pose)
    mh, ch = ARM_MC
    bA, tA, aA = body("A", (0, 0, 1.5), D.mA - NCL * mh, (D.mA * D.comA - sum(mh * ch[a] for a in ARMS)) / (D.mA - NCL * mh), D.IA, ARMS)
    bB, tB, aB = body("B", (0, 0, 1.3), D.mB - NCL * mh, (D.mB * D.comB - sum(mh * ch[a] for a in ARMS)) / (D.mB - NCL * mh), D.IB, ARMS)
    act = "".join(f'<position name="{n}_a{k}" joint="{n}_sl{k}" kp="900" ctrlrange="0 0.2"/>' for n in "AB" for k in range(4))
    act += aA + aB
    cc = 'friction="0.6 0.005 0.0001" solref="0.003 1" solimp="0.95 0.99 0.0005" margin="0.0002"'
    return f'''<mujoco model="claw">
  <option timestep="{DT}" integrator="implicitfast" cone="elliptic" gravity="0 0 -9.81"/>
  <default>
    <default class="hA"><geom contype="1" conaffinity="2" {cc}/></default>
    <default class="hB"><geom contype="2" conaffinity="1" {cc}/></default>
  </default>
  <worldbody>{bA}{bB}</worldbody>
  <tendon>{tA}{tB}</tendon>
  <actuator>{act}</actuator>
</mujoco>'''


def run():
    global ARM_MC
    ARM_MC = _arm_mass_com()
    print(f"hand arm (8 joints + pod + claw): {ARM_MC[0]*1e3:.0f} g each")
    model = mujoco.MjModel.from_xml_string(xml()); data = mujoco.MjData(model)
    bA, bB = model.body("A").id, model.body("B").id
    RX, rotz, quintic, vee = D.RX, D.rotz, D.quintic, D.vee
    mA, mB, comA, comB, IA, IB, hubsA, hubsB, MB = D.mA, D.mB, D.comA, D.comB, D.IA, D.IB, D.hubsA, D.hubsB, D.M_BLADE
    qa = lambda n: model.joint(n).qposadr[0]
    fa, fb = qa("A_free"), qa("B_free")
    RB0 = rotz(np.radians(45) + YAW_OFF) @ RX
    data.qpos[fa:fa + 3] = [0, 0, 1.5]; data.qpos[fa + 3:fa + 7] = [1, 0, 0, 0]
    data.qpos[fb:fb + 3] = [0.02, 0.014, 1.3]; data.qpos[fb + 3:fb + 7] = quat(RB0)
    if INIT is not None:                                   # start where meet5.py handed over (B relative to A, A level at the origin)
        RB0 = rotz(np.radians(45 + INIT["yaw_deg"])) @ RX
        data.qpos[fb:fb + 3] = [INIT["dx"], INIT["dy"], 1.3 + INIT["dz"]]; data.qpos[fb + 3:fb + 7] = quat(RB0)
        data.qvel[model.joint("A_free").dofadr[0]:model.joint("A_free").dofadr[0] + 3] = INIT["vA"]
        data.qvel[model.joint("B_free").dofadr[0]:model.joint("B_free").dofadr[0] + 3] = INIT["vB"]
    aid = lambda n: model.actuator(n).id
    slA = [qa(f"A_sl{k}") for k in range(4)]; slB = [qa(f"B_sl{k}") for k in range(4)]
    wr = {n: dict(body=model.body(n).id, act=[aid(f"{n}_sv{k}") for k in range(8)], q=[qa(f"{n}_q{k}") for k in range(8)]) for n in WR}
    soft_set = False
    qdes = {n: START_Q[int(n[1])].copy() for n in WR}; cmd = {n: np.array([0, 0, -START_RETRACT]) for n in WR}
    claws = {n: CL.Claw(model, f"c{n}") for n in WR}
    PAIRS = (("A0", "B0"),) if NCL == 1 else (("A0", "B0"), ("B4", "A4"))                 # (steering wrist, partner) at each clasp
    cgeom = {n: set(g for g in range(model.ngeom) if model.body(model.geom_bodyid[g]).name.startswith(f"c{n}")) for n in WR}
    def hooked(a, b):                                    # contacts between the two claws of a clasp
        return sum(1 for c in data.contact[:data.ncon] if (c.geom1 in cgeom[a] and c.geom2 in cgeom[b]) or (c.geom1 in cgeom[b] and c.geom2 in cgeom[a]))
    for n in WR:
        claws[n].init(model, data)
    cbn = [b for n in WR for b in claws[n].bodies]; cbod = [model.body(b).id for b in cbn]
    RETRACT = 0.030                      # hubs 87 mm apart before the clasp
    for n in wr:                       # start with every hand drawn back from the mid-plane (arm joints at the IK pose)
        data.qpos[wr[n]["q"]] = qdes[n]; data.ctrl[wr[n]["act"]] = qdes[n]
    mujoco.mj_forward(model, data)
    for n in WR:
        claws[n].set_cables(model, data)
    # nominal place of the partner's hub in each steering wrist's frame (perfect alignment)
    des0 = {}
    for g_, h_ in PAIRS:
        RAn, RBn = np.eye(3), rotz(np.pi / 4) @ RX
        fr = {}
        for n in (g_, h_):
            p_, M_, _ = wrist_frames(int(n[1])); Rn = RAn if n[0] == "A" else RBn
            fr[n] = (Rn @ p_ + (np.zeros(3) if n[0] == "A" else np.array([0, 0, -0.20])), Rn @ M_)
        des0[g_] = fr[g_][1].T @ (fr[h_][0] - fr[g_][0])
    print("partner hub in the steering wrist's frame (mm):", {k: (v * 1e3).round(1).tolist() for k, v in des0.items()})
    TH_W = {n: wrist_frames(int(n[1]))[1].T @ wrist_frames(int(n[1]))[2] for n in WR}      # own tangential direction in the wrist frame
    def composite(b):                       # true inertia of a drone with its wrists and claws, about its reference point, body frame
        Rb = data.xmat[b].reshape(3, 3); c0 = data.xipos[b]; I = np.zeros((3, 3))
        for i in range(model.nbody):
            r = i
            while r != 0 and r != b:
                r = model.body_parentid[r]
            if r != b:
                continue
            Ri = data.ximat[i].reshape(3, 3); dd = data.xipos[i] - c0
            I += Ri @ np.diag(model.body_inertia[i]) @ Ri.T + model.body_mass[i] * ((dd @ dd) * np.eye(3) - np.outer(dd, dd))
        return Rb.T @ I @ Rb
    IA, IB = composite(bA), composite(bB)
    spin = np.array([1, -1] * 4, float)
    cA = D.Ctl(mA + 4 * MB, IA, hubsA - comA, spin, kp=(9.0, 9.0, 9.0), kd=(5.4, 5.4, 5.4))
    cB = D.Ctl(mB + 4 * MB, RX @ IB @ RX.T, (hubsB - comB) @ RX.T, -spin, kp=(float(os.environ.get("KPB", 9.0)),) * 3, kd=(float(os.environ.get("KDB", 5.4)),) * 3)
    RBA = rotz(np.pi / 4) @ RX; pBA = np.array([0, 0, -GAP])
    mP = mA + mB + 8 * MB
    comP = ((mA + 4 * MB) * comA + (mB + 4 * MB) * (RBA @ comB + pBA)) / mP
    par = lambda m, d: m * ((d @ d) * np.eye(3) - np.outer(d, d))
    IP = IA + par(mA + 4 * MB, comA - comP) + RBA @ IB @ RBA.T + par(mB + 4 * MB, RBA @ comB + pBA - comP)
    cP = D.Ctl(mP, IP, np.vstack([hubsA - comP, (hubsB @ RBA.T + pBA) - comP]), np.concatenate([spin, -spin]), kp=(3.0, 3.0, 4.0), kd=(3.2, 3.2, 3.6), kR=50.0, kw=12.0)
    for cc in (cA, cB, cP):
        cc.lean = True
    CEIL_B = D.T_CEIL * (D.T_REV if D.SYM else 1.0)      # HOOK_SYM: drone B's props run in reverse
    cB.hi[:] = CEIL_B; cP.hi[8:] = CEIL_B
    T = np.concatenate([cA.Ti, cB.Ti]); Tc = T.copy(); tz = np.zeros(2); tzc = np.zeros(2)
    # timeline
    if FAST:
        t_reach, t_lower = 0.6, 1.4
        T_twist, T_reel = float(os.environ.get("T_TWIST", 0.4)), float(os.environ.get("T_REEL", 2.2))
        T_EXT = float(os.environ.get("EXT_SCALE", 0.7)) * 2.8 * (STROKE - PRE_EXT) / STROKE           # same blade speed as v4 at scale 1
        t_grip = t_twist = t_reel = t_ext = 1e9               # the claws close when the steering wrist sees the partner's hub lined up (below)
        GATE = dict(xy=float(os.environ.get("GATE_XY", 0.008)), z=0.006, hold=0.05, timeout=4.0)
    else:
        t_reach, t_lower, t_grip = 0.8, 2.3, 3.0
        t_twist, T_twist = t_grip + 1.4, 1.5
        t_reel, T_reel = t_twist + T_twist, 3.6
        t_ext = t_reel + T_reel + 0.7
        T_EXT = 2.8
        GATE = None
    t_end = float(os.environ.get('GRAB_TEND', (t_ext + T_EXT + 0.1 + 0.5 + 3.2) if GATE is None else 15.0 + 9.0 * MAX_RETRY))
    t_ok = None
    BSTEER = bool(os.environ.get("BSTEER")); bsteer = np.zeros(3); bsteer0 = None
    YAWFIX = FAST and not os.environ.get("HOLD_TWIST")      # v5: B's flight controller takes out its own twist before the clasp (cameras)
    STANDOFF = 0.044                                                     # hubs 115 mm apart: the open tulips (roots at 40 deg) clear each other
    if GATE is not None:
        RETRACT = 0.045
    t_gate = 1e9
    gripped = locked = released = aborted = False
    t_back = -1e9; sep_back0 = 0.20; n_retry = 0; events_retry = []; fail = None; t_seat0 = 1e9
    SEAT_WAIT = float(os.environ.get("SEAT_WAIT", 1.0))
    servo0 = None
    t_lock = t_rel = 1e9
    events = {}; rel_lock = None
    K_LIN, K_ROT = 2.0e5, 2.0e3
    C_LIN, C_ROT = 2 * 0.7 * np.sqrt(K_LIN * mA / 2), 2 * 0.7 * np.sqrt(K_ROT * 0.25)
    rng = np.random.default_rng(int(os.environ.get("SEED", 7))); ou = np.zeros((2, 3)); meas = np.zeros(4)
    steer = {g_: np.zeros(3) for g_, _ in PAIRS}; steer0 = None; trim = {g_: 0.0 for g_, _ in PAIRS}; nhook = {g_: 0 for g_, _ in PAIRS}
    grip_ref = {}
    # geoms to draw
    gids = [g for g in range(model.ngeom) if int(model.geom_bodyid[g]) not in (bA, bB) and int(model.geom_type[g]) in (6, 3, 5) and (model.geom_contype[g] > 0 or int(model.geom_type[g]) == 6)       # boxes (segments) and capsules
            and not (int(model.geom_type[g]) == 3 and model.geom_size[g, 0] < 0.004)]                                           # (not the thin pad capsules)
    log = dict(t=[], qpos=[], T=[], phase=[], wrench=[], mis=[], tilt=[], arm_force=[], cable=[], curl=[], prop=[], gpos=[], gmat=[], wpos=[], wmat=[], slip=[], nhook=[], bpos=[], bmat=[], hq=[], hqd=[])
    nctl = int(t_end / DTC); every = int(round(1 / 60 / DTC)); t0 = time.time()
    xf = np.zeros((model.nbody, 6))
    for k in range(nctl):
        t = k * DTC
        pA, pB = data.xpos[bA].copy(), data.xpos[bB].copy()
        RA, RB = data.xmat[bA].reshape(3, 3).copy(), data.xmat[bB].reshape(3, 3).copy()
        cAw, cBw = pA + RA @ comA, pB + RB @ comB          # rigid-body reference points (the soft-mounted wrists would feed their own motion into the flight loops)
        vA6, vB6 = np.zeros(6), np.zeros(6)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, bA, vA6, 0)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, bB, vB6, 0)
        wA, wB = vA6[:3], vB6[:3]
        vAc = vA6[3:] + np.cross(wA, cAw - pA); vBc = vB6[3:] + np.cross(wB, cBw - pB)
        prel = RA.T @ (pB - pA); Rrel = RA.T @ RB @ RBA.T
        e_lat = prel[:2].copy(); sep = -prel[2]; e_ax = prel[2] + GAP
        e_yaw = np.arctan2(Rrel[1, 0], Rrel[0, 0]); e_tilt = np.arccos(np.clip(Rrel[2, 2], -1, 1))
        yawA = np.arctan2(RA[1, 0], RA[0, 0]); RcB = RB @ RX; yawB = np.arctan2(RcB[1, 0], RcB[0, 0])
        ang = {n: claws[n].angles(data) for n in WR}; curl = {n: float(np.mean(ang[n][0]) + np.mean(ang[n][1])) for n in WR}      # root + knuckle fold, mean of 3 fingers
        # the partner's hub in each steering wrist's frame
        rel = {}
        for g, h in PAIRS:
            Rg = data.xmat[wr[g]["body"]].reshape(3, 3)
            rel[g] = Rg.T @ (data.xpos[wr[h]["body"]] - data.xpos[wr[g]["body"]])
        if GATE is not None and t_gate > 1e8 and not aborted and t >= max(t_lower + 0.6, t_back + 1.8):      # close only once the hub is lined up (tip camera), held for 0.1 s
            err = max(np.hypot(*(rel[g] - des0[g])[:2]) for g, _ in PAIRS); ez = max(abs((rel[g] - des0[g])[2] - 2 * STANDOFF) for g, _ in PAIRS)
            t_ok = (t_ok if t_ok is not None else t) if (err < GATE["xy"] and ez < GATE["z"]) else None
            if os.environ.get("DBG") and k % 100 == 0:
                print(f"bsteer {(bsteer*1e3).round(1)}", end=" ")
                print(f"t {t:.2f} err {err*1e3:.1f} ez {ez*1e3:.1f} rel {(rel['A0']*1e3).round(1)} steer {(steer['A0']*1e3).round(1)} lat {(e_lat*1e3).round(1)} yaw {np.degrees(e_yaw):.2f} armF {[round(float(np.linalg.norm(data.actuator_force[wr[n]['act']])),1) for n in WR]}", flush=True)
            if t_ok is not None and t - t_ok >= GATE["hold"]:
                t_gate = t; t_grip = t + CLOSE_T + 0.05; t_twist = t_grip + T_CLASP; t_reel = t_twist + T_twist; t_ext = t_reel + T_reel + 0.4
                events["gate"] = dict(t=round(t, 3), err_xy_mm=round(err * 1e3, 2), err_z_mm=round(ez * 1e3, 2))
            elif t > max(t_lower, t_back + 0.7) + GATE["timeout"]:
                aborted = True; events["abort"] = "claws never lined up"
        # ---------------- references
        phase = "ARMS OUT, PROPS 0 AND 4 STOPPING"; stroke_d = 0.0; wrench = np.zeros(6)
        sep_c = 0.20 if t >= t_back + 1.4 else sep_back0 + (0.20 - sep_back0) * quintic(t, t_back + 0.4, 1.0)[0]
        if t >= t_reach:
            phase = "CLAWS LINE UP"
        if t >= t_lower:
            phase = "CLAWS TOGETHER"
        if 0 < t_back and t < t_back + 1.8:
            phase = "MISSED: OPEN, BACK OFF, TRY AGAIN"
        if t >= t_grip:
            phase = "CLASP: the claws close" if t < t_twist else ("UNTWIST" if t < t_reel else "REEL IN")
        if t >= t_reel:
            s, _, _ = quintic(t, t_reel, T_reel); sep_c = 0.20 + (GAP - 0.20) * s
            if t >= t_reel + T_reel:
                phase = "SEATED ON THE CONES"
        s_off, _, _ = quintic(t, t_reach - 0.6, 0.6) if INIT is None else (1.0, 0, 0); s_on, _, _ = quintic(t, t_rel + 9.9, 0.8)
        pf = 1.0 - s_off + s_on
        for c, ce in ((cA, D.T_CEIL), (cB, CEIL_B)):
            c.hi[STOP] = ce * pf; c.lo[STOP] = min(D.T_MIN, ce * pf)
        cP.hi[STOP] = D.T_CEIL * pf; cP.hi[[8 + s for s in STOP]] = CEIL_B * pf; cP.lo[STOP + [8 + s for s in STOP]] = min(D.T_MIN, D.T_CEIL * pf)
        # ---------------- wrists
        zin, _, _ = quintic(t, t_reach, 1.2)                         # wrists move in from their retracted position
        zreel = (0.20 - sep_c) / 2
        lift = 0.0
        apart = RETRACT * (1 - quintic(t, t_lower, 0.6)[0])            # each wrist drawn back from its clasp position
        if GATE is not None:                                            # stand off with the open claws 60 mm apart until lined up, then close in
            apart = STANDOFF + (RETRACT - STANDOFF) * (1 - quintic(t, t_lower, 0.6)[0])
            if t_gate < 1e8:
                apart = STANDOFF * (1 - quintic(t, t_gate, CLOSE_T)[0])
            elif t_back > 0:
                apart = STANDOFF * quintic(t, t_back + 0.4, 0.8)[0]
        if released:
            apart = RETRACT * quintic(t, t_rel + 0.5, 0.8)[0]
        closed = t >= t_grip + 0.3
        for g, h in PAIRS:
            des = des0[g] + np.array([0, 0, 2 * apart])
            if t_reach - 0.2 <= t < t_twist and not closed and not aborted and not (t_back < t < t_back + 1.8):   # steer onto the partner's hub (tip camera) until the claws close (not while backing off)
                if BSTEER:                                       # v5: drone B moves to line the hubs up; the arms stay put
                    Rg = data.xmat[wr[g]["body"]].reshape(3, 3)
                    ew = Rg @ ((rel[g] - des) * np.array([1, 1, 0])); ew[2] = 0.0
                    bsteer += -2.5 * ew * DTC * (1 if g[0] == "A" else -1)
                    bsteer = np.clip(bsteer, -0.08, 0.08)
                else:
                    steer[g] += float(os.environ.get("STEER_K", 12.0)) * (rel[g] - des) * DTC * (np.array([1, 1, 0]) if NCL == 1 else np.array([1, 1, 0.5]))       # two hands: the wrists also take up the axial gap error
                    steer[g] = np.clip(steer[g], -0.11, 0.11)
            if t >= t_twist:
                if steer0 is None:
                    steer0 = {a: steer[a].copy() for a in steer}
                sc = 1 - quintic(t, t_twist, T_twist)[0]
                if t >= t_twist + T_twist and not locked and not aborted:      # trim the remaining twist from the measured relative yaw
                    trim[g] = float(np.clip(trim[g] - 3.0 * R_X * e_yaw * DTC, -0.03, 0.03))
                steer[g] = steer0[g] * sc + trim[g] * TH_W[g]
                if BSTEER and bsteer0 is None:
                    bsteer0 = bsteer.copy()
            cmd[g] = np.clip(steer[g] + np.array([0, 0, -apart - zreel]), -0.12, 0.12)       # the hands stay at the mid-plane while the bodies close in
            cmd[h] = np.array([0, 0, -apart - zreel])
        if t >= t_grip and not soft_set:   # clasped: the hand arms go compliant (servo P gain and torque limit lowered) so the
            soft_set = True                # two drones' flight controllers line the bodies up without fighting stiff arms
            if servo0 is None:
                servo0 = {a_id: (float(model.actuator_gainprm[a_id, 0]), float(model.actuator_biasprm[a_id, 1]), model.actuator_forcerange[a_id].copy()) for n in WR for a_id in wr[n]["act"]}
            for n in WR:
                for kk, a_id in enumerate(wr[n]["act"]):
                    kp0 = model.actuator_gainprm[a_id, 0]
                    model.actuator_gainprm[a_id, 0] = kp0 * SOFT_KP; model.actuator_biasprm[a_id, 1] = -kp0 * SOFT_KP
                    model.actuator_forcerange[a_id] = [-SOFT_TQ * C.STALL[kk], SOFT_TQ * C.STALL[kk]]
        if soft_set and servo0 is not None and t >= t_reel and (REEL_KP > SOFT_KP or REEL_TQ > SOFT_TQ):   # reel-in: arms stiffen again so they help line the bodies up
            fr_ = float(np.clip((t - t_reel) / (0.5 * T_reel), 0, 1))
            for n in WR:
                for kk, a_id in enumerate(wr[n]["act"]):
                    kp0, b0, fr0 = servo0[a_id]; g_ = SOFT_KP + (REEL_KP - SOFT_KP) * fr_; f_ = SOFT_TQ + (REEL_TQ - SOFT_TQ) * fr_
                    model.actuator_gainprm[a_id, 0] = kp0 * g_; model.actuator_biasprm[a_id, 1] = b0 * g_; model.actuator_forcerange[a_id] = fr0 * f_
        if servo0 is not None and t_back < t < t_back + 1.2 and not soft_set:      # after a miss: servo gain and torque limit back up over 0.6 s
            fr_ = float(np.clip((t - t_back - 0.4) / 0.6, 0, 1))
            for n in WR:
                for kk, a_id in enumerate(wr[n]["act"]):
                    kp0, b0, fr0 = servo0[a_id]; g_ = SOFT_KP + (1 - SOFT_KP) * fr_; f_ = SOFT_TQ + (1 - SOFT_TQ) * fr_
                    model.actuator_gainprm[a_id, 0] = kp0 * g_; model.actuator_biasprm[a_id, 1] = b0 * g_; model.actuator_forcerange[a_id] = fr0 * f_
        if k % 2 == 0:                     # arm firmware: pod pose -> joint targets (500 Hz), the servos do the rest
            for n in WR:
                a_ = int(n[1]); p_, M_ = pod_target(a_, cmd[n])
                qdes[n] = ik(a_, qdes[n], p_, M_, q_prior(float(np.clip(sep_c, GAP, 0.20))), iters=1, rfix=RFIX[a_])
                data.ctrl[wr[n]["act"]] = qdes[n]
        # claws: open tulip while approaching, close at t_grip, hold at 60 % torque, open after the lock
        if not GRAB or aborted:
            u, fr = (U_PRE if t < t_ext else 0.0), 1.0
        elif released:
            u, fr = max(0.0, 1 - (t - t_rel) / 0.4), 1.0
        elif t >= t_grip:
            u, fr = U_PRE + (1 - U_PRE) * min(1.0, (t - t_grip) / 0.6), (1.0 if t < t_grip + 1.0 else HOLD)
        else:
            u, fr = U_PRE * min(1.0, t / 0.4), 1.0
        ten = 100.0 * u
        for n in WR:
            claws[n].cmd(model, data, u, fr)
        if k % 20 == 0:
            nhook = {g: hooked(g, h) for g, h in PAIRS}
        if GRAB and (not gripped) and (not aborted) and abs(t - t_twist) < DTC / 2:
            nhook = {g: hooked(g, h) for g, h in PAIRS}
            events["grip"] = dict(t=t, root_deg={n: np.round(ang[n][0], 0).tolist() for n in WR}, knuckle_deg={n: np.round(ang[n][1], 0).tolist() for n in WR}, contacts=nhook,
                                  partner_in_hand_mm={g: (rel[g] * 1e3).round(1).tolist() for g in rel}, yaw_deg=float(np.degrees(e_yaw)), lat_mm=float(np.linalg.norm(e_lat) * 1e3))
            ok_c = all(np.mean(ang[n][1]) > 50 and np.mean(ang[n][0]) < 80 for n in WR) and min(nhook.values()) >= 3     # an empty fist has its roots at the 85 deg stop
            if ok_c:
                gripped = True; grip_ref = {g: rel[g].copy() for g in rel}
            else:
                fail = "claws did not clasp"
        # ---------------- extend / lock / release
        if t_ext < 1e8 and t_seat0 > t_ext:
            t_seat0 = t_ext
        if abs(t - t_ext) < DTC / 2:
            events["seated"] = dict(t=t, lat_mm=float(np.linalg.norm(e_lat) * 1e3), axial_mm=float(e_ax * 1e3), yaw_deg=float(np.degrees(e_yaw)), tilt_rel_deg=float(np.degrees(e_tilt)))
            if not (np.linalg.norm(e_lat) < 0.002 and abs(e_ax) < 0.0015 and abs(np.degrees(e_yaw)) < 3.0):
                if t - t_seat0 < SEAT_WAIT:          # not yet: keep pushing on the cones a little longer before calling it a miss
                    t_ext += 0.05
                else:
                    fail = "not seated on the cones"
        if t >= t_ext and not aborted:
            s, _, _ = quintic(t, t_ext, T_EXT); stroke_d = PRE_EXT + (STROKE - PRE_EXT) * s
            if not locked:
                phase = "EXTEND"
        elif t >= t_reel and not aborted and PRE_EXT > 0:          # pre-extend while reeling in: tips stay 5 mm short of the socket mouths
            stroke_d = float(np.clip(PRE_EXT - (sep_c - GAP), 0.0, PRE_EXT))
        if (not locked) and (not aborted) and t >= t_ext + T_EXT + 0.1 and min(data.qpos[slA].min(), data.qpos[slB].min()) > STROKE - 0.002:
            ok = np.linalg.norm(e_lat) < 0.0025 and abs(np.degrees(e_yaw)) < 5.0 and abs(e_ax) < 0.003
            events["lock_try"] = dict(t=t, lat_mm=float(np.linalg.norm(e_lat) * 1e3), yaw_deg=float(np.degrees(e_yaw)), axial_mm=float(e_ax * 1e3), ok=bool(ok))
            if ok:
                locked = True; t_lock = t; t_rel = t + 0.5; rel_lock = (prel.copy(), (RA.T @ RB).copy()); events["lock"] = t
                p_pair0 = (cAw * (mA + 4 * MB) + cBw * (mB + 4 * MB)) / mP; yaw_pair0 = yawA
            else:
                fail = "lock check failed"
        if fail is not None:
            if n_retry < MAX_RETRY:      # open the claws, hands back to the stand-off, bodies back to 0.20 m, line up again
                n_retry += 1; events_retry.append(dict(t=round(t, 3), why=fail)); t_back = t; sep_back0 = sep_c
                gripped = False; t_gate = t_grip = t_twist = t_reel = t_ext = 1e9; t_ok = None; steer0 = None; t_seat0 = 1e9
                for g_ in steer:
                    steer[g_][2] = 0.0
                trim = {g_: 0.0 for g_, _ in PAIRS}; grip_ref = {}
                soft_set = False             # stiffness comes back gradually below, once the claws are open
            else:
                aborted = True; events["abort"] = fail
            fail = None
        if locked and (not released) and t >= t_rel:
            released = True; events["release"] = t
        # ---------------- flight control
        if locked:
            phase = "LOCKED" if not released else "CLAWS LET GO"
            pP = (cAw * (mA + 4 * MB) + cBw * (mB + 4 * MB)) / mP; vP = (vAc * (mA + 4 * MB) + vBc * (mB + 4 * MB)) / mP
            p_d = p_pair0.copy(); v_d = np.zeros(3); a_d = np.zeros(3)
            Tc, tilt = cP(pP, vP, RA, wA, p_d, v_d, a_d, yaw_pair0); tzc = np.array([cP.tz, 0.0])
        else:
            if aborted:
                phase = "ABORT"
            TA, tilt = cA(cAw, vAc, RA, wA, np.array([0, 0, 1.5]) + RA @ comA, np.zeros(3), np.zeros(3), 0.0)
            sep_f = sep_c - (0.001 if t >= t_reel + T_reel else 0.0)
            pd_B = pA + RA @ np.array([0, 0, -sep_f]) + meas[:3] * np.array([1, 1, 0])
            if BSTEER:                                           # hub alignment offset; released during the untwist (B turns about the clasp)
                pd_B = pd_B + (bsteer if bsteer0 is None else bsteer0 * (1 - quintic(t, t_twist, T_twist)[0]))
            yaw_d = yawB if (t >= t_grip and GRAB) else yawA + np.pi / 4 + (0.0 if YAWFIX else YAW_OFF) + meas[3]
            push = np.array([0, 0, 6.0 if t <= t_seat0 + 0.05 else 12.0]) if (t >= t_reel + T_reel and not aborted) else np.zeros(3)      # seat not reached yet: push harder
            TB, _ = cB(cBw, vBc, RcB, wB, pd_B + rotz(yawB) @ RX @ comB, vAc, np.zeros(3), yaw_d, extra_F=-push)     # reference for the centre of mass of a LEVEL drone B (its centre of mass is 0.1 m off its plate)
            Tc = np.concatenate([TA, TB]); tzc = np.array([cA.tz, cB.tz])
        for _ in range(NSUB):
            T += (np.clip(Tc, 0, None) - T) * DT / D.TAU_T; tz += (tzc - tz) * DT / 0.10
        # ---------------- external forces (held over the sub-steps)
        xf[:] = 0
        def apply(b, com, hubs_w, axis, Ts, spins):
            tau = sum(np.cross(h - com, axis * f) for h, f in zip(hubs_w, Ts)) + axis * (D.Q_PER_T * (spins * Ts).sum())
            xf[b, :3] += axis * Ts.sum(); xf[b, 3:] += tau + np.cross(com - data.xipos[b], axis * Ts.sum())
        apply(bA, cAw, pA + hubsA @ RA.T, RA[:, 2], T[:8], spin)
        apply(bB, cBw, pB + hubsB @ RB.T, -RB[:, 2], T[8:], -spin)
        xf[bA, 3:] += RA[:, 2] * tz[0]; xf[bB, 3:] += -RB[:, 2] * tz[1]
        if D.ROUGH:
            ou += (-ou / 0.5) * DTC + D.F_TURB * np.sqrt(2 * DTC / 0.5) * rng.standard_normal((2, 3))
            meas += (-meas / 0.2) * DTC + np.array([1e-3, 1e-3, 1e-3, np.radians(0.3)]) * np.sqrt(2 * DTC / 0.2) * rng.standard_normal(4)
            xf[bA, :3] += ou[0]; xf[bB, :3] += ou[1]
        if (not locked) and (not aborted) and abs(e_ax) < S.CONE_H * 1e-3 and np.linalg.norm(e_lat) < S.CONE_CAPTURE * 1e-3 and t > t_reel:
            vrel = RA.T @ (vB6[3:] - vA6[3:])
            f = RA @ np.array([-5000.0 * e_lat[0] - 60 * vrel[0], -5000.0 * e_lat[1] - 60 * vrel[1], 0])
            xf[bB, :3] += f; xf[bB, 3:] += np.cross(pB - data.xipos[bB], f); xf[bA, :3] -= f; xf[bA, 3:] -= np.cross(pB - data.xipos[bA], f)
            tq = RA[:, 2] * (-6.0 * e_yaw - 0.3 * ((wB - wA) @ RA[:, 2])); xf[bB, 3:] += tq; xf[bA, 3:] -= tq
        if locked:
            pj = pA + RA @ np.array([0, 0, -GAP / 2])
            dp = RA.T @ (pB - pA) - rel_lock[0]
            Rerr = rel_lock[1].T @ (RA.T @ RB); th = 0.5 * vee(Rerr - Rerr.T)
            vj = (vB6[3:] + np.cross(wB, pj - pB)) - (vA6[3:] + np.cross(wA, pj - pA))
            F = RA @ (-K_LIN * dp) - C_LIN * vj; M = RA @ (rel_lock[1] @ (-K_ROT * th)) - C_ROT * (wB - wA)
            xf[bB, :3] += F; xf[bB, 3:] += M + np.cross(pj - data.xipos[bB], F); xf[bA, :3] -= F; xf[bA, 3:] -= M + np.cross(pj - data.xipos[bA], F)
            wrench = np.concatenate([RA.T @ F, RA.T @ M])
        data.xfrc_applied[:] = xf; data.qfrc_applied[:] = 0
        data.ctrl[[aid(f"A_a{j}") for j in range(4)] + [aid(f"B_a{j}") for j in range(4)]] = stroke_d
        for _ in range(NSUB):
            for n in WR:
                claws[n].tape(data)
            mujoco.mj_step(model, data)
        if k % every == 0:
            af = [float(np.max(np.abs(data.actuator_force[wr[n]["act"]]) / C.STALL)) for n in WR]        # worst servo, fraction of stall
            slip = [float(np.linalg.norm(rel[g] - grip_ref[g]) * 1e3) if g in grip_ref and not released else 0.0 for g, _ in PAIRS]
            log["t"].append(t); log["qpos"].append(np.concatenate([data.qpos[fa:fa + 7], data.qpos[slA], data.qpos[fb:fb + 7], data.qpos[slB]])); log["T"].append(T.copy())
            log["phase"].append(phase); log["wrench"].append(wrench); log["mis"].append([e_lat[0], e_lat[1], e_ax, e_yaw, e_tilt]); log["tilt"].append(tilt)
            log["arm_force"].append(af); log["cable"].append(ten); log["curl"].append([curl[n] for n in WR]); log["prop"].append(pf); log["slip"].append(slip)
            log["gpos"].append(data.geom_xpos[gids].copy()); log["gmat"].append(data.geom_xmat[gids].copy())
            log["wpos"].append(np.array([data.xpos[wr[n]["body"]] for n in WR])); log["wmat"].append(np.array([data.xmat[wr[n]["body"]] for n in WR])); log["nhook"].append([nhook[g] for g, _ in PAIRS])
            log["bpos"].append(data.xpos[cbod].copy()); log["bmat"].append(data.xmat[cbod].copy())
            log["hq"].append(np.array([data.qpos[wr[n]["q"]] for n in WR])); log["hqd"].append(np.array([qdes[n] for n in WR]))
        if not np.isfinite(data.qpos).all():
            print("diverged at", t); break
    events["retries"] = events_retry
    print(f"sim {t_end:.1f} s in {time.time()-t0:.0f} s wall")
    o = {kk: np.array(v) for kk, v in log.items()}
    o["gtype"] = model.geom_type[gids].copy(); o["gsize"] = model.geom_size[gids].copy(); o["gbody"] = np.array([model.body(model.geom_bodyid[g]).name for g in gids]); o["bname"] = np.array(cbn)
    np.savez_compressed(f"claw6_{CASE}.npz", **o)
    summarize(o, events)


def summarize(o, events):
    t, ph, mis, T = o["t"], o["phase"], o["mis"], o["T"]
    res = dict(case=CASE, T_ceiling=D.T_CEIL, events=events, phases={})
    for name in dict.fromkeys(ph):
        m = ph == name
        res["phases"][name] = dict(t0=float(t[m][0]), t1=float(t[m][-1]), lat_mm=float(np.hypot(mis[m, 0], mis[m, 1]).max() * 1e3), yaw_deg=float(np.abs(np.degrees(mis[m, 3])).max()),
                                   tilt_rel_deg=float(np.degrees(mis[m, 4]).max()), body_tilt_deg=float(o["tilt"][m].max()), T_frac=float(max(T[m][:, :8].max() / D.T_CEIL, T[m][:, 8:].max() / (D.T_CEIL * (D.T_REV if D.SYM else 1.0)))),
                                   arm_force=float(o["arm_force"][m].max()), curl_min=float(o["curl"][m].min()), curl_max=float(o["curl"][m].max()), slip_mm=float(o["slip"][m].max()))
    t_rel = events.get("release", t[-1])
    res["reduced_prop_s"] = float(((o["prop"] < 0.5) & (t < t_rel)).sum() / 60.0)
    json.dump(res, open(f"claw6_{CASE}.json", "w"), indent=1)
    print("events:", json.dumps(events, default=float)[:1200])
    print(f"{'phase':36s} {'t':>11s} {'lat mm':>7s} {'yaw':>6s} {'rel tilt':>8s} {'tilt':>5s} {'%ceil':>5s} {'servo':>6s} {'curl deg':>11s} {'slip mm':>7s}")
    for kk, v in res["phases"].items():
        print(f"{kk:36s} {v['t0']:5.1f}-{v['t1']:5.1f} {v['lat_mm']:7.2f} {v['yaw_deg']:6.2f} {v['tilt_rel_deg']:8.2f} {v['body_tilt_deg']:5.1f} {100*v['T_frac']:5.0f} {100*v['arm_force']:5.0f}% {v['curl_min']:5.0f}-{v['curl_max']:4.0f} {v['slip_mm']:7.1f}")
    print(f"props stopped for the clasp until the claws open: {res['reduced_prop_s']:.1f} s; peak thrust {max(v['T_frac'] for v in res['phases'].values())*100:.0f} % of ceiling")


if __name__ == "__main__":
    run()
