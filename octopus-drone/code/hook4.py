"""Hand-to-hand docking grab with the EXISTING hands (MuJoCo), v3: no grip section added to the arm.

python3 hook4.py [base|rough|rough3|pess]  ->  hook4_<case>.npz / .json        (GRAB_OFF=1: tentacles never pull)

  * flight poses as in dock_pose.json (drone B inverted, tips turned over so its props push up).  HOOK_SYM=1 tries the
    up/down symmetric layout instead: B in A's pose, props under it running in reverse (ceiling DOCK_TREV x forward).
  * each drone has two wrist bodies (arms 0 and 4), each with the real hand outline from hands.py: tip section of the
    arm, pod, winch carrier and the fh4 fiddlehead tentacle (fiddlehead.py is the source of truth for it).
  * at each clasp the two tentacles cross at right angles, pad faces together, 25 mm from each root.  All four cables
    pull to 100 N: each tentacle curls around the other's root section.  The only things joining the drones before the
    blades lock are tentacle-tentacle and tentacle-carrier contacts (friction 0.9) and the hub pads.
Still a simple law: each ARM is a force-limited Cartesian positioner for its wrist (3 slides, 800 N/m, limits from
hook_pose.py); the wrist's weight is an internal force pair.  Arm joints are not simulated.  One wrist per clasp steers
onto the partner's hand from its measured position (real robot: tip camera).  Drones, props, lean yaw, cones, blade
stroke and lock joint as in dock4.py.
"""
import os
if os.environ.get("HOOK_SYM"):          # experiment: drone B in the same arm pose as A, its props under it running in reverse
    os.environ["DOCK_SYM"] = "1"
import os, sys, json, time
import numpy as np
import mujoco
import scabbard as S
import dock4 as D
import hook_pose as HP
HPJ = json.load(open("hook_pose.json")); R_X = HPJ["R_X"]

CASE = D.CASE + ("_nograb" if os.environ.get("GRAB_OFF") else "")
GRAB = not os.environ.get("GRAB_OFF")
MM = 1e-3
FH = dict(L=230.0, N=20, h0=17.0, d0=28.0, taper=0.22, theta_max=36.0, mu=0.9, tension=100.0, k0=0.004, k_exp=0.0, preload=0.035,
          rho=1150.0, fill=0.55)
MU_BAR = 0.4
DT = 0.0002; NSUB = int(os.environ.get('GRAB_NSUB', 5)); DTC = DT * NSUB
GAP, STROKE = D.GAP, D.STROKE
YAW_OFF = np.radians(float(os.environ.get("GRAB_YAW", 8.0)))
F_LIM = (6.0, 6.0, 3.0)          # along the wrist body's x, y (level, 45 deg to radial) and z (axial); hook_pose.py allows 10.6 / 9.7 / 3.3 N radial / tangential / axial
WR = ("A0", "A4", "B0", "B4"); PADZ = 0.019
SGN = float(os.environ.get("HOOK_SGN", HP.SGN))
M_WRIST = 0.30
KP_W = float(os.environ.get('GRAB_KP', 800)); KV_W = float(os.environ.get('GRAB_KV', 40)); FS = float(os.environ.get('GRAB_FS', 1.0))


def fh_geometry():
    q = FH["taper"] ** (1.0 / (FH["N"] - 1)); l0 = FH["L"] * (1 - q) / (1 - q ** FH["N"])
    segs, s = [], 0.0
    for i in range(FH["N"]):
        f = q ** i; k = FH["k0"] * f ** FH["k_exp"]
        segs.append(dict(s=s, l=l0 * f, h=FH["h0"] * f, d=FH["d0"] * f, k=k, ref=np.degrees(-FH["preload"] / k)))
        s += l0 * f
    return segs


SEGS = fh_geometry()
H_AT = float(np.interp(25.0, [g["s"] for g in SEGS], [g["h"] for g in SEGS])) * MM


def tentacle_xml(name, cls="tent"):
    th = FH["theta_max"]; xml = ""; sites = []; close = ""
    for i, g in enumerate(SEGS):
        l, h, d = g["l"], g["h"], g["d"]
        m = FH["rho"] * FH["fill"] * l * h * d * 1e-9
        e = (h - 1.0) * np.tan(np.radians(th / 2))
        pos = "0 0 0" if i == 0 else f"{SEGS[i - 1]['l'] * MM} 0 0"
        joint = "" if i == 0 else (f'<joint name="{name}j{i}" type="hinge" axis="0 1 0" range="0 {th}" limited="true" stiffness="{g["k"]}" springref="{g["ref"]:.4g}" '
                                   f'damping="{2e-4 * (g["h"] / FH["h0"]) ** 3:.3g}" armature="1e-7" solreflimit="0.002 1"/>')
        xml += (f'<body name="{name}{i}" pos="{pos}">{joint}'
                f'<inertial pos="{l / 2 * MM} 0 {-h / 2 * MM}" mass="{m:.5g}" diaginertia="{m * h * h * 1e-6 / 6:.3g} {m * l * l * 1e-6 / 6:.3g} {m * l * l * 1e-6 / 6:.3g}"/>'
                f'<geom name="{name}g{i}" class="{cls}" type="box" pos="{l / 2 * MM} 0 {-h / 2 * MM}" size="{l * 0.42 * MM} {d / 2 * MM} {h / 2 * MM}"/>'
                f'<geom class="{cls}" type="capsule" fromto="{l * 0.1 * MM} {-d * 0.35 * MM} {-h * MM} {l * 0.9 * MM} {-d * 0.35 * MM} {-h * MM}" size="{max(0.6, h * 0.12) * MM}"/>'
                f'<geom class="{cls}" type="capsule" fromto="{l * 0.1 * MM} {d * 0.35 * MM} {-h * MM} {l * 0.9 * MM} {d * 0.35 * MM} {-h * MM}" size="{max(0.6, h * 0.12) * MM}"/>'
                f'<site name="{name}c{i}a" pos="{min(e, 0.45 * l) * MM} 0 {-(h - 1.0) * MM}"/><site name="{name}c{i}b" pos="{max(l - e, 0.55 * l) * MM} 0 {-(h - 1.0) * MM}"/>')
        sites += [f"{name}c{i}a", f"{name}c{i}b"]; close += "</body>"
    ten = f'<spatial name="{name}cable" width="0.0005">' + "".join(f'<site site="{s}"/>' for s in ["anchor_" + name] + sites) + "</spatial>"
    return xml + close, ten


def wrist_frames(arm, sep=0.20):
    """Wrist body pose in its drone's own frame: origin = tentacle root (front edge, backbone face), x back along the tip
    section (the way the tentacle runs), z toward the arm axis (own up), y = z cross x."""
    a = np.radians(22.5 + 45 * arm); rh = np.array([np.cos(a), np.sin(a), 0]); th = np.array([-np.sin(a), np.cos(a), 0]); z = np.array([0, 0, 1.0])
    d = (rh + SGN * th) / np.sqrt(2)
    c = R_X * rh + (-sep / 2 + HP.ZOFF) * z
    xt = -d; yt = np.cross(z, xt)
    return c + 0.025 * d - HP.Z_BACK * z, np.stack([xt, yt, z], 1), th


def quat(M):
    q = np.zeros(4); mujoco.mju_mat2Quat(q, M.flatten()); return q


def wrist_xml(dn, arm):
    p, M, _ = wrist_frames(arm); q = quat(M); n = f"{dn}{arm}"
    j = "".join(f'<joint name="{n}_s{k}" type="slide" axis="{ax}" range="-0.12 0.12" damping="4"/>' for k, ax in enumerate(("1 0 0", "0 1 0", "0 0 1")))
    xs = -(0.478 - HP.S_ROOT)                                 # spigot (arm tip) in this frame
    txml, ten = tentacle_xml(f"t{n}", f"t{dn}")
    body = (f'<body name="{n}" pos="{p[0]:.5f} {p[1]:.5f} {p[2]:.5f}" quat="{q[0]:.6f} {q[1]:.6f} {q[2]:.6f} {q[3]:.6f}">{j}'
            f'<inertial pos="-0.02 0 0.02" mass="{M_WRIST}" diaginertia="3e-4 3e-4 3e-4"/>'
            f'<geom name="{n}_link" class="h{dn}" type="capsule" fromto="{xs:.4f} 0 {HP.Z_BACK} 0.110 0 {HP.Z_BACK}" size="0.018"/>'     # tip section of the arm (j7 .. tip bay)
            f'<geom name="{n}_pod" class="h{dn}" type="capsule" fromto="{xs - 0.060:.4f} 0 {HP.Z_BACK} {xs - 0.012:.4f} 0 {HP.Z_BACK}" size="0.019"/>'
            f'<geom name="{n}_car" class="h{dn}" type="box" pos="-0.0277 0.011 0.0015" size="0.0275 0.032 0.0265"/>'                    # winch carrier + servo (hands.py: x -55..0, y -21..+43, z -25..+28)
            f'<site name="anchor_t{n}" pos="-0.004 0 {-(FH["h0"] - 1.0) * MM}"/>{txml}</body>')
    return body, ten


def xml():
    def body(name, pos, m, com, I, roles):
        bl = ""
        for k in range(4):
            a = np.pi / 2 * k
            bl += (f'<body name="{name}_bl{k}" pos="{0.07*np.cos(a):.4f} {0.07*np.sin(a):.4f} 0.085"><joint name="{name}_sl{k}" type="slide" axis="0 0 -1" range="0 0.2" damping="20"/>'
                   f'<inertial pos="0 0 0" mass="{D.M_BLADE:.4f}" diaginertia="2.5e-4 2.5e-4 1e-5"/></body>')
        wx = ""; tens = ""
        for arm in roles:
            w, t = wrist_xml(name, arm); wx += w; tens += t
        return (f'<body name="{name}" pos="{pos[0]} {pos[1]} {pos[2]}"><freejoint name="{name}_free"/>'
                f'<inertial pos="{com[0]:.5f} {com[1]:.5f} {com[2]:.5f}" mass="{m:.4f}" fullinertia="{I[0,0]:.5f} {I[1,1]:.5f} {I[2,2]:.5f} {I[0,1]:.5f} {I[0,2]:.5f} {I[1,2]:.5f}"/>'
                f'<geom name="{name}_pad" type="cylinder" size="0.0475 0.003" pos="0 0 -0.031" contype="16" conaffinity="16" friction="0.8 0.01 0.001" solref="0.004 1"/>'
                f'{bl}{wx}</body>'), tens
    m_t = sum(FH["rho"] * FH["fill"] * g["l"] * g["h"] * g["d"] * 1e-9 for g in SEGS)
    bA, tA = body("A", (0, 0, 1.5), D.mA - 2 * M_WRIST - 2 * m_t, D.comA, D.IA, (0, 4))
    bB, tB = body("B", (0, 0, 1.3), D.mB - 2 * M_WRIST - 2 * m_t, D.comB, D.IB, (0, 4))
    act = "".join(f'<position name="{n}_a{k}" joint="{n}_sl{k}" kp="900" ctrlrange="0 0.2"/>' for n in "AB" for k in range(4))
    for n in WR:
        for k in range(3):
            act += f'<position name="{n}_p{k}" joint="{n}_s{k}" kp="{KP_W}" kv="{KV_W}" forcerange="{-F_LIM[k]*FS} {F_LIM[k]*FS}" ctrlrange="-0.12 0.12"/>'
        act += f'<motor name="{n}_pull" tendon="t{n}cable" gear="-1" ctrlrange="0 {FH["tension"]}" ctrllimited="true"/>'
    cc = 'solref="0.003 1" solimp="0.95 0.99 0.0005"'
    return f'''<mujoco model="hook">
  <option timestep="{DT}" integrator="implicitfast" cone="elliptic" gravity="0 0 -9.81"/>
  <default>
    <default class="tA"><geom contype="1" conaffinity="10" friction="{FH['mu']} 0.005 0.0001" {cc} priority="1"/></default>
    <default class="tB"><geom contype="2" conaffinity="5" friction="{FH['mu']} 0.005 0.0001" {cc} priority="1"/></default>
    <default class="hA"><geom contype="4" conaffinity="10" friction="{MU_BAR} 0.005 0.0001" {cc}/></default>
    <default class="hB"><geom contype="8" conaffinity="5" friction="{MU_BAR} 0.005 0.0001" {cc}/></default>
  </default>
  <worldbody>{bA}{bB}</worldbody>
  <tendon>{tA}{tB}</tendon>
  <actuator>{act}</actuator>
</mujoco>'''


def run():
    model = mujoco.MjModel.from_xml_string(xml()); data = mujoco.MjData(model)
    bA, bB = model.body("A").id, model.body("B").id
    RX, rotz, quintic, vee = D.RX, D.rotz, D.quintic, D.vee
    mA, mB, comA, comB, IA, IB, hubsA, hubsB, MB = D.mA, D.mB, D.comA, D.comB, D.IA, D.IB, D.hubsA, D.hubsB, D.M_BLADE
    qa = lambda n: model.joint(n).qposadr[0]
    fa, fb = qa("A_free"), qa("B_free")
    RB0 = rotz(np.radians(45) + YAW_OFF) @ RX
    data.qpos[fa:fa + 3] = [0, 0, 1.5]; data.qpos[fa + 3:fa + 7] = [1, 0, 0, 0]
    data.qpos[fb:fb + 3] = [0.02, 0.014, 1.3]; data.qpos[fb + 3:fb + 7] = quat(RB0)
    aid = lambda n: model.actuator(n).id
    slA = [qa(f"A_sl{k}") for k in range(4)]; slB = [qa(f"B_sl{k}") for k in range(4)]
    wr = {n: dict(body=model.body(n).id, act=[aid(f"{n}_p{k}") for k in range(3)], q=[qa(f"{n}_s{k}") for k in range(3)]) for n in WR}
    pull = {n: aid(f"{n}_pull") for n in WR}
    curl_q = {n: [qa(f"t{n}j{i}") for i in range(1, FH["N"])] for n in WR}
    PAIRS = (("A0", "B0"), ("B4", "A4"))                 # (steering wrist, partner) at each clasp
    tgeom = {n: set(g for g in range(model.ngeom) if model.body(model.geom_bodyid[g]).name.startswith(f"t{n}")) for n in WR}
    def hooked(a, b):                                    # contacts between the two tentacles of a clasp
        return sum(1 for c in data.contact[:data.ncon] if (c.geom1 in tgeom[a] and c.geom2 in tgeom[b]) or (c.geom1 in tgeom[b] and c.geom2 in tgeom[a]))
    RETRACT = 0.045
    for n in wr:                       # start with every wrist drawn back from the mid-plane
        data.qpos[wr[n]["q"][2]] = RETRACT; data.ctrl[wr[n]["act"][2]] = RETRACT
    mujoco.mj_forward(model, data)
    # nominal place of the partner's tentacle root in each steering wrist's frame (perfect alignment)
    des0 = {}
    for g_, h_ in PAIRS:
        RAn, RBn = np.eye(3), rotz(np.pi / 4) @ RX
        fr = {}
        for n in (g_, h_):
            p_, M_, _ = wrist_frames(int(n[1])); Rn = RAn if n[0] == "A" else RBn
            fr[n] = (Rn @ p_ + (np.zeros(3) if n[0] == "A" else np.array([0, 0, -0.20])), Rn @ M_)
        des0[g_] = fr[g_][1].T @ (fr[h_][0] - fr[g_][0])
    print("partner root in the steering wrist's frame (mm):", {k: (v * 1e3).round(1).tolist() for k, v in des0.items()})
    TH_W = {n: wrist_frames(int(n[1]))[1].T @ wrist_frames(int(n[1]))[2] for n in WR}      # own tangential direction in the wrist frame
    def composite(b):                       # true inertia of a drone with its wrists and tentacle, about its reference point, body frame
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
    t_reach, t_lower, t_grip = 0.8, 2.3, 3.0          # the sim starts with the four arms already out (wrists drawn back 45 mm)
    t_twist, T_twist = t_grip + 1.4, 1.5
    t_reel, T_reel = t_twist + T_twist, 3.6
    t_ext = t_reel + T_reel + 0.7
    t_end = float(os.environ.get('GRAB_TEND', t_ext + 2.9 + 0.5 + 3.2))
    gripped = locked = released = aborted = False
    t_lock = t_rel = 1e9
    events = {}; rel_lock = None
    K_LIN, K_ROT = 2.0e5, 2.0e3
    C_LIN, C_ROT = 2 * 0.7 * np.sqrt(K_LIN * mA / 2), 2 * 0.7 * np.sqrt(K_ROT * 0.25)
    rng = np.random.default_rng(7); ou = np.zeros((2, 3)); meas = np.zeros(4)
    steer = {g_: np.zeros(3) for g_, _ in PAIRS}; steer0 = None; trim = {g_: 0.0 for g_, _ in PAIRS}; nhook = {g_: 0 for g_, _ in PAIRS}
    grip_ref = {}
    # geoms to draw
    gids = [g for g in range(model.ngeom) if int(model.geom_bodyid[g]) not in (bA, bB) and int(model.geom_type[g]) in (6, 3)       # boxes (segments) and capsules
            and not (int(model.geom_type[g]) == 3 and model.geom_size[g, 0] < 0.004)]                                           # (not the thin pad capsules)
    log = dict(t=[], qpos=[], T=[], phase=[], wrench=[], mis=[], tilt=[], arm_force=[], cable=[], curl=[], prop=[], gpos=[], gmat=[], wpos=[], wmat=[], slip=[], nhook=[])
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
        curl = {n: float(np.degrees(sum(data.qpos[a] for a in curl_q[n]))) for n in WR}
        # the partner's tentacle root in each steering wrist's frame
        rel = {}
        for g, h in PAIRS:
            Rg = data.xmat[wr[g]["body"]].reshape(3, 3)
            rel[g] = Rg.T @ (data.xpos[wr[h]["body"]] - data.xpos[wr[g]["body"]])
        # ---------------- references
        phase = "ARMS OUT, PROPS 0 AND 4 STOPPING"; stroke_d = 0.0; wrench = np.zeros(6)
        sep_c = 0.20
        if t >= t_reach:
            phase = "HANDS CROSS"
        if t >= t_lower:
            phase = "HANDS TOGETHER"
        if t >= t_grip:
            phase = "HOOK: cables to 100 N" if t < t_twist else ("UNTWIST" if t < t_reel else "REEL IN")
        if t >= t_reel:
            s, _, _ = quintic(t, t_reel, T_reel); sep_c = 0.20 + (GAP - 0.20) * s
            if t >= t_reel + T_reel:
                phase = "SEATED ON THE CONES"
        s_off, _, _ = quintic(t, t_reach - 0.6, 0.6); s_on, _, _ = quintic(t, t_rel + 9.9, 0.8)
        pf = 1.0 - s_off + s_on
        for c, ce in ((cA, D.T_CEIL), (cB, CEIL_B)):
            c.hi[[0, 4]] = ce * pf; c.lo[[0, 4]] = min(D.T_MIN, ce * pf)
        cP.hi[[0, 4]] = D.T_CEIL * pf; cP.hi[[8, 12]] = CEIL_B * pf; cP.lo[[0, 4, 8, 12]] = min(D.T_MIN, D.T_CEIL * pf)
        # ---------------- wrists
        zin, _, _ = quintic(t, t_reach, 1.2)                         # wrists move in from their retracted position
        zreel = (0.20 - sep_c) / 2
        lift = 0.030 * (1 - quintic(t, t_lower, 0.6)[0])
        if released:
            lift = 0.030 * quintic(t, t_rel + 0.7, 0.8)[0]
        for g, h in PAIRS:
            des = des0[g] - np.array([0, 0, lift])
            if t_reach + 0.6 <= t < t_twist and nhook[g] < 2 and not aborted:   # steer onto the partner's hand (tip camera) until the tentacles have each other
                steer[g] += 12.0 * (rel[g] - des) * DTC * np.array([1, 1, 0])
                steer[g] = np.clip(steer[g], -0.11, 0.11)
            if t >= t_twist:
                if steer0 is None:
                    steer0 = {a: steer[a].copy() for a in steer}
                sc = 1 - quintic(t, t_twist, T_twist)[0]
                if t >= t_twist + T_twist and not locked and not aborted:      # trim the remaining twist from the measured relative yaw
                    trim[g] = float(np.clip(trim[g] - 3.0 * R_X * e_yaw * DTC, -0.03, 0.03))
                steer[g] = steer0[g] * sc + trim[g] * TH_W[g]
            tgt = steer[g] + np.array([0, 0, RETRACT * (1 - zin) + zreel + lift])
            data.ctrl[wr[g]["act"]] = np.clip(tgt, -0.12, 0.12)
            data.ctrl[wr[h]["act"]] = [0, 0, RETRACT * (1 - zin) + zreel]
        # cables
        if GRAB and t >= t_grip and not released and not aborted:
            ten = FH["tension"] * min(1.0, (t - t_grip) / 1.0)
        elif GRAB and released:
            ten = FH["tension"] * max(0.0, 1 - (t - t_rel) / 0.4)
        else:
            ten = 0.0
        for n in WR:
            data.ctrl[pull[n]] = ten
        if k % 20 == 0:
            nhook = {g: hooked(g, h) for g, h in PAIRS}
        if GRAB and (not gripped) and (not aborted) and abs(t - t_twist) < DTC / 2:
            nhook = {g: hooked(g, h) for g, h in PAIRS}
            events["grip"] = dict(t=t, curl_deg=curl, contacts=nhook, partner_in_hand_mm={g: (rel[g] * 1e3).round(1).tolist() for g in rel}, yaw_deg=float(np.degrees(e_yaw)), lat_mm=float(np.linalg.norm(e_lat) * 1e3))
            if min(nhook.values()) >= 2 and 300.0 < min(curl.values()) and max(curl.values()) < 665.0:      # every tentacle is wrapped round something (an empty coil is 678 deg) and touches its partner
                gripped = True; grip_ref = {g: rel[g].copy() for g in rel}
            else:
                aborted = True; events["abort"] = "tentacles did not hook"
        # ---------------- extend / lock / release
        if abs(t - t_ext) < DTC / 2:
            events["seated"] = dict(t=t, lat_mm=float(np.linalg.norm(e_lat) * 1e3), axial_mm=float(e_ax * 1e3), yaw_deg=float(np.degrees(e_yaw)), tilt_rel_deg=float(np.degrees(e_tilt)))
            if not (np.linalg.norm(e_lat) < 0.002 and abs(e_ax) < 0.0015 and abs(np.degrees(e_yaw)) < 3.0):
                aborted = True; events["abort"] = "not seated on the cones"
        if t >= t_ext and not aborted:
            s, _, _ = quintic(t, t_ext, 2.8); stroke_d = STROKE * s
            if not locked:
                phase = "EXTEND"
        if (not locked) and (not aborted) and t >= t_ext + 2.9 and min(data.qpos[slA].min(), data.qpos[slB].min()) > STROKE - 0.002:
            ok = np.linalg.norm(e_lat) < 0.0025 and abs(np.degrees(e_yaw)) < 5.0 and abs(e_ax) < 0.003
            events["lock_try"] = dict(t=t, lat_mm=float(np.linalg.norm(e_lat) * 1e3), yaw_deg=float(np.degrees(e_yaw)), axial_mm=float(e_ax * 1e3), ok=bool(ok))
            if ok:
                locked = True; t_lock = t; t_rel = t + 0.5; rel_lock = (prel.copy(), (RA.T @ RB).copy()); events["lock"] = t
                p_pair0 = (cAw * (mA + 4 * MB) + cBw * (mB + 4 * MB)) / mP; yaw_pair0 = yawA
            else:
                aborted = True
        if locked and (not released) and t >= t_rel:
            released = True; events["release"] = t
        # ---------------- flight control
        if locked:
            phase = "LOCKED" if not released else "HANDS LET GO"
            pP = (cAw * (mA + 4 * MB) + cBw * (mB + 4 * MB)) / mP; vP = (vAc * (mA + 4 * MB) + vBc * (mB + 4 * MB)) / mP
            p_d = p_pair0.copy(); v_d = np.zeros(3); a_d = np.zeros(3)
            Tc, tilt = cP(pP, vP, RA, wA, p_d, v_d, a_d, yaw_pair0); tzc = np.array([cP.tz, 0.0])
        else:
            if aborted:
                phase = "ABORT"
            TA, tilt = cA(cAw, vAc, RA, wA, np.array([0, 0, 1.5]) + RA @ comA, np.zeros(3), np.zeros(3), 0.0)
            sep_f = sep_c - (0.001 if t >= t_reel + T_reel else 0.0)
            pd_B = pA + RA @ np.array([0, 0, -sep_f]) + meas[:3] * np.array([1, 1, 0])
            yaw_d = yawB if (t >= t_grip and GRAB) else yawA + np.pi / 4 + YAW_OFF + meas[3]
            push = np.array([0, 0, 6.0]) if (t >= t_reel + T_reel and not aborted) else np.zeros(3)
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
        for n, b in (("A0", bA), ("A4", bA), ("B0", bB), ("B4", bB)):       # the arm carries its wrist: weight up on the wrist, the same force down on the drone at that point
            wb = wr[n]["body"]; Fw = np.array([0, 0, M_WRIST * 9.81])
            xf[wb, :3] += Fw; xf[b, :3] -= Fw; xf[b, 3:] -= np.cross(data.xipos[wb] - data.xipos[b], Fw)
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
        data.xfrc_applied[:] = xf
        data.ctrl[[aid(f"A_a{j}") for j in range(4)] + [aid(f"B_a{j}") for j in range(4)]] = stroke_d
        for _ in range(NSUB):
            mujoco.mj_step(model, data)
        if k % every == 0:
            af = [float(np.linalg.norm(data.actuator_force[wr[n]["act"]])) for n in WR]
            slip = [float(np.linalg.norm(rel[g] - grip_ref[g]) * 1e3) if g in grip_ref and not released else 0.0 for g, _ in PAIRS]
            log["t"].append(t); log["qpos"].append(np.concatenate([data.qpos[fa:fa + 7], data.qpos[slA], data.qpos[fb:fb + 7], data.qpos[slB]])); log["T"].append(T.copy())
            log["phase"].append(phase); log["wrench"].append(wrench); log["mis"].append([e_lat[0], e_lat[1], e_ax, e_yaw, e_tilt]); log["tilt"].append(tilt)
            log["arm_force"].append(af); log["cable"].append(ten); log["curl"].append([curl[n] for n in WR]); log["prop"].append(pf); log["slip"].append(slip)
            log["gpos"].append(data.geom_xpos[gids].copy()); log["gmat"].append(data.geom_xmat[gids].copy())
            log["wpos"].append(np.array([data.xpos[wr[n]["body"]] for n in WR])); log["wmat"].append(np.array([data.xmat[wr[n]["body"]] for n in WR])); log["nhook"].append([nhook[g] for g, _ in PAIRS])
        if not np.isfinite(data.qpos).all():
            print("diverged at", t); break
    print(f"sim {t_end:.1f} s in {time.time()-t0:.0f} s wall")
    o = {kk: np.array(v) for kk, v in log.items()}
    o["gtype"] = model.geom_type[gids].copy(); o["gsize"] = model.geom_size[gids].copy(); o["gbody"] = np.array([model.body(model.geom_bodyid[g]).name for g in gids])
    np.savez_compressed(f"hook4_{CASE}.npz", **o)
    summarize(o, events)


def summarize(o, events):
    t, ph, mis, T = o["t"], o["phase"], o["mis"], o["T"]
    res = dict(case=CASE, T_ceiling=D.T_CEIL, events=events, phases={})
    for name in dict.fromkeys(ph):
        m = ph == name
        res["phases"][name] = dict(t0=float(t[m][0]), t1=float(t[m][-1]), lat_mm=float(np.hypot(mis[m, 0], mis[m, 1]).max() * 1e3), yaw_deg=float(np.abs(np.degrees(mis[m, 3])).max()),
                                   tilt_rel_deg=float(np.degrees(mis[m, 4]).max()), body_tilt_deg=float(o["tilt"][m].max()), T_frac=float(max(T[m][:, :8].max() / D.T_CEIL, T[m][:, 8:].max() / (D.T_CEIL * (D.T_REV if D.SYM else 1.0)))),
                                   arm_force=float(o["arm_force"][m].max()), curl_min=float(o["curl"][m].min()), curl_max=float(o["curl"][m].max()), slip_mm=float(o["slip"][m].max()))
    res["six_prop_s"] = float((o["prop"] < 0.5).sum() / 60.0)
    json.dump(res, open(f"hook4_{CASE}.json", "w"), indent=1)
    print("events:", json.dumps(events, default=float)[:1200])
    print(f"{'phase':36s} {'t':>11s} {'lat mm':>7s} {'yaw':>6s} {'rel tilt':>8s} {'tilt':>5s} {'%ceil':>5s} {'arm N':>6s} {'curl deg':>11s} {'slip mm':>7s}")
    for kk, v in res["phases"].items():
        print(f"{kk:36s} {v['t0']:5.1f}-{v['t1']:5.1f} {v['lat_mm']:7.2f} {v['yaw_deg']:6.2f} {v['tilt_rel_deg']:8.2f} {v['body_tilt_deg']:5.1f} {100*v['T_frac']:5.0f} {v['arm_force']:6.1f} {v['curl_min']:5.0f}-{v['curl_max']:4.0f} {v['slip_mm']:7.1f}")
    print(f"on 6 props per drone: {res['six_prop_s']:.1f} s")


if __name__ == "__main__":
    run()
