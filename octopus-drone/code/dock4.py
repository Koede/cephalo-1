"""Scabbard dock: two Cephalo-1 drones dock belly to belly, lock, fly as one on 16 claw-props, and undock (MuJoCo).

python3 dock4.py [base|pess]   ->  dock4_<case>.npz / .json        (pess = claw-prop ceiling at 80 %)

What is simulated
  * two free rigid bodies (drone A upright on top, drone B inverted underneath), each with its real mass, centre of mass
    and inertia in the docked-flight arm pose of dock_pose.json; 4 blade bodies per drone on slide joints;
  * 8 XL claw-props per drone at the hub positions of that pose: thrust along the body's up axis with a 60 ms lag, a
    0.3 .. ceiling N limit and the prop's reaction torque (alternating spin);
  * one position + attitude controller per drone before the lock and after the unlock; ONE controller for the pair
    (16 props, bounded least-squares allocation) while locked;
  * hub pad contact (TPU faces, friction 0.8) by MuJoCo contact.
What is modelled by a simple law instead of contact
  * centring cones: a 5 N/mm spring between the two hub axes once the pads are within 7 mm and 7.6 mm off centre;
  * blades entering the sockets: not a contact problem here; the misalignment at every instant of the extension is
    compared with the capture measured on the CAD (scabbard_checks.py);
  * the lock: when the blades are home and the misalignment is inside the latch window, a stiff 6-DOF joint
    (2e5 N/m, 2e3 N m/rad: softer than 8 blades in their sockets, est.) joins the bodies until the unlock.  Its force
    and moment are logged and turned into blade tie loads.
Arms are rigid in the docked pose (servo loads for it are static, from dock_pose.py).  No rotor wake interaction,
no battery model.  Sensing of the partner (relative position, yaw) is taken from the sim; the real robots would use
the tip cameras / eyestalks and a radio link.
"""
import os, sys, json, time
import numpy as np
import mujoco
from scipy.optimize import lsq_linear
import cephalo4 as C
import scabbard as S
import dock_pose as DP

CASE = sys.argv[1] if len(sys.argv) > 1 else "base"      # base | pess (ceiling 80 %) | rough (turbulence + sensing noise)
T_CEIL = S.XL["T_MAX"] * float(os.environ.get("T_SCALE", 0.8 if CASE == "pess" else 1.0))
ROUGH = CASE.startswith("rough")
F_TURB = 1.5 if CASE == "rough3" else 0.5        # N rms on each drone, each axis
T_MIN, TAU_T = 0.3, 0.060
Q_PER_T = S.XL["Q_PER_T"]
DT = 0.001
GAP = S.GAP * 1e-3
STROKE = S.STROKE_DOCK * 1e-3
POSE = json.load(open("dock_pose.json"))
qA, qB = np.radians(POSE["qA"]), np.radians(POSE["qB"])
import os
SYM = bool(os.environ.get("DOCK_SYM"))          # drone B in the same arm pose as A (B is A upside down); its props then push the other way
if SYM:
    qB = qA.copy()
T_REV = float(os.environ.get("DOCK_TREV", 0.85))   # thrust ceiling of a claw-prop run in reverse, as a fraction of forward (est., unmeasured)
RX = np.diag([1.0, -1.0, -1.0])
M_BLADE = S.masses()[1]["blade"]
M_ROBOT = S.robot_mass()[0]


def rotz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def drone_props(q):
    """Mass (without the 4 blades), centre of mass and inertia about it in the body frame; hub positions, thrust axes."""
    P, m = [np.array([0, 0, 0.060])], [0.0]
    hubs, axes = [], []
    for i in range(8):
        segs, tip = C.arm_fk(i, q)
        Pi, mi, _ = C.arm_points(segs, tip)
        P += list(Pi); m += list(mi)
        h, u = DP.hub(i, q); hubs.append(h); axes.append(u)
    m[0] = M_ROBOT - 4 * M_BLADE - sum(m[1:])                    # mantle, packs, rotor system, winches (lumped core)
    P, m = np.array(P), np.array(m)
    com = (P * m[:, None]).sum(0) / m.sum()
    d = P - com
    I = (m[:, None, None] * ((d * d).sum(1)[:, None, None] * np.eye(3) - d[:, :, None] * d[:, None, :])).sum(0)
    I += m[0] * np.diag([(3 * 0.11 ** 2 + 0.22 ** 2) / 12] * 2 + [0.5 * 0.11 ** 2])      # core as a cylinder r 110 x 220 (est.)
    return m.sum(), com, I, np.array(hubs), np.array(axes)


mA, comA, IA, hubsA, axA = drone_props(qA)
mB, comB, IB, hubsB, axB = drone_props(qB)


def xml():
    def body(name, pos, quat, m, com, I, rgba):
        bl = ""
        for k in range(4):
            a = np.pi / 2 * k
            bl += (f'<body name="{name}_bl{k}" pos="{0.07*np.cos(a):.4f} {0.07*np.sin(a):.4f} 0.085">'
                   f'<joint name="{name}_sl{k}" type="slide" axis="0 0 -1" range="0 0.2" damping="20"/>'
                   f'<inertial pos="0 0 0" mass="{M_BLADE:.4f}" diaginertia="2.5e-4 2.5e-4 1e-5"/></body>')
        return (f'<body name="{name}" pos="{pos[0]} {pos[1]} {pos[2]}" quat="{quat[0]} {quat[1]} {quat[2]} {quat[3]}"><freejoint name="{name}_free"/>'
                f'<inertial pos="{com[0]:.5f} {com[1]:.5f} {com[2]:.5f}" mass="{m:.4f}" fullinertia="{I[0,0]:.5f} {I[1,1]:.5f} {I[2,2]:.5f} {I[0,1]:.5f} {I[0,2]:.5f} {I[1,2]:.5f}"/>'
                f'<geom name="{name}_pad" type="cylinder" size="0.0475 0.003" pos="0 0 -0.031" rgba="{rgba}" friction="0.8 0.01 0.001" solref="0.004 1"/>'
                f'{bl}</body>')
    act = "".join(f'<position name="{n}_a{k}" joint="{n}_sl{k}" kp="900" ctrlrange="0 0.2"/>' for n in "AB" for k in range(4))
    return (f'<mujoco><option timestep="{DT}" gravity="0 0 -9.81"/><worldbody>'
            + body("A", (0, 0, 1.5), (1, 0, 0, 0), mA, comA, IA, "0.9 0.5 0.2 1")
            + body("B", (0, 0, 1.3), (1, 0, 0, 0), mB, comB, IB, "0.2 0.6 0.9 1")
            + f'</worldbody><actuator>{act}</actuator></mujoco>')


def quintic(t, t0, T):
    s = np.clip((t - t0) / T, 0, 1)
    return 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5, (30 * s ** 2 - 60 * s ** 3 + 30 * s ** 4) / T, (60 * s - 180 * s ** 2 + 120 * s ** 3) / T ** 2


def vee(M):
    return np.array([M[2, 1], M[0, 2], M[1, 0]])


class Ctl:
    """Position + attitude controller for a rigid set of up-thrusting props.  Control frame: z = thrust direction."""
    def __init__(self, m, I, props, spins, kp=(4.0, 4.0, 5.0), kd=(3.5, 3.5, 4.0), kR=110.0, kw=20.0):
        self.m, self.I, self.P, self.spin = m, I, props, spins
        self.kp, self.kd, self.kR, self.kw = np.array(kp), np.array(kd), kR, kw
        n = len(props)
        self.A = np.vstack([np.ones(n), props[:, 1], -props[:, 0], Q_PER_T * spins])       # Fz, tau_x, tau_y, tau_z per unit thrust
        self.Ti = np.full(n, m * 9.81 / n)
        self.ei = np.zeros(3)
        self.hi = np.full(n, T_CEIL); self.lo = np.full(n, T_MIN)      # per-prop limits (a stopped prop: hi -> 0)
        self.lean = False; self.tz = 0.0; self.lean_max = np.radians(8.0)   # lean=True: yaw by leaning the claw axes (j7), as the project's flight controller does

    def __call__(self, p, v, R, w, p_d, v_d, a_d, yaw_d, extra_F=np.zeros(3)):
        self.ei = np.clip(self.ei + (p_d - p) * DT, -0.05, 0.05) * np.array([0, 0, 1.0])     # altitude only, small (anti-windup)
        a = self.kp * (p_d - p) + self.kd * (v_d - v) + 1.2 * self.ei + a_d + np.array([0, 0, 9.81]) - extra_F / self.m
        a[:2] = np.clip(a[:2], -3.0, 3.0)
        zb = a / np.linalg.norm(a)
        xc = np.array([np.cos(yaw_d), np.sin(yaw_d), 0]); yb = np.cross(zb, xc); yb /= np.linalg.norm(yb); xb = np.cross(yb, zb)
        Rd = np.stack([xb, yb, zb], 1)
        eR = 0.5 * vee(Rd.T @ R - R.T @ Rd)
        w = R.T @ w                                           # world -> control frame
        tau = self.I @ (-self.kR * eR * np.array([1, 1, 0.18]) - self.kw * w * np.array([1, 1, 0.4])) + np.cross(w, self.I @ w)   # soft yaw: reaction torque only
        Fz = self.m * (a @ R[:, 2])
        b = np.array([Fz, tau[0], tau[1], tau[2]])
        W = np.diag([1.0, 6.0, 6.0, 3.0])
        if self.lean:                                         # yaw torque from a common tangential lean of the active props; thrusts only make Fz, roll, pitch
            on = self.hi > 1.0
            auth = np.sin(self.lean_max) * (self.Ti * np.hypot(self.P[:, 0], self.P[:, 1]))[on].sum()
            self.tz = float(np.clip(tau[2] - Q_PER_T * (self.spin * self.Ti).sum(), -auth, auth))
            self.auth = auth
            W = np.diag([1.0, 6.0, 6.0, 0.0])
        on = self.hi > 1.0
        A = np.vstack([W @ self.A, 0.02 * np.eye(len(self.P))]); bb = np.concatenate([W @ b, 0.02 * np.where(on, Fz / max(on.sum(), 1), 0.0)])
        sol = lsq_linear(A, bb, bounds=(np.minimum(self.lo, self.hi - 1e-3), self.hi), method="bvls", max_iter=40)
        self.Ti = sol.x
        return sol.x, np.degrees(np.arccos(np.clip(R[2, 2], -1, 1)))


def run():
    model = mujoco.MjModel.from_xml_string(xml()); data = mujoco.MjData(model)
    bA, bB = model.body("A").id, model.body("B").id
    # initial pose: B inverted, 200 mm below, 60 mm off, 6 deg yaw error
    yawB0 = np.radians(45 + 6.0)
    RB0 = rotz(yawB0) @ RX
    qB0 = np.zeros(4); mujoco.mju_mat2Quat(qB0, RB0.flatten())
    data.qpos[0:3] = [0, 0, 1.5]; data.qpos[3:7] = [1, 0, 0, 0]
    data.qpos[11:14] = [0.05, 0.035, 1.5 - 0.20]; data.qpos[14:18] = qB0
    mujoco.mj_forward(model, data)
    # props in each drone's control frame about its own COM (A: body frame; B: body frame flipped by RX)
    PA = hubsA - comA; PBc = (hubsB - comB) @ RX.T
    spin = np.array([1, -1] * 4, float)
    cA = Ctl(mA + 4 * M_BLADE, IA, PA, spin, kp=(9.0, 9.0, 9.0), kd=(5.4, 5.4, 5.4))
    cB = Ctl(mB + 4 * M_BLADE, RX @ IB @ RX.T, PBc, -spin, kp=(16.0, 16.0, 12.0), kd=(7.5, 7.5, 6.5))      # B holds station on A: the stiffer loop
    # pair: control frame = A's body frame, origin at the pair COM
    RBA = rotz(np.pi / 4) @ RX; pBA = np.array([0, 0, -GAP])
    mP = mA + mB + 8 * M_BLADE
    comP = ((mA + 4 * M_BLADE) * comA + (mB + 4 * M_BLADE) * (RBA @ comB + pBA)) / mP
    IBa = RBA @ IB @ RBA.T
    dA, dB = comA - comP, RBA @ comB + pBA - comP
    par = lambda m, d: m * ((d @ d) * np.eye(3) - np.outer(d, d))
    IP = IA + par(mA + 4 * M_BLADE, dA) + IBa + par(mB + 4 * M_BLADE, dB)
    PP = np.vstack([hubsA - comP, (hubsB @ RBA.T + pBA) - comP])
    cP = Ctl(mP, IP, PP, np.concatenate([spin, -spin]), kp=(3.0, 3.0, 4.0), kd=(3.2, 3.2, 3.6), kR=50.0, kw=12.0)
    print(f"drone {mA+4*M_BLADE:.2f} kg; pair {mP:.2f} kg, I = {np.diag(IP).round(3)} kg m^2; hover {mP*9.81/16:.1f} N per prop of {T_CEIL:.1f} N")

    T = np.concatenate([cA.Ti, cB.Ti]); Tc = T.copy()
    # timeline
    t_close, t_ext, t_lock = 2.0, 6.8, 9.9
    t_climb, t_fly, t_yaw, t_gust, t_unlock, t_retract, t_part, t_end = 11.0, 14.0, 19.2, 23.6, 27.0, 27.4, 30.6, 34.0
    locked, unlocked, aborted = False, False, False
    rel_lock = None
    K_LIN, K_ROT = 2.0e5, 2.0e3
    C_LIN, C_ROT = 2 * 0.7 * np.sqrt(K_LIN * mA / 2), 2 * 0.7 * np.sqrt(K_ROT * 0.25)
    pA_hold = np.array([0, 0, 1.5]); yawA_d = 0.0
    p_pair0 = None
    log = dict(t=[], qpos=[], T=[], phase=[], wrench=[], mis=[], tilt=[], stroke=[], ref=[], cone=[])
    events = {}
    nstep = int(t_end / DT); every = int(round(1 / 60 / DT))
    rng = np.random.default_rng(7); ou = np.zeros((2, 3)); meas = np.zeros(4)      # rough case: OU turbulence 1.5 N rms (0.5 s) on each drone, 1 mm / 0.3 deg rms relative-pose error (0.2 s)
    t0 = time.time()
    for k in range(nstep):
        t = k * DT
        pA, pB = data.xpos[bA].copy(), data.xpos[bB].copy()
        RA, RB = data.xmat[bA].reshape(3, 3).copy(), data.xmat[bB].reshape(3, 3).copy()
        cAw, cBw = data.xipos[bA].copy(), data.xipos[bB].copy()
        vA6, vB6 = np.zeros(6), np.zeros(6)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, bA, vA6, 0)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, bB, vB6, 0)
        wA, wB = vA6[:3], vB6[:3]                       # world angular velocity
        vAc = data.cvel[bA][3:] + np.cross(data.cvel[bA][:3], cAw - data.subtree_com[0]) if False else vA6[3:] + np.cross(wA, cAw - pA)
        vBc = vB6[3:] + np.cross(wB, cBw - pB)
        # relative pose of B in A's frame against the docked nominal
        prel = RA.T @ (pB - pA); Rrel = RA.T @ RB @ RBA.T
        e_lat = prel[:2].copy(); e_ax = prel[2] + GAP
        e_yaw = np.arctan2(Rrel[1, 0], Rrel[0, 0]); e_tilt = np.arccos(np.clip(Rrel[2, 2], -1, 1))
        yawA = np.arctan2(RA[1, 0], RA[0, 0])
        # ---------------- references
        stroke_d = 0.0; phase = "STATION"; extra = np.zeros(3); wrench = np.zeros(6); cone = 0.0
        if t < t_close:
            sep = 0.20
        elif t < t_ext:
            s, _, _ = quintic(t, t_close, 3.6); sep = 0.20 + (GAP - 0.001 - 0.20) * s; phase = "CLOSE"
        else:
            sep = GAP - 0.001
        if abs(t - t_ext) < DT / 2 and not (np.linalg.norm(e_lat) < 0.002 and abs(e_ax) < 0.0015 and abs(np.degrees(e_yaw)) < 3.0):
            aborted = True; events["abort"] = dict(t=t, lat_mm=float(np.linalg.norm(e_lat) * 1e3), axial_mm=float(e_ax * 1e3), yaw_deg=float(np.degrees(e_yaw)))
        if aborted:
            s, _, _ = quintic(t, t_ext, 2.5); sep = GAP + (0.20 - GAP) * s; phase = "ABORT: cones not seated"
        if t >= t_ext and not unlocked and not aborted:
            s, _, _ = quintic(t, t_ext, 2.8); stroke_d = STROKE * s; phase = "EXTEND"
        if unlocked:
            s, _, _ = quintic(t, t_retract, 2.8); stroke_d = STROKE * (1 - s); phase = "RETRACT" if t < t_part else "PART"
            if t >= t_part:
                s2, _, _ = quintic(t, t_part, 2.6); sep = GAP + 0.20 * s2
            else:
                sep = GAP - 0.002
        # ---------------- lock / unlock
        st_now = data.qpos[7:11].min(), data.qpos[18:22].min()
        if (not locked) and (not unlocked) and t >= t_lock and min(st_now) > STROKE - 0.002:
            ok = np.linalg.norm(e_lat) < 0.0025 and abs(np.degrees(e_yaw)) < 5.0 and abs(e_ax) < 0.003
            events["lock_try"] = dict(t=t, lat_mm=float(np.linalg.norm(e_lat) * 1e3), yaw_deg=float(np.degrees(e_yaw)), axial_mm=float(e_ax * 1e3), ok=bool(ok))
            if ok:
                locked = True; rel_lock = (prel.copy(), (RA.T @ RB).copy()); events["lock"] = t
                p_pair0 = (cAw * (mA + 4 * M_BLADE) + cBw * (mB + 4 * M_BLADE)) / mP
                yaw_pair0 = yawA
        if locked and t >= t_unlock:
            locked = False; unlocked = True; events["unlock"] = t
            pA_hold = pA.copy(); yawA_d = yawA; cA.ei[:] = 0; cB.ei[:] = 0
            cA.Ti[:] = T[:8]; cB.Ti[:] = T[8:]
        # ---------------- control
        if locked:
            phase = "LOCKED"
            pP = (cAw * (mA + 4 * M_BLADE) + cBw * (mB + 4 * M_BLADE)) / mP
            vP = (vAc * (mA + 4 * M_BLADE) + vBc * (mB + 4 * M_BLADE)) / mP
            p_d = p_pair0.copy(); v_d = np.zeros(3); a_d = np.zeros(3); yaw_d = yaw_pair0
            if t >= t_climb:
                s, sd, sdd = quintic(t, t_climb, 2.6); p_d[2] += 0.5 * s; v_d[2] += 0.5 * sd; a_d[2] += 0.5 * sdd; phase = "DOCKED CLIMB" if t < t_fly else phase
            if t >= t_fly:
                s, sd, sdd = quintic(t, t_fly, 4.6); p_d[0] += 1.2 * s; v_d[0] += 1.2 * sd; a_d[0] += 1.2 * sdd; phase = "DOCKED FLIGHT" if t < t_yaw else phase
            if t >= t_yaw:
                s, _, _ = quintic(t, t_yaw, 4.0); yaw_d += np.pi / 2 * s; phase = "DOCKED YAW" if t < t_gust else phase
            if t >= t_gust:
                phase = "GUST" if t < t_gust + 0.6 else "DOCKED HOVER"
            Tc, tilt = cP(pP, vP, RA, wA, p_d, v_d, a_d, yaw_d)
            ref = p_d
        else:
            if unlocked:
                pd_A = pA_hold + np.array([0, 0, 0.0])
            else:
                pd_A = np.array([0, 0, 1.5])
            pd_Ac = pd_A + RA @ comA
            TA, tilt = cA(cAw, vAc, RA, wA, pd_Ac, np.zeros(3), np.zeros(3), yawA_d)
            # B follows A: its body origin goes to A's origin - sep along A's axis; yaw = A's + 45 deg
            pd_B = pA + RA @ np.array([0, 0, -sep]) + meas[:3] * np.array([1, 1, 0]); pd_Bc = pd_B + RB @ comB
            RcB = RB @ RX
            push = np.array([0, 0, 6.0]) if ((t >= t_close + 3.6 and not unlocked) or (unlocked and t < t_part)) and not aborted else np.zeros(3)
            TB, _ = cB(cBw, vBc, RcB, wB, pd_Bc, vAc, np.zeros(3), yawA + np.pi / 4 + meas[3], extra_F=-push)
            Tc = np.concatenate([TA, TB]); ref = pd_A
        T += (Tc - T) * DT / TAU_T
        # ---------------- forces
        data.xfrc_applied[:] = 0
        def apply(b, R, hubs_w, axis, Ts, spins):
            F = axis * Ts.sum()
            tau = sum(np.cross(h - data.xipos[b], axis * f) for h, f in zip(hubs_w, Ts)) + axis * (Q_PER_T * (spins * Ts).sum())
            data.xfrc_applied[b, :3] += F; data.xfrc_applied[b, 3:] += tau
        apply(bA, RA, pA + hubsA @ RA.T, RA[:, 2], T[:8], spin)
        apply(bB, RB, pB + hubsB @ RB.T, -RB[:, 2], T[8:], -spin * -1.0 * -1.0)
        if ROUGH:
            ou += (-ou / 0.5) * DT + F_TURB * np.sqrt(2 * DT / 0.5) * rng.standard_normal((2, 3))
            meas += (-meas / 0.2) * DT + np.array([1e-3, 1e-3, 1e-3, np.radians(0.3)]) * np.sqrt(2 * DT / 0.2) * rng.standard_normal(4)
            data.xfrc_applied[bA, :3] += ou[0]; data.xfrc_applied[bB, :3] += ou[1]
        # gust on drone A's dome (20 N sideways, 0.25 m above its plate) for 0.6 s
        if t_gust <= t < t_gust + 0.6:
            Fg = np.array([0, 20.0, 0]); pg = pA + RA @ np.array([0, 0, 0.25])
            data.xfrc_applied[bA, :3] += Fg; data.xfrc_applied[bA, 3:] += np.cross(pg - data.xipos[bA], Fg)
        # centring cones (spring law) while the pads are together and not locked
        if (not locked) and (not aborted) and abs(e_ax) < S.CONE_H * 1e-3 and np.linalg.norm(e_lat) < S.CONE_CAPTURE * 1e-3 and t > t_close:
            vrel = RA.T @ (vB6[3:] - vA6[3:])
            f = RA @ np.array([-5000.0 * e_lat[0] - 60 * vrel[0], -5000.0 * e_lat[1] - 60 * vrel[1], 0])
            data.xfrc_applied[bB, :3] += f; data.xfrc_applied[bB, 3:] += np.cross(pB - data.xipos[bB], f)
            data.xfrc_applied[bA, :3] -= f; data.xfrc_applied[bA, 3:] -= np.cross(pB - data.xipos[bA], f)
            tq = RA[:, 2] * (-6.0 * e_yaw - 0.3 * ((wB - wA) @ RA[:, 2]))
            data.xfrc_applied[bB, 3:] += tq; data.xfrc_applied[bA, 3:] -= tq
            cone = float(np.linalg.norm(f))
        # the lock: stiff 6-DOF joint at the joint centre (midway between the plates on A's axis)
        if locked:
            pj = pA + RA @ np.array([0, 0, -GAP / 2])
            dp = RA.T @ (pB - pA) - rel_lock[0]
            Rerr = rel_lock[1].T @ (RA.T @ RB); th = 0.5 * vee(Rerr - Rerr.T)
            vj = (vB6[3:] + np.cross(wB, pj - pB)) - (vA6[3:] + np.cross(wA, pj - pA))
            F = RA @ (-K_LIN * dp) - C_LIN * vj
            M = RA @ (rel_lock[1] @ (-K_ROT * th)) - C_ROT * (wB - wA)
            data.xfrc_applied[bB, :3] += F; data.xfrc_applied[bB, 3:] += M + np.cross(pj - data.xipos[bB], F)
            data.xfrc_applied[bA, :3] -= F; data.xfrc_applied[bA, 3:] -= M + np.cross(pj - data.xipos[bA], F)
            wrench = np.concatenate([RA.T @ F, RA.T @ M])
        data.ctrl[:] = stroke_d
        mujoco.mj_step(model, data)
        if k % every == 0:
            log["t"].append(t); log["qpos"].append(data.qpos.copy()); log["T"].append(T.copy()); log["phase"].append(phase)
            log["wrench"].append(wrench); log["mis"].append([e_lat[0], e_lat[1], e_ax, e_yaw, e_tilt]); log["tilt"].append(tilt)
            log["stroke"].append([data.qpos[7:11].mean(), data.qpos[18:22].mean()]); log["ref"].append(ref); log["cone"].append(cone)
    print(f"sim {t_end:.0f} s in {time.time()-t0:.0f} s wall; events {events}")
    out = {k: np.array(v) for k, v in log.items()}
    np.savez_compressed(f"dock4_{CASE}.npz", **out)
    summarize(out, events)


def summarize(o, events):
    t, ph = o["t"], o["phase"]
    mis = o["mis"]; W = o["wrench"]; T = o["T"]
    res = dict(case=CASE, T_ceiling=T_CEIL, events=events, phases={})
    r = S.R_S * 1e-3
    for name in dict.fromkeys(ph):
        m = ph == name
        tie = np.abs(W[m, 2]) / 8 + np.hypot(W[m, 3], W[m, 4]) / (4 * r)
        shear = np.hypot(W[m, 0], W[m, 1]) / 4 + np.abs(W[m, 5]) / (8 * r)
        res["phases"][name] = dict(t0=float(t[m][0]), t1=float(t[m][-1]),
                                   lat_mm=float(np.hypot(mis[m, 0], mis[m, 1]).max() * 1e3), axial_mm=float(np.abs(mis[m, 2]).max() * 1e3),
                                   yaw_deg=float(np.abs(np.degrees(mis[m, 3])).max()), tilt_rel_deg=float(np.degrees(mis[m, 4]).max()),
                                   body_tilt_deg=float(o["tilt"][m].max()), T_min=float(T[m].min()), T_max=float(T[m].max()),
                                   T_frac=float(T[m].max() / T_CEIL), sat=bool((T[m] > T_CEIL - 0.05).any()),
                                   joint_F=float(np.linalg.norm(W[m, :3], axis=1).max()), joint_M=float(np.linalg.norm(W[m, 3:], axis=1).max()),
                                   blade_tie_N=float(tie.max()), blade_shear_N=float(shear.max()))
    # touch: first instant the hub pads are within 1.5 mm
    i = np.argmax(np.abs(mis[:, 2]) < 0.0015)
    if np.abs(mis[i, 2]) < 0.0015:
        j = max(i - 6, 0)
        res["touch"] = dict(t=float(t[i]), lat_mm=float(np.hypot(mis[i, 0], mis[i, 1]) * 1e3), yaw_deg=float(abs(np.degrees(mis[i, 3]))),
                            tilt_rel_deg=float(np.degrees(mis[i, 4])), closing_mm_s=float(abs(mis[i, 2] - mis[j, 2]) / (t[i] - t[j] + 1e-9) * 1e3))
        k = np.where((ph == "EXTEND"))[0]
        k = k if len(k) else np.array([i])
        res["extend"] = dict(lat_mm_max=float(np.hypot(mis[k, 0], mis[k, 1]).max() * 1e3), yaw_deg_max=float(np.abs(np.degrees(mis[k, 3])).max()),
                             capture_lat_mm=2.5, capture_yaw_deg=5.75)
        print("touch:", res["touch"], "| extend:", res["extend"])
    # tracking while locked
    m = np.char.startswith(ph.astype(str), "DOCKED") | (ph == "LOCKED") | (ph == "GUST")
    if m.any():
        qp = o["qpos"][m]
        res["locked_power_W"] = float((S.XL["K_P"] * np.clip(T[m], 0, None) ** 1.5).sum(1).mean())
        ref = o["ref"][m]; com = None
        res["locked_tilt_max_deg"] = float(o["tilt"][m].max())
        print(f"locked: mean claw-prop power {res['locked_power_W']:.0f} W for the pair, max tilt {res['locked_tilt_max_deg']:.1f} deg")
    json.dump(res, open(f"dock4_{CASE}.json", "w"), indent=1)
    print(f"{'phase':14s} {'t':>11s} {'lat mm':>7s} {'ax mm':>6s} {'yaw':>5s} {'rel tilt':>8s} {'tilt':>5s} {'T min-max':>11s} {'%ceil':>5s} {'joint F':>7s} {'joint M':>7s} {'tie N':>6s} {'shear N':>7s}")
    for k, v in res["phases"].items():
        print(f"{k:14s} {v['t0']:5.1f}-{v['t1']:5.1f} {v['lat_mm']:7.2f} {v['axial_mm']:6.2f} {v['yaw_deg']:5.2f} {v['tilt_rel_deg']:8.3f} {v['body_tilt_deg']:5.1f} "
              f"{v['T_min']:5.1f}-{v['T_max']:5.1f} {100*v['T_frac']:5.0f} {v['joint_F']:7.1f} {v['joint_M']:7.2f} {v['blade_tie_N']:6.1f} {v['blade_shear_N']:7.1f}")


if __name__ == "__main__":
    run()
