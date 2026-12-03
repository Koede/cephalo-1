"""Cephalo-2 single arm on a desk stand: gravity, power-off, collisions, tipping (2026-11-19).

One rev 4 arm (8 servo-in-link joints, values from cephalo4.py) + bayonet socket + hand3 final (396.4 g), standing UP on a
desk base: base on the desk, arm rising from it, hand on top.  MuJoCo, one kinematic chain of rigid links joined by
single hinges (mechanical continuity = every link is carried only by its hinge to the previous link).
The base is a FREE body sitting on the desk by contact, so tipping and sliding are tested, not assumed.

python3 arm_desk.py            -> arm_desk_results.json, arm_desk_frames.npz
(est.) = estimate.  Back-drive friction of an unpowered STS servo is NOT measured: three cases are run.
"""
import json, sys
import numpy as np
import mujoco

G = 9.81; MM = 1e-3; DEG = np.pi / 180
# ---------------------------------------------------------------- arm (cephalo4.py, rev 4)
S_J = (50 + 56 * np.arange(8)) * MM; TYP = "pypypypy"; SPIGOT = 478 * MM; NJ = 8
LIM = np.radians([[-59, 55], [-30, 30]] + [[-100, 100]] * 6)
SV = {"STS3215": (0.981, 2.94, 0.055, 45.2, 24.7, 35.0), "STS3250": (1.63, 4.90, 0.0745, 45.2, 24.7, 35.0)}
SERVO = ["STS3250"] + ["STS3215"] * 7
RATED = np.array([SV[n][0] for n in SERVO]); STALL = np.array([SV[n][1] for n in SERVO])
CLUTCH_FRAC = np.array([1.2, 0.0, 0.9, 0.9, 0.9, 0.9, 0.9, 0.9]); CLUTCH = np.where(CLUTCH_FRAC > 0, CLUTCH_FRAC * STALL, np.inf)
GEAR_LIMIT = 3.0 * STALL                               # assumed strip limit (unmeasured)
ARMATURE = np.array([0.02] + [0.012] * 7)              # reflected rotor inertia (est.)
M_HINGE = 0.012; M_CLUTCH = {"STS3215": 0.0238, "STS3250": 0.038}; LAM = 0.070; M_LINE = 0.013
M_TIPBAY = 0.024                                        # tip node + camera (est.)
M_SOCKET = 0.025                                        # bayonet arm socket, pins, board (est., hand-connector.md)
HAND = dict(m=0.3964, com=0.0586, off=0.0099, body_r=0.0408, blade_z=0.096, rotor_r=0.1143)   # hand3 final (hub C2)
I_STALL = {"STS3215": 2.7, "STS3250": 3.0}             # A at 12 V (STS3215 Feetech; STS3250 est.)
I_IDLE = 0.18                                           # A per servo, holding electronics + no-load (est.)
SERVO_W = 4.7                                           # rad/s no-load at 12 V (45 rpm); moves are planned at <= 1.2 rad/s
BACKDRIVE = {"low": 0.05, "mid": 0.15, "high": 0.40}   # N m to back-drive an unpowered servo at the joint (est., MEASURE)

# ---------------------------------------------------------------- desk base (proposed test stand, sized below)
BASE = dict(half=0.130, t=0.008, ballast=2.27, ball_r=0.080, ball_h=0.040, ped_r=0.034, wall_z=0.060, m_print=0.19, mu=0.5)
# 260 x 260 x 8 mm printed plate (PETG, est. 190 g with pedestal) + two 2.5 lb cast-iron weight plates (2 x 1.134 kg,
# dia ~160, 1 in bore) dropped over the pedestal; arm wall face 60 mm above the desk.


def rk(s):                                              # project collision envelope radius along the arm (cephalo4.arm_capsules)
    return float(np.interp(s, [0, 0.2, SPIGOT], [0.027, 0.025, 0.020]))


def link_masses():
    """Per link k (0 = fixed in the base .. 8 = last link + hand): list of (mass, x from the link origin, box size xyz)."""
    org = np.r_[0.0, S_J]                               # link k starts at org[k]; link k ends at joint k (S_J[k]) or the spigot
    end = np.r_[S_J, SPIGOT]
    out = [[] for _ in range(9)]
    for k, n in enumerate(SERVO):                       # servo k lives in link k, shaft on joint k
        L, W, H = np.array(SV[n][3:]) * MM
        sk = S_J[k] - (L / 2 - 0.0114)
        ax = (L, H, W) if TYP[k] == "p" else (L, W, H)  # servo height runs along the joint axis
        out[k].append((SV[n][2], sk - org[k], ax))
        out[k].append((M_HINGE / 2 + (M_CLUTCH[n] if CLUTCH_FRAC[k] > 0 else 0), S_J[k] - 0.002 - org[k], (0.012, 0.04, 0.04)))
        out[k + 1].append((M_HINGE / 2, 0.002, (0.012, 0.03, 0.03)))
    lam = (LAM * SPIGOT + M_LINE) / SPIGOT
    for k in range(9):
        Lk = end[k] - org[k]
        out[k].append((lam * Lk, Lk / 2, (Lk, 0.03, 0.03)))
    Lt = SPIGOT - S_J[7]
    out[8].append((M_TIPBAY, Lt - 0.012, (0.024, 0.03, 0.03)))
    out[8].append((M_SOCKET, Lt + 0.003, (0.012, 0.036, 0.036)))
    h = HAND; r = h["body_r"]
    out[8].append((h["m"], Lt + h["off"] + h["com"], (h["blade_z"], r * 1.73, r * 1.73)))     # box with a cylinder's inertia
    return out, org, end


def inertial(parts):
    m = sum(p[0] for p in parts); c = sum(p[0] * p[1] for p in parts) / m
    I = np.zeros(3)
    for mi, x, (a, b, cc) in parts:
        I += mi / 12 * np.array([b * b + cc * cc, a * a + cc * cc, a * a + b * b]) + mi * (x - c) ** 2 * np.array([0, 1, 1])
    return m, c, I


def build(backdrive=0.15, base_free=True, base=BASE):
    parts, org, end = link_masses()
    B = base
    m_base = B["m_print"] + B["ballast"] + inertial(parts[0])[0]
    xml = f"""<mujoco model="arm_desk"><compiler angle="radian"/>
<option timestep="0.0005" gravity="0 0 -{G}" integrator="implicitfast" cone="elliptic" impratio="10"/>
<default><geom condim="3" friction="0.6 0.005 0.0001" solref="0.004 1" margin="0.0"/>
 <joint damping="0.05"/></default>
<worldbody><geom name="desk" type="plane" size="1.5 1.5 0.1" friction="{B['mu']} 0.005 0.0001" rgba="0.82 0.74 0.62 1"/>
<body name="base" pos="0 0 0">{'<freejoint name="base"/>' if base_free else ''}
 <inertial pos="0 0 {0.022 if B['ballast'] else 0.012}" mass="{m_base:.4f}" diaginertia="{m_base*B['half']**2/5:.5f} {m_base*B['half']**2/5:.5f} {m_base*B['half']**2/3:.5f}"/>
 <geom name="plate" type="box" pos="0 0 {B['t']/2}" size="{B['half']} {B['half']} {B['t']/2}" friction="{B['mu']} 0.005 0.0001" rgba="0.25 0.27 0.30 1"/>
 {f'<geom name="ballast" type="cylinder" pos="0 0 {B["t"]+B["ball_h"]/2}" size="{B["ball_r"]} {B["ball_h"]/2}" rgba="0.12 0.12 0.13 1"/>' if B['ballast'] else ''}
 <geom name="pedestal" type="cylinder" pos="0 0 {B['wall_z']/2}" size="{B['ped_r']} {B['wall_z']/2}" rgba="0.25 0.27 0.30 1"/>
 <body name="L0" pos="0 0 {B['wall_z']}" xyaxes="0 0 1 0 1 0">
  <geom name="g0" type="capsule" fromto="0.004 0 0 {S_J[0]-0.010} 0 0" size="{rk(0.025)}" rgba="0.9 0.9 0.88 1"/>
"""
    close = ""
    for k in range(1, 9):
        m, c, I = inertial(parts[k]); Lk = end[k] - org[k]; j = k - 1
        axis = "0 1 0" if TYP[j] == "p" else "0 0 1"
        xml += (f'<body name="L{k}" pos="{org[k]-org[k-1]} 0 0"><joint name="j{j}" type="hinge" axis="{axis}" range="{LIM[j,0]} {LIM[j,1]}" limited="true" '
                f'armature="{ARMATURE[j]}" frictionloss="{backdrive}" solreflimit="0.004 1"/>'
                f'<inertial pos="{c} 0 0" mass="{m:.5f}" diaginertia="{I[0]:.3e} {I[1]:.3e} {I[2]:.3e}"/>')
        s_mid = org[k] + Lk / 2
        if k < 8:
            xml += f'<geom name="g{k}" type="capsule" fromto="0.010 0 0 {Lk-0.010} 0 0" size="{rk(s_mid)}" rgba="{"0.9 0.9 0.88" if k % 2 else "0.22 0.40 0.78"} 1"/>'
        else:
            h = HAND; z0 = Lk + h["off"]
            xml += (f'<geom name="g8" type="capsule" fromto="0.010 0 0 {Lk-0.006} 0 0" size="{rk(s_mid)}" rgba="0.95 0.55 0.15 1"/>'
                    f'<geom name="hand_body" type="cylinder" fromto="{Lk+0.012} 0 0 {z0+h["blade_z"]-0.008} 0 0" size="{h["body_r"]}" rgba="0.2 0.2 0.22 1"/>'
                    f'<geom name="rotor" type="cylinder" fromto="{z0+h["blade_z"]-0.006} 0 0 {z0+h["blade_z"]+0.006} 0 0" size="{h["rotor_r"]}" rgba="0.22 0.40 0.78 0.35"/>'
                    f'<site name="tip" pos="{z0+h["blade_z"]} 0 0"/>')
        close += "</body>"
    xml += close + "</body></body></worldbody><actuator>"
    for j in range(NJ):
        xml += f'<motor name="m{j}" joint="j{j}" ctrlrange="{-STALL[j]} {STALL[j]}" ctrllimited="true"/>'
    xml += "</actuator></mujoco>"
    m = mujoco.MjModel.from_xml_string(xml)
    # contacts: everything may touch everything except parent-child (MuJoCo default) and the fixed neighbours at the root
    return m, xml


class Arm:
    KP, KD = 150.0, 2.7

    def __init__(self, backdrive="mid", base_free=True, base=BASE):
        self.m, self.xml = build(BACKDRIVE[backdrive], base_free, base); self.d = mujoco.MjData(self.m)
        self.free = base_free; self.q0 = 7 if base_free else 0; self.v0 = 6 if base_free else 0
        self.power = True; self.qd = np.zeros(NJ); self.log = []; self.frames = []; self.t_rec = 0.0; self.mode = ""
        self.jid = [self.m.joint(f"j{j}").id for j in range(NJ)]
        self.gb = {self.m.geom(i).name: self.m.geom_bodyid[i] for i in range(self.m.ngeom)}
        mujoco.mj_forward(self.m, self.d)

    @property
    def q(self): return self.d.qpos[self.q0:self.q0 + NJ]
    @property
    def qv(self): return self.d.qvel[self.v0:self.v0 + NJ]

    def set_pose(self, q):
        self.d.qpos[self.q0:self.q0 + NJ] = q; self.d.qvel[:] = 0; self.qd = np.array(q, float); mujoco.mj_forward(self.m, self.d)

    def fric_force(self):
        f = np.zeros(NJ)
        for i in range(self.d.nefc):
            if self.d.efc_type[i] == mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF:
                k = self.d.efc_id[i] - self.v0
                if 0 <= k < NJ: f[k] = self.d.efc_force[i]
        return f

    def step(self, rec=True):
        m, d = self.m, self.d
        if self.power:
            d.ctrl[:] = np.clip(self.KP * (self.qd - self.q) - self.KD * self.qv, -STALL, STALL)
        else:
            d.ctrl[:] = 0
        mujoco.mj_step(m, d)
        if not rec: return
        tau_m = d.qfrc_actuator[self.v0:self.v0 + NJ].copy()
        gear = tau_m + self.fric_force() - ARMATURE * d.qacc[self.v0:self.v0 + NJ]        # torque through the gear train (output side)
        cur = sum(I_IDLE + abs(tau_m[j]) / STALL[j] * (I_STALL[SERVO[j]] - I_IDLE) for j in range(NJ)) if self.power else 0.0
        # contacts
        hits = []
        for c in d.contact[:d.ncon]:
            if c.dist < 0:
                a, b = m.geom(c.geom1).name, m.geom(c.geom2).name
                if {a, b} <= {"desk", "plate", "pedestal", "ballast"}: continue
                hits.append((a, b, float(c.dist)))
        tilt = 0.0; lift = 0.0; slide = 0.0
        if self.free:
            R = d.xmat[m.body("base").id].reshape(3, 3); tilt = float(np.degrees(np.arccos(np.clip(R[2, 2], -1, 1))))
            slide = float(np.hypot(*d.qpos[:2]))
        tip = d.site_xpos[0].copy()
        self.log.append(dict(t=d.time, mode=self.mode, power=self.power, tau=tau_m, gear=gear, cur=cur, hits=hits, tilt=tilt, slide=slide,
                             tip=tip, tipv=float(np.linalg.norm(self.tipvel())), q=self.q.copy()))
        if d.time >= self.t_rec:
            self.t_rec += 1 / 20
            X = np.zeros((10, 12))
            for i, n in enumerate(["base"] + [f"L{k}" for k in range(9)]):
                b = m.body(n).id; X[i] = np.c_[d.xmat[b].reshape(3, 3), d.xpos[b]].ravel()
            self.frames.append(X)

    def tipvel(self):
        v = np.zeros(6); mujoco.mj_objectVelocity(self.m, self.d, mujoco.mjtObj.mjOBJ_SITE, 0, v, 0); return v[3:]

    def move(self, q1, T=None, hold=1.0, mode=""):
        """Servo move to q1 (rad) on a smooth profile, every joint <= 1.2 rad/s, then hold."""
        self.mode = mode or self.mode; qa = self.qd.copy(); q1 = np.clip(np.array(q1, float), LIM[:, 0], LIM[:, 1])
        T = T or max(0.6, 1.875 * np.abs(q1 - qa).max() / 1.2)
        n = int(T / self.m.opt.timestep)
        for i in range(n):
            u = (i + 1) / n; s = u * u * u * (10 - 15 * u + 6 * u * u)
            self.qd = qa + (q1 - qa) * s; self.step()
        for _ in range(int(hold / self.m.opt.timestep)): self.step()

    def run(self, T, mode=""):
        self.mode = mode or self.mode
        for _ in range(int(T / self.m.opt.timestep)): self.step()


def deg(*a): return np.radians(a)


POSES = {                                               # standing modes (deg), arm rising from the base, +pitch = lean toward +x
    "stand tall":            deg(0, 0, 0, 0, 0, 0, 0, 0),
    "balanced S":            deg(-20, 0, 45, 0, -25, 0, 0, 0),
    "lean 20":               deg(20, 0, 0, 0, 0, 0, 0, 0),
    "question mark":         deg(-40, 0, -40, 0, 90, 0, 80, 0),
    "cobra (hand level)":    deg(-30, 0, 60, 0, 30, 0, 30, 0),
    "side lean":             deg(0, 30, 0, 60, 0, -60, 0, 0),
    "reach flat out":        deg(45, 0, 45, 0, 0, 0, 0, 0),
    "reach + yaw left":      deg(45, 30, 45, 0, 0, 0, 0, 0),
    "reach + yaw right":     deg(45, -30, 45, 0, 0, 0, 0, 0),
    "look down at desk":     deg(10, 0, 50, 0, 60, 0, 60, 0),      # replaced by the grid search in fit_look()
    "Z-park (on its stops)": deg(-59, 0, 100, 0, -100, 0, 100, 0),
}


def fit_look():
    """Hand pointing straight down in front of the base, rotor >= 40 mm above the desk: the pose with the most clearance."""
    A = Arm(base_free=False); best = None
    for j0 in range(-10, 41, 5):
        for j2 in range(20, 91, 5):
            for j4 in range(20, 101, 5):
                j6 = 180 - j0 - j2 - j4
                if not 0 <= j6 <= 100: continue
                q = deg(j0, 0, j2, 0, j4, 0, j6, 0); A.set_pose(q)
                if A.d.site_xpos[0][2] < 0.040: continue
                c = clearance(A.m, A.d); mn = min(v[0] for v in c.values())
                if best is None or mn > best[0]: best = (mn, q)
    POSES["look down at desk"] = best[1]; return best[0]


def static_table(base=BASE):
    """Per pose: gravity torque at every joint (N m), /rated, system COM vs the base edge, min clearances, tip height."""
    A = Arm(base_free=False, base=base); m, d = A.m, A.d; rows = {}
    mtot = sum(m.body_mass)
    for name, q in POSES.items():
        A.set_pose(q); mujoco.mj_forward(m, d)
        tau = d.qfrc_bias[:NJ].copy()                  # gravity (v = 0)
        com = sum(m.body_mass[b] * d.xipos[b] for b in range(m.nbody)) / mtot
        r_com = float(np.hypot(com[0], com[1]))
        # worst direction for a square footprint: margin along the COM direction to the square's edge
        th = np.arctan2(com[1], com[0]); edge = base["half"] / max(abs(np.cos(th)), abs(np.sin(th)))
        rows[name] = dict(q=[round(float(x), 1) for x in np.degrees(q)], tau=[round(float(x), 3) for x in tau],
                          frac_rated=[round(float(abs(tau[j]) / RATED[j]), 2) for j in range(NJ)],
                          com_r_mm=round(r_com * 1000, 1), tip_margin_mm=round((edge - r_com) * 1000, 1),
                          tip_z_mm=round(float(d.site_xpos[0][2]) * 1000, 0), clear=clearance(m, d))
    return rows, mtot


PAIRS = None


def clearance(m, d):
    """Minimum distances (mm) by primitive-to-primitive math (mj_geomDistance): self (non-adjacent bodies), arm-desk, arm-base."""
    global PAIRS
    if PAIRS is None:
        PAIRS = []
        for a in range(m.ngeom):
            for b in range(a + 1, m.ngeom):
                ba, bb = m.geom_bodyid[a], m.geom_bodyid[b]
                if ba == bb or m.body_parentid[bb] == ba or m.body_parentid[ba] == bb: continue
                na, nb = m.geom(a).name, m.geom(b).name
                if {na, nb} <= {"desk", "plate", "ballast", "pedestal", "g0"}: continue
                if "g0" in (na, nb) and ("g1" in (na, nb)): continue
                kind = "desk" if "desk" in (na, nb) else ("base" if {na, nb} & {"plate", "ballast", "pedestal", "g0"} else "self")
                PAIRS.append((a, b, kind, f"{na}-{nb}"))
    out = dict(self=(1e9, ""), desk=(1e9, ""), base=(1e9, ""))
    for a, b, kind, nm in PAIRS:
        dist = mujoco.mj_geomDistance(m, d, a, b, 0.5, None)
        if dist < out[kind][0]: out[kind] = (dist, nm)
    return {k: [round(v[0] * 1000, 1), v[1]] for k, v in out.items()}


def workspace_sweep(n=20000, seed=1):
    """Random joint sets inside the servo limits: how much of the joint space collides, and with what."""
    A = Arm(base_free=False); m, d = A.m, A.d; rng = np.random.default_rng(seed)
    cnt = dict(free=0, self=0, desk=0, base=0); pairs = {}; worst_free = 1e9
    for _ in range(n):
        q = LIM[:, 0] + rng.random(NJ) * (LIM[:, 1] - LIM[:, 0]); A.set_pose(q)
        c = clearance(m, d); bad = [k for k in c if c[k][0] < 0]
        if not bad: cnt["free"] += 1
        for k in bad:
            cnt[k] += 1; pairs[c[k][1]] = pairs.get(c[k][1], 0) + 1
    top = sorted(pairs.items(), key=lambda kv: -kv[1])[:6]
    return dict(n=n, pct={k: round(100 * v / n, 1) for k, v in cnt.items()}, top_pairs=[(k, round(100 * v / n, 1)) for k, v in top])


def summarize(log, t0=0.0):
    L = [r for r in log if r["t"] >= t0]
    tau = np.array([r["tau"] for r in L]); gear = np.array([r["gear"] for r in L])
    hits = {}
    for r in L:
        for a, b, dist in r["hits"]:
            k = f"{a}-{b}"; hits[k] = min(hits.get(k, 0), dist)
    return dict(peak_tau=[round(float(x), 2) for x in np.abs(tau).max(0)], peak_frac_stall=round(float((np.abs(tau).max(0) / STALL).max()), 2),
                rms_frac_rated=[round(float(x), 2) for x in np.sqrt((tau ** 2).mean(0)) / RATED],
                peak_gear=[round(float(x), 2) for x in np.abs(gear).max(0)], gear_frac_limit=round(float((np.abs(gear).max(0) / GEAR_LIMIT).max()), 2),
                clutch_frac=round(float((np.abs(gear).max(0) / CLUTCH).max()), 2),
                peak_current_A=round(float(max(r["cur"] for r in L)), 2), mean_current_A=round(float(np.mean([r["cur"] for r in L])), 2),
                max_tilt_deg=round(float(max(r["tilt"] for r in L)), 3), slide_mm=round(float(max(r["slide"] for r in L) * 1000), 2),
                contacts={k: round(v * 1000, 2) for k, v in hits.items()})


def poweroff_drop(pose, case, T=3.0, lean=0.0):
    """Hold a pose powered, cut the power, watch 3 s.  Returns what moved and what it hit."""
    A = Arm(backdrive=case); q = POSES[pose].copy(); q[0] += lean; A.set_pose(q); A.run(0.5, pose)
    q_hold = A.q.copy(); tip0 = A.d.site_xpos[0].copy(); n0 = len(A.log)
    A.power = False; A.run(T, pose + " (power off)")
    L = A.log[n0:]; s = summarize(L)
    moved = float(np.degrees(np.abs(A.q - q_hold).max())); drop = float(tip0[2] - min(r["tip"][2] for r in L))
    desk_hit = [k for k in s["contacts"] if "desk" in k or "plate" in k or "ballast" in k]
    vimp = max((r["tipv"] for r in L), default=0.0)
    return dict(moved_deg=round(moved, 1), tip_drop_mm=round(drop * 1000, 0), tip_speed_max=round(float(vimp), 2), contacts=s["contacts"],
                hand_on_desk=bool(desk_hit), gear_frac_limit=s["gear_frac_limit"], clutch_frac=s["clutch_frac"], max_tilt_deg=s["max_tilt_deg"],
                slide_mm=s["slide_mm"], end_tip_z_mm=round(float(A.d.site_xpos[0][2]) * 1000, 0), A=A)


def hold_angles():
    """Stand tall, power off: how far can the whole arm lean before gravity beats the back-drive friction at the root?"""
    A = Arm(base_free=False); out = {}
    for case, fr in BACKDRIVE.items():
        lo = 0.0
        for a in np.arange(0.25, 55, 0.25):
            q = np.zeros(NJ); q[0] = np.radians(a); A.set_pose(q)
            if np.any(np.abs(A.d.qfrc_bias[:NJ]) > fr): break
            lo = a
        out[case] = lo
    return out


def mission(case="mid"):
    A = Arm(backdrive=case); A.set_pose(POSES["stand tall"])
    seq = ["stand tall", "balanced S", "lean 20", "question mark", "cobra (hand level)", "side lean", "stand tall", "reach flat out", "reach + yaw left",
           "reach + yaw right", "reach flat out", "look down at desk", "stand tall"]
    marks = []; cuts = {}
    A.run(1.0, "stand tall")
    for name in seq:
        marks.append((round(A.d.time, 2), name)); A.move(POSES[name], hold=1.2, mode=name)
    n_on = len(A.log)

    def cut(label, T=3.0):
        n = len(A.log); q_a = A.q.copy(); marks.append((round(A.d.time, 2), label)); A.power = False; A.run(T, label)
        cuts[label] = dict(summarize(A.log[n:]), moved_deg=round(float(np.degrees(np.abs(A.q - q_a).max())), 2))
        A.power = True; A.qd = A.q.copy()

    def go(name, label):
        n = len(A.log); marks.append((round(A.d.time, 2), label)); A.move(POSES[name], hold=1.2, mode=label); cuts[label] = summarize(A.log[n:])

    go("reach flat out", "reach flat out (before the cut)"); cut("POWER OFF in the reach")
    go("stand tall", "power on: stand back up"); cut("POWER OFF standing tall")
    go("Z-park (on its stops)", "fold into Z-park"); cut("POWER OFF in Z-park")
    go("stand tall", "power on: unfold and stand")
    res = dict(powered=summarize(A.log[:n_on]), cuts=cuts)
    modes = {}
    for r in A.log[:n_on]:
        modes.setdefault(r["mode"], []).append(r)
    res["modes"] = {k: dict(peak_frac_stall=round(float(max((np.abs(r["tau"]) / STALL).max() for r in v)), 2),
                            rms_frac_rated=round(float((np.sqrt(np.mean([r["tau"] ** 2 for r in v], 0)) / RATED).max()), 2),
                            peak_current_A=round(float(max(r["cur"] for r in v)), 2),
                            contacts=sorted({f"{a}-{b}" for r in v for a, b, _ in r["hits"]}),
                            max_tilt_deg=round(float(max(r["tilt"] for r in v)), 3)) for k, v in modes.items()}
    return A, res, marks


def base_sizing():
    """Static tip margin of candidate bases in the worst pose (reach flat out, also at 45 deg to the square)."""
    out = []
    for half in (0.09, 0.11, 0.13, 0.15):
        for ballast in (0.0, 1.134, 2.268):
            b = dict(BASE, half=half, ballast=ballast)
            A = Arm(base_free=False, base=b); m, d = A.m, A.d; A.set_pose(POSES["reach flat out"])
            mt = sum(m.body_mass); com = sum(m.body_mass[i] * d.xipos[i] for i in range(m.nbody)) / mt
            # dynamic allowance: arm swung at 2 rad/s^2 or dropped: budget x 1.5 on the overhang
            out.append(dict(side_mm=round(half * 2000), ballast_kg=ballast, total_kg=round(float(mt), 2), com_x_mm=round(float(com[0]) * 1000, 1),
                            margin_mm=round(float(half - com[0]) * 1000, 1), factor=round(float(half / com[0]), 2)))
    return out


if __name__ == "__main__":
    R = {}
    parts, org, end = link_masses()
    R["look_clear_mm"] = round(fit_look() * 1000, 1)
    R["masses_g"] = dict(links=[round(inertial(p)[0] * 1000, 1) for p in parts], moving_arm_with_hand=round(sum(inertial(p)[0] for p in parts[1:]) * 1000, 1))
    R["static"], mt = static_table(); R["total_kg"] = round(float(mt), 2)
    R["base_sizing"] = base_sizing()
    R["hold_angle_deg"] = {k: float(v) for k, v in hold_angles().items()}
    R["workspace"] = workspace_sweep()
    R["poweroff"] = {}
    for pose in POSES:
        R["poweroff"][pose] = {}
        for case in BACKDRIVE:
            r = poweroff_drop(pose, case); r.pop("A"); R["poweroff"][pose][case] = r
    R["stand_lean"] = {f"{a} deg": {case: {k: v for k, v in poweroff_drop("stand tall", case, lean=np.radians(a)).items() if k in ("moved_deg", "tip_drop_mm", "tip_speed_max", "hand_on_desk", "gear_frac_limit", "clutch_frac", "max_tilt_deg", "slide_mm")}
                                for case in BACKDRIVE} for a in (1, 3, 8)}
    A, res, marks = mission("mid"); R["mission"] = res; R["marks"] = marks
    hud = [dict(t=round(r["t"], 2), mode=r["mode"], power=bool(r["power"]), frac=[round(float(abs(r["tau"][j]) / STALL[j]), 2) for j in range(NJ)],
                rated=[round(float(abs(r["tau"][j]) / RATED[j]), 2) for j in range(NJ)],
                cur=round(r["cur"], 2), tilt=round(r["tilt"], 2), hit=sorted({f"{a}-{b}" for a, b, _ in r["hits"]}), tipz=round(float(r["tip"][2]) * 1000))
           for r in A.log[::100]]
    np.savez_compressed("arm_desk_frames.npz", F=np.array(A.frames, np.float32))
    json.dump(dict(hud=hud, marks=marks), open("arm_desk_hud.json", "w"))
    open("arm_desk.xml", "w").write(A.xml)
    json.dump(R, open("arm_desk_results.json", "w"), indent=1)
    print({k: R[k] for k in ("look_clear_mm", "masses_g", "total_kg", "hold_angle_deg", "workspace")})
    for k, v in R["static"].items(): print(f"{k:22s} q {v['q']} rated {max(v['frac_rated'])} {v['frac_rated']} tipmargin {v['tip_margin_mm']} tipz {v['tip_z_mm']} clear {v['clear']}")
    for k, v in R["mission"]["modes"].items(): print(f"{k:22s} {v}")
    print("powered", R["mission"]["powered"])
    for k, v in R["mission"]["cuts"].items(): print(k, v)
    for p, v in R["poweroff"].items():
        for c, r in v.items(): print(f"OFF {p:22s} {c:4s} moved {r['moved_deg']:6.1f} drop {r['tip_drop_mm']:5.0f} v {r['tip_speed_max']:.2f} desk {r['hand_on_desk']} gear {r['gear_frac_limit']} clutch {r['clutch_frac']} tilt {r['max_tilt_deg']} slide {r['slide_mm']} endz {r['end_tip_z_mm']} {list(r['contacts'])}")
    for k, v in R["stand_lean"].items(): print("lean", k, v)
    print("duration", A.d.time, "frames", len(A.frames))
