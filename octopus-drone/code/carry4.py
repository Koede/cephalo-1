"""Sidecar carry: Cephalo-1 hovers beside a pedestal, lifts a 0.5 kg shoebox off it with its two right arms (5 + 6),
turns it flat, tucks it onto a cradle made of those two arms, while the six flying arms slide into a sidecar pose
toward the box so the thrust centre follows the weight.  Then it flies 1.6 m and puts the box on a second pedestal.
Robot: rev 4 + XL claw-props + 2 packs (flex4 / flexsim4).  Right = -y, forward = +x.  Body frame unless noted.
python3 carry4.py poses    carrier poses (reach / lift / flat / cradle, CMA-ES) -> carry_carrier.npz
python3 carry4.py flyers   grid search of the six flying arms' sidecar pose -> carry_flyers.npz  (the flight uses
                           fly_pose(0.14, 0.14, 0.06, -0.06): a little less authority than the grid's best, but 78 mm
                           between discs instead of 44 mm)
python3 carry4.py path     carrier joint paths + clearances along them -> carry_poses.npz
python3 carry4.py run      full-robot MuJoCo flight -> flexsim_carry.npz / .json, carry_box.npz
python3 carry4.py check    clearances incl. the box and the pedestals -> flexsim_carry_clear.json
Video: python3 flex_video.py chunk carry <i> <n>, then join1 carry <n> cephalo1_sidecar_carry.mp4
"""
import os, sys, json
os.environ.setdefault("CEPH_PROP", "xl"); os.environ.setdefault("CEPH_PACKS", "2")
import numpy as np
import cephalo4 as C
import flex4 as F
import body4 as B4
import states4 as ST
import flexodd4 as O

D = C.DEG
CAR = (5, 6)                                   # carrying arms (rotors stopped, claws folded into hands)
FLY = [i for i in range(8) if i not in CAR]
M_BOX = 0.5
BOX = np.array([0.30, 0.15, 0.10])             # shoebox L x W x H (box axes bx, by, bz)
HALF = BOX / 2
HAND = C.foot_drop()                           # hand point: the folded fingertips, beyond the spigot (m)
MIR = np.array([1, -1, 1, -1, 1, -1, 1, -1.0]) # arm 5 = mirror image of arm 6 (yaw joints change sign)
# box orientations (columns = box axes in the body frame)
R_STAND = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0.0]])        # bx up, by along +x, bz along +y
def Rx(a):
    c, s = np.cos(a), np.sin(a); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
def R_box(theta):                              # 0 = standing on end, 90 deg = flat with bx pointing outward (-y)
    return Rx(theta) @ R_STAND
GRIP_B = np.array([[0.06, -HALF[1], 0.0], [0.06, HALF[1], 0.0]])   # grip points on the two W faces (box frame): arm 5, arm 6
Y_PED = -0.56                                  # pedestal / standing box centre line
G_REACH = np.array([0.0, Y_PED, 0.02])         # midpoint between the hands at the grasp
G_LIFT = G_REACH + [0, 0, 0.08]
G_CRADLE = np.array([0.0, -0.41, 0.114])       # ... with the box flat on the cradle
Z_RAIL_TOP = G_CRADLE[2] - HALF[2] - 0.002     # box bottom rests 2 mm above this (rail tops)


def box_centre(g_mid, theta):
    return g_mid - R_box(theta) @ np.array([0.06, 0, 0])


def obb_dist(P, c, R, half=HALF):
    """Signed distance from points P to the box (centre c, axes R columns)."""
    q = np.abs((P - c) @ R) - half
    out = np.linalg.norm(np.clip(q, 0, None), axis=1)
    return np.where((q < 0).all(1), q.max(1), out)


def hand_of(i, q):
    _, _, R, p = B4.fk(i, q, F.Z3, F.I3)
    return p + R[:, 0] * HAND, R[:, 0]


def arm_box(i, q, c, R, s_max=None):
    """Clearance of arm i's structure (up to arc length s_max) to the box."""
    P, r, _ = ST.arm_pts(i, F.Z3, F.I3, q, np.zeros(8))
    ss = np.linspace(C.S_J[0] + 0.015, C.SPIGOT, 36)
    sel = np.concatenate([ss < (C.S_J[7] - 0.01 if s_max is None else s_max), [False] * 3])
    return obb_dist(P[sel], c, R) - r[sel], P[sel], r[sel], ss[sel[:36]]


def carrier_cost(q, g_mid, theta, cradle=False, full=False):
    """Arm 6 holding the box by its +x grip point; arm 5 is the mirror image."""
    R = R_box(theta); c = box_centre(g_mid, theta); grip = g_mid + [HALF[1], 0, 0]
    tip, u = hand_of(6, q)
    e = np.linalg.norm(tip - grip)
    d, P, r, ss = arm_box(6, q, c, R)
    Pa, ra, _ = ST.arm_pts(6, F.Z3, F.I3, q, np.zeros(8))
    cb = C.body_clearance(Pa, ra, F.Z3).min(); mid = (Pa[:, 0] - ra).min()
    tau = np.abs(C.joint_torques(6, q, F.Z3, F.I3, np.array([[0, 0, -M_BOX * C.G / 2]]), np.array([tip]))) / C.STALL
    J = 3000 * e * e + 3.0 * max(0.25 - u @ np.array([-1.0, 0, 0]), 0) ** 2 + 4000 * np.sum(np.clip(0.004 - d, 0, None) ** 2)
    J += 3000 * max(0.014 - cb, 0) ** 2 + 3000 * max(0.012 - mid, 0) ** 2 + 2.0 * max(tau.max() - 0.6, 0) ** 2 + 1e-3 * np.sum(q ** 2)
    sup = 0
    if cradle:      # rails: arm points under the box footprint should sit just under its bottom face
        loc = (P - c) @ R
        under = (np.abs(loc[:, 0]) < HALF[0]) & (np.abs(loc[:, 1]) < HALF[1] + 0.01) & (ss > 0.10) & (ss < 0.30)
        gap = (c[2] - HALF[2]) - (P[:, 2] + r)
        k = (ss > 0.12) & (ss < 0.27)
        J += 300 * np.sum((gap[k] - 0.002) ** 2) + 50 * np.sum(np.clip(np.abs(loc[k, 1]) - (HALF[1] - 0.01), 0, None) ** 2)
        sup = int((under & (np.abs(gap - 0.002) < 0.004)).sum())
    if full: return dict(J=J, e=e, appr=float(u @ np.array([-1.0, 0, 0])), box=float(d.min()), body=float(cb), mid=float(mid), tau=float(tau.max()), sup=sup)
    return J


def solve_carrier(g_mid, theta, cradle, seeds, iters=140, pop=16):
    import cma
    best = None
    lo, hi = C.LIM[:, 0] + 0.01, C.LIM[:, 1] - 0.01
    for k, s in enumerate(seeds):
        es = cma.CMAEvolutionStrategy(np.radians(s), 0.25, dict(popsize=pop, seed=k + 1, verbose=-9, bounds=[list(lo), list(hi)]))
        for _ in range(iters):
            X = es.ask(); es.tell(X, [carrier_cost(np.array(x), g_mid, theta, cradle) for x in X])
        x = np.array(es.result.xbest); J = carrier_cost(x, g_mid, theta, cradle)
        if best is None or J < best[0]: best = (J, x)
    return best[1], carrier_cost(best[1], g_mid, theta, cradle, full=True)


def full_Q(q6, Qfly):
    Q = Qfly.copy(); Q[6] = q6; Q[5] = q6 * MIR
    return Q


def fly_pose(s47, s03, s12, dz):
    """Six flying arms: tulip hubs shifted toward the box side (-y) by s (per mirror pair) and by dz in height."""
    T = F.mode_Q("TULIP"); Q = T.copy()
    for pair, sh in (((4, 7), s47), ((0, 3), s03), ((1, 2), s12)):
        q, e, ea, sc = O.hub_xyz(pair[1] if pair != (4, 7) else 7, F.hub_of(pair[1] if pair != (4, 7) else 7, T[0])[0] * 0 + F.hub_of(pair[1] if pair != (4, 7) else 7, T[pair[1] if pair != (4, 7) else 7])[0] + [0, -sh, dz], soft=True)
        a, b = pair
        # arms a and b are mirror images in the plane x = 0 (4 <-> 7, 0 <-> 3, 1 <-> 2)
        hi = b if pair != (4, 7) else 7; lo_ = a if pair != (4, 7) else 4
        Q[hi] = q; Q[lo_] = q * MIR
    return Q


def hover_with_box(Q, box_c, m=M_BOX):
    """Hover LP of flex4 with the box as a point mass at box_c (carriers' rotors off)."""
    g = F.check_config(Q, CAR)
    W0 = C.W_ROBOT; com0 = g["com"].copy()
    try:
        g["com"] = (com0 * C.M_ROBOT + m * np.asarray(box_c)) / (C.M_ROBOT + m); C.W_ROBOT = (C.M_ROBOT + m) * C.G
        r = F.hover_lp_caps(Q, g, CAR, True, 1.0)
    finally:
        C.W_ROBOT = W0
    g["com"] = com0; r["geo"] = g; r["geo_ok"] = F.geometry_ok(g)
    return r


def box_clear(Q, c, R):
    """Box vs flying arms and their discs, and vs the body (m)."""
    d = 9.0
    for i in FLY:
        P, r, _ = ST.arm_pts(i, F.Z3, F.I3, Q[i], np.zeros(8)); d = min(d, float((obb_dist(P, c, R) - r).min()))
        h, u = F.hub_of(i, Q[i]); d = min(d, float(obb_dist(F.disc_pts(h, u), c, R).min()))
    th = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    body = np.array([[0.125 * np.cos(a) * np.sqrt(max(1 - (z / 0.15) ** 2, 0)), 0.125 * np.sin(a) * np.sqrt(max(1 - (z / 0.15) ** 2, 0)), z + 0.006] for a in th for z in (0, 0.05, 0.10, 0.14)])
    return min(d, float(obb_dist(body, c, R).min()))


# ------------------------------------------------------------------ carrier path tables (arm 6; arm 5 mirrors)
G_VIA = G_CRADLE + [0, 0, 0.06]            # the box comes in above the rails, then is lowered onto them
PRE_OUT = 0.035                            # pre-grasp: hands this far outside the box faces
N_TAB = 41


def _follow(q0, qa, qb, gfun, n=N_TAB, w_reg=0.3):
    """Joint path with the hand of arm 6 on gfun(u) (hand midpoint + half the box width) and the posture blending
    from qa to qb."""
    out = np.zeros((n, 8)); q = q0.copy()
    for k, u in enumerate(np.linspace(0, 1, n)):
        qn = qa + (qb - qa) * u; tgt = gfun(u) + [HALF[1], 0, 0]
        for _ in range(8):
            q = B4.ik(6, tgt, None, q, qn, F.Z3, F.I3, lead=HAND, iters=3, w_reg=w_reg)
        out[k] = q
    return out


def build_tables():
    Cq = np.load("carry_carrier.npz"); T = {}
    lin = lambda a, b: (lambda u: a + (b - a) * u)
    q_pre = Cq["reach"].copy()
    for _ in range(10):
        q_pre = B4.ik(6, G_REACH + [HALF[1] + PRE_OUT, 0, 0], None, q_pre, Cq["reach"], F.Z3, F.I3, lead=HAND, iters=3, w_reg=0.3)
    T["pre"] = q_pre
    T["close"] = _follow(q_pre, q_pre, Cq["reach"], lambda u: G_REACH + [PRE_OUT * (1 - u), 0, 0])
    T["lift"] = _follow(T["close"][-1], Cq["reach"], Cq["lift"], lin(G_REACH, G_LIFT))
    T["rot"] = _follow(T["lift"][-1], Cq["lift"], Cq["flat"], lambda u: G_LIFT)
    tuck_g = lambda u: (G_LIFT + (G_VIA - G_LIFT) * F_mj(u / 0.72)) if u < 0.72 else (G_VIA + (G_CRADLE - G_VIA) * F_mj((u - 0.72) / 0.28))
    T["tuck"] = _follow(T["rot"][-1], Cq["flat"], Cq["cradle"], tuck_g)
    T["tuck_g"] = np.array([tuck_g(u) for u in np.linspace(0, 1, N_TAB)])
    return T


def F_mj(u):
    u = np.clip(u, 0, 1); return u ** 3 * (10 - 15 * u + 6 * u * u)


def tab_q(tab, u):
    x = np.clip(u, 0, 1) * (len(tab) - 1); k = min(int(x), len(tab) - 2); a = x - k
    return tab[k] * (1 - a) + tab[k + 1] * a


def path_report(T, Qf):
    """Clearances along the carrier path: arm 6 vs the box, vs the mid-plane (arm 5), vs the body; box vs flyers."""
    rows = []
    for name, th_fun, g_fun in (("close", lambda u: 0.0, lambda u: G_REACH), ("lift", lambda u: 0.0, lambda u: G_REACH + (G_LIFT - G_REACH) * u),
                                ("rot", lambda u: np.pi / 2 * F_mj(u), lambda u: G_LIFT), ("tuck", lambda u: np.pi / 2, lambda u: T["tuck_g"][int(round(u * (N_TAB - 1)))])):
        w = dict(box=9.0, mid=9.0, body=9.0, fly=9.0, hand=0.0, tau=0.0)
        for k, u in enumerate(np.linspace(0, 1, N_TAB)):
            q = T[name][k]; th = th_fun(u); g = g_fun(u); c = box_centre(g, th); R = R_box(th)
            d, P, r, ss = arm_box(6, q, c, R)
            Pa, ra, _ = ST.arm_pts(6, F.Z3, F.I3, q, np.zeros(8))
            tip, _ = hand_of(6, q)
            w["box"] = min(w["box"], float(d.min())); w["mid"] = min(w["mid"], float((Pa[:, 0] - ra).min())); w["body"] = min(w["body"], float(C.body_clearance(Pa, ra, F.Z3).min()))
            w["fly"] = min(w["fly"], box_clear(Qf, c, R)); w["hand"] = max(w["hand"], float(np.linalg.norm(tip - (g + [HALF[1] + (PRE_OUT * (1 - u) if name == "close" else 0), 0, 0]))))
            w["tau"] = max(w["tau"], float((np.abs(C.joint_torques(6, q, F.Z3, F.I3, np.array([[0, 0, -M_BOX * C.G / 2]]), np.array([tip]))) / C.STALL).max()))
            Q = full_Q(q, Qf); gc = F.check_config(Q, CAR)
            for kk in ("arm", "disc_arm"): w[kk] = min(w.get(kk, 9.0), float(gc[kk]))
        rows.append((name, w))
        print(f"{name:6s} " + " ".join(f"{k} {v * 1000:.0f} mm" if k != "tau" else f"servo {v:.2f}" for k, v in w.items()), "| joint step max", f"{np.degrees(np.abs(np.diff(T[name], axis=0)).max()):.1f} deg")
    return rows


# ------------------------------------------------------------------ full-robot flight
Z_HOVER = 1.00
PED_R, DEST_X = 0.09, 1.60
Z_PED = Z_HOVER + G_REACH[2] - 0.06 - HALF[0]            # pedestal top: the standing box's bottom at the grasp height
I_BOX = M_BOX / 12 * np.array([BOX[1] ** 2 + BOX[2] ** 2, BOX[0] ** 2 + BOX[2] ** 2, BOX[0] ** 2 + BOX[1] ** 2])
# timeline (s)
T_PARK, T_PRE, T_CLOSE, T_LIFT, T_ROT, T_TUCK = 1.0, 3.4, 4.1, 5.4, 7.3, 10.0
T_FLY0, T_FLY1 = 10.8, 16.0
TIE_REST = 0.3                                # grasp stiffness while the box sits on the arms (hands only steady it)
T_UNTUCK, T_UNROT, T_LOWER, T_RELEASE, T_OPEN, T_HOME, T_END = 19.4, 21.3, 22.8, 23.2, 23.9, 27.9, 29.4


def make_sim():
    import mujoco
    import sim4 as S4
    import flexsim4 as FS
    q = np.zeros(4); mujoco.mju_mat2Quat(q, R_STAND.ravel())
    S4.EXTRA_XML = (f'<body name="box" pos="0 {Y_PED} {Z_PED + HALF[0]:.4f}" quat="{q[0]:.6f} {q[1]:.6f} {q[2]:.6f} {q[3]:.6f}"><freejoint name="boxj"/>'
                    f'<geom name="box" type="box" size="{HALF[0]} {HALF[1]} {HALF[2]}" mass="{M_BOX}" contype="4" conaffinity="4" friction="0.8 0.01 0.001"/></body>'
                    + "".join(f'<geom name="ground_ped{k}" type="cylinder" fromto="{x} {Y_PED} 0 {x} {Y_PED} {Z_PED:.4f}" size="{PED_R}" contype="4" conaffinity="4" friction="0.8 0.01 0.001"/>'
                              for k, x in enumerate((0.0, DEST_X))))

    class Carry(FS.Flex):
        def __init__(self):
            super().__init__(Z_HOVER)
            m, d = self.m, self.d
            self.hold_axis = True
            self.bid = m.body("box").id; self.bq = m.joint("boxj").qposadr[0]; self.bd = m.joint("boxj").dofadr[0]
            d.qpos[self.bq:self.bq + 3] = [0, Y_PED, Z_PED + HALF[0] + 0.0005]; d.qpos[self.bq + 3:self.bq + 7] = q
            mujoco.mj_forward(m, d)
            P = np.load("carry_poses.npz"); self.T = {k: P[k] for k in P.files}
            self.park = np.ones(8); self.tie = 0.0; self.theta = 0.0; self.g_mid = G_REACH.copy(); self.car_on = False
            self.q6 = F.q_track(F.Z_TULIP).copy(); self.corr = np.zeros(3); self.tie_mm = 0.0; self.anchor = None
            self.g["lean_max"] = np.radians(15); self.lean_next = np.radians(15); self.breath = 0.5
            self.box_log = []; self.rail_f = 0.0; self.tie_fz = 0.0; self.ff_prev = np.zeros(2)
            # the box can rest on the two carrying arms: their link capsules collide with it (not the hands: those hold
            # it through the grasp ties)
            self.rail_geoms = set()
            for i in CAR:
                for k in range(C.NJ):
                    b = m.body(f"b{i}_{k}").id
                    for g in range(m.ngeom):
                        if m.geom_bodyid[g] == b and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_CAPSULE:
                            m.geom_contype[g] = 4; m.geom_conaffinity[g] = 4; m.geom_friction[g] = [0.8, 0.01, 0.001]; self.rail_geoms.add(g)
                            if hasattr(m, "body_contype"):          # MuJoCo >= 3 keeps per-body masks for the broad phase
                                m.body_contype[b] |= 4; m.body_conaffinity[b] |= 4
            self.box_geom = m.geom("box").id

        # ---- rotor parking for the carrying arms
        def update_caps(self):
            super().update_caps()
            self.capfrac = self.capfrac * self.park

        def sense(self):
            super().sense()
            m, d = self.m, self.d; f = 0.0; out = np.zeros(6)
            for j in range(d.ncon):                    # normal force between the box and the two arms' links
                c = d.contact[j]
                if (c.geom1 == self.box_geom and c.geom2 in self.rail_geoms) or (c.geom2 == self.box_geom and c.geom1 in self.rail_geoms):
                    mujoco.mj_contactForce(m, d, j, out); f += abs(out[0])
            self.rail_f = f
            self.box_log.append((d.time, f, self.tie_mm, self.tie))

        def set_park(self, t):
            if t < T_HOME:
                p = 1 - F_mj((t - T_PARK) / 0.8)
                if p <= 0 and not self.known:
                    for i in CAR: self.dead[i] = t
                    self.known |= set(CAR); self.g["mz_alloc"] = 0.0
            else:
                if self.known:
                    for i in CAR: self.dead.pop(i, None); self.t_in[i] = t
                    self.known -= set(CAR)
                p = F_mj((t - T_HOME) / 0.8)
            for i in CAR: self.park[i] = p

        # ---- carrier arm plan: (arm 6 joint angles, hand midpoint target in the body frame, box angle, tie on)
        def carrier_plan(self, t):
            T = self.T; u = lambda a, b: F_mj((t - a) / (b - a))
            if t < T_PARK: return None
            if t < T_PRE: return self.q_start + (T["pre"] - self.q_start) * u(T_PARK, T_PRE), None, 0.0, 0.0
            if t < T_CLOSE: return tab_q(T["close"], u(T_PRE, T_CLOSE)), G_REACH, 0.0, 0.0
            if t < T_LIFT: return tab_q(T["lift"], u(T_CLOSE + 0.2, T_LIFT)), G_REACH + (G_LIFT - G_REACH) * u(T_CLOSE + 0.2, T_LIFT), 0.0, 0.05 + 0.95 * u(T_CLOSE + 0.2, T_LIFT - 0.3)
            if t < T_ROT: return tab_q(T["rot"], u(T_LIFT, T_ROT)), G_LIFT, np.pi / 2 * u(T_LIFT, T_ROT), 1.0
            if t < T_TUCK: return tab_q(T["tuck"], u(T_ROT, T_TUCK)), tab_q(T["tuck_g"], u(T_ROT, T_TUCK)), np.pi / 2, 1.0 - (1 - TIE_REST) * u(T_TUCK - 0.8, T_TUCK)
            if t < T_FLY1 + 0.8: return T["tuck"][-1], G_CRADLE, np.pi / 2, TIE_REST
            if t < T_UNTUCK: return tab_q(T["tuck"], 1 - u(T_FLY1 + 0.8, T_UNTUCK)), tab_q(T["tuck_g"], 1 - u(T_FLY1 + 0.8, T_UNTUCK)), np.pi / 2, TIE_REST + (1 - TIE_REST) * u(T_FLY1 + 0.8, T_FLY1 + 1.6)
            if t < T_UNROT: return tab_q(T["rot"], 1 - u(T_UNTUCK, T_UNROT)), G_LIFT, np.pi / 2 * (1 - u(T_UNTUCK, T_UNROT)), 1.0
            if t < T_LOWER: return tab_q(T["lift"], 1 - u(T_UNROT, T_LOWER)), G_LIFT + (G_REACH - [0, 0, 0.004] - G_LIFT) * u(T_UNROT, T_LOWER), 0.0, 1.0
            if t < T_RELEASE: return T["lift"][0], G_REACH - [0, 0, 0.004], 0.0, 1.0 - u(T_LOWER, T_RELEASE)
            if t < T_OPEN: return tab_q(T["close"], 1 - u(T_RELEASE, T_OPEN)), None, 0.0, 0.0
            if t < T_HOME: return T["pre"] + (F.q_track(F.Z_TULIP) - T["pre"]) * u(T_OPEN, T_HOME), None, 0.0, 0.0
            return None

        def fly_arms(self, t, dt):
            self.set_park(t)
            if not self.car_on and t >= T_PARK:
                self.car_on = True; self.q_start = self.q_cmd[6].copy()
            pl = self.carrier_plan(t) if self.car_on else None
            if pl is None and self.car_on and t >= T_HOME:         # hand the two arms back to the flight controller
                self.car_on = False
                for i in CAR:
                    self.q_base[i] = self.q_cmd[i].copy(); self.q_geo[i] = self.q_cmd[i].copy(); self.dq_air[i] = 0.0
                self.specs = [self.q_cmd[i].copy() for i in range(8)]
                self.morph_to(t, [F.Z_TULIP] * 8, T=1.0, stagger=0.0)
            if pl is not None:
                q6, g, th, tie = pl
                d = self.d; pb = d.xpos[self.torso]; Rb = d.xmat[self.torso].reshape(3, 3)
                # world anchor -> small correction of the hand targets (the body drifts a centimetre or so):
                # at the pickup the hands go where the box really is; at the set-down, where the second pedestal is
                want = None
                if g is not None and t < T_LIFT:
                    Rbx = d.xmat[self.bid].reshape(3, 3); want = Rb.T @ (d.xpos[self.bid] + Rbx @ np.array([0.06, 0, 0]) - pb) - G_REACH; wgt = 1 - F_mj((t - T_CLOSE - 0.2) / (T_LIFT - T_CLOSE - 0.2))
                elif g is not None and T_UNTUCK <= t < T_OPEN:
                    want = Rb.T @ (np.array([DEST_X, Y_PED, Z_PED + HALF[0] + 0.06]) - pb) - G_REACH; want[2] = 0.0; wgt = F_mj((t - T_UNTUCK) / 1.5)
                if want is not None: self.corr += (np.clip(want, -0.04, 0.04) * wgt - self.corr) * min(1, dt / 0.15)
                else: self.corr *= (1 - min(1, dt / 0.3))
                q6c, q5c = q6.copy(), q6 * MIR
                if g is not None and np.linalg.norm(self.corr) > 1e-4:
                    for _ in range(2):
                        q6c = B4.ik(6, g + self.corr + [HALF[1] + (PRE_OUT * (1 - F_mj((t - T_PRE) / (T_CLOSE - T_PRE))) if t < T_CLOSE else 0), 0, 0], None, q6c, q6, F.Z3, F.I3, lead=HAND, iters=3, w_reg=0.3)
                        q5c = B4.ik(5, g + self.corr - [HALF[1] + (PRE_OUT * (1 - F_mj((t - T_PRE) / (T_CLOSE - T_PRE))) if t < T_CLOSE else 0), 0, 0], None, q5c, q6 * MIR, F.Z3, F.I3, lead=HAND, iters=3, w_reg=0.3)
                self.q_car = {6: q6c, 5: q5c}; self.theta = th; self.tie = tie
                self.payload = M_BOX if (T_CLOSE + 0.2 <= t < T_RELEASE) else 0.0
                for i in CAR: self.override[i] = self.q_car[i]
            super().fly_arms(t, dt)

        # ---- grasp ties: each hand holds its grip point on the box (spring-damper, as quad4); the pinch also sets the
        #      box's attitude (rotational tie toward the planned angle, reacted on the two pods)
        def thrust(self, t):
            # feed-forward of the box's weight moment into the attitude trim: the robot knows where the box is (hands)
            # and how much of its weight it carries (grip load; here the tie force), so it does not wait for the
            # attitude integral to find the new trim.  The rotors must supply -(r x W); in body4 that is iatt = r x W.
            d0 = self.d; com = d0.subtree_com[self.torso]
            frac = 1.0 if (T_TUCK - 0.8 <= t < T_FLY1 + 1.6) else float(np.clip(self.tie_fz / (M_BOX * C.G), 0, 1))
            if not (T_CLOSE <= t < T_RELEASE + 0.5): frac = 0.0
            r = d0.xpos[self.bid] - com; W = M_BOX * C.G * frac
            ff = np.array([-r[1] * W, r[0] * W])
            self.iatt = self.iatt + (ff - self.ff_prev); self.ff_prev = ff
            super().thrust(t)
            self.tie_fz = 0.0
            if self.tie <= 0: return
            m, d = self.m, self.d
            po = d.xpos[self.bid]; Ro = d.xmat[self.bid].reshape(3, 3)
            vo = np.zeros(6); mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, self.bid, vo, 0)
            worst = 0.0
            for k, i in enumerate(CAR):
                Rp = d.xmat[self.pod[i]].reshape(3, 3); g = d.xpos[self.pod[i]] + Rp[:, 0] * HAND
                vh = np.zeros(6); mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, self.pod[i], vh, 0)
                pt = po + Ro @ GRIP_B[k]
                vg = vh[3:] + np.cross(vh[:3], g - d.xpos[self.pod[i]]); vp = vo[3:] + np.cross(vo[:3], pt - po)
                Fk = self.tie * (M_BOX * 60.0 ** 2 * (g - pt) + 2 * 0.7 * M_BOX * 60.0 * (vg - vp))
                d.xfrc_applied[self.bid, :3] += Fk; d.xfrc_applied[self.bid, 3:] += np.cross(pt - d.xipos[self.bid], Fk)
                d.xfrc_applied[self.pod[i], :3] -= Fk; d.xfrc_applied[self.pod[i], 3:] -= np.cross(g - d.xipos[self.pod[i]], Fk)
                worst = max(worst, float(np.linalg.norm(g - pt))); self.tie_fz += float(Fk[2])
            self.tie_mm = worst * 1000
            Rb = d.xmat[self.torso].reshape(3, 3)
            Re = (Rb @ R_box(self.theta)) @ Ro.T
            w = 0.5 * np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
            ang = np.arccos(np.clip((np.trace(Re) - 1) / 2, -1, 1)); sn = np.linalg.norm(w)
            rv = w * (ang / sn) if sn > 1e-6 else w
            wb = Rb @ d.qvel[3:6]
            tau = self.tie * (Ro @ (I_BOX * (40.0 ** 2 * (Ro.T @ rv) + 2 * 0.7 * 40.0 * (Ro.T @ (wb - vo[:3])))))
            d.xfrc_applied[self.bid, 3:] += tau
            for i in CAR: d.xfrc_applied[self.pod[i], 3:] -= tau / 2

    return Carry, FS


def script(FS):
    lab = FS.set_label
    def to_sidecar(S, t):
        Qf = S.T["Qf"]; S.morph_to(t, [Qf[i] if i in FLY else S.q_cmd[i].copy() for i in range(8)], T=2.2, stagger=0.0)
    def to_tulip_fly(S, t):
        S.morph_to(t, [F.Z_TULIP if i in FLY else S.q_cmd[i].copy() for i in range(8)], T=3.6, stagger=0.0)
    def fly(S, t):
        p, v, a = S.xyplan.at(t); S.xyplan = B4.Quintic(t, T_FLY1 - T_FLY0, p, p + np.array([DEST_X, 0.0]), v, a)
    s = [(T_PARK, lab("REACH", "arms 5 + 6 stop their rotors and reach for the box", "six flying arms slide into SIDECAR toward the box")), (T_PARK, to_sidecar),
         (T_CLOSE, lab("GRIP + LIFT", "two hands pinch the box and lift it 80 mm off the pedestal", "")),
         (T_LIFT, lab("TURN FLAT", "the box turns a quarter turn between the two hands", "")),
         (T_ROT, lab("TUCK", "the box comes in over the two arms and is lowered onto them", "")),
         (T_TUCK, lab("SIDECAR CARRY", "0.5 kg box cradled on arms 5 + 6; six rotors and the fan fly", "")),
         (T_FLY0, fly), (T_FLY0, lab("SIDECAR CARRY", "0.5 kg box cradled on arms 5 + 6; six rotors and the fan fly", f"flying {DEST_X:.1f} m to the second pedestal")),
         (T_FLY1 + 0.8, lab("PUT DOWN", "untuck, turn upright, lower onto the pedestal, let go", "")),
         (T_OPEN, lab("BACK TO 8 ROTORS", "arms 5 + 6 return to the flight pose and spin up", "")), (T_OPEN, to_tulip_fly)]
    return s, T_END


SEEDS_A = [[10, -20, 20, -30, -30, -40, 20, 0], [-10, -10, 30, 0, -20, -60, 0, -20], [20, -25, 0, 20, 30, -70, -30, 0], [0, 0, 20, -20, 20, -60, -20, -30]]
SEEDS_C = [[0, -28, 0, 0, -60, -60, 80, -40], [0, -25, 0, 30, -80, -80, 60, 0], [5, -28, -5, 40, 60, -90, -90, -40], [0, -28, 0, 60, -40, -90, 90, -60],
           [0, -20, 0, -40, -90, 60, 90, 40], [0, -28, 0, 20, 90, -60, -90, 60]]

if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "poses":
        out = {}
        for name, g, th, cr, seeds in (("reach", G_REACH, 0.0, False, SEEDS_A), ("lift", G_LIFT, 0.0, False, SEEDS_A), ("flat", G_LIFT, np.pi / 2, False, SEEDS_A),
                                       ("cradle", G_CRADLE, np.pi / 2, True, SEEDS_C)):
            q, r = solve_carrier(g, th, cr, seeds)
            out[name] = q
            print(name, np.degrees(q).round(0), {k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items()}, flush=True)
        np.savez("carry_carrier.npz", **out)
    elif cmd == "flyers":
        Cq = np.load("carry_carrier.npz"); best = None
        phases = [("reach", Cq["reach"], None, 0.0), ("lift", Cq["flat"], box_centre(G_LIFT, np.pi / 2), M_BOX), ("cradle", Cq["cradle"], box_centre(G_CRADLE, np.pi / 2), M_BOX)]
        for s47 in (0.06, 0.10, 0.14):
            for s03 in (0.06, 0.10, 0.14):
                for s12 in (0.02, 0.06, 0.10):
                    for dz in (-0.06, 0.0):
                        try: Qf = fly_pose(s47, s03, s12, dz)
                        except AssertionError: continue
                        row = []
                        for nm, q6, bc, m in phases:
                            r = hover_with_box(full_Q(q6, Qf), bc if bc is not None else np.zeros(3), m)
                            row.append((r["util"], r["auth"], r["geo_ok"]))
                        score = min(a for _, a, _ in row) - 10 * max(max(u for u, _, _ in row) - 0.85, 0) - (0 if all(g for _, _, g in row) else 100)
                        if best is None or score > best[0]: best = (score, (s47, s03, s12, dz), row)
                        print(s47, s03, s12, dz, " | ".join(f"{u:.2f}/{a:.1f}/{int(g)}" for u, a, g in row), flush=True)
        print("BEST", best)
        np.savez("carry_flyers.npz", Q=fly_pose(*best[1]), par=np.array(best[1]))
    elif cmd == "path":
        T = build_tables(); Qf = np.load("carry_flyers.npz")["Q"]
        path_report(T, Qf)
        np.savez("carry_poses.npz", Qf=Qf, **T)
    elif cmd == "run":
        import mujoco
        Carry, FS = make_sim()
        S = Carry()
        box = []
        _step = mujoco.mj_step
        sc, t_end = script(FS)
        frames, stats = S.run(sc, t_end)
        for k, st in stats.items():
            if not isinstance(st, dict): continue
            print(f"{k:22s} {st['t0']:5.1f}-{st['t1']:5.1f} s | pos err mean {st['exy_sum'] / max(st['n'], 1) * 100:4.1f} max {st['exy'] * 100:4.1f} cm | alt {st['ez'] * 100:4.1f} cm | tilt {st['tilt']:4.1f} | yaw {st['yaw']:4.1f} | "
                  f"rotors {st['fan_min']:4.1f}..{st['fan_max']:4.1f} N sat {st['sat']} | servo {st['servo']:.2f} | slip {st['slip']:.1f} | {st['vmin']:.1f} V {st['imax']:.0f} A")
        FS.save(frames, stats, S, "carry")
        Z = np.load("flexsim_carry.npz", allow_pickle=True)
        bp = Z["qpos"][:, S.bq:S.bq + 3]; bR = np.zeros((len(bp), 3, 3))
        for j in range(len(bp)):
            R = np.zeros(9); mujoco.mju_quat2Mat(R, Z["qpos"][j, S.bq + 3:S.bq + 7]); bR[j] = R.reshape(3, 3)
        L = np.array(S.box_log)
        np.savez("carry_box.npz", p=bp, R=bR, t=Z["t"], log=L)
        k = (L[:, 0] > T_TUCK + 0.3) & (L[:, 0] < T_FLY1 + 0.8)
        print(f"while carried: arms' links carry {L[k, 1].mean():.1f} N of the box's {M_BOX * C.G:.1f} N (min {L[k, 1].min():.1f}, max {L[k, 1].max():.1f}); hand-to-grip stretch max {L[k, 2].max():.1f} mm; whole run max {L[:, 2].max():.1f} mm")
        print("box end position", bp[-1].round(3), "want", [DEST_X, Y_PED, round(Z_PED + HALF[0], 3)], "| box up-axis z", bR[-1][2, 0].round(3))
    elif cmd == "check":
        import flex_checks as FC
        Z = np.load("flexsim_carry.npz", allow_pickle=True); B = np.load("carry_box.npz")
        w, _ = FC.check("flexsim_carry.npz")
        print(" | ".join(f"{k} {v[0] * 1000:.0f} mm (t {v[1]:.1f}, {v[2]})" for k, v in w.items()))
        res = dict(robot={k: v for k, v in w.items()})
        worst = dict(box_carrier=(9.0, 0.0), box_flyer=(9.0, 0.0), ped=(9.0, 0.0), rest=(9.0, 0.0)); peds = np.array([[0.0, Y_PED], [DEST_X, Y_PED]])
        for j in range(len(Z["t"])):
            t = float(Z["t"][j]); p, R, q, c, _ = ST.state(Z["qpos"][j])
            cb = R.T @ (B["p"][j] - p); Rb = R.T @ B["R"][j]                 # box in the body frame
            Q = q + c
            for i in CAR:                                                    # carrier structure (hand excluded) vs the box
                d, P, r, ss = arm_box(i, Q[i], cb, Rb)
                if d.min() < worst["box_carrier"][0]: worst["box_carrier"] = (float(d.min()), t)
                if T_TUCK <= t <= T_FLY1 + 0.8:                              # carried: gap between the box bottom and the rails
                    k = (ss > 0.12) & (ss < 0.27)
                    gap = float(((cb[2] - HALF[2]) - (P[k, 2] + r[k])).min())
                    if gap < worst["rest"][0]: worst["rest"] = (gap, t)
            dq = Q.copy()
            bc = box_clear(dq, cb, Rb) if not Z["dead"][j].any() else min(box_clear(dq, cb, Rb), 9.0)
            if bc < worst["box_flyer"][0]: worst["box_flyer"] = (float(bc), t)
            for i in range(8):                                               # robot vs the two pedestals
                P, r, _ = ST.arm_pts(i, p, R, q[i], c[i])
                pts = [(P, r)]
                if not Z["dead"][j][i]:
                    h, u = F.hub_of(i, Q[i]); pts.append((p + F.disc_pts(h, u) @ R.T, np.zeros(len(F.disc_pts(h, u)))))
                for X, rr in pts:
                    for pc in peds:
                        rad = np.linalg.norm(X[:, :2] - pc, axis=1) - PED_R; dz = X[:, 2] - Z_PED
                        dd = np.where(dz < 0, rad, np.sqrt(np.clip(rad, 0, None) ** 2 + dz ** 2)) - rr
                        if dd.min() < worst["ped"][0]: worst["ped"] = (float(dd.min()), t)
        print(" | ".join(f"{k} {v[0] * 1000:.0f} mm (t {v[1]:.1f})" for k, v in worst.items()))
        res["box"] = worst
        json.dump(res, open("flexsim_carry_clear.json", "w"), indent=1)
