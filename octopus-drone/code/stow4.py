"""Sidecar stow: Cephalo-1 hovers beside a pedestal, lifts a 0.5 kg shoebox off it with its two right arms (5 + 6),
turns it flat, passes it OVER THE DOME and sets it down on a shelf made by the shoulders of the two left arms (1 + 2),
which keep flying.  Arms 5 + 6 let go, come back over the dome and fly again: eight rotors, the box riding on the
shoulders of arms 1 + 2, leaning against the dome.  It flies 1.6 m, then unloads the same way in reverse.
Robot: rev 4 + XL claw-props + 2 packs.  Right = -y, forward = +x.  Body frame unless noted.  Builds on carry4.py.
python3 stow4.py shelf    shelf pose of arm 1 (arm 2 mirrors): rails under the box, rotor up and clear -> stow_shelf.npz
python3 stow4.py poses    handler poses of arm 6 (arm 5 mirrors) over the dome and at the shelf      -> stow_handler.npz
python3 stow4.py flyers   table: hover margin per stage against the hub shifts of arms 0, 3, 4, 7 (-> stow_flyers.pkl);
                          the flight uses QF_HANDLE while arms 5 + 6 handle the box and QF_STOW once it is stowed
python3 stow4.py path     handler joint paths + clearances along them, whole-robot poses             -> stow_poses.npz
python3 stow4.py run      full-robot MuJoCo flight -> flexsim_stow.npz / .json, stow_box.npz
python3 stow4.py check    clearances incl. the box and the pedestals -> flexsim_stow_clear.json
Video: python3 flex_video.py chunk stow <i> <n>, then join1 stow <n> cephalo1_sidecar_stow.mp4
"""
import os, sys, json
os.environ.setdefault("CEPH_PROP", "xl"); os.environ.setdefault("CEPH_PACKS", "2")
import numpy as np
import cephalo4 as C
import flex4 as F
import body4 as B4
import states4 as ST
import carry4 as K

D = C.DEG
HAN = (5, 6)                                   # handling arms (rotors stopped while they handle the box)
SH = (1, 2)                                    # shelf arms (keep flying; the box rides on their first three links)
OTH = (0, 3, 4, 7)
M_BOX, BOX, HALF, HAND, MIR = K.M_BOX, K.BOX, K.HALF, K.HAND, K.MIR
TILT = 6 * D                                   # the shelf slopes down toward the dome: the box leans against it
TH_S = np.pi / 2 + TILT                        # box angle on the shelf (carry4.R_box)
C_SHELF = np.array([0.0, 0.268, 0.128]) - 0.010 * np.array([0, np.cos(TILT), np.sin(TILT)])   # box centre on the shelf: its lower inboard edge just touches the dome
G_OF = lambda c, th: c + K.R_box(th) @ np.array([0.06, 0, 0])      # hand midpoint for a box centre
G_SHELF = G_OF(C_SHELF, TH_S)
obb_dist = K.obb_dist


def corridor(c, R, up=0.22):
    """The box and the space above it (it comes down onto the shelf from above): centre, half sizes."""
    return c + R[:, 2] * up / 2, HALF + [0, 0, up / 2]


def shelf_cost(q, full=False, others=None):
    """Arm 1 as a shelf rail + flying rotor.  Arm 2 is the mirror image."""
    i = 1; R = K.R_box(TH_S); c = C_SHELF
    P, r, _ = ST.arm_pts(i, F.Z3, F.I3, q, np.zeros(8))
    ss = np.concatenate([np.linspace(C.S_J[0] + 0.015, C.SPIGOT, 36), [9, 9, 9]])
    loc = (P - c) @ R
    rail = (ss > 0.075) & (ss < 0.205)
    gap = -(loc[:, 2] + HALF[2]) - r                       # below the box's bottom face
    J = 1500 * np.sum((gap[rail] - 0.002) ** 2) + 80 * np.sum(np.clip(np.abs(loc[rail, 1]) - (HALF[1] - 0.02), 0, None) ** 2)
    d_box = obb_dist(P, c, R) - r
    mid_z = (ss >= 0.205) & (ss < 0.245)                    # where the arm leaves the box's footprint: under it, not touching
    J += 4000 * np.sum(np.clip(0.0015 - gap[mid_z], 0, None) ** 2) + 4000 * np.sum(np.clip(0.010 - d_box[ss >= 0.245], 0, None) ** 2)
    cc, hh = corridor(c, R)
    d_cor = obb_dist(P, cc, R, hh) - r
    out = ss > 0.25
    J += 3000 * np.sum(np.clip(0.014 - d_cor[out], 0, None) ** 2)
    h, u = F.hub_of(i, q); dp = F.disc_pts(h, u)
    d_disc = float(obb_dist(dp, cc, R, hh).min())
    J += 3000 * max(0.035 - d_disc, 0) ** 2 + 40 * max(np.cos(4 * D) - u[2], 0) ** 2 * 100
    sel = np.concatenate([ss[:36] < C.S_J[6] - 0.005, [False] * 3])
    own = float(F.disc_dist(P[sel], r[sel], h, u).min()); J += 3000 * max(0.025 - own, 0) ** 2
    cb = float(C.body_clearance(P, r, F.Z3).min()); mid = float((P[:, 0] - r).min())
    J += 3000 * max(0.014 - cb, 0) ** 2 + 3000 * max(0.012 - mid, 0) ** 2
    db = float(C.body_clearance(dp, np.zeros(len(dp)), F.Z3).min()); J += 3000 * max(0.05 - db, 0) ** 2
    cap = F.thrust_window(i, q)[1]; J += 0.02 * max(20.0 - cap, 0) ** 2
    # box weight on the rail (half the box, under its centre) + a typical hover thrust
    k = int(np.argmin(np.abs(ss[:36] - 0.16)))
    tau = rail_torque(i, q, 12.0, P[k], ss[k])
    J += 2.0 * max(tau.max() - 0.55, 0) ** 2
    nb = 9.0
    if others is not None:                                 # neighbour arm 0 in the poses it will take
        for q0 in others:
            P0, r0, _ = ST.arm_pts(0, F.Z3, F.I3, q0, np.zeros(8)); h0, u0 = F.hub_of(0, q0)
            nb = min(nb, float(F.disc_dist(F.disc_pts(h0, u0, n=36), 0.0, h, u).min()), float(F.disc_dist(P0, r0, h, u).min()),
                     float(F.disc_dist(P, r, h0, u0).min()), float((np.linalg.norm(P[:, None] - P0[None], axis=2) - r[:, None] - r0[None]).min()))
        J += 3000 * max(0.045 - nb, 0) ** 2
    J += 2e-4 * np.sum(q[3:] ** 2)
    if full:
        return dict(J=float(J), rail_gap=[float(gap[rail].min()), float(gap[rail].max())], box=float(d_box[ss >= 0.245].min()), under=float(gap[mid_z].min()), corr=float(d_cor[out].min()),
                    disc_corr=d_disc, own=own, body=cb, mid=mid, disc_body=db, cap=float(cap), tau=float(tau.max()), nb=nb, hub=h.round(3).tolist(), uz=float(u[2]))
    return J


def rail_torque(i, q, f, p_load, s_load, w=M_BOX * C.G / 2):
    """Joint torque / stall of a shelf arm: rotor thrust f at the hub + a load w resting on the arm at arc length s_load."""
    h, u = F.hub_of(i, q); z = np.zeros((1, 3))
    t0 = C.joint_torques(i, q, F.Z3, F.I3, z, np.array([h]))
    t1 = C.joint_torques(i, q, F.Z3, F.I3, np.array([f * u]), np.array([h]))
    t2 = C.joint_torques(i, q, F.Z3, F.I3, np.array([[0, 0, -w]]), np.array([p_load])) - t0
    t2[C.S_J > s_load] = 0.0                               # joints outboard of the load do not feel it
    return np.abs(t1 + t2) / C.STALL


def solve(cost, seeds, iters=160, pop=16, sigma=0.25):
    import cma
    best = None
    lo, hi = C.LIM[:, 0] + 0.01, C.LIM[:, 1] - 0.01
    for k, s in enumerate(seeds):
        es = cma.CMAEvolutionStrategy(np.clip(np.radians(s), lo, hi), sigma, dict(popsize=pop, seed=k + 1, verbose=-9, bounds=[list(lo), list(hi)]))
        for _ in range(iters):
            X = es.ask(); es.tell(X, [cost(np.array(x)) for x in X])
        x = np.array(es.result.xbest); Jx = cost(x)
        print("  seed", k, "J", round(float(Jx), 4), np.degrees(x).round(0).tolist(), flush=True)
        if best is None or Jx < best[0]: best = (Jx, x)
    return best[1]


def obstacles(Qs):
    """Arms 7, 0, 1 (points, radii, hub, axis) in each of the poses Qs: what arm 6 must stay clear of."""
    out = []
    for Q in Qs:
        for j in (7, 0, 1):
            P, r, _ = ST.arm_pts(j, F.Z3, F.I3, Q[j], np.zeros(8)); h, u = F.hub_of(j, Q[j]); out.append((P, r, h, u))
    return out


def handler_cost(q, g_mid, theta, obs, full=False, tau_lim=0.6):
    """Arm 6 holding the box (hand midpoint g_mid, box angle theta) while staying clear of the flying arms."""
    r0 = K.carrier_cost(q, g_mid, theta, full=True)
    P, r, _ = ST.arm_pts(6, F.Z3, F.I3, q, np.zeros(8))
    nb = 9.0
    for P0, rr0, h0, u0 in obs:
        nb = min(nb, float(F.disc_dist(P, r, h0, u0).min()), float((np.linalg.norm(P[:, None] - P0[None], axis=2) - r[:, None] - rr0[None]).min()))
    J = r0["J"] + 3000 * max(0.022 - nb, 0) ** 2 + 2.0 * max(r0["tau"] - tau_lim, 0) ** 2
    if full: r0.update(J=float(J), nb=nb); return r0
    return J


def ik_seed(q0, g_mid, n=30):
    """Walk arm 6's hand from where q0 puts it to the grip point for g_mid (IK continuation)."""
    q = q0.copy(); p0, _ = K.hand_of(6, q); tgt = g_mid + [HALF[1], 0, 0]
    for u in np.linspace(0, 1, n)[1:]:
        for _ in range(6): q = B4.ik(6, p0 + (tgt - p0) * u, None, q, q, F.Z3, F.I3, lead=HAND, iters=3, w_reg=0.05)
    return np.degrees(q)


C_OVER = np.array([0.0, 0.0, 0.240])           # box centre above the dome (flat): 34 mm between box and dome top
G_OVER = G_OF(C_OVER, np.pi / 2)
SEEDS_UP = [[-55, 0, -90, 0, -60, 0, 20, 0], [-50, 20, -80, 30, -60, 30, 0, 0], [-59, -20, -60, -30, -80, 30, 30, 30], [-40, 25, -100, 60, -40, 40, -20, 40],
            [-59, 29, -60, 0, -90, -40, 0, -40]]

def hover_box(Q, box_c, dead, m=M_BOX):
    """flex4 hover LP with the box as a point mass at box_c (None: no box)."""
    g = F.check_config(Q, dead); W0 = C.W_ROBOT; com0 = g["com"].copy()
    try:
        if box_c is not None:
            g["com"] = (com0 * C.M_ROBOT + m * np.asarray(box_c)) / (C.M_ROBOT + m); C.W_ROBOT = (C.M_ROBOT + m) * C.G
        r = F.hover_lp_caps(Q, g, dead, True, 1.0)
    finally:
        C.W_ROBOT = W0
    g["com"] = com0; r["geo"] = g; r["geo_ok"] = F.geometry_ok(g)
    return r


def stage_Q(s47, s03, dz, q6=None, tulip56=False):
    """Whole-robot pose: arms 0, 3, 4, 7 shifted (toward -y) as carry4.fly_pose, arms 1 + 2 on the shelf pose,
    arms 5 + 6 handling (q6, mirrored) or flying."""
    Q = K.fly_pose(s47, s03, 0.0, dz); q1 = np.load("stow_shelf.npz")["q1"]
    Q[1] = q1; Q[2] = q1 * MIR
    if q6 is not None: Q[6] = q6; Q[5] = q6 * MIR
    elif tulip56:
        T = F.mode_Q("TULIP"); Q[5] = T[5]; Q[6] = T[6]
    return Q


# ------------------------------------------------------------------ the box's way over the dome
QF_HANDLE = (0.14, 0.14, -0.06)                # hub shifts of arms 4+7, 0+3 toward the pedestal side and down, while handling
QF_STOW = (-0.06, -0.06, 0.0)                  # ... toward the box side once it is stowed (all eight rotors flying)
C_LIFT = K.box_centre(K.G_LIFT, np.pi / 2)
VIA = np.array([C_LIFT, [0.0, -0.30, 0.240], C_OVER, C_SHELF + [0, 0, 0.085], C_SHELF])
_chord = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(VIA, axis=0), axis=1))]); W_VIA = _chord / _chord[-1]
PRE_OUT, N_TAB, F_mj, tab_q = K.PRE_OUT, 81, K.F_mj, K.tab_q


def arc(w):
    """Box centre and angle along the way from the lifted, flat box beside the pedestal (w = 0) over the dome to the
    shelf (w = 1): rise, cross at 34 mm above the dome top, come down onto the shelf from above."""
    from scipy.interpolate import PchipInterpolator
    if not hasattr(arc, "f"): arc.f = PchipInterpolator(W_VIA, VIA, axis=0)
    w = float(np.clip(w, 0, 1)); c = arc.f(w)
    th = np.pi / 2 + TILT * F_mj((w - W_VIA[2]) / (W_VIA[3] - W_VIA[2]))
    return c, th


def arc_g(w):
    c, th = arc(w); return G_OF(c, th)


def box_clear(Q, c, R):
    """Box vs the flying arms and discs (the shelf arms' rails excluded: the box rests on them), and vs the dome."""
    d = 9.0; ss = np.concatenate([np.linspace(C.S_J[0] + 0.015, C.SPIGOT, 36), [9, 9, 9]])
    for i in OTH + SH:
        P, r, _ = ST.arm_pts(i, F.Z3, F.I3, Q[i], np.zeros(8)); k = ss > (0.245 if i in SH else 0)
        d = min(d, float((obb_dist(P[k], c, R) - r[k]).min()))
        h, u = F.hub_of(i, Q[i]); d = min(d, float(obb_dist(F.disc_pts(h, u), c, R).min()))
    th = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    body = np.array([[0.125 * np.cos(a) * np.sqrt(max(1 - (z / 0.15) ** 2, 0)), 0.125 * np.sin(a) * np.sqrt(max(1 - (z / 0.15) ** 2, 0)), z + 0.006] for a in th for z in (0, 0.05, 0.10, 0.13, 0.15)])
    return d, float(obb_dist(body, c, R).min())


def build_tables():
    Kp = np.load("carry_poses.npz"); H = np.load("stow_handler.npz"); T = {k: Kp[k] for k in ("pre", "close", "lift", "rot")}
    wo = W_VIA[2]; n1 = int(round(wo * (N_TAB - 1))) + 1
    a = K._follow(T["rot"][-1], T["rot"][-1], H["over"], lambda u: arc_g(u * wo), n=n1)
    b = K._follow(a[-1], H["over"], H["place"], lambda u: arc_g(wo + u * (1 - wo)), n=N_TAB - n1 + 1)
    T["arc"] = np.vstack([a, b[1:]])
    T["sopen"] = K._follow(T["arc"][-1], T["arc"][-1], T["arc"][-1], lambda u: G_SHELF + [PRE_OUT * u, 0, 0], n=15)
    # hands empty, 35 mm outside the box faces: back up along the same way to above the dome, then home in joint space
    T["retreat"] = K._follow(T["sopen"][-1], H["place"], H["over"], lambda u: arc_g(1 - u * (1 - wo)) + [PRE_OUT, 0, 0], n=N_TAB - n1 + 1)
    return T


def path_report(T):
    Qh = stage_Q(*QF_HANDLE); wo = W_VIA[2]; rows = {}
    def scan(name, qs, boxf, dead=HAN, Qbase=Qh):
        w = dict(arm=9.0, disc_arm=9.0, box_h=9.0, box_fly=9.0, box_dome=9.0, body=9.0, mid=9.0, hand=0.0, tau=0.0)
        for k, q in enumerate(qs):
            u = k / (len(qs) - 1); Q = Qbase.copy(); Q[6] = q; Q[5] = q * MIR
            gc = F.check_config(Q, dead)
            for kk in ("arm", "disc_arm", "body"): w[kk] = min(w[kk], float(gc[kk]))
            Pa, ra, _ = ST.arm_pts(6, F.Z3, F.I3, q, np.zeros(8)); w["mid"] = min(w["mid"], float((Pa[:, 0] - ra).min()))
            c, th, held, out = boxf(u); R = K.R_box(th)
            w["box_h"] = min(w["box_h"], float(K.arm_box(6, q, c, R)[0].min()))
            bf, bd = box_clear(Q, c, R); w["box_fly"] = min(w["box_fly"], bf); w["box_dome"] = min(w["box_dome"], bd)
            tip, _ = K.hand_of(6, q)
            if held is not None:
                w["hand"] = max(w["hand"], float(np.linalg.norm(tip - (G_OF(c, th) + [HALF[1] + out, 0, 0]))))
            w["tau"] = max(w["tau"], float((np.abs(C.joint_torques(6, q, F.Z3, F.I3, np.array([[0, 0, -M_BOX * C.G / 2 * (held or 0)]]), np.array([tip]))) / C.STALL).max()))
        rows[name] = w
        print(f"{name:8s} " + " ".join(f"{k} {v * 1000:.0f}" if k != "tau" else f"servo {v:.2f}" for k, v in w.items()), "mm | joint step max", f"{np.degrees(np.abs(np.diff(qs, axis=0)).max()):.1f} deg", flush=True)
    scan("arc", T["arc"], lambda u: (*arc(u), 1.0, 0.0))
    scan("sopen", T["sopen"], lambda u: (C_SHELF, TH_S, 0.0, PRE_OUT * u))
    scan("retreat", T["retreat"], lambda u: (C_SHELF, TH_S, None, 0.0))
    home = np.array([T["retreat"][-1] + (F.q_track(F.Z_TULIP) - T["retreat"][-1]) * F_mj(u) for u in np.linspace(0, 1, 41)])
    scan("home", home, lambda u: (C_SHELF, TH_S, None, 0.0))
    return rows


# ------------------------------------------------------------------ full-robot flight
Z_HOVER, PED_R, DEST_X, Y_PED, Z_PED, I_BOX = K.Z_HOVER, K.PED_R, K.DEST_X, K.Y_PED, K.Z_PED, K.I_BOX
G_REACH, G_LIFT = K.G_REACH, K.G_LIFT
T_M0, T_PARK, T_PRE, T_CLOSE, T_LIFT, T_ROT = 1.0, 2.6, 5.0, 5.7, 7.0, 8.9                  # flyers pose first, then rotors 5 + 6 stop; pickup as carry4
T_ARC, T_SET, T_REL, T_SOPEN, T_RETR, T_HOME1 = 14.3, 14.6, 15.1, 15.8, 18.0, 21.0          # over the dome, set down, let go, back out, home
T_FLY0, T_FLY1 = 24.8, 30.0                                                                 # stowed flight, eight rotors
T_UM, T_U0, T_U1, T_U2, T_U3, T_U4, T_U5, T_U5H, T_U6, T_U7, T_U8, T_U9, T_END = 30.8, 32.4, 35.4, 37.6, 38.3, 43.9, 45.8, 46.6, 48.1, 48.5, 49.2, 53.2, 54.7
T_FADE = 1.0                                   # rotor fade-out / spin-up time of arms 5 + 6
T_SHELF_ON, T_SHELF_OFF = 6.0, T_U4            # arms 1 + 2 hold the shelf pose rigidly (no tentacle steering) in between
TAG = os.environ.get("STOW_TAG", "stow")
DOME_XML = '<geom name="dome" type="ellipsoid" pos="0 0 0.006" size="0.125 0.125 0.150" mass="0" contype="4" conaffinity="4" friction="0.8 0.01 0.001"/>'


def make_sim():
    import mujoco
    import sim4 as S4
    import flexsim4 as FS
    qs = np.zeros(4); mujoco.mju_mat2Quat(qs, K.R_STAND.ravel())
    S4.EXTRA_XML = (f'<body name="box" pos="0 {Y_PED} {Z_PED + HALF[0]:.4f}" quat="{qs[0]:.6f} {qs[1]:.6f} {qs[2]:.6f} {qs[3]:.6f}"><freejoint name="boxj"/>'
                    f'<geom name="box" type="box" size="{HALF[0]} {HALF[1]} {HALF[2]}" mass="{M_BOX}" contype="4" conaffinity="4" friction="0.8 0.01 0.001"/></body>'
                    + "".join(f'<geom name="ground_ped{k}" type="cylinder" fromto="{x} {Y_PED} 0 {x} {Y_PED} {Z_PED:.4f}" size="{PED_R}" contype="4" conaffinity="4" friction="0.8 0.01 0.001"/>'
                              for k, x in enumerate((0.0, DEST_X))))
    if not getattr(S4, "_dome", False):        # the dome as a collision shape for the box (inside the torso body)
        _arm = S4.arm_xml; S4.arm_xml = lambda i: (DOME_XML if i == 0 else "") + _arm(i); S4._dome = True

    class Stow(FS.Flex):
        def __init__(self):
            super().__init__(Z_HOVER)
            m, d = self.m, self.d
            self.hold_axis = True
            self.bid = m.body("box").id; self.bq = m.joint("boxj").qposadr[0]
            d.qpos[self.bq:self.bq + 3] = [0, Y_PED, Z_PED + HALF[0] + 0.0005]; d.qpos[self.bq + 3:self.bq + 7] = qs
            mujoco.mj_forward(m, d)
            P = np.load("stow_poses.npz"); self.T = {k: P[k] for k in P.files}
            self.q_tul = F.q_track(F.Z_TULIP).copy()
            self.park = np.ones(8); self.tie = 0.0; self.theta = 0.0; self.car_on = False; self.parked = False
            self.corr = np.zeros(3); self.tie_mm = 0.0; self.tie_fz = 0.0; self.ff_prev = np.zeros(2); self.frac = 0.0; self.frac_meas = 0.0
            self.g["lean_max"] = np.radians(15); self.lean_next = np.radians(15); self.breath = 0.5
            self.box_log = []; self._lean_only = False; self.shelf_from = None; self.morph_at = None; self.shelf_w = 0.0
            # the box can rest on the two shelf arms (their link capsules) and lean on the dome
            self.rail_geoms = set()
            for i in SH:
                for name in [f"arm{i}"] + [f"b{i}_{k}" for k in range(C.NJ)]:
                    b = m.body(name).id
                    for g in range(m.ngeom):
                        if m.geom_bodyid[g] == b and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_CAPSULE and m.geom_size[g][0] > 0.015:
                            m.geom_contype[g] = 4; m.geom_conaffinity[g] = 4; m.geom_friction[g] = [0.8, 0.01, 0.001]; self.rail_geoms.add(g)
                            if hasattr(m, "body_contype"): m.body_contype[b] |= 4; m.body_conaffinity[b] |= 4
            self.box_geom = m.geom("box").id; self.dome_geom = m.geom("dome").id

        def update_caps(self):
            super().update_caps()
            self.capfrac = self.capfrac * self.park

        def live_mask(self):
            g = super().live_mask()
            if self._lean_only and self.shelf_w > 0: g[list(SH)] = 0.0       # arms holding the shelf do not steer
            return g

        def sense(self):
            super().sense()
            m, d = self.m, self.d; fr = fd = 0.0; out = np.zeros(6)
            for j in range(d.ncon):
                c = d.contact[j]
                if self.box_geom in (c.geom1, c.geom2):
                    o = c.geom2 if c.geom1 == self.box_geom else c.geom1
                    if o in self.rail_geoms: mujoco.mj_contactForce(m, d, j, out); fr += abs(out[0])
                    elif o == self.dome_geom: mujoco.mj_contactForce(m, d, j, out); fd += abs(out[0])
            self.rail_f = fr
            self.box_log.append((d.time, fr, fd, self.tie_mm, self.tie))

        def set_park(self, t):
            want = (T_PARK <= t < T_HOME1) or (T_U0 <= t < T_U9)
            t_edge = max(x for x in (0.0, T_PARK, T_HOME1, T_U0, T_U9) if x <= t)
            p = (1 - F_mj((t - t_edge) / T_FADE)) if want else (F_mj((t - t_edge) / T_FADE) if t_edge > 0 else 1.0)
            if want and p <= 0 and not self.parked:
                for i in HAN: self.dead[i] = t
                self.known |= set(HAN); self.g["mz_alloc"] = 0.0; self.parked = True
            if not want and self.parked:
                for i in HAN: self.dead.pop(i, None); self.t_in[i] = t
                self.known -= set(HAN); self.g["mz_alloc"] = FS.GAINS["mz_alloc"]; self.parked = False
            for i in HAN: self.park[i] = p

        # ---- handler plan: arm 6 joint angles, hand midpoint (body frame), hands' distance outside the box faces,
        #      box angle, grip stiffness
        def plan6(self, t):
            T = self.T; u = lambda a, b: F_mj((t - a) / (b - a)); lin = lambda a, b, x: a + (b - a) * x
            if t < T_PARK or T_HOME1 <= t < T_U0 or t >= T_U9: return None
            # ---------- load
            if t < T_PRE: return lin(self.q_start, T["pre"], u(T_PARK, T_PRE)), None, PRE_OUT, 0.0, 0.0
            if t < T_CLOSE: return tab_q(T["close"], u(T_PRE, T_CLOSE)), G_REACH, PRE_OUT * (1 - u(T_PRE, T_CLOSE)), 0.0, 0.0
            if t < T_LIFT: return tab_q(T["lift"], u(T_CLOSE + 0.2, T_LIFT)), lin(G_REACH, G_LIFT, u(T_CLOSE + 0.2, T_LIFT)), 0.0, 0.0, 0.05 + 0.95 * u(T_CLOSE + 0.2, T_LIFT - 0.3)
            if t < T_ROT: return tab_q(T["rot"], u(T_LIFT, T_ROT)), G_LIFT, 0.0, np.pi / 2 * u(T_LIFT, T_ROT), 1.0
            if t < T_ARC: w = u(T_ROT, T_ARC); return tab_q(T["arc"], w), arc_g(w), 0.0, arc(w)[1], 1.0
            if t < T_REL: return T["arc"][-1], G_SHELF - [0, 0, 0.003 * u(T_ARC, T_SET)], 0.0, TH_S, 1.0 - u(T_SET, T_REL)
            if t < T_SOPEN: return tab_q(T["sopen"], u(T_REL, T_SOPEN)), None, 0.0, TH_S, 0.0
            if t < T_RETR: return tab_q(T["retreat"], u(T_SOPEN, T_RETR)), None, 0.0, TH_S, 0.0
            if t < T_HOME1: return lin(T["retreat"][-1], self.q_tul, u(T_RETR, T_HOME1)), None, 0.0, TH_S, 0.0
            # ---------- unload
            wo = W_VIA[2]
            if t < T_U1: return lin(self.q_start, T["retreat"][-1], u(T_U0, T_U1)), None, PRE_OUT, TH_S, 0.0
            if t < T_U2: w = 1 - u(T_U1, T_U2); return tab_q(T["retreat"], w), arc_g(1 - w * (1 - wo)), PRE_OUT, TH_S, 0.0
            if t < T_U3: w = 1 - u(T_U2, T_U3); return tab_q(T["sopen"], w), G_SHELF, PRE_OUT * w, TH_S, 0.0
            if t < T_U4: w = 1 - u(T_U3 + 0.2, T_U4); return tab_q(T["arc"], w), arc_g(w), 0.0, arc(w)[1], 0.05 + 0.95 * u(T_U3 + 0.2, T_U3 + 1.0)
            if t < T_U5: return tab_q(T["rot"], 1 - u(T_U4, T_U5)), G_LIFT, 0.0, np.pi / 2 * (1 - u(T_U4, T_U5)), 1.0
            if t < T_U5H: return T["lift"][-1], G_LIFT, 0.0, 0.0, 1.0                  # hold: let the body settle over the pedestal
            if t < T_U6: return tab_q(T["lift"], 1 - u(T_U5H, T_U6)), lin(G_LIFT, G_REACH - [0, 0, 0.002], u(T_U5H, T_U6)), 0.0, 0.0, 1.0
            if t < T_U7: return T["lift"][0], G_REACH - [0, 0, 0.002], 0.0, 0.0, 1.0 - u(T_U6, T_U7)
            if t < T_U8: return tab_q(T["close"], 1 - u(T_U7, T_U8)), None, 0.0, 0.0, 0.0
            return lin(T["pre"], self.q_tul, u(T_U8, T_U9)), None, 0.0, 0.0, 0.0

        def fly_arms(self, t, dt):
            self.set_park(t)
            d = self.d; pb = d.xpos[self.torso]; Rb = d.xmat[self.torso].reshape(3, 3)
            on = (T_PARK <= t < T_HOME1) or (T_U0 <= t < T_U9)
            if on and not self.car_on:
                self.car_on = True; self.q_start = self.q_cmd[6].copy()
            if not on and self.car_on:                               # hand the two arms back to the flight controller
                self.car_on = False
                for i in HAN:
                    self.q_base[i] = self.q_cmd[i].copy(); self.q_geo[i] = self.q_cmd[i].copy(); self.dq_air[i] = 0.0
                self.specs = [self.q_cmd[i].copy() for i in range(8)]
                if t < T_U0: self.morph_at = t + T_FADE                  # spin up first, then slide into the stowed pose
                else: self.morph_to(t, [F.Z_TULIP] * 8, T=1.0, stagger=0.0)
            if self.morph_at is not None and t >= self.morph_at:
                self.morph_at = None; self.morph_to(t, [self.T["Qs"][i] for i in range(8)], T=2.6, stagger=0.0)
            if self.car_on:
                q6, g, out, th, tie = self.plan6(t)
                # the hands go where the box (or the second pedestal) really is: a small correction of the planned
                # hand targets, because the body drifts and the box settles on the shelf
                want = None; track = None; Rbx = d.xmat[self.bid].reshape(3, 3); grip_w = d.xpos[self.bid] + Rbx @ np.array([0.06, 0, 0])
                g_act = Rb.T @ (grip_w - pb)                         # where the box's grip line is, body frame
                LIM = np.array([0.08, 0.08, 0.045])
                if g is not None and t < T_CLOSE + 0.2:              # empty hands go to the box on the pedestal ...
                    want = g_act - G_REACH; wgt = 1.0
                elif g is not None and T_U1 <= t < T_U3 + 0.2:       # ... or to the box on the shelf
                    want = g_act - G_SHELF; wgt = F_mj((t - T_U1) / 1.2)
                elif g is not None and tie >= 0.99 and (t < T_ARC or t >= T_U3):
                    # box in the hands: the arms sag a few centimetres under it (read from the joint angles on the real
                    # robot, from the box here); a slow integral keeps the box on its planned path.  At the put-down the
                    # path is tied to the second pedestal instead of to the body.
                    track = g.copy()
                    if t >= T_U4:
                        wg = F_mj((t - T_U4) / 1.0); tw = Rb.T @ (np.array([DEST_X, Y_PED, 0.0]) - pb)
                        track[:2] += wg * (tw[:2] - G_REACH[:2]); track[2] += wg * (Z_HOVER - pb[2])
                if want is not None: self.corr += (np.clip(want, -LIM, LIM) * wgt - self.corr) * min(1, dt / 0.15)
                elif track is not None:
                    e = track - g_act
                    if self.frac_meas < 0.6: e[2] = 0.0              # the shelf or the pedestal has taken the weight: stop pushing
                    self.corr = np.clip(self.corr + e * dt / 0.4, -LIM, LIM)
                elif tie <= 0: self.corr *= (1 - min(1, dt / 0.3))
                q6c, q5c = q6.copy(), q6 * MIR
                if g is not None and np.linalg.norm(self.corr) > 1e-4:
                    for _ in range(2):
                        q6c = B4.ik(6, g + self.corr + [HALF[1] + out, 0, 0], None, q6c, q6, F.Z3, F.I3, lead=HAND, iters=3, w_reg=0.3)
                        q5c = B4.ik(5, g + self.corr - [HALF[1] + out, 0, 0], None, q5c, q6 * MIR, F.Z3, F.I3, lead=HAND, iters=3, w_reg=0.3)
                self.theta = th; self.tie = tie
                self.override[6] = q6c; self.override[5] = q5c
            self.payload = M_BOX * self.frac                      # what the robot is carrying of the box (grip load / on the shelf)
            # shelf arms: rigid on the shelf pose while the box is (or is about to be) on them
            self.shelf_w = float(F_mj((t - T_SHELF_ON) / 0.6) * (1 - F_mj((t - T_SHELF_OFF) / 0.6)))
            if self.shelf_w > 0:
                if self.shelf_from is None: self.shelf_from = {i: self.q_cmd[i].copy() for i in SH}
                q1 = self.T["Qh"][1]
                for i in SH:
                    qs_ = q1 if i == 1 else q1 * MIR
                    if t < T_SHELF_OFF: self.override[i] = self.shelf_from[i] + (qs_ - self.shelf_from[i]) * F_mj((t - T_SHELF_ON) / 0.6)
                    else: self.override[i] = qs_ + (self.q_base[i] - qs_) * F_mj((t - T_SHELF_OFF) / 0.6)
            elif self.shelf_from is not None:
                for i in SH: self.q_geo[i] = self.q_base[i].copy(); self.dq_air[i] = 0.0
                self.shelf_from = None
            self._lean_only = True
            super().fly_arms(t, dt)
            self._lean_only = False

        def thrust(self, t):
            # feed-forward of the box's weight moment into the attitude trim (as carry4): iatt = r x W
            d0 = self.d; com = d0.subtree_com[self.torso]
            meas = float(np.clip(self.tie_fz / (M_BOX * C.G), 0, 1))       # share of the box's weight in the hands (grip load)
            self.frac_meas += (meas - self.frac_meas) * min(1, self.m.opt.timestep / 0.03)
            if T_LIFT <= t < T_U5H: frac = 1.0                              # on board: in the hands or on the shelf
            elif T_CLOSE <= t < T_U7 + 0.5: frac = self.frac_meas           # coming off / going onto a pedestal
            else: frac = 0.0
            self.frac += (frac - self.frac) * min(1, self.m.opt.timestep / 0.03); frac = self.frac
            r = d0.xpos[self.bid] - com; W = M_BOX * C.G * frac
            ff = np.array([-r[1] * W, r[0] * W])
            self.iatt = self.iatt + (ff - self.ff_prev); self.ff_prev = ff
            super().thrust(t)
            self.tie_fz = 0.0; self.tie_mm = 0.0
            if self.tie <= 0: return
            m, d = self.m, self.d
            po = d.xpos[self.bid]; Ro = d.xmat[self.bid].reshape(3, 3)
            vo = np.zeros(6); mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, self.bid, vo, 0)
            worst = 0.0
            for k, i in enumerate(HAN):
                Rp = d.xmat[self.pod[i]].reshape(3, 3); g = d.xpos[self.pod[i]] + Rp[:, 0] * HAND
                vh = np.zeros(6); mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, self.pod[i], vh, 0)
                pt = po + Ro @ K.GRIP_B[k]
                vg = vh[3:] + np.cross(vh[:3], g - d.xpos[self.pod[i]]); vp = vo[3:] + np.cross(vo[:3], pt - po)
                Fk = self.tie * (M_BOX * 60.0 ** 2 * (g - pt) + 2 * 0.7 * M_BOX * 60.0 * (vg - vp))
                d.xfrc_applied[self.bid, :3] += Fk; d.xfrc_applied[self.bid, 3:] += np.cross(pt - d.xipos[self.bid], Fk)
                d.xfrc_applied[self.pod[i], :3] -= Fk; d.xfrc_applied[self.pod[i], 3:] -= np.cross(g - d.xipos[self.pod[i]], Fk)
                worst = max(worst, float(np.linalg.norm(g - pt))); self.tie_fz += float(Fk[2])
            self.tie_mm = worst * 1000
            Rb = d.xmat[self.torso].reshape(3, 3)
            Re = (Rb @ K.R_box(self.theta)) @ Ro.T
            w = 0.5 * np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
            ang = np.arccos(np.clip((np.trace(Re) - 1) / 2, -1, 1)); sn = np.linalg.norm(w)
            rv = w * (ang / sn) if sn > 1e-6 else w
            wb = Rb @ d.qvel[3:6]
            tau = self.tie * (Ro @ (I_BOX * (40.0 ** 2 * (Ro.T @ rv) + 2 * 0.7 * 40.0 * (Ro.T @ (wb - vo[:3])))))
            d.xfrc_applied[self.bid, 3:] += tau
            for i in HAN: d.xfrc_applied[self.pod[i], 3:] -= tau / 2

    return Stow, FS


def script(FS):
    lab = FS.set_label
    def handle_pose(S, t):
        Qh = S.T["Qh"]; S.morph_to(t, [Qh[i] if i not in HAN else (S.q_cmd[i].copy() if S.car_on else F.Z_TULIP) for i in range(8)], T=2.2, stagger=0.0)
    def tulip_fly(S, t):
        S.morph_to(t, [F.Z_TULIP if i not in HAN else S.q_cmd[i].copy() for i in range(8)], T=3.6, stagger=0.0)
    def fly(S, t):
        p, v, a = S.xyplan.at(t); S.xyplan = B4.Quintic(t, T_FLY1 - T_FLY0, p, p + np.array([DEST_X, 0.0]), v, a)
    s = [(T_M0, lab("SIDECAR + SHELF", "arms 1 + 2 make a shelf; arms 0, 3, 4, 7 slide to the box side", "")), (T_M0, handle_pose),
         (T_PARK, lab("REACH", "arms 5 + 6 stop their rotors and reach for the box", "")),
         (T_CLOSE, lab("GRIP + LIFT", "two hands pinch the box and lift it off the pedestal", "")),
         (T_LIFT, lab("TURN FLAT", "the box turns a quarter turn between the two hands", "")),
         (T_ROT, lab("OVER THE DOME", "arms 5 + 6 pass the box over the dome to the far side", "")),
         (T_ARC, lab("STOW", "set on the shoulders of arms 1 + 2, against the dome; let go", "")),
         (T_SOPEN, lab("HANDS HOME", "arms 5 + 6 come back over the dome and spin up again", "")),
         (T_HOME1, lab("SIDECAR, STOWED", "eight rotors fly; the box rides on the shoulders of arms 1 + 2", "")),
         (T_FLY0, fly), (T_FLY0, lab("SIDECAR, STOWED", "eight rotors fly; the box rides on the shoulders of arms 1 + 2", f"flying {DEST_X:.1f} m to the second pedestal")),
         (T_UM, lab("UNLOAD: SIDECAR", "arms 0, 3, 4, 7 slide back toward the pedestal side", "")), (T_UM, handle_pose),
         (T_U0, lab("UNLOAD: REACH", "arms 5 + 6 stop their rotors and reach over the dome", "")),
         (T_U3, lab("UNLOAD: LIFT OUT", "the hands lift the box off the shelf, back over the dome", "")),
         (T_U4, lab("PUT DOWN", "turn upright, lower onto the pedestal, let go", "")),
         (T_U8, lab("BACK TO 8 ROTORS", "all arms return to the flight pose", "")), (T_U8, tulip_fly)]
    return s, T_END


SEEDS_SHELF = [[-6, 22, 0, -85, -80, 0, 0, 0], [-6, 22, 0, -60, -60, -30, -30, 0], [-6, 25, 0, -90, -60, 40, -30, 0], [-6, 22, 0, -85, -50, 60, -40, 0],
               [-6, 22, 0, -70, -90, -40, 0, 30], [-6, 25, 0, -90, -90, 80, 0, -60]]

if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "shelf":
        Qr = np.load("carry_poses.npz")["Qf"]; T = F.mode_Q("TULIP")
        others = [T[0], Qr[0], Qr[0] * 0.5 + T[0] * 0.5]
        q = solve(lambda x: shelf_cost(x, others=others), SEEDS_SHELF)
        print(np.degrees(q).round(1).tolist()); print(shelf_cost(q, True, others))
        np.savez("stow_shelf.npz", q1=q)
    elif cmd == "poses":
        Cq = np.load("carry_carrier.npz"); q1 = np.load("stow_shelf.npz")["q1"]
        Qr = np.load("carry_poses.npz")["Qf"]; T = F.mode_Q("TULIP")
        Qs = []
        for Q in (T, Qr, 0.5 * (T + Qr)):
            Q = Q.copy(); Q[1] = q1; Q[2] = q1 * MIR; Qs.append(Q)
        obs = obstacles(Qs); out = {}
        for name, g, th in (("over", G_OVER, np.pi / 2), ("place", G_SHELF, TH_S)):
            seeds = [ik_seed(Cq["flat"], g)] + ([ik_seed(out["over"], g)] if "over" in out else []) + SEEDS_UP
            q = solve(lambda x: handler_cost(x, g, th, obs), seeds, iters=140)
            out[name] = q
            print(name, np.degrees(q).round(0).tolist(), {k: (round(v, 3) if isinstance(v, float) else v) for k, v in handler_cost(q, g, th, obs, True).items()}, flush=True)
        np.savez("stow_handler.npz", **out)
    elif cmd == "flyers":
        Cq = np.load("carry_carrier.npz"); H = np.load("stow_handler.npz")
        stages = [("reach", Cq["reach"], None, HAN), ("lift", Cq["flat"], K.box_centre(K.G_LIFT, np.pi / 2), HAN), ("over", H["over"], C_OVER, HAN),
                  ("place", H["place"], C_SHELF, HAN), ("stowed", None, C_SHELF, ())]
        res = {}
        for s47 in (-0.06, 0.0, 0.06, 0.10, 0.14):
            for s03 in (-0.06, 0.0, 0.06, 0.10, 0.14):
                for dz in (-0.06, 0.0):
                    row = []
                    for nm, q6, bc, dead in stages:
                        Q = stage_Q(s47, s03, dz, q6, tulip56=(q6 is None))
                        r = hover_box(Q, bc, dead); g = r["geo"]
                        row.append((r["util"], r["auth"], min(g["disc_disc"], g["disc_arm"], g["arm"]) * 1000))
                    res[(s47, s03, dz)] = row
                    print(f"{s47:5.2f} {s03:5.2f} {dz:5.2f} | " + " | ".join(f"{u:4.2f}/{a:4.1f}/{c:3.0f}" for u, a, c in row), flush=True)
        import pickle; pickle.dump(res, open("stow_flyers.pkl", "wb"))
    elif cmd == "path":
        T = build_tables(); path_report(T)
        np.savez("stow_poses.npz", Qh=stage_Q(*QF_HANDLE), Qs=stage_Q(*QF_STOW, tulip56=True), **T)
    elif cmd == "run":
        import mujoco
        Stow, FS = make_sim()
        S = Stow(); sc, t_end = script(FS)
        frames, stats = S.run(sc, t_end)
        for k, st in stats.items():
            if not isinstance(st, dict): continue
            print(f"{k:26s} {st['t0']:5.1f}-{st['t1']:5.1f} s | pos err mean {st['exy_sum'] / max(st['n'], 1) * 100:4.1f} max {st['exy'] * 100:4.1f} cm | alt {st['ez'] * 100:4.1f} cm | tilt {st['tilt']:4.1f} | yaw {st['yaw']:4.1f} | "
                  f"rotors {st['fan_min']:4.1f}..{st['fan_max']:4.1f} N sat {st['sat']} | servo {st['servo']:.2f} | slip {st['slip']:.1f} | {st['vmin']:.1f} V {st['imax']:.0f} A")
        FS.save(frames, stats, S, TAG)
        Z = np.load(f"flexsim_{TAG}.npz", allow_pickle=True)
        bp = Z["qpos"][:, S.bq:S.bq + 3]; bR = np.zeros((len(bp), 3, 3))
        for j in range(len(bp)):
            R = np.zeros(9); mujoco.mju_quat2Mat(R, Z["qpos"][j, S.bq + 3:S.bq + 7]); bR[j] = R.reshape(3, 3)
        L = np.array(S.box_log)
        np.savez("stow_box.npz" if TAG == "stow" else f"{TAG}_box.npz", p=bp, R=bR, t=Z["t"], log=L)
        k = (L[:, 0] > T_SOPEN) & (L[:, 0] < T_U3)
        print(f"stowed, hands off: shelf arms carry {L[k, 1].mean():.1f} N (min {L[k, 1].min():.1f}, max {L[k, 1].max():.1f}), dome {L[k, 2].mean():.1f} N (max {L[k, 2].max():.1f}) of the box's {M_BOX * C.G:.1f} N; hand-to-grip stretch whole run max {L[:, 3].max():.1f} mm")
        # the box relative to the body while stowed: does it stay put?
        rel = []
        for j in np.where((Z["t"] > T_SOPEN) & (Z["t"] < T_U3))[0]:
            p, R, _, _, _ = ST.state(Z["qpos"][j]); rel.append(np.concatenate([R.T @ (bp[j] - p), [np.degrees(np.arcsin(np.clip(-(R.T @ bR[j])[2, 0], -1, 1)))]]))
        rel = np.array(rel)
        print("box on the shelf (body frame): centre start", rel[0, :3].round(3), "end", rel[-1, :3].round(3), "| moved max", f"{np.abs(rel[:, :3] - rel[0, :3]).max() * 1000:.1f} mm | slope {rel[:, 3].min():.1f}..{rel[:, 3].max():.1f} deg (planned {TILT / D:.0f})")
        print("box end position", bp[-1].round(3), "want", [DEST_X, Y_PED, round(Z_PED + HALF[0], 3)], "| box up-axis z", bR[-1][2, 0].round(3))
    elif cmd == "check":
        import flex_checks as FC
        Z = np.load("flexsim_stow.npz", allow_pickle=True); B = np.load("stow_box.npz")
        w, _ = FC.check("flexsim_stow.npz")
        print(" | ".join(f"{k} {v[0] * 1000:.0f} mm (t {v[1]:.1f}, {v[2]})" for k, v in w.items()))
        res = dict(robot={k: v for k, v in w.items()})
        worst = dict(box_handlers=(9.0, 0.0), box_flyers=(9.0, 0.0), box_dome=(9.0, 0.0), ped=(9.0, 0.0), servo=(0.0, 0.0, -1)); peds = np.array([[0.0, Y_PED], [DEST_X, Y_PED]])
        for j in range(len(Z["t"])):
            t = float(Z["t"][j]); p, R, q, c, _ = ST.state(Z["qpos"][j])
            cb = R.T @ (B["p"][j] - p); Rb = R.T @ B["R"][j]; Q = q + c
            for i in HAN:
                d = K.arm_box(i, Q[i], cb, Rb)[0]
                if d.min() < worst["box_handlers"][0]: worst["box_handlers"] = (float(d.min()), t)
            bf, bd = box_clear(Q, cb, Rb)
            if bf < worst["box_flyers"][0]: worst["box_flyers"] = (bf, t)
            if bd < worst["box_dome"][0]: worst["box_dome"] = (bd, t)
            sv = Z["servo_arm"][j]
            if sv.max() > worst["servo"][0]: worst["servo"] = (float(sv.max()), t, int(sv.argmax()))
            for i in range(8):
                P, r, _ = ST.arm_pts(i, p, R, q[i], c[i]); pts = [(P, r)]
                if not Z["dead"][j][i]:
                    h, u = F.hub_of(i, Q[i]); dp = F.disc_pts(h, u); pts.append((p + dp @ R.T, np.zeros(len(dp))))
                for X, rr in pts:
                    for pc in peds:
                        rad = np.linalg.norm(X[:, :2] - pc, axis=1) - PED_R; dz = X[:, 2] - Z_PED
                        dd = np.where(dz < 0, rad, np.sqrt(np.clip(rad, 0, None) ** 2 + dz ** 2)) - rr
                        if dd.min() < worst["ped"][0]: worst["ped"] = (float(dd.min()), t)
        print(" | ".join(f"{k} {v[0] * 1000:.0f} mm (t {v[1]:.1f})" if k != "servo" else f"servo {v[0]:.2f} (t {v[1]:.1f}, arm {v[2]})" for k, v in worst.items()))
        res["box"] = worst
        json.dump(res, open("flexsim_stow_clear.json", "w"), indent=1)
