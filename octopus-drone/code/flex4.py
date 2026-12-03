"""Flex flight: Cephalo-1 flying with its claw-props at unequal heights (static design side).

Every arm can put its claw-prop hub anywhere in a reachable (radius, height, azimuth) set with the thrust axis kept
vertical, so the 8 rotors do not have to sit in one plane.  This module holds
  * hub_pose()      hub target (r, z, azimuth offset) -> arm joint angles (thrust axis up), several seeds
  * check_config()  full-robot geometry checks for an 8-arm pose: arm-arm, arm-body, prop disc vs every arm / the body /
                    other discs, plan-view disc overlap (a lower rotor in an upper rotor's wake), static servo loads
  * hover_lp()      the thrust split that hovers with the lowest claw-prop utilisation for any set of dead rotors,
                    and the roll/pitch moment authority left in the worst direction
  * MODES           the mode library (hub height/radius patterns) and RECOVERIES (re-poses after a failure)
  * envelope()      reachable hub map for one arm
Robot: rev 4 + XL claw-props (7.5 in, 28xx) + 2 packs, as in quad-mode-and-power.md.  Body frame, metres.
python3 flex4.py envelope | modes | redundancy
"""
import os, sys, json, itertools
os.environ.setdefault("CEPH_PROP", "xl"); os.environ.setdefault("CEPH_PACKS", "2")
import numpy as np
from scipy.optimize import linprog
import cephalo4 as C
import power4 as PW
import body4 as B4
import states4 as ST

D = C.DEG
R_DISC = PW.PROPS["xl"]["R"]
C.CLAW_R = R_DISC
Q_PER_T = PW.PROPS["xl"]["q_per_T"]
UP = np.array([0, 0, 1.0])
Z3, I3 = np.zeros(3), np.eye(3)
SEEDS = [np.radians(s) for s in ([-6.9, 0, -25.8, 0, -57.0, 0, -0.3, 0],        # tulip
                                 [5.6, 0, -63.4, 0, -45.1, 0, 12.9, 0],        # candle
                                 [-40, 0, -60, 0, 20, 0, -10, 0],              # high, over the dome
                                 [50, 0, 40, 0, -90, 0, -90, 0],               # J: down and out, tip curls up
                                 [30, 0, -20, 0, -40, 0, -60, 0],              # low sweep
                                 [55, 0, 80, 0, -100, 0, -100, 0])]            # tight J under the body
GAP_ARM, GAP_BODY, GAP_DISC = 0.010, 0.010, 0.015        # required clearances (m)


def az_of(i, daz=0.0):
    return np.radians(22.5 + 45 * i) + daz


def hub_of(i, q):
    """Hub (blade root plane centre) and thrust axis of arm i, body frame."""
    _, _, R, p = B4.fk(i, q, Z3, I3)
    return p + R[:, 0] * C.BLADE_OFF, R[:, 0]


def hub_pose(i, r, z, daz=0.0, q0=None, seeds=None, axis=UP):
    """Joint angles putting arm i's hub at radius r, height z (above the plate underside), azimuth offset daz, with
    the thrust axis along `axis`.  Returns (q, position error m, axis error deg)."""
    a = az_of(i, daz)
    tgt = np.array([r * np.cos(a), r * np.sin(a), z])
    best = None
    for s in ([q0] if q0 is not None else []) + (SEEDS if seeds is None else seeds):
        q = s.copy()
        for _ in range(30):
            q = B4.ik(i, tgt, axis, q, s, Z3, I3, lead=C.BLADE_OFF, iters=3, w_ax=4.0, w_reg=0.004)
        h, u = hub_of(i, q)
        e = float(np.linalg.norm(h - tgt)); ea = float(np.degrees(np.arccos(np.clip(u @ axis, -1, 1))))
        tau = np.abs(C.joint_torques(i, q, Z3, I3, np.array([14.0 * u]), np.array([h]))) / C.STALL
        score = e * 1e3 + ea + 2.0 * tau.max() + (0 if q0 is None or s is not q0 else -0.5)
        if best is None or score < best[0]:
            best = (score, q, e, ea)
        if q0 is not None and s is q0 and e < 1e-3 and ea < 0.5:
            break                                   # warm start is good: stay on the same branch
    return best[1], best[2], best[3]


# ------------------------------------------------------------------ geometry checks
def disc_pts(h, u, R=R_DISC, n=24):
    e1 = np.cross(u, [1.0, 0, 0])
    if np.linalg.norm(e1) < 0.3: e1 = np.cross(u, [0, 1.0, 0])
    e1 /= np.linalg.norm(e1); e2 = np.cross(u, e1)
    th = np.linspace(0, 2 * np.pi, n, endpoint=False)
    ring = np.cos(th)[:, None] * e1 + np.sin(th)[:, None] * e2
    return np.vstack([h + R * ring, h + 0.55 * R * ring[::2], h[None]])


def disc_dist(P, r, h, u, R=R_DISC):
    """Distance from points P (radii r) to the disc (centre h, normal u, radius R)."""
    v = P - h; dz = v @ u; rad = np.linalg.norm(v - dz[:, None] * u, axis=1)
    return np.sqrt(dz ** 2 + np.clip(rad - R, 0, None) ** 2) - r


def check_config(Q, dead=(), full=True):
    """Geometry of an 8-arm pose in the body frame.  Returns a dict of minimum clearances (m), hub positions, axes."""
    pts = [ST.arm_pts(i, Z3, I3, Q[i], np.zeros(8)) for i in range(8)]
    hubs = np.array([hub_of(i, Q[i])[0] for i in range(8)]); axes = np.array([hub_of(i, Q[i])[1] for i in range(8)])
    out = dict(arm=9.0, body=9.0, disc_arm=9.0, disc_body=9.0, disc_disc=9.0, hubs=hubs, axes=axes)
    ss = np.linspace(C.S_J[0] + 0.015, C.SPIGOT, 36)
    for i in range(8):
        P, r, _ = pts[i]
        out["body"] = min(out["body"], float(C.body_clearance(P, r, Z3).min()))
        for j in range(i + 1, 8):
            P2, r2, _ = pts[j]
            out["arm"] = min(out["arm"], float((np.linalg.norm(P[:, None] - P2[None], axis=2) - r[:, None] - r2[None]).min()))
        if i in dead:
            continue                                 # a stopped, folded claw is covered by the arm points
        dp = disc_pts(hubs[i], axes[i])
        out["disc_body"] = min(out["disc_body"], float(C.body_clearance(dp, np.zeros(len(dp)), Z3).min()))
        for j in range(8):
            P2, r2, _ = pts[j]
            if j == i:                               # own arm: everything before the last pitch joint (j6)
                sel = np.concatenate([ss < C.S_J[6] - 0.005, [False] * 3])
                if sel.any(): out["disc_arm"] = min(out["disc_arm"], float(disc_dist(P2[sel], r2[sel], hubs[i], axes[i]).min()))
            else:
                out["disc_arm"] = min(out["disc_arm"], float(disc_dist(P2, r2, hubs[i], axes[i]).min()))
                if j > i and j not in dead:
                    out["disc_disc"] = min(out["disc_disc"], float(disc_dist(disc_pts(hubs[j], axes[j], n=36), 0.0, hubs[i], axes[i]).min()))
    # plan-view overlap: fraction of each disc lying under a higher disc (wake)
    wake = np.zeros(8)
    for i in range(8):
        for j in range(8):
            if i == j or i in dead or j in dead or hubs[j, 2] <= hubs[i, 2] + 0.02: continue
            d = np.linalg.norm(hubs[i, :2] - hubs[j, :2])
            if d < 2 * R_DISC:
                a = 2 * R_DISC ** 2 * np.arccos(d / (2 * R_DISC)) - 0.5 * d * np.sqrt(4 * R_DISC ** 2 - d * d)
                wake[i] = max(wake[i], a / (np.pi * R_DISC ** 2))
    out["wake"] = wake
    out["footprint"] = float(2 * (np.linalg.norm(hubs[[i for i in range(8) if i not in dead], :2], axis=1) + R_DISC).max())
    out["com"] = C.robot_com(Q, Z3)
    return out


def servo_loads(Q, f):
    """Static joint torque / stall for every arm at thrust f[i] along its axis."""
    L = np.zeros((8, 8))
    for i in range(8):
        h, u = hub_of(i, Q[i])
        L[i] = np.abs(C.joint_torques(i, Q[i], Z3, I3, np.array([f[i] * u]), np.array([h]))) / C.STALL
    return L


def thrust_window(i, q, lim=None):
    """Thrust range (N) along the claw axis for which every joint of arm i stays within lim x stall (static):
    joint torque is linear in thrust, tau = tau_gravity + f * tau_unit."""
    lim = ARM_LIM if lim is None else lim
    h, u = hub_of(i, q)
    t0 = C.joint_torques(i, q, Z3, I3, np.array([0.0 * u]), np.array([h])) / C.STALL
    t1 = C.joint_torques(i, q, Z3, I3, np.array([1.0 * u]), np.array([h])) / C.STALL - t0
    lo, hi = 0.0, 99.0
    for a, b in zip(t0, t1):
        if abs(b) < 1e-9:
            if abs(a) > lim: return 0.0, 0.0
            continue
        f1, f2 = sorted([(-lim - a) / b, (lim - a) / b])
        lo, hi = max(lo, f1), min(hi, f2)
    return (lo, hi) if hi > lo else (0.0, 0.0)


ARM_LIM = 0.75            # static servo limit used for the per-arm thrust ceiling (the flight clutches slip at 0.9 x stall)
F_MIN_CAP = 12.0          # a flight pose must be able to carry at least this much thrust on its arm (N)


# ------------------------------------------------------------------ thrust ceilings and the hover LP
def ceilings(soc=1.0, packs=2, n_fans=8, edf=True):
    """Claw-prop and EDF thrust ceilings at the voltage the packs sag to while hovering (fixed point)."""
    b = PW.Battery(packs, soc)
    e = C.EDF_MAX if edf else 0.0; f = (C.W_ROBOT - e) / n_fans
    for _ in range(20):
        b.step(e, np.full(n_fans, f), np.full((8, 8), 0.25), 0.0, k_claw=PW.PROPS["xl"]["K"])
        e = min(C.EDF_MAX, b.edf_max()) if edf else 0.0; f = (C.W_ROBOT - e) / n_fans
    return PW.claw_max("xl", b.V), (min(C.EDF_MAX, b.edf_max()) if edf else 0.0), b.V


WAKE_LOSS = 0.30          # thrust lost by a rotor fully inside a higher rotor's wake (est., coaxial lower-rotor class)


def hover_lp(Q, dead=(), edf_ok=True, soc=1.0, geo=None):
    """Hover on the live rotors: thrusts minimising the highest claw-prop utilisation (EDF free up to its ceiling),
    then the roll/pitch moment the rotors can still add in the worst direction (N m) while holding the weight."""
    geo = geo or check_config(Q, dead)
    live = [i for i in range(8) if i not in dead]
    fmax, emax, V = ceilings(soc, n_fans=max(len(live), 1), edf=edf_ok)
    cap = fmax * (1 - WAKE_LOSS * geo["wake"][live])
    com = geo["com"]; n = len(live)
    A = np.zeros((3, n + 2)); b = np.array([C.W_ROBOT, 0.0, 0.0])
    for j, i in enumerate(live):
        mo = np.cross(geo["hubs"][i] - com, geo["axes"][i])
        A[:, j] = [geo["axes"][i][2], mo[0], mo[1]]
    me = np.cross(-com, UP)
    A[:, n] = [1.0, me[0], me[1]]                        # EDF (acts along body z through the plate centre)
    res = None
    if n >= 3:
        Aub = np.zeros((n, n + 2)); Aub[np.arange(n), np.arange(n)] = 1.0; Aub[:, n + 1] = -cap
        c = np.zeros(n + 2); c[n + 1] = 1.0; c[n] = 1e-4
        res = linprog(c, A_ub=Aub, b_ub=np.zeros(n), A_eq=A, b_eq=b, bounds=[(0, None)] * n + [(0, emax), (0, None)], method="highs")
    if res is None or not res.success:
        return dict(ok=False, util=np.inf, auth=0.0, f=np.zeros(8), edf=0.0, fmax=fmax, emax=emax, V=V, mz=0.0, lean=0.0)
    f = np.zeros(8); f[live] = res.x[:n]; util = float(res.x[n + 1])
    auth = np.inf
    if util <= 1.0:
        for ph in np.linspace(0, 2 * np.pi, 12, endpoint=False):        # moment authority in 12 directions
            Ae = np.zeros((3, n + 2)); Ae[:, :n + 1] = A[:, :n + 1]; Ae[1, n + 1] = -np.cos(ph); Ae[2, n + 1] = -np.sin(ph)
            c = np.zeros(n + 2); c[n + 1] = -1.0
            r2 = linprog(c, A_eq=Ae, b_eq=b, bounds=[(0, cp) for cp in cap] + [(0, emax), (0, None)], method="highs")
            auth = min(auth, float(r2.x[n + 1]) if r2.success else 0.0)
    else:
        auth = 0.0
    mz = float(sum(-Q_PER_T * B4.SPIN[i] * f[i] for i in live))        # unbalanced rotor reaction torque
    lever = float(sum(f[i] * np.linalg.norm(geo["hubs"][i, :2] - com[:2]) for i in live))
    return dict(ok=util <= 1.0, util=util, auth=float(auth), f=f, edf=float(res.x[n]), fmax=fmax, emax=emax, V=V, mz=mz,
                lean=float(np.degrees(abs(mz) / max(lever, 1e-6))))


# ------------------------------------------------------------------ reachable hub envelope (one arm)
def envelope(i=0, rs=np.arange(0.10, 0.601, 0.02), zs=np.arange(-0.44, 0.541, 0.02)):
    """For each hub (r, z) with the axis up: reachable? clearances ok? thrust the arm can carry there (ARM_LIM x stall)."""
    ok = np.zeros((len(zs), len(rs)), bool); load = np.full((len(zs), len(rs)), np.nan); why = np.zeros((len(zs), len(rs)), int)
    Qs = {}
    for a, z in enumerate(zs):
        q_prev = None
        for b, r in enumerate(rs):
            q, e, ea = hub_pose(i, r, z, q0=q_prev)
            if e > 0.002 or ea > 1.0:
                why[a, b] = 1; q_prev = None; continue                    # out of reach
            h, u = hub_of(i, q)
            P, rr, _ = ST.arm_pts(i, Z3, I3, q, np.zeros(8))
            ss = np.linspace(C.S_J[0] + 0.015, C.SPIGOT, 36); sel = np.concatenate([ss < C.S_J[6] - 0.005, [False] * 3])
            dp = disc_pts(h, u)
            if (C.body_clearance(P, rr, Z3).min() < GAP_BODY or disc_dist(P[sel], rr[sel], h, u).min() < GAP_DISC
                    or C.body_clearance(dp, np.zeros(len(dp)), Z3).min() < GAP_DISC):
                why[a, b] = 2; q_prev = q; continue                       # hits itself or the body
            lo, hi = thrust_window(i, q)
            load[a, b] = hi
            if hi < F_MIN_CAP or lo > 6.0:
                why[a, b] = 3; q_prev = q; continue                       # arm cannot carry a useful thrust here
            ok[a, b] = True; Qs[(round(float(r), 3), round(float(z), 3))] = q; q_prev = q
    return rs, zs, ok, load, why, Qs


# ------------------------------------------------------------------ the height track and special poses (arm-independent)
TRACK_PTS = np.array([[-0.02, 0.39], [0.10, 0.40], [0.22, 0.38], [0.353, 0.36], [0.46, 0.26]])     # (hub z, hub r)
Z_LO, Z_HI, Z_TULIP = -0.02, 0.46, 0.353


def track_r(z):
    return float(np.interp(z, TRACK_PTS[:, 0], TRACK_PTS[:, 1]))


def _build_track(dz=0.01):
    """Joint angles along the track, solved downward and upward from the tulip so neighbours stay on one branch."""
    zs = np.round(np.arange(Z_LO, Z_HI + 1e-9, dz), 4); Q = np.zeros((len(zs), 8)); cap = np.zeros(len(zs))
    k0 = int(np.argmin(np.abs(zs - Z_TULIP)))
    q, e, ea = hub_pose(0, track_r(zs[k0]), zs[k0]); Q[k0] = q
    for rng in (range(k0 + 1, len(zs)), range(k0 - 1, -1, -1)):
        q = Q[k0]
        for k in rng:
            q, e, ea = hub_pose(0, track_r(zs[k]), zs[k], q0=q)
            assert e < 2e-3 and ea < 1.0, (zs[k], e, ea)
            Q[k] = q
    for k in range(len(zs)):
        cap[k] = thrust_window(0, Q[k])[1]
    return zs, Q, cap


_TR = None


def track():
    global _TR
    if _TR is None:
        if os.path.exists("flex_track.npz"):
            z = np.load("flex_track.npz"); _TR = (z["zs"], z["Q"], z["cap"])
        else:
            _TR = _build_track(); np.savez("flex_track.npz", zs=_TR[0], Q=_TR[1], cap=_TR[2])
    return _TR


def q_track(z):
    zs, Q, _ = track()
    z = float(np.clip(z, Z_LO, Z_HI))
    return np.array([np.interp(z, zs, Q[:, k]) for k in range(8)])


_SP = {}


def special(name, i=0, daz=0.0):
    """Named poses off the track (cached; the yaw joints flip sign with the azimuth offset, so key on daz)."""
    key = (name, round(float(np.degrees(daz)), 1))
    if key in _SP: return _SP[key]
    a = az_of(0); rad = np.array([np.cos(a), np.sin(a), 0])
    if name == "deep":            # hub 100 mm below the plate underside, thrust axis leaning 20 deg outward
        ax = np.sin(20 * D) * rad + np.cos(20 * D) * UP
        q, e, ea = hub_pose(0, 0.36, -0.10, axis=ax)
    elif name == "candle":        # tight and high: the body hangs under the rotors
        q, e, ea = hub_pose(0, 0.30, 0.45)
    elif name == "tier_hi":       # narrow two-tier stack
        q, e, ea = hub_pose(0, 0.21, 0.47)
    elif name == "tier_lo":
        q, e, ea = hub_pose(0, 0.21, 0.29)
    elif name == "tuck":          # a dead arm folded up beside the dome (claw folded): mass close to the centre
        q, e, ea = hub_pose(0, 0.17, 0.44)
    elif name.startswith("z"):    # track height with an azimuth offset (gap closing): "z0.353"
        z = float(name[1:]); q, e, ea = hub_pose(0, track_r(z), z, daz=daz, q0=q_track(z))
    else:
        raise KeyError(name)
    assert e < 3e-3 and ea < 1.5, (name, daz, e, ea)
    _SP[key] = q
    return q


def pose_q(spec):
    """spec: float = hub height on the track; str = special pose; (str or float, daz_rad) = with an azimuth offset."""
    if isinstance(spec, np.ndarray): return spec          # explicit joint angles (flexodd4 poses)
    if isinstance(spec, tuple):
        base, daz = spec
        if abs(daz) < 1e-6: return pose_q(base)
        return special(base if isinstance(base, str) else f"z{base:.3f}", daz=daz)
    if isinstance(spec, str): return special(spec)
    return q_track(spec)


def config(specs):
    return np.array([pose_q(s) for s in specs])


def caps_of(Q, lim=None):
    return np.array([thrust_window(i, Q[i], lim)[1] for i in range(8)])


# ------------------------------------------------------------------ mode library
def _wedge(phi, z0=0.21, amp=0.21):
    return [float(np.clip(z0 + amp * np.cos(az_of(i) - phi), Z_LO, 0.43)) for i in range(8)]


MODES = {
    "TULIP":        dict(specs=[Z_TULIP] * 8, text="all 8 rotors in one plane (the rev 4 flight pose)"),
    "CANDLE":       dict(specs=["candle"] * 8, text="rotors tight and high, body hangs below like a pendulum", lean=8.0),
    "CROWN":        dict(specs=[0.43, 0.02] * 4, text="every other rotor high, the rest low"),
    "HANG + 2 LOW": dict(specs=[0.42, 0.42, "deep", 0.42, 0.42, 0.42, "deep", 0.42],
                         text="hangs under 6 high rotors; arms 2 + 6 droop below the body, leaning out 20 deg"),
    "DOUBLE HELIX": dict(specs=[0.43, 0.29, 0.15, 0.01, 0.43, 0.29, 0.15, 0.01], text="two staircases, opposite arms level"),
    "STAIRCASE":    dict(specs=[0.00 + 0.06 * i for i in range(8)], text="one spiral: each rotor 60 mm above the last"),
    "WEDGE":        dict(specs=_wedge(np.radians(22.5)), text="rotor plane slanted 30 deg while the body stays level"),
    "LOPSIDED":     dict(specs=[0.02, 0.02, 0.02, Z_TULIP, 0.42, 0.42, 0.42, Z_TULIP], text="three arms droop on one side"),
    "NARROW":       dict(specs=["tier_hi", "tier_lo"] * 4, text="two overlapping tiers: 0.61 m wide instead of 0.91 m", lean=8.0),
}
ORDER = list(MODES)
LEAN_DEFAULT = 30.0        # tentacle-steering lean limit (deg); tightly packed modes carry their own smaller "lean"


def mode_Q(name):
    return config(MODES[name]["specs"])


# ------------------------------------------------------------------ recovery re-poses
DAZ_MAX = np.radians(28)


def close_gap(dead, lim=DAZ_MAX):
    """Azimuth offsets for the live arms: spread into the gap left by dead rotors (each arm relaxes toward the middle
    of its live neighbours, limited to +-lim by the root yaw joint)."""
    live = [i for i in range(8) if i not in dead]
    base = {i: 22.5 + 45 * i for i in live}; phi = dict(base)
    if len(live) < 3 or not dead: return np.zeros(8)
    for _ in range(200):
        for k, i in enumerate(live):
            a = phi[live[k - 1]]; b = phi[live[(k + 1) % len(live)]]
            while a > phi[i]: a -= 360
            while b < phi[i]: b += 360
            phi[i] += 0.5 * (np.clip(0.5 * (a + b), base[i] - np.degrees(lim), base[i] + np.degrees(lim)) - phi[i])
    out = np.zeros(8)
    for i in live: out[i] = np.radians(phi[i] - base[i])
    return out


def recover_specs(specs, dead, scale=1.0):
    """Mode pose after losing the rotors in `dead`: dead arms tuck beside the dome, live arms close the gap.
    Arms on special (off-track) poses keep their place."""
    daz = close_gap(dead) * scale
    out = []
    for i, s in enumerate(specs):
        if i in dead: out.append("tuck")
        elif isinstance(s, (str, np.ndarray)) or abs(daz[i]) < np.radians(1.0): out.append(s)
        else: out.append((round(float(s), 3), float(np.round(np.degrees(daz[i]) / 2) * 2 * D)))
    return out


def geometry_ok(geo):
    return (geo["arm"] >= GAP_ARM and geo["body"] >= GAP_BODY and geo["disc_arm"] >= GAP_DISC and geo["disc_body"] >= GAP_DISC
            and geo["disc_disc"] >= GAP_DISC)


UTIL_OK, AUTH_OK = 0.85, 3.0        # "flyable": hover uses <= 85 % of the busiest rotor and >= 3 N m is left in any direction


def evaluate(specs, dead=(), edf_ok=True, soc=1.0):
    """Geometry + hover feasibility of a pose with some rotors dead.  Per-rotor ceilings include the arm's own
    static limit (thrust_window) and the wake loss."""
    Q = config(specs); geo = check_config(Q, dead)
    r = hover_lp_caps(Q, geo, dead, edf_ok, soc)
    r["geo_ok"] = geometry_ok(geo); r["geo"] = geo; r["Q"] = Q
    r["grade"] = 0 if (not r["ok"] or not r["geo_ok"]) else (2 if (r["util"] <= UTIL_OK and r["auth"] >= AUTH_OK) else 1)
    return r


def hover_lp_caps(Q, geo, dead, edf_ok, soc):
    global WAKE_LOSS
    caps = caps_of(Q)
    fmax = ceilings(soc, n_fans=max(8 - len(dead), 1), edf=edf_ok)[0]
    # fold the arm limits into the wake term so hover_lp sees one ceiling per rotor
    w0 = geo["wake"].copy()
    eff = np.minimum(fmax * (1 - WAKE_LOSS * w0), caps)
    geo["wake"] = (1 - eff / fmax) / WAKE_LOSS
    r = hover_lp(Q, dead, edf_ok, soc, geo)
    geo["wake"] = w0; r["cap"] = eff
    return r


def best_recovery(specs, dead, edf_ok=True, soc=1.0):
    """As-is (dead arms stay where they are) vs re-posed (tuck + close the gap at full / half spread); best grade wins."""
    cands = [("as-is", list(specs))] + ([("re-posed", recover_specs(specs, dead, 1.0)), ("re-posed (half)", recover_specs(specs, dead, 0.5)),
                                         ("tuck only", recover_specs(specs, dead, 0.0))] if dead else [])
    best = None
    for name, sp in cands:
        try:
            r = evaluate(sp, dead, edf_ok, soc)
        except AssertionError:
            continue
        r["how"] = name; r["specs"] = sp
        key = (r["grade"], r["auth"] if r["ok"] else -1)
        if best is None or key > best[0]: best = (key, r)
        if name == "as-is": asis = r
    return asis, best[1]


def block_of(dead):
    """Largest run of adjacent dead rotors."""
    if not dead: return 0
    b = 0
    for s in range(8):
        n = 0
        while n < 8 and (s + n) % 8 in dead: n += 1
        b = max(b, n)
    return b


def _red_case(a):
    dead, edf_ok, soc = a
    row = dict(dead=list(dead), edf=edf_ok, block=block_of(dead), asis=[], best=[], how=[], util=[], auth=[])
    for name in ORDER:
        r0, r1 = best_recovery(MODES[name]["specs"], dead, edf_ok, soc)
        row["asis"].append(int(r0["grade"])); row["best"].append(int(r1["grade"])); row["how"].append(r1["how"])
        row["util"].append(float(min(r1["util"], 9.99))); row["auth"].append(float(r1["auth"]))
    return row


def summarize_red(res):
    print("failure class                      cases | modes flyable as-is (min/mean of 9) | after re-pose (min/mean) | cases with no flyable mode | marginal-only")
    groups = {}
    for r in res:
        groups.setdefault((r["edf"], len(r["dead"]), r["block"]), []).append(r)
    for (edf, n, blk), rows in sorted(groups.items(), key=lambda kv: (not kv[0][0], kv[0][1], kv[0][2])):
        a = np.array([[g == 2 for g in r["asis"]] for r in rows]).sum(1); b = np.array([[g == 2 for g in r["best"]] for r in rows]).sum(1)
        m = np.array([[g >= 1 for g in r["best"]] for r in rows]).sum(1)
        lab = ("EDF on " if edf else "EDF OUT") + f", {n} rotor(s) out" + (f", {blk} adjacent" if n > 1 else "")
        print(f"{lab:34s} {len(rows):5d} | {a.min():2d} / {a.mean():4.1f}                        | {b.min():2d} / {b.mean():4.1f}              | {int((b == 0).sum()):3d}"
              f"                        | {int(((b == 0) & (m > 0)).sum()):3d}")
    for edf in (True, False):
        rr = [r for r in res if r["edf"] == edf]
        ok = sum(1 for r in rr if max(r["best"]) == 2); ok0 = sum(1 for r in rr if max(r["asis"]) == 2)
        print(f"{'with EDF' if edf else 'EDF out'}: {ok} of {len(rr)} rotor-loss combinations tested keep at least one flyable mode ({ok0} without re-posing)")


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "envelope"
    if cmd == "envelope":
        rs, zs, ok, load, why, Qs = envelope()
        np.savez("flex_envelope.npz", rs=rs, zs=zs, ok=ok, load=load, why=why)
        print("reachable cells:", int(ok.sum()), "of", ok.size)
        print("   r(mm): " + " ".join(f"{int(round(r * 100)):2d}" for r in rs) + "  (x10 mm)")
        for a in range(len(zs) - 1, -1, -1):
            print(f"z {zs[a] * 1000:+5.0f}  " + " ".join((f"{min(load[a, b], 28):2.0f}" if ok[a, b] else " " + ".-xL"[why[a, b]]) for b in range(len(rs))))
        zz = zs[ok.any(1)]; print(f"hub height range {zz.min() * 1000:.0f} .. {zz.max() * 1000:.0f} mm relative to the plate underside")
    elif cmd == "modes":
        zs, Qt, cap = track()
        print(f"track: {len(zs)} poses, max joint step {np.degrees(np.abs(np.diff(Qt, axis=0)).max()):.1f} deg per 10 mm, arm thrust cap {cap.min():.0f}..{cap.max():.0f} N")
        out = {}
        for name in ORDER:
            r = evaluate(MODES[name]["specs"]); g = r["geo"]
            L = servo_loads(r["Q"], r["f"])
            out[name] = dict(z=[float(h) for h in g["hubs"][:, 2]], r=[float(np.linalg.norm(h[:2])) for h in g["hubs"]], f=r["f"].tolist(), edf=r["edf"],
                             util=r["util"], auth=r["auth"], cap=r["cap"].tolist(), arm=g["arm"], body=g["body"], disc_arm=g["disc_arm"],
                             disc_body=g["disc_body"], disc_disc=g["disc_disc"], wake=g["wake"].tolist(), footprint=g["footprint"],
                             com=g["com"].tolist(), servo=float(L.max()), spread=float(np.ptp(g["hubs"][:, 2])), grade=r["grade"],
                             Q=np.degrees(r["Q"]).round(2).tolist(), text=MODES[name]["text"])
            print(f"{name:13s} grade {r['grade']} | spread {np.ptp(g['hubs'][:, 2]) * 1000:4.0f} mm | footprint {g['footprint']:.2f} m | thrust {r['f'].min():4.1f}..{r['f'].max():4.1f} N "
                  f"+ EDF {r['edf']:4.1f} | util {r['util']:.2f} auth {r['auth']:4.1f} N m | servo {L.max():.2f} | clear arm {g['arm'] * 1000:4.0f} body {g['body'] * 1000:4.0f} "
                  f"disc-arm {g['disc_arm'] * 1000:4.0f} disc-body {g['disc_body'] * 1000:4.0f} disc-disc {g['disc_disc'] * 1000:4.0f} mm | wake {g['wake'].max():.2f} | com {np.round(g['com'] * 1000)}")
        json.dump(out, open("flex_modes.json", "w"), indent=1)
    elif cmd == "redundancy":
        from multiprocessing import Pool
        soc = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
        cases = [(tuple(d), e) for e in (True, False) for n in range(0, 6 if e else 5) for d in itertools.combinations(range(8), n)]
        with Pool(2) as P:
            res = P.map(_red_case, [(d, e, soc) for d, e in cases], chunksize=4)
        json.dump(dict(soc=soc, cases=res), open(f"flex_redundancy_{int(soc * 100)}.json", "w"))
        summarize_red(res)
