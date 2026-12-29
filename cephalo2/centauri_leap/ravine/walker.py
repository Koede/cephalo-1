#!/usr/bin/env python3
"""Centauri-1 walking the ravine: planner (footholds, centre-of-mass path, body height and pitch), whole-body controller, monitor.

Plan (offline, the terrain is known):
  1. crawl gait, one hoof in the air at a time (hind L, fore L, hind R, fore R); footholds picked on the exact height map
  2. horizontal centre-of-mass path: a QP over the whole walk, zero-moment point inside the planted hooves with a margin,
     least acceleration, hooves inside the reach of each leg, sway limited in the narrows
  3. body height and pitch: a second QP, every pivot inside the leg's reach over its hoof, the back under the roof, the belly
     over the rocks, least vertical and pitch acceleration
  4. swing paths over the real ground profile, minimum-jerk; joint angles by closed-form IK
Control (500 Hz, physics 1 kHz): wanted body wrench from the plan plus feedback -> hoof forces (friction cones, NNLS) -> joint
torques, plus joint PD; every torque goes through the motor envelope (peak to half speed, linear to zero at no-load speed).
The body pose is taken from the simulator (perfect state estimate; a real robot will not have that)."""
import os, json
import numpy as np, scipy.sparse as sp, mujoco, clarabel
import course as CO, core as K
HERE = os.path.dirname(os.path.abspath(__file__)); D = np.pi / 180
INFO = json.load(open(os.path.join(HERE, "robot_info.json")))
LEGS = ("hindL", "foreL", "hindR", "foreR"); G = 9.81; HOOF = INFO["legs"]["fore"]["hoof_h"] * 1e-3
JN = ("abd", "yaw", "q0", "q1")
s_ = lambda th: np.stack([-np.sin(th), -np.cos(th)], -1)


class Leg:
    """closed-form kinematics of one leg kind, left side, in the torso frame (m, rad); the right side is mirrored in y."""
    def __init__(s, k):
        L = INFO["legs"][k]; o = {a: np.array(b) * 1e-3 for a, b in L["org"].items()}; s.k = k
        s.piv = np.array(L["pivot"]) * 1e-3; s.a = np.array([0, o["cradle"][1], o["cradle"][2]]); s.c = L["hoof_const"] * D
        j = json.load(open(os.path.join(HERE, "leg_geom.json")))[k]
        s.L1, s.L2, s.L3, s.L4 = j; s.rng = {a: np.array(b) * D for a, b in L["range"].items()}
        if k == "hind": s.rng["q1"][1] = min(s.rng["q1"][1], 134 * D)            # past this the hind links would touch the body shell (6.7 mm left here, exact mesh sweep)
    def A(s, fold): return s.L1 * s_(np.zeros_like(fold)) + s.L3 * s_(np.full_like(fold, s.c)) + s.L4 * s_(s.c + fold)
    def planar(s, q0, q1, fold):
        A = s.A(fold); c, n = np.cos(-q0), np.sin(-q0)                       # rotate (x, z) by -q0 about y: x' = x c + z s, z' = -x s + z c
        return np.stack([A[..., 0] * c + A[..., 1] * n, -A[..., 0] * n + A[..., 1] * c], -1) + s.L2 * s_(q1 - q0)
    def fk(s, abd, q0, q1, fold):
        P = s.planar(q0, q1, fold); y, z = -s.a[1], P[..., 1] - s.a[2]
        return np.stack([P[..., 0], np.cos(abd) * y - np.sin(abd) * z, np.sin(abd) * y + np.cos(abd) * z], -1) + s.a + s.piv
    def ik(s, p, fold):
        """p (n,3) hoof ball in the torso frame (left side) -> abd, q0, q1, miss (m, how far out of reach)."""
        t = p - s.piv - s.a; r2 = np.maximum(t[..., 1] ** 2 + t[..., 2] ** 2 - s.a[1] ** 2, 1e-6); Pz = s.a[2] - np.sqrt(r2)
        abd = np.arctan2(t[..., 2], t[..., 1]) - np.arctan2(Pz - s.a[2], -s.a[1]); abd = (abd + np.pi) % (2 * np.pi) - np.pi
        A = s.A(fold); a = np.hypot(A[..., 0], A[..., 1]); al = np.arctan2(-A[..., 0], -A[..., 1]); Px = t[..., 0]
        rho = np.hypot(Px, Pz); be = np.arctan2(-Px, -Pz); cg = (rho ** 2 + a ** 2 - s.L2 ** 2) / (2 * rho * a); miss = np.maximum(np.abs(cg) - 1, 0) * a
        ga = np.arccos(np.clip(cg, -1, 1)); best = None
        for sg in (1, -1):
            q0 = al - (be + sg * ga); q0 = (q0 + np.pi) % (2 * np.pi) - np.pi; v = np.stack([Px, Pz], -1) - a[..., None] * s_(al - q0)
            q1 = np.arctan2(-v[..., 0], -v[..., 1]) + q0; q1 = (q1 + np.pi) % (2 * np.pi) - np.pi
            bad = np.maximum(s.rng["q1"][0] - q1, 0) + np.maximum(q1 - s.rng["q1"][1], 0) + np.maximum(s.rng["q0"][0] - q0, 0) + np.maximum(q0 - s.rng["q0"][1], 0)
            if best is None: best = [q0, q1, bad]
            else: m = bad < best[2]; best = [np.where(m, q0, best[0]), np.where(m, q1, best[1]), np.where(m, bad, best[2])]
        return abd, best[0], best[1], miss + best[2] * 0.15


    def ik1(s, x, y, z, fold):
        """one leg, plain floats (the 500 Hz loop)."""
        from math import sin, cos, atan2, sqrt, acos, hypot, pi
        tx, ty, tz = x - s.piv[0] - s.a[0], y - s.piv[1] - s.a[1], z - s.piv[2] - s.a[2]; ay, az = s.a[1], s.a[2]
        Pz = az - sqrt(max(ty * ty + tz * tz - ay * ay, 1e-6)); abd = (atan2(tz, ty) - atan2(Pz - az, -ay) + pi) % (2 * pi) - pi
        Ax = -s.L3 * sin(s.c) - s.L4 * sin(s.c + fold); Az = -s.L1 - s.L3 * cos(s.c) - s.L4 * cos(s.c + fold); a = hypot(Ax, Az); al = atan2(-Ax, -Az); rho = hypot(tx, Pz); be = atan2(-tx, -Pz)
        ga = acos(min(1., max(-1., (rho * rho + a * a - s.L2 ** 2) / (2 * rho * a)))); best = None; r0, r1 = s.rng["q0"], s.rng["q1"]
        for g in (ga, -ga):
            q0 = (al - be - g + pi) % (2 * pi) - pi; vx, vz = tx + a * sin(al - q0), Pz + a * cos(al - q0); q1 = (atan2(-vx, -vz) + q0 + pi) % (2 * pi) - pi
            bad = max(r1[0] - q1, 0) + max(q1 - r1[1], 0) + max(r0[0] - q0, 0) + max(q0 - r0[1], 0)
            if best is None or bad < best[0]: best = (bad, q0, q1)
        A = s.rng["abd"][1]; return np.array([min(A, max(-A, abd)), 0., min(r0[1], max(r0[0], best[1])), min(r1[1], max(r1[0], best[2]))])


LK = {k: Leg(k) for k in ("fore", "hind")}
SGN = {l: (1 if l.endswith("L") else -1) for l in LEGS}
REST = {l: LK[l[:4]].fk(*[np.array(v) for v in (0., INFO["legs"][l[:4]]["stand"]["q0"] * D, INFO["legs"][l[:4]]["stand"]["q1"] * D, 0.)]) * [1, SGN[l], 1] - [0, 0, HOOF] for l in LEGS}


def quat(th, ro):
    """pitch th (nose down) then roll ro (left side up): Ry(th) Rx(ro)."""
    a, b, c, e = np.cos(th / 2), np.sin(th / 2), np.cos(ro / 2), np.sin(ro / 2); return a * c, a * e, b * c, -b * e


def reach_table(k, m=0.0):
    """pivot height above the hoof ball: lowest and highest against the hoof's fore-aft offset from the pivot, inside the joint limits."""
    L = LK[k]; Q0, Q1 = np.meshgrid(np.linspace(*L.rng["q0"], 181), np.linspace(*L.rng["q1"], 181)); P = L.planar(Q0, Q1, np.zeros_like(Q0)).reshape(-1, 2)
    xs = np.arange(-.20, .2401, .01); lo, hi = [], []
    for x in xs: q = -P[np.abs(P[:, 0] - x) < .006][:, 1]; lo.append(q.min() if len(q) else .4); hi.append(q.max() if len(q) else .4)
    return xs, np.array(lo) + m, np.array(hi) - m
RT = {k: reach_table(k) for k in ("fore", "hind")}
mj = lambda s: s ** 3 * (10 - 15 * s + 6 * s * s)

P0 = dict(stride=0.16, Ts=0.60, Td=0.22, clear=0.035, margin=0.030, h=-0.012, wfoot=1.0, edge=1.0, waccx=1.0, wz=1.0, wpitch=1.0, xshift=0.0, kpj=420., kdj=8., kpst=60., kdst=2.5,
          kpc=60., kdc=14., kpr=900., kdr=70., fold=0.0, sag=0.0, shin=1.0, wtau=0.05, ramp=0.12, follow=0.6, dive=0.008, seek=0.30, tall=1.0, stone=1.8, dp=0.0, edgeguard=1, roll=6.0, grip_hold=0.06, brake=0.0, memo=0, firm=0,
          feel=0.018, gz=0.0, wary=0, hang=0.0, tip=0.0, ease=0, poise=0.0, guard=0.0, finish=9.0, median=0, stumble=0.0)


def qp(H, q, A, lo, hi):
    """min 1/2 x'Hx + q'x, lo <= Ax <= hi, by an interior point method: same answer every time, solved to the end."""
    A = A.tocsr(); eq = np.isfinite(lo) & np.isfinite(hi) & (hi - lo < 1e-12); u = np.isfinite(hi) & ~eq; l = np.isfinite(lo) & ~eq; G_ = sp.vstack([A[eq], A[u], -A[l]], format="csc"); h = np.r_[hi[eq], hi[u], -lo[l]]
    o = clarabel.DefaultSettings(); o.verbose = False; o.max_threads = 1; o.tol_gap_abs = o.tol_gap_rel = o.tol_feas = 1e-7; z = clarabel.DefaultSolver(sp.triu(H, format="csc"), q, G_, h, [clarabel.ZeroConeT(int(eq.sum())), clarabel.NonnegativeConeT(int(u.sum() + l.sum()))], o).solve()
    x = np.array(z.x)
    if "Solved" not in str(z.status) or not np.isfinite(x).all(): raise ValueError("no plan: " + str(z.status))
    return x, str(z.status)


class Plan:
    def __init__(s, terrain, par, sec=None, x_goal=8.0, dt=0.02, body=None, x0=0.0, start=None):
        """sec: function x -> dict of overrides (per-section tuning)."""
        terrain = terrain.filtered(int(par.get("median", 0))); s.T = terrain; s.P = par; s.start = start; s.goal = x_goal; s.x0_ = x0; s.seq = None; s.sec = sec or (lambda x: {}); s.dt = dt; s.body = body or dict(top=[], belly=[])
        s.g = lambda x, k: s.sec(x).get(k, par[k])
        s.com0 = np.array([0.0875, 0.0, 0.45]); s.footholds(x_goal, x0); s.coff = None; s.ws = {}
        T = terrain; j0, j1 = T.ij(0, -.26)[1], T.ij(0, .26)[1]; k0, k1 = T.ij(0, -.13)[1], T.ij(0, .13)[1]; from scipy import ndimage as N
        s.roof1 = N.minimum_filter1d(T.R[:, j0:j1 + 1].min(1), int(par.get("duck", 21))); s.bel1 = N.maximum_filter1d(T.H[:, k0:k1 + 1].max(1), 9); s.ix = lambda x: min(max(int(round((x - T.x0) / T.res)), 0), T.nx - 1)
        for it in range(2): s.horizontal(); s.vertical(); s.limbs(); s.com_offset()
        if par.get("repair", 1): s.repair(int(np.clip(2 * (x_goal - x0), 3, 6 if start else 14)))
        s.horizontal(); s.vertical(); s.limbs(); s.com_offset()
        s.horizontal(); s.vertical(); s.limbs(); s.fine()

    # ------------------------------------------------------------ footholds
    def maps(s):
        """footing quality of every cell, for a hoof centred there (exact height map, 10 mm)."""
        from scipy import ndimage as N
        H = s.T.H; e_ = 2 * int(s.P["wary"]); mx = lambda a, b, e=0: N.maximum_filter(H, (a + e, b + e), mode="nearest"); mn = lambda a, b, e=0: N.minimum_filter(H, (a + e, b + e), mode="nearest")
        Z = mx(7, 5); mean = N.uniform_filter(H, (7, 5), mode="nearest"); gx = np.abs(N.uniform_filter1d(H, 3, 0)[6:] - N.uniform_filter1d(H, 3, 0)[:-6]); gx = np.pad(gx, ((3, 3), (0, 0)), mode="edge")
        g = N.uniform_filter1d(H, 3, 1); gy = np.pad(np.abs(g[:, 4:] - g[:, :-4]), ((0, 0), (2, 2)), mode="edge")
        s.Zm = Z; s.Cm = s.P["wfoot"] * ((Z - mean) * 90 + (gx + gy) * 25 + np.clip(gx + gy - .010, 0, .05) * 120) + s.P["edge"] * (np.clip(Z - mn(11, 9, e_) - .012, 0, .05) * 25 + np.clip(mx(13, 9, e_) - Z - .02, 0, .08) * 22) + s.P["shin"] * np.clip(mx(11, 9, e_) - Z - .026, 0, .05) * 100; s.Cm += np.clip(N.grey_closing(np.maximum(H, -1), (27, 27), mode="nearest") - Z - .025, 0, .1) * 120; s.Cm += s.P["stone"] * s.T.L; s.Cm[H < -1] = 1e3            # no hoof down a pothole
    def pick(s, x0, y0, zp, l, rx=.06, ry=.03, xm=9e9):
        if not hasattr(s, "Zm"): s.maps()
        T = s.T; i, j = T.ij(x0, y0); a, b = int(rx / T.res), int(ry / T.res); I = np.clip(np.arange(i - a, i + a + 1), 0, T.nx - 1); J = np.arange(j - b, j + b + 1); Z = s.Zm[np.ix_(I, J)]
        X = T.x0 + I * T.res; Y = T.y0 + J * T.res; C = s.Cm[np.ix_(I, J)] + .35 * (((X - x0) / .05) ** 2)[:, None] + .35 * (((Y - y0) / .03) ** 2)[None] + 3 * np.abs(Z - zp) + 80 * np.maximum(np.abs(Z - zp) - .13, 0) + 1e3 * np.maximum(X - xm, 0)[:, None]; k = np.unravel_index(np.argmin(C), C.shape)
        if C[k] > 2.2 and rx < .1 and rx > .04: return s.pick(x0, y0, zp, l, .11, .06, xm)            # nothing good near the wanted spot: look wider
        return np.array([X[k[0]], Y[k[1]], Z[k]])
    def strides(s, x0, x1):
        """stride length of every gait cycle, by dynamic programming over the whole course: hooves land on good rock and line up with the ledges."""
        P = s.P; S0 = P["stride"]
        if not P["dp"]: return None
        s.maps(); T = s.T; ss = np.arange(.10, min(S0 + .045, .27), .01); xs = np.arange(x0, x1 + 1e-6, .01); lg = LEGS; n = len(xs)
        C = K.cycles(s.Zm, np.minimum(s.Cm, 50.), T.x0, T.y0, xs, ss, np.array([REST[l] for l in lg]), np.array([LK[l[:4]].piv for l in lg]), np.array([l[:4] == "fore" for l in lg]), RT["fore"][0], np.array([RT["fore"][1], RT["hind"][1]]), np.array([RT["fore"][2], RT["hind"][2]]), HOOF, .025)
        C = P["dp"] * C + .3 + .8 * ((ss - S0) / .04) ** 2; k = np.round(ss / .01).astype(int); V = np.zeros((n, 30)); A = np.zeros((n, 30), int); a_ = np.arange(30)      # state: position and the last stride (no sudden changes)
        for i in range(n - 2, -1, -1):
            nx = np.minimum(i + k, n - 1); Q = C[i] + np.where(i + k >= n - 1, 0, V[nx, k]); D_ = Q[None] + .12 * np.maximum(np.abs(k[None] - a_[:, None]) - 2, 0) ** 2; j = D_.argmin(1); A[i] = j; V[i] = D_[a_, j]
        i, p, out = 0, int(round(S0 / .01)), []
        while i < n - 1: j = A[i, p]; out.append(float(ss[j])); p = int(k[j]); i += p
        return out
    def footholds(s, x_goal, x0=0.0):
        seq = s.seq or s.strides(x0, x_goal); nc = 0; s.strd = []; s.cyt = []; soft = bool(s.start and s.P["ease"] > 1); s.lead = 1.0 + (float(np.clip(abs(s.start["c"][0] - x0 - s.com0[0]) / .10 - .4, 0, 1)) if soft else 0.)
        u_ = lambda t: np.clip(np.asarray(t) / s.lead, 0, 1); s.dec = (lambda t: 1 - mj(u_(t))) if soft else (lambda t: np.zeros_like(np.asarray(t, float)))         # from the real stance to the ideal one, before the first hoof lifts
        X = x0; t = s.lead; foot = {l: np.r_[REST[l][:2] + [x0, 0], 0.0] for l in LEGS}
        for l in LEGS: foot[l] = np.array(s.start["feet"][l], float) if s.start else s.pick(*foot[l][:2], s.T.h(*foot[l][:2]), l, *((.001, .001) if x0 == 0 else (.03, .02)))
        s.steps = []; s.foot0 = {l: foot[l].copy() for l in LEGS}; s.xref = [(0, X), (t - s.P["Td"], X)]
        order = LEGS
        if s.start:                                                             # the hoof that stands worst goes first
            e = [np.hypot(*(foot[l][:2] - REST[l][:2] - [X, 0])) for l in LEGS]; k = int(np.argmax(e)); order = LEGS[k:] + LEGS[:k]
        while X < x_goal:
            S = seq[nc] if seq and nc < len(seq) else s.g(X + .1, "stride"); S = min(S, max(x_goal - X, .02)); S = min(S, .13) if s.start and nc == 0 else S; S = x_goal - X if x_goal - X < min(S + .06, .26) else S; nc += 1; last = x_goal - X <= S + 1e-6
            for i, l in enumerate(order):
                Ts, Td = s.g(X + .1, "Ts"), s.g(X + .1, "Td")
                s.strd.append(S); s.cyt.append(t) if i == 0 else None; s.strd = s.strd if i == 0 else s.strd[:-1]; S2 = 0 if last else (seq[nc] if seq and nc < len(seq) else s.g(X + S + .1, "stride")); ahead = S * (i + 1) / 4 + min(3 / 8 * S2 + .0, (3 / 8) * .5 * (S + S2)) if not last else S
                xf = X + REST[l][0] + ahead; y0 = REST[l][1]; xm = foot["fore" + l[4:]][0] - .085 if l[:4] == "hind" else 9e9; f = s.pick(min(xf, xm), y0, foot[l][2], l, xm=xm)          # never on the front hoof of the same side
                if not hasattr(s, "Zm"): s.maps()
                rise = max(float(max(s.Zm[s.T.ij(foot[l][0] + (f[0] - foot[l][0]) * e, foot[l][1] + (f[1] - foot[l][1]) * e)] for e in np.linspace(0, 1, 9))) - min(foot[l][2], f[2]) - .04, 0); Ts = Ts * (1 + min(s.P["tall"] * rise / .1, 1.5))      # tall steps take longer
                s.steps.append(dict(l=l, t0=t, t1=t + Ts, a=foot[l].copy(), b=f, X=X)); foot[l] = f; t += Ts + Td
            X += S; s.xref.append((t - Td / 2, X))
        s.tend = t + 1.0; s.xref.append((s.tend, X)); s.n = int(s.tend / s.dt) + 1; s.t = np.arange(s.n) * s.dt; s.X = X
        # contact table and the planted hoof positions over time
        s.con = {l: np.ones(s.n, bool) for l in LEGS}; s.pos = {l: np.tile(s.foot0[l], (s.n, 1)) for l in LEGS}
        for st in s.steps:
            i0, i1 = int(np.ceil(st["t0"] / s.dt)), int(np.ceil(st["t1"] / s.dt)); s.con[st["l"]][i0:i1] = False; s.pos[st["l"]][i0:] = st["b"]; st["i"] = (i0, i1)

    def repair(s, tries=14):
        """where the balance point would leave the safe middle of the planted hooves, change the strides around that spot."""
        def fit(n_):
            if n_ != s.n: s.coff = s.coff[np.minimum(np.arange(s.n), len(s.coff) - 1)] if s.coff is not None else None; s.ro = s.ro[np.minimum(np.arange(s.n), len(s.ro) - 1)]; s.z = s.z[np.minimum(np.arange(s.n), len(s.z) - 1)]
        def J():                                                                 # how far out of balance and out of reach, over time (mm)
            s.vertical(); s.limbs(); s.bad = np.maximum.reduce([s.sl, s.vsl, .35 * np.maximum(s.miss.max(1)[s.kidx] - .006, 0)]); v = np.maximum(s.bad - .0015, 0) * 1e3; return float(v.sum() * s.dt * 2 + 1.5 * v.max())
        def run(q): n0 = s.n; s.seq = q; s.__dict__.pop("fp", None); s.footholds(s.goal, s.x0_); fit(n0); s.horizontal(); return J()
        best = run(None); seq = list(s.strd[:-1]); s.fixes = [round(best, 1)]; bad = set(); n = 0
        while n < tries and best > 1.:
            order = np.argsort(-s.bad); k = next((c for c in (int(np.searchsorted(s.cyt, s.t[s.kidx[i]], "right")) - 1 for i in order[:400:20] if s.bad[i] > .002) if c not in bad), None)
            if k is None: break
            got = False
            for c, f in ((k, .8), (k - 1, .8), (k, 1.12), (k - 1, 1.12), (k - 1, .6)):
                if not 0 <= c < len(seq) or n >= tries: continue
                n += 1; q = list(seq); q[c] = float(np.clip(q[c] * f, .06, .27)); j = run(q)
                if j < best - .5: best = j; seq = list(s.strd[:-1]); got = True; break
            if not got: bad.add(k)
            if not got: run(seq)
        s.fixes.append(round(best, 1))

    def narrow(s, x):                                             # sway limit of the body's middle in a squeeze
        return s.body.get("sway", lambda x: .09)(x)

    # ------------------------------------------------------------ centre of mass, horizontal
    def horizontal(s):
        k = 2; idx = np.arange(0, s.n, k); n = len(idx); h = s.dt * k; s.kidx = idx
        c0 = np.tile(s.com0[:2], (n, 1)) if s.coff is None else s.coff[idx][:, :2]
        zc = 0.45 if s.coff is None else np.clip(s.coff[idx][:, 2] + s.z[idx] - np.mean([s.pos[l][idx, 2] for l in LEGS], 0), .3, .6); w = np.broadcast_to(np.asarray(zc) / G, (n,)) / h ** 2
        # variables: cx (n), cy (n), slack (n)
        N = 3 * n; Dd = sp.diags([1., -2., 1.], [0, 1, 2], shape=(n - 2, n)) / h ** 2; Dj = sp.diags([-1., 3., -3., 1.], [0, 1, 2, 3], shape=(n - 3, n)) / h ** 3
        Xr = np.interp(s.t[idx], *zip(*s.xref)); Xr = np.convolve(np.pad(Xr, 25, mode="edge"), np.hanning(51) / np.hanning(51).sum(), "valid")
        W = s.P["waccx"]; Hx = 2 * (W * 0.02 * (Dd.T @ Dd) + 2e-4 * (Dj.T @ Dj)) + 2 * sp.eye(n) * .6; Hy = 2 * (0.02 * (Dd.T @ Dd) + 2e-4 * (Dj.T @ Dj)) + 2 * sp.eye(n) * .8
        P = sp.block_diag([Hx, Hy, 2 * sp.eye(n) * 2e4], format="csc"); tgx = Xr + c0[:, 0] + s.P["xshift"]; tgy = np.zeros(n)
        if s.start: dc = s.dec(s.t[idx]); tgx = tgx + dc * (s.start["c"][0] - tgx[0]); tgy = dc * s.start["c"][1]
        q = np.r_[-2 * .6 * tgx, -2 * .8 * tgy, np.ones(n) * 20]
        R, C, V, lo, hi = [], [], [], [], []; r = 0
        def row(cs, l, u):
            nonlocal r
            for c, v in cs: R.append(r); C.append(c); V.append(v)
            lo.append(l); hi.append(u); r += 1
        m0 = s.P["margin"]; es = np.clip(1 - s.t[idx] / 1.0, 0, 1) ** 2 if s.start and s.P["ease"] else np.zeros(n); sc = s.start["c"] if s.start else (0., 0.); wide = lambda b, k_, a, i: k_ + es[i] * max(abs(sc[a] - b) - k_, 0)      # from an odd stance: come back inside the reach over the first second, no lunge
        for i in range(n):
            I = idx[i]; F = [l for l in LEGS if s.con[l][I]]; pts = np.array([s.pos[l][I, :2] for l in F]); c = pts.mean(0); an = np.arctan2(*(pts - c).T[::-1]); pts = pts[np.argsort(an)]
            im, ip = max(i - 1, 0), min(i + 1, n - 1); interior = 0 < i < n - 1
            for a in range(len(pts)):
                p, e = pts[a], pts[(a + 1) % len(pts)] - pts[a]
                if np.hypot(*e) < 1e-6: continue
                nn = np.array([-e[1], e[0]]) / np.hypot(*e)          # inward normal (ccw)
                cs = []
                for d_, off in ((0, 0), (1, n)):
                    if interior: cs += [(off + i, nn[d_] * (1 + 2 * w[i])), (off + im, -nn[d_] * w[i]), (off + ip, -nn[d_] * w[i])]
                    else: cs.append((off + i, nn[d_]))
                row(cs + [(2 * n + i, 1.)], nn @ p + m0, np.inf)
            for l in F:                                            # hoof under its pivot within reach
                kx = .125 if l[:4] == "fore" else .13; px = LK[l[:4]].piv[0]; b_ = s.pos[l][I, 0] - px + c0[i, 0]; kx = wide(b_, kx, 0, i); row([(i, 1.), (2 * n + i, 1.)], b_ - kx, np.inf); row([(i, 1.), (2 * n + i, -1.)], -np.inf, b_ + kx)
                b_ = s.pos[l][I, 1] - REST[l][1] + c0[i, 1] + (LK[l[:4]].piv[2] * s.ro[I] if hasattr(s, "ro") else 0); ky = wide(b_, .062, 1, i); row([(n + i, 1.), (2 * n + i, 1.)], b_ - ky, np.inf); row([(n + i, 1.), (2 * n + i, -1.)], -np.inf, b_ + ky)
            sw = s.narrow(Xr[i]); sw += es[i] * max(abs(sc[1] - c0[i, 1]) - sw, 0); row([(n + i, 1.), (2 * n + i, 1.)], -sw + c0[i, 1], np.inf); row([(n + i, 1.), (2 * n + i, -1.)], -np.inf, sw + c0[i, 1]); row([(2 * n + i, 1.)], 0, np.inf)
        for i, v in ((0, None), (n - 1, None)):
            for off in (0, n): row([(off + i, 1.), (off + (1 if i == 0 else n - 2), -1.)], 0, 0)
        if s.start: row([(0, 1.)], s.start['c'][0], s.start['c'][0]); row([(n, 1.)], s.start['c'][1], s.start['c'][1])
        A = sp.csc_matrix((V, (R, C)), shape=(r, N)); x, s.hstat = qp(P, q, A, np.array(lo), np.array(hi)); s.sl = x[2 * n:]; s.slack = float(np.max(s.sl))
        up = lambda v: np.interp(s.t, s.t[idx], v); from scipy.interpolate import CubicSpline
        s.c = np.stack([CubicSpline(s.t[idx], x[:n])(s.t), CubicSpline(s.t[idx], x[n:2 * n])(s.t)], -1); s.ca = np.stack([CubicSpline(s.t[idx], x[:n])(s.t, 2), CubicSpline(s.t[idx], x[n:2 * n])(s.t, 2)], -1)
        s.tx = s.c[:, 0] - up(c0[:, 0]); s.ty = s.c[:, 1] - up(c0[:, 1])

    # ------------------------------------------------------------ body height, pitch
    def vertical(s):
        idx = s.kidx; n = len(idx); h = s.dt * 2; Dd = sp.diags([1., -2., 1.], [0, 1, 2], shape=(n - 2, n)) / h ** 2; Dj = sp.diags([-1., 3., -3., 1.], [0, 1, 2, 3], shape=(n - 3, n)) / h ** 3
        # variables z, pitch (rad, + = nose down), slack
        A0z = np.zeros(n); A0p = np.zeros(n); Czp = np.zeros(n); qz = np.zeros(n); qp_ = np.zeros(n); A0r = np.zeros(n); Czr = np.zeros(n); Cpr = np.zeros(n); qr = np.zeros(n); R, C, V, lo, hi = [], [], [], [], []; r = 0
        def row(cs, l, u):
            nonlocal r
            for c, v in cs: R.append(r); C.append(c); V.append(v)
            lo.append(l); hi.append(u); r += 1
        for i in range(n):
            I = idx[i]; X = s.tx[I]
            for l in LEGS:
                L = LK[l[:4]]; p = L.piv; xt, rlo, rhi = RT[l[:4]]; on = s.con[l][I]; f = s.pos[l][I]; off = f[0] - (X + p[0]); hn = p[2] + s.g(X, "h"); wt = 1.0 if on else .35
                # pivot height = z + p_z - p_x * pitch ; wanted = f_z + hn
                a, b, c = 1.0, -p[0], p[2] - f[2] - hn; v0 = s.start["z"] - p[0] * s.start["th"] + p[1] * SGN[l] * s.start["ro"] if s.start else 0.; dc = float(s.dec(s.t[I])); c -= dc * (v0 + p[2] - s.foot0[l][2] - hn); A0z[i] += wt * a * a; A0p[i] += wt * b * b; Czp[i] += wt * a * b; qz[i] += wt * a * c; qp_[i] += wt * b * c; e = p[1] * SGN[l]; A0r[i] += wt * e * e; Czr[i] += wt * e; Cpr[i] += wt * b * e; qr[i] += wt * e * c
                if not on and hasattr(s, "fp"): f = s.fp[l][I]; off = f[0] - (X + p[0])                  # the hoof in the air has to stay in reach too (high ledges)
                if on or hasattr(s, "fp"): row([(i, 1.), (n + i, -p[0]), (4 * n + i, e), ((2 if on else 3) * n + i, 1.)], f[2] + HOOF + np.interp(off, xt, rlo) + .012 - p[2] - dc * max(f[2] + HOOF + np.interp(off, xt, rlo) + .012 - p[2] - v0, 0), np.inf); hi_ = f[2] + HOOF + np.interp(off, xt, rhi) - .012 - p[2]; row([(i, 1.), (n + i, -p[0]), (4 * n + i, e), ((2 if on else 3) * n + i, -1.)], -np.inf, hi_ + dc * max(v0 - hi_, 0))
            low = s.roof1[s.ix(X - .35):s.ix(X + .60) + 1].min() < 5 or s.narrow(X) < .06; rl = .004 if low else s.P["roll"] * D; rl = max(rl, abs(s.start["ro"]) * min(1, 1.2 - i * h) + 1e-3) if s.start and i * h < 1.2 else rl; row([(4 * n + i, 1.)], -rl, rl)      # upright in holes and under roofs
            for (px, pz, m) in s.body["top"]:
                rf = s.roof1[s.ix(X + px)]
                if rf < 5: row([(i, 1.), (n + i, -px), (2 * n + i, -.3)], -np.inf, rf - m - pz)
            for (px, pz, m) in s.body["belly"]:
                hb = s.bel1[s.ix(X + px)]; row([(i, 1.), (n + i, -px), (2 * n + i, 1.)], hb + m - pz, np.inf)
        wz, wp = s.P["wz"], s.P["wpitch"]; H = sp.block_diag([sp.bmat([[2 * (sp.diags(A0z) + .02 * wz * Dd.T @ Dd + 1e-3 * wz * Dj.T @ Dj), 2 * sp.diags(Czp), None], [2 * sp.diags(Czp), 2 * (sp.diags(A0p + .10) + .004 * wp * Dd.T @ Dd + 3e-4 * wp * Dj.T @ Dj), None], [None, None, 2 * sp.eye(n) * 2e4]]), 2 * sp.eye(n) * 1.5e3, 2 * (sp.diags(A0r + .05) + .004 * wp * Dd.T @ Dd + 3e-4 * wp * Dj.T @ Dj)], format="lil"); ii = np.arange(n); H[ii, 4 * n + ii] = 2 * Czr; H[4 * n + ii, ii] = 2 * Czr; H[n + ii, 4 * n + ii] = 2 * Cpr; H[4 * n + ii, n + ii] = 2 * Cpr; H = H.tocsc()            # last block: slack of the swinging hooves, softer than hoof, belly and roof
        for i in (0, n - 1):
            for o in (0, n, 4 * n): row([(o + i, 1.), (o + (1 if i == 0 else n - 2), -1.)], 0, 0)
        for i in range(2 * n): row([(2 * n + i, 1.)], 0, np.inf)
        if s.start: [row([(o, 1.)], s.start[k], s.start[k]) for o, k in ((0, 'z'), (n, 'th'), (4 * n, 'ro'))]
        A = sp.csc_matrix((V, (R, C)), shape=(r, 5 * n)); x, s.vstat = qp(H, np.r_[2 * qz, 2 * qp_, np.full(n, 5.), np.full(n, 1.), 2 * qr], A, np.array(lo), np.array(hi)); s.vsl = x[2 * n:3 * n]; s.vslack = float(np.max(s.vsl)); s.vslack_t = float(s.t[idx][np.argmax(x[2 * n:3 * n])])
        from scipy.interpolate import CubicSpline; a, b = CubicSpline(s.t[idx], x[:n]), CubicSpline(s.t[idx], x[n:2 * n]); s.z, s.za, s.th, s.tha = a(s.t), a(s.t, 2), b(s.t), b(s.t, 2); b = CubicSpline(s.t[idx], x[4 * n:]); s.ro, s.roa = b(s.t), b(s.t, 2)

    # ------------------------------------------------------------ hoof paths and joint angles
    def limbs(s):
        n = s.n; s.fp = {l: s.pos[l].copy() for l in LEGS}; s.fold = {l: np.zeros(n) for l in LEGS}
        for st in s.steps:
            l, (i0, i1) = st["l"], st["i"]; u = np.clip((s.t[i0:i1] - st["t0"]) / (st["t1"] - st["t0"]), 0, 1); a, b = st["a"], st["b"]; xs = np.linspace(0, 1, 25)
            prof = np.array([s.Zm[s.T.ij(a[0] + (b[0] - a[0]) * e, a[1] + (b[1] - a[1]) * e)] for e in xs]); c = min(st.get("c", 1.), s.g(st["X"], "clear")); st["c"] = c
            zp = max(prof.max(), a[2], b[2]) + c; st["zp"] = zp
            up = np.clip(u / .42, 0, 1); dn = np.clip((u - .52) / .48, 0, 1); z = np.where(u < .47, a[2] + (zp - a[2]) * mj(up), zp + (b[2] - zp) * mj(dn)); u0 = .10 + .20 * np.clip((prof.max() - a[2] - .03) / .07, 0, 1); sx = mj(np.clip((u - u0) / (.88 - u0), 0, 1))      # up first, then forward, at a ledge
            s.fp[l][i0:i1, :2] = a[:2] + (b[:2] - a[:2]) * sx[:, None]; s.fp[l][i0:i1, 2] = z
            if i1 - i0 > 6:                                                       # stay over the rock all along the way: no cutting the corner of a ledge
                m_ = i1 - i0; ij = s.T.ij(s.fp[l][i0:i1, 0], s.fp[l][i0:i1, 1]); rq = s.Zm[ij[0], ij[1]] + min(c, .015) * np.clip(np.minimum(u / .12, (.80 - u) / .20), 0, 1); zz = s.Zm[ij[0], ij[1]]; rq[~(((zz > b[2] + .02) & (sx > .25)) | ((zz > a[2] + .02) & (sx < .75)))] = -9; rq[-2:] = -9; rq[:2] = -9        # only where the rock stands above the start or the landing
                if s.P["edgeguard"] and (rq > z + 1e-4).any():
                    z0 = z.copy()
                    pad = lambda v, f: f(np.stack([np.r_[np.full(max(k, 0), v[0]), v[max(-k, 0):m_ - max(k, 0)], np.full(max(-k, 0), v[-1])] for k in (-1, 0, 1)]), axis=0); z = np.maximum(z, pad(rq, np.max))
                    for _ in range(2): z[1:-1] = .25 * z[:-2] + .5 * z[1:-1] + .25 * z[2:]; z = np.maximum(z, rq)
                    z[-1] = z0[-1]; s.fp[l][i0:i1, 2] = z
            if l[:4] == "fore": s.fold[l][i0:i1] = s.g(st["X"], "fold") * D * np.sin(np.pi * u) ** 2
        s.q = np.zeros((n, 4, 5)); s.miss = np.zeros((n, 4)); cth, sth = np.cos(s.th), np.sin(s.th); cro, sro = np.cos(s.ro), np.sin(s.ro)
        for j, l in enumerate(LEGS):
            L = LK[l[:4]]; w = s.fp[l] - np.stack([s.tx, s.ty, s.z], -1); tilt = np.zeros(n)
            for it in range(3):
                up = HOOF * np.cos(tilt) + .024 * np.abs(np.sin(tilt)); b = w + np.stack([0 * up, 0 * up, up], -1); z1 = b[:, 0] * sth + b[:, 2] * cth; p = np.stack([b[:, 0] * cth - b[:, 2] * sth, (b[:, 1] * cro + z1 * sro) * SGN[l], z1 * cro - b[:, 1] * sro], -1)
                abd, q0, q1, miss = L.ik(p, s.fold[l]); e = q0 - L.c - s.fold[l] - s.th; tilt = np.sign(e) * np.maximum(np.abs(e) - 15 * D, 0)
            R = L.rng; over = np.maximum(np.abs(abd) - R["abd"][1], 0); s.miss[:, j] = miss + over * .4
            s.q[:, j] = np.stack([np.clip(abd, *R["abd"]), 0 * abd, np.clip(q0, *R["q0"]), np.clip(q1, *R["q1"]), s.fold[l]], -1)
        for st in s.steps:                                                     # a hoof that cannot be lifted that high goes lower over the rock, but never under 12 mm
            i0, i1 = st["i"]; e = float(s.miss[i0:i1, LEGS.index(st["l"])].max()) if i1 > i0 else 0
            if e > .002: st["c"] = max(st["c"] - 1.2 * e, .012)
        s.qd = np.gradient(s.q, s.dt, axis=0); s.qdd = np.gradient(s.qd, s.dt, axis=0); s.qdd[:, :, :4] = np.clip(s.qdd[:, :, :4], -60, 60)

    def fine(s, h=0.002):
        """everything the controller reads, resampled to its 2 ms clock."""
        n = int(s.tend / h); u = np.arange(n) * h / s.dt; i = np.minimum(u.astype(int), s.n - 2); a = (u - i); s.nf = n
        L = lambda v: v[i] * (1 - a).reshape(-1, *[1] * (v.ndim - 1)) + v[i + 1] * a.reshape(-1, *[1] * (v.ndim - 1)); d1 = lambda v: (v[i + 1] - v[i]) / s.dt
        s.f = dict(cd=np.c_[L(s.c), L(s.z) + L(s.coff[:, 2])], vd=np.c_[d1(s.c), d1(s.z)], ad=np.c_[L(s.ca), L(s.za)], th=L(s.th), thd=d1(s.th), tha=L(s.tha), ro=L(s.ro), rod=d1(s.ro), roa=L(s.roa), qv=d1(s.q)[:, :, :4], qa=L(s.qdd)[:, :, :4], fold=L(s.q)[:, :, 4],
                   fp=np.stack([L(s.fp[l]) for l in LEGS], 1), con=np.stack([s.con[l][i] for l in LEGS], 1))
        ah = np.zeros((n, 4))                                               # unloading ramp of a hoof about to lift
        for j in range(4):
            off = np.where(~s.f["con"][:, j])[0]; nx = np.searchsorted(off, np.arange(n)); t = np.where(nx < len(off), (off[np.minimum(nx, len(off) - 1)] if len(off) else 0) - np.arange(n), 9999) * h; ah[:, j] = np.where(s.f["con"][:, j], np.clip(t / s.P["ramp"], .025, 1), 0)
        s.f["ph"] = ah; U = np.zeros((n, 4)); T_ = np.arange(n) * h                 # swing progress 0..1
        for st in s.steps: a, b = np.searchsorted(T_, (st["t0"], st["t1"])); U[a:b, LEGS.index(st["l"])] = np.clip((T_[a:b] - st["t0"]) / (st["t1"] - st["t0"]), 0, 1)
        SI = np.full(n, -1)
        for i_, st in enumerate(s.steps): a, b = np.searchsorted(T_, (st["t0"], st["t1"])); SI[a:b] = i_
        s.f["u"] = U; s.f["sid"] = SI; s.f["goal"] = np.stack([s.pos[l][np.minimum((T_ / s.dt).astype(int), s.n - 1)] for l in LEGS], 1).copy()
    def com_offset(s):
        """whole-robot centre of mass in torso axes (world aligned) along the plan, from the model's own masses."""
        m, d = s.model(); out = np.zeros((s.n, 3)); st = 5; ks = np.arange(0, s.n, st)
        for k in ks: s.set(m, d, k); mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d); out[k] = d.subtree_com[1] - d.qpos[:3]
        for a in range(3): out[:, a] = np.interp(np.arange(s.n), ks, out[ks, a])
        s.coff = out
    _m = None
    def model(s):
        if Plan._m is None: m = mujoco.MjModel.from_xml_string(scene_xml(None)); Plan._m = (m, mujoco.MjData(m), joint_index(m))
        return Plan._m[0], Plan._m[1]
    def set(s, m, d, k):
        ji = Plan._m[2]; d.qpos[:3] = s.tx[k], s.ty[k], s.z[k]; d.qpos[3:7] = quat(s.th[k], s.ro[k])
        for j, l in enumerate(LEGS): set_leg(d, ji[l], s.q[k, j])

    def report(s):
        return dict(T=round(s.tend, 1), X=round(s.X, 2), zmp_slack_mm=round(s.slack * 1e3, 1), v_slack_mm=round(s.vslack * 1e3, 1), v_slack_t=s.vslack_t, miss_mm=(s.miss.max(0) * 1e3).round(1).tolist(), hs=s.hstat, vs=s.vstat,
                    pitch=[round(float(v / D), 1) for v in (s.th.min(), s.th.max())], sway=round(float(np.abs(s.ty).max()) * 1e3), roll=round(float(np.abs(s.ro).max() / D), 1), fixes=getattr(s, "fixes", None))


def body_env(course, half=0.268, m_side=0.014, m_top=0.014, m_belly=0.030):
    """what the planner must know of the body: its back and belly profile (torso frame) and how far it may sway in each squeeze."""
    E = json.load(open(os.path.join(HERE, "body_envelope.json"))); sq = course.squeeze
    def sway(x):
        s = .09
        for q in sq:
            d = max(q["x0"] - (x + .46), (x - .40) - q["x1"], 0.0); s = min(s, max(q["W"] / 2 - half - m_side, .004) + max(d - .02, 0) * .5)
        return s
    return dict(top=[(x, z, m_top) for x, z in E["top"]], belly=[(x, z, m_belly) for x, z in E["belly"]], sway=sway)


# ---------------------------------------------------------------- model
def scene_xml(course, body_xml=None, friction=0.7, solref="0.005 1", mass_scale=1.0):
    rd = lambda f: open(os.path.join(HERE, f)).read(); A, W, LO = course.xml() if course else ("", "", "")
    bodyg = body_xml if body_xml is not None else (rd("body_geoms.xml") if os.path.exists(os.path.join(HERE, "body_geoms.xml")) else "|"); ba, bg = bodyg.split("|")
    return f"""<mujoco model="centauri1_ravine"><compiler angle="degree" autolimits="true"/>
<option timestep="0.001" integrator="implicitfast" gravity="0 0 -9.81" cone="elliptic" impratio="5"/><size memory="64M"/>
<default><joint damping="0.05"/>
<default class="terrain"><geom contype="1" conaffinity="6" friction="{friction} 0.01 0.001" solref="{solref}" solimp="0.9 0.98 0.002" condim="4"/></default>
<default class="stone"><geom contype="3" conaffinity="7" friction="{friction} 0.01 0.001" solref="{solref}" condim="4"/></default>
<default class="foot"><geom contype="2" conaffinity="1" friction="{friction} 0.01 0.001" solref="{solref}" solimp="0.9 0.98 0.002" condim="4" mass="0"/></default>
<default class="limb"><geom contype="4" conaffinity="1" friction="0.4 0.005 0.0001" solref="0.008 1" condim="3" mass="0" group="3"/></default>
<default class="body"><geom contype="4" conaffinity="1" friction="0.4 0.005 0.0001" solref="0.008 1" condim="3" mass="0" group="3"/></default></default>
<asset>{A}
{ba}</asset><worldbody><geom name="deep" type="plane" size="30 30 1" pos="0 0 -1.5" class="terrain"/>{W}
<body name="torso" pos="0 0 0"><freejoint name="root"/>{bg}
{rd("robot_body.xml")}</body>
{LO}</worldbody><equality>{rd("robot_equality.xml")}</equality><actuator>{rd("robot_actuators.xml")}</actuator></mujoco>"""


def inside(p, V, m):
    """smallest shift (nearly) that brings p at least m inside the polygon of the points V."""
    c = V.mean(0); V = V[np.argsort(np.arctan2(V[:, 1] - c[1], V[:, 0] - c[0]))]; e = np.roll(V, -1, 0) - V; L_ = np.hypot(e[:, 0], e[:, 1]); k = L_ > .02; V, e, L_ = V[k], e[k], L_[k]; nn = np.stack([-e[:, 1], e[:, 0]], -1) / L_[:, None]; m = min(m, .8 * float(((c - V) * nn).sum(1).min())); q = p.copy()
    for _ in range(8):
        v = m - ((q - V) * nn).sum(1); i = int(v.argmax())
        if v[i] <= 1e-4: break
        q = q + nn[i] * v[i]
    return q - p


def joint_index(m):
    out = {}; J = lambda n: (m.joint(n).qposadr[0], m.joint(n).dofadr[0])
    for l in LEGS:
        e = {j: J(l + "_" + j) for j in ("abd", "yaw", "q0", "q1", "sl", "hp", "hr") + (("fold",) if l[:4] == "fore" else ())}; e["act"] = [m.actuator(l + "_" + j + "_m").id for j in JN]; e["afold"] = m.actuator(l + "_fold_m").id if l[:4] == "fore" else None
        e["lock"] = m.equality(l + "_lock").id if l[:4] == "fore" else None; e["site"] = m.site(l + "_foot").id; e["sole"] = m.geom(l + "_sole").id; e["hoof"] = m.body(l + "_hoof").id; e["c"] = INFO["legs"][l[:4]]["hoof_const"] * D; out[l] = e
    return out
def set_leg(d, e, q, th=0.0):
    d.qpos[e["abd"][0]], d.qpos[e["yaw"][0]], d.qpos[e["q0"][0]], d.qpos[e["q1"][0]] = q[:4]; d.qpos[e["sl"][0]] = q[3]
    if "fold" in e: d.qpos[e["fold"][0]] = q[4]
    d.qpos[e["hp"][0]] = np.clip(q[2] - e["c"] - q[4] - th, -15 * D, 15 * D); d.qpos[e["hr"][0]] = np.clip(-q[0], -15 * D, 15 * D)


def skew(a): return np.array([[0., -a[2], a[1]], [a[2], 0., -a[0]], [-a[1], a[0], 0.]])


class Walk:
    """closed-loop run of a plan in MuJoCo, with the load, stress-relevant and current monitor."""
    GEN = np.array([[1, 0, 1 / .5], [-1, 0, 1 / .5], [0, 1, 1 / .5], [0, -1, 1 / .5]]) * .5       # friction cone rays (mu 0.5 used of 0.7)
    def __init__(s, course, plan, par, friction=0.7, xml=None, rec=True, mass=1.0, seed=None, kick=None):
        s.m = mujoco.MjModel.from_xml_string(xml or scene_xml(course, friction=friction)); s.d = mujoco.MjData(s.m); s.pl = plan; s.par = par; s.ji = joint_index(s.m); s.rec = rec; s.kick = kick
        s.torso = 1; s.M = float(s.m.body_subtreemass[1]);                       # the controller believes the nominal mass
        if mass != 1.0: s.m.body_mass[1] *= mass; s.m.body_inertia[1] *= mass; mujoco.mj_setConst(s.m, s.d)
        s.robot = [b for b in range(s.m.nbody) if s.m.body_rootid[b] == 1]
        gname = lambda g: s.m.geom(g).name; s.foot_g = {s.ji[l]["sole"]: j for j, l in enumerate(LEGS)}; s.isrobot = np.array([s.m.body_rootid[s.m.geom_bodyid[g]] == 1 for g in range(s.m.ngeom)])
        A = INFO["act"]; s.pk = np.array([[A[l[:4]][j]["peak"] for j in JN] for l in LEGS]); s.rt = np.array([[A[l[:4]][j]["rated"] for j in JN] for l in LEGS]); s.wf = np.array([[A[l[:4]][j]["w_free"] for j in JN] for l in LEGS])
        s.ra = np.array([[A[l[:4]][j]["ratio"] * A[l[:4]][j]["eff"] for j in JN] for l in LEGS]); s.kt = np.array([[A[l[:4]][j]["kt"] for j in JN] for l in LEGS]); s.rl = np.array([[A[l[:4]][j]["rl"] for j in JN] for l in LEGS])
        s.gas = {k: gas_curve(k) for k in ("fore", "hind")}
        s.dofs = np.array([[s.ji[l][j][1] for j in JN] for l in LEGS]); s.qads = np.array([[s.ji[l][j][0] for j in JN] for l in LEGS]); s.sld = np.array([s.ji[l]["sl"][1] for l in LEGS]); s.acts = np.array([s.ji[l]["act"] for l in LEGS])

        s.sites = np.array([s.ji[l]["site"] for l in LEGS]); s.ixg = [np.ix_(s.dofs[j], s.dofs[j]) for j in range(4)]; s.gast = [s.gas[l[:4]] for l in LEGS]; s.sgn = np.array([float(SGN[l]) for l in LEGS]); s.muk = np.stack([s.ra * s.kt, s.rl]); s.fores = [j for j, l in enumerate(LEGS) if l[:4] == "fore"]
        s.geo = np.array([np.r_[k.piv, k.a, k.L1, k.L2, k.L3, k.L4, k.c, k.rng["abd"][1], k.rng["q0"], k.rng["q1"]] for k in (LK[l[:4]] for l in LEGS)]); s.cls = np.full(s.m.ngeom, -1); s.cls[s.isrobot] = 9
        for g, j in s.foot_g.items(): s.cls[g] = j
    def run(s, tmax=None, every=0.04):
        m, d, pl, P = s.m, s.d, s.pl, s.par; mujoco.mj_resetData(m, d); dt = m.opt.timestep; N = int(min(tmax or 1e9, pl.tend * 1.7 + 4) / dt); n2 = 2; rx = P.get("reflex", 1)
        F = pl.f; d.qpos[:3] = pl.tx[0], pl.ty[0], pl.z[0] + .001; d.qpos[3:7] = quat(pl.th[0], pl.ro[0])
        for j, l in enumerate(LEGS): set_leg(d, s.ji[l], pl.q[0, j], pl.th[0])
        mujoco.mj_forward(m, d); J = np.zeros((3, m.nv)); Js = [np.zeros((3, m.nv)) for _ in LEGS]; dz = np.zeros(4); tau = np.zeros((4, 4)); lam = np.ones(4); FM = np.zeros((m.nv, m.nv)); fcon = np.zeros(4); fz_f = np.zeros(4); Fd = np.zeros((4, 3))
        s.frames = []; mon = dict(lock=0., sq=np.zeros((4, 4)), pkf=np.zeros((4, 4)), wfr=np.zeros((4, 4)), I=0., Imin=0., E=0., slip=np.zeros(4), slipv=0., strike={}, grf=np.zeros(4), track=0., tz=0., tilt=0., acc=0., accn=0, jerk=0., tend=0., sat=0, headroom=1.)
        J4 = np.zeros((4, 3, 4)); bias = np.zeros((4, 4)); M4 = np.zeros((4, 4, 4)); gT = np.zeros(4); land = np.zeros((4, 3)); has = np.zeros(4, bool); xw = np.zeros(16); mn = np.zeros(64); dqo = np.zeros((4, 4)); gain = np.array([P[k] for k in ("kpj", "kdj", "kpst", "kdst", "kpc", "kdc", "kpr", "kdr", "wtau", "seek", "dive")], float); fell = None; cf = np.zeros(6)
        ph, r, r0 = 0., 1., 1.; hold = 0.; calm = 0.; catch = -1; rel = 0.; off = np.zeros((4, 3)); fade = np.ones(4); anch = d.site_xpos[s.sites].copy(); hasp = np.ones(4, bool); cdo = np.zeros(2); cdz = 0.; cth = 0.; cdp = np.zeros(2); cdp_t = np.zeros(2); wait_ = 0.; tg_w = 0.; up = np.zeros(4); tbump = -9.; blocked = 0.; pushes = []; fin = False; was = np.ones(4, bool); xs0 = anch.copy(); s.clock = []; s.events = []; late = 0.; early = np.zeros(4, bool); tw = 0.; cdh = np.zeros(2); shr = np.ones(4); tdn = np.zeros(4); lost = False; seen = np.full(4, -9.); sid = -1; tl0 = 0.; nre = 0; stuck = 0; xre = -9.; s.landed = []; s.plans = [(0., pl)]
        last_v = np.zeros(3); w4 = np.sqrt(np.array([1., 1., 1.6, 30., 30., 10.]))
        tbr = 0.; felt = []; hung = np.zeros(4, bool)
        for it in range(N):
            t = it * dt
            if it % n2 == 0:
                h = dt * n2; kf = min(int(ph), pl.nf - 1); q = d.qpos[s.qads]; qd = d.qvel[s.dofs]; mujoco.mj_fullM(m, d, FM); fold = F["fold"][kf]
                # ---- reflexes: the plan's clock slows to a stop when the walk is not where the plan thinks it is
                con = F["con"][kf].copy(); fp = F["fp"][kf].copy(); phr = F["ph"][kf].copy(); xs = d.site_xpos[s.sites].copy(); com = d.subtree_com[1]; down = con & (fcon > 2)
                cd = F["cd"][kf].copy(); cd[:2] += cdo + cdh + cdp; cd[2] += cdz; U = F["u"][kf]
                if rx:                                                               # reach for the ground at the end of a swing; a hoof that touches early is planted
                    near = np.abs(d.site_xpos[s.sites] - F["goal"][kf]); early = (early | ((U > .62) & (fcon > 6) & (near[:, 2] < np.where(d.site_xpos[s.sites][:, 2] > F["goal"][kf][:, 2], P["feel"], .018)) & (near[:, 0] < .045))) & ~con; fp[:, 2] -= np.where(con, 0, P["dive"] * np.clip((U - .7) / .3, 0, 1)); con |= early; phr[early] = 1.; down = con & (fcon > 2)
                if rx:
                    bump = ~con & (fcon > 20) & (U > .08) & (U < .97) & (P["stumble"] > 0)            # a swinging hoof runs into something: lift it over, and wait for it
                    if bump.any() and t - tbump > .5: jb = int(np.argmax(bump)); s.events.append((round(t, 2), "stumble " + LEGS[jb])); felt += [xs[jb].copy()] if P["memo"] else []
                    if bump.any(): tbump = t
                    up = np.where(bump, np.minimum(up + .8 * h, P["stumble"]), np.maximum(up - (.05 if t - tbump < .15 else .25) * h, 0)); up[con & (fcon > 2)] = 0.; fp[:, 2] += up; blocked = blocked + h if bump.any() else 0.
                    vs = np.hypot(*(xs - xs0)[:, :2].T) / h; xs0 = xs; new_ = down & ~hasp; anch[new_] = xs[new_]; tdn[new_] = t; hasp = down.copy(); drift = np.where(down, np.hypot(*(xs - anch)[:, :2].T), 0); err = float(np.hypot(*(com[:2] - cd[:2]))); tl = mn[13]
                    si = int(F["sid"][kf])
                    if si != sid:
                        if sid >= 0:                                                       # a swing just ended: is the hoof where it should be?
                            st = pl.steps[sid]; j = LEGS.index(st["l"]); e = np.abs(xs[j] - st["b"]); s.landed.append((j, tl0, t, *xs[j]))
                            if np.hypot(e[0], e[1]) > .05 or e[2] > .03: lost = True; s.events.append((round(t, 2), "missed step " + LEGS[j])); felt += [xs[j].copy()] if P["memo"] and fcon[j] > 2 and e[2] > .015 else []
                        tl0 = t; sid = si
                    if not lost and not fin and any(con[j] and F["con"][kf, j] and np.hypot(*(xs[j] - F["goal"][kf, j])[:2]) > .042 for j in range(4)): lost = True; s.events.append((round(t, 2), "slid"))
                    hung &= F["con"][kf] & (fcon <= 2)                                         # hanging when the plan was made and next to step anyway: do not wait for it to touch
                    sw = np.where(~con)[0]; late = late + h if not len(sw) and (con & (fcon <= 2) & (phr < .999) & (~has if P["hang"] else True) & ~hung).any() else 0.        # planted by the plan, but it has not touched yet
                    slipping = bool((down & (drift > P.get("slip_d", .018)) & (vs > .06) & (t - tdn > .10) & (fcon > P.get("slip_F", 70.))).any());                  # the same loaded hoof, not one that is just landing or lifting
                    trip = err > P.get("r_err", .032) or tl > P.get("r_tilt", 3.) * D or slipping
                    if trip and len(sw) and catch < 0 and U[sw[0]] >= P["finish"]:                 # past the middle of a step: the chosen spot is the nearest good ground, so finish it, then sort it out
                        lost = lost or slipping; trip = slipping = False; hold = 0.
                    if hold > 0 and len(sw) and not trip and catch < 0 and not lost: hold = 0.          # already lifted: finish the step, do not hang on three legs
                    over = hold > 2.0 and (late > 0 or trip)                                 # waited long enough: whatever holds it up, plan again from this stance
                    if over: lost = True
                    if P["brake"] > 0 and hold == 0 and catch < 0 and not late > 0 and (trip or lost):           # stop only when the body can still be stopped over the hooves on the ground; otherwise walking on is the safer choice
                        dn_ = fcon > 2; xc = com[:2] + .21 * d.qvel[:2]
                        if tbr < 1. and (dn_.sum() < 3 or np.hypot(*inside(xc, xs[dn_, :2], P["brake"])) > .002): tbr += h; lost = lost or slipping; go_on = True
                        else: go_on = False
                    else: go_on = False; tbr = 0.
                    if go_on: trip = False
                    if not go_on and (late > 0 or trip or (lost and hold == 0 and (not len(sw) or U[sw[0]] < P["finish"]))) and not over:
                        if hold == 0:
                            s.events.append((round(t, 2), "late" if not trip and not lost else "settle" if not trip else "slip" if slipping else "push"))
                            if s.events[-1][1] == "push" and P["stumble"] > 0:              # off the path again and again: the plan no longer fits, make a new one
                                pushes = [p_ for p_ in pushes if t - p_ < 4.] + [t]
                                if len(pushes) > 2: lost = True; pushes = []
                        hold += h; calm = 0.
                        if (trip or (lost and P["finish"] < 1)) and len(sw) and catch < 0 and rel <= 0: catch = int(sw[0]); s.events.append((round(t, 2), "catch " + LEGS[catch]))
                    elif hold > 0:
                        hold += h; calm = calm + h if err < .022 and np.hypot(*d.qvel[:2]) < .05 and (catch < 0 or fcon[catch] > 2) else 0.
                        if calm > .15 or hold > 2.0:
                            if catch >= 0 or lost:                                          # standing again: plan the rest from here
                                nre += 1; here = float(d.qpos[0]); stuck = stuck + 1 if here - xre < .12 else 0; xre = here; P2 = dict(P, stride=P["stride"] * (1, .85, .7, 1.1)[stuck % 4], clear=P["clear"] + .008 * min(stuck, 3)); R9 = d.xmat[1].reshape(3, 3)
                                st0 = dict(feet={l: xs[j] - [0, 0, P["hang"] * (fcon[j] <= 2)] for j, l in enumerate(LEGS)},                    # a hoof still in the air: the ground is lower than the map says, so the body goes down after it
                                           c=com[:2].copy(), z=float(d.qpos[2]), th=float(np.arctan2(-R9[2, 0], R9[0, 0])), ro=float(np.arctan2(R9[2, 1], R9[2, 2])))
                                try: x0n = float(np.mean([xs[j][0] - REST[l][0] for j, l in enumerate(LEGS)])); tm = pl.T.touched(felt) if felt else pl.T; pl = Plan(tm, P2, x_goal=pl.goal, body=pl.body, x0=x0n, start=st0) if nre < 40 and x0n < pl.goal - .02 else pl; new = True
                                except ValueError: new = False
                                fin = x0n >= pl.goal - .02                                 # there already: nothing left to plan
                                if new and pl.start is st0: hung = np.array([P["brake"] > 0 and fcon[j] <= 2 and bool(pl.steps) and pl.steps[0]["l"] == l for j, l in enumerate(LEGS)]); F = pl.f; ph = 0.; r = r0 = 0.; kf = 0; con = F["con"][0].copy(); fp = F["fp"][0].copy(); phr = F["ph"][0].copy(); U = F["u"][0]; cdo[:] = 0; cdz = 0.; cth = 0.; cdp = np.zeros(2); cdp_t = np.zeros(2); cdh = np.zeros(2); cd = F["cd"][0].copy(); early[:] = False; sid = si = -1; catch = -1; fold = F["fold"][0]; s.plans.append((t, pl)); s.events.append((round(t, 2), "replan"))
                                elif catch >= 0: rel = .12
                                lost = False
                            hold = 0.
                    if catch >= 0:
                        j = catch; con[j] = True; phr[j] = 1.
                        if rel > 0:
                            rel -= h; phr[j] = max(rel / .12, .025)
                            if rel <= 0: con[j] = False; catch = -1
                    tgt = np.where(con & (hold > 0), 1., phr); shr = np.where(tgt > shr, np.minimum(shr + 10 * h, tgt), np.maximum(shr - h / P["ramp"], tgt)); shr[~con] = 0.; unload = bool((shr > phr + .05)[con].any()); phr = np.where(con, shr, phr)      # while waiting, every planted hoof carries its share; unload again before going on
                    dn = con & (fcon > 2); g_ = (xs[dn, :2].mean(0) - (cd[:2] - cdh)) if (hold > .25 or catch >= 0) and dn.sum() > 2 else np.zeros(2); dv = g_ - cdh; cdh = cdh + dv * min(1., .12 * h / max(float(np.hypot(*dv)), 1e-9))      # a longer pause: weight to the middle of the planted hooves
                    want = 0. if hold > 0 or catch >= 0 or unload or np.hypot(*cdh) > .004 or wait_ > 0 or 0 < blocked < .4 else 1.; r0 = r; r += min(h * 6, max(-h * 8, want - r))
                    lift = was & ~con; off[lift] = xs[lift] - F["fp"][kf][lift]; fade[lift] = 0.; was = con.copy(); fade = np.minimum(fade + h / .30, 1); fp += np.where(con[:, None], 0, off * (1 - mj(fade))[:, None])
                    if P["poise"] > 0 and it % (4 * n2) == 0:                           # keep the balance point inside the hooves as they really stand, now and at the next lift
                        w_ = np.zeros(2)
                        for k2 in (kf, min(kf + int(.16 / h), pl.nf - 1)):
                            on = con & has & F["con"][k2]
                            if on.sum() > 2: zp = F["cd"][k2][:2] + cdo + cdh - .046 * F["ad"][k2][:2] + w_; w_ = w_ + inside(zp, xs[on, :2], P["poise"])
                        cdp_t = np.clip(w_, -.045, .045); k3 = min(kf + int(.03 / h), pl.nf - 1); on = con & has & F["con"][k3]; wait_ = 0.
                        if P["guard"] > 0 and hold == 0 and catch < 0 and con.all() and not F["con"][k3].all() and on.sum() > 2:             # about to lift: only when the body really is balanced over the other three
                            zb = com[:2] + .10 * d.qvel[:2]; bal = float(np.hypot(*inside(zb, xs[on, :2], P["guard"])))
                            if bal > .004 and tg_w < 1.2: wait_ = 1.; tg_w += 4 * h
                        elif not con.all(): tg_w = 0.
                    dp_ = cdp_t - cdp; cdp = cdp + dp_ * min(1., .15 * h / max(float(np.hypot(*dp_)), 1e-9))
                    e2 = (xs - np.stack([F["fp"][kf][j] for j in range(4)]))[down]; 
                    if len(e2) > 2 and P["gz"] > 0:                                    # stand on the ground it feels, not the ground on the map: follow its height and slope
                        px = xs[down, 0] - com[0]; xb = px.mean(); sl_ = float(((px - xb) * e2[:, 2]).sum() / max(((px - xb) ** 2).sum(), .02)); zg = float(np.clip(e2[:, 2].mean() - sl_ * xb, -.03, .03)) * P["gz"]; cdz += min(max(zg - cdz, -.05 * h), .05 * h); cth += min(max(float(np.clip(-sl_, -.07, .07)) * P["tip"] - cth, -.12 * h), .12 * h)
                    tg = P.get("follow", .6) * e2[:, :2].mean(0) if len(e2) > 2 else cdo; cdo = cdo + np.clip(tg - cdo, -.08 * h, .08 * h)
                for j in range(4):
                    mujoco.mj_jacSite(m, d, J, None, s.sites[j]); ix = s.dofs[j]; k = s.sld[j]; J4[j] = J[:, ix]; J4[j, :, 3] += J[:, k]; bias[j] = d.qfrc_bias[ix]; bias[j, 3] += d.qfrc_bias[k]
                    if not con[j]: Ml = FM[s.ixg[j]]; Ml[:, 3] += FM[ix, k]; Ml[3] += FM[k, ix]; Ml[3, 3] += FM[k, k]; M4[j] = Ml
                    gT[j] = np.interp(q[j, 3], *s.gast[j])
                rd = (r - r0) / h; seen[fcon > 2] = t; feff = np.where((fcon <= 2) & con & (t - seen < P["grip_hold"]), -2.5 if P["firm"] else 2.5, fcon)                 # keep pushing on a hoof that bounced for an instant
                bad = K.step(q, qd, d.xmat[1].reshape(3, 3).copy(), d.qpos[:3].copy(), d.qvel[:3].copy(), d.qvel[3:6].copy(), com.copy(), xs, J4, bias, M4, feff, gT, gT, con, cd, F["vd"][kf] * r, F["ad"][kf] * r * r + F["vd"][kf] * rd, float(F["th"][kf]) + cth, float(F["thd"][kf]) * r, float(F["tha"][kf]) * r * r, float(F["ro"][kf]), float(F["rod"][kf]) * r, float(F["roa"][kf]) * r * r,
                             F["qv"][kf] * r, F["qa"][kf] * r * r, fold, fp, phr, s.geo, s.sgn, s.GEN, s.pk, s.rt, s.wf, G, s.M, gain, dz, lam, land, has, xw, mn, tau, dqo, Fd, s.muk)
                ph = max(ph + r, 0.); s.clock.append(ph); tw += h * (r < .5)
                if ph >= pl.nf + 1: break
                d.ctrl[s.acts] = tau; d.qfrc_applied[s.dofs[:, 3]] = gT
                for j in s.fores:
                    e = s.ji[LEGS[j]]; d.ctrl[e["afold"]] = fold[j]; lk = fold[j] < .4 * D and d.qpos[e["fold"][0]] < 2 * D; d.eq_active[e["lock"]] = lk
                    if lk: mon["lock"] = max(mon["lock"], abs(float(d.qfrc_constraint[e["fold"][1]])))
                if s.kick is not None: s.kick(t, d)
                if bad: fell = t; break
            mujoco.mj_step(m, d)
            # contacts: ground force per hoof, slip, anything else touching rock
            if it % n2 == 1:
                fcon[:] = 0
                gm = s.cls[d.contact.geom] if d.ncon else np.zeros((0, 2), int)
                for c in np.where((gm[:, 0] >= 0) != (gm[:, 1] >= 0))[0]:
                    mujoco.mj_contactForce(m, d, c, cf); k = 0 if gm[c, 0] >= 0 else 1; j = gm[c, k]
                    if j < 9: fcon[j] += cf[0]
                    elif cf[0] > 1: nm = m.geom(int(d.contact.geom[c, k])).name; o = mon["strike"].setdefault(nm, [0., 0., t]); o[0] = max(o[0], cf[0]); o[1] += dt * n2
                mon["grf"] = np.maximum(mon["grf"], fcon)
                for j, l in enumerate(LEGS):
                    if fcon[j] > 25: mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_SITE, s.ji[l]["site"], cf, 0); vv = float(np.hypot(cf[3], cf[4])); mon["slip"][j] += vv * dt * n2 * (vv > .01); mon["slipv"] = max(mon["slipv"], vv)
                mon["tend"] = max(mon["tend"], float(np.abs(d.qfrc_constraint[s.sld]).max()) / .030)
                if it % 20 == 1: v = d.cvel[1, 3:6].copy(); aa = (d.qvel[:3] - last_v) / .02; last_v = d.qvel[:3].copy(); mon["acc"] += float(aa @ aa) if t > .1 else 0; mon["accn"] += 1
            if s.rec and it % int(every / dt) == 0: s.frames.append(np.r_[t, d.qpos.copy(), fcon, np.abs(d.ctrl[s.acts]).ravel(), Fd.ravel()])
        mon.update(sq=mn[16:32].reshape(4, 4), pkf=mn[32:48].reshape(4, 4), wfr=mn[48:64].reshape(4, 4), I=mn[2], Imin=mn[3], E=mn[1], sat=mn[4], track=mn[5], tz=mn[6], tilt=mn[0])
        n = max(1, it // n2); T = max(it * dt, dt); X = float(d.qpos[0]); rms = np.sqrt(mon["sq"] / n)
        return dict(replans=nre, ok=fell is None, fell=fell, T=round(T, 2), x=round(X, 3), v=round(X / T, 4), peak=mon["pkf"].max(0).round(2).tolist(), peak_all=mon["pkf"].round(3).tolist(), rms=(rms / s.rt).max(0).round(2).tolist(), rms_all=(rms / s.rt).round(3).tolist(), speed=mon["wfr"].max(0).round(2).tolist(),
                    bus_A=round(mon["I"], 1), E=round(mon["E"], 0), cot=round(mon["E"] / (s.M * G * max(X, .1)), 2), slip_mm=(mon["slip"] * 1e3).round(0).tolist(), slip_v=round(mon["slipv"], 2), grf=mon["grf"].round(0).tolist(), track_mm=round(mon["track"] * 1e3, 1), tz_mm=round(mon["tz"] * 1e3, 1),
                    tilt_deg=round(mon["tilt"] / D, 1), acc_rms=round(float(np.sqrt(mon["acc"] / max(mon["accn"], 1))), 3), lock_Nm=round(mon["lock"], 1), tendon_N=round(mon["tend"]), sat=mon["sat"] / n, events=s.events, wait=round(tw, 2), strike={a: [round(b[0]), round(b[1], 2), round(b[2], 1)] for a, b in mon["strike"].items()})


def gas_curve(k):
    """gas strut torque on the flex joint, N m, against the joint angle (rad): 400 N extended, +20 % at full stroke (est.)."""
    g = INFO["gas"][k]; q = np.array(g["q"]); L = np.array(g["L"]); dL = np.gradient(L, q * D); F = 400.0 * (1 + .2 * (g["Le"] - L) / (g["Le"] - g["Lc"])); F[L >= g["Le"]] = 0; return q * D, F * dL * 1e-3


if __name__ == "__main__":
    import time, sys
    c = CO.Course(1); c.ground(-1.5, 4.0, 0.0); T = CO.Terrain(c); P = dict(P0); t0 = time.time(); pl = Plan(T, P, x_goal=1.6); print(pl.report(), "plan %.1f s" % (time.time() - t0)); t0 = time.time(); w = Walk(c, pl, P); r = w.run(); print(r, "sim %.1f s" % (time.time() - t0))
