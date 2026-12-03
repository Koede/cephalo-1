#!/usr/bin/env python3
"""hand3 geometry + loads test harness (Cephalo-1 four-finger hand-prop, hub C).

    python3 hand3_tests.py [design_folder] [--only 3,5] [--jobs N] [--json FILE] [--tol 0.02] [--grasp 90,35,50] [-q]

The design folder (default ../hand3c) must hold hand3_design.py, hand3_finger.py, hand3_cad.py, hand3_hubc.py; they are
imported from there and never written to (no __pycache__, no json, no STL).  Every number comes from the design modules'
parameters and functions (parts(), finger_frames(), assembly(), overlaps(), sizing(), knuckle_loads(), joint_torques());
the criteria and the build materials are the two tables below.  Spring data is optional: the newest hand3_ext*.py in the
folder is used through spring_table() -> [{tau0_Nm, tau_max_Nm}] x 3, pick_ring(j) (hand3_ext2 style) or oring(j)
(hand3_ext style); without one, hand3_hubc's preloads stand in.
Each test prints PASS / FAIL (+ THIN for small load margins, info for numbers without a criterion); the exit code is 1 if
any row FAILs; all results go to hand3_tests.json next to this file (or --json).  Tests run in parallel processes (--jobs).

Tests (adapted from the project's claude/code/hand3_cad_checks.py, rev C, and hand3_hubc.py's own checks):
 1 parts            every printed / machined part is ONE watertight body
 2 fold             straight finger, each knuckle swept alone (free range, back stop at -PRECONE), all three together
 3 spread           lag 0..SPREAD_MAX: grips vs hub plates / stop posts / each other, finger pairs, folded poses vs everything
 4 flight           fingers straight, full turn: no overlaps, rotating-to-stationary gap
 5 hub C states     flight, base ring full, curl ring full, grasp (hand3_hubc.assembly / overlaps) + axial stack margin
 6 loads            proof speed: CAD masses in the build materials and the design file's knuckle_loads(); stresses vs allowables
 7 drive            cord force stall / need, rated / hold, spool angle, return springs vs rated cord torque
 8 mass             mass and centre of mass from the solids + bought parts
 9 frontal area     knuckle hardware seen along the chord beyond the clean airfoil, vs the rev D reference
"""
import sys, os, json, time, argparse, itertools, importlib, hashlib, glob, traceback
import numpy as np

sys.dont_write_bytecode = True                      # the design folder is read only: no __pycache__
HERE = os.path.dirname(os.path.abspath(__file__))

# ------------------------------------------------------------------ criteria (the only numbers that are not the design's)
CRIT = dict(
    tol_mm3=0.02,          # overlap volume that counts as a hit: the project's hand3_cad_checks.py TOL (faceted cylinders on a
                           # common axis overlap by a few 0.001 mm3); hand3_hubc.overlaps() uses its own 0.01
    flight_gap=0.5,        # mm, rotating to stationary through a full turn
    facet=0.02,            # mm allowed under flight_gap for faceting: a hole cut with a 96-gon at r 33 is 0.018 mm small at mid-facet
    stack=1.0,             # mm, ring at full stroke to the servo block / frame
    stall_margin=1.25,     # cord force at stall / need for F_TIP_PEAK at the fingertip
    spool_deg=330.0,       # spool angle for the stroke (30 deg kept in hand on a 360 deg servo)
    spring_frac=0.40,      # return-spring torque at full fold / rated cord torque
    mass_max=400.0,        # g
    frontal_ref=[71.2, 39.0, 24.6], frontal_ref_r=[36.0, 62.0, 89.5], frontal_over=0.05,   # rev D knuckle frontal areas, mm2 at r mm
    proof=1.15,            # proof speed / RPM_MAX
    thin=1.25,             # a load margin (allowable / stress) under this is reported as THIN
    park_tol=5.0,          # deg: the rotor parks to about +-5 deg (hand3_hubc.py); the grasp pose is checked at -5 / 0 / +5
    grasp=(90.0, 35.0, 50.0), stop_tol_deg=0.25, seat_gap=0.1)

# Build materials (task brief + standard-hand.md / hand3_kit.py): phalanges PA12 (MJF), root grips and hub plates AlSi10Mg
# (printed), dowels hardened steel, bushings brass, lag tube stainless.  yld = yield (MPa); allowable at proof speed =
# yld / sf in bearing and net tension, 0.577 yld / sf in shear.  sf 1.25 = reserve for print scatter, moisture and the
# notch at the bore (the project accepted about 1.26 on PA12 at proof speed for rev C, standard-hand.md).
MATERIAL = dict(
    pa12=dict(name="PA12 MJF", rho=1.01, yld=48.0, sf=1.25),
    alsi=dict(name="AlSi10Mg printed", rho=2.68, yld=230.0, sf=1.25),
    pin=dict(name="hardened dowel ISO 8734", rho=7.85, yld=1500.0, sf=1.25),       # 550-650 HV: yield taken low
    brass=dict(name="brass bushing", rho=8.5, yld=200.0, sf=1.25),                   # half-hard tube: 200 taken (soft 110, hard 360)
    stainless=dict(name="stainless tube 304", rho=7.9, yld=205.0, sf=1.25),         # annealed value (drawn tube is higher)
    steel=dict(name="steel", rho=7.85), tpu=dict(name="TPU", rho=1.20), pacf=dict(name="PA-CF", rho=1.25),
    cf_resin=dict(name="CF resin", rho=1.24), resin=dict(name="resin", rho=1.15), cfrp=dict(name="pultruded carbon rod", rho=1.55))
LABEL = dict(alu="alsi", steel="steel", tpu="tpu", pacf="pacf", pa12="pa12", cf_resin="cf_resin", resin="resin", brass="brass")
PREFIX_MAT = (("root_grip", "alsi"), ("grip", "alsi"), ("hub_", "alsi"), ("phalanx", "pa12"), ("ph", "pa12"), ("pad", "tpu"),
              ("heel", "tpu"), ("lag_tube", "stainless"), ("tube", "stainless"))
BUSH_L = [3.0, 3.0, 2.5]   # brass bushing length per knuckle, mm (BOM: 4 x 3 x ~3, 3 x 2 x ~2.5); hand3_design.BUSH_L wins if it exists
ALLOWANCE = dict(prop_nut=2.0, screws=4.0, cords_links_springs=6.0, wiring_hall=8.0, arm_collar=12.0)   # g, not modelled (hand3_hubc.py mass table)
FINGER = ("grip", "ph", "pad")                       # assembly names of finger parts: grip{k}, ph{k}_{j}, pad{k}_{j}


def allow(mat, kind):
    a = MATERIAL[mat]["yld"] / MATERIAL[mat]["sf"]
    return a * 0.577 if kind == "shear" else a


# ------------------------------------------------------------------ design loader (one per process)
class Design:
    pass


_D = None


def load(folder):
    global _D
    folder = os.path.abspath(folder)
    if _D is not None and _D.folder == folder: return _D
    if not os.path.isdir(folder): raise SystemExit(f"design folder not found: {folder}")
    sys.path.insert(0, folder)
    D = Design(); D.folder = folder
    for attr, name in (("H", "hand3_design"), ("F", "hand3_finger"), ("C", "hand3_cad"), ("HC", "hand3_hubc")):
        m = importlib.import_module(name)
        if os.path.dirname(os.path.abspath(m.__file__)) != folder: raise SystemExit(f"{name} was imported from {m.__file__}, not from {folder}")
        setattr(D, attr, m)
    D.springs = []                                    # optional spring modules, newest first (hand3_ext2 before hand3_ext)
    for fn in sorted(glob.glob(os.path.join(folder, "hand3_ext*.py")), reverse=True):
        try: D.springs.append(importlib.import_module(os.path.basename(fn)[:-3]))
        except Exception as e: print(f"  (spring module {os.path.basename(fn)} not usable: {e})", file=sys.stderr)
    D.CP = dict(D.C.parts())                                                    # finger parts, hub plates, lag tube, heel
    hp = D.HC.parts()
    D.HC.parts = lambda _hp=hp: _hp                   # parts() is pure: built once per process (assembly() calls it every time)
    D.HP = {n: (v[0] if isinstance(v, (tuple, list)) else v) for n, v in hp.items()}       # cage, rings, yokes, frame
    D.HLAB = {n: (v[1] if isinstance(v, (tuple, list)) and len(v) > 1 else None) for n, v in hp.items()}
    D.SKIP = set(getattr(D.HC, "SKIP", ()))
    _D = D
    return D


# ------------------------------------------------------------------ geometry helpers
def T(R=None, t=(0, 0, 0)):
    A = np.eye(4)
    if R is not None: A[:3, :3] = R
    A[:3, 3] = t
    return A


def rotz(deg):
    a = np.radians(deg); c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def rotx(deg):
    a = np.radians(deg); c, s = np.cos(a), np.sin(a)
    return np.array([[1.0, 0, 0], [0, c, -s], [0, s, c]])


def app(m, A):
    return m.transform(np.ascontiguousarray(np.asarray(A, float)[:3, :4]))


def cube(lo, hi):
    import manifold3d as mf
    lo = np.asarray(lo, float); hi = np.asarray(hi, float)
    return mf.Manifold.cube(list(hi - lo)).translate(list(lo))


def tmesh(m):
    import trimesh
    me = m.to_mesh()
    return trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts), process=False)


def bb(m):
    return tuple(float(x) for x in m.bounding_box())


def bb_sep(a, b):
    d2 = 0.0
    for i in range(3):
        d = max(a[i] - b[i + 3], b[i] - a[i + 3], 0.0); d2 += d * d
    return d2 ** 0.5


def ov(a, b, ba=None, bb_=None):
    """Overlap volume (mm3); 0 without a boolean when the bounding boxes are apart."""
    if bb_sep(ba or bb(a), bb_ or bb(b)) > 0: return 0.0
    return float((a ^ b).volume())


def gap(a, b, L=3.0, ba=None, bb_=None):
    """Smallest distance (mm), capped at L."""
    if bb_sep(ba or bb(a), bb_ or bb(b)) >= L: return L
    return float(a.min_gap(b, L))


def cyl_env(m):
    """(r_min, r_max, z_min, z_max) of a solid's surface about the rotor axis (z)."""
    me = m.to_mesh(); V = np.asarray(me.vert_properties)[:, :3].astype(float); P = V[np.asarray(me.tri_verts)][:, :, :2]
    a, b, c = P[:, 0], P[:, 1], P[:, 2]

    def seg(u, v):
        d = v - u; t = np.clip(-(u * d).sum(1) / np.maximum((d * d).sum(1), 1e-18), 0, 1); x = u + t[:, None] * d
        return np.hypot(x[:, 0], x[:, 1])
    cr = lambda u, v: u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0]
    s1, s2, s3 = cr(b - a, -a), cr(c - b, -b), cr(a - c, -c)
    d = np.minimum(np.minimum(seg(a, b), seg(b, c)), seg(c, a))
    d[((s1 >= 0) & (s2 >= 0) & (s3 >= 0)) | ((s1 <= 0) & (s2 <= 0) & (s3 <= 0))] = 0.0          # the axis passes through the triangle
    return float(d.min()), float(np.hypot(V[:, 0], V[:, 1]).max()), float(V[:, 2].min()), float(V[:, 2].max())


def is_finger(n): return n.startswith(FINGER)
def finger_no(n): return int("".join(ch for ch in n.split("_")[0] if ch.isdigit()))
def link_no(n): return 0 if n.startswith("grip") else int(n.split("_")[1])


def adjacent(x, y):
    """Parts of one finger that touch by design: neighbours in the chain (grip, phalanx 1-3) and a pad in its phalanx."""
    return is_finger(x) and is_finger(y) and finger_no(x) == finger_no(y) and abs(link_no(x) - link_no(y)) <= 1


def row(ok, name, text, **data):
    st = {True: "PASS", False: "FAIL", None: "info"}.get(ok, ok)
    return dict(status=st, name=name, text=text, data=data)


def states(D, grasp=None):
    """The four drive states of hand3_hubc's own checks; ring strokes from the cord take-up of the pose."""
    H, HC = D.H, D.HC; g = tuple(grasp or CRIT["grasp"]); lagS = [s * H.SPREAD_MAX for s in H.LAG_SIGN]
    L = list(getattr(HC, "LEVER", H.LEVER)); st = float(getattr(HC, "STRETCH", 0.0))
    full_c = L[1] * np.radians(H.FOLD_MAX[1]) + L[2] * np.radians(H.FOLD_MAX[2])
    take_c = L[1] * np.radians(g[1]) + L[2] * np.radians(g[2])
    pc = min(HC.TRAVEL_C, (HC.TRAVEL_C - st) * take_c / full_c + st)             # cord take-up of the curl + the full link stretch
    e = float(getattr(HC, "E_LAG", 0.0)); full_b = e * np.radians(H.SPREAD_MAX) + L[0] * np.radians(H.FOLD_MAX[0])
    pb = min(HC.TRAVEL_B, (HC.TRAVEL_B - st) * (e * np.radians(H.SPREAD_MAX) + L[0] * np.radians(g[0])) / full_b + st)
    return dict(flight={}, base_full=dict(pull_b=HC.TRAVEL_B, lag=lagS, fold=((H.FOLD_MAX[0], 0, 0),) * 4),
                curl_full=dict(pull_c=HC.TRAVEL_C, fold=((0, H.FOLD_MAX[1], H.FOLD_MAX[2]),) * 4),
                grasp=dict(pull_b=pb, pull_c=pc, lag=lagS, fold=(g,) * 4))


def pair_scan(a, pairs, tol, L=3.0):
    """Overlaps > tol and the closest pairs among the given (name, name) pairs of a placed assembly {name: (solid, rot)}."""
    box = {n: bb(m) for n, (m, _) in a.items()}; hits = {}; near = []
    for x, y in pairs:
        if bb_sep(box[x], box[y]) > max(L, 0.0) - 1e-12 and (L > 0 or bb_sep(box[x], box[y]) > 0): continue
        v = ov(a[x][0], a[y][0], box[x], box[y])
        if v > tol: hits[f"{x}|{y}"] = round(v, 3)
        elif L > 0:
            d = gap(a[x][0], a[y][0], L, box[x], box[y])
            if d < L: near.append((d, f"{x}|{y}"))
    near.sort()
    return hits, near


# ------------------------------------------------------------------ 1 parts
def t1_parts(D, o):
    import manifold3d as mf
    rows = []; info = {}; bad = []
    for n, m in {**D.CP, **D.HP}.items():
        t = tmesh(m); nb = len(m.decompose())
        wt = bool(m.status() == mf.Error.NoError and t.is_watertight and t.is_winding_consistent and t.volume > 0)
        info[n] = dict(bodies=nb, watertight=wt, vol_mm3=round(float(m.volume()), 1), tris=int(m.num_tri()))
        if nb != 1 or not wt: bad.append(n)
    rows.append(row(not bad, "one watertight body each", f"{len(info)} parts, {len(info) - len(bad)} ok: " + " ".join(sorted(set(info) - set(bad))), parts=info))
    for n in bad:
        rows.append(row(False, n, f"{info[n]['bodies']} bodies, watertight {info[n]['watertight']} ({info[n]['vol_mm3']} mm3)"))
    if hasattr(D.HC, "hardware"):                     # bought parts are placeholders, but an empty one is checked against nothing
        hw = {n: (v[0] if isinstance(v, (tuple, list)) else v) for n, v in D.HC.hardware().items()}
        empty = [n for n, m in hw.items() if m.is_empty() or m.volume() <= 0]
        rows.append(row(not empty, "bought-part solids not empty", f"{len(hw)} solids in hardware()" + (f"; EMPTY: {', '.join(empty)}" if empty else ""), empty=empty))
    return rows


# ------------------------------------------------------------------ 2 finger: straight, fold sweeps, stops
def members(D):
    P = D.CP
    return [P["root_grip"]] + [P[f"phalanx{j}"] + P[f"pad{j}"] for j in (1, 2, 3)]


def t2_fold(D, o):
    H, C, HC = D.H, D.C, D.HC; tol = o["tol"]; rows = []; M = members(D)
    # a) straight finger in the flight assembly (original check 2)
    a = HC.assembly(); names = [n for n in a if (is_finger(n) and finger_no(n) == 0) or n in ("tube0", "hub_lower", "hub_upper")]
    hits, _ = pair_scan(a, list(itertools.combinations(names, 2)), tol, L=0.0)
    gp = {}
    for x, y in (("grip0", "ph0_1"), ("ph0_1", "ph0_2"), ("ph0_2", "ph0_3"), ("grip0", "hub_lower"), ("grip0", "hub_upper"), ("grip0", "tube0")):
        if x in a and y in a: gp[f"{x}|{y}"] = round(gap(a[x][0], a[y][0], 6.0), 3)
    rows.append(row(not hits, "straight finger", ("no overlaps" if not hits else f"overlaps {hits}") + "; gaps " + ", ".join(f"{k} {v}" for k, v in gp.items()), overlaps=hits, gaps=gp))

    def place(fold):
        Fr = C.finger_frames(0, 0.0, tuple(fold)); return [app(M[i], Fr[i]) for i in range(4)]

    def kov(j, th):
        f = [0.0, 0.0, 0.0]; f[j] = float(th); mm = place(f); return float((mm[j] ^ mm[j + 1]).volume()), mm

    # b) each knuckle alone: coarse sweep, then the two stops by bisection
    for j in range(3):
        lo, hi = -H.PRECONE, H.FOLD_MAX[j]
        ths = sorted(set(np.round(np.r_[np.arange(lo - 6.0, hi + 10.01, 4.0), lo, 0.0, hi, np.arange(lo, lo + 1.51, 0.5), np.arange(hi - 1.5, hi + 0.01, 0.5)], 3)))
        vol = {th: kov(j, th)[0] for th in ths}
        inr = {th: v for th, v in vol.items() if lo - 1e-9 <= th <= hi + 1e-9}; worst = max(inr, key=inr.get)

        def stop(free, blocked):                     # angle where the overlap passes tol, between a free and a blocked angle
            for _ in range(9):
                c = (free + blocked) / 2
                if kov(j, c)[0] > tol: blocked = c
                else: free = c
            return free
        back = stop(0.0, lo - 6.0) if vol[min(ths)] > tol else None
        fwd = stop(hi, hi + 10.0) if (inr[hi] <= tol and vol[max(ths)] > tol) else None
        v_seat, mm = kov(j, lo); g_seat = gap(mm[j], mm[j + 1], 2.0)
        rows.append(row(inr[worst] <= tol, f"K{j + 1} fold {lo:g}..{hi:g} deg alone", f"largest overlap {inr[worst]:.4f} mm3 at {worst:g} deg ({len(inr)} angles)",
                        worst_mm3=inr[worst], at_deg=worst))
        ok = back is not None and abs(back - lo) <= CRIT["stop_tol_deg"] and v_seat <= tol and g_seat <= CRIT["seat_gap"]
        rows.append(row(ok, f"K{j + 1} back stop", (f"tooth seats at {back:.2f} deg" if back is not None else f"no stop down to {lo - 6:g} deg") +
                        f" (wanted {lo:g}); at {lo:g}: overlap {v_seat:.4f} mm3, gap {g_seat:.3f} mm", stop_back_deg=back, overlap_at_seat=v_seat, gap_at_seat=g_seat))
        rows.append(row(None, f"K{j + 1} fold stop", (f"contact from {fwd:.1f} deg ({fwd - hi:+.1f} past nominal)" if fwd is not None else f"no hard stop up to {hi + 10:g} deg") +
                        ": the cord stroke sets the limit", stop_fold_deg=fwd))
    # c) all three together
    worst = {}; first = {}
    for t in np.linspace(0, 1, 19):
        mm = place([t * f for f in H.FOLD_MAX])
        for i, k in itertools.combinations(range(4), 2):
            v = ov(mm[i], mm[k])
            key = f"{'grip' if i == 0 else f'ph{i}'}|ph{k}"
            if v > worst.get(key, (0.0, 0))[0]: worst[key] = (v, t)
            if v > tol and key not in first: first[key] = t
    nb = {k: v for k, v in worst.items() if k in ("grip|ph1", "ph1|ph2", "ph2|ph3") and v[0] > tol}
    rows.append(row(not nb, "all three together 0..max", "neighbours: " + ("no overlaps" if not nb else str({k: (round(v[0], 3), round(v[1], 2)) for k, v in nb.items()})),
                    worst={k: (round(v[0], 4), round(v[1], 3)) for k, v in worst.items()}))
    far = {k: round(t, 2) for k, t in first.items() if k not in ("grip|ph1", "ph1|ph2", "ph2|ph3")}
    a = HC.assembly(fold=(tuple(H.FOLD_MAX),) * 4)
    fing = [n for n in a if is_finger(n)]; rest = [n for n in a if a[n][1] and not is_finger(n)]
    hits, _ = pair_scan(a, [(x, y) for x in fing for y in rest] + [(x, y) for x, y in itertools.combinations(fing, 2) if finger_no(x) != finger_no(y)], tol, L=0.0)
    rows.append(row(None, "full curl on all four", ("chain self-contact from fraction " + str(far) + "; " if far else "no chain self-contact; ") +
                    (f"{len(hits)} overlaps with the rotor (e.g. {dict(list(hits.items())[:3])}): not a real pose, the tips run into the hub" if hits else "no overlaps with the rotor"),
                    chain_first_contact=far, rotor_overlaps=hits))
    return rows


# ------------------------------------------------------------------ 3 spread and folded poses
def t3_spread(D, o):
    H, C, HC = D.H, D.C, D.HC; tol = o["tol"]; rows = []; P = D.CP; SM = H.SPREAD_MAX; M = members(D)
    hubs = {n: P[n] for n in ("hub_lower", "hub_upper") if n in P}; hbb = {n: bb(m) for n, m in hubs.items()}
    nk = len(H.FINGER_AZ)
    az_end = [(H.FINGER_AZ[k] + H.LAG_SIGN[k] * SM) % 360 for k in range(nk)]
    pairs = sorted({tuple(sorted((k, min((q for q in range(nk) if q != k), key=lambda q: abs((az_end[q] - az_end[k] + 180) % 360 - 180))))) for k in range(nk)})

    def at(lag):
        g = [app(P["root_grip"], C.finger_frames(k, H.LAG_SIGN[k] * lag)[0]) for k in range(nk)]
        return g

    def grip_hub(lag):
        return max(ov(g, h) for g in at(lag) for h in hubs.values())
    lags = sorted(set(np.round(np.r_[np.linspace(0, SM, 9), 0.5, 1.0, SM - 3, SM - 2, SM - 1.5, SM - 1, SM - 0.5], 3)))
    wg = (0.0, 0.0, ""); wgg = (0.0, 0.0, ""); wp = (0.0, 0.0, ""); mgap = {}; pair_gap = {}; chain_gap = 9e9
    gap_lags = set(np.round(np.linspace(0, SM, 5), 3))                              # gaps (slow) at 0, 1/4 .. 1 of the spread; overlaps at every lag
    for lag in lags:
        g = at(lag)
        for k in range(nk):
            for n, h in hubs.items():
                v = ov(g[k], h, None, hbb[n])
                if v > wg[0]: wg = (v, lag, f"grip{k}|{n}")
                if lag in gap_lags: mgap[n] = min(mgap.get(n, 9e9), gap(g[k], h, 2.0, None, hbb[n]))
        for i, k in itertools.combinations(range(nk), 2):
            v = ov(g[i], g[k])
            if v > wgg[0]: wgg = (v, lag, f"grip{i}|grip{k}")
        fing = []
        for k in range(nk):
            Fr = C.finger_frames(k, H.LAG_SIGN[k] * lag); fing.append([app(M[i], Fr[i]) for i in range(4)])
            if lag in gap_lags:
                for h in hubs.values(): chain_gap = min(chain_gap, gap(fing[k][1], h, 6.0))
        for i, k in itertools.combinations(range(nk), 2):
            v = sum(ov(x, y) for x in fing[i] for y in fing[k])
            if v > wp[0]: wp = (v, lag, f"finger{i}|finger{k}")
        if lag == lags[-1]:
            for i, k in pairs: pair_gap[f"{i}+{k}"] = round(min(gap(x, y, 12.0) for x in fing[i] for y in fing[k]), 2)
    txt = f"largest overlap {wg[0]:.4f} mm3" + (f" at {wg[1]:g} deg ({wg[2]})" if wg[0] > 0 else "")
    onset = None
    if wg[0] > tol:                                   # where the graze starts
        a_, b_ = 0.0, SM
        for _ in range(12):
            c = (a_ + b_) / 2
            if grip_hub(c) > tol: b_ = c
            else: a_ = c
        onset = round(b_, 2); txt += f"; above {tol} mm3 from {onset} deg"
    rows.append(row(wg[0] <= tol, f"root grips vs hub plates, lag 0..{SM:g}", txt + "; smallest gap " + ", ".join(f"{n} {v:.3f}" for n, v in mgap.items()) + " mm",
                    worst_mm3=wg[0], at_deg=wg[1], pair=wg[2], onset_deg=onset, min_gap=mgap))
    # stop posts: the grip rests on one post at lag 0 and on the other at SPREAD_MAX, and cannot pass either
    if hasattr(C, "stop_posts"):
        posts = list(C.stop_posts())
        res = {}
        for nm, lag in (("0", 0.0), (f"{SM:g}", SM), ("-1", -1.0), (f"{SM + 1:g}", SM + 1.0)):
            g = at(lag); res[nm] = dict(gap=round(min(min(gap(g[k], p, 3.0) for p in posts) for k in range(nk)), 3), gap_max=round(max(min(gap(g[k], p, 3.0) for p in posts) for k in range(nk)), 3),
                                        overlap=round(max(ov(g[k], p) for k in range(nk) for p in posts), 3), every=bool(all(max(ov(g[k], p) for p in posts) > tol for k in range(nk))))
        ok = all(res[n]["overlap"] <= tol and res[n]["gap_max"] <= CRIT["seat_gap"] for n in ("0", f"{SM:g}")) and res["-1"]["every"] and res[f"{SM + 1:g}"]["every"]
        rows.append(row(ok, "stop posts", f"grip to post {res['0']['gap_max']:.3f} mm at 0 deg, {res[f'{SM:g}']['gap_max']:.3f} mm at {SM:g} deg, no overlap; "
                        f"1 deg past either end every grip is on its post ({res['-1']['overlap']:.2f} / {res[f'{SM + 1:g}']['overlap']:.2f} mm3)", **res))
    # what hangs under (over) the grip's flat must stay outside the lower (upper) plate's rim: the clearance left there
    try:
        zb = float(C.finger_frames(0)[0][2, 3]); th = bb(P["root_grip"] ^ cube([H.R_LAG - 4, -4, -50], [H.R_LAG + 4, 4, 50])); rim = {}
        for n, h in hubs.items():
            low = (hbb[n][2] + hbb[n][5]) / 2 < zb
            part = P["root_grip"] ^ (cube([-200, -200, -200], [200, 200, th[2] - 0.05]) if low else cube([-200, -200, th[5] + 0.05], [200, 200, 200]))
            if part.is_empty(): continue
            rim[n] = min(gap(app(part, C.finger_frames(k, H.LAG_SIGN[k] * lag)[0]), h, 3.0) for k in range(nk) for lag in (SM - 1.0, SM - 0.5, SM))
        if rim: rows.append(row(None, "grip outside its flat to the plate rims", ", ".join(f"{n} {v:.3f} mm" for n, v in rim.items()) + f" near {SM:g} deg (hand3-revD.md asks for a 0.2 mm relief)", rim_gap=rim))
    except Exception:
        pass
    toe = max(abs((az_end[i] - az_end[k] + 180) % 360 - 180) for i, k in pairs) / 2
    rows.append(row(wgg[0] <= tol, "root grips vs each other", f"largest overlap {wgg[0]:.4f} mm3" + (f" at {wgg[1]:g} deg ({wgg[2]})" if wgg[0] > 0 else ""), worst_mm3=wgg[0]))
    rows.append(row(wp[0] <= tol, f"fingers vs each other, lag 0..{SM:g}", f"largest overlap {wp[0]:.4f} mm3" + (f" at {wp[1]:g} deg ({wp[2]})" if wp[0] > 0 else "") +
                    f"; pairs at {SM:g} deg (toe-in {toe:.1f}): gap " + ", ".join(f"{k}: {v} mm" for k, v in pair_gap.items()) + f"; phalanx 1 to hub plates >= {chain_gap:.2f} mm",
                    worst_mm3=wp[0], pair_gap=pair_gap, chain_hub_gap=round(chain_gap, 2)))
    # folded poses: finger parts against every other part (hub, heel, cage, rings, yokes, frame, bought parts) and against
    # the other fingers.  The grip between its plates is the lag sweep above, not repeated here.
    ST = states(D, o.get("grasp")); g = tuple(o.get("grasp") or CRIT["grasp"]); park = (0.0, -CRIT["park_tol"], CRIT["park_tol"])
    poses = [("grasp", ST["grasp"], park)]
    for fr in (0.33, 0.67):                           # on the way to the grasp: spread first, then the folds in proportion
        kw = dict(ST["grasp"]); kw.update(fold=(tuple(fr * x for x in g),) * 4, pull_b=ST["grasp"]["pull_b"] * fr, pull_c=ST["grasp"]["pull_c"] * fr)
        poses.append((f"grasp x {fr:g}", kw, (0.0,)))
    poses += [("base_full", ST["base_full"], (0.0,)), ("curl_full", ST["curl_full"], (0.0,))]
    if hasattr(HC, "extra_poses"):                    # poses the design adds (e.g. the empty-hand close at its firmware curl limit)
        poses += [(nm, kw, (0.0,)) for nm, kw in HC.extra_poses()]
    for nm, kw, spins in poses:
        hits = {}; near = {}; ff = {}; ffn = []
        for spin in spins:
            a = HC.assembly(spin=spin, **kw); fing = [n for n in a if is_finger(n)]; rest = [n for n in a if not is_finger(n) and not a[n][0].is_empty()]
            prs = [(x, y) for x in fing for y in rest if (x, y) not in D.SKIP and (y, x) not in D.SKIP and not (x.startswith("grip") and y.startswith(("hub_", "tube")))]
            h, nr = pair_scan(a, prs, tol, L=2.0 if spin == spins[0] else 0.0)
            for k, v in h.items(): hits[k] = max(hits.get(k, 0.0), v)
            for d, pr in nr: near[pr] = min(near.get(pr, 9e9), d)
            if spin == spins[0]: ff, ffn = pair_scan(a, [(x, y) for x, y in itertools.combinations(fing, 2) if not adjacent(x, y)], tol, L=1.0)
        near = sorted((d, pr) for pr, d in near.items()); fold = kw["fold"][0]
        pose = f"lag {abs(kw.get('lag', [0.0])[0]):g}, fold {'/'.join(f'{x:g}' for x in fold)}" + (f", park {'/'.join(f'{x:+g}' for x in spins)} deg" if len(spins) > 1 else "")
        rows.append(row(not hits, f"{nm} pose: fingers vs hub, heel, drive, stationary", pose + ": " + ("no overlaps" if not hits else f"{len(hits)} overlaps {dict(sorted(hits.items(), key=lambda kv: -kv[1])[:4])}") +
                        ("; closest " + ", ".join(f"{pr} {d:.2f}" for d, pr in near[:3]) + " mm" if near else ""), overlaps=hits, closest=[(round(d, 3), pr) for d, pr in near[:6]]))
        txt = "no overlaps" if not ff else f"{len(ff)} overlaps {dict(sorted(ff.items(), key=lambda kv: -kv[1])[:3])}"
        onset = None
        if ff and nm == "grasp":                      # how far along the way to the pose the fingers first meet
            def cross(f):
                fl = [[app(M[i], Fr[i]) for i in range(4)] for Fr in (C.finger_frames(k, kw["lag"][k], tuple(f * x for x in g)) for k in range(nk))]
                return any(ov(x, y) > tol for i, k in itertools.combinations(range(nk), 2) for x in fl[i] for y in fl[k])
            a_, b_ = 0.0, 1.0
            for _ in range(9):
                c = (a_ + b_) / 2
                if cross(c): b_ = c
                else: a_ = c
            onset = round(b_, 3); txt += f"; they first meet at {100 * onset:.0f} % of the pose (fold {'/'.join(f'{onset * x:.0f}' for x in g)})"
        rows.append(row(not ff, f"{nm} pose: fingers vs each other", txt + ("; closest " + ", ".join(f"{pr} {d:.2f}" for d, pr in ffn[:2]) + " mm" if ffn else ""), overlaps=ff, first_contact=onset))
    return rows


# ------------------------------------------------------------------ 4 flight: full turn
def t4_flight(D, o):
    H, HC = D.H, D.HC; tol = o["tol"]; rows = []
    a = HC.assembly(); names = list(a)
    prs = [(x, y) for x, y in itertools.combinations(names, 2) if (x, y) not in D.SKIP and (y, x) not in D.SKIP and not adjacent(x, y)]
    hits, _ = pair_scan(a, prs, tol, L=0.0)
    rows.append(row(not hits, "all pairs at spin 0", f"{len(names)} placed solids: " + ("no overlaps" if not hits else f"{len(hits)} overlaps {dict(sorted(hits.items(), key=lambda kv: -kv[1])[:5])}"), overlaps=hits))
    # rotating against stationary through a full turn.  Only pairs whose (radius, height) envelopes come within L can ever
    # meet, whatever the angle: that list is made once.  Coarse turn, then every close pair is refined round its own worst angle.
    L = 4.0; lim = CRIT["flight_gap"]
    rot = {n: m for n, (m, r) in a.items() if r and not m.is_empty()}; stat = {n: (m, bb(m)) for n, (m, r) in a.items() if not r and not m.is_empty()}
    env = {n: cyl_env(m) for n, (m, _) in a.items() if not m.is_empty()}
    cand = {n: [q for q in stat if (n, q) not in D.SKIP and (q, n) not in D.SKIP and
                np.hypot(max(env[n][0] - env[q][1], env[q][0] - env[n][1], 0.0), max(env[n][2] - env[q][3], env[q][2] - env[n][3], 0.0)) < L] for n in rot}
    cand = {n: q for n, q in cand.items() if q}
    # coarse step: a feature that passes a stationary part at under `lim` is, half a step away, still inside the search
    # length L (with a factor 2 in hand): the reach is the largest radius of the stationary parts + L
    reach = max(env[q][1] for q in stat) + L
    step = min(float(o.get("spin_step", 5.0)), float(np.degrees(np.sqrt(L * L - lim * lim) / reach)))
    step = 360.0 / int(np.ceil(360.0 / step)); half = np.radians(step) / 2 * reach
    samples = {}; over = {}

    def pair_gap(n, q, s, mr=None, b=None):
        mr = app(rot[n], T(rotz(s))) if mr is None else mr; ms, bs = stat[q]
        if bb_sep(b or bb(mr), bs) >= L: return L
        d = float(mr.min_gap(ms, L))
        if d <= 0.0:
            v = float((mr ^ ms).volume())
            if v > tol: over[f"{n}|{q}"] = max(over.get(f"{n}|{q}", 0.0), round(v, 3))
        return d
    for s_ in (float(x) for x in np.arange(0.0, 360.0 - 1e-9, step)):
        A = T(rotz(s_))
        for n, qs in cand.items():
            mr = app(rot[n], A); b = bb(mr)
            for q in qs: samples.setdefault((n, q), {})[s_] = pair_gap(n, q, s_, mr, b)
    nref = 0; thr = 1.15 * float(np.hypot(lim, half)) + 0.3
    for (n, q), sm in samples.items():                # refine the pairs that can be under the limit and whose gap changes with the angle
        lo = min(sm.values())
        if lo >= thr or max(sm.values()) - lo < 0.03: continue
        nref += 1; s0 = min(sm, key=sm.get); w_ = step / 4; loc = {}
        for s_ in np.arange(s0 - step, s0 + step + 1e-9, w_): loc[float(s_)] = pair_gap(n, q, float(s_))          # step / 4 round the pair's worst coarse angle
        s1 = min(loc, key=loc.get); a_, b_ = s1 - w_, s1 + w_; gr = 0.6180339887
        c_, d_ = b_ - gr * (b_ - a_), a_ + gr * (b_ - a_); fc, fd = pair_gap(n, q, c_), pair_gap(n, q, d_)
        for _ in range(8):                            # golden section in the best bracket: to about step / 100
            loc[c_] = fc; loc[d_] = fd
            if fc < fd: b_, d_, fd = d_, c_, fc; c_ = b_ - gr * (b_ - a_); fc = pair_gap(n, q, c_)
            else: a_, c_, fc = c_, d_, fd; d_ = a_ + gr * (b_ - a_); fd = pair_gap(n, q, d_)
        loc[c_] = fc; loc[d_] = fd
        for s_, g_ in loc.items(): sm.setdefault(round(s_ % 360.0, 3), g_)
    best = sorted((min(sm.values()), min(sm, key=sm.get), f"{n}|{q}") for (n, q), sm in samples.items())
    gmin, smin, pmin = best[0] if best else (L, 0.0, "-")
    g0 = min((sm[0.0] for sm in samples.values()), default=L)
    groups = {}                                       # the same pair on another finger / rod counts once in the listing
    for d, s_, k in best:
        gk = "".join("#" if ch.isdigit() else ch for ch in k); groups.setdefault(gk, (d, s_, k, 0)); groups[gk] = groups[gk][:3] + (groups[gk][3] + 1,)
    glist = sorted(groups.values())[:6]
    rows.append(row(not over, "rotating vs stationary, full turn", f"every {step:g} deg + {nref} close pairs refined to {step / 100:.2f} deg, {sum(len(q) for q in cand.values())} pairs in reach: " +
                    ("no overlaps" if not over else f"overlaps {over}"), overlaps=over))
    ok = not over and gmin >= CRIT["flight_gap"] - CRIT["facet"]
    rows.append(row(ok, f"smallest gap >= {CRIT['flight_gap']} mm", f"{gmin:.3f} mm at spin {smin:g} deg ({pmin}); {g0:.3f} mm at spin 0; closest pairs: " +
                    ", ".join(f"{k} {d:.2f}" + (f" (x{c})" if c > 1 else "") for d, s_, k, c in glist) + f" (faceting allowance {CRIT['facet']} mm on the limit)",
                    min_gap=gmin, at_deg=smin, pair=pmin, gap_at_0=g0, closest=[(round(d, 3), s_, k, c) for d, s_, k, c in glist]))
    below = sorted({k for d, s_, k in best if d < CRIT["flight_gap"] - CRIT["facet"]})
    if below: rows.append(row(None, "pairs under the limit", f"{len(below)}: " + ", ".join(below[:16]) + (" ..." if len(below) > 16 else ""), pairs=below))
    fg = [(d, s_, k) for d, s_, k in best if is_finger(k.split("|")[0])][:1]
    if fg: rows.append(row(None, "fingers to stationary parts", f"{fg[0][0]:.2f} mm ({fg[0][2]} at spin {fg[0][1]:g} deg)", gap=fg[0][0]))
    return rows


# ------------------------------------------------------------------ 5 hub C states
def t5_states(D, o):
    H, HC = D.H, D.HC; tol = o["tol"]; rows = []; ST = states(D, o.get("grasp")); asm = {}
    for nm, kw in ST.items():
        a = HC.assembly(**kw); asm[nm] = a
        bad, g, gp = HC.overlaps(a, D.SKIP) if D.SKIP else HC.overlaps(a)
        drive = {k: v for k, v in bad.items() if not any(is_finger(x) for x in k.split("|"))}; fing = {k: v for k, v in bad.items() if k not in drive}
        pose = "" if not kw else " (" + ", ".join(f"{k} {v:.1f}" for k, v in kw.items() if k.startswith("pull")) + (f", fold {'/'.join(f'{x:g}' for x in kw['fold'][0])}" if "fold" in kw else "") + ")"
        rows.append(row(not drive, f"{nm}{pose}: drive parts", ("no overlaps" if not drive else f"overlaps {drive}") + f"; smallest rotating-stationary gap {g} mm ({gp})",
                        overlaps=drive, min_gap_rot_stat=g, at=gp))
        if kw: rows.append(row(not fing, f"{nm}: fingers vs stationary parts", "no overlaps" if not fing else f"overlaps {fing}", overlaps=fing))
    # axial stack: how much further each sliding ring could travel at full stroke before it meets a stationary part
    a0 = asm["flight"]; moved = {}
    for nm, key in (("base_full", "pull_b"), ("curl_full", "pull_c")):
        for n, (m, r) in asm[nm].items():
            if not is_finger(n) and abs(bb(m)[2] - bb(a0[n][0])[2]) > 1e-6: moved.setdefault(n, (nm, r))
    fixed = {n: m for n, (m, r) in a0.items() if not r and n not in moved}
    for n, (nm, r) in moved.items():
        if not r: continue
        ring = asm[nm][n][0]

        def hit(d, only=None):
            x = ring.translate([0, 0, -d]); b = bb(x)
            return [q for q, f in fixed.items() if (only is None or q == only) and ov(x, f, b) > tol]
        lo, hi = -8.0, 12.0
        if hit(lo): mar, what = lo, hit(lo)
        elif not hit(hi): mar, what = hi, []
        else:
            for _ in range(14):
                c = (lo + hi) / 2
                if hit(c): hi = c
                else: lo = c
            mar, what = lo, hit(hi)
        rows.append(row(mar >= CRIT["stack"], f"stack margin, {n} at full stroke", (f"{mar:+.2f} mm to {', '.join(what)}" if what else f"> {mar:g} mm (nothing stationary below)") +
                        f" (need >= {CRIT['stack']}; negative = it is inside)", margin=round(mar, 3), to=what, state=nm))
    try:
        f = float(HC.Z_FL_IN[0] - HC.TRAVEL_C - HC.Z_SERVO_TOP)
        rows.append(row(None, "stack margin as hand3_hubc.py computes it", f"{f:.2f} mm from the curl flange to the top of the servos (does not see the frame above them)", formula=f))
    except Exception:
        pass
    return rows


# ------------------------------------------------------------------ 6 loads at proof speed
def outboard(D):
    """Mass (kg) and mass x radius (kg m) of each link of the straight finger in the build materials, from the solids."""
    H, C = D.H, D.C; Fr = C.finger_frames(0); P = D.CP; out = []
    for i, names in enumerate((("root_grip",), ("phalanx1", "pad1"), ("phalanx2", "pad2"), ("phalanx3", "pad3"))):
        m = mr = 0.0
        for n in names:
            t = tmesh(app(P[n], Fr[i])); mat = next(v for k, v in PREFIX_MAT if n.startswith(k))
            mi = float(t.volume) * MATERIAL[mat]["rho"] * 1e-6; m += mi; mr += mi * float(np.linalg.norm(t.center_mass[:2])) * 1e-3
        out.append((m, mr))
    return out


def knuckle_hw(D):
    """Pins + bushings per knuckle (g): two dowel stubs and two brass bushings."""
    H = D.H; bl = getattr(H, "BUSH_L", BUSH_L)
    return [2 * np.pi / 4 * H.PIN_D[k] ** 2 * H.PIN_L[k] * MATERIAL["pin"]["rho"] * 1e-3 + 2 * np.pi / 4 * (H.BUSH_OD[k] ** 2 - H.PIN_D[k] ** 2) * bl[k] * MATERIAL["brass"]["rho"] * 1e-3 for k in range(3)]


def t6_loads(D, o):
    H, C = D.H, D.C; rows = []; P = D.CP; rpm = CRIT["proof"] * H.RPM_MAX; w = 2 * np.pi * rpm / 60
    kl = H.knuckle_loads(rpm); ob = outboard(D); hw = knuckle_hw(D); bl = getattr(H, "BUSH_L", BUSH_L)
    Fc = []; Mc = []; RC = []
    for j in range(3):
        m = sum(x[0] for x in ob[j + 1:]) + sum(hw[j:]) * 1e-3
        mr = sum(x[1] for x in ob[j + 1:]) + sum(hw[i] * 1e-3 * H.KN[i] * 1e-3 for i in range(j, 3))
        Fc.append(mr * w * w); Mc.append(m); RC.append(mr / m)
    Flag_c = Fc[0] + ob[0][1] * w * w; Fd = [k["F_proof"] for k in kl]                 # design file: lag pin, K1, K2, K3
    rows.append(row(None, f"pull at proof speed {rpm:.0f} rpm", "CAD masses in the build materials: lag pin " + f"{Flag_c:.0f} N, K1-K3 " + " / ".join(f"{f:.0f}" for f in Fc) +
                    f" N (outboard {' / '.join(f'{m * 1e3:.2f}' for m in Mc)} g); design file knuckle_loads(): {Fd[0]} N, {' / '.join(str(f) for f in Fd[1:])} N. Stresses use the larger.",
                    cad=dict(lag=Flag_c, K=Fc, m_out_g=[m * 1e3 for m in Mc], rc_mm=[r * 1e3 for r in RC]), design=Fd))
    rows.append(row(None, "allowables at proof speed", "; ".join(f"{v['name']}: yield {v['yld']:g} / {v['sf']} = {v['yld'] / v['sf']:.0f} MPa bearing and tension, {0.577 * v['yld'] / v['sf']:.0f} shear"
                    for k, v in MATERIAL.items() if "yld" in v) + f". THIN = margin (allowable / stress) under {CRIT['thin']}", allowables={k: dict(bearing=allow(k, "bearing"), shear=allow(k, "shear")) for k, v in MATERIAL.items() if "yld" in v}))
    # section sizes measured on the solids where the load path is a solid feature
    g = P["root_grip"]; RL = H.R_LAG; OD, ID = H.LAG_TUBE
    eye = g ^ cube([RL - 4, -4, -50], [RL + 4, 4, 50]); t_eye = bb(eye)[5] - bb(eye)[2]
    # the pull bears on the inboard side of the bore: the tail behind it shears out on two planes 40 deg off the centre line
    y40 = OD / 2 * np.sin(np.radians(40.0)); x40 = RL - OD / 2 * np.cos(np.radians(40.0))
    a_tail = min(float((g ^ cube([-50, sy * y40 - 0.05, -50], [x40, sy * y40 + 0.05, 50])).volume()) / 0.1 / t_eye for sy in (-1, 1))
    c_tail = float((g ^ cube([-50, -0.05, -50], [RL - OD / 2 - 0.04, 0.05, 50])).volume()) / 0.1 / t_eye                         # net tail on the centre line (cord eye taken off)
    wid = g ^ cube([RL - 0.05, -50, -50], [RL + 0.05, 50, 50]); net_eye = float(wid.volume()) / 0.1                            # net section across the eye
    plates = {}
    for n in ("hub_lower", "hub_upper"):
        p = app(P[n], T(rotz(-H.FINGER_AZ[0]))); s = p ^ cube([RL + OD / 2 + 0.05, -0.05, -1e3], [RL + 60, 0.05, 1e3]); b = bb(s)
        plates[n] = dict(t=b[5] - b[2], lig=b[3] - (RL + OD / 2))
    tp = min(v["t"] for v in plates.values()); lig = min(v["lig"] for v in plates.values())
    chk = []                                          # (name, material, kind, stress with CAD load, stress with design load)

    def add(name, mat, kind, fc, fd, area): chk.append((name, mat, kind, fc / area, fd / area))
    Fl = (Flag_c, Fd[0])
    add("lag tube shear (double)", "stainless", "shear", *Fl, 2 * np.pi * (OD ** 2 - ID ** 2) / 4)
    add(f"grip eye bearing on the tube ({t_eye:.1f} thick)", "alsi", "bearing", *Fl, OD * t_eye)
    add("grip eye net section", "alsi", "tension", *Fl, net_eye)
    add(f"grip eye tail shear-out (2 x {a_tail:.1f} mm planes; {c_tail:.1f} mm net on the centre line)", "alsi", "shear", *Fl, 2 * a_tail * t_eye)
    add(f"hub plate bearing ({tp:.1f} thick, two plates)", "alsi", "bearing", *Fl, 2 * OD * tp)
    add(f"hub plate shear-out ({lig:.1f} mm ligament)", "alsi", "shear", *Fl, 2 * 2 * tp * lig)
    for j in range(3):
        F2 = (Fc[j] / 2, Fd[j + 1] / 2); ring = H.BARREL[j] - H.BUSH_OD[j]; cm = "alsi" if j == 0 else "pa12"; cn = "root grip" if j == 0 else f"phalanx {j}"
        add(f"K{j + 1} cheek bearing ({cn})", cm, "bearing", *F2, H.BUSH_OD[j] * H.CHEEK[j])
        add(f"K{j + 1} cheek ring net section ({cn})", cm, "tension", *F2, ring * H.CHEEK[j])
        add(f"K{j + 1} lug bearing (phalanx {j + 1})", "pa12", "bearing", *F2, H.BUSH_OD[j] * H.LUG[j])
        add(f"K{j + 1} lug ring net section (phalanx {j + 1})", "pa12", "tension", *F2, ring * H.LUG[j])
        add(f"K{j + 1} pin shear (dia {H.PIN_D[j]:g})", "pin", "shear", *F2, np.pi * H.PIN_D[j] ** 2 / 4)
        add(f"K{j + 1} pin on bushing ({bl[j]:g} long)", "brass", "bearing", *F2, H.PIN_D[j] * bl[j])
    thin = []
    for name, mat, kind, sc, sd in chk:
        s = max(sc, sd); al = allow(mat, kind); mar = al / s
        st = False if mar < 1.0 else ("THIN" if mar < CRIT["thin"] else True)
        if st is not True: thin.append(name)
        rows.append(row(st, name, f"{s:6.1f} MPa (CAD {sc:.1f}, design file {sd:.1f}) vs {al:.0f} allowable ({MATERIAL[mat]['name']}, {kind}): margin {mar:.2f}; yield / stress {MATERIAL[mat]['yld'] * (0.577 if kind == 'shear' else 1) / s:.2f}",
                        stress=s, stress_cad=sc, stress_design=sd, allowable=al, margin=mar, material=mat, kind=kind))
    # flight lock: preconed stop seat, centrifugal moment / thrust moment (same at any speed)
    for j in range(3):
        rk = H.KN[j]; ld = kl[j + 1].get("lock_ratio"); wm2 = (w / CRIT["proof"]) ** 2
        S = sum(mr * (mr / m - rk * 1e-3) for m, mr in ob[j + 1:]) + sum(hw[i] * 1e-3 * H.KN[i] * 1e-3 * (H.KN[i] - rk) * 1e-3 for i in range(j, 3))   # sum m r (r - rk)
        lc = np.radians(H.PRECONE) * S * wm2 / max(H.thrust_moment(rk), 1e-9)
        lo = min(lc, ld) if ld is not None else lc
        rows.append(row(False if lo <= 1.0 else ("THIN" if lo < 1.5 else True), f"K{j + 1} flight lock ratio", f"{lc:.2f} with the CAD masses" + (f", {ld:.2f} in the design file" if ld is not None else "") + " (need > 1)", cad=lc, design=ld))
    return rows


# ------------------------------------------------------------------ 7 drive forces
def spring_table(D):
    """Return-spring torque (N m) straight and at full fold per knuckle, from the design's spring module if there is one."""
    H, HC = D.H, D.HC
    for mod in D.springs:
        try:
            if hasattr(mod, "spring_table"):
                t = mod.spring_table(); return [(float(r["tau0_Nm"]), float(r["tau_max_Nm"])) for r in t], f"{mod.__name__}.spring_table()"
            if hasattr(mod, "pick_ring"):
                out = []
                for j in range(3): cur = mod.pick_ring(j)[3]; out.append((float(cur[0][1]), float(max(c[1] for c in cur))))
                return out, f"{mod.__name__}.pick_ring()"
            if hasattr(mod, "oring"):
                out = []
                for j in range(3): r = mod.oring(j); out.append((float(r["tau0_Nm"]), float(r["tau_max_Nm"])))
                return out, f"{mod.__name__}.oring()"
        except Exception as e:
            print(f"  (spring values from {mod.__name__} failed: {e})", file=sys.stderr)
    pre = [getattr(HC, f"EXT_K{j + 1}", None) for j in range(3)]
    if all(p is not None for p in pre): return [(float(p), float(p)) for p in pre], "hand3_hubc preloads only (no spring curve in the design)"
    return None, "no spring data"


def t7_drive(D, o):
    H, HC = D.H, D.HC; rows = []; L = list(getattr(HC, "LEVER", H.LEVER)); sz = HC.sizing()
    Tp = H.joint_torques(H.F_TIP_PEAK); Th = H.joint_torques(H.F_TIP_HOLD); need_m = CRIT["stall_margin"]
    ringk = dict(base=[0], curl=[1, 2]); spr, src = spring_table(D)
    for nm, s in sz.items():
        ks = ringk.get(nm)
        Fp = max(Tp[k] / (L[k] * 1e-3) for k in ks) if ks else s["F_peak_need"]
        Fh = max(Th[k] / (L[k] * 1e-3) for k in ks) if ks else None
        Fs, Fr = s["F_stall_finger"], s["F_rated_finger"]
        rows.append(row(Fs / Fp >= need_m, f"{nm} ring: stall / need", f"{Fs:.1f} N per finger at stall / {Fp:.1f} N for {H.F_TIP_PEAK:g} N at the fingertip = {Fs / Fp:.2f} (need >= {need_m})" +
                        (f"; design says {s['F_peak_need']} N" if abs(s.get("F_peak_need", Fp) - Fp) > 0.2 else ""), F_stall=Fs, F_need=Fp, margin=Fs / Fp))
        if spr and ks:                                # the same margin with the return springs taken off the cord torque (worst knuckle of the ring)
            net = min((Fs * L[k] * 1e-3 - spr[k][1]) / Tp[k] for k in ks)
            rows.append(row(None, f"{nm} ring: stall / need, springs off", f"{net:.2f} at full fold ({src})", margin=net))
        if Fh is not None:
            rows.append(row(Fr >= Fh, f"{nm} ring: rated >= hold", f"{Fr:.1f} N rated / {Fh:.1f} N for {H.F_TIP_HOLD:g} N held = {Fr / Fh:.2f}", F_rated=Fr, F_hold=Fh, margin=Fr / Fh))
        deg = s.get("spool_deg"); own = None
        if hasattr(HC, "SPOOL_R") and "travel" in s: own = float(np.degrees(getattr(HC, "TRAVEL_B" if nm == "base" else "TRAVEL_C", s["travel"]) / HC.SPOOL_R))
        deg = max(x for x in (deg, own) if x is not None)
        rows.append(row(deg <= CRIT["spool_deg"], f"{nm} ring: spool angle", f"{deg:.0f} deg for {s.get('travel', '?')} mm of stroke (limit {CRIT['spool_deg']:g})", spool_deg=deg))
    try:                                              # the design's own force figures against its servo data
        Fs = HC.SERVO["stall"] * HC.ETA / (HC.SPOOL_R * 1e-3) / len(H.FINGER_AZ)
        dev = max(abs(s["F_stall_finger"] - Fs) for s in sz.values())
        rows.append(row(dev < 0.02 * Fs, "sizing() against the servo data", f"{HC.SERVO['name']}: {HC.SERVO['stall']} N m stall x efficiency {HC.ETA} on a r {HC.SPOOL_R} mm spool / {len(H.FINGER_AZ)} fingers = {Fs:.1f} N (sizing() differs by {dev:.2f} N)", F=Fs))
    except Exception:
        pass
    if spr:
        for nm, ks in ringk.items():
            if nm not in sz: continue
            for k in ks:
                Tr = sz[nm]["F_rated_finger"] * L[k] * 1e-3; fr = spr[k][1] / Tr
                rows.append(row(fr <= CRIT["spring_frac"], f"K{k + 1} return spring at full fold", f"{spr[k][1] * 1e3:.1f} mN m = {100 * fr:.0f} % of the rated cord torque {Tr * 1e3:.0f} mN m (limit {100 * CRIT['spring_frac']:.0f} %); straight {spr[k][0] * 1e3:.1f} mN m [{src}]",
                                tau_full=spr[k][1], tau0=spr[k][0], frac=fr))
        # staging the hub C drive relies on (info): spread before K1 on the base cord, K2 before K3 on the curl cord
        try:
            t_lag = HC.LAG_SPRING / (HC.E_LAG * 1e-3); t = [spr[k][0] / (L[k] * 1e-3) for k in range(3)]
            want = [getattr(HC, f"EXT_K{k + 1}") for k in range(3)]
            rows.append(row(None, "staging with these springs", f"cord tension to start: spread {t_lag:.1f} N, K1 {t[0]:.1f} N ({'spread first: ok' if t_lag < t[0] else 'K1 FOLDS BEFORE THE SPREAD'}); "
                            f"K2 {t[1]:.1f} N, K3 {t[2]:.1f} N ({'K2 first: ok' if t[1] < t[2] else 'K3 CURLS BEFORE K2'}); hand3_hubc wants preloads {want} N m, the springs give {[round(s[0], 4) for s in spr]}",
                            start_N=dict(spread=t_lag, K1=t[0], K2=t[1], K3=t[2]), staged=bool(t_lag < t[0] and t[1] < t[2])))
        except Exception:
            pass
    else:
        rows.append(row(None, "return springs", src))
    return rows


# ------------------------------------------------------------------ 8 mass and centre of mass
def t8_mass(D, o):
    H, C, HC = D.H, D.C, D.HC; rows = []; a = HC.assembly(); items = []; assumed = []
    servo_m = HC.SERVO["m"]; mot = [n for n in a if n.startswith("hw_motor")]; vmot = sum(float(a[n][0].volume()) for n in mot) or 1.0
    for n, (m, r) in a.items():
        if m.is_empty() or m.volume() <= 0: assumed.append(n + " (empty solid, 0 g)"); continue
        t = tmesh(m); v = float(t.volume); c = np.asarray(t.center_mass, float)
        if n.startswith("hw_servo") and "spool" not in n: g, cat = servo_m, "servos"
        elif n.startswith("hw_motor"): g, cat = H.MOTOR["m"] * v / vmot, "motor"
        elif n.startswith("hw_") and "spool" in n: g, cat = v * MATERIAL["cf_resin"]["rho"] * 1e-3, "spools"
        elif n.startswith("hw_rod"):                  # rod material from the hub module (ROD_MATERIAL), solid steel if it does not say
            rm = getattr(HC, "ROD_MATERIAL", "steel"); rm = rm if rm in MATERIAL else "steel"
            g, cat = v * MATERIAL[rm]["rho"] * 1e-3, f"guide rods ({MATERIAL[rm]['name']})"
        elif n.startswith("hw_"): g, cat = v * MATERIAL["steel"]["rho"] * 1e-3, "other hardware"; assumed.append(n)
        else:
            mat = next((v_ for k, v_ in PREFIX_MAT if n.startswith(k)), None)
            if mat is None:
                lab = D.HLAB.get(n) or getattr(C, "MAT", {}).get(n); mat = LABEL.get(lab)
                if mat is None: mat = "pacf"; assumed.append(n)
            g = v * MATERIAL[mat]["rho"] * 1e-3
            cat = "fingers" if is_finger(n) else ("hub plates + lag tubes" if n.startswith(("hub_", "tube")) else ("heel" if n == "heel" else ("rings + cage" if r else ("frame" if n == "frame" else "yokes"))))
        items.append((cat, g, c))
    hw = knuckle_hw(D)
    for k in range(len(H.FINGER_AZ)):
        Fr = C.finger_frames(k)
        for j in range(3): items.append(("pins + bushings", hw[j], (Fr[j + 1] @ np.array([H.KN[j], 0, 0, 1.0]))[:3]))
    al = dict(ALLOWANCE)
    try:
        jm = json.load(open(os.path.join(D.folder, "hand3_hubc.json")))["mass"]; al.update({k: float(jm[k]) for k in al if k in jm})
    except Exception:
        pass
    zb = H.Z["blade"]; fz = bb(a["frame"][0]) if "frame" in a else (0, 0, 0, 0, 0, H.Z["pack1"])
    where = dict(prop_nut=H.Z["shaft_tip"], screws=(fz[2] + fz[5]) / 2, cords_links_springs=zb, wiring_hall=(fz[2] + fz[5]) / 2, arm_collar=0.0)
    for k, g in al.items(): items.append((f"allowance: {k}", g, np.array([0.0, 0.0, where.get(k, zb)])))
    cats = {}
    for cat, g, c in items: cats[cat] = cats.get(cat, 0.0) + g
    tot = sum(cats.values()); com = sum(g * np.asarray(c) for _, g, c in items) / tot
    rows.append(row(tot <= CRIT["mass_max"], f"mass <= {CRIT['mass_max']:g} g", f"{tot:.1f} g ({CRIT['mass_max'] - tot:+.1f} to the limit): " + ", ".join(f"{k} {v:.1f}" for k, v in cats.items()) +
                    " (phalanges PA12, grips and plates AlSi10Mg, drive parts as labelled in hand3_hubc; rods: " + getattr(HC, "ROD_MATERIAL", "solid steel (not stated)") + ")", total=tot, by_group=cats))
    rows.append(row(None, "centre of mass", f"z {com[2]:.1f} mm from the spigot face, x {com[0]:+.1f}, y {com[1]:+.1f} mm off the rotor axis (flight pose)" +
                    (f"; material assumed for {assumed}" if assumed else ""), com=list(com)))
    try:
        jm = json.load(open(os.path.join(D.folder, "hand3_hubc.json"))); rows.append(row(None, "design's own table (hand3_hubc.json)", f"{jm['mass']['total']} g, COM {jm['com_from_spigot']} mm (PA-CF phalanges, no pins or bushings, rods + spools + screws 14 g)"))
    except Exception:
        pass
    return rows


# ------------------------------------------------------------------ 9 knuckle frontal area
def frontal(D, extra=None):
    """Area seen along the chord (chain y) beyond the clean airfoil, in a +-12 mm slab round each knuckle (hand3_cad_checks.py, check 9)."""
    import manifold3d as mf
    H, C, F = D.H, D.C, D.F; P = D.CP; foil = getattr(C, "foil", None) or F.foil; loft = getattr(C, "loft", None) or F.loft
    clean = loft(np.linspace(H.KN[0] - 12, H.R_TIP, 12), foil); view = T(rotx(90.0))
    chain = app(P["root_grip"], T(rotx(-H.PITCH)))
    for j in (1, 2, 3): chain = chain + P[f"phalanx{j}"] + P[f"pad{j}"]
    if extra is not None: chain = chain + extra
    fa = []
    for j in range(3):
        slab = cube([H.KN[j] - 12, -30, -30], [H.KN[j] + 12, 30, 30])
        fa.append(float(app((chain + clean) ^ slab, view).project().area() - app(clean ^ slab, view).project().area()))
    return fa


def t9_frontal(D, o):
    H = D.H; rows = []; fa = frontal(D); ref = CRIT["frontal_ref"]; rr = CRIT["frontal_ref_r"]
    base = sum(a * r * r for a, r in zip(ref, rr)); ratio = sum(a * r * r for a, r in zip(fa, H.KN)) / base
    rows.append(row(ratio <= 1 + CRIT["frontal_over"], "knuckle frontal area beyond the airfoil", "K1-K3 " + " / ".join(f"{a:.1f}" for a in fa) + " mm2 (rev D " + " / ".join(f"{a:g}" for a in ref) +
                    f"); r^2-weighted sum {100 * (ratio - 1):+.1f} % vs rev D (limit +{100 * CRIT['frontal_over']:.0f} %); per knuckle " + " / ".join(f"{100 * (a / b - 1):+.0f} %" for a, b in zip(fa, ref)), area=fa, ratio=ratio))
    for mod in D.springs:                             # spring hardware drawn as solids but not part of hand3_cad.parts(): shown for context
        if not hasattr(mod, "peg"): continue
        try:
            ex = None
            for j in range(3):
                for sd in ("p", "d"): q = mod.peg(j, sd); ex = q if ex is None else ex + q
            fp = frontal(D, ex); r2 = sum(a * r * r for a, r in zip(fp, H.KN)) / base
            rows.append(row(None, f"with the spring pegs of {mod.__name__}.py", " / ".join(f"{a:.1f}" for a in fp) + f" mm2: {100 * (r2 - 1):+.1f} % vs rev D (not in the verdict: the reference has no spring hardware)", area=fp, ratio=r2))
        except Exception:
            pass
    for fn in sorted(glob.glob(os.path.join(D.folder, "hand3_ext*.json"))):          # spring strands are not solids: add what the spring study reports
        try:
            kn = json.load(open(fn))["knuckles"]; ex = [float(k["frontal_mm2"]) for k in kn]
            r2 = sum((a + e) * r * r for a, e, r in zip(fa, ex, H.KN)) / base
            rows.append(row(None, f"with the spring strands of {os.path.basename(fn)}", "+ " + " / ".join(f"{e:g}" for e in ex) + f" mm2: {100 * (r2 - 1):+.1f} % vs rev D (not in the verdict: the reference is solids only)", extra=ex, ratio=r2))
        except Exception:
            pass
    return rows


TESTS = {1: ("parts", t1_parts), 2: ("finger fold", t2_fold), 3: ("spread and folded poses", t3_spread), 4: ("flight, full turn", t4_flight), 5: ("hub C states", t5_states),
         6: ("loads at proof speed", t6_loads), 7: ("drive forces", t7_drive), 8: ("mass and COM", t8_mass), 9: ("knuckle frontal area", t9_frontal)}


def run_one(folder, num, opts):
    t0 = time.time(); c0 = time.process_time()
    try:
        D = load(folder); rows = TESTS[num][1](D, opts)
    except Exception:
        rows = [row(False, "test crashed", traceback.format_exc().strip().splitlines()[-1], trace=traceback.format_exc())]
    return dict(num=num, title=TESTS[num][0], rows=rows, secs=round(time.time() - t0, 2), cpu=round(time.process_time() - c0, 2),
                status="FAIL" if any(r["status"] == "FAIL" for r in rows) else ("THIN" if any(r["status"] == "THIN" for r in rows) else "PASS"))


def main():
    ap = argparse.ArgumentParser(description="hand3 geometry + loads tests")
    ap.add_argument("design", nargs="?", default=os.path.join(HERE, "..", "hand3c"))
    ap.add_argument("--only", default="", help="comma list of test numbers")
    ap.add_argument("--jobs", type=int, default=min(4, os.cpu_count() or 1))
    ap.add_argument("--json", default=os.path.join(HERE, "hand3_tests.json"))
    ap.add_argument("--tol", type=float, default=CRIT["tol_mm3"], help="overlap volume that counts, mm3")
    ap.add_argument("--grasp", default=",".join(f"{x:g}" for x in CRIT["grasp"]), help="grasp fold K1,K2,K3 in deg")
    ap.add_argument("--spin-step", type=float, default=5.0, help="largest coarse step of the flight turn, deg")
    ap.add_argument("-q", "--quiet", action="store_true", help="only FAIL / THIN rows and the summary")
    o = ap.parse_args()
    folder = os.path.abspath(o.design); nums = [int(x) for x in o.only.split(",") if x] or sorted(TESTS)
    opts = dict(tol=o.tol, grasp=tuple(float(x) for x in o.grasp.split(",")), spin_step=o.spin_step)
    t0 = time.time(); res = {}
    print(f"hand3 tests on {folder}   (overlap tolerance {o.tol} mm3, {o.jobs} process{'es' if o.jobs > 1 else ''})")
    if o.jobs > 1 and len(nums) > 1:
        import multiprocessing as mp
        from concurrent.futures import ProcessPoolExecutor
        order = sorted(nums, key=lambda n: {4: 0, 3: 1, 2: 2, 5: 3}.get(n, 9))        # slow groups first
        with ProcessPoolExecutor(max_workers=o.jobs, mp_context=mp.get_context("spawn")) as ex:
            fut = {n: ex.submit(run_one, folder, n, opts) for n in order}
            for n in nums: res[n] = fut[n].result()
    else:
        for n in nums: res[n] = run_one(folder, n, opts)
    for n in nums:
        r = res[n]; print(f"\n[{n}] {r['title']}: {r['status']}   ({r['cpu']} s cpu, {r['secs']} s wall)")
        for x in r["rows"]:
            if o.quiet and x["status"] in ("PASS", "info"): continue
            print(f"   {x['status']:4s}  {x['name']}: {x['text']}")
    wall = time.time() - t0
    print("\nsummary")
    for n in nums:
        r = res[n]; bad = [x["name"] for x in r["rows"] if x["status"] == "FAIL"]; thin = [x["name"] for x in r["rows"] if x["status"] == "THIN"]
        print(f"   {n} {r['title']:26s} {r['status']:4s}" + (f"  FAIL: {'; '.join(bad)}" if bad else "") + (f"  THIN: {'; '.join(thin)}" if thin else ""))
    nfail = sum(x["status"] == "FAIL" for r in res.values() for x in r["rows"])
    print(f"{'FAIL' if nfail else 'PASS'}: {nfail} failing rows in {sum(r['status'] == 'FAIL' for r in res.values())} of {len(nums)} tests; {wall:.1f} s wall, {sum(r['cpu'] for r in res.values()):.1f} s cpu in the tests")
    files = {os.path.basename(f): hashlib.sha1(open(f, "rb").read()).hexdigest()[:12] for f in sorted(glob.glob(os.path.join(folder, "hand3_*.py")))}
    out = dict(design=folder, files=files, criteria={k: v for k, v in CRIT.items()}, materials=MATERIAL, tol_mm3=o.tol, grasp=opts["grasp"], wall_s=round(wall, 1),
               status="FAIL" if nfail else "PASS", tests={str(n): res[n] for n in nums})
    json.dump(out, open(o.json, "w"), indent=1, default=lambda x: x.tolist() if hasattr(x, "tolist") else float(x))
    print(f"-> {o.json}")
    sys.exit(1 if nfail else 0)


if __name__ == "__main__":
    main()
