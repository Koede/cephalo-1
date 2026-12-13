"""leg_cad s1: shared geometry library for the one-leg CAD mock of the claw tetrapod.
Frame (mm, +z up).  LOCAL leg frame: u = horizontal distance from the robot axis along the leg's radial plane (= the lune bisector), t = tangential (pin axes run along t), z up.
World frame = local rotated about z by 45 deg (leg 0); leg k = local rotated by 45+90k.  Ball centre at the origin, R = 150, fixed dome above z = 0, four lunes (octants) below.
Provenance: [repo] STS3215 45.2 x 24.7 x 35 mm, 55 g (cephalo0/arms/actuators.json); [CAD] manifold3d solids; everything else tagged [assumed] where it is a planning choice.
Writes nothing by itself outside leg_cad/."""
import os, sys, math, json
sys.dont_write_bytecode = True
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
import numpy as np
import manifold3d as mf

ROOT = "/home/user/cephalo-1/cephalo0/claws/leg_cad"
RES, FIG, STL = ROOT + "/results", ROOT + "/figures", ROOT + "/stl"
for d in (RES, FIG, STL): os.makedirs(d, exist_ok=True)

R, WALL, NSEG = 150.0, 2.0, 96                     # ball radius [repo]; shell wall 2 mm [assumed, skeptic note]; sphere facets
SERVO = dict(L=45.2, W=24.7, H=35.0, horn_off=11.0, horn_d=20.0, horn_t=3.0)   # L,W,H,mass [repo]; horn axis 11 mm from one end, horn disc 20 x 3 [assumed]
PIN_D, BORE_D = 4.0, 4.2                           # pins: 4 mm shoulder screw (M3 thread) + M3 nyloc nut [assumed standard]; bores 4.2 = 0.1 mm radial clearance [assumed]
DP = dict(L1=90.0, L2=50.0, th1=15.0, ph2=80.0)    # design point of record
GEO = dict(P0=(128.0, 0.0), a_c=15.0, z_pin=-9.0)  # shoulder pin moved 22 mm inboard of the rim (record: 150): the 3-D rim curvature (servo body 47 mm to one side of the radial plane) forces it; wrist pin 9 mm below the claw top plane (record: 0)
GEO_CH = dict(GEO, a_c=20.0, z_pin=-11.5)                          # chain variant needs the wrist pin 5 mm further outboard (own-claw collision of the 9T sprocket is zero from a_c = 19)
# tangential layers (t, mm).  Servo bodies sit on the negative side of the link plate, horn + link 2 + bars on the positive side.   [assumed layout]
LY = dict(body=(-52.0, -17.0), link1=(-16.5, -11.5), horn=(-11.5, -8.5), link2=(-8.5, -5.5), barA=(-5.5, -1.5), plate=(-1.5, 2.5), barB=(2.5, 6.5),
          stage2=(-5.5, 3.5), stage1=(3.5, 12.5))
LY_CH = dict(body=(-42.5, -7.5), link1=(-7.0, -2.0), horn=(-2.0, 1.0), link2=(1.0, 4.0), stage2=(4.0, 7.2), stage1=(7.2, 10.4), lug=(10.4, 14.4))   # chain layout: 3.2 mm sprockets, tighter stack [assumed]
RHO = dict(petg=1.27e-3, steel=7.85e-3, alu=2.70e-3, rubber=1.1e-3)    # g/mm3  [assumed]


def sphere(r, n=NSEG): return mf.Manifold.sphere(r, n)
def box(x0, x1, y0, y1, z0, z1): return mf.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])
def vol(m): return 0.0 if (m is None or m.is_empty()) else float(m.volume())
def union(ms):
    ms = [m for m in ms if m is not None and not m.is_empty()]
    return mf.Manifold.batch_boolean(ms, mf.OpType.Add) if ms else None
def inter(a, b):
    if a is None or b is None: return 0.0
    return vol(a ^ b)
def rotz(m, deg): return m.rotate([0, 0, deg])


def cyl_t(c, t0, t1, r, seg=36):
    """cylinder with its axis along t, centre at (u,z) = c, from t0 to t1."""
    return mf.Manifold.cylinder(t1 - t0, r, r, seg).rotate([-90, 0, 0]).translate([c[0], t0, c[1]])


def stadium(p, q, w, t0, t1):
    return mf.Manifold.batch_hull([cyl_t(p, t0, t1, w / 2), cyl_t(q, t0, t1, w / 2)])


def plate_star(c, tips, w, t0, t1):
    return union([stadium(c, q, w, t0, t1) for q in tips])


def bore(m, c, r=BORE_D / 2, t0=-60, t1=60): return m - cyl_t(c, t0, t1, r)


def servo_box(H, d, t0, t1, margin=0.0):
    """STS3215 body: horn axis at H=(u,z); long axis along unit vector d (pointing from the horn end to the far end); t-range [t0,t1]."""
    s = SERVO
    b = box(-s["horn_off"] - margin, s["L"] - s["horn_off"] + margin, t0 - margin, t1 + margin, -s["W"] / 2 - margin, s["W"] / 2 + margin)
    ang = math.degrees(math.atan2(d[1], d[0]))
    return b.rotate([0, -ang, 0]).translate([H[0], 0, H[1]])


def ik2(P0, A, L1, L2):
    P0 = np.asarray(P0, float); A = np.asarray(A, float); d = A - P0; D = float(np.linalg.norm(d))
    if D > L1 + L2 or D < abs(L1 - L2): return None
    a = (L1 ** 2 - L2 ** 2 + D ** 2) / (2 * D); h = math.sqrt(max(L1 ** 2 - a ** 2, 0.0)); ex = d / D; n = np.array([-ex[1], ex[0]])
    return P0 + a * ex + h * n          # elbow on the left of the chord (arch up when heading outward-down, belly down when folded)


def kin(t, geo=GEO, dp=DP):
    """pose on the polar pop-out path: the folded chain turns about the shoulder pin, the claw only translates.  t=0 closed, t=1 standing.  Returns dict (all local u,z)."""
    P0 = np.array(geo["P0"]); A0 = np.array([geo["a_c"], geo["z_pin"]]); L1, L2 = dp["L1"], dp["L2"]
    E_s = P0 + L1 * np.array([math.cos(math.radians(dp["th1"])), -math.sin(math.radians(dp["th1"]))])
    A_s = E_s + L2 * np.array([math.cos(math.radians(dp["ph2"])), -math.sin(math.radians(dp["ph2"]))])
    c0, cs = A0 - P0, A_s - P0
    h0, hs = math.degrees(math.atan2(c0[1], c0[0])) % 360, math.degrees(math.atan2(cs[1], cs[0])) % 360
    r0, rs = float(np.linalg.norm(c0)), float(np.linalg.norm(cs))
    h = h0 + t * (hs - h0); r = r0 + t * (rs - r0)
    A = P0 + r * np.array([math.cos(math.radians(h)), math.sin(math.radians(h))]); E = ik2(P0, A, L1, L2)
    h1 = math.degrees(math.atan2(*(E - P0)[::-1])) % 360; h2 = math.degrees(math.atan2(*(A - E)[::-1])) % 360
    return dict(t=t, P0=P0, E=E, A=A, h1=h1, h2=h2, du=float(A[0] - A0[0]), dz=float(A[1] - A0[1]), A0=A0, E_s=E_s, A_s=A_s)


# --------------------------------------------------------------------------------------------- claw (open-top hollow shell of one eighth) and dome piece
def claw_world(opt="c", geo=GEO, n=NSEG):
    """opt: a, b (GT2), bc (chain layout), c"""
    """lune 0 in WORLD frame (octant x,y>=0, z<=0): 2 mm skin + two flat meridian walls, open top, solid tip block (bottom 8 mm), rubber-cap seat, wrist attach block with a slot."""
    outer = sphere(R, n) ^ box(0, R, 0, R, -R, 0)
    inner = sphere(R - WALL, n) ^ box(WALL, R, WALL, R, -R, 0.5)
    shell = outer - inner
    tip = outer ^ box(-1, R, -1, R, -R, -R + 8.0)
    shell = shell + tip
    seat = mf.Manifold.cylinder(4.0, 14.0, 14.0, 48).translate([0, 0, -R - 0.5]) ^ box(0, 20, 0, 20, -R - 1, -R + 6)      # quarter cylinder seat for a 14 mm rubber cap [assumed]
    shell = shell - seat
    a_c, zp = geo["a_c"], geo["z_pin"]
    blk = box(a_c - 9, a_c + 9, -16, 16, zp - 9, zp + 5)                        # attach block (local frame), merged with the walls by intersecting with the lune
    blk_w = rotz(blk, 45.0) ^ outer
    shell = shell + blk_w
    t0, t1 = {"a": (-24.0, 24.0), "b": (-8.6, 13.0), "bc": (0.9, 7.3), "c": (-8.6, 7.0)}[opt]    # slot for the wrist stack
    slot = rotz(box(a_c - 10, a_c + 10, t0, t1, zp - 20, zp + 20), 45.0) ^ inner
    shell = shell - (rotz(box(a_c - 9.01, a_c + 9.01, t0, t1, zp - 20, zp + 20), 45.0))
    lugbore = rotz(cyl_t((a_c, zp), -30, 30, BORE_D / 2), 45.0)
    return shell - lugbore


def dome_world(n=NSEG):
    shell = (sphere(R, n) - sphere(R - WALL, n)) ^ box(-R, R, -R, R, 0, R)
    plate = sphere(R - WALL / 2, n) ^ box(-R, R, -R, R, 0, 2.0)
    return shell + plate


def claw_pos(m, du, dz, k=0):
    """claw k: world lune 0 translated out along its bisector by du and down by dz (dz negative = down), rotated to lune k"""
    b = np.array([math.cos(math.radians(45)), math.sin(math.radians(45))])
    return rotz(m.translate([du * b[0], du * b[1], dz]), 90.0 * k)


# --------------------------------------------------------------------------------------------- leg parts (local frame)
SB = (-52.0, -17.0)


def common_parts(k, geo=GEO, dp=DP, LY=LY):
    P0, E, A = k["P0"], k["E"], k["A"]
    d1 = (E - P0) / np.linalg.norm(E - P0); d2 = (A - E) / np.linalg.norm(A - E)
    p = {}
    p["S1_servo"] = servo_box(P0, (-1.0, 0.0), *LY["body"])
    p["S1_horn"] = cyl_t(P0, *LY["horn"], SERVO["horn_d"] / 2)
    p["link1"] = stadium(P0, E, 14.0, *LY["link1"])
    p["S2_servo"] = servo_box(E, -d1, *LY["body"])
    p["S2_horn"] = cyl_t(E, *LY["horn"], SERVO["horn_d"] / 2)
    p["link2"] = bore(bore(stadium(E, A, 12.0, *LY["link2"]), A), E)
    return p


def mech_parts(opt, k, geo=GEO, dp=DP, s=16.0, variant="gt2", LY=LY):
    """parts that belong to the orientation mechanism; returns (dict local-frame solids moving with the leg, dict fixed to the claw, dict fixed to the dome)."""
    P0, E, A = k["P0"], k["E"], k["A"]
    leg, claw, dome = {}, {}, {}
    if opt == "a":
        d2 = (A - E) / np.linalg.norm(A - E)
        claw["S3_servo"] = servo_box(A, -d2, -17.5, 17.5)         # wrist servo body centred on the radial plane (best case); body is on link 2 -> moves with the leg
        leg["S3_servo"] = claw.pop("S3_servo")
        leg["S3_horn"] = cyl_t(A, 17.5, 20.5, SERVO["horn_d"] / 2)
        claw["S3_claw_plate"] = bore(cyl_t(A, 20.5, 23.5, 9.0), A)
        claw["wrist_pin"] = cyl_t(A, 17.5, 26.0, PIN_D / 2)
    elif opt == "b":
        if variant == "gt2":
            r_p, r_od, r_fl, wfl, bt, bw = 12.73 / 2, 12.2 / 2, 8.0, 9.0, 1.4, 6.0      # GT2 20T: pitch dia 12.73, tooth OD 12.2, flange 16, 9 mm wide, belt 6 x 1.4 [assumed standard]
            st = 9.0
        else:
            r_p, r_od, r_fl, wfl, bt, bw = 18.57 / 2, 21.2 / 2, 10.6, 3.2, 3.3, 3.2      # ANSI 25 chain, 9T sprocket: pitch dia 18.57, OD 21.2 [assumed/recall], roller dia 3.3 [web]
            st = 3.2
        def loop(c0, c1, t0, t1):
            tm = 0.5 * (t0 + t1)
            pul = [bore(cyl_t(c, tm - wfl / 2, tm + wfl / 2, r_fl if variant == "gt2" else r_od), c) for c in (c0, c1)]
            band_o = mf.Manifold.batch_hull([cyl_t(c0, tm - bw / 2, tm + bw / 2, r_p + bt / 2), cyl_t(c1, tm - bw / 2, tm + bw / 2, r_p + bt / 2)])
            band_i = mf.Manifold.batch_hull([cyl_t(c0, tm - bw / 2 - 1, tm + bw / 2 + 1, r_p - bt / 2), cyl_t(c1, tm - bw / 2 - 1, tm + bw / 2 + 1, r_p - bt / 2)])
            return union(pul), band_o - band_i
        s1_t = LY["stage1"]; s2_t = LY["stage2"]
        p1, b1 = loop(P0, E, *s1_t); p2, b2 = loop(E, A, *s2_t)
        rr = r_fl if variant == "gt2" else r_od
        leg["belt1"] = b1; leg["pulley_E1"] = bore(cyl_t(E, *s1_t, rr), E); leg["pulley_E2"] = bore(cyl_t(E, *s2_t, rr), E); leg["belt2"] = b2
        claw["pulley_W"] = cyl_t(A, *s2_t, rr)                                         # fixed to the claw lug (no bore, clamped on the wrist pin)
        dome["pulley_S"] = cyl_t(P0, *s1_t, rr); dome["lug_S"] = cyl_t(P0, s1_t[1], s1_t[1] + 4, 5.0)
        claw["wrist_pin"] = cyl_t(A, LY["link2"][0] - 4, LY["lug"][1] if variant == "chain" else 12.5, PIN_D / 2); leg["elbow_stud"] = cyl_t(E, LY["horn"][1], s1_t[1] + 4, PIN_D / 2)
    elif opt == "c":
        sA1, sB1 = np.array([0.0, -s]), np.array([-s, 0.0])      # stage 1 offsets: down, inboard
        sA2, sB2 = np.array([s, 0.0]), np.array([0.0, -s])       # stage 2 offsets: outboard, down  (any pair 90 deg apart works, these fit the claw cavity)
        W = 10.0
        def bar(p, q, lay): return bore(bore(stadium(p, q, W, *lay), p, t0=lay[0] - 1, t1=lay[1] + 1), q, t0=lay[0] - 1, t1=lay[1] + 1)
        leg["bar_A1"] = bar(P0 + sA1, E + sA1, LY["barA"]); leg["bar_B1"] = bar(P0 + sB1, E + sB1, LY["barB"])
        leg["bar_A2"] = bar(E + sA2, A + sA2, LY["barA"]); leg["bar_B2"] = bar(E + sB2, A + sB2, LY["barB"])
        def pb(m, cs):
            for c in cs: m = bore(m, c, t0=-60, t1=60)
            return m
        ptA = [E + sA1, E + sA2]; ptB = [E + sB1, E + sB2]
        leg["elbow_plate"] = pb(plate_star(E, [E + sA1, E + sB1, E + sA2, E + sB2], 9.0, *LY["plate"]), [E] + ptA + ptB)
        dome["dome_lug_plate"] = pb(plate_star(P0, [P0 + sA1, P0 + sB1], 9.0, *LY["plate"]), [P0 + sA1, P0 + sB1])
        claw["wrist_plate"] = pb(plate_star(A, [A + sA2, A + sB2], 9.0, *LY["plate"]), [A + sA2, A + sB2, A])
        pins = []
        for (c, lay_) in ((P0 + sA1, LY["barA"]), (P0 + sB1, LY["barB"]), (E + sA1, LY["barA"]), (E + sB1, LY["barB"]), (E + sA2, LY["barA"]), (E + sB2, LY["barB"]), (A + sA2, LY["barA"]), (A + sB2, LY["barB"])):
            pins.append(cyl_t(c, lay_[0] - 1.0 if lay_ == LY["barA"] else LY["plate"][0], LY["plate"][1] if lay_ == LY["barA"] else lay_[1] + 3.0, PIN_D / 2))
        leg["bar_pins"] = union(pins)
        leg["elbow_stud"] = cyl_t(E, -8.5, 6.5, PIN_D / 2)
        claw["wrist_pin"] = cyl_t(A, -12.5, 12.5, PIN_D / 2)
    return leg, claw, dome


def leg_solids(opt, k, geo=GEO, dp=DP, variant="gt2", s=16.0):
    """dict name -> (solid local frame, group) with group in {'leg','claw','dome'} telling which body the part rides on"""
    ly = LY_CH if variant == "chain" else LY
    out = {n: (m, "leg") for n, m in common_parts(k, geo, dp, ly).items()}
    lg, cl, dm = mech_parts(opt, k, geo, dp, s, variant, ly)
    out.update({n: (m, "leg") for n, m in lg.items()}); out.update({n: (m, "claw") for n, m in cl.items()}); out.update({n: (m, "dome") for n, m in dm.items()})
    out["S1_servo"] = (out["S1_servo"][0], "dome"); out["S1_horn"] = (out["S1_horn"][0], "leg")
    return out


def to_world(m, leg=0): return rotz(m, 45.0 + 90.0 * leg)


def write_stl(m, path):
    me = m.to_mesh(); V = np.array(me.vert_properties)[:, :3].astype("<f4"); T = np.array(me.tri_verts).astype(int)
    tri = V[T]; nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); nl = np.linalg.norm(nrm, axis=1, keepdims=True); nrm = np.where(nl > 0, nrm / np.maximum(nl, 1e-12), 0).astype("<f4")
    rec = np.zeros(len(T), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]); rec["n"] = nrm; rec["v"] = tri
    with open(path, "wb") as f:
        f.write(b"cephalo claw leg_cad".ljust(80, b" ")); f.write(np.uint32(len(T)).tobytes()); f.write(rec.tobytes())


def save(name, obj):
    with open(f"{RES}/{name}.json", "w") as f: json.dump(obj, f, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))


if __name__ == "__main__":
    import time; t0 = time.time()
    k = kin(0.0); print("closed", {a: (np.round(b, 2).tolist() if hasattr(b, "__len__") else round(b, 2)) for a, b in k.items() if a in ("E", "A", "h1", "h2")})
    k1 = kin(1.0); print("stance", np.round(k1["E"], 2), np.round(k1["A"], 2), round(k1["h1"], 1), round(k1["h2"], 1), round(k1["du"], 2), round(k1["dz"], 2))
    for opt in "abc":
        sol = leg_solids(opt, k); print(opt, {n: round(vol(m[0]), 0) for n, m in sol.items()})
    cw = claw_world("c"); print("claw", vol(cw), "dome", vol(dome_world()), round(time.time() - t0, 1), "s")
