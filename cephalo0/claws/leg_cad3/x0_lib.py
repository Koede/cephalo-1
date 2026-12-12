"""leg_cad3 x0: shared library for the REAL-CHAIN-WIDTH redo of the Cephalo-3 leg (chain length 38 / 26 links kept from leg_cad2).
Imports leg_cad2/v0_lib.py (which imports leg_cad/s1_lib.py) READ-ONLY and writes only inside leg_cad3/.
What is new against leg_cad2: (1) the two chain layers are as wide as the real chain (parameter WC, mm over pin ends) and do not overlap in t; teeth are 2.8 mm wide
inside that width; (2) the whole stack is shifted in t by TC so that chain 2 is centred on the claw's own symmetry plane (the claw lune is a wedge, |t| <= u - 2.83 inside);
(3) own claw model with a wider attach block, a +t wall flange drive (three dowels) and no screw counterbore; (4) tensioner pads sized to the LOADED state (all slack on one strand);
(5) lock tab, fork housing and cam servo box as collision solids.   Tags: [CAD] manifold3d solids, [calc] arithmetic, [web] listings, [assumed] planning values."""
import os, sys, math, json
sys.dont_write_bytecode = True
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad2")
from v0_lib import *
import v0_lib

ROOT3 = "/home/user/cephalo-1/cephalo0/claws/leg_cad3"
RES3, FIG3 = ROOT3 + "/results", ROOT3 + "/figures"
for _d in (RES3, FIG3): os.makedirs(_d, exist_ok=True)
def save3(name, obj):
    with open(f"{RES3}/{name}.json", "w") as f: json.dump(obj, f, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))

# ------------------------------------------------------------------ chain / sprocket numbers
WC_OVER_PINS = 8.61      # mm, 0.339 in overall width of ANSI 25 chain [web: motion.com SKU 00151076 listing; one vendor, may mix pin length and overall width]
WC_PLATES = 6.22         # mm, over outer plates = inner width 3.18 + 4 x 0.76 plate [calc from web figures]
TOOTH = 2.8              # sprocket tooth width, mm (0.110 in) [recall; must be below the 3.18 mm inner width; the earlier CAD used 3.2 mm, which does not fit]
HUB_R = 6.0              # sprocket hub radius, inside the inner plate edge radius RP - PLATE_H/2 = 6.365 [calc]
FINAL = dict(WC=8.61, a_c=29.0, tc=9.0)     # chosen: chain 8.61 mm over pins, wrist pin 29 mm from the claw spine (was 20), stack shifted so the claw symmetry plane is at t = 0
GAP = 0.3                # t clearance between neighbouring layers [assumed]
THK = dict(link1=5.0, horn=3.0, link2=3.0, body=35.0, lug=4.0)

def layers(WC, tc=0.0, g=GAP):
    """tangential layers (t, mm).  Chain 2 is centred on t = tc; link 2, horn, link 1, servo bodies on the -t side; chain 1 and the lug on the +t side."""
    c2 = (tc - WC / 2, tc + WC / 2); l2 = (c2[0] - g - THK["link2"], c2[0] - g); horn = (l2[0] - THK["horn"], l2[0]); link1 = (horn[0] - THK["link1"], horn[0])
    body = (link1[0] - 0.5 - THK["body"], link1[0] - 0.5); c1 = (c2[1] + g, c2[1] + g + WC); lug = (c1[1], c1[1] + THK["lug"])
    return dict(body=body, link1=link1, horn=horn, link2=l2, stage2=c2, stage1=c1, lug=lug, WC=WC, tc=tc)

def mid(r): return 0.5 * (r[0] + r[1])
def tooth(r): return (mid(r) - TOOTH / 2, mid(r) + TOOTH / 2)

# ------------------------------------------------------------------ own claw (attach block, slot, flange drive)
W_BOLT_R, W_FLANGE_R, W_FLANGE_T = 7.0, 10.0, 3.0        # dowel circle radius, flange radius and thickness [design choice]
DOWEL_ANG = (270.0, 30.0, 150.0)                         # one dowel straight down, two at +30 / +150: none points at the block top
DOWEL_D = 2.0                                            # 2 mm steel dowel pins [assumed standard]

def claw3(geo, ly, ztop=10.0, tb=40.0, n=NSEG):
    """lune 0 in WORLD frame: 2 mm skin, flat walls, open top, tip block, rubber seat (as leg_cad), PLUS an attach block t in (-tb, tb), z in (zp-9, zp+ztop), u in a_c +/- 9,
    a slot between link 2 and the flange for the wrist stack, a 4.2 mm pin bore and three 2.0 mm dowel holes in the +t wall.  Returns (claw solid, dict of useful numbers)."""
    outer = sphere(R, n) ^ box(0, R, 0, R, -R, 0); inner = sphere(R - WALL, n) ^ box(WALL, R, WALL, R, -R, 0.5)
    shell = outer - inner; shell = shell + (outer ^ box(-1, R, -1, R, -R, -R + 8.0))
    seat = mf.Manifold.cylinder(4.0, 14.0, 14.0, 48).translate([0, 0, -R - 0.5]) ^ box(0, 20, 0, 20, -R - 1, -R + 6); shell = shell - seat
    a_c, zp = geo["a_c"], geo["z_pin"]
    blk = box(a_c - 9, a_c + 9, -tb, tb, zp - 13, zp + ztop); shell = shell + (rotz(blk, 45.0) ^ outer)
    s0, s1 = ly["link2"][0] - 0.3, ly["stage2"][1] + GAP + W_FLANGE_T + 0.2     # slot: link 2 + chain-2 layer + flange; the +t wall starts after the flange
    shell = shell - rotz(box(a_c - 9.01, a_c + 9.01, s0, s1, zp - 20, zp + 20), 45.0)
    shell = shell - rotz(cyl_t((a_c, zp), -30, 30, BORE_D / 2), 45.0)
    for ang in DOWEL_ANG:
        p = (a_c + W_BOLT_R * math.cos(math.radians(ang)), zp + W_BOLT_R * math.sin(math.radians(ang)))
        shell = shell - rotz(cyl_t(p, s1, s1 + 4.0, DOWEL_D / 2 + 0.05, 24), 45.0)      # blind holes, 4 mm deep (the wall is a wedge: t <= u)
    return shell, dict(slot_t=(s0, s1), wall_plus_t=(s1, tb), wall_minus_t=(-tb, s0))

# ------------------------------------------------------------------ parts
def shoe3(c0_, c1_, t0, t1, dA, dB, mg=0.0, pad_t=2.0, edge=None, plunger_len=10.0):
    """double-acting slipper in the strand frame (x along the span, z normal): guide block + two plungers carrying PETG pads; pad A at +edge+dA, pad B at -(edge+dB)"""
    e, n, C = strand_frame(c0_, c1_); M = 0.5 * (np.asarray(c0_) + np.asarray(c1_)); ang = math.degrees(math.atan2(e[1], e[0]))
    edge = (RP - PLATE_H / 2) if edge is None else edge; tm = 0.5 * (t0 + t1)
    parts = [ibox(-4, 4, t0, t1, -3.5, 3.5, mg)]
    for s, d in ((1, dA), (-1, dB)):
        y_out = edge + d; y_in = y_out - pad_t
        parts.append(ibox(-1.5, 1.5, tm - 1.5, tm + 1.5, min(s * 3.0, s * y_in), max(s * 3.0, s * y_in), mg))
        parts.append(ibox(-3.0, 3.0, t0, t1, min(s * y_in, s * y_out), max(s * y_in, s * y_out), mg))
    return union(parts).rotate([0, -ang, 0]).translate([M[0], 0, M[1]])

def bulge3(c0_, c1_, t0, t1, dA, dB, rad, mg=0.0):
    e, n, C = strand_frame(c0_, c1_); M = 0.5 * (np.asarray(c0_) + np.asarray(c1_)); out = []
    for s, d in ((1, dA), (-1, dB)):
        if d <= 0: continue
        pts = [np.asarray(c0_) + s * RP * n, M + s * (RP + d) * n, np.asarray(c1_) + s * RP * n]
        out.append(mf.Manifold.batch_hull([cyl_t(p, t0 - mg, t1 + mg, rad + mg) for p in pts]))
    return union(out) if out else None

def build3(k, dp, geo, ly, tens=None, mg=0.0, lock=None, s1dims=(SERVO["L"], SERVO["W"], SERVO["horn_off"]), s2dims=(SERVO["L"], SERVO["W"], SERVO["horn_off"])):
    """chosen leg, real chain width.  tens = dict(s1=(dA, dB), s2=(dA, dB)) bulge / pad deflections per side, or None.  lock = dict(alpha, rt) for the shoulder lock tab or None.
    Returns dict name -> (solid in the LOCAL leg frame, group in {dome, leg, claw})."""
    P0, E, A = k["P0"], k["E"], k["A"]; d1 = (E - P0) / np.linalg.norm(E - P0); WC = ly["WC"]
    c1, c2 = ly["stage1"], ly["stage2"]; p = {}
    p["S1_servo"] = (servo_box2(P0, (-1.0, 0.0), *ly["body"], s1dims, mg), "dome")
    p["S1_horn"] = (cyl_t(P0, ly["horn"][0] - mg, ly["horn"][1] + mg, SERVO["horn_d"] / 2 + mg), "leg")
    p["link1"] = (stadium(P0, E, 14.0 + 2 * mg, ly["link1"][0] - mg, ly["link1"][1] + mg), "leg")
    p["S2_servo"] = (servo_box2(E, -d1, *ly["body"], s2dims, mg), "leg")
    p["S2_horn"] = (cyl_t(E, ly["horn"][0] - mg, ly["horn"][1] + mg, SERVO["horn_d"] / 2 + mg), "leg")
    l2 = stadium(E, A, 12.0 + 2 * mg, ly["link2"][0] - mg, ly["link2"][1] + mg); p["link2"] = (bore(bore(l2, A), E) if mg == 0 else l2, "leg")
    p["chain1"] = (chain_band(P0, E, *c1, PLATE_H, mg), "leg"); p["chain2"] = (chain_band(E, A, *c2, PLATE_H, mg), "leg")
    # sprockets: teeth (r = R_OD, TOOTH wide, at the layer centre) + hub (r = HUB_R over the layer); E cluster = one spool over both layers
    def spr(c, r, mgx=mg):
        t0, t1 = tooth(r); return union([cyl_t(c, t0 - mgx, t1 + mgx, R_OD + mgx), cyl_t(c, r[0] - mgx, r[1] + mgx, HUB_R + mgx)])
    spool = union([spr(E, c2), spr(E, c1), cyl_t(E, c2[0] - mg, c1[1] + mg, HUB_R + mg)])
    p["spool_E"] = (spool - cyl_t(E, -80, 80, 2.1) if mg == 0 else spool, "leg")
    flange = cyl_t(A, c2[1] + GAP - mg, c2[1] + GAP + W_FLANGE_T + mg, W_FLANGE_R + mg)
    p["sprocket_W"] = (union([spr(A, c2), flange]) - (cyl_t(A, -80, 80, 2.05) if mg == 0 else mf.Manifold()), "claw")
    p["dowels"] = (union([cyl_t((A[0] + W_BOLT_R * math.cos(math.radians(a)), A[1] + W_BOLT_R * math.sin(math.radians(a))), c2[1] + GAP, c2[1] + GAP + W_FLANGE_T + 0.2 + 4.0, DOWEL_D / 2 + mg, 20) for a in DOWEL_ANG]), "claw")
    p["sprocket_S"] = (spr(P0, c1), "dome"); p["lug_S"] = (cyl_t(P0, c1[1] - mg, ly["lug"][1] + mg, 5.0 + mg), "dome")
    p["wrist_pin"] = (cyl_t(A, ly["link2"][0] - 4 - mg, c2[1] + GAP + W_FLANGE_T + 9.0 + mg, 2.0 + mg), "claw")
    p["elbow_stud"] = (cyl_t(E, ly["horn"][1] - mg, c1[1] + 4 + mg, 2.0 + mg), "leg")
    if tens:
        t1_ = (mid(c1) - 2.35, mid(c1) + 2.35); t2_ = (mid(c2) - 2.35, mid(c2) + 2.35)          # inner-plate zone: inner plates sit at +/- (1.59 .. 2.35) about the layer centre
        post1 = cyl_t(0.5 * (P0 + E), ly["link1"][1] - mg, t1_[0] + mg, 2.5 + mg); post2 = cyl_t(0.5 * (E + A), ly["link2"][1] - mg, t2_[0] + mg, 2.5 + mg)
        p["tens1"] = (union([shoe3(P0, E, *t1_, *tens["s1"], mg), post1]), "leg"); p["tens2"] = (union([shoe3(E, A, *t2_, *tens["s2"], mg), post2]), "leg")
        for nm, (c0_, c1__, lyr, dd) in (("bulge1", (P0, E, c1, tens["s1"])), ("bulge2", (E, A, c2, tens["s2"]))):
            b = bulge3(c0_, c1__, lyr[0], lyr[1], dd[0], dd[1], PLATE_H / 2, mg)
            if b is not None: p[nm] = (b, "leg")
    if lock is not None:
        p.update(lock_parts(k, ly, lock["which"], engaged=(k["t"] >= 0.999), theta_H=lock.get("theta_H", 100.0), gamma_E=lock.get("gamma_E", 270.0), mg=mg))
    return p

class Env3(Env):
    """closed-ball / pose environment of the real-width leg.  dome has the S1 pockets (and the lock fork housing, if lock is given); claw0 is claw3."""
    def __init__(self, dp, geo, ly, tens=None, mg=0.0, lock=None, ztop=10.0, label="", housing=None):
        self.dp, self.geo, self.ly, self.tens, self.mg, self.lock, self.label = dp, geo, ly, tens, mg, lock, label
        self.tb = PLATE_H; self.s1dims = (SERVO["L"], SERVO["W"], SERVO["horn_off"]); self.s2dims = self.s1dims
        self.claw0, self.claw_info = claw3(geo, ly, ztop=ztop); self.k0 = kin(0.0, geo, dp)
        d = dome_world()
        for leg in range(4): d = d - to_world(servo_box2(self.k0["P0"], (-1.0, 0.0), *ly["body"], self.s1dims, 1.0), leg)
        self.dome = d; self.ball = sphere(R, NSEG)
        self.housing = housing
    def sol(self, t, tens="env"):
        k = kin(t, self.geo, self.dp); return k, build3(k, self.dp, self.geo, self.ly, self.tens if tens == "env" else tens, self.mg, self.lock, self.s1dims, self.s2dims)

def internal_overlaps(sol, pairs=None, leg=0):
    """overlap volumes between named leg parts in the LOCAL frame (designed contacts excluded by the caller via pairs)"""
    W = {n: m for n, (m, g) in sol.items()}; out = {}
    names = list(W)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if pairs is not None and (a, b) not in pairs and (b, a) not in pairs: continue
            v = vol(W[a] ^ W[b])
            if v > 0.3: out[f"{a} x {b}"] = round(v, 1)
    return out

# pairs that are designed contact (chain on its own sprockets, pins through bores, shoes on their own strands, post on link) -> excluded from the 'unwanted overlap' report
DESIGNED = {("chain1", "spool_E"), ("chain1", "sprocket_S"), ("chain2", "spool_E"), ("chain2", "sprocket_W"), ("chain1", "tens1"), ("chain2", "tens2"), ("chain1", "bulge1"), ("chain2", "bulge2"),
            ("bulge1", "spool_E"), ("bulge1", "sprocket_S"), ("bulge2", "spool_E"), ("bulge2", "sprocket_W"), ("bulge1", "tens1"), ("bulge2", "tens2"), ("link1", "tens1"), ("link2", "tens2"), ("link1", "elbow_stud"), ("link2", "elbow_stud"),
            ("link1", "S1_servo"), ("link1", "S2_servo"), ("link1", "S1_horn"), ("link1", "S2_horn"), ("link2", "S2_horn"), ("S2_servo", "S2_horn"), ("S1_servo", "S1_horn"), ("link2", "wrist_pin"), ("elbow_stud", "spool_E"), ("elbow_stud", "S2_horn"),
            ("wrist_pin", "sprocket_W"), ("dowels", "sprocket_W"), ("lug_S", "sprocket_S"), ("S1_horn", "S1_servo"), ("tens1", "bulge1"), ("tens2", "bulge2"), ("wrist_pin", "dowels"), ("S2_horn", "spool_E"), ("S2_servo", "link2"),
            ("lock_pin_shoulder", "S1_horn"), ("lock_pin_elbow", "S2_horn"), ("lock_pin_shoulder", "lock_housing_shoulder"), ("lock_pin_elbow", "lock_housing_elbow"), ("lock_housing_shoulder", "lock_servo_shoulder"), ("lock_housing_elbow", "lock_servo_elbow"), ("lock_pin_shoulder", "lock_servo_shoulder"), ("lock_pin_elbow", "lock_servo_elbow")}

if __name__ == "__main__":
    import time; t0 = time.time()
    for WC in (WC_PLATES, 7.9, WC_OVER_PINS):
        ly = layers(WC); print("WC", WC, {k_: tuple(round(x, 2) for x in v) for k_, v in ly.items() if isinstance(v, tuple)})
    ly = layers(WC_OVER_PINS); env = Env3(DP_NEW, GEO_NEW, ly, tens=dict(s1=(3.2, 3.2), s2=(2.5, 2.5)), label="smoke")
    r = collide(env, 0.0); print({q: round(v, 1) if isinstance(v, float) else v for q, v in r.items() if q != "by_part"}, round(time.time() - t0, 1), "s")
    k, sol = env.sol(0.0); print(internal_overlaps(sol, None))

# ------------------------------------------------------------------ lock hardware (horn-detent lock): radial 3 mm pin into a blind hole in the 20 mm horn disc, SCS0009-class cam servo behind the housing
LOCK_PIN_D, LOCK_HORN_R = 3.0, SERVO["horn_d"] / 2
LOCK_SERVO = (23.0, 12.0, 25.0)       # box 23 x 12 x 25 mm [ASSUMED; the repo gives only the 14 g mass of the SCS0009]
def lock_parts(k, ly, which=("shoulder",), engaged=False, theta_H=100.0, gamma_E=270.0, mg=0.0):
    """lock solids in the LOCAL leg frame at pose k.  Shoulder: housing fixed to the DOME at absolute direction theta_H from P0, pin acts on the S1 horn.  Elbow: housing fixed to LINK 1 at direction gamma_E from the E->P0 axis, pin acts on the S2 horn (rides on link 2).
    Pin retracted (tip at r = 11) during travel, engaged (tip at r = 6.5, 3.5 mm into the horn rim) only at the stance pose."""
    out = {}
    tH = (-7.0, 4.6)                                                       # housing t-range: horn layer plus the link-1 layer, clear of the servo body (t < -7.1)
    for nm in which:
        if nm == "shoulder": c, ang, grp = np.array(k["P0"]), theta_H, "dome"
        else: c = np.array(k["E"]); ang = (k["h1"] + 180.0 + gamma_E) % 360.0; grp = "leg"
        d = np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang))]); n = np.array([-d[1], d[0]])
        def rbox(r0, r1, w, t0, t1):                                       # exact box along the radial direction d: r in (r0, r1), tangential +/- w/2, t in (t0, t1)
            return box(r0 - mg, r1 + mg, t0 - mg, t1 + mg, -w / 2 - mg, w / 2 + mg).rotate([0, -ang, 0]).translate([c[0], 0, c[1]])
        tip = 6.5 if engaged else 11.0
        out[f"lock_pin_{nm}"] = (union([stadium(c + tip * d, c + 16.0 * d, LOCK_PIN_D + 2 * mg, mid(ly["horn"]) - 1.5 - mg, mid(ly["horn"]) + 1.5 + mg)]), grp)
        out[f"lock_housing_{nm}"] = (rbox(11.5, 25.5, 10.0, *tH), grp)
        L, W, Hh = LOCK_SERVO                                              # cam servo: L along d, W in t, Hh tangential
        out[f"lock_servo_{nm}"] = (rbox(25.5, 25.5 + L, Hh, mid(tH) - W / 2, mid(tH) + W / 2), grp)
    return out

# ------------------------------------------------------------------ collision functions: parts that ride ON the claw (sprocket W, dowels, pin) are not tested against their own claw (designed fit, sub-mm3 slivers made the relief union pathological)
def collide(env, t, relief=None, tens="env"):
    k, sol = env.sol(t, tens); T = (k["du"], k["dz"])
    dm = env.dome if relief is None else env.dome - relief[0]
    c0_ = env.claw0 if relief is None else env.claw0 - relief[1]
    cN = env.claw0 if relief is None else env.claw0 - (relief[1] + relief[2])
    mov = wunion(sol, ("leg", "claw")); allp = wunion(sol, ("leg", "claw", "dome")); noclaw = wunion(sol, ("leg", "dome"))
    out = dict(t=t, h1=k["h1"], h2=k["h2"], claw_out_mm=k["du"], claw_down_mm=-k["dz"])
    out["vs_dome"] = inter(mov, dm); out["vs_own_claw"] = inter(noclaw, claw_pos(c0_, *T, 0))
    out["vs_other_claws"] = sum(inter(allp, claw_pos(cN, *T, kk)) for kk in (1, 2, 3))
    out["vs_other_legs"] = sum(inter(allp, wunion(sol, ("leg", "claw", "dome"), leg)) for leg in (1, 2, 3))
    if t == 0.0: out["outside_R150"] = vol(allp - env.ball)
    if relief is None:
        pp = {}
        for n, (m, g) in sol.items():
            w = to_world(m, 0); a = 0.0 if g == "claw" else inter(w, claw_pos(env.claw0, *T, 0)); b = 0.0 if g == "dome" else inter(w, env.dome)
            if a > 0.05 or b > 0.05: pp[n] = dict(own_claw=a, dome=b)
        out["by_part"] = pp
    return out

def build_relief(env, n=41):
    rd, ro, rn = [], [], []
    for t in np.linspace(0, 1, n):
        k, sol = env.sol(t); T = (k["du"], k["dz"])
        mov = wunion(sol, ("leg", "claw")); allp = wunion(sol, ("leg", "claw", "dome")); noclaw = wunion(sol, ("leg", "dome"))
        d = mov ^ env.dome
        if not d.is_empty(): rd.append(d)
        for kk in range(4):
            x = (noclaw if kk == 0 else allp) ^ claw_pos(env.claw0, *T, kk)
            if x.is_empty(): continue
            back = rotz(x.translate([-T[0] * math.cos(math.radians(45 + 90 * kk)), -T[0] * math.sin(math.radians(45 + 90 * kk)), -T[1]]), -90.0 * kk)
            (ro if kk == 0 else rn).append(back)
    return union(rd), union(ro), union(rn)
