"""leg_cad5 z0: round-3 changes on top of leg_cad4 (imported read-only, then patched).  Tags: [CAD] manifold3d solids, [calc], [assumed].
Changes against leg_cad4 / round 2b:
 1. WRIST JOURNAL: link 2 gets an 11.1 mm long boss (r 7) around the wrist pin on its -t side, with a pressed steel-or-bronze bush (OD 6, ID 4.1); the claw gets a pocket for the boss in its -t block.  The pin stays fixed in the claw.
 2. EVEN TOOTH COUNT (env ZV, N1, N2): even Z with even link counts puts both sprocket polygons in phase, so the chain path length no longer varies with rotation (leg_cad4 y12: 0.196 mm p-p at Z=9).
    Centre distances become whole multiples of the pitch, C0 = p (N - Z) / 2, link lengths L = C0 - 0.075.
 3. ELBOW HUB: the Ø4 stud is replaced by a hollow sleeve OD 8 / ID 3.4 clamped to the servo horn, so the servo's own M3 screw can run through it.  Spool and cage plate bores become Ø8.4.
 4. cage posts embed 3.5 mm in link 1 (M2 insert), posts sit RP + PLATE_H/2 + 0.8 + post radius from E, cage plate starts 0.6 mm from chain 1, elbow bracket 0.6 mm from the horn."""
import sys, os, math, json
sys.dont_write_bytecode = True
sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad4")
import y0_lib as Y
import x0_lib as X
import v0_lib
from y0_lib import *
ROOT5 = "/home/user/cephalo-1/cephalo0/claws/leg_cad5"; RES5, FIG5 = ROOT5 + "/results", ROOT5 + "/figures"
def save5(name, obj):
    with open(f"{RES5}/{name}.json", "w") as f: json.dump(obj, f, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))

# ---------------------------------------------------------------- tooth-count variant (applied to every module that holds a copy of the constants)
ZV = int(os.environ.get("ZV", "9")); N1V = int(os.environ.get("N1", "38")); N2V = int(os.environ.get("N2", "26"))
def apply_variant(Z, n1, n2):
    rp = P_CH / (2 * math.sin(math.pi / Z)); rod = rp + (10.6 - v0_lib.RP); hub = rp - PLATE_H / 2 - 0.365
    l1 = P_CH * (n1 - Z) / 2.0 - 0.075; l2 = P_CH * (n2 - Z) / 2.0 - 0.075
    dp = dict(L1=l1, L2=l2, th1=15.0, ph2=80.0)
    vals = dict(RP=rp, R_OD=rod, HUB_R=hub, ZT=Z, N1=n1, N2=n2, L1_NEW=l1, L2_NEW=l2, DP_NEW=dp)
    for mod in (v0_lib, X, Y, sys.modules[__name__]):
        for k_, v in vals.items(): setattr(mod, k_, v)
    return vals
VARIANT = apply_variant(ZV, N1V, N2V) if (ZV, N1V, N2V) != (9, 38, 26) else dict(RP=RP, R_OD=R_OD, HUB_R=HUB_R, ZT=9, N1=38, N2=26, L1_NEW=L1_NEW, L2_NEW=L2_NEW, DP_NEW=DP_NEW)

# ---------------------------------------------------------------- round-3 constants
BOSS_R, BOSS_LEN, BUSH_R, BUSH_ID = 7.0, 8.1, 3.0, 4.1         # link-2 boss around the wrist pin (-t side of link 2), bush OD/2 and ID
SLEEVE_R, SLEEVE_ID = 4.0, 3.4                                  # elbow sleeve OD/2 and ID
CAGE_T5 = (0.6, 4.0)                                            # plate t-range from the chain-1 layer's +t face
POST_EMBED = 3.5
PIN_RING = 0.8
def post_rad(): return RP + PLATE_H / 2 + PIN_RING + POST_R

def claw5(geo, ly, ztop=10.0, tb=40.0, n=NSEG):
    shell, info = Y.claw4(geo, ly, ztop, tb, n)
    a_c, zp = geo["a_c"], geo["z_pin"]; s0 = info["slot_t"][0]
    jt0 = ly["link2"][0] - BOSS_LEN
    shell = shell - rotz(cyl_t((a_c, zp), jt0 - 0.4, s0 + 0.01, BOSS_R + 0.3), 45.0)               # pocket for the link-2 boss in the -t block
    info = dict(info, boss_t=(jt0, ly["link2"][0]))
    return shell, info

def build5(k, dp, geo, ly, tens=None, mg=0.0, lock=None, s1dims=(SERVO["L"], SERVO["W"], SERVO["horn_off"]), s2dims=(SERVO["L"], SERVO["W"], SERVO["horn_off"])):
    P0, E, A = k["P0"], k["E"], k["A"]; d1 = (E - P0) / np.linalg.norm(E - P0); WC = ly["WC"]
    c1, c2 = ly["stage1"], ly["stage2"]; p = {}
    p["S1_servo"] = (servo_box2(P0, (-1.0, 0.0), *ly["body"], s1dims, mg), "dome")
    p["S1_horn"] = (cyl_t(P0, ly["horn"][0] - mg, ly["horn"][1] + mg, SERVO["horn_d"] / 2 + mg), "leg")
    p["link1"] = (stadium(P0, E, 14.0 + 2 * mg, ly["link1"][0] - mg, ly["link1"][1] + mg), "leg")
    p["S2_servo"] = (servo_box2(E, -d1, *ly["body"], s2dims, mg), "leg")
    p["S2_horn"] = (cyl_t(E, ly["horn"][0] - mg, ly["horn"][1] + mg, SERVO["horn_d"] / 2 + mg), "leg")
    jt0 = ly["link2"][0] - BOSS_LEN
    l2 = union([stadium(E, A, 12.0 + 2 * mg, ly["link2"][0] - mg, ly["link2"][1] + mg), cyl_t(A, jt0 - mg, ly["link2"][0] + 0.01, BOSS_R + mg)])
    p["link2"] = ((l2 - cyl_t(A, -80, 80, BUSH_R) - cyl_t(E, -80, 80, SLEEVE_R + 0.05)) if mg == 0 else l2, "leg")
    p["wrist_bush"] = (cyl_t(A, jt0 - mg, ly["link2"][1] + mg, BUSH_R + mg) - (cyl_t(A, -80, 80, BUSH_ID / 2) if mg == 0 else mf.Manifold()), "leg")
    p["chain1"] = (chain_band(P0, E, *c1, PLATE_H, mg), "leg"); p["chain2"] = (chain_band(E, A, *c2, PLATE_H, mg), "leg")
    def spr(c, r, mgx=mg):
        t0, t1 = tooth(r); return union([cyl_t(c, t0 - mgx, t1 + mgx, R_OD + mgx), cyl_t(c, r[0] - mgx, r[1] + mgx, HUB_R + mgx)])
    spool = union([spr(E, c2), spr(E, c1), cyl_t(E, c2[0] - mg, c1[1] + mg, HUB_R + mg)])
    p["spool_E"] = (spool - cyl_t(E, -80, 80, SLEEVE_R + 0.2) if mg == 0 else spool, "leg")
    tf0 = c2[1] + GAP; tf1 = tf0 + W_FLANGE_T
    flange = cyl_t(A, tf0 - mg, tf1 + mg, W_FLANGE_R + mg)
    key = box(A[0] - KEY_W / 2 - mg, A[0] + KEY_W / 2 + mg, tf1 - 0.01, tf1 + KEY_H + mg, A[1] + KEY_Z0 - mg, A[1] + KEY_Z1 + mg)
    p["sprocket_W"] = (union([spr(A, c2), cyl_t(A, c2[1] - 0.01, tf0 + 0.01, HUB_R), flange, key]) - (cyl_t(A, -80, tf1 - 1.0, 2.05) if mg == 0 else mf.Manifold()), "claw")
    p["sprocket_S"] = (spr(P0, c1), "dome"); p["lug_S"] = (cyl_t(P0, c1[1] - 0.01 - mg, ly["lug"][1] + mg, 5.0 + mg), "dome")
    p["wrist_pin"] = (cyl_t(A, -geo["a_c"] + 3.0 - mg, tf1 - 1.8 + mg, 2.0 + mg), "claw")        # starts 3 mm inside the nominal -t face plane t = -a_c: the face is t = -u, so at u = a_c - 2 it is at -(a_c - 2) (round 3 check: 1 mm protruded)
    tc0, tc1 = c1[1] + CAGE_T5[0], c1[1] + CAGE_T5[1]
    sl = cyl_t(E, ly["horn"][1] - 0.3 - mg, tc1 + mg, SLEEVE_R + mg)
    p["elbow_sleeve"] = (sl - cyl_t(E, -80, 80, SLEEVE_ID / 2) if mg == 0 else sl, "leg")
    h_ax = math.degrees(math.atan2(-d1[1], -d1[0])); pts = []; pr = post_rad()
    for ang in POST_ANG:
        a = math.radians(h_ax + ang); q = np.asarray(E) + pr * np.array([math.cos(a), math.sin(a)]); pts.append(q)
        p[f"cage_post_{int(ang)}"] = (cyl_t(q, ly["link1"][1] - POST_EMBED - mg, tc1 + mg, POST_R + mg), "leg")
    plate = mf.Manifold.batch_hull([cyl_t(E, tc0 - mg, tc1 + mg, 8.0 + mg)] + [cyl_t(q, tc0 - mg, tc1 + mg, POST_R + 1.2 + mg) for q in pts])
    p["cage_plate"] = (plate - cyl_t(E, -80, 80, SLEEVE_R + 0.2) if mg == 0 else plate, "leg")
    if tens:
        t1_ = (mid(c1) - 2.35, mid(c1) + 2.35); t2_ = (mid(c2) - 2.35, mid(c2) + 2.35)
        post1 = cyl_t(0.5 * (P0 + E), ly["link1"][1] - mg, t1_[0] + mg, 2.5 + mg); post2 = cyl_t(0.5 * (E + A), ly["link2"][1] - mg, t2_[0] + mg, 2.5 + mg)
        p["tens1"] = (union([shoe3(P0, E, *t1_, *tens["s1"], mg), post1]), "leg"); p["tens2"] = (union([shoe3(E, A, *t2_, *tens["s2"], mg), post2]), "leg")
        for nm, (c0_, c1__, lyr, dd) in (("bulge1", (P0, E, c1, tens["s1"])), ("bulge2", (E, A, c2, tens["s2"]))):
            b = bulge3(c0_, c1__, lyr[0], lyr[1], dd[0], dd[1], PLATE_H / 2, mg)
            if b is not None: p[nm] = (b, "leg")
    if lock is not None:
        lp = Y.lock_parts4(k, ly, lock["which"], engaged=(k["t"] >= 0.999), theta_H=lock.get("theta_H", 100.0), gamma_E=lock.get("gamma_E", GAMMA_E), mg=mg); p.update(lp)
        if "elbow" in lock["which"]:
            ang = (k["h1"] + 180.0 + lock.get("gamma_E", GAMMA_E)) % 360.0; c = np.asarray(E)
            br = box(max(5.0, SLEEVE_R + 1.2) - mg, 11.0 + mg, ly["link1"][0] - mg, ly["link1"][1] - 0.6 + mg, -5.0 - mg, 5.0 + mg).rotate([0, -ang, 0]).translate([c[0], 0, c[1]])
            p["lock_bracket_elbow"] = (br, "leg")
        if "shoulder" in lock["which"]:
            c = np.asarray(P0); rib = box(c[0] - 6.0 - mg, c[0] + 17.5 + mg, TH_LOCK[0] - mg, TH_LOCK[1] + mg, c[1] + 27.0 - mg, c[1] + 34.0 + mg)
            p["lock_rib_shoulder"] = (rib, "dome")
    return p
X.claw3 = claw5; X.build3 = build5
DESIGNED |= {("elbow_sleeve", "S2_horn"), ("elbow_sleeve", "link2"), ("wrist_bush", "link2"), ("wrist_bush", "wrist_pin"), ("cage_plate", "elbow_sleeve"), ("elbow_sleeve", "spool_E"), ("cage_post_205", "link1"), ("cage_post_245", "link1")}
