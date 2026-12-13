"""leg_cad4 y0: round-2 fixes on top of leg_cad3 (which it imports read-only and monkeypatches).  Tags: [CAD] manifold3d solids, [calc], [assumed].
Changes against leg_cad3:
 1. wrist drive = aluminium flange with a KEY BAR (4 x 6 x 19.5 mm) that drops into an open-top KEYWAY in the claw's +t wall (replaces the three 2 mm dowels that failed the PETG bearing check); pin bores blind (retention by press fit, not drawn).
 2. tensioners = M2 screw-adjusted pads, no spring (same solid envelope as the leg_cad3 shoe: block 8 x 7, stems, pads).
 3. elbow cage: outer plate at t = c1[1]+0.3 .. +4.0 around E with two 4 mm steel posts back to link 1, so the elbow stud (Ø4, fixed in the horn) is supported at both ends instead of 25 mm cantilever.
 4. lock parts: elbow housing moved to 290 deg (posts at 195 and 235), elbow bracket from link 1 to the housing, shoulder rib from the housing to the dome shell."""
import sys, os, math, json
sys.dont_write_bytecode = True
sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad3")
import x0_lib as X
from x0_lib import *
from x0_lib import collide, build_relief, lock_parts
ROOT4 = "/home/user/cephalo-1/cephalo0/claws/leg_cad4"; RES4, FIG4 = ROOT4 + "/results", ROOT4 + "/figures"
def save4(name, obj):
    with open(f"{RES4}/{name}.json", "w") as f: json.dump(obj, f, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
KEY_W, KEY_H, KEY_Z0, KEY_Z1 = 4.0, 6.0, -10.0, 9.5       # key bar: width in u, height in t above the flange face, z range relative to the pin
KEYWAY_CLR = 0.1                                           # per side
CAGE_T = (0.3, 4.0)                                        # outer cage plate t-range measured from the chain-1 layer's +t face
POST_R, POST_ANG, POST_RAD = 2.0, (205.0, 245.0), 14.5      # posts: radius, directions (from the E->P0 axis), distance from E
GAMMA_E = 290.0
W_FLANGE_R = 9.4                                           # was 10.0: the flange face touched the lune wall (0.25 mm3, gap 0.0); the claw wall inner face is at t = u_c - 2.83
X.W_FLANGE_R = W_FLANGE_R

TH_LOCK = (-6.3, 3.9)                                      # lock housing t-range (was -7.0..4.6: 0.1 mm from the S2 body and chain 2)
def lock_parts4(k, ly, which=("shoulder",), engaged=False, theta_H=100.0, gamma_E=GAMMA_E, mg=0.0):
    out = {}; tH = TH_LOCK
    for nm in which:
        if nm == "shoulder": c, ang, grp = np.array(k["P0"]), theta_H, "dome"
        else: c = np.array(k["E"]); ang = (k["h1"] + 180.0 + gamma_E) % 360.0; grp = "leg"
        d = np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang))])
        def rbox(r0, r1, w, t0, t1): return box(r0 - mg, r1 + mg, t0 - mg, t1 + mg, -w / 2 - mg, w / 2 + mg).rotate([0, -ang, 0]).translate([c[0], 0, c[1]])
        tip = 6.5 if engaged else 11.0
        out[f"lock_pin_{nm}"] = (union([stadium(c + tip * d, c + 16.0 * d, LOCK_PIN_D + 2 * mg, mid(ly["horn"]) - 1.2 - mg, mid(ly["horn"]) + 1.2 + mg)]), grp)
        out[f"lock_housing_{nm}"] = (rbox(11.5, 25.5, 10.0, *tH), grp)
        L, W, Hh = LOCK_SERVO
        out[f"lock_servo_{nm}"] = (rbox(25.5, 25.5 + L, Hh, mid(tH) - W / 2, mid(tH) + W / 2), grp)
    return out
def claw4(geo, ly, ztop=10.0, tb=40.0, n=NSEG):
    outer = sphere(R, n) ^ box(0, R, 0, R, -R, 0); inner = sphere(R - WALL, n) ^ box(WALL, R, WALL, R, -R, 0.5)
    shell = outer - inner; shell = shell + (outer ^ box(-1, R, -1, R, -R, -R + 8.0))
    seat = mf.Manifold.cylinder(4.0, 14.0, 14.0, 48).translate([0, 0, -R - 0.5]) ^ box(0, 20, 0, 20, -R - 1, -R + 6); shell = shell - seat
    a_c, zp = geo["a_c"], geo["z_pin"]
    blk = box(a_c - 9, a_c + 9, -tb, tb, zp - 13, zp + ztop); shell = shell + (rotz(blk, 45.0) ^ outer)
    s0 = ly["link2"][0] - 0.3; s1 = ly["stage2"][1] + GAP + W_FLANGE_T + 0.2
    shell = shell - rotz(box(a_c - 9.01, a_c + 9.01, s0, s1, zp - 20, zp + 20), 45.0)
    shell = shell - rotz(cyl_t((a_c, zp), -a_c - 2.0, s0 + 0.01, BORE_D / 2), 45.0)               # THROUGH bore in the -t wall: the wrist pin is pushed in from the outer lune face (round 2b; was blind, which made the pin impossible to install)
    shell = shell - rotz(box(a_c - KEY_W / 2 - KEYWAY_CLR, a_c + KEY_W / 2 + KEYWAY_CLR, s1 - 0.01, s1 + KEY_H + 0.3, zp + KEY_Z0 - 0.3, zp + ztop + 6), 45.0)   # open-top keyway
    return shell, dict(slot_t=(s0, s1), wall_plus_t=(s1, tb), wall_minus_t=(-tb, s0), keyway_t=(s1, s1 + KEY_H + 0.3))

def build4(k, dp, geo, ly, tens=None, mg=0.0, lock=None, s1dims=(SERVO["L"], SERVO["W"], SERVO["horn_off"]), s2dims=(SERVO["L"], SERVO["W"], SERVO["horn_off"])):
    P0, E, A = k["P0"], k["E"], k["A"]; d1 = (E - P0) / np.linalg.norm(E - P0); WC = ly["WC"]
    c1, c2 = ly["stage1"], ly["stage2"]; p = {}
    p["S1_servo"] = (servo_box2(P0, (-1.0, 0.0), *ly["body"], s1dims, mg), "dome")
    p["S1_horn"] = (cyl_t(P0, ly["horn"][0] - mg, ly["horn"][1] + mg, SERVO["horn_d"] / 2 + mg), "leg")
    p["link1"] = (stadium(P0, E, 14.0 + 2 * mg, ly["link1"][0] - mg, ly["link1"][1] + mg), "leg")
    p["S2_servo"] = (servo_box2(E, -d1, *ly["body"], s2dims, mg), "leg")
    p["S2_horn"] = (cyl_t(E, ly["horn"][0] - mg, ly["horn"][1] + mg, SERVO["horn_d"] / 2 + mg), "leg")
    l2 = stadium(E, A, 12.0 + 2 * mg, ly["link2"][0] - mg, ly["link2"][1] + mg); p["link2"] = (bore(bore(l2, A), E) if mg == 0 else l2, "leg")
    p["chain1"] = (chain_band(P0, E, *c1, PLATE_H, mg), "leg"); p["chain2"] = (chain_band(E, A, *c2, PLATE_H, mg), "leg")
    def spr(c, r, mgx=mg):
        t0, t1 = tooth(r); return union([cyl_t(c, t0 - mgx, t1 + mgx, R_OD + mgx), cyl_t(c, r[0] - mgx, r[1] + mgx, HUB_R + mgx)])
    spool = union([spr(E, c2), spr(E, c1), cyl_t(E, c2[0] - mg, c1[1] + mg, HUB_R + mg)])
    p["spool_E"] = (spool - cyl_t(E, -80, 80, 2.1) if mg == 0 else spool, "leg")
    tf0 = c2[1] + GAP; tf1 = tf0 + W_FLANGE_T
    flange = cyl_t(A, tf0 - mg, tf1 + mg, W_FLANGE_R + mg)
    key = box(A[0] - KEY_W / 2 - mg, A[0] + KEY_W / 2 + mg, tf1 - 0.01, tf1 + KEY_H + mg, A[1] + KEY_Z0 - mg, A[1] + KEY_Z1 + mg)
    p["sprocket_W"] = (union([spr(A, c2), cyl_t(A, c2[1] - 0.01, tf0 + 0.01, HUB_R), flange, key]) - (cyl_t(A, -80, tf1 - 1.0, 2.05) if mg == 0 else mf.Manifold()), "claw")   # blind bore (round 2b): key bar stays whole
    p["sprocket_S"] = (spr(P0, c1), "dome"); p["lug_S"] = (cyl_t(P0, c1[1] - 0.01 - mg, ly["lug"][1] + mg, 5.0 + mg), "dome")
    p["wrist_pin"] = (cyl_t(A, -geo["a_c"] + 1.0 - mg, tf1 - 1.8 + mg, 2.0 + mg), "claw")        # round 2b: enters from the -t outer face, ends 0.8 mm short of the blind bore bottom
    p["elbow_stud"] = (cyl_t(E, ly["horn"][1] - mg, c1[1] + CAGE_T[1] + mg, 2.0 + mg), "leg")
    # elbow cage: outer plate + two posts back to the link-1 plate (posts in the link-1 frame at POST_ANG from the E->P0 axis)
    h_ax = math.degrees(math.atan2(-d1[1], -d1[0]))                      # direction E -> P0
    tc0, tc1 = c1[1] + CAGE_T[0], c1[1] + CAGE_T[1]; pts = []
    for ang in POST_ANG:
        a = math.radians(h_ax + ang); q = np.asarray(E) + POST_RAD * np.array([math.cos(a), math.sin(a)]); pts.append(q)
        p[f"cage_post_{int(ang)}"] = (cyl_t(q, ly["link1"][1] - 0.5 - mg, tc1 + mg, POST_R + mg), "leg")
    plate = mf.Manifold.batch_hull([cyl_t(E, tc0 - mg, tc1 + mg, 8.0 + mg)] + [cyl_t(q, tc0 - mg, tc1 + mg, POST_R + 1.2 + mg) for q in pts])
    p["cage_plate"] = (plate - cyl_t(E, -80, 80, 2.1) if mg == 0 else plate, "leg")
    if tens:
        t1_ = (mid(c1) - 2.35, mid(c1) + 2.35); t2_ = (mid(c2) - 2.35, mid(c2) + 2.35)
        post1 = cyl_t(0.5 * (P0 + E), ly["link1"][1] - mg, t1_[0] + mg, 2.5 + mg); post2 = cyl_t(0.5 * (E + A), ly["link2"][1] - mg, t2_[0] + mg, 2.5 + mg)
        p["tens1"] = (union([shoe3(P0, E, *t1_, *tens["s1"], mg), post1]), "leg"); p["tens2"] = (union([shoe3(E, A, *t2_, *tens["s2"], mg), post2]), "leg")
        for nm, (c0_, c1__, lyr, dd) in (("bulge1", (P0, E, c1, tens["s1"])), ("bulge2", (E, A, c2, tens["s2"]))):
            b = bulge3(c0_, c1__, lyr[0], lyr[1], dd[0], dd[1], PLATE_H / 2, mg)
            if b is not None: p[nm] = (b, "leg")
    if lock is not None:
        lp = lock_parts4(k, ly, lock["which"], engaged=(k["t"] >= 0.999), theta_H=lock.get("theta_H", 100.0), gamma_E=lock.get("gamma_E", GAMMA_E), mg=mg); p.update(lp)
        if "elbow" in lock["which"]:      # bracket from the link-1 plate out to the housing (link-1 layer t-range), in the direction of the housing
            ang = (k["h1"] + 180.0 + lock.get("gamma_E", GAMMA_E)) % 360.0; c = np.asarray(E)
            br = box(5.0 - mg, 11.0 + mg, ly["link1"][0] - mg, ly["link1"][1] - 0.3 + mg, -5.0 - mg, 5.0 + mg).rotate([0, -ang, 0]).translate([c[0], 0, c[1]])
            p["lock_bracket_elbow"] = (br, "leg")
        if "shoulder" in lock["which"]:   # rib from the housing/servo box back to the dome shell (dome group), at z = 28..38 above P0
            c = np.asarray(P0); rib = box(c[0] - 6.0 - mg, c[0] + 17.5 + mg, TH_LOCK[0] - mg, TH_LOCK[1] + mg, c[1] + 27.0 - mg, c[1] + 34.0 + mg)
            p["lock_rib_shoulder"] = (rib, "dome")
    return p
X.claw3 = claw4; X.build3 = build4
DESIGNED |= {("cage_post_205", "link1"), ("cage_post_245", "link1"), ("cage_plate", "cage_post_205"), ("cage_plate", "cage_post_245"), ("cage_plate", "elbow_stud"), ("elbow_stud", "S2_horn"),
             ("sprocket_W", "wrist_pin"), ("lock_bracket_elbow", "link1"), ("lock_bracket_elbow", "lock_housing_elbow"), ("lock_rib_shoulder", "lock_housing_shoulder"), ("lock_rib_shoulder", "lock_servo_shoulder"), ("cage_post_205", "S2_horn"), ("cage_post_245", "S2_horn")}
