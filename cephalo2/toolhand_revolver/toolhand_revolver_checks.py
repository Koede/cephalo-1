"""Revolver tool hand: CAD checks.  (2026-12-03)
  1. static overlaps of every part pair at park (meshing gears, belt on pulleys and shafts in bores are the only allowed contacts)
  2. cylinder turn sweep, -144..+144 deg, carriage parked: cylinder + stored cartridges against everything else
  3. feed sweep, 0..90 mm, for every chamber at station 0: carriage + that cartridge against everything else
  4. barrel spin sweep with a tool in the barrel: spindle + cartridge + spin gear against everything else
  5. key clearances (min gap), mass and centre of mass, timing, load checks (hand formulas)
python3 toolhand_revolver_checks.py -> toolhand_revolver_checks.json
"""
import os, json, math, itertools
import numpy as np
import manifold3d as mf
import toolhand_revolver_cad as C

HERE = os.path.dirname(os.path.abspath(__file__))
P = C.P
TOL = 0.01                                                     # mm3
ALLOWED = {frozenset(p) for p in [
    ("spindle", "spin_gear"), ("feed_gear_small", "feed_gear_big"),
    ("hw_belt", "hw_pulley"), ("hw_belt", "hw_idler"),
    ("hw_shaft_pulley", "hw_pulley"), ("hw_shaft_pulley", "feed_gear_small"), ("hw_shaft_pulley", "hw_brg_pulley_a"), ("hw_shaft_pulley", "hw_brg_pulley_b"),
    ("hw_shaft_idler", "hw_idler"),
]}


def bb_hit(a, b):
    A, B = a.bounding_box(), b.bounding_box()
    return all(A[i] < B[i + 3] and B[i] < A[i + 3] for i in range(3))


def ov(a, b):
    if not bb_hit(a, b):
        return 0.0
    return float((a ^ b).volume())


def pair_overlaps(asm, moving=None):
    """All pairs (or pairs with at least one member in group `moving`)."""
    hits = []
    names = list(asm)
    for i, j in itertools.combinations(range(len(names)), 2):
        a, b = names[i], names[j]
        ga, gb = asm[a][1], asm[b][1]
        if ga == gb and ga != "fixed":
            continue
        if moving is not None and not (ga in moving or gb in moving):
            continue
        if frozenset((a, b)) in ALLOWED:
            continue
        v = ov(asm[a][0], asm[b][0])
        if v > TOL:
            hits.append((a, b, round(v, 3)))
    return hits


def group(asm, gs):
    return mf.Manifold.batch_boolean([m for n, (m, g) in asm.items() if g in gs], mf.OpType.Add)


def rest(asm, gs, skip=()):
    return {n: v for n, v in asm.items() if v[1] not in gs and n not in skip}


def sweep_hits(asm, gs, skip=()):
    mv = group(asm, gs); out = []
    for n, (m, g) in rest(asm, gs, skip).items():
        v = ov(mv, m)
        if v > TOL:
            out.append((n, round(v, 3)))
    return out


def gap(a, b, search=10.0):
    return round(float(a.min_gap(b, search)), 2)


def mass_props(asm, table):
    """Mass and centre of mass: printed / stock parts by CAD volume x density; bought parts at their table mass spread over
    their outline; tools at the table mass over the tool solid."""
    mass = {r["part"]: r["mass_g"] for r in table}
    tot, mom = 0.0, np.zeros(3)
    for n, (m, g) in asm.items():
        if n.startswith("cart"):
            k = int(n[4:]); mm = mass["cartridge%d" % k] + C.TOOLS[k][1]
        elif n == "spin_gear":
            mm = mass["spin_gear"]
        else:
            mm = mass.get(n, 0.0)
        if mm <= 0 or m.volume() <= 0:
            continue
        tot += mm; mom += mm * centroid(m)
    extra = sum(r["mass_g"] for r in table if r["part"].startswith(("magnet", "screws", "wiring")))
    mom += extra * np.array([0.0, 0.0, 15.0]); tot += extra               # screws and wires low in the hand (est.)
    return tot, mom / tot


def centroid(m):
    me = m.to_mesh(); V = np.asarray(me.vert_properties)[:, :3]; F = np.asarray(me.tri_verts)
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    v = np.einsum("ij,ij->i", a, np.cross(b, c)) / 6.0
    return ((a + b + c) / 4.0 * v[:, None]).sum(0) / v.sum()


def timing():
    rpm = 111.0                                                     # STS3032 no-load at 6 V (as the study)
    v = rpm / 60.0 * (P["fg_z"][0] / P["fg_z"][1]) * 30 * 2.0     # mm/s: 2:1 up to a 30T GT2 pulley (60 mm per turn)
    a = 3000.0
    d = C.STROKE
    t_feed = 2 * math.sqrt(d / a) if d <= v * v / a else d / v + v / a
    t_turn = lambda deg: deg / (rpm * 6.0) + 0.05
    return dict(feed_speed_mm_s=round(v, 1), stroke_mm=d, feed_one_way_s=round(t_feed, 3),
                turn_72_s=round(t_turn(72), 3), turn_144_s=round(t_turn(144), 3),
                change_any_to_any_worst_s=round(2 * t_feed + t_turn(144), 2), change_neighbour_s=round(2 * t_feed + t_turn(72), 2),
                parked_to_tool_worst_s=round(t_feed + t_turn(144), 2))


def loads(m_g, com):
    g = 9.81; T_pk, T_c = 1.96e3, 1.0e3                             # N mm
    # barrel ribs in the cartridge grooves (2 ribs at r ~ 6.95, 24 long)
    r_rib = P["sp_bore"] - P["rib_h"] / 2; F_rib = T_pk / r_rib / 2
    rib_shear = F_rib / (P["rib_w"] * P["cart_L"]); rib_bear = F_rib / (P["rib_h"] * P["cart_L"] * 0.8)
    hex_p = T_pk / (6 * 2.5) / ((P["hex_depth"]) * 0.8 * 1.0)
    # barrel gear pair, Lewis, Y(z20) = 0.320
    Y = 0.320; Ft_pk = T_pk / (C.G_PD / 2); Ft_c = T_c / (C.G_PD / 2)
    lew_pk = Ft_pk / (P["g_b"] * P["g_m"] * Y); lew_c = Ft_c / (P["g_b"] * P["g_m"] * Y)
    lew_old = (T_pk / 12.0) / (6.0 * 2.0 * 0.245)                  # the study's m2 z12, 6 mm face (selector-cam hand gear)
    # feed: STS3032 stall 0.44 N m through z30 -> z15 to a 30T GT2 pulley (PD 19.1)
    T_s = 0.44e3; F_belt_stall = T_s * P["fg_z"][1] / P["fg_z"][0] / (P["pulley_pd"] / 2)
    F_push = 8.0; T_hold = F_push * (P["pulley_pd"] / 2) * P["fg_z"][0] / P["fg_z"][1]
    Yf = 0.289; fg_stall = (T_s / (P["fg_m"] * P["fg_z"][0] / 2)) / (P["fg_b"] * P["fg_m"] * Yf)
    # finger: cantilever from the carriage face (x 12.5) to the load at the neck (x ~ 6.5), 5 wide x 3 thick
    arm = P["finger_x1"] - (P["finger_tip_r"] + 1.0); Z = P["finger_w"] * P["finger_t"] ** 2 / 6
    fin_push = F_push * arm / Z; fin_stall = F_belt_stall * arm / Z
    # finger as a thrust face on the spinning cartridge (push 8 N): friction torque and heat, PTFE-on-resin mu ~ 0.2 (est.)
    rm = (P["finger_tip_r"] + P["cart_r"]) / 2; T_fric = 0.2 * F_push * rm; P_fric = T_fric * 1e-3 * 106.0 * 2 * math.pi / 60
    # pull 15 N on the lip
    lip_area = math.pi * (P["cart_r"] ** 2 - P["lip_r"] ** 2) - 2 * P["groove_w"] * (P["cart_r"] - P["lip_r"])
    # barrel bearings: 5 N at the tool tip
    tip_z = P["z_sp0"] + P["cart_L"] + max(t[2] for t in C.TOOLS)
    zr, zf = P["z_sp0"] + 2.0, P["z_sp0"] + 22.8 + 2.0
    Mf = 5.0 * (tip_z - zf); Rr = Mf / (zf - zr); Rf = 5.0 + Rr
    # coupler: flat-arm moment, side load at the tip, twist at spin stall, axial push
    M_flat = m_g * 1e-3 * g * (com[2] + 8.1) * 1e-3                # about the hand base's top (arm-side) face
    M_side = 5.0 * (tip_z + 8.1) * 1e-3
    # coupler key carries the twist: key 3.0 x 1.6 on r_bore 10.6, engaged z_spigot from flange top to the bore end (~10.5 mm)
    key_F = T_pk / (10.6 + 0.8); key_bear = key_F / (1.6 * 10.5)
    i12 = 2.4 + 2 * 1.2 * 6.0 / 12.0 / 0.9
    return {
        "barrel ribs: shear at 1.96 N m (MPa)": round(rib_shear, 2),
        "barrel ribs: bearing on the cartridge groove at 1.96 N m (MPa)": round(rib_bear, 2),
        "hex shank bearing in the cartridge at 1.96 N m (MPa)": round(hex_p, 2),
        "barrel gear m1.5 z20 b10, Lewis at 1.0 N m sustained (MPa)": round(lew_c, 1),
        "barrel gear m1.5 z20 b10, Lewis at 1.96 N m stall (MPa)": round(lew_pk, 1),
        "study gear m2 z12 b6, Lewis at 1.96 N m stall (MPa), for comparison": round(lew_old, 1),
        "printed allowable used (MPa)": 30.0,
        "feed: belt force at STS3032 stall (N)": round(F_belt_stall, 1),
        "feed gear m1 z30/z15 b5, Lewis on z15 at stall (MPa)": round(fg_stall, 1),
        "feed servo torque to hold the 8 N work push (N m)": round(T_hold * 1e-3, 3),
        "feed servo hold / STS3032 stall 0.44 N m": round(T_hold * 1e-3 / 0.44, 2),
        "feed servo hold / STS3032 rated 0.147 N m": round(T_hold * 1e-3 / 0.147, 2),
        "finger bending at 8 N push (MPa)": round(fin_push, 1),
        "finger bending at feed stall (MPa)": round(fin_stall, 1),
        "finger on the spinning cartridge: friction torque at 8 N push (N m, mu 0.2 est.)": round(T_fric * 1e-3, 4),
        "finger friction heat at 106 rpm (W)": round(P_fric, 3),
        "lip bearing at 15 N pull (MPa)": round(15.0 / lip_area, 2),
        "barrel bearing loads from 5 N at the tool tip, rear / front (N)": [round(Rr, 1), round(Rf, 1)],
        "6704-2RS static rating C0r (N, catalogue range, est.)": "about 1,000 or more",
        "coupler: moment, arm flat, hand weight (N m)": round(M_flat, 3),
        "coupler: moment from 5 N side load at the tip (N m)": round(M_side, 2),
        "coupler: twist at spin stall (N m) / rev B design twist 1.9 N m": [1.96, round(1.96 / 1.9, 2)],
        "coupler key bearing at 1.96 N m (MPa)": round(key_bear, 1),
        "12 V pin current, all three servos stalled (A) / 5.2 A": [round(i12, 2), 5.2],
    }


def main():
    res = {}
    park = C.assembly()
    res["1 static overlaps at park (mm3)"] = pair_overlaps(park)
    # 2 cylinder turn sweep (and every selection: sel shifts which chamber is at station 0, same geometry)
    hits = {}
    for phi in np.arange(-144.0, 144.01, 3.0):
        asm = C.assembly(phi=float(phi))
        h = sweep_hits(asm, {"cylinder"} | {"cart%d" % k for k in range(P["n"])})
        if h:
            hits[float(phi)] = h
    res["2 cylinder turn sweep -144..144 deg: hits"] = hits
    # 3 feed sweep for each chamber at station 0
    feed = {}
    for sel in range(P["n"]):
        for s in np.arange(0.0, C.STROKE + 0.01, 1.0):
            asm = C.assembly(sel=sel, s=float(s))
            h = sweep_hits(asm, {"carriage", "cart%d" % sel})
            h = [x for x in h if x[0] != "cart%d" % sel]
            if h:
                feed.setdefault(sel, []).append((float(s), h))
    res["3 feed sweep 0..90 mm, each chamber: hits"] = feed
    # 4 barrel spin with each tool in the barrel
    spin = {}
    for sel in range(P["n"]):
        for a in np.arange(0.0, 360.0, 10.0):
            asm = C.assembly(sel=sel, s=C.STROKE, spin=float(a))
            h = sweep_hits(asm, {"barrel", "cart%d" % sel}, skip=("spin_gear", "hw_brg_barrel_rear", "hw_brg_barrel_front"))   # inner races turn with the spindle
            if h:
                spin.setdefault(sel, []).append((float(a), h))
    res["4 barrel spin sweep, each tool in the barrel: hits (spin gear mesh excluded)"] = spin
    # 5 clearances
    A = C.assembly(); D = C.assembly(s=C.STROKE)
    cyl = A["cylinder"][0]
    tails = mf.Manifold.batch_boolean([A["cart%d" % k][0] for k in range(1, 5)], mf.OpType.Add)
    res["5 min gaps (mm)"] = {
        "stored neck to C-rail (radial)": gap(tails, A["rail"][0]),
        "stored flange to selector servo top": gap(tails, A["hw_selector_servo"][0]),
        "cylinder to posts": min(gap(cyl, A["hw_post_%d" % i][0]) for i in range(3)),
        "cylinder to carriage": gap(cyl, A["carriage"][0]),
        "cylinder front face to bulkhead": gap(cyl - C.cyl(P["pin_r"] + 0.5, C.Z_CYL1 - 1, 130, (C.CX, 0)), A["bulkhead"][0]),
        "cylinder front pin in its bulkhead bore (radial)": gap(cyl, A["bulkhead"][0]),
        "cylinder hub bottom to selector servo body": gap(cyl - C.cyl(P["spline_r"] + 0.3, 28, 33, (C.CX, 0)), A["hw_selector_servo"][0]),
        "deployed flange to bulkhead bore (radial)": gap(D["cart0"][0], D["bulkhead"][0]),
        "carriage to C-rail": gap(A["carriage"][0], A["rail"][0]),
        "deployed finger to spindle rear face": gap(D["carriage"][0], D["spindle"][0]),
        "deployed finger to housing": gap(D["carriage"][0], D["housing"][0]),
        "spindle gear to housing": gap(A["spindle"][0], A["housing"][0]),
        "spin gear to housing": gap(A["spin_gear"][0], A["housing"][0]),
        "belt to housing": gap(A["hw_belt"][0], A["housing"][0]),
        "deployed tool to spin servo": gap(D["cart0"][0], D["hw_spin_servo"][0], 30),
        "deployed tool to feed gear": gap(D["cart0"][0], D["feed_gear_big"][0], 30),
        "carriage at park to idler": gap(A["carriage"][0], A["hw_idler"][0]),
    }
    table = C.part_table()
    m0, c0 = mass_props(A, table); m1, c1 = mass_props(D, table)
    res["mass (g)"] = round(m0, 1)
    res["mass target / cap (g)"] = [335, 350]
    res["centre of mass, parked (x, y, z mm)"] = [round(v, 1) for v in c0]
    res["centre of mass, tool 0 out (x, y, z mm)"] = [round(v, 1) for v in c1]
    res["off-axis distance of the centre of mass, parked / tool out (mm)"] = [round(math.hypot(c0[0], c0[1]), 1), round(math.hypot(c1[0], c1[1]), 1)]
    tip = P["z_sp0"] + P["cart_L"] + max(t[2] for t in C.TOOLS)
    env = [C.assembly(phi=float(p)) for p in (0.0, 36.0)]
    rmax = 0.0
    for asm in env + [D]:
        for n, (m, g) in asm.items():
            me = m.to_mesh(); V = np.asarray(me.vert_properties)[:, :3]
            rmax = max(rmax, float(np.hypot(V[:, 0], V[:, 1]).max()))
    res["tool tip from the hand base (mm), longest tool"] = tip
    res["widest reach from the axis (mm)"] = round(rmax, 1)
    res["timing"] = timing()
    res["loads"] = loads(m0, c0)
    ok = not res["1 static overlaps at park (mm3)"] and not hits and not feed and not spin
    res["all interference checks pass"] = ok
    json.dump(res, open(os.path.join(HERE, "toolhand_revolver_checks.json"), "w"), indent=1, default=str)
    print(json.dumps(res, indent=1, default=str))


if __name__ == "__main__":
    main()
