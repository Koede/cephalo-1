"""R2 tool hand: CAD checks (2026-12-11).  Same method as rev 1 (toolhand_revolver_checks.py):
  1. static overlaps of every part pair at park (meshing gears, belt on pulleys, shafts in bores are the only allowed contacts)
  2. cylinder turn sweep -144..+144 deg, carriage parked
  3. feed sweep 0..STROKE for every chamber at station 0
  4. barrel spin sweep with a tool in the barrel
  5. key clearances, mass and centre of mass, reach, tip height
python3 toolhand_r2_checks.py -> toolhand_r2_checks.json
"""
import os, sys, json, math, itertools
import numpy as np
import manifold3d as mf
import toolhand_r2_cad as C
from toolhand_revolver_checks import bb_hit, ov, group, rest, gap, centroid

HERE = os.path.dirname(os.path.abspath(__file__))
P = C.P
TOL = 0.01
ALLOWED = {frozenset(p) for p in [
    ("worm", "hw_motor_sel"), ("worm", "hw_brg_worm"), ("worm", "cylinder"),
    ("pulley", "hw_motor_feed"), ("pulley", "hw_belt"), ("hw_motor_feed", "hw_brg_pulley"), ("roller", "hw_belt"), ("roller", "hw_axle_roller"),
] + [(f"pinion_{i}", f"hw_motor_spin_{i}") for i in range(4)] + [(f"pinion_{i}", "spindle") for i in range(4)] + [(f"hw_brg_pinion_{i}", f"hw_motor_spin_{i}") for i in range(4)]}


def pair_overlaps(asm, moving=None):
    hits = []; names = list(asm)
    for i, j in itertools.combinations(range(len(names)), 2):
        a, b = names[i], names[j]; ga, gb = asm[a][1], asm[b][1]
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


def sweep_hits(asm, gs, skip=()):
    mv = group(asm, gs); out = []
    for n, (m, g) in rest(asm, gs, skip).items():
        if any(frozenset((n, x)) in ALLOWED for x in [k for k, v in asm.items() if v[1] in gs]):
            continue
        v = ov(mv, m)
        if v > TOL:
            out.append((n, round(v, 3)))
    return out


def mass_props(asm, table):
    mass = {r["part"]: r["mass_g"] for r in table}
    tot, mom = 0.0, np.zeros(3)
    for n, (m, g) in asm.items():
        if n.startswith("cart"):
            k = int(n[4:]); mm = mass["cartridge%d" % k] + C.TOOLS[k][1]
        else:
            mm = mass.get(n, 0.0)
        if mm <= 0 or m.volume() <= 0:
            continue
        tot += mm; mom += mm * centroid(m)
    extra = sum(r["mass_g"] for r in table if r["part"].startswith(("magnets", "hall", "screws")))
    mom += extra * np.array([0.0, 0.0, 20.0]); tot += extra
    return tot, mom / tot


KG = 0.0980665
N20 = {30: (1100, 0.39), 100: (330, 1.3), 150: (220, 1.8)}      # ratio -> (no-load rpm, stall kg cm), Pololu 12 V HPCB
R_WIRE = 12.0 / 0.75                                              # ohm from the 0.75 A stall current at 12 V


def lewis(F, b, m, Y):
    return F / (b * m * Y)


def loads(m_g, com):
    g = 9.81; res = {}
    Ts = lambda r: N20[r][1] * KG                                  # N m
    # --- selector: worm on the wheel under the cylinder
    lam = math.degrees(math.atan(math.pi * 1.0 / (math.pi * P["worm_pd"])))
    for mu in (0.05, 0.1, 0.125, 0.2):
        rho = math.degrees(math.atan(mu)); e = math.tan(math.radians(lam)) / math.tan(math.radians(lam + rho))
        eb = math.tan(math.radians(lam - rho)) / math.tan(math.radians(lam)) if lam > rho else 0.0
        res["selector: worm mu %.3f: forward efficiency, backdrive efficiency (0 = self-locks, needs lead angle < atan(mu))" % mu] = [round(e, 2), round(eb, 2)]
    eta = math.tan(math.radians(lam)) / math.tan(math.radians(lam + math.degrees(math.atan(0.2))))
    T_wheel = Ts(30) * 15 * eta
    r_w = P["wheel_z"] * P["wheel_m"] / 2
    res["selector: worm lead angle (deg), efficiency at mu 0.2, self-locks only when mu > tan(lead) = %.3f (a lubricated or polished worm may backdrive: needs the home magnet/hall check or a detent)" % math.tan(math.radians(lam))] = [round(lam, 1), round(eta, 2), 0.2 > math.tan(math.radians(lam))]
    res["selector: wheel torque at motor stall (N m); needed for the cylinder (est. 0.02)"] = [round(T_wheel, 3), 0.02]
    res["selector: worm axial thrust at motor stall (N), carried by the collar on the gearbox face / 683ZZ"] = round(T_wheel / (r_w / 1000), 1)
    res["selector: wheel tooth stress at motor stall, z15 m1 b5, Y 0.222 (MPa)"] = round(lewis(T_wheel / (r_w / 1000), P["wheel_t"], 1.0, 0.222), 1)
    res["selector: gearbox torque at stall / 20 kg mm limit"] = round(Ts(30) / (20e-3 * g), 2)
    res["selector: turn 144 deg time (s), motor at 85 % of no-load, +0.10 s ramp"] = round(144.0 / (0.85 * N20[30][0] / 15 * 6) + 0.10, 2)
    res["selector: backlash est. 0.3 mm at the wheel pitch circle -> chamber position error (deg / mm at the ring)"] = [round(math.degrees(0.3 / r_w), 1), round(0.3 / r_w * C.E, 2)]
    res["selector: allowed chamber angle error to the bulkhead bore (bore - cartridge radial play 0.6 mm at ring radius 14.46) (deg)"] = round(math.degrees(0.6 / C.E), 1)
    res["selector: backlash margin (allowed - backlash)/allowed; about 4 %: only valid with one-sided approach + bore lead-in cone, tolerances not budgeted"] = round((math.degrees(0.6 / C.E) - math.degrees(0.3 / r_w)) / math.degrees(0.6 / C.E), 2)
    # --- feed: N20 100:1, 16T pulley PD 10.19
    r_p = P["pulley_pd"] / 2 / 1000
    F_stall = Ts(100) / r_p; v0 = N20[100][0] / 60 * 2 * math.pi * r_p * 1000
    res["feed: belt force at motor stall (N)"] = round(F_stall, 1)
    res["feed: no-load belt speed (mm/s)"] = round(v0, 0)
    res["feed: 8 N work push hold: share of stall torque / of the 25 % guideline"] = [round(8 / F_stall, 2), round(8 / F_stall / 0.25, 2)]
    I_hold = 8 / F_stall * 0.75
    res["feed: hold current (A) and winding heat (W) at 8 N push; continuous guideline 25%% of stall = %.2f W" % (0.25 ** 2 * 0.75 ** 2 * R_WIRE)] = [round(I_hold, 2), round(I_hold ** 2 * R_WIRE, 2)]
    res["feed: hold heat / continuous guideline (x)"] = round(I_hold ** 2 * R_WIRE / (0.25 ** 2 * 0.75 ** 2 * R_WIRE), 2)
    Fc0 = 8.0 * P["rod_x"] / (P["car_up"] - 3.0); F_adv = 8.0 + 0.2 * Fc0
    res["feed: advance under the 8 N push with rod bushing friction mu 0.2 (belt N), share of stall, current (A), heat (W), heat / guideline (x)"] = [round(F_adv, 1), round(F_adv / F_stall, 2), round(F_adv / F_stall * 0.75, 2), round((F_adv / F_stall * 0.75) ** 2 * R_WIRE, 2), round((F_adv / F_stall * 0.75) ** 2 / (0.25 * 0.75) ** 2, 2)]
    res["feed: 15 N pull on the lip is carried by the barrel's lip, not the belt"] = True
    arm = P["finger_x1"] - (P["finger_tip_r"] + 1.0); Z = P["finger_w"] * P["finger_t"] ** 2 / 6
    res["finger bending at 8 N / at feed stall (MPa)"] = [round(8 * arm / Z, 1), round(F_stall * arm / Z, 1)]
    M = 8.0 * P["rod_x"]; Fc = M / (P["car_up"] - 3.0)
    res["carriage: couple from the 8 N push 24 mm off the rods (N m); force each rod bushing (N); bearing stress (MPa), d3 x 11"] = [round(M / 1000, 3), round(Fc / 2, 1), round(Fc / 2 / (3.0 * 11.0), 2)]
    res["belt: 3 mm GT2, stall pull vs est. 35 N working tension"] = [round(F_stall, 1), 35.0]
    # --- spin: four N20 100:1, z12 -> z42 m0.8
    ratio = P["ring_z"] / P["pin_z"]; eta_g = 0.85; eta_pk = 0.95
    pin_r = C.PIN_PD / 2 / 1000; ring_r = C.RING_PD / 2 / 1000
    T_barrel_stall = 4 * Ts(100) * ratio * eta_pk                  # peak (stall) torque with the high efficiency 0.95; 0.85 is used for current and heat below
    F_t = Ts(100) / pin_r
    res["spin: barrel stall torque, four N20 at eta 0.95 (N m) / coupler design twist 1.9 (eta 0.85 gives %.2f)" % (4 * Ts(100) * ratio * eta_g)] = [round(T_barrel_stall, 2), 1.9]
    res["spin: no-load barrel speed (rpm)"] = round(N20[100][0] / ratio, 1)
    for nm, T, rpm in (("drill 0.15 N m", 0.15, 100), ("screw 0.30 N m", 0.30, 60), ("seat 1.00 N m", 1.00, 40)):
        w = N20[100][0] / ratio * max(0.0, 1 - T / T_barrel_stall)
        Tm = T / (4 * ratio * eta_g); share = Tm / Ts(100); I = share * 0.75 + 0.065
        res["spin %s: speed (rpm, wanted %d), meets the wanted speed, motor torque share of stall, current each (A), heat each (W), heat / continuous guideline (x)" % (nm, rpm)] = [round(w, 1), rpm, bool(w >= rpm), round(share, 2), round(I, 2), round(I ** 2 * R_WIRE, 2), round(I ** 2 / (0.25 * 0.75) ** 2, 1)]
    res["spin: pinion z12 m0.8 b6 tooth stress at one N20 stall, Y 0.2 (MPa) / ring z42 Y 0.36"] = [round(lewis(F_t, P["g_b"], P["g_m"], 0.2), 1), round(lewis(F_t, P["g_b"], P["g_m"], 0.36), 1)]
    res["spin: tangential force on a pinion at stall (N); shaft bending, simply supported 9 mm, load 5 mm from the gearbox face (MPa)"] = [round(F_t, 1), round(math.hypot(F_t, F_t * math.tan(math.radians(20))) * 5.0 * 4.0 / 9.0 / (math.pi * 3.0 ** 3 / 32), 1)]
    res["spin: pinion D-flat bearing at stall, flat 2 x 6 mm (MPa)"] = round(Ts(100) * 1000 / 1.2 / 12.0, 1)
    res["spin: gearbox torque at the seat move / 20 kg mm limit, with 4 / 2 / 1 pinions carrying the load"] = [round(1.0 / (n * ratio * eta_g) / (20e-3 * g), 2) for n in (4, 2, 1)]
    res["spin: gearbox torque at barrel stall / 20 kg mm limit (equal sharing)"] = round(Ts(100) / (20e-3 * g), 2)
    res["printed allowable used (MPa)"] = 30.0
    # --- barrel, cartridge (as rev 1 formulas at the 1.0 N m seat and the 1.52 N m stall)
    T_pk = T_barrel_stall * 1e3
    r_rib = P["sp_bore"] - P["rib_h"] / 2; F_rib = T_pk / r_rib / 2
    res["barrel ribs: shear / bearing at the R2 spin stall (MPa)"] = [round(F_rib / (P["rib_w"] * P["cart_L"]), 2), round(F_rib / (P["rib_h"] * P["cart_L"] * 0.8), 2)]
    res["hex shank bearing in the cartridge at the R2 spin stall, corner contact arm 1.86 mm (MPa)"] = round(T_pk / (6 * 1.86) / (P["hex_depth"] * 0.8 * 1.0), 2)
    # --- electrical
    stall = 6 * 0.75
    res["12 V pin: all six N20 stalled (A) / rating 5.2 A"] = [round(stall, 2), 5.2]
    res["12 V pin: typical screw-driving (4 spin motors at 20 % + feed holding 8 N + selector idle) (A)"] = round(4 * (0.2 * 0.75 + 0.065) + (8 / F_stall * 0.75 + 0.065) + 0.065, 2)
    # --- coupler
    tip_z = C.Z_SP0 + P["cart_L"] + max(t[2] for t in C.TOOLS)
    res["coupler: moment, arm flat, hand weight (N m)"] = round(m_g * 1e-3 * g * (com[2] + 8.1) * 1e-3, 3)
    res["coupler: moment from 5 N side load at the tip (N m)"] = round(5.0 * (tip_z + 8.1) * 1e-3, 2)
    res["coupler: twist at R2 spin stall (N m) / design twist 1.9"] = [round(T_barrel_stall, 2), round(T_barrel_stall / 1.9, 2)]
    # --- bearings: 5 N side load at the tip on the two 6704s
    zr, zf = C.Z_SP0 + 2.0, C.Z_FRONT + 2.0
    Mf = 5.0 * (tip_z - zf); Rr = Mf / (zf - zr); Rf = 5.0 + Rr
    res["barrel bearing loads from 5 N at the tip, rear / front (N)"] = [round(Rr, 1), round(Rf, 1)]
    zm = (C.Z_RGEAR[0] + C.Z_RGEAR[1]) / 2
    for nm, Tq in (("one-motor-stall pinions (all four at stall)", Ts(100)), ("1.0 N m seat move", 1.0 / (4 * ratio * eta_g))):
        Ft = Tq / pin_r; Fr = Ft * math.tan(math.radians(20)); fx = fy = 0.0
        for a in C.MOTOR_ANG:                                    # pinion at azimuth a pushes the ring: tangential (CCW) + radial (inward) components
            ar = math.radians(a); tx, ty = -math.sin(ar), math.cos(ar); rx, ry = -math.cos(ar), -math.sin(ar)
            fx += Ft * tx + Fr * rx; fy += Ft * ty + Fr * ry
        Fn = math.hypot(fx, fy); Rr2 = Fn * (C.Z_FRONT + 2.0 - zm) / (C.Z_FRONT - C.Z_SP0); Rf2 = Fn - Rr2
        res["barrel bearing loads from the unbalanced gear forces (four pinions at 90/150/210/270 deg), %s: net force (N), rear, front bearing (N)" % nm] = [round(Fn, 1), round(Rr2, 1), round(Rf2, 1)]
    return res


def main():
    res = {}
    park = C.assembly()
    res["1 static overlaps at park (mm3)"] = pair_overlaps(park)
    hits = {}
    for phi in np.arange(-144.0, 144.01, 3.0):
        h = sweep_hits(C.assembly(phi=float(phi)), {"cylinder"} | {"cart%d" % k for k in range(P["n"])})
        if h:
            hits[float(phi)] = h
    res["2 cylinder turn sweep -144..144 deg: hits"] = hits
    feed = {}
    for sel in range(P["n"]):
        for s in np.arange(0.0, C.STROKE + 0.01, 1.0):
            h = [x for x in sweep_hits(C.assembly(sel=sel, s=float(s)), {"carriage", "cart%d" % sel}) if x[0] != "cart%d" % sel]
            if h:
                feed.setdefault(sel, []).append((float(s), h))
    res["3 feed sweep 0..%g mm, each chamber: hits" % C.STROKE] = feed
    spin = {}
    for sel in range(P["n"]):
        for a in np.arange(0.0, 360.0, 10.0):
            h = sweep_hits(C.assembly(sel=sel, s=C.STROKE, spin=float(a)), {"barrel", "cart%d" % sel}, skip=("hw_brg_barrel_rear", "hw_brg_barrel_front"))
            if h:
                spin.setdefault(sel, []).append((float(a), h))
    res["4 barrel spin sweep, each tool in the barrel: hits"] = spin
    A = C.assembly(); D = C.assembly(s=C.STROKE)
    cyl = A["cylinder"][0]
    tails = mf.Manifold.batch_boolean([A["cart%d" % k][0] for k in range(1, 5)], mf.OpType.Add)
    res["5 min gaps (mm)"] = {
        "stored neck to C-rail": gap(tails, A["rail"][0]),
        "stored flange to selector motor": gap(tails, A["hw_motor_sel"][0]),
        "stored flange to worm": gap(tails, A["worm"][0]),
        "cylinder to posts": min(gap(cyl, A["hw_post_%d" % i][0]) for i in range(3)),
        "cylinder to carriage": gap(cyl, A["carriage"][0]),
        "cylinder wheel to worm tower": gap(cyl, A["rear_plate"][0]),
        "cylinder front face to bulkhead": gap(cyl - C.cyl(P["pin_r"] + 0.5, C.Z_CYL1 - 1, 130, (C.CX, 0)), A["bulkhead"][0]),
        "cylinder to selector motor": gap(cyl, A["hw_motor_sel"][0]),
        "deployed flange to bulkhead bore (radial)": gap(D["cart0"][0], D["bulkhead"][0]),
        "carriage to C-rail": gap(A["carriage"][0], A["rail"][0]),
        "carriage at park to rear plate / pedestal": gap(A["carriage"][0], A["rear_plate"][0]),
        "carriage at park to roller": gap(A["carriage"][0], A["roller"][0]),
        "carriage at park to belt": gap(A["carriage"][0], A["hw_belt"][0]),
        "deployed carriage to housing_top": gap(D["carriage"][0], D["housing_top"][0]),
        "deployed carriage to pulley": gap(D["carriage"][0], D["pulley"][0]),
        "deployed carriage to feed motor sleeve (housing_top)": gap(D["carriage"][0], D["housing_top"][0]),
        "deployed carriage to housing": gap(D["carriage"][0], D["housing"][0]),
        "deployed finger to spindle rear face": gap(D["carriage"][0], D["spindle"][0]),
        "ring gear to housing tubes": gap(A["spindle"][0], A["housing"][0]),
        "ring gear to housing_top plate": gap(A["spindle"][0], A["housing_top"][0]),
        "pinion to housing_top": min(gap(A["pinion_%d" % i][0], A["housing_top"][0]) for i in range(4)),
        "pinion to housing tube": min(gap(A["pinion_%d" % i][0], A["housing"][0]) for i in range(4)),
        "feed motor to ring gear": gap(A["hw_motor_feed"][0], A["spindle"][0]),
        "pulley to ring gear": gap(A["pulley"][0], A["spindle"][0]),
        "belt to ring gear": gap(A["hw_belt"][0], A["spindle"][0]),
        "belt to housing_top": gap(A["hw_belt"][0], A["housing_top"][0]),
        "deployed tool to housing_top": gap(D["cart0"][0], D["housing_top"][0]),
        "xiao to cylinder": gap(A["hw_xiao"][0], cyl),
    }
    res["5b worm crest to rear plate (mm)"] = gap(A["worm"][0], A["rear_plate"][0])
    res["5c printed parts that are more than one solid (must be empty)"] = {n: len(m.decompose()) for n, (m, g) in A.items() if not n.startswith(("hw_", "cart")) and len(m.decompose()) > 1 and n not in ("tool0", "tool1", "tool2", "tool3", "tool4")}
    # misalignment: the fed cartridge offset sideways (chamber angle error x 14.46 mm) through the bulkhead bore and the barrel
    mis = {}
    for dy in (0.25, 0.5, 0.75, 1.0):
        bad = []
        for sgn in (1, -1):
            for s in (0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 40.0, 44.0, 45.0, 46.0, 47.0):
                Dm = C.assembly(sel=0, s=s) if s > 0 else C.assembly(sel=0, s=1e-3)
                cart = Dm["cart0"][0].translate([0, sgn * dy, 0])
                for nm in ("bulkhead", "spindle", "rail", "carriage"):
                    if nm == "carriage" and s == 0.0: continue
                    v = ov(cart, Dm[nm][0])
                    if v > TOL: bad.append((sgn * dy, s, nm, round(v, 2)))
        mis[dy] = len(bad)
    res["5d fed cartridge held rigidly offset sideways by dy (mm) through chamber, bulkhead bore and into the barrel lead-in cone (stroke 0..47 mm, cartridge tip 2 mm into the 3 mm cone) -> overlapping cases; 0.76 mm = 3 deg chamber error. Past the cone the 0.2 mm bore clearance relies on the cartridge sliding in its 0.3 mm chamber play, which a rigid offset cannot show"] = mis
    table = C.part_table()
    m0, c0 = mass_props(A, table); m1, c1 = mass_props(D, table)
    res["mass (g)"] = round(m0, 1)
    res["centre of mass, parked (x, y, z mm)"] = [round(v, 1) for v in c0]
    res["centre of mass, tool 0 out (x, y, z mm)"] = [round(v, 1) for v in c1]
    tip = C.Z_SP0 + P["cart_L"] + max(t[2] for t in C.TOOLS)
    rmax = 0.0; top = 0.0
    for asm in [C.assembly(phi=float(p)) for p in (0.0, 36.0)] + [D]:
        for n, (m, g) in asm.items():
            me = m.to_mesh(); V = np.asarray(me.vert_properties)[:, :3]
            rmax = max(rmax, float(np.hypot(V[:, 0], V[:, 1]).max()))
            if not n.startswith(("cart", "tool")) and n != "hw_rod_0":
                top = max(top, float(V[:, 2].max()))
    res["tool tip from the hand base (mm)"] = tip
    res["widest reach from the axis (mm)"] = round(rmax, 1)
    res["body top (mm, without tools)"] = round(top, 1)
    res["loads"] = loads(m0, c0)
    ok = not res["1 static overlaps at park (mm3)"] and not hits and not feed and not spin and not res["5c printed parts that are more than one solid (must be empty)"]
    res["all interference checks pass"] = ok
    json.dump(res, open(os.path.join(HERE, "toolhand_r2_checks.json"), "w"), indent=1, default=str)
    summ = {k: ({kk: len(vv) for kk, vv in v.items()} if isinstance(v, dict) and k[0] in "234" else v) for k, v in res.items() if k != "loads"}
    summ["loads"] = res["loads"]
    print(json.dumps(summ, indent=1, default=str))


if __name__ == "__main__":
    main()
