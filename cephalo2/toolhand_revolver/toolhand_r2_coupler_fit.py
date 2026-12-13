"""R2 (all N20) variant of toolhand_revolver_coupler_fit.py. Revolver tool hand on the coupler rev B.7 hand base (the one hand3 uses): clocking, screws, seat, collar room.  (2026-12-03)
The tool hand bolts to the hand base exactly as hand3's pack plate does (coupler_hand3_fit.py): 4 x M3 x 8 DIN 7991 from the
hand side into the hand base's heat-set inserts (r 13, az 50 / 170 / 240 / 355 in connector coordinates).
Connector frame: z into the arm, hand base bottom face at z_flange[0] = -8.1.  Tool-hand frame: z = 0 at that face, +z away
from the arm.  So z_hand = -8.1 - z_conn, and the tool hand is turned by DELTA about the axis.
python3 toolhand_r2_coupler_fit.py -> toolhand_r2_coupler_fit.json
"""
import os, sys, json, math
import numpy as np
import manifold3d as mf
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
_cwd = os.getcwd(); os.chdir(os.path.dirname(HERE))
import handmount_b as HB
os.chdir(_cwd)
import toolhand_r2_cad as C

ZF = HB.P["z_flange"][0]


def to_hand(m, delta):
    """connector frame -> tool-hand frame (tool hand turned by delta relative to the coupler)."""
    return m.scale([1, 1, -1]).translate([0, 0, ZF]).rotate([0, 0, -float(delta)])


def screw_xy(az, delta):
    return HB.at(HB.P["hand_screw_r"], az - delta)


def screw_solid(x, y):
    """M3 x 8 DIN 7991: head cone dia 6.0 -> 3.0 over z 3.0 .. 1.3 (flush with the plate top), shank to z -5.0 (5 into the insert)."""
    t = C.P["plate_t"]
    return mf.Manifold.cylinder(1.7, 1.5, 3.0, 24).translate([x, y, t - 1.7]) + C.cyl(1.5, -5.0, t - 1.69, (x, y), 16)


def screw_hole(x, y):
    t = C.P["plate_t"]
    return C.cyl(1.7, -1, t + 1, (x, y), 24) + mf.Manifold.cylinder(1.75, 1.6, 3.1, 24).translate([x, y, t - 1.75])


def scan(others, plate):
    """For each clocking: (a) every screw seat lies in solid plate (no lightening hole, centre hole or edge within 3.3 mm),
    (b) height of free access above each head (driver r 3.0) before it meets another part."""
    rows = []
    for d in range(0, 360, 1):
        seat_ok, access = True, []
        for az in HB.P["hand_screw_az"]:
            x, y = screw_xy(az, d)
            col = C.cyl(3.3, 0.2, C.P["plate_t"] - 0.2, (x, y), 32)
            if (col - plate).volume() > 0.05:
                seat_ok = False
            h = 0.0
            for z in np.arange(3.0, 40.0, 1.0):
                if (C.cyl(3.0, z, z + 1.0, (x, y), 24) ^ others).volume() > 0.01:
                    break
                h = z + 1.0 - 3.0
            access.append(h)
        rows.append((d, seat_ok, access))
    return rows


def main():
    B = C.base(); A = C.assembly()
    d0 = C.DELTA; C.DELTA = None                                                   # scan with an undrilled plate
    C.hand_screws = lambda: []
    plate0 = C.rear_plate(); C.DELTA = d0
    raised = plate0 ^ C.cyl(80.0, C.P["plate_t"] + 0.01, 60.0, n=96)                # pillars, pedestal, post sockets fused to the plate
    others = mf.Manifold.batch_boolean([m for n, (m, g) in A.items() if n != "rear_plate"] + [raised], mf.OpType.Add)
    rows = scan(others, plate0)
    hard = scan(raised, plate0)                                                    # a head under a fused feature cannot be fitted at all
    hard_ok = {r[0] for r in hard if r[1] and min(r[2]) >= 6.0}
    ok = [r for r in rows if r[1] and r[0] in hard_ok]
    # prefer every head reachable from above with the cylinder fitted (access >= 25 mm reaches past the selector servo),
    # then the most total access, then the middle of a run
    best = max(ok, key=lambda r: (sum(1 for h in r[2] if h >= 25.0), sum(r[2])))
    good = [r[0] for r in ok if sum(1 for h in r[2] if h >= 25.0) == sum(1 for h in best[2] if h >= 25.0) and sum(r[2]) >= sum(best[2]) - 1e-6]
    runs, cur = [], [good[0]]
    for g in good[1:]:
        if g == cur[-1] + 1:
            cur.append(g)
        else:
            runs.append(cur); cur = [g]
    runs.append(cur)
    run = max(runs, key=len); delta = run[len(run) // 2]
    acc = [r for r in rows if r[0] == delta][0][2]
    names_gone = [n for n in A if n == "cylinder" or n.startswith("cart") or n == "rail"]
    others2 = mf.Manifold.batch_boolean([m for n, (m, g) in A.items() if n != "rear_plate" and n not in names_gone] + [raised], mf.OpType.Add)
    acc2 = []
    for az in HB.P["hand_screw_az"]:
        x, y = screw_xy(az, delta); h = 0.0
        for z in np.arange(3.0, 60.0, 1.0):
            if (C.cyl(3.0, z, z + 1.0, (x, y), 24) ^ others2).volume() > 0.01:
                break
            h = z + 1.0 - 3.0
        acc2.append(h)
    # plate with its screw holes, and the screws, at that clocking
    holes = mf.Manifold.batch_boolean([screw_hole(*screw_xy(az, delta)) for az in HB.P["hand_screw_az"]], mf.OpType.Add)
    plate = plate0 - holes
    screws = mf.Manifold.batch_boolean([screw_solid(*screw_xy(az, delta)) for az in HB.P["hand_screw_az"]], mf.OpType.Add)
    hb = to_hand(HB.hand_base(), delta)
    coll_locked = to_hand(HB.collar(0.0), delta); coll_open = to_hand(HB.collar(-HB.P["twist"]), delta)
    sock = to_hand(HB.arm_socket(), delta); nose = to_hand(HB.nose_ring(), delta)
    bullets = mf.Manifold.batch_boolean([to_hand(b, delta) for b in HB.male_bullets()], mf.OpType.Add)
    th = {n: (plate if n == "rear_plate" else m) for n, (m, g) in A.items()}
    th_all = mf.Manifold.batch_boolean(list(th.values()), mf.OpType.Add)
    v = lambda a, b: round(float((a ^ b).volume()), 3)
    res = {}
    res["clocking scan: clockings (deg) where all 4 screw seats lie in solid plate and no fused plate feature covers a head"] = len(ok)
    res["clocking chosen DELTA (deg)"] = delta
    res["DELTA built into the CAD (toolhand_r2_cad.DELTA)"] = C.DELTA
    res["free run of equally good clockings (deg)"] = [run[0], run[-1]]
    res["free driver access above each screw head at DELTA, everything fitted (mm, az 50/170/240/355)"] = acc
    res["free driver access with the cylinder, cartridges and rail lifted off (mm)"] = acc2
    res["screws x plate (mm3, must be ~0: countersunk seats)"] = v(screws, plate)
    res["screws x other tool-hand parts (mm3)"] = v(screws, others)
    res["screw shank into the hand base inserts (mm)"] = 5.0
    res["tool hand x hand base (mm3)"] = v(th_all, hb)
    res["tool hand x collar locked / open (mm3)"] = [v(th_all, coll_locked), v(th_all, coll_open)]
    res["tool hand x arm socket / nose ring (mm3)"] = [v(th_all, sock), v(th_all, nose)]
    res["tool hand x male bullets, if fitted (mm3)"] = v(th_all, bullets)
    # seat: contact between the hand base's bottom face and the plate's bottom face
    s_hb = hb.slice(-0.05); s_pl = plate.slice(0.05)
    res["seat contact area (mm2) / hand base bottom face area (mm2)"] = [round((s_hb ^ s_pl).area(), 1), round(s_hb.area(), 1)]
    res["gap: collar bottom to tool-hand plate (mm)"] = round(-coll_locked.bounding_box()[5], 2)
    # wire path: the pin board's wires leave the hand base through its centre bore (r 3.5) and turn pocket (r 4.5)
    res["centre wire hole in the plate (r mm) / hand base bore, turn pocket (r mm)"] = [4.6, 3.5, HB.P["r_wire_cb"]]
    # collar grip room: azimuths where nothing of the tool hand stands outside r 26 below z 20 (the collar is r 28.3)
    low = th_all ^ C.cyl(80.0, 0.0, 20.0, n=96) - C.cyl(26.0, -1, 21, n=96)
    me = low.to_mesh(); V = np.asarray(me.vert_properties)[:, :3]
    blocked = np.zeros(360, bool)
    if len(V):
        az = (np.degrees(np.arctan2(V[:, 1], V[:, 0])) + 360) % 360
        for a in az:
            blocked[int(a) % 360] = True
        # fill between vertices of each solid (coarse): dilate by the largest vertex spacing seen
        for _ in range(4):
            blocked = blocked | np.roll(blocked, 1) | np.roll(blocked, -1)
    free = int((~blocked).sum())
    res["collar grip room: azimuth free of tool-hand parts outside r 26, z 0..20 (deg of 360)"] = free
    # coupler stresses from the tool hand's worst working case (hand formulas from handmount_b.stresses)
    import toolhand_r2_checks as K
    table = C.part_table(); m0, c0 = K.mass_props(A, table)
    tip = C.Z_SP0 + C.P["cart_L"] + max(t[2] for t in C.TOOLS)
    M = 5.0 * (tip - ZF) * 1e-3 + m0 * 1e-3 * 9.81 * (c0[2] - ZF) * 1e-3
    res["worst working bending at the coupler (N m): 5 N side load at the tip + hand weight, arm flat"] = round(M, 2)
    res["coupler rev B design load (N m)"] = 9.4
    res["coupler stresses at that load"] = HB.stresses(M, 5.0 + m0 * 1e-3 * 9.81)
    _tw = [v for k, v in json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "toolhand_r2_checks.json")))["loads"].items() if k.startswith("spin: barrel stall torque")][0][0]   # from the checks (run them first)
    res["coupler twist at spin stall (N m) / rev B design twist (N m)"] = [_tw, 1.9]
    res["all fit checks pass"] = bool(res["screws x plate (mm3, must be ~0: countersunk seats)"] < 0.05 and res["screws x other tool-hand parts (mm3)"] < 0.01
                                     and res["tool hand x hand base (mm3)"] < 0.01 and max(res["tool hand x collar locked / open (mm3)"]) < 0.01
                                     and max(res["tool hand x arm socket / nose ring (mm3)"]) < 0.01)
    json.dump(res, open(os.path.join(HERE, "toolhand_r2_coupler_fit.json"), "w"), indent=1, default=float)
    print(json.dumps(res, indent=1, default=float))
    return delta


if __name__ == "__main__":
    main()
