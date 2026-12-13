"""Step 1, extra tables.  python3 s1b_extra.py -> results/s1b_extra.json  (about 40 s)
 (a) lowest point of the FREE arm for the up-bend request (native curl) at several root swings, with the heading of the first free segment;
 (b) how much reverse bend B would need to leave going up (not down);
 (c) what sets the swing: a full-curl leg (the stowed arm turned rigidly about its root hinge) reaches the floor line only at one root swing, which depends on the height of the hinge
     (planar arc model, checked against the CAD at the two real roots);
"""
import os, sys, json, math
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import legs_lib as L
G = L.GRP; out = {}
def r1(x, n=1): return round(float(x), n)

# (a) free-arm lowest point and tip, native curl, A and B
rows = []
for g in "AB":
    root = G[g]["root"]; n = L.Pa(g)["n_seg"]
    for r in (12.0, 0.0):
        for sw in ([0.0, -20.0, -40.0, -54.2, -63.2, -80.0, -100.0] if g == "A" else [0.0, -30.0, -60.0, -80.0, -105.9, -125.0]):
            d = L.deltas(g, sw, r); free = L.posed(g, d, only=list(range(root, n))); V = np.concatenate([L.verts(m) for m in free])
            pts, hd = L.centerline(g, d)
            rows.append(dict(group=g, curl=r, swing=sw, h0=r1(hd[root]), free_zmin=r1(V[:, 2].min()), tip_x=r1(pts[-1][0]), tip_z=r1(pts[-1][2]), rmax=r1(np.hypot(V[:, 0], V[:, 1]).max())))
out["native_up_family"] = rows
# the lowest point of the whole ball is the pole at z = -150; the A root pin is at z = -85.5 and the B root pin at z = -61.0
out["hinge_pin_z"] = dict(A=r1(L.J0.pin_points(L.Pa("A"))[2][1]), B=r1(L.J0.pin_points(L.Pa("B"))[0][1]))

# (b) B: reverse bend needed to leave going up
b_rows = []
for r in (-12.0, -18.0, -24.0, -30.0, -36.0):
    rts, xs, zs = L.solve_root_for_floor("B", r, n=91)
    for x in rts:
        d = L.deltas("B", x, r); pts, hd = L.centerline("B", d); m = L.metrics("B", d)
        b_rows.append(dict(curl=r, swing=r1(x, 2), h0=r1(hd[0]), foot_r=r1(m["foot_r"])))
out["B_reverse_needed"] = b_rows
a_rows = []
for r in (-12.0, -15.0, -18.0, -24.0, -30.0):
    rts, xs, zs = L.solve_root_for_floor("A", r, n=91)
    for x in rts:
        d = L.deltas("A", x, r); pts, hd = L.centerline("A", d); m = L.metrics("A", d)
        a_rows.append(dict(curl=r, swing=r1(x, 2), h0=r1(hd[2]), foot_r=r1(m["foot_r"])))
out["A_reverse_needed"] = a_rows

# (c) planar arc model: the stowed arc (R 150, centre C) turned cw by a about the pin point H (depth e below the skin at polar angle phi); the lowest point of the skin is C'z - R when the arc contains the bottom
def arc_swing(phi, e, zfloor=L.Z_FLOOR):
    a = math.radians(phi); H = np.array([(150 - e) * math.sin(a), -(150 - e) * math.cos(a)]); v = -H            # pin point to centre
    b0 = math.degrees(math.atan2(v[1], v[0])); d = np.linalg.norm(v)
    # lowest skin point = C'z - 150, C'z = Hz + d sin(b0 - alpha)
    target = zfloor + 150.0
    s = (target - H[1]) / d
    if abs(s) > 1: return None
    al1 = b0 - math.degrees(math.asin(s)); al2 = b0 - (180 - math.degrees(math.asin(s)))
    res = [al for al in (al1, al2) if 0 < al < 180]
    if not res: return None
    al = min(res); cz = H[1] + d * math.sin(math.radians(b0 - al)); cx = H[0] + d * math.cos(math.radians(b0 - al))
    return dict(phi=phi, e=e, swing=-r1(al, 1), foot_x=r1(cx), arc_covers_bottom=True)
t = []
for phi in (30, 42, 54, 66, 78):
    for e in (4.5, 0.0):
        t.append(arc_swing(phi, e))
out["root_height_table"] = t
json.dump(out, open(os.path.join(HERE, "results", "s1b_extra.json"), "w"), indent=1, default=float)
for k, v in out.items(): print(k, json.dumps(v)[:1500])
