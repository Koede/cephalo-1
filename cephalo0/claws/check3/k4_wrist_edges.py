"""check3 k4: does the 3 x M2 bolt circle sit in solid claw material?  Own boolean test on the earlier claw solid (leg_cad/s1_lib claw_world 'bc'), closed pose.
For each screw: fraction of a ring (clearance hole edge + 1.0 mm / counterbore edge + 1.0 mm) that is actually claw material, and the claw material present around the hole."""
import sys, os, math, json
sys.dont_write_bytecode = True; os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad"); sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/check3")
import numpy as np, manifold3d as mf
from s1_lib import claw_world, rotz, vol
from k2_cad import cyl, GEO
A = np.array([GEO["a_c"], GEO["z_pin"]]); cl = rotz(claw_world("bc", GEO), -45.0); RB = 5.2; out = {}
bb = cl.bounding_box(); out["claw_bbox_local_u_t_z"] = [round(float(x), 1) for x in bb]
for ang in (0.0, 120.0, 240.0):
    c = A + RB * np.array([math.cos(math.radians(ang)), math.sin(math.radians(ang))])
    def ring(r0, r1, t0, t1):
        full = vol(cyl(c, t0, t1, r1) - cyl(c, t0 - 1, t1 + 1, r0)); have = vol((cyl(c, t0, t1, r1) - cyl(c, t0 - 1, t1 + 1, r0)) ^ cl); return round(have / full, 3), round(full, 1)
    out[f"screw_{int(ang)}"] = dict(centre_uz=[round(float(c[0]), 2), round(float(c[1]), 2)], wall_ring_hole_1p1_to_2p1_t7p3_12p4=ring(1.1, 2.1, 7.3, 12.4), wall_ring_hole_1p1_to_3p1=ring(1.1, 3.1, 7.3, 12.4),
                                    cbore_ring_2p1_to_3p1_t12p4_16=ring(2.1, 3.1, 12.4, 16.0), hole_column_solid_frac=round(vol(cyl(c, 7.3, 12.4, 1.1) ^ cl) / vol(cyl(c, 7.3, 12.4, 1.1)), 3), cbore_column_solid_frac=round(vol(cyl(c, 12.4, 16.0, 2.1) ^ cl) / vol(cyl(c, 12.4, 16.0, 2.1)), 3))
    print(ang, out[f"screw_{int(ang)}"], flush=True)
json.dump(out, open("/home/user/cephalo-1/cephalo0/claws/check3/k4_results.json", "w"), indent=1); print(out["claw_bbox_local_u_t_z"])
