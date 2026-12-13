import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad4")
from y0_lib import *
geo = dict(GEO_NEW, a_c=FINAL["a_c"]); ly = layers(FINAL["WC"], FINAL["tc"])
env = Env3(DP_NEW, geo, ly, tens=dict(s1=(3.22, 3.22), s2=(2.47, 2.47)), lock=dict(which=("shoulder", "elbow")), label="chk")
out = {}
# (a) lug vs the dome floor, rib vs the dome shell, housing/servo vs inner skin
for t in (0.0, 1.0):
    k, sol = env.sol(t); lug = to_world(sol["lug_S"][0], 0); rib = to_world(sol["lock_rib_shoulder"][0], 0)
    out[f"t{t}"] = dict(lug_x_dome=vol(lug ^ env.dome), lug_volume=vol(lug), rib_x_dome=vol(rib ^ env.dome), rib_volume=vol(rib),
                        rib_outside_R150=vol(rib - env.ball), sprocketS_x_dome=vol(to_world(sol["sprocket_S"][0], 0) ^ env.dome),
                        shoulder_housing_servo_outside_inner_skin=vol(union([to_world(sol[n][0], 0) for n in ("lock_housing_shoulder", "lock_servo_shoulder")]) - sphere(R - WALL, NSEG)))
# (b) key in keyway: overlap of sprocket_W with the claw, min wall at the keyway (normal to the outer lune plane)
k, sol = env.sol(1.0); T = (k["du"], k["dz"]); cw = claw_pos(env.claw0, *T, 0)
out["wrist_fit"] = dict(sprocket_W_x_claw=vol(to_world(sol["sprocket_W"][0], 0) ^ cw), pin_x_claw=vol(to_world(sol["wrist_pin"][0], 0) ^ cw))
a_c = geo["a_c"]; s1 = env.claw_info["slot_t"][1]; kw = env.claw_info["keyway_t"]
out["keyway"] = dict(keyway_t_mm=kw, keyway_u_half_mm=KEY_W / 2 + KEYWAY_CLR, ligament_t_at_minus_u_edge_mm=(a_c - KEY_W / 2 - KEYWAY_CLR) - kw[1], ligament_normal_mm=((a_c - KEY_W / 2 - KEYWAY_CLR) - kw[1]) / math.sqrt(2),
                     key_bar_mm=(KEY_W, KEY_H, KEY_Z1 - KEY_Z0), flange_r_mm=W_FLANGE_R, wall_inner_t_at_flange_edge=(a_c - W_FLANGE_R) - 2.83, flange_t_max=ly["stage2"][1] + GAP + W_FLANGE_T)
# (c) wall margin for chain 2 ring and the +t wall (normal distance), claw only
c2_ring = cyl_t((a_c, geo["z_pin"]), ly["stage2"][0], ly["stage2"][1], RP + PLATE_H / 2)   # true plate-edge envelope 12.2 mm (was R_OD 10.6: weaker than the claim)
cl_c = env.claw0
ring_w = rotz(c2_ring, 45.0)
out["chain2_ring_vs_claw_overlap_mm3"] = vol(ring_w ^ cl_c)
save4("y2_checks", out); print(json.dumps(out, indent=1))
