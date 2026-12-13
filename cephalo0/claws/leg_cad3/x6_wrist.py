"""SUPERSEDED for loads by x10_corrections.py (this script uses a_c = 28 in the load arithmetic and omits the claw-weight moment; its geometry block uses a_c = 29).  leg_cad3 x6: wrist joint redo.  Sprocket W (aluminium [assumed]) has a flange OUTSIDE the chain layer; three 2 mm steel dowels pressed into the +t claw wall engage it on a 7 mm circle (pattern 270/30/150 deg: none points at the block top).
No counterbored screws, so no 'bearing length lost to a counterbore'.  [calc] + [CAD] breakout rings.  Uses the c28_9 configuration (WC 8.61, a_c 28, tc 9)."""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad3")
from x0_lib import *
G = 9.81
WC, A_C, TC = FINAL['WC'], FINAL['a_c'], FINAL['tc']
geo = dict(GEO_NEW, a_c=A_C); ly = layers(WC, TC)
st = json.load(open(RES3 + "/x4_stance_mass.json")); tq = st["statics_4kg_mu0p4"]
claw, info = claw3(geo, ly)
Tslack = 20.0
res = dict(tags="[calc] arithmetic; [CAD] manifold3d breakout rings; dowel 2 mm steel, flange aluminium, PETG allowables 19 to 44 MPa [repo review]", layers=ly, claw_slot_and_walls_t=info)
res["geometry"] = dict(dowel_circle_r_mm=W_BOLT_R, dowel_angles_deg=DOWEL_ANG, dowel_d_mm=DOWEL_D, flange_r_mm=W_FLANGE_R, flange_t_mm=W_FLANGE_T, ligament_flange_edge_to_hole_mm=W_FLANGE_R - W_BOLT_R - DOWEL_D / 2, ligament_bore_to_hole_mm=W_BOLT_R - DOWEL_D / 2 - 2.05,
                       block_top_above_pin_mm=10.0, highest_hole_top_above_pin_mm=W_BOLT_R * math.sin(math.radians(30)) + DOWEL_D / 2 + 1.0)
out = {}
for lab, key in (("4kg_4legs", "4legs"), ("4kg_3legs", "3legs")):
    M = tq[key]["wrist_Nm"] * 1000.0                         # N mm
    Ft = M / RP; axle = Ft + 2 * Tslack; Fd_eq = M / (3 * W_BOLT_R); Fd_two = M / (2 * W_BOLT_R)
    sh = lambda F: F / (math.pi * DOWEL_D ** 2 / 4)
    flange_len, wall_len = W_FLANGE_T, 4.0
    bear = lambda F, l: F / (DOWEL_D * l)
    arm_link_w = abs(mid(ly["link2"]) - mid(ly["stage2"])); t_minus_support = (info["slot_t"][0] - 6.0); t_plus_support = info["slot_t"][1] + 2.0
    L_sup = t_plus_support - t_minus_support
    R_pin = axle * arm_link_w / L_sup; M_pin = R_pin * (mid(ly["link2"]) - t_minus_support)
    out[lab] = dict(wrist_moment_Nm=M / 1000, chain_tangential_N=Ft, chain_pull_on_pin_N=axle, dowel_force_equal_N=Fd_eq, dowel_force_two_carry_N=Fd_two,
                    dowel_shear_MPa_equal=sh(Fd_eq), dowel_shear_MPa_two=sh(Fd_two), dowel_bending_MPa_two=32 * (Fd_two * (W_FLANGE_T / 2 + 0.2)) / (math.pi * DOWEL_D ** 3),
                    bearing_wall_PETG_MPa=dict(equal=bear(Fd_eq, wall_len), two=bear(Fd_two, wall_len)), bearing_wall_safety_vs_19=dict(equal=19.0 / bear(Fd_eq, wall_len), two=19.0 / bear(Fd_two, wall_len)),
                    bearing_flange_if_PETG_MPa=dict(equal=bear(Fd_eq, flange_len), two=bear(Fd_two, flange_len)), bearing_flange_if_PETG_safety_vs_19=dict(equal=19.0 / bear(Fd_eq, flange_len), two=19.0 / bear(Fd_two, flange_len)),
                    pin_reaction_each_wall_N=R_pin, pin_bending_Nmm=M_pin, pin_bending_MPa=32 * M_pin / (math.pi * 4.0 ** 3), pin_safety_vs_450=450.0 / (32 * M_pin / (math.pi * 4.0 ** 3)),
                    link2_on_bush_MPa=axle / (5.2 * 3.0), link2_on_bush_safety_vs_19=19.0 / (axle / (5.2 * 3.0)), arm_link2_to_sprocket_mm=arm_link_w, support_span_mm=L_sup,
                    chain_safety_vs_WLL_623N=623.0 / (Ft + Tslack))
res["loads"] = out
# ---- breakout rings in the CAD claw (world frame), around each dowel hole and the pin bore
def ring_fraction(pu, pz, t0, t1, r0, r1):
    ann = rotz(cyl_t((pu, pz), t0, t1, r1, 48) - cyl_t((pu, pz), t0 - 1, t1 + 1, r0, 48), 45.0)
    return vol(ann ^ claw) / vol(ann)
rows = {}
s1 = info["slot_t"][1]
for ang in DOWEL_ANG:
    pu, pz = A_C + W_BOLT_R * math.cos(math.radians(ang)), geo["z_pin"] + W_BOLT_R * math.sin(math.radians(ang))
    rows[f"dowel_{int(ang)}"] = {f"r{r0}-{r1}": round(ring_fraction(pu, pz, s1 + 0.05, s1 + 3.95, r0, r1), 3) for r0, r1 in ((1.05, 2.05), (1.05, 3.05), (1.05, 4.05))}
pu, pz = A_C, geo["z_pin"]
rows["pin_bore_minus_t_wall"] = {f"r{r0}-{r1}": round(ring_fraction(pu, pz, info["slot_t"][0] - 12.0, info["slot_t"][0] - 0.05, r0, r1), 3) for r0, r1 in ((2.1, 4.1), (2.1, 6.1), (2.1, 8.1))}
rows["pin_bore_plus_t_wall"] = {f"r{r0}-{r1}": round(ring_fraction(pu, pz, s1 + 0.05, s1 + 3.95, r0, r1), 3) for r0, r1 in ((2.1, 4.1), (2.1, 6.1), (2.1, 8.1))}
res["breakout_ring_solid_fraction_in_claw"] = rows
res["breakout_note"] = "fraction of an annulus around each hole that is material of the claw CAD; 1.0 = fully surrounded by wall.  The earlier M2 screw pattern had hole columns about 78 percent solid and one hole ring only 60 percent solid."
# ---- stack check: how far the wrist stack sits from the claw's flat wall at the nearest point (inner wall |t| = u - 2.83)
ring_u_min = A_C - (RP + PLATE_H / 2); res["wall_margin"] = dict(chain2_ring_u_min_mm=ring_u_min, inner_wall_t_there_mm=ring_u_min - 2.0 * math.sqrt(2.0) / 1.0 * 1.0, chain2_t_max_mm=ly["stage2"][1], margin_mm=(ring_u_min - 2.0 * math.sqrt(2.0)) - ly["stage2"][1],
    note="the flat meridian walls are planes t = +/- u; 2 mm thick measured normal to the plane = 2.83 mm in t.  Margin is negative when the chain ring pokes through the wall (relief window)")
save3("x6_wrist", res)
print(json.dumps(res["loads"]["4kg_4legs"], indent=0)[:1800]); print(json.dumps(res["loads"]["4kg_3legs"])[:900]); print(json.dumps(rows)); print(res["geometry"]); print(res["wall_margin"])
