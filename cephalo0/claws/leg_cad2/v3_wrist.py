"""leg_cad2 v3 (P3): wrist torque joint.  Design: wrist sprocket W bolted to the +t claw wall by 3 x M2 on a 5.2 mm bolt circle (screws carry the TORQUE only); the sprocket sits on the 4 mm wrist pin (radial chain load goes
sprocket bore -> pin -> both claw walls); link 2 turns on the same pin on a bush.  Pin is NOT in the torque path.  [calc] + [CAD] section solids (drawn in v7)."""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad2")
from v0_lib import *

RB, NS = 5.2, 3                                  # bolt circle radius mm, screws [CAD choice]
SCR = dict(size="M2 x 8 ISO 4762 cap screw (A2-70 [assumed])", d=2.0, head_d=3.8, head_h=2.0, As=2.07, clear_d=2.2, cbore_d=4.2, yield_MPa=450.0, ult_MPa=700.0)   # As: ISO M2 tensile stress area 2.07 mm2 [recall]
PETG_LO, PETG_HI = 19.0, 44.0                    # MPa [repo cephalo0-review-mech-elec.md, web]
WALL_T = (7.3, 16.0)                             # +t claw wall (claw_world 'bc': slot 0.9..7.3, block to t = 16)
SPR_T = LY_CH["stage2"]                          # sprocket W thickness layer (4.0 .. 7.2)
LNK_T = LY_CH["link2"]

def build_wrist(env, k=None):
    """solids of the wrist stack in the LEG-LOCAL frame at pose k (default closed): dict name -> solid.  Claw is cut for the screw holes and counterbores."""
    k = k or kin(0.0, env.geo, env.dp); A = k["A"]; out = {}
    ang = [0.0, 120.0, 240.0]
    pts = [A + RB * np.array([math.cos(math.radians(a)), math.sin(math.radians(a))]) for a in ang]
    spr = cyl_t(A, *SPR_T, R_OD) - cyl_t(A, -60, 60, 2.025)
    for p in pts: spr = spr - cyl_t(p, SPR_T[0] - 1, SPR_T[1] - 2.8 + 0.0, 1.0) if False else spr     # blind tapped holes are drawn as the screw core (no separate cut)
    out["sprocket_W"] = spr
    screws = []
    for p in pts:
        shank = cyl_t(p, 4.4, 12.4, 1.0); head = cyl_t(p, 12.4, 14.4, 1.9); screws.append(shank + head)
    out["screws_M2x8"] = union(screws)
    cl = rotz(env.claw0, -45.0)
    for p in pts: cl = cl - cyl_t(p, WALL_T[0] - 0.01, 16.5, 1.1) - cyl_t(p, 12.4, 16.5, 2.1)
    cl = cl - cyl_t(A, -60, 60, 2.1)
    out["claw_local"] = cl
    l2 = stadium(k["E"], A, 12.0, *LNK_T); l2 = bore(l2, A, 2.1) - cyl_t(A, -60, 60, 2.6) + cyl_t(A, LNK_T[0], LNK_T[1], 2.6) - cyl_t(A, -60, 60, 2.1)     # link 2 bored 4.2 with a bush OD 5.2 x 3.0 mm (bush drawn separately)
    out["link2"] = l2
    out["bush_link2"] = cyl_t(A, LNK_T[0], LNK_T[1] + 0.0, 2.6) - cyl_t(A, -60, 60, 2.0)
    out["pin"] = cyl_t(A, -7.0, 12.0, 2.0) + cyl_t(A, 12.0, 16.0, 1.5) + cyl_t(A, -10.0, -7.0, 2.75)          # shoulder bolt: head 5.5 x 3, shank 4 mm, M3 thread end + nyloc nut at the +t face
    out["nut"] = cyl_t(A, 13.6, 16.0, 3.0)
    out["chain2"] = chain_band(k["E"], A, *SPR_T, PLATE_H)
    return out, pts

if __name__ == "__main__":
    res = {"tags": "[calc] arithmetic; screw sizes M2 [assumed standard]; PETG allowables 19 to 44 MPa [repo review]; chain forces from the earlier s2/s5 results [calc]"}
    s2 = json.load(open("/home/user/cephalo-1/cephalo0/claws/leg_cad/results/s2_mechanisms.json")); wl = s2["wrist_load_chain_geometry"]
    res["design"] = dict(sprocket="W: 9T ANSI 25, 3.2 mm thick, bore 4.05 on the pin, three M2 tapped holes (blind, 2.8 mm thread) on a %.1f mm bolt circle at 0, 120, 240 deg" % RB,
                         screws=SCR["size"] + ", from the +t face of the claw wall (counterbore 4.2 x 3.6 deep, clearance 2.2), into the sprocket",
                         pin="4 mm shoulder bolt, M3 thread end with nyloc nut [assumed standard], head in the -t wall; sprocket and claw walls fixed to it, link 2 turns on it on a 5.2 x 3 mm bush [assumed, brass or PTFE-lined]",
                         clearance_check=dict(bolt_circle_plus_head_radius_mm=RB + SCR["head_d"] / 2, root_radius_mm=RP - ROLLER_D / 2, screw_hole_edge_to_pin_mm=RB - SCR["clear_d"] / 2 - 2.0, note="heads sit in the claw wall counterbore, not in the sprocket; the bolt circle edge (5.2 + 1.1 = 6.3) stays inside the root radius 7.63 [calc]"))
    out = {}
    for lab, key in (("3kg", "3kg"), ("4kg", "4kg"), ("5kg", "5kg")):
        M = wl[key]["wrist_moment_total_Nm"]; Ft = M * 1000 / RP
        Fs_eq = M * 1000 / (NS * RB); Fs_2 = M * 1000 / (2 * RB)
        sh = lambda F: F / SCR["As"]; bear = lambda F, l: F / (SCR["d"] * l)
        axle = Ft * 0 + 131.0 if lab == "4kg" else (Ft + 40.0)           # tight + slack: dT + 2 x 20 N preload (131 N at 4 kg)
        out[lab] = dict(wrist_moment_Nm=M, wrist_moment_vertical_only_Nm=wl[key]["wrist_moment_vertical_only_Nm"], tangential_chain_force_at_pitch_radius_N=Ft,
                        old_design_tangential_at_4mm_pin_N=M * 1000 / 2.0,
                        screw_force_equal_share_N=Fs_eq, screw_force_two_carry_all_N=Fs_2,
                        screw_shear_MPa_equal=sh(Fs_eq), screw_shear_MPa_two=sh(Fs_2), screw_shear_allowable_MPa=0.58 * SCR["yield_MPa"], screw_shear_safety_two=0.58 * SCR["yield_MPa"] / sh(Fs_2),
                        bearing_on_PETG_wall_MPa=dict(equal_share_load_over_4mm=bear(Fs_eq, 4.0), two_carry_load_over_4mm=bear(Fs_2, 4.0), two_carry_over_full_5p1mm=bear(Fs_2, 5.1)),
                        bearing_safety_vs_19MPa=dict(equal_share=PETG_LO / bear(Fs_eq, 4.0), two_carry=PETG_LO / bear(Fs_2, 4.0)), bearing_safety_vs_44MPa=dict(two_carry=PETG_HI / bear(Fs_2, 4.0)),
                        friction_grip_extra_not_counted_N_per_screw="M2 preload about 300 N x mu 0.3 [assumed] = 90 N each: three screws 270 N x 5.2 mm = 1.4 N m of friction torque, more than the 0.84 N m load by itself; not relied on")
    res["torque_path"] = out
    # radial chain load on the pin (sprocket on pin) and on link 2 at the pin
    F_axle = 131.0; foot = math.hypot(9.81 + 0.197 * 9.81, 3.924)
    # pin as a simple beam: supports at t = 0 (left wall centre ~ t -1..0.9 edge) and t = 8.5 (right wall bearing centre); link 2 at t 2.5 and sprocket at t 5.6 carry equal and opposite F_axle
    x_l, x_r, x_link, x_spr = 0.0, 8.5, 0.5 * (LNK_T[0] + LNK_T[1]), 0.5 * (SPR_T[0] + SPR_T[1])
    R_l = F_axle * (x_spr - x_link) / x_r; R_r = -R_l                                # loads: -F at link 2, +F at the sprocket; simple beam on the two walls
    Mx = [R_l * x_link, R_l * x_spr - F_axle * (x_spr - x_link)]
    Mmax = max(abs(m) for m in Mx)
    sig_pin = 32 * Mmax / (math.pi * 4.0 ** 3)
    res["pin_and_link2"] = dict(axle_force_N=F_axle, foot_force_N=foot, pin_reaction_each_wall_N=abs(R_l), pin_bending_moment_Nmm=Mmax, pin_bending_stress_MPa=sig_pin, pin_yield_MPa_A2_70=450.0, pin_safety=450.0 / sig_pin,
                                bearing_link2_on_bush_MPa=dict(no_bush_4p2=F_axle / (4.2 * 3.0), with_bush_5p2=F_axle / (5.2 * 3.0)), bearing_safety_vs_19=dict(no_bush=PETG_LO / (F_axle / (4.2 * 3.0)), with_bush=PETG_LO / (F_axle / (5.2 * 3.0))),
                                bearing_on_claw_wall_MPa=abs(R_l) / (4.0 * 8.0), note="earlier CAD put the whole 142 N on the pin in double shear (5.7 MPa) and the whole 0.84 N m on the pin surface (421 N); here torque goes through three screws on r = 5.2 and the pin sees force only")
    res["old_vs_new"] = dict(old_tangential_at_4mm_pin_N=out["4kg"]["old_design_tangential_at_4mm_pin_N"], new_tangential_per_screw_N=out["4kg"]["screw_force_equal_share_N"], reduction_factor=out["4kg"]["old_design_tangential_at_4mm_pin_N"] / out["4kg"]["screw_force_equal_share_N"])
    res["alternatives"] = dict(D_flat_hub="D-flat hub on a 6 mm boss: torque arm 3 mm, 280 N on a 3 mm flat edge; bearing on PETG over 3.2 mm = 29 MPa, over the 19 MPa allowable: rejected for PETG; would need a metal hub", keyed_pin="4 mm pin with a 1.5 mm key: same 3 mm arm, worse",
                               two_screws="two M2 carry 81 N each (equal share), still within the margins above; kept three so one loose screw does not fail the joint")
    res["what_is_not_checked"] = ["printed counterbore and 2.2 mm clearance holes in the 0.4 mm-nozzle PETG wall, hole accuracy +/-0.2 mm [assumed]; tapped M2 thread in a 3.2 mm sprocket (no sprocket part number: 9T ANSI 25 sprockets with a 3.2 mm tooth width and a threaded hole pattern are NOT a stock item that I found: the sprocket is a custom or printed/machined part)",
                                  "load sharing between three screws with 0.1 mm hole clearance (equal share assumed; two-carry-all case reported)", "fatigue, impact (drop on the claw), screw loosening: no lock nut on the sprocket side", "0.1 mm slot clearances either side of the sprocket and link 2 are below FDM tolerance (repo review F19)"]
    save2("v3_wrist", res)
    print(json.dumps(res["torque_path"]["4kg"], indent=0)[:1400]); print(json.dumps(res["pin_and_link2"])[:900]); print(res["old_vs_new"])
    env = Env(DP_NEW, GEO_NEW, tb=PLATE_H); sol, pts = build_wrist(env)
    print({n: round(vol(m), 1) for n, m in sol.items()})
