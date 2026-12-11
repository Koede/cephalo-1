"""leg_cad2 v6: loads and stresses of the changed parts (elbow stud, links under chain tension: compression + Euler buckling, wrist joint summary) and the mass change.  [calc] + [CAD] volumes."""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad2")
from v0_lib import *
G = 9.81
res = {"tags": "[calc]; E_PETG 2000 MPa [assumed]; PETG allowables 19 to 44 MPa [repo review]; stud A2-70 yield 450 MPa [assumed]; masses: PETG 1.27, steel 7.85, alu 2.70 g/cm3 [assumed]; chain tension from v2 sizing"}
v2 = json.load(open(RES2 + "/v2_tensioner.json")); v3 = json.load(open(RES2 + "/v3_wrist.json")); v4 = json.load(open(RES2 + "/v4_servo.json")); v5 = json.load(open(RES2 + "/v5_final.json"))
dT = 90.66                                         # chain load difference at 4 kg, mu 0.4 (wrist moment 0.8416 N m / 9.285 mm) [calc]
Ts = dict(new=(v2["sizing"]["stage1"]["spring"]["tension_new_N"], v2["sizing"]["stage2"]["spring"]["tension_new_N"]), worn=(v2["sizing"]["stage1"]["spring"]["tension_worn_N"], v2["sizing"]["stage2"]["spring"]["tension_worn_N"]))
res["chain_tension_N"] = {state: dict(stage1_tight=dT + Ts[state][0], stage1_slack=Ts[state][0], stage1_sum=dT + 2 * Ts[state][0], stage2_tight=dT + Ts[state][1], stage2_slack=Ts[state][1], stage2_sum=dT + 2 * Ts[state][1]) for state in Ts}
WLL = 623.0; res["chain_safety_on_WLL_623N"] = {state: WLL / (dT + max(Ts[state])) for state in Ts}
# ---- elbow stud 4 mm cantilever: aligned (earlier method) and vector sum for the real pose
arm1 = 0.5 * (LY_CH["stage1"][0] + LY_CH["stage1"][1]) - LY_CH["horn"][1]; arm2 = 0.5 * (LY_CH["stage2"][0] + LY_CH["stage2"][1]) - LY_CH["horn"][1]
stud = {}
for state in Ts:
    S1, S2 = dT + 2 * Ts[state][0], dT + 2 * Ts[state][1]
    for t in (0.0, 0.5, 1.0):
        k = kin(t, GEO_NEW, DP_NEW); u1 = (k["P0"] - k["E"]) / np.linalg.norm(k["P0"] - k["E"]); u2 = (k["A"] - k["E"]) / np.linalg.norm(k["A"] - k["E"])
        Mv = float(np.linalg.norm(S1 * u1 * arm1 + S2 * u2 * arm2)); Ma = S1 * arm1 + S2 * arm2
        for d in (4.0, 5.0):
            stud[f"{state}_t{t}_d{d:.0f}"] = dict(aligned_Nmm=Ma, vector_Nmm=Mv, sigma_aligned_MPa=32 * Ma / (math.pi * d ** 3), sigma_vector_MPa=32 * Mv / (math.pi * d ** 3), safety_aligned=450.0 / (32 * Ma / (math.pi * d ** 3)), safety_vector=450.0 / (32 * Mv / (math.pi * d ** 3)))
res["elbow_stud"] = dict(arms_from_horn_face_mm=[arm1, arm2], cases=stud, note="stud screwed into the elbow horn, cantilevered to t = 14.4; earlier note 258 MPa, safety 1.75 (aligned, 131 N both stages, 4 mm); same numbers here at the new-chain state because the preload is the same 20 N; thread-root notch not included")
# ---- links under chain tension
E_P = 2000.0
def euler(b, h, L, K=1.0): return math.pi ** 2 * E_P * (h * b ** 3 / 12.0) / (K * L) ** 2
links = {}
tau_sh = v4["static_torques_new_geometry"]["4kg_4legs"]["shoulder_mu0p4_Nm"]; tau_el = v4["static_torques_new_geometry"]["4kg_4legs"]["elbow_mu0p4_Nm"]
for nm, (b, h, L, F, M) in {"link1_5x14_L92": (5.0, 14.0, L1_NEW, dT + 2 * Ts["new"][0], tau_sh), "link2_3x12_L53.9": (3.0, 12.0, L2_NEW, dT + 2 * Ts["new"][1], tau_el), "link2_4x12_L53.9_proposed": (4.0, 12.0, L2_NEW, dT + 2 * Ts["new"][1], tau_el)}.items():
    Pcr = euler(b, h, L); sig_c = F / (b * h); sig_b = 6 * M * 1000 / (b * h * h)
    links[nm] = dict(compression_N=F, buckling_load_pinned_N=Pcr, buckling_safety=Pcr / F, buckling_safety_fixed_pinned_K0p7=euler(b, h, L, 0.7) / F, axial_MPa=sig_c, bending_from_servo_torque_MPa=sig_b, combined_MPa=sig_c + sig_b,
                     combined_safety_vs_19=19.0 / (sig_c + sig_b), combined_safety_vs_44=44.0 / (sig_c + sig_b), combined_safety_with_SCF2_at_holes_vs_19=19.0 / (sig_c + 2 * sig_b),
                     in_plane_buckling_N=math.pi ** 2 * E_P * (b * h ** 3 / 12.0) / L ** 2)
res["links"] = links
res["links_note"] = "Euler pinned-pinned, E 2000 MPa [assumed], weak axis (out of plane). Link 2 is 3.9 mm longer than the earlier CAD so its buckling safety fell (earlier 1.63 at L = 50); a 4 mm thick link 2 (not modelled, stack grows 1 mm) gives the proposed row. Compression is the tight + slack sum because both strands pull the sprocket centres together."
res["wrist_joint_summary"] = dict(screw_force_N_equal=v3["torque_path"]["4kg"]["screw_force_equal_share_N"], screw_shear_safety=v3["torque_path"]["4kg"]["screw_shear_safety_two"], bearing_safety_19=v3["torque_path"]["4kg"]["bearing_safety_vs_19MPa"], pin_bending_MPa=v3["pin_and_link2"]["pin_bending_stress_MPa"], link2_bush_bearing_safety=v3["pin_and_link2"]["bearing_safety_vs_19"])
# ---- mass change
k0 = kin(0.0, GEO_NEW, DP_NEW)
env = Env(DP_NEW, GEO_NEW, tb=PLATE_H, tens=dict(d1=v2["deflections_used_mm"]["new"][0], d2=v2["deflections_used_mm"]["new"][1]))
k, sol = env.sol(0.0)
tens_v = {n: vol(sol[n][0]) for n in ("tens1", "tens2")}
spring_g = lambda n_a: math.pi * 3.2 * (n_a + 2) * math.pi * 0.2 ** 2 * 7.85e-3         # music wire 0.4 mm
sp1, sp2 = v2["sizing"]["stage1"]["spring"]["active_coils"], v2["sizing"]["stage2"]["spring"]["active_coils"]
m = dict(tensioner_stage1_g=tens_v["tens1"] * RHO["petg"] + spring_g(sp1), tensioner_stage2_g=tens_v["tens2"] * RHO["petg"] + spring_g(sp2),
         wrist_screws_3xM2x8_g=3 * 0.28, wrist_link2_bush_g=0.5, wrist_pin_nut_g=0.3, take_up_slot_screws_8xM2_g=8 * 0.12,
         link1_longer_2mm_g=2.0 * 14 * 5 * RHO["petg"], link2_longer_3p9mm_g=3.9 * 12 * 3 * RHO["petg"], chain_links_same_count_g=0.0)
m["total_new_parts_per_leg_g"] = sum(m.values()); m["four_legs_g"] = 4 * m["total_new_parts_per_leg_g"]
res["mass_change_vs_earlier_chain_leg"] = m
res["mass_totals"] = dict(earlier_chain_drive_four_legs_g=297.0, earlier_net_vs_planned_3p91kg_g=77.0, now_chain_four_legs_g=297.0 + m["four_legs_g"], now_net_vs_planned_g=77.0 + m["four_legs_g"],
                          option_sts3250_added_g=v4["opt_i_sts3250_torque"]["mass_added_four_legs_g"], option_lock_added_g=v4["opt_iii_lock"]["mass_four_legs_g"],
                          recommended_total_vs_planned_3p91kg_g=77.0 + m["four_legs_g"] + v4["opt_iii_lock"]["mass_four_legs_g"], robot_mass_kg_estimate=3.91 + (77.0 + m["four_legs_g"] + v4["opt_iii_lock"]["mass_four_legs_g"]) / 1000,
                          note="earlier 297 g chain drive and 3.91 kg planned mass [calc, earlier notes]; the planned mass carried 12 servos so the net is +77 g only if that held; here 8 servos + 4 lock servos (14 g each inside the lock figure)")
# ---- S1 pocket in the dome base plate (reported with the relief, as the earlier note did)
dome = dome_world()
pocket = servo_box2(k0["P0"], (-1.0, 0.0), *LY_CH["body"], (SERVO["L"], SERVO["W"], SERVO["horn_off"]), 1.0)
res["dome_pocket_per_leg_mm3"] = vol(dome ^ pocket)
res["relief_total_per_leg_mm3"] = dict(old_model=v5_old if False else None)
old = json.load(open(RES2 + "/v5_old_model.json"))["relief_needed_mm3"]; fin = v5["relief_needed_mm3"]
res["relief_total_per_leg_mm3"] = dict(old=old["dome_slot_and_pockets"] + old["own_claw_groove"] + 2 * old["neighbour_claw_windows_each"] + res["dome_pocket_per_leg_mm3"], final=fin["dome_slot_and_pockets"] + fin["own_claw_groove"] + 2 * fin["neighbour_claw_windows_each"] + res["dome_pocket_per_leg_mm3"],
                                      note="slot + groove + two neighbour windows + S1 pocket in the 2 mm base plate (the pocket is cut before the relief is built, as in the earlier note)")
save2("v6_loads_mass", res)
print(json.dumps(res["chain_tension_N"])); print({k_: (round(v["sigma_aligned_MPa"]), round(v["sigma_vector_MPa"]), round(v["safety_vector"], 2)) for k_, v in stud.items() if "d4" in k_})
print({k_: (round(v["buckling_safety"], 2), round(v["combined_safety_vs_19"], 2), round(v["combined_safety_with_SCF2_at_holes_vs_19"], 2)) for k_, v in links.items()})
print(m, res["mass_totals"], res["dome_pocket_per_leg_mm3"], res["relief_total_per_leg_mm3"])
