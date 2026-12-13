"""leg_cad s5 (L4): loads and stresses of the chosen leg (chain drive), [calc].  Inputs: repo servo figures, the earlier study's torques (geom/results, check/c2), s2 wrist loads, s3 masses, s4 relief."""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad")
from s1_lib import *

s2 = json.load(open(RES + "/s2_mechanisms.json")); s3 = json.load(open(RES + "/s3_fit_closed.json")); s4 = json.load(open(RES + "/s4_poses.json"))
c2 = json.load(open("/home/user/cephalo-1/cephalo0/claws/check/c2_loads_check.json"))
G = 9.81
STALL, CONT = 2.94, 2.94 / 3            # STS3215 [repo]; stall/3 convention [repo]
STALL50, CONT50 = 4.9, 4.9 / 3          # STS3250 [repo]
PETG_LO, PETG_HI = 19.0, 44.0           # MPa [repo review_mech_elec, web]
res = {"tags": "[calc]; servo figures [repo]; PETG allowables 19 to 44 MPa [repo cephalo0-review-mech-elec.md, web]; sections [assumed]"}

# ---- servo torques (levers of the chain lengths are unchanged by the pin shifts: tau = F x horizontal lever, orientation locked by the drive) -------------------------------------
tq = {r["M"]: r for r in c2["torque_with_horizontal_force_at_attach_point"]}
fric = c2["shoulder_peak_over_polar_path_Nm_with_sliding_friction_(mu_assumed)"]
rows = {}
for M, key5 in ((4, "M4"), (5, "M5")):
    r = tq[M]
    rows[f"{M}kg"] = dict(shoulder_stance_vertical_Nm=r["shoulder_vertical"], shoulder_stance_mu0p4_Nm=r["shoulder_with_H_mu0.4"], shoulder_standup_peak_Nm=dict(mu0=fric[f"{key5}_mu0.0"], mu0p3=fric[f"{key5}_mu0.3"], mu0p5=fric[f"{key5}_mu0.5"]),
                          elbow_stance_mu0p4_Nm=r["elbow_with_H_mu0.4"],
                          S1_STS3215=dict(stance_over_continuous=r["shoulder_with_H_mu0.4"] / CONT, standup_peak_over_stall=fric[f"{key5}_mu0.5"] / STALL, enough_continuous=bool(r["shoulder_with_H_mu0.4"] <= CONT)),
                          S1_STS3250=dict(stance_over_continuous=r["shoulder_with_H_mu0.4"] / CONT50, standup_peak_over_stall=fric[f"{key5}_mu0.5"] / STALL50),
                          S2_STS3215=dict(stance_over_continuous=r["elbow_with_H_mu0.4"] / CONT, peak_over_stall=r["elbow_with_H_mu0.4"] / STALL))
res["servo_torques"] = rows
res["servo_verdict"] = ("S1 (shoulder): NOT enough on the repo's continuous convention at 4 kg with foot friction (1.22 N m vs 0.98, 1.25 x) and at 5 kg (1.53, 1.56 x); enough at 3 kg (0.92) and for the stand-up peak against stall (49 to 62 percent of 2.94). "
                        "The STS3250 (stall 4.9, stall/3 = 1.63) is enough at 4 kg (0.75 x) and 5 kg (0.94 x).  S2 (elbow): 0.28 N m at 4 kg = 0.28 of the continuous figure, fine.  The chain drive adds no servo: the wrist moment goes into the chain and the dome.")

# ---- chain, pins, links -----------------------------------------------------------------------------------------------------------------------------------------------------------
ch = s2["b_belt_chain"]["chain_25_9T"]; dT = ch["load_difference_N"]["4kg_friction_0.4"]; dT5 = ch["load_difference_N"]["5kg_friction_0.4"]
T_SLACK = 20.0                                       # N slack-side preload from the spring tensioner [assumed]
tight4, tight5 = dT + T_SLACK, dT5 + T_SLACK; sum4, sum5 = dT + 2 * T_SLACK, dT5 + 2 * T_SLACK   # tight + slack = force on the sprocket axle
Fv4, Fh4 = 9.81, 3.924
claw_g = s2["wrist_load_chain_geometry"]["claw"]["mass_used_g"] / 1000 * G
foot_res = math.hypot(Fv4 + claw_g, Fh4)
A_pin = math.pi * (PIN_D / 2) ** 2
chain = dict(load_difference_N=dict(kg4=dT, kg5=dT5), tight_side_N=dict(kg4=tight4, kg5=tight5), working_load_limit_N=623.0, safety_on_WLL=dict(kg4=623.0 / tight4, kg5=623.0 / tight5),
             tensile_N=[875 * 4.448, 1050 * 4.448], safety_on_tensile_low=dict(kg4=875 * 4.448 / tight4, kg5=875 * 4.448 / tight5),
             tooth_load_N_per_engaged_tooth=dT / 4.5, slack_preload_N=T_SLACK, src="[web] RS25/ANSI 25: working load 140 lbf, tensile 875 to 1050 lbf (Zoro, Motion listings); 0.09 lb/ft")
wrist_axle = sum4 + foot_res
lug_len = 25.6      # mm of PETG lug carrying the wrist pin (16.9 + 8.7 around the 6.4 mm slot, chain layout) [CAD s1_lib LY_CH, claw block t -16..16]
pins = dict(
    wrist_pin=dict(axle_force_N=wrist_axle, shear_MPa_double_shear=wrist_axle / (2 * A_pin), bearing_on_PETG_lug_MPa=wrist_axle / (PIN_D * lug_len), safety_bearing_vs_19MPa=PETG_LO / (wrist_axle / (PIN_D * lug_len)),
                   supported="both ends (two lugs)", pin="4 mm shoulder screw M3 thread, stainless A2-70 [assumed: yield 450 MPa, shear 0.58 x]"),
    elbow_stud=dict(note="screwed into the S2 horn, cantilevered, carries both chain stages (worst case aligned): stage-1 and stage-2 axle forces each tight + slack"))
arm2, arm1 = (LY_CH["stage2"][0] + LY_CH["stage2"][1]) / 2 - LY_CH["horn"][1], (LY_CH["stage1"][0] + LY_CH["stage1"][1]) / 2 - LY_CH["horn"][1]
Mst = sum4 * arm2 + sum4 * arm1; sig_st = 32 * Mst / (math.pi * PIN_D ** 3); sig_st5 = sig_st * sum5 / sum4
pins["elbow_stud"].update(bending_moment_Nmm=Mst, bending_stress_MPa=sig_st, bending_stress_5kg_MPa=sig_st5, safety_vs_yield450=450.0 / sig_st, safety_5kg=450.0 / sig_st5, lever_mm=[arm2, arm1],
                          verdict="marginal: a 4 mm cantilever stud under two chain pulls leaves SF 1.7 (4 kg) to 1.4 (5 kg) on yield before thread-root notch; support the free end (bridge plate) or use a 5 mm stud")
pins["elbow_stud"]["safety_with_5mm_stud_4kg"] = 450.0 / (32 * Mst / (math.pi * 5.0 ** 3))
# link 1: bending at the horn end = shoulder torque; plate 14 in-plane x 5 tangential
b1, h1_ = 5.0, 14.0; I1 = b1 * h1_ ** 3 / 12.0
def link(M_Nm, b, h, scf=1.0):
    s = 6 * M_Nm * 1000 / (b * h * h) * scf; return dict(stress_MPa=s, safety_19=PETG_LO / s, safety_44=PETG_HI / s)
res["link1_5x14"] = dict(kg4_standup_mu0p5=link(fric["M4_mu0.5"], b1, h1_), kg5_standup_mu0p5=link(fric["M5_mu0.5"], b1, h1_), kg4_with_SCF2_at_horn_screws=link(fric["M4_mu0.5"], b1, h1_, 2.0), kg5_with_SCF2=link(fric["M5_mu0.5"], b1, h1_, 2.0),
                         horn_screw_load_N_each=dict(kg4=fric["M4_mu0.5"] * 1000 / (4 * 8.5), kg5=fric["M5_mu0.5"] * 1000 / (4 * 8.5)), horn_screw_bearing_on_PETG_MPa=dict(kg4=fric["M4_mu0.5"] * 1000 / (4 * 8.5) / (2.0 * b1), kg5=fric["M5_mu0.5"] * 1000 / (4 * 8.5) / (2.0 * b1)),
                         note="section 14 mm in-plane x 5 mm; M = shoulder torque at the horn; 4 M2 screws on an 8.5 mm radius [assumed]; SCF 2 at the screw holes [assumed]")
res["link2_3x12"] = dict(kg4=link(rows["4kg"]["elbow_stance_mu0p4_Nm"], 3.0, 12.0), kg5=link(rows["5kg"]["elbow_stance_mu0p4_Nm"], 3.0, 12.0), kg5_net_section_at_wrist_bore=link(rows["5kg"]["elbow_stance_mu0p4_Nm"], 3.0, 12.0 - BORE_D, 1.0))
res["chain_and_pins"] = dict(chain=chain, pins=pins)
res["where_not_enough"] = [
    "S1 STS3215 continuous at 4 kg with friction 1.25 x, at 5 kg 1.56 x (use STS3250 for the shoulder, +19.5 g per leg)",
    "GT2 6 mm belt: 4.7 x its 27 N working tension at 4 kg with friction (1.5 x even vertical only) - rejected for the wrist",
    "elbow stud 4 mm cantilever: SF 1.7 to 1.4 on yield, no margin for a drop",
    "link 1 printed 5 x 14 PETG: SF 2.1 (4 kg) / 1.7 (5 kg) at the lowest allowable 19 MPa without stress concentration, about 1.0 with SCF 2 at the screw holes: print link 1 on edge (44 MPa) or make it 7 mm / aluminium",
    "orientation error of the chain drive is about 3.7 deg (0.3 mm roller play per stage [assumed]) = 9 mm at the foot; no bench number",
    "no impact / drop load, no fatigue, no creep of the PETG lugs under the 130 N axle load was checked"]
# ---- mass of the chosen option ------------------------------------------------------------------------------------------------------------------------------------------------------
m = s3["extra_mass_per_leg_g"]
res["mass_vs_options_per_leg_g"] = m; res["mass_four_legs_g"] = s3["extra_mass_four_legs_g"]
res["mass_vs_planned_3p91kg"] = dict(planned_included_12_servos_g=4 * 55.0, chain_instead_of_wrist_servo_net_g=s3["extra_mass_four_legs_g"]["b_chain25_9T"] - 220.0,
                                     note="the earlier 'planned' 3.91 kg [calc from 284 parts] already carried 12 servos (3 per leg), i.e. a wrist servo; the chain drive replaces 4 x 55 g and adds 4 x 74 g: net +77 g, and no wrist hold power")
res["relief_summary"] = s4["relief"]
res["wrist_load_chain_geometry_Nm"] = {k: v["wrist_moment_total_Nm"] for k, v in s2["wrist_load_chain_geometry"].items() if k != "claw"}
save("s5_loads", res)
print(json.dumps({k: res[k] for k in ("servo_verdict", "where_not_enough", "mass_vs_planned_3p91kg")}, indent=1))
print(json.dumps(res["chain_and_pins"]["pins"], indent=1)[:1500]); print(res["link1_5x14"]["kg4_standup_mu0p5"], res["link2_3x12"]["kg5"])
