"""G3 step 2: the design point of the claw tetrapod leg: joints, axes, ranges, servo loads over a mass sweep, power to hold, link stress."""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/geom")
import leg_model as LM
from leg_model import *
import pandas as pd

DP = dict(theta1=15.0, phi2=80.0, L1=90.0, L2=50.0)
res = {"tags": "[calc] closed-form or script, [CAD] manifold3d, [repo] servo numbers from arms/actuators.json (STS3215 2.94 N m stall 55 g 2.7 A 4.72 rad/s; STS3250 4.9 N m 74.5 g 4.2 A 5.24 rad/s; SCS0009 0.23 N m 14 g), [assumed] see text",
       "design_point": DP}

# claw CG from the real 2 mm open-top shell (CAD), replaces the 51 mm estimate used for the sweep ranking
sh = lune0(0.0, 128) - (sphere(R - 2.0, 128) ^ box(2.0, R, 2.0, R, -R, 0.5))
vol_sh, cg_sh = mass_props(sh)
LM.CLAW_CG_BELOW_TOP = float(-cg_sh[2]); res["claw_shell_2mm_open_top"] = dict(volume_mm3=vol_sh, mass_g=vol_sh * 1.27e-3, cg_xyz_mm=[float(x) for x in cg_sh], cg_below_top_mm=LM.CLAW_CG_BELOW_TOP,
                                                                                note="open top = the flat quarter-disc face is left to the leg block; PETG 1.27 g/cm3 [assumed], wall 2 mm [assumed]")
M_CLAW_USED = vol_sh * 1.27e-3 / 1000 + 0.025      # shell + 25 g tip insert / attach block [assumed]
LM.M_CLAW = M_CLAW_USED
res["claw_mass_used_kg"] = M_CLAW_USED

st = stance(**DP)
P0_ = P0; E_s, A_s = st["E"], st["A"]
Ec, hbulge = fold(DP["L1"], DP["L2"]); A0 = np.array([A_C, 0.0])
h1c, h2c, q2c = joint_angles(P0_, Ec, A0); h1s, h2s, q2s = joint_angles(P0_, E_s, A_s)
res["stance"] = dict(shoulder_pin_uz=[float(P0_[0]), float(P0_[1])], elbow_uz=[float(E_s[0]), float(E_s[1])], attach_uz=[float(A_s[0]), float(A_s[1])], pole_uz=[float(A_s[0] - A_C), float(A_s[1] - R)],
                     foot_radius_mm=st["rho_f"], dome_base_height_above_floor_mm=st["H"], claw_top_below_dome_base_mm=st["drop"], belly_clearance_rule_60mm_met=bool(st["H"] >= 60), belly_clearance_mm=st["H"],
                     reach_shoulder_to_attach_mm=st["reach"], upper_link_heading_deg=h1s, lower_link_heading_deg=h2s, elbow_turn_deg=float(h2s - h1s), elbow_interior_angle_deg=float(180 - abs(h2s - h1s)),
                     overall_radius_to_claw_outer_edge_mm=st["rho_f"] + R, floor_line_z_mm=float(A_s[1] - R))
res["closed"] = dict(elbow_uz=[float(Ec[0]), float(Ec[1])], bulge_below_dome_base_mm=hbulge, chord_mm=float(P0_[0] - A_C), L1_plus_L2_mm=DP["L1"] + DP["L2"], L1_minus_L2_mm=DP["L1"] - DP["L2"],
                     upper_link_heading_deg=h1c, lower_link_heading_deg=h2c, elbow_turn_deg=q2c, elbow_interior_angle_deg=float(180 - abs(q2c)))
res["joint_ranges_deg"] = dict(
    shoulder_J1=dict(closed=float(h1c % 360), stance=float(h1s % 360), travel_ccw_through_bottom=float((h1s - h1c) % 360), note="heading of the upper link, ccw from +u; sweeps down through straight-down"),
    elbow_J2=dict(closed_turn=q2c, stance_turn=float(h2s - h1s), travel=float(abs((h2s - h1s) - q2c)), note="turn of the lower link relative to the upper link, negative = clockwise = out-and-over-then-down"))
# pop-out path with the polar path: angles, elbow dip, torque
ch = A_s - P0_; hs = math.degrees(math.atan2(ch[1], ch[0])) % 360
path = []
for t in np.linspace(0, 1, 21):
    A = polar_path(t, st["reach"], hs); E = ik2(P0_, A, DP["L1"], DP["L2"], True); a1, a2, qq = joint_angles(P0_, E, A)
    path.append(dict(t=float(t), A=[float(A[0]), float(A[1])], E=[float(E[0]), float(E[1])], q1_deg=float(a1 % 360), q2_deg=float(qq), elbow_below_claw_top_mm=float(A[1] - E[1])))
res["pop_out_polar_path"] = path

# mass sweep: static torques (stance and over the stand-up), margins vs servos, hold current
SERV = dict(STS3215=dict(stall=2.94, I_stall=2.7, I_nl=0.24, V=12.0, mass_kg=0.055, speed=4.72), STS3250=dict(stall=4.9, I_stall=4.2, I_nl=0.3, V=12.0, mass_kg=0.0745, speed=5.24))
CONT_FRACTION = 1.0 / 3.0       # continuous torque = stall / 3, the repo's convention for the STS3250 (1.63 N m) [repo legs_up note, assumed there]
table = []
for M in (2.0, 3.0, 4.0, 5.0):
    F = M * G / 4
    tq = np.array([(F * (p["A"][0] - P0_[0]) / 1000, F * (p["A"][0] - p["E"][0]) / 1000) for p in path])
    t1s, t2s = F * (A_s[0] - P0_[0]) / 1000, F * (A_s[0] - E_s[0]) / 1000
    row = dict(M_kg=M, F_foot_N=F, shoulder_stance_Nm=float(t1s), elbow_stance_Nm=float(t2s), shoulder_standup_peak_Nm=float(np.abs(tq[:, 0]).max()), elbow_standup_peak_Nm=float(np.abs(tq[:, 1]).max()),
               peak_at_t=float(path[int(np.abs(tq[:, 0]).argmax())]["t"]))
    for nm, sv in SERV.items():
        row[f"{nm}_shoulder_peak_over_stall"] = row["shoulder_standup_peak_Nm"] / sv["stall"]
        row[f"{nm}_shoulder_stance_over_continuous"] = row["shoulder_stance_Nm"] / (CONT_FRACTION * sv["stall"])
        row[f"{nm}_elbow_peak_over_stall"] = row["elbow_standup_peak_Nm"] / sv["stall"]
        I = sv["I_nl"] + (sv["I_stall"] - sv["I_nl"]) * row["shoulder_stance_Nm"] / sv["stall"]; I2 = sv["I_nl"] + (sv["I_stall"] - sv["I_nl"]) * row["elbow_stance_Nm"] / sv["stall"]
        row[f"{nm}_hold_current_shoulder_A"] = I; row[f"{nm}_hold_current_elbow_A"] = I2
        row[f"{nm}_hold_power_8_servos_W"] = 4 * (I + I2) * sv["V"]
    hcg, md = cg_height(M, st["H"], st["drop"], E_s[1]); row["m_dome_incl_shoulder_servos_kg"] = md; row["m_legs_each_kg"] = LM.M_CLAW + LM.M_LINKS + LM.M_ELBOW_SERVO
    row["cg_height_above_floor_mm"] = hcg; row["tip_angle_deg"] = tip_angle_deg(st["rho_f"], hcg)
    table.append(row)
res["mass_sweep"] = table
res["mass_sweep_note"] = ("Static, vertical foot force W/4 at the pole, no friction, claw held upright by the bars so the foot force acts at the attach point: tau1 = F (A_u - P0_u), tau2 = F (A_u - E_u) (virtual work).  "
                          "Leg weights are not subtracted (conservative).  Continuous = stall/3 (repo convention).  Hold current = linear in torque between the repo no-load and stall currents at 12 V [calc from repo]. "
                          "Leg masses per leg: claw shell + 25 g, links 40 g, elbow servo 55 g [assumed]; the dome carries the rest.")
# link and pin loads at 5 kg
F5 = 5.0 * G / 4
wrist_moment = F5 * A_C / 1000          # N m held by the bars (foot force at the pole is a_c inboard of the attach)
side_force = 0.4 * F5                   # horizontal foot friction at mu 0.4 [assumed]
bars_pin_spacing = 14.0
res["loads_5kg"] = dict(F_foot_N=F5, wrist_moment_from_attach_offset_Nm=wrist_moment, bar_force_for_that_moment_N=wrist_moment * 1000 / bars_pin_spacing,
                        sideways_foot_force_N_at_mu0p4=side_force, moment_of_side_force_about_attach_Nm=side_force * R / 1000, bar_force_for_it_N=side_force * R / bars_pin_spacing,
                        link_bending_stress_MPa=6 * max(abs(F5 * (A_s[0] - P0_[0])), 1.0) / (14 * 10 ** 2), link_section_mm="14 x 10", PETG_yield_MPa_recall=50.0)
# sweep summary from the CSV (all combos)
df = pd.read_csv(RES + "/g3_sweep_all.csv")
eu = [fold(r.L1, r.L2)[0][0] for r in df.itertuples()]; df["Eu_closed"] = eu
def best(cond, k=5):
    c = df[cond].sort_values("tip", ascending=False).head(k)
    return c[["th1", "ph2", "L1", "L2", "bend", "rho_f", "H", "drop", "reach", "hfold", "dip_max", "Eu_closed", "hcg", "tip", "tau1_stand", "tau1_peak", "tau2_peak"]].round(2).to_dict("records")
base = (df.Eu_closed >= 12) & (df.hfold <= 40) & (df.dip_max <= 30) & (df["drop"] >= 10) & (df.bend >= 40)
res["sweep"] = dict(
    grid="theta1 -10..65 step 5, phi2 in {70,80,90}, L1 40..200 step 10, L2 40..220 step 10; 25 mm clearance not imposed; tip angle at 4 kg with the g3_sweep CG model (z_dome +45 mm)",
    constraints="chain closes in the ball (|L1-L2| <= 135 <= L1+L2); elbow in the closed ball at least 12 mm from the axis; fold bulge <= 40 mm; elbow dips <= 30 mm into the claw on the pop-out; claw top >= 10 mm below the dome base; elbow bend >= 40 deg",
    n_total=int(len(df)), n_pass=int(base.sum()), best_all=best(base, 6), best_sketch_like_theta1_ge15_phi2_ge80=best(base & (df.th1 >= 15) & (df.ph2 >= 80), 6),
    best_with_L2_ge_50=best(base & (df.L2 >= 50), 6), best_tip_vs_allowed_bulge={str(h): best((df.Eu_closed >= 12) & (df.hfold <= h) & (df.dip_max <= h) & (df["drop"] >= 10) & (df.bend >= 40), 1) for h in (20, 30, 40)})
# the low-stance alternative that reaches the 42 deg figure
res["alternative_low_stance"] = dict(params=dict(theta1=-10.0, phi2=70.0, L1=110.0, L2=40.0))
a = stance(-10, 70, 110, 40); hcg, md = cg_height(4.0, a["H"], a["drop"], a["E"][1])
res["alternative_low_stance"].update(foot_radius_mm=a["rho_f"], H=a["H"], drop=a["drop"], tip_angle_deg_4kg=tip_angle_deg(a["rho_f"], hcg), fold_bulge_mm=fold(110, 40)[1], note="upper link 10 deg UP, 40 mm stub lower link: the leg is nearly one 110 mm link; not the sketch's near-vertical lower link")
save("g3_design", res)
print(json.dumps({k: res[k] for k in ("stance", "closed", "joint_ranges_deg", "claw_shell_2mm_open_top")}, indent=1))
for r in table: print({k: (round(v, 3) if isinstance(v, float) else v) for k, v in r.items() if "STS3250" not in k})
print(res["loads_5kg"]); print(res["alternative_low_stance"]); print(res["sweep"]["n_pass"])
