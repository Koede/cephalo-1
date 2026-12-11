"""leg_cad s2 (L2, kinematics and loads of the three claw-orientation mechanisms over the full pop-out and stance sweep).
(a) active wrist servo, (b) two-stage 1:1 belt/chain, (c) passive double parallelogram: single offset vs two bar sets 90 deg apart.  [calc] unless tagged."""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad")
from s1_lib import *

G = 9.81
res = {"tags": "[CAD] manifold3d, [calc] arithmetic, [repo] repo files, [web] public listings, [assumed] planning values"}

# ---- sweep over the polar pop-out path ------------------------------------------------------------------------------------------------------------------------
ts = np.linspace(0, 1, 401); K = [kin(t) for t in ts]
h1 = np.array([k["h1"] for k in K]); h2 = np.array([k["h2"] for k in K]); q2 = h2 - h1
res["sweep"] = dict(n_steps=len(ts), shoulder_heading_deg=[float(h1[0]), float(h1[-1])], shoulder_travel_deg=float(h1[-1] - h1[0]), link2_heading_deg=[float(h2[0]), float(h2[-1])],
                    link2_abs_travel_deg=float(h2[-1] - h2[0]), elbow_relative_deg=[float(q2[0]), float(q2[-1])], elbow_travel_deg=float(abs(q2[-1] - q2[0])),
                    monotonic_h1=bool(np.all(np.diff(h1) > 0)), monotonic_h2=bool(np.all(np.diff(h2) > 0)),
                    note="record (pin at the rim, z_pin 0): shoulder 153.7 deg, elbow 32.9 deg [calc g3]; here pin 22 mm inboard (u 128) and wrist pin 9 mm below the claw top (a_c 15 geometry GEO), same chain lengths")
res["geometry_changes_vs_record"] = dict(shoulder_pin_u_mm=GEO["P0"][0], record_u_mm=150.0, wrist_pin_below_claw_top_mm=-GEO["z_pin"], record_below_mm=0.0,
                                         why="an STS3215 (45.2 x 24.7, horn 11 mm from the end) with its horn on a pin at the rim sticks out of R = 150; with the long axis radial and the horn end outboard the body corner reaches r = sqrt((u+11)^2 + 12.35^2) <= 148 only for u <= 136.5; "
                                              "a 20 mm wrist-pulley flange or 20 mm horn at z = 0 would poke into the dome base plate, so the wrist pin sits 9 mm below the claw top plane")
k0, k1 = K[0], K[-1]
def stance_block(geo, label):
    kk0, kk1 = kin(0.0, geo), kin(1.0, geo)
    rho = float(kk1["A_s"][0] - geo["a_c"]); H = float((R + geo["z_pin"]) - kk1["A_s"][1])      # pole is R below the claw top; the pin is |z_pin| below the top
    m_claw = 0.200; m_leg = 0.295; Mtot = 4.0; z_pole_to_dome = H
    z_cg = ((Mtot - 4 * m_leg) * 45.0 + 4 * (m_claw * (-(-kk1["A_s"][1]) - 51.0 - geo["z_pin"] * -1 + 0) + 0.04 * (kk1["E_s"][1] + kk1["A_s"][1]) / 2 + 0.055 * kk1["E_s"][1])) / Mtot
    hcg = H + z_cg
    return dict(label=label, geometry=geo, foot_radius_mm=rho, dome_base_height_mm=H, closed_elbow_uz=[float(x) for x in kk0["E"]], closed_elbow_depth_below_dome_base_mm=float(-kk0["E"][1]),
                stance_elbow_uz=[float(x) for x in kk1["E_s"]], stance_attach_uz=[float(x) for x in kk1["A_s"]], cg_height_4kg_mm=float(hcg), tip_angle_4kg_deg=float(math.degrees(math.atan2(rho / math.sqrt(2), hcg))),
                overall_width_mm=float(2 * (rho + R)), note="dome CG 45 mm above its base [assumed], leg masses 0.295 kg each [assumed], tip angle of the 4-foot square support with the same CG model as the earlier study (record 36.2 deg at foot radius 230.6)")
res["stance_new"] = dict(default_geo=stance_block(GEO, "a/b-gt2/c layout: shoulder pin u=128, a_c=15, pin 9 mm below the claw top"), chain_geo=stance_block(GEO_CH, "chain layout (chosen): shoulder pin u=128, a_c=20, pin 11.5 mm below the claw top"),
                         record=dict(foot_radius_mm=230.62, dome_base_height_mm=222.53, tip_angle_4kg_deg=36.2, shoulder_pin_u_mm=150.0, a_c_mm=15.0))
res["geometry_changes_vs_record"] = dict(shoulder_pin_u_mm=GEO["P0"][0], record_u_mm=150.0, a_c_chain_mm=GEO_CH["a_c"], a_c_record_mm=15.0, wrist_pin_below_claw_top_mm=[-GEO["z_pin"], -GEO_CH["z_pin"]], record_below_mm=0.0,
    why=("the shoulder servo (45.2 x 24.7 x 35, horn 11 mm from the end) must hold the leg stack to one side of the radial plane (body 7.5 to 42.5 mm off-plane in the chain layout, 17 to 52 mm in the others) and the rim is a sphere: "
         "the body corner at u+11, t=42.5..52, z=12.35 has r = sqrt((u+11)^2 + t^2 + 12.35^2), which must stay <= 147.5, so u <= 129 (chain) or 126 (others); u=128 used; "
         "the wrist pin sits 9 to 11.5 mm below the claw top so the pulley flange or sprocket (r 8 to 10.6) stays under the dome base plate; the 9T sprocket needs a_c >= 21 (CAD scan, 19 gives 21 mm3, 21 gives 0)"))
# ---- loads on the claw orientation mechanism (4 kg and 5 kg total, foot friction 0.4 [assumed, as the earlier study]) --------------------------------------------
def claw_props(opt, geo):
    cw = claw_world(opt, geo); me = cw.to_mesh(); V = np.array(me.vert_properties)[:, :3].astype(float); T = np.array(me.tri_verts).astype(int)
    a_, b_, c_ = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]; v6 = np.einsum('ij,ij->i', a_, np.cross(b_, c_)); cen = ((a_ + b_ + c_) * v6[:, None]).sum(0) / (4 * v6.sum())
    return float(v6.sum() / 6), float(cen[0] * math.cos(math.radians(45)) + cen[1] * math.sin(math.radians(45))), float(cen[2])
def wrist_loads(opt, geo):
    vol_claw, cg_b, cg_z = claw_props(opt, geo); m_claw_kg = vol_claw * RHO["petg"] / 1000 + 0.012          # + rubber cap + hardware [assumed 12 g]
    foot_arm = R + geo["z_pin"]                                  # pole is R below the claw top, the pin is |z_pin| below the top
    out = {}
    for Mkg in (3.0, 4.0, 5.0):
        Fv = Mkg * G / 4; Fh = 0.4 * Fv
        M_off = Fv * geo["a_c"] / 1000; M_w = m_claw_kg * G * (cg_b - geo["a_c"]) / 1000; M_f = Fh * foot_arm / 1000
        out[f"{Mkg:.0f}kg"] = dict(F_foot_vertical_N=Fv, F_foot_horizontal_N=Fh, wrist_moment_from_attach_offset_Nm=M_off, wrist_moment_claw_weight_Nm=M_w, wrist_moment_from_friction_Nm=M_f,
                                   wrist_moment_total_Nm=M_off + M_w + M_f, wrist_moment_vertical_only_Nm=M_off + M_w, foot_arm_mm=foot_arm)
    out["claw"] = dict(volume_mm3=vol_claw, mass_shell_g=vol_claw * RHO["petg"], mass_used_g=m_claw_kg * 1000, cg_bisector_mm=cg_b, cg_z_mm=cg_z)
    return out
loads = wrist_loads("c", GEO); loads_ch = wrist_loads("bc", GEO_CH)
res["wrist_load"] = loads; res["wrist_load_chain_geometry"] = loads_ch
res["wrist_load"]["note"] = ("moment about the wrist pin held by the orientation mechanism: vertical foot force a_c inboard of the pin + claw weight (cg beyond the pin) + horizontal foot force x arm from pin to pole, all taken as adding (worst case); "
                             "friction 0.4 [assumed, as the earlier study]; claw = open-top 2 mm PETG shell + tip block + attach block + 12 g cap/hardware [assumed]")
M4c = loads_ch["4kg"]["wrist_moment_total_Nm"]; M4cv = loads_ch["4kg"]["wrist_moment_vertical_only_Nm"]; M5c = loads_ch["5kg"]["wrist_moment_total_Nm"]
M4 = loads["4kg"]["wrist_moment_total_Nm"]; M4v = loads["4kg"]["wrist_moment_vertical_only_Nm"]; M5 = loads["5kg"]["wrist_moment_total_Nm"]

# ---- (a) active wrist servo --------------------------------------------------------------------------------------------------------------------------------------
w = -h2 % 360
STALL, CONT = 2.94, 2.94 / 3                                  # STS3215 stall [repo]; continuous = stall/3 [repo convention]
res["a_wrist_servo"] = dict(
    servos_total=12, extra_servos=4, extra_servo_mass_g=4 * 55.0, wrist_command_deg=[float(w[0]), float(w[-1])], wrist_travel_deg=float(abs(w[-1] - w[0])), singularities="none (a servo has no toggle)",
    orientation_error_deg=dict(kinematic=0.0, servo_backlash_deg=0.5, servo_resolution_deg=0.0879, source="[repo] actuators.json backlash 0.5 deg, 0.0879 deg/count; position droop under load not known, bench needed"),
    torque_Nm=dict(at_4kg=M4, at_5kg=M5, vs_continuous_0p98=M4 / CONT, vs_stall_2p94=M4 / STALL, vs_continuous_at_5kg=M5 / CONT),
    hold_power_W=dict(per_servo_linear_law=12.0 * (0.24 + (2.7 - 0.24) * M4 / STALL), four_servos_linear_law=4 * 12.0 * (0.24 + (2.7 - 0.24) * M4 / STALL),
                      per_servo_copper_only=(12.0 / 2.7) * (2.7 * M4 / STALL) ** 2, four_servos_copper_only=4 * (12.0 / 2.7) * (2.7 * M4 / STALL) ** 2,
                      note="two power laws of the earlier study: current linear in torque between no-load 0.24 A and stall 2.7 A at 12 V [repo], or copper loss only (I = I_stall tau/tau_stall, R = 12/2.7 ohm)"),
    min_attach_offset_for_body_in_corner_mm=None)

# ---- (b) two-stage 1:1 belt or chain ---------------------------------------------------------------------------------------------------------------------------------
def drive(name, pitch, N, kind, rating_N, rating_src, break_N=None, mass_per_m_g=None, width=None, M4v=M4v, M4=M4, M5=M5):
    pd = pitch / math.sin(math.pi / N) if kind == "chain" else N * pitch / math.pi
    r = pd / 2
    out = {}
    for stage, C in (("stage1_shoulder_elbow", DP["L1"]), ("stage2_elbow_wrist", DP["L2"])):
        if kind == "belt": Lp = 2 * C + N * pitch; nt = Lp / pitch; links = None
        else:
            exact = 2 * C / pitch + N; links = int(math.ceil(exact / 2) * 2); Lp = links * pitch; nt = links
        Cs = ((links - N) * pitch / 2) if kind == "chain" else C
        out[stage] = dict(centre_distance_mm=C, loop_pitch_length_mm=Lp, teeth_or_links=nt, centre_distance_for_that_loop_mm=Cs, centre_distance_error_mm=Cs - C, exact_links_needed=(exact if kind == "chain" else None))
    dT = {k_: v * 1000 / r for k_, v in (("4kg_vertical_only", M4v), ("4kg_friction_0.4", M4), ("5kg_friction_0.4", M5))}
    return dict(name=name, kind=kind, pitch_mm=pitch, teeth=N, pitch_diameter_mm=pd, pitch_radius_mm=r, wrap_angle_deg=dict(min=180.0, max=180.0, why="equal pulleys: open belt, parallel spans, 180 deg on both pulleys for any joint angle"),
                teeth_in_mesh=N / 2, loops=out, load_difference_N=dT, rating_N=rating_N, rating_src=rating_src, ratio_to_rating={k_: v / rating_N for k_, v in dT.items()},
                preload_to_keep_slack_side_taut_N=dT["4kg_friction_0.4"] / 2, tight_side_N=dT["4kg_friction_0.4"], break_N=break_N, tight_over_break=(dT["4kg_friction_0.4"] / break_N if break_N else None))
gt2 = drive("GT2 2 mm pitch, 6 mm wide, 20T pulleys", 2.0, 20, "belt", 27.0, "[web] Phidgets lists 27 N working tension, https://www.phidgets.com/?prodid=816; 1/15 of break rule, minibearings", break_N=516.0)
gt2["break_src"] = "[web] 516 N, https://www.minibearings.com.au/store/partslist/beltstiming2000mmpitchgt6mmwide/ (1/15 of break advised there)"
gt2_40 = drive("GT2 6 mm, 40T pulleys (needs a_c >= ~30)", 2.0, 40, "belt", 27.0, "[web] as above", break_N=516.0)
ch = drive("ANSI 25 chain 6.35 mm pitch, 9T sprockets", 6.35, 9, "chain", 623.0, "[web] working load limit 140 lbf = 623 N, Zoro listing of Tsubaki RS25; tensile 875 to 1050 lbf", break_N=875 * 4.448, M4v=M4cv, M4=M4c, M5=M5c)
ch["mass_per_m_g"] = 0.09 * 0.4536 / 0.3048 * 1000      # 0.09 lb/ft [web]
ch["chain_mass_per_leg_g"] = ch["mass_per_m_g"] * (ch["loops"]["stage1_shoulder_elbow"]["loop_pitch_length_mm"] + ch["loops"]["stage2_elbow_wrist"]["loop_pitch_length_mm"]) / 1000
res["b_belt_chain"] = dict(gt2_20T=gt2, gt2_40T=gt2_40, chain_25_9T=ch, servos_total=8, extra_servos=0, singularities="none, wrap 180 deg at every joint angle",
                           orientation_error_deg=dict(kinematic=0.0, gt2_stretch_est=None, note="kinematically exact (equal pulleys); real error = elastic stretch + tooth/roller play over the pulley radius"))
EA_gt2 = 35e3        # N, glass-cord 6 mm GT2 [assumed]
for key, C in (("stage1", DP["L1"]), ("stage2", DP["L2"])):
    st = gt2["tight_side_N"] * C / EA_gt2
    res["b_belt_chain"]["orientation_error_deg"][f"gt2_stretch_{key}_deg"] = float(math.degrees(st / (gt2["pitch_radius_mm"])))
res["b_belt_chain"]["orientation_error_deg"]["gt2_stretch_total_deg"] = res["b_belt_chain"]["orientation_error_deg"]["gt2_stretch_stage1_deg"] + res["b_belt_chain"]["orientation_error_deg"]["gt2_stretch_stage2_deg"]
res["b_belt_chain"]["orientation_error_deg"]["gt2_EA_assumed_N"] = EA_gt2
res["b_belt_chain"]["orientation_error_deg"]["chain_slack_est_deg"] = float(2 * math.degrees(0.3 / ch["pitch_radius_mm"]))     # 0.3 mm roller play per stage [assumed], two stages

# ---- (c) passive parallelogram: single offset versus two bar sets 90 deg apart --------------------------------------------------------------------------------------
def lever_scan(h_deg):
    sig = np.arange(0, 180, 0.1); best = None
    mins = np.array([np.min(np.abs(np.sin(np.radians(h_deg - s_)))) for s_ in sig]); i = int(np.argmax(mins))
    return float(sig[i]), float(mins[i]), float(math.degrees(math.asin(mins[i])))
s1_sig, s1_min, s1_ang = lever_scan(h1); s2_sig, s2_min, s2_ang = lever_scan(h2)
S_OFF = 16.0
chosen = dict(stage1=[(0.0, -S_OFF), (-S_OFF, 0.0)], stage2=[(S_OFF, 0.0), (0.0, -S_OFF)])
def pair_levers(h_deg, offs):
    d = np.array([[abs(o[0] * math.sin(math.radians(h)) * 0 + (o[0] * math.sin(math.radians(h)) - o[1] * math.cos(math.radians(h)))) for o in offs] for h in h_deg])   # |s x u| = |sx*uz - sz*ux| with u=(cos h, sin h)
    return d
d1 = pair_levers(h1, chosen["stage1"]); d2 = pair_levers(h2, chosen["stage2"])
def sharing_force(d, M):         # equal axial stiffness: F_i = M d_i / sum d_j^2 (moment compatibility of two bars on one plate), N; M in N m, d in mm
    return M * 1000 * d / np.sum(d ** 2, axis=1, keepdims=True)
F1 = sharing_force(d1, M4); F2 = sharing_force(d2, M4)
single_force_best = M4 * 1000 / (S_OFF * s1_min)
REC = dict(P0=(150.0, 0.0), a_c=15.0, z_pin=0.0); KR = [kin(t, REC) for t in ts]
r1_sig, r1_min, r1_ang = lever_scan(np.array([k["h1"] for k in KR])); r2_sig, r2_min, r2_ang = lever_scan(np.array([k["h2"] for k in KR]))
res["c_parallelogram"] = dict(
    single_offset=dict(stage1_shoulder=dict(best_offset_direction_deg_mod180=s1_sig, min_abs_sin=s1_min, min_angle_to_toggle_deg=s1_ang, sweep_heading_deg=[float(h1.min()), float(h1.max())]),
                       stage2_elbow=dict(best_offset_direction_deg_mod180=s2_sig, min_abs_sin=s2_min, min_angle_to_toggle_deg=s2_ang, sweep_heading_deg=[float(h2.min()), float(h2.max())]),
                       record_geometry_pin_at_rim=dict(stage1_min_abs_sin=r1_min, stage1_min_angle_deg=r1_ang, stage2_min_abs_sin=r2_min, stage2_min_angle_deg=r2_ang,
                                                       note="reproduces the skeptic's 13 deg / 29.5 deg for the record geometry"),
                       verdict=(f"A single fixed offset can sit between the sweeps (best direction {s1_sig:.1f} deg, never closer than {s1_ang:.1f} deg to the toggle at the shoulder stage, {s2_ang:.1f} deg at the elbow stage), "
                                f"so the exact toggle is avoided, BUT the lever is only {s1_min:.2f} x offset (shoulder) / {s2_min:.2f} x offset (elbow): the bar carries {1/s1_min:.1f} x the ideal force; "
                                f"with 16 mm offset that is {M4*1000/(S_OFF*s1_min):.0f} N against a 10 x 4 PETG bar that buckles at 130 N; it would need an offset of {M4*1000/50.7/s1_min:.0f} mm for the same force as the two-set pair. "
                                "So a plain double parallelogram does not work, and no single offset choice rescues it."),
                       bar_force_4kg_N_at_s16_stage1=float(single_force_best), bar_force_ratio_vs_ideal=float(1 / s1_min),
                       offset_needed_for_50N_mm=float(M4 * 1000 / 50.7 / s1_min)),
    two_sets_90deg=dict(offset_mm=S_OFF, chosen_offsets_uz=chosen, min_lever_mm=dict(stage1_either_bar_max=float(np.max(d1, axis=1).min()), stage2_either_bar_max=float(np.max(d2, axis=1).min()), analytic_min=float(S_OFF / math.sqrt(2))),
                        sum_of_squares_check=dict(stage1_min=float(np.min(np.sum(d1 ** 2, axis=1))), stage1_max=float(np.max(np.sum(d1 ** 2, axis=1))), expected=S_OFF ** 2),
                        bar_force_max_N_4kg=dict(stage1=float(np.abs(F1).max()), stage2=float(np.abs(F2).max()), analytic=M4 * 1000 / S_OFF), bar_force_max_N_5kg=float(M5 * 1000 / S_OFF),
                        toggle="none: sum of squared levers = s^2 at every angle; either bar alone is 0 at a toggle but the other is then at its full lever s",
                        statically_indeterminate="yes: two bars load one plate; they share in proportion to lever and stiffness; needs close pin fits (0.1 mm radial) or one bar goes slack"),
    servos_total=8, extra_servos=0)
# kinematic residual: parallelogram closes exactly for every pose when the plate keeps the dome orientation
res_err = 0.0
for k in K[::10]:
    for (sx, sz) in chosen["stage1"]:
        qd = k["P0"] + np.array([sx, sz]); qp = k["E"] + np.array([sx, sz]); res_err = max(res_err, abs(np.linalg.norm(qp - qd) - DP["L1"]))
    for (sx, sz) in chosen["stage2"]:
        qd = k["E"] + np.array([sx, sz]); qp = k["A"] + np.array([sx, sz]); res_err = max(res_err, abs(np.linalg.norm(qp - qd) - DP["L2"]))
res["c_parallelogram"]["kinematic_residual_bar_length_mm"] = float(res_err)
play = 0.2                                              # diametral pin clearance 0.2 mm [assumed], two pins per bar
res["c_parallelogram"]["orientation_error_deg"] = dict(kinematic=0.0, pin_play_stage1_deg=float(math.degrees(2 * play / (S_OFF / math.sqrt(2)))), pin_play_stage2_deg=float(math.degrees(2 * play / (S_OFF / math.sqrt(2)))),
                                                       note="play 0.2 mm per pin x 2 pins per bar / minimum lever 11.3 mm [assumed clearance]; one-sided under load, so it is a offset not a wobble; stage errors add (two stages)")
res["c_parallelogram"]["orientation_error_deg"]["total_two_stages_deg"] = 2 * res["c_parallelogram"]["orientation_error_deg"]["pin_play_stage1_deg"]
# bar buckling and stress (PETG 10 x 4 section, pinned-pinned, E 2000 MPa [assumed])
E_PETG = 2000.0; bw, bt = 10.0, 4.0; I = bw * bt ** 3 / 12.0
Pcr = {n: math.pi ** 2 * E_PETG * I / (L ** 2) for n, L in (("stage1_L90", 90.0), ("stage2_L50", 50.0))}
res["c_parallelogram"]["bar_section_mm"] = [bw, bt]; res["c_parallelogram"]["bar_buckling_N"] = Pcr
res["c_parallelogram"]["bar_buckling_safety"] = dict(stage1_4kg=Pcr["stage1_L90"] / np.abs(F1).max(), stage2_4kg=Pcr["stage2_L50"] / np.abs(F2).max(), stage1_5kg=Pcr["stage1_L90"] / (M5 * 1000 / S_OFF))
res["c_parallelogram"]["bar_tension_MPa_4kg"] = float(np.abs(F1).max() / (bw * bt))
res["c_parallelogram"]["bar_pin_bearing_MPa_4kg"] = float(np.abs(F1).max() / (PIN_D * bt))
res["c_parallelogram"]["pin_shear_MPa_4kg"] = float(np.abs(F1).max() / (math.pi * (PIN_D / 2) ** 2) / 1.0)
save("s2_mechanisms", res)
print(json.dumps({k_: res[k_] for k_ in ("sweep", "stance_new", "wrist_load")}, indent=1)[:2500])
print("a:", json.dumps(res["a_wrist_servo"])[:900])
print("b gt2:", {k_: v for k_, v in gt2.items() if k_ in ("load_difference_N", "ratio_to_rating", "loops")})
print("b chain:", {k_: v for k_, v in ch.items() if k_ in ("load_difference_N", "ratio_to_rating", "loops", "chain_mass_per_leg_g")})
print("c:", json.dumps(res["c_parallelogram"])[:2500])
