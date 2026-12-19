"""Cephalo-0 v2 options sweep: LOCKS AND LOAD PATHS.
Hand numbers for rotor park/index locks and arm locks (ball, propeller, leg).
Tags in comments: [repo] read from repo/project notes, [looked-up] web search result,
[guessed] my assumption, [calc] computed here.
"""
import math, json
g = 9.81
M = 5.3            # kg robot [repo, task text]
R = 0.150          # sphere radius m [repo]
I_A, I_B = 0.02961, 0.02525  # rotor spin inertia kg m2 [repo body3]
w_hov_A, w_hov_B = 185.0, 217.0  # rad/s hover [repo body3]
r_foot = 0.266     # stance foot circle radius m [repo rev6 joints]
F_cf = 1300.0      # N per arm, task text [repo]
F_cf_hi = 2400.0   # N per arm, motor-per-joint arm (v2 arm_form_sweep O2) [repo v2]
Q_rotor = 2.74     # N m per rotor at hover [repo]
n_arm_rotor = 2
slot_clear_deg = 0.573  # 1.5 mm at R150 [repo]
STS_stall = 2.94   # N m, 30 kg cm at 12 V [looked-up]
STS_rated = 0.98   # N m, 10 kg cm [looked-up]
ESC_lim = 3.6      # N m [repo]
mu_foot = 0.6      # [repo, sim friction]
out = {}
def p(k, v, tag):
    out[k] = v
    print(f"{k}: {v} [{tag}]")

# ---------- load cases ----------
# W: walking, crawl gait, 3 feet in stance, dynamic factor 1.5 [guessed]
F_foot_st = M*g/3; p("W_foot_static_N", round(F_foot_st,1), "calc M g/3")
F_foot_w = 1.5*F_foot_st; p("W_foot_dyn_N", round(F_foot_w,1), "calc x1.5 guessed")
# yaw torque about mast on one rotor section (2 legs on it)
T_w_typ = 2*0.2*F_foot_w*r_foot; p("W_rotor_yaw_typ_Nm", round(T_w_typ,2), "calc 2 feet x 0.2 x F x r_foot")
T_w_max = 2*mu_foot*F_foot_w*r_foot; p("W_rotor_yaw_max_Nm", round(T_w_max,2), "calc 2 feet x mu 0.6 x F x r_foot")
# knuckle moments in stance: horizontal lever from joint to foot [guessed pose]
levers = [0.12, 0.09, 0.06, 0.03]
p("W_knuckle_M_Nm (j0..j3)", [round(F_foot_w*d,2) for d in levers], "calc F_foot_dyn x lever")
p("W_knuckle_M_over_STS_stall", [round(F_foot_w*d/STS_stall,2) for d in levers], "calc")

# L: landing drop 0.3 m
h = 0.3; v = math.sqrt(2*g*h); p("L_v_ms", round(v,2), "calc sqrt(2gh)")
for name, s in (("legs_25mm", 0.025), ("ball_5mm", 0.005)):
    a = v*v/(2*s); F = M*a
    p(f"L_{name}_decel_g", round(a/g,1), "calc v2/(2s)/g, stop distance guessed")
    p(f"L_{name}_force_N", round(F), "calc M a")
a_leg = v*v/(2*0.025); F_tot = M*a_leg
F_foot4 = F_tot/4; F_foot2 = F_tot/2
p("L_foot_4feet_N", round(F_foot4), "calc"); p("L_foot_2feet_N", round(F_foot2), "calc")
T_L_typ = 2*0.2*F_foot4*r_foot; T_L_max = 2*mu_foot*F_foot4*r_foot
p("L_rotor_yaw_typ_Nm", round(T_L_typ,1), "calc 2 feet x 0.2 x F4 x r_foot")
p("L_rotor_yaw_max_Nm", round(T_L_max,1), "calc 2 feet x 0.6 x F4 x r_foot")
p("L_knuckle_M_j0_Nm 4feet / 2feet", [round(F_foot4*0.12,1), round(F_foot2*0.12,1)], "calc lever 0.12 guessed")
F_ball = M*v*v/(2*0.005)
T_ball = mu_foot*F_ball*R*math.sin(math.radians(45))
p("L_ball_rotor_yaw_bound_Nm", round(T_ball), "calc mu x F x R sin45, contact at 45 deg, friction bound")

# F: flight
p("F_cf_per_arm_N", [F_cf, F_cf_hi], "repo task / v2 arm_form_sweep")
p("F_drag_moment_per_arm_Nm", round(Q_rotor/n_arm_rotor,2), "calc Q/2")
for e in (0.002, 0.005):
    p(f"F_root_offset_moment_e{int(e*1000)}mm_Nm", [round(F_cf*e,1), round(F_cf_hi*e,1)], "calc F_cf x e")
# knuckle pin in CF
for d_pin, t_lug in ((4,30),(5,30)):
    A2 = 2*math.pi*d_pin**2/4
    p(f"F_pin_d{d_pin}_shear_MPa", [round(F_cf/A2), round(F_cf_hi/A2)], "calc F/(2 A) double shear")
    p(f"F_pin_d{d_pin}_lug_bearing_MPa", [round(F_cf/(d_pin*t_lug),1), round(F_cf_hi/(d_pin*t_lug),1)], f"calc F/(d t), t {t_lug} mm guessed")
p("PETG_yield_MPa", 39, "looked-up Prusament PETG V0 TDS")

# B: ball mode
w_roll = 1.0/R; p("B_roll_centripetal_ms2_at_1ms", round(w_roll**2*R,1), "calc v2/R")
seg_m = 0.09
p("B_drop_seg_inertial_N (90 g at legs-drop decel)", round(seg_m*a_leg), "calc")

# park energy
E_A = 0.5*I_A*w_hov_A**2; E_B = 0.5*I_B*w_hov_B**2
p("park_KE_hover_J A,B", [round(E_A), round(E_B)], "calc 0.5 I w2")

def catch_speed(T_cap, k_t, I):
    E = T_cap**2/(2*k_t); return math.sqrt(2*E/I), E

def arc_mm(deg): return math.radians(deg)*R*1000

res = {}
# ---------- O1 tapered pin into bush (body3 design) ----------
o = {}
r_pin = 0.033; F_pin_y = 2610  # [repo body3]
T_cap = r_pin*F_pin_y
o["T_cap_Nm"] = round(T_cap,1)
o["pin_F_walk_typ/max_N"] = [round(T_w_typ/r_pin), round(T_w_max/r_pin)]
o["pin_F_land_typ/max_N"] = [round(T_L_typ/r_pin), round(T_L_max/r_pin)]
o["SF_land_max"] = round(F_pin_y/(T_L_max/r_pin),2)
o["SF_ball_bound"] = round(F_pin_y/(T_ball/r_pin),2)
k_t = 3e6*r_pin**2  # 3 kN/mm pin+bracket [guessed]
w, E = catch_speed(T_cap, k_t, I_A)
o["catch_rad_s_energy_model"] = round(w,1); o["catch_repo_rad_s"] = "B 2-4, A 4-8 [repo body3]"
o["index_deg"] = "B 0.291 worst, A-B 0.115, A abs 0.406 [repo]"; o["index_arc_mm"] = round(arc_mm(0.406),2)
o["mass_g"] = 97.0; o["actuators"] = "3 x SCS0009-class bus servo [repo]"
res["O1_pin"] = o

# ---------- O2 face dog clutch, printed, axial engage ----------
o = {}
r_d = 0.040; N = 24; face_w = 6.0; pitch = 2*math.pi*r_d*1000/N
base = pitch/2; A_t = base*face_w; tau_allow = 0.5*39
n_share = N/3
F_tooth = A_t*tau_allow
T_cap = n_share*F_tooth*r_d
o["pitch_mm"] = round(pitch,2); o["tooth_shear_cap_N"] = round(F_tooth); o["T_cap_Nm"] = round(T_cap)
for beta in (15, 30, 45):
    phi = math.degrees(math.atan(0.15))
    sep = lambda T: T/r_d*math.tan(math.radians(beta-phi))
    o[f"axial_sep_N_flank{beta}_walkmax/landmax"] = [round(sep(T_w_max)), round(sep(T_L_max))]
k_t = n_share*5e6*r_d**2  # 5 kN/mm per tooth [guessed]
w, E = catch_speed(T_cap, k_t, I_A)
o["catch_rad_s_energy"] = round(w,1)
t_eng = 0.06; half_pitch = math.pi/N
o["catch_rad_s_timing (half pitch in 0.06 s)"] = round(half_pitch/t_eng,1)
o["SF_land_max"] = round(T_cap/T_L_max,1); o["SF_ball_bound"] = round(T_cap/T_ball,2)
err_mm = 0.1  # printed tooth position error [guessed]
o["index_deg_single_tooth"] = round(math.degrees(err_mm/1000/r_d),3)
o["index_deg_averaged_sqrtN"] = round(math.degrees(err_mm/1000/r_d)/math.sqrt(n_share),3)
o["index_arc_mm_single"] = round(arc_mm(math.degrees(err_mm/1000/r_d)),2)
ring_vol = 2*math.pi*r_d*1e3*60  # mm3, 6x10 section
o["ring_g_each"] = round(ring_vol*1.27e-3,1)
o["mass_g"] = round(4*ring_vol*1.27e-3 + 2*14 + 10)
o["actuators"] = "2 servos (SCS0009 class) or 1 STS3215 with cam"
res["O2_dog"] = o

# ---------- O3 cam ring + self-locking wedge keys ----------
o = {}
r_k = 0.040; nk = 2; alpha = 8.0; mu = 0.2
phi = math.degrees(math.atan(mu))
o["self_locking"] = alpha < phi
o["key_F_walk/land_N"] = [round(T_w_max/r_k/nk), round(T_L_max/r_k/nk)]
o["key_ejection_N_land (0 if self-locking)"] = 0 if alpha<phi else round(T_L_max/r_k/nk*math.tan(math.radians(alpha-phi)))
o["release_F_unloaded_vs_loaded_land_N"] = [0, round(T_L_max/r_k/nk*math.tan(math.radians(phi-alpha)),1)]
A_key = 6*8; o["key_bearing_land_MPa"] = round(T_L_max/r_k/nk/A_key,1)
o["capture_deg (4 mm mouth)"] = round(math.degrees(0.002/r_k),2)
o["catch_rad_s_timing (capture in 0.1 s)"] = round(math.radians(math.degrees(0.002/r_k))/0.1,2)
o["index_deg"] = round(math.degrees(0.1e-3/r_k),3); o["index_arc_mm"] = round(arc_mm(math.degrees(0.1e-3/r_k)),2)
o["mass_g"] = 60; o["actuators"] = "1 STS3215 per rotor turning the cam ring; the same ring can drive the arm-root keys"
res["O3_cam_wedge"] = o

# ---------- O4 EM spring-applied brake ----------
o = {}
T_b = 1.69; ratio = 6  # Warner FSB 1.69 N m [looked-up], printed 6:1 [guessed]
T_hold = T_b*ratio
o["hold_at_rotor_Nm"] = round(T_hold,1)
o["SF_walk_max"] = round(T_hold/T_w_max,2); o["slips_landing_above_Nm"] = round(T_hold,1)
o["pinion_rpm_in_flight"] = round(ratio*w_hov_B*60/(2*math.pi))
t_stop = I_A*w_hov_A/T_hold; o["stop_from_hover_s"] = round(t_stop,2)
o["brake_heat_K (30 g steel disc)"] = round(E_A/(0.030*460))
o["direct_on_rotor_needs_Nm"] = round(T_w_max*1.5,1)
o["index"] = "none; needs pin or detent"
o["mass_g_guessed"] = 2*150; o["price"] = "GBP 300.25 each Warner FSB 1.69 N m [looked-up RS]"
res["O4_em_brake"] = o

# ---------- O5 ESC holding torque ----------
o = {}
P_ref, T_ref = 80.0, 2.78  # copper W at N m [repo]
for T in (0.5, 1.0, T_w_typ, ESC_lim):
    o[f"copper_W_at_{round(T,2)}Nm"] = round(P_ref*(T/T_ref)**2,1)
T_avg = 1.0
E10 = 2*P_ref*(T_avg/T_ref)**2*10/60/0.83
o["Wh_per_10min_walk_avg1Nm_2rotors"] = round(E10,2)
o["SF_walk_max"] = round(ESC_lim/T_w_max,2); o["landing_slips"] = True
cnt = 2**14; o["encoder_deg"] = round(360/cnt,4); o["encoder_arc_mm"] = round(arc_mm(360/cnt),3)
o["mass_g"] = 0; o["actuators"] = "none (existing rotor motor + encoder)"
res["O5_esc_hold"] = o

# ---------- O6 spring detent ----------
o = {}
F_s = 20.0; beta = 45; phi = math.degrees(math.atan(0.15))
F_t = F_s*math.tan(math.radians(beta+phi))
for r in (0.12, 0.04):
    o[f"hold_per_plunger_Nm_r{int(r*1000)}"] = round(F_t*r,2)
o["drag_W_if_not_retracted (20 N, mu .15, r .12, hover B)"] = round(0.15*F_s*w_hov_B*0.12)
E_det = F_s*0.0005
o["catch_rad_s"] = round(math.sqrt(2*E_det/I_A),2)
o["arm_detents_repo_Nm"] = "A exit 0.30, B body 0.60, B swing 0.30, knuckle 0.05 [repo rev6]"
o["knuckle_landing_ratio"] = round(F_foot4*0.12/0.05)
o["mass_g"] = "2-4 g each [guessed]"; o["actuators"] = "none"
res["O6_detent"] = o

# ---------- O7 toggle over-centre ----------
o = {}
l = 0.015; r_c = 0.008
for nm, Mj in (("walk_j0", F_foot_w*0.12), ("land_j0_4ft", F_foot4*0.12), ("flight_flap", 1.1)):
    Fl = Mj/l
    o[f"link_F_N_{nm}"] = round(Fl)
    for d in (3, 5):
        o[f"crank_T_into_stop_Nm_{nm}_{d}deg"] = round(Fl*r_c*math.sin(math.radians(d)),2)
    o[f"pin3_double_shear_MPa_{nm}"] = round(Fl/(2*math.pi*1.5**2))
o["repo_toggle_hold"] = "A leg crank toggle 0.19 N m vs 2.12 N m without [repo legs-up]"
o["play_to_angle"] = "0.02 mm -> 0.18 deg, 0.3 mm -> 2.6 deg near toggle [repo rev6]"
o["mass_g_per_joint_guessed"] = 8
res["O7_toggle"] = o

# ---------- O8 ratchet + centrifugal pawl ----------
o = {}
r_p = 0.050; Nt = 36
o["step_deg"] = 360/Nt
o["pawl_F_walk/land_N"] = [round(T_w_max/r_p), round(T_L_max/r_p)]
o["pawl_pin4_bearing_land_MPa (4x8 mm)"] = round(T_L_max/r_p/(4*8),1)
m_pw = 0.003; r_pw = 0.045; w_rel = 60.0
F_spring = m_pw*w_rel**2*r_pw
o["spring_N_for_release_at_60rad_s"] = round(F_spring,2)
o["CF_margin_at_hover_A"] = round((w_hov_A/w_rel)**2,1)
o["index_deg"] = round(math.degrees(0.1e-3/r_p),3)
o["hold_reverse_press_W"] = round(P_ref*(0.3/T_ref)**2,2)
k_t = 3e6*r_p**2
w, E = catch_speed(min(T_L_max*1.5, 1020*r_p*1.5), k_t, I_A)
o["catch_rad_s_locked_dir"] = round(w,1)
o["mass_g_guessed"] = 45; o["actuators"] = "none for the centrifugal pawl; 1 small servo for the 2nd (forward) pawl"
res["O8_ratchet"] = o

print(json.dumps(res, indent=1))
json.dump({"loads": out, "options": res}, open("/mnt/project-files/cephalo0/lift_study/v2/calc/locks/locks_sweep.json","w"), indent=1)
