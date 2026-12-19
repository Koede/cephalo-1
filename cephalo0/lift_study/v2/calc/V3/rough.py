#!/usr/bin/env python3
"""Cephalo-0 lift study v2, ROUGH ESTIMATE of variant V3: twin-band symmetric quad
(fixed top and bottom caps, two counter-rotating bands at polar 75/105, yaw turret legs with a
remote pushrod knee, bushed canted 16 deg pitch, pogo power at park + rotor packs).

Run: python3 rough.py   (numpy; imports ../legs/legs_sweep.py read-only for the crawl model)
Writes rough_out.json next to this file and prints the report (rough_out.txt is the printout).

Tags: [repo] repo or project file, [calc] computed here (formula in the code), [guessed] no source,
[search] search-result text quoted in an earlier v2 sweep; the vendor pages could NOT be opened from this
session (seeedstudio.com and robotshop.com do not resolve here), so NO price below is [looked-up].
Nothing here is measured.
"""
import importlib.util, json, math, os

HERE = os.path.dirname(os.path.abspath(__file__))
G, RHO, ETA, P_FIX, E_WH = 9.81, 1.2, 0.83, 30.0, 60.0      # [criteria]
Q_LIM = 3.6                 # N m per rotor, RO80 + ESC limit used by rev6 [repo stage7/cephalo0-rev6.md]
CL = 0.538                  # blade Cl calibrated on rev6 rotor A [repo v2 arm_form_sweep]
R_S = 0.150                 # ball radius [repo]
PETG = 1.27e3               # kg/m3 [repo rev6]
out = {}

def clamp(x, a=0.0, b=1.0):
    return max(a, min(b, x))

# ------------------------------------------------------------------ geometry
N_SEG, S_SEG, C_SEG, T_SEG = 5, 0.040, 0.065, 0.0155      # [variant] 40 long x 65 wide x 15.5 thick
L_ARM = N_SEG * S_SEG                                       # 0.200 m [calc]
L0 = 0.015                  # m hip pin to first segment [guessed, same as v2 arm_form_sweep]
POLAR_ROOT = 75.0           # deg from the nearer pole, both bands (mirror) [variant]
r_root = R_S * math.sin(math.radians(POLAR_ROOT))           # [calc]
z_hip = R_S * math.cos(math.radians(POLAR_ROOT))            # +-38.8 mm above/below the equator [calc]
r0 = r_root + L0
R_TIP = r0 + L_ARM
NB = 2                      # arms per band [variant]

# ------------------------------------------------------------------ motors (v2 sweep values)
MOT = {"STS3215": dict(m=0.055, stall=2.94, size=(45.2, 24.7, 35.0), usd=22.0),   # [search summary in v2 arm_form_sweep]
       "STS3032": dict(m=0.020, stall=0.441, size=(23.2, 12.1, 28.5), usd=41.7),  # [repo hand3 + search summary, v2 arm_form_sweep]
       "SCS0009": dict(m=0.0132, stall=0.2256, size=(23.2, 12.1, 25.25), usd=9.0)}  # [repo hand3 + search summary]
for v in MOT.values():
    v["cont"] = v["stall"] / 3.0                            # continuous = stall/3 [criteria]

# ------------------------------------------------------------------ (1) mass, criteria method
def seg_frame(s, c, t):
    area = 2 * c * s + 2 * s * t + c * t                    # two plan faces, two side walls, one end wall [calc, v2 rule]
    return area * 1.2e-3 * PETG * 1.45                      # 1.2 mm PETG skin x 1.45 [criteria rule]
m_frame = seg_frame(S_SEG, C_SEG, T_SEG)
m_seg = m_frame + 0.004 + 0.0015                            # + 4 g knuckle hardware + 1.5 g wire [criteria rule]
ROD_HW = 0.008              # M3 pushrod + 2 ball links in the femur [guessed, v2 legs_sweep ROD_HW]
ROOT_FIT = 0.035            # printed root fitting at the hip pin [guessed, v2 arm_form_sweep]
arm_motors = ["STS3032"] * 3                                # knuckles 2-4 [variant]
seg_masses = [m_seg + ROD_HW, m_seg + 0.020, m_seg + 0.020, m_seg + 0.020, m_seg]   # motor in the upstream segment [calc]
m_arm_out = sum(seg_masses) + ROOT_FIT                      # outboard of the turret [calc]
TURRET_HW = 0.040           # thin bearing pair + printed ring + yaw-bolt seat [guessed, v2 legs_sweep]
GEAR_HW = 0.015             # printed 2:1 spur pair, shaft, 2 bearings [guessed, v2 legs_sweep]
m_shell_per_arm = 3 * MOT["STS3215"]["m"] + TURRET_HW + GEAR_HW     # yaw, hip pitch, knee in the shell [variant]
m_per_arm = m_arm_out + m_shell_per_arm
CORE = 3.50 * 1.05          # [repo rule, criteria]
ADD = [  # shell-side additions beyond the rev6 core, each (name, kg, tag)
    ("second band: extra seam rim, hub, spokes, bearing pair (3 seams vs 2)", 0.080, "[guessed]"),
    ("second band lock set (tapered servo pins, body3 type)", 0.097, "[repo v2 locks_sweep O1_pin mass 97 g]"),
    ("printed shear-fuse sleeves, 2 bands", 0.006, "[guessed]"),
    ("turret yaw bolts: 4 x SCS0009 + pin", 4 * (MOT["SCS0009"]["m"] + 0.005), "[calc, 5 g pin guessed]"),
    ("rotor packs 2S 300 mAh x 2", 0.040, "[guessed]"),
    ("rotor boards x 2 (MCU + radio + 12 V/6 V bucks + bus)", 0.030, "[guessed]"),
    ("pogo blocks x 2 (on the lock-pin carriers) + pads", 0.016, "[guessed]"),
    ("battery slide 2nd axis (rail, carriage, STS3215)", 0.020 + MOT["STS3215"]["m"], "[guessed rail 20 g]"),
    ("fixed bottom foot pad (rubber + printed boss)", 0.030, "[guessed]"),
    ("flanged bronze bushes at 4 canted hips (2 each)", 0.016, "[guessed 2 g each]"),
]
m_add = sum(m for _, m, _ in ADD)
M = CORE + 4 * m_per_arm + m_add
out["mass"] = dict(segment_frame_g=round(m_frame * 1e3, 1), segment_g=round(m_seg * 1e3, 1),
                   seg_masses_g=[round(x * 1e3, 1) for x in seg_masses], arm_outboard_g=round(m_arm_out * 1e3),
                   shell_side_per_arm_g=round(m_shell_per_arm * 1e3), per_arm_total_g=round(m_per_arm * 1e3),
                   additions={n: [round(m * 1e3), t] for n, m, t in ADD}, additions_g=round(m_add * 1e3),
                   core_kg=CORE, M_kg=round(M, 3),
                   note="slip rings of the rev6 core not subtracted (conservative) [calc]")

# ------------------------------------------------------------------ C1 hover
T = M * G
A_full = math.pi * R_TIP ** 2                               # both rotors identical, mean = one [calc]
A_ann = A_full - math.pi * R_S ** 2
tc = T_SEG / C_SEG                                          # uniform section, thrust-weighted t/c = t/c [calc]
def fm_rule(x):
    return 0.45 if x <= 0.24 else (0.40 if x <= 0.30 else 0.33)   # [guessed rule, v2]
FM = fm_rule(tc)
K_CX = 1.28
# rotor-side hold in flight: per rotor 2 arms x (3 STS3215 at 80 mA, 12 V + 3 STS3032 at 50 mA, 6 V) [guessed currents]
HOLD_ROTOR = 2 * (3 * 0.080 * 12 + 3 * 0.050 * 6)
HOLD = 2 * HOLD_ROTOR
def hover(Mx, area, fm=FM, hold=HOLD):
    Tx = Mx * G
    Ps = Tx ** 1.5 / math.sqrt(2 * RHO * area) * K_CX / fm
    Pb = Ps / ETA + P_FIX + hold
    return Ps, Pb, E_WH * 60 / Pb
Ps, Pb, t_full = hover(M, A_full)
_, Pb_a, t_ann = hover(M, A_ann)
k_be = 0.5 * RHO * CL * NB * C_SEG * (R_TIP ** 3 - r0 ** 3) / 3
OM = math.sqrt(T / 2 / k_be)                                 # same for A and B (identical rotors) [calc]
RPM = OM * 60 / 2 / math.pi
Q = Ps / 2 / OM
ratio = Q / Q_LIM
c1 = 10 * clamp((t_full - 1.5) / 2.0)
if ratio > 0.90: c1 = min(c1, 3)
if ratio > 1.00: c1 = 0
sens = {"walls 2 mm -> t 16.1 mm, t/c 0.248, FM 0.40": round(hover(M, A_full, fm=0.40)[2], 2),
        "M +0.3 kg": round(hover(M + 0.3, A_full)[2], 2),
        "no rotor hold power": round(hover(M, A_full, hold=0)[2], 2)}
out["C1"] = dict(T_N=round(T, 1), R_tip_m=round(R_TIP, 4), r0_m=round(r0, 4), A_full_m2=round(A_full, 4), A_annulus_m2=round(A_ann, 4),
                 t_over_c=round(tc, 3), FM=FM, P_shaft_W=round(Ps), hold_W=round(HOLD, 1), bus_W=round(Pb), hover_min_full=round(t_full, 2),
                 bus_W_annulus=round(Pb_a), hover_min_annulus=round(t_ann, 2), rpm_A=round(RPM), rpm_B=round(RPM),
                 Q_Nm_A=round(Q, 2), Q_Nm_B=round(Q, 2), torque_ratio=round(ratio, 2), sensitivity_min=sens, score=round(c1, 2))

# ------------------------------------------------------------------ stow arcs (meridian slots)
MAST_KO = 25.0              # deg from the top pole kept for the eye mast [guessed, v2 arm_form_sweep]
PAD_KO = math.degrees(0.030 / R_S)   # 30 mm foot-pad radius kept at the bottom pole [guessed]
need = L0 + L_ARM
same_side = dict(top=R_S * math.radians(POLAR_ROOT - MAST_KO) - need, bottom=R_S * math.radians(POLAR_ROOT - PAD_KO) - need)
cross = dict(top=R_S * math.radians(180 - POLAR_ROOT - MAST_KO) - need, bottom=R_S * math.radians(180 - POLAR_ROOT - PAD_KO) - need)
out["stow"] = dict(need_mm=round(need * 1e3), pad_keepout_deg=round(PAD_KO, 1),
                   same_side_margin_mm={k: round(v * 1e3) for k, v in same_side.items()},
                   crossing_margin_mm={k: round(v * 1e3) for k, v in cross.items()},
                   note="arms must stow ACROSS the other band (upper-band arms down to the bottom cap, lower-band arms up to the top cap); "
                        "same-side stow is 49-84 mm short. Crossing: lower-band arm tips run ~6 mm into the 25 deg mast keep-out [calc]")

# ------------------------------------------------------------------ C2 walking: v2 legs_sweep model with V3 hips
spec = importlib.util.spec_from_file_location("legs_sweep", os.path.join(HERE, "..", "legs", "legs_sweep.py"))
ls = importlib.util.module_from_spec(spec); spec.loader.exec_module(ls)
RF, STRIDE = 0.185, 0.060                                    # v2 legs_sweep design point [repo v2]
crawl = ls.crawl_quad(RF, STRIDE, sway=True)                 # margin depends on rf, stride, duty, sway only
W = M * G
HIPS_V3 = {"A": (r_root, -z_hip), "B": (r_root, +z_hip)}    # A = lower band (LF, RH), B = upper band (LH, RF) [variant mirror heights]
def run_case(clear, bA, bB, a=0.055):
    ls.HIPS = HIPS_V3
    ls.Z_FLOOR = -(R_S + clear)
    res = {}
    for leg, az in crawl["az"].items():
        g = crawl["grp"][leg]
        res[leg] = ls.leg_torques("para", crawl["samples"][leg], az, g, W, a, bA if g == "A" else bB, RF)
    return dict(reach_ok={k: v["reach_ok"] for k, v in res.items()},
                hip_joint_Nm=round(max(v["hip"] for v in res.values()), 2), knee_Nm=round(max(v["knee"] for v in res.values()), 2),
                lat_Nm=round(max(v["lat"] for v in res.values()), 2),
                q2_deg={k: [round(x) for x in v["q2"]] for k, v in res.items()})
cases = {"as specified: a 55, tibia 120 both, belly 40 mm": run_case(0.040, 0.120, 0.120),
         "upper legs tibia 160 (contact at tip), belly 40": run_case(0.040, 0.120, 0.160),
         "upper legs tibia 160, belly 20": run_case(0.020, 0.120, 0.160),
         "upper legs tibia 160, belly 10": run_case(0.010, 0.120, 0.160)}
# reach need for the upper hip (no stride, no sway), contact pin 8 mm above the floor [calc]
reach_upper_40 = math.hypot(RF - r_root, R_S + 0.040 - 0.008 + z_hip)
reach_lower_40 = math.hypot(RF - r_root, R_S + 0.040 - 0.008 - z_hip)
chosen = None
for k, v in cases.items():
    if all(v["reach_ok"].values()):
        chosen = k; break
margin = crawl["margin"] * 1e3 - 1.5                         # minus the CG tolerance [repo]
if chosen:
    cc = cases[chosen]
    hip_servo = cc["hip_joint_Nm"] / 2.0                     # 2:1 printed spur [variant]
    knee_servo = cc["knee_Nm"] / 1.0                         # pushrod crank 1:1 [guessed]
    lat_servo = cc["lat_Nm"]
    r_hip, r_knee, r_lat = hip_servo / MOT["STS3215"]["cont"], knee_servo / MOT["STS3215"]["cont"], lat_servo / MOT["STS3215"]["cont"]
    worst = max(r_hip, r_knee, r_lat)
    tq_pts = 3 if worst <= 0.8 else 3 * clamp((1.5 - worst) / 0.7)
    dof_pts = 3
    m_pts = 4 * clamp(margin / 80)
else:
    hip_servo = knee_servo = lat_servo = r_hip = r_knee = r_lat = worst = None
    tq_pts = dof_pts = m_pts = 0
c2 = m_pts + tq_pts + dof_pts
speed = 12.1                                                 # mm/s crawl, same STS3215 2:1 hip and 0.222 s/60 deg [repo v2 legs_sweep shared]
out["C2"] = dict(dof="3 driven stance DOF per leg (turret yaw = lateral DOF, hip pitch 2:1, pushrod knee); distal STS3032 knuckles on stops in stance",
                 reach_need_mm=dict(upper=round(reach_upper_40 * 1e3), lower=round(reach_lower_40 * 1e3), available_bent=175, available_straight=215),
                 cases=cases, case_used=chosen, F_foot_peak_N=round(crawl["fmax"] * W, 1), sway_mm=round(crawl["sway"] * 1e3),
                 margin_mm=round(margin, 1), hip_servo_Nm=hip_servo and round(hip_servo, 2), knee_servo_Nm=knee_servo and round(knee_servo, 2),
                 yaw_servo_Nm=lat_servo and round(lat_servo, 2),
                 ratios_cont=dict(hip=r_hip and round(r_hip, 2), knee=r_knee and round(r_knee, 2), yaw=r_lat and round(r_lat, 2)),
                 speed_mm_s=speed, pts=dict(margin=round(m_pts, 2), torque=round(tq_pts, 2), dof=dof_pts), score=round(c2, 2))

# ------------------------------------------------------------------ C3 flight control
m_b, e_b = 0.44, 0.060                                       # battery 0.44 kg [repo rev6.1], +-60 mm [variant]
auth = m_b * G * e_b
auth_corr = auth * (1 - m_b / M)
hold_deg = math.degrees(auth / 4.2)
p1p = (0.27 * 0.14, 0.27 * 0.72)                             # bushed bore [v2 pitch sweep]
c3 = 5 * clamp(auth / 0.56) + 0 + (2 if p1p[1] < 0.5 * auth else 0) + 1      # +1: fixed foot pad [criteria]
out["C3"] = dict(authority_Nm=round(auth, 3), authority_corrected_Nm=round(auth_corr, 3), hold_angle_deg=round(hold_deg, 2),
                 launch_cup=False, foot_pad=True, P1_bushed_Nm=[round(x, 3) for x in p1p], P1_vs_half_auth=round(0.5 * auth, 3),
                 collective=False, yaw="differential rpm, 0.13 N m per 1 % [repo]", score=round(c3, 2),
                 note="1P passes at 0.14 deg (0.04 N m) and fails at 0.72 deg (0.19 > 0.13); scored at the worst case")

# ------------------------------------------------------------------ C6 loads
def cf(masses, r_start):
    F, r = 0.0, r_start
    for m in masses:
        F += m * OM ** 2 * (r + S_SEG / 2); r += S_SEG
    return F
F_root = cf(seg_masses, r0) + ROOT_FIT * OM ** 2 * (r0 - 0.005)        # root fitting just inside segment 1 [guessed]
F_knee = cf(seg_masses[1:], r0 + S_SEG)
d_root, d_knee = 0.004, 0.003                                # hardened dowels [design choice]
tau_root = F_root / (2 * math.pi * (d_root / 2) ** 2) / 1e6  # double shear [calc]
tau_knee = F_knee / (2 * math.pi * (d_knee / 2) ** 2) / 1e6
tau_allow = 0.6 * 600                                        # 0.6 x yield of a shelf hardened dowel, 600 MPa [guessed low]
lug_root = F_root / 2 / (0.006 * 0.008) / 1e6                # 2 flanged bronze bushes OD 6 x 8 [guessed sizes]
lug_knee = F_knee / 2 / (0.005 * 0.006) / 1e6                # 2 bushes OD 5 x 6 [guessed]
T_CAP = 86.1                                                 # tapered pin lock capacity [repo v2 locks_sweep O1_pin]
SF_walk, SF_land = T_CAP / 8.3, T_CAP / 49.8
# pushrod in the femur, 5 g at mid femur [guessed]; half its CF reaches the 12 mm horn [guessed geometry]
F_rod = 0.005 * OM ** 2 * (r0 + 0.0275)
horn = 0.5 * F_rod * 0.012
# landing (0.3 m, legs, 4 feet 156 N each) into the driven hip and knee [repo v2 locks_sweep L_foot_4feet]
lev_hip = (cases[chosen]["hip_joint_Nm"] / (crawl["fmax"] * W)) if chosen else 0.062
lev_knee = (cases[chosen]["knee_Nm"] / (crawl["fmax"] * W)) if chosen else 0.031
land_hip_servo = 156 * lev_hip / 2
land_knee_servo = 156 * lev_knee
# flight lift moment at knuckle 2 if held straight, and natural coning [calc, v2 arm_form method]
Tb = T / 2 / NB
kl = Tb / ((R_TIP ** 3 - r0 ** 3) / 3)
def lift_moment(rk, n=400):
    s, dr = 0.0, (R_TIP - rk) / n
    for i in range(n):
        r = rk + (i + 0.5) * dr; s += kl * r ** 2 * (r - rk) * dr
    return s
rk2 = r0 + 2 * S_SEG
Ml_k2 = lift_moment(rk2)
Mc_k2 = sum(m * OM ** 2 * (r0 + (i + 0.5) * S_SEG) * (r0 + (i + 0.5) * S_SEG - rk2) for i, m in enumerate(seg_masses) if r0 + (i + 0.5) * S_SEG > rk2)
Ml_hip = lift_moment(r_root)
Mc_hip = sum(m * OM ** 2 * (r0 + (i + 0.5) * S_SEG) * (r0 + (i + 0.5) * S_SEG - r_root) for i, m in enumerate(seg_masses))
c6 = 10 - 0                  # no part above its rpm rating (no slip ring; pogo pins retract with the lock pin)
c6 -= 2 if (SF_land < 1.5) else 0
c6 -= 2 if max(lug_root, lug_knee) > 39 else 0
c6 -= 1 if F_root > 2000 else 0
c6 -= 1                      # landing moment reaches the hip (2:1) and knee (pushrod) servo gears
out["C6"] = dict(rpm=round(RPM), F_root_N=round(F_root), F_knee_pin_N=round(F_knee),
                 root_pin=dict(d_mm=4, tau_MPa=round(tau_root), allow_MPa=tau_allow, lug_bearing_MPa=round(lug_root, 1)),
                 knee_pin=dict(d_mm=3, tau_MPa=round(tau_knee), lug_bearing_MPa=round(lug_knee, 1)),
                 lock=dict(cap_Nm=T_CAP, SF_walk=round(SF_walk, 1), SF_land=round(SF_land, 2), fuse="printed shear sleeve in series [variant]",
                           ball_drop_bound_Nm="199 [repo v2 locks_sweep] -> fuse sacrificed, SF 0.43 on the pin alone"),
                 knuckle_landing=dict(distal="into back stops/toggles: yes", hip_servo_Nm=round(land_hip_servo, 2), hip_x_stall=round(land_hip_servo / 2.94, 2),
                                      knee_servo_Nm=round(land_knee_servo, 2), knee_x_stall=round(land_knee_servo / 2.94, 2), into_gears=True),
                 pushrod_cf_N=round(F_rod, 1), knee_horn_Nm=round(horn, 2),
                 flight_flap=dict(lift_M_knuckle2_Nm=round(Ml_k2, 2), coning_k2_deg=round(math.degrees(math.atan(Ml_k2 / Mc_k2)), 1),
                                  lift_M_hip_Nm=round(Ml_hip, 2), coning_hip_deg=round(math.degrees(math.atan(Ml_hip / Mc_hip)), 1),
                                  note="knuckle 2 held straight by its toggle; a servo-only hold would need M/stall"),
                 rpm_parts=["RO80 bell on the mast: 2045-class rpm vs no-load 5040 [repo review] OK",
                            "mast hub ball bearings 68xx/61xx: far below catalogue limits [guessed] OK",
                            "no slip ring; pogo pins on the lock-pin carrier, retracted in flight (0 rpm) [design]",
                            "turret, hip gear and knuckle bushes: static in flight (yaw bolt, toggles)",
                            "equator seam between counter-rotating bands: running gap, relative ~2x rpm, no contact part"],
                 score=c6)

# ------------------------------------------------------------------ C5 per joint
g_out = OM ** 2 * (r0 + 3.5 * S_SEG) / G                     # STS3032 of knuckle 4, in segment 4 [calc]
env_32 = MOT["STS3032"]["size"][1] + 4.0                     # 12.1 + 2 x 2 mm walls [criteria]
lift_seg_hold = 0.042 * G * 0.06 + 0.022 * G * 0.10          # stow curl, lifting the outboard segments [calc rough]
joints = [
 ("turret yaw", "STS3215 in band, direct", f"stance lateral {lat_servo and round(lat_servo,2)} N m = {lat_servo and round(lat_servo/2.94,2)} stall; flight drag on yaw bolt", "in shell"),
 ("hip pitch", "STS3215 in band, printed 2:1", f"stance {hip_servo and round(hip_servo,2)} N m = {hip_servo and round(hip_servo/2.94,2)} stall; flight: hold at coning {round(math.degrees(math.atan(Ml_hip / Mc_hip)),1)} deg ~0", "in shell"),
 ("knee K1", "STS3215 on turret, M3 pushrod", f"stance {knee_servo and round(knee_servo,2)} N m = {knee_servo and round(knee_servo/2.94,2)} stall; flight horn {round(horn,2)} N m", "in shell"),
 ("K2, K3", "STS3032 each, in segments 2, 3", f"stance on stops 0; stow curl ~{round(lift_seg_hold,2)} N m = {round(lift_seg_hold/0.441,2)} stall; flight on toggle", f"{env_32:.1f} mm needed vs {T_SEG*1e3:.1f} mm: FAILS by {env_32 - T_SEG*1e3:.1f} mm; length 23.2 < 40 OK"),
 ("K4 toe", "STS3032 in segment 4", "stance contact at K4 barrel, toe free; stow curl small", "same envelope fail"),
]
c5 = 10 - 0 - 0 - 0 - 1 - max(0, int((g_out - 500) // 500))
out["C5"] = dict(joints=joints, g_outer_motor=round(g_out), envelope_STS3032_mm=env_32, segment_t_mm=T_SEG * 1e3,
                 mass_per_joint_g=round(m_per_arm * 1e3 / 6, 1), motors_per_arm=6, score=c5)

# ------------------------------------------------------------------ C4 BOM
SRCH = "[search summary quoted in v2 sweeps; page not opened]"
BOM = [
 ("CubeMars RO80 KV105 outrunner (band hub motor on the mast)", 2, 115.0, "[search] store.cubemars.com 104.90 (sold out), others 115-191, page not opened"),
 ("shelf FOC driver with encoder input (ODrive S1 / moteus class)", 2, 100.0, "[guessed]"),
 ("AS5047P encoder board + magnet", 2, 15.0, "[guessed]"),
 ("Feetech STS3215 12 V (yaw, hip, knee x 4 legs + 2 slide)", 14, 22.0, "[search] Seeed C047 USD 22 " + SRCH),
 ("Feetech STS3032 (knuckles 2-4 x 4 arms)", 12, 41.7, "[search] RobotShop USD 41.66 " + SRCH),
 ("Feetech SCS0009 (6 park-lock pins, 4 turret yaw bolts)", 10, 9.0, "[search] Seeed USD 9 " + SRCH),
 ("2S 300 mAh LiPo rotor pack", 2, 8.0, "[guessed]"),
 ("rotor board: ESP32-C3 module, 12 V + 6 V buck modules, bus-servo adapter", 2, 25.0, "[guessed]"),
 ("spring pogo-pin connector pair (5-6 pin, 2 A per pin)", 4, 6.0, "[guessed]"),
 ("main 6S ~3300 mAh LiPo (60 Wh usable class)", 1, 65.0, "[guessed]"),
 ("BMS / power distribution", 1, 20.0, "[guessed]"),
 ("flight controller + IMU + radio/compute + eye camera", 1, 90.0, "[guessed]"),
 ("mast hub ball bearings (68xx class)", 4, 5.0, "[guessed]"),
 ("turret bearings (thin 68xx class), 2 per turret", 8, 4.0, "[guessed]"),
 ("flanged bronze bushes assortment (hips 4x6x8, knuckles 3x5x6)", 2, 12.0, "[guessed]"),
 ("hardened dowel assortment 3 and 4 mm", 1, 15.0, "[guessed]"),
 ("M3 pushrods + ball links", 4, 3.0, "[guessed]"),
 ("MGN7 rail + carriage (2-axis battery slide)", 2, 12.0, "[guessed]"),
 ("ball plungers + Belleville discs (detents)", 1, 35.0, "[guessed]"),
 ("steel taper pins, inserts", 1, 20.0, "[guessed]"),
 ("rubber foot pad", 1, 5.0, "[guessed]"),
 ("wire, connectors, screws, heat-set inserts", 1, 40.0, "[guessed]"),
 ("PETG + nylon filament ~2.5 kg", 1, 60.0, "[guessed]"),
]
bom = sum(q * u for _, q, u, _ in BOM)
non_shelf = []                # shelf FOC driver instead of the repo custom board; no machined parts
tight = []                    # hips and knuckles bushed; taper pins self-centre
oversize = ["band U ring, 300 mm OD at the equator seam", "band L ring, 300 mm OD"]   # [calc] unless each band is split into 4 bolted quarters
n_act = 4 * 6 + 2 + 6 + 4 + 2       # leg motors, slide, park pins, yaw bolts, rotor motors
n_bought = sum(q for _, q, _, _ in BOM)
n_printed = 4 * 10 + 35             # per arm 5 segments, root fitting, turret, 2 gears, knee crank; shell ~35 [guessed]
d_bom = max(0, int((bom - 1200) // 300)) + (1 if (bom - 1200) % 300 and bom > 1200 and False else 0)
c4 = 10 - 2 * len(non_shelf) - len(tight) - len(oversize) - d_bom - (1 if n_act > 30 else 0)
c4 = max(0, c4)
out["C4"] = dict(bom=[dict(item=i, qty=q, usd=u, tag=t) for i, q, u, t in BOM], bom_usd=round(bom), non_shelf=non_shelf,
                 tight_fit=tight, oversize=oversize, actuators=n_act, bought_items=n_bought, printed_parts=n_printed,
                 deductions=dict(non_shelf=0, tight=0, oversize=-len(oversize), bom=-d_bom, actuators=-1 if n_act > 30 else 0),
                 score=c4, note="splitting each band into 4 bolted quarters removes -2 but adds 8 bolted joints in 2000 rpm rings")

# ------------------------------------------------------------------ C7, C8
C7 = {"1 segments wider than long (65 x 40)": 1, "2 >= 3 segments (5)": 1,
      "3 hand3 knuckle: curl one way, back stop, toggles, detents (palm relief assumed, not drawn)": 1,
      "4 no eighths / Z-fold / C3 chain": 1, "5 extended arms are the blades": 1, "6 blades on two spinning bands": 1,
      "7 fixed top cap with the eye on the mast": 1, "8 same arms are the legs": 1,
      "9 fold and clasp as the sphere: only with crossing stow, lower arms 6 mm into the mast keep-out (marginal)": 1,
      "10 skin: flush turret bosses; bottom foot pad is a flat (~3 mm) not a protrusion": 1}
c7 = sum(C7.values())
tau_roll = m_b * G * e_b
slope = math.degrees(math.asin(tau_roll / (M * G * R_S))) - math.degrees(0.01)
c8 = 5 + 5 * clamp(slope / 5)
out["C7"] = dict(items=C7, score=c7)
out["C8"] = dict(step_mm="<=1 with printed spherical segment skins and detents/toggles [guessed]; needs the 6 mm mast overrun fixed",
                 detent_hold="yes, ball plungers + curled-end toggles, servos off", tau_Nm=round(tau_roll, 3), slope_deg=round(slope, 2),
                 score=round(c8, 2))

W8 = dict(C1=0.18, C2=0.18, C3=0.11, C4=0.15, C5=0.12, C6=0.12, C7=0.09, C8=0.05)
out["weighted_total"] = round(sum(W8[k] * out[k]["score"] for k in W8), 2)

if __name__ == "__main__":
    with open(os.path.join(HERE, "rough_out.json"), "w") as f:
        json.dump(out, f, indent=1, default=str)
    for k, v in out.items():
        print("==", k)
        if isinstance(v, dict):
            for kk, vv in v.items():
                if kk == "bom":
                    for b in vv: print("   ", b["qty"], "x", b["item"], b["usd"], b["tag"])
                elif kk in ("cases", "joints", "items", "additions"):
                    print("  ", kk, ":")
                    for x in (vv.items() if isinstance(vv, dict) else vv): print("     ", x)
                else:
                    print("  ", kk, ":", vv)
        else:
            print("  ", v)
