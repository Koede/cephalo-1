#!/usr/bin/env python3
"""Cephalo-0 lift study v2, ROUGH ESTIMATE of variant V1: rev6.1 baseline
(cord-curled plate arms, cap + band coax, canted hinge, battery slide).

Run: python3 -I rough.py     (standard library only; prints a report and writes rough_out.json next to it)

Tags: [repo] repo or project file (path in the comment), [calc] computed here (formula in the code),
[guessed] no source, [search] search-result text only: the vendor page could NOT be opened from this
session (the hosts are outside the allowed network), so these prices are NOT [looked-up].
Nothing here is measured.
"""
import json, math, os

G, RHO, ETA, P_FIX, E_WH = 9.81, 1.2, 0.83, 30.0, 60.0      # [criteria]
Q_LIM = 3.6                 # N m per rotor, RO80 + ESC limit used by rev6 [repo stage7/cephalo0-rev6.md]
CL = 0.538                  # blade Cl calibrated on rev6 rotor A [repo v2 arm_form_sweep_out.txt]
R_S = 0.150                 # ball radius [repo]
out = {}

def clamp(x, a=0.0, b=1.0):
    return max(a, min(b, x))

# ------------------------------------------------------------------ mass
# rev6.1 arm masses from the parts list (segments + 3 servos + cord, crank, bolts) [repo rev6/parts_list.csv]
ARM_A, ARM_B = 0.3558, 0.34822
arms = 2 * ARM_A + 2 * ARM_B
M_method = 3.50 * 1.05 + arms          # core 3.50 raw x 1.05 + arms [criteria rule; repo arm lumps]
M_repo = 5.30                           # 52 N hover thrust of rev6.1 [repo brief; rev6 doc trims 5.26 kg / 51.6 N]
M_body3 = 5.416                         # body3 total with 5 % margin [repo body3/body_spec.json mass]
M = M_repo                              # V1 uses the repo figure directly [criteria]
out["mass"] = dict(arms_kg=round(arms, 3), M_method_kg=round(M_method, 3), M_repo_kg=M_repo, M_body3_kg=M_body3, M_used_kg=M)

# ------------------------------------------------------------------ C1 hover
# rotor geometry: A tip 0.3635, root 0.14, chord 0.080, 2 blades [repo arm_form_sweep calibrate()];
# B tip 0.3314 [repo cephalo0/flight/flight_params.json], root 0.14 [guessed = A], chord 0.080 [repo]
ROT = {"A": dict(R=0.3635, r0=0.14, c=0.080, nb=2), "B": dict(R=0.3314, r0=0.14, c=0.080, nb=2)}
RPM_REPO = {"A": 1744, "B": 2045}       # [repo rev6.1]
Q_REPO = 2.74                           # N m per rotor [repo rev6.1]
# section t/c: rev6 segment STL bbox 80 wide x 17.2-22.3 thick (incl. the 5.4 mm sagitta of an 80 mm
# chord on R150 and the barrels) [repo STL, bbox computed in this session] -> effective 12-17 mm
sag = R_S - math.sqrt(R_S ** 2 - 0.040 ** 2)
tc_bbox = (0.0172 / 0.080, 0.0223 / 0.080)
tc_eff = ((0.0172 - sag) / 0.080, (0.0223 - sag) / 0.080)
def fm_rule(tc):
    return 0.45 if tc <= 0.24 else (0.40 if tc <= 0.30 else 0.33)   # [guessed rule, v2]
tc_mid = sum(tc_eff) / 2
FM = fm_rule(tc_mid)                     # 0.45, also the repo anchor for rev6 flat printed arms
K_CX = 1.28
T = M * G

def hover(Mx, area, fm=FM, hold_W=0.0):
    Tx = Mx * G
    Ps = Tx ** 1.5 / math.sqrt(2 * RHO * area) * K_CX / fm
    Pb = Ps / ETA + P_FIX + hold_W
    return Ps, Pb, E_WH * 60 / Pb

A_full = math.pi * (ROT["A"]["R"] ** 2 + ROT["B"]["R"] ** 2) / 2
A_ann = A_full - math.pi * R_S ** 2
HOLD = 2 * 7.7      # W: both rotors hold arm servos in flight (winch holds the cord at the curl limit) [criteria example 7.7 W per rotor]
Ps, Pb, t_full = hover(M, A_full, hold_W=HOLD)
_, Pb_a, t_ann = hover(M, A_ann, hold_W=HOLD)
rot = {}
for g, r in ROT.items():
    k = 0.5 * RHO * CL * r["nb"] * r["c"] * (r["R"] ** 3 - r["r0"] ** 3) / 3
    om = math.sqrt(T / 2 / k)
    Q = Ps / 2 / om
    rot[g] = dict(rpm=round(om * 60 / 2 / math.pi), omega=om, Q_Nm=round(Q, 2), ratio=round(Q / Q_LIM, 2),
                  rpm_repo=RPM_REPO[g], ratio_repo=round(Q_REPO / Q_LIM, 2))
worst_ratio = max(v["ratio"] for v in rot.values())
c1 = 10 * clamp((t_full - 1.5) / 2.0)
if worst_ratio > 0.90: c1 = min(c1, 3)
if worst_ratio > 1.00: c1 = 0
sens = {f"M {m:.3f} kg": round(hover(m, A_full, hold_W=HOLD)[2], 2) for m in (M_method, M_repo, M_body3)}
sens["FM 0.40 (bbox t/c)"] = round(hover(M, A_full, fm=0.40, hold_W=HOLD)[2], 2)
out["C1"] = dict(T_N=round(T, 1), A_full_m2=round(A_full, 4), A_annulus_m2=round(A_ann, 4),
                 tc_bbox=[round(x, 3) for x in tc_bbox], tc_eff=[round(x, 3) for x in tc_eff], FM=FM,
                 P_shaft_W=round(Ps), bus_W=round(Pb), hold_W=HOLD, hover_min_full=round(t_full, 2),
                 bus_W_annulus=round(Pb_a), hover_min_annulus=round(t_ann, 2),
                 rotors={g: {k: v for k, v in d.items() if k != "omega"} for g, d in rot.items()},
                 repo_line="2.7-3.1 min, 2.74 N m = 76 % [repo]; 1.5-1.7 min with the vendor RO80 constants [repo review F03]",
                 sensitivity_min=sens, score=round(c1, 2))

# ------------------------------------------------------------------ C6a centrifugal root pull
# segment masses [repo rev6/parts_list.csv] at centroid radii hypot(x, y) [repo rev6/rev6_incidence.json]
SEG_A = [(28.81, 129.9), (27.25, 164.8), (25.93, 194.7), (24.59, 225.8), (23.03, 256.9), (21.66, 287.1), (20.29, 317.1), (15.54, 332.8)]
SEG_B = [(33.57, 125.0), (28.5, 156.3), (27.16, 189.4), (25.26, 219.4), (23.12, 250.1), (21.17, 280.1), (15.84, 295.8)]  # B seg0 radius 125 [guessed]
def pull(segs, om):
    return sum(m * 1e-3 * om ** 2 * r * 1e-3 for m, r in segs)
cf = {}
for g, segs in (("A", SEG_A), ("B", SEG_B)):
    om_m = rot[g]["omega"]; om_r = RPM_REPO[g] * 2 * math.pi / 60
    cf[g] = dict(F_method_N=round(pull(segs, om_m)), F_repo_rpm_N=round(pull(segs, om_r)))
# sim pin loads at 1625 / 1878 rpm scaled by omega^2 to the rev6.1 hover rpm [repo rev6 S3 D7]
pin_sim = {"A_j2": 1310 * (1744 / 1625) ** 2, "B_j1": 1255 * (2045 / 1878) ** 2}
F_root = max(max(v.values()) for v in cf.values())
F_pin = max(max(pin_sim.values()), F_root)
# C6b pins: Ø4 steel pin in two Ø6 x 8 mm brass bushes [repo rev6 STL names pin_exit_d4x18.1, bush_exit_od6_id4x8]
tau_pin = F_pin / (2 * math.pi * 0.002 ** 2) / 1e6           # double shear, MPa [calc]
tau_allow = 0.6 * 600                                         # MPa, 0.6 x yield of a shelf hardened dowel, yield 600 [guessed low]
lug = F_pin / 2 / (0.006 * 0.008) / 1e6                       # bush OD on the printed lug, each side carries F/2 [calc]
bolt_insert_lug = 26.3                                        # MPa, B L0 insert on PETG at 2060 rpm [repo rev6 5.2]
# C6c rotor park lock: bistable tapered pin, capacity 86.1 N m [repo v2 locks_sweep O1_pin]
SF_walk, SF_land = 86.1 / 8.3, 86.1 / 49.8
# C6d knuckles: foot load presses the end faces (flexion stops) [repo legs-up 4.1]; root sits on the
# crank-rocker toggle, the crank still sees 0.19 N m per 13.3 N foot [repo legs-up 4.3]
crank_land_4ft = 0.19 * 156 / 13.3; crank_land_2ft = 0.19 * 312 / 13.3       # [calc, landing foot loads repo v2 locks sweep]
# C6e rpm: commodity slip rings 250-800 rpm vs 1744-2045 [repo review F04]; RO80 no-load 5040 rpm [repo review]
c6 = 10 - 3            # slip ring run above its rating (one part class; -6 if counted per rotor)
c6 -= 0                # park lock SF 1.73 >= 1.5
c6 -= 2 if max(lug, bolt_insert_lug) > 39 else 0
c6 -= 1 if F_root > 2000 else 0
c6 -= 1                # landing moment reaches the crank servo gear through the toggle (0.9 x stall on 2 feet)
out["C6"] = dict(root_pull_N=cf, pin_sim_scaled_N={k: round(v) for k, v in pin_sim.items()},
                 B_body_hinge_bolt_N="931 hover, 1369 at 2060 rpm; B body-hinge pin 4833 N if the B crank stays enabled [repo rev6 R2.5]",
                 pin_tau_MPa=round(tau_pin), pin_tau_allow_MPa=tau_allow, lug_bearing_MPa=round(lug, 1), insert_on_PETG_MPa=bolt_insert_lug,
                 park_SF_walk=round(SF_walk, 1), park_SF_land=round(SF_land, 2), fuse="none",
                 crank_landing_Nm_4ft_2ft=[round(crank_land_4ft, 2), round(crank_land_2ft, 2)],
                 crank_landing_x_stall=[round(crank_land_4ft / 4.9, 2), round(crank_land_2ft / 4.9, 2)],
                 rpm_parts="slip ring A 250-800 rated vs 1744; slip ring B vs 2045; RO80 bell 5040 no-load OK; rotor bearings L10 OK [repo body3]",
                 score=c6)

# ------------------------------------------------------------------ C2 walking
W = M * G
F_foot = W / 2                      # quad crawl peak foot [criteria]
root_per_N = 1.81 / 13.3            # A root moment per N of foot load [repo legs-up 4.1]
M_hip = root_per_N * F_foot
crank_toggle = M_hip / 9.6          # on the toggle, hinge/crank 9.6 [repo legs-up 4.3]
crank_step = M_hip / 1.08           # off the toggle, minimum ratio 1.08 [repo legs-up 4.3]
CONT_3250 = 4.9 / 3
ratio_toggle, ratio_step = crank_toggle / CONT_3250, crank_step / CONT_3250
ratio_standup = 3.62 / CONT_3250    # S2 crank peak 3.62-3.82 N m [repo rev6]
margin = 0.0 - 1.5                  # one-leg lift, no sway: CG on the diagonal [repo v2 legs_sweep shared], minus CG tol [repo]
margin_slide = 2.49 * math.cos(math.radians(45)) - 1.5   # best case if the slide pushes the CG off the diagonal [calc]
tq_pts = 3 if ratio_step <= 0.8 else 3 * clamp((1.5 - ratio_step) / 0.7)
c2 = 4 * clamp(margin / 80) + tq_pts + 0
out["C2"] = dict(dof="1 effective DOF per leg (crank-swung exit/body hinge); knuckles cord-curled by one winch, no lateral DOF, no hip yaw [repo]",
                 F_foot_N=round(F_foot, 1), hip_joint_Nm=round(M_hip, 2), crank_on_toggle_Nm=round(crank_toggle, 2),
                 crank_off_toggle_Nm=round(crank_step, 2), ratio_on_toggle=round(ratio_toggle, 2), ratio_step=round(ratio_step, 2),
                 ratio_standup_peak=round(ratio_standup, 2), margin_mm=margin, margin_with_slide_mm=round(margin_slide, 2),
                 speed_mm_s=0, gait="none: stands, cannot step [repo]", pts=dict(margin=0, torque=round(tq_pts, 2), dof=0),
                 score=round(c2, 2))

# ------------------------------------------------------------------ C3 flight control
m_b, e_b = 0.44, 0.030                                   # [repo rev6.1]
auth = m_b * G * e_b                                     # = T x (m e / M) with T = M g [calc]
auth_corr = auth * (1 - m_b / M)                         # if the body moves back by m e / M [calc]
auth_body3 = 0.7132 * G * 0.030                          # body3 X slide 713 g x 30 mm [repo body3 steering]
hold_deg = math.degrees(auth / 4.2)
p1p_printed = (0.27 * 2, 0.27 * 3); p1p_bushed = (0.27 * 0.14, 0.27 * 0.72)
c3 = 5 * clamp(auth / 0.56) + 0 + (2 if p1p_bushed[1] < 0.5 * auth else 0) + (1 if hold_deg >= 5 else 0)
c3_b3 = 5 * clamp(auth_body3 / 0.56)
out["C3"] = dict(authority_Nm=round(auth, 3), authority_corrected_Nm=round(auth_corr, 3), authority_body3_Nm=round(auth_body3, 3),
                 hold_angle_deg=round(hold_deg, 2), launch_cup=True, P1_printed_Nm=[round(x, 2) for x in p1p_printed],
                 P1_bushed_Nm=[round(x, 2) for x in p1p_bushed], collective=False, yaw="differential rpm 0.13 N m per 1 %",
                 score=round(c3, 2), score_body3_slide=round(c3_b3, 2))

# ------------------------------------------------------------------ C5 motor at every joint
OM_A, OM_B = 1744 * 2 * math.pi / 60, 2045 * 2 * math.pi / 60
r_servo = 0.125                                     # m, servo pocket radius in the cap/band [guessed from pocket polar 25-86.6 deg]
g_A, g_B = OM_A ** 2 * r_servo / G, OM_B ** 2 * r_servo / G
joints = [
 ("exit/body hinge (swing)", "STS3250 via crank-rocker, in the shell", f"stand-up peak 3.62-3.82 N m = 0.74-0.78 stall; step off toggle {crank_step:.2f} N m = {crank_step/4.9:.2f} stall; B crank in prop mode 2.3 N m = 0.47 stall [repo]"),
 ("knuckles A j3-j6, B j1-j4", "coupled: one STS3215 winch + cord per arm", "stance load into flexion stops; winch 32-33 N of 294 N = 0.11 [repo]"),
 ("tail knuckles A j7-j9, B j5-j6", "passive torsion spring 0.5 N m/rad", "0.105 N m spring vs 0.12 N m foot load (margin 0.015) [repo legs-up]"),
 ("arm lock bolt", "SCS0009", "not a joint"),
]
c5 = 10 - 4 - 1           # -4 knuckles not individually motored; -1 crank class 0.66-0.78 stall held during stand-up/step
c5 -= max(0, int((max(g_A, g_B) - 500) // 500))
out["C5"] = dict(joints=joints, g_outer_motor=dict(A=round(g_A), B=round(g_B)), envelope="no motor in a segment (all in shell pockets); an STS3215 (24.7 mm + 4 mm walls) would not fit the 12-17 mm section",
                 driven_dof_per_arm=1, motors_per_arm=3, joints_per_arm={"A": 8, "B": 7},
                 arm_mass_g={"A": 355.8, "B": 348.2}, g_per_motor=round(ARM_A * 1e3 / 3, 1), score=c5)

# ------------------------------------------------------------------ C4 parts list
# (item, qty, unit USD, tag)
BOM = [
 ("CubeMars RO80 KV105 Hall outrunner (rotor motor)", 2, 115.0, "[search] store.cubemars.com/products/ro80 104.90 (sold out); ca.robotshop.com 164-191; ozrobotics 114.90; page not opened"),
 ("rotor ESC / FOC board (repo custom design2 board, custom firmware)", 2, 60.0, "[guessed] PCB + assembly; NOT a shelf ESC"),
 ("rotor board (buck, MCU, servo bus, lock driver)", 2, 25.0, "[guessed] custom PCB"),
 ("Feetech STS3250 12 V 50 kg.cm (swing crank)", 4, 74.0, "[search] openelab.com/products/feetech-sts3250-c002-servo-12v 73.99; page not opened"),
 ("Feetech STS3215 (cord winch x4, steering x2)", 6, 22.0, "[search] Seeed C047 USD 22 [repo v2 arm_form_sweep tag]"),
 ("Feetech SCS0009 (arm lock x4, park pins x3)", 7, 9.0, "[search] Seeed USD 9 [repo v2 arm_form_sweep tag]"),
 ("brush slip ring per rotor, 8 rings 2 A (repo: drum + brush carrier, no part number)", 2, 50.0, "[guessed]; shelf capsules 12 wire 2 A are 20-28 USD at 250-300 rpm [search adafruit.com/products/1196, sparkfun ROB-13065]"),
 ("8S LiPo pack (60 Wh usable class)", 1, 75.0, "[guessed]"),
 ("BMS board", 1, 20.0, "[guessed]"),
 ("rotor bearings, thin section, 2 per rotor", 4, 10.0, "[guessed]"),
 ("AS5047P-class encoder board + magnet", 2, 15.0, "[guessed]"),
 ("flight controller + IMU + radio/compute + eye camera", 1, 90.0, "[guessed]"),
 ("hinge pins Ø3/Ø4, brass bushes, E-clips (about 60 joints' worth)", 1, 35.0, "[guessed]"),
 ("ball plungers (detents) + Belleville DIN 2093 discs", 1, 35.0, "[guessed]"),
 ("17-4PH Ø5 bolts, Ø6 park pins, steel inserts", 1, 20.0, "[guessed]"),
 ("Al doublers 2.3 mm, steel coupler plates 5x3 + bronze inserts, alu spools, crank links (custom cut)", 1, 40.0, "[guessed]"),
 ("UD CFRP strap stock 6x3, UHMWPE cord", 1, 20.0, "[guessed]"),
 ("wire, connectors, screws, heat-set inserts", 1, 40.0, "[guessed]"),
 ("PETG/PA-CF filament about 1.5 kg", 1, 45.0, "[guessed]"),
]
bom_usd = sum(q * u for _, q, u, _ in BOM)
non_shelf = ["custom ESC/rotor PCBs with own FOC firmware (closed loop not robust) [repo review]",
             "custom-cut metal: Al doublers, steel coupler plates with bronze inserts, alu spools [repo rev6/body3]",
             "home-made drum/brush slip ring for 1744-2045 rpm, no part number; a rated ring is industrial >150 USD [repo body3, review F04]"]
tight = ["ball-mode radius margin 0.13 mm and ESC box 0.05 mm margin, below FDM tolerance [repo rev6 S1, review F19]"]
oversize = ["shell_cap 255x269 mm", "shell_band 288 mm", "shell_upper 288 mm"]   # [repo body3/stl bbox, computed here]; 4 seam rims and band_ring_B 253-286 mm also > 250 if printed
n_act = 4 * 3 + 2 + 2 + 3
n_bought = sum(q for _, q, _, _ in BOM)
n_printed = 206 + 34      # body3/stl files (incl. some bought-part placeholders) + rev6 arm STL instances [repo, counted here]
c4 = 10 - 2 * len(non_shelf) - len(tight) - len(oversize) - max(0, int((bom_usd - 1200) // 300)) - (1 if n_act > 30 else 0)
c4 = max(0, c4)
out["C4"] = dict(bom=[dict(item=i, qty=q, usd=u, tag=t) for i, q, u, t in BOM], bom_usd=round(bom_usd), non_shelf=non_shelf,
                 tight_fit=tight, oversize=oversize, actuators=n_act, parts_count=f"about {n_bought} bought lines-items + about {n_printed} printed/modelled parts",
                 deductions=dict(non_shelf=-2 * len(non_shelf), tight=-len(tight), oversize=-len(oversize),
                                 bom=-max(0, int((bom_usd - 1200) // 300)), actuators=0), score=c4)

# ------------------------------------------------------------------ C7, C8
C7 = {"1 segments wider than long (80 wide x 30-31 mm pitch) [repo STL, rev6_incidence]": 1,
      "2 >= 3 segments (A 10, B 7)": 1,
      "3 hand3 knuckle: curl one way + stop yes, palm relief NO (12 deg curl without palm relief) [repo rev6]": 0,
      "4 no eighths / Z-fold / C3 chain": 1, "5 extended arms are the blades": 1, "6 blades on spinning shell sections": 1,
      "7 upper body and eye still on the mast": 1, "8 same arms are the legs": 1, "9 arms fold and clasp as the sphere": 1,
      "10 no holes/protrusions: B root ears stick out, A coupler notch OPEN 7x8 mm [repo rev6]": 0}
c7 = sum(C7.values())
tau_roll = m_b * G * e_b
slope = math.degrees(math.asin(tau_roll / (M * G * R_S))) - math.degrees(0.01)
c8 = 5 + 5 * clamp(slope / 5)
out["C7"] = dict(items=C7, score=c7)
out["C8"] = dict(step_mm=0.13, detent_hold="yes, ball plungers set dA, servos off 3 s within 0.1 deg [repo rev6 S1]",
                 tau_Nm=round(tau_roll, 3), slope_deg=round(slope, 2), score=round(c8, 2))

W8 = dict(C1=0.18, C2=0.18, C3=0.11, C4=0.15, C5=0.12, C6=0.12, C7=0.09, C8=0.05)
total = sum(W8[k] * out[k]["score"] for k in W8)
out["weighted_total"] = round(total, 2)

if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, "rough_out.json"), "w") as f:
        json.dump(out, f, indent=1, default=str)
    for k, v in out.items():
        print("==", k)
        if isinstance(v, dict):
            for kk, vv in v.items():
                if kk == "bom":
                    for b in vv: print("   ", b["qty"], "x", b["item"], b["usd"], b["tag"])
                else:
                    print("  ", kk, ":", vv)
        else:
            print("  ", v)
