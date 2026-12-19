#!/usr/bin/env python3
"""Adversarial review checks of V3 refine.py. Imports ../refine.py read-only (no files written by it).
Run: python3 -I attack_v3.py > attack_v3_out.txt  (about 110 s)."""
import importlib.util, math, os, sys, json
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("refine", os.path.join(HERE, "..", "refine.py"))
rf = importlib.util.module_from_spec(spec); spec.loader.exec_module(rf)
o = {}
G = 9.81
# ---------------------------------------------------------------- 1. leg torques with the REAL turret axis
# The turret axis n is the sphere normal at polar 75/105 deg: 15 deg above / below horizontal radial [refine N_OFF, pitch section].
# refine.leg_group treats 'yaw' as a rotation about the VERTICAL. Here: moment of the foot force about n, and hip/knee moments
# about the normal of the leg plane that contains n [calc].
C = rf.cands[0]; W = rf.W
res = {}
for g in ("U", "L"):
    d = C[g]; el = math.radians(rf.N_OFF[g])
    n = np.array([math.cos(el), 0.0, math.sin(el)])
    hz = rf.z_hip[g]; zf = -(rf.R_S + C["belly"]) + rf.BARREL
    b_eff = d["b_eff"]
    yaw0 = yawL = hip = knee = 0.0; psis = []
    for name in [k for k in rf.GROUP if rf.GROUP[k] == g]:
        az = C["crawl"]["az"][name]
        u = np.array([math.cos(math.radians(az)), math.sin(math.radians(az))]); v = np.array([-u[1], u[0]])
        for (x, y, f) in C["crawl"]["samples"][name]:
            p2 = np.array([x, y]) - rf.r_hip * u
            p = np.array([float(p2 @ u), float(p2 @ v), zf - hz])
            F = f * W; Fv = np.array([0, 0, -F])
            ff = np.array([0, rf.LAT_MU * F, 0])                   # refine's lateral (tangential) foot force, 0.2 F
            yaw0 = max(yaw0, abs(np.cross(p, Fv) @ n))
            yawL = max(yawL, abs(np.cross(p, Fv) @ n) + abs(np.cross(p, ff) @ n))
            # leg plane through n and p
            ua = p @ n; perp = p - ua * n; w = np.linalg.norm(perp); e2 = -perp / w
            m0 = np.array([math.sin(el), 0, -math.cos(el)])
            psis.append(math.degrees(math.atan2(perp[1], perp @ m0)))
            s = rf.ls.ik2(ua, -w, rf.A_FEM, b_eff)
            if s is None:
                continue
            q1 = s[0]; K1 = rf.A_FEM * (math.cos(q1) * n + math.sin(q1) * e2)
            h = np.cross(n, e2)
            hip = max(hip, abs(np.cross(K1, Fv) @ h)); knee = max(knee, abs(np.cross(p - K1, Fv) @ h))
    cont = rf.MOT["STS3215"]["cont"]; stall = rf.MOT["STS3215"]["stall"]
    res[g] = dict(turret_rot_deg=[round(min(psis), 1), round(max(psis), 1)], refine_yaw_deg=d["yaw"],
                  yaw_Nm_vertical_only=round(yaw0, 2), yaw_Nm_with_lat=round(yawL, 2),
                  yaw_over_cont=[round(yaw0 / cont, 2), round(yawL / cont, 2)], yaw_over_stall=[round(yaw0 / stall, 2), round(yawL / stall, 2)],
                  refine_yaw_Nm=round(d["lat"], 2), hip_joint_Nm=round(hip, 2), refine_hip_joint_Nm=round(d["hip"], 2),
                  knee_joint_Nm=round(knee, 2), refine_knee_joint_Nm=round(d["knee"], 2))
o["legs_real_turret_axis"] = res
# ---------------------------------------------------------------- 2. centrifugal moment about the turret axis at the pitch index
om = rf.om_w; el = math.radians(15.0); n = np.array([math.cos(el), 0, math.sin(el)])
def U_cf(psi):
    E = 0.0
    for i, m in enumerate(rf.segs):
        L = rf.L0 + (i + 0.5) * rf.S_SEG
        v = np.array([L, 0, 0.0])
        vr = v * math.cos(psi) + np.cross(n, v) * math.sin(psi) + n * (n @ v) * (1 - math.cos(psi))
        P = np.array([rf.r_hip, 0, 0]) + vr
        E -= 0.5 * m * om ** 2 * (P[0] ** 2 + P[1] ** 2)
    return E
psi = math.radians(rf.psi_index); dp = 1e-5
M_cf = -(U_cf(psi + dp) - U_cf(psi - dp)) / (2 * dp)
o["pitch_index_cf_moment"] = dict(psi_deg=round(rf.psi_index, 2), M_cf_Nm=round(M_cf, 2),
    sign="negative = drives psi back to 0 (flattens the blade)", refine_net_Nm=round(rf.M_bolt, 2),
    bolt_force_N_with_cf=round((abs(M_cf) + rf.M_prop + rf.M_aero_pitch) / rf.R_BOLT), refine_bolt_N=round(rf.F_bolt))
# ---------------------------------------------------------------- 3. gust: coax cancel with unequal CL (U carries 63 %)
aU, aL = rf.SPLIT["aU"], rf.SPLIT["aL"]; am = 0.5 * (aU + aL)
CLU, CLL = rf.CL * aU / am, rf.CL * aL / am
kb = 0.5 * rf.NB * rf.RHO * rf.C_SEG * (rf.R_TIP ** 3 - rf.r0 ** 3) / 3
MU_, ML_ = kb * CLU * rf.omU * 2.0, kb * CLL * rf.omL * 2.0
o["gust_2ms"] = dict(CL_U=round(CLU, 3), CL_L=round(CLL, 3), M_U=round(MU_, 3), M_L=round(ML_, 3), net=round(MU_ - ML_, 3),
                     net_over_one=round((MU_ - ML_) / rf.M_gust_one, 2), refine_net=round(rf.M_gust_net, 3))
# ---------------------------------------------------------------- 4. 1P per deg of blade mismatch, V3 rotor
# per blade dT/dtheta ~ T_blade / alpha75 (CL linear in alpha), r_cp = r at which the r^2 lift weighting centres [calc]
Tb = rf.fU * W / 2
rcp = (rf.R_TIP ** 4 - rf.r0 ** 4) / 4 / ((rf.R_TIP ** 3 - rf.r0 ** 3) / 3)
k1p = Tb / aU * rcp
o["P1"] = dict(Tblade_U=round(Tb, 1), alpha75_U=round(aU, 1), r_cp=round(rcp, 3), Nm_per_deg=round(k1p, 2), repo_used=0.27,
               P1_at_0p248deg=round(k1p * rf.mismatch, 3), refine_P1=round(rf.P1, 3))
bud = rf.cg_err + (MU_ - ML_) + rf.M_drag + k1p * rf.mismatch
o["control_budget_corrected"] = dict(total=round(bud, 3), frac=round(bud / rf.auth_c, 2), refine_total=round(rf.budget, 3))
# ---------------------------------------------------------------- 5. stall at 18 deg and voltage if rpm does not drop
o["alpha_18deg"] = dict(alpha_U16=round(aU, 1), alpha_U18_approx=round(aU + 2 * 0.9, 1),
    repo_thin_flat_stall_deg=round(math.degrees(0.75 / 5.0), 1), repo_slab_stall_deg=round(math.degrees(0.8 / 4.0), 1),
    implied_lift_slope_per_rad=round(CLU / math.radians(aU), 2))
mo = rf.MOTORS["RO100 KV55 Lite"]; S = 12
p16 = rf.drive_tab["RO100 KV55 Lite | 12S = 3 x Gens Ace 4S 2600 45C | ODrive Pro | 16 deg"]
om16 = p16["rpm_U"] * math.pi / 30; I16 = p16["I_phase_A"]
Vland16 = ((om16 * math.sqrt(1.1) * 30 / math.pi / mo["kv"] + 1.1 * I16 * mo["R_ll"]) / 0.9) / S
o["voltage_if_U_rpm_stays_at_16deg"] = dict(V_need=p16["V_bus_needed"], land_cell_V_loaded=round(Vland16, 2), refine_land_cell_V=round(rf.V_land_cell, 2))
# ---------------------------------------------------------------- 6. Kt convention and copper loss
Ke_ll_pk = 60 / (2 * math.pi * mo["kv"])
kt_pk = 1.5 * Ke_ll_pk / math.sqrt(3); kt_rms = kt_pk * math.sqrt(2)
I = rf.Q / mo["kt"]; Rph = mo["R_ll"] / 2
o["copper"] = dict(Kt_theory_per_A_peak=round(kt_pk, 3), Kt_theory_per_A_rms=round(kt_rms, 3), vendor_Kt=mo["kt"],
                   Pcu_if_I_peak_W=round(1.5 * I ** 2 * Rph, 1), Pcu_if_I_rms_W=round(3 * I ** 2 * Rph, 1),
                   dT_adiabatic_rms_K=round(3 * I ** 2 * Rph * rf.t_hover * 60 / rf.C_STATOR),
                   Q_if_FM_0p30=round(rf.Q * 0.40 / 0.30, 2), Q_over_rated_FM_0p30=round(rf.Q * 0.40 / 0.30 / mo["T_rated"], 2))
# ---------------------------------------------------------------- 7. pack on a +-60 mm 2-axis slide inside the bottom cap
# pack block 3 x (121 x 27 x 27) [search rcdrone listing] laid side by side: 121 x 81 x 27 mm; slide top just under the seam z=-75 mm
Lp, Wp, Hp = 0.121, 0.081, 0.027
for z_top in (-0.080,):
    z_bot = z_top - Hp
    r_avail_bot = math.sqrt(max(0, (rf.R_S - 0.003) ** 2 - z_bot ** 2))
    corner = math.hypot(Lp / 2 + 0.060, Wp / 2 + 0.060)
    o["pack_fit"] = dict(z_bottom_mm=round(z_bot * 1e3), inner_radius_at_pack_bottom_mm=round(r_avail_bot * 1e3),
                         corner_radius_at_full_diagonal_travel_mm=round(corner * 1e3), edge_at_full_x_travel_mm=round((Lp / 2 + 0.06) * 1e3))
# ---------------------------------------------------------------- 8. structure details
o["lug_root_SF_vs_PETG_low"] = round(19.0 / rf.lug_root, 2)
Ftie_strip = rf.F_tie / 2
o["tie_M3_bearing_MPa"] = round(Ftie_strip / (0.003 * 0.001) / 1e6)
o["g_turret_r115"] = round(om ** 2 * 0.115 / G)
o["g_STS3032_outer"] = round(rf.g_out)
o["F_on_STS3032_body_N"] = round(0.020 * om ** 2 * (rf.r0 + 3.5 * rf.S_SEG))
# ---------------------------------------------------------------- 9. slide speed, regen, encoder
s60 = 0.222; pulley_circ = 0.040                            # GT2 20T, 40 mm per rev [guessed]
v_slide = pulley_circ * (60 / 360) / s60
o["slide"] = dict(speed_mm_s=round(v_slide * 1e3), t_full_travel_s=round(0.060 / v_slide, 2))
o["regen"] = dict(J_total=round(2 * rf.KE_band), P_W=round(2 * rf.KE_band / rf.t_brake), A_at_50V=round(2 * rf.KE_band / rf.t_brake / 50, 1),
                  C_rate=round(2 * rf.KE_band / rf.t_brake / 50 / 2.6, 1))
o["encoder"] = dict(cpr=360, pole_pairs_if_21=21, counts_per_elec_rev=round(360 / 21, 1))
# ---------------------------------------------------------------- 10. script consistency
phiL_fixed = math.degrees(math.atan((rf.SPLIT["viL"] + rf.K_W * rf.SPLIT["viU"]) / (rf.SPLIT["omL"] * rf.r75)))
o["script"] = dict(dtheta_equal_refine=round(rf.dtheta_equal, 2), dtheta_equal_fixed=round(phiL_fixed - rf.phiU, 2),
                   CT_over_sigma_both_rotors=round(rf.CT / (2 * rf.sigma), 3), psi_label="psi_for_16deg holds the 18 deg value",
                   Q_basis="Q = Ps(FM 0.40)/sum(omega16) x 0.963 while power stays Ps: P at 18 deg implied 0.886 Ps")
print(json.dumps(o, indent=1, default=str))
with open(os.path.join(HERE, "attack_v3_out.json"), "w") as f:
    json.dump(o, f, indent=1, default=str)
