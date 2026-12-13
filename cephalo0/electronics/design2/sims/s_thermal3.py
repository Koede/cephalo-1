"""S-THERMAL3 (new in design2 v3): heat for the body3 robot.  python3 s_thermal3.py   (copy of s_thermal.py with the body3 constants; s_thermal.py and its json are kept as the stage 6 baseline)

Four parts.
 A  ESC box in the body3 housing (58.5 x 49.9 x 14.6 mm PETG on a 2 mm Al plate, 90.0 cm2, 67.2 J/K).  Same loss formulas as s_thermal.py (sizing.py FET numbers [recall class, assumed]).
    First the design2 box is rebuilt with the design2 constants to show that the model still gives 63.2 C at max thrust held 184 s (the stage 6 FAIL).
    Then the v3 box: one node (design2 method with the surface scaled), two nodes (plate path into the deck and mast as a thermal mass), and a bound with NO heat path.
    Body3's own numbers (53.9 C one node, 43.8 C two nodes [repo body3 body_spec.json power.esc.thermal]) are reproduced as a check.
 B  Motor winding, two nodes (stator iron and copper; sleeve plus half of the mast and deck).  Constants C1, C2, R12 0.25 K/W, R2a 4 K/W and P_cu from body3 thermal_v2 [repo].  R12 is [assumed] and is the number to bench-test.
    Sensitivity to R12, the time at which the 130 C NTC abort would trip, and max thrust held.
 C  Rotor board: losses at the current budget (8.5 A at 12 V), at the stage-6 plant peak, and in hover with the servos only holding.  Lumped, rotor board mass [assumed].
 D  BMS: FET and shunt loss at hover current, lumped box.
Everything thermal here is [assumed] constants in a lumped model.  A closed-ball heat run with the real parts is the only proof.
Limits: PLA class housing 60 C (the stage 6 criterion, kept), PETG about 75 C [recall], FET junction 125 C [assumed], winding NTC abort 130 C [task text], class F enamel 155 C [recall], ambient 25 C [assumed]."""
import json
import math

import numpy as np

from common_sim import *          # noqa: F401,F403

SZ = json.load(open(os.path.join(DESIGN, "sizing.json")))
B3 = json.load(open("/home/user/cephalo-1/cephalo0/body3/body_spec.json"))       # read only

FSW, E_REF = 20e3, 25e-6
R_LEG = 1.45 * 2.6e-3 / 2 + 0.5e-3 + 0.3e-3
P_LOGIC = 1.6
T_AMB = 25.0
RTH_JB = 45.0
H_EXT = 8.0
T_D2 = 183.8                                  # s, design2 hover (and the length the stage 6 criteria used)
T_H3 = B3["thermal_v2"]["model"]["T_hover_s"]  # 163.9 s, body3 hover [repo]

# design2 box
A_EXT_D2 = 45.6e-4
R_EXT_D2 = 1.0 / (H_EXT * A_EXT_D2)
R_PLATE = 8.0
R_BOX_D2 = 1.0 / (1.0 / R_EXT_D2 + 1.0 / R_PLATE)
C_BOX_D2 = 42.0
P_ROB_D2 = 2 * (79.5 + 6.0 + 8.2) + 14.0
C_ROB_D2 = 5.26e3 * 0.9
D_AIR_D2 = P_ROB_D2 * T_D2 / C_ROB_D2

# body3
PCU3 = B3["thermal_v2"]["model"]["P_cu_W"]
MASS3 = B3["mass"].get("closed_loop_kg") if isinstance(B3.get("mass"), dict) and B3["mass"].get("closed_loop_kg") else 5.421
ESC3 = B3["power"]["esc"]
C_V3, R_V3, A_H3 = ESC3["thermal"]["C_v3"], ESC3["thermal"]["R_v3"], ESC3["thermal"]["A_housing_cm2"] * 1e-4
BOX2 = dict(L=51.5, W=44.0, H=12.0)
A_V2 = 2 * (BOX2["L"] * BOX2["W"] + BOX2["L"] * BOX2["H"] + BOX2["W"] * BOX2["H"]) * 1e-6
EXPO = A_EXT_D2 / A_V2
R_EXT3 = 1.0 / (H_EXT * A_H3 * EXPO)
C_ROB3 = MASS3 * 1e3 * 0.9


def losses(ipk, vbus):
    p_cond = 3 * (ipk / math.sqrt(2)) ** 2 * R_LEG
    p_sw = 3 * FSW * E_REF * (vbus / 30.0) * (2 * ipk / math.pi / 30.0)
    return p_cond, p_sw, P_LOGIC


def one_node(P, T, R, C, d_air):
    return T_AMB + d_air + P * R * (1 - math.exp(-T / (R * C)))


def two_node_box(P, T, d_air):
    C_deck = (math.pi * 68.0 ** 2 * 2.0 * 2.7e-3 + math.pi * (15.0 ** 2 - 12.0 ** 2) * 153.0 * 2.7e-3 * 0.5) * 0.9
    R_pad = 0.5e-3 / (1.5 * 40e-3 * 40e-3) + math.log(68.0 / 30.5) / (2 * math.pi * 167.0 * 0.002)
    R_deck_air = 1.0 / (8.0 * 2 * math.pi * 68.0 ** 2 * 1e-6)
    T1 = T2 = 0.0
    dt = 0.05
    for _ in range(int(T / dt)):
        q12 = (T1 - T2) / R_pad
        T1 += dt * (P - T1 / R_EXT3 - q12) / C_V3
        T2 += dt * (q12 - T2 / R_deck_air) / C_deck
    return T_AMB + d_air + T1, dict(C_deck=C_deck, R_pad=R_pad, R_deck_air=R_deck_air)


def winding(Pcu, t_end, C1, C2, R12, R2a, extra=6.0, dt=0.1, t_stop_at=None):
    T1 = T2 = 0.0
    tr = []
    t_hit = None
    n = int(t_end / dt)
    for k in range(n):
        q = Pcu + extra
        T1 += dt * (q - (T1 - T2) / R12) / C1
        T2 += dt * ((T1 - T2) / R12 - T2 / R2a) / C2
        if k % 10 == 0:
            tr.append((k * dt, T1))
        if t_stop_at is not None and t_hit is None and T_AMB + T1 >= t_stop_at:
            t_hit = k * dt
    return T1, T2, tr, t_hit


def main():
    mt = SZ["headline"]
    hv_iq = B3["motor"]["hover"]["Iq_pk_A"]
    cases = {"hover (body3 Iq 35.9 A pk, 28.6 V)": (hv_iq, 28.58),
             "max thrust held (41.5 A pk, 25.9 V)": (mt["max_thrust_iq_pk"], mt["max_thrust_V_soc15"]),
             "task case 22 A pk, 27 V": (22.0, 27.0)}
    out, crit = {}, []

    # ---- A: ESC box
    P = {k: sum(losses(*v)) for k, v in cases.items()}
    P_mt, P_hv = P["max thrust held (41.5 A pk, 25.9 V)"], P["hover (body3 Iq 35.9 A pk, 28.6 V)"]
    t_d2_check = one_node(P_mt, T_D2, R_BOX_D2, C_BOX_D2, D_AIR_D2)
    out["A_reproduction_design2_max_thrust_C"] = t_d2_check
    out["A_reproduction_stage6_value_C"] = 63.203
    P_ROB3 = 2 * (PCU3 + 6.0 + 8.5) + 14.0
    d_air3 = P_ROB3 * T_H3 / C_ROB3
    out["A_robot_loss_W_body3_hover"] = P_ROB3
    out["A_d_air_body3_hover_K"] = d_air3
    # body3 used the design2 air rise (7.8 K) for its v3 box lines; both are shown
    t1_b3 = one_node(P_mt, T_D2, R_V3, C_V3, D_AIR_D2)
    t2_b3, tn = two_node_box(P_mt, T_D2, D_AIR_D2)
    out["A_v3_one_node_C_body3_method"] = t1_b3
    out["A_v3_two_node_C_body3_method"] = t2_b3
    out["A_body3_values_C"] = dict(one=ESC3["thermal"]["v3_box_one_node_C"], two=ESC3["thermal"]["v3_box_two_node_C"])
    out["A_two_node_parts"] = tn
    out["A_R_v3_K_per_W"] = R_V3
    out["A_R_ext3_K_per_W"] = R_EXT3
    out["A_C_v3_J_per_K"] = C_V3
    out["A_tau_v3_s"] = R_V3 * C_V3
    # conservative: robot loss at max thrust (copper scales with Iq^2), air rise over the full 184 s
    pcu_mt = PCU3 * (mt["max_thrust_iq_pk"] / hv_iq) ** 2
    p_rob_mt = 2 * (pcu_mt + 6.0 + 9.7) + 14.0
    d_air_mt = p_rob_mt * T_D2 / C_ROB3
    out["A_conservative_robot_loss_max_thrust_W"] = p_rob_mt
    out["A_conservative_d_air_K"] = d_air_mt
    t1_cons = one_node(P_mt, T_D2, R_V3, C_V3, d_air_mt)
    t2_cons, _ = two_node_box(P_mt, T_D2, d_air_mt)
    t_adiab = T_AMB + d_air_mt + P_mt * T_D2 / C_V3
    out["A_one_node_conservative_air_C"] = t1_cons
    out["A_two_node_conservative_air_C"] = t2_cons
    out["A_no_heat_path_bound_C"] = t_adiab
    out["A_no_heat_path_bound_body3_air_C"] = T_AMB + D_AIR_D2 + P_mt * T_D2 / C_V3
    out["A_P_total_W"] = P
    out["A_hover_one_node_at_body3_hover_len_C"] = one_node(P_hv, T_H3, R_V3, C_V3, d_air3)
    out["A_hover_steady_held_for_ever_C"] = T_AMB + d_air3 + P_hv * R_V3
    # FET junction at the end
    pc, ps, _ = losses(*cases["max thrust held (41.5 A pk, 25.9 V)"])
    out["A_FET_junction_max_thrust_C"] = t1_cons + (pc + ps) / 12.0 * RTH_JB
    # hold-up path losses (v3)
    i_logic = P_LOGIC / 27.0
    out["A_holdup_path_loss_W"] = i_logic ** 2 * 4.7 + i_logic * 0.4
    out["A_holdup_path_drop_V_at_logic_current"] = i_logic * 4.7 + 0.4
    # sensitivity to the plate path (R_PLATE) at max thrust, body3 constants
    sens = []
    for rp in (4.0, 8.0, 16.0, 1e9):
        R = 1.0 / (1.0 / R_EXT3 + 1.0 / rp)
        sens.append(dict(R_plate_K_per_W=rp if rp < 1e8 else "open", R_box_K_per_W=R, T_max_thrust_184s_C=one_node(P_mt, T_D2, R, C_V3, d_air_mt)))
    out["A_sensitivity_plate_path"] = sens
    box_hov, tn2 = two_node_box(P_hv, T_H3, d_air3)
    out["A_hover_two_node_C"] = box_hov
    crit += [("reproduction: design2 box with its own constants gives 63.2 C at max thrust held 184 s (stage 6 value)", abs(t_d2_check - 63.203) < 0.3),
             ("reproduction: body3 one-node value 53.9 C for the v3 housing", abs(t1_b3 - ESC3["thermal"]["v3_box_one_node_C"]) < 0.3),
             ("reproduction: body3 two-node value 43.8 C for the v3 housing", abs(t2_b3 - ESC3["thermal"]["v3_box_two_node_C"]) < 0.5),
             ("max thrust held 184 s, v3 housing, one node: housing at most 60 C (the stage 6 criterion, kept)", t1_b3 <= 60.0),
             ("max thrust held 184 s, v3 housing, two nodes: housing at most 60 C", t2_b3 <= 60.0),
             ("[new in v3, stricter air rise] max thrust held 184 s, one node, robot loss scaled to max thrust: housing at most 60 C", t1_cons <= 60.0),
             ("[new in v3, bound] max thrust held 184 s with NO heat path (adiabatic box): housing at most 75 C PETG class [recall]", t_adiab <= 75.0),
             ("hover for the body3 length (164 s), v3 housing: housing at most 60 C", out["A_hover_one_node_at_body3_hover_len_C"] <= 60.0),
             ("max thrust held 184 s: FET junction at most 125 C", out["A_FET_junction_max_thrust_C"] <= 125.0),
             ("hover held for ever (not a flight case): housing at most 60 C (stage 6 fail, kept)", out["A_hover_steady_held_for_ever_C"] <= 60.0)]

    # ---- B: winding
    m = B3["thermal_v2"]["model"]
    C1, C2, R12, R2a = m["C1"], m["C2"], m["R12"], m["R2a"]
    t1_end, t2_end, tr25, _ = winding(PCU3, T_H3, C1, C2, R12, R2a)
    out["B_winding_end_of_hover_C"] = T_AMB + t1_end
    out["B_winding_rise_K"] = t1_end
    out["B_body3_value_C"] = B3["thermal_v2"]["options"][0]["T_winding_C"]
    rows = []
    traces = {}
    for r12 in (0.25, 0.5, 1.0, 1.5, 2.0, 4.0):
        t1, _, tr, hit = winding(PCU3, 600.0, C1, C2, r12, R2a, t_stop_at=130.0)
        t1e, _, trh, _ = winding(PCU3, T_H3, C1, C2, r12, R2a)
        rows.append(dict(R12_K_per_W=r12, T_end_hover_C=T_AMB + t1e, time_to_130C_s=hit))
        traces[r12] = tr
    out["B_R12_sensitivity"] = rows
    lo, hi = 0.25, 6.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if T_AMB + winding(PCU3, T_H3, C1, C2, mid, R2a)[0] >= 130.0:
            hi = mid
        else:
            lo = mid
    out["B_R12_for_130C_at_end_of_hover_K_per_W"] = 0.5 * (lo + hi)
    pcu_mt_w = PCU3 * (mt["max_thrust_iq_pk"] / hv_iq) ** 2
    t1_mt, _, _, hit_mt = winding(pcu_mt_w, T_D2, C1, C2, R12, R2a, t_stop_at=130.0)
    out["B_max_thrust_held_184s_winding_C_at_R12_0p25"] = T_AMB + t1_mt
    out["B_max_thrust_copper_W"] = pcu_mt_w
    out["B_max_thrust_time_to_130C_s_at_R12_0p25"] = hit_mt
    t1_amb, _, _, _ = winding(PCU3, T_H3, C1, C2, R12, R2a)
    out["B_winding_end_of_hover_C_at_ambient_40C"] = 40.0 + t1_amb
    # the same at R12 1 K/W with ambient 40
    t1_r1, _, _, _ = winding(PCU3, T_H3, C1, C2, 1.0, R2a)
    out["B_winding_end_of_hover_C_R12_1_ambient_40"] = 40.0 + t1_r1
    # the pack cannot hold max thrust for 184 s: usable energy / bus power
    wh_usable = 63.9
    p_bus_mt = 61.2 * mt["max_thrust_V_soc15"]
    t_mt_pack = wh_usable * 3600.0 / p_bus_mt
    t1_mtp, _, _, _ = winding(pcu_mt_w, t_mt_pack, C1, C2, R12, R2a)
    out["B_max_thrust_pack_limited_duration_s"] = t_mt_pack
    out["B_max_thrust_pack_limited_winding_C_at_R12_0p25"] = T_AMB + t1_mtp
    r12_2 = [r for r in rows if r["R12_K_per_W"] == 2.0][0]
    out["B_info_R12_2_end_of_hover_C"] = r12_2["T_end_hover_C"]
    out["B_info_R12_2_time_to_130C_s"] = r12_2["time_to_130C_s"]
    out["B_info_note"] = ("reported, not judged: R12 2 K/W (a dry fit) would trip the 130 C NTC abort at about 139 s, before the 164 s hover ends; "
                          "max thrust held the full 184 s (which the pack cannot supply) would trip it at 172 s")
    crit += [("reproduction: winding at the end of hover 101.5 C with R12 0.25 K/W (body3 thermal_v2)", abs(T_AMB + t1_end - out["B_body3_value_C"]) < 0.3),
             ("winding at the end of hover below the 130 C NTC abort at R12 0.25 K/W [assumed]", T_AMB + t1_end < 130.0),
             ("[new in v3, margin] R12 that would reach 130 C at the end of hover is at least 4 x the assumed 0.25 K/W (1.0 K/W)", out["B_R12_for_130C_at_end_of_hover_K_per_W"] >= 1.0),
             ("[new in v3] max thrust held for the whole usable pack energy (about 145 s): winding below 130 C at R12 0.25 K/W [assumed]", T_AMB + t1_mtp < 130.0)]

    # ---- C: rotor board
    LOSS_PER_A = 12.0 * (1.0 / 0.93 - 1.0)          # W per ampere of 12 V load at eta 0.93 [assumed]
    R_HS, R_SH, R_EF = 31e-3, 3e-3, 30e-3            # hot-swap RON, 12 V shunt, arm eFuse RON [rotor circuit; eFuse RON assumed]
    def board_loss(i12, vpack):
        i_in = 12.0 * i12 / 0.93 / vpack
        return dict(i12_A=i12, i_in_A=i_in, buck_W=LOSS_PER_A * i12, hotswap_W=R_HS * i_in ** 2, shunt_W=R_SH * i12 ** 2, efuse_W=2 * R_EF * (i12 / 2) ** 2, mcu_3v3_W=0.4)
    pts = {"budget 8.5 A at 24 V": board_loss(8.5, 24.0), "plant peak A 7.0 A at 24 V": board_loss(7.0, 24.0), "hover holding 1.5 A at 28 V [assumed]": board_loss(1.5, 28.0)}
    for k, v in pts.items():
        v["total_W"] = v["buck_W"] + v["hotswap_W"] + v["shunt_W"] + v["efuse_W"] + v["mcu_3v3_W"]
    out["C_rotor_losses"] = pts
    M_ROT_G = 20.0
    C_rot = M_ROT_G * 0.9
    R_ROT = 15.0
    out["C_assumed"] = dict(mass_g=M_ROT_G, C_J_per_K=C_rot, R_to_air_K_per_W=R_ROT)
    bursts = {}
    for dur in (1.0, 5.0, 10.0, 30.0, 60.0):
        Pb = pts["budget 8.5 A at 24 V"]["total_W"]
        bursts[str(dur)] = dict(adiabatic_dT_K=Pb * dur / C_rot)
    out["C_burst_at_budget"] = bursts
    P_h = pts["hover holding 1.5 A at 28 V [assumed]"]["total_W"]
    out["C_hover_board_C_end"] = one_node(P_h, T_H3, R_ROT, C_rot, d_air3)
    # burst at the start (10 s at budget) then hover
    T = 0.0
    dt = 0.1
    for k in range(int(T_H3 / dt)):
        p = pts["budget 8.5 A at 24 V"]["total_W"] if k * dt < 10.0 else P_h
        T += dt * (p - T / R_ROT) / C_rot
    out["C_hover_board_C_end_after_10s_burst"] = T_AMB + d_air3 + T
    out["C_buck_note"] = "efficiency 0.93 at 12 V out is [assumed] and pessimistic for a sync buck (about 0.95 [recall class]); the real loss may be 30 percent lower"
    crit += [("rotor board: 10 s at the 8.5 A budget then hover: board at most 85 C at the end of hover [assumed constants]", out["C_hover_board_C_end_after_10s_burst"] <= 85.0),
             ("rotor board: burst of 30 s at the budget adds at most 20 K adiabatic [assumed mass]", bursts["30.0"]["adiabatic_dT_K"] <= 20.0)]

    # ---- D: BMS
    N_FET, RDS, HOT = 4, 3e-3, 1.5
    R_path = 2 * RDS * HOT / N_FET + 0.5e-3
    pbms = {"hover start 46 A": R_path * 46.0 ** 2, "hover end 51.6 A": R_path * 51.6 ** 2, "max thrust 61.2 A": R_path * 61.2 ** 2}
    out["D_bms_path_mohm"] = R_path * 1e3
    out["D_bms_loss_W"] = pbms
    A_B = 2 * (62 * 30 + 62 * 8 + 30 * 8) * 1e-6
    R_B = 1.0 / (H_EXT * A_B * 0.6)
    C_B = 40.0
    out["D_bms_box_assumed"] = dict(A_cm2=A_B * 1e4, R_K_per_W=R_B, C_J_per_K=C_B)
    out["D_bms_box_C_end_hover"] = one_node(pbms["hover end 51.6 A"], T_H3, R_B, C_B, d_air3)
    out["D_bms_box_C_end_max_thrust_184s"] = one_node(pbms["max thrust 61.2 A"], T_D2, R_B, C_B, d_air_mt)
    p_fet_each = (51.6 / N_FET) ** 2 * RDS * HOT
    out["D_bms_fet_each_W_hover_end"] = p_fet_each
    out["D_bms_fet_junction_C_hover_end"] = out["D_bms_box_C_end_hover"] + p_fet_each * 40.0
    out["D_bms_fet_hot_note"] = f"Rds(on) 3 mohm max per FET (circuit spec), x{HOT} hot [assumed], {N_FET} in parallel per position, 2 positions in series, 0.5 mohm shunt"
    crit += [("BMS box at the end of hover at most 85 C [assumed constants]", out["D_bms_box_C_end_hover"] <= 85.0),
             ("BMS FET junction at the end of hover at most 125 C (FET to box 40 K/W [assumed])", out["D_bms_fet_junction_C_hover_end"] <= 125.0)]

    # ---- figure
    style()
    fig, ax = plt.subplots(2, 2, figsize=(10, 6.5))
    a = ax[0, 0]
    t = np.linspace(0, 600, 300)
    for nm, (ip, v) in cases.items():
        Pn = sum(losses(ip, v))
        a.plot(t, [T_AMB + d_air_mt * min(1.0, x / T_D2) + Pn * R_V3 * (1 - math.exp(-x / (R_V3 * C_V3))) for x in t], label=f"{nm.split(' (')[0]}  {Pn:.1f} W")
    a.plot(t, [T_AMB + d_air_mt * min(1.0, x / T_D2) + P_mt * x / C_V3 for x in t], "k--", lw=0.8, label="max thrust, no heat path")
    a.axhline(60, color="r", ls="--", lw=0.8); a.axhline(75, color="m", ls=":", lw=0.8); a.axvline(T_D2, color="k", ls=":", lw=0.8)
    a.text(5, 61, "60 C PLA class", fontsize=6); a.text(5, 76, "75 C PETG [recall]", fontsize=6)
    a.set_xlabel("s"); a.set_ylabel("ESC box (C)"); a.set_title("A  ESC box, body3 housing (90 cm2, 67 J/K)"); a.legend(fontsize=6)
    a = ax[0, 1]
    for r12, tr in traces.items():
        tt = [x for x, _ in tr]; yy = [T_AMB + y for _, y in tr]
        a.plot(tt, yy, label=f"R12 {r12} K/W")
    a.axhline(130, color="r", ls="--", lw=0.8); a.axvline(T_H3, color="k", ls=":", lw=0.8)
    a.set_xlim(0, 450); a.set_xlabel("s"); a.set_ylabel("winding (C)"); a.set_title("B  winding with R12 sensitivity, NTC abort 130 C"); a.legend(fontsize=6)
    a = ax[1, 0]
    names = list(pts.keys())
    comp = ["buck_W", "hotswap_W", "shunt_W", "efuse_W", "mcu_3v3_W"]
    bottom = np.zeros(len(names))
    for c in comp:
        vals = np.array([pts[n][c] for n in names]); a.bar(range(len(names)), vals, bottom=bottom, label=c); bottom += vals
    a.set_xticks(range(len(names))); a.set_xticklabels([n.replace(" at ", "\nat ") for n in names], fontsize=6); a.set_ylabel("W"); a.set_title("C  rotor board losses"); a.legend(fontsize=6)
    a = ax[1, 1]
    labels = list(pbms.keys()); a.bar(range(len(labels)), [pbms[k] for k in labels], color="tab:orange")
    a.set_xticks(range(len(labels))); a.set_xticklabels(labels, fontsize=7); a.set_ylabel("W"); a.set_title(f"D  BMS FET and shunt loss ({R_path*1e3:.2f} mohm hot path)")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s_thermal3.png"))
    return record("s_thermal3", "How hot do the ESC box, the winding, the rotor board and the BMS get with the body3 housing and heat path?", crit, out, True,
                  notes="Lumped models, constants [assumed]. The ESC housing line passes at 60 C because the body3 housing is bigger; the held-for-ever hover line is a stage 6 fail that stays. R12 (stator to mast) decides the winding: bench-test it.")


if __name__ == "__main__":
    main()
