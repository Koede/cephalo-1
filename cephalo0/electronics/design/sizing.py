"""Sizing of the Cephalo-0 power system from the real loads.  Writes sizing.json.  Run: python3 sizing.py   (about 1 s)

Order: drive points of the two rotors (voltage headroom, losses, bus current with pack sag), DC link ripple and capacitors, ESC losses,
BMS switch and precharge, harness, rotor board loads and ride-through, slip ring drop.
All formulas are written out below; every input is a named constant from common.py (repo files) or is tagged [assumed] here.
"""
import json
import math
import os
import sys

from common import *

SQ3 = math.sqrt(3.0)
OUT = {}

# ---------------------------------------------------------------------------------------------------------------------------
# 0. inputs that belong to this design [assumed] and are changed here only
# ---------------------------------------------------------------------------------------------------------------------------
FSW = 20e3                       # PWM frequency [assumed]; 20 kHz is above hearing and gives 50 us per loop
RDS_TYP = 2.6e-3                 # 80 V 5x6 mm class, typical at 10 V gate, 25 C [recall of the class; model NMOS_80V3M]
RDS_HOT = RDS_TYP * 1.45         # 100 C factor [assumed, typical for this MOSFET class]
R_SHUNT = 1e-3                   # phase shunt (low side), 1 mohm
N_PAR = 2                        # FETs in parallel per switch position (12 FETs per ESC) [design choice, see thermal note]
R_LEG = RDS_HOT / N_PAR + 0.5 * R_SHUNT + 0.3e-3     # conduction resistance of one leg in the averaged model: hot FETs in parallel + half the shunt (low side only half the time) + trace [calc]
E_SW_REF = 25e-6                 # J per phase per PWM period at 30 V and 30 A (hard switching, 4.7 ohm gate resistor) [assumed from Qgd, Qrr, Coss]; see esc loss note
P_LOGIC_ESC = 1.6                # W per ESC: MCU 45 mA, drivers, encoder, 12 V buck loss, 3.3 V linear [calc below]
IRON_HOVER = 6.0                 # W per motor [repo body_spec: 6 W iron loss assumed]
AUX_FIXED = 14.0                 # W avionics, steering servos holding, rotor boards idle: see power_budget.py for the bottom-up number [assumed here, replaced there]
R_HARNESS = 1.0e-3 * 2           # ohm pack to ESC wiring (2 x 1 mohm), see harness table


def drive_point(omega, torque, vbus, kind="rotor"):
    """FOC drive point with Id = 0 (surface PM, L small).  Voltage in the dq frame, peak phase values."""
    iq = torque / KT
    we = P_POLES * omega
    vq = KE * omega + R_PH * iq
    vd = -we * L_PH * iq
    vmag = math.hypot(vd, vq)
    vlim = vbus / SQ3                                   # linear SVPWM limit, peak phase voltage
    irms = iq / math.sqrt(2)
    p_cu = 3 * irms ** 2 * R_PH
    p_fe = IRON_HOVER * (omega / OM_B) ** 1.5
    p_cond = 3 * irms ** 2 * R_LEG
    # average |i| of a sine over a period is 2/pi of the peak; per phase E_sw scales with V and |i|
    p_sw = 3 * FSW * E_SW_REF * (vbus / 30.0) * (iq * 2 / math.pi / 30.0)
    p_shaft = torque * omega
    p_dc = p_shaft + p_cu + p_fe + p_cond + p_sw + P_LOGIC_ESC
    return dict(omega=omega, rpm=omega * 60 / 2 / math.pi, torque=torque, iq_pk=iq, i_rms=irms, vq=vq, vd=vd, vmag=vmag, vlim=vlim,
                modulation=vmag / vlim, cos_phi_v=vq / vmag, p_shaft=p_shaft, p_cu=p_cu, p_fe=p_fe, p_cond=p_cond, p_sw=p_sw,
                p_logic=P_LOGIC_ESC, p_dc=p_dc, eta=p_shaft / p_dc)


def pack_state(p_total, soc, r_pack=PACK_R_TOTAL, r_h=R_HARNESS, extra_r=0.0):
    """Solve V = Voc - I (R_pack + R_harness): bus voltage and current for a constant power load P (W) at state of charge soc."""
    voc = CELLS_S * ocv_cell(soc)
    r = r_pack + r_h + extra_r
    # P = V I, V = Voc - r I  ->  r I^2 - Voc I + P = 0
    disc = voc ** 2 - 4 * r * p_total
    if disc < 0:
        return dict(voc=voc, v=float("nan"), i=float("nan"), collapse=True)
    i = (voc - math.sqrt(disc)) / (2 * r)
    return dict(voc=voc, v=voc - r * i, i=i, collapse=False)


# ---------------------------------------------------------------------------------------------------------------------------
# 1. operating points
# ---------------------------------------------------------------------------------------------------------------------------
def operating_points():
    pts = {}
    scale_max = OM_MAX_B / OM_B                                       # climb at the 2060 rpm cap of rotor B
    cases = {
        "hover": 1.0,
        "max_thrust_2060rpm": scale_max,                              # rotor B at 2060 rpm, rotor A at the same speed ratio
        "descent_0.83": 0.833,
        "take_off_lift_0.93": 0.93,
    }
    for name, sc in cases.items():
        omA, omB = OM_A * sc, OM_B * sc
        qA, qB = Q_HOVER * sc ** 2, Q_HOVER * sc ** 2
        rows = {}
        for soc in (0.9, 0.5, 0.15):
            # two passes: bus voltage from the load
            v = pack_state(0.0, soc)["v"]
            for _ in range(6):
                dA = drive_point(omA, qA, v)
                dB = drive_point(omB, qB, v)
                ps = pack_state(dA["p_dc"] + dB["p_dc"] + AUX_FIXED, soc)
                v = ps["v"]
            rows[f"soc{int(soc * 100)}"] = dict(vbus=v, i_pack=ps["i"], p_bus=v * ps["i"], A=dA, B=dB, sag_V=ps["voc"] - v)
        pts[name] = dict(scale=sc, rows=rows)
    return pts


OP = operating_points()
OUT["operating_points"] = OP
H = OP["hover"]["rows"]["soc50"]
MX = OP["max_thrust_2060rpm"]["rows"]["soc15"]
OUT["headline"] = dict(
    hover_bus_A_soc50=H["i_pack"], hover_bus_V_soc50=H["vbus"], hover_bus_W=H["p_bus"],
    hover_eta_A=H["A"]["eta"], hover_eta_B=H["B"]["eta"], hover_mod_B_soc50=H["B"]["modulation"], hover_mod_B_soc15=OP["hover"]["rows"]["soc15"]["B"]["modulation"],
    max_thrust_bus_A_soc15=MX["i_pack"], max_thrust_V_soc15=MX["vbus"], max_thrust_mod_B_soc15=MX["B"]["modulation"], max_thrust_iq_pk=MX["B"]["iq_pk"],
    max_thrust_mod_B_soc90=OP["max_thrust_2060rpm"]["rows"]["soc90"]["B"]["modulation"],
    max_thrust_bus_A_soc90=OP["max_thrust_2060rpm"]["rows"]["soc90"]["i_pack"],
)
# thrust margin at the 2060 rpm cap
OUT["climb_limit"] = dict(speed_scale=OM_MAX_B / OM_B, thrust_ratio=(OM_MAX_B / OM_B) ** 2, a_max_m_s2=((OM_MAX_B / OM_B) ** 2 - 1) * 9.81,
                          flight_study_az_max=FLIGHT["controller"]["gains"]["az_max"],
                          note="rotor B at the 2060 rpm design limit gives T/W = speed_scale^2 [calc, thrust ~ rpm^2]; the flight controller assumes 3 m/s2")
# the flight study's peak on 6S, re-expressed on 8S
fs_peak_W = FLIGHT["motor_requirements"]["bus"]["peak_current_A"] * FLIGHT["motor_requirements"]["bus"]["loaded_V"]
OUT["flight_study_peak"] = dict(A_6S=FLIGHT["motor_requirements"]["bus"]["peak_current_A"], V_6S_loaded=FLIGHT["motor_requirements"]["bus"]["loaded_V"], W=fs_peak_W,
                                A_on_8S_at_27V=fs_peak_W / 27.0, A_on_8S_at_29p6=fs_peak_W / 29.6,
                                A_body_mass_8S_calc=MX["i_pack"])

# ---------------------------------------------------------------------------------------------------------------------------
# 2. DC link: ripple current (Kolar) and capacitor bank per ESC
# ---------------------------------------------------------------------------------------------------------------------------
def cap_rms(i_rms, m_idx, cosphi):
    """DC link capacitor rms ripple current of a three-phase voltage source inverter, sinusoidal modulation (Kolar and Round 2006) [recall of the formula, checked by switching sim].
    m_idx = phase voltage peak / (Vdc/2)."""
    return i_rms * math.sqrt(max(0.0, 2 * m_idx * (SQ3 / (4 * math.pi) + cosphi ** 2 * (SQ3 / math.pi - 9 * m_idx / 16))))


cap = {}
for nm, row in (("hover_B", H["B"]), ("hover_A", H["A"]), ("max_thrust_B", MX["B"])):
    m_idx = row["vmag"] / (H["vbus"] / 2) if nm.startswith("hover") else row["vmag"] / (MX["vbus"] / 2)
    cap[nm] = dict(m_idx=min(m_idx, 1.15), i_cap_rms=cap_rms(row["i_rms"], min(m_idx, 1.15), row["cos_phi_v"]))
OUT["cap_ripple"] = cap
I_CAP_REQ = max(c["i_cap_rms"] for c in cap.values())
# bank: 4 x 100 uF 50 V polymer/hybrid + 8 x 22 uF 50 V X7R (DC bias derating to 55 %, [assumed class value])
N_BULK, C_BULK, ESR_BULK, IRMS_BULK = 4, 100e-6, 25e-3, 3.0       # per cap, ripple rating [assumed class values]
N_MLCC, C_MLCC, DERATE_MLCC, IRMS_MLCC = 8, 22e-6, 0.55, 2.5
c_eff = N_BULK * C_BULK + N_MLCC * C_MLCC * DERATE_MLCC
OUT["dc_link"] = dict(i_cap_rms_required_A=I_CAP_REQ, n_bulk=N_BULK, c_bulk_uF=C_BULK * 1e6, n_mlcc=N_MLCC, c_mlcc_uF=C_MLCC * 1e6,
                      c_effective_uF=c_eff * 1e6, ripple_rating_A=N_BULK * IRMS_BULK + N_MLCC * IRMS_MLCC,
                      esr_bank_mohm=1e3 / (N_BULK / ESR_BULK + N_MLCC / 5e-3),
                      dV_pp_est_V=0.0)
# peak-to-peak ripple estimate: charge removed during the high-side on time of the worst leg plus ESR step (upper bound)
ipk = H["B"]["iq_pk"]
dq = ipk * 0.25 / FSW                                               # I_pk * D(1-D) / f with D(1-D) <= 0.25
OUT["dc_link"]["dV_pp_est_V"] = dq / c_eff + ipk * OUT["dc_link"]["esr_bank_mohm"] * 1e-3
OUT["dc_link"]["note"] = "upper bound: one leg at peak current with the whole ripple taken by the bank, no help from the pack; the switching simulation gives the real value"

# ---------------------------------------------------------------------------------------------------------------------------
# 3. ESC loss and temperature (steady, hover)
# ---------------------------------------------------------------------------------------------------------------------------
B = H["B"]
p_fet_hover = (B["p_cond"] + B["p_sw"]) / (6 * N_PAR)
RTH_FET = 45.0      # K/W junction to ambient, 5x6 mm package on a 2-layer 35 um board with a small copper pour [assumed]
OUT["esc_loss"] = dict(p_cond_W=B["p_cond"], p_sw_W=B["p_sw"], p_logic_W=P_LOGIC_ESC, p_total_W=B["p_cond"] + B["p_sw"] + P_LOGIC_ESC,
                       p_per_fet_W=p_fet_hover, dT_fet_K_at_3min_steady=p_fet_hover * RTH_FET,
                       eta_inverter=1 - (B["p_cond"] + B["p_sw"] + P_LOGIC_ESC) / (B["p_shaft"] + B["p_cu"] + B["p_fe"] + B["p_cond"] + B["p_sw"] + P_LOGIC_ESC),
                       rth_fet_K_per_W=RTH_FET, prov="[calc]; Rds hot 1.45 x typ, switching energy and thermal resistance [assumed]")
# gate drive
QG, VGATE = 55e-9, 12.0
OUT["gate_drive"] = dict(Qg_nC=QG * 1e9, n_fets=6 * N_PAR, p_gate_W=6 * N_PAR * QG * VGATE * FSW, bootstrap_cap_uF_min=10 * N_PAR * QG / 0.5 * 1e6, bootstrap_cap_used_uF=2.2,
                         rg_ohm=4.7, i_gate_peak_A=(VGATE - 4.5) / (4.7 + 1.5 + 1.5),
                         max_duty=0.5 + 0.5 * min(1.0, B["modulation"]) , dead_time_ns=100,
                         note="bootstrap cap sized for 0.5 V droop with 10 x the gate charge; low-side on-time at m=0.85 is at least 7 us per period")
# current sense
OUT["current_sense"] = dict(shunt_mohm=R_SHUNT * 1e3, gain=20, v_per_A=R_SHUNT * 20, adc_v_ref=3.3, full_scale_A=1.65 / (R_SHUNT * 20), lsb_mA=3.3 / 4096 / (R_SHUNT * 20) * 1e3,
                            shunt_power_W_at_35A_rms=35 ** 2 * R_SHUNT)

# ---------------------------------------------------------------------------------------------------------------------------
# 4. BMS: precharge, FET switch, fuse
# ---------------------------------------------------------------------------------------------------------------------------
C_BUS_TOTAL = 2 * c_eff + 2 * 20e-6                    # two ESC banks plus the BMS output cap
R_PRE = 22.0
E_PRE = 0.5 * C_BUS_TOTAL * BUS_FULL ** 2              # J dissipated in R_PRE
OUT["precharge"] = dict(c_bus_total_uF=C_BUS_TOTAL * 1e6, r_pre_ohm=R_PRE, tau_ms=R_PRE * C_BUS_TOTAL * 1e3, t_95_ms=3 * R_PRE * C_BUS_TOTAL * 1e3,
                        i_peak_A=BUS_FULL / R_PRE, energy_J=E_PRE, p_peak_W=BUS_FULL ** 2 / R_PRE,
                        inrush_if_no_precharge_A=BUS_FULL / (PACK_R_TOTAL + R_HARNESS),
                        prov="[calc]; 22 ohm gives 1.5 A and 3 tau = 50 ms; without it the closing current is limited only by the pack resistance")
N_FET_SW = 4                                           # 4 parallel per position, two positions (DSG and CHG) in series
R_SW = 2 * RDS_HOT / N_FET_SW
I_PEAK_65 = MX["i_pack"]
OUT["bms_switch"] = dict(n_parallel=N_FET_SW, r_switch_mohm_hot=R_SW * 1e3, p_hover_W=H["i_pack"] ** 2 * R_SW, p_peak_W=I_PEAK_65 ** 2 * R_SW,
                         i_per_fet_A_peak=I_PEAK_65 / N_FET_SW, shunt_mohm=0.5, shunt_V_at_peak=I_PEAK_65 * 0.5e-3,
                         ocd_trip_A=110, scd_trip_A=300, fuse_A=100,
                         note="OCD trip above the 88 A flight-study 6S peak with margin; SCD at 300 A is below the pack's own short-circuit current (see sim)")
# short circuit current of the pack through the switch
OUT["pack_short_A"] = BUS_FULL / (PACK_R_TOTAL + R_HARNESS + R_SW)

# ---------------------------------------------------------------------------------------------------------------------------
# 5. wire gauges
# ---------------------------------------------------------------------------------------------------------------------------
RHO_CU = 1.72e-8
CV_CU = 3.45e6


def awg_area_mm2(n):
    d = 0.127 * 92 ** ((36 - n) / 39.0)
    return math.pi * d * d / 4, d


def wire_row(name, n_awg, length_m, i_rms, i_pk, t_s=180.0):
    a, d = awg_area_mm2(n_awg)
    r = RHO_CU * length_m / (a * 1e-6)
    j = i_rms / a
    dT = (j * 1e6) ** 2 * RHO_CU * 1.25 * t_s / CV_CU          # adiabatic, 25 % hotter resistivity
    return dict(name=name, awg=n_awg, area_mm2=a, d_cu_mm=d, od_silicone_mm=d + 1.0, length_m=length_m, i_rms_A=i_rms, i_pk_A=i_pk,
                R_mohm=r * 1e3, drop_V_at_rms=i_rms * r, loss_W=i_rms ** 2 * r, j_A_mm2=j, dT_adiabatic_180s_K=dT)


def pick_awg(name, length, i_rms, i_pk, dT_max=40.0):
    for n in (28, 26, 24, 22, 20, 18, 16, 14, 12, 10, 8, 6):
        row = wire_row(name, n, length, i_rms, i_pk)
        if row["dT_adiabatic_180s_K"] <= dT_max and (n >= 22 or True):
            return row
    return row


i_hv = H["i_pack"]
i_A = H["A"]["p_dc"] / H["vbus"]
i_B = H["B"]["p_dc"] / H["vbus"]
harness = [
    pick_awg("pack/BMS out to junction, + and - (each)", 0.12, i_hv, I_PEAK_65),
    pick_awg("junction to ESC A, + and - (each)", 0.12, i_A, I_PEAK_65 * 0.5),
    pick_awg("junction to ESC B, + and - (each)", 0.12, i_B, I_PEAK_65 * 0.5),
    pick_awg("ESC A phase lead (3 wires) to stator A through the mast bore", 0.25, H["A"]["i_rms"], MX["A"]["iq_pk"]),
    pick_awg("ESC B phase lead (3 wires) to stator B", 0.17, H["B"]["i_rms"], MX["B"]["iq_pk"]),
    pick_awg("12 V rail to steering servo (2 servos, 2.7 A stall each)", 0.30, 1.0, 2.7, dT_max=60),
    pick_awg("5 V rail to compute and camera (3 A)", 0.15, 2.0, 3.0, dT_max=60),
    pick_awg("slip ring brush lead, one per ring (2 A rating)", 0.20, 2.0, 2.2, dT_max=60),
    pick_awg("ESC encoder, command and 3.3 V leads (signal)", 0.20, 0.1, 0.2, dT_max=60),
]
for r in harness:
    r["awg"] = int(r["awg"])
OUT["harness"] = harness
# the 12 AWG vs 10 AWG phase lead comparison that sets the recommendation
OUT["phase_lead_compare"] = {f"{n}_AWG": wire_row("phase", n, 0.25, H["A"]["i_rms"], 35) for n in (14, 12, 10)}
n_wires = 6 + 16 + 27   # [repo body: 6 phase leads, 16 brush leads, 27 other wires]
bore_mm2 = 452.389
fill_12 = 6 * math.pi / 4 * (awg_area_mm2(12)[1] + 1.0) ** 2
fill_10 = 6 * math.pi / 4 * (awg_area_mm2(10)[1] + 1.0) ** 2
other = BODY["slipring"]["wiring"]["area_mm2"] - 6 * math.pi / 4 * (awg_area_mm2(12)[1] + 1.0) ** 2 * 0   # body list total, 1.6 packing included there
OUT["bore_fill"] = dict(bore_mm2=bore_mm2, body_total_fill_frac=BODY["slipring"]["wiring"]["fill_frac"], extra_for_10AWG_vs_12AWG_mm2=(fill_10 - fill_12) * 1.6,
                        new_fill_frac=BODY["slipring"]["wiring"]["fill_frac"] + (fill_10 - fill_12) * 1.6 / bore_mm2, limit=0.40)

# ---------------------------------------------------------------------------------------------------------------------------
# 6. rotor board
# ---------------------------------------------------------------------------------------------------------------------------
acts = {a["id"]: a for a in ARMS["actuators"]}
i_w, i_sl, i_lk = acts["arm0_W"]["stall_current_A"], acts["arm0_SL"]["stall_current_A"], acts["arm0_LK"]["stall_current_A"]
n0w, n0sl, n0lk = acts["arm0_W"]["no_load_current_A"], acts["arm0_SL"]["no_load_current_A"], acts["arm0_LK"]["no_load_current_A"]
I_HOLD_STS, I_HOLD_SCS = 0.06, 0.02          # A, torque enabled and stationary [assumed; the repo gives only the no-load running current]
I_12_all_stall = 2 * (i_w + i_sl)            # A at 12 V, 4 STS servos
I_6_all_stall = 2 * i_lk                     # A at 6 V
BUCK_ETA = 0.92                              # 29.6 V to 12 V, 5 A [assumed, class of a synchronous 42 V buck at 500 kHz; simulated with conduction loss only]
V_IN = BUS_NOM


def p_in_from_12(i12, i6):
    p12 = 12.0 * i12 + 6.0 * i6 / 0.88          # the 6 V rail is a second buck from the 12 V rail [assumed 0.88]
    return p12 / BUCK_ETA


rb = {
    "i12_all_stalled_A": I_12_all_stall, "i6_all_stalled_A": I_6_all_stall,
    "p_all_stalled_W": p_in_from_12(I_12_all_stall, I_6_all_stall),
    "i_ring_all_stalled_A": p_in_from_12(I_12_all_stall, I_6_all_stall) / V_IN,
    "i12_one_big_stall_A": i_sl + 3 * I_HOLD_STS, "i6_one_big_stall_A": 2 * I_HOLD_SCS,
    "p_one_stall_W": p_in_from_12(i_sl + 3 * I_HOLD_STS, 2 * I_HOLD_SCS),
    "p_idle_W": p_in_from_12(4 * I_HOLD_STS, 2 * I_HOLD_SCS) + 0.35,     # + MCU, RS-485 and the two converters' quiescent
    "serialisation_rule": "only one STS servo of a rotor may draw more than 1 A at any time; the rotor MCU grants a token and the per-arm eFuse limits enforce it in hardware",
}
rb["i_ring_one_stall_A"] = rb["p_one_stall_W"] / V_IN
rb["i_ring_one_stall_A_at_cut"] = rb["p_one_stall_W"] / BUS_CUT
rb["rings_V_plus"] = 3
rb["ring_rating_A"] = 2.0
rb["i_per_ring_one_stall_A"] = rb["i_ring_one_stall_A_at_cut"] / 3
rb["i_per_ring_all_stalled_A"] = rb["p_all_stalled_W"] / BUS_CUT / 3
# buck for the 12 V rail
L_BUCK, F_BUCK = 10e-6, 500e3
d = 12.0 / V_IN
rb["buck12"] = dict(duty=d, ripple_pp_A=(V_IN - 12.0) * d / (L_BUCK * F_BUCK), i_out_max_A=6.5, L_uH=10, fsw_kHz=500,
                    i_cin_rms_at_5A=5 * math.sqrt(d * (1 - d)), cin_uF_min=5 * d * (1 - d) / (F_BUCK * 0.2) * 1e6)
# ride through: input bank droops from V_IN to the buck dropout (12 V out + 1.5 V)
V_DROP_MIN = 13.5
rt = {}
for nm, p in (("idle", rb["p_idle_W"]), ("one_stall", rb["p_one_stall_W"]), ("all_stalled", rb["p_all_stalled_W"])):
    for t in (1e-3, 10e-3):
        # constant power load: E = P t = 0.5 C (V0^2 - V1^2)
        rt[f"{nm}_{int(t * 1e3)}ms_uF"] = 2 * p * t / (V_IN ** 2 - V_DROP_MIN ** 2) * 1e6
rb["ride_through_C_needed_uF"] = rt
RIDE_C = 220e-6          # chosen: 2 x 100 uF 50 V polymer + 4.7 uF MLCC; covers 1 ms of one stalled servo with margin; see sim
rb["ride_through_C_chosen_uF"] = RIDE_C * 1e6
rb["ride_through_time_ms_one_stall"] = 0.5 * RIDE_C * (V_IN ** 2 - V_DROP_MIN ** 2) / rb["p_one_stall_W"] * 1e3
rb["ride_through_time_ms_idle"] = 0.5 * RIDE_C * (V_IN ** 2 - V_DROP_MIN ** 2) / rb["p_idle_W"] * 1e3
rb["ride_through_time_ms_all_stalled"] = 0.5 * RIDE_C * (V_IN ** 2 - V_DROP_MIN ** 2) / rb["p_all_stalled_W"] * 1e3
OUT["rotor_board"] = rb

# slip ring: three V+ rings and three GND rings in parallel, 2 brushes per ring, 30 mohm per brush [assumed placeholder, repo electronics README]
RC, NB = 0.030, 2
r_ring = RC / NB
r_pair = r_ring / 3 * 2
OUT["slip_ring"] = dict(r_per_ring_mohm=r_ring * 1e3, r_loop_V_plus_and_GND_mohm=r_pair * 1e3,
                        drop_V_one_stall=rb["i_ring_one_stall_A"] * r_pair, drop_V_all_stalled=rb["i_ring_all_stalled_A"] * r_pair,
                        heating_W_all_stalled=rb["i_ring_all_stalled_A"] ** 2 * r_pair,
                        per_ring_A_all_stalled_at_cut=rb["i_per_ring_all_stalled_A"], per_ring_rating_A=2.0,
                        surface_speed_m_s=BODY["slipring"]["surface_speed_m_s"], prov="contact resistance [assumed], ring speed [repo body_spec]")

# ---------------------------------------------------------------------------------------------------------------------------
# 7. fixed rails (power board)
# ---------------------------------------------------------------------------------------------------------------------------
OUT["fixed_rails"] = dict(
    r12_loads_A=dict(steering_servos_hold=2 * 0.15, steering_servos_move_peak=2 * 2.94 / 2.94 * 2.7, park_solenoid_pulse=1.0),
    r5_loads_A=dict(compute=1.0, camera=0.4, flight_controller_imu_baro=0.15, flow_tof=0.12, park_servo_B_pulse=0.7),
    r12_buck_rating_A=5.0, r5_buck_rating_A=3.0,
    note="12 V: two STS3215 steering servos (2.7 A stall each, repo actuators.json) and the solenoid pulse; 5 V: compute, camera, sensors, lock servo B")

OUT["inputs"] = dict(fsw_kHz=FSW / 1e3, rds_typ_mohm=RDS_TYP * 1e3, rds_hot_mohm=RDS_HOT * 1e3, n_fet_parallel=N_PAR, r_leg_mohm=R_LEG * 1e3, e_sw_ref_uJ=E_SW_REF * 1e6,
                     pack_r_total_mohm=PACK_R_TOTAL * 1e3, pack_cell=PACK_CELL, harness_r_mohm=R_HARNESS * 1e3, aux_W=AUX_FIXED)

if __name__ == "__main__":
    json.dump(OUT, open(os.path.join(HERE, "sizing.json"), "w"), indent=1, default=float)
    hl = OUT["headline"]
    print("Hover (soc 50 %%): bus %.1f V, %.1f A, %.0f W; eta A %.3f B %.3f; modulation B %.2f (soc 15 %%: %.2f)" % (
        hl["hover_bus_V_soc50"], hl["hover_bus_A_soc50"], hl["hover_bus_W"], hl["hover_eta_A"], hl["hover_eta_B"], hl["hover_mod_B_soc50"], hl["hover_mod_B_soc15"]))
    print("Max thrust at 2060 rpm: soc15 bus %.1f V %.1f A, modulation %.2f; soc90 %.1f A, modulation %.2f" % (
        hl["max_thrust_V_soc15"], hl["max_thrust_bus_A_soc15"], hl["max_thrust_mod_B_soc15"], hl["max_thrust_bus_A_soc90"], hl["max_thrust_mod_B_soc90"]))
    print("Climb limit: speed x%.3f -> thrust x%.3f -> a_max %.2f m/s2 (flight controller assumes %.1f)" % (
        OUT["climb_limit"]["speed_scale"], OUT["climb_limit"]["thrust_ratio"], OUT["climb_limit"]["a_max_m_s2"], OUT["climb_limit"]["flight_study_az_max"]))
    print("Flight study peak: %.1f A at %.1f V = %.0f W -> %.1f A on 8S at 27 V" % (OUT["flight_study_peak"]["A_6S"], OUT["flight_study_peak"]["V_6S_loaded"], OUT["flight_study_peak"]["W"], OUT["flight_study_peak"]["A_on_8S_at_27V"]))
    print("DC link: ripple required %.1f A rms, bank rating %.1f A, C_eff %.0f uF, dV est %.2f V" % (OUT["dc_link"]["i_cap_rms_required_A"], OUT["dc_link"]["ripple_rating_A"], OUT["dc_link"]["c_effective_uF"], OUT["dc_link"]["dV_pp_est_V"]))
    print("ESC loss hover B: cond %.1f sw %.1f logic %.1f W; per FET %.2f W (dT %.0f K at Rth %d)" % (OUT["esc_loss"]["p_cond_W"], OUT["esc_loss"]["p_sw_W"], P_LOGIC_ESC, OUT["esc_loss"]["p_per_fet_W"], OUT["esc_loss"]["dT_fet_K_at_3min_steady"], RTH_FET))
    print("Precharge: C %.0f uF, tau %.1f ms, peak %.2f A, energy %.2f J" % (OUT["precharge"]["c_bus_total_uF"], OUT["precharge"]["tau_ms"], OUT["precharge"]["i_peak_A"], OUT["precharge"]["energy_J"]))
    print("BMS switch: %.2f mohm hot, %.1f W hover, %.1f W peak; pack short-circuit %.0f A" % (OUT["bms_switch"]["r_switch_mohm_hot"], OUT["bms_switch"]["p_hover_W"], OUT["bms_switch"]["p_peak_W"], OUT["pack_short_A"]))
    for r in harness:
        print("  wire %-62s AWG %2d  %.2f A/mm2  drop %.1f mV  loss %.2f W  dT(180 s adiabatic) %.0f K" % (r["name"], r["awg"], r["j_A_mm2"], r["drop_V_at_rms"] * 1e3, r["loss_W"], r["dT_adiabatic_180s_K"]))
    print("Phase lead compare:", {k: "%.0f K" % v["dT_adiabatic_180s_K"] for k, v in OUT["phase_lead_compare"].items()}, "bore fill with 10 AWG: %.2f" % OUT["bore_fill"]["new_fill_frac"])
    print("Rotor board: all stalled %.1f W (%.1f A at ring), one stall %.1f W (%.2f A), idle %.1f W" % (rb["p_all_stalled_W"], rb["i_ring_all_stalled_A"], rb["p_one_stall_W"], rb["i_ring_one_stall_A"], rb["p_idle_W"]))
    print("Ride-through C needed:", {k: "%.0f" % v for k, v in rt.items()}, "chosen %.0f uF -> one stall %.2f ms idle %.2f ms all stalled %.2f ms" % (RIDE_C * 1e6, rb["ride_through_time_ms_one_stall"], rb["ride_through_time_ms_idle"], rb["ride_through_time_ms_all_stalled"]))
    print("Slip ring: loop %.1f mohm, drop %.0f mV one stall, %.0f mV all stalled; per ring all stalled %.2f A vs 2 A" % (OUT["slip_ring"]["r_loop_V_plus_and_GND_mohm"], OUT["slip_ring"]["drop_V_one_stall"] * 1e3, OUT["slip_ring"]["drop_V_all_stalled"] * 1e3, OUT["slip_ring"]["per_ring_A_all_stalled_at_cut"]))
