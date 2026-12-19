#!/usr/bin/env python3
"""Cephalo-0 lift study v2, ROUND 2 REFINEMENT of variant V3: twin-band symmetric quad.
(fixed top and bottom caps, two counter-rotating bands at polar 75/105, yaw-turret legs with a
remote pushrod knee, motor at every joint).

Run: python3 -I refine.py   (numpy; imports ../legs/legs_sweep.py read-only for crawl_quad only)
Writes refine_out.json next to this file and prints the report (refine_out.txt is the printout).

Tags: [repo] repo or project file; [calc] computed here (formula in the code);
[search] text of a web SEARCH RESULT SUMMARY, URL given, page NOT opened: every vendor and paper host
tried from this session (waveshare, cubemars, seeed, robotshop, odriverobotics, sites.utexas.edu,
core-electronics, arxiv, adafruit, getfpv, dfrobot, drum.lib.umd.edu) is blocked by the session network
settings, so NOTHING here is [looked-up]; [guessed] no source. Nothing is measured.
"""
import importlib.util, json, math, os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
G, RHO, ETA, P_FIX, E_WH = 9.81, 1.2, 0.83, 30.0, 60.0      # [criteria]
MU_AIR = 1.81e-5            # Pa s [guessed textbook value]
R_S = 0.150                 # ball radius [repo]
PETG = 1.27e3               # kg/m3 [repo rev6]
CL = 0.538                  # blade Cl calibrated on rev6 rotor A [repo v2 arm_form_sweep]
K_COAX = 1.28               # coax induced-power factor [criteria]
Q_LIM_REPO = 3.6            # N m, rev6 ESC limit [repo stage7 rev6]
out = {}

def clamp(x, a=0.0, b=1.0):
    return max(a, min(b, x))

def r3(x, n=3):
    return None if x is None else round(float(x), n)

# =========================================================== 0. bought parts, with the source of each figure
SRC = {
 "STS3215": "[search] docs.waveshare.com/ST3215_Servo, servodatabase.com/servo/feetech/sts3215, seeedstudio.com/STS3215-30KG-Serial-Servo-p-6340.html",
 "STS3032": "[search] rcdrone.top/products/feetech-sts3032-servo-motor, aifitlab.com/products/feetech-sts3032-servo-motor",
 "SCS0009": "[search] seeedstudio.com/Feetech-SCS0009-Servo-p-6535.html, files.seeedstudio.com/Bazaar/product_pdf/100067882.pdf",
 "RO80": "[search] cubemars.com/goods-1158-RO80.html, cubemars.com/product/ro80-kv105-with-hall-sensor.html; [repo review_mech_elec F03]",
 "ODriveS1": "[search] docs.odriverobotics.com/v/latest/hardware/s1-datasheet.html, docs.odriverobotics.com/v/latest/hardware/odrive-comparison.html, odriverobotics.com/shop/odrive-s1",
 "pack4S": "[search] horizonhobby.com/product/14.8v-2600mah-4s-45c-lipo-battery-deans/GEA4S260045D.html, rcdrone.top/products/src-gea264s45dgt-gens-ace-2600mah-45c-4s-14-8v-g-tech-lipo-battery-pack-with-deans-plug",
 "pogo": "[search] digikey.co.uk/en/articles/the-basics-of-pogo-pin-connectors (Assmann WSW pin 2.0 A, 20 mohm), sameskydevices.com CPG series 7-25 A",
 "FM": "[search] sites.utexas.edu/sirohi/files/2017/07/004_bohorquez_03_jimss.pdf (best measured micro-rotor FM 0.42, single rotor); "
       "drum.lib.umd.edu/bitstreams/feb13886-ad0b-4d3d-ba7a-a5e5ee3569e3/download (Bohorquez thesis: FM of order 0.35 for small rotors with "
       "full-scale-like sections; 0.65 max for optimised sections; has a rectangular flat-plate section, numbers not seen)",
}
MOT = {  # mass kg, stall N m, size mm (a, b, c), usd, stall A, volts
 "STS3215": dict(m=0.055, stall=30 * 0.0981, size=(45.2, 24.7, 35.0), usd=22.0, I_stall=2.7, I_idle=0.18, V=12.0,
                 s60=0.222, src=SRC["STS3215"] + " (30 kg cm at 12 V, 2.7 A stall, 180 mA no-load, 0.222 s/60 deg, 45.2x24.7x35, 1.94 oz)"),
 "STS3032": dict(m=0.020, stall=4.5 * 0.0981, size=(23.2, 12.1, 28.5), usd=41.66, I_stall=1.2, I_idle=0.10, V=6.0,
                 s60=None, src=SRC["STS3032"] + " (4.5 kg cm stall, 1.5 kg cm rated at 6 V, 4.8-6 V, 23.2x12.1x28.5, 20 g; 1.2 A stall is the C036 listing; idle 0.10 A guessed)"),
 "SCS0009": dict(m=0.0132, stall=2.3 * 0.0981, size=(23.2, 12.1, 25.25), usd=9.0, I_stall=None, I_idle=None, V=6.0,
                 s60=None, src=SRC["SCS0009"] + " (2.3 kg cm stall, 4-7.4 V, 23.2x12.1x25.25, USD 9 Seeed; mass 13.2 g from repo hand3)"),
}
for v in MOT.values():
    v["cont"] = v["stall"] / 3.0                               # continuous = stall/3 [criteria]
RO80 = dict(kt=0.087, R_ll=0.120, pp=21, T_rated=1.3, T_peak=4.0, I_peak=50.0, kv=105.0, rpm0=5040.0, m=0.352, m_lite=0.265,
            usd=137.99, src=SRC["RO80"])
ODRV = dict(I_cont=40.0, I_peak=80.0, V_max=50.5, m=0.035, usd=149.0, src=SRC["ODriveS1"])
PACK4S = dict(Ah=2.6, cells=4, m=0.269, usd=55.0, C=45, src=SRC["pack4S"] + " (Gens Ace 4S 2600 45C, 269 g, USD 47.99-62.39)")
out["sources"] = SRC

# =========================================================== 1. geometry (refined)
POLAR = {"U": 75.0, "L": 105.0}             # turret axes, polar from the top pole [variant]
r_hip = R_S * math.sin(math.radians(75.0))  # 0.1449 m [calc]
z_hip = {"U": R_S * math.cos(math.radians(75.0)), "L": R_S * math.cos(math.radians(105.0))}   # +-38.8 mm [calc]
SEAMS = (60.0, 90.0, 120.0)                 # top cap | band U | band L | bottom cap, polar deg [design, refine]
N_SEG, S_SEG, C_SEG = 5, 0.045, 0.065       # REFINED: 45 mm long (was 40), 65 wide, still wider than long (1.44)
WALL, CLR = 0.0016, 0.00015                 # 4 perimeters of 0.4 mm; 0.15 mm fit clearance per side [guessed]
T_SEG = MOT["STS3032"]["size"][1] / 1e3 + 2 * WALL + 2 * CLR + 0.0006   # 16.0 mm at the servo bay [calc]
L0 = 0.015                                  # hip pin to the first segment [guessed, as rough]
L_ARM = N_SEG * S_SEG
r0 = r_hip + L0
R_TIP = r0 + L_ARM
POLE_KO = math.degrees(0.030 / R_S)         # 30 mm radius kept at each pole: mast top + eye window / foot pad [guessed]
need_arc = L0 + L_ARM
stow = {}
for g in ("U", "L"):
    # crossing stow: U arms go down over band L to the bottom cap, L arms go up over band U to the top cap
    avail = R_S * math.radians((180.0 - POLAR[g]) - POLE_KO) if g == "U" else R_S * math.radians(POLAR[g] - POLE_KO)
    same = R_S * math.radians(POLAR[g] - POLE_KO) if g == "U" else R_S * math.radians((180 - POLAR[g]) - POLE_KO)
    stow[g] = dict(crossing_avail_mm=round(avail * 1e3, 1), crossing_margin_mm=round((avail - need_arc) * 1e3, 1),
                   same_side_margin_mm=round((same - need_arc) * 1e3, 1))
curl_per_knuckle = math.degrees(S_SEG / R_S)   # stowed curl to follow the sphere [calc]
eye_cam = (10, 18, 18)                          # mm [repo electronics/design/avionics/requirements.md]
out["geometry"] = dict(segment_mm=[S_SEG * 1e3, C_SEG * 1e3, round(T_SEG * 1e3, 2)], t_over_c=round(T_SEG / C_SEG, 3),
                       arm_L_mm=L_ARM * 1e3, hip_r_mm=round(r_hip * 1e3, 1), hip_z_mm={g: round(z * 1e3, 1) for g, z in z_hip.items()},
                       r0_mm=round(r0 * 1e3, 1), R_tip_mm=round(R_TIP * 1e3, 1), seams_polar_deg=SEAMS,
                       pole_keepout_deg=round(POLE_KO, 1), stow=stow, stow_curl_per_knuckle_deg=round(curl_per_knuckle, 1),
                       note="Pole keep-out cut from the rough's guessed 25 deg to 11.5 deg: the repo eye camera is 10x18x18 mm "
                            "[repo avionics requirements], so a 30 mm radius pole window holds the mast top and the eye. "
                            "With it, 45 mm segments fit the crossing stow on both bands with the same margin.")

# =========================================================== 2. mass (refined)
def seg_frame(s, c, t):
    area = 2 * c * s + 2 * s * t + c * t                    # [criteria rule]
    return area * 1.2e-3 * PETG * 1.45
m_frame = seg_frame(S_SEG, C_SEG, T_SEG)
DOWEL3 = math.pi * 0.0015 ** 2 * C_SEG * 7850              # through-dowel 3 mm x 65 mm, steel [calc]
KN_HW = DOWEL3 + 0.0010 + 0.0015                            # + 2 bronze bushes, horn link + lever [guessed]
WIRE = 0.0015                                               # [criteria rule]
ROD_HW = 0.008                                              # M3 pushrod + 2 ball links [guessed, v2 legs_sweep]
TIP_CAP = 0.003                                             # rubber toe cap [guessed]
ROOT_FIT = 0.035                                            # [guessed, v2 arm_form_sweep]
segs = [m_frame + ROD_HW + KN_HW + WIRE,                    # 1 femur: pushrod, K1 lever and dowel
        m_frame + MOT["STS3032"]["m"] + KN_HW + WIRE,       # 2 holds K2 servo
        m_frame + MOT["STS3032"]["m"] + KN_HW + WIRE,       # 3 holds K3 servo
        m_frame + MOT["STS3032"]["m"] + KN_HW + WIRE,       # 4 holds K4 servo
        m_frame + TIP_CAP]                                  # 5 toe
m_arm_out = sum(segs) + ROOT_FIT
TURRET = [("3 x STS3215 (yaw, hip pitch, knee)", 3 * MOT["STS3215"]["m"], "[search]"),
          ("printed turret yoke + ring", 0.025, "[guessed]"),
          ("thin ball bearing pair (6806 class)", 0.016, "[guessed]"),
          ("needle thrust bearing AXK3047 + 2 washers (flight CF seat)", 0.012, "[guessed]"),
          ("printed 2:1 hip spur pair + 2:1 knee pair, shafts", 0.015, "[guessed, v2 legs_sweep GEAR_HW]"),
          ("yaw/pitch-index bolt SCS0009 + pin + index plate with set-screw stops", MOT["SCS0009"]["m"] + 0.005, "[repo hand3 mass + guessed]"),
          ("12 V to 6 V buck module for the STS3032 chain", 0.005, "[guessed]")]
m_turret = sum(m for _, m, _ in TURRET)
m_per_arm = m_arm_out + m_turret
CORE_ROUGH = 3.50 * 1.05                                    # [repo rule, criteria]: includes 2 RO80, ESCs and a 0.44 kg pack [repo rev6.1]
ADD = [("second band: extra seam rim, hub, spokes, bearing pair", 0.080, "[guessed, rough]"),
       ("second band lock set (tapered servo pins, body3 type)", 0.097, "[repo v2 locks_sweep O1_pin]"),
       ("printed shear-fuse sleeves, 2 bands", 0.006, "[guessed, rough]"),
       ("rotor packs 2S 300 mAh x 2", 0.040, "[guessed, rough]"),
       ("rotor boards x 2 (ESP32-C3, bus adapter, buck)", 0.030, "[guessed, rough]"),
       ("pogo blocks x 2 (8 pins each) on the lock-pin carriers + pads", 0.020, "[guessed]"),
       ("pultruded carbon strips 1 x 10 mm, 4 x 300 mm (turret-to-turret ties)", 4 * 0.001 * 0.010 * 0.300 * 1600, "[calc, 1600 kg/m3 guessed]"),
       ("band quarter joints: 8 x (2 M3 + inserts + splice plate)", 8 * 0.003, "[guessed]"),
       ("battery slide 2nd axis (MGN7 rail, carriage, STS3215)", 0.020 + MOT["STS3215"]["m"], "[guessed rail 20 g]"),
       ("fixed bottom foot pad: 8 mm rubber + printed boss", 0.035, "[guessed]"),
       ("index sensors: 2 IR reflective + printed 90-line ring per band", 0.010, "[guessed]")]
m_add = sum(m for _, m, _ in ADD)
M_NO_DRIVE = CORE_ROUGH - 0.44 + 4 * m_per_arm + m_add      # without the pack and without the motor change

# =========================================================== 3. rotor, drive options and hover
NB = 2
A_full = math.pi * R_TIP ** 2
A_ann = A_full - math.pi * R_S ** 2
def k_be(R, r_0, c=C_SEG, nb=NB):
    return 0.5 * RHO * nb * c * (R ** 3 - r_0 ** 3) / 3
K_W = 1.0            # upper wake velocity at the lower disc, in units of vi_U, at 0.2 R spacing [guessed]
KAPPA = 1.15         # induced loss factor [repo v2 shell_drive_sweep]
CD0 = 0.08           # profile drag of the 16 mm rounded slab [guessed; v2 pitch_extra brackets 0.06-0.12]
r75 = r0 + 0.75 * (R_TIP - r0)
def p0(om):
    return NB * RHO * C_SEG * CD0 * om ** 3 * (R_TIP ** 4 - r0 ** 4) / 8
def coax_split(T, theta):
    """torque-balanced split of thrust between band U (upper) and band L (in U's wake) [calc model]."""
    best = None
    for fU in np.linspace(0.40, 0.70, 301):
        TU, TL = fU * T, (1 - fU) * T
        viU = math.sqrt(TU / (2 * RHO * A_full)); viL = math.sqrt(TL / (2 * RHO * A_full))
        omU = omL = 200.0
        for _ in range(60):
            aU = math.radians(theta) - math.atan(viU / (omU * r75))
            aL = math.radians(theta) - math.atan((viL + K_W * viU) / (omL * r75))
            am = 0.5 * (aU + aL)
            omU = math.sqrt(TU / (k_be(R_TIP, r0) * CL * aU / am))
            omL = math.sqrt(TL / (k_be(R_TIP, r0) * CL * aL / am))
        QU = (KAPPA * TU * viU + p0(omU)) / omU
        QL = (KAPPA * TL * (viL + K_W * viU) + p0(omL)) / omL
        if best is None or abs(QU - QL) < best["err"]:
            best = dict(err=abs(QU - QL), fU=fU, omU=omU, omL=omL, QU=QU, QL=QL, aU=math.degrees(aU), aL=math.degrees(aL), viU=viU, viL=viL)
    return best
def hover(Mx, area, fm, hold=0.0, e_wh=E_WH):
    T = Mx * G
    Ps = T ** 1.5 / math.sqrt(2 * RHO * area) * K_COAX / fm
    Pb = Ps / ETA + P_FIX + hold
    return Ps, Pb, e_wh * 60 / Pb
FM_CASES = {"low (Bohorquez thesis ~0.35, full-scale-like sections)": 0.35, "central (fm_rule for t/c 0.249)": 0.40,
            "high (rough; JAHS best micro rotor 0.42 +)": 0.45}
FM_C = 0.40
PITCH_SCALE = {16.0: (1.0, 1.0), 18.0: (1605 / 1744, 2.64 / 2.74)}   # rpm and torque ratios vs 16 deg [repo rev6 incidence table]
MOTORS = {"RO80 KV105 (Hall)": dict(kt=0.087, R_ll=0.120, kv=105.0, T_rated=1.3, T_peak=4.0, m=0.352, usd=137.99,
                                    src=SRC["RO80"] + " (1.3 N m rated at 15 A, 4 N m peak at 50 A, 5040 rpm no-load, 352 g Hall / 265 g Lite)"),
          "RO100 KV55 Lite": dict(kt=0.20, R_ll=0.143, kv=55.0, T_rated=4.0, T_peak=12.0, m=0.525, usd=200.0,
                                  src="[search] cubemars.com/goods-1159-RO100.html, cubemars.com/product/ro100-kv55-lite-without-hall-frameless-torque-motor.html, "
                                      "servodatabase.com/servo/cubemars/ro100-kv55 (4 N m rated at 20 A, 12 N m peak at 62 A, Kt 0.2, 143 mohm, 2000 rpm rated at 48 V, Lite 525 g / Hall 710 g); price [guessed]")}
PACKS = {"8S = 2 x Gens Ace 4S 2600 45C": dict(S=8, Ah=2.6, m=2 * 0.269, usd=2 * 55.0, src=SRC["pack4S"] + " (269 g, USD 47.99-62.39)"),
         "12S = 3 x Gens Ace 4S 2600 45C": dict(S=12, Ah=2.6, m=3 * 0.269, usd=3 * 55.0, src=SRC["pack4S"]),
         "12S = 3 x CNHL 4S 1300 100C": dict(S=12, Ah=1.3, m=3 * 0.163, usd=3 * 30.0,
                                             src="[search] getfpv.com/cnhl-black-series-100c-4s-lipo-battery-1300mah.html (163 g incl. wire, 100C); price [guessed]")}
ESCS = {"ODrive S1": dict(Vmax=50.5, I=40.0, usd=149.0, src=SRC["ODriveS1"] + " (40 A cont, 80 A peak, 16-48 V typ, 50.5 V max, 35 g, USD 149)"),
        "ODrive Pro": dict(Vmax=58.0, I=70.0, usd=229.0,
                           src="[search] odriverobotics.com/shop/odrive-pro (58 V max, up to 70 A cont with heatsink and fan, 120 A peak); price [guessed]")}
def drive_eval(motor, pack, esc, theta, fm=FM_C):
    mo, pk, es = MOTORS[motor], PACKS[pack], ESCS[esc]
    Mx = M_NO_DRIVE + pk["m"] + 2 * (mo["m"] - 0.352)        # core has 2 RO80 Hall [repo]
    Wx = Mx * G
    Ps_, Pb_, t60 = hover(Mx, A_full, fm, HOLD_MAIN)
    E_real = 0.85 * pk["Ah"] * pk["S"] * 3.7                  # 85 % usable [guessed, as repo review]
    t_real = E_real * 60 / Pb_
    sp = coax_split(Wx, 16.0)
    rs, qs = PITCH_SCALE[theta]
    ratio_LU = sp["omL"] / sp["omU"]
    omU_ = math.sqrt(sp["fU"] * Wx / (k_be(R_TIP, r0) * CL * (math.radians(sp["aU"]) / math.radians(0.5 * (sp["aU"] + sp["aL"]))))) * rs
    omL_ = omU_ * ratio_LU
    Q_ = Ps_ / (omU_ / rs + omL_ / rs) * qs               # FM-convention torque at 16 deg, pitch-scaled [calc]
    I_ = Q_ / mo["kt"]
    Pcu = 1.5 * I_ ** 2 * mo["R_ll"] / 2                  # [calc, repo review F03 method]
    om_hi = max(omU_, omL_)
    V_need = (om_hi * 30 / math.pi / mo["kv"] + I_ * mo["R_ll"]) / 0.90
    V_end = pk["S"] * 3.4                                  # loaded, near empty [guessed]
    V_full = pk["S"] * 4.2
    # thrust margin: T ~ Q at fixed pitch; limits: motor rated (continuous), ESC current, voltage at the end of the pack [calc]
    lim_rated = mo["T_rated"] / Q_
    lim_esc = es["I"] * mo["kt"] / Q_
    om_v = ((V_end * 0.90) - I_ * mo["R_ll"]) * mo["kv"] * math.pi / 30
    lim_volt = (om_v / om_hi) ** 2
    lim = min(lim_rated, lim_esc, lim_volt)
    return dict(M_kg=round(Mx, 3), hover_min_60Wh=round(t60, 2), E_usable_Wh=round(E_real, 1), hover_min_real_pack=round(t_real, 2),
                bus_W=round(Pb_), P_shaft_W=round(Ps_), rpm_U=round(omU_ * 30 / math.pi), rpm_L=round(omL_ * 30 / math.pi),
                Q_Nm=round(Q_, 2), Q_over_rated=round(Q_ / mo["T_rated"], 2), I_phase_A=round(I_, 1), P_cu_W_per_motor=round(Pcu),
                V_bus_needed=round(V_need, 1), V_end_loaded=round(V_end, 1), V_full=round(V_full, 1), ESC_Vmax=es["Vmax"],
                esc_ok=V_full < es["Vmax"] - 2.0, volt_ok=V_end >= V_need,
                thrust_margin_pct=dict(rated=round((lim_rated - 1) * 100), esc=round((lim_esc - 1) * 100), voltage_end=round((lim_volt - 1) * 100),
                                       governing=round((lim - 1) * 100)),
                bus_A=round(Pb_ / (V_end + 0.3 * pk["S"]), 1), C_rate=round(Pb_ / (V_end + 0.3 * pk["S"]) / pk["Ah"], 1),
                _om=(omU_, omL_, Q_, Ps_, Pb_, t60, Mx, E_real, I_, Pcu, sp, pk["m"]))
HOLD_MAIN = 0.0      # band servos run from the rotor packs in flight, torque off, on stops (section 6) [design]
DRIVES = [("RO80 KV105 (Hall)", "8S = 2 x Gens Ace 4S 2600 45C", "ODrive S1", 16.0),
          ("RO80 KV105 (Hall)", "8S = 2 x Gens Ace 4S 2600 45C", "ODrive S1", 18.0),
          ("RO100 KV55 Lite", "12S = 3 x CNHL 4S 1300 100C", "ODrive Pro", 18.0),
          ("RO100 KV55 Lite", "12S = 3 x Gens Ace 4S 2600 45C", "ODrive Pro", 16.0),
          ("RO100 KV55 Lite", "12S = 3 x Gens Ace 4S 2600 45C", "ODrive Pro", 18.0)]
drive_tab = {f"{a} | {b} | {c} | {t:.0f} deg": drive_eval(a, b, c, t) for a, b, c, t in DRIVES}
PICK = ("RO100 KV55 Lite", "12S = 3 x Gens Ace 4S 2600 45C", "ODrive Pro", 18.0)
pick = drive_eval(*PICK)
omU, omL, Q, Ps, Pb, t_hover, M, E_PACK, I_ph, P_cu, SPLIT, m_pack = pick["_om"]
THETA75 = PICK[3]
_mo = MOTORS[PICK[0]]
# landing voltage: loaded cell voltage at which the faster band still has +10 % thrust (sqrt(1.1) rpm) at the 18 deg index [calc]
V_land_cell = ((max(omU, omL) * math.sqrt(1.1) * 30 / math.pi / _mo["kv"] + I_ph * 1.1 * _mo["R_ll"]) / 0.90) / PACKS[PICK[1]]["S"]
W = M * G
rpmU, rpmL = omU * 30 / math.pi, omL * 30 / math.pi
om_max = max(omU, omL)
_, Pb_ann, t_ann = hover(M, A_ann, FM_C, HOLD_MAIN)
hover_tab = {k: dict(bus_W=round(hover(M, A_full, f)[1]), min_60Wh=round(hover(M, A_full, f)[2], 2),
                     min_real_pack=round(E_PACK * 60 / hover(M, A_full, f)[1], 2)) for k, f in FM_CASES.items()}
fU, aU, aL = SPLIT["fU"], SPLIT["aU"], SPLIT["aL"]
P_model = SPLIT["QU"] * SPLIT["omU"] + SPLIT["QL"] * SPLIT["omL"]
FM_model = W ** 1.5 / math.sqrt(2 * RHO * A_full) / P_model
V_tip = {"U": omU * R_TIP, "L": omL * R_TIP}
Re75 = {g: RHO * om * r75 * C_SEG / MU_AIR for g, om in (("U", omU), ("L", omL))}
sigma = NB * C_SEG / (math.pi * R_TIP)
CT = W / (RHO * A_full * (0.5 * (omU + omL) * R_TIP) ** 2)
phiU = math.degrees(math.atan(SPLIT["viU"] / (SPLIT["omU"] * r75)))
phiL = math.degrees(math.atan((SPLIT["viL"] + K_W * SPLIT["viU"]) / (SPLIT["omU"] * r75)))
dtheta_equal = phiL - phiU
C_STATOR = 150.0                                            # J/K stator copper + iron of the RO100 class [guessed]
E_cu = P_cu * t_hover * 60
dT_adiab = E_cu / C_STATOR
for v in drive_tab.values():
    v.pop("_om")
out["mass"] = dict(segment_frame_g=r3(m_frame * 1e3, 1), knuckle_hw_g=r3(KN_HW * 1e3, 1), seg_masses_g=[r3(x * 1e3, 1) for x in segs],
                   arm_outboard_g=r3(m_arm_out * 1e3, 0), turret_g=r3(m_turret * 1e3, 0),
                   turret_items={n: [round(m * 1e3, 1), t] for n, m, t in TURRET}, per_arm_g=r3(m_per_arm * 1e3, 0),
                   additions={n: [round(m * 1e3), t] for n, m, t in ADD}, additions_g=round(m_add * 1e3),
                   core_kg=CORE_ROUGH, core_less_rev6_pack_kg=r3(CORE_ROUGH - 0.44), pack_kg=r3(m_pack),
                   motor_change_kg=r3(2 * (MOTORS[PICK[0]]["m"] - 0.352)), M_kg=r3(M), W_N=r3(W, 1),
                   note="rev6 slip rings and the repo custom ESC boards are left in the core (not subtracted, conservative); "
                        "ODrive Pro mass taken equal to the repo ESC boards [guessed]")
out["C1_rotor"] = dict(T_N=r3(W, 1), R_tip_m=r3(R_TIP, 4), r0_m=r3(r0, 4), chord_m=C_SEG, blades_per_band=NB, A_full_m2=r3(A_full, 4),
                       A_annulus_m2=r3(A_ann, 4), solidity=r3(sigma, 3), CT=r3(CT, 4), CT_over_sigma=r3(CT / sigma, 3),
                       theta75_deg=THETA75, thrust_share_U=r3(fU), alpha75_deg_at16=dict(U=r3(aU, 1), L=r3(aL, 1)),
                       rpm=dict(U=round(rpmU), L=round(rpmL)), tip_speed_m_s={g: r3(v, 1) for g, v in V_tip.items()},
                       tip_mach={g: r3(v / 343, 3) for g, v in V_tip.items()}, Re_075R={g: round(v, -3) for g, v in Re75.items()},
                       equal_rpm_option=f"band L {dtheta_equal:.1f} deg above band U on the index runs both bands at one rpm [calc]",
                       FM_band=FM_CASES, FM_sources=SRC["FM"],
                       FM_repo_polars="v2 pitch_sweep at 16 deg: thin flat plate FM_iso 0.426, servo slab 0.200; slab cd0 0.08 -> 0.353 [repo]",
                       FM_own_model=r3(FM_model, 3), FM_own_model_note=f"momentum x kappa {KAPPA} + profile cd0 {CD0}, coax wake k {K_W} (coax FM incl. interference)",
                       P_shaft_W=round(Ps), bus_W=round(Pb), hover_min_60Wh=r3(t_hover, 2), hover_min_annulus=r3(t_ann, 2), hover_table=hover_tab,
                       drive_options=drive_tab, drive_pick=" | ".join(str(x) for x in PICK), land_at_loaded_cell_V=round(V_land_cell, 2), land_note="at 3.4 V/cell loaded the 18 deg index has -1 % thrust. With +10 % reserve the landing must start at this loaded cell voltage. At 45 A and about 5 mohm per cell [guessed] that is about 3.83 V resting, near half charge [guessed], so the real pack hover is about half of min_real_pack, close to the 60 Wh figure. A 20 deg index or a higher-KV winding would free the rest (open risk)", hover_min_real_pack_volt_limited=round(0.5 * E_PACK * 60 / Pb, 2),
                       Q_per_band_Nm=r3(Q, 2), I_phase_A=r3(I_ph, 1), P_cu_W_per_motor=round(P_cu), E_cu_kJ=r3(E_cu / 1e3, 1), dT_adiabatic_K=round(dT_adiab),
                       sensitivity_min={"FM 0.35": hover_tab[list(FM_CASES)[0]]["min_60Wh"], "M +0.3 kg": r3(hover(M + 0.3, A_full, FM_C)[2], 2),
                                        "drive efficiency 0.88 (RO100 copper is 1/4 of RO80)": r3(60 * 60 / (Ps / 0.88 + P_FIX), 2),
                                        "rough segments 40 mm (R 0.36)": r3(hover(M, math.pi * (r0 + 0.2) ** 2, FM_C)[2], 2)})

# =========================================================== 4. loads in flight (both bands, the faster is worst)
def cf_chain(masses, r_start, om, s=S_SEG):
    F, r = 0.0, r_start
    for m in masses:
        F += m * om ** 2 * (r + s / 2); r += s
    return F
om_w = om_max
F_root = cf_chain(segs, r0, om_w) + ROOT_FIT * om_w ** 2 * (r0 - 0.005)
F_k = [cf_chain(segs[i:], r0 + i * S_SEG, om_w) for i in range(1, 5)]          # K1..K4 pin pulls
F_turret = m_turret * om_w ** 2 * 0.115                                           # turret module CG at r 115 mm [guessed]
F_tie = F_root + F_turret                                                          # per turret into the carbon ties
sig_tie = F_tie / 2 / (0.001 * 0.010) / 1e6                                       # 2 strips 1 x 10 mm [calc]
hoop = PETG * (om_w * r_hip) ** 2 / 1e6                                            # thin spinning ring sigma = rho v^2 [calc]
tau_root = F_root / (2 * math.pi * 0.002 ** 2) / 1e6                               # 4 mm dowel, double shear
# knuckle dowel 3 mm through 3 lugs (4 shear planes), lugs 2 x 10 + 1 x 20 mm wide [design]
tau_k1 = F_k[0] / (4 * math.pi * 0.0015 ** 2) / 1e6
lug_k1 = F_k[0] / 2 / (0.005 * 0.010) / 1e6                                         # flanged bronze bush OD 5 x 10 per outer lug [guessed]
lug_root = F_root / 2 / (0.006 * 0.010) / 1e6                                       # bush OD 6 x 10 [guessed]
AXK_C0 = 13000.0                                                                    # N, AXK3047 class static [guessed]
F_axk = F_root * math.cos(math.radians(15.0))
F_rad_turret = F_root * math.sin(math.radians(15.0))
# propeller (tennis racket) moment on the blade about its span axis -> into the index bolt [calc]
dI = sum(m * ((C_SEG ** 2 - T_SEG ** 2) / 12) for m in segs)
M_prop = om_w ** 2 * dI * math.sin(math.radians(2 * THETA75)) / 2
Tb = (fU * W) / NB
M_aero_pitch = Tb * C_SEG / 4                                                       # lift at c/4 ahead of a mid-chord axis [guessed axis]
M_bolt = abs(M_prop - M_aero_pitch)
R_BOLT = 0.020
F_bolt = (M_prop + M_aero_pitch) / R_BOLT                                           # worst sign case
# flap: lift moment at the hip, natural coning, hip back-stop at 0 deg
kl = Tb / ((R_TIP ** 3 - r0 ** 3) / 3)
def lift_moment(rk, n=400):
    s, dr = 0.0, (R_TIP - rk) / n
    for i in range(n):
        r = rk + (i + 0.5) * dr; s += kl * r ** 2 * (r - rk) * dr
    return s
cent = lambda rk: sum(m * om_w ** 2 * (r0 + (i + 0.5) * S_SEG) * (r0 + (i + 0.5) * S_SEG - rk) for i, m in enumerate(segs) if r0 + (i + 0.5) * S_SEG > rk)
M_hip_lift, Mc_hip = lift_moment(r_hip), cent(r_hip)
M_k2_lift, Mc_k2 = lift_moment(r0 + 2 * S_SEG), cent(r0 + 2 * S_SEG)
# band and bearings: inertia, gyroscopic, brake
I_arm = sum(m * (r0 + (i + 0.5) * S_SEG) ** 2 for i, m in enumerate(segs)) + ROOT_FIT * r0 ** 2
I_band = 2 * (I_arm + m_turret * 0.115 ** 2) + 0.15 * r_hip ** 2                    # 150 g ring [guessed]
H_band = I_band * om_w
M_gyro_1rads = H_band * 1.0
F_brg_gyro = M_gyro_1rads / 0.030                                                   # bearing pair span 30 mm [guessed]
t_brake = 1.12 * om_w / (2060 * math.pi / 30)                                       # repo S6 brake time scaled [repo rev6]
Q_brake = I_band * om_w / t_brake
KE_band = 0.5 * I_band * om_w ** 2
out["loads_flight"] = dict(omega_worst=r3(om_w, 1), F_root_N=round(F_root), F_knuckle_pins_N=[round(x) for x in F_k],
                           tau_root_dowel4_MPa=round(tau_root), tau_K1_dowel3_4planes_MPa=round(tau_k1), dowel_allow_MPa=360,
                           lug_root_MPa=r3(lug_root, 1), lug_K1_MPa=r3(lug_k1, 1), PETG_MPa="19-44 by orientation [repo review F05]",
                           F_turret_module_N=round(F_turret), F_tie_per_turret_N=round(F_tie), tie_stress_MPa=round(sig_tie),
                           ring_hoop_MPa=r3(hoop, 2), turret_thrust_bearing=dict(axial_N=round(F_axk), radial_N=round(F_rad_turret), C0_N=AXK_C0, SF=r3(AXK_C0 / F_axk, 1)),
                           pitch_moment=dict(propeller_Nm=r3(M_prop, 2), aero_Nm=r3(M_aero_pitch, 2), net_Nm=r3(M_bolt, 2), bolt_force_worst_N=round(F_bolt), bolt_r_mm=R_BOLT * 1e3),
                           flap=dict(lift_M_hip_Nm=r3(M_hip_lift, 2), coning_deg=r3(math.degrees(math.atan(M_hip_lift / Mc_hip)), 2),
                                     centrifugal_stiffness_Nm_per_deg=r3(Mc_hip * math.pi / 180, 2),
                                     hip_stop="back stop at 0 deg: lift presses the femur up into it with ~the full lift moment; servo off",
                                     lift_M_K2_Nm=r3(M_k2_lift, 2), K2_coning_deg=r3(math.degrees(math.atan(M_k2_lift / Mc_k2)), 2)),
                           band=dict(I_kgm2=r3(I_band, 4), H_Nms=r3(H_band, 2), gyro_Nm_at_1rad_s=r3(M_gyro_1rads, 2),
                                     bearing_N_at_1rad_s=round(F_brg_gyro), net_H="counter-rotating, equal torque: net angular momentum ~ I (omU - omL)",
                                     brake_s=r3(t_brake, 2), brake_Nm=r3(Q_brake, 2), KE_J=round(KE_band)))

# =========================================================== 5. pitch by turret index (replaces the canted hip hinge)
n_dot_span = math.cos(math.radians(15.0))
psi_index = THETA75 / n_dot_span
sweep = math.degrees(math.radians(psi_index) * math.sin(math.radians(15.0)))
elev_err = math.degrees(math.asin(math.sin(math.radians(15)) * math.cos(math.radians(15)) * (math.cos(math.radians(psi_index)) - 1)))
fit = math.degrees(0.03e-3 / R_BOLT)                    # reamed bush on h6 pin, 0.03 mm diametral [guessed]
adj = math.degrees(0.0625e-3 / 2 / R_BOLT)              # M3 set-screw stop, 1/16 turn = 0.031 mm [calc, 0.5 mm pitch]
e_blade = math.hypot(fit, adj)
mismatch = 2 * e_blade
P1 = 0.27 * mismatch                                    # N m per deg [repo v2 pitch sweep]
out["pitch"] = dict(method="turret yaw sets the blade pitch: in flight pose the span is 15 deg off the turret axis, so a yaw psi gives pitch psi cos15 "
                           "and a lead-lag sweep psi sin15; the SCS0009 bolt drops into a set-screw-adjusted stop in the index plate (holes for 12/14/16/18 deg)",
                    psi_for_16deg=r3(psi_index, 2), sweep_deg=r3(sweep, 2), coning_shift_deg=r3(elev_err, 2),
                    per_blade_error_deg=r3(e_blade, 3), worst_mismatch_deg=r3(mismatch, 3), P1_Nm=r3(P1, 3),
                    vs_rough="rough: bushed canted hip, 0.14-0.72 deg -> 1P 0.04-0.19 N m",
                    hold_in_flight=f"bolt carries {M_bolt:.2f} N m net ({F_bolt:.0f} N worst at r {R_BOLT*1e3:.0f} mm); yaw servo off")

# =========================================================== 6. legs: knuckle-state search on the v2 crawl model
spec = importlib.util.spec_from_file_location("legs_sweep", os.path.join(HERE, "..", "legs", "legs_sweep.py"))
ls = importlib.util.module_from_spec(spec); spec.loader.exec_module(ls)
BARREL = 0.008                                           # contact 8 mm above the floor (barrel / toe-cap radius) [repo joints doc]
A_FEM = L0 + S_SEG                                       # hip pin to K1: 60 mm
GROUP = {"LF": "L", "RH": "L", "LH": "U", "RF": "U"}    # legs_sweep 'A' = lower band, 'B' = upper band
N_OFF = {"U": 15.0, "L": -15.0}                          # elevation of the turret axis n [calc]
LAT_MU = 0.2                                             # lateral (yaw) foot force / vertical [guessed, v2 legs_sweep]
SLOT_YAW = 15.0                                          # deg of turret yaw over which the U leg sits over its slot [guessed: 65 mm slot at r 150]
RAD_MU = 0.05                                            # radial foot force / vertical for the knuckle-sign check, servos in compliant stance mode [guessed]
_CRAWL = {}
def crawl_quad2(rfU, rfL, S, sm, beta=None):
    """ls.crawl_quad with a foot radius per band (U feet LH, RF; L feet LF, RH); same phases, sway and polygon rules [calc, copied logic]."""
    beta = ls.BETA if beta is None else beta
    az = {"LF": 45, "LH": 135, "RH": 225, "RF": 315}
    off = {"LH": 0.25, "LF": 0.5, "RH": 0.75, "RF": 0.0}
    rr = {k: (rfU if GROUP[k] == "U" else rfL) for k in az}
    nom = {k: np.array([rr[k] * math.cos(math.radians(a)), rr[k] * math.sin(math.radians(a))]) for k, a in az.items()}
    best = None
    for A_s in np.linspace(0, sm, 10):
        for psi in np.linspace(0, 2 * math.pi, 24, endpoint=False):
            for xs in (0.0, 0.5 * (rfU - rfL) / math.sqrt(2)):       # fore-aft CG offset to centre the kite [calc]
                mins, fmax, samples = 1e9, 0, {k: [] for k in az}
                for t in np.linspace(0, 1, 200, endpoint=False):
                    ycg = A_s * math.tanh(3 * math.sin(2 * math.pi * t + psi)) / math.tanh(3)
                    feet, names = [], []
                    for k in az:
                        ph = (t - off[k]) % 1.0
                        if ph < beta:
                            feet.append([nom[k][0] + S / 2 - S * ph / beta, nom[k][1]]); names.append(k)
                    mins = min(mins, ls.margin_poly(feet, (xs, ycg)))
                    f = ls.loads(feet, (xs, ycg), 1.0); fmax = max(fmax, f.max())
                    for k, p_, fi in zip(names, feet, f):
                        samples[k].append((p_[0] - xs, p_[1] - ycg, fi))
                if best is None or mins > best[0]:
                    best = (mins, fmax, A_s, psi, samples, xs)
    return dict(margin=best[0], fmax=best[1], sway=best[2], samples=best[4], az=az, xs=best[5])
def crawl_cached(rfU, rfL, S, sm):
    k = (rfU, rfL, S, sm)
    if k not in _CRAWL:
        _CRAWL[k] = crawl_quad2(rfU, rfL, S, sm)
    return _CRAWL[k]

def chain(states):
    """K1 -> knuckles -> toe tip in the segment-2 frame (x along segment 2, curl = clockwise, negative) [calc]."""
    pts, ang, p = [(0.0, 0.0)], 0.0, np.zeros(2)
    for i in range(4):
        p = p + S_SEG * np.array([math.cos(ang), math.sin(ang)])
        pts.append(tuple(p))
        if i < 3:
            ang -= math.radians(states[i])
    return pts                                           # K1, K2, K3, K4, tip

def leg_group(g, crawl, belly, states, phis=(-70, -60, -50, -40, -30, 30, 40, 50)):
    hz = z_hip[g]
    zf = -(R_S + belly) + BARREL                         # contact height
    loc = chain(states)
    cx, cz = loc[-1]
    b_eff = math.hypot(cx, cz); delta = math.atan2(cz, cx)
    d = dict(hip=0.0, knee=0.0, lat=0.0, fmax=0.0, lev=(0, 0), q1=[999, -999], bend=[999, -999], th2=[999, -999], yaw=[999, -999],
             clear=1e9, kstop=[0.0, 0.0, 0.0], bends=[])
    for name in [n for n in GROUP if GROUP[n] == g]:
        az = crawl["az"][name]
        u = np.array([math.cos(math.radians(az)), math.sin(math.radians(az))]); v = np.array([-u[1], u[0]])
        for (x, y, f) in crawl["samples"][name]:
            p = np.array([x, y]) - r_hip * u
            rad, tan = float(p @ u), float(p @ v)
            rho = math.hypot(rad, tan); F = f * W
            s = ls.ik2(rho, zf - hz, A_FEM, b_eff)
            if s is None:
                return None, "reach"
            q1, q2, kx = s
            th2 = q1 + q2 - delta                         # absolute angle of segment 2
            bend = th2 - q1                               # K1 bend, must be <= 0 (curl side) and >= -100 deg
            if bend > 1e-6 or math.degrees(bend) < -100:
                return None, "K1 bend"
            # world points of the chain
            K1 = np.array([r_hip + A_FEM * math.cos(q1), hz + A_FEM * math.sin(q1)])
            c2, s2 = math.cos(th2), math.sin(th2)
            wp = [K1 + np.array([c2 * px - s2 * pz, s2 * px + c2 * pz]) for (px, pz) in loc]
            hipP = np.array([r_hip, hz])
            seg_pts = [hipP + t * (K1 - hipP) for t in np.linspace(0.45, 1, 4)]   # first 27 mm = root fitting inside the turret pocket [design]
            for i in range(4):
                seg_pts += [wp[i] + t * (wp[i + 1] - wp[i]) for t in np.linspace(0, 1, 5)]
            clear = min(math.hypot(*q) for q in seg_pts)
            # band-U legs hang over their own empty stow slot (crossing stow runs down this meridian, 17 mm deep):
            # inside +-SLOT_YAW of yaw the leg may dip into it; elsewhere it must clear the skin [design]
            yaw_s = abs(math.degrees(math.atan2(tan, rad)))
            need = (R_S - T_SEG / 2 + 0.002) if (g == "U" and yaw_s <= SLOT_YAW) else (R_S + T_SEG / 2 + 0.002)
            if clear < need:
                return None, "hits sphere"
            if min(q[1] for q in wp[:-1]) < zf + 0.002:
                return None, "knuckle on floor"
            # knuckle load sign: + = un-curl (needs 0 stop), - = curl (needs curl stop); worst radial friction [calc]
            for i, kp in enumerate(wp[1:4]):
                arm_x = wp[-1][0] - kp[0]; arm_z = kp[1] - wp[-1][1]
                for sgn in (1, -1):
                    m = F * (arm_x + sgn * RAD_MU * arm_z)
                    if (states[i] == 0 and m < 0) or (states[i] > 0 and m > 0):
                        return None, f"K{i+2} load sign"
                d["kstop"][i] = max(d["kstop"][i], abs(F * arm_x))
            hipT, kneeT = F * abs(kx), F * abs(wp[-1][0] - K1[0])
            if F > d["fmax"]:
                d["fmax"], d["lev"] = F, (kx, wp[-1][0] - K1[0])
            d["hip"] = max(d["hip"], hipT); d["knee"] = max(d["knee"], kneeT); d["lat"] = max(d["lat"], LAT_MU * F * rho)
            for k_, val in (("q1", math.degrees(q1)), ("bend", math.degrees(bend)), ("th2", math.degrees(th2)),
                            ("yaw", math.degrees(math.atan2(tan, rad)))):
                d[k_] = [min(d[k_][0], val), max(d[k_][1], val)]
            d["clear"] = min(d["clear"], clear)
    # ranges in the turret frame incl. stow (-90, chain curled 17.2 each) and flight (span horizontal) [calc]
    p_fl, p_st = -N_OFF[g], -90.0
    hip_all = [d["q1"][0] - N_OFF[g], d["q1"][1] - N_OFF[g], p_fl, p_st]
    tib_all = [d["th2"][0] - N_OFF[g], d["th2"][1] - N_OFF[g], p_fl, p_st - curl_per_knuckle]
    d["hip_rng"] = [min(hip_all), max(hip_all)]; d["knee_rng"] = [min(tib_all), max(tib_all)]
    if d["hip_rng"][1] - d["hip_rng"][0] > 170:
        return None, "hip span"
    if d["knee_rng"][1] - d["knee_rng"][0] > 140:
        return None, "knee crank span"
    # pushrod transmission: crank vs femur angle = bend + phi_L; stance >= 30 deg off the dead points, stow/flight >= 15 [calc]
    best = None
    for ph in phis:
        st = min(abs(math.sin(math.radians(b_ + ph))) for b_ in np.linspace(d["bend"][0], d["bend"][1], 9))
        ot = min(abs(math.sin(math.radians(b_ + ph))) for b_ in (0.0, -curl_per_knuckle))
        if st >= 0.5 and ot >= 0.26 and (best is None or st > best[1]):
            best = (ph, st)
    if best is None:
        return None, "pushrod dead point"
    d["phiL"], d["sin_gamma"] = best
    d["states"] = states; d["b_eff"] = b_eff
    return d, "ok"

STATE_SET = [(a, b, c) for a in (0, 1) for b in (0, 1) for c in (0, 1)]
CURL_STOPS = (17.2, 30.0, 45.0)
cands, fails = [], {}
GEAR_HIP, GEAR_KNEE = 2.0, 2.0                           # printed spur pairs (knee crank 2:1 added in refinement) [design]
for rfU in (0.220, 0.230, 0.240):
    for rfL in (0.200, 0.210):
        for S, sm in ((0.040, 0.030), (0.060, 0.030), (0.040, 0.045)):
            crawl = crawl_cached(rfU, rfL, S, sm)
            for belly in (0.040, 0.030, 0.020):
                for cs in CURL_STOPS:
                    best = {}
                    for g in ("U", "L"):
                        for st in STATE_SET:
                            states = tuple(cs * x for x in st)
                            r, why = leg_group(g, crawl, belly, states)
                            if r is None:
                                fails[why] = fails.get(why, 0) + 1; continue
                            worst = max(r["hip"] / GEAR_HIP, r["knee"] / GEAR_KNEE, r["lat"]) / MOT["STS3215"]["cont"]
                            if g not in best or worst < best[g][0]:
                                best[g] = (worst, r)
                    if len(best) == 2:
                        worst = max(best["U"][0], best["L"][0])
                        marg = crawl["margin"] * 1e3 - 1.5
                        pts = 4 * clamp(marg / 80) + (3 if worst <= 0.8 else 3 * clamp((1.5 - worst) / 0.7)) + 3
                        cands.append(dict(key=pts + 0.02 * belly * 1e3 + 0.01 * S * 1e3, rf=(rfU, rfL), S=S, sm=sm, belly=belly, cs=cs,
                                          worst=worst, marg=marg, crawl=crawl, U=best["U"][1], L=best["L"][1]))
cands.sort(key=lambda c: -c["key"])
legs_out = dict(model="v2 legs_sweep crawl_quad (duty 0.85) + own IK: femur 60 mm (hip pin to K1), K1 set by the parallelogram, "
                      "K2-K4 each on its straight stop (0) or its curl stop; contact at the toe tip 8 mm above the floor; "
                      f"knuckle load sign checked with +-{RAD_MU} radial friction", fail_counts=fails, n_feasible=len(cands))
if cands:
    C = cands[0]
    rf, S, belly, marg, worst = C["rf"], C["S"], C["belly"], C["marg"], C["worst"]
    hip = max(C["U"]["hip"], C["L"]["hip"]) / GEAR_HIP     # printed 2:1 [variant]
    knee = max(C["U"]["knee"], C["L"]["knee"]) / GEAR_KNEE # parallelogram crank, 2:1 printed spur to the servo [design]
    lat = max(C["U"]["lat"], C["L"]["lat"])
    cont, stall = MOT["STS3215"]["cont"], MOT["STS3215"]["stall"]
    # swing time: lift 25 mm (hip + knee together) + yaw through the stride + lower [calc]; loaded derate 1.3 [guessed]
    s60 = MOT["STS3215"]["s60"] * 1.3
    sw = []
    for g in ("U", "L"):
        d = C[g]
        dyaw = d["yaw"][1] - d["yaw"][0]
        dz_lift = 0.025
        dq = math.degrees(dz_lift / A_FEM)                   # femur-only lift upper bound [calc]
        sw.append(2 * (GEAR_HIP * dq) / 60 * s60 + dyaw / 60 * s60)
    t_sw = max(sw); Tcyc = t_sw / (1 - ls.BETA); speed = S / Tcyc
    E, dr, Lr = 200e9, 2.5e-3, A_FEM
    euler = math.pi ** 2 * E * (math.pi * dr ** 4 / 64) / Lr ** 2
    gam = min(C["U"]["sin_gamma"], C["L"]["sin_gamma"])
    F_rod = knee * GEAR_KNEE / (0.006 * gam)
    stand4 = min(rf) / math.sqrt(2) * 1e3 - 1.5
    pergroup = {}
    for g in ("U", "L"):
        d = C[g]
        pergroup[g] = dict(knuckle_states_deg=d["states"], b_eff_mm=round(d["b_eff"] * 1e3), F_peak_N=r3(d["fmax"], 1),
                           hip_lever_mm=r3(d["lev"][0] * 1e3, 1), knee_lever_mm=r3(d["lev"][1] * 1e3, 1),
                           hip_joint_Nm=r3(d["hip"], 2), hip_servo_Nm=r3(d["hip"] / GEAR_HIP, 2), knee_joint_Nm=r3(d["knee"], 2), knee_servo_Nm=r3(d["knee"] / GEAR_KNEE, 2), yaw_servo_Nm=r3(d["lat"], 2),
                           q1_deg=[round(x) for x in d["q1"]], K1_bend_deg=[round(x) for x in d["bend"]], yaw_deg=[round(x) for x in d["yaw"]],
                           hip_range_turret_deg=[round(x) for x in d["hip_rng"]], knee_crank_range_deg=[round(x) for x in d["knee_rng"]],
                           lever_offset_deg=d["phiL"], min_sin_gamma=r3(d["sin_gamma"], 2), min_dist_centre_mm=round(d["clear"] * 1e3),
                           distal_stop_Nm=[r3(x, 2) for x in d["kstop"]], distal_stop_face_N=[round(x / 0.007) for x in d["kstop"]])
    alt = [dict(rf=c["rf"], stride=c["S"], sway=c["sm"], belly=c["belly"], curl_stop=c["cs"], margin=r3(c["marg"], 1), worst=r3(c["worst"], 2),
                U=c["U"]["states"], L=c["L"]["states"]) for c in cands[1:6]]
    legs_out.update(chosen=dict(rf_mm=[x * 1e3 for x in rf], stride_mm=S * 1e3, sway_max_mm=C["sm"] * 1e3, belly_mm=belly * 1e3, curl_stop_deg=C["cs"]),
                    margin_mm=r3(marg, 1), sway_mm=round(C["crawl"]["sway"] * 1e3), stand_4feet_margin_mm=r3(stand4, 1),
                    F_foot_peak_N=r3(C["crawl"]["fmax"] * W, 1), per_group=pergroup,
                    servo_Nm=dict(hip=r3(hip, 2), knee=r3(knee, 2), yaw=r3(lat, 2)),
                    servo_over_cont=dict(hip=r3(hip / cont, 2), knee=r3(knee / cont, 2), yaw=r3(lat / cont, 2)),
                    servo_over_stall=dict(hip=r3(hip / stall, 2), knee=r3(knee / stall, 2), yaw=r3(lat / stall, 2)),
                    pushrod=dict(crank_mm=6, min_sin_gamma=r3(gam, 2), force_N=round(F_rod), euler_N=round(euler), SF=r3(euler / F_rod, 1)),
                    swing_s=r3(t_sw, 2), cycle_s=r3(Tcyc, 2), speed_mm_s=r3(speed * 1e3, 1),
                    standup_hip_servo_Nm=r3(W / 4 * max(abs(C["U"]["lev"][0]), abs(C["L"]["lev"][0])) / GEAR_HIP, 2), next_best=alt)
    worst_ratio = worst
    sens_mu = {}
    for mu in (0.0, 0.10, 0.15):
        RAD_MU_SAVE = RAD_MU; globals()["RAD_MU"] = mu
        okU = leg_group("U", C["crawl"], belly, C["U"]["states"])[1]; okL = leg_group("L", C["crawl"], belly, C["L"]["states"])[1]
        globals()["RAD_MU"] = RAD_MU_SAVE
        sens_mu[f"radial mu {mu}"] = dict(U=okU, L=okL)
    legs_out["radial_friction_sensitivity"] = sens_mu
else:
    hip = knee = lat = 0.0; worst_ratio = 9.9; marg = 0.0; S = 0.06; rf = 0.2
out["legs"] = legs_out

# =========================================================== 7. flight control and gusts
m_b, e_b = m_pack, 0.060
auth = m_b * G * e_b
auth_c = auth * (1 - m_b / M)
H_CG = 0.058                                                # CG below centre = below the mean rotor plane [repo flight_control_rolling]
K_pend = M * G * H_CG
hold_deg = math.degrees(auth / K_pend)
cg_err = 0.10
# edgewise gust: 1P-mean rolling moment of a stiff 2-blade rotor, per m/s [calc], coax cancels [guessed 80 %]
k_gust = 0.5 * NB * RHO * C_SEG * CL * 0.5 * (omU + omL) * (R_TIP ** 3 - r0 ** 3) / 3
gust = 2.0
M_gust_one = k_gust * gust
M_gust_net = 0.2 * M_gust_one
F_drag = 0.5 * RHO * gust ** 2 * 0.5 * math.pi * R_S ** 2
M_drag = F_drag * H_CG
budget = cg_err + M_gust_net + M_drag + P1
yaw_auth = 0.13                                             # N m per 1 % rpm [repo]
tip_strike = None
for th in np.linspace(0, 40, 4001):
    t = math.radians(th)
    if math.sin(t) * R_TIP + abs(z_hip["L"]) * math.cos(t) >= R_S:
        tip_strike = th; break
pad_r = 0.030
topple_pad = math.degrees(math.atan(pad_r / (R_S - H_CG)))
out["C3_control"] = dict(slide=f"2-axis MGN7 slide, +-{e_b*1e3:.0f} mm, moving the {m_b*1e3:.0f} g 12S pack (STS3215 + GT2 belt)",
                         authority_Nm=r3(auth, 3), authority_corrected_Nm=r3(auth_c, 3), pendulum_Nm_per_rad=r3(K_pend, 2),
                         hold_angle_deg=r3(hold_deg, 2), budget=dict(CG_error=cg_err, gust_2ms_net=r3(M_gust_net, 3),
                         gust_2ms_one_rotor=r3(M_gust_one, 3), body_drag=r3(M_drag, 4), pitch_1P=r3(P1, 3), total=r3(budget, 3),
                         fraction_of_authority=r3(budget / auth_c, 2)),
                         yaw=f"differential torque, {yaw_auth} N m per 1 % rpm [repo]",
                         ground=dict(tip_strike_tilt_deg=r3(tip_strike, 1), pad_topple_deg=r3(topple_pad, 1), launch_cup=False),
                         collective="ground-set only (index 12/14/16/18 deg), not in flight")

# =========================================================== 8. locks, walking and landing load path
T_CAP = 86.1                                                # tapered pin set [repo v2 locks_sweep O1_pin]
Fpk = legs_out["F_foot_peak_N"] if cands else 30.0
rf_c = max(legs_out["chosen"]["rf_mm"]) / 1e3 if cands else 0.2
M_tilt_band = Fpk * rf_c                                    # one foot on a band in the 3-foot phase [calc]
yaw_typ = 2 * LAT_MU * W / 3 * rf_c
yaw_max = 2 * 0.6 * W / 3 * rf_c
v_td = 0.5
a_td = v_td ** 2 / (2 * 0.005)
F_td = M * (a_td + G)
v_drop = math.sqrt(2 * G * 0.3)
a_drop = v_drop ** 2 / (2 * 0.008)
F_drop = M * (a_drop + G)
m_band = 2 * m_per_arm + 0.25
F_band_drop = m_band * (a_drop + G)
crash_hip = 2 * 0.077 * (a_drop / G) * 0.0                  # placeholder (spinning: centrifugal holds)
arm_drop_M = m_arm_out * (a_drop + G) * 0.11
out["C6_locks_landing"] = dict(lock=dict(type="3 tapered pins per band (SCS0009, body3 type) + printed shear-fuse sleeve in series", cap_Nm=T_CAP,
                                         walking_yaw_typ_Nm=r3(yaw_typ, 2), walking_yaw_max_Nm=r3(yaw_max, 2),
                                         SF_walk_max=r3(T_CAP / yaw_max, 1), stance_tilt_moment_Nm=r3(M_tilt_band, 2),
                                         catch="ESC brakes and indexes to < 30 rpm first; pin catch limit 38-76 rpm [repo review]",
                                         ball_drop_bound_Nm="199 [repo v2 locks_sweep] -> fuse sleeve shears, pins survive"),
                               landing=dict(path="foot pad on the FIXED bottom cap -> mast -> core; bands and legs not in the path",
                                            touchdown_v_m_s=v_td, pad_stroke_mm=5, F_N=round(F_td),
                                            drop_0p3m_F_N=round(F_drop), drop_band_bearing_axial_N=round(F_band_drop),
                                            spinning_arm_drop_hip_Nm=r3(arm_drop_M, 2),
                                            hip_holds="spinning: centrifugal stiffness takes it (see flap stiffness); stopped: into the hip gears (crash case only)"))

# =========================================================== 9. per-joint motors, bus and wiring
I_loaded = lambda tau, mot: MOT[mot]["I_idle"] + MOT[mot]["I_stall"] * tau / MOT[mot]["stall"]
if cands:
    hip, knee, lat = legs_out["servo_Nm"]["hip"], legs_out["servo_Nm"]["knee"], legs_out["servo_Nm"]["yaw"]
else:
    hip = knee = lat = 0.0
I_leg = I_loaded(hip, "STS3215") + I_loaded(knee, "STS3215") + I_loaded(lat, "STS3215") + 3 * MOT["STS3032"]["I_idle"] / 2
I_band_walk = 2 * I_leg
pogo_pins = math.ceil(I_band_walk / 1.5)                    # per polarity, 2 A pins derated to 1.5 A [search + guessed derate]
bus_ms = lambda n: (4 + n * 3) * 10 / 1e6 * 1e3 + n * ((8 + 15) * 10 / 1e6 + 1e-4) * 1e3      # [v2 legs_sweep rule]
g_out = om_w ** 2 * (r0 + 3.5 * S_SEG) / G
service_loop = 0.004 * math.radians(110)                    # wire 4 mm off the knuckle axis over 110 deg [calc]
joints = [
 dict(joint="turret yaw (and pitch index)", motor="STS3215 12 V, direct", where="band, under the turret ring",
      load=f"stance {lat:.2f} N m = {lat/MOT['STS3215']['stall']:.2f} stall; flight 0 (bolt); 180 deg flip on band L for stow",
      fit="in the band boss, 45 x 25 x 35 mm"),
 dict(joint="hip pitch", motor="STS3215 12 V, printed 2:1 spur", where="on the turret",
      load=f"stance {hip:.2f} N m servo = {hip/MOT['STS3215']['stall']:.2f} stall; flight 0 (femur on its back stop)", fit="on the turret"),
 dict(joint="knee K1", motor="STS3215 12 V, printed 2:1 spur to a 6 mm crank on the hip axis, M3 pushrod in the femur", where="on the turret",
      load=f"stance {knee:.2f} N m = {knee/MOT['STS3215']['stall']:.2f} stall; flight 0 (K1 on its back stop)", fit="pushrod stays within +-6 mm of the femur midplane in every pose"),
 dict(joint="K2, K3, K4", motor="STS3032 6 V each, horn -> 6 mm link -> lever on the next segment (parallel to the hinge)", where="segments 2, 3, 4",
      load=f"stance 0 (on back stops); stow curl {curl_per_knuckle:.0f} deg; toe clasp; flight 0 (on stops)",
      fit=f"{MOT['STS3032']['size'][1]} mm + 2 x {WALL*1e3} mm walls + 2 x {CLR*1e3} mm = {T_SEG*1e3:.1f} mm section; 23.2 along the 45 mm span, 28.5 along the 65 mm chord; "
          f"a through 3 mm dowel carries the {F_k[1]:.0f} N pull, the servo shaft carries torque only"),
]
out["C5_joints"] = dict(joints=joints, motors_per_arm=6, g_outer_motor=round(g_out), mass_per_joint_g=r3(m_per_arm * 1e3 / 6, 1),
                        bus=dict(per_band="one Feetech TTL half-duplex bus, 1 Mbps: 6 STS3215 (12 V) + 6 STS3032 (6 V via a buck on each turret)",
                                 loop_ms_12_servos=r3(bus_ms(12), 1), wires="3 conductors (V+, GND, data) daisy-chained; AWG 24 silicone",
                                 knuckle_crossing=f"wire 4 mm beside the dowel axis, service loop {service_loop*1e3:.1f} mm over 110 deg",
                                 turret_crossing="coiled loop for -200..+30 deg of yaw", band_to_body="pogo block at park (lock pin carrier); rotor pack + ESP32-C3 radio in flight",
                                 walking_current_A_per_band=r3(I_band_walk, 2), pogo_pins_per_polarity=pogo_pins, pogo_src=SRC["pogo"]))

# =========================================================== 10. rolling (one line)
slope_static = math.degrees(math.asin(auth / (W * R_S))) - math.degrees(0.01)
lean = math.degrees(math.asin(auth / (W * H_CG)))
roll_window = math.degrees(math.atan(e_b / 0.100))           # slide 100 mm below centre [guessed]
out["C8_rolling"] = dict(closure="arms folded across the other band, knuckles 17 deg each on ball-plunger detents, K4 toe hooks under a lip in the cap slot (clasp)",
                         step_mm="<= 1 [guessed]", tau_Nm=r3(auth, 3), slope_if_CG_centred_deg=r3(slope_static, 2),
                         lean_with_repo_CG_deg=r3(lean, 1), roll_window_deg=r3(roll_window, 1),
                         verdict="with the CG 58 mm below centre the slide only leans the ball; it rocks, it does not roll on. "
                                 "A body-fixed slide can never roll more than about a quarter turn. Continuous rolling needs a drive "
                                 "that turns the mass relative to the shell; V3 has one only about the mast axis (bands on their side), "
                                 "which needs the axial CG at the centre and fights the flight pendulum.")

# =========================================================== 11. BOM
BOM = [
 (f"CubeMars {PICK[0]} band hub motor", 2, MOTORS[PICK[0]]["usd"], MOTORS[PICK[0]]["src"]),
 (f"{PICK[2]} FOC driver (ABI encoder input)", 2, ESCS[PICK[2]]["usd"], ESCS[PICK[2]]["src"]),
 ("Feetech STS3215 12 V (yaw, hip, knee x 4 + 2 slide)", 14, 22.0, SRC["STS3215"]),
 ("Feetech STS3032 (K2-K4 x 4 arms)", 12, 41.66, SRC["STS3032"]),
 ("Feetech SCS0009 (6 lock pins, 4 yaw/pitch bolts)", 10, 9.0, SRC["SCS0009"]),
 (f"main pack: {PICK[1]}", 1, PACKS[PICK[1]]["usd"], PACKS[PICK[1]]["src"] + "; price [search/guessed]"),
 ("2S 300 mAh rotor pack", 2, 8.0, "[guessed]"),
 ("ESP32-C3 module + bus adapter + buck (rotor boards)", 2, 15.0, "[guessed]"),
 ("12 V to 6 V 5 A buck module (turrets)", 4, 3.0, "[guessed]"),
 ("pogo pin block 8 pins (2 A class) + target pads", 4, 8.0, "[guessed; rating search]"),
 ("BMS / power distribution / XT60s", 1, 25.0, "[guessed]"),
 ("flight controller + IMU + compute + eye camera", 1, 90.0, "[guessed]"),
 ("mast hub bearings 68xx", 4, 5.0, "[guessed]"),
 ("turret bearings 6806 class, 2 per turret", 8, 4.0, "[guessed]"),
 ("needle thrust bearing AXK3047 + washers", 4, 4.0, "[guessed]"),
 ("flanged bronze bushes assortment", 2, 12.0, "[guessed]"),
 ("hardened dowels 3 and 4 mm assortment", 1, 15.0, "[guessed]"),
 ("M3 pushrods + ball links", 4, 3.0, "[guessed]"),
 ("pultruded carbon strip 1 x 10 mm, 1 m", 2, 8.0, "[guessed]"),
 ("MGN7 rail + carriage + GT2 belt (2-axis slide)", 2, 14.0, "[guessed]"),
 ("ball plungers M5/M3 + Belleville discs (detents)", 1, 35.0, "[guessed]"),
 ("steel taper pins, inserts, M3 set screws", 1, 20.0, "[guessed]"),
 ("IR reflective sensors (index) x 4", 1, 6.0, "[guessed]"),
 ("rubber foot pad", 1, 5.0, "[guessed]"),
 ("wire, connectors, screws, heat-set inserts", 1, 40.0, "[guessed]"),
 ("PETG + nylon filament ~2.5 kg", 1, 60.0, "[guessed]"),
]
bom = sum(q * u for _, q, u, _ in BOM)
n_act = 4 * 6 + 2 + 6 + 4 + 2
out["C4_bom"] = dict(items=[dict(item=i, qty=q, usd=u, tag=t) for i, q, u, t in BOM], bom_usd=round(bom), actuators=n_act,
                     oversize=[], note="bands split into 4 printed quarters (chord 212 mm, fits a 256 mm bed); the carbon ties carry the CF, "
                                       "the ring only sees its own hoop stress, so the quarter joints are lightly loaded",
                     non_shelf=[], tight_fit=[])

# =========================================================== 12. full cycle
CYCLE = [
 ("ball (rest or rolled)", "none powered; detents + clasp hooks; 6 lock pins in", "0", "clasp hook not seated -> skin step > 1 mm; check K4 angle and a hall in the slot"),
 ("unclasp + extend to flight pose", "K4 unhooks; hip pitch out to 0 deg; band L turret yaw 180 -> 0 with the arm radial (a roll about its own span); K1-K4 straight onto back stops; yaw to the pitch index, bolt in. Bands locked, pogo powers 12 servos per band", "3-4 s [guessed]",
  "arm sweeps the slot wall on the flip if the hip is not radial first -> sequence interlock on hip angle; bolt misses the index -> retry, read bolt servo position"),
 ("unlock", "3 SCS0009 taper pins out per band; pogo contacts lift with the pin carrier; band boards switch to the rotor packs", "0.5 s",
  "pin stuck (side load from a leg) -> retract only with all feet unloaded; pin position feedback"),
 ("spin up and fly", f"2 {PICK[0]} + {PICK[2]}, FOC sensorless at speed, IR quadrature ring (ABI) for start and index; battery slide trims CG and steers; yaw by differential torque", f"spool 3 s; hover {t_hover:.1f} min",
  f"winding heat ({P_cu:.0f} W copper per motor, {dT_adiab:.0f} K adiabatic per hover; the RO80 would be {drive_tab[list(drive_tab)[0]]['P_cu_W_per_motor']} W); 12S end-of-pack voltage vs rpm; 1P from pitch mismatch {P1:.2f} N m"),
 ("spin down, index, lock", "ODrive regen brake to < 30 rpm, index by IR ring + Halls, taper pins in, pogo makes contact", f"brake {t_brake:.1f} s + index 1-3 s",
  "rotor stops off index -> ODrive position mode creeps to the index; pin catch only < 38-76 rpm [repo]"),
 ("land", "touch down on the FIXED bottom foot pad with the rotors still turning (centrifugal stiff blades), then spin down", "1-2 s",
  f"tilt > {topple_pad:.0f} deg on the pad or blade strike at {tip_strike:.0f} deg tilt; hard drop {F_drop/1e3:.1f} kN through the pad and mast"),
 ("set legs down / stand up", "bolts out; yaw to stance; hip down; knee via pushrod; feet touch; lift the body off the pad", "3 s",
  "one foot high (4 feet indeterminate) -> read servo currents and level by the knees"),
 ("stand and walk", "crawl, duty 0.85, sway by the turrets; distal knuckles on stops", "continuous",
  "servo heat at knee in long walks; foot slip; locks carry the leg yaw torque"),
 ("fold up and clasp", "legs up, band L turret flips 180 deg at hip radial, hip to stow, K1-K4 curl 17 deg each into detents, K4 hooks the lip", "4-5 s",
  "arm-to-slot misalignment (band at park within the index window) -> lock pins in first"),
 ("roll", "battery slide only", "-", "rocks (lean only); no continuous roll (section 10)"),
]
out["cycle"] = [dict(step=a, actuators=b, time=c, failure=d) for a, b, c, d in CYCLE]

# =========================================================== 13. criteria re-score (rules copied from ../scoring.py)
def c1_score(t, qr):
    s = 10 * clamp((t - 1.5) / 2.0)
    return 0.0 if qr > 1.0 else (min(s, 3.0) if qr > 0.9 else s)
qr = Q / MOTORS[PICK[0]]["T_rated"]
C1 = c1_score(t_hover, qr)
if cands:
    C2 = 4 * clamp(marg / 80) + (3 if worst_ratio <= 0.8 else 3 * clamp((1.5 - worst_ratio) / 0.7)) + 3
else:
    C2 = 0.0
C3 = 5 * clamp(auth_c / 0.56) + 0 + (2 if P1 < 0.5 * auth_c else 0) + 1
cost_ded = max(0, math.floor((bom - 1200) / 300)) if bom > 1200 else 0
C4 = max(0, 10 - cost_ded - (1 if n_act > 30 else 0))
fr = [lat / MOT["STS3215"]["stall"], hip / MOT["STS3215"]["stall"], knee / MOT["STS3215"]["stall"]]
C5 = 10 - sum(1 for x in fr if 0.6 <= x <= 1.0) - 2 * sum(1 for x in fr if x > 1.0) - max(0, math.floor((g_out - 500) / 500))
C6 = 10 - (1 if F_root > 2000 else 0) - (2 if max(lug_root, lug_k1) > 39 else 0)
C7 = 10
C8 = 5 + 5 * clamp(0.0 / 5)
WTS = dict(C1=0.18, C2=0.18, C3=0.11, C4=0.15, C5=0.12, C6=0.12, C7=0.09, C8=0.05)
sc = dict(C1=C1, C2=C2, C3=C3, C4=C4, C5=C5, C6=C6, C7=C7, C8=C8)
out["scores"] = dict(scores={k: r3(v, 2) for k, v in sc.items()}, weighted_total=r3(sum(WTS[k] * sc[k] for k in WTS), 2),
                     rough=dict(C1=4.04, C2=6.64, C3=3.31, C4=5, C5=8, C6=8, C7=10, C8=6.15, total=6.16),
                     notes="C1 uses the picked motor's rated (continuous) torque as the limit; C6 counts landing on the pad (no gear load in a normal landing); "
                           "C8 scores 0 slope for continuous rolling (lean only)")

if __name__ == "__main__":
    with open(os.path.join(HERE, "refine_out.json"), "w") as f:
        json.dump(out, f, indent=1, default=lambda o: float(o) if isinstance(o, (np.floating,)) else str(o))
    def show(k, v, ind=0):
        p = "  " * ind
        if isinstance(v, dict):
            print(f"{p}{k}:")
            for kk, vv in v.items():
                show(kk, vv, ind + 1)
        elif isinstance(v, list) and v and isinstance(v[0], dict):
            print(f"{p}{k}:")
            for x in v:
                print(f"{p}  - " + "; ".join(f"{a}: {b}" for a, b in x.items()))
        else:
            print(f"{p}{k}: {v}")
    for k, v in out.items():
        print("==", k); show(k, v, 1)
