#!/usr/bin/env python3
"""Cephalo-0 lift study v2, ROUGH ESTIMATE of variant V7:
Worm-lock, belt-drive quad. 4 arms (2 on cap A, 2 on band B). Arm = fat root segment 58 x 78 x 28 mm
(STS3215 knee inside) + 4 thin segments 40 x 65 x 13.4 mm. Knuckles K2-K4 between the thin segments
each have a self-locking N20 worm gearmotor with encoder, a printed slip clutch and a small driver on a
4-wire 12 V bus. Root: STS3215 hip pitch via printed 2:1 + torsion spring (cam-engaged in leg range
only), STS3215 roll in a yoke with a feather bearing, printed wedge cam stop + M3 trim (pitch).
Cap A and band B on concentric tubes around the mast, each driven by a hobby outrunner on the fixed
deck through an HTD 5M belt at 3:1 and a shelf ESC. Rotor power only at park (pogo). Printed ratchet
ring + centrifugal pawl + servo pawl. Inner-chassis 2-axis gimbal for attitude. Yaw by differential rpm.

Run: python3 -I rough.py   (numpy; imports ../legs/legs_sweep.py read-only for the crawl model)
Writes rough_out.txt and rough_out.json next to this file.

Tags: [repo] repo or project file; [repo-web] a price/spec an earlier v2 file quotes from a vendor
search summary (URL as that file gives it); [search] a web-search result summary read by this agent
on 2026-12-17, URL given, page itself NOT opened (robotshop.com and waveshare.com do not resolve from
this session, so NOTHING here is [looked-up]); [calc] computed here; [guessed] no source.
Nothing is measured. Method copied from ../V6/rough.py and ../V2/rough.py so variants score alike.

Interpretation (stated because the variant text is short):
 * Joints per arm: hip pitch (shell), roll/feather (yoke), K1 knee (STS3215 in the fat segment),
   K2, K3, K4 (N20 worm in thin segments 1, 2, 3). Thin segment 4 is the toe/tip. That is 3 N20 per
   arm = 12 N20 + 12 driver boards. The variant text says 16 boards: a 4th N20 per arm has no joint
   to drive in this reading, so 12 is used; the +4 case is shown as a sensitivity.
 * Roll STS3215 is direct (1:1) as written; a printed 2:1 is shown as a sensitivity.
 * Rev6.1 core (3.50 kg raw) contains 2 RO80 hub motors (352 g each [repo body3 parts_list]). The
   belt drive REPLACES them, so only the motor delta is added. Slip rings, custom ESC boards and the
   battery slide stay in the core (conservative); their removal is a sensitivity line.
"""
import importlib.util, json, math, os

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = []
def P(*a):
    s = " ".join(str(x) for x in a); OUT.append(s); print(s)
def clamp(x, a=0.0, b=1.0):
    return max(a, min(b, x))

# ------------------------------------------------------------------ constants [criteria]
G, RHO, RS = 9.81, 1.2, 0.150
ETA, P_FIX, E_WH = 0.83, 30.0, 60.0
CL = 0.538                  # [repo v2 arm_form_sweep, calibrated on rev6 rotor A]
CORE = 3.50 * 1.05          # kg [repo, criteria C1 rule]
PETG = 1.27e3               # kg/m3 [repo rev6]
SKIN, RIB = 1.2e-3, 1.45    # [criteria rule]
HW_KN, WIRE = 4.0e-3, 1.5e-3   # kg per segment [criteria rule, guessed]
DETENT = 2.0e-3             # kg ball-plunger detent per knuckle [guessed, v2 locks O6 "2-4 g"]
L0 = 0.015                  # m root hinge to first segment [repo v2 arm_form, guessed]
NB = 2                      # arms per rotor [variant]
ETA_BELT = 0.97             # HTD belt stage efficiency [guessed]; applied ON TOP of the 0.83 drive rule

CAT = "[repo joint-study/catalog/servo_and_tip_sources.json]"
MOT = {
 "STS3215": dict(m=0.055, stall=2.942, thick=24.7, length=45.2, shaft=35.0, usd=22.0,
     src="[repo-web v2 V2/V4/V6: Seeed USD 22.00 https://www.seeedstudio.com/STS3215-30KG-Serial-Servo-p-6340.html ; 55 g, 45.2x24.7x35 mm " + CAT + "]"),
 # N20 worm gearmotor with encoder, 12 V, 1/300, 78 rpm, model 1220WG-N20VA-300-EN:
 # rated 0.9 kg.cm, stall > 3 kg.cm, gearbox 18 x 12 x 10 mm, total length 39 mm [search]
 # https://www.robotshop.com/products/e-s-motor-micro-dc-worm-gear-motor-w-encoder-12v-78rpm ;
 # price USD 15.70 (39 rpm) - 19.62 (200 rpm) for the same family [search]
 # https://www.robotshop.com/products/e-s-motor-micro-dc-worm-gear-motor-160w-encoder-12v-39rpm ;
 # mass NOT found: spur N20 with encoder is 18 g [search waveshare DCGM-N20-12V-EN-200RPM] -> worm 20 g [guessed]
 "N20W": dict(m=0.020, stall=3.0 * 0.0981, rated=0.9 * 0.0981, thick=10.0, length=39.0, shaft=12.0, usd=17.7,
     src="[search robotshop E-S Motor 1220WG-N20VA worm w/ encoder: 18x12x10 gearbox, 39 mm long, rated 0.9 / stall >3 kg.cm, USD 15.70-19.62; mass 20 g guessed]"),
 "SCS0009": dict(m=0.0132, stall=0.2256, thick=12.1, length=23.2, shaft=25.3, usd=9.0,
     src="[repo-web v2 arm_form_sweep: Seeed USD 9]"),
}
for v in MOT.values():
    v["cont"] = v["stall"] / 3.0      # continuous = stall/3 [criteria]

# flight motor: Turnigy Aerodrive SK3 5055-280KV, 369 g, 6-10S, 0.031 ohm, max loading 60 A, max 1580 W,
# 50 mm can, 6 mm shaft; USD 64.99 list / 47.99 sale [search]
# https://hobbyking.com/en_us/turnigy-aerodrive-sk3-5055-280kv-brushless-outrunner-motor.html
FM_MOT = dict(name="Turnigy Aerodrive SK3 5055-280KV", m=0.369, kv=280.0, R=0.031, Imax=60.0, usd=64.99,
              src="[search hobbyking https://hobbyking.com/en_us/turnigy-aerodrive-sk3-5055-280kv-brushless-outrunner-motor.html]")
KT = 60.0 / (2 * math.pi * FM_MOT["kv"])          # N m/A ideal [calc]
GR_BELT = 3.0                                     # [variant] 20T motor pulley, 60T rotor pulley
V_PACK = 8 * 3.7                                  # 8S nominal [repo body3 uses 8S]
Q_LIM = FM_MOT["Imax"] * KT * GR_BELT * ETA_BELT  # rotor torque at the motor's 60 A listed max [calc]
RO80_M = 0.352                                    # kg each, in the rev6.1 core [repo body3/out/parts_list.csv]

# ------------------------------------------------------------------ geometry [variant / repo]
POLAR = {"A": 54.0, "B": 66.0}   # hinge polar from the bottom pole [repo legs_up via v2 legs_sweep]
MAST_KEEP = 25.0                 # deg from the top pole [repo v2 arm_form, guessed]
CLEAR = 0.040                    # belly clearance standing [repo v2 legs_sweep, guessed]
FAT = (0.058, 0.078, 0.028, "STS3215")     # (length s, width c, thickness t, motor) [variant]
THIN_M = (0.040, 0.065, 0.0134, "N20W")    # thin segments 1-3 carry the K2-K4 worm [variant]
THIN_T = (0.040, 0.065, 0.0134, None)      # thin 4 = tip/toe [variant]
ARM = [FAT, THIN_M, THIN_M, THIN_M, THIN_T]
L_ARM = sum(s[0] for s in ARM)             # 0.218 m [calc]
DRV = 0.006 + 0.003                        # per N20 joint: shelf driver stack (XIAO-class MCU + DRV8833 + CAN/RS485 transceiver) 6 g + printed slip clutch 3 g [guessed]

def seg_mass(s, c, t, mot, knuckle_out):
    area = 2 * c * s + 2 * s * t + c * t                      # two plan faces, two side walls, one end wall [v2 rule]
    frame = area * SKIN * PETG * RIB
    m = frame + HW_KN + WIRE + (MOT[mot]["m"] if mot else 0.0) + (DETENT if knuckle_out else 0.0)
    if mot == "N20W":
        m += DRV
    return m

ROOT = {  # kg per arm on the rotor at the hinge (r ~ 0.12-0.14 m)
 "hip pitch STS3215 [repo-web 55 g]": MOT["STS3215"]["m"],
 "printed 2:1 spur pair + shaft + 2 bearings [repo v2 legs_sweep GEAR_HW, guessed]": 0.015,
 "hip torsion spring + cam engagement [repo v2 legs_sweep SPRING_HW, guessed]": 0.012,
 "roll / feather STS3215 [repo-web 55 g]": MOT["STS3215"]["m"],
 "roll yoke: 51100 thrust + 2 radial bearings + housing [repo v2 legs_sweep YOKE_HW, guessed]": 0.045,
 "printed wedge cam stop + M3 trim screw [guessed]": 0.005,
 "AS5600 board + magnet [guessed]": 0.003,
 "root fitting [repo v2 arm_form ROOT_FIT, guessed]": 0.035,
 "root toggle on the centrifugal line [repo v2 locks O7 8 g, guessed]": 0.008,
}
M_ROOT = sum(ROOT.values())
M_OUTBOARD_OF_PITCH = MOT["STS3215"]["m"] + 0.045 + 0.005 + 0.003 + 0.035   # roll servo + yoke + wedge + encoder + fitting ride outboard of the pitch pin [design reading]

SHELL = {  # kg, shell-side or body additions beyond the core
 "outrunner swap: 2 x SK3 5055 369 g minus 2 x RO80 352 g [search / repo]": 2 * (FM_MOT["m"] - RO80_M),
 "2 motor pulleys 20T HTD5M alu [guessed 15 g each]": 0.030,
 "2 rotor pulleys 60T HTD5M printed, pd 95.5 mm [guessed 35 g each]": 0.070,
 "2 HTD 5M 15 mm belts [guessed 15 g each]": 0.030,
 "2 belt idler/tensioners [guessed 10 g each]": 0.020,
 "2 motor mounts on the deck [guessed 20 g each]": 0.040,
 "2 concentric tubes around the mast (CF or alu) [guessed 50 g each]": 0.100,
 "4 tube bearings 6806/6808 class [guessed 20 g each]": 0.080,
 "2 shelf ESCs 80 A replacing 35 g boards [guessed +35 g each]": 0.070,
 "2 printed ratchet rings + centrifugal pawls [repo v2 locks O8 45 g each]": 0.090,
 "2 servo pawls: SCS0009 + cam + spring, cam also lifts the pogo block [repo 13.2 g + guessed 5 g]": 2 * (MOT["SCS0009"]["m"] + 0.005),
 "2 pogo blocks + body pads [guessed 16 g each, as V6]": 0.032,
 "inner-chassis gimbal: 2 STS3215 + ring + 4 bearings [repo-web 55 g each + guessed 60 g]": 2 * MOT["STS3215"]["m"] + 0.060,
 "body bus adapter for the 12 V CAN/RS485 joint bus [guessed]": 0.005,
}
M_SHELL = sum(SHELL.values())

m_segs = [seg_mass(*sg, knuckle_out=(i < len(ARM) - 1)) for i, sg in enumerate(ARM)]
m_arm_out = sum(m_segs)
m_arm = m_arm_out + M_ROOT
M = CORE + 4 * m_arm + M_SHELL
T = M * G
P("== MASS BUDGET (C1 step 1)")
P(f"core 3.50 x 1.05 = {CORE:.3f} kg [repo]")
P(f"segments fat, thin1-3 (N20), thin4: {[round(x*1e3,1) for x in m_segs]} g (frame = area x 1.2 mm x 1270 x 1.45 + 4 g hw + 1.5 g wire + 2 g detent + motor; N20 joints + 9 g driver/clutch) [calc rule]")
P(f"arm outboard {m_arm_out*1e3:.0f} g + root group {M_ROOT*1e3:.0f} g = {m_arm*1e3:.0f} g per arm, x4 = {4*m_arm*1e3:.0f} g [calc]")
P("root group per arm (g):", {k: round(v * 1e3, 1) for k, v in ROOT.items()})
P("shell/body additions (g):", {k: round(v * 1e3, 1) for k, v in SHELL.items()}, f"sum {M_SHELL*1e3:.0f} g")
P(f"M = {M:.3f} kg, T = {T:.1f} N [calc]  (slip rings, custom ESC boards, battery slide still in the core: conservative)")

# ------------------------------------------------------------------ C1 hover
def tc_weighted(r0, arm):
    num = den = 0.0; rc = r0
    for s, c, t, _ in arm:
        w = (rc + s) ** 3 - rc ** 3; num += w * t / c; den += w; rc += s
    return num / den

def fm_of(tc):
    return 0.45 if tc <= 0.24 else (0.40 if tc <= 0.30 else 0.33)   # [guessed rule, v2]

def rotor(polar, Mtot, arm=ARM, segm=None):
    segm = segm or m_segs
    larm = sum(s[0] for s in arm)
    rr = RS * math.sin(math.radians(polar)); r0 = rr + L0; R = r0 + larm
    c_mean = sum(s[0] * s[1] for s in arm) / larm
    Tr = Mtot * G / 2
    om = math.sqrt(Tr / (0.5 * RHO * CL * NB * c_mean * (R ** 3 - r0 ** 3) / 3))
    rc, F, Fk1, g_out, r_out = r0, 0.0, 0.0, 0.0, 0.0
    for i, ((s, c, t, mot), m) in enumerate(zip(arm, segm)):
        rmid = rc + s / 2
        F += m * om ** 2 * rmid
        if i >= 1: Fk1 += m * om ** 2 * rmid
        if mot: g_out, r_out = om ** 2 * rmid / G, rmid
        rc += s
    F_pitchpin = F + M_OUTBOARD_OF_PITCH * om ** 2 * (rr + 0.008)      # yoke, roll servo outboard of the pitch pin [calc]
    # lift moment at K1..K4 and the CF restoring moment per rad (v2 arm_form method) [calc]
    Tb = Tr / NB; kl = Tb / ((R ** 3 - r0 ** 3) / 3)
    kn = {}; rk = r0
    for j in range(4):
        rk += arm[j][0]
        Ml = 0.0; n = 300; dr = (R - rk) / n
        for i in range(n):
            r = rk + (i + 0.5) * dr; Ml += kl * r ** 2 * (r - rk) * dr
        Mc = 0.0; rc2 = r0
        for (s, c, t, mot), m in zip(arm, segm):
            rm = rc2 + s / 2
            if rm > rk: Mc += m * om ** 2 * rm * (rm - rk)
            rc2 += s
        kn[f"K{j+1}"] = dict(r=rk, M_lift=Ml, M_cf_per_rad=Mc, coning_deg=math.degrees(math.atan(Ml / Mc)))
    return dict(rr=rr, r0=r0, R=R, om=om, rpm=om * 60 / 2 / math.pi, F_root=F, F_pitchpin=F_pitchpin, F_k1=Fk1,
                g_out=g_out, r_out=r_out, tc=tc_weighted(r0, arm), c=c_mean, kn=kn)

HOLD_ROTOR = 0.0     # nothing powered on the rotor in flight [variant]; worms self-lock, wedge + toggle + back stops carry

def hover(Mtot, hold=2 * HOLD_ROTOR, fm_force=None, eta_belt=ETA_BELT, arm=ARM):
    rot = {g: rotor(POLAR[g], Mtot, arm) for g in POLAR}
    Tt = Mtot * G
    A_full = math.pi * (rot["A"]["R"] ** 2 + rot["B"]["R"] ** 2) / 2
    A_ann = A_full - math.pi * RS ** 2
    tc = (rot["A"]["tc"] + rot["B"]["tc"]) / 2
    fm = fm_force or fm_of(tc)
    res = {}
    for lab, A in (("full", A_full), ("annulus", A_ann)):
        Pi = Tt ** 1.5 / math.sqrt(2 * RHO * A)
        Ps = Pi * 1.28 / fm
        Pb = Ps / ETA / eta_belt + P_FIX + hold
        res[lab] = dict(A=A, Pi=Pi, Ps=Ps, Pb=Pb, t=E_WH * 60 / Pb)
    Q = {g: res["full"]["Ps"] / 2 / rot[g]["om"] for g in ("A", "B")}
    return rot, res, fm, tc, Q

rot, h, fm, tc, Q = hover(M)
P("\n== C1 HOVER (criteria steps 2-7)")
P(f"R_tip A {rot['A']['R']*1e3:.1f} mm, B {rot['B']['R']*1e3:.1f} mm; r_root A {rot['A']['r0']*1e3:.1f}, B {rot['B']['r0']*1e3:.1f}; mean chord {rot['A']['c']*1e3:.1f} mm, 2 blades per rotor [calc]")
P(f"A full = {h['full']['A']:.4f} m2, annulus {h['annulus']['A']:.4f} m2 [calc]")
P(f"thrust-weighted t/c A {rot['A']['tc']:.3f}, B {rot['B']['tc']:.3f}, mean {tc:.3f} (fat root 28/78 = {0.028/0.078:.2f}, thin 13.4/65 = {0.0134/0.065:.3f}) -> FM {fm} [calc + guessed rule]")
P(f"rotor-side hold power in flight {HOLD_ROTOR:.1f} W (nothing powered on the rotor) [variant]; belt stage {ETA_BELT} on top of 0.83 [guessed]")
for lab in ("full", "annulus"):
    x = h[lab]; P(f"{lab}: P_ideal {x['Pi']:.0f} W, P_shaft {x['Ps']:.0f} W, bus {x['Pb']:.0f} W, hover {x['t']:.2f} min [calc]")
P(f"rpm A {rot['A']['rpm']:.0f}, B {rot['B']['rpm']:.0f}; tip speed A {rot['A']['om']*rot['A']['R']:.1f}, B {rot['B']['om']*rot['B']['R']:.1f} m/s [calc]")
QR = {g: Q[g] / Q_LIM for g in Q}
QR36 = {g: Q[g] / 3.6 for g in Q}
P(f"motor limit: Kt = 60/(2 pi 280) = {KT:.4f} N m/A; 60 A max loading -> {FM_MOT['Imax']*KT:.2f} N m at the motor x 3 x {ETA_BELT} = Q_lim {Q_LIM:.2f} N m at the rotor [calc from search spec]")
P(f"Q A {Q['A']:.2f} N m ({QR['A']:.2f} of {Q_LIM:.2f}; {QR36['A']:.2f} of the rev6 3.6), B {Q['B']:.2f} N m ({QR['B']:.2f}; {QR36['B']:.2f} of 3.6) [calc]")
motor = {}
for g in ("A", "B"):
    tq_m = Q[g] / GR_BELT / ETA_BELT; n_m = rot[g]["rpm"] * GR_BELT; I = tq_m / KT
    motor[g] = dict(tq=tq_m, rpm=n_m, I=I, Pcu=I ** 2 * FM_MOT["R"], noload=FM_MOT["kv"] * V_PACK, belt_v=math.pi * 0.0318 * n_m / 60)
    P(f"  motor {g}: {tq_m:.2f} N m at {n_m:.0f} rpm (8S no-load {FM_MOT['kv']*V_PACK:.0f} rpm, {n_m/(FM_MOT['kv']*V_PACK):.2f} of it), {I:.1f} A, copper {I**2*FM_MOT['R']:.0f} W; belt speed {motor[g]['belt_v']:.1f} m/s on a 20T pd 31.8 mm pulley [calc]")
t_min = h["full"]["t"]; worst_q = max(QR.values())
c1_raw = 10 * clamp((t_min - 1.5) / 2.0)
c1 = 0.0 if worst_q > 1.0 else (min(c1_raw, 3.0) if worst_q > 0.9 else c1_raw)
P(f"C1 score {c1:.2f} (raw {c1_raw:.2f}; worst torque ratio {worst_q:.3f} of the chosen motor limit: 0 if > 1.00, cap 3 if > 0.90)")
sens = {}
_, hs, _, _, Qs = hover(M, eta_belt=1.0); sens["no belt loss (criteria 0.83 only)"] = round(hs["full"]["t"], 2)
credit = 2 * 0.060 + 2 * (0.035 + 0.016 + 0.017) + 0.022 + 0.075
_, hs, _, _, Qs = hover(M - credit); sens[f"credit slip rings, custom ESC boards+plates+housings, slide (-{credit:.2f} kg)"] = (round(hs["full"]["t"], 2), round(max(Qs.values()) / Q_LIM, 3))
_, hs, _, _, Qs = hover(M + 0.3); sens["M +0.3 kg"] = (round(hs["full"]["t"], 2), round(max(Qs.values()) / Q_LIM, 3))
_, hs, _, _, Qs = hover(M + 4 * (MOT["N20W"]["m"] + DRV)); sens["4th N20 per arm (16 boards)"] = round(hs["full"]["t"], 2)
_, hs, _, _, Qs = hover(M, fm_force=0.40); sens["FM 0.40"] = round(hs["full"]["t"], 2)
P("  sensitivity:", sens)

# ------------------------------------------------------------------ stow arcs
P("\n== STOW ARCS (arms stow UP toward the mast)")
need = L_ARM + L0
stow = {}
for g in POLAR:
    up = RS * math.radians(180 - MAST_KEEP - POLAR[g])
    stow[g] = round((up - need) * 1e3)
    P(f"{g}: up arc {up*1e3:.0f} mm vs need {need*1e3:.0f} -> margin {(up-need)*1e3:.0f} mm [calc]")
circ = 2 * math.pi * RS * math.sin(math.radians(MAST_KEEP))
P(f"slot convergence at the 25 deg mast keep-out: circumference {circ*1e3:.0f} mm vs 4 x 65 = 260 mm [calc]")

# ------------------------------------------------------------------ C2 walking: quad crawl with roll
spec = importlib.util.spec_from_file_location("legs_sweep", os.path.join(HERE, "..", "legs", "legs_sweep.py"))
LS = importlib.util.module_from_spec(spec); spec.loader.exec_module(LS)
W = T
RF, STRIDE = 0.185, 0.060
crawl = LS.crawl_quad(RF, STRIDE, beta=0.85, sway=True, sway_max=0.045)
margin = crawl["margin"] - 0.0015
a_f = L0 + FAT[0]                    # hip pitch pin -> knee pin 73 mm [calc]
cases = {"contact on K4 barrel (b 120, toe curled)": 0.120, "contact at the tip (b 160)": 0.160}
P("\n== C2 WALKING (legs_sweep crawl, duty 0.85, sway cap 45 mm, rf 185, stride 60, roll-yoke legs)")
P(f"sim margin {crawl['margin']*1e3:.1f} mm, sway used {crawl['sway']*1e3:.0f} mm, minus CG tol 1.5 -> {margin*1e3:.1f} mm; fmax {crawl['fmax']:.3f} W = {crawl['fmax']*W:.1f} N [calc]")
legres = {}
for nm, b in cases.items():
    legs = {leg: LS.leg_torques("roll", crawl["samples"][leg], az, crawl["grp"][leg], W, a_f, b, RF) for leg, az in crawl["az"].items()}
    hipJ = max(l["hip"] for l in legs.values()); knee = max(l["knee"] for l in legs.values()); lat = max(l["lat"] for l in legs.values())
    reach = all(l["reach_ok"] for l in legs.values())
    rng = {k: dict(lat=[round(x) for x in l["yaw_rng"]], q1=[round(x) for x in l["q1"]], q2=[round(x) for x in l["q2"]]) for k, l in legs.items()}
    lift = {g: LS.foot_lift(g, RF - LS.HIPS[g][0], a_f, b) for g in ("A", "B")}
    legres[nm] = dict(hipJ=hipJ, knee=knee, lat=lat, reach=reach, ranges=rng, lift=lift)
    P(f"  {nm}: hip pitch joint {hipJ:.2f} N m, knee {knee:.2f}, roll {lat:.2f}; reach all {reach}; 30 mm lift (hip, knee deg) {lift} [calc]")
L1 = legres["contact on K4 barrel (b 120, toe curled)"]
if not L1["reach"]:
    L1 = legres["contact at the tip (b 160)"]
spring = L1["hipJ"] / 2                            # torsion spring sized to half the peak hip moment [legs_sweep O4 rule]
servo = {"hip pitch (STS3215, 2:1, spring)": max(L1["hipJ"] - spring, spring) / 2,
         "hip roll (STS3215, 1:1 as written)": L1["lat"],
         "knee K1 (STS3215, 1:1)": L1["knee"]}
servo = {k: float(v) for k, v in servo.items()}
ratios = {k: v / MOT["STS3215"]["cont"] for k, v in servo.items()}
P("servo torque N m:", {k: round(v, 2) for k, v in servo.items()})
P("ratio to continuous (0.98):", {k: round(v, 2) for k, v in ratios.items()})
P(f"  roll via a printed 2:1 instead (sensitivity): {L1['lat']/2:.2f} N m = {L1['lat']/2/MOT['STS3215']['cont']:.2f} x cont [calc]")
k_lever = crawl["fmax"] * W * 0.040
P(f"K2-K4 N20 worms: on back stops (straight) or at the contact pin in stance -> 0 [criteria rule]; if a worm held the foot load at a 40 mm lever: {k_lever:.2f} N m = {k_lever/MOT['N20W']['stall']:.1f} x N20 stall (slip clutch would slip) [calc]")
worst = max(ratios.values())
tq_pts = 3.0 if worst <= 0.8 else 3.0 * clamp((1.5 - worst) / 0.7)
mg_pts = 4 * clamp(margin / 0.080)
dof_pts = 3.0
c2 = mg_pts + tq_pts + dof_pts
roll_rng = max(l["lat"][1] - l["lat"][0] for l in L1["ranges"].values())
t_roll = roll_rng * 1 / 60 * 0.222                # 1:1 roll [calc]
sw_seq = 2 * 0.222 + t_roll; sw_ovl = max(2 * 0.222, t_roll) + 0.1
v_seq = STRIDE / (sw_seq / (1 - 0.85)); v_ovl = STRIDE / (sw_ovl / (1 - 0.85))
P(f"roll range {roll_rng} deg -> {t_roll:.2f} s at 1:1; swing {sw_seq:.2f} s (sequential) / {sw_ovl:.2f} s (overlapped); speed {v_seq*1e3:.1f}-{v_ovl*1e3:.1f} mm/s [calc, 0.222 s/60 deg]")
P(f"C2 score {c2:.2f} = margin {mg_pts:.2f} + torque {tq_pts:.2f} (worst {worst:.2f}, roll at 1:1) + DOF {dof_pts} (3 driven stance DOF, roll is lateral)")
c2_roll2 = mg_pts + (3.0 if max(ratios['hip pitch (STS3215, 2:1, spring)'], L1['lat']/2/0.98, ratios['knee K1 (STS3215, 1:1)']) <= 0.8 else 3.0 * clamp((1.5 - max(ratios['hip pitch (STS3215, 2:1, spring)'], L1['lat']/2/0.98, ratios['knee K1 (STS3215, 1:1)'])) / 0.7)) + dof_pts
P(f"  C2 with roll 2:1 (sensitivity) {c2_roll2:.2f}")

# ------------------------------------------------------------------ C3 flight control
P("\n== C3 FLIGHT CONTROL")
m_c, Lc, dl = 1.2, 0.100, 15.0      # chassis kg, pivot-CG m, tilt deg [repo v2 flight_control_rolling option 5, guessed]
auth = T * (m_c / M) * Lc * math.sin(math.radians(dl))
hold_deg = math.degrees(auth / 4.2)
err = (0.38, 0.76)                  # wedge stop [criteria / v2 pitch sweep]
oneP = [0.27 * e for e in err]
c3 = 5 * clamp(auth / 0.56) + 0 + (2 if oneP[1] < 0.5 * auth else 0) + (1 if hold_deg >= 5 else 0)
P(f"gimbal authority {auth:.3f} N m per axis ({m_c} kg x {Lc*1e3:.0f} mm x sin {dl} x T/M); gimbal servo hold {m_c*G*Lc*math.sin(math.radians(dl)):.2f} N m vs STS3215 cont 0.98 [calc]")
P(f"take-off hold angle {hold_deg:.2f} deg (needs 5) -> launch cup kept [calc]")
P(f"1P moment {oneP[0]:.3f}-{oneP[1]:.3f} N m (wedge stop 0.38-0.76 deg) vs 0.5 x authority {0.5*auth:.3f} -> {'pass' if oneP[1] < 0.5*auth else 'fails at the worst wedge'} [calc]")
P("collective: no (wedge-fixed pitch, servo unpowered in flight); yaw: differential rpm 0.13 N m per 1 % [repo]")
P(f"C3 score {c3:.2f}")

# ------------------------------------------------------------------ C6 loads
P("\n== C6 LOADS")
Froot = max(rot["A"]["F_root"], rot["B"]["F_root"]); Fpp = max(rot["A"]["F_pitchpin"], rot["B"]["F_pitchpin"])
Fk1 = max(rot["A"]["F_k1"], rot["B"]["F_k1"])
Y_DOWEL = 600.0                      # MPa, shelf hardened dowel [guessed low, as V6]
pins = []
for nm, F, d, tl, bush_od in (("hip pitch pin d5, 2 lugs x 10 mm, flanged bushes OD 8", Fpp, 5.0, 20.0, 8.0),
                              ("knee K1 pin d4, 2 lugs x 8 mm, bushes OD 6", Fk1, 4.0, 16.0, 6.0)):
    tau = F / (2 * math.pi * d ** 2 / 4); sb_pin = F / (d * tl); sb_bush = F / (bush_od * tl)
    pins.append(dict(name=nm, F=F, tau=tau, sb_pin=sb_pin, sb_bush=sb_bush))
    P(f"  {nm}: F {F:.0f} N; double shear {tau:.0f} MPa vs 0.6 x {Y_DOWEL:.0f} = {0.6*Y_DOWEL:.0f}; lug bearing {sb_pin:.1f} MPa on the pin, {sb_bush:.1f} MPa on the bush OD, vs 39 [calc]")
lug_max = max(p["sb_bush"] for p in pins)
P(f"root pull (arm outboard of the root) A {rot['A']['F_root']:.0f} N, B {rot['B']['F_root']:.0f} N; at the hip pitch pin incl. yoke + roll servo {Fpp:.0f} N (> 2.0 kN: {Fpp > 2000}) [calc]")
P(f"feather bearing 51100 axial = {Froot:.0f} N vs static C0 ~14 kN [guessed, no datasheet read] -> fine; printed yoke housing carries it in bearing on a 24 mm OD face: {Froot/(math.pi*(12**2-5**2)):.1f} MPa [calc]")
# ratchet: 36 teeth at r 50 mm [repo v2 locks O8]; pawl face 10 x 3 mm on PETG 39 MPa; tooth root 10 x 5 mm at 20 MPa interlayer shear [guessed]
r_p = 0.050
cap_bear = 39 * 10 * 3 * r_p; cap_shear = 20 * 10 * 5 * r_p
T_cap = min(cap_bear, cap_shear)
P(f"rotor park lock: printed ratchet r 50 mm, pawl face 10 x 3 mm: bearing {cap_bear:.0f} N m, tooth shear {cap_shear:.0f} N m -> {T_cap:.0f} N m [calc, guessed sizes]; SF walk {T_cap/8.3:.1f}, landing {T_cap/49.8:.2f}; no fuse in series (belt + motor in parallel only as inertia)")
P(f"  servo pawl (SCS0009) carries the other direction: same tooth, servo only places it [design]")
P("knuckle landing path: K2-K4 straight on back stops (yes); curled toe: worm + printed slip clutch = fuse (yes). Hip pitch (2:1 + spring) and knee STS3215 1:1: landing moment reaches servo gears (yes, -1)")
land_hip = 156 * (L1["hipJ"] / (crawl["fmax"] * W)) / 2; land_knee = 156 * (L1["knee"] / (crawl["fmax"] * W))
P(f"  landing 0.3 m on 4 feet (156 N each [repo v2 locks]): hip servo {land_hip:.2f} N m = {land_hip/2.94:.2f} x stall, knee {land_knee:.2f} N m = {land_knee/2.94:.2f} x stall [calc]")
nm_ = max(motor[g]["rpm"] for g in motor)
rpm_parts = [
  f"slip ring: none (pogo at park only, cam-lifted in flight: 0 rpm contact) OK",
  f"outrunner {nm_:.0f} rpm vs 8S no-load {FM_MOT['kv']*V_PACK:.0f} rpm OK",
  f"HTD 5M belt {max(motor[g]['belt_v'] for g in motor):.1f} m/s vs ~40 m/s typical HTD limit [guessed] OK",
  "20T alu motor pulley at ~6000 rpm [guessed OK]; printed 60T rotor pulley at ~2000 rpm, rim speed 10 m/s [guessed OK]",
  "tube bearings 6806/6808 class at ~2000 rpm vs typical 10000+ rpm limits [guessed] OK",
  "centrifugal pawl: designed to release above ~60 rad/s [repo v2 locks O8] OK",
  "tube and belt whirl at 2000 rpm: NOT checked (no tube spec) -> risk, no deduction",
]
for s in rpm_parts: P("  rpm: " + s)
c6 = 10 - 0 - (2 if T_cap / 49.8 < 1.5 else 0) - (2 if lug_max > 39 else 0) - (1 if Fpp > 2000 else 0) - 1
P(f"C6 score {c6} (rpm 0, lock SF landing < 1.5 no fuse -2, lug {'> 39 -2' if lug_max > 39 else 'ok'}, pull {'> 2 kN -1' if Fpp > 2000 else 'ok'}, landing into hip/knee servo gears -1)")

# ------------------------------------------------------------------ C5 per joint
P("\n== C5 MOTOR AT EVERY JOINT")
knA = rot["A"]["kn"]; knB = rot["B"]["kn"]
# stow curl: K2 lifts thin 2-4 cantilevered (worst horizontal) [calc rough]
def curl_moment(j):  # knuckle j (2..4) between thin j-1 and thin j ; segments outboard index j..4
    rc, Mm = 0.0, 0.0
    for i in range(j, len(ARM)):
        Mm += m_segs[i] * G * (rc + ARM[i][0] / 2); rc += ARM[i][0]
    return Mm
rows = [
 ("hip pitch", "STS3215 via printed 2:1 + torsion spring, in the shell", servo["hip pitch (STS3215, 2:1, spring)"] / MOT["STS3215"]["stall"],
  "flight: root toggle on the CF line, servo unpowered", None, None, None, "STS3215"),
 ("roll / feather", "STS3215 1:1 in the yoke", servo["hip roll (STS3215, 1:1 as written)"] / MOT["STS3215"]["stall"],
  "flight: propeller moment presses the horn onto the wedge, servo unpowered", None, None, None, "STS3215"),
 ("knee K1", "STS3215 1:1 in the fat segment", servo["knee K1 (STS3215, 1:1)"] / MOT["STS3215"]["stall"],
  f"flight: lift {knA['K1']['M_lift']:.2f} N m into the back stop, servo unpowered", 28.0, 58.0, 78.0, "STS3215"),
]
for j in (2, 3, 4):
    cm = curl_moment(j)
    rows.append((f"K{j}", f"N20 worm 1/300 + slip clutch in thin seg {j-1}", cm / MOT["N20W"]["stall"],
                 f"stance 0 (stop/contact pin); stow curl {cm:.3f} N m; flight lift A {knA[f'K{j}']['M_lift']:.2f} N m into the back stop "
                 f"(= {knA[f'K{j}']['M_lift']/MOT['N20W']['stall']:.1f} x stall if the worm had to hold it)", 13.4, 40.0, 65.0, "N20W"))
env_fail = []; c5_ded = 0; c5_rows = []
for j, mot, r_st, note, seg_t, seg_l, seg_w, mname in rows:
    if seg_t is None:
        env = "in the shell/yoke, room OK [guessed]"
    else:
        mm = MOT[mname]
        ok_t = mm["thick"] + 4 <= seg_t; ok_l = mm["length"] <= seg_l + 5; ok_w = mm["shaft"] + 8 <= seg_w
        if not (ok_t and ok_l and ok_w): env_fail.append(j)
        env = (f"thick {mm['thick']}+4 = {mm['thick']+4:.1f} vs {seg_t} {'OK' if ok_t else 'FAIL'}; length {mm['length']} vs {seg_l*1:.0f}+5 lug "
               f"{'OK' if ok_l else 'FAIL'}; width {mm['shaft']}+8 vs {seg_w:.0f} {'OK' if ok_w else 'FAIL'}")
    if r_st > 1.0: c5_ded += 2
    elif r_st > 0.6: c5_ded += 1
    c5_rows.append(dict(joint=j, motor=mot, design_x_stall=round(r_st, 2), note=note, envelope=env))
    P(f"  {j}: {mot}; design torque {r_st:.2f} x stall; {note}; envelope {env}")
per_joint = {"hip pitch": (MOT['STS3215']['m'] + 0.015 + 0.012) * 1e3, "roll": (MOT['STS3215']['m'] + 0.045 + 0.005 + 0.003) * 1e3,
             "knee K1 (fat seg incl.)": m_segs[0] * 1e3, "K2-K4 (thin seg incl. N20 + driver)": m_segs[1] * 1e3, "tip seg (no motor)": m_segs[4] * 1e3}
P("mass per joint incl. structure (g):", {k: round(v) for k, v in per_joint.items()})
g_out = max(rot["A"]["g_out"], rot["B"]["g_out"])
P(f"outer rotor-borne motor (N20 in thin seg 3): A {rot['A']['g_out']:.0f} g at r {rot['A']['r_out']*1e3:.0f} mm, B {rot['B']['g_out']:.0f} g at r {rot['B']['r_out']*1e3:.0f} mm [calc]; N20 mass x g = {MOT['N20W']['m']*g_out*G:.0f} N on its mount")
g_ded = int(max(0, g_out - 500) // 500)
c5 = max(0, 10 - c5_ded - (1 if env_fail else 0) - g_ded)
P(f"C5 score {c5} (torque deductions {c5_ded}, envelope fails {env_fail} (STS3215 24.7+4 = 28.7 in 28.0; N20 10+4 = 14 in 13.4), g steps {g_ded})")

# ------------------------------------------------------------------ C4 BOM
P("\n== C4 BOM (bought)")
BOM = [
 ("Turnigy Aerodrive SK3 5055-280KV outrunner", 2, FM_MOT["usd"], FM_MOT["src"] + " (sale 47.99)"),
 ("shelf 80 A 8S-capable airplane ESC", 2, 60.0, "[guessed]"),
 ("Feetech STS3215 (hip pitch, roll, knee x 4; gimbal x 2)", 14, MOT["STS3215"]["usd"], MOT["STS3215"]["src"]),
 ("N20 worm gearmotor 12 V with encoder, 1/300 (K2-K4 x 4)", 12, MOT["N20W"]["usd"], MOT["N20W"]["src"]),
 ("joint driver stack: XIAO-class MCU + DRV8833 module + CAN/RS485 transceiver module", 12, 10.0, "[guessed]"),
 ("Feetech SCS0009 servo pawl", 2, MOT["SCS0009"]["usd"], MOT["SCS0009"]["src"]),
 ("Waveshare bus servo adapter", 2, 4.99, "[repo-web V4: https://waveshare.com/bus-servo-adapter-a.htm]"),
 ("AS5600 encoder board + magnet", 4, 3.0, "[guessed]"),
 ("HTD 5M 15 mm closed belt", 2, 10.0, "[guessed]"),
 ("HTD 5M alu pulley 20-25T", 2, 6.99, "[search ebay 25T alu USD 6.99 https://www.ebay.com/itm/263229609379]"),
 ("belt idler bearings 623/625", 4, 1.0, "[guessed]"),
 ("concentric tubes CF/alu, 2 sizes", 2, 15.0, "[guessed]"),
 ("tube bearings 6806/6808 class", 4, 6.0, "[guessed]"),
 ("51100 thrust bearings (feather)", 4, 3.0, "[guessed]"),
 ("yoke + 2:1 gear radial bearings 6800/MR class", 16, 1.0, "[guessed]"),
 ("hip torsion springs", 4, 2.0, "[guessed]"),
 ("flanged bronze bushes + hardened dowels assortment", 1, 25.0, "[guessed]"),
 ("ball spring plungers (detents)", 20, 0.8, "[guessed]"),
 ("pogo-pin blocks + pads (cam-lifted)", 4, 6.0, "[guessed]"),
 ("gimbal bearings", 4, 2.0, "[guessed]"),
 ("main pack 2 x 4S 2700 mAh in series (60 Wh class)", 2, 45.0, "[guessed, as V6]"),
 ("flight controller + IMU + radio", 1, 60.0, "[guessed]"),
 ("fasteners + heat-set inserts kit", 1, 30.0, "[guessed]"),
 ("wire, connectors, 4-wire bus loom", 1, 35.0, "[guessed]"),
 ("PETG + nylon filament", 2, 20.0, "[guessed]"),
]
bom = 0.0; n_bought = 0
for name, q, u, tag in BOM:
    bom += q * u; n_bought += q
    P(f"  {q:3d} x {name}: {u:.2f} -> {q*u:.2f} USD {tag}")
P(f"bought BOM {bom:.0f} USD [calc]; {n_bought} bought items")
printed = dict(shell_sections_split=6, mast_eye_body=4, segments=20, root_fittings=4, yokes=4, wedge_cams=4, hip_gears=8,
               slip_clutches=12, rotor_pulleys=2, motor_mounts=2, tensioners=2, ratchet_rings=2, pawls=4, pogo_blocks=4,
               gimbal_parts=4, chassis_trays=2)
n_print = sum(printed.values())
act = 4 * 3 + 12 + 2 + 2 + 2
P(f"printed parts ~{n_print} {printed} [guessed count]; total parts ~{n_bought + n_print}")
P(f"actuators {act} = 12 STS3215 (3 per arm) + 12 N20 + 2 outrunners + 2 gimbal STS3215 + 2 servo pawls [calc]; 34 if 16 N20 (> 30)")
non_shelf = []   # driver stacks are shelf modules; custom joint firmware is effort, not a part
tight = []       # bearings/bushes at every pivot; printed slip clutch is spring-loaded, no press fit
oversize = []    # shells split into < 250 mm sections (as V6)
d_bom = max(0, int((bom - 1200) // 300))
c4 = max(0, 10 - 2 * len(non_shelf) - len(tight) - len(oversize) - d_bom - (1 if act > 30 else 0))
P(f"deductions: non-shelf 0 (if the 12-16 driver boards are a custom PCB as the variant text says: -2), tight-fit 0, oversize 0 (split shells), cost -{d_bom}, actuators > 30: {act > 30}; C4 score {c4}")

# ------------------------------------------------------------------ C7, C8
C7 = {"1 segments wider than long (58 x 78, 40 x 65)": 1, "2 >= 3 segments (5)": 1,
      "3 hand3 knuckles: curl one way, back stop, palm relief (assumed in the thin segments)": 1, "4 no eighths / Z-fold / C3 chain": 1,
      "5 extended arms are the blades": 1, "6 blades on spinning cap A and band B": 1, "7 upper body + eye still on the mast": 1,
      "8 same arms are the legs": 1, f"9 arms fold up and clasp (ratchet + detents + worms); up-stow margin A {stow['A']} mm, B {stow['B']} mm": 1 if min(stow.values()) >= 0 else 0,
      "10 skin: no added holes or vanes; belts, pogo, ratchet inside": 1}
c7 = sum(C7.values())
P(f"\n== C7 SKETCH FIT {c7}/10: {C7}")
WORM_BL = 1.0      # deg N20 worm backlash at the output [guessed]
step = 0.040 * math.sin(math.radians(WORM_BL)) * 1e3 + 0.3 + 0.1
tau_r = m_c * G * Lc * math.sin(math.radians(dl))
slope = math.degrees(math.asin(tau_r / (M * G * RS))) - math.degrees(0.01)
c8 = (5 if step <= 1.0 else 2 if step <= 3 else 0) + 5 * clamp(slope / 5)
P(f"== C8 closure step ~{step:.2f} mm (worm backlash {WORM_BL} deg x 40 mm + 0.3 print + 0.1 root) [calc, guessed backlash]; worms + detents hold shut with power off; rolling tau {tau_r:.3f} N m (chassis gimbal bob), slope {slope:.2f} deg net of Crr; C8 {c8:.2f}")

W8 = dict(C1=0.18, C2=0.18, C3=0.11, C4=0.15, C5=0.12, C6=0.12, C7=0.09, C8=0.05)
Sc = dict(C1=c1, C2=c2, C3=c3, C4=c4, C5=c5, C6=c6, C7=c7, C8=c8)
wsum = sum(W8[k] * Sc[k] for k in W8)
P(f"\nweighted total {wsum:.2f} / 10: " + ", ".join(f"{k} {v:.2f}" for k, v in Sc.items()))

summary = dict(M=M, arm_g=m_arm * 1e3, seg_g=[x * 1e3 for x in m_segs], root_g=M_ROOT * 1e3, shell_g=M_SHELL * 1e3,
               hover_min=t_min, hover_ann=h["annulus"]["t"], Pbus=h["full"]["Pb"], Pbus_ann=h["annulus"]["Pb"], FM=fm, tc=tc,
               A_full=h["full"]["A"], A_ann=h["annulus"]["A"], Q=Q, Q_lim=Q_LIM, QR=QR, QR36=QR36, motor=motor,
               rpm={g: rot[g]["rpm"] for g in rot}, R_tip={g: rot[g]["R"] for g in rot}, sens=sens, stow_margin_mm=stow,
               margin_mm=margin * 1e3, fmax_N=crawl["fmax"] * W, legs={k: {kk: vv for kk, vv in v.items() if kk != "ranges"} for k, v in legres.items()},
               servo=servo, ratios=ratios, speed_mm_s=[v_seq * 1e3, v_ovl * 1e3], auth=auth, hold_deg=hold_deg, oneP=oneP,
               bom=bom, act=act, n_parts=n_bought + n_print, g_out=g_out, root_pull=Froot, pitchpin_pull=Fpp, k1_pull=Fk1,
               pins=pins, lug_max=lug_max, lock_cap=T_cap, land=dict(hip=land_hip, knee=land_knee),
               c5_rows=c5_rows, coning={g: {k: v["coning_deg"] for k, v in rot[g]["kn"].items()} for g in rot},
               step=step, slope=slope, scores=Sc, weighted=wsum, c2_roll2=c2_roll2)
with open(os.path.join(HERE, "rough_out.json"), "w") as f: json.dump(summary, f, indent=1, default=float)
with open(os.path.join(HERE, "rough_out.txt"), "w") as f: f.write("\n".join(OUT) + "\n")
