#!/usr/bin/env python3
"""C2-R "Pointer Half-Gauntlet", refined. Deeper calc against K1..K7 (seed.md rules).
Frame: x along index from MCP (+ to tip, fingertip x~94), y toward thumb, z up from back of
hand / finger centreline.  Units mm, g, N, N*m.  Every input tagged calc / looked up: URL / guess.
Changes vs calc/C2: cell in wrist pod; 150:1 HP motor + DRV8833 paralleled at 1.35 A; hinge FREE in
pitch (no lock servo); bought K&S 3/16" hex brass tube as spline; wrap servo at the cup (no Bowden);
4 bigger plate pads; box-section splint; one 2.2 g servo only gates the extend lockout."""
import math
g = 9.81
out = []
def P(*a):
    s = " ".join(str(v) for v in a); print(s); out.append(s)
def lerp(x, pts):
    if x <= pts[0][0]: return pts[0][1]
    if x >= pts[-1][0]: return pts[-1][1]
    for (x0, s0), (x1, s1) in zip(pts, pts[1:]):
        if x0 <= x <= x1: return s0 + (s1 - s0) * (x - x0) / (x1 - x0)
RHO_P = 1.27 * 0.75          # printed PETG g/cm3 (seed: solid x 0.75, guess)
def pr(v_mm3): return v_mm3 / 1000 * RHO_P

# ------------------------------------------------------------ 0 KEY GEOMETRY
Z_BIT = 16.5   # bit axis: finger top 8 + splint wall 2.5 + module floor 1 + half motor height 5 (calc from guesses)
X_TIP_OUT, X_TIP_IN, X_FT = 112, 85, 94
P("== 0 GEOMETRY ==")
P(f"  bit axis z = 8 + 2.5 + 1 + 10/2 = {Z_BIT} mm (calc; Pololu body 10x12 mm, looked up: https://www.pololu.com/product/997/specs)")
P(f"  bit tip stowed x {X_TIP_IN}, extended x {X_TIP_OUT} -> {X_TIP_OUT-X_FT} mm past fingertip (calc, rule <= 20)")

# ------------------------------------------------------------ 1 DRIVE
P("\n== 1 DRIVE: Pololu 150:1 HP 6V (#997) via U3V40F6 + DRV8833 (bridges paralleled) ==")
mot = dict(free=210, I0=0.10, stall_T=2.4 * 0.0981, I_st=1.6)   # looked up: https://www.pololu.com/product/997/specs
kt = mot["stall_T"] / (mot["I_st"] - mot["I0"])                  # N*m/A at output, linear (calc)
R_m = 6.0 / mot["I_st"]                                          # winding R (calc)
R_drv = 0.36 / 2                                                 # DRV8833 HS+LS 360 mOhm, halved in parallel (guess: TI datasheet value to confirm)
R_pogo = 2 * 0.020 + 0.02                                        # 2 pogo contacts 20 mOhm (looked up iface.md Mill-Max) + wiring 20 mOhm (guess)
R_ser = R_drv + R_pogo
def op(T, Vs=6.0):
    I = mot["I0"] + T / kt
    Vm = Vs - I * R_ser
    free = mot["free"] * Vm / 6.0
    stall = mot["stall_T"] * Vm / 6.0
    return I, Vm, free * (1 - T / stall)
I_LIM = 1.35   # DRV8833 chop limit set by sense resistor (design choice)
T_drive = kt * (I_LIM - mot["I0"])
for T in (0.0, 0.05, 0.1, 0.15, T_drive):
    I, Vm, n = op(T)
    P(f"  T {T:.3f} N*m: I {I:.2f} A, motor {Vm:.2f} V, {n:5.0f} rpm (calc, linear T-n)")
I1, _, rpm01 = op(0.1)
P(f"  kt = {kt:.3f} N*m/A at output (calc); current limit {I_LIM} A -> T_drive = {T_drive:.3f} N*m (calc)")
P(f"  compare 298:1 HP (rough C2): 74 rpm at 0.1; 210:1 HPCB #3067 (160 rpm, 2.8 kg*cm, 1.5 A, looked up: https://www.pololu.com/product/3067/specs): "
  f"{160*(1-0.1/(2.8*0.0981)):.0f} rpm at 0.1 (calc, before driver drop) -> fallback if bench stall < 0.2")
P(f"  gearbox: 0.2 N*m = {0.2/mot['stall_T']*100:.0f} % of stall; Pololu FAQ 'do not stall at rated V' and 20-30 % continuous rule "
  f"(looked up: https://www.pololu.com/product/997/faqs) -> only seating bursts <=0.3 s at the limit; running torque M3 into PETG ~0.03-0.06 (guess) = 13-26 %")
# seating spike
J_rot = 1.0e-8                       # rotor inertia kg m2 (guess, drive.md 0.6-1.6e-8)
w_m = mot["free"] * 150.58 * 2 * math.pi / 60
E = 0.5 * J_rot * w_m**2
k_cpl = 0.38                         # TPU torsion buffer N*m/rad (guess: 30 deg at 0.2 N*m)
T_spike_buf = math.sqrt(2 * E * k_cpl)
T_spike_rigid = E / math.radians(5)
P(f"  rotor KE at full speed {E*1e3:.0f} mJ (calc); rigid stop in 5 deg -> +{T_spike_rigid:.2f} N*m spike (calc)")
P(f"  with TPU buffer coupler k {k_cpl} N*m/rad: +{T_spike_buf:.2f} N*m (calc); with soft-finish to 30 % speed: +{T_spike_buf*0.3:.2f} N*m (calc)")
I_cell_max = 6.0 * I_LIM / 0.85 / 3.3
P(f"  cell current at limit, 3.3 V cell, 85 % boost (guess): {I_cell_max:.2f} A vs U3V40F6 4 A input (looked up seed) and BT2.0 30C = 9 A (looked up seed)")
R_lead = 2 * 0.30 * 0.084    # 2 x 300 mm AWG24 (0.084 ohm/m, standard) wrist->plate
P(f"  wrist lead 2x300 mm AWG24: {R_lead:.3f} ohm -> {R_lead*I_cell_max:.2f} V drop at limit (calc); boost input still > 3.0 V at 3.3 V cutoff")
# times
for nm, L, p in (("M3x10 into PETG", 10, 0.5), ("M2x6 into brass insert", 6, 0.4)):
    n_run = op(0.04)[2]
    t = (L / p) / (n_run / 60)
    P(f"  {nm}: {L/p:.0f} turns at {n_run:.0f} rpm (0.04 N*m run torque, guess) = {t:.1f} s + ~0.5 s soft seat (calc)")

# ------------------------------------------------------------ 2 ANCHOR / LOADS
P("\n== 2 LOAD PATHS ==")
A_pad = 30 * 24          # mm2 each, 4 pads (x 30, y 24)
Ly = 55e-3               # pad row centre spacing in y (y +3 and -52), calc from hand top view
Lx = 55e-3               # pad row spacing in x (x -20 and -75)
p0 = 1.5e3               # strap preload on pads (guess)
pair = 2 * A_pad * 1e-6
for lim, lab in ((8e3, "8 kPa continuous"), (16e3, "16 kPa burst")):
    P(f"  twist (roll about x) through the radial MCP-coaxial hinge (pin along y) -> plate couple: T_anchor({lab}) = "
      f"({lim/1e3:.0f}-{p0/1e3:.1f}) kPa x {pair*1e6:.0f} mm2 x {Ly*1e3:.0f} mm = {(lim-p0)*pair*Ly:.3f} N*m (calc)")
T_anchor = (8e3 - p0) * pair * Ly
dp_T = T_drive / Ly / pair
P(f"  pad pressure at T_drive {T_drive:.3f}: {p0/1e3:.1f} + {dp_T/1e3:.1f} = {(p0+dp_T)/1e3:.1f} kPa (calc)")
T_use = min(T_drive, T_anchor)
P(f"  T_usable = min({T_drive:.3f}, {T_anchor:.3f}) = {T_use:.3f} N*m (calc)")
F = 30.0
M_pitch = F * Z_BIT / 1e3
A_tip = 250
P(f"  push 30 N: bit (z {Z_BIT}) -> rod -> collar -> peg -> shuttle -> pawl -> splint -> rigid cup end wall -> fingertip (z 0)")
P(f"   fingertip end wall, contoured TPU, {A_tip} mm2 (guess): {F/A_tip*1e3:.0f} kPa; 67 N peak {67/A_tip*1e3:.0f} kPa (calc) vs 200 design / 615 PPT (seed)")
P(f"   pitch couple 30 N x {Z_BIT} mm = {M_pitch:.2f} N*m; hinge is FREE in pitch, so the finger flexors hold it: "
  f"{M_pitch/0.094:.1f} N at the tip vs 110.7 N index flexion force (looked up via attach.md, Li 2003) = {M_pitch/0.094/110.7*100:.0f} %")
P(f"   (if the hinge were locked as in rough C2, pitch into the pads would add {M_pitch/Lx/pair/1e3:.1f} kPa -> {(p0+dp_T+M_pitch/Lx/pair)/1e3:.1f} kPa, over 8: the reason the lock is dropped)")
d_pin, l_pin = 2.0, 4.0
P(f"   pawl pin 2 mm steel x 4 mm in PETG: bearing {90/(d_pin*l_pin):.1f} MPa at 90 N design push (calc) vs ~50 MPa PETG compressive (guess)")
P(f"   peg 3 mm steel double shear at 90 N: {90/(2*math.pi*1.5**2):.1f} MPa (calc)")
mu_w = 0.1; r_w = 3.0
P(f"   collar thrust washer PTFE/steel mu {mu_w} (guess), r {r_w} mm: drag {mu_w*F*r_w/1e3:.3f} N*m at 30 N = {mu_w*F*r_w/1e3/T_drive*100:.0f} % of T_drive (calc)")
# brass tube torsion
s_tube, t_tube = 4.76, 0.36     # 3/16" hex, 0.014" wall
A_m = 0.866 * (s_tube - t_tube)**2
tau = 0.3e3 / (2 * A_m * t_tube)
P(f"  K&S 3/16 in hex brass tube, 0.014 in wall: ID {s_tube-2*t_tube:.2f} mm across flats vs H4 4.00 (calc) -> "
  f"tau {tau:.0f} MPa at 0.3 N*m (Bredt, calc) vs brass 260 yield ~ 100+ MPa (guess)")
# hinge
P(f"  hinge: radial-side boss (no lug fits between index and middle MCP heads), axis at x 0, z 0, coaxial with the MCP; "
  f"3 mm steel pin in 2 axially preloaded MR63ZZ bearings (3x6x2.5, guess part) spaced 14 mm in y: roll 0.2 N*m -> {0.2/0.014:.1f} N bearing couple (calc)")
# lateral / yaw: new finding
M_yaw = 3.0 * X_TIP_OUT / 1e3
P(f"  NEW: 3 N lateral at tip x {X_TIP_OUT} -> yaw {M_yaw:.2f} N*m through the hinge into the plate (calc). Pad friction "
  f"{0.5*p0*4*A_pad*1e-6:.1f} N x ~35 mm = {0.5*p0*4*A_pad*1e-6*0.035:.3f} N*m (calc) cannot hold it; the radial flange + thumb-web saddle + "
  f"the finger's own abductors do. Not in rubric K1 for any concept; see section 4b")

# ------------------------------------------------------------ 3 EXTEND (tendon) + WRAP
P("\n== 3 EXTEND / WRAP / LOCKOUT ==")
r_d, th = 13.0, math.radians(60)
stroke = 2 * r_d * th
P(f"  tendon on printed drum r {r_d} mm fixed to plate, coaxial with hinge (no skin path): 2 x {r_d} x 60 deg = {stroke:.1f} mm (calc) vs {X_TIP_OUT-X_TIP_IN} needed")
lost = 2.0
P(f"  pawl-lift lost motion {lost} mm cable = {math.degrees(lost/r_d):.1f} deg of MCP flexion tolerated while driving (calc)")
k_ext, F_ext_out = 0.04, 1.5
F_ext_in = F_ext_out + k_ext * 27
m_move = 10.5
P(f"  extend spring {F_ext_out}-{F_ext_in:.1f} N (rate {k_ext} N/mm, guess); moving mass {m_move} g -> weight {m_move*g/1e3:.2f} N, margin pointing up {F_ext_out/(m_move*g/1e3+0.3):.1f}x (0.3 N friction, guess)")
P(f"  cable tension 2:1 = {2*F_ext_in:.1f} N max -> {2*F_ext_in*r_d/1e3:.3f} N*m extension moment on the MCP (calc), ~7 % of 0.9 N*m capacity")
t_out = math.sqrt(2 * 0.027 / ((F_ext_out) / (m_move / 1e3)))
P(f"  'snikt' if the finger snaps straight: spring-limited {t_out*1e3:.0f} ms for 27 mm (calc); otherwise follows the finger")
k_ov = 0.3; ov = r_d * math.radians(86 - 60)
P(f"  over-flex 60->86 deg with latch parked: {ov:.1f} mm into a {k_ov} N/mm series spring = +{k_ov*ov:.1f} N (calc)")
T_sv = 0.1 * 0.0981 * 4.2 / 3.7; r_h = 5e-3; A_pet = 3 * 12 * 15
P(f"  wrap: 2.2 g servo at the cup, stall {T_sv*1e3:.1f} N*mm at 4.2 V (brief 0.1 kg*cm @3.7 V, scaled, calc) / {r_h*1e3:.0f} mm horn = "
  f"{T_sv/r_h:.1f} N -> {T_sv/r_h/A_pet*1e3:.1f} kPa on {A_pet} mm2 petals at stall (calc) -> check 2 passes by actuator size, no series spring")
P(f"  petal close: 90 deg at ~0.1 s/60 deg (guess for 2.2 g servo) = 0.15 s; 15 mm petal tip -> {15*math.radians(90)/0.15/1e3:.2f} m/s (calc) < 0.2")
P(f"  trigger: Interlink FSR 402 in cup floor (guess part), threshold ~3 N press")

# ------------------------------------------------------------ 4 DEFLECTION
P("\n== 4 BIT-TIP LATERAL DEFLECTION (rubric: 30 N push, 3 N lateral = 10 %, + T_usable) ==")
E_p = 2000.0; G_p = E_p / 2.6
F_lat = 3.0
L_b = X_TIP_OUT
I_U = 2.5 * 26**3 / 12
I_box = (8 * 18**3 - 4.8 * 14.8**3) / 12
d_bend = F_lat * L_b**3 / (3 * E_p * (I_U + I_box))
A_b = (18 - 1.6) * (8 - 1.6); per = 2 * ((18 - 1.6) + (8 - 1.6))
J_box = 4 * A_b**2 / (per / 1.6)
theta = T_use * 1e3 * 60 / (G_p * J_box)
d_tors = theta * 5.0
dp = T_use / Ly / pair
k_soft = 0.4 / 5e3      # mm per Pa (C2 rough tissue guess, kept for comparability)
roll = 2 * dp * k_soft / (Ly * 1e3)
d_roll = roll * 25
c_bush = 0.005          # residual radial play of a preloaded MR63 pair (guess)
d_yawlash = 2 * c_bush / 14 * L_b
d_play = 0.10           # nose bushing + bit-in-holder play at tip (guess)
I_hex = 0.541 * (4 / math.sqrt(3))**4
d_rod = F_lat * 32**3 / (3 * 200e3 * I_hex)
d_tot = d_bend + d_tors + d_roll + d_yawlash + d_play + d_rod
P(f"  splint bending (U {I_U:.0f} + box spine {I_box:.0f} mm4): {d_bend:.2f} mm (calc)")
P(f"  splint torsion, box spine J {J_box:.0f} mm4 (open U was 240): {math.degrees(theta):.2f} deg x 5 mm = {d_tors:.2f} mm (calc)")
P(f"  plate roll on 4 pads: dp {dp/1e3:.1f} kPa -> {math.degrees(roll):.2f} deg x 25 mm = {d_roll:.2f} mm (calc, tissue guess as rough C2)")
P(f"  hinge yaw play 2 x {c_bush} / 14 mm x {L_b} = {d_yawlash:.2f} mm (calc, play guess; plain bronze bushings 0.015 would give {2*0.015/14*L_b:.2f})")
P(f"  nose bushing + bit holder play {d_play} mm (guess); steel H4 rod 32 mm overhang {d_rod:.3f} mm (calc)")
P(f"  TOTAL = {d_tot:.2f} mm (rough C2 1.07)")
# 4b yaw on tissue (not scored)
F_fl = M_yaw / 0.060
k_t = 0.4 / 5.0   # mm per kPa
p_fl = F_fl / 300 * 1e3
d_fl = p_fl * k_t
d_yaw_tip = d_fl / 60 * (L_b + 10)
P(f"  4b (not scored): yaw {M_yaw:.2f} N*m as y-couple radial flange (x -10, 300 mm2) vs ulnar strap anchor (x -70): {F_fl:.1f} N, {p_fl:.0f} kPa, "
  f"{d_fl:.2f} mm tissue -> {d_yaw_tip:.1f} mm at tip if the finger did not help (calc, tissue guess)")

# ------------------------------------------------------------ 5 MASS
P("\n== 5 MASS (F = distal of MCP on the finger, H = hand, W = wrist/forearm, O = other finger) ==")
spl_v = (26 * 2.5 + 2 * 10 * 2.0) * 60 + per * 1.6 * 60
plate_v = 90 * 73 * 2.5 * 0.6 * 1.1
parts = [
 ("splint: U channel + 18x8 box spine, x0-60", pr(spl_v), 30, "F", "calc from guessed geometry"),
 ("fingertip cup + 3 TPU petals + end-wall pad", 4.5, 85, "F", "guess (rough C2)"),
 ("2.2 g wrap servo + horn/links", 2.7, 76, "F", "looked up brief 2.2 g + 0.5 g guess"),
 ("FSR 402 + lead", 0.7, 88, "F", "guess"),
 ("MODULE motor Pololu 150:1 HP 6V", 9.5, 22, "F", "looked up: https://www.pololu.com/product/997/specs"),
 ("MODULE K&S 3/16 hex tube 45 mm", 0.866*4.76*6/1.732*0.36*45/1000*8.5 + 0.5, 57, "F", "calc (brass 8.5) + 0.5 g coupler"),
 ("MODULE H4 rod/holder 50 mm steel", 0.866*16*45/1000*7.85 + 0.6, 70, "F", "calc + 0.6 g magnet holder guess"),
 ("MODULE H4 bit 28 mm", 3.0, 100, "F", "calc (deploy.md)"),
 ("MODULE collar, peg, PTFE washer, TPU buffer", 1.5, 50, "F", "guess"),
 ("MODULE shell + dovetail + pads + EEPROM", 4.5, 50, "F", "guess (iface A 2 g + motor housing)"),
 ("base seat: dovetail, shuttle, pawl, spring, 2:1 pulley, latch", 4.0, 45, "F", "guess"),
 ("6 pogo pins + DPDT-to-pogo wiring on splint", 2.5, 25, "F", "guess"),
 ("Dyneema cable + PTFE liner + over-travel spring", 0.8, 30, "F", "guess"),
 ("hinge distal arm + 3 mm pin + 2 MR63ZZ", 3.0, 2, "F", "guess (pin 0.4 g calc)"),
 ("TPU/foam liner + proximal strap", 2.5, 25, "F", "guess"),
 ("dorsal plate PETG windowed 90x73", pr(plate_v), -45, "H", "calc from guessed geometry"),
 ("4 EVA pads 30x24x4", 1.0, -45, "H", "guess"),
 ("radial hinge boss/bracket + tendon drum", 3.5, -4, "H", "guess"),
 ("radial flange + thumb-web TPU saddle", 3.0, -30, "H", "guess"),
 ("palm strap 30 mm + side-release buckle", 6.0, -50, "H", "guess"),
 ("plate electronics: XIAO, U3V40F6, DRV8833, NTC, housing", 14.0, -60, "H", "guess (25 g block minus 8.3 g cell minus PCM)"),
 ("lockout servo 2.2 g + latch cam", 2.7, -12, "H", "looked up brief + guess"),
 ("armour cover scales", 6.0, -45, "H", "guess"),
 ("wrist->plate lead AWG24 x3", 2.0, -105, "W", "guess"),
 ("wrist pod: BT2.0 300 mAh cell", 8.28, -155, "W", "looked up seed: betafpv.com"),
 ("wrist pod: PCM + 3 A fuse + switch + JST", 2.0, -125, "W", "guess"),
 ("wrist pod housing + 25 mm strap", 10.0, -150, "W", "guess"),
 ("DPDT dead-man rocker ring on middle finger + lead", 3.0, 30, "O", "guess"),
]
m = lambda z: sum(p[1] for p in parts if p[3] == z)
mf, mh, mw, mo = m("F"), m("H"), m("W"), m("O")
mt = mf + mh + mw + mo
m_mod = sum(p[1] for p in parts if p[0].startswith("MODULE"))
M_mcp = sum(p[1] * p[2] for p in parts if p[3] == "F") * g / 1e6
M_wr = sum(p[1] * (p[2] + 110) for p in parts if p[3] in "FHO" ) * g / 1e6
for n, mm, x, z, t in parts: P(f"  {z} {n:58s} {mm:5.1f} g  x={x:5d} ({t})")
P(f"  m_f {mf:.1f} g (module {m_mod:.1f}); hand {mh:.1f}; wrist {mw:.1f}; other {mo:.1f}; m_t {mt:.1f} g (calc)")
P(f"  M_MCP {M_mcp*1e3:.0f} N*mm (calc) = {M_mcp/0.9*100:.1f} % of 0.9 N*m; M_wrist (crease x -110) {M_wr*1e3:.0f} N*mm (calc; rough C2 122)")

# ------------------------------------------------------------ 6 ENERGY
P("\n== 6 ENERGY (30 min session: 20 screws, 10 laser, 5 tester, 4 wraps/min idle) ==")
I_run = op(0.04)[0]; t_run = 7.5
mAh_screw = (6 * I_run / 0.85 / 3.7 * t_run + 6 * I_LIM / 0.85 / 3.5 * 0.5) / 3.6
idle = (6e-3 + 2e-3) * 1800 / 3.6        # XIAO BLE 6 mA + DRV sleep/servo idle 2 mA (guess)
servo = 60 * 0.25 * 0.3 / 3.6           # 60 servo moves x 0.25 A x 0.3 s
laser = 10 * 10 * 0.035 / 3.6           # 35 mA x 10 s (guess)
tot = 20 * mAh_screw + idle + servo + laser
P(f"  per screw {mAh_screw:.2f} mAh; 20 screws {20*mAh_screw:.0f}; idle {idle:.1f}; servos {servo:.1f}; laser {laser:.1f}; total {tot:.0f} mAh (calc)")
P(f"  BT2.0 300 mAh x 80 % usable = 240 mAh -> {240/tot*30:.0f} min of this use, {240/mAh_screw:.0f} screws per charge (calc)")
Pst = I_LIM**2 * R_m; dT = Pst * 10 / (9.5 * 0.5)
P(f"  10 s stall at {I_LIM} A: {Pst:.1f} W, +{dT:.0f} K in the 9.5 g motor (calc, c 0.5 J/gK guess); 3.5 mm PETG + 2 mm TPU to skin + NTC 40 C lockout")

# ------------------------------------------------------------ 7 COST
P("\n== 7 COST (USD) ==")
bom = [
 ("Pololu 150:1 HP 6V #997", 23.95, "guess: same price as /994 in rough C2 (looked up there)"),
 ("Seeed XIAO nRF52840 Sense", 16.82, "looked up (rough C2): robotshop.com"),
 ("Pololu U3V40F6 boost", 9.95, "looked up (rough C2): pololu.com/product/4013"),
 ("Pololu DRV8833 carrier", 10.95, "looked up (refine C7): pololu.com/product/2130"),
 ("BETAFPV BT2.0 300 mAh 1S (2-pack)", 10.0, "guess"),
 ("1S PCM DW01A/FS8205, 3 A fuse, NTC, slide switch", 5.0, "guess"),
 ("2x 2.2 g micro servo", 10.0, "guess"),
 ("Interlink FSR 402", 7.0, "guess"),
 ("K&S 3/16 in hex brass tube 12 in", 4.0, "guess (onlinemetals lists K&S hex tube)"),
 ("H4 magnetic extension 50-60 mm (cut)", 6.0, "guess"),
 ("3 mm pin, 2x MR63ZZ, wave washer, 2 mm pins", 6.0, "guess"),
 ("6 pogo pins + gold pads + 24C02 EEPROMs", 8.0, "guess"),
 ("DPDT momentary micro switch + ring", 5.0, "guess"),
 ("side-release buckle, Velcro, EVA, TPU liner", 7.0, "guess"),
 ("springs, Dyneema, PTFE tube, washers, inserts, screws", 8.0, "guess"),
 ("wire AWG24/30, JST-PH", 4.0, "guess"),
 ("laser module Picotronic DI650-1-3 1 mW Class 2", 20.0, "guess (part looked up in seed)"),
 ("tester module (divider, load R, probes)", 5.0, "guess"),
 ("light module LED + resistor", 2.0, "guess"),
]
fil_g = 120 * 1.5
usd = sum(b[1] for b in bom) + fil_g * 0.03
for n, c, t in bom: P(f"  ${c:6.2f}  {n} ({t})")
P(f"  ${fil_g*0.03:6.2f}  filament {fil_g:.0f} g (120 g parts x 1.5 for reprints, guess) at $0.03/g")
P(f"  TOTAL ${usd:.0f} (calc)")

# ------------------------------------------------------------ 8 BUILD
P("\n== 8 BUILD ==")
hrs = {"plate, pads, flange/saddle, straps, wrist pod": 10, "splint + radial MCP hinge + drum": 8,
       "cup, petals, servo, FSR": 6, "driver module: tube, rod, collar, TPU buffer, shell": 8,
       "base seat: shuttle, pawl, 2:1 pulley, lockout latch, tendon": 8, "wiring + DPDT dead-man/brake": 5,
       "firmware: wrap, lockout, soft-finish, ID, BLE app, NTC": 12, "laser/tester/light modules": 5,
       "fit on Forest + bench tests": 8}
H = sum(hrs.values())
for k, v in hrs.items(): P(f"  {k:62s} {v:3d} h (guess)")
P(f"  total {H} h (rough C2 87 h)")

# ------------------------------------------------------------ SCORES
P("\n== SCORES (seed rules, self-assessed) ==")
b1 = lerp(T_use, [(0.05, 3), (0.10, 5), (0.20, 8), (0.30, 10)])
pen = (-2 if rpm01 < 100 else 0) + (-1 if rpm01 > 300 else 0) + (-2 if d_tot > 1.0 else -1 if d_tot >= 0.5 else 0)
K1 = max(0, b1 + pen)
P(f"K1 T_usable {T_use:.3f} -> {b1:.2f}; rpm@0.1 {rpm01:.0f}; defl {d_tot:.2f} mm; penalties {pen} -> {K1:.2f}")
K2 = 10.0
P("K2 8/8 -> 10 (check 5 fixed: cell at x -188..-121, proximal of crease -110; PCM + fuse)")
pts = dict(wrap=2, extend=2, aim=2, holster=2, look=2, tech=2)
K3 = 10 * sum(pts.values()) / 12
P(f"K3 {pts} -> {K3:.2f} (holster 1 -> 2: tendon couples automatically on seating, so a one-free-hand hot swap; 11/12 = 9.17 if not accepted)")
a = lerp(mf, [(15, 10), (30, 7), (50, 4), (80, 0)]); b = lerp(mt, [(80, 10), (150, 7), (250, 4), (400, 0)])
p_c = max(1.5, 1.6 / A_pet * 1e3, 3.0 / (0.03 * 0.025) / 1e3, 1.5 / (0.020 * 0.030) / 1e3 * 0 + 3.3, 0.6 / (0.010 * 0.015) / 1e3)
c = lerp(p_c, [(4, 10), (8, 7), (16, 3), (34, 0)])
t_dd = 23; blocked = 4
d = max(0, lerp(t_dd, [(10, 10), (30, 6), (60, 2), (120, 0)]) - blocked)
K4 = (a + b + c + d) / 4
P(f"K4 m_f {mf:.1f}->{a:.2f}; m_t {mt:.1f}->{b:.2f}; p_c {p_c:.1f} kPa (wrist strap 3 N/(30 mm x 25 mm), proximal strap 0.6 N/(10x15), palm 3.3, petals 3.0)->{c:.2f}; "
  f"don+doff {t_dd} s - {blocked} blocked (fist, pinch, type, write: splint spans PIP, cup covers pulp)->{d:.2f} => {K4:.2f}")
ded = ["radial MCP hinge alignment on Forest", "tendon/shuttle/pawl/auto-coupling extend", "servo petal cup + FSR trigger"]
K5 = max(0, 10 - len(ded) - (H - 20) // 20)
P(f"K5 10 - {len(ded)} ({'; '.join(ded)}) - 0 precision (bought hex tube + H4 rod) - 0 supply - {(H-20)//20} hours = {K5}")
sw = lerp(3, [(2, 10), (5, 7), (15, 3), (30, 0)])
K6 = (sw + 10 + 8) / 3
P(f"K6 swap 3 s->{sw:.1f}; seat pass (iface A x3)->10; types driver/laser/tester/light->8 => {K6:.2f}")
K7 = lerp(usd, [(40, 10), (80, 7), (150, 4), (300, 0)])
P(f"K7 ${usd:.0f} -> {K7:.2f}")
W = dict(K1=22, K2=20, K3=18, K4=15, K5=12, K6=8, K7=5)
S = dict(K1=K1, K2=K2, K3=K3, K4=K4, K5=K5, K6=K6, K7=K7)
tot = sum(W[k] * S[k] for k in W) / 10
P(f"WEIGHTED TOTAL C2-R = {tot:.1f} / 100 (rough C2: 65.0 as specified, 67.1 as fixed)")
S2 = dict(S); S2["K3"] = 10 * 11 / 12
P(f"  with holster kept at 1 (11/12): {sum(W[k]*S2[k] for k in W)/10:.1f}")
S3 = dict(S2); S3["K1"] = max(0, b1 - 2 + (-2 if d_tot > 1 else -1 if d_tot >= .5 else 0))
P(f"  worst case: holster 1 and rpm penalty (bench rpm < 100): {sum(W[k]*S3[k] for k in W)/10:.1f}")
open("/home/user/cephalo-1/hand-exo/study/refine/C2/out.txt", "w").write("\n".join(out) + "\n")
