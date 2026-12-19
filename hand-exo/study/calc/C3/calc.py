#!/usr/bin/env python3
"""C3 Mark Gauntlet (whole hand + forearm bracer, full suit-up): rough calc against criteria K1..K7.
Frame: x along index from MCP (+ to tip, fingertip x~94), y toward thumb, z up from back of hand.
Units mm, g, N, N*m. Every input carries a tag: calc / looked up: URL / guess.
Bases: /home/user/cephalo-1/hand-exo/study/seed.md and widen/*.md. Finger/splint/tool side reuses the
C2 geometry (seed: 'splint and tool as C2') so the two are comparable; C3 adds bracer, 2-DOF wrist hinge,
motorised lace, servo rack deploy, auto-swap dock, show flaps, voice/app."""
import math
g = 9.81
def lerp(x, pts):
    if x <= pts[0][0]: return pts[0][1]
    if x >= pts[-1][0]: return pts[-1][1]
    for (x0, s0), (x1, s1) in zip(pts, pts[1:]):
        if x0 <= x <= x1: return s0 + (s1 - s0) * (x - x0) / (x1 - x0)
out = []
def P(*a): s = " ".join(str(v) for v in a); print(s); out.append(s)
PETG = 1.27 * 0.75          # g/cm3 printed (seed guess: solid x 0.75)
def printed(v_mm3): return v_mm3 / 1000 * PETG
X_WRIST = -110              # wrist crease (seed guess)

# ============================================================ 1 MASS BUDGET
# zone F = distal of MCP on the finger, H = hand (wrist crease..MCP), A = forearm (proximal of crease), O = other finger
splint_vol = (26 + 2 * 10) * 2.5 * 60                 # as C2 (guess geometry)
plate_vol = 65 * 55 * 2.5 * 1.15                      # as C2 (guess geometry)
r_fore = 42.0                                         # mm, bracer inner radius at mid-bracer incl. liner (guess: forearm ~250 mm circ.)
L_br = 130.0                                          # mm, bracer x -250..-120 (seed layout)
circ = 2 * math.pi * r_fore
bracer_vol = circ * L_br * 2.0 * 0.85                 # 2 mm shell, 15 % cut-outs (guess)
parts = [
 # --- finger (as C2 minus tendon pawl, plus servo rack, latch servo, finger armour)
 ("F", "finger splint PETG x0-60",              printed(splint_vol), 30, "calc from guessed geometry (C2)"),
 ("F", "fingertip cup + 3 iris petals",         4.5, 85, "guess"),
 ("F", "Pololu HP 6V 298:1 motor",              9.5, 22, "looked up: https://www.pololu.com/product/994/specs"),
 ("F", "motor clamp + spline output",           3.0, 30, "guess"),
 ("F", "hex plunger + bit holder",              5.0, 75, "guess (deploy.md ~5 g rod)"),
 ("F", "H4 bit 28 mm",                          3.0, 100, "guess (seed)"),
 ("F", "deploy 2.2 g micro servo + rack",       3.2, 45, "brief 2.2 g + 1 g rack (guess)"),
 ("F", "auto-retract cord across MCP + spring", 0.8, 20, "guess"),
 ("F", "dock seat (A dovetail) + module shell", 5.0, 62, "iface.md A/F 3+2 g (guess)"),
 ("F", "dock latch 2.2 g servo + manual lever", 2.7, 58, "iface.md F 2.2 g (brief) + 0.5 g lever (guess)"),
 ("F", "6 pogo pins + pads",                    1.0, 50, "guess"),
 ("F", "Bowden sheath on finger",               1.0, 50, "guess"),
 ("F", "articulated finger armour plates x3",   4.0, 60, "guess"),
 ("F", "TPU/foam liner on splint",              1.5, 30, "guess"),
 ("F", "wiring along splint (motor, 2 servos, pogo)", 2.0, 25, "guess"),
 ("F", "MCP hinge distal half + lock ring",     2.0, 3, "guess"),
 ("F", "proximal phalanx strap",                1.0, 25, "guess"),
 # --- hand
 ("H", "dorsal plate PETG",                     printed(plate_vol), -50, "calc from guessed geometry (C2)"),
 ("H", "2x 20x40 foam pads",                    1.5, -45, "guess"),
 ("H", "palm/thumb-web strap + buckle",         8.0, -50, "guess"),
 ("H", "petal servo ES08MA II",                12.0, -30, "looked up (seed, getfpv)"),
 ("H", "MCP hinge-lock 2.2 g servo + pin",      2.7, -8, "brief 2.2 g + 0.5 g (guess)"),
 ("H", "MCP hinge proximal half + bushing",     3.0, -3, "guess"),
 ("H", "Bowden anchor on plate",                1.0, -20, "guess"),
 ("H", "dorsal armour scales",                  6.0, -45, "guess"),
 ("H", "2-DOF wrist hinge, distal yoke",        7.0, -100, "guess"),
 ("H", "wire harness across wrist (flex-rated)",3.0, -105, "guess"),
 # --- forearm bracer
 ("A", "bracer clamshell PETG 2 mm",            printed(bracer_vol), -185, "calc from guessed geometry"),
 ("A", "bracer liner EVA foam 2 mm",            circ * L_br * 2 / 1000 * 0.10, -185, "calc, EVA 0.10 g/cm3 (guess)"),
 ("A", "2-DOF wrist hinge, gimbal ring + proximal yoke", 9.0, -118, "guess"),
 ("A", "lace motor Pololu HP 6V 150:1",         9.5, -200, "looked up: https://www.pololu.com/product/997"),
 ("A", "lace spool 5 mm + slip clutch + pull-up knob housing", 9.0, -200, "guess"),
 ("A", "lace + 6 guides",                       4.0, -185, "guess"),
 ("A", "electronics block incl. 8.3 g cell",   25.0, -160, "guess (seed 25 g)"),
 ("A", "2nd DRV8830 (lace) + PCM sense",        1.0, -160, "guess"),
 ("A", "4 show flaps + 4x 2.2 g servos",       16.8, -175, "4x2.2 g (brief) + 4x2 g flaps (guess)"),
 ("A", "arc LEDs + diffuser",                   3.0, -150, "guess"),
 ("A", "holster for 2 parked modules",          8.0, -215, "guess"),
 ("A", "parked laser module (DI650 + shell)",   7.0, -230, "guess"),
 ("A", "parked tester module",                  5.0, -200, "guess"),
 ("O", "thumb rocker ring (middle finger) + lead", 3.0, 40, "guess"),
]
Z = lambda z: sum(m for zz, _, m, _, _ in parts if zz == z)
mf, mh, ma, mo = Z("F"), Z("H"), Z("A"), Z("O")
mt = mf + mh + ma + mo
M_mcp = sum(m * x for z, _, m, x, _ in parts if z == "F") * g / 1e6
M_wrist = sum(m * (x - X_WRIST) for z, _, m, x, _ in parts if z in "FHO") * g / 1e6
P("== 1 MASS BUDGET ==")
for z, n, m, x, t in parts: P(f"  {z} {n:52s} {m:5.1f} g  x={x:5d}  ({t})")
P(f"  m_f finger = {mf:.1f} g; m_hand = {mh:.1f} g; forearm = {ma:.1f} g; other = {mo:.1f} g; m_t = {mt:.1f} g (calc)")
P(f"  seed estimate was 48 / 106 / 198 g + 25-40 g show (guess) -> {198+25}-{198+40} g; this budget is {mt-238:+.0f} g over the top end")
P(f"  M_MCP = {M_mcp:.3f} N*m (calc) = {M_mcp/0.9*100:.0f} % of ~0.9 N*m MCP extension capacity (calc, Li 2003)")
P(f"  M_wrist (finger+hand parts about crease x={X_WRIST}) = {M_wrist:.3f} N*m (calc); bracer mass {ma:.0f} g sits on the forearm")

# ============================================================ 2 DRIVE
P("\n== 2 DRIVE (D1 Pololu HP 6V 298:1 on splint, U3V40F6 6 V, DRV8830 1 A cap) ==")
def motor(stall, free_rpm, I_stall=1.6, I_free=0.1, I_cap=1.0):
    kt = stall / (I_stall - I_free)
    return kt * (I_cap - I_free), free_rpm * (1 - 0.1 / stall), kt
T_cap, rpm01, kt298 = motor(0.39, 100)
T_drive = min(T_cap, 0.4)    # 0.4 N*m ball-detent backstop above it (drive.md, guess setting)
I_cell = 6 * 1.0 / 0.85 / 3.7
P(f"  298:1 stall 0.39 N*m (looked up pololu 994), 1 A cap -> T_drive {T_drive:.3f} N*m (calc, I_free 0.1 A guess)")
P(f"  rpm at 0.1 N*m = {rpm01:.0f} (calc, linear T-n)  -> below 100 rpm")
P(f"  cell current at cap = {I_cell:.2f} A (calc, 85 % boost guess)")
for nm, L, p in (("M3x10 into PETG", 10, 0.5), ("M2x6 into brass insert", 6, 0.4)):
    t = L / p / (rpm01 / 60); P(f"  {nm}: {L/p:.0f} turns -> {t:.1f} s (calc) -> not a <=5 s burst, 8 kPa limit applies")
Tc150, r150, _ = motor(0.235, 210)
P(f"  alt 150:1: {Tc150:.3f} N*m at 1 A cap, {r150:.0f} rpm at 0.1 N*m (calc)")

# ============================================================ 3 ANCHOR
P("\n== 3 ANCHOR: locked MCP hinge -> dorsal plate couple || 2-DOF wrist hinge (stiff in roll) -> forearm bracer ==")
A_pad, Lc, p_pre = 20 * 40e-6, 0.050, 2e3          # as C2 (layout y +/-25 mm, guess preload)
T_plate = (8e3 - p_pre) * A_pad * Lc
P(f"  plate couple at 8 kPa: (8-2) kPa x 800 mm2 x 50 mm = {T_plate:.3f} N*m (calc)")
# bracer: lace hoop pressure p = n*T_lace/(L*r)
n_pass, T_slip = 6, 3.5                              # lace passes, clutch slip tension N (guess)
f_conf = 0.5                                         # fraction of EVA-lined shell in real contact (guess)
p_br = n_pass * T_slip / (L_br / 1e3 * r_fore / 1e3)
f_contact = 0.15                                     # fraction of liner bearing (attach.md guess)
A_br = circ * L_br * 1e-6 * f_contact
p_br_local = p_br / f_conf                           # local skin pressure where the shell bears
T_br = 0.5 * p_br_local * (circ * L_br * 1e-6 * f_conf) * (r_fore / 1e3)  # mu 0.5 over 50 % contact
T_br_cons = 0.5 * min(8e3, p_br / f_contact) * A_br * r_fore / 1e3       # only 15 % bears, capped 8 kPa
P(f"  lace: {n_pass} passes x {T_slip} N slip / (130 mm x {r_fore:.0f} mm) = {p_br/1e3:.1f} kPa mean hoop pressure; local at {f_conf:.0%} contact = {p_br_local/1e3:.1f} kPa (calc)")
P(f"  bracer friction twist, mu 0.5 (looked up Derler): 50 % contact {T_br:.2f} N*m; conservative 15 % bearing, capped 8 kPa: {T_br_cons:.2f} N*m (calc)")
T_anchor = T_plate + T_br_cons
T_use = min(T_drive, T_anchor)
P(f"  T_anchor = {T_plate:.3f} + {T_br_cons:.3f} = {T_anchor:.2f} N*m (calc) -> T_usable = min({T_drive:.3f}, {T_anchor:.2f}) = {T_use:.3f} N*m (drive-limited)")
# push path
F_push, A_tip = 30, 150e-6
P(f"  push 30 N: wrist hinge is FREE in flex/ext, so the forearm only takes push when the push line passes the hinge pin;")
P(f"    worst case all on fingertip end wall 150 mm2 = {F_push/A_tip/1e3:.0f} kPa (calc) vs 200 kPa design; 67 N peak = {67/A_tip/1e3:.0f} kPa")
A_cuff = 0.15 * 30 * 160
P(f"    if the cuff taper took it all: 30 N / {A_cuff:.0f} mm2 (15 % of 30x160, attach.md guess) = {30/A_cuff*1e3:.0f} kPa (calc) -> over 34 kPa; cuff is not a push anchor")

# ============================================================ 4 TIP DEFLECTION
P("\n== 4 BIT-TIP LATERAL DEFLECTION (30 N push + 0.2 N*m) ==")
E = 2000.0; G = E / 2.6
F_lat = 0.10 * F_push; Lb = 112.0
I_z = 2.5 * 26**3 / 12
d_bend = F_lat * Lb**3 / (3 * E * I_z)
J = (26 + 2 * 10) * 2.5**3 / 3
theta = 0.2e3 * 60 / (G * J); d_tors = theta * 5.0
# plate roll on pads (C2 model) in parallel with bracer roll through hinge lash
k_soft = 0.4 / 5e3
roll_plate_full = math.degrees(2 * (0.2 / Lc / A_pad) * k_soft / (Lc * 1e3))   # deg at 0.2 N*m, plate alone
k_p = 0.2 / roll_plate_full                                                    # N*m/deg
tau = 0.2 / (A_br * r_fore / 1e3)                                              # Pa shear in bracer liner at 0.2 N*m
shear_c = 0.5 / 2e3                                                           # mm per Pa (0.5 mm at 2 kPa shear, guess)
k_b = 0.2 / math.degrees(tau * shear_c / r_fore)
lash = 0.3                                                                     # deg roll lash in 2-DOF hinge (guess)
T1 = k_p * lash
roll = lash + (0.2 - T1) / (k_p + k_b) if T1 < 0.2 else 0.2 / k_p
d_roll = math.radians(roll) * 25
d_lash = 0.15
d_tot = d_bend + d_tors + d_roll + d_lash
P(f"  splint bending {d_bend:.2f} mm, torsion {d_tors:.2f} mm (calc, as C2)")
P(f"  plate alone would roll {roll_plate_full:.2f} deg; bracer stiffness {k_b:.2f} N*m/deg after {lash} deg hinge lash (guess)")
P(f"  shared roll {roll:.2f} deg x 25 mm = {d_roll:.2f} mm; MCP lock lash {d_lash} mm (guess)  TOTAL = {d_tot:.2f} mm (calc)")

# ============================================================ 5 STROKE / TIMES / SPEEDS
P("\n== 5 STROKE / TIMES / EDGE SPEEDS ==")
stroke = 112 - 85
t_dep = (stroke / 1e3) / (0.008 * math.radians(60) / 0.10)      # 2.2 g servo ~0.10 s/60deg (guess), 8 mm pinion
P(f"  bit stroke {stroke} mm (x85->x112, as C2); servo rack pinion r 8 mm needs {math.degrees(stroke/8):.0f} deg -> exceeds 180 deg micro servo")
P(f"    -> needs 2:1 rack gear-up or r 9 mm pinion at 172 deg; deploy time ~{t_dep:.2f} s (calc, 0.10 s/60 deg guess)")
F_rack = 0.1 * 0.0981 / 0.009
P(f"    2.2 g servo at 0.1 kg*cm on r 9 mm -> {F_rack:.2f} N rack force (calc): cannot hold 50 N push -> needs pawl/detent lock at full extension (as C2)")
P(f"  tip past fingertip extended: {112-94} mm (calc) <= 20 mm")
t_lace = 30 / (210 * math.pi * 5 / 60)
P(f"  lace take-up 30 mm on 5 mm spool at 210 rpm: {t_lace:.2f} s (calc; wrap.md 0.55 s)")
t_wrap = 0.12 * 90 / 60
P(f"  petals close {t_wrap:.2f} s (ES08MA II 0.12 s/60 deg, looked up getfpv; 90 deg servo travel guess), petal tip r 15 mm swinging 60 deg -> {15*math.radians(60)/t_wrap/1e3:.2f} m/s (calc) < 0.2")
v_flap = 0.040 * math.radians(60) / 0.10
F_flap = 0.1 * 0.0981 / 0.040
P(f"  show flap 40 mm on 2.2 g servo, 0.10 s/60 deg (guess): edge speed {v_flap:.2f} m/s (calc) > 0.2 m/s; stall edge force {F_flap:.2f} N (calc)")
P(f"    with MG90S-class servos (TobyM Mark 1, looked up GitHub) edge force would be ~1.8 kg*cm/40 mm = {1.8*0.0981/0.04:.1f} N")
P(f"  dock latch: 2.2 g servo, latch tip ~6 mm -> {0.006*math.radians(60)/0.10:.3f} m/s (calc) OK")

# lace stall (clutch-fail) pressure
for nm, st in (("150:1 6V", 0.235), ("298:1 6V", 0.39)):
    T_l = st / 0.0025
    P(f"  LACE clutch-stuck: {nm} stall {st} N*m / 2.5 mm spool = {T_l:.0f} N lace -> {n_pass*T_l/(L_br/1e3*r_fore/1e3)/1e3:.0f} kPa mean hoop ({n_pass*T_l/(L_br/1e3*r_fore/1e3)/1e3/f_conf:.0f} local) (calc) -> FAIL 34 kPa")
kt150 = 0.235 / 1.5
I_lim = 0.3
T_l_lim = kt150 * (I_lim - 0.1) / 0.0025
P(f"  FIX: hardware DRV8830 ILIMIT at {I_lim} A (RSENSE, looked up TI DRV8830) -> {T_l_lim:.1f} N lace -> {n_pass*T_l_lim/(L_br/1e3*r_fore/1e3)/1e3:.1f} kPa mean, {n_pass*T_l_lim/(L_br/1e3*r_fore/1e3)/1e3/f_conf:.1f} kPa local (calc) pass")

# ============================================================ 6 ENERGY
P("\n== 6 ENERGY / RUNTIME ==")
base = 89.0                                         # seed calc session draw for driver + laser + tester + MCU
lace = 2 * 0.6 * 1.0 / 3600 * 1000 * 2             # 2 cinch/release events x 0.6 A x 1 s, x2 margin (guess)
show = 10 * 4 * 0.25 * 0.5 / 3600 * 1000           # 10 SHOW sequences, 4 servos, 0.25 A, 0.5 s (guess)
dock = 6 * 0.25 * 0.3 / 3600 * 1000
deploy = 20 * 2 * 0.25 * 0.3 / 3600 * 1000
ble = 5 * 0.5                                       # 5 mA BLE voice/app link 30 min (power.md guess)
idle_serv = 7 * 0.005 * 0.5 * 1000                  # 7 hobby servos idle 5 mA each if PWM held (guess)
tot = base + lace + show + dock + deploy + ble + idle_serv
P(f"  base {base} mAh + lace {lace:.2f} + show {show:.2f} + dock {dock:.2f} + deploy {deploy:.2f} + BLE {ble:.1f} + servo idle {idle_serv:.1f} = {tot:.0f} mAh/30 min (calc)")
P(f"  x1.5 margin = {tot*1.5:.0f} mAh vs 300 mAh BT2.0 -> {300*0.8/ (tot/30):.0f} min to 80 % DoD (calc); bracer has room for a 600-1000 mAh cell")
P(f"  peak: drive {I_cell:.2f} A + petal servo 0.5 A + 4 flap servos 4x0.25 A if SHOW runs while driving = {I_cell+0.5+1.0:.1f} A (calc) -> lock out SHOW in FULL/drive")

# ============================================================ 7 COST
P("\n== 7 COST (USD) ==")
bom = [
 ("Pololu HP 6V 298:1 (tool)", 23.95, "looked up: https://www.pololu.com/product/994/specs"),
 ("Pololu HP 6V 150:1 (lace)", 23.95, "looked up price class: https://www.pololu.com/product/997"),
 ("XIAO nRF52840 Sense", 16.82, "looked up: https://robotshop.com/products/seeed-studio-xiao-nrf52840-sense"),
 ("U3V40F6 boost", 9.95, "looked up: https://www.pololu.com/product/4013"),
 ("2x DRV8830 breakout", 16.0, "guess"),
 ("BETAFPV BT2.0 300 mAh pack", 20.0, "guess"),
 ("1S PCM + 3 A polyfuse + 2 thermistors", 5.0, "guess"),
 ("ES08MA II (petals)", 8.0, "guess"),
 ("7x 2.2 g micro servo (MCP lock, deploy, dock, 4 flaps)", 35.0, "guess $5 each"),
 ("BOA-type replacement lace + guides", 15.0, "guess"),
 ("slip clutch spring/balls + pull-up knob hardware", 5.0, "guess"),
 ("2-DOF wrist hinge: 4 flanged bearings + pins", 10.0, "guess"),
 ("palm buckle + Velcro + EVA/TPU liner", 14.0, "guess"),
 ("pogo pins + pads (seat + 2 parked modules)", 12.0, "guess"),
 ("magnetic 1/4 hex bit holder", 3.0, "guess"),
 ("Bowden (PTFE) + Dyneema cord", 5.0, "guess"),
 ("brass/steel hex tube + rod for spline", 8.0, "guess"),
 ("springs, detents, bushings, screws, inserts, magnets", 12.0, "guess"),
 ("rocker ring switch + flex-rated wire + JST", 8.0, "guess"),
 ("WS2812 LEDs + diffuser", 5.0, "guess"),
 ("laser Picotronic DI650-1-3 1 mW", 25.0, "guess"),
 ("tester module parts (INA219/ADC)", 5.0, "guess"),
]
printed_g = (printed(splint_vol) + 4.5 + 3 + 5 + printed(plate_vol) + 6 + 4 + 16 + printed(bracer_vol) + 8 + 8) * 3
fil = printed_g * 0.03
cost = sum(c for _, c, _ in bom) + fil
for n, c, t in bom: P(f"  {n:56s} ${c:6.2f} ({t})")
P(f"  filament {printed_g:.0f} g (x3 for iterations, guess) x $0.03 = ${fil:.2f}   TOTAL = ${cost:.0f} (calc)")

# ============================================================ 8 BUILD EFFORT / PARTS
P("\n== 8 BUILD EFFORT / PART COUNT ==")
hours = {"plate fit + straps": 8, "splint + lockable MCP hinge": 12, "iris petals + Bowden + trigger": 10,
         "plunger/spline + servo rack + pawl + flexion auto-retract": 16, "motor module + dovetail + pogo": 8,
         "bracer clamshell fit on forearm": 10, "2-DOF wrist hinge + alignment": 14,
         "motorised lace + slip clutch + pull-up release": 12, "auto-swap dock + latch servo + manual lever + holster": 14,
         "show flaps + LEDs": 10, "wiring across wrist (flex) + dead-man SPDT brake": 12,
         "firmware: drive/wrap/lock/limits + SAFE/SHOW/FULL + lace + dock + BLE/voice app": 45,
         "laser + tester modules": 6, "fit on Forest + tests": 14}
H = sum(hours.values())
for k, v in hours.items(): P(f"  {k:80s} {v:3d} h (guess)")
n_act = 10
P(f"  total {H} h (guess) -> {int((H-20)//20)} deductions; actuators {n_act} (tool motor, lace motor, petal servo, MCP lock, deploy, dock, 4 flaps)")
P(f"  bought-part lines {len(bom)}; printed parts ~22 (guess)")

# ============================================================ SCORES
P("\n== SCORES ==")
base1 = lerp(T_use, [(0.05, 3), (0.10, 5), (0.20, 8), (0.30, 10)])
pen1 = (-2 if rpm01 < 100 else 0) + (-1 if rpm01 > 300 else 0) + (-2 if d_tot > 1.0 else (-1 if d_tot >= 0.5 else 0))
s1 = max(0, base1 + pen1)
P(f"K1 T_usable {T_use:.3f} N*m -> {base1:.2f}; rpm@0.1 {rpm01:.0f}; defl {d_tot:.2f} mm; penalties {pen1} -> {s1:.2f}")
doff = {"pull-up lace knob": 1.0, "open bracer clamshell": 2.0, "palm strap buckle": 1.5, "proximal phalanx strap": 1.5,
        "slide hand + finger out (petals unpowered, 0.8-1.6 N squeeze)": 2.5, "rocker ring off": 1.0}
t_doff = sum(doff.values())
P(f"   dead-power doff steps {doff} = {t_doff:.1f} s (guess) -> check 1 {'pass (marginal)' if t_doff <= 10 else 'FAIL'}")
checks = {1: t_doff <= 10, 2: False, 3: True, 4: True, 5: True, 6: True, 7: True, 8: False}
why = {2: "lace clutch-stuck 94-157 N -> 100+ kPa (fix: hardware ILIMIT on lace DRV8830)",
       8: f"show flap edges {v_flap:.2f} m/s can close on a fold (fix: flaps open outward onto soft stops, no closing gap <10 mm)"}
s2 = 10 * sum(checks.values()) / 8
P(f"K2 passes {sum(checks.values())}/8 as specified; fails: {why} -> {s2:.2f}; with both fixes 8/8 -> 10. Checks 1 and 5 pass (cell at x~-160, proximal of crease)")
pts = {"auto-wrap (press-in triggers petals)": 2, "extend (button/servo rack)": 1, "aim (bit on index splint)": 2,
       "holster (auto-swap, one hand)": 2, "look (full gauntlet, moving flaps)": 2, "tech (current limit + app/voice + modes)": 2}
s3 = 10 * sum(pts.values()) / 12
P(f"K3 {pts} = {sum(pts.values())}/12 -> {s3:.2f}")
a = lerp(mf, [(15, 10), (30, 7), (50, 4), (80, 0)])
b = lerp(mt, [(80, 10), (150, 7), (250, 4), (400, 0)])
p_web = 1.5 / (0.015 * 0.020)
p_c = max(p_br_local, p_web, p_pre)
c = lerp(p_c / 1e3, [(4, 10), (8, 7), (16, 3), (34, 0)])
t_don, t_doff_n = 25, 12
t_dd = t_don + t_doff_n
blocked = 3   # fist, pen pinch, writing (splint over PIP + tip cup, as C2)
d = max(0, lerp(t_dd, [(10, 10), (30, 6), (60, 2), (120, 0)]) - blocked)
s4 = (a + b + c + d) / 4
P(f"K4 m_f {mf:.0f} g->{a:.2f}; m_t {mt:.0f} g->{b:.2f}; p_c max(bracer local {p_br_local/1e3:.1f}, thumb web {p_web/1e3:.1f}) kPa->{c:.2f}; "
  f"don {t_don}+doff {t_doff_n} s (guess) - {blocked} blocked -> {d:.2f} => {s4:.2f}")
ded = {"lockable MCP hinge": 1, "servo Bowden iris petals": 1, "hex plunger through spline + rack/pawl/flexion retract": 1,
       "2-DOF wrist hinge alignment (cuff pistoning)": 1, "motorised lace slip clutch": 1, "auto-swap dock latch alignment": 1,
       "spline 0.05 mm clearance (custom precision)": 1, "build hours": int((H - 20) // 20)}
s5 = max(0, 10 - sum(ded.values()))
P(f"K5 deductions {ded} = {sum(ded.values())} -> {s5}")
sw_spec, sw_fix = 5.0, 1.5
sw = lerp(sw_spec, [(2, 10), (5, 7), (15, 3), (30, 0)]); seat, types = 10, 8
s6 = (sw + seat + types) / 3
P(f"K6 swap {sw_spec} s as specified (holster on the SAME forearm: index cannot point into it, left hand moves module) -> {sw:.1f};"
  f" seat A geometry passes x3 loads -> {seat}; types driver/laser/tester/light -> {types} => {s6:.2f}")
P(f"   if holster moves to left forearm/desk stand: {sw_fix} s -> 10 => {(10+seat+types)/3:.2f}")
s7 = lerp(cost, [(40, 10), (80, 7), (150, 4), (300, 0)])
P(f"K7 cost ${cost:.0f} -> {s7:.2f}")
W = {1: 22, 2: 20, 3: 18, 4: 15, 5: 12, 6: 8, 7: 5}
S = {1: s1, 2: s2, 3: s3, 4: s4, 5: s5, 6: s6, 7: s7}
tot_w = sum(W[k] * S[k] for k in W) / 10
P(f"WEIGHTED TOTAL (as specified) = {tot_w:.1f} / 100")
Sf = dict(S); Sf[2] = 10; Sf[6] = (10 + seat + types) / 3
P(f"  with lace ILIMIT + outward flaps + off-arm dock: {sum(W[k]*Sf[k] for k in W)/10:.1f} / 100")
open("/home/user/cephalo-1/hand-exo/study/calc/C3/out.txt", "w").write("\n".join(out) + "\n")
