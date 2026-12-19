#!/usr/bin/env python3
"""C2 Pointer Half-Gauntlet (balanced): rough calc against criteria K1..K7.
Frame: x along index from MCP (+ to tip, fingertip x~94), y toward thumb, z up.
Units mm, g, N, N*m. Every input carries a tag: calc / looked up: URL / guess.
Bases come from /home/user/cephalo-1/hand-exo/study/seed.md and widen/*.md."""
import math
g = 9.81
def lerp(x, pts):
    """piecewise-linear score from [(x, score), ...] sorted by x"""
    if x <= pts[0][0]: return pts[0][1]
    if x >= pts[-1][0]: return pts[-1][1]
    for (x0, s0), (x1, s1) in zip(pts, pts[1:]):
        if x0 <= x <= x1: return s0 + (s1 - s0) * (x - x0) / (x1 - x0)
out = []
def P(*a): s = " ".join(str(v) for v in a); print(s); out.append(s)
PETG = 1.27 * 0.75   # g/cm3 printed (seed: solid x 0.75, guess)

# ------------------------------------------------------------------ 1 MASS BUDGET
# (name, g, x_mm, zone, tag)  zone: F = distal of MCP on finger, H = hand plate, W = wrist/other
def printed(vol_mm3): return vol_mm3 / 1000 * PETG
splint_vol = (26 + 2 * 10) * 2.5 * 60          # U channel 26 mm top + 2x10 mm sides, 2.5 mm wall, 60 mm long (guess geometry)
plate_vol  = 65 * 55 * 2.5 * 1.15              # 65x55 mm dorsal plate, 2.5 mm, +15 % ribs (guess)
parts = [
 ("finger splint PETG x0-60",          printed(splint_vol), 30, "F", "calc from guessed geometry"),
 ("fingertip cup + 3 iris petals",     4.5, 85, "F", "guess"),
 ("Pololu HP 6V 298:1 motor",          9.5, 22, "F", "looked up: https://www.pololu.com/product/994/specs"),
 ("motor clamp + spline output",       3.0, 30, "F", "guess"),
 ("hex plunger + bit holder",          5.0, 75, "F", "guess (deploy.md: ~5 g rod)"),
 ("H4 bit 28 mm",                      3.0, 100, "F", "guess (seed)"),
 ("dovetail seat + module shell",      5.0, 62, "F", "iface.md option A 3+2 g (guess)"),
 ("6 pogo pins + pads",                1.0, 50, "F", "guess"),
 ("tendon cable, 2:1 pulley, spring, pawl", 1.5, 50, "F", "guess"),
 ("Bowden sheath on finger",           1.0, 50, "F", "guess"),
 ("TPU/foam liner on splint",          1.5, 30, "F", "guess"),
 ("wiring along splint",               1.5, 25, "F", "guess"),
 ("MCP hinge distal half + lock ring", 2.0, 3, "F", "guess"),
 ("proximal phalanx strap",            1.0, 25, "F", "guess"),
 ("dorsal plate PETG",                 printed(plate_vol), -40, "H", "calc from guessed geometry"),
 ("2x 20x40 foam pads",                1.5, -40, "H", "guess"),
 ("palm/thumb-web strap + Fidlock buckle", 8.0, -50, "H", "guess"),
 ("electronics block incl. 8.3 g cell",25.0, -55, "H", "guess (seed: 25 g)"),
 ("wrap servo ES08MA II",             12.0, -30, "H", "looked up (seed, getfpv)"),
 ("hinge-lock 2.2 g servo + pin",      2.7, -8, "H", "brief 2.2 g + 0.5 g pin (guess)"),
 ("MCP hinge proximal half + bushing", 3.0, -3, "H", "guess"),
 ("Bowden anchor/guide on plate",      1.0, -20, "H", "guess"),
 ("armour cover scales (look)",        6.0, -35, "H", "guess"),
 ("thumb rocker ring on middle finger + lead", 3.0, 40, "W", "guess (not on index; counted in m_t)"),
]
mf = sum(m for _, m, _, z, _ in parts if z == "F")
mh = sum(m for _, m, _, z, _ in parts if z == "H")
mo = sum(m for _, m, _, z, _ in parts if z == "W")
mt = mf + mh + mo
M_mcp = sum(m * x for _, m, x, z, _ in parts if z == "F") * g / 1e6
x_wrist = -110  # wrist crease (guess, seed)
M_wrist = sum(m * (x - x_wrist) for _, m, x, z, _ in parts) * g / 1e6
P("== 1 MASS BUDGET ==")
for n, m, x, z, t in parts: P(f"  {z} {n:42s} {m:5.1f} g  x={x:5d}  ({t})")
P(f"  m_f finger = {mf:.1f} g (calc); hand = {mh:.1f} g; other = {mo:.1f} g; m_t = {mt:.1f} g (calc)")
P(f"  M_MCP = {M_mcp:.3f} N*m (calc) vs ~0.9 N*m MCP extension capacity -> {M_mcp/0.9*100:.0f} %")
P(f"  M_wrist = {M_wrist:.3f} N*m (calc)")
P(f"  FIX for cell rule: wrist pod at x~-130 adds ~6 g strap (guess) -> m_t {mt+6:.0f} g")

# ------------------------------------------------------------------ 2 DRIVE TORQUE / SPEED
P("\n== 2 DRIVE (D1 Pololu HP 6V 298:1, DRV8830 1 A, U3V40F6 6 V) ==")
def motor(stall_Nm, free_rpm, I_stall=1.6, I_free=0.1, I_cap=1.0):
    kt = stall_Nm / (I_stall - I_free)              # N*m per A at output, linear (calc)
    T_cap = kt * (I_cap - I_free)
    rpm_01 = free_rpm * (1 - 0.1 / stall_Nm)
    return T_cap, rpm_01
for name, st, fr in (("298:1", 0.39, 100), ("150:1", 0.235, 210)):
    Tc, r = motor(st, fr)
    P(f"  {name}: stall {st} N*m (looked up pololu 994/997), 1 A cap -> {Tc:.3f} N*m (calc, I_free 0.1 A guess); rpm at 0.1 N*m = {r:.0f} (calc, linear T-n)")
T_drive, rpm01 = motor(0.39, 100)
T_backstop = 0.4  # ball-detent (design choice, guess setting)
T_drive = min(T_drive, T_backstop)
P_motor = 6 * 1.0; I_cell = P_motor / 0.85 / 3.7
P(f"  T_drive = {T_drive:.3f} N*m (calc); backstop {T_backstop} N*m above it; cell current at 1 A cap = {I_cell:.2f} A (calc, 85 % boost guess)")
# screw times
for nm, L, p in (("M3x10 into PETG", 10, 0.5), ("M2x6 into brass insert", 6, 0.4)):
    turns = L / p; t = turns / (rpm01 / 60)
    P(f"  {nm}: {turns:.0f} turns -> {t:.1f} s at {rpm01:.0f} rpm (calc) -> drive is NOT a <=5 s burst")

# ------------------------------------------------------------------ 3 REACTION PATH (plate couple)
P("\n== 3 ANCHOR: twist into dorsal plate via locked MCP hinge ==")
A_pad = 20 * 40 * 1e-6; L = 0.050; p_pre = 2e3  # pad area, couple lever (layout y +/-25), strap preload (guess)
for lim, lab in ((8e3, "8 kPa continuous"), (16e3, "16 kPa <=5 s burst")):
    T = (lim - p_pre) * A_pad * L
    P(f"  {lab}: T_anchor = ({lim/1e3:.0f}-{p_pre/1e3:.0f} kPa) x 800 mm2 x 50 mm = {T:.3f} N*m (calc)")
T_anchor = (8e3 - p_pre) * A_pad * L   # drives last >5 s, so continuous limit applies
p_at = lambda T: p_pre + T / L / A_pad
P(f"  pad pressure at 0.2 N*m = {p_at(0.2)/1e3:.1f} kPa, at T_drive = {p_at(T_drive)/1e3:.1f} kPa (calc)")
T_use = min(T_drive, T_anchor)
P(f"  T_usable = min({T_drive:.3f}, {T_anchor:.3f}) = {T_use:.3f} N*m (calc)")
# push path: fingertip cup end wall
F_push = 30; A_tip = 150e-6
P(f"  push 30 N on fingertip end wall ~150 mm2 -> {F_push/A_tip/1e3:.0f} kPa (calc) vs 200 kPa design limit; 67 N peak -> {67/A_tip/1e3:.0f} kPa (< 615 kPa PPT, > design)")
M_pitch = F_push * 0.013
P(f"  push offset z=13 mm -> pitch moment {M_pitch:.2f} N*m into locked hinge/plate (calc)")
# hinge lock must hold
P(f"  MCP hinge lock must hold T_backstop {T_backstop} N*m roll + {M_pitch:.2f} N*m pitch (calc)")

# ------------------------------------------------------------------ 4 TIP DEFLECTION
P("\n== 4 BIT-TIP LATERAL DEFLECTION (30 N push + 0.2 N*m) ==")
E = 2000.0; G = E / 2.6       # MPa (seed E; nu 0.3)
F_lat = 0.10 * F_push        # 10 % of push lateral, ~6 deg misalignment (guess)
Lb = 112.0                   # hinge to extended tip (mm)
I_z = 2.5 * 26**3 / 12       # dorsal plate dominates lateral bending (calc)
d_bend = F_lat * Lb**3 / (3 * E * I_z)
J = (26 + 2 * 10) * 2.5**3 / 3   # open U-section torsion const (calc)
theta = 0.2e3 * 60 / (G * J)     # rad over 60 mm splint
e_sc = 5.0                        # bit axis offset from shear centre (guess)
d_tors = theta * e_sc
# plate roll on foam + dorsal tissue: each pad sees dp = T/(L*A)
dp = 0.2 / L / A_pad
k_soft = 0.4 / 5e3               # mm per Pa: 0.4 mm at 5 kPa foam+tissue (guess)
roll = 2 * dp * k_soft / (L * 1e3)
d_roll = roll * 25               # bit ~25 mm above roll axis (guess)
d_lash = 0.15                    # hinge-lock backlash at tip (guess)
d_tot = d_bend + d_tors + d_roll + d_lash
P(f"  splint bending {d_bend:.2f} mm (calc, F_lat {F_lat} N guess, I={I_z:.0f} mm4)")
P(f"  splint torsion {math.degrees(theta):.1f} deg x {e_sc} mm offset = {d_tors:.2f} mm (calc, open section J={J:.0f} mm4)")
P(f"  plate roll on pads {math.degrees(roll):.2f} deg x 25 mm = {d_roll:.2f} mm (calc on guessed tissue stiffness)")
P(f"  hinge-lock lash {d_lash} mm (guess)   TOTAL = {d_tot:.2f} mm")
P("  (finger axial-roll 10-20 deg path NOT used: hinge is locked, twist bypasses finger skin)")

# ------------------------------------------------------------------ 5 STROKE / TIMES
P("\n== 5 STROKE / TIMES ==")
r_pul, th = 13, math.radians(60)
stroke = r_pul * th * 2
P(f"  tendon stroke = {r_pul} mm x {math.degrees(th):.0f} deg x 2:1 = {stroke:.1f} mm (calc) vs 27 mm needed (stowed x85 -> x112)")
P(f"  extended tip x=112 -> {112-94} mm past fingertip (calc); at x=120 it would be 26 mm (fails 20 mm rule)")
t_wrap = 0.12 * 90 / 60
v_petal = 15 * math.radians(60) / t_wrap / 1000
P(f"  wrap close {t_wrap:.2f} s (calc from 0.12 s/60deg, looked up getfpv ES08MA II); petal tip 15 mm -> {v_petal:.2f} m/s (calc) < 0.2 m/s")
# wrap stall check
T_servo = 1.6 * 0.0981; r_horn = 0.008
F_stall = T_servo / r_horn
A_pet = 3 * 12 * 15e-6
k_s = 0.3; travel_extra = 17
F_lim = k_s * travel_extra + 1.2
P(f"  servo stall cable force {F_stall:.1f} N -> {F_stall/A_pet/1e3:.0f} kPa on 540 mm2 petals IF spring bottoms (FAIL 34 kPa)")
P(f"  with non-bottoming series spring 0.3 N/mm x {travel_extra} mm over-travel: {F_lim:.1f} N -> {F_lim/A_pet/1e3:.0f} kPa (calc, pass)")
P(f"  normal squeeze 0.8-1.6 N on 540 mm2 = {0.8/A_pet/1e3:.1f}-{1.6/A_pet/1e3:.1f} kPa (calc)")

# ------------------------------------------------------------------ 6 ENERGY
P("\n== 6 ENERGY / RUNTIME ==")
need = 140; cap = 300
P(f"  session need {need} mAh incl. margins (seed calc); BT2.0 300 mAh -> {cap*0.8*0.8/(89/30):.0f} min at 89 mAh/30 min usage (calc)")
P(f"  peak cell current {I_cell:.2f} A + servo ~0.5 A (guess) = {I_cell+0.5:.1f} A vs 9 A (30C) cell rating")
# motor heating
R = 6 / 1.6; Pm = 1.0**2 * R; dT = Pm * 10 / (9.5 * 0.5)
P(f"  10 s stall at 1 A: {Pm:.2f} W in winding, ~{dT:.0f} K rise of 9.5 g motor (calc, c 0.5 J/gK guess) -> needs air gap + TPU + 40 C thermistor")

# ------------------------------------------------------------------ 7 COST
P("\n== 7 COST (USD) ==")
bom = [
 ("Pololu 298:1 HP 6V", 23.95, "looked up: https://www.pololu.com/product/994/specs"),
 ("XIAO nRF52840 Sense", 16.82, "looked up: https://robotshop.com/products/seeed-studio-xiao-nrf52840-sense"),
 ("U3V40F6 boost", 9.95, "looked up: https://www.pololu.com/product/4013"),
 ("DRV8830 breakout", 8.0, "guess"),
 ("BETAFPV BT2.0 300 mAh 8-pack", 20.0, "guess"),
 ("1S PCM + 3 A polyfuse + thermistor", 4.0, "guess"),
 ("ES08MA II servo", 8.0, "guess"),
 ("2.2 g micro servo (hinge lock)", 5.0, "guess"),
 ("Fidlock-type magnetic buckle", 12.0, "guess"),
 ("pogo pins + pads", 8.0, "guess"),
 ("magnetic 1/4 hex bit holder", 3.0, "guess"),
 ("Bowden + tendon (PTFE tube, Dyneema)", 5.0, "guess"),
 ("brass/steel hex tube + rod for spline", 8.0, "guess"),
 ("springs, ball detent, bushings, screws, inserts, magnets", 10.0, "guess"),
 ("SPDT micro switch rocker ring + wire/JST", 5.0, "guess"),
 ("foam/TPU liner + Velcro", 6.0, "guess"),
 ("laser module Picotronic DI650-1-3 1 mW", 25.0, "guess"),
 ("tester module (INA219/ADC parts)", 5.0, "guess"),
]
printed_g = (printed(splint_vol) + 4.5 + 3 + 5 + printed(plate_vol) + 6 + 12) * 3   # x3 for iterations (guess)
fil = printed_g * 0.03
cost = sum(c for _, c, _ in bom) + fil
for n, c, t in bom: P(f"  {n:52s} ${c:6.2f} ({t})")
P(f"  filament {printed_g:.0f} g x $0.03 = ${fil:.2f} (calc)   TOTAL = ${cost:.0f} (calc)")

# ------------------------------------------------------------------ 8 BUILD EFFORT / PART COUNT
P("\n== 8 BUILD EFFORT / PARTS ==")
hours = {"plate fit + straps": 8, "splint + lockable MCP hinge": 12, "iris petals + Bowden + trigger": 10,
         "plunger/spline/pawl/tendon": 12, "motor module + dovetail + pogo": 8, "wiring + dead-man SPDT brake": 8,
         "firmware (wrap, lock, soft-finish, ID, BLE, thermistor)": 15, "laser + tester modules": 6, "fit on Forest + tests": 8}
H = sum(hours.values())
for k, v in hours.items(): P(f"  {k:55s} {v:3d} h (guess)")
P(f"  total {H} h; above 20 h -> {int((H-20)//20)} deductions (calc)")
P(f"  bought parts ~{len(bom)} lines; printed parts ~12 (guess); actuators 3 (motor, wrap servo, lock servo)")

# ------------------------------------------------------------------ SCORES
P("\n== SCORES ==")
def k1():
    s = lerp(T_use, [(0.05, 3), (0.10, 5), (0.20, 8), (0.30, 10)])
    pen = (-2 if rpm01 < 100 else 0) + (-1 if rpm01 > 300 else 0)
    pen += -2 if d_tot > 1.0 else (-1 if d_tot >= 0.5 else 0)
    return max(0, s + pen), s, pen
s1, base1, pen1 = k1()
P(f"K1 T_usable {T_use:.3f} N*m -> {base1:.2f}, rpm@0.1 {rpm01:.0f}, defl {d_tot:.2f} mm, penalties {pen1} -> {s1:.2f}")
checks = {1: True, 2: True, 3: True, 4: True, 5: False, 6: True, 7: True, 8: True}
s2 = 10 * sum(checks.values()) / 8
P(f"K2 passes {sum(checks.values())}/8 (fail: 5 cell on hand plate distal of wrist crease) -> {s2:.2f}  MUST FIX BEFORE BUILD")
pts = {"auto-wrap": 2, "extend": 2, "aim": 2, "holster": 1, "look": 2, "tech": 2}
s3 = 10 * sum(pts.values()) / 12
P(f"K3 points {pts} = {sum(pts.values())}/12 -> {s3:.2f}")
a = lerp(mf, [(15, 10), (30, 7), (50, 4), (80, 0)])
b = lerp(mt, [(80, 10), (150, 7), (250, 4), (400, 0)])
p_cont = 5.0  # kPa thumb-web strap 20 mm wide, 1.5 N, r 15 mm (calc below)
P(f"   thumb-web strap p = T/(r w) = 1.5/(0.015*0.020) = {1.5/(0.015*0.020)/1e3:.1f} kPa (calc, guessed T, r, w)")
c = lerp(p_cont, [(4, 10), (8, 7), (16, 3), (34, 0)])
t_dd = 20; blocked = 3   # fist, pen pinch, write (rigid splint over PIP, cup over tip)
d = max(0, lerp(t_dd, [(10, 10), (30, 6), (60, 2), (120, 0)]) - blocked)
s4 = (a + b + c + d) / 4
P(f"K4 m_f {mf:.0f} g->{a:.2f}, m_t {mt:.0f} g->{b:.2f}, p {p_cont} kPa->{c:.2f}, don+doff {t_dd} s guess minus {blocked} blocked->{d:.2f} => {s4:.2f}")
ded = {"lockable MCP hinge alignment+lock": 1, "tendon stroke/pawl/module coupling": 1, "servo Bowden iris trigger+squeeze": 1,
       "hex plunger sliding through spline under drive": 1, "spline 0.05 mm clearance (custom precision)": 1,
       "build hours": int((H - 20) // 20)}
s5 = max(0, 10 - sum(ded.values()))
P(f"K5 deductions {ded} -> {s5}")
sw = lerp(4, [(2, 10), (5, 7), (15, 3), (30, 0)]); seat = 10; types = 8
s6 = (sw + seat + types) / 3
P(f"K6 swap 4 s (guess)->{sw:.1f}, seat passes x3 (iface calc)->{seat}, types driver/laser/tester/light (+gripper doubtful)->{types} => {s6:.2f}")
s7 = lerp(cost, [(40, 10), (80, 7), (150, 4), (300, 0)])
P(f"K7 cost ${cost:.0f} -> {s7:.2f}")
W = {1: 22, 2: 20, 3: 18, 4: 15, 5: 12, 6: 8, 7: 5}
S = {1: s1, 2: s2, 3: s3, 4: s4, 5: s5, 6: s6, 7: s7}
tot = sum(W[k] * S[k] for k in W) / 10
P(f"WEIGHTED TOTAL = {tot:.1f} / 100")
S2fix = dict(S); S2fix[2] = 10
P(f"  if cell moved to wrist pod (K2 8/8): {sum(W[k]*S2fix[k] for k in W)/10:.1f} / 100")
Tc150, r150 = motor(0.235, 210)
s1_150 = max(0, lerp(Tc150, [(0.05, 3), (0.10, 5), (0.20, 8), (0.30, 10)]) + (-2 if d_tot > 1 else -1 if d_tot >= 0.5 else 0))
P(f"  alt 150:1 motor: T {Tc150:.3f} N*m, {r150:.0f} rpm -> K1 {s1_150:.2f} (vs {s1:.2f})")
open("/home/user/cephalo-1/hand-exo/study/calc/C2/out.txt", "w").write("\n".join(out) + "\n")
