#!/usr/bin/env python3
"""C6 Switchblade Sixth Digit (BOLD): rough calc against criteria K1..K7.
Tool is NOT on the finger: a printed arm pivots on the radial edge of the dorsal plate
(pivot x=-10, y=+30, pin axis along y, flips over the top). Stowed it lies back along
plate/forearm; deployed it lies beside the index (pod y~+18, x 30-90, bit tip x~110).
Frame: x along index from MCP (+ to tip, fingertip x~94), y toward thumb, z up.
Units mm, g, N, N*m. Each input tagged: calc / looked up: URL / guess.
Bases: /home/user/cephalo-1/hand-exo/study/seed.md and widen/*.md (deploy C, wrap C, attach C)."""
import math
g = 9.81
def lerp(x, pts):
    if x <= pts[0][0]: return pts[0][1]
    if x >= pts[-1][0]: return pts[-1][1]
    for (x0, s0), (x1, s1) in zip(pts, pts[1:]):
        if x0 <= x <= x1: return s0 + (s1 - s0) * (x - x0) / (x1 - x0)
out = []
def P(*a): s = " ".join(str(v) for v in a); print(s); out.append(s)
PETG = 1.27 * 0.75   # g/cm3 printed (seed, guess)
def printed(v): return v / 1000 * PETG
ES08 = "looked up: https://www.getfpv.com/electronics/servos/emax-es08ma-ii-12g-mini-metal-gear-analog-servo-for-rc-model.html"
ES08b = "looked up: https://rees52.com/products/emax-es08ma-ii-12g-mini-metal-gear-analog-servo-for-rc-model-rs1343"

# ---------------------------------------------------------------- 0 ARM GEOMETRY
P("== 0 ARM GEOMETRY (deploy C switchblade) ==")
x_piv, y_piv = -10, 30
x_tip = 110; L_arm = x_tip - x_piv          # pivot to bit tip, 120 mm (calc)
bh, bw, t = 16.0, 14.0, 2.0                 # box section z-height, y-width, wall (guess)
A_box = bh * bw - (bh - 2*t) * (bw - 2*t)
I_lat = (bh * bw**3 - (bh-2*t) * (bw-2*t)**3) / 12      # bending in y (lateral)
I_vert = (bw * bh**3 - (bw-2*t) * (bh-2*t)**3) / 12     # bending in z
Am = (bh - t) * (bw - t); J = 4 * Am**2 * t / (2*((bh-t)+(bw-t)))
P(f"  pivot (x{x_piv}, y+{y_piv}), pin axis y; pivot->bit tip {L_arm} mm (calc); deployed tip {x_tip-94} mm past fingertip (calc)")
P(f"  arm box {bh}x{bw} wall {t} (guess): A {A_box:.0f} mm2, I_lat {I_lat:.0f}, I_vert {I_vert:.0f} mm4, J {J:.0f} mm4 (calc)")
P(f"  stowed: arm points -x, pod x-50..-110, bit nose x~-130 = 20 mm past wrist crease x-110 (guess crease) (calc)")
P(f"  swing over the top: peak height ~{L_arm+20} mm above dorsum at 90 deg (calc, 20 mm boss guess)")

# ---------------------------------------------------------------- 1 MASS
arm_struct = printed(A_box * 90)            # x-10..80 structural box (pod shell separate)
parts = [
 # zone H = on plate (wrist crease..MCP, incl. cradle cantilevered off the plate edge), A = moving arm, O = other
 ("dorsal plate PETG 65x55x2.5 +15% ribs", printed(65*55*2.5*1.15), -40, "H", "calc from guessed geometry (as C2)"),
 ("radial pivot boss + lugs + landing stop", 3.0, -10, "H", "guess"),
 ("2x 20x40 foam pads", 1.5, -40, "H", "guess"),
 ("palm strap + magnetic buckle", 8.0, -50, "H", "guess (as C2)"),
 ("TPU thumb-web + index/middle web loops (push path)", 4.0, -20, "H", "guess"),
 ("arm servo ES08MA II", 12.0, -20, "H", ES08),
 ("servo slip clutch (torque limit) washers/spring", 1.5, -10, "H", "guess"),
 ("2x MR63ZZ bearings + 3 mm steel pin", 2*0.28 + 0.8, -10, "H", "looked up: https://www.lily-bearing.com/products/mr63zz/ (0.28 g) + pin calc"),
 ("over-centre toggle latch + spring", 2.0, -5, "H", "guess"),
 ("cradle: 2.2 g servo + 3 petals + links (plate-mounted)", 8.0, 5, "H", "seed wrap 8 g (guess); servo 2.2 g brief"),
 ("electronics block incl. 8.3 g cell (ON PLATE as specified)", 25.0, -55, "H", "guess (seed 25 g)"),
 ("armour cover scales (look)", 6.0, -35, "H", "guess"),
 ("cable loop across pivot", 1.0, -10, "H", "guess"),
 ("ARM box PETG x-10..80", arm_struct, 35, "A", "calc from guessed section"),
 ("POD: Pololu HP 6V 298:1", 9.5, 55, "A", "looked up: https://www.pololu.com/product/994/specs (seed)"),
 ("POD: motor clamp + shell", 4.0, 60, "A", "guess"),
 ("POD: dovetail seat + module shell", 5.0, 70, "A", "iface.md A 3+2 g (guess)"),
 ("POD: 6 pogo pins + pads", 1.0, 70, "A", "guess"),
 ("POD: magnetic hex bit holder", 2.0, 90, "A", "guess"),
 ("POD: H4 bit 28 mm", 3.0, 100, "A", "guess (seed)"),
 ("POD: TPU sleeve + thermistor", 1.0, 60, "A", "guess"),
 ("wiring along arm", 1.5, 30, "A", "guess"),
 ("thumb rocker ring on middle finger + lead", 3.0, 40, "O", "guess (as C2)"),
]
mH = sum(m for _, m, _, z, _ in parts if z == "H")
mA = sum(m for _, m, _, z, _ in parts if z == "A")
mO = sum(m for _, m, _, z, _ in parts if z == "O")
m_f = 0.0                          # nothing carried by the finger: cradle + arm hang on the plate
m_t = mH + mA + mO
xA_dep = sum(m*x for _, m, x, z, _ in parts if z == "A") / mA
xA_sto = 2*x_piv - xA_dep          # mirrored about the pivot
x_wr = -110
def Mw(xA): return (sum(m*(x-x_wr) for _, m, x, z, _ in parts if z != "A") + mA*(xA-x_wr)) * g / 1e6
P("\n== 1 MASS BUDGET ==")
for n, m, x, z, tg in parts: P(f"  {z} {n:55s} {m:5.1f} g x={x:5.0f} ({tg})")
P(f"  m_f = {m_f:.0f} g (calc: finger bare); plate zone {mH:.1f} g; moving arm+pod {mA:.1f} g; other {mO:.1f} g")
P(f"  m_t = {m_t:.1f} g (calc)  [seed guess was ~150 g]")
P(f"  arm CoM deployed x={xA_dep:.0f}, stowed x={xA_sto:.0f} (calc)")
P(f"  M_MCP = 0 (calc); M_wrist stowed {Mw(xA_sto):.3f}, deployed {Mw(xA_dep):.3f} N*m (calc)")
P(f"  FIX cell rule: electronics to wrist pod x~-130 + 6 g strap (guess) -> m_t {m_t+6:.0f} g")

# ---------------------------------------------------------------- 2 DRIVE
P("\n== 2 DRIVE (D1 Pololu HP 6V 298:1, DRV8830 1 A cap, U3V40F6 6 V) ==")
def motor(st, fr, Is=1.6, I0=0.1, Ic=1.0):
    kt = st / (Is - I0); return kt*(Ic - I0), fr*(1 - 0.1/st)
T_drive, rpm01 = motor(0.39, 100)
T150, r150 = motor(0.235, 210)
P(f"  298:1 stall 0.39 N*m (seed, pololu 994) -> 1 A cap {T_drive:.3f} N*m, rpm@0.1 = {rpm01:.0f} (calc, linear T-n, I_free 0.1 A guess)")
P(f"  alt 150:1 stall 0.235 -> {T150:.3f} N*m, rpm@0.1 = {r150:.0f} (calc)")
for nm, Ls, p in (("M3x10 into PETG", 10, 0.5), ("M2x6 into brass insert", 6, 0.4)):
    P(f"  {nm}: {Ls/p:.0f} turns -> {Ls/p/(rpm01/60):.1f} s at {rpm01:.0f} rpm (calc) -> NOT a <=5 s burst, 8 kPa rule applies")
I_cell = 6*1.0/0.85/3.7
P(f"  cell current at 1 A motor cap {I_cell:.2f} A (calc, 85 % boost guess)")

# ---------------------------------------------------------------- 3 REACTION PATHS
P("\n== 3 REACTION PATHS (arm root -> plate -> hand) ==")
A_pad = 20*40e-6; Lc = 0.050; p_pre = 2e3
T_anc8 = (8e3 - p_pre) * A_pad * Lc; T_anc16 = (16e3 - p_pre) * A_pad * Lc
T_use = min(T_drive, T_anc8)
P(f"  TWIST about x: pads 20x40 at y+/-25 (L 50 mm): T_anchor 8 kPa = {T_anc8:.3f}, 16 kPa = {T_anc16:.3f} N*m (calc)")
P(f"  T_usable = min({T_drive:.3f}, {T_anc8:.3f}) = {T_use:.3f} N*m (calc); pad p at T_drive {(p_pre+T_drive/Lc/A_pad)/1e3:.1f} kPa")
s_brg = 0.020
P(f"  pivot: twist about x is a moment across the y-pin: {T_drive:.3f}/{s_brg*1e3:.0f} mm bearing span = {T_drive/s_brg:.1f} N per bearing (calc)")
F_push = 30.0; F_pk = 67.0
e_z = 0.008
P(f"  PUSH 30 N along arm: line {e_z*1e3:.0f} mm below pin -> {F_push*e_z:.2f} N*m onto landing stop (design sense), 67 N -> {F_pk*e_z:.2f} N*m (calc); servo carries 0")
P(f"  pin 3 mm double shear at 67 N: {F_pk/(2*math.pi*1.5**2):.1f} MPa (calc) trivial")
# axial push from plate into body: finger is bare, so the push has to go plate -> straps -> hand
y_push, y_tw, y_im = 18, 35, -10
F_tw = F_push * (y_push - y_im) / (y_tw - y_im); F_im = F_push - F_tw
def loop_p(F, r=0.015, w=0.020): return (F/2) / (r*w)
P(f"  AXIAL push into hand, no fingertip cup: split between thumb-web loop (y+{y_tw}) and index/middle web loop (y{y_im}) to balance yaw")
P(f"    thumb web {F_tw:.1f} N -> {loop_p(F_tw)/1e3:.0f} kPa; index/middle web {F_im:.1f} N -> {loop_p(F_im)/1e3:.0f} kPa (calc, 2 legs, r15 w20 as C4)")
P(f"    -> FAILS 16 kPa burst (and drive is >5 s). At 15 N push (0.1 N*m level): {loop_p(F_tw/2)/1e3:.0f} kPa worst")
P(f"    FIX as C4: wrist cuff + hinged link, 14.2 kPa during push (C4 calc), +~25 g (guess), still >5 s")
F_lat = 0.1 * F_push
M_yaw = F_lat * L_arm/1e3 + F_push * 0.0
P(f"  NOT SCORED (as C2/C4): plate yaw from 3 N lateral at {L_arm} mm = {M_yaw:.2f} N*m on skin-held plate")
m_dep = mA/1000*g*(xA_dep - (-40))/1e3
P(f"  deployed arm weight pitch on plate (palm down): {m_dep:.3f} N*m -> {m_dep/0.04/A_pad/1e3:.1f} kPa extra on front pads (calc, 40 mm x-spacing)")

# ---------------------------------------------------------------- 4 TIP DEFLECTION
P("\n== 4 BIT-TIP LATERAL DEFLECTION (3 N lateral = 10 % of 30 N push, guess as C2; + 0.2 N*m) ==")
E = 2000.0; G = E/2.6
d_bend = F_lat * L_arm**3 / (3*E*I_lat)
d_bend_z = F_lat * L_arm**3 / (3*E*I_vert)
d_brg = 2*0.01/(s_brg*1e3) * L_arm          # 0.01 mm radial play each MR63 (guess), span 20 mm
d_latch = 0.15                               # preloaded toggle lash at tip (guess)
theta = 0.2e3 * L_arm / (G*J); d_tors = theta * 3.0
dp = 0.2/Lc/A_pad; roll = 2*dp*(0.4/5e3)/(Lc*1e3); d_roll = roll * math.hypot(18, 5)
d_tot = d_bend + d_brg + d_latch + d_tors + d_roll
P(f"  arm bending (y) {d_bend:.2f} mm [z: {d_bend_z:.2f}] (calc, PETG E 2 GPa)")
P(f"  pivot bearing play 2x0.01 mm / 20 mm span x {L_arm} mm = {d_brg:.2f} mm (calc, play guess)")
P(f"  over-centre latch lash {d_latch} mm at tip (guess, preloaded toggle)")
P(f"  arm torsion {math.degrees(theta):.2f} deg x 3 mm offset = {d_tors:.2f} mm (calc)")
P(f"  plate roll {math.degrees(roll):.2f} deg x 19 mm = {d_roll:.2f} mm (calc, C2 tissue guess)")
P(f"  TOTAL = {d_tot:.2f} mm (calc); no finger-friction path (finger bare)")
P(f"  arm root bending at 3x(3 N x 120 mm): {3*F_lat*L_arm/(I_lat/(bw/2)):.1f} MPa vs 15 MPa (calc) pass")

# ---------------------------------------------------------------- 5 STROKE / TIMES / SWING
P("\n== 5 DEPLOY SWING / WRAP ==")
t60 = 0.10   # s/60 deg at 6 V (looked up rees52/getfpv)
t_sw = t60 * 3
I_arm = (mA - arm_struct)/1000 * (0.075)**2 + arm_struct/1000 * (0.09)**2 / 3
w_avg = math.pi / t_sw; v_tip = w_avg * L_arm/1e3
alpha = w_avg / (t_sw/4)
T_need = I_arm*alpha + mA/1000*g*(xA_dep - x_piv)/1e3
T_srv = 2.0 * 0.0981
KE = 0.5 * I_arm * (1.5*w_avg)**2
P(f"  180 deg flip {t_sw:.2f} s no-load at 6 V (calc from 0.10 s/60 deg, {ES08b}); loaded ~0.4 s (guess)")
P(f"  arm inertia {I_arm*1e6:.0f} kg*mm2 (calc); avg tip speed {v_tip:.2f} m/s, peak ~{1.5*v_tip:.1f} m/s (calc)")
P(f"  servo torque needed ~{T_need:.3f} N*m (accel + gravity) vs 2.0 kg*cm = {T_srv:.3f} N*m at 6 V ({ES08b}) -> {T_need/T_srv*100:.0f} %")
P(f"  slip clutch set ~0.08 N*m -> {0.08/(L_arm/1e3):.1f} N static at tip; tip KE at peak {KE*1e3:.0f} mJ (calc) - low energy, but bit point near face")
P(f"  servo stall (failed clutch) {T_srv:.3f} N*m -> {T_srv/(L_arm/1e3):.1f} N at tip (calc)")
P(f"  landing beside index: pod inner face to finger side ~{18-7-10} mm (calc: y18 - 7 half-pod - 10 half-finger) -> closing rigid edge at ~1 m/s")
t_wrap = 0.10 * 1.5
T22 = 0.1 * 0.0981; F22 = T22/0.008; A_pet = 3*12*15e-6
P(f"  cradle: 2.2 g servo ~0.1 kg*cm (brief) on 8 mm horn -> stall {F22:.2f} N on 540 mm2 = {F22/A_pet/1e3:.1f} kPa (calc) -> naturally safe; squeeze target 0.8-1.6 N marginal")
P(f"  cradle close ~0.15-0.2 s (guess), petal tip speed < 0.2 m/s (guess)")

# ---------------------------------------------------------------- 6 ENERGY
P("\n== 6 ENERGY / RUNTIME ==")
flips = 2*(20 + 5 + 5)        # deploy+stow per screw or module use (guess)
mAh_sw = flips * 0.4 * 0.5 / 3.6
P(f"  session base 89 mAh / 140 mAh with margins (seed) + {flips} flips x 0.4 s x 0.5 A = {mAh_sw:.1f} mAh (calc, 0.5 A guess)")
P(f"  BT2.0 300 mAh (seed looked up betafpv) -> {300*0.8*0.8/((89+mAh_sw)/30):.0f} min (calc)")
P(f"  peak {I_cell:.2f} A motor; servo never with motor (firmware) vs 9 A rating")
R = 6/1.6; dT = 1.0**2*R*10/(9.5*0.5)
P(f"  10 s stall 1 A: {R:.2f} W, ~{dT:.0f} K rise in 9.5 g motor (calc) -> pod sits ~1 mm from index side: air gap + TPU + 40 C lockout")

# ---------------------------------------------------------------- 7 COST
P("\n== 7 COST (USD) ==")
bom = [
 ("Pololu 298:1 HP 6V", 23.95, "looked up: https://www.pololu.com/product/994/specs (C2)"),
 ("XIAO nRF52840 Sense (IMU for clear-zone)", 16.82, "looked up: https://robotshop.com/products/seeed-studio-xiao-nrf52840-sense (C2)"),
 ("U3V40F6 boost", 9.95, "looked up: https://www.pololu.com/product/4013"),
 ("DRV8830 breakout", 8.0, "guess"),
 ("BETAFPV BT2.0 300 mAh pack", 20.0, "guess (as C2)"),
 ("1S PCM + 3 A polyfuse + thermistor", 4.0, "guess"),
 ("ES08MA II servo", 16.49, "looked up: https://racedayquads.com/products/emax-es08ma-ii-12g-analog-metal-gear-servo"),
 ("2.2 g micro servo (cradle)", 5.0, "guess"),
 ("magnetic buckle", 12.0, "guess (as C2)"),
 ("MR63ZZ bearings 10-pack + 3 mm pin", 6.0, "guess"),
 ("pogo pins + pads", 8.0, "guess"),
 ("magnetic hex bit holder", 3.0, "guess"),
 ("springs, toggle, clutch washers, screws, inserts, magnets", 10.0, "guess"),
 ("SPDT rocker ring + wire/JST + cradle microswitch", 6.0, "guess"),
 ("TPU web loops, foam liner, Velcro", 6.0, "guess"),
 ("laser Picotronic DI650-1-3 1 mW", 25.0, "guess (as C2)"),
 ("tester module (INA219/ADC parts)", 5.0, "guess"),
]
printed_g = (printed(65*55*2.5*1.15) + 3 + arm_struct + 4 + 5 + 6 + 4.5 + 2) * 3
fil = printed_g * 0.03
cost = sum(c for _, c, _ in bom) + fil
for n, c, tg in bom: P(f"  {n:58s} ${c:6.2f} ({tg})")
P(f"  filament {printed_g:.0f} g (x3 iterations, guess) x $0.03 = ${fil:.2f}   TOTAL = ${cost:.0f} (calc)")

# ---------------------------------------------------------------- 8 BUILD
P("\n== 8 BUILD EFFORT / PARTS ==")
hours = {"plate + palm strap + web loops fit": 10, "arm, bearings, over-centre latch, landing stop": 14,
         "servo mount + slip clutch + current limit": 6, "cradle petals + 2.2 g servo + press switch": 10,
         "pod: motor, bit holder, dovetail, pogo": 8, "wiring incl. 180 deg cable loop + dead-man brake": 8,
         "firmware: arm sequence, IMU clear-zone, cradle, drive limit, ID, BLE, thermistor": 16,
         "laser + tester modules": 6, "fit on Forest + swing/push tests": 10}
H = sum(hours.values())
for k, v in hours.items(): P(f"  {k:78s} {v:3d} h (guess)")
P(f"  total {H} h -> {int((H-20)//20)} deductions (calc)")
P(f"  actuators 3 (drive motor, arm servo, cradle servo); bought lines {len(bom)}; printed parts ~9 (guess)")

# ---------------------------------------------------------------- SCORES
P("\n== SCORES ==")
base1 = lerp(T_use, [(0.05,3),(0.10,5),(0.20,8),(0.30,10)])
pen1 = (-2 if rpm01 < 100 else 0) + (-1 if rpm01 > 300 else 0) + (-2 if d_tot > 1.0 else -1 if d_tot >= 0.5 else 0)
s1 = max(0, base1 + pen1)
P(f"K1 T_usable {T_use:.3f} N*m -> {base1:.2f}; rpm@0.1 {rpm01:.0f}; defl {d_tot:.2f} mm; pen {pen1} -> {s1:.2f}")
b150 = lerp(min(T150, T_anc8), [(0.05,3),(0.10,5),(0.20,8),(0.30,10)]) + (-1 if d_tot >= 0.5 else 0)
P(f"   alt 150:1: T {T150:.3f}, {r150:.0f} rpm -> {b150:.2f}")
checks = [
 (1, True,  "plate buckle + cradle bias-open/pull tab; arm not on finger, slide off ~6 s (guess)"),
 (2, True,  f"cradle 2.2 g servo stall {F22/A_pet/1e3:.1f} kPa; arm servo never squeezes"),
 (3, True,  "SPDT rocker in series with DRV8830 enable, release = brake (design, power.md)"),
 (4, False, f"arm rigid on plate: dead battery -> cradle opens, index curls, latched arm tip ~85 mm past fist front; 120 mm swing only gated by momentary press + firmware IMU"),
 (5, False, "electronics/cell on plate distal of wrist crease (as specified)"),
 (6, True,  "pod beside index: 1 mm air gap + TPU sleeve + 40 C thermistor lockout (design)"),
 (7, True,  "Class 2 1 mW, DET + pull-down, arrives OFF"),
 (8, False, "arm lands beside index/thumb web at ~1 m/s, rigid edge, ~1 mm gap"),
]
for n, ok, why in checks: P(f"   {'PASS' if ok else 'FAIL'}  {n} {why}")
npass = sum(ok for _, ok, _ in checks); s2 = 10*npass/8
P(f"K2 {npass}/8 -> {s2:.2f}  MUST FIX BEFORE BUILD (check 5)")
P(f"   fixed variant: wrist pod (5) + TPU bumper and stop keeping pod >=12 mm off skin, slow last 30 deg (8) -> 7/8 = 8.75; check 4 is inherent")
pts = {"auto-wrap": 2, "extend": 1, "aim": 1, "holster": 1, "look": 2, "tech": 2}
s3 = 10*sum(pts.values())/12
P(f"K3 points {pts} = {sum(pts.values())}/12 -> {s3:.2f}")
P("   extend=1: servo flip beside (y+18) not along the finger, armed by a press, not by straightening; aim=1: plate-fixed, finger is sight line")
p_cont = loop_p(3.0)/1e3   # 1.5 N per leg preload on web loop (guess)
a = lerp(m_f, [(15,10),(30,7),(50,4),(80,0)])
b = lerp(m_t, [(80,10),(150,7),(250,4),(400,0)])
c = lerp(p_cont, [(4,10),(8,7),(16,3),(34,0)])
t_dd = 15; blocked = 1
d = max(0, lerp(t_dd, [(10,10),(30,6),(60,2),(120,0)]) - blocked)
s4 = (a+b+c+d)/4
P(f"K4 m_f {m_f:.0f} g->{a:.1f}, m_t {m_t:.0f} g->{b:.2f}, p_c {p_cont:.1f} kPa (web loop preload)->{c:.2f}, don+doff {t_dd} s (guess) -{blocked} (pen pinch/write vs thumb-web loop, guess)->{d:.2f} => {s4:.2f}")
P("   note: stowed arm runs 20 mm past wrist crease -> wrist extension limited to ~40 deg (guess)")
ded = {"bench: arm lash/stiffness + over-centre latch under 30-67 N": 1,
       "bench: cradle press trigger + 2.2 g servo petals squeeze": 1,
       "bench: push path via web loops / plate yaw on skin": 1,
       "build hours": int((H-20)//20)}
s5 = max(0, 10 - sum(ded.values()))
P(f"K5 deductions {ded} -> {s5}  (no precision parts: bought MR63 bearings; all hobby-source parts)")
sw = lerp(4, [(2,10),(5,7),(15,3),(30,0)]); seat = 10; types = 8
s6 = (sw+seat+types)/3
P(f"K6 swap 4 s (guess, as C2 dovetail; arm-tip seat reachable deployed) ->{sw:.1f}, seat A passes x3 (iface calc) ->{seat}, types driver/laser/tester/light ->{types} => {s6:.2f}")
s7 = lerp(cost, [(40,10),(80,7),(150,4),(300,0)])
P(f"K7 cost ${cost:.0f} -> {s7:.2f}")
W = {1:22,2:20,3:18,4:15,5:12,6:8,7:5}; S = {1:s1,2:s2,3:s3,4:s4,5:s5,6:s6,7:s7}
tot = sum(W[k]*S[k] for k in W)/10
P(f"WEIGHTED TOTAL = {tot:.1f} / 100")
Sf = dict(S); Sf[2] = 8.75; Sf[4] = (a + lerp(m_t+6, [(80,10),(150,7),(250,4),(400,0)]) + c + d)/4
P(f"  with fixes (wrist pod +6 g, landing bumper): {sum(W[k]*Sf[k] for k in W)/10:.1f} / 100")
open("/home/user/cephalo-1/hand-exo/study/calc/C6/out.txt", "w").write("\n".join(out) + "\n")
