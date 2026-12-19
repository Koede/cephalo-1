#!/usr/bin/env python3
"""C5 Knuckle Bevel Smart Driver (BOLD): rough calc against criteria K1..K7.
Frame: x along index from MCP (+ to tip, fingertip x~94), y toward thumb, z up; here z=0 = dorsal skin
over the finger (reading of the brief frame), anatomical MCP flexion axis at z~-12 (guess).
Units mm, g, N, N*m. Each input carries a tag: calc / looked up: URL / guess.
Bases: ../../seed.md, ../../widen/*.md. Peer scripts C1-C3 used for shared models (plate couple, pads)."""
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
PETG = 1.27 * 0.75                     # g/cm3 printed (seed guess: solid x 0.75)
def printed(v_mm3): return v_mm3 / 1000 * PETG
X_WRIST = -110                          # wrist crease (seed guess)
URL_GM = "looked up: https://ca.robotshop.com/products/ipower-gm2804-gimbal-motor-w-as5048a-encoder + https://iflight-rc.eu/en/products/ipower-gm2804-gimbal-motor-w-encoder (search snippets; iflight/robotshop pages not fetchable here)"

# ============================================================ 0 GEOMETRY CHECK (the bevel/hinge/shaft triangle)
P("== 0 GEOMETRY: bevel axes must intersect -> hinge pin must sit on the shaft line ==")
z_shaft, z_mcp = 12.0, -12.0           # layout z~+12 (seed); MCP centre ~12 mm under dorsal skin (guess)
d_off = z_shaft - z_mcp
slack = 100 - 94                        # sleeve end x100 vs fingertip x94 (layout)
th_max = math.degrees(math.asin(slack / d_off))
P(f"  straight bevel needs pinion axis (y) to intersect shaft axis (x): hinge pin at z=+{z_shaft:.0f}, i.e. {d_off:.0f} mm above the anatomical MCP axis (calc)")
for th in (15, 30, 60, 80):
    r = math.radians(th)
    P(f"   MCP flex {th:2d} deg: finger slides {d_off*math.sin(r):5.1f} mm distal and {d_off*(1-math.cos(r)):4.1f} mm down relative to carrier (calc, 2-hinge offset model)")
P(f"  with fingertip {slack} mm short of sleeve end, flexion inside the sleeve is limited to ~{th_max:.0f} deg (calc) -> fist/mug impossible while inserted;")
P("  fixes: (a) prismatic slide between hinge and sleeve (+1 mechanism) or (b) lateral hinge coaxial with the anatomical axis, bevel on the radial side,")
P("  shaft along the radial side of the finger at z~-10 (bit 15 mm off the finger line, blocks thumb pinch when inserted). Stowed state = carrier flipped up, finger out.")

# ============================================================ 1 MASS BUDGET
tube = math.pi / 4 * (14**2 - 10**2) * 100          # carrier tube OD14/ID10 x 100 mm (guess geometry)
plate_vol = 65 * 55 * 2.5 * 1.15                     # as C2/C3 (guess geometry)
sleeve_grains = 7.5 * 0.35                           # 7.5 mL annulus (wrap.md calc) x coffee 0.35 g/cm3 bulk (guess)
sleeve_film = 2 * math.pi * 20 * 45 * 0.3 / 1000 * 1.21   # 2 walls TPU 0.3 mm, ~20 mm dia x 45 mm (guess)
parts = [
 # zone F: distal of MCP, carried by finger with hinge free
 ("F", "carrier tube PETG OD14/ID10 x100 + bosses", printed(tube) + 2.0, 50, "calc from guessed geometry"),
 ("F", "driven bevel steel m0.8 z20",           2.5, 6, "guess"),
 ("F", "2x 684ZZ bearings 4x9x4",               2.4, 25, "guess 1.2 g each"),
 ("F", "steel shaft 4 mm x 45",                 math.pi*4*45*7.85/1000, 22, "calc (steel 7.85)"),
 ("F", "hinge distal half + lock disc",         2.0, 3, "guess"),
 ("F", "iface C carrier half: mag pogo + 2 pins + latch", 4.0, 60, "iface.md C 4 g (guess)"),
 ("F", "driver module: shell, spline nut, hex plunger, spring, pawl", 10.0, 72, "deploy.md plunger ~5 g + 5 g shell (guess)"),
 ("F", "H4 bit 28 mm",                          3.0, 100, "guess (seed)"),
 ("F", "deploy tendon + return spring + pulley", 1.0, 40, "guess"),
 ("F", "jamming sleeve grains",                 sleeve_grains, 78, "calc 7.5 mL x 0.35 g/cm3 (guess bulk)"),
 ("F", "jamming sleeve TPU walls",              sleeve_film, 78, "calc from guessed geometry"),
 ("F", "sleeve rigid cup PETG + filter + fitting", 3.5, 78, "guess"),
 ("F", "vacuum tube + 6-wire flex along carrier", 1.5, 45, "guess"),
 ("F", "carrier armour shells (look)",          3.0, 50, "guess"),
 # zone H: wrist crease .. MCP
 ("H", "dorsal plate PETG",                     printed(plate_vol), -50, "calc from guessed geometry (C2)"),
 ("H", "2x 20x40 foam pads",                    1.5, -45, "guess"),
 ("H", "palm/thumb-web strap + one-hand magnetic buckle", 8.0, -50, "guess"),
 ("H", "GM2804 gimbal BLDC + AS5048A encoder",  51.0, 0, URL_GM + " (42.3 g bare / 51 g with encoder housing)"),
 ("H", "printed 5:1 planetary + housing",       8.0, 0, "guess"),
 ("H", "bevel pinion steel m0.8 z20",           2.5, 0, "guess"),
 ("H", "hinge proximal half + 2x MR83 bearings", 3.0, 0, "guess"),
 ("H", "hinge lock: 2.2 g servo + 2 mm steel pin", 2.7, -8, "brief 2.2 g + 0.5 g (guess)"),
 ("H", "motor/gear bracket + gear cover",       5.0, -5, "guess"),
 ("H", "ZR320-02PM pump",                       15.0, -40, "guess (wrap.md gives flow/current only)"),
 ("H", "NO valve (Adafruit FA0520E class 6 V)", 6.0, -35, "guess (wrap.md 5-10 g)"),
 ("H", "vacuum pressure sensor",                1.0, -35, "guess"),
 ("H", "push sensor: sprung shaft stop + hall", 1.0, -5, "guess"),
 ("H", "SparkFun TMC6300 board",                2.0, -60, "guess"),
 ("H", "U3V40F9 9 V boost",                     2.0, -60, "guess"),
 ("H", "electronics block (MCU, cell 8.3 g, PCM, fuse, wiring)", 25.0, -40, "seed 25 g (guess); layout puts cell on plate"),
 ("H", "dorsal armour + LED arc",               8.0, -45, "guess"),
 ("O", "rocker ring (arm/dead-man) on middle finger", 3.0, 40, "guess"),
]
Z = lambda z: sum(m for zz, _, m, _, _ in parts if zz == z)
mf, mh, mo = Z("F"), Z("H"), Z("O")
mt = mf + mh + mo
M_mcp = sum(m * x for z, _, m, x, _ in parts if z == "F") * g / 1e6
M_wr = sum(m * (x - X_WRIST) for z, _, m, x, _ in parts if z in "FHO") * g / 1e6
P("\n== 1 MASS BUDGET ==")
for z, n, m, x, t in parts: P(f"  {z} {n:56s} {m:5.1f} g  x={x:4d}  ({t})")
P(f"  m_f = {mf:.1f} g (seed guessed ~25 g); m_hand = {mh:.1f} g; other = {mo:.1f} g; m_t = {mt:.1f} g (seed guessed ~180 g) (calc)")
P(f"  M_MCP (finger holds carrier, hinge free) = {M_mcp:.3f} N*m = {M_mcp/0.9*100:.0f} % of ~0.9 N*m extension capacity (calc)")
P(f"  M_wrist = {M_wr:.3f} N*m (calc); fix for K2 check 5 moves the 25 g block to a wrist band at x~-130: +6 g band (guess)")
mt_fix = mt + 6

# ============================================================ 2 DRIVE
P("\n== 2 DRIVE: GM2804 (FOC, SimpleFOC) -> printed 5:1 planetary -> steel bevel 1:1 at hinge -> shaft ==")
R_ll = 9.0          # ohm, iFlight (robotshop says 5.57) -> conservative
V_nl, n_nl = 10.0, 1700.0   # iFlight no-load 1602-1771 rpm; robotshop lists 10 V
ke = V_nl / (n_nl * 2 * math.pi / 60)                # V*s/rad ~ N*m/A (DC-equivalent)
V = 9.0             # U3V40F9 boost; TMC6300 2-11 V (looked up sparkfun)
i_pl, eta = 5, 0.85 * 0.95                           # planetary eff 0.85, bevel 0.95 (guess)
I_st = V / R_ll
T_m_st = ke * I_st
T_bit_st = T_m_st * i_pl * eta
n_bit_free = V / ke * 60 / (2 * math.pi) / i_pl
LIMIT = 0.20                                          # firmware torque limit, N*m at bit (guess setting)
T_drive = min(T_bit_st, LIMIT, 0.30)
def rpm_at(Tb): return n_bit_free * max(0, 1 - (Tb / (i_pl * eta)) / T_m_st)
rpm01 = rpm_at(0.1)
P(f"  ke = {ke:.4f} N*m/A (calc from {n_nl:.0f} rpm @ {V_nl:.0f} V no-load, {URL_GM})")
P(f"  stall at {V:.0f} V: {I_st:.2f} A x ke = {T_m_st:.4f} N*m motor -> {T_bit_st:.3f} N*m at bit (calc, eff {eta:.2f} guess)")
P(f"  (with robotshop 5.57 ohm it would be {ke*V/5.57*i_pl*eta:.3f} N*m; iFlight 'load torque 250-350 g*cm' = 0.025-0.034 N*m is consistent with ~half stall)")
P(f"  T_drive = min(stall chain {T_bit_st:.3f}, limiter {LIMIT}) = {T_drive:.3f} N*m (calc); bit free speed {n_bit_free:.0f} rpm, at 0.1 N*m {rpm01:.0f} rpm (calc)")
P(f"  TMC6300 1.4 A RMS / 2 A peak (looked up: https://www.sparkfun.com/sparkfun-brushless-motor-driver-3-phase-tmc6300.html) vs {I_st:.2f} A stall -> OK")
Pin_st = V * I_st / 0.85
P(f"  cell current at seat/stall: {V:.0f} V x {I_st:.2f} A / 0.85 / 3.7 V = {Pin_st/3.7:.2f} A (calc); U3V40F9 3.5 A cont (looked up: https://www.pololu.com/product/4015)")
P(f"   -> a 3 A-hold polyfuse sits right at this; use 4 A hold or a boost input limit")
for nm, L, p in (("M3x10 into PETG", 10, 0.5), ("M2x6 into brass insert", 6, 0.4)):
    t = L / p / (rpm01 / 60); P(f"  {nm}: {L/p:.0f} turns at {rpm01:.0f} rpm -> {t:.1f} s (calc)")
# gear strength
for mat, allow in (("steel", 150.0), ("PETG printed", 15.0)):
    Ft = 0.3 / 0.008; s = Ft / (3 * 0.8 * 0.32)
    P(f"  bevel m0.8 z20 (r 8 mm), face 3 mm, 0.3 N*m: Ft {Ft:.1f} N, Lewis {s:.0f} MPa vs {mat} {allow:.0f} MPa -> {'OK' if s < allow else 'FAIL: buy metal'} (calc, Y 0.32 guess)")
Ft_pl = (T_drive / eta) / 5 / (0.004 * 3)
P(f"  printed planetary sun r 4 mm, 3 planets: {Ft_pl:.1f} N per mesh, Lewis {Ft_pl/(6*0.8*0.3):.1f} MPa vs 15 MPa PETG -> OK (calc)")
# hinge reaction of the bevel: carrier sees moment about hinge = pinion torque
M_y = T_drive / 1.0
P(f"  bevel reaction on carrier about the hinge = T_bit / ratio = {M_y:.2f} N*m (calc, r x F at mesh) -> hinge MUST be locked to drive;")
F_pin = M_y / 0.006
P(f"   lock pin 2 mm steel at r 6 mm: {F_pin:.0f} N, shear {F_pin/(math.pi):.1f} MPa, PETG bearing {F_pin/(2*4):.1f} MPa (calc) -> OK")
P(f"   lock-release fault mid-drive: finger gets {M_y:.2f} N*m = {M_y/0.9*100:.0f} % of MCP extension capacity -> resistible; hinge-angle sensor must stop drive")
P(f"  axial push: shaft line passes through hinge pin -> 30 N push gives ZERO moment about the hinge (calc, geometry)")
P(f"  bevel orbit: carrier swing phi with pinion held spins bit by phi (1:1); max ~{th_max:.0f} deg while inserted, harmless")

# ============================================================ 3 ANCHOR / REACTION PATH
P("\n== 3 ANCHOR: twist -> bevel mesh + hinge -> plate couple on dorsum; push -> fingertip end wall in frozen sleeve ==")
A_pad, Lc, p_pre = 20 * 40e-6, 0.050, 2e3            # as C2/C3 (pads 20x40, y +/-25, preload 2 kPa guess)
T_plate8 = (8e3 - p_pre) * A_pad * Lc
T_plate16 = (16e3 - p_pre) * A_pad * Lc
k_finger = 0.2 / 15.0                                  # N*m/deg, finger roll 10-20 deg at 0.2 (criteria)
P(f"  plate couple at 8 kPa: {T_plate8:.3f} N*m; at 16 kPa (<=5 s drive) {T_plate16:.3f} N*m (calc)")
P(f"  M2x6 run-down {6/0.4/(rpm01/60):.1f} s, M3x10 {10/0.5/(rpm01/60):.1f} s -> M3x10 exceeds 5 s, so the 8 kPa figure governs")
roll_deg = math.degrees(2 * (0.2 / Lc / A_pad) * (0.4 / 5e3) / (Lc * 1e3))   # C2/C3 pad model at 0.2 N*m
k_plate = 0.2 / roll_deg
share = k_finger / (k_finger + k_plate)
T_anchor = T_plate8 / (1 - share)
P(f"  plate roll at 0.2 N*m {roll_deg:.2f} deg (C2 pad model); finger-in-sleeve shape path in parallel takes {share*100:.0f} % (calc)")
T_use = min(T_drive, T_anchor)
P(f"  T_anchor = {T_anchor:.3f} N*m (calc) -> T_usable = min({T_drive:.3f}, {T_anchor:.3f}) = {T_use:.3f} N*m")
A_tip = 250e-6
P(f"  push via frozen conformal cup, fingertip end ~250 mm2 (guess): 30 N -> {30/A_tip/1e3:.0f} kPa, 67 N peak -> {67/A_tip/1e3:.0f} kPa vs 200 kPa design (calc) -> peak over design, < 615 PPT")
P(f"  wrap skin pressure: vacuum pulls inner wall onto grains (wrap.md) -> squeeze ~0; press-in residual 5 N / 2000 mm2 = {5/2000*1e3:.1f} kPa (calc, guess area)")

# ============================================================ 4 TIP DEFLECTION
P("\n== 4 BIT-TIP LATERAL DEFLECTION (30 N push, 10 % side load, + 0.2 N*m) ==")
E_p, E_s = 2000.0, 200000.0
I_tube = math.pi / 64 * (14**4 - 10**4); I_sh = math.pi / 64 * 4**4
EI = E_p * I_tube + E_s * I_sh
F_lat, Lb = 0.10 * 30, 112.0
d_bend = F_lat * Lb**3 / (3 * EI)
d_spline = 0.15                                         # deploy.md calc, 0.05 mm clearance
e_roll = math.hypot(22, 12)                             # bit axis offset from pad-couple centre (guess)
d_roll = math.radians(roll_deg * (1 - share)) * e_roll
d_lock = 0.15                                           # hinge lock lash, as C3 (guess)
d_hinge = 2 * 0.01 / 20 * Lb                            # bearings 0.01 mm radial play over 20 mm span (guess)
d_tot = d_bend + d_spline + d_roll + d_lock + d_hinge
P(f"  carrier+shaft cantilever from hinge (sleeve support ignored) EI {EI:.2e} N*mm2: {d_bend:.2f} mm (calc)")
P(f"  spline play {d_spline} mm (deploy.md calc); plate roll x {e_roll:.0f} mm offset {d_roll:.2f} mm; lock lash {d_lock} mm (guess); hinge bearing play {d_hinge:.2f} mm")
P(f"  TOTAL {d_tot:.2f} mm (calc) -> {'-2' if d_tot > 1 else ('-1' if d_tot >= 0.5 else '0')}")

# ============================================================ 5 STROKE / TIMES / EDGE SPEEDS
P("\n== 5 STROKE / TIMES ==")
r_t, ang = 13.0, 60.0
stroke = r_t * math.radians(ang) * 2
P(f"  deploy G tendon on HINGE angle: carrier swing last {ang:.0f} deg from stow to point, r {r_t} mm, 2:1 -> {stroke:.0f} mm stroke (calc); bit x85->x112, tip {112-94} mm past fingertip")
P(f"   with finger in sleeve only {th_max:.0f} deg swing -> {r_t*math.radians(th_max)*2:.0f} mm, so tendon cannot retract the bit by curling (pawl + flip-up stow retracts)")
P(f"  freeze: 3 mL air at 1.8 L/min -> {3e-3/1.8*60:.2f} s ideal, ~0.5 s real (wrap.md guess); vent through NO valve ~0.3 s (guess)")
P(f"  powered closing edges: none (sleeve soft, carrier moved by finger, lock pin enclosed)")
J = 0.5 * 0.020 * 0.0175**2                             # 20 g rotor ring at r 17.5 mm (guess)
b = ke**2 / R_ll
P(f"  hardware short-brake (low sides on): tau = J/b = {J:.1e}/{b:.2e} = {J/b*1e3:.1f} ms (calc) -> stop <20 ms")
P_st = V * I_st
dT = P_st * 10 / (15 * 0.45)
P(f"  10 s stall heat: {P_st:.1f} W x 10 s into ~15 g stator (c 0.45) = +{dT:.0f} K stator (calc) -> needs 1 mm gap + TPU liner + 40 C thermistor lockout")

# ============================================================ 6 ENERGY
P("\n== 6 ENERGY / RUNTIME (30 min: 20 screws, 10 laser, 5 tester) ==")
I_run = (0.05 / (i_pl * eta)) / ke
E_screw = (V * I_run * 6.5 + V * I_st * 0.5) / 0.85      # J at cell
drive = 20 * E_screw / 3.7 / 3.6
pump = 20 * 0.6 * 0.6 / 3.6 + 0.6 * 0.10 * 0.25 * 1000   # 20 freezes 0.6 s + 10 % leak duty over 15 min frozen (guess)
valve = 0.06 * 0.25 * 1000                                # NO valve held shut 15 min at 60 mA PWM hold (guess)
logic = (0.005 + 0.015 + 0.007) * 0.5 * 1000             # MCU, AS5048A ~15 mA, TMC6300 7 mA (sparkfun)
laser = 10 * 10 * 0.03 / 3.6 + 1.0
tot = drive + pump + valve + logic + laser
P(f"  per screw {E_screw:.0f} J (calc, 0.05 N*m run-down 6.5 s + 0.5 s seat at stall) -> drive {drive:.1f} mAh")
P(f"  pump {pump:.1f} + valve hold {valve:.1f} + logic {logic:.1f} + laser/tester {laser:.1f} = TOTAL {tot:.0f} mAh/30 min (calc)")
P(f"  x1.5 = {tot*1.5:.0f} mAh vs BT2.0 300 mAh -> {300*0.8/(tot/30):.0f} min to 80 % DoD (calc)")

# ============================================================ 7 COST
P("\n== 7 COST (USD) ==")
bom = [
 ("iPower GM2804 + AS5048A", 45.0, "guess (retailer pages not fetchable)"),
 ("SparkFun TMC6300 ROB-21867", 17.0, "guess"),
 ("XIAO nRF52840 Sense", 16.82, "looked up (C3): https://robotshop.com/products/seeed-studio-xiao-nrf52840-sense"),
 ("Pololu U3V40F9", 9.95, "looked up: https://www.pololu.com/product/4015"),
 ("BETAFPV BT2.0 300 mAh", 20.0, "guess (as C3)"),
 ("1S PCM + 4 A polyfuse + 2 thermistors", 5.0, "guess"),
 ("ZR320-02PM pump", 6.0, "guess"),
 ("NO valve 6 V FA0520E class", 4.0, "guess"),
 ("vacuum pressure sensor", 5.0, "guess"),
 ("steel bevel pair m0.8 1:1", 8.0, "guess"),
 ("bearings 2x684ZZ + 2xMR83", 6.0, "guess"),
 ("2.2 g servo (hinge lock)", 5.0, "guess"),
 ("palm buckle + Velcro + EVA/TPU liner", 14.0, "guess (as C3)"),
 ("Adafruit 5467 mag pogo x3 sets", 13.0, "guess"),
 ("pins, magnets, springs, screws, inserts", 10.0, "guess"),
 ("4 mm hex steel + magnetic bit holder", 6.0, "guess"),
 ("TPU film, grains, filter, silicone tube", 8.0, "guess"),
 ("rocker ring + flex wire + JST", 8.0, "guess"),
 ("hall push sensor + spring", 4.0, "guess"),
 ("LEDs + diffuser", 5.0, "guess"),
 ("laser Picotronic DI650-1-3 1 mW", 25.0, "guess (as C3)"),
 ("tester module parts", 5.0, "guess"),
]
printed_g = (printed(tube) + 2 + 3.5 + printed(plate_vol) + 8 + 5 + 8 + 3 + 6 + 10) * 3
fil = printed_g * 0.03
cost = sum(c for _, c, _ in bom) + fil
for n, c, t in bom: P(f"  {n:44s} ${c:6.2f} ({t})")
P(f"  filament {printed_g:.0f} g (x3 iterations, guess) x $0.03 = ${fil:.2f}  TOTAL ${cost:.0f} (calc)")

# ============================================================ 8 BUILD EFFORT / PARTS
P("\n== 8 BUILD EFFORT / PART COUNT ==")
hours = {"plate + straps fit": 8, "lockable hinge + lock servo + angle sensor": 12,
         "motor mount + printed planetary + bevel housing (coaxial with hinge)": 16, "carrier tube + shaft + bearings": 8,
         "jamming sleeve (heat-sealed TPU, grains, filter) + pump/valve plumbing + leak hunt": 16,
         "tendon deploy + spline plunger + pawl across interface": 12, "iface C + driver/laser/tester modules": 12,
         "electronics, wiring across MCP, hardware brake/dead-man": 10,
         "firmware: SimpleFOC tuning, torque est., seat detect, haptic click, push-to-drive, pump ctrl, app": 50,
         "fit on Forest + tests": 14}
H = sum(hours.values())
for k, v in hours.items(): P(f"  {k:92s} {v:3d} h (guess)")
ded_h = int((H - 20) // 20)
P(f"  total {H} h (guess) -> {ded_h} hour deductions; actuators 3 (BLDC, pump+valve, lock servo); bought-part lines {len(bom)}; printed parts ~15 (guess)")

# ============================================================ SCORES
P("\n== SCORES ==")
S = {}
b1 = lerp(T_use, [(0.05, 3), (0.10, 5), (0.20, 8), (0.30, 10)])
pen = (-2 if rpm01 < 100 else 0) + (-1 if rpm01 > 300 else 0) + (-2 if d_tot > 1 else (-1 if d_tot >= 0.5 else 0))
S["K1"] = max(0, b1 + pen)
P(f"K1 T_usable {T_use:.3f} N*m -> {b1:.2f}; rpm@0.1 {rpm01:.0f}; defl {d_tot:.2f} mm; pen {pen} -> {S['K1']:.2f}")
doff = {"vent (NO valve opens with power off; manual bleed tab if stuck)": 0.5, "slide finger out of soft sleeve": 1.0,
        "magnetic buckle palm strap": 1.5, "lift plate off": 1.0, "rocker ring off": 1.0}
t_doff = sum(doff.values())
checks = {1: t_doff <= 10, 2: True, 3: True, 4: True, 5: False, 6: True, 7: True, 8: True}
S["K2"] = 10 * sum(checks.values()) / 8
P(f"K2 doff dead {t_doff:.1f} s (guess); passes {sum(checks.values())}/8 -> {S['K2']:.2f}. FAIL check 5: cell on plate x-70..-10 is distal of crease -> MUST FIX BEFORE BUILD (wrist band, then 8/8 -> 10)")
P("   check 3 pass needs rocker wired to TMC6300 enable AND low-side brake; check 6 pass needs the gap/liner/thermistor rule; check 8 needs a closed gear cover at the knuckle (hair)")
pts = {"auto-wrap (press-in, sleeve flows then freezes)": 2, "extend (tendon on carrier swing, by the finger)": 2,
       "aim (bit on index carrier, only ~15 deg range inserted)": 2, "holster (mag pogo, one free hand)": 2,
       "look (knuckle motor + bevel + plate)": 2, "tech (FOC torque, seat detect, haptic, app)": 2}
S["K3"] = 10 * sum(pts.values()) / 12
P(f"K3 {pts} = {sum(pts.values())}/12 -> {S['K3']:.2f} (wrap 'closes visibly' is the softest point: it stiffens, it does not visibly close)")
s_mf = lerp(mf, [(15, 10), (30, 7), (50, 4), (80, 0)])
s_mt = lerp(mt_fix, [(80, 10), (150, 7), (250, 4), (400, 0)])
p_cont = 5.0
s_p = lerp(p_cont, [(4, 10), (8, 7), (16, 3), (34, 0)])
t_don = 6 + 1.5 + 0.5 + 2 + 3                     # band, plate+buckle, press in/freeze, arm, wrist band (guess)
blocked = ["write with pen (motor+planetary on radial side of index MCP where the pen rests)"]
s_dd = lerp(t_don + t_doff, [(10, 10), (30, 6), (60, 2), (120, 0)]) - len(blocked)
S["K4"] = (s_mf + s_mt + s_p + s_dd) / 4
P(f"K4 m_f {mf:.0f} g->{s_mf:.2f}; m_t {mt_fix:.0f} g (with wrist band)->{s_mt:.2f}; p {p_cont} kPa (thumb-web strap, as C3)->{s_p:.2f}; don {t_don:.0f}+doff {t_doff:.0f} s, blocked {len(blocked)} (stowed = finger out, carrier flipped up) ->{s_dd:.2f} => {S['K4']:.2f}")
ded = {"jamming sleeve hold/leak bench test": 1, "offset/lockable MCP hinge alignment (24 mm off-axis)": 1,
       "FOC torque estimate + seat detection through printed planetary+bevel friction": 1,
       "tendon deploy + pawl across a detachable interface": 1,
       "custom precision: bevel pinion coaxial with hinge pin (<0.05 mm)": 1, "custom precision: hex spline 0.05 mm": 1,
       "bought parts >2 weeks": 0, "build hours": ded_h}
S["K5"] = max(0, 10 - sum(ded.values()))
P(f"K5 deductions {ded} = {sum(ded.values())} -> {S['K5']:.0f}")
t_swap = 3.0
s_t = lerp(t_swap, [(2, 10), (5, 7), (15, 3), (30, 0)])
F_pin = 0.9 / 0.012
s_hook = 60 * 3 / (6 * 3.5**2 / 6)
P(f"   seat: 0.9 N*m on pins 12 mm apart -> {F_pin:.0f} N, steel shear {F_pin/(math.pi*1.5**2):.0f} MPa, PETG bearing {F_pin/(3*5):.1f} MPa; 1.2 N*m bend at 20 mm -> 60 N on latch, 6x3.5 mm hook {s_hook:.1f} MPa vs 15; 90 N push on 240 mm2 face (calc) -> pass")
s_seat = 10
types = ["driver", "laser", "tester", "light", "gripper (driven by the rotary coupling)"]
s_ty = min(10, 2 * len(types))
S["K6"] = (s_t + s_seat + s_ty) / 3
P(f"K6 swap {t_swap} s (guess)->{s_t:.1f}; seat->{s_seat}; types {len(types)}->{s_ty} => {S['K6']:.2f}")
S["K7"] = lerp(cost, [(40, 10), (80, 7), (150, 4), (300, 0)])
P(f"K7 ${cost:.0f} -> {S['K7']:.2f}")
W = {"K1": 22, "K2": 20, "K3": 18, "K4": 15, "K5": 12, "K6": 8, "K7": 5}
tot_w = sum(W[k] * S[k] for k in W) / 10
fix = dict(S); fix["K2"] = 10
tot_fix = sum(W[k] * fix[k] for k in W) / 10
P(f"WEIGHTED TOTAL (as specified) = {tot_w:.1f} / 100;  with cell moved to wrist band = {tot_fix:.1f} / 100")

with open(__file__.replace("calc.py", "out.txt"), "w") as f: f.write("\n".join(out) + "\n")
