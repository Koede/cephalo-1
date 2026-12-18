#!/usr/bin/env python3
"""C8 Zero-Power Gauntlet (mechanical baseline): rough calc against K1..K7.
Choices: ATTACH C (plate + palm/thumb-web strap + finger splint, MANUAL MCP lock lever);
WRAP B (spring-snap petals, trigger latch, N52 magnet break-away); DEPLOY F (pen-click, thumb button);
DRIVE D7 (wrist-twist ratchet = one-way needle clutch, 1 N*m slip collar); IFACE A dovetail; POWER G (none,
optional CR2032 LED glow). Frame: x along index from MCP (+ tip, fingertip x~94), y to thumb, z up. mm g N N*m.
Every input tagged calc / looked up: URL / guess. Bases: study/seed.md, widen/*.md, calc/C2 (same frame/plate)."""
import math
g = 9.81
def lerp(x, pts):
    if x <= pts[0][0]: return pts[0][1]
    if x >= pts[-1][0]: return pts[-1][1]
    for (x0, s0), (x1, s1) in zip(pts, pts[1:]):
        if x0 <= x <= x1: return s0 + (s1 - s0) * (x - x0) / (x1 - x0)
out = []
def P(*a): s = " ".join(str(v) for v in a); print(s); out.append(s)
PETG = 1.27 * 0.75          # g/cm3 printed (seed: solid x 0.75, guess)
STEEL = 7.85
def printed(v): return v / 1000 * PETG

# ------------------------------------------------------------ 1 MASS BUDGET
splint_vol = (26 + 2 * 10) * 2.5 * 60                       # U channel as C2 (guess geometry)
plate_vol = 65 * 55 * 2.5 * 1.15                            # as C2 (guess geometry)
house_vol = math.pi / 4 * (14**2 - 10**2) * 35              # ratchet housing tube 14/10 mm x 35 (guess geometry)
dowel_m = math.pi / 4 * 6**2 * 25 / 1000 * STEEL            # 6 mm hardened dowel x 25 mm, clutch shaft (calc)
magnet_m = math.pi / 4 * 6**2 * 3 / 1000 * 7.5              # N52 6x3 mm, NdFeB 7.5 g/cm3 (guess density)
parts = [
 ("finger splint PETG x0-60",               printed(splint_vol), 30, "F", "calc from guessed geometry"),
 ("MCP hinge distal half + manual lock lever", 2.5, 3, "F", "guess"),
 ("proximal phalanx strap",                 1.0, 25, "F", "guess"),
 ("TPU/foam liner on splint",               1.5, 30, "F", "guess"),
 ("fingertip cup PETG",                     3.0, 85, "F", "guess"),
 ("2 spring-steel petals + trigger latch",  1.5, 85, "F", "guess (wrap.md B ~6 g total)"),
 ("2x N52 6x3 magnets",                     2 * magnet_m, 85, "F", "calc (density guess); 1.34 kg pull each looked up jc-magnetics via wrap.md"),
 ("ratchet/slip housing PETG",              printed(house_vol) + 1.5, 75, "F", "calc + 1.5 g slip collar flange (guess)"),
 ("HF0612 one-way needle clutch",           4.5, 70, "F", "looked up: https://www.motion.com/products/sku/00137143 (0.01 lb)"),
 ("1 N*m slip: 3 steel balls + disc springs", 2.5, 70, "F", "guess"),
 ("6 mm hardened dowel 25 mm (clutch shaft, slides for deploy)", dowel_m, 80, "F", "calc"),
 ("magnetic H4 holder 7 mm OD",             3.0, 95, "F", "guess (seed)"),
 ("H4 bit 28 mm",                           3.0, 105, "F", "guess (seed)"),
 ("pen-click heart cam, 2 mm steel pin, spring, thumb button", 2.0, 60, "F", "guess"),
 ("dovetail seat + module shell",           5.0, 62, "F", "iface.md option A 3+2 g (guess)"),
 ("dorsal plate PETG",                      printed(plate_vol), -40, "H", "calc from guessed geometry"),
 ("2x 20x40 foam pads",                     1.5, -40, "H", "guess"),
 ("palm/thumb-web strap + Fidlock buckle",  8.0, -50, "H", "guess (as C2)"),
 ("MCP hinge proximal half + lever detent", 3.5, -3, "H", "guess"),
 ("armour cover scales (look)",             6.0, -35, "H", "guess"),
 ("optional CR2032 + holder + LED + switch",4.5, -45, "H", "guess (CR2032 ~3 g)"),
]
mf = sum(m for _, m, _, z, _ in parts if z == "F")
mh = sum(m for _, m, _, z, _ in parts if z == "H")
mt = mf + mh
M_mcp = sum(m * x for _, m, x, z, _ in parts if z == "F") * g / 1e6
x_wrist = -110
M_wrist = sum(m * (x - x_wrist) for _, m, x, z, _ in parts) * g / 1e6
P("== 1 MASS BUDGET ==")
for n, m, x, z, t in parts: P(f"  {z} {n:58s} {m:5.1f} g  x={x:5d}  ({t})")
P(f"  m_f finger = {mf:.1f} g (calc); m_hand = {mh:.1f} g; m_t = {mt:.1f} g (calc)  [concept guess was 30 / 80 g]")
P(f"  M_MCP = {M_mcp:.3f} N*m (calc) = {M_mcp/0.9*100:.0f} % of ~0.9 N*m MCP extension capacity")
P(f"  M_wrist = {M_wrist:.3f} N*m (calc)")

# ------------------------------------------------------------ 2 DRIVE (hand torque through ratchet + slip)
P("\n== 2 DRIVE: forearm pronation/supination -> plate -> locked MCP lever -> splint -> needle clutch -> bit ==")
T_hand = 13.1            # max pronation N*m (looked up PubMed 12121684, seed)
T_slip = 1.0             # design slip cap (concept)
T_clutch = 15.8 * 0.113  # HF0612 '15.8 in' read as in*lb (looked up motion.com, unit unconfirmed)
T_drive = min(T_hand, T_slip)
P(f"  forearm torque available {T_hand} N*m (looked up) >> slip cap {T_slip} N*m -> T_drive = {T_drive} N*m (calc)")
P(f"  HF0612 rating ~{T_clutch:.2f} N*m if '15.8 in' is in*lb (looked up, unit unconfirmed) -> SF {T_clutch/T_slip:.1f} over slip")
r_slip = 0.009; n_ball = 3; ramp = math.radians(45)
F_ball = T_slip / (n_ball * r_slip * math.tan(ramp))
P(f"  slip collar: 3 balls at r 9 mm, 45 deg ramp -> {F_ball:.0f} N spring per ball (calc) -> needs ~18-20 mm OD collar + disc springs")
stroke_deg = 90; t_cycle = 1.0       # comfortable stroke with finger pointed; forward+return (guess)
rpm = stroke_deg / 360 / t_cycle * 60
P(f"  ratchet speed: {stroke_deg} deg stroke per {t_cycle} s cycle (guess) -> {rpm:.0f} rpm at bit, independent of 0.1 N*m load")
for nm, L, p in (("M3x10 into PETG", 10, 0.5), ("M2x6 into brass insert", 6, 0.4)):
    turns = L / p; t = turns / (rpm / 60)
    P(f"  {nm}: {turns:.0f} turns -> {t:.0f} s (calc) vs ~{turns/(170/60):.0f} s for Xiaomi at 170 rpm")
P(f"  20-screw session: {sum((L/p)/(rpm/60) for L,p in ((10,.5),(6,.4)))*10/60:.0f} min of wrist ratcheting (calc, 10+10 screws)")

# ------------------------------------------------------------ 3 REACTION / TWIST PATH PRESSURE
P("\n== 3 TWIST PATH: hand drives plate via 2 dorsal pads + palm strap (couple, as C2) ==")
A_pad = 20 * 40 * 1e-6; L = 0.050; p_pre = 2e3   # pad area, lever (pads y +/-25), strap preload (guess)
T8 = (8e3 - p_pre) * A_pad * L
T16 = (16e3 - p_pre) * A_pad * L
p_at = lambda T: p_pre + T / L / A_pad
P(f"  8 kPa continuous: T_anchor = 6 kPa x 800 mm2 x 50 mm = {T8:.3f} N*m (calc)  <- applies: a screw takes 40-80 s, not <=5 s")
P(f"  16 kPa burst (seating stroke only): {T16:.3f} N*m (calc, for info)")
P(f"  pad pressure at 0.2 N*m {p_at(0.2)/1e3:.1f} kPa; at slip 1 N*m {p_at(1.0)/1e3:.1f} kPa (calc) -> user feels pads before slip")
T_anchor = T8
T_use = min(T_drive, T_anchor)
P(f"  T_usable = min({T_drive:.2f}, {T_anchor:.3f}) = {T_use:.3f} N*m (calc)")
P(f"  manual MCP lock lever must carry up to slip {T_slip} N*m roll (calc) - 4x the 0.24 N*m comfort level")
F_push = 30; A_tip = 150e-6
P(f"  push 30 N on fingertip cup end wall 150 mm2 -> {F_push/A_tip/1e3:.0f} kPa (calc) vs 200 kPa limit; 67 N peak -> {67/A_tip/1e3:.0f} kPa")
pin_d, pin_l = 2.0, 4.0
P(f"  pen-click latch takes the push: 2 mm steel pin x 4 mm in PETG cam -> 67 N gives {67/(pin_d*pin_l):.1f} MPa vs 15 MPa allowable (calc, guess allowable) SF {15/(67/(pin_d*pin_l)):.1f}")

# ------------------------------------------------------------ 4 TIP DEFLECTION (same structural model as C2) + AXIS ORBIT
P("\n== 4 BIT-TIP LATERAL DEFLECTION (30 N push + 0.2 N*m) ==")
E = 2000.0; G = E / 2.6
F_lat = 0.10 * F_push; Lb = 110.0
I_z = 2.5 * 26**3 / 12
d_bend = F_lat * Lb**3 / (3 * E * I_z)
J = (26 + 2 * 10) * 2.5**3 / 3
theta = 0.2e3 * 60 / (G * J); e_sc = 5.0; d_tors = theta * e_sc
dp = 0.2 / L / A_pad; k_soft = 0.4 / 5e3
roll = 2 * dp * k_soft / (L * 1e3); d_roll = roll * 25
d_lash = 0.15      # manual lever lock lash at tip (guess)
d_play = 0.05 * 45 / 20   # 0.05 mm bushing play on dowel, 45 mm overhang / 20 mm support span (guess)
d_tot = d_bend + d_tors + d_roll + d_lash + d_play
P(f"  splint bending {d_bend:.2f} mm (calc, F_lat {F_lat} N = 10 % push guess)")
P(f"  splint torsion {math.degrees(theta):.1f} deg x {e_sc} mm = {d_tors:.2f} mm (calc, open U J={J:.0f} mm4)")
P(f"  plate roll on pads {math.degrees(roll):.2f} deg x 25 mm = {d_roll:.2f} mm (calc on guessed tissue stiffness)")
P(f"  lever lash {d_lash} mm (guess) + dowel bushing play {d_play:.2f} mm (guess)  TOTAL = {d_tot:.2f} mm")
d_off = 40.0; d_res = 10.0   # index line to forearm axis offset; residual after wrist deviation (guess)
for d in (d_off, d_res):
    chord = 2 * d * math.sin(math.radians(stroke_deg / 2))
    P(f"  AXIS ORBIT: bit {d:.0f} mm off forearm axis -> uncompensated tip travel {chord:.0f} mm per {stroke_deg} deg stroke (calc)")
P("  forearm axis runs radial head -> ulnar fovea; hand can shift to align it with index (looked up:")
P("  https://storage.imrpress.com/IMR/hmed/application/10.12968/hmed.2014.75.2.72.pdf) -> user must compensate")
P("  10-40 mm per stroke with shoulder/wrist while holding 30 N push: NOT in the structural number above. Bench-test it.")

# ------------------------------------------------------------ 5 STROKE / TIMES
P("\n== 5 STROKE / TIMES ==")
stroke = 25.0; m_mov = dowel_m + 3.0 + 3.0; F_spr = 3.0
v = math.sqrt(2 * F_spr * stroke / 1000 / (m_mov / 1000)); E_j = F_spr * stroke / 1000
P(f"  pen-click stroke {stroke} mm: stowed tip x~85 (inside cup) -> x~110, {110-94} mm past fingertip (calc, <=20 mm rule)")
P(f"  moving mass {m_mov:.1f} g, 3 N spring (guess) -> {v:.1f} m/s, {E_j*1000:.0f} mJ, ~{stroke/1000/(v/2)*1000:.0f} ms (calc) -> add TPU end stop")
t_snap = 0.05; petal = 15; v_pet = petal * math.radians(60) / t_snap / 1000
P(f"  snap wrap: 15 mm petal x 60 deg in {t_snap} s (guess) -> {v_pet:.2f} m/s average (calc) > 0.2 m/s pinch limit")
A_pet = 2 * 12 * 15e-6
P(f"  petal squeeze 0.8-1.6 N on {A_pet*1e6:.0f} mm2 -> {0.8/A_pet/1e3:.1f}-{1.6/A_pet/1e3:.1f} kPa (calc); break-away <= 2x13 N magnet pull (looked up via wrap.md)")
P("  re-arm: other hand (or bench edge) pushes petals open to latch, ~2 s (guess)")

# ------------------------------------------------------------ 6 ENERGY
P("\n== 6 ENERGY / RUNTIME ==")
cap = 220; I_led = 5
P(f"  no motor, no LiPo. Optional CR2032 {cap} mAh (guess) at {I_led} mA LED glow -> {cap/I_led:.0f} h (calc)")
P(f"  laser module own coin cell: 10 uses x 10 s x 30 mA (guess) = {10*10*30/3600:.2f} mAh per session (calc)")
P("  human energy per M3: 20 turns x 0.15 N*m x 2 pi = " + f"{20*0.15*2*math.pi:.0f} J (calc, 0.15 N*m running guess)")

# ------------------------------------------------------------ 7 COST
P("\n== 7 COST (USD) ==")
bom = [
 ("HF0612 one-way needle clutch", 5.0, "guess (Amazon/VXB hobby sources)"),
 ("6 mm hardened dowel pins (pack)", 4.0, "guess"),
 ("Fidlock-type magnetic buckle", 12.0, "guess (as C2)"),
 ("N52 6x3 magnets (pack)", 4.0, "guess"),
 ("spring steel strip / music wire + spring assortment + disc springs", 8.0, "guess"),
 ("steel balls, pins, screws, inserts", 6.0, "guess"),
 ("magnetic H4 bit holder", 3.0, "guess"),
 ("foam/TPU liner + Velcro", 6.0, "guess"),
 ("CR2032 + holder + LED + slide switch (glow)", 3.0, "guess"),
 ("laser module Picotronic DI650-1-3 1 mW + coin cell + momentary switch", 28.0, "guess (25 as C2 + 3)"),
 ("analog battery tester module (self-powered by cell under test)", 5.0, "guess"),
 ("light module: LED + coin cell + switch", 3.0, "guess"),
]
printed_g = (printed(splint_vol) + 3 + printed(house_vol) + 1.5 + 2 + 5 + printed(plate_vol) + 6 + 3.5 + 2.5 + 10) * 3
fil = printed_g * 0.03
cost = sum(c for _, c, _ in bom) + fil
for n, c, t in bom: P(f"  {n:70s} ${c:6.2f} ({t})")
P(f"  filament {printed_g:.0f} g (x3 iterations, guess) x $0.03 = ${fil:.2f}   TOTAL = ${cost:.0f} (calc)")
P(f"  without laser module: ${cost-28:.0f} (calc)")

# ------------------------------------------------------------ 8 BUILD EFFORT / PARTS
P("\n== 8 BUILD EFFORT / PARTS ==")
hours = {"plate fit + straps + Fidlock": 8, "splint + manual MCP lock lever": 10, "snap petals + trigger latch + magnets": 8,
         "pen-click cam + dowel + holder": 8, "needle-clutch ratchet + 1 N*m slip collar + dovetail module": 8,
         "armour scales + LED glow": 4, "laser / tester / light modules (self-powered)": 5,
         "fit on Forest + bench tests (axis-orbit mock-up, slip calibration)": 8}
H = sum(hours.values())
for k, v_ in hours.items(): P(f"  {k:68s} {v_:3d} h (guess)")
P(f"  total {H} h, 0 h firmware; above 20 h -> {int((H-20)//20)} deduction (calc)")
P(f"  bought lines {len(bom)}; printed parts ~10 (guess); actuators 0; springs 4 (petal, pen-click, slip, lever detent)")

# ------------------------------------------------------------ SCORES
P("\n== SCORES ==")
s1b = lerp(T_use, [(0.05, 3), (0.10, 5), (0.20, 8), (0.30, 10)])
pen1 = -2   # seed rule: mechanical-only drive scores rpm as 0 -> -2 (and rpm ~15 < 100 anyway)
pen1 += -2 if d_tot > 1.0 else (-1 if d_tot >= 0.5 else 0)
s1 = max(0, s1b + pen1)
P(f"K1 T_usable {T_use:.3f} N*m -> {s1b:.2f}; rpm {rpm:.0f} (-2); structural defl {d_tot:.2f} mm ({-2 if d_tot>1 else -1 if d_tot>=0.5 else 0}) -> {s1:.2f}")
checks = {1: True, 2: True, 3: True, 4: True, 5: True, 6: True, 7: True, 8: False}
s2 = 10 * sum(checks.values()) / 8
P(f"K2 passes {sum(checks.values())}/8 (fail 8: rigid spring-steel petals close at ~{v_pet:.2f} m/s; pass if TPU-edged soft petals) -> {s2:.2f}")
P("   1 buckle + peel magnets + lever, no power needed; 2 no actuator; 3 cannot spin in free air; 4 tip 16 mm past;")
P("   5 no LiPo (CR2032 primary only); 6 no motor; 7 laser module momentary switch -> arrives OFF")
pts = {"auto-wrap (spring snap, manual re-arm)": 1, "extend (thumb button)": 1, "aim (rides on index)": 2,
       "holster (dovetail needs caddy)": 1, "look (plate + moving petals/bit)": 2, "tech (unpowered)": 0}
s3 = 10 * sum(pts.values()) / 12
P(f"K3 points {pts} = {sum(pts.values())}/12 -> {s3:.2f}")
a = lerp(mf, [(15, 10), (30, 7), (50, 4), (80, 0)])
b = lerp(mt, [(80, 10), (150, 7), (250, 4), (400, 0)])
p_cont = max(1.5 / (0.015 * 0.020) / 1e3, 1.6 / A_pet / 1e3)
c = lerp(p_cont, [(4, 10), (8, 7), (16, 3), (34, 0)])
t_dd = 20; blocked = 3
d_ = max(0, lerp(t_dd, [(10, 10), (30, 6), (60, 2), (120, 0)]) - blocked)
s4 = (a + b + c + d_) / 4
P(f"K4 m_f {mf:.0f} g->{a:.2f}, m_t {mt:.0f} g->{b:.2f}, p {p_cont:.1f} kPa (thumb-web strap)->{c:.2f}, don+doff {t_dd} s (guess) - {blocked} blocked (fist, pen pinch, write)->{d_:.2f} => {s4:.2f}")
ded = {"manual MCP lock-lever hinge alignment": 1, "snap petals trigger latch + re-arm fit": 1,
       "pen-click cam holding 30-67 N": 1, "forearm-axis orbit usability (D7 killer risk)": 1,
       "1 N*m ball slip calibration in 20 mm collar": 1, "build hours": int((H - 20) // 20)}
s5 = max(0, 10 - sum(ded.values()))
P(f"K5 deductions {ded} -> {s5}")
sw = lerp(3, [(2, 10), (5, 7), (15, 3), (30, 0)]); seat = 10; types = 8
P(f"   seat at slip 1 N*m: dovetail flank 1.1 MPa at 0.9 N*m (iface calc) -> {1.1/0.9:.2f} MPa at 1 N*m, pass")
s6 = (sw + seat + types) / 3
P(f"K6 swap 3 s (no pins, iface guess)->{sw:.1f}, seat->{seat}, types driver/laser/tester/light->{types} => {s6:.2f}")
s7 = lerp(cost, [(40, 10), (80, 7), (150, 4), (300, 0)])
P(f"K7 cost ${cost:.0f} -> {s7:.2f}")
W = {1: 22, 2: 20, 3: 18, 4: 15, 5: 12, 6: 8, 7: 5}
S = {1: s1, 2: s2, 3: s3, 4: s4, 5: s5, 6: s6, 7: s7}
tot = sum(W[k] * S[k] for k in W) / 10
P(f"WEIGHTED TOTAL = {tot:.1f} / 100")
S8 = dict(S); S8[2] = 10
P(f"  with TPU-edged soft petals (K2 8/8): {sum(W[k]*S8[k] for k in W)/10:.1f} / 100")
open("/home/user/cephalo-1/hand-exo/study/calc/C8/out.txt", "w").write("\n".join(out) + "\n")
