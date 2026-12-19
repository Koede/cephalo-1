"""C7 Dock and Draw - rough calc against criteria K1..K7.
Concept: light gauntlet (dorsal plate + palm strap + wrist band, no MCP hinge), spring-snap fingertip cup
with a fixed sensor tip (Class 2 laser, LED, ToF, tester probes), and a magnetic quick-draw dock on the
dorsum that parks a self-contained screwdriver pen module (harvested Xiaomi core, own cell, pen-click bit).
Docked = light finger-sighted work; drawn into the palm = full 0.2 N*m like a normal pen driver.
Frame: x along index from MCP (+ to tip, fingertip x~94), y toward thumb, z up from back of hand.
Units mm, g, N, N*m. Tags: (calc), (looked up: URL), (guess). Inputs: ../../seed.md common assumptions,
../../widen/*.md. Run: python3 calc.py > out.txt
"""
import math
g = 9.81
def P(*a): print(*a)
def lin(x, pts):
    if x <= pts[0][0]: return pts[0][1]
    for (x0, s0), (x1, s1) in zip(pts, pts[1:]):
        if x <= x1: return s0 + (s1 - s0) * (x - x0) / (x1 - x0)
    return pts[-1][1]
MI = "looked up: https://www.mi.com/global/product/xiaomi-electric-precision-screwdriver/specs/"

P("=" * 80); P("C7 DOCK AND DRAW - rough calc"); P("=" * 80)

# ------------------------------------------------------------------ 1. MASS
P("\n1. MASS BUDGET (g, centroid x mm, zone)")
dens = dict(PETG=1.27, TPU=1.21, steel=7.85, N52=7.5)
fill = 0.75                                    # printed = solid x 0.75 (guess, seed)
def pr(v, m): return v / 1000 * dens[m] * fill
cup_shell = pr((math.pi * 24 * 26 + math.pi / 4 * 24**2) * 1.2, "PETG")   # closed cap 1.2 mm, 26 mm long
cup_liner = pr(math.pi * 19 * 24 * 1.5, "TPU")
mag63 = math.pi / 4 * 6**2 * 3 / 1000 * dens["N52"]
plate = pr(85 * 65 * 2.0, "PETG") + pr(2 * 20 * 40 * 2.0, "TPU") + 4.0    # 2 mm shell + pad liners + ribs
dock = pr(2 * (20 * 110 * 1.5) + 18 * 110 * 1.5, "PETG")                 # U-saddle 110 mm long
parts = [
 # name, g, x, zone, tag
 ("fingertip cap shell PETG 1.2 mm (sensor housing)", cup_shell, 85, "finger", "calc"),
 ("cap liner TPU 1.5 mm", cup_liner, 82, "finger", "calc"),
 ("spring-snap petals + music wire + trigger latch", 3.5, 84, "finger", "guess (wrap.md B ~6 g incl magnets)"),
 ("2x N52 6x3 petal magnets", 2 * mag63, 86, "finger", "calc"),
 ("Picotronic DI650-1-3(5x12) laser 1 mW", 1.0, 88, "finger", "guess mass; part looked up in seed"),
 ("VL53L4CD ToF bare module on flex (no breakout)", 0.5, 90, "finger", "guess"),
 ("LED + 2 gold tester pogo probes + fuse", 0.8, 92, "finger", "guess"),
 ("flex/wire lead on finger 6 cond x 90 mm", 6 * 90 * 0.0025, 45, "finger", "guess 0.25 g/100 mm/cond"),
 ("dorsal plate C-lite + pad liners + ribs", plate, -40, "hand", "calc + guess ribs"),
 ("palm strap + buckle", 6.0, -40, "hand", "guess"),
 ("dock U-saddle PETG x -50..+60", dock, 5, "hand", "calc"),
 ("dock: 2x N52 6.35x3.18 + steel plate + 2 steel pins 3 mm + end stop", 4.0, -20, "hand", "guess"),
 ("dock pogo half (Adafruit 5467 style) for charge/ID", 2.0, -45, "hand", "guess (iface.md C 3-4 g)"),
 ("lead across hand x -110..0, 6 cond", 6 * 110 * 0.0025, -55, "hand", "guess"),
 ("wrist band electronics (cell 300 mAh+PCM+fuse+XIAO+INA219+wiring)", 25.0, -135, "arm", "guess (seed)"),
 ("wrist band housing + strap", 10.0, -135, "arm", "guess"),
]
# driver module: Xiaomi 59 g whole tool (looked up). Reshell: remove Al tube (~12 g, guess), add PETG Iron-Man
# shell 20 mm OD faceted x 130 mm, 1.5 mm wall, + pen-click steel hex slide & cam (~6 g, guess)
shell = pr(math.pi * 20 * 130 * 1.5, "PETG")
mod = 59.0 - 12.0 + shell + 6.0 + 1.5          # +1.5 g steel dock strike plate
mod_x = (-50 + 80) / 2                          # docked module body x -50..+80, centroid
P(f"  driver module mass = 59 (Xiaomi, {MI}) - 12 Al tube (guess) + shell {shell:.1f} (calc) + pen-click 6 (guess) + strike 1.5 = {mod:.1f} g")
parts.append(("DRIVER MODULE (docked, body x -50..+80, bit tip x~98 out)", mod, int(mod_x), "hand", "calc/looked up/guess"))
zone = dict(finger=0.0, hand=0.0, arm=0.0); Mmcp = 0.0; Mwr = 0.0; xw = -110
for n, m, x, w, t in parts:
    P(f"  {n:66s} {m:5.1f} g x={x:5d} [{w}] ({t})")
    zone[w] += m
    if w == "finger": Mmcp += m * x * g / 1e6
    if x > xw: Mwr += m * (x - xw) * g / 1e6
m_f, m_h, m_a = zone["finger"], zone["hand"], zone["arm"]
m_t = m_f + m_h + m_a
P(f"  m_f (distal MCP) = {m_f:.1f} g  m_hand = {m_h:.1f} g (incl module {mod:.1f})  m_arm = {m_a:.1f} g  m_t = {m_t:.1f} g (calc)")
P(f"  M_MCP (finger only, palm down) = {Mmcp*1000:.1f} N*mm ; M_wrist = {Mwr*1000:.1f} N*mm (calc)")
P(f"  m_t with module drawn (held, not worn) = {m_t-mod:.1f} g (calc)")

# ------------------------------------------------------------------ 2. TORQUE / ANCHOR
P("\n2. TORQUE AND REACTION")
T_lo, T_hi = 0.05, 0.20                         # Xiaomi settings (looked up mi.com); +/-0.08 tolerance (wrap.md)
rpm = 170
P(f"  T_drive = {T_hi} N*m (Xiaomi gear II, its own current limit kept) ({MI}); rpm {rpm} at bit ({MI})")
mu = 0.5
# DRAWN mode: power grip on 20 mm faceted shell, 80 mm grip length, 70 % of circumference in contact (guess)
r = 0.010; Lg = 80; frac = 0.7
A = frac * math.pi * 20 * Lg * 1e-6
for p in (8e3, 16e3):
    T = mu * p * A * r
    P(f"  DRAWN friction-only anchor at {p/1e3:.0f} kPa: A={A*1e6:.0f} mm^2 -> T = {T:.3f} N*m (calc)")
T_anchor_drawn_16 = mu * 16e3 * A * r
P("  + faceted (hex) shell gives form lock, so grip friction is not the limit; forearm supination 16.2 N*m (looked up PubMed 12121684)")
F_need = T_hi / r / mu
P(f"  grip normal force needed for 0.2 N*m by friction alone: {F_need:.0f} N (calc) ~ normal pen-driver pinch/grip")
# DOCKED mode: module rigid on plate; twist about x reacted by dorsal pads couple + palm strap
pad = 20 * 40e-6 * 1e-0; lever = 0.050          # 2 pads 20x40 mm at y +/-25 (attach C), lever 50 mm (calc)
for p in (8e3, 16e3):
    P(f"  DOCKED twist anchor at {p/1e3:.0f} kPa: p*A_pad*lever = {p*20*40e-6*lever:.3f} N*m (calc)")
A_shear = (2 * 20 * 40 + 25 * 60) * 1e-6       # dorsal pads + palm strap pad (guess 25x60)
for p in (8e3, 16e3):
    F = mu * p * A_shear
    P(f"  DOCKED axial push by pad friction at {p/1e3:.0f} kPa: {F:.1f} N (calc) vs 30 N needed at 0.2 N*m")
F16 = mu * 16e3 * A_shear
T_dock = min(T_hi, T_hi * F16 / 30, 16e3 * 20 * 40e-6 * lever)
P(f"  DOCKED T_usable (push-limited, 30 N ~ 0.2 N*m scaled) = {T_dock:.3f} N*m (calc); concept runs docked at 0.05")
T_usable = min(T_hi, T_anchor_drawn_16 if T_anchor_drawn_16 > T_hi else T_hi)  # form lock -> drive limited
P(f"  T_usable (DRAWN, scoring mode) = {T_usable:.2f} N*m (calc) ; rpm @0.1 N*m ~ {rpm} (looked up no-load, guess holds)")
# deflection: drawn = inline tool, push on axis. 5 % lateral (1.5 N) on 28 mm H4 bit
a = 4 / math.sqrt(3); I = 0.5413 * a**4; E = 200e3
d_bit = 1.5 * 28**3 / (3 * E * I)
d_drawn = d_bit + 0.05                          # + core-in-shell play 0.05 (guess)
P(f"  DRAWN tip deflection: bit {d_bit:.4f} mm + shell play 0.05 (guess) = {d_drawn:.2f} mm (calc)")
# docked: plate rocking on soft tissue. pads x -70..-5, tissue+foam stiffness 0.01 N/mm^3 (guess)
k = 0.01; Ip = 2 * 20 * 65**3 / 12            # mm^4 of pad footprint about its centre (pitch)
Krot = k * Ip                                   # N*mm/rad
M = 30 * 15 + 1.5 * 135                         # 30 N push at z 15 + 1.5 N lateral at 135 mm arm
th = M / Krot; d_dock = th * 135
P(f"  DOCKED tip deflection: plate pitch K={Krot:.0f} N*mm/rad, M={M:.0f} N*mm -> {d_dock:.1f} mm (calc, guess k)")
s1 = lin(T_usable, [(0.05, 3), (0.10, 5), (0.20, 8), (0.30, 10)])
pen = (-2 if rpm < 100 else -1 if rpm > 300 else 0) + (-2 if d_drawn > 1 else -1 if d_drawn > 0.5 else 0)
K1 = max(0, s1 + pen)
s1d = lin(T_dock, [(0.05, 3), (0.10, 5), (0.20, 8), (0.30, 10)]) + (-2 if d_dock > 1 else -1 if d_dock > 0.5 else 0)
P(f"  K1 score (drawn) = {K1:.1f} ; docked-only score would be {max(0,s1d):.1f}")

# ------------------------------------------------------------------ 3. STROKE / TIME
P("\n3. STROKE / TIME")
P("  spring-snap wrap close <0.05 s (guess wrap.md); pen-click bit 30 mm in 0.01 s (calc deploy.md)")
P("  draw module from dock to palm ~0.8 s, re-dock ~1.5 s (guess)")
v_snap = 1.0
P(f"  snap petal edge speed ~{v_snap} m/s (guess wrap.md) vs 0.2 m/s limit")

# ------------------------------------------------------------------ 4. ENERGY
P("\n4. ENERGY / RUNTIME")
cap_mod = 350                                   # mAh (looked up mi.com)
mAh_screw = 1.0 * (4 / 3600) * 1000 * 1.0     # ~1 A avg for 4 s (guess) -> 1.1 mAh
P(f"  module: {mAh_screw:.1f} mAh/screw (guess 1 A x 4 s) -> 20 screws {20*mAh_screw:.0f} mAh of {cap_mod} (calc)")
band = 6 * 0.5 + 30 * 10 * 10 / 3600 + 20 * 2 / 60 + 0.5 * 5 * 0.1 / 3600 * 1000
P(f"  wrist band: XIAO 6 mA x 0.5 h + laser 30 mA x 10 x 10 s + ToF 20 mA x 2 min + tester ~= {band:.1f} mAh of 300 (calc, guesses)")

# ------------------------------------------------------------------ 5. SAFETY K2
P("\n5. SAFETY CHECKS (K2)")
# check 2: no actuator (spring snap) -> pass. magnet hold 2x13 N, peel open
x_fist_front = 25                              # PIP knuckle front in a fist (guess)
tip_docked_body = 80; tip_bit = 98
proj = tip_bit - x_fist_front
checks = [
 ("1 off <=10 s, power dead, no tool", True, "peel cup open vs ~13 N magnet (looked up wrap.md), 2 velcro straps; ~8 s (guess)"),
 ("2 wrap actuator stall <=34 kPa", True, "spring snap, no actuator"),
 ("3 dead-man in series + brake <=20 ms", True, "DPDT momentary on module: NO feeds motor, NC shorts it (dyn. brake); Xiaomi rocker is momentary (guess, verify)"),
 ("4 no rigid point >20 mm past fist, docked", proj <= 20, f"docked module+bit reaches x~{tip_bit} vs fist front x~{x_fist_front}: {proj} mm past (calc)"),
 ("5 no cell distal of wrist crease", False, "module's own 350 mAh cell sits at x -50..+80 when docked, 60-190 mm distal of crease (calc)"),
 ("6 skin <=41 C after 10 s stall", True, "Xiaomi own current limit; 1 mm air gap in shell + TPU grip + thermistor lockout (design req.)"),
 ("7 laser Class 2 <=1 mW, OFF at power-up", True, "Picotronic DI650-1-3 1 mW (looked up seed); fixed, enable pulled low"),
 ("8 no closing edge >0.2 m/s", v_snap <= 0.2, f"spring snap ~{v_snap} m/s (guess)"),
]
npass = 0
for n, ok, why in checks:
    npass += ok; P(f"  [{'PASS' if ok else 'FAIL'}] {n}: {why}")
K2 = 10 * npass / 8
P(f"  passes {npass}/8 -> K2 = {K2:.2f}; check 5 FAIL = MUST FIX BEFORE BUILD")
P("  Fixes: (a) holster the module on the wrist band/forearm (x<-110): fixes 4 and 5, loses docked finger-sighted mode;")
P("         (b) cell-less module fed by dock pogo + coiled cord when drawn: fixes 5, adds entanglement; (c) damped snap or 2.2 g servo petals: fixes 8.")
P("  With (a)+(c): 8/8 -> K2 = 10, K3 aim/extend points drop by 1.")

# ------------------------------------------------------------------ 6. K3
P("\n6. WISHES (K3)")
pts = [("press-in auto-wrap (spring snap, manual re-arm)", 1), ("extend (pen-click by button; draw is held)", 1),
       ("finger aiming (docked: hand pose, finger = sight line)", 1), ("holster swap (driver one-hand draw; laser/tester fixed, not detachable)", 1),
       ("Iron-Man look (plate over back of hand + moving petals + quick-draw)", 2), ("tech (ToF, tester, laser, Xiaomi 2-level limit)", 2)]
for n, v in pts: P(f"  {v}  {n}")
K3 = 10 * sum(v for _, v in pts) / 12
P(f"  points {sum(v for _,v in pts)}/12 -> K3 = {K3:.2f}")

# ------------------------------------------------------------------ 7. K4
P("\n7. WEARABILITY (K4)")
s_mf = lin(m_f, [(15, 10), (30, 7), (50, 4), (80, 0)])
s_mt = lin(m_t, [(80, 10), (150, 7), (250, 4), (400, 0)])
# continuous pressure: fingertip squeeze 1.2 N on 2 petals 10x15 mm; plate tipping from module 3 g
p_cup = 1.2 / (2 * 10 * 15e-6) / 1e3
M_mod = mod * g / 1000 * (mod_x - (-37)) * 3
p_plate = (M_mod / 40) / (20 * 40) * 1e3 + 1.5   # + 1.5 kPa strap preload (guess)
p_max = max(p_cup, p_plate)
P(f"  cup squeeze 1.2 N/300 mm^2 = {p_cup:.1f} kPa ; plate under 3 g module rock = {p_plate:.1f} kPa (calc)")
s_p = lin(p_max, [(4, 10), (8, 7), (16, 3), (34, 0)])
t_don = 4 + 5 + 1 + 1 + 1; t_doff = 1 + 5 + 1
t = t_don + t_doff
blocked = ["thumb-index pen pinch (closed sensor cap)", "write with pen"]
s_t = lin(t, [(10, 10), (30, 6), (60, 2), (120, 0)]) - len(blocked)
P(f"  don {t_don} s + doff {t_doff} s = {t} s (guess per step); blocked: {blocked}")
K4 = (s_mf + s_mt + s_p + max(0, s_t)) / 4
P(f"  subs: m_f {m_f:.1f} g->{s_mf:.1f}, m_t {m_t:.0f} g->{s_mt:.1f}, p {p_max:.1f} kPa->{s_p:.1f}, time->{max(0,s_t):.1f}; K4 = {K4:.2f}")

# ------------------------------------------------------------------ 8. K5
P("\n8. BUILDABILITY (K5)")
ded = ["harvested Xiaomi core fit + reshell + keep its board (unproven)",
       "pen-click hex slide in front of chuck under 30-50 N push (unproven; printed cam crushes, deploy.md)",
       "spring-snap trigger latch + magnetic break-away (unproven)",
       "magnetic quick-draw dock retention of a ~67 g cantilevered module during hand motion (unproven)",
       "sliding hex carrier / steel cam pin (custom precision +/-0.05 mm or metal part)"]
hrs = dict(plate_band=8, wrap=8, module_reshell=10, pen_click=6, dock=4, sensor_tip_hw=8, firmware=12, test=10)
H = sum(hrs.values())
dh = int(max(0, H - 20) // 20)
for d in ded: P(f"  -1 {d}")
P(f"  hours {hrs} = {H} h (guess) -> -{dh}")
P("  long-lead: none counted (Xiaomi on Amazon/eBay; Picotronic laser ships from DE, check lead time)")
K5 = max(0, 10 - len(ded) - dh)
P(f"  K5 = {K5}")

# ------------------------------------------------------------------ 9. K6
P("\n9. MODULE SWAP (K6)")
t_swap = 1.0
s_sw = lin(t_swap, [(2, 10), (5, 7), (15, 3), (30, 0)])
F_mag = 25.0                                    # 2x 6.35x3.18 N52 on steel (looked up K&J, seed)
pin_d = 3; F_pin = 0.9 / 0.012                  # pins at +/-6 mm about module axis -> couple
tau = F_pin / (math.pi / 4 * pin_d**2)
bend_cap = F_mag * 0.080                        # rear magnets resist pry about front lip, lever 80 mm
P(f"  twist 0.9 N*m: pins carry {F_pin:.0f} N, shear {tau:.1f} MPa steel -> PASS (calc)")
P(f"  push 90 N: rear end stop in saddle (form) -> PASS (calc, PETG stop 18x6 mm bearing {90/(18*6):.2f} MPa)")
P(f"  pull 45 N: magnets only {F_mag} N -> FAIL (no latch by design: quick-draw)")
P(f"  bend 1.2 N*m: magnets x 80 mm lever = {bend_cap:.1f} N*m -> {'PASS' if bend_cap>=1.2 else 'FAIL'} (upward pry)")
s_seat = 5
types = ["driver (dock)", "laser (fixed tip)", "tester (fixed tip)", "light (fixed tip)"]
s_types = min(10, 2 * len(types))
K6 = (s_sw + s_seat + s_types) / 3
P(f"  swap {t_swap} s->{s_sw:.0f}; seat->{s_seat}; types {types}->{s_types}; K6 = {K6:.2f}")

# ------------------------------------------------------------------ 10. COST K7
P("\n10. COST (K7)")
bom = [("Xiaomi Electric Precision Screwdriver (donor)", 45.0, "looked up: https://ebay.com/itm/267033291410 ($45-55 range)"),
       ("XIAO nRF52840 Sense", 15.99, "guess (seeed list price)"),
       ("BETAFPV BT2.0 300 mAh 1S (1 of 8-pack)", 3.0, "guess"),
       ("PCM + 3 A polyfuse", 2.0, "guess"),
       ("Picotronic DI650-1-3(5x12) 1 mW laser", 20.0, "guess"),
       ("VL53L4CD ToF", 14.95, "looked up: https://www.adafruit.com/product/5396"),
       ("INA219 breakout + MOSFET + 3 ohm load + probes", 8.0, "guess"),
       ("LED, switch DPDT momentary, wire, flex", 5.0, "guess"),
       ("N52 magnets 2x6x3 + 2x6.35x3.18 + steel pins/plate", 5.0, "guess"),
       ("magnetic pogo pair (Adafruit 5467-style)", 5.0, "guess"),
       ("music wire, springs, velcro straps, buckle", 6.0, "guess")]
fil_g = 1.5 * (cup_shell + cup_liner + plate + dock + shell) + 20
bom.append((f"filament {fil_g:.0f} g incl 50 % waste + 20 g band", fil_g * 0.03, "calc at $0.03/g (guess)"))
for n, c, t in bom: P(f"  ${c:6.2f}  {n} ({t})")
cost = sum(c for _, c, _ in bom)
K7 = lin(cost, [(40, 10), (80, 7), (150, 4), (300, 0)])
P(f"  total ${cost:.0f} -> K7 = {K7:.2f} ; part count {len(parts)} mass lines, {len(bom)} BOM lines")

# ------------------------------------------------------------------ TOTAL
W = dict(K1=22, K2=20, K3=18, K4=15, K5=12, K6=8, K7=5)
S = dict(K1=K1, K2=K2, K3=K3, K4=K4, K5=K5, K6=K6, K7=K7)
tot = sum(W[k] * S[k] for k in W) / 10
P("\nSUMMARY"); [P(f"  {k}: {S[k]:.2f} x w{W[k]}") for k in W]
P(f"  WEIGHTED TOTAL = {tot:.1f} / 100")
S2 = dict(S); S2["K2"] = 10; S2["K3"] = K3 - 10 / 12 * 1
P(f"  with fixes (a) forearm holster + (c) damped snap: K2 10, K3 {S2['K3']:.2f} -> {sum(W[k]*S2[k] for k in W)/10:.1f} / 100")
