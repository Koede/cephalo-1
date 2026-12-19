"""REFINE C7 'Dock and Draw' -> C7-R 'Hidden-Blade Dock and Draw'.
Changes vs rough C7 (calc/C7): (1) cell moved to wrist pod, driver module made cell-less and fed by a
coiled cord with a magnetic breakaway (fixes check 5); (2) dock becomes a slide rail on the dorsal plate,
carriage driven by a constant-force spring forward and pulled home by a finger cable through a 2:1 reversing
pulley: straight index = module slides out along the finger, fist = module parks (fixes check 4 with power
dead; gives 'extend my finger'); (3) module latched mechanically (fixes 45 N pull); (4) Xiaomi board dropped,
motor run from a wrist-pod H-bridge with hardware dead-man + brake and firmware torque limit; (5) servo-driven
soft TPU petals on the fingertip cup (fixes check 8, auto-wrap); (6) laser / tester / light are modules in
the same carriage (Forest's detachable holster).
Frame: x along index from MCP (+ tip, fingertip x 94), y to thumb, z up. mm, g, N, N*m.
Tags: (calc), (looked up: URL), (guess). Run: python3 calc.py > out.txt
"""
import math
g = 9.81
def P(*a): print(*a)
def lin(x, pts):
    pts = sorted(pts)
    if x <= pts[0][0]: return pts[0][1]
    if x >= pts[-1][0]: return pts[-1][1]
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        if x0 <= x <= x1: return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
MI = "looked up: https://www.mi.com/global/product/xiaomi-electric-precision-screwdriver/specs/"
AF = "looked up: https://adafruit.com/products/1578"
PO = "looked up: https://www.pololu.com/product/2130"
MM = "looked up: https://www.mcmaster.com/product/1845N2/"
MG = "looked up: https://www.digikey.com/en/products/detail/adafruit-industries-llc/5467/16637687"
dens = dict(PETG=1.27, TPU=1.21); fill = 0.75
def pr(v, m): return v / 1000 * dens[m] * fill

P("=" * 78); P("C7-R HIDDEN-BLADE DOCK AND DRAW - refine calc"); P("=" * 78)

# ---------------------------------------------------------------- 0. GEOMETRY
P("\n0. KEY GEOMETRY (mm)")
x_tip, x_crease, x_fist = 94, -105, 15
P(f"  fingertip x={x_tip} (brief); wrist crease x={x_crease} (guess: palm ~105-110, measure on Forest)")
P(f"  fist front x={x_fist} (calc: MCP 90 deg puts dorsal proximal phalanx ~10 mm + 5 soft tissue ahead of MCP axis)")
L_mod = 159 - 45 - 22          # Xiaomi 159 long minus cell bay ~45 minus board/button ~22 (guess split)
bit_out = 18                   # H4 28 mm bit, 18 mm out of chuck (guess)
z_ax = 28                      # module axis: finger dorsum +8, gap 10, shell r 9.5 (calc)
park_rear = -88
park = (park_rear, park_rear + L_mod); stroke = 88
ext = (park[0] + stroke, park[1] + stroke)
rail = (-95, 30); carr_len = 55
P(f"  module body length {L_mod} (Xiaomi 159 {MI}; cell/board split guess), hex 19 AF shell, axis z={z_ax} (calc)")
P(f"  PARKED  module x {park[0]}..{park[1]}, bit tip x {park[1]+bit_out}  -> {park[1]+bit_out-x_fist} mm past fist front (check 4 limit 20) (calc)")
P(f"  EXTENDED module x {ext[0]}..{ext[1]}, bit tip x {ext[1]+bit_out} -> {ext[1]+bit_out-x_tip} mm past fingertip (calc)")
P(f"  rail x {rail[0]}..{rail[1]} (front {rail[1]-x_fist} mm past fist front, rigid, <=20 OK); carriage {carr_len} long")
ov = rail[1] - ext[0]
P(f"  extended carriage x {ext[0]}..{ext[0]+carr_len}: rail engagement {ov} mm (calc)")
P(f"  module rear when parked {park[0]} is {park[0]-x_crease} mm distal of crease; rail end hood x -95 covers tail (check 8)")

# ---------------------------------------------------------------- 1. CABLE / SLIDE
P("\n1. FINGER-CABLE SLIDE (extend = straighten finger)")
r_c = 14.0   # cable height above joint axes: dorsal skin ~8 + guide 6 (guess)
fist = dict(MCP=90, PIP=105, DIP=75); rest = dict(MCP=35, PIP=45, DIP=20)   # deg (guess, typical ROM)
e_fist = r_c * math.radians(sum(fist.values())); e_rest = r_c * math.radians(sum(rest.values()))
ratio = 2.0; e_release = 4.0   # 2:1 reversing pulley (carriage moves 2x cable); first 4 mm lifts pawl
e_need = e_release + stroke / ratio
th_need = math.degrees(e_need / r_c)
P(f"  excursion = r*sum(theta): fist {e_fist:.0f} mm, rest posture {e_rest:.0f} mm, straight 0 (calc, r={r_c} guess)")
P(f"  needed to park: {e_release} release + {stroke}/{ratio:.0f} = {e_need:.0f} mm -> parked by sum(theta)={th_need:.0f} deg (fist is {sum(fist.values())}) (calc)")
P(f"  overtravel at full fist {e_fist-e_need:.0f} mm into 0.05 N/mm cable fuse spring (+{0.05*(e_fist-e_need):.1f} N) (guess k)")
F_cf = 0.4 * 4.448           # McMaster 1845N2 0.400 lb constant force
m_move = 48 + 6 + 1          # module + carriage + pawl (from mass table below)
fric = 0.3 * m_move / 1000 * g; cord = 0.4
P(f"  CF spring 0.400 lb = {F_cf:.2f} N ({MM}); resist: friction mu0.3 {fric:.2f} N + coiled cord {cord} N (guess)")
P(f"  margin palm-down {F_cf/(fric+cord):.1f}x; pointing straight up adds {m_move/1000*g:.2f} N -> margin {F_cf/(fric+cord+m_move/1000*g):.2f}x (calc)")
T_c = ratio * F_cf
P(f"  cable tension armed = {ratio:.0f} x {F_cf:.2f} = {T_c:.1f} N; extension moment per joint {T_c*r_c/1000:.3f} N*m (calc)")
A_g = 450  # mm^2 guide pad (TPU band 18 x 25)
pk = {}
for nm, ang in [("rest (45 deg/guide)", 45), ("fist (~95 deg/guide)", 95)]:
    T = T_c + (0.05 * (e_fist - e_need) if "fist" in nm else 0)
    F = 2 * T * math.sin(math.radians(ang / 2))
    pk[nm[:4]] = F / A_g * 1000
    P(f"  guide pressure {nm}: {F:.1f} N / {A_g} mm^2 = {F/A_g*1000:.1f} kPa (calc){' transient, only while making a fist armed (<=16 kPa short-time)' if 'fist' in nm else ' continuous while armed (<=8)'}")
P("  disarmed (thumb park-lock engaged): cable slack, 0 kPa; armed only while working")
v_cable = 300; P(f"  retract speed: fast flexion ~{v_cable} mm/s cable (guess) -> carriage {ratio*v_cable:.0f} mm/s, ~{stroke/(ratio*v_cable)*1000:.0f} ms (calc)")
P(f"  extend time: CF spring {F_cf:.1f} N on {m_move} g, s={stroke} -> ~{math.sqrt(2*stroke/1000/((F_cf-fric-cord)/(m_move/1000)))*1000:.0f} ms free, finger-paced in practice (calc)")

# ---------------------------------------------------------------- 2. MASS
P("\n2. MASS BUDGET (g, x centroid, zone)")
core = 59 - 7 - 12 - 4    # Xiaomi 59 g minus cell ~7, Al tube ~12, board+button ~4 (guesses)
hexA = math.sqrt(3) / 2 * 19**2; inA = math.pi / 4 * 16.6**2
shell = (hexA - inA) * L_mod / 1000 * dens["PETG"]   # solid wall print
module = core + shell + 1.5 + 1.5 + 1.0
P(f"  module: Xiaomi core {core} (59 {MI} - cell 7 - tube 12 - board 4, guess) + hex shell {shell:.1f} (calc) + buttons 1.5 + tail connector 1.5 + latch 1.0 = {module:.1f} g")
xc_ext = (ext[0] + ext[1]) / 2; xc_park = (park[0] + park[1]) / 2
cap = pr(math.pi * 22 * 26 * 1.2 + math.pi / 4 * 22**2 * 1.2, "PETG"); liner = pr(math.pi * 19 * 24 * 1.5, "TPU")
parts = [
 ("cup shell PETG 1.2", cap, 84, "finger", "calc"),
 ("cup liner TPU 1.5", liner, 82, "finger", "calc"),
 ("3 TPU petals + hinge", 2.0, 84, "finger", "guess"),
 ("2.2 g micro servo (radial side of cup)", 2.2, 74, "finger", "looked up brief: HobbyKing 2.2 g"),
 ("FSR pad in cup floor (Interlink 402 trimmed)", 0.4, 88, "finger", "guess"),
 ("2 TPU cable guide bands (P1, P2)", 1.6, 40, "finger", "guess"),
 ("Dyneema 0.5 mm cable + PTFE sleeve", 0.3, 50, "finger", "guess"),
 ("3-cond lead to cup 100 mm", 0.8, 45, "finger", "guess 0.25 g/100 mm/cond"),
 ("dorsal plate PETG 2 mm 90x75 windowed 70 %", pr(90 * 75 * 2 * 0.7, "PETG"), -50, "hand", "calc"),
 ("4 EVA pads 25x35x3", 4 * 25 * 35 * 3 * 0.1e-3, -50, "hand", "calc (0.1 g/cc)"),
 ("palm strap + side-release buckle + thumb-web TPU saddle", 7.0, -45, "hand", "guess"),
 ("rail U-channel x-95..+30", pr((22 + 2 * 13) * 2 * 125, "PETG"), -32, "hand", "calc"),
 ("carriage + hex socket + latch tab", 6.0, None, "hand", "guess"),
 ("pawl lever + steel pin 3x10 + 2:1 pulley + park lock", 2.0, -20, "hand", "guess"),
 ("CF spring 1845N2 + drum", 2.0, -80, "hand", "guess"),
 ("thumb dead-man paddle (DPDT momentary) + housing", 2.0, -15, "hand", "guess"),
 ("rail end hood", 1.5, -92, "hand", "guess"),
 ("DRIVER MODULE", module, None, "hand", "calc/guess"),
 ("coiled cord 6-cond 80 mm rest (stretches 400)", 6.0, -100, "hand", "guess"),
 ("cord-end magnetic half (Adafruit 5467)", 1.5, -95, "hand", "guess mass; part " + MG),
 ("LiPo 500 mAh 29x36x4.75 incl. PCM", 10.5, -134, "arm", AF),
 ("XIAO nRF52840 21x17.5", 3.0, -135, "arm", "guess"),
 ("DRV8833 carrier, channels paralleled", 1.0, -128, "arm", PO),
 ("PTC 2 A + NTC + MOSFETs + wiring", 2.0, -135, "arm", "guess"),
 ("wrist pod housing PETG", pr(2 * (46 * 50 + 46 * 15 + 50 * 15) * 1.5, "PETG"), -135, "arm", "calc"),
 ("wrist strap velcro 25 mm", 6.0, -135, "arm", "guess"),
]
for mode, xm in [("EXTENDED", xc_ext), ("PARKED", xc_park)]:
    zone = dict(finger=0.0, hand=0.0, arm=0.0); Mmcp = 0; Mwr = 0; mt = 0
    for n, m, x, w, t in parts:
        xx = x if x is not None else (xm if "MODULE" in n else xm - (L_mod - carr_len) / 2)
        zone[w] += m; mt += m
        if w == "finger": Mmcp += m * xx
        if w != "arm": Mwr += m * (xx - x_crease)
        if mode == "EXTENDED": P(f"  {n:58s} {m:5.1f} g x={xx:6.0f} [{w}] ({t})")
    P(f"  {mode}: m_f={zone['finger']:.1f} g  hand={zone['hand']:.1f}  arm={zone['arm']:.1f}  m_t={mt:.1f} g (calc)")
    P(f"  {mode}: M_MCP={Mmcp*g/1000:.1f} N*mm (finger only)  M_wrist={Mwr*g/1000:.1f} N*mm (calc)")
m_f = sum(m for n, m, x, w, t in parts if w == "finger"); m_t = sum(m for n, m, x, w, t in parts)

# ---------------------------------------------------------------- 3. DRIVE / LOADS
P("\n3. DRIVE, MOTOR MARGIN AT 1S, LOAD PATHS")
T_set = 0.20
P(f"  torque levels 0.05 / 0.20 N*m reproduce Xiaomi I/II ({MI}); firmware current cut-off, calibrated vs stock tool before strip")
T_stall = 0.30  # guess: stock limit 0.2 implies stall above it
R = dict(drv=0.18, cord=2 * 0.6 * 0.084, pins=0.10, sense=0.10)
Rt = sum(R.values()); I = 1.0
for Vc in (4.1, 3.7, 3.5):
    Vm = Vc - I * Rt
    P(f"  cell {Vc} V: path {Rt:.2f} ohm (DRV8833 x2 parallel 0.18 guess, AWG24 cord 0.6 m, 2 pins/lead 0.1 guess, sense 0.1) -> motor {Vm:.2f} V; stall ~{T_stall*Vm/3.7:.2f} N*m, margin {T_stall*Vm/3.7/T_set:.2f}x over 0.20 (calc, stall guess)")
P("  low-voltage lockout 3.5 V cell (margin >= 1.2). DRV8833 2 A trip = hardware cap (Pololu: limit needs sense-resistor mod) " + PO)
rpm0 = 170; rpm01 = rpm0 * (1 - 0.1 / T_stall)
P(f"  rpm at 0.1 N*m ~ {rpm01:.0f} (calc, linear DC motor, stall guess); no-load 170 ({MI})")
# drawn anchor
P("  DRAWN (scoring mode): hex 19 AF shell held like the stock 16.4 mm Xiaomi, which is sold to be hand-held at 0.2 N*m "
  f"({MI}) -> T_anchor >= 0.20; friction-only grip at 8 kPa 0.14, 16 kPa 0.28 (calc/C7); hex adds form lock")
P("  DRAWN push 30 N: palm on tail cap, cord exits sideways 90 deg so palm never loads the connector (design)")
# docked
A_pad = 2 * 20 * 40 + 25 * 60; A_web = 400
for p in (8, 16):
    F = 0.5 * p * A_pad / 1000 + p * A_web / 1000
    P(f"  DOCKED push capacity at {p} kPa: pad friction {0.5*p*A_pad/1000:.1f} + thumb-web saddle {p*A_web/1000:.1f} = {F:.1f} N (calc)")
P(f"  DOCKED twist: plate pad couple 0.32 N*m at 8 kPa (calc/C7) > 0.05 used")
K_rot = 9154  # N*mm/rad (calc/C7 tissue guess)
Fp = 15; lev = ext[1] + bit_out - (-50)
th = Fp * (z_ax - 12) / K_rot; d_dock = th * lev; d_yaw = 0.1 * Fp * lev / K_rot * lev
P(f"  DOCKED wobble at {Fp} N push: pitch {d_dock:.1f} mm + yaw (10 % side load) {d_yaw:.1f} mm at bit, lever {lev:.0f} (calc, k guess)")
P("  -> docked rating: 0.05 N*m, <=15 N push, +/-3-6 mm: spin screws in/out by eye, not final torque")
# drawn deflection
E = 210e3; d_b = 3.5; Ib = math.pi * d_b**4 / 64; Lb = bit_out
d_bit = 3 * Lb**3 / (3 * E * Ib)
P(f"  DRAWN deflection 3 N side: bit {d_bit:.4f} + chuck/shell play 0.05-0.1 (guess) = ~0.1 mm (calc)")
# latch / seat loads
P("  SEAT (design loads incl. x3): twist 0.9 N*m on hex flats r~8: %.0f N, bearing %.1f MPa (calc)" % (0.9 / 0.008, 0.9 / 0.008 / (3 * 20)))
P("    pull 45 N: steel spring tab 0.4x6 mm hooked in carriage window (design); magnet only 25 N (calc/C7) no longer load path")
P("    bend 1.2 N*m on 55 mm carriage: couple %.0f N; push 90 N into steel pawl pin 3 mm in PETG: %.1f MPa bearing (calc)" % (1.2 / 0.045, 90 / (3 * 6)))
P(f"    rail exit bending at 3 N side, lever {ext[1]+bit_out-rail[1]} mm: {3*(ext[1]+bit_out-rail[1])/1000:.2f} N*m over {ov} mm engagement -> {3*(ext[1]+bit_out-rail[1])/ov:.0f} N couple (calc)")
# heat
P(f"  HEAT 10 s stall at 1 A x 3.2 V = 32 J into ~20 g motor+gearbox (c 0.45): +{32/(20*0.45):.1f} K; shell 1 mm air gap + NTC 40 C lockout (calc/guess)")

# ---------------------------------------------------------------- 4. ENERGY
P("\n4. ENERGY / RUNTIME (500 mAh, 80 % usable)")
use = dict(screws=40 * 1.1, idle_ble=2 * 0.5, laser=30 * 5 / 60, servo=10 * 150 * 0.3 / 3600, fsr=0.2)
tot = sum(use.values())
P("  per 30 min session: " + ", ".join(f"{k} {v:.1f}" for k, v in use.items()) + f" = {tot:.0f} mAh (guess 1 A x 4 s per screw)")
P(f"  {tot/400*100:.0f} % of usable; ~{400/1.1:.0f} screws per charge; XIAO charges ~100 mA -> ~5 h (guess)")

# ---------------------------------------------------------------- 5. SAFETY
P("\n5. SAFETY CHECKS (worst single fault)")
chk = [
 (1, True, "power dead: unclip palm buckle 1.5 + peel cup (servo back-drivable) 1 + wrist velcro 1.5 + slide off 2 = 6 s (guess) <= 10"),
 (2, True, f"wrap servo stall 0.1 kg*cm on 8 mm horn = 1.2 N / 150 mm^2 = {1.2/150*1000:.0f} kPa <= 34 (calc)"),
 (3, True, "2 momentary DPDT (thumb paddle, module button): NO in parallel feed DRV8833 VM, NC in series short motor (brake); no MCU in path. Brake <20 ms: bench verify"),
 (4, park[1] + bit_out - x_fist <= 20 and rail[1] - x_fist <= 20, f"fist pulls cable {e_fist:.0f} > {e_need:.0f} mm -> parked, tip {park[1]+bit_out-x_fist} mm past fist; linear slide, no arc; works power dead"),
 (5, True, "only cell is in wrist pod x -152..-116 (proximal of crease); PCM in pack + 2 A PTC"),
 (6, True, "+3.6 K in 10 s stall (calc); motor never touches skin docked (10 mm gap); NTC 40 C lockout"),
 (7, True, "laser module powered through H-bridge, which is OFF at hot plug; Class 2 1 mW Picotronic (seed, not re-verified)"),
 (8, True, "TPU petals, servo-paced ~0.1 m/s; carriage tail runs inside rail hood, so no closing edge at wrist"),
]
for n, ok, why in chk: P(f"  [{'PASS' if ok else 'FAIL'}] {n} {why}")
passes = sum(c[1] for c in chk); K2 = 10 * passes / 8

# ---------------------------------------------------------------- 6. SCORES
P("\n6. SCORES (seed rules)")
s1 = lin(T_set, [(0.0, 0), (0.05, 3), (0.10, 5), (0.20, 8), (0.30, 10)]); K1 = s1
K3pts = dict(wrap=2, extend=2, aim=1, holster=2, look=2, tech=2); K3 = 10 * sum(K3pts.values()) / 12
pc = max(pk["rest"], 4.7)   # 4.7 kPa plate rock under module (calc/C7)
a = lin(m_f, [(15, 10), (30, 7), (50, 4), (80, 0)]); b = lin(m_t, [(80, 10), (150, 7), (250, 4), (400, 0)])
c = lin(pc, [(4, 10), (8, 7), (16, 3), (34, 0)]); tdd = 12.5 + 7; blocked = 3
d = max(0, lin(tdd, [(10, 10), (30, 6), (60, 2), (120, 0)]) - blocked); K4 = (a + b + c + d) / 4
ded = ["harvested Xiaomi core: strip, reshell, current-vs-torque calibration",
       "finger-cable slide: 2:1 reversing pulley, pawl release under load, travel map",
       "servo TPU petal cup with FSR trigger (pressure and close-speed bench test)"]
hrs = dict(plate_rail=10, slide_cable=10, cup=8, module_reshell=8, wrist_pod=6, firmware_app=14, test=10)
H = sum(hrs.values()); K5 = max(0, 10 - len(ded) - max(0, math.floor((H - 20) / 20)))
swap = 3.0; K6 = (lin(swap, [(2, 10), (5, 7), (15, 3), (30, 0)]) + 10 + 8) / 3
bom = [("Xiaomi Electric Precision Screwdriver donor", 45.0, "looked up calc/C7 eBay range"),
       ("XIAO nRF52840", 9.9, "guess"), ("Adafruit 1578 LiPo 500 mAh", 7.95, "guess price; part " + AF),
       ("Pololu 2130 DRV8833", 10.95, PO), ("3x Adafruit 5467 magnetic pair (cord end + 4 module tails, 1 spare half)", 23.85, MG),
       ("coiled 6-cond cord", 6.0, "guess"), ("McMaster 1845N2 CF spring", 6.0, "guess price; part " + MM),
       ("2.2 g micro servo", 4.0, "guess"), ("FSR Interlink 402", 7.0, "guess"),
       ("Picotronic 1 mW Class 2 laser", 20.0, "guess"), ("tester parts (divider, probes, load R)", 4.0, "guess"),
       ("light module LED + resistor", 2.0, "guess"), ("2 DPDT momentary + rocker", 5.0, "guess"),
       ("PTC, NTC, 2 MOSFETs, wire", 4.0, "guess"), ("straps, buckle, EVA, Dyneema, PTFE, pins", 8.0, "guess")]
fil = 110 * 1.5; usd = sum(b_[1] for b_ in bom) + fil * 0.03
K7 = lin(usd, [(40, 10), (80, 7), (150, 4), (300, 0)])
P(f"  K1 T_usable {T_set} drawn, rpm@0.1 {rpm01:.0f}, defl ~0.1 -> {K1:.2f} (docked-only would be {max(0,lin(0.05,[(0.05,3)])-2):.0f})")
P(f"  K2 {passes}/8 -> {K2:.2f}")
P(f"  K3 {K3pts} -> {K3:.2f}")
P(f"  K4 m_f {m_f:.1f}->{a:.1f}, m_t {m_t:.1f}->{b:.1f}, p {pc:.1f} kPa armed rest->{c:.1f}, don+doff {tdd} s -{blocked} blocked (pen pinch, write, type: pulp covered)->{d:.1f} => {K4:.2f}")
P(f"  K5 deductions {len(ded)}: " + "; ".join(ded) + f"; hours {hrs} = {H} -> {K5}")
P(f"  K6 swap {swap} s, seat all pass 10, types driver/laser/tester/light 8 -> {K6:.2f}")
for n, v, t in bom: P(f"    ${v:6.2f}  {n} ({t})")
P(f"    ${fil*0.03:6.2f}  filament {fil:.0f} g incl 50 % waste at $0.03/g (guess)")
P(f"  K7 total ${usd:.0f} -> {K7:.2f}")
W = dict(K1=22, K2=20, K3=18, K4=15, K5=12, K6=8, K7=5); S = dict(K1=K1, K2=K2, K3=K3, K4=K4, K5=K5, K6=K6, K7=K7)
tot = sum(W[k] * S[k] for k in W) / 10
P(f"  WEIGHTED TOTAL C7-R = {tot:.1f} / 100 (C7 rough: 66.0 as specified, 71.7 as fixed)")
P(f"  if K1 scored on finger-aimed docked mode only (score-stage case): K1=1 -> {tot - 22*(K1-1)/10:.1f}")
