"""C1 Ring Driver (finger-only) - rough calc against criteria K1..K7.
Frame: x along index from MCP (+ to tip, fingertip x~94), y toward thumb, z up from finger centreline.
Units mm, g, N, N*m. Tags: (calc) computed here, (looked up: URL), (guess). Inputs mostly from
/home/user/cephalo-1/hand-exo/study/seed.md common assumptions and widen/*.md.
Run: python3 calc.py > out.txt
"""
import math
g = 9.81
def P(*a): print(*a)
def lin(x, pts):
    """piecewise-linear score from [(x, score), ...] sorted by x; clamps at ends"""
    if x <= pts[0][0]: return pts[0][1]
    for (x0, s0), (x1, s1) in zip(pts, pts[1:]):
        if x <= x1: return s0 + (s1 - s0) * (x - x0) / (x1 - x0)
    return pts[-1][1]

P("=" * 78); P("C1 RING DRIVER - rough calc"); P("=" * 78)

# ---------------------------------------------------------------- 1. MASS BUDGET
P("\n1. MASS BUDGET (g, x of centroid mm)")
dens = dict(PETG=1.27, TPU=1.21, steel=7.85, brass=8.5, Cu=8.96, N52=7.5)
fill = 0.75  # printed = solid x 0.75 (guess, seed)
def printed(vol_mm3, mat): return vol_mm3 / 1000 * dens[mat] * fill
# thimble shell: 1.5 mm PETG over 28 mm cap, OD ~ 17+2*2 liner+2*1.5 (calc geometry, finger 17 mm DIP)
thim_area = math.pi * 24 * 28 + math.pi / 4 * 24**2
thimble = printed(thim_area * 1.5, "PETG")
thim_liner = printed(math.pi * 19 * 28 * 2.0, "TPU")
ring = printed(math.pi * 26 * 20 * 2.0, "PETG")            # ID 22 (20 + liner), wall 2, w 20
ring_liner = printed(math.pi * 21 * 20 * 2.0, "TPU")
pod = printed(2 * (14 * 12 + 14 * 45 + 12 * 45) * 1.5, "PETG")  # 14x12x45 shell, 1.5 wall
magnet6x3 = math.pi / 4 * 6**2 * 3 / 1000 * dens["N52"]
bit = 0.866 * 4**2 * 28 / 1000 * dens["steel"]
holder = (math.pi / 4 * 7**2 - 0.866 * 4.6**2) * 12 / 1000 * dens["steel"] + 0.2
wire_per_mm = 4 * 0.25 / 100   # 4 x 26 AWG silicone, ~0.25 g per conductor per 100 mm (guess)
parts = [
 # name, g, x, where, tag
 ("thimble shell PETG 1.5 mm", thimble, 85, "finger", "calc"),
 ("thimble liner TPU 2 mm", thim_liner, 82, "finger", "calc"),
 ("spring-snap petals+music wire+trigger latch", 3.5, 85, "finger", "guess (wrap.md B ~6 g incl magnets)"),
 ("2x N52 6x3 petal magnets", 2 * magnet6x3, 88, "finger", "calc"),
 ("proximal ring PETG", ring, 20, "finger", "calc"),
 ("proximal ring liner TPU", ring_liner, 20, "finger", "calc"),
 ("base spine/module seat + 2 steel pins + seat pogo half", 4.0, 50, "finger", "guess (iface.md C 4 g)"),
 ("thumb wing PETG", 1.5, 80, "finger", "guess"),
 ("dead-man microswitch (side of thimble)", 1.0, 80, "finger", "guess"),
 ("lead on finger 4x26AWG, 0-100 mm", 100 * wire_per_mm, 50, "finger", "guess"),
 ("MODULE: drive pod shell PETG", pod, 52, "finger", "calc"),
 ("MODULE: Pololu HP 150:1 N20", 9.5, 55, "finger", "looked up: pololu.com/product/997 (brief)"),
 ("MODULE: H4 holder steel 7 OD x12 + magnet", holder, 80, "finger", "calc"),
 ("MODULE: H4 bit 28 mm", bit, 91, "finger", "calc"),
 ("MODULE: TPU bit cap", 0.5, 103, "finger", "guess"),
 ("MODULE: pogo half + latch", 3.0, 50, "finger", "guess (iface.md C 3 g)"),
 ("lead across hand, x -110..0", 110 * wire_per_mm, -55, "hand", "guess"),
 ("wrist band electronics block (cell+PCM+fuse+XIAO+DRV8830+wiring)", 25.0, -130, "arm", "guess (seed)"),
 ("wrist band housing 70x25x12 + strap", 10.0, -130, "arm", "guess"),
]
mf = mh = ma = 0.0; Mmcp = 0.0; Mwr = 0.0; xw = -110
for n, m, x, w, t in parts:
    P(f"  {n:62s} {m:5.1f} g  x={x:5d}  [{w}] ({t})")
    if w == "finger": mf += m; Mmcp += m * x * g / 1e6
    if w == "hand": mh += m
    if w == "arm": ma += m
    if w != "arm": Mwr += m * (x - xw) * g / 1e6
mt = mf + mh + ma
P(f"  m_f (distal of MCP) = {mf:.1f} g (calc); m_hand = {mh:.1f} g; m_wrist/arm = {ma:.1f} g; m_t = {mt:.1f} g (calc)")
P(f"  M_MCP = {Mmcp:.3f} N*m vs ~0.9 N*m extension capacity -> {Mmcp/0.9*100:.0f} % (calc)")
P(f"  M_wrist (wrist crease x={xw}, guess) = {Mwr:.3f} N*m (calc)")

# ---------------------------------------------------------------- 2. DRIVE TORQUE / SPEED
P("\n2. DRIVE: Pololu HP 6V 150:1 at 1S direct (scale 3.7/6, seed)")
k = 3.7 / 6
Ts6, n6, Is6 = 0.235, 210, 1.6     # (looked up: pololu.com/product/997 via brief)
Ts, n0, Is = Ts6 * k, n6 * k, Is6 * k
I0 = 0.08                          # no-load current at 1S (guess)
T_cap = 0.05                       # firmware cap (concept)
def rpm(T): return max(0.0, n0 * (1 - T / Ts))
def amps(T): return I0 + (Is - I0) * T / Ts
P(f"  stall {Ts:.3f} N*m, no-load {n0:.0f} rpm, stall current {Is:.2f} A at 3.7 V (calc)")
P(f"  stall torque already at output shaft (Pololu spec) -> no extra gear efficiency applied")
P(f"  DRV8830 1 A cap: stall current {Is:.2f} A < 1 A -> not limiting (calc)")
P(f"  T_drive = min(stall {Ts:.3f}, firmware cap {T_cap}) = {min(Ts,T_cap):.3f} N*m (calc)")
for T in (0.0, 0.02, 0.05, 0.1, 0.2):
    P(f"   T={T:.2f}: rpm {rpm(T):5.0f}, I {amps(T):.2f} A  {'(above cap - not reachable)' if T > T_cap else ''}{'(above stall)' if T>=Ts else ''}")
P(f"  torque margin: stall/cap = {Ts/T_cap:.1f}x; stall vs 0.2 N*m high setting = {Ts/0.2:.2f}x -> high setting impossible at 1S even uncapped (calc)")
# seating spike: rotor KE at 130 rpm output, J 0.6-1.6e-8 (guess drive.md)
for J in (0.6e-8, 1.6e-8):
    w_m = n0 * 150 * 2 * math.pi / 60
    E = 0.5 * J * w_m**2
    Tsp = E / math.radians(5)
    P(f"   seating spike J={J:.1e}: E={E*1000:.1f} mJ, spike if stopped in 5 deg bit = {Tsp:.2f} N*m -> soft-finish ramp needed (calc)")

# ---------------------------------------------------------------- 3. ANCHOR / REACTION PATH
P("\n3. REACTION PATH (twist): thimble + proximal ring friction, mu 0.5 (seed)")
mu = 0.5
def T_fric(p_kPa, r, w): return mu * p_kPa * 1e3 * 2 * math.pi * (r / 1e3)**2 * (w / 1e3)
sleeves = [("thimble r8.5 w20", 8.5, 20), ("prox ring r10 w20", 10, 20)]
for p in (4, 8, 16):
    tot = sum(T_fric(p, r, w) for _, r, w in sleeves)
    P(f"  p={p:2d} kPa: " + ", ".join(f"{n} {T_fric(p,r,w):.3f}" for n, r, w in sleeves) + f" -> total {tot:.3f} N*m (calc)")
per_kPa = sum(T_fric(1, r, w) for _, r, w in sleeves)
for T in (0.05, 0.1, 0.2, 0.3):
    P(f"  pressure needed for {T:.2f} N*m: {T/per_kPa:.1f} kPa (calc)")
T_anchor_8 = 8 * per_kPa
T_anchor_16 = 16 * per_kPa
P(f"  passive rings cannot raise pressure only during a drive, so strict T_anchor = 8 kPa value = {T_anchor_8:.3f} N*m (calc)")
P(f"  optimistic (nail-flat form fit loads bearing faces to 16 kPa in <=5 s pulses) = {T_anchor_16:.3f} N*m (calc)")
# thumb wing: thumb pulp contact ~150 mm2 (guess), wing lever 25 mm (guess)
A_th, lev = 150, 25
F16 = 16e3 * A_th / 1e6
P(f"  thumb wing (y~+25): thumb force for 0.05/0.2 N*m = {0.05/(lev/1e3):.1f}/{0.2/(lev/1e3):.1f} N; at 16 kPa on {A_th} mm2 pulp only {F16:.1f} N -> {F16*lev/1e3:.3f} N*m (calc; voluntary pinch is normally >>16 kPa)")
T_usable = min(T_cap, Ts, T_anchor_8)
P(f"  T_usable = min(T_drive {min(T_cap,Ts):.3f}, T_anchor {T_anchor_8:.3f}) = {T_usable:.3f} N*m (calc)")
P(f"  if cap raised to motor stall: T_usable = min({Ts:.3f}, {T_anchor_8:.3f}) = {min(Ts,T_anchor_8):.3f} N*m at {rpm(min(Ts,T_anchor_8)):.0f} rpm (calc)")

# ---------------------------------------------------------------- 4. PUSH PATH
P("\n4. PUSH PATH: 30 N nominal into thimble end cap")
A_tip = 150
P(f"  fingertip cap pressure 30 N / {A_tip} mm2 = {30/A_tip*1e3:.0f} kPa vs 200 kPa design, 615 kPa PPT (calc)")
P(f"  stop-strength 67 N -> {67/A_tip*1e3:.0f} kPa (calc) -> above 200 kPa design limit for a human peak push")
ez = 12; span = 60
Mp = 30 * ez / 1e3; Fc = Mp / (span / 1e3)
P(f"  bit at z=+{ez} mm: pitch moment {Mp:.2f} N*m, ring/thimble couple over {span} mm = {Fc:.1f} N")
P(f"  on ring dorsal half-pad 20x15=300 mm2 -> {Fc/300*1e3:.0f} kPa during push (calc) vs 16 kPa drive limit -> marginal FAIL")
P(f"  MCP moment from offset push 30 N x {ez} mm = {Mp:.2f} N*m vs 0.9 N*m capacity (calc)")

# ---------------------------------------------------------------- 5. BIT-TIP DEFLECTION
P("\n5. LATERAL BIT-TIP DEFLECTION (30 N push + T_usable)")
E_petg = 2000.0; E_st = 200000.0
Iz_pod = (12 * 14**3 - 9 * 11**3) / 12
F_lat = 3.0  # lateral load = 10 % of push from misalignment (guess)
L1, L2 = 45, 30
d_petg = F_lat * (L1**3 / 3 + L1**2 * L2 + L1 * L2**2) / (E_petg * Iz_pod)
d_bit = F_lat * 28**3 / (3 * E_st * 0.06 * 4**4)
roll_lo, roll_hi = 10 * T_usable / 0.2, 20 * T_usable / 0.2
d_roll_lo = ez * math.tan(math.radians(roll_lo)); d_roll_hi = ez * math.tan(math.radians(roll_hi))
d_lo = d_petg * 0.3 + d_bit + d_roll_lo; d_hi = d_petg + d_bit + d_roll_hi
d_mid = (d_lo + d_hi) / 2
P(f"  PETG pod as cantilever from ring (worst, thimble support ignored): {d_petg:.3f} mm (calc, I_z {Iz_pod:.0f} mm4)")
P(f"  steel bit 28 mm: {d_bit:.4f} mm (calc)")
P(f"  finger axial roll {roll_lo:.1f}-{roll_hi:.1f} deg at {T_usable} N*m (scaled from 10-20 deg @0.2, guess) x {ez} mm offset = {d_roll_lo:.2f}-{d_roll_hi:.2f} mm (calc)")
P(f"  total lateral tip deflection {d_lo:.2f}-{d_hi:.2f} mm, mid {d_mid:.2f} mm (calc)")
P(f"  with thumb wing braced: roll path bypassed by thumb -> ~{d_petg+d_bit+0.1:.2f} mm (guess)")

# ---------------------------------------------------------------- 6. ENERGY / RUNTIME
P("\n6. ENERGY / RUNTIME (300 mAh BT2.0 30C, 8.28 g, looked up betafpv.com)")
# 10 x M3x10 into PETG (20 turns), 10 x M2x6 into brass insert (12 turns); avg torque during run (guess)
jobs = [("M3x10 PETG", 10, 20, 0.045), ("M2x6 brass insert", 10, 12, 0.02)]
mAh = 0
for n, cnt, turns, Tavg in jobs:
    t = turns / rpm(Tavg) * 60; q = t * amps(Tavg) / 3.6
    mAh += cnt * q
    P(f"  {n}: {turns} turns at {rpm(Tavg):.0f} rpm = {t:.1f} s, {amps(Tavg):.2f} A, {q:.2f} mAh each x{cnt} (calc; Tavg guess)")
laser = 10 * 30 * 0.03 / 3.6; tester = 5 * 5 * 0.01 / 3.6; mcu = 30 * 60 * 0.005 / 3.6
mAh += laser + tester + mcu
P(f"  laser 10x30 s x 30 mA = {laser:.1f}, tester {tester:.2f}, XIAO+BLE 5 mA x 30 min = {mcu:.1f} mAh (guess currents)")
need = mAh / 0.8 / 0.8
P(f"  session total {mAh:.1f} mAh, with 80 % DoD x 80 % ageing = {need:.0f} mAh (calc) -> {300/need:.1f} sessions per charge (calc)")
P(f"  peak cell current {Is:.2f} A (stall, single fault) = {Is/0.3:.1f} C vs 30C rating (calc)")
P("  NOTE: 0.05 N*m cap likely cannot seat M3x10 into PETG (0.1-0.3 N*m guess, drive.md) -> hand finish needed")

# ---------------------------------------------------------------- 7. THERMAL (K2 check 6)
P("\n7. THERMAL: motor full stall 10 s, limiter failed")
Pst = Is * 3.7; E10 = Pst * 10; c = 0.5
dT = E10 / (9.5 * c)
P(f"  {Pst:.1f} W x 10 s = {E10:.0f} J into 9.5 g motor (c~0.5 J/gK guess) -> bulk +{dT:.0f} K (calc); case from 30 C -> ~{30+dT:.0f} C")
P("  motor sits in pod (z +8..+20) above a PETG floor; no motor touches skin -> pass if floor+liner kept")

# ---------------------------------------------------------------- 8. WRAP CLOSING SPEED (K2 check 8)
P("\n8. SPRING-SNAP PETAL CLOSING SPEED")
Favg, stroke, mpet = 2.0, 12, 1.0
v = math.sqrt(2 * Favg * stroke / 1e3 / (mpet / 1e3))
P(f"  spring avg {Favg} N over {stroke} mm into {mpet} g petal: v_max ~ {v:.1f} m/s free; snap <0.05 s -> avg {stroke/50:.2f} m/s (calc) >> 0.2 m/s -> FAIL check 8 unless soft edges")
P(f"  magnet hold 2x N52 6x3: 2x13.1 N to steel (looked up, seed) -> peel open by other hand, pass check 1")

# ---------------------------------------------------------------- 9. MODULE SEAT (K6)
P("\n9. MODULE SEAT: magnetic pogo + 2 x d3 steel pins + over-centre flick latch")
pin_sp = 12
F_pin = 0.9 / (pin_sp / 1e3)
P(f"  twist 0.9 N*m on 2 pins {pin_sp} mm apart: {F_pin:.0f} N per pin, bearing on 3x2.5 mm PETG = {F_pin/7.5:.0f} MPa vs ~30 MPa bearing (guess) -> pass")
P(f"  pull 45 N: latch lip shear 2x6 mm = {45/12:.1f} MPa; over-centre link tension 6x1.5 = {45/9:.1f} MPa vs 15 MPa -> pass")
P(f"  (a plain cantilever snap hook 6x1.5x8 would see {6*45*8/(6*1.5**2):.0f} MPa -> FAIL; latch must be over-centre)")
P(f"  bend 1.2 N*m over 30 mm seat = {1.2/0.03:.0f} N on latch -> {40/9:.1f} MPa pass; push 90 N on 14x20 face = {90/280:.2f} MPa pass (calc)")
P("  electrical: 4-wire lead (M_A, M_B, SW, ID/sense) -> no I2C to module; resistor ID on wire 4")

# ---------------------------------------------------------------- 10. COST
P("\n10. COST (USD, all guess unless noted)")
bom = [("Pololu HP 150:1 6V (#997)", 23), ("XIAO nRF52840 Sense", 16), ("DRV8830 breakout (Grove I2C mini motor)", 9),
       ("BETAFPV BT2.0 300 mAh 1S 30C, 8-pack", 20), ("1S PCM board + 3 A polyfuse", 2), ("Adafruit 5467 magnetic 6-pin pair", 5),
       ("N52 6x3 magnets pack", 8), ("d3 steel dowel pins", 3), ("3 mm D-shaft -> H4 holder adapter", 6), ("microswitch 1-3 A (D2F class)", 2),
       ("music wire / springs", 3), ("26 AWG 4-core silicone lead + JST", 6), ("wrist strap + buckle", 4),
       ("laser module 1 mW Class 2", 20), ("tester module pogo probes + divider", 3), ("MOSFETs/brake + thermistor + passives", 3)]
printed_g = (thimble + ring + pod + 3.5 + 4 + 1.5 + 10 + 8) * 3   # x3 for iteration (guess)
fil = printed_g * 0.03
tot = sum(c for _, c in bom) + fil
for n, c in bom: P(f"  {n:45s} ${c}")
P(f"  filament {printed_g:.0f} g x $0.03 = ${fil:.1f} (calc)"); P(f"  TOTAL ${tot:.0f} (calc from guesses)")

# ---------------------------------------------------------------- 11. PART COUNT / BUILD EFFORT
P("\n11. PART COUNT / BUILD EFFORT")
printed_parts = ["thimble", "thimble liner", "2 petals", "trigger latch", "ring", "ring liner", "spine/seat", "thumb wing",
                 "pod shell (2 halves)", "flick latch", "bit cap", "wrist box (2)", "laser shell", "tester shell"]
bought = ["motor", "XIAO", "DRV8830", "cell", "PCM", "fuse", "5467 pair", "4 magnets", "2 pins", "holder", "switch", "wire", "strap", "laser", "probes", "FETs"]
P(f"  printed parts ~{len(printed_parts)+3}, bought line items {len(bought)} (calc count)")
hours = dict(thimble_ring_fit=8, petal_snap=8, pod_holder=6, interface=5, wrist_electronics=5, firmware=10, print_test_iter=8)
H = sum(hours.values())
P(f"  hours {hours} = {H} h (guess)")

# ---------------------------------------------------------------- SCORES
P("\n" + "=" * 78); P("SCORES"); P("=" * 78)
# K1
s1 = lin(T_usable, [(0.05, 3), (0.10, 5), (0.20, 8), (0.30, 10)])
r_at = rpm(0.1) if Ts > 0.1 else 0
pen_rpm = -2 if rpm(T_usable) < 100 else (-1 if rpm(T_usable) > 300 else 0)
pen_def = -2 if d_mid > 1.0 else (-1 if d_mid >= 0.5 else 0)
K1 = max(0, s1 + pen_rpm + pen_def)
P(f"K1: T_usable {T_usable:.3f} N*m -> {s1:.1f}; rpm at cap {rpm(T_usable):.0f} (0.1 N*m not reachable; uncapped {r_at:.0f}) -> {pen_rpm}; defl {d_mid:.2f} mm -> {pen_def}; K1 = {K1:.1f}")
# K2
checks = {"1 off <=10 s power dead (magnet peel + slide thimble/ring + band buckle ~8 s)": True,
          "2 wrap actuator stall (no actuator)": True,
          "3 hardware dead-man in motor line + brake FET (design rule; DRV8830 has no EN pin)": True,
          "4 bit 11 mm past tip < 20 mm; no swept arm": True,
          "5 cell in wrist band proximal of crease, PCM + fuse in BOM": True,
          "6 motor not touching skin, +8 K on 10 s stall": True,
          "7 laser 1 mW Class 2, enable via H-bridge -> arrives off": True,
          "8 snap petals close >>0.2 m/s, rigid edges": False}
for k_, v_ in checks.items(): P(f"   {'PASS' if v_ else 'FAIL'}  {k_}")
K2 = 10 * sum(checks.values()) / 8
P(f"K2 = {K2:.2f}")
# K3
pts = dict(auto_wrap=1, extend=0, aiming=2, holster=2, look=1, tech=1)
K3 = 10 * sum(pts.values()) / 12
P(f"K3 points {pts} = {sum(pts.values())}/12 -> {K3:.2f}")
# K4
p_cont = 0.05 / per_kPa * 1.5
s_mf = lin(mf, [(15, 10), (30, 7), (50, 4), (80, 0)])
s_mt = lin(mt, [(80, 10), (150, 7), (250, 4), (400, 0)])
s_p = lin(p_cont, [(4, 10), (8, 7), (16, 3), (34, 0)])
don = 16
blocked = ["fist (pod splints PIP+DIP)", "pen pinch", "type with index", "write with pen"]
s_d = max(0, lin(don, [(10, 10), (30, 6), (60, 2), (120, 0)]) - len(blocked))
K4 = (s_mf + s_mt + s_p + s_d) / 4
P(f"K4: m_f {mf:.0f} g -> {s_mf:.1f}; m_t {mt:.0f} g -> {s_mt:.1f}; p_cont {p_cont:.1f} kPa (ring preload for 0.05 x1.5) -> {s_p:.1f};")
P(f"    don+doff {don} s (guess) - {len(blocked)} blocked {blocked} -> {s_d:.1f}; K4 = {K4:.2f}")
# K5
ded = ["bench: spring-snap trigger latch reliability/pinch", "bench: finger roll/anchor at 0.05 N*m + 30 N push (unmeasured)",
       "bench: Adafruit 5467 pins at ~1 A (no rating found)", "precision/lead: 3 mm D-shaft to H4 holder (machined or AliExpress >2 wk)",
       f"build {H} h -> {int((H-20)//20)} x 20 h over 20"]
K5 = max(0, 10 - 4 - int((H - 20) // 20))
P(f"K5 deductions: {ded} -> K5 = {K5}")
# K6
swap_t = 3
s_sw = lin(swap_t, [(2, 10), (5, 7), (15, 3), (30, 0)])
s_seat = 10; types = ["driver", "laser", "tester", "light"]
s_ty = min(10, 2 * len(types))
K6 = (s_sw + s_seat + s_ty) / 3
P(f"K6: swap {swap_t} s (guess) -> {s_sw:.1f}; seat all pass -> {s_seat}; types {types} -> {s_ty}; K6 = {K6:.2f}")
# K7
K7 = lin(tot, [(40, 10), (80, 7), (150, 4), (300, 0)])
P(f"K7: ${tot:.0f} -> {K7:.2f}")
W = dict(K1=22, K2=20, K3=18, K4=15, K5=12, K6=8, K7=5)
S = dict(K1=K1, K2=K2, K3=K3, K4=K4, K5=K5, K6=K6, K7=K7)
total = sum(W[k] * S[k] for k in W) / 10
P(f"\nWEIGHTED TOTAL = {total:.1f} / 100")
P("  " + ", ".join(f"{k} {S[k]:.2f}x{W[k]}" for k in W))
