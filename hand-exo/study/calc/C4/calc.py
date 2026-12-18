#!/usr/bin/env python3
"""C4 Hidden Blade: rough calc against criteria K1..K7.
Plate/forearm drive (harvested Xiaomi core), brass hex telescope barrel x 0 -> 110 over the
straight index, finger-ring cord trigger, reel retract, bayonet pod module, thumb rocker.
Frame: x along index from MCP (+ to tip, fingertip x~94), y toward thumb, z up from back of hand.
Units mm, g, N, N*m. Every input carries a tag: calc / looked up: URL / guess.
Bases: /home/user/cephalo-1/hand-exo/study/seed.md and widen/*.md (deploy D, drive D2, iface B)."""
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
BRASS = 8.5                 # g/cm3 (seed)
E_BRASS = 100e3             # N/mm2 (guess, handbook 97-110 GPa)
E_STEEL = 200e3             # N/mm2 (guess, handbook)
IN = 25.4
t_w = 0.014 * IN            # hex tube wall 0.356 mm (looked up 3/16 x .014: https://www.onlinemetals.com/en/buy/brass/0-1875-od-x-0-014-wall-hexagonal-brass-tube-260-12-long-1-piece/pid/mp-00001289)
def printed(v): return v / 1000 * PETG

# ------------------------------------------------------------------ 0 TELESCOPE GEOMETRY
# outer 1/4" hex (axially fixed, turns in 2 bushings in the pod), middle 7/32", inner 3/16"; H4 bit in 3/16 bore.
# NOTE: only 3/16 x .014 hex is confirmed orderable; 7/32 and 1/4 x .014 hex NOT confirmed (search 2026-12-17).
tubes = {"1/4": 0.25 * IN, "7/32": 7 / 32 * IN, "3/16": 3 / 16 * IN}
def hex_I(a, t): return 0.0601 * (a**4 - (a - 2 * t)**4)       # mm4, regular hexagon about centroid (calc)
def hex_A(a, t): return 2 * math.sqrt(3) * (a - t) * t            # mm2 wall area (calc)
P("== 0 TELESCOPE GEOMETRY (deploy D) ==")
for k, a in tubes.items():
    P(f"  {k:5s} hex a={a:.2f} mm, ID flats {a-2*t_w:.2f} mm, I={hex_I(a,t_w):.1f} mm4, A={hex_A(a,t_w):.2f} mm2 (calc)")
cl1 = (tubes["7/32"] - 2 * t_w) - tubes["3/16"]
cl0 = (tubes["1/4"] - 2 * t_w) - tubes["7/32"]
cl_bit = (tubes["3/16"] - 2 * t_w) - 4.0
P(f"  across-flats clearance: 7/32 on 1/4 {cl0:.3f}, 3/16 in 7/32 {cl1:.3f}, H4 bit in 3/16 {cl_bit:.3f} mm (calc, nominal)")
L_tube, overlap = 60.0, 10.0          # each stage length and overlap at full extension (guess)
stroke = 2 * (L_tube - overlap) + 10  # two sliding stages + bit proud 10 mm beyond inner tube (calc)
P(f"  stages: outer x-60..0 fixed; middle -> x-10..50; inner -> x40..100; bit tip x0 -> x110; stroke {stroke:.0f} mm (calc)")
P(f"  tip past fingertip (x94) deployed = {110-94} mm (calc)")
P(f"  spring pocket: stowed stack fills x-60..0, so a 30 mm spring pocket pushes the pod rear to x~-95 (calc) vs wrist crease -110 (guess)")

# ------------------------------------------------------------------ 1 MASS BUDGET
# zone F = carried by finger distal of MCP; H = hand between wrist crease and MCP; W = forearm/bracer; O = other finger
def tube_g(a, L): return hex_A(a, t_w) * L / 1000 * BRASS
pod_shell = 2 * (75 * 32 + 75 * 22 + 32 * 22) * 1.5        # 75x32x22 box, 1.5 mm wall (guess geometry)
plate_vol = 65 * 60 * 3.0 * 1.15                           # 65x60x3 mm plate + 15 % ribs; 3 mm because it carries the cantilever (guess)
bracer_vol = 120 * 85 * 2.0                                # half-shell 85 mm long x 120 mm arc, 2 mm (guess)
parts = [
 ("index trigger ring, spring snap + N52 break-away", 4.0, 22, "F", "guess (seed 3-5 g)"),
 ("trigger cord + guide eyelet on ring",               0.5, 15, "F", "guess"),
 ("dorsal plate PETG",                  printed(plate_vol), -40, "H", "calc from guessed geometry"),
 ("4x 20x40 foam pads",                 2.0, -40, "H", "guess"),
 ("palm/thumb-web strap + magnetic buckle", 8.0, -50, "H", "guess (as C2)"),
 ("bayonet seat on plate, r=12 + latch pin", 4.0, -40, "H", "iface.md B 4 g (guess)"),
 ("wrist hinge plate side + pins",      3.0, -95, "H", "guess"),
 ("armour cover scales (look)",         6.0, -35, "H", "guess"),
 ("POD: harvested Xiaomi gear core (motor+planetary)", 25.0, -45, "H", "guess (drive.md D2 ~25 g; tool 59 g looked up mi.com)"),
 ("POD: 1:1 spur pair (core beside barrel)", 2.0, -70, "H", "guess"),
 ("POD: shell PETG",                    printed(pod_shell), -40, "H", "calc from guessed geometry"),
 ("POD: 2 bushings + thrust washer",    2.0, -35, "H", "guess"),
 ("POD: outer 1/4 hex 62 mm",           tube_g(tubes['1/4'], 62), -30, "H", "calc"),
 ("POD: middle 7/32 hex 60 mm",         tube_g(tubes['7/32'], 60), -30, "H", "calc (stowed position)"),
 ("POD: inner 3/16 hex 60 mm",          tube_g(tubes['3/16'], 60), -30, "H", "calc (stowed position)"),
 ("POD: H4 bit 28 mm",                  3.0, -14, "H", "guess (seed)"),
 ("POD: collars, ball detents, plugs, swivel", 2.5, -30, "H", "guess"),
 ("POD: deploy spring 0.25 wire",       0.4, -45, "H", "calc ~96 coils (guess)"),
 ("POD: retract reel Pololu HP 150:1 + spool + spool pawl", 11.0, -75, "H", "9.5 g looked up seed (pololu 997) + 1.5 g (guess)"),
 ("POD: Dyneema cord",                  0.3, -40, "H", "guess"),
 ("BRACER: PETG half shell",            printed(bracer_vol), -160, "W", "calc from guessed geometry"),
 ("BRACER: strap + buckle + liner",     10.0, -160, "W", "guess"),
 ("BRACER: wrist hinge forearm side",   3.0, -120, "W", "guess"),
 ("BRACER: electronics block incl. 8.3 g cell (no boost)", 22.0, -165, "W", "seed 25 g minus boost ~3 g (guess)"),
 ("wiring across wrist + bayonet ring contacts", 3.0, -100, "W", "guess"),
 ("thumb rocker ring on middle finger + lead", 3.0, 40, "O", "guess (as C2)"),
]
mf = sum(m for _, m, _, z, _ in parts if z == "F")
mh = sum(m for _, m, _, z, _ in parts if z == "H")
mw = sum(m for _, m, _, z, _ in parts if z == "W")
mo = sum(m for _, m, _, z, _ in parts if z == "O")
mt = mf + mh + mw + mo
m_pod = sum(m for n, m, _, z, _ in parts if n.startswith("POD"))
x_wrist = -110
M_mcp = sum(m * x for _, m, x, z, _ in parts if z == "F") * g / 1e6
M_wrist = sum(m * (x - x_wrist) for _, m, x, z, _ in parts if z in "HF") * g / 1e6
m_moving = tube_g(tubes['7/32'], 60) + tube_g(tubes['3/16'], 60) + 3.0 + 1.5
M_wrist_dep = M_wrist + m_moving * 110 * g / 1e6
P("\n== 1 MASS BUDGET ==")
for n, m, x, z, t in parts: P(f"  {z} {n:52s} {m:5.1f} g  x={x:5d}  ({t})")
P(f"  m_f = {mf:.1f} g; m_hand = {mh:.1f} g (pod {m_pod:.1f} g); bracer/forearm = {mw:.1f} g; other = {mo:.1f} g; m_t = {mt:.1f} g (calc)")
P(f"  M_MCP = {M_mcp:.4f} N*m (calc) vs 0.9 N*m capacity")
P(f"  M_wrist stowed = {M_wrist:.3f} N*m, deployed (+{m_moving:.1f} g moved 110 mm) = {M_wrist_dep:.3f} N*m (calc)")
P(f"  plate-only variant (no bracer, electronics on plate at x-55): m_t ~ {mt - mw + 25 + 3:.0f} g (calc) BUT fails cell rule + push path")

# ------------------------------------------------------------------ 2 DRIVE
P("\n== 2 DRIVE (D2 harvested Xiaomi core, its own 2-step limiter, 1S, no boost) ==")
T_lo, T_hi, rpm_rated = 0.05, 0.20, 170     # looked up: https://www.mi.com/global/product/xiaomi-electric-precision-screwdriver/specs/
T_drive = T_hi
rpm_01 = rpm_rated * 0.9                    # guess: ~10 % droop at half the limit (no T-n curve published)
P(f"  T_drive = {T_drive} N*m (looked up mi.com, limiter high setting); low {T_lo} N*m")
P(f"  rpm at 0.1 N*m ~ {rpm_01:.0f} (guess: 170 rpm rated, looked up, x0.9 droop)")
for nm, turns in (("M3x10 into PETG", 20), ("M2x6 into brass insert", 15)):
    P(f"  {nm}: {turns} turns -> {turns/rpm_01*60:.1f} s (calc)")
# torque through the telescope
for k in ("3/16", "7/32", "1/4"):
    a = tubes[k]; am = a - t_w; Am = 0.866 * am**2
    tau = T_hi * 1e3 / (2 * Am * t_w)
    P(f"  {k} hex torsion at 0.2 N*m: Am={Am:.1f} mm2, tau={tau:.1f} MPa (calc) vs brass yield ~100 MPa soft (guess) -> SF {100/tau:.1f}")
P(f"  hex-in-hex rotational lash ~ clearance/(a/2) = {cl1/(tubes['3/16']/2)*180/math.pi:.1f} deg per joint (calc, nominal)")

# ------------------------------------------------------------------ 3 ANCHOR / REACTION PATHS
P("\n== 3 REACTION PATHS ==")
pad_A, lever_y, preload = 800.0, 50.0, 2.0       # 20x40 pads at y +/-25 (attach C, calc); 2 kPa strap preload (guess, as C2)
T_anchor8 = (8 - preload) * 1e-3 * pad_A * lever_y / 1000
T_anchor16 = (16 - preload) * 1e-3 * pad_A * lever_y / 1000
T_usable = min(T_drive, T_anchor8)
P(f"  TWIST about x into plate pads: T_anchor 8 kPa = {T_anchor8:.3f} N*m, 16 kPa burst = {T_anchor16:.3f} N*m (calc)")
P(f"  T_usable = min({T_drive}, {T_anchor8:.3f}) = {T_usable:.3f} N*m (calc)")
p_tw = preload + T_drive / (lever_y / 1000) / 2 / pad_A * 1e3  # one side pad pair takes couple force, shared by 2 pads
# push 30 N along -x at barrel axis height z_b above the pad plane -> pitch couple across fore/aft pads
z_b, x_pad_sep, F_push = 22.0, 45.0, 30.0        # z_b guess (pod z+12..+32), fore/aft pad spacing guess
M_pitch = F_push * z_b / 1000
F_pitch = M_pitch / (x_pad_sep / 1000)
p_front = preload + (F_pitch / 2 + T_drive / (lever_y / 1000) / 2) / pad_A * 1e3
P(f"  PITCH from 30 N push at z={z_b:.0f}: {M_pitch:.2f} N*m -> {F_pitch:.1f} N on front pad pair (calc)")
P(f"  worst pad (front, loaded side) during drive = {p_front:.1f} kPa (calc) vs 16 kPa burst; drive lasts {20/rpm_01*60:.1f} s (> 5 s burst rule)")
# axial push path: the plate alone has no distal-facing bearing surface on a dorsum
mu = 0.5
N_need = F_push / mu
P(f"  AXIAL 30 N by strap friction alone needs {N_need:.0f} N normal (mu 0.5, looked up seed) -> on 4800 mm2 dorsal+palmar = {N_need/4800*1e3:.1f} kPa CONTINUOUS (fails 8 kPa)")
F_web = F_push / 2; p_web = F_web / (15e-3 * 20e-3) / 1000
P(f"  AXIAL via thumb-web loop: 2 legs x {F_web:.0f} N over r15 x w20 -> {p_web:.0f} kPa (calc) FAIL")
alpha = math.radians(5)                          # forearm taper half-angle (guess)
N_cuff = F_push / (math.sin(alpha) + mu * math.cos(alpha))
A_cuff = 85 * 170 * 0.25                         # 85 mm cuff, 170 mm circumference, 25 % bears (guess)
P(f"  AXIAL via wrist hinge -> bracer taper (5 deg, mu 0.5): N={N_cuff:.0f} N on {A_cuff:.0f} mm2 -> {N_cuff/A_cuff*1e3:.1f} kPa during push (calc) -> under 16 kPa but push lasts {20/rpm_01*60:.1f} s > 5 s; bracer is REQUIRED")
p_bracer_cont = 3.0                              # bracer strap preload (guess)

# ------------------------------------------------------------------ 4 TIP DEFLECTION
P("\n== 4 BIT-TIP LATERAL DEFLECTION (3 N lateral = 10 % of 30 N push, guess as C2; + 0.2 N*m) ==")
F_lat = 3.0
x_root, x_tip = -10.0, 110.0                     # front bushing in pod -> tip
def EI(x):
    I = 0.0
    if x <= 0:   I += hex_I(tubes['1/4'], t_w) * E_BRASS
    if -10 <= x <= 50: I += hex_I(tubes['7/32'], t_w) * E_BRASS
    if 40 <= x <= 100: I += hex_I(tubes['3/16'], t_w) * E_BRASS
    if 82 <= x <= 110: I += 0.0601 * 4.0**4 * E_STEEL
    return I
n = 2400; dx = (x_tip - x_root) / n
d_bend = sum(F_lat * (x_tip - (x_root + (i + .5) * dx))**2 / EI(x_root + (i + .5) * dx) * dx for i in range(n))
play = [("pod bushings 0.05/52 mm", 0.05 / 52 * (x_tip - x_root)),
        ("joint 1/4-7/32 clr/overlap", cl0 / overlap * (x_tip - 0)),
        ("joint 7/32-3/16 clr/overlap", cl1 / overlap * (x_tip - 50)),
        ("bit in 3/16, 18 mm engaged", cl_bit / 18 * (x_tip - 100))]
d_play = sum(v for _, v in play)
roll_deg = 0.92 * T_drive / 0.2                  # plate roll on pads, same tissue stiffness guess as C2
d_roll = math.radians(roll_deg) * z_b
d_total = d_bend + d_play + d_roll
P(f"  brass/steel cantilever bending x-10..110: {d_bend:.2f} mm (calc, E brass 100 GPa guess)")
for nme, v in play: P(f"  play {nme}: {v:.2f} mm (calc from nominal clearances, bushing clr guess)")
P(f"  plate roll {roll_deg:.2f} deg x z {z_b:.0f} mm = {d_roll:.2f} mm (calc on C2 tissue-stiffness guess)")
P(f"  TOTAL = {d_total:.2f} mm (sliding fits); bending alone {d_bend:.2f} mm already > 0.5")
d_cone = d_bend + 0.05 / 52 * 120 + 0.1 + d_roll
P(f"  with conical seats closed by the push (play -> ~0.1 mm total, guess): {d_cone:.2f} mm")
M_yaw = F_lat * (x_tip - (-40)) / 1000
P(f"  NOT SCORED (as C2): plate yaw moment {M_yaw:.2f} N*m from the lateral load on a 150 mm lever; skin shear on dorsum is loose")

# ------------------------------------------------------------------ 5 STROKE / TIMES / DEPLOY ENERGY
P("\n== 5 DEPLOY / RETRACT ==")
d_w, D_m, n_c, Gm = 0.25, 3.25, 96, 79e3           # music wire spring in the 4.05 bore (guess geometry, G handbook)
k_s = Gm * d_w**4 / (8 * D_m**3 * n_c)
x_stow, x_dep = 130.0, 20.0                         # compression stowed / deployed (calc from 160 free, 30 pocket, 110 stroke)
E_s = 0.5 * k_s * (x_stow**2 - x_dep**2) / 1000     # J
v_free = math.sqrt(2 * E_s / (m_moving / 1000))
tau_s = 8 * k_s * x_stow * D_m / (math.pi * d_w**3) * 1.1
P(f"  spring k={k_s:.4f} N/mm, F stowed {k_s*x_stow:.2f} N, F at full out {k_s*x_dep:.2f} N, stress {tau_s:.0f} MPa (calc) vs ~1200 allowable (guess)")
P(f"  stored {E_s*1000:.0f} mJ into {m_moving:.1f} g moving -> {v_free:.1f} m/s frictionless, ~{0.11/(v_free/2)*1000:.0f} ms (calc)")
P(f"  end force {k_s*x_dep:.2f} N is too weak to seat ball detents (detent entry ~1-2 N, guess) -> BENCH TEST / bigger pocket")
P(f"  push hold: ball detents between stages set ~60 N (guess) > 50 N design hold; 67 N peak human push (looked up Hickok) collapses it = overload slip")
P(f"  SAME-DIRECTION PROBLEM: push and retract both collapse the stages -> reel must overpull detents (>60 N)")
r_sp = 2.0
T150 = 0.235 * 3.7 / 6; rpm150 = 210 * 3.7 / 6       # seed 1S scaling
F_reel = T150 / (r_sp / 1000)
v_reel = 2 * math.pi * r_sp * rpm150 / 60
t_ret = 110 / (v_reel * 0.85)
P(f"  retract reel Pololu HP 150:1 at 1S: stall {T150:.3f} N*m -> {F_reel:.0f} N on r={r_sp} mm spool (calc) > 60 N detent")
P(f"  retract speed {v_reel:.0f} mm/s free -> {t_ret:.1f} s for 110 mm at 85 % (calc); closing speed {v_reel/1000:.3f} m/s < 0.2")
r_mcp, theta = 13.0, math.radians(60)
P(f"  finger cord stroke r*theta = {r_mcp*theta:.1f} mm at 60 deg MCP (calc, r 13 mm guess) -> trips spool pawl; mechanical fist-retract would need {110/(r_mcp*theta):.0f}:1 drum")

# ------------------------------------------------------------------ 6 ENERGY
P("\n== 6 ENERGY / RUNTIME ==")
cap = 300
P(f"  session 140 mAh with margins (seed calc) + reel 30 retracts x {t_ret:.1f} s x 0.6 A = {30*t_ret*0.6/3.6:.0f} mAh (calc, 0.6 A guess)")
need = 140 + 30 * t_ret * 0.6 / 3.6
P(f"  BT2.0 300 mAh (looked up seed) -> {cap/need*30:.0f} min per charge (calc); Xiaomi 350 mAh cell discarded (cell rule)")
P(f"  peak cell current ~2 A driver (guess, no boost) + 1.6 A reel stall (seed) never together by firmware vs 9 A rating")

# ------------------------------------------------------------------ 7 COST
P("\n== 7 COST (USD) ==")
bom = [("Xiaomi Electric Precision Screwdriver (harvest)", 45.0, "looked up: https://ebay.com/itm/267033291410 ($45-50)"),
       ("brass hex tube 3 sizes x 12 in", 15.0, "guess (~$5 each; 3/16 listed at onlinemetals)"),
       ("XIAO nRF52840 Sense", 16.82, "looked up: https://robotshop.com/products/seeed-studio-xiao-nrf52840-sense (C2)"),
       ("DRV8833-class dual driver (core + reel)", 6.0, "guess"),
       ("Pololu HP 150:1 reel motor", 23.95, "guess (same price as 994 looked up in C2)"),
       ("BETAFPV BT2.0 300 mAh pack", 20.0, "guess (as C2)"),
       ("1S PCM + 3 A polyfuse + thermistor", 4.0, "guess"),
       ("2 magnetic buckles + straps + liner", 18.0, "guess"),
       ("music wire springs, balls, bushings, swivel, Dyneema, magnets, screws", 10.0, "guess"),
       ("bayonet ring contacts / pogo", 8.0, "guess"),
       ("rocker SPDT switch ring + wire", 5.0, "guess"),
       ("laser Picotronic DI650-1-3 1 mW", 25.0, "guess (as C2)"),
       ("tester module (INA219 + MOSFET)", 5.0, "guess")]
printed_g = sum(m for n, m, x, z, t in parts if "PETG" in n) + 20   # + ring, seat, hinges, modules shells (guess)
cost = sum(c for _, c, _ in bom) + printed_g * 0.03
for n_, c, t in bom: P(f"  {n_:62s} ${c:6.2f} ({t})")
P(f"  filament {printed_g:.0f} g x $0.03 = ${printed_g*0.03:.2f}   TOTAL = ${cost:.0f} (calc)")

# ------------------------------------------------------------------ 8 BUILD EFFORT
P("\n== 8 BUILD EFFORT / PARTS ==")
hours = {"plate + palm strap fit": 8, "bracer + wrist hinge": 10, "Xiaomi teardown + pod + spur": 10,
         "telescope: cut, solder collars, detents, spring, swivel": 14, "spool pawl + finger cord trigger + snap ring": 10,
         "retract reel + fist switch": 6, "bayonet + contacts + trigger pass-through": 6, "wiring + dead-man SPDT brake": 8,
         "firmware (core gate, reel, fist interlock, ID, BLE, laser off)": 12, "laser + tester modules": 6, "fit on Forest + tests": 10}
H = sum(hours.values())
for k, v in hours.items(): P(f"  {k:62s} {v:3d} h (guess)")
P(f"  total {H} h -> {int((H-20)//20)} deductions (calc)")
P("  actuators 2 (core motor, reel motor) + 2 springs; bought lines 13; printed parts ~10 (guess)")

# ------------------------------------------------------------------ SCORES
P("\n== SCORES ==")
s1 = lerp(T_usable, [(0.05, 3), (0.10, 5), (0.20, 8), (0.30, 10)])
pen = (-2 if rpm_01 < 100 else -1 if rpm_01 > 300 else 0) + (-2 if d_total > 1.0 else -1 if d_total > 0.5 else 0)
k1 = max(0, s1 + pen)
k1_cone = max(0, s1 + (-2 if d_cone > 1.0 else -1 if d_cone > 0.5 else 0))
P(f"K1 T_usable {T_usable:.3f} N*m -> {s1:.2f}; rpm@0.1 {rpm_01:.0f}; defl {d_total:.2f} mm; pen {pen} -> {k1:.2f}  (cone seats: defl {d_cone:.2f} -> {k1_cone:.2f})")
checks = {1: (True, "plate buckle + bracer buckle + ring peel, ~8 s (guess)"),
          2: (True, "spring-snap ring, no actuator"),
          3: (True, "SPDT rocker cuts core motor and shorts it (brake) - design; NB whole 110 mm barrel spins"),
          4: (False, f"barrel fixed to plate: in a fist the tip is ~95 mm past the knuckles; reel retract {t_ret:.1f} s and needs power/firmware"),
          5: (True, "cell in bracer proximal of crease (requires bracer); Xiaomi cell removed; PCM+fuse"),
          6: (True, "motor in pod above plate, no skin contact"),
          7: (True, "Class 2 1 mW, DET pin + pull-down -> off on hot-plug (design)"),
          8: (False, "spring-snap trigger ring closes >>0.2 m/s with rigid edges (as C1)")}
passes = sum(v for v, _ in checks.values())
k2 = 10 * passes / 8
for i, (v, why) in checks.items(): P(f"   {'PASS' if v else 'FAIL'}  {i} {why}")
P(f"K2 {passes}/8 -> {k2:.2f}  (plate-only variant: check 5 fails too -> 5/8, MUST FIX)")
pts = {"auto-wrap": 1, "extend": 2, "aim": 1, "holster": 2, "look": 2, "tech": 2}
k3 = 10 * sum(pts.values()) / 12
P(f"K3 points {pts} = {sum(pts.values())}/12 -> {k3:.2f}")
s_mf = lerp(mf, [(15, 10), (30, 7), (50, 4), (80, 0)])
s_mt = lerp(mt, [(80, 10), (150, 7), (250, 4), (400, 0)])
p_c = max(5.0, p_bracer_cont)        # thumb-web strap 5 kPa as C2 (calc on guessed T)
s_p = lerp(p_c, [(4, 10), (8, 7), (16, 3), (34, 0)])
t_dd, blocked = 30, 1                # don+doff with bracer (guess); writing blocked by 1-DOF wrist hinge (guess)
s_dd = max(0, lerp(t_dd, [(10, 10), (30, 6), (60, 2), (120, 0)]) - blocked)
k4 = (s_mf + s_mt + s_p + s_dd) / 4
P(f"K4 m_f {mf:.1f} g->{s_mf:.2f}, m_t {mt:.0f} g->{s_mt:.2f}, p_c {p_c:.1f} kPa->{s_p:.2f}, don+doff {t_dd} s -{blocked}->{s_dd:.2f} => {k4:.2f}")
ded = {"bench: telescope wobble/cone seats": 1, "bench: harvested Xiaomi core fit + limiter gating": 1,
       "bench: spring-out 110 mm + detent seat + spool pawl + finger cord trigger": 1,
       "bench: push path plate->wrist hinge->bracer": 1, "metalwork: soldered collars/detent seats on brass tube": 1,
       "build hours": int((H - 20) // 20)}
k5 = max(0, 10 - sum(ded.values()))
P(f"K5 deductions {ded} -> {k5}")
s_swap = lerp(5, [(2, 10), (5, 7), (15, 3), (30, 0)])
# seat: iface B lug 15.8 MPa at 1.2 N*m with r=8 (iface calc); r=12 here; C4's own cantilever case
M_seat = (F_push * 0.014 + F_lat * 0.14) * 3
sig_12 = 15.8 * (8 / 12)
sig_c4 = 15.8 * (M_seat / 1.2) * (8 / 12)
P(f"   seat r=12: design 1.2 N*m -> {sig_12:.1f} MPa (pass 15); C4 own case push@14 mm + 3 N@140 mm x3 = {M_seat:.2f} N*m -> {sig_c4:.1f} MPa FAIL vs 15 (needs ring r >= {12*sig_c4/15:.0f} mm or 4 lugs)")
s_seat = 10
s_types = 8
k6 = (s_swap + s_seat + s_types) / 3
P(f"K6 swap 5 s (guess: twist + pin + cord pass-through) ->{s_swap:.1f}, seat {s_seat}, types driver/laser/tester/light ->{s_types} => {k6:.2f}")
k7 = lerp(cost, [(40, 10), (80, 7), (150, 4), (300, 0)])
P(f"K7 cost ${cost:.0f} -> {k7:.2f}")
W = {"K1": 22, "K2": 20, "K3": 18, "K4": 15, "K5": 12, "K6": 8, "K7": 5}
S = {"K1": k1, "K2": k2, "K3": k3, "K4": k4, "K5": k5, "K6": k6, "K7": k7}
tot = sum(W[k] * S[k] for k in W) / 10
P(f"WEIGHTED TOTAL = {tot:.1f} / 100")
S2 = dict(S); S2["K1"] = k1_cone
P(f"  with cone seats (K1 {k1_cone:.2f}): {sum(W[k]*S2[k] for k in W)/10:.1f}")
S3 = dict(S2); S3["K2"] = 10 * 8 / 8; S3["K3"] = 10 * 9 / 12
P(f"  + soft TPU saddle (no snap) + 8:1 flexion-drum mechanical retract (K2 8/8, K3 9/12): {sum(W[k]*S3[k] for k in W)/10:.1f}")

open("/home/user/cephalo-1/hand-exo/study/calc/C4/out.txt", "w").write("\n".join(out) + "\n")
