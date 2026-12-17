#!/usr/bin/env python3
"""C6-R "Switchblade Sixth Digit", refined.  Deeper calc for the REFINE stage.
Frame: x along the index from the MCP (+ to tip, fingertip x~94), y toward the thumb, z up,
z=0 on the finger centreline.  Units mm, g, N, N*m.  Every input tagged (calc)/(looked up: URL)/(guess).
Rough version: ../../calc/C6/calc.py.  Rules: ../../seed.md section 3, ../../score.md.

Main changes vs rough C6:
  * PUSH goes through the bare index finger: a thrust cup on the arm tip takes the fingertip pulp
    (the precision-screwdriver 'index on the swivel cap' grip).  Web loops deleted, no wrist strut.
  * Cradle petals moved onto that cup (press fingertip into cup -> petals close).  m_f stays 0.
  * Drive 150:1 HP 6V + DRV8833 chopping at 1.54 A (0.13 ohm) + firmware torque loop 0.05..0.20.
  * Arm spine pultruded CF 10x10x1, V-block landing at x+20 preloaded by the toggle.
  * Cell, PCM, fuse, boost in a wrist band (proximal of the crease); arm swing only while a held switch.
"""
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
PETG = 1.27 * 0.75            # printed g/cm3 (seed, guess)
def printed(v_mm3): return v_mm3 / 1000 * PETG

U_POL = "looked up: https://www.pololu.com/product/997/specs"
U_ES08 = "looked up: https://www.fpvfaster.com.au/collections/motor/products/emax-es08-ma-ii-mini-metal-gear-analog-servo"
U_ES08t = "looked up: https://manuals.plus/asin/B08VDZDRJV (0.12 s/60 deg, 1.6 kg*cm @4.8 V)"
U_BT = "looked up: https://betafpv.com/products/bt2-0-300mah-1s-30c-battery-8pcs"
U_BOOST = "looked up: https://www.pololu.com/product/4013 (15.2x15.2x5.6 mm, 1.5 g, 4 A in)"
U_DRV = "looked up: https://www.pololu.com/product/2130 + https://www.ti.com/document-viewer/DRV8833/datasheet"
U_MR117 = "looked up: https://www.lily-bearing.com/products/mr117zz/ (0.71 g)"
U_MR63 = "looked up: https://www.lily-bearing.com/products/mr63zz/ (0.28 g)"
U_CF = "looked up: https://www.easycomposites.co.uk/10mm-8mm-carbon-fibre-box-section"
U_PPT = "looked up: https://pesquisa.bvsalud.org/paraguay/resource/es/mdl-15629873 (via widen/attach.md)"
U_HICK = "looked up: https://www.eng.mu.edu/nagurka/Hickok_Screwdriver-bit-head%20_HFES%202014_Final.pdf"

# ============================================================ 0 GEOMETRY
P("== 0 GEOMETRY (deployed) ==")
pin = (-10.0, 21.0)            # pivot pin x, z; pin axis along y; fork y+17..+27 (guess layout)
y_bit, z_bit = 22.0, 0.0       # bit axis beside the index, at finger-centre height (layout)
x_vb = 20.0                    # V-block landing post on the radial outrigger (layout)
x_tip = 120.0                  # bit tip (H4 28 mm bit, 14 mm exposed past the holder nose)
x_cup = 98.0                   # thrust-cup floor, 4 mm ahead of fingertip x 94
P(f"  pin (x{pin[0]:.0f}, z+{pin[1]:.0f}), bit axis y+{y_bit:.0f} z{z_bit:.0f}, V-block x+{x_vb:.0f}, cup floor x{x_cup:.0f}, bit tip x{x_tip:.0f} (layout, guess)")
P(f"  pin->bit tip {x_tip-pin[0]:.0f} mm; tip {x_tip-94:.0f} mm past fingertip (calc)")
P(f"  pod inner face y+15 vs finger half-width 8.5 at the middle phalanx -> {15-8.5:.1f} mm gap (calc, finger 17 mm at DIP brief)")
P(f"  stowed (180 deg about the pin): (x,z)->(2*{pin[0]:.0f}-x, 2*{pin[1]:.0f}-z): pod x-124..-70 z+34..+50, bit nose x{2*pin[0]-x_tip:.0f} (calc)")
P(f"  swing peak height at 90 deg: pin z+21 + {x_tip-pin[0]:.0f} = z+{pin[1]+x_tip-pin[0]:.0f} (calc)")

# ============================================================ 1 MASS
parts = [
 # zone H = plate (between wrist crease and MCP), A = moving arm, W = wrist band, O = other finger
 ("plate PETG 70x84x2.5 +15% ribs, 25% pocketed", printed(70*84*2.5*1.15)*0.75, -40, "H", "calc from layout (guess pocketing)"),
 ("radial outrigger + V-block post", printed(30*20*4 + 10*14*8), -5, "H", "calc from layout"),
 ("pivot boss + fork bushing block", 3.0, -10, "H", "guess"),
 ("2 foam pads 28x55x3 + TPU liner", 1.5, -40, "H", "guess"),
 ("palm strap 20 mm + side-release buckle", 6.0, -45, "H", "guess"),
 ("ES08MA II arm servo 23x11.5x24", 12.0, -33, "H", U_ES08),
 ("m0.5 22T gear pair + friction clutch washers", 2.0, -15, "H", "guess"),
 ("2x MR63ZZ + 3x24 steel pin", 2*0.28 + 0.785*9*24*7.85/1000, -10, "H", U_MR63 + " + pin calc"),
 ("over-centre toggle + spring", 2.0, 5, "H", "guess"),
 ("plate electronics: XIAO nRF52840 Sense, DRV8833 carrier, LDO, OR gate, box", 8.0, -59, "H", "guess"),
 ("armour scales", 6.0, -35, "H", "guess"),
 ("Adafruit 5467 plate half + 250 mm 6-core lead", 6.0, -95, "H", "guess"),
 ("cable loop across pivot", 1.0, -10, "H", "guess"),
 ("ARM spine CF 10x10x1, 60 mm", 36*60*1.55/1000, 20, "A", U_CF + " (1.55 g/cm3 guess)"),
 ("ARM printed root fork + crank", 4.0, 35, "A", "guess"),
 ("ARM module seat (dovetail) + latch button", 3.0, 70, "A", "guess (iface.md A)"),
 ("MODULE shell", 5.0, 75, "A", "guess (iface.md A)"),
 ("MODULE Pololu 150:1 HP 6V gearmotor", 9.5, 73, "A", "guess (9.5 g listed for the 10x12 HPCB family, " + U_POL + ")"),
 ("MODULE MR117ZZ nose bearing", 0.72, 93, "A", U_MR117),
 ("MODULE D-shaft->holder coupling", 1.0, 88, "A", "guess"),
 ("MODULE magnetic H4 holder", 2.0, 98, "A", "guess"),
 ("MODULE H4 bit 28 mm", 3.0, 106, "A", "looked up via widen/deploy.md (calc 3.0 g)"),
 ("MODULE 6 pogo + ID EEPROM + thermistor + TPU sleeve", 2.0, 70, "A", "guess"),
 ("CRADLE thrust cup + bracket", 3.0, 94, "A", "guess"),
 ("CRADLE 3 TPU petals + links", 2.0, 92, "A", "guess"),
 ("CRADLE 2.2 g servo 16x8.2x16.5", 2.2, 78, "A", "brief (HobbyKing)"),
 ("CRADLE FSR + wire", 1.0, 96, "A", "guess"),
 ("wiring along arm", 1.5, 40, "A", "guess"),
 ("BAND PETG shell + strap + buckle", 13.0, -160, "W", "guess"),
 ("BAND BETAFPV BT2.0 300 mAh 67.3x11.8x6.1", 8.28, -160, "W", U_BT),
 ("BAND PCM + 4 A-hold polyfuse", 1.0, -185, "W", "guess"),
 ("BAND U3V40F6 6 V boost", 1.5, -185, "W", U_BOOST),
 ("BAND box + charge port + band half of 5467", 7.0, -175, "W", "guess"),
 ("BAND module rack + parked laser module", 9.0, -170, "W", "guess"),
 ("rocker ring on middle finger", 3.0, 30, "O", "guess (power.md A)"),
]
Z = lambda z: sum(m for _, m, _, zz, _ in parts if zz == z)
mH, mA, mW, mO = Z("H"), Z("A"), Z("W"), Z("O")
m_t = mH + mA + mW + mO
m_f = 0.0
xA = sum(m*x for _, m, x, z, _ in parts if z == "A") / mA
xA_st = 2*pin[0] - xA
x_wr = -110.0
def M_wrist(xa):
    return (sum(m*(x - x_wr) for _, m, x, z, _ in parts if z in "HO") + mA*(xa - x_wr)) * g / 1e6
P("\n== 1 MASS BUDGET ==")
for n, m, x, z, tg in parts: P(f"  {z} {n:68s} {m:5.2f} g x={x:5.0f} ({tg})")
P(f"  m_f = {m_f:.0f} g (calc: nothing rides on the index; cup and petals hang on the arm)")
P(f"  plate {mH:.1f} g, arm+module+cradle {mA:.1f} g, wrist band {mW:.1f} g, other {mO:.1f} g -> m_t = {m_t:.1f} g (calc)")
P(f"  arm CoM x={xA:.0f} deployed, x={xA_st:.0f} stowed (calc)")
P(f"  wrist moment (palm down, hand parts only): stowed {M_wrist(xA_st):.3f}, deployed {M_wrist(xA):.3f} N*m (calc)")

# ============================================================ 2 DRIVE
P("\n== 2 DRIVE: Pololu 150:1 HP 6V (#997) on U3V40F6 6 V, DRV8833 ==")
T_st, n0, I_st, I0 = 0.235, 210.0, 1.6, 0.10      # 2.4 kg*cm, 210 rpm, 1.6 A, 100 mA free (looked up 997)
kt = T_st / (I_st - I0)
R_s = 0.13; I_chop = 0.2 / R_s                     # DRV8833 Vref 200 mV fixed (looked up 2130/TI)
T_hw = kt * (I_chop - I0)
T_set = 0.20                                       # firmware torque loop top step (design)
def rpm(T, V=6.0): return n0*V/6.0 * (1 - T/(T_st*V/6.0))
P(f"  kt {kt:.3f} N*m/A at the bit (calc, linear, efficiency inside the stall figure, {U_POL})")
P(f"  hardware chop {I_chop:.2f} A with {R_s} ohm 1206 -> ceiling {T_hw:.3f} N*m (calc, {U_DRV}); stall {T_st} = absolute fault ceiling")
P(f"  firmware loop reads the sense-resistor voltage (ADC, RC filtered): steps 0.05/0.10/0.15/0.20 N*m -> T_drive {T_set:.2f} (design)")
P(f"  rpm @0.02 run-down {rpm(0.02):.0f}, @0.10 {rpm(0.1):.0f}, @0.20 {rpm(0.2):.0f} (calc)")
P(f"  1S DIRECT (no boost) @3.7 V: stall {T_st*3.7/6:.3f} N*m, rpm@0.1 {rpm(0.1,3.7):.0f} -> cannot reach 0.2: boost required (calc)")
Pc = lambda Vc: 6.0*I_chop/0.85/Vc
P(f"  cell current at chop: {Pc(3.7):.2f} A @3.7 V, {Pc(3.5):.2f} A @3.5 V vs U3V40F6 4 A in / BT2.0 9 A (30C) (calc; 85 % boost guess)")
P(f"  torque margin: 0.20 set = {0.2/T_st*100:.0f} % of extrapolated stall; Pololu calls stall figures theoretical and warns stalls may damage the gearbox ({U_POL}) -> seat bursts <=1 s, firmware stall stop 0.5 s")
J_rot = 0.5*1.5e-3*(4e-3)**2       # 1.5 g rotor, r 4 mm (guess) -> kg m2
N = 150.58
J_ref = J_rot * N**2
for nm, w_rpm in (("full speed", rpm(0.02)), ("soft-finish 40 rpm", 40.0)):
    w = w_rpm*2*math.pi/60; KE = 0.5*J_ref*w**2; th = math.radians(5)
    P(f"  seating overshoot {nm}: KE {KE*1e3:.1f} mJ over 5 deg -> +{KE/th:.3f} N*m (calc; rotor J {J_rot:.1e} kg m2 guess, ratio {N} looked up)")
turns = {"M3x10, 0.5 pitch": 20, "M2x6, 0.4 pitch": 15}
for k, tn in turns.items():
    t = (tn-2)/(rpm(0.02)/60) + 2/(40/60)
    P(f"  {k}: {tn} turns -> {t:.1f} s ({tn-2} fast + 2 soft-finish turns) (calc)")
t_scr = (20-2)/(rpm(0.02)/60) + 2/(40/60)

# ============================================================ 3 REACTIONS
P("\n== 3 LOAD PATHS ==")
A_pad, L_pad, p0 = 28*55, 56.0, 2.0        # mm2, mm, kPa preload (layout, guess)
T_anchor = (8 - p0)*1e3 * A_pad*1e-6 * L_pad*1e-3
p_drive = p0 + T_set / (A_pad*1e-6 * L_pad*1e-3) / 1e3
p_fault = p0 + (T_st + 0.62) / (A_pad*1e-6 * L_pad*1e-3) / 1e3
P(f"  TWIST: arm -> pin (bearings 20 mm span: {T_set/0.020:.0f} N each) + V-block -> plate -> 2 pads 28x55 at y-2/-58 (L {L_pad:.0f})")
P(f"    T_anchor @8 kPa = {T_anchor:.3f} N*m (calc); pads at 0.20 N*m: {p_drive:.1f} kPa; worst fault (stall + full-speed overshoot): {p_fault:.1f} kPa < 34 (calc)")
F, F_pk = 30.0, 67.0                       # design push (seed), peak user push (Hickok)
A_pulp = 180.0                             # cup floor contact, 12x16 mm ellipse-ish (guess)
P(f"  PUSH (new path): bit -x at y+22, fingertip pulp +x into the cup at y 0 -> no net x-force on arm or plate")
P(f"    pulp {F/A_pulp*1e3:.0f} kPa at 30 N vs 200 kPa design (C2 rule); 67 N peak ({U_HICK}) -> {F_pk/A_pulp*1e3:.0f} kPa < 615 kPa PPT ({U_PPT}) (calc)")
M_c = F*y_bit/1e3
L_cp = x_cup - pin[0]
F_lat = M_c / (L_cp/1e3)
P(f"    in-plane couple {M_c:.2f} N*m -> {F_lat:.1f} N lateral at cup (onto finger side) and {F_lat:.1f} N at the pin (calc, lever {L_cp:.0f} mm)")
A_side = 100.0; P(f"    cup side wall on the finger: {F_lat/A_side*1e3:.0f} kPa over 100 mm2 (guess area) (calc)")
N_strap = p0*1e3*2*A_pad*1e-6; f_fric = 0.5*N_strap
A_fl = 25*50
p_fl = p0 + max(0, F_lat - f_fric)/A_fl*1e3
P(f"    plate: {F_lat:.1f} N toward ulnar; pad friction 0.5 x {N_strap:.1f} N = {f_fric:.1f} N; rest on ulnar flange 25x50 -> {p_fl:.1f} kPa (calc) PASS 8")
M_pitch = F*(pin[1]-z_bit)/1e3
P(f"    about the pin: bit push +{M_pitch:.2f} N*m (into stop), fingertip push -{M_pitch:.2f} (lift) -> net 0 (calc: both forces at z 0)")
P(f"  PUSH with no finger in cup: {M_pitch:.2f} N*m into the V-block ({M_pitch/((x_vb-pin[0])/1e3):.0f} N), but 30 N would go plate->skin by friction")
p_nf = F/(0.5*2*A_pad*1e-6)/1e3
P(f"    -> {p_nf:.0f} kPa pads equivalent (fails) -> HARD RULE: spin enabled only if cup FSR >2 N (finger seated)")
P("  REJECTED push paths (for the record):")
P("    web loops (rough C6): 31 / 19 kPa (calc, calc/C6)")
Lc, w_side = 100.0, 30.0
for off in (42.0,):
    M = F*off
    p_yaw = 6*M/(w_side*Lc**2)*1e3
    P(f"    wrist cuff + hinged strut: push line is {off:.0f} mm radial of forearm axis -> {M/1e3:.2f} N*m yaw on a 100 mm cuff -> +{p_yaw:.0f} kPa at cuff ends (calc, 6M/(wL^2), 30 mm strips) + 7.5 kPa axial -> fails 16")
M_up_hold = 0.5
P(f"  LATCH: push loads none of it (net 0 about pin). Toggle preloads V-block 20 N (guess); lift breakaway {M_up_hold} N*m = {M_up_hold/((x_tip-pin[0])/1e3):.1f} N up at tip (design: folds up if snagged)")
F_lat3 = 0.1*F
F_vb = F_lat3*(x_tip-pin[0])/(x_vb-pin[0])
P(f"  V-block lateral at 3 N tip side load: {F_vb:.0f} N vs 20 N preload x tan45 -> holds (calc)")
P(f"  pin 3 mm double shear at {F_vb+F_lat:.0f} N: {(F_vb+F_lat)/(2*math.pi*1.5**2):.1f} MPa (calc) trivial")
P(f"  arm weight pitch on plate, deployed: {mA/1000*g*(xA+40)/1e3:.3f} N*m -> {mA/1000*g*(xA+40)/1e3/0.04/(A_pad*1e-6)/1e3:.1f} kPa (calc)")

# ============================================================ 4 DEFLECTION
P("\n== 4 BIT-TIP LATERAL DEFLECTION (3 N side = 10 % of push, guess as all concepts; + 0.20 N*m) ==")
E_cf, E_petg, E_st = 110e3, 2.0e3, 200e3                       # MPa (guess CF pultruded, seed PETG, steel)
I_cf = (10**4 - 8**4)/12
I_pod = (16*18**3 - 11*13**3)/12      # pod box y=18? width 14..18: 18 (y) x 16 (z), wall 2.5
I_pod = (16*18**3 - 11*13**3)/12
I_bit = 0.0601*4**4
segs = [(x_vb, 50, E_cf*I_cf), (50, 104, E_petg*I_pod), (104, x_tip, E_st*I_bit)]
# unit-load method: delta = sum int (M m / EI) dx, M = F (xt - x), m = (xt - x)
d_b = 0.0
for a, b, EI in segs:
    nstep = 400; h = (b - a)/nstep
    for i in range(nstep):
        x = a + (i+0.5)*h; d_b += F_lat3*(x_tip - x)**2/EI*h
d_vb = 2*0.01/(x_vb-pin[0])*(x_tip-x_vb)          # 0.01 mm contact/bearing give at pin and V (guess)
d_pod = 0.05                                       # module seat + nose bearing (guess)
dp = T_set/(A_pad*1e-6*L_pad*1e-3)/1e3
roll = 2*dp*(0.4/5)/L_pad                          # C2 tissue model 0.4 mm @5 kPa (guess)
r_roll = math.hypot(y_bit-(-30), 14 - z_bit)       # roll centre mid-pads y-30 z+14 (layout)
d_roll = roll*r_roll
d_tot = d_b + d_vb + d_pod + d_roll
P(f"  stepped cantilever V-block->tip (CF EI {E_cf*I_cf:.2e}, pod {E_petg*I_pod:.2e}, bit {E_st*I_bit:.2e} N mm2): {d_b:.3f} mm (calc)")
P(f"  pin + V-block give 2x0.01 mm over {x_vb-pin[0]:.0f} mm, x{x_tip-x_vb:.0f} lever: {d_vb:.3f} mm (calc on guessed give)")
P(f"  module seat + nose bearing {d_pod} mm (guess)")
P(f"  plate roll: dp {dp:.2f} kPa -> {math.degrees(roll):.2f} deg x {r_roll:.0f} mm (roll centre to bit axis) = {d_roll:.2f} mm (calc, tissue guess)")
P(f"  TOTAL {d_tot:.2f} mm (calc); tissue x0.7 -> {d_b+d_vb+d_pod+0.7*d_roll:.2f}, x1.3 -> {d_b+d_vb+d_pod+1.3*d_roll:.2f}")
P(f"  not counted (helps): finger seated in the cup adds lateral stiffness ~2 N/mm (guess)")

# ============================================================ 5 SWING + WRAP
P("\n== 5 ARM SWING, LATCH, CRADLE ==")
L_arm = (x_tip - pin[0])/1e3
I_arm = sum(m/1000*((x - pin[0])/1e3)**2 for _, m, x, z, _ in parts if z == "A")
for V, T_s, t60 in ((4.8, 1.6*0.0981, 0.12), (6.0, 2.0*0.0981, 0.10)):
    t_sw = 3*t60*1.3                                   # +30 % loaded (guess)
    w_avg = math.pi/t_sw; alpha = w_avg/(t_sw/4)
    T_need = I_arm*alpha + mA/1000*g*(xA - pin[0])/1e3
    P(f"  ES08MA II @{V} V: stall {T_s:.3f} N*m, 180 deg in {t_sw:.2f} s loaded; need {T_need:.3f} N*m ({T_need/T_s*100:.0f} %) (calc; {U_ES08t if V<5 else 'looked up: https://rees52.com/products/emax-es08ma-ii-12g-mini-metal-gear-analog-servo-for-rc-model-rs1343'})")
t_sw = 3*0.10*1.3; w_pk = 1.5*math.pi/t_sw
P(f"  arm inertia {I_arm*1e6:.0f} kg mm2, moving mass {mA:.1f} g (calc); peak tip speed {w_pk*L_arm:.1f} m/s, KE {0.5*I_arm*w_pk**2*1e3:.0f} mJ (calc)")
T_cl = 0.08
P(f"  friction clutch {T_cl} N*m -> {T_cl/L_arm:.2f} N at tip if blocked; clutch failed: {2.0*0.0981/L_arm:.1f} N (calc)")
P("  HELD ARM SWITCH: rocker both ends held 1.5 s arms; swing runs only while held: P-FET cuts servo V+ on release (hardware) -> arm stops in ~1 gear-train friction stop (guess)")
F22 = 0.1*0.0981/0.008; A_pet = 3*12*15
P(f"  cradle 2.2 g servo 0.1 kg*cm on 8 mm horn: stall {F22:.2f} N on {A_pet} mm2 = {F22/A_pet*1e3:.1f} kPa (calc); bias-open springs + back-drivable, pull tab")
P(f"  petal tip speed ~0.1 m/s (guess: 12 mm in 0.12 s)")

# ============================================================ 6 ENERGY
P("\n== 6 ENERGY / RUNTIME (30 min session, guess duty from power.md) ==")
eta, Vc = 0.85, 3.7
def mAh6(I6, t_s): return I6*6.0/eta/Vc*t_s/3.6
E_scr = 20*(mAh6(0.35, t_scr-1.0) + mAh6(I_chop, 1.0))
E_sw = 2*25*mAh6(0.6, 0.4)
E_cr = 25*0.3*0.3/3.6*1.0
E_base = (8e-3*1800 + 10e-3*1800 + 30e-3*300)/3.6
tot = E_scr + E_sw + E_cr + E_base
P(f"  screws 20 x ({t_scr-1:.1f} s @0.35 A + 1 s @{I_chop:.2f} A at 6 V): {E_scr:.1f} mAh; swings 50 x 0.4 s @0.6 A: {E_sw:.1f}; cradle {E_cr:.1f}; MCU+LED+laser {E_base:.1f} (calc)")
P(f"  session {tot:.0f} mAh; usable 300 x 0.8 x 0.8 = 192 mAh -> {192/tot*30:.0f} min (calc, {U_BT})")
P(f"  brown-out stow reserve: 1 swing = {mAh6(0.6,0.4):.3f} mAh -> firmware stows at 3.45 V loaded, refuses to arm < 3.55 V (guess thresholds)")
R_m = 6.0/I_st
P_st = I_chop**2*R_m
P(f"  10 s stall at {I_chop:.2f} A: {P_st:.1f} W -> {P_st*10/(9.5*0.45):.0f} K adiabatic in 9.5 g (c 0.45 J/gK guess) -> firmware stall stop 0.5 s + 40 C thermistor; motor >=6 mm from skin (calc)")

# ============================================================ 7 COST
P("\n== 7 COST (USD) ==")
bom = [
 ("Pololu 150:1 Micro Metal Gearmotor HP 6V #997", 23.95, "guess (family price; 994 looked up $23.95)"),
 ("Seeed XIAO nRF52840 Sense", 16.82, "looked up: https://robotshop.com/products/seeed-studio-xiao-nrf52840-sense (rough C6)"),
 ("Pololu U3V40F6 #4013", 9.95, "looked up: https://www.pololu.com/product/4013"),
 ("Pololu DRV8833 carrier #2130 + 0.13 ohm 1206", 6.50, "guess"),
 ("BETAFPV BT2.0 300 mAh (2 of an 8-pack)", 8.0, "guess"),
 ("1S PCM + 4 A-hold polyfuse + 10k NTC", 4.0, "guess"),
 ("EMAX ES08MA II", 16.49, "looked up: https://racedayquads.com/products/emax-es08ma-ii-12g-analog-metal-gear-servo"),
 ("2.2 g micro servo", 5.0, "guess"),
 ("FSR (Interlink 400 class)", 6.0, "guess"),
 ("Adafruit 5467 magnetic connector pair", 5.0, "guess"),
 ("MR63ZZ x2, MR117ZZ x1, 3 mm pin", 5.0, "guess"),
 ("CF square tube 10x10x1, 1 m", 10.0, "guess (RMRC 10x8 round $8.10 looked up via search)"),
 ("pogo pins + pads + ID EEPROMs", 8.0, "guess"),
 ("magnetic H4 holder", 3.0, "guess"),
 ("P-FET, OR gate, LDO, passives, wire, JST", 6.0, "guess"),
 ("springs, screws, inserts, magnets", 8.0, "guess"),
 ("strap, buckle, foam, TPU", 8.0, "guess"),
 ("rocker switch ring parts", 4.0, "guess"),
 ("laser module: Class 2 650 nm <=1 mW", 25.0, "guess (rough C6)"),
 ("tester module: INA219 + probes", 5.0, "guess"),
]
print_g = 160*3
fil = print_g*0.03
cost = sum(c for _, c, _ in bom) + fil
for n, c, tg in bom: P(f"  {n:52s} ${c:6.2f} ({tg})")
P(f"  filament {print_g} g (x3 iterations, guess) x $0.03 = ${fil:.2f} -> TOTAL ${cost:.0f} (calc)")

# ============================================================ 8 BUILD
P("\n== 8 BUILD ==")
printed_parts = ["plate (PETG)", "radial outrigger + V-block post", "pivot boss/fork block", "arm root fork + crank",
  "servo gear pair m0.5 22T x2 (PETG or nylon)", "over-centre toggle link", "module seat (dovetail)", "driver module shell",
  "laser module shell", "tester module shell", "thrust cup + bracket", "3 petals (TPU)", "petal link set",
  "wrist band shell + battery box", "band module rack", "armour scales x4", "rocker ring", "pad liners (TPU)"]
P(f"  printed parts: {len(printed_parts)}: " + "; ".join(printed_parts))
hours = {"plate + strap + outrigger fit on Forest": 10, "arm: CF spine bond, fork, bearings, V-block, toggle": 12,
         "servo gear + clutch + held-switch power cut": 6, "cup + petals + 2.2 g servo + FSR": 10,
         "driver module: motor, coupling, nose bearing, holder, pogo, ID": 8,
         "wrist band: cell, PCM, fuse, boost, connector": 6, "plate electronics + wiring + dead-man OR-gate brake": 8,
         "firmware: arm sequence, torque loop, soft-finish, interlocks, BLE, thermistor": 18,
         "laser + tester modules": 6, "tests on Forest: push/pulp, wobble, swing clearance": 10}
H = sum(hours.values())
for k, v in hours.items(): P(f"  {k:80s} {v:3d} h (guess)")
P(f"  total {H} h -> {int((H-20)//20)} hour deductions (calc)")

# ============================================================ SCORES
P("\n== SCORES (seed rules) ==")
T_use = min(T_set, T_anchor)
b1 = lerp(T_use, [(0.05,3),(0.10,5),(0.20,8),(0.30,10)])
pen = (-2 if rpm(0.1) < 100 else 0) + (-1 if rpm(0.1) > 300 else 0) + (-2 if d_tot > 1.0 else -1 if d_tot > 0.5 else 0)
s1 = max(0, b1 + pen)
P(f"K1 T_usable {T_use:.3f} -> {b1:.2f}; rpm@0.1 {rpm(0.1):.0f}; defl {d_tot:.2f} mm; pen {pen} -> {s1:.2f}")
checks = [
 (1, True,  "band + palm buckles, arm on plate, petals bias-open + pull tab: off in ~8 s (guess)"),
 (2, True,  f"cradle stall {F22/A_pet*1e3:.1f} kPa"),
 (3, True,  "rocker release forces IN1=IN2=1 through a hardware OR gate = brake, any firmware state"),
 (4, False, f"INHERENT: firmware hang or dead cell while deployed leaves the latched arm ~{x_tip-25:.0f} mm ahead of the fist front (swing clause now passes: held switch)"),
 (5, True,  "cell, PCM, fuse in wrist band x-195..-128, proximal of crease x-110"),
 (6, True,  "motor >=6 mm from skin + TPU sleeve + 40 C lockout"),
 (7, True,  "Class 2 <=1 mW, DET pin, arrives OFF"),
 (8, True,  "arm lands on V-block with 6.5 mm side gap, root shrouded; petals TPU <0.2 m/s"),
]
for n, ok, why in checks: P(f"   {'PASS' if ok else 'FAIL'} {n} {why}")
npass = sum(ok for _, ok, _ in checks); s2 = 10*npass/8
P(f"K2 {npass}/8 -> {s2:.2f}")
pts = {"auto-wrap": 2, "extend": 1, "aim": 1, "holster": 2, "look": 2, "tech": 2}
s3 = 10*sum(pts.values())/12
P(f"K3 {pts} = {sum(pts.values())}/12 -> {s3:.2f}")
p_c = max(p0, 3.0)    # band and palm strap preload 3 kPa (guess)
a = lerp(m_f, [(15,10),(30,7),(50,4),(80,0)]); b = lerp(m_t, [(80,10),(150,7),(250,4),(400,0)])
c = lerp(p_c, [(4,10),(8,7),(16,3),(34,0)]); t_dd, blocked = 18, 2
d = max(0, lerp(t_dd, [(10,10),(30,6),(60,2),(120,0)]) - blocked)
s4 = (a+b+c+d)/4
P(f"K4 m_f {m_f:.0f}->{a:.1f}; m_t {m_t:.0f}->{b:.2f}; p_c {p_c:.1f}->{c:.1f}; don+doff {t_dd} s (guess) - {blocked} (pen pinch + writing: palm strap through thumb web, score.md rule) ->{d:.2f} => {s4:.2f}")
ded = {"bench: V-block landing + toggle stiffness/lash": 1, "bench: thrust cup pulp comfort + petals + FSR trigger": 1,
       "custom coupling D-shaft->H4 holder (score.md CORR 5)": 1, "hours": int((H-20)//20)}
s5 = max(0, 10 - sum(ded.values()))
P(f"K5 {ded} -> {s5}")
sw = lerp(3, [(2,10),(5,7),(15,3),(30,0)]); s6 = (sw + 10 + 8)/3
P(f"K6 swap 3 s (guess, dovetail A, spare on band rack) ->{sw:.1f}; seat passes (iface calc) ->10; 4 types ->8 => {s6:.2f}")
s7 = lerp(cost, [(40,10),(80,7),(150,4),(300,0)])
P(f"K7 ${cost:.0f} -> {s7:.2f}")
W = {1:22,2:20,3:18,4:15,5:12,6:8,7:5}; S = {1:s1,2:s2,3:s3,4:s4,5:s5,6:s6,7:s7}
tot_s = sum(W[k]*S[k] for k in W)/10
P(f"TOTAL refined = {tot_s:.1f} / 100  (rough: 63.7 spec / 68.3 fixed)")
S2 = dict(S); S2[1] = max(0, b1 + (-2 if d_tot+0.3*d_roll > 1 else -1 if d_tot+0.3*d_roll > 0.5 else 0) + (-2 if rpm(0.1)<100 else 0))
P(f"  tissue x1.3 case: {sum(W[k]*S2[k] for k in W)/10:.1f}; push-path gate: pulp 167 kPa <=200 -> no -2")
S3 = dict(S); S3[1] = b1 + (-2 if rpm(0.1)<100 else 0)
P(f"  tissue x0.7 case (defl {d_b+d_vb+d_pod+0.7*d_roll:.2f}): {sum(W[k]*S3[k] for k in W)/10:.1f}")
open(__file__.replace("calc.py", "out.txt"), "w").write("\n".join(out) + "\n")
