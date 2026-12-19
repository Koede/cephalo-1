"""C2 umbrella mast rotor + fresh five-bar legs + GroundBot pendulum core.  ROUND 2 (refine).
Study only. No CAD. Run:  python3 refine.py        (needs numpy only)
Tags:  [calc] formula + inputs shown;  [looked-up] with URL;  [repo] project note;  [guessed] my number, no source.
Air density 1.2 kg/m3, g 9.81 (brief).  Read-only on every other file.
"""
import math
import numpy as np

g, rho = 9.81, 1.2
MU_AIR = 1.81e-5          # Pa s, textbook value at 15 C [guessed, textbook, no URL]
R_BALL = 0.15

# =====================================================================================
# 0. LOOKED-UP PART DATA (search snippets; manufacturer pages for motors could not be opened: host blocked)
# =====================================================================================
STS3250 = dict(m=0.0745, stall=4.9, rated=1.57, stall_A=4.2, t60=0.133, dim=(45.22, 24.72, 35.0))
#  74.5 g +-1, 50 kg.cm stall, 16 kg.cm rated, 4.2 A stall at 12 V, 0.133 s/60 deg, double-shaft, 345:1
#  https://openelab.io/products/feetech-sts3250-c001-ttl-servo   (stall 4.9 N m also [repo]; rated 1.57 N m [repo claws-chain-parts])
STS3215_m = 0.062         # kg, [repo range 55-69 g]
U10II = dict(m=0.415, KV=100.0, Rm=0.101, Ipk=32.4, Ppk=1600.0)
#  T-Motor U10 II KV100: 415 g incl. cable, 101 mOhm, 32.4 A / 1600 W for 180 s, 12S motor
#  https://store.tmotor.com/product/u10-2-u-efficiency.html  (numbers from search snippet; page not opened)
U8L = dict(m=0.243, KV=85.0, Ipk=19.1, Tpk=2.09)
#  T-Motor U8 Lite KV85: 243 g, 19.1 A / 917 W (180 s), 2.09 N m at 100 % throttle on 12S
#  https://store.tmotor.com/product/u8-lite-kv85-u-efficiency.html (snippet; resistance listings disagree 170-225 mOhm)
P42A = dict(Ah=4.2, V=3.6, Imax=45.0, m=0.070)
#  Molicel INR21700-P42A: 4.2 Ah, 45 A, 66.5-70 g, 21.55 x 70.15 mm
#  https://www.18650batterystore.com/products/molicel-p42a   (the 45 A condition is not stated by the maker)
FM_ANCHORS = "Bohorquez 2003 best MEASURED micro-rotor FM 0.42; Bohorquez 2007 thesis max 0.65 (abstract); MAV-scale optimised rotor 0.67 at Re<=3e4 (SAE paper, see URL below)"
#  https://drum.lib.umd.edu/items/54a6568f-e284-4425-b099-ebc02a2d0ae2/full  and
#  https://saemobilus.sae.org/papers/performance-flowfield-measurements-a-micro-air-vehicle-scale-helicopter-rotor-f-0070-2014-9663
#  (figures from search snippets only; papers not opened). Our rotor is bigger (Re ~2e5) than all of these.

# =====================================================================================
# 1. MASS (re-itemised; 12 x STS3250 now at the looked-up 74.5 g)
# =====================================================================================
base = 5.30
items = [  # name, central, low, high, tag
    ("remove 4 arm-blades with pocket servos", -1.500, -1.500, -1.500, "[repo body2 s.6]"),
    ("remove rotor bands/hubs (2741 - 1500 - 2x365 g)", -0.511, -0.45, -0.55, "[calc from repo; motors assumed inside rotor groups]"),
    ("remove battery steering stage", -0.150, -0.150, -0.150, "[repo flight]"),
    ("2 outrunners U10 II class 415 g instead of 365 g", 2 * (0.415 - 0.365), 0.0, 0.12, "[looked-up 415 g; 365 g repo]"),
    ("12 leg servos STS3250 at 74.5 g", 12 * 0.0745, 12 * 0.0735, 12 * 0.0755, "[looked-up]"),
    ("4 legs: 8 Al tube links+pins+bushes+toe+yoke (95 g each)", 0.380, 0.30, 0.46, "[calc from guessed tube, see section 5]"),
    ("hip yaw mounts in core frame", 0.080, 0.06, 0.12, "[guessed]"),
    ("4 leg weight-support springs, 20 g each (needed for servo RATED torque, section 5)", 0.080, 0.05, 0.12, "[guessed]"),
    ("4 folding blades, 55 g each (CFRP spar, foam core, fold hinge, spring)", 0.220, 0.16, 0.30, "[guessed, see section 3]"),
    ("2 hubs: lugs, pitch stops, 25-40 mm bearings", 0.120, 0.09, 0.16, "[guessed]"),
    ("telescoping mast 100 mm, lid cap, top lock", 0.170, 0.12, 0.22, "[guessed]"),
    ("mast lift actuator (small servo + screw)", 0.050, 0.04, 0.07, "[guessed]"),
    ("head tilt: 2 STS3215 + 2 pushrods + gimbal ring (C6, now REQUIRED)", 2 * STS3215_m + 0.040, 0.14, 0.20, "[repo servo mass; linkage guessed]"),
    ("cross stub axles + core frame", 0.150, 0.10, 0.20, "[guessed]"),
    ("2 shell bearings + 2 lip seals", 0.080, 0.05, 0.10, "[guessed]"),
    ("roll drive: 1 STS3250 in wheel mode + 20 g gear stage (replaces 0.20 kg gearmotor)", 0.0745 + 0.020, 0.09, 0.15, "[looked-up servo; gear guessed]"),
    ("lean steering servo STS3215 + linkage", STS3215_m + 0.030, 0.08, 0.12, "[repo servo; linkage guessed]"),
    ("index encoder + shell lock pin", 0.030, 0.02, 0.05, "[guessed]"),
    ("extra skin: separate outer rolling shell", 0.350, 0.25, 0.50, "[guessed]"),
    ("4 door flaps, lid, wiper seals, springs", 0.120, 0.09, 0.16, "[guessed]"),
    ("12 V servo buck + bus wiring for 12 servos", 0.130, 0.09, 0.18, "[guessed]"),
]
M = base + sum(i[1] for i in items)
M_lo = base + sum(i[2] for i in items)
M_hi = base + sum(i[3] for i in items)
print("=== 1. MASS ===")
for n, c, lo, hi, t in items:
    print(f"  {c:+.3f} kg  {n}  {t}")
print(f"M central {M:.2f} kg, range {M_lo:.2f}-{M_hi:.2f} kg [calc] (rough was 5.99 / 5.44-6.68)")

# =====================================================================================
# 2. ROTOR SIZING with a small blade-element model (BEM, Prandtl tip loss)
# =====================================================================================
R = 0.40                 # [concept]
r_root = 0.06            # blade root at hub lug, m [guessed]; hub cutout
Nb = 2                   # blades per rotor, 2 rotors, coax
H_STACK = 0.25           # rotor mid-plane above CG, m  = 0.15 shell top + 0.03 clearance + 0.04 half coax gap + 0.03 CG below centre [guessed stack]

def bem(theta_75, omega, chord_root, chord_tip, twist_deg, n=60, Tcalc=True):
    """one rotor. returns T, P, Q. linear twist from root to tip (deg, + = more pitch at root).
    Airfoil [guessed]: cl = a (alpha - alpha0), a = 2*pi/(1+2/AR) lifting-line-corrected, alpha0 = -3 deg (thin cambered plate),
    cd = 0.012 + 0.030*(cl-0.4)^2 (Re ~2e5), stall cl cap 1.1."""
    rs = np.linspace(r_root, R, n + 1)
    rm = 0.5 * (rs[1:] + rs[:-1]); dr = np.diff(rs)
    T = P = 0.0
    for r, d in zip(rm, dr):
        x = (r - r_root) / (R - r_root)
        c = chord_root + (chord_tip - chord_root) * x
        th = math.radians(theta_75) + math.radians(twist_deg) * (0.75 - (r / R)) / 0.75 * 0.75 / 0.75 * 0.0 \
            + math.radians(twist_deg) * ((0.75 * R - r) / (R - r_root))
        AR = (R - r_root) / c
        a = 2 * math.pi / (1 + 2 / AR)
        Om_r = omega * r
        # solve inflow vi: momentum dT = 4 pi rho F vi^2 r dr  == element Nb*0.5*rho*W^2*c*cl*cos(phi)*dr
        def resid(vi):
            phi = math.atan2(vi, Om_r)
            f = Nb * (R - r) / (2 * r * max(math.sin(phi), 1e-6))
            F = (2 / math.pi) * math.acos(min(1.0, math.exp(-f)))
            W2 = Om_r**2 + vi**2
            al = th - phi
            cl = min(a * (al - math.radians(-3.0)), 1.1)
            dTe = Nb * 0.5 * rho * W2 * c * cl * math.cos(phi)
            dTm = 4 * math.pi * rho * F * vi**2 * r
            return dTe - dTm
        lo, hi = 1e-6, 0.6 * Om_r
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            if resid(lo) * resid(mid) <= 0: hi = mid
            else: lo = mid
        vi = 0.5 * (lo + hi)
        phi = math.atan2(vi, Om_r)
        W2 = Om_r**2 + vi**2
        al = th - phi
        cl = min(a * (al - math.radians(-3.0)), 1.1)
        cd = 0.012 + 0.030 * (cl - 0.4)**2
        dT = Nb * 0.5 * rho * W2 * c * cl * math.cos(phi) * d
        dP = omega * r * Nb * 0.5 * rho * W2 * c * (cl * math.sin(phi) + cd * math.cos(phi)) * d
        T += dT; P += dP
    return T, P, P / omega

def solve_pitch(T_target, omega, c0, c1, tw):
    lo, hi = 0.0, 30.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if bem(mid, omega, c0, c1, tw)[0] < T_target: lo = mid
        else: hi = mid
    th = 0.5 * (lo + hi)
    T, P, Q = bem(th, omega, c0, c1, tw)
    return th, T, P, Q

# ---- ball download in the slipstream (rough ignored this)
A_disc = math.pi * (R**2 - 0.05**2)
def download(Tt):
    vi = math.sqrt(Tt / (2 * rho * A_disc))
    v_s = 1.4 * vi                                   # slipstream speed at the ball [guessed 1.4 vi]
    return 0.5 * rho * v_s**2 * 0.47 * math.pi * R_BALL**2    # Cd 0.47 sphere [textbook, guessed]
W = M * g
T_req = W
for _ in range(10):
    T_req = W + download(T_req)
F_dl = T_req - W
print("\n=== 2. ROTOR ===")
print(f"A_disc = pi*(0.40^2-0.05^2) = {A_disc:.3f} m2 (rough used 0.432: it subtracted the ball, but the ball sits BELOW the rotor plane)")
print(f"W = {W:.1f} N; slipstream download on ball {F_dl:.1f} N ({100*F_dl/W:.1f} %) [calc: 0.5*1.2*(1.4 vi)^2*0.47*pi*0.15^2]; T_req = {T_req:.1f} N")

# ---- sweep chord, taper, twist, rpm for the least hover power at CT/sigma <= 0.11
print("\n  BEM sweep per rotor (T_req/2 each), Re at 0.75R, CT/sigma:")
Ti = T_req / 2
best = None
rows = []
for c0, c1 in ((0.050, 0.050), (0.060, 0.045), (0.070, 0.040), (0.060, 0.060)):
    for tw in (0.0, 8.0, 12.0):
        for rpm in range(1400, 2400, 100):
            om = rpm * 2 * math.pi / 60
            th, T, P, Q = solve_pitch(Ti, om, c0, c1, tw)
            cmean = 0.5 * (c0 + c1)
            sigma = Nb * cmean / (math.pi * R)
            CT = T / (rho * math.pi * R**2 * (om * R)**2)
            ctos = CT / sigma
            Pid = Ti**1.5 / math.sqrt(2 * rho * A_disc)
            FM = Pid / P
            Re = rho * 0.75 * om * R * cmean / MU_AIR
            rows.append((c0, c1, tw, rpm, th, ctos, FM, Re, P, Q))
            if (c0, c1, tw) == (0.060, 0.045, 8.0) and ctos <= 0.11 and th < 22 and (best is None or P < best[8]):
                best = rows[-1]   # chosen planform: 60 -> 45 mm taper, 8 deg twist (shorter chord at the fold hinge than 70 mm)
for c0, c1, tw in ((0.050, 0.050, 0.0), (0.050, 0.050, 8.0), (0.060, 0.045, 8.0), (0.070, 0.040, 8.0), (0.060, 0.060, 8.0)):
    sub = [r for r in rows if (r[0], r[1], r[2]) == (c0, c1, tw) and r[5] <= 0.11]
    if sub:
        b = min(sub, key=lambda r: r[8])
        print(f"   chord {c0*1e3:.0f}->{c1*1e3:.0f} mm, twist {tw:.0f} deg: best rpm {b[3]}, pitch75 {b[4]:.1f} deg, CT/s {b[5]:.3f}, FM_bem {b[6]:.3f}, P {b[8]:.0f} W/rotor")
c0, c1, tw, rpm_d, th75, ctos, FM_bem, Re75, P_rot, Q_rot_bem = best
print(f"  CHOSEN: chord {c0*1e3:.0f}->{c1*1e3:.0f} mm, twist {tw:.0f} deg, {rpm_d} rpm, pitch 75% {th75:.1f} deg, CT/sigma {ctos:.3f}, Re {Re75:.0f}")
print(f"  FM_bem = {FM_bem:.3f} [calc, guessed airfoil table]. Anchors: {FM_ANCHORS}")
FM_c = 0.60     # [guessed] used for power. BEM above is an UPPER bound: its airfoil table is guessed (cd0 0.012) and it has no
                # fold-hinge notch, hub cutout, surface roughness or 2-blade unsteadiness. Looked-up anchors: 0.42 measured at micro scale,
                # 0.65-0.67 best optimised small rotors (Re <= 3e4). Our Re is ~2e5, so 0.60 sits just under the best-optimised value.
FM_lo, FM_hi = 0.50, 0.65   # range, concept [sweep]
k_coax = 1.14
print(f"  FM used = {FM_c:.2f} [guessed, below the BEM bound {FM_bem:.3f}] (range {FM_lo}-{FM_hi});  k_coax 1.14 [sweep]")

Om = rpm_d * 2 * math.pi / 60
tip = Om * R
Pid_tot = T_req**1.5 / math.sqrt(2 * rho * A_disc)
def hover_power(FM, k, Tt):
    Pid = Tt**1.5 / math.sqrt(2 * rho * A_disc)
    return k * Pid / FM
P_sh = hover_power(FM_c, k_coax, T_req)
Q_rot = P_sh / 2 / Om
# motor + ESC chain with the U10 II class
kt = 60 / (2 * math.pi * U10II["KV"])
I_m = Q_rot / kt
P_cu = 2 * I_m**2 * U10II["Rm"]
eta_chain = P_sh / (P_sh + P_cu + 0.02 * P_sh + 0.03 * P_sh)       # ESC 2 %, iron+windage 3 % [guessed]
print(f"  tip speed {tip:.0f} m/s (Mach {tip/340:.2f}); rpm {rpm_d}; P_ideal(single equiv.) {Pid_tot:.0f} W; P_shaft total = 1.14*P_ideal/FM = {P_sh:.0f} W; {P_sh/2:.0f} W and Q = {Q_rot:.2f} N m per rotor")
print(f"  motor U10 II KV100: kt = 60/(2*pi*100) = {kt:.4f} N m/A; I = {I_m:.1f} A each ({100*I_m/U10II['Ipk']:.0f} % of 32.4 A peak); copper {P_cu:.0f} W; chain efficiency {eta_chain:.3f} (repo planning 0.83 used below)")
Pfix = 30.0 + 10.0   # repo 30 W electronics + 10 W for 12 servos idle, tilt, lock [guessed]
def pbus(Psh): return Psh / 0.83 + Pfix
Pbus = pbus(P_sh)
print(f"  P_bus = {P_sh:.0f}/0.83 + 40 = {Pbus:.0f} W  (rough: 965 W at 5.99 kg)")
def endur(Wh, Pb): return Wh * 60 / Pb
t_c = endur(60.0, Pbus)
# range
M_hi_T = M_hi * g; M_lo_T = M_lo * g
def hover_t(Mk, FM, k, Wh=60.0):
    Tt = Mk * g
    for _ in range(8): Tt = Mk * g + download(Tt)
    return endur(Wh, pbus(hover_power(FM, k, Tt)))
t_worst = hover_t(M_hi, FM_lo, 1.28)
t_best = hover_t(M_lo, FM_hi, 1.00)
print(f"  hover time on 60 Wh usable [brief/repo]: {t_c:.2f} min central; {t_worst:.2f} (M_hi, FM 0.50, k 1.28) to {t_best:.2f} (M_lo, FM 0.65, k 1.0) min [calc]")
# bigger pack option
cells = 8
Wh_p42 = cells * P42A["Ah"] * P42A["V"]
Wh_use = 0.80 * Wh_p42
m_p42 = cells * P42A["m"] + 0.07          # cells + holder/BMS guessed 70 g
dm = m_p42 - 0.531
M2 = M + dm
t_p42 = hover_t(M2, FM_c, k_coax, Wh_use)
I_bus = Pbus / 28.8
print(f"  OPTION 8S1P Molicel P42A: {Wh_p42:.0f} Wh nominal, 80 % usable {Wh_use:.0f} Wh [calc 8*4.2*3.6]; mass {m_p42:.3f} kg ({dm:+.3f} vs repo 0.531 kg pack); hover {t_p42:.2f} min at {M2:.2f} kg; bus current ~{I_bus:.0f} A at 28.8 V vs 45 A rating [looked-up]")
print(f"  (pack current limit caps thrust margin: P_cap = 45 A*26 V = 1170 W bus -> thrust margin ~ ((1170-40)*0.83/{P_sh:.0f})^(2/3) = {((1170-40)*0.83/P_sh)**(2/3):.2f})")

# thrust margin of the motor pair: current limited
V_sag = 26.0
I_pk = U10II["Ipk"]
Q_pk = kt * I_pk
rpm_pk = (V_sag - I_pk * U10II["Rm"]) * U10II["KV"]
Tm_torque = Q_pk / Q_rot                   # fixed pitch: T ~ Q
Tm_rpm = (rpm_pk / rpm_d) ** 2
TW = min(Tm_torque, Tm_rpm)
print(f"  motor limit: Q_pk = {kt:.4f}*32.4 = {Q_pk:.2f} N m (180 s); rpm available at 26 V sag ~ {rpm_pk:.0f}; thrust margin = min(Q ratio {Tm_torque:.2f}, rpm^2 ratio {Tm_rpm:.2f}) = {TW:.2f} (rough 1.54)")
U8_margin = U8L["Tpk"] / Q_rot
print(f"  U8 Lite KV85 instead: peak torque 2.09 N m / {Q_rot:.2f} = {U8_margin:.2f}: too little margin, so use the U10 II class")

# =====================================================================================
# 3. BLADE LOADS, FOLD, SPRING (passive umbrella)
# =====================================================================================
m_bl, r_cg = 0.055, 0.22          # whole blade, root 0.06 to tip 0.40 (cg of a tapered blade) [guessed]
m_out, r_out = 0.025, 0.31        # outer segment [guessed]
F_root = m_bl * r_cg * Om**2
F_fold = m_out * r_out * Om**2
print("\n=== 3. BLADE ===")
print(f"  Omega {Om:.0f} rad/s. Root pull = 0.055*0.22*Om^2 = {F_root:.0f} N; fold hinge = 0.025*0.31*Om^2 = {F_fold:.0f} N [calc, guessed masses]")
sigma_cf = 600e6 / 3
A_spar = F_root / sigma_cf * 1e6
print(f"  CFRP spar cross-section for root pull at SF 3 on 600 MPa [guessed allowable]: {A_spar:.1f} mm2 (a 12 x 3 mm strip is 36 mm2)")
T_bl = T_req / 4
M_flap = T_bl * 0.65 * R
pin_d, lug_t = 3.0e-3, 1.5e-3
tau_pin = F_root / (2 * math.pi * (pin_d / 2) ** 2)
brg_lug = F_root / (2 * pin_d * lug_t)
print(f"  blade thrust {T_bl:.1f} N at 0.65R -> root flap moment {M_flap:.1f} N m on the pitch/flap stops; 3 mm steel pin double shear {tau_pin/1e6:.0f} MPa; lug bearing {brg_lug/1e6:.0f} MPa (Al lug, 1.5 mm x2) [calc]")
# unfold / fold-back rpm
I_h = m_bl * r_cg**2 + m_bl * 0.34**2 / 12
phi0 = math.radians(10.0)
M0 = 0.03     # spring preload torque at rest angle [guessed]
Om_open = math.sqrt(M0 / (I_h * math.sin(phi0) * math.cos(phi0)))
print(f"  centrifugal opening moment = I_h Om^2 sin(phi)cos(phi), I_h = {I_h*1e3:.2f}e-3 kg m2. Spring preload {M0} N m at 10 deg rest angle opens at {Om_open*60/2/math.pi:.0f} rpm [calc]; max moment at 45 deg is 0.5*I_h*Om^2")
print("  At phi = 0 (blade hanging straight down) the opening moment is ZERO: needs a 10 deg rest stop or a kicker. [open risk]")
I_rot = 2 * I_h + 0.0012       # blades + bell/hub [guessed]
KE = 2 * 0.5 * I_rot * Om**2
print(f"  rotor inertia {I_rot:.4f} kg m2 each; KE both rotors at hover {KE:.0f} J = {KE/3600:.3f} Wh [calc]; spin-up in 2 s needs ~{KE/2:.0f} W extra; ESC braking at 2 N m stops one rotor in {I_rot*Om/2:.2f} s")

# =====================================================================================
# 4. FLIGHT CONTROL AUTHORITY
# =====================================================================================
print("\n=== 4. FLIGHT CONTROL ===")
h = H_STACK
print(f"  rotor mid-plane above CG h = {h:.2f} m [guessed stack: 0.15 shell top + 0.03 + 0.04 coax half-gap + 0.03 CG below centre]. Rough used 0.15 m.")
print("  Moment about CG from the thrust vector tilted by delta from the line hub-CG: M = T*h*sin(delta). A body-fixed rotor with the CG on the mast axis gives ZERO moment [calc, no pendulum instability].")
M_cg = 0.10
d_cg_mm = 1000 * M_cg / T_req
print(f"  CG error moment 0.10 N m = {d_cg_mm:.2f} mm offset at T = {T_req:.1f} N; needs delta = asin(0.10/(T h)) = {math.degrees(math.asin(M_cg/(T_req*h))):.2f} deg trim [calc]")
# gust: coax cancels first-order dissymmetry roll; residual bound
mu_g = 3.0 / tip
M_gust_one = mu_g * R * T_req           # single rotor bound, uniform loading, lift ~ (1+mu sin)^2 [calc, upper bound]
M_gust_res = 0.3 * M_gust_one            # coax cancel 70 % (unequal thrust, hub offset) [guessed]
F_ball = 0.5 * rho * 0.47 * math.pi * R_BALL**2 * 3.0**2
M_ball = F_ball * 0.03
print(f"  3 m/s gust: mu = 3/{tip:.0f} = {mu_g:.3f}; one rigid rotor dissymmetry roll <= mu*R*T = {M_gust_one:.2f} N m; coax cancels most (counter-rotation flips the sign): residual {M_gust_res:.2f} N m [guessed 30 %]; ball drag {F_ball:.2f} N x 0.03 m = {M_ball:.3f} N m")
M_dem = M_cg + M_gust_res + M_ball
for dd in (3, 4, 6):
    print(f"   head tilt +-{dd} deg: authority T h sin = {T_req*h*math.sin(math.radians(dd)):.2f} N m")
M_tilt = T_req * h * math.sin(math.radians(4))
print(f"  demand 0.10 + gust {M_gust_res:.2f} + ball {M_ball:.3f} = {M_dem:.2f} N m;  authority at +-4 deg {M_tilt:.2f} N m -> ratio {M_tilt/M_dem:.1f}")
# legs as moving mass (re-derived: only the 5-bar servos and links swing on hip yaw; yaw servos are fixed)
m_move = 2 * 0.0745 + 0.095              # 2 five-bar servos + links per leg [calc]
d_cg_leg = 0.03 * math.sin(math.radians(30))    # CG of assembly 30 mm off the yaw axis, +-30 deg yaw [guessed]
M_legs = 4 * m_move * g * d_cg_leg * 0.7
print(f"  legs as moving mass (rough said 0.37 N m with 0.30 kg per leg): moving mass per leg is only 2 five-bar servos + links = {m_move:.2f} kg, CG travel {d_cg_leg*1e3:.0f} mm -> {M_legs:.2f} N m. TRIM ONLY, not the control path.")
# attitude dynamics
I_pitch = 0.012 + 0.0 * 1   # placeholder replaced below
# crude inertia: core 4.8 kg at 0.10 m rg, head 1.5 kg at 0.20 m, shell 1.0 kg thin sphere
I_pitch = 3.5 * 0.10**2 + 1.5 * 0.2**2 + (2 / 3) * 1.0 * 0.15**2
alpha = M_tilt / I_pitch
print(f"  pitch inertia ~ {I_pitch:.3f} kg m2 [guessed placement]; full tilt authority gives {alpha:.1f} rad/s2; 5 deg in {math.sqrt(2*math.radians(5)/alpha):.2f} s [calc]")
print(f"  tilt servo rate: attitude loop at 8 Hz, +-2 deg amplitude -> {2*math.radians(2)*2*math.pi*8*180/math.pi:.0f} deg/s at the head; STS3215 269 deg/s no load [repo]; head geared 3:1 by the pushrod arms keeps servo rate < 100 deg/s [calc]")
Q_diff = Q_pk - Q_rot
print(f"  yaw: differential rotor torque; spare per motor {Q_diff:.2f} N m -> yaw moment up to ~{Q_diff:.1f} N m for a few seconds; vehicle yaw inertia ~0.05 kg m2 -> {Q_diff/0.05:.0f} rad/s2 [calc, I_z guessed]")
# landing
v_td, stop = 0.5, 0.02
F_land = 0.5 * M * v_td**2 / stop
print(f"  landing on 4 legs at {v_td} m/s sink, 20 mm compliance: mean force {F_land:.0f} N total ({F_land/4:.0f} N/leg) [calc 0.5 m v^2/d]; Fz per foot in a 3-DOF leg stays under stall (see 5)")
print(f"  rotor above feet with legs out: 0.15 shell top + 0.03 + hub 0.04 + hip depth 0.106 + foot depth 0.08 = {0.15+0.03+0.04+0.106+0.08:.2f} m (need >= 0.25) [calc; ball bottom then sits 36 mm above the floor]")

# =====================================================================================
# 5. WALKING LEG: coaxial five-bar + hip yaw
# =====================================================================================
print("\n=== 5. WALKING LEG ===")
L1, L2 = 0.070, 0.130
def ik(P):
    d = math.hypot(*P); phi = math.atan2(P[1], P[0])
    a = math.acos(max(-1, min(1, (L1**2 + d**2 - L2**2) / (2 * L1 * d))))
    return np.array([phi + a, phi - a])
def tau5(x, Fx, Fz, hip_h):
    """motor torques (N m) balancing foot force (Fx outward, Fz up); foot at (x, -hip_h) from the hip axis"""
    P = np.array([x, -hip_h]); eps = 1e-6
    Jinv = np.zeros((2, 2))
    for j in range(2):
        dP = np.zeros(2); dP[j] = eps
        Jinv[:, j] = (ik(P + dP) - ik(P - dP)) / (2 * eps)
    Jm = np.linalg.inv(Jinv)
    return Jm.T @ np.array([Fx, Fz])
Wt = M * g
HIP_H = 0.120
print(f"  link lengths L1 {L1*1e3:.0f} mm, L2 {L2*1e3:.0f} mm; |foot - hip axis| in [{(L2-L1)*1e3:.0f}, {(L1+L2)*1e3:.0f}] mm [calc]; at 120 mm foot depth the horizontal reach is rho <= {math.sqrt((L1+L2)**2-HIP_H**2)*1e3:.0f} mm [calc]")
print("  torque per five-bar motor (larger, smaller) vs foot offset rho; vertical 20 N, friction 0.15; sum = foot moment about the hip axis:")
for rr in (0.00, 0.03, 0.05, 0.08, 0.10, 0.13):
    t = np.abs(tau5(rr, 0.15 * 20, 20.0, HIP_H))
    print(f"    rho {rr*1e3:4.0f} mm: {t[0]:.2f} / {t[1]:.2f} N m")

az = {"LF": 45.0, "LH": 135.0, "RH": 225.0, "RF": 315.0}
order = ["LH", "LF", "RH", "RF"]
r_hip = 0.106
Lstep = 0.110
hip = {n: r_hip * np.array([math.cos(math.radians(a)), math.sin(math.radians(a))]) for n, a in az.items()}
RHO_MIN, RHO_MAX, YAW_MAX = 0.020, 0.135, math.radians(40)
M_TARGET = 0.020
def barycentric(c, tri):
    A = np.array([[tri[0][0], tri[1][0], tri[2][0]], [tri[0][1], tri[1][1], tri[2][1]], [1, 1, 1]])
    return np.linalg.solve(A, np.array([c[0], c[1], 1.0]))
def edge_margin(c, tri):
    ds = []
    for i in range(3):
        a, b, o = tri[i], tri[(i + 1) % 3], tri[(i + 2) % 3]
        e = b - a; nrm = np.array([-e[1], e[0]]) / np.linalg.norm(e)
        if np.dot(o - a, nrm) < 0: nrm = -nrm
        ds.append(np.dot(c - a, nrm))
    return min(ds)
def reach_ok(n, q):
    rho = float(np.hypot(*q))
    yaw = math.atan2(q[1], q[0]) - math.radians(az[n])
    yaw = (yaw + math.pi) % (2 * math.pi) - math.pi
    return (RHO_MIN <= rho <= RHO_MAX and abs(yaw) <= YAW_MAX), rho, yaw
def relx(j, k):
    if j == k: return -Lstep / 2
    return Lstep / 2 - ((k - j) % 4) * Lstep / 4
def gait(r_off, hip_h, support=0.0, verbose=False, grid=0.005):
    """shift -> swing -> advance crawl. support = fraction of foot load carried by a passive spring (0..1).
    returns dict or None"""
    off = {n: r_off * np.array([math.cos(math.radians(a)), math.sin(math.radians(a))]) for n, a in az.items()}
    out = []; wl_max = 0; rho_w = 0; yaw_w = 0; sway = 0; taus = []
    for k, swing in enumerate(order):
        feet = {n: hip[n] + off[n] + np.array([relx(j, k), 0.0]) for j, n in enumerate(order)}
        stance = [n for n in order if n != swing]
        tri = [feet[n] for n in stance]
        best_s = None
        for sx in np.arange(-0.06, 0.0601, grid):
            for sy in np.arange(-0.06, 0.0601, grid):
                s_ = np.array([sx, sy])
                if edge_margin(s_, tri) < M_TARGET: continue
                ok = True; yaws = []
                for n in order:
                    q = feet[n] - (hip[n] + s_)
                    if n == swing: q = hip[n] + off[n] + np.array([Lstep / 2, 0.0]) - (hip[n] + s_)
                    o, rr_, yy = reach_ok(n, q)
                    ok &= o; yaws.append(yy)
                if not ok: continue
                cost = math.hypot(sx, sy)
                if best_s is None or cost < best_s[0]: best_s = (cost, s_, yaws)
        if best_s is None: return None
        cost, s_, yaws = best_s
        bw = barycentric(s_, tri); wl = dict(zip(stance, bw))
        wl_max = max(wl_max, bw.max()); sway = max(sway, cost); yaw_w = max(yaw_w, max(abs(y) for y in yaws))
        tm = 0
        for n in stance:
            q = feet[n] - (hip[n] + s_)
            rho_n = float(np.hypot(*q)); rho_w = max(rho_w, rho_n)
            Fz = wl[n] * Wt * (1 - support)
            tm = max(tm, np.abs(tau5(rho_n, 0.15 * Fz, Fz, hip_h)).max())
        taus.append(tm); out.append((swing, cost, s_, edge_margin(s_, tri), bw.max(), tm))
    tpk = max(taus)
    rms = math.sqrt(0.75 * np.mean(np.square(taus)) + 0.25 * (0.5 * np.mean(taus))**2)
    return dict(out=out, tpk=tpk, rms=rms, wl=wl_max, sway=sway, rho=rho_w, yaw=yaw_w)

print(f"  gait: lateral-sequence crawl {order}, shift -> swing -> advance; stride {Lstep*1e3:.0f} mm; margin target {M_TARGET*1e3:.0f} mm; reach rho in [{RHO_MIN*1e3:.0f},{RHO_MAX*1e3:.0f}] mm; yaw +-{math.degrees(YAW_MAX):.0f} deg [guessed limits]")
print("  stance design sweep (foot offset from hip, hip height above floor, spring support): peak / RMS motor torque, N m; rated 1.57, stall 4.9")
sweep = {}
for r_off in (0.03, 0.05, 0.08):
    for hh in (0.08, 0.10, 0.12):
        for sup in (0.0, 0.5):
            r = gait(r_off, hh, sup, grid=0.006)
            sweep[(r_off, hh, sup)] = r
            if r is None: print(f"    off {r_off*1e3:.0f} mm, H {hh*1e3:.0f} mm, spring {sup:.1f}: no feasible gait")
            else: print(f"    off {r_off*1e3:.0f} mm, H {hh*1e3:.0f} mm, spring {sup:.1f}: peak {r['tpk']:.2f}, RMS {r['rms']:.2f}, load {r['wl']:.2f} W, shift {r['sway']*1e3:.0f} mm, rho {r['rho']*1e3:.0f} mm, yaw {math.degrees(r['yaw']):.0f} deg")
# chosen: smallest RMS among feasible with no spring; spring variant of the same geometry
cand = [(k_, v) for k_, v in sweep.items() if v is not None and k_[2] == 0.0]
(kb, rb) = min(cand, key=lambda kv: kv[1]["rms"])
r_off_c, hip_h_c = kb[0], kb[1]
HIP_H = hip_h_c
R0 = gait(r_off_c, hip_h_c, 0.0)
R1 = gait(r_off_c, hip_h_c, 0.5)
print(f"  CHOSEN stance: foot offset {r_off_c*1e3:.0f} mm from hip (foot radius {(r_hip+r_off_c)*1e3:.0f} mm), hip height {hip_h_c*1e3:.0f} mm")
for r in R0["out"]:
    print(f"    swing {r[0]}: body shift {r[1]*1e3:.0f} mm to ({r[2][0]*1e3:+.0f},{r[2][1]*1e3:+.0f}) mm, margin {r[3]*1e3:.1f} mm, max foot load {r[4]:.2f} W, max motor torque {r[5]:.2f} N m")
tpk, tau_rms = R0["tpk"], R0["rms"]
print(f"  no spring: peak {tpk:.2f} N m, RMS {tau_rms:.2f} N m;  stall/peak = {STS3250['stall']/tpk:.2f} (rough 2.80);  rated/RMS = {STS3250['rated']/tau_rms:.2f};  rated/peak = {STS3250['rated']/tpk:.2f}")
print(f"  with a passive spring taking 50 % of foot load: peak {R1['tpk']:.2f}, RMS {R1['rms']:.2f} N m; rated/RMS = {STS3250['rated']/R1['rms']:.2f} [calc; spring not designed, adds ~20 g per leg guessed]")
worst_load = R0["wl"]
tw_ = np.abs(tau5(R0["rho"], 0.15 * worst_load * Wt, worst_load * Wt, hip_h_c))
print(f"  lever arm check: worst foot load {worst_load*Wt:.0f} N at rho {R0['rho']*1e3:.0f} mm gives a foot moment of {worst_load*Wt*R0['rho']:.2f} N m about the hip axis, shared as {tw_[0]:.2f} / {tw_[1]:.2f} N m by the two coaxial motors [calc, J^T F]")
print(f"  max foot load {worst_load:.2f} of weight = {worst_load*Wt:.0f} N (rough used equal 1/3 = {Wt/3:.0f} N); body shift needed {R0['sway']*1e3:.0f} mm; worst reach {R0['rho']*1e3:.0f} mm; worst yaw {math.degrees(R0['yaw']):.0f} deg")
Fz_y = worst_load * Wt
tau_yaw = 0.3 * Fz_y * 0.1
print(f"  hip yaw: friction 0.3 * {Fz_y:.0f} N * 0.10 m toe-scrub lever = {tau_yaw:.2f} N m (stall margin {STS3250['stall']/tau_yaw:.1f}) [calc]")
t_shift, t_swing = 0.35, 0.40
cycle = 4 * (t_shift + t_swing)
v_walk = Lstep / cycle
print(f"  cycle = 4*({t_shift}+{t_swing}) = {cycle:.1f} s -> v = {Lstep}/{cycle:.1f} = {v_walk:.3f} m/s (rough 0.05) [calc, guessed phase times]")
rate_max = 0.0
rho_a, rho_b = r_off_c - Lstep / 2, r_off_c + Lstep / 2
for u in np.linspace(0, 1, 41):
    rr = rho_a + (rho_b - rho_a) * u
    zz = -hip_h_c + 0.025 * math.sin(math.pi * u)
    th = ik(np.array([max(rr, 0.02), zz]))
    if u > 0: rate_max = max(rate_max, np.abs((th - th_prev) / (t_swing / 40)).max())
    th_prev = th
no_load = math.radians(60) / STS3250["t60"]
print(f"  swing joint rate max {math.degrees(rate_max):.0f} deg/s vs servo no-load {math.degrees(no_load):.0f} deg/s [looked-up 0.133 s/60 deg] -> ratio {no_load/rate_max:.1f} (loaded speed is lower; check on the bench)")
P_walk = 8 * 12.0 * STS3250["stall_A"] * (tau_rms / STS3250["stall"]) + 4 * 12.0 * 0.05 + 40
P_walk_s = 8 * 12.0 * STS3250["stall_A"] * (R1["rms"] / STS3250["stall"]) + 4 * 12.0 * 0.05 + 40
print(f"  walking power (linear current law I = 4.2 A * tau/4.9, 12 V, 8 five-bar servos; yaw idle 0.05 A; 40 W base) = {P_walk:.0f} W -> {60*60/P_walk:.0f} min on 60 Wh; with spring {P_walk_s:.0f} W -> {60*60/P_walk_s:.0f} min [calc, current law unmeasured]")
F_link = tpk / L1 * 1.5
Pcr = math.pi**2 * 69e9 * math.pi * (8e-3**4 - 6e-3**4) / 64 / (0.13**2)
print(f"  link load: peak torque / L1 x 1.5 = {F_link:.0f} N; 130 mm Al tube 8 x 6 mm Euler buckling (E 69 GPa) = {Pcr:.0f} N -> SF {Pcr/F_link:.0f} [calc]")
pin_bearing = F_link / (4e-3 * 8e-3)
print(f"  joint bush: 4 mm steel pin in an 8 mm polymer bush: {pin_bearing/1e6:.1f} MPa vs iglidur G 80 MPa static [repo notes of the igus catalogue, not rechecked]; Cephalo-3 wrist was 8-27 MPa [repo]")
print("  servo output side load: STS3250 is double-shaft [looked-up]; each link hangs in a clevis with an outboard bearing, so the servo shaft sees torque only (Cephalo-3 had 1.9-3.1 N m side moment with no rating) [repo]")

# =====================================================================================
# 6. ROLLING (3 lines) AND SEAL
# =====================================================================================
print("\n=== 6. ROLLING + SEAL ===")
m_shell = 1.0
m_core = M - m_shell
# core CG below the axle from a placement table [guessed z in m, + up from sphere centre]; groups sum to m_core
head = 2 * 0.415 + 0.07 + 0.22 + 0.12 + 0.17 + 0.05 + 0.164
legs = 0.894 + 0.38 + 0.08
low_other = 0.150 + 0.080 + 0.0745 + 0.092 + 0.030 + 0.130
listed = head + legs + 0.531 + low_other
resid = m_core - listed
cg_items = [(head, +0.06, "2 motors, ESCs, blades, hubs, mast, tilt servos (mast retracted)"), (legs, -0.075, "12 servos + legs folded in lower half"),
            (0.531, -0.105, "pack (repo 531 g)"), (low_other, -0.03, "frame, axles, drive, lean, wiring"), (resid, -0.04, "rest of today's robot kept (electronics, structure)")]
mc = sum(i[0] for i in cg_items); zc = sum(i[0] * i[1] for i in cg_items) / mc
print(f"  core CG from a placement table [z all guessed]: groups {[(round(i[0],2), i[1]) for i in cg_items]} -> z = {zc*1e3:+.0f} mm (e = {-zc*1e3:.0f} mm below the axle) for {mc:.2f} kg")
e_table = -zc
e_need = 0.035
need_sum = m_core * e_need
print(f"  the rough assumed e = 35 mm [guessed]. The table gives {e_table*1e3:.0f} mm. To reach 35 mm: move pack and legs 100 % low and keep the head retracted LOW (mast down puts 1.6 kg at +60 mm, which costs {head*0.06/m_core*1e3:.0f} mm of e). Sensitivity:")
for e_ in (0.015, 0.025, 0.035, 0.045):
    Tp = m_core * g * e_ * 0.7
    sl = math.degrees(math.asin(max(0, (min(Tp, STS3250['rated']) - 0.01 * M * g * R_BALL) / (M * g * R_BALL))))
    print(f"     e {e_*1e3:.0f} mm: T {Tp:.2f} N m, slope {sl:.1f} deg")
e_max = e_table
T_pend = m_core * g * e_max * 0.7
slope = math.degrees(math.asin(max(0, (min(T_pend, STS3250['rated']) - 0.01 * M * g * R_BALL) / (M * g * R_BALL))))
v_top = 0.7 * 75 * 2 * math.pi / 60 * R_BALL
print(f"  1) drive: T = m_core g e 0.7 = {m_core:.2f}*9.81*{e_max:.3f}*0.7 = {T_pend:.2f} N m (one STS3250 in wheel mode, rated {STS3250['rated']} N m, 75 rpm no-load [looked-up 0.133 s/60 deg]); slope {slope:.1f} deg, top speed 0.7*75 rpm*0.15 m = {v_top:.2f} m/s [calc]")
steer_Nm = m_core * g * e_max * math.sin(math.radians(15))
print(f"  2) steering: lean servo (STS3215) tilts the core sideways; GroundBot-style; 15 deg lean gives a {steer_Nm:.2f} N m yaw-of-roll moment [calc]; no number beyond this is claimed")
print(f"  3) hold: at a 90 deg swing the drive must hold m_core g e = {m_core*g*e_max:.2f} N m (e = {e_max*1e3:.0f} mm from the table; rated 1.57, so it holds); at e 35 mm it would be {m_core*g*0.035:.2f} N m, about the rated limit [calc]")
# seal
lid_d = 0.11
perim = math.pi * lid_d + 4 * 2 * (0.06 + 0.12)
F_wipe = perim * 1000 * 0.05
band = 2 * math.pi * R_BALL * 0.10
lid_area = math.pi * (lid_d / 2) ** 2
f_seam = (lid_area + 2 * 0.5 * 0.06 * 0.12) / band
print(f"  seal: seam perimeter lid {lid_d*1e3:.0f} mm + 4 doors 60 x 120 = {perim:.2f} m; wiper lip at 0.05 N/mm [guessed] -> {F_wipe:.0f} N total, ~{F_wipe/5:.0f} N per panel spring; seam area in the 100 mm rolling band f = {f_seam:.3f} (rough 0.144 at 90 mm lid)")
print("  Level: splash and dust (IP4X-class), NOT water-tight. Lid closes on a tapered cone seat with the mast down (mast weight 0.6 kg + lock spring). Shell-to-core axle: 2 lip seals. Seam steps kept <= 0.5 mm [guessed].")

# =====================================================================================
# 7. ACTUATORS, SCORE LINES
# =====================================================================================
print("\n=== 7. ACTUATORS ===")
acts = {"rotor motors": 2, "leg servos (4 yaw + 8 five-bar)": 12, "mast lift": 1, "head tilt": 2, "roll drive": 1, "lean servo": 1}
print(acts, "total", sum(acts.values()), "(rough 17; the 2 tilt servos are the change)")
print("\nSUMMARY [calc]:")
print(f"  M {M:.2f} kg (rough 5.99); hover {t_c:.2f} min on 60 Wh ({t_worst:.2f}-{t_best:.2f}); {t_p42:.2f} min with 8S1P P42A")
print(f"  rpm {rpm_d}, tip {tip:.0f} m/s, Q {Q_rot:.2f} N m/rotor, P_shaft {P_sh:.0f} W, P_bus {Pbus:.0f} W, thrust margin {TW:.2f}")
print(f"  centrifugal root {F_root:.0f} N, fold {F_fold:.0f} N")
print(f"  roll: T {T_pend:.2f} N m, slope {slope:.1f} deg, v {v_top:.2f} m/s")
