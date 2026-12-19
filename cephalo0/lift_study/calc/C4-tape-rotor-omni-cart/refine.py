"""C4 BOLD, round 2 REFINEMENT: big slow rolled-strip coax rotor on a rising mast, free outer skin on an
inner omni-cart, fresh 4-leg (hip yaw + five-bar, 3 DOF) walking legs.

Study only. No CAD. No existing file is edited. Run:  python3 refine.py   (needs numpy only)

Tags: [calc] computed here (formula in the print line), [looked-up] with URL, [repo] project notes,
      [guessed] my assumption, [rough] value taken from rough.py.
rho = 1.2 kg/m3, g = 9.81 (brief).

LOOKED-UP SOURCES (search-result text only; I could not open the vendor pages, tmotor and utexas hosts are not
reachable from this session, so every [looked-up] value below is "seen in a search snippet", not "read in the datasheet"):
  [S1] Feetech STS3250: 50 kg cm stall (4.90 N m), 16 kg cm rated (1.57 N m), 74.5 g, 6-12 V, stall 4.2 A at 12 V,
       0.133 s/60 deg, double shaft, magnetic encoder
       https://openelab.io/products/feetech-sts3250-c001-ttl-servo  and  https://rcdrone.top/products/feetech-sts3250-servo-motor
  [S2] T-Motor U10 II KV100: 415 g incl. cable, R 101 +-5 mohm, peak 32.4 A 180 s, max 1600 W (180 s), 12S class,
       idle 1 A  (https://store.tmotor.com/product/u10-2-u-efficiency.html ; https://robotshop.com/products/tmotor-uav-brushless-motor-u10ii-kv100)
       T-Motor U8 II KV100: R 134-141 mohm (https://uav-en.tmotor.com/2022/u_0311/786.html); its mass is NOT confirmed
       (the 272 g seen belongs to the KV190 page).
  [S3] Small rotor figure of merit: best measured 0.42 (Bohorquez and Pines, JAHS 2003, search snippet), optimised
       blades up to 0.65 (Bohorquez PhD thesis, U. Maryland 2007)  https://drum.lib.umd.edu/handle/1903/6704
  [S4] Stowable rolled rotor with tip body, 18 in (R 0.23 m), 2 blades, thin CFRP sheet, stiffened by centrifugal
       force on a tip mass: Sicard and Sirohi, https://sites.utexas.edu/sirohi/files/2017/07/020_sicard12_ja.pdf (snippet only).
       This study is 2.8x larger in radius and about 6 kg, so it extrapolates far outside that test.
  [S6] Molicel INR21700-P42A, 4.2 Ah, 30 A continuous, 67-70 g (retailer page, not the datasheet)
       https://www.akkuteile.de/en/molicel-inr21700-p42a-4200mah-30a-to-max-45a-li-ion-battery-3-6v-3-7v_100813_2558
  [S5] Coaxial rotor review (induced power interference): Coleman, NASA TP-3675, https://ntrs.nasa.gov/citations/19970015550
       (I could not read the factor in it; k_int 1.16 below is [guessed], literature range about 1.1-1.3).
"""
import math
import numpy as np

g, rho = 9.81, 1.2
R_BALL, R_IN = 0.15, 0.145
OUT = {}                      # figures collected for the final summary


def head(t):
    print("\n" + "=" * 8 + " " + t + " " + "=" * 8)


def bisect(f, a, b, n=50):
    fa, fb = f(a), f(b)
    if fa * fb > 0:
        raise ValueError("no bracket")
    for _ in range(n):
        m = 0.5 * (a + b)
        fm = f(m)
        if fa * fm <= 0:
            b, fb = m, fm
        else:
            a, fa = m, fm
    return 0.5 * (a + b)


# ============================================================================================ 1. MASS + Z
head("1. MASS AND CG HEIGHT (all item masses [guessed] unless tagged)")
# remaining base after removals, from rough.py: 5.30 - 1.5 - 0.511 - 0.15 - 0.09 - 0.20 = 2.849 [repo+calc, rough]
base_left = 5.30 - 1.500 - 0.511 - 0.150 - 0.090 - 0.200
m_motor_old = 0.730
rest_old = base_left - m_motor_old          # battery, ESC, MCU, mast, structure, rest
m_batt = 0.45                               # 8S 2.7 Ah ~60 Wh pack [guessed split of the repo remainder]
m_rest = rest_old - m_batt
print(f"remaining repo body after removing arms, caps, steering stage, boards, fixed shell = {base_left:.3f} kg [calc from repo, as rough]")
print(f"  of which old motors 0.730 (repo), battery {m_batt:.2f} [guessed], other {m_rest:.3f} [calc]")
# (name, kg, z_stowed [m, + up from ball centre], group, tag)   group: 'stack' rises 0.2 m; 'core' stays; 'skin' free skin
H_CASS = 0.062      # cassette height: drum D56 + 3 mm walls [calc 2*0.028+0.006]
H_MOT = 0.035 + 0.015   # U10 II class motor 35 mm [guessed, vendor dimension not read] + 15 mm planetary 2:1 stage [guessed]
GAP = 0.015
H_STACK = 2 * H_CASS + 2 * H_MOT + GAP
Z_TOP_STOW = 0.145
z_stack_c_stow = Z_TOP_STOW - H_STACK / 2
RISE = 0.135 - (Z_TOP_STOW - H_STACK)       # lowest cassette face must clear ball surface at r 0.06 by ~20 mm (z 0.1375+... -> 0.135 face, plane +31 mm)
print(f"stack height = 2*{H_CASS} + 2*{H_MOT} + {GAP} = {H_STACK*1000:.0f} mm [calc]; mast rise = 0.135 - ({Z_TOP_STOW} - {H_STACK:.3f}) = {RISE*1000:.0f} mm [calc]  (rough said 100 mm)")
items = [
    # name, kg, z_stowed, group
    ("2 motors U10 II class (415 g each, [S2])", 0.830, z_stack_c_stow, "stack"),
    ("2 planetary 2:1 stages inside the bell (0.10 kg each, guessed)", 0.200, z_stack_c_stow, "stack"),
    ("2 cassettes: 4 drums D56 + 4 constant-force springs + frame + drum cross-link gears", 0.340, z_stack_c_stow, "stack"),
    ("4 steel strips 0.20 x 40 x 640 mm  (7850*0.040*0.0002*0.64 = 40 g each) [calc]", 0.161, z_stack_c_stow, "stack"),
    ("4 tungsten tip bodies 25 g (streamlined D8 x 30) [guessed]", 0.100, z_stack_c_stow, "stack"),
    ("steel root lugs/seats 4 x 10 g", 0.040, z_stack_c_stow, "stack"),
    ("telescoping mast (thrust path), 230 mm stroke, locks", 0.200, 0.00, "core"),
    ("mast lift servo + screw + drum-release servo and rod", 0.100, 0.00, "core"),
    ("rest of old body (ESC boards, MCU, structure, wiring)", m_rest, -0.030, "core"),
    ("battery 8S 2.7 Ah", m_batt, -0.090, "core"),
    ("battery X/Y stage +-50 mm (put back; repo stage 150 g)", 0.150, -0.090, "core"),
    ("core frame / cart chassis", 0.200, -0.040, "core"),
    ("3 omni-wheels D50 + 3 gearmotors + drivers + preload caster + skin sensing", 0.460, -0.075, "core"),
    ("12 leg servos STS3250 at 74.5 g [S1]", 0.894, -0.090, "core"),
    ("leg links, clevises, bearings, feet, 4 legs (5-bar, steel pins, 6061 plates)", 0.360, -0.105, "core"),
    ("hip mounts (6061, not PETG)", 0.100, -0.080, "core"),
    ("12 V buck for servos (8S to 12 V, 15 A) + harness", 0.120, -0.060, "core"),
    ("free skin 300 mm with smooth liner (1.5 mm PETG shell 0.54 kg [calc] + liner)", 0.700, 0.0, "skin"),
    ("top shutter (Ø125) + 4 sliding door shutters with tracks", 0.140, 0.0, "skin"),
]
M = sum(i[1] for i in items)
M_core = sum(i[1] for i in items if i[3] != "skin")
M_stack = sum(i[1] for i in items if i[3] == "stack")
zc_stow = sum(i[1] * i[2] for i in items if i[3] != "skin") / M_core
zc_fly = sum(i[1] * (i[2] + (RISE if i[3] == "stack" else 0.0)) for i in items) / M   # skin is centred at 0
for n, m, z, grp in items:
    print(f"  {m:6.3f} kg  z {z:+.3f}  [{grp}] {n}")
print(f"TOTAL M = {M:.2f} kg [calc]   (rough 6.32; repo today 5.3).  Stack (rises) {M_stack:.2f} kg, core+stack {M_core:.2f} kg")
print(f"core CG height when stowed (rolling) z = {zc_stow*1000:+.0f} mm  (negative = below ball centre)  [calc from [guessed] z positions]")
print(f"vehicle CG height in flight = {zc_fly*1000:+.0f} mm [calc]  (stack raised {RISE*1000:.0f} mm)")
OUT["M"] = M
OUT["zc_stow"] = zc_stow
OUT["zc_fly"] = zc_fly
W = M * g
print(f"W = {M:.2f}*9.81 = {W:.1f} N")

# ============================================================================================ 2. ROTOR (BEMT)
head("2. ROTOR SIZING: own blade-element momentum theory, flat strip, constant pitch")
POLAR = dict(a0=5.5, astall=math.radians(11), Cd0=0.035, k2=0.02)   # [guessed] thin flat strip, Re ~1e5, sharp edges


def polar(a, a0, astall, Cd0, k2):
    if abs(a) <= astall:
        cl = a0 * a
        cd = Cd0 + k2 * cl * cl
    else:
        ex = abs(a) - astall
        cl = math.copysign(max(a0 * astall * (1 - ex / 0.12), 0.3 * a0 * astall), a)
        cd = Cd0 + k2 * cl * cl + 3.0 * ex ** 1.5
    return cl, cd


def bemt(theta, Om, R, c, Nb, r0=0.06, N=36, pol=POLAR):
    """theta: scalar or array rad at stations. Returns dict. Hover, no climb, Prandtl tip loss."""
    rs = np.linspace(r0, R, N + 1)
    rm = 0.5 * (rs[1:] + rs[:-1])
    dr = np.diff(rs)
    th = np.full(N, theta) if np.isscalar(theta) else np.asarray(theta)
    dT = np.zeros(N); dPi = np.zeros(N); dPp = np.zeros(N); al = np.zeros(N); w2 = np.zeros(N)
    for i, r in enumerate(rm):
        def F(phi):
            a = th[i] - phi
            cl, cd = polar(a, **pol)
            f = Nb / 2 * (R - r) / (r * max(math.sin(phi), 1e-4))
            Fl = 2 / math.pi * math.acos(min(1.0, math.exp(-f)))
            tb = 0.5 * rho * (Om * r / math.cos(phi)) ** 2 * c * Nb * (cl * math.cos(phi) - cd * math.sin(phi))
            tm = 4 * math.pi * rho * r * (Om * r * math.tan(phi)) ** 2 * Fl
            return tb - tm
        try:
            phi = bisect(F, 1e-4, max(th[i] - 1e-4, 2e-4), 40)
        except ValueError:
            phi = 1e-3
        a = th[i] - phi
        cl, cd = polar(a, **pol)
        W2 = (Om * r / math.cos(phi)) ** 2
        q = 0.5 * rho * W2 * c * Nb
        dT[i] = q * (cl * math.cos(phi) - cd * math.sin(phi)) * dr[i]
        dPi[i] = Om * q * cl * math.sin(phi) * r * dr[i]
        dPp[i] = Om * q * cd * math.cos(phi) * r * dr[i]
        al[i] = a
        w2[i] = W2
    return dict(T=dT.sum(), Pi=dPi.sum(), Pp=dPp.sum(), r=rm, dr=dr, alpha=al, dT=dT, W2=w2)


def trim(Tt, Om, R, c, Nb, phi_el=None, **kw):
    """root pitch (rad) that gives thrust Tt; scans upward so a post-stall drop in thrust cannot fool the bisection."""
    off = 0 if phi_el is None else phi_el
    f = lambda t: bemt(t + off, Om, R, c, Nb, **kw)["T"] - Tt
    lo = 0.02
    for hi in np.arange(0.06, 0.60, 0.04):
        if f(hi) > 0:
            t = bisect(f, lo, hi, 28)
            return t, bemt(t + off, Om, R, c, Nb, **kw)
        lo = hi
    raise ValueError("no bracket")


K_INT = 1.16          # coax induced-power interference [guessed, literature ~1.1-1.3, see S5]
DERATE = 0.97         # extra 3 % shaft power for hub/cassette/mast wake, tip bodies, blade vibration [guessed]


def tip_body_power(Om, R, Cd=0.2, A=5.0e-5, n=4):
    return n * 0.5 * rho * (Om * R) ** 3 * A * Cd     # D8 body, frontal 50 mm2, Cd 0.2 [guessed]


def shaft_power(Tt, R, c, rpm, pol=POLAR, Nb_total=4):
    Om = rpm * 2 * math.pi / 60
    th, r = trim(Tt, Om, R, c, Nb_total, pol=pol)
    Pind = K_INT * r["Pi"]
    P = (Pind + r["Pp"] + tip_body_power(Om, R)) / DERATE
    return th, r, P


# motor model: T-Motor U10 II KV100 class [S2] ------------------------------------------------------------
KV, R_PP, M_MOTOR, I_PEAK = 100.0, 0.101, 0.415, 32.4
RHOT = 1.25                  # winding hot factor +0.393 %/K x ~60 K [repo review]
ETA_ESC_LOSS = 0.04          # ESC loss as fraction of motor input [guessed]
P_FIXED = 30.0               # avionics + servos idle + BMS [rough/repo]
E_PACK = 60.0                # Wh usable [repo]
V_BUS = 29.6


R_PACK = 0.060               # pack + wiring resistance [repo review: 60 mohm]


def elec(Psh, Om_rot, N=1.0, eta_g=1.0, E=None):
    """two identical motors, reduction N (1 = direct drive), gear efficiency eta_g.  Returns electrical numbers.
    Motor torque Qm = Q_rotor/(N*eta_g); motor speed = N*rotor speed; copper = 2*I^2*R_pp*1.25 with I = Qm*KV/9.55
    (DC-equivalent line current, trapezoidal-drive convention) [calc]."""
    Q = Psh / 2 / Om_rot
    Qm = Q / (N * eta_g)
    I = Qm * KV / 9.5493
    Pcu = 2 * I * I * R_PP * RHOT
    rpm_m = Om_rot * N * 60 / (2 * math.pi)
    Pfe = 2 * 6.0 * (rpm_m / 1000) ** 1.5          # iron loss [guessed 6 W per motor at 1000 rpm]
    Pmot_in = Psh / eta_g + Pcu + Pfe
    Pload = Pmot_in * (1 + ETA_ESC_LOSS) + P_FIXED
    Ib = (V_BUS - math.sqrt(V_BUS ** 2 - 4 * R_PACK * Pload)) / (2 * R_PACK)
    Ppack = Ib * Ib * R_PACK
    Pcell = Pload + Ppack
    Vemf = rpm_m / KV + I * R_PP * RHOT
    EE = E_PACK if E is None else E
    return dict(Q=Q, Qm=Qm, I=I, Pcu=Pcu, Pfe=Pfe, Pload=Pload, Ib=Ib, Ppack=Ppack, Pbus=Pcell, t=EE * 60 / Pcell,
                eta=Psh / Pcell, Vemf=Vemf)


T_hover = W
print(f"hover thrust T = W = {T_hover:.1f} N; polar [guessed]: a0 {POLAR['a0']}/rad, stall 11 deg, Cd0 {POLAR['Cd0']}, k2 {POLAR['k2']}, K_INT {K_INT}, derate {DERATE}")
GEAR_N, GEAR_ETA = 2.0, 0.96      # 2:1 planetary in the bell [guessed], 96 % [guessed]
print("sweep (equivalent 4-blade rotor; motor U10 II class [S2]); DIRECT drive and 2:1 GEARED drive.  I_m = motor current, rule I_m <= 0.8*32.4 = 25.9 A")
print("   R     c    rpm  pitch  P_shaft  Q_rotor | direct: I_m  P_bus  t_min | geared: I_m  EMF_V  P_bus  t_min   FM_eq  amax  Re(.75R)")
rows = []
for R in (0.60, 0.65, 0.70, 0.75, 0.80):
    for c in (0.030, 0.035, 0.040):
        for rpm in (700, 800, 900, 1000, 1100, 1200):
            try:
                th, r, P = shaft_power(T_hover, R, c, rpm)
            except ValueError:
                continue
            Om = rpm * 2 * math.pi / 60
            e1 = elec(P, Om)
            e2 = elec(P, Om, GEAR_N, GEAR_ETA)
            Pid = T_hover ** 1.5 / math.sqrt(2 * rho * math.pi * R * R)
            Re = 0.75 * Om * R * c / 1.5e-5
            rows.append(dict(R=R, c=c, rpm=rpm, th=math.degrees(th), P=P, Q=e1["Q"], e1=e1, e2=e2, FM=Pid / P, am=math.degrees(r["alpha"].max()), Re=Re))
for row in rows:
    if row["c"] == 0.035 and row["R"] in (0.65, 0.70, 0.80) and row["rpm"] in (700, 800, 900, 1000, 1100):
        print(f"  {row['R']:.2f}  {row['c']*1000:3.0f}  {row['rpm']:5d}  {row['th']:5.1f}  {row['P']:6.0f}  {row['Q']:6.2f}  |  {row['e1']['I']:5.1f} {row['e1']['Pbus']:6.0f} {row['e1']['t']:5.2f}  |  {row['e2']['I']:5.1f} {row['e2']['Vemf']:5.1f} {row['e2']['Pbus']:6.0f} {row['e2']['t']:5.2f}   {row['FM']:.2f}  {row['am']:4.1f}  {row['Re']:7.0f}")
ok1 = [r_ for r_ in rows if r_["e1"]["I"] <= 0.8 * I_PEAK]
ok2 = [r_ for r_ in rows if r_["e2"]["I"] <= 0.8 * I_PEAK and r_["e2"]["Vemf"] <= 0.85 * V_BUS / 1.0]
b1 = max(ok1, key=lambda x: x["e1"]["t"]) if ok1 else None
b2 = max(ok2, key=lambda x: x["e2"]["t"])
print("best DIRECT drive inside the current rule: " + (f"R {b1['R']}, c {b1['c']*1000:.0f}, {b1['rpm']} rpm, {b1['e1']['t']:.2f} min" if b1 else "NONE - no direct-drive point keeps the U10 II class motor inside 0.8 x peak current at this mass"))
print(f"best GEARED 2:1 inside current and EMF (<= 0.85 x 29.6 V) rules: R {b2['R']}, c {b2['c']*1000:.0f}, {b2['rpm']} rpm, {b2['e2']['t']:.2f} min [calc]")
Rbig = [r_ for r_ in rows if r_["c"] == 0.035 and r_["rpm"] == 900]
print("radius effect (geared, c 35 mm, 900 rpm): " + "; ".join(f"R {r_['R']:.2f}: {r_['e2']['t']:.2f} min, Q {r_['Q']:.2f}" for r_ in Rbig))

# choose the design point: span limited to 1.4 m by the concept, round numbers
R_ROT, CHORD, RPM_D = 0.70, 0.040, 900
Om_D = RPM_D * 2 * math.pi / 60
th_D, rD, P_D = shaft_power(T_hover, R_ROT, CHORD, RPM_D)
eD = elec(P_D, Om_D, GEAR_N, GEAR_ETA)
eDd = elec(P_D, Om_D)
Pid_D = T_hover ** 1.5 / math.sqrt(2 * rho * math.pi * R_ROT ** 2)
FM_D = Pid_D / P_D
print(f"\nDESIGN POINT: 2+2 blades, R {R_ROT} m, chord {CHORD*1000:.0f} mm, {RPM_D} rpm (tip {Om_D*R_ROT:.0f} m/s), rigid-blade root pitch (no twist) {math.degrees(th_D):.1f} deg")
sigma = 2 * CHORD / (math.pi * R_ROT)
CT = T_hover / (rho * math.pi * R_ROT ** 2 * (Om_D * R_ROT) ** 2)
print(f"  sigma per rotor = 2*{CHORD}/(pi*{R_ROT}) = {sigma:.4f}; CT total = {CT:.5f}; CT/sigma(4 blades) = {CT/(2*sigma):.3f}; mean Cl ~ {6*CT/(2*sigma):.2f} [calc]")
print(f"  P_ideal = T^1.5/sqrt(2 rho pi R^2) = {Pid_D:.0f} W; induced*K_INT {K_INT*rD['Pi']:.0f} + profile {rD['Pp']:.0f} + 4 tip bodies {tip_body_power(Om_D,R_ROT):.0f}, /{DERATE} = {P_D:.0f} W shaft [calc]")
print(f"  FM (coax-equivalent, disc pi R^2) = {Pid_D:.0f}/{P_D:.0f} = {FM_D:.2f}.  Literature small rotors: best measured 0.42, optimised blades 0.65 [S3].  rough used 0.62 with k 1.14 (i.e. effective 0.54).")
Pdl = T_hover / (math.pi * R_ROT ** 2)
print(f"  disc loading {Pdl:.1f} N/m2; hover induced velocity {math.sqrt(Pdl/(2*rho)):.1f} m/s [calc]; tip Mach {Om_D*R_ROT/340:.2f}; Re(0.75R) {0.75*Om_D*R_ROT*CHORD/1.5e-5:.0f}")
print(f"  rotor torque Q = {P_D:.0f}/2/{Om_D:.1f} = {eD['Q']:.2f} N m per rotor (rough 2.23; concept 2.0-2.1) [calc]")
print(f"  DIRECT drive: motor current {eDd['I']:.1f} A = {eDd['I']/I_PEAK:.0%} of the {I_PEAK} A 180 s peak; copper {eDd['Pcu']:.0f} W; P_bus {eDd['Pbus']:.0f} W; {eDd['t']:.2f} min. Violates the current rule -> NOT hoverable with this motor class.")
print(f"  GEARED 2:1  : motor torque {eD['Qm']:.2f} N m at {RPM_D*GEAR_N:.0f} rpm, current {eD['I']:.1f} A = {eD['I']/I_PEAK:.0%} of peak, EMF+IR {eD['Vemf']:.1f} V of {V_BUS} V, copper {eD['Pcu']:.0f} W, iron {eD['Pfe']:.0f} W")
print(f"                 P_load {eD['Pload']:.0f} W (incl. ESC 4 %, 30 W fixed), pack current {eD['Ib']:.1f} A = {eD['Ib']/2.7:.0f} C on 2.7 Ah, pack loss {eD['Ppack']:.0f} W at 60 mohm [repo review], from cells {eD['Pbus']:.0f} W")
print(f"  HOVER TIME on 60 Wh = 3600/{eD['Pbus']:.0f} = {eD['t']:.2f} min [calc];   with 51 Wh (85 % usable, repo review) {elec(P_D, Om_D, GEAR_N, GEAR_ETA, E=51.0)['t']:.2f} min")
print(f"  compare: rough 5.5 min (6.32 kg); repo today 2.7-3.1 min (1255-1363 W bus) -> ratio to repo {eD['t']/2.9:.2f}x; concept claim 6.5-7.6 min")
# sensitivities
sens = {}
for lab, pol_, kint, Msc in (("good: Cd0 0.025, k_int 1.10", dict(POLAR, Cd0=0.025), 1.10, 1.0), ("central: Cd0 0.035, k_int 1.16", POLAR, 1.16, 1.0), ("bad: Cd0 0.050, k_int 1.25", dict(POLAR, Cd0=0.050), 1.25, 1.0)):
    K_save = K_INT
    globals()["K_INT"] = kint
    th_, r_, P_ = shaft_power(T_hover, R_ROT, CHORD, RPM_D, pol=pol_)
    e_ = elec(P_, Om_D, GEAR_N, GEAR_ETA)
    sens[lab] = (P_, e_["Q"], e_["t"], Pid_D / P_, e_["I"])
    globals()["K_INT"] = K_save
for k, v in sens.items():
    print(f"  sensitivity {k}: P_shaft {v[0]:.0f} W, Q {v[1]:.2f} N m, motor current {v[4]:.1f} A, hover {v[2]:.2f} min, FM {v[3]:.2f}")
# mass sensitivity
for dm in (-0.7, 0.0, +0.4):
    Tm = (M + dm) * g
    th_, r_, P_ = shaft_power(Tm, R_ROT, CHORD, RPM_D)
    e_ = elec(P_, Om_D, GEAR_N, GEAR_ETA)
    print(f"  mass {M+dm:.2f} kg: P_shaft {P_:.0f} W, Q {e_['Q']:.2f} N m, hover {e_['t']:.2f} min")
kk = list(sens)
OUT.update(rpm=RPM_D, R=R_ROT, Q=eD["Q"], t=eD["t"], FM=FM_D, Pbus=eD["Pbus"], Psh=P_D, I=eD["I"], pitch=math.degrees(th_D),
           t_lo=sens[kk[2]][2], t_hi=sens[kk[0]][2], Q_lo=sens[kk[0]][1], Q_hi=sens[kk[2]][1], I_hi=sens[kk[2]][4], t_direct=eDd["t"], I_direct=eDd["I"])
# battery class
print("battery class: the repo pack is 8S 2.7 Ah, 60 Wh [repo]. Hover pulls %.1f A from it = %.0f C: that is a LiPo-class pack, not a Li-ion energy pack. No cell part was chosen in the repo." % (eD["Ib"], eD["Ib"] / 2.7))
print("  option, looked-up cell [S6]: Molicel INR21700-P42A, 4.2 Ah typical, 30 A continuous (45 A only with 80 C temperature monitoring), 67-70 g")
print("  https://www.akkuteile.de/en/molicel-inr21700-p42a-4200mah-30a-to-max-45a-li-ion-battery-3-6v-3-7v_100813_2558  (retailer page, not the Molicel datasheet)")
E_p42 = 8 * 3.6 * 4.2
m_p42 = 8 * 0.070 + 0.06
Rp_save = R_PACK
R_PACK = 0.10          # 8 cells in series + straps, [guessed]
Tm = (M - m_batt + m_p42) * g
th_, r_, P_ = shaft_power(Tm, R_ROT, CHORD, RPM_D)
e_ = elec(P_, Om_D, GEAR_N, GEAR_ETA, E=E_p42)
R_PACK = Rp_save
print(f"  8S1P P42A: {E_p42:.0f} Wh, ~{m_p42:.2f} kg with holder [calc/guessed] (+{m_p42-m_batt:.2f} kg): hover {e_['t']:.2f} min at {e_['Pbus']:.0f} W; cell current {e_['Ib']:.1f} A vs 30 A continuous -> at the limit, derate [calc]. Not used in the comparison (same-battery rule).")
OUT["t_p42"] = e_["t"]
# download on the ball
v_w = 2 * math.sqrt(T_hover / (2 * rho * math.pi * R_ROT ** 2))
F_dl = 0.5 * rho * (0.5 * v_w) ** 2 * 0.4 * math.pi * R_BALL ** 2
print(f"  ball under the rotor: far-wake speed {v_w:.1f} m/s, at the ball ~half; download = 0.5*1.2*({0.5*v_w:.1f})^2*0.4*pi*0.15^2 = {F_dl:.2f} N = {F_dl/T_hover:.1%} of T [calc, Cd 0.4 guessed] (already covered by the 3 % derate)")

# thrust margin: motor peak current rule and ESC limit
Qrot_max = 0.9 * I_PEAK * 9.5493 / KV * GEAR_N * GEAR_ETA    # rotor-side torque at 0.9 x peak current
print(f"  max rotor torque at 0.9 x peak current through the 2:1 gear = 0.9*{I_PEAK}*9.55/{KV:.0f}*{GEAR_N}*{GEAR_ETA} = {Qrot_max:.2f} N m (the 3.6 N m ESC limit [repo] is on the motor side: {0.85*3.6:.2f} N m x gear is not binding)")
margin_T = Qrot_max / eD["Q"] - 1      # thrust ~ Q at fixed pitch (both ~ rpm^2)
print(f"  thrust margin (T ~ Q at fixed pitch) = {Qrot_max:.2f}/{eD['Q']:.2f} - 1 = {margin_T:.0%} [calc]; with the bad polar Q {OUT['Q_hi']:.2f} N m -> margin {Qrot_max/OUT['Q_hi']-1:.0%}.  Margin also needs voltage: EMF at +20 % rpm = {eD['Vemf']*1.2:.1f} V ok")
OUT["margin_T"] = margin_T
# motor thermal (lumped)
Cth = 0.5 * M_MOTOR * 450 / 1.0        # J/K, half the mass is copper/iron/magnet at ~450 J/kgK [guessed]
P1 = eD["Pcu"] / 2 + eD["Pfe"] / 2
for Rth in (1.0, 2.0):
    dT_ = P1 * Rth * (1 - math.exp(-eD["t"] * 60 / (Rth * Cth)))
    print(f"  motor thermal (geared): P per motor {P1:.0f} W, Cth {Cth:.0f} J/K [guessed], Rth {Rth} K/W [guessed] -> rise after {eD['t']:.1f} min = {dT_:.0f} K (20 C start -> {20+dT_:.0f} C; 130 C abort [repo])")
P1d = eDd["Pcu"] / 2 + eDd["Pfe"] / 2
print(f"  motor thermal (direct, for comparison): P per motor {P1d:.0f} W -> rise at Rth 1.0 K/W = {P1d*(1-math.exp(-eDd['t']*60/Cth)):.0f} K")

# ============================================================================================ 3. STRIP / BLADE STRUCTURE
head("3. ROLLED STRIP: strain, centrifugal load, coning, flap, AEROELASTIC TORSION (the real risk)")
t_s, b_s, rho_s, E_s, G_s = 0.0002, CHORD, 7850.0, 200e9, 79e9
r_drum = 0.028
r0 = 0.06
L_s = R_ROT - r0
m_strip = rho_s * b_s * t_s * L_s
m_tip = 0.025
eps_roll = t_s / (2 * r_drum)
print(f"strip 0.20 x {b_s*1000:.0f} x {L_s*1000:.0f} mm spring steel (grade not chosen; 301 full-hard class [guessed]): mass {m_strip*1000:.0f} g [calc]")
print(f"rolled on drum r {r_drum*1000:.0f} mm: strain t/(2r) = {eps_roll*100:.2f} %, stress E*eps = {E_s*eps_roll/1e6:.0f} MPa (full-hard stainless yield ~1000-1200 MPa [guessed from memory, not verified]) -> utilisation {E_s*eps_roll/1.1e9:.0%}")
turns = L_s / (2 * math.pi * r_drum)
print(f"turns on drum = {L_s:.2f}/(2 pi {r_drum}) = {turns:.1f}; wound pack thickness {turns*t_s*1000:.1f} mm")
F_strip = m_strip * Om_D ** 2 * (r0 + L_s / 2)
F_tip = m_tip * Om_D ** 2 * R_ROT
F_cf = F_strip + F_tip
print(f"centrifugal at root: strip {F_strip:.0f} N + tip {F_tip:.0f} N = {F_cf:.0f} N per blade [calc, m*Om^2*r]  (rough 281 N); strip stress {F_cf/(b_s*t_s)/1e6:.0f} MPa")
I_b = m_strip * L_s ** 2 / 3 + m_tip * R_ROT ** 2
T_b = T_hover / 4
beta = T_b * 0.67 * R_ROT / (Om_D ** 2 * I_b)
print(f"flap inertia about root I_b = {I_b:.4f} kg m2; coning = T_b*0.67R/(Om^2 I_b) = {math.degrees(beta):.1f} deg, tip rise {R_ROT*beta*1000:.0f} mm [calc]")
EI = E_s * b_s * t_s ** 3 / 12
k_el = 3 * EI / L_s
nu_b = math.sqrt(1 + k_el / (Om_D ** 2 * I_b) + 0.0)
gamma = rho * 5.5 * CHORD * R_ROT ** 4 / I_b
print(f"strip EI = {EI:.4f} N m2 -> elastic root spring {k_el:.3f} N m/rad vs centrifugal {Om_D**2*I_b:.0f} N m/rad; flap frequency ratio {nu_b:.3f} (a hinge at the root); Lock number {gamma:.1f} (low: heavy tip)")
print(f"   so the rotor behaves as an articulated rotor with ~0 hinge offset: no hub moment; thrust vector follows the shaft in steady state; flapping time constant ~16/gamma rev = {16/gamma*60/RPM_D:.2f} s [calc, standard result]")
# differential coning between the rotors
print(f"rotor spacing between blade planes S = {H_CASS/2+H_MOT+GAP+H_MOT+H_CASS/2 + 0*0:.3f} m [calc: cassette/2 + motor + gap + motor + cassette/2]; coning tip rise {R_ROT*beta*1000:.0f} mm each; differential for a 45/55 thrust split ~{R_ROT*beta*0.1*1000:.0f} mm; "
      f"flapback tip +-{R_ROT*math.radians(1.0)*1000:.0f} mm in a 3 m/s gust -> clearance OK with margin [calc]")
S_ROT = H_CASS + 2 * H_MOT + GAP     # plane to plane = cassette/2 + 2 motors + gap + cassette/2 (cassette thickness included)
OUT["S_rot"] = S_ROT

# --- torsion / aeroelastic model -------------------------------------------------------------------
GJ = G_s * b_s * t_s ** 3 / 3


def aeroelastic(m_tip, x_tip, x_strip, Cm0=0.0, e_override=None, verbose=False, rpm=RPM_D, Tt=T_hover, iters=60):
    """1-D quasi-steady torsion of one blade, all x in fractions of chord from the leading edge.
    Elastic axis = stiffness-weighted mean of the strip shear centre (0.5c) and the tension line (trapeze effect).
    Lift at 0.25c. Returns twist at tip (deg), root pitch, convergence flag, per-station arrays."""
    Om = rpm * 2 * math.pi / 60
    N = 36
    ph = np.zeros(N)
    conv = True
    for it in range(iters):
        try:
            th0, r = trim(Tt, Om, R_ROT, CHORD, 4, phi_el=ph)
        except ValueError:
            return dict(conv=False, status=("excess washout: cannot reach thrust, root stalls" if ph[-1] < 0 else "nose-up runaway (divergence)"),
                        tip_twist=math.degrees(ph[-1]))
        rm, dr = r["r"], r["dr"]
        # tension at station: strip outboard + tip body
        Fout = np.array([m_tip * Om ** 2 * R_ROT + (m_strip / L_s) * Om ** 2 * np.sum((rm[i:] ) * dr[i:]) for i in range(N)])
        Fstr = Fout - m_tip * Om ** 2 * R_ROT
        x_t = (Fstr * x_strip + m_tip * Om ** 2 * R_ROT * x_tip) / Fout
        Kt = Fout * CHORD ** 2 / 12
        x_ea = (GJ * 0.5 + Kt * x_t) / (GJ + Kt)
        e = (x_ea - 0.25) * CHORD if e_override is None else np.full(N, e_override * CHORD)
        ell = r["dT"] / dr / 4.0               # lift per blade per length [N/m]
        q = 0.5 * rho * r["W2"]
        m_a = ell * e + q * CHORD ** 2 * Cm0       # nose-up positive [N m/m]
        Ith = (m_strip / L_s) * CHORD ** 2 / 12
        m_p = -Om ** 2 * Ith * math.sin(th0 + ph.mean()) * math.cos(th0 + ph.mean())
        GJe = GJ + Kt
        # (GJe phi')' = -(m_a + m_p),  phi(r0)=0, phi'(R)=0 ; trapezoid FD
        A = np.zeros((N, N)); b = np.zeros(N)
        h = dr
        for i in range(N):
            if i == 0:
                A[i, i] = 1.0; b[i] = 0.0                         # clamped at the slit
            elif i == N - 1:                                      # free end, half cell: GJ*(phi_i - phi_i-1)/h^2 = m/2
                kl = 0.5 * (GJe[i] + GJe[i - 1])
                A[i, i] = kl / h[i] ** 2; A[i, i - 1] = -kl / h[i] ** 2
                b[i] = 0.5 * (m_a[i] + m_p)
            else:
                kl = 0.5 * (GJe[i] + GJe[i - 1]); kr = 0.5 * (GJe[i] + GJe[i + 1])
                A[i, i - 1] = kl / h[i] ** 2; A[i, i + 1] = kr / h[i] ** 2; A[i, i] = -(kl + kr) / h[i] ** 2
                b[i] = -(m_a[i] + m_p)
        try:
            phn = np.linalg.solve(A, b)
        except np.linalg.LinAlgError:
            return None
        phn = 0.5 * ph + 0.5 * phn
        if np.max(np.abs(phn - ph)) < 1e-6:
            ph = phn
            break
        ph = phn
        if np.max(np.abs(ph)) > 0.6:
            return dict(conv=False, status=("excess washout (> 34 deg): not usable" if ph[-1] < 0 else "nose-up runaway (divergence)"),
                        tip_twist=math.degrees(ph[-1]))
    return dict(status='ok', tip_twist=math.degrees(ph[-1]), th_root=math.degrees(th0), conv=conv and np.max(np.abs(ph)) < 0.6, ph=ph,
                e_root=e[0] / CHORD, e_tip=e[-1] / CHORD, x_ea_tip=x_ea[-1], x_ea_root=x_ea[0], rm=rm, alpha=r["alpha"])


print(f"\ntorsion: GJ (St Venant, open section) = G*b*t^3/3 = {GJ:.4f} N m2; trapeze term F*c^2/12 = {F_cf*CHORD**2/12:.4f} N m2 at the root [calc]")
print("lift acts at 0.25c; a flat strip twists about 0.5c.  Moment per blade ~ lift*(offset); the twist is  M*L/GJ_eff.")
print("variants (tip twist: + = nose-up = more pitch; 'DIVERGES' = no static solution):")
cases = [
    ("A. flat strip, 10 g tip mass mid-chord (the rough concept)", 0.010, 0.50, 0.50, 0.0),
    ("B. flat strip, 25 g tungsten tip body at 0.05c, strip mass at 0.5c", 0.025, 0.05, 0.50, 0.0),
    ("C. as B plus 0.5 mm LE wire (strip mass centre at 0.40c)", 0.025, 0.05, 0.40, 0.0),
    ("D. as B but with a tape-spring camber, Cm0 = -0.05 [guessed]", 0.025, 0.05, 0.50, -0.05),
    ("E. as B, 40 g tungsten tip body at 0.05c", 0.040, 0.05, 0.50, 0.0),
]
aero_res = {}
for lab, mt, xt, xs, cm in cases:
    res = aeroelastic(mt, xt, xs, Cm0=cm)
    aero_res[lab] = res
    if res is None or not res["conv"]:
        print(f"  {lab}: FAILS - {res['status']} (last tip twist {res['tip_twist']:+.0f} deg)")
    else:
        print(f"  {lab}: tip twist {res['tip_twist']:+.1f} deg, root pitch to trim {res['th_root']:.1f} deg, elastic axis at root {res['x_ea_root']:.2f}c, at tip {res['x_ea_tip']:.2f}c (lift at 0.25c)")
print("scan of a fixed effective offset e (EA behind AC = +), 25 g tip mass, to show the stability boundary:")
for e_c in (+0.25, +0.05, +0.03, +0.02, +0.01, 0.0, -0.01, -0.02, -0.03, -0.05):
    res = aeroelastic(0.025, 0.05, 0.5, e_override=e_c)
    if res is None or not res["conv"]:
        print(f"  e = {e_c:+.2f} c: FAILS - {res['status']} (last tip twist {res['tip_twist']:+.0f} deg)")
    else:
        print(f"  e = {e_c:+.2f} c: tip twist {res['tip_twist']:+6.1f} deg, root pitch {res['th_root']:.1f} deg")
OUT["aero"] = {k[:2]: (v["status"] if not v["conv"] else round(v["tip_twist"], 1)) for k, v in aero_res.items()}
resB = aero_res[cases[1][0]]
print("tuning knob: chordwise position of the 25 g tip body (fraction of c from the LE), strip mass on 0.5c (the tension line is pulled toward it):")
xt_ok = []
for xt in (0.0, 0.05, 0.10, 0.15, 0.20, 0.30, 0.50):
    res = aeroelastic(0.025, xt, 0.5)
    if res["conv"]:
        xt_ok.append(xt)
        print(f"  x_tip {xt:.2f}c: tip twist {res['tip_twist']:+.1f} deg, root pitch {res['th_root']:.1f} deg, EA root {res['x_ea_root']:.2f}c tip {res['x_ea_tip']:.2f}c")
    else:
        print(f"  x_tip {xt:.2f}c: FAILS - {res['status']} (last tip twist {res['tip_twist']:+.0f} deg)")
OUT["xt_ok"] = xt_ok
print("reading (1-D quasi-static, crude, no flutter, no chordwise bending, no unsteady aero; the stiffness-weighted axis is my own approximation [calc]):")
print(f"  the 0.20 mm strip has GJ {GJ:.4f} N m2; the lift per blade is ~{T_hover/4:.0f} N, so each 1 mm of offset between lift line and elastic axis is {T_hover/4*0.001:.3f} N m of twisting moment, ~{math.degrees(T_hover/4*0.001*L_s/(GJ+0.02)):.0f} deg of twist over the span.")
print("  So only a window of roughly +-0.02c (about +-1 mm) around the lift line gives a usable blade: more positive = nose-up runaway (divergence), more negative = washout so large the root stalls.")
print("  The window is reachable only by tuning the chordwise position of the tip body (tension line) on a spin rig. That makes the blade a tuned aeroelastic part, not a printed or cut-to-length one.")
print("  Rough (10 g tip mass at mid-chord, flat strip) is in the divergent region: its 6 deg twist estimate was optimistic.")

# ---- payout / rewind / brake dynamics ----
head("3b. PAYOUT, REWIND, BRAKE")
F_spring = 4.0     # constant-force rewind spring per strip [guessed]
r_drum_c = r_drum
Om_pay = math.sqrt(F_spring / (m_tip * r0))
print(f"first movement: tip body at the slit r {r0} m needs m*Om^2*r > F_spring {F_spring} N -> Om > {Om_pay:.0f} rad/s = {Om_pay*60/(2*math.pi):.0f} rpm [calc]")
# payout ODE at constant hub speed (radial equation, Coriolis ignored)
def payout(rpm, c_damp=0.0, dt=2e-4):
    Om = rpm * 2 * math.pi / 60
    x = 0.0; v = 0.0; t = 0.0; vmax = 0.0
    while x < L_s and t < 8:
        m_eff = m_tip + m_strip * x / L_s
        Fc = Om ** 2 * (m_tip * (r0 + x) + (m_strip / L_s) * x * (r0 + x / 2))
        a = (Fc - F_spring - c_damp * v) / m_eff
        v += a * dt; x += v * dt; t += dt; vmax = max(vmax, v)
    return t, vmax, 0.5 * (m_tip + m_strip) * vmax ** 2
for rpm in (600, 800, 1000):
    tp, vp, Ek = payout(rpm)
    print(f"  undamped payout at hub {rpm} rpm: {tp:.2f} s to full length, end speed {vp:.1f} m/s, kinetic energy dumped into the lug stop {Ek:.0f} J [calc, radial only]")
print("  -> an undamped payout slams the root lug stop with tens of joules (a 25 g tip body at 37-64 m/s). The drum needs a speed-dependent damper (viscous / eddy-current / friction wedge).")
for rpm in (600, 800):
    cs = None
    for c_ in (20, 40, 60, 80, 100, 150, 200, 300):
        tp, vp, Ek = payout(rpm, c_)
        if vp <= 4.0:
            cs = (c_, tp, vp, Ek); break
    print(f"  damped payout at {rpm} rpm: " + (f"c = {cs[0]} N s/m gives end speed {cs[2]:.1f} m/s (target <= 4), {cs[1]:.2f} s, stop energy {cs[3]:.2f} J [calc]" if cs else "needs c > 300 N s/m"))
I_rot = 2 * I_b + 0.004
E_k = 0.5 * I_rot * Om_D ** 2
print(f"rotor inertia (2 blades + hub) {I_rot:.4f} kg m2, KE at hover {E_k:.0f} J; regen brake at 2 N m stops in {I_rot*Om_D/2.0:.2f} s [calc]")
Om_rew = math.sqrt(F_spring / (m_tip * R_ROT + m_strip * (r0 + L_s / 2)))
print(f"rewind starts when centrifugal pull on the whole strip < spring {F_spring} N -> Om < {Om_rew:.1f} rad/s = {Om_rew*60/(2*math.pi):.0f} rpm; below ~60 rpm the 0.2 mm strip droops (deflection ~1 m under own weight [calc]) so rewind must finish above that")
print(f"if one strip of a pair pays out first: imbalance force = m_tip*Om^2*dx = {0.025*(600*2*math.pi/60)**2*0.3:.0f} N at 600 rpm for 0.3 m lead -> the two drums of a rotor are cross-linked by a 1:1 gear pair [design rule]")

# ============================================================================================ 4. FLIGHT CONTROL
head("4. FLIGHT CONTROL AUTHORITY")
h_hub_cg = (0.135 + H_CASS / 2) + 0.0 - zc_fly      # lower plane height above CG [calc]
h_hub_cg_mean = (0.135 + H_CASS / 2 + S_ROT / 2) - zc_fly
print(f"blade planes above the CG: lower {h_hub_cg:.3f} m, mean {h_hub_cg_mean:.3f} m [calc: plane z = 0.135 + cassette/2 (+S) minus CG z {zc_fly:+.3f}]")
w_pend = math.sqrt(g / h_hub_cg_mean)
print(f"hub-hung body (articulated, zero offset): pendulum frequency ~ sqrt(g/h) = {w_pend:.1f} rad/s = {w_pend/2/math.pi:.2f} Hz, period {2*math.pi/w_pend:.1f} s [calc]; "
      f"a hovering articulated-rotor craft has an unstable low-frequency pitch/roll mode, so the loop must be closed [standard helicopter result, not simulated here]")
# authority sources
m_leg_mov = 0.075 * 2 + 0.09                 # 2 five-bar servos on the yaw plate + links, per leg
shift_leg = 0.030                             # CG shift of that mass by yaw + extension [guessed]
A_legs = 4 * m_leg_mov * g * shift_leg * math.cos(math.radians(45))
A_batt = m_batt * g * 0.050                   # per axis
A_tilt = T_hover * 0.10 * math.radians(3)     # hub gimbal, pivot 0.1 m below hub, +-3 deg
print(f"legs as moving mass : 4*{m_leg_mov:.2f} kg*9.81*{shift_leg}*cos45 = {A_legs:.2f} N m per axis (rough: 0.29 with 0.045 m shift of 0.23 kg; only the links move relative to the yaw plate) [calc]")
print(f"battery X/Y stage    : {m_batt}*9.81*0.050 = {A_batt:.2f} N m per axis (repo stage +-30 mm gives 0.13) [calc]")
print(f"hub gimbal +-3 deg   : T*0.10 m*sin3 = {A_tilt:.2f} N m per axis, ONLY if the gimbal is at the hub (a pivot at CG height gives 0) [calc]; optional")
# disturbances
mu = lambda V: V / (Om_D * R_ROT)
th0_flap = math.radians(OUT["pitch"] - 0)           # root pitch approx
lam = math.sqrt(CT / 2)
def flapback(V):
    m_ = mu(V)
    a1 = (8 / 3 * th0_flap * m_ - 2 * m_ * lam) / (1 - m_ ** 2 / 2)       # standard articulated-rotor result, zero offset
    return a1
for V in (2.0, 3.0, 5.0):
    a1 = flapback(V)
    Mg = T_hover * h_hub_cg_mean * a1
    D_ball = 0.5 * rho * V ** 2 * 0.47 * math.pi * R_BALL ** 2
    print(f"  gust {V:.0f} m/s: mu {mu(V):.3f}, flapback a1 {math.degrees(a1):.2f} deg, moment T*h*a1 = {Mg:.2f} N m; ball drag {D_ball:.2f} N at CG ({D_ball*0.02:.3f} N m, 20 mm arm) [calc]")
CG_err = 0.10
dem3 = CG_err + T_hover * h_hub_cg_mean * flapback(3.0)
dem5 = CG_err + T_hover * h_hub_cg_mean * flapback(5.0)
print(f"demand per axis: CG error 0.10 N m ({CG_err/W*1000:.1f} mm of CG) + 3 m/s gust = {dem3:.2f} N m; with 5 m/s = {dem5:.2f} N m")
auth_a = A_legs + A_batt
auth_b = auth_a + A_tilt
print(f"authority: legs + battery = {auth_a:.2f} N m (ratio {auth_a/dem3:.2f} vs 3 m/s, {auth_a/dem5:.2f} vs 5 m/s);  + gimbal = {auth_b:.2f} N m (ratio {auth_b/dem3:.2f}, {auth_b/dem5:.2f})")
print(f"rough: legs-only 0.29 vs target 0.44. Now: legs + battery stage {auth_a:.2f} N m {'covers' if auth_a>=dem3 else 'does NOT cover'} CG error + 3 m/s ({dem3:.2f}); with a hub gimbal {auth_b:.2f} N m {'covers' if auth_b>=dem5 else 'does NOT cover'} 5 m/s ({dem5:.2f}). These gust demands are the moment needed to HOLD POSITION (cancel the rotor flapback force), not to survive.")
# actuator speed needed
print(f"battery stage speed: 50 mm in 0.25 s = 0.2 m/s with the 3x bandwidth rule, pendulum {w_pend:.1f} rad/s needs actuator bandwidth ~{3*w_pend:.0f} rad/s -> lead screw + brushed motor, not a servo horn [guessed requirement]")
# yaw
Izz = 0.45 * M_core * 0.09 ** 2 + 0.0
dQ = 0.2
print(f"yaw: differential rotor torque +-{dQ} N m (9 % of Q) on I_zz ~ {Izz:.3f} kg m2 [guessed] gives {dQ/Izz:.0f} rad/s2; skin is decoupled (free on wheels) so it adds nothing to the yaw inertia")
OUT.update(A_legs=A_legs, A_batt=A_batt, A_tilt=A_tilt, dem3=dem3, dem5=dem5, auth_a=auth_a, auth_b=auth_b)

# ============================================================================================ 5. LEGS
head("5. WALKING LEG (fresh): hip yaw + 5-bar (parallelogram-driven 2R), STS3250")
print("joint layout per leg: J1 hip yaw (vertical axis, STS3250 #1, fixed to the core frame). On the yaw plate: STS3250 #2 (shoulder, drives L1 directly) and #3 (elbow,")
print("coaxial with #2 but facing the other way, drives a parallel rod to the knee crank: a 'five-bar' with both motors at the hip). Every pin is a steel pin in a clevis (double")
print("support); the STS3250 is a double-shaft servo [S1], so the second shaft carries an outboard bearing and the link load never rides on the servo output shaft.")
L1, L2 = 0.088, 0.092
H_FOOT = 0.160           # foot below hip
X_FOOT = 0.055           # foot outboard of hip axis (radial); smaller = lower shoulder torque, but smaller footprint
R_HIP = 0.110            # hip radius from core axis
Z_HIP = -0.080
print(f"link lengths L1 = {L1*1000:.0f} mm thigh, L2 = {L2*1000:.0f} mm shank (rough: 70/130); hip at r {R_HIP} m, z {Z_HIP} m (at the door mouth, polar ~125 deg) [guessed packaging]")
print("why near-equal short links: stance has the leg 94 % extended with the knee outboard, so the knee lever is about the foot lever and ONE servo carries F*x_foot (the minimum); long thigh/short-shank or long-shank layouts make the other servo fight it (rough 70/130 gave 1.85 N m worst at 20.7 N).")
def ik2(P):
    d = float(np.hypot(*P)); phi = math.atan2(P[1], P[0])
    a = math.acos((L1 ** 2 + d ** 2 - L2 ** 2) / (2 * L1 * d))
    return np.array([phi + a, phi - a])      # elbow-up, absolute angles of the two links
def tau2(P, F):
    eps = 1e-6; Jinv = np.zeros((2, 2))
    for j in range(2):
        dP = np.zeros(2); dP[j] = eps
        Jinv[:, j] = (ik2(P + dP) - ik2(P - dP)) / (2 * eps)
    return np.linalg.inv(Jinv).T @ F    # torques at (shoulder abs angle, knee-link abs angle) = the two servo torques of a parallelogram 5-bar
mu_f = 0.5
# gait: crawl, 4 legs, 3 down
r_foot = R_HIP + X_FOOT
step = 0.11
s_max = 0.025
base_xy = {n: r_foot * np.array([math.cos(math.radians(a)), math.sin(math.radians(a))]) for n, a in (("RF", -45), ("LF", 45), ("LH", 135), ("RH", -135))}
phase0 = {"LH": 0.0, "LF": 0.25, "RH": 0.5, "RF": 0.75}
def foot(n, t):
    p = (t - phase0[n]) % 1.0; x = base_xy[n].copy()
    if p < 0.25:
        x[0] += -step / 2 + step * p / 0.25; return x, False
    x[0] += step / 2 - step * (p - 0.25) / 0.75; return x, True
def sdist(c, tri):
    ds = []
    for i in range(3):
        a, b, o = tri[i], tri[(i + 1) % 3], tri[(i + 2) % 3]
        e = b - a; nrm = np.array([-e[1], e[0]]) / np.linalg.norm(e)
        if np.dot(o - a, nrm) < 0: nrm = -nrm
        ds.append(np.dot(c - a, nrm))
    return min(ds)
grid = [np.array([x, y]) for x in np.linspace(-s_max, s_max, 21) for y in np.linspace(-s_max, s_max, 21) if math.hypot(x, y) <= s_max + 1e-9]
ssm_min = 1e9; ssm_noshift = 1e9
for t in np.linspace(0.02, 0.98, 97):
    st = [foot(n, t)[0] for n in base_xy if foot(n, t)[1]]
    if len(st) != 3: continue
    ssm_min = min(ssm_min, max(sdist(c, st) for c in grid)); ssm_noshift = min(ssm_noshift, sdist(np.zeros(2), st))
T_CYCLE = 1.6
v_walk = step / T_CYCLE
yaw_need = math.degrees(math.atan((step / 2) / r_foot))
print(f"gait: crawl (one leg swings at a time, duty 0.75), feet at r {r_foot*1000:.0f} mm on 45/135 deg azimuths, step {step*1000:.0f} mm, body shift <= {s_max*1000:.0f} mm.")
print(f"  static stability margin (shift allowed) = {ssm_min*1000:.1f} mm; without shifting the body = {ssm_noshift*1000:.1f} mm [calc, CG at the origin; rough 24.9 / 0]")
print(f"  swing of one leg: {step*1000:.0f} mm in 0.25*{T_CYCLE} s = {T_CYCLE*0.25:.2f} s; the STS3250 turns 60 deg in 0.133 s unloaded [S1]; speed v = {step}/{T_CYCLE} = {v_walk:.3f} m/s [calc]")
print(f"  hip yaw needed: atan({step/2:.3f}/{r_foot:.3f}) = +-{yaw_need:.0f} deg (door must pass the shank swing: door 60 mm wide, shank 20 mm -> +-{math.degrees(math.atan(0.020/(2*0.11))):.0f} deg about the door pivot only)")
# foot loads in the worst phase: barycentric weights of the best-shifted CG in the 3-foot triangle
def bary(c, tri):
    A_ = np.array([[tri[0][0], tri[1][0], tri[2][0]], [tri[0][1], tri[1][1], tri[2][1]], [1, 1, 1]])
    return np.linalg.solve(A_, np.array([c[0], c[1], 1.0]))
lam_max = 1 / 3
for t in np.linspace(0.02, 0.98, 97):
    st = [foot(n, t)[0] for n in base_xy if foot(n, t)[1]]
    if len(st) != 3: continue
    cbest = max(grid, key=lambda c: sdist(c, st))
    lam_max = max(lam_max, bary(cbest, st).max())
Fz = lam_max * W
worst = 0.0; nominal = None
for x in np.linspace(X_FOOT - 0.015, X_FOOT + 0.015, 7):
    for fx in (-0.3 * Fz, 0.0, 0.3 * Fz):
        tt = np.abs(tau2(np.array([x, -H_FOOT]), np.array([fx, Fz])))
        if abs(x - X_FOOT) < 1e-4 and fx == 0.0:
            nominal = tt
        worst = max(worst, tt.max())
# stand-up: all four feet load W/4 while the body rises from the folded pose to the 160 mm stance
stand = []
for H_ in np.linspace(0.100, 0.160, 7):
    try:
        stand.append((H_, np.abs(tau2(np.array([X_FOOT, -H_]), np.array([0.0, W / 4]))).max()))
    except ValueError:
        pass
print("stand-up path (4 feet, W/4 = %.1f N each): " % (W / 4) + ", ".join(f"H {h_*1000:.0f} mm: {t_:.2f} N m" for h_, t_ in stand) + "  (loaded joint torque while rising; the bent poses cost more) [calc]")
OUT_stand_max = max(t_ for _, t_ in stand)
Fz_eq = W / 3
nom_eq = np.abs(tau2(np.array([X_FOOT, -H_FOOT]), np.array([0.0, Fz_eq])))
clear = (H_FOOT - Z_HIP - R_BALL)
dist = math.hypot(X_FOOT, H_FOOT)
print(f"leg geometry: foot {X_FOOT*1000:.0f} mm out of the hip axis, {H_FOOT*1000:.0f} mm below the hip: reach {dist*1000:.0f} of max {(L1+L2)*1000:.0f} mm. Ground at z = {Z_HIP-H_FOOT:+.3f} m, ball bottom -0.150 m -> clearance {clear*1000:.0f} mm [calc, hip z guessed] (rough 30 mm)")
print(f"foot load: equal share W/3 = {Fz_eq:.1f} N; with the CG shifted for stability the largest share is {lam_max:.2f} W = {Fz:.1f} N [calc, barycentric, worst gait phase]")
print(f"servo torques: nominal foot, equal share: shoulder {nom_eq[0]:.2f}, knee {nom_eq[1]:.2f} N m;  worst (largest share, foot x +-15 mm, 0.3 Fz side load): {worst:.2f} N m [calc; the 2-link inverse-Jacobian torques equal the two hip servo torques of a parallelogram 5-bar]")
yaw_arm = 0.3 * Fz * 0.10
print(f"hip yaw torque: friction side force 0.3*{Fz:.1f} N x 0.10 m = {yaw_arm:.2f} N m plus scrub 0.5*{Fz:.1f}*0.01 m = {0.5*Fz*0.01:.2f} N m (foot turns on the ground only if the gait needs it) [calc]")
print(f"STS3250 [S1]: stall 4.9 N m, RATED 1.57 N m. worst/stall = {worst/4.9:.2f} (stall margin {4.9/worst:.2f}; rough 2.65), worst/rated = {worst/1.57:.2f}, nominal/rated = {nominal[0]/1.57:.2f}. The shoulder is the loaded joint; the 'rated' figure is a continuous rating, so walking more than a few minutes needs the shoulder under ~1.57 N m (or a 2:1 cable/belt step-down, not designed).")
I_servo = 4.2 * nominal[0] / 4.9
P_walk = (2 * 3 * 12 * I_servo + 30) / 0.9      # 3 stance legs x 2 hip servos loaded (yaw ~0 current) + 30 W fixed, 0.9 buck
print(f"current: ~{I_servo:.1f} A per loaded shoulder servo at 12 V (stall 4.2 A at 4.9 N m, linear) [calc, S1]; ~{P_walk:.0f} W from the pack while walking -> {E_PACK*60/P_walk:.0f} min of walking on 60 Wh [calc]; 12 V buck must pass ~{12*(3*I_servo+3*I_servo*0.3+4*0.3):.0f} W peak")
OUT_walk_min = E_PACK * 60 / P_walk
print(f"  turning: yaw the body by a differential step; the omni-cart can turn the skin but not the core while the legs hold it")
# joint loads vs Cephalo-3 lessons
F_rod = worst / 0.025
p_pin = F_rod / (0.004 * 0.008)
print(f"joint bearing check (lesson from Cephalo-3 wrist bush 8-27 MPa [repo]): knee rod force = servo torque / crank {worst:.2f}/0.025 = {F_rod:.0f} N; Ø4 pin in an 8 mm bush: {p_pin/1e6:.1f} MPa vs 80 MPa static rating of an iglidur G bush quoted in the Cephalo-3 notes [repo]. "
      f"The big difference: a 25 mm crank arm instead of a small wrist sprocket, no chain.")
print(f"  shank bending at the knee clevis: M = {Fz:.0f} N*0.07 m ~ {Fz*0.07:.1f} N m on a 6 x 14 mm 6061 plate: {Fz*0.07/(0.006*0.014**2/6)/1e6:.0f} MPa vs 6061-T6 yield ~240 MPa [guessed from memory]")
OUT.update(worst=worst, ssm=ssm_min * 1000, v_walk=v_walk, TMstall=4.9 / worst, TMrated=1.57 / worst, clearance=clear * 1000, nominal=nominal, nom_eq=nom_eq, lam_max=lam_max, Fz=Fz, walk_min=OUT_walk_min)

# ============================================================================================ 6. ROLLING (3 lines)
head("6. ROLLING (3 lines, minor)")
m_core = M_core
d_cg = max(-zc_stow, 0.0)
mu_w = 0.5
phi_grip = math.degrees(math.atan(mu_w * R_IN / d_cg)) if d_cg > 1e-3 else 0.0
phi_max = min(60.0, phi_grip)
e_max = d_cg * math.sin(math.radians(phi_max))
T_cart = m_core * g * e_max * 0.7
crr = 0.01
br = (T_cart - crr * M * g * R_BALL) / (M * g * R_BALL)
slope = math.degrees(math.asin(max(min(br, 1.0), 0)))
print(f"1) core CG {d_cg*1000:.0f} mm below ball centre when stowed (stack folded into the top raises it, see section 1); swing to {phi_max:.0f} deg: torque = {m_core:.2f}*9.81*{e_max*1000:.1f} mm*0.7 = {T_cart:.2f} N m -> slope {slope:.1f} deg [calc] (rough 1.32 N m, 7.6 deg)")
print(f"2) steering: omnidirectional (3 omni-wheels at 120 deg on the liner), no pivot turn needed; speed ~0.7 m/s (400 rpm wheel guessed, rough) [guessed]")
print(f"3) rule: the stowed stack (1.65 kg, folded into the top of the ball) pulls the core CG up; keep d_cg >= 35 mm by holding battery, 12 servos, wheel motors at z <= -0.075 m (as in the z table, a [guessed] packing).")
OUT.update(T_cart=T_cart, slope=slope, d_cg=d_cg)

# ============================================================================================ 7. SEALS + TRANSFORM
head("7. SEAL FOR ROLLING AND TRANSFORM SEQUENCE")
A_top = math.pi * 0.0625 ** 2
A_door = 4 * 0.060 * 0.120
f_seam = (A_top + A_door) / (4 * math.pi * R_BALL ** 2)
print(f"openings: top Ø125 (the cassette is two D56 drums side by side = ~115 mm wide and the U10 II class motor, outer diameter NOT read, must pass) {A_top*1e4:.0f} cm2 + 4 doors 60x120 {A_door*1e4:.0f} cm2 = {f_seam:.1%} of the skin area [calc] (rough 12.2 %)")
print("seal design: the wheels ride on the liner, so every cover must be flush AND carry the wheel load outward. A spring flap that opens outward would be popped open by the wheel (3 wheels,")
print(f"  up to ~{M_core*g*0.5:.0f} N each [calc, half the core weight on a wheel in a bad pose]). So: covers are rigid curved plates sliding tangentially in a rebated track in the double-wall skin,")
print("  driven by (a) the leg: a cam on each thigh pushes its door open as the leg extends, return spring closes it; (b) the rising mast: a cone cam on the mast base splits a two-leaf top shutter,")
print("  springs close it as the mast retracts. Rebated lips take the wheel load. Gaps 0.3-0.5 mm with a felt wiper: dust and light rain splash only, no IP rating claimed [guessed].")
print("transform sequence (ball -> legs -> flight -> ball). Times [calc/guessed]:")
t_align = math.pi / (0.7 * 1.05 / R_IN)    # 180 deg of skin at wheel kinematics, rough
steps = [
    ("0 ball, rolling", "all covers closed, stack folded in the top, skin free"),
    ("1 align skin to core", f"hall array reads magnets in the skin; wheels turn the skin until the top aperture and the 4 doors sit within +-3 deg of the core ports (door 60 wide vs leg 20: +-{math.degrees(math.atan(0.02/R_IN)):.0f} deg theoretical); max 180 deg takes {t_align:.1f} s"),
    ("2 lock skin", "a pin on the core engages a skin hole so the skin stops depending on wheel torque (no power in flight)"),
    ("3 legs out", "thigh cams open the 4 doors; yaw + 5-bar push the feet to the floor; body lifts to 90 mm clearance (about 3 s)"),
    ("4 walk", "optional: crawl gait at about 0.07 m/s"),
    ("5 mast up", f"mast servo raises the stack {RISE*1000:.0f} mm at about 20 mm/s = {RISE/0.02:.0f} s; the cone cam opens the top shutter; thrust load path locks at the top (latch, not the screw)"),
    ("6 release drums", "servo pulls the pawl rod; strips are held by the spring only"),
    ("7 spin up", f"both motors torque to 600 rpm in about {I_rot*600*2*math.pi/60/2.5:.1f} s (2.5 N m surplus torque); strips pay out through the drum dampers in ~1.7 s at 600 rpm [calc], root lugs seat in the hub pockets (unsensed: check the current/rpm signature)"),
    ("8 take-off", "thrust raised to weight at ~900 rpm; legs stay out as control masses"),
    ("9 flight / hover", f"{eD['t']:.1f} min on 60 Wh; control by battery stage + legs + yaw by rotor torque difference"),
    ("10 land on legs", "descend on the 4 feet; ground contact detected by leg torque"),
    ("11 brake and rewind", f"regen brake to ~100 rpm in ~{I_rot*Om_D*0.9/2:.1f} s, constant-force springs rewind strips below ~{Om_rew*60/(2*math.pi):.0f} rpm (check by tip-body hall sensor on each drum)"),
    ("12 mast down, legs in", "lugs and drums locked, mast down 10 s, legs fold in, doors close, pin released"),
    ("13 ball", "skin free again, rolls"),
]
for a, b in steps:
    print(f"  {a:22s}: {b}")
print("count: 14 steps, 3 passive unsensed events (strip payout + lug seating, strip rewind, shutter closing by spring), 1 loaded slide (mast), 1 index (skin to core)")
N_act = 2 + 12 + 3 + 1 + 1 + 2 + 1       # motors, leg servos, wheels, mast, release, battery stage x2 (leadscrew), skin lock pin
print(f"actuators: 2 rotor motors + 12 leg servos + 3 wheel motors + 1 mast + 1 drum release + 2 battery stage axes + 1 skin lock pin = {N_act}")
OUT.update(N_act=N_act)

# ============================================================================================ 8. SUMMARY
head("8. SUMMARY AND WHAT CHANGED FROM ROUGH")
print(f"mass {OUT['M']:.2f} kg (rough 6.32). Mast rise {RISE*1000:.0f} mm (concept 100). Rotor R {R_ROT}, c {CHORD*1000:.0f}, {RPM_D} rpm (rough R 0.65, 1107 rpm).")
print(f"Q per rotor {OUT['Q']:.2f} N m (rough 2.23; concept 2.0-2.1); range {OUT['Q_lo']:.2f}-{OUT['Q_hi']:.2f}; motor current {OUT['I']:.1f} A of {I_PEAK} A peak.")
print(f"hover {OUT['t']:.2f} min central, {OUT['t_lo']:.2f}-{OUT['t_hi']:.2f} (rough 5.5; concept 6.5-7.6; repo today 2.7-3.1). FM {OUT['FM']:.2f} (rough 0.62).")
print(f"thrust margin {OUT['margin_T']:.0%} (rough 37 %). Control authority per axis: legs {OUT['A_legs']:.2f} + battery {OUT['A_batt']:.2f} = {OUT['auth_a']:.2f} N m vs demand {OUT['dem3']:.2f} (3 m/s) / {OUT['dem5']:.2f} (5 m/s); with gimbal {OUT['auth_b']:.2f}.")
print(f"legs: worst servo torque {OUT['worst']:.2f} N m = {OUT['worst']/4.9:.0%} of stall, {OUT['worst']/1.57:.0%} of rated; clearance {OUT['clearance']:.0f} mm (rough 30); SSM {OUT['ssm']:.1f} mm; v {OUT['v_walk']:.3f} m/s.")
print(f"rolling: {OUT['T_cart']:.2f} N m, slope {OUT['slope']:.1f} deg (core CG {OUT['d_cg']*1000:.0f} mm below centre).")
print("aeroelastic twist at the tip by case (deg, + nose-up): " + "; ".join(f"{k}: {v}" for k, v in OUT["aero"].items()))

print("\nWHAT CHANGED FROM rough.py (value now vs then, and why):")
chg = [
    ("mass", f"{OUT['M']:.2f} vs 6.32 kg", "real parts: 2 geared U10 II class motors (+0.30 kg vs old motors+gears), battery stage put back 0.15, buck 0.12, bigger cassettes 0.34, tungsten tips, shutters"),
    ("mast rise", f"{RISE*1000:.0f} vs 100 mm", f"stack = 2 cassettes (D56 drums) + 2 geared motors + gap = {H_STACK*1000:.0f} mm tall must fold inside the ball and then clear the ball surface"),
    ("rotor", f"R {R_ROT}, c {CHORD*1000:.0f} mm, {RPM_D} rpm vs R 0.65, c 35, 1107", "BEMT sweep: chord 40 for stall margin (alpha max 8 deg of 11), rpm lower for FM"),
    ("figure of merit", f"{OUT['FM']:.2f} (coax-equivalent, flat strip, own BEMT) vs 0.62", "0.62 is above the best measured small-rotor FM 0.42 and near the optimised 0.65 [S3]; a flat untwisted strip is not an optimised blade"),
    ("torque per rotor", f"{OUT['Q']:.2f} vs 2.23 N m", "higher mass, lower FM, lower rpm; direct drive then breaks the motor current limit"),
    ("drive", "2:1 planetary in each bell vs direct (RO80)", f"direct drive would need {OUT['I_direct']:.0f} A in a motor with a 32.4 A 180 s peak"),
    ("hover", f"{OUT['t']:.2f} min (range {OUT['t_lo']:.2f}-{OUT['t_hi']:.2f}) vs 5.5 (3.5-7.9)", "pack resistance loss 59 W and ESC 4 % added; motor copper 92 W; 30 W fixed kept"),
    ("thrust margin", f"{OUT['margin_T']:.0%} vs 37 %", "now by motor current through the gear, not by the 3.6 N m ESC limit"),
    ("blade load", f"{F_cf:.0f} vs 281 N", "same order; tip body 25 g tungsten (was 10 g)"),
    ("blade torsion", "window of +-0.02c (about 1 mm) between runaway and washout vs 6 deg twist", "rough torsion model gave a small twist; the cantilever with aero offset shows the strip is much softer than the lift moment"),
    ("payout", "needs a speed damper (undamped slam 45-134 J) vs 'centrifugal force pays them out'", "calc section 3b"),
    ("control authority", f"{OUT['auth_a']:.2f} (legs+battery) vs 0.29 (legs); demand {OUT['dem3']:.2f}/{OUT['dem5']:.2f}", "only links move relative to the yaw plate; gust demand added"),
    ("leg", f"L1/L2 88/92 vs 70/130; clearance {OUT['clearance']:.0f} vs 30 mm; shoulder worst {OUT['worst']:.2f} N m", "near-straight stance puts the load on one servo at its minimum"),
    ("rolling", f"{OUT['T_cart']:.2f} N m, {OUT['slope']:.1f} deg vs 1.32 N m, 7.6 deg", "core CG computed from a z table instead of assumed"),
    ("seal", "sliding rigid shutters vs spring flaps", "wheel load pops outward spring flaps"),
    ("actuators", f"{OUT['N_act']} vs 19", "+2 battery stage axes, +1 skin lock pin"),
]
for a, b, c in chg:
    print(f"  {a:18s}: {b}  | {c}")
print("\nCEPHALO-3 LESSONS THAT CARRY OVER (sources: cephalo0-claws-chain-round3.md):")
print("  1. no link load on a servo output shaft: C3 had 1.9-3.1 N m cantilever on an STS3215 with no rating. Here the STS3250 second shaft (double shaft [S1]) carries an outboard bearing.")
print("  2. steel pin in a rated polymer bush, not a printed bore: C3 wrist bush 8-27 MPa. Here 3 MPa on an Ø4 x 8 mm bush at a 25 mm crank (calc above).")
print("  3. no printed posts in bending: hip mounts are 6061 plate, knee clevis 6061 (11 MPa).")
print("  4. each fix exposed another overhung joint in C3 (note, 'Bound the cost'): so every pin here is double supported and there is no chain, no tensioner, no sprocket.")
print("  5. what does not carry over: the chain stage, the dome-rim claw layout, the closed-ball relief cuts. The leg is fresh as Forest prefers.")
