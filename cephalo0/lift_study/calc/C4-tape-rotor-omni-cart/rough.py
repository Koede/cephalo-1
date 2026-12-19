"""C4 BOLD: big slow rolled-strip (tape) coax rotor on a rising mast + free outer skin on an inner omni-cart
+ fresh 4-leg hip-yaw/five-bar legs (3 DOF each, STS3250).
ROUGH estimate only. Tags: [repo] project notes, [looked-up] sweep value from the brief, [guessed] my guess,
[concept] value given in the concept text, [calc] computed here. rho 1.2, g 9.81 (brief).  Run: python3 rough.py
"""
import math
import numpy as np

g, rho = 9.81, 1.2
R_BALL = 0.15
R_IN = 0.145                      # skin inner liner radius, 5 mm wall+liner [guessed]

# ---------------------------------------------------------------- 1. MASS
base = 5.30                       # [repo, approx] closed-loop mass of today's robot
items = [  # (name, kg central, kg low, kg high, tag)
    ("remove 4 arm-blades incl. pocket servos", -1.500, -1.500, -1.500, "[repo body2 s.6: arms 1500 g]"),
    ("remove rotor caps/bands/hub hardware (rotor groups 2741 - arms 1500 - motors 730 g)", -0.511, -0.45, -0.55,
     "[calc from repo body2 s.6; assumes the 2 x 365 g motors sit in the rotor groups, unverified]"),
    ("remove battery steering stage", -0.150, -0.150, -0.150, "[repo flight: 150 g]"),
    ("remove 2 rotor boards (30 g each) and slip rings (P1: none)", -0.090, -0.07, -0.11, "[repo body2: board 30 g; ring 15 g each guessed]"),
    ("remove fixed upper shell (cap above polar 63.8 deg, 0.079 m2 x 2 mm PETG)", -0.200, -0.15, -0.25, "[calc, 2 mm wall guessed]"),
    # rolling + skin
    ("free outer skin, 300 mm, smooth inner liner", 0.700, 0.60, 0.80, "[concept, guessed]"),
    ("top flap (D85) + 4 leg doors (60x120) with springs", 0.080, 0.06, 0.10, "[guessed]"),
    ("core frame / cart chassis carrying everything", 0.200, 0.15, 0.30, "[guessed]"),
    ("3 omni-wheels D50", 0.090, 0.075, 0.12, "[guessed]"),
    ("3 wheel gearmotors, ~0.3 N m cont., ~400 rpm out (no part chosen)", 0.270, 0.21, 0.33, "[guessed]"),
    ("3 small DC motor drivers", 0.030, 0.02, 0.04, "[guessed]"),
    ("spring-loaded top preload caster", 0.050, 0.04, 0.07, "[guessed]"),
    ("skin-orientation sensing (magnets in skin + hall array on core)", 0.020, 0.01, 0.03, "[guessed]"),
    # legs
    ("12 leg servos STS3250 at 75 g (mass not verified; STS3215 55-69 g)", 0.900, 0.80, 1.00, "[guessed]"),
    ("leg links 70/130 mm, clevises, outboard bearings, feet, 4 legs", 0.320, 0.24, 0.40, "[guessed]"),
    ("hip mounts in core frame", 0.080, 0.06, 0.12, "[guessed]"),
    ("harness for 12 servos + 3 wheel motors", 0.050, 0.03, 0.07, "[guessed]"),
    # lift
    ("4 strips spring steel 0.25 x 35 x 590 mm (40 g each)", 0.162, 0.15, 0.17, "[calc 7850*0.035*0.00025*0.59]"),
    ("4 strip tip bodies 10 g + 4 steel root lugs 8 g", 0.072, 0.05, 0.10, "[guessed]"),
    ("2 drums (r 25 mm) with constant-force rewind spring + pawl", 0.120, 0.09, 0.16, "[guessed]"),
    ("2 hubs with root-lug seats, slits, bearings", 0.120, 0.09, 0.16, "[guessed]"),
    ("telescoping mast sleeve, 100 mm stroke, lock", 0.120, 0.10, 0.16, "[guessed]"),
    ("mast lift servo + screw", 0.050, 0.04, 0.07, "[guessed]"),
    ("drum-release servo + push rod through hollow mast", 0.040, 0.03, 0.05, "[guessed]"),
]
M = base + sum(i[1] for i in items)
M_lo = base + sum(i[2] for i in items)
M_hi = base + sum(i[3] for i in items)
print("=== MASS ===")
for n, c, lo, hi, t in items:
    print(f"  {c:+.3f} kg  {n}  {t}")
print(f"M central {M:.2f} kg, range {M_lo:.2f}-{M_hi:.2f} kg [calc]")
mass_score = max(0, min(10, 10 * (6.0 - M) / 1.2))

# ---------------------------------------------------------------- 2. HOVER
R_rot = 0.65                      # [concept 0.6-0.7]
def area(R): return math.pi * (R**2 - R_BALL**2)
A = area(R_rot)
def hover(Mk, FM, k, Rr=R_rot):
    T = Mk * g
    Pid = T**1.5 / math.sqrt(2 * rho * area(Rr))
    Psh = k * Pid / FM
    Pbus = Psh / 0.83 + 30.0       # 0.83 drive eff, 30 W fixed [brief/repo]
    return T, Pid, Psh, Pbus, 60 * 60 / Pbus   # 60 Wh usable [repo]
FMc, kc = 0.62, 1.14               # slowed rolled FM central [sweep], coax k [sweep]
T, Pid, Psh, Pbus, t_c = hover(M, FMc, kc)
t_worst = hover(M_hi, 0.55, 1.28, 0.60)[4]   # FM range 0.55-0.65 [guessed around sweep 0.62]
t_best = hover(M_lo, 0.65, 1.00, 0.70)[4]
t_R60, t_R70 = hover(M, FMc, kc, 0.60)[4], hover(M, FMc, kc, 0.70)[4]
nb, chord = 2, 0.035               # per rotor [concept]
sigma = nb * chord / (math.pi * R_rot)
def omega_for(ct_s, Mk):
    Ti = Mk * g / 2                # equal thrust split per rotor (rough)
    return math.sqrt(Ti / (ct_s * sigma * rho * math.pi * R_rot**2)) / R_rot
Om = omega_for(0.10, M)            # CT/sigma 0.10 (0.08-0.12) [guessed]
rpm = Om * 60 / (2 * math.pi)
rpm_lo, rpm_hi = [omega_for(c, M) * 60 / (2 * math.pi) for c in (0.12, 0.08)]
Q_rot = Psh / 2 / Om
print("\n=== HOVER ===")
print(f"A = pi*(0.65^2-0.15^2) = {A:.3f} m2; T = {T:.1f} N")
print(f"P_ideal = T^1.5/sqrt(2 rho A) = {Pid:.0f} W; P_shaft = 1.14*P_ideal/0.62 = {Psh:.0f} W; P_bus = Psh/0.83+30 = {Pbus:.0f} W")
print(f"hover central {t_c:.2f} min; R 0.60 / 0.70: {t_R60:.2f} / {t_R70:.2f} min; "
      f"range {t_worst:.2f} (M_hi, R .60, FM .55, k 1.28) - {t_best:.2f} (M_lo, R .70, FM .65, k 1.0) min [calc]")
print(f"sigma {sigma:.4f}; rpm {rpm:.0f} (CT/s .10), range {rpm_lo:.0f}-{rpm_hi:.0f}; tip {Om*R_rot:.0f} m/s; "
      f"Q per rotor {Q_rot:.2f} N m; bus current at 29.6 V {Pbus/29.6:.0f} A")
endur_score = 10 * min(t_c / 8, 1)

# ---------------------------------------------------------------- 3. THRUST MARGIN, CONTROL
Q_lim = 3.6                        # [repo] ESC torque limit; keep the RO80-class motors (rated 1.3 N m cont. [repo review, web])
TW = 0.85 * Q_lim / Q_rot
m_leg_mov = 2 * 0.075 + 0.08       # two five-bar servos + links per leg [calc from items]
stroke = 0.045                     # CG travel of one leg [guessed, as C2]
M_legs = 4 * m_leg_mov * g * stroke * math.cos(math.radians(45))
M_tilt = T * 0.15 * math.sin(math.radians(3))   # optional C6, not counted
print("\n=== CONTROL ===")
print(f"TW = 0.85*3.6/{Q_rot:.2f} = {TW:.2f}; worst-case Q (M_hi,R .6,FM .55,k1.28) "
      f"{hover(M_hi,0.55,1.28,0.60)[2]/2/omega_for(0.10,M_hi):.2f} N m [calc]")
print(f"M_ctrl legs-as-mass = 4*{m_leg_mov:.2f}*9.81*0.045*cos45 = {M_legs:.2f} N m (optional head tilt 3 deg +{M_tilt:.2f})")
print(f"CG shift available = {M_legs/(M*g)*1000:.1f} mm")
yaw, landing = 1, 2
ctrl_score = min(10, 4 * min(M_legs / 0.44, 1) + 3 * min(max(TW - 1, 0) / 0.5, 1) + yaw + landing)

# ---------------------------------------------------------------- 4. CENTRIFUGAL + strip checks
r0, L = 0.06, R_rot - 0.06         # strip root at the mast-head slit [guessed]
m_strip, m_tip = 0.0405, 0.010
F_strip = m_strip * Om**2 * (r0 + L / 2)
F_tip = m_tip * Om**2 * R_rot
F_cf = F_strip + F_tip
sig_strip = F_cf / (0.035 * 0.00025)
r_drum = 0.025
drum_Q = 2 * F_cf * r_drum         # if the root lug does NOT seat and the pawl carries it
eps_roll = 0.00025 / (2 * r_drum)  # bending strain when rolled
# coning: lift per blade at ~0.7R arm vs centrifugal flap stiffness about the root
T_b = T / 4
I_flap = m_strip * L**2 / 3 + m_tip * L**2
beta = T_b * (0.7 * R_rot - r0) / (Om**2 * I_flap)
# torsion: propeller moment on a flat strip at 16 deg vs GJ + trapeze stiffness
th = math.radians(16)
q_prop = Om**2 * (m_strip / L) * chord**2 / 12 * math.sin(th) * math.cos(th)
GJ = 79e9 * chord * 0.00025**3 / 3
K_trap = F_cf * chord**2 / 12
twist = q_prop * L**2 / (2 * (GJ + K_trap))
print("\n=== CENTRIFUGAL / STRIP ===")
print(f"F_cf root = 0.0405*{Om:.0f}^2*{r0+L/2:.3f} + 0.010*{Om:.0f}^2*0.65 = {F_strip:.0f} + {F_tip:.0f} = {F_cf:.0f} N")
print(f"strip stress {sig_strip/1e6:.0f} MPa; rolled bending strain {eps_roll*100:.2f} % (spring steel ~0.7 % allowable [guessed]); "
      f"drum torque if pawl carries both strips {drum_Q:.1f} N m")
print(f"coning {math.degrees(beta):.1f} deg, tip rise {L*beta*1000:.0f} mm; propeller-moment twist ~{math.degrees(twist):.1f} deg "
      f"(GJ {GJ:.4f}, trapeze {K_trap:.4f} N m2) [calc, crude]")
cf_score = max(0, min(10, 10 * (1 - F_cf / 3000)))   # steel lug into metal seat, no spinning electronics

# ---------------------------------------------------------------- 5. LEGS (hip yaw + five-bar, as C2)
L1, L2 = 0.070, 0.130
def ik(P):
    d = np.hypot(*P); phi = math.atan2(P[1], P[0])
    a = math.acos((L1**2 + d**2 - L2**2) / (2 * L1 * d))
    return np.array([phi + a, phi - a])
def torques(P, F):
    eps = 1e-6; Jinv = np.zeros((2, 2))
    for j in range(2):
        dP = np.zeros(2); dP[j] = eps
        Jinv[:, j] = (ik(P + dP) - ik(P - dP)) / (2 * eps)
    return np.linalg.inv(Jinv).T @ F
W = M * g; Fz = W / 3
worst, nominal = 0, None
for r in np.linspace(0.080, 0.097, 5):
    for fx in (-0.3 * Fz, 0.0, 0.3 * Fz):
        tau = np.abs(torques(np.array([r, -0.12]), np.array([fx, Fz])))
        if r == 0.080 and fx == 0.0: nominal = tau.max()
        worst = max(worst, tau.max())
yaw_tau = 0.3 * Fz * 0.097
TM = 4.9 / worst
print("\n=== LEGS ===")
print(f"W {W:.1f} N, W/3 {Fz:.1f} N; five-bar nominal {nominal:.2f}, worst {worst:.2f} N m; yaw {yaw_tau:.2f} N m; TM = 4.9/{worst:.2f} = {TM:.2f}")
r_foot, step, s_max = 0.186, 0.11, 0.025
base_xy = {n: r_foot * np.array([math.cos(math.radians(a)), math.sin(math.radians(a))])
           for n, a in (("RF", -45), ("LF", 45), ("LH", 135), ("RH", -135))}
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
grid = [np.array([x, y]) for x in np.linspace(-s_max, s_max, 21) for y in np.linspace(-s_max, s_max, 21)
        if math.hypot(x, y) <= s_max + 1e-9]
ssm_min = ssm_noshift = 1e9
for t in np.linspace(0.02, 0.98, 97):
    st = [foot(n, t)[0] for n in base_xy if foot(n, t)[1]]
    if len(st) != 3: continue
    ssm_min = min(ssm_min, max(sdist(c, st) for c in grid))
    ssm_noshift = min(ssm_noshift, sdist(np.zeros(2), st))
ssm_mm = ssm_min * 1000; v_walk = step / 2.2
yaw_needed = math.degrees(math.atan((step / 2) / r_foot))
print(f"SSM (shift <= 25 mm) {ssm_mm:.1f} mm, no shift {ssm_noshift*1000:.1f} mm; v {v_walk:.3f} m/s; hip yaw +-{yaw_needed:.0f} deg; "
      f"ball clearance = 0.12 + 0.06 hip depth - 0.15 = {(0.12+0.06-0.15)*1000:.0f} mm [guessed hip z -60 mm]")
walk_score = 0 if ssm_mm <= 0 else 3 * min(TM / 2, 1) + 3 * min(ssm_mm / 30, 1) + 2 + 2 * min(v_walk / 0.10, 1)

# ---------------------------------------------------------------- 6. ROLLING (omni-cart in free skin)
m_skin = 0.78                      # skin + doors [items]
m_core = M - m_skin
d_cg = 0.040                       # core CG below ball centre (0.03-0.055) [guessed]
mu = 0.5
phi_grip = math.degrees(math.atan(mu * R_IN / d_cg))   # wheel/liner grip limit on the core swing
phi_max = min(60.0, phi_grip)      # 60 deg packaging cap [guessed]
e_max = d_cg * math.sin(math.radians(phi_max))
T_cart = m_core * g * e_max * 0.7
T_grip = mu * g * 0.164 / R_BALL
r_w, Qw_cont, n_w = 0.025, 0.30, 400   # wheel radius, motor cont. torque, out rpm [guessed]
T_motor = 0.85 * Qw_cont / r_w * 1.73 * R_IN   # 1.73 = sum of |sin| for 3 wheels at 120 deg [calc]
T_drive = min(T_cart, T_grip, T_motor)
crr = 0.01
br = (T_drive - crr * M * g * R_BALL) / (M * g * R_BALL)
slope = math.degrees(math.asin(br)) if br > 0 else 0.0
v_wheel = n_w * 2 * math.pi / 60 * r_w
omega_skin = v_wheel * 0.7 / R_IN  # 0.7 kinematic factor, wheels 45 deg on sphere [guessed]
v_top = omega_skin * R_BALL
steer = 1.0
door_area = math.pi * 0.0425**2 + 4 * 0.060 * 0.120
f_seam = door_area / (4 * math.pi * R_BALL**2)   # whole skin is the rolling track (omnidirectional)
s = 1 - min(f_seam / 0.3, 1)
m_add = 0.09 + 0.27 + 0.03 + 0.05 + 0.02
d_lo, d_hi = 0.03, 0.055
sl = []
for d in (d_lo, d_hi):
    Tt = m_core * g * d * math.sin(math.radians(min(60, math.degrees(math.atan(mu * R_IN / d))))) * 0.7
    sl.append(math.degrees(math.asin(max((Tt - crr*M*g*R_BALL) / (M*g*R_BALL), 0))))
print("\n=== ROLLING ===")
print(f"m_core {m_core:.2f} kg, d {d_cg*1000:.0f} mm, grip swing limit {phi_grip:.0f} deg, phi_max {phi_max:.0f}, e_max {e_max*1000:.1f} mm")
print(f"T_cart = {m_core:.2f}*9.81*{e_max:.4f}*0.7 = {T_cart:.2f} N m; caps grip {T_grip:.2f}, motors {T_motor:.2f}; T_drive {T_drive:.2f}")
print(f"slope_max {slope:.1f} deg (d 30/55 mm: {sl[0]:.1f}/{sl[1]:.1f}); v_top {v_top:.2f} m/s; f_seam {f_seam:.3f}, s {s:.2f}; m_add {m_add:.2f} kg")
print(f"wheel force at T_drive {T_drive/R_IN/1.73:.1f} N, wheel torque {T_drive/R_IN/1.73*r_w:.3f} N m")
roll_score = 5 * min(slope / 10, 1) + 2 * min(v_top / 1.0, 1) + steer + s + (1 - min(m_add / 0.3, 1))

# ---------------------------------------------------------------- 7. ACTUATORS / RISK
acts = {"rotor motors": 2, "leg servos (4 x yaw + 2 five-bar)": 12, "omni-wheel motors": 3,
        "mast lift": 1, "drum release": 1}
N_act = sum(acts.values())
N_pass = 3   # strip payout + root-lug seating (centrifugal), strip rewind (spring), doors close (spring): none sensed
N_slide = 1  # telescoping mast carries thrust
N_index = 1  # skin top hole and 4 doors must line up with the core
N_cross = 0
risk = max(0, min(10, 10 - 0.3 * max(N_act - 10, 0) - N_pass - 1.5 * N_slide - N_index - 2 * N_cross))
print("\n=== ACTUATORS ===")
print(acts, "N_act", N_act, "N_pass", N_pass, "N_slide", N_slide, "N_index", N_index, "N_cross", N_cross)

# ---------------------------------------------------------------- 8. BUILD
build = 10 - 1 - 1 - 2 - 1   # spring-steel/CFRP strips, machined root lugs/seats + pawls, rolled-blade spin rig, no stock FC for leg-mass control
print("\n=== SCORES ===")
sc = {"Rolling": (roll_score, .18), "Walking": (walk_score, .18), "Endurance": (endur_score, .15),
      "Control": (ctrl_score, .12), "Transform risk": (risk, .12), "Centrifugal": (cf_score, .08),
      "Mass": (mass_score, .07), "Build": (build, .10)}
for k_, (v, w) in sc.items():
    print(f"  {k_:15s} {v:5.2f}  (w {w})")
print(f"  weighted total {sum(v*w for v, w in sc.values()):.2f} / 10")
