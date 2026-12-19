"""C2 umbrella mast rotor + fresh five-bar legs + GroundBot pendulum core.
ROUGH estimate only. Every input carries a tag:
[repo] project notes, [looked-up] sweep value from the brief, [guessed] my guess, [calc] computed here.
rho 1.2, g 9.81 (brief).  Run:  python3 rough.py
"""
import math
import numpy as np

g, rho = 9.81, 1.2
R_BALL = 0.15

# ---------------------------------------------------------------- 1. MASS
base = 5.30                       # [repo, approx] closed-loop mass of today's robot
items = [  # (name, kg central, kg low, kg high, tag)
    ("remove 4 arm-blades incl. pocket servos", -1.500, -1.500, -1.500, "[repo body2 s.6: arms 1500 g]"),
    ("remove rotor bands/hubs (rotor groups 2741 g - arms 1500 g - 2 motors 730 g)", -0.511, -0.45, -0.55, "[calc from repo; assumes motors sit in the rotor groups, unverified]"),
    ("remove battery steering stage mechanism", -0.150, -0.150, -0.150, "[repo flight s.: 150 g]"),
    ("12 leg servos STS3250 at 75 g (mass not verified; STS3215 55-69 g)", 0.900, 0.80, 1.00, "[guessed]"),
    ("leg links 70/130 mm, clevises, outboard bearings, toes, 4 legs", 0.320, 0.24, 0.40, "[guessed]"),
    ("leg hip mounts in core frame", 0.080, 0.06, 0.12, "[guessed]"),
    ("4 two-segment folding blades, 70 g each (spar, fold hinge, torsion spring)", 0.280, 0.20, 0.36, "[guessed]"),
    ("2 hubs with pitch stops and 25-40 mm bearings", 0.120, 0.09, 0.16, "[guessed]"),
    ("telescoping mast, 100 mm stroke, lid cap on head", 0.150, 0.12, 0.20, "[guessed]"),
    ("mast lift actuator (servo + screw)", 0.050, 0.04, 0.07, "[guessed]"),
    ("cross stub axles + core frame for them", 0.150, 0.10, 0.20, "[guessed]"),
    ("2 shell bearings (small bore, < 40 mm)", 0.060, 0.04, 0.08, "[guessed]"),
    ("rolling gearmotor ~2 N m, ~60 rpm out (no part chosen)", 0.200, 0.15, 0.25, "[guessed]"),
    ("lean steering servo STS3215 + linkage", 0.100, 0.08, 0.12, "[guessed]"),
    ("index encoder / hall", 0.010, 0.01, 0.02, "[guessed]"),
    ("extra skin: outer rolling shell over a separate core frame", 0.350, 0.25, 0.50, "[guessed]"),
    ("4 door flaps + lid seal hinges and springs", 0.080, 0.06, 0.10, "[guessed]"),
]
M = base + sum(i[1] for i in items)
M_lo = base + sum(i[2] for i in items)
M_hi = base + sum(i[3] for i in items)
print("=== MASS ===")
for n, c, lo, hi, t in items:
    print(f"  {c:+.3f} kg  {n}  {t}")
print(f"M central {M:.2f} kg, range {M_lo:.2f}-{M_hi:.2f} kg [calc]")
mass_score = max(0, min(10, 10 * (6.0 - M) / 1.2))
print(f"Mass score {mass_score:.1f}")

# ---------------------------------------------------------------- 2. HOVER
R_rot = 0.40                       # [concept]
A = math.pi * (R_rot**2 - R_BALL**2)

def hover(Mk, FM, k):
    T = Mk * g
    Pid = T**1.5 / math.sqrt(2 * rho * A)
    Psh = k * Pid / FM
    Pbus = Psh / 0.83 + 30.0       # 0.83 drive eff [repo], 30 W fixed [repo ~29.1 W]
    return T, Pid, Psh, Pbus, 60 * 60 / Pbus   # 60 Wh usable [repo]

FMc, kc = 0.65, 1.14               # folding FM central [sweep], coax k [sweep]
T, Pid, Psh, Pbus, t_c = hover(M, FMc, kc)
t_worst = hover(M_hi, 0.55, 1.28)[4]
t_best = hover(M_lo, 0.65, 1.00)[4]
# rpm from blade loading: 2 blades per rotor, chord 50 mm [guessed], CT/sigma 0.10 (0.08-0.12) [guessed]
nb, chord = 2, 0.050
sigma = nb * chord / (math.pi * R_rot)
def rpm_for(ct_s, Mk):
    Ti = Mk * g / 2                # thrust split evenly per rotor (coax, rough)
    CT = ct_s * sigma
    OmR = math.sqrt(Ti / (CT * rho * math.pi * R_rot**2))
    return OmR / R_rot
Om = rpm_for(0.10, M)
rpm = Om * 60 / (2 * math.pi)
rpm_lo, rpm_hi = [rpm_for(c, M) * 60 / (2 * math.pi) for c in (0.12, 0.08)]
Q_rot = Psh / 2 / Om               # torque per rotor (equal split, rough)
print("\n=== HOVER ===")
print(f"A = pi*(0.40^2-0.15^2) = {A:.3f} m2; T = {T:.1f} N")
print(f"P_ideal {Pid:.0f} W, P_shaft = 1.14*P_ideal/0.65 = {Psh:.0f} W, P_bus = Psh/0.83+30 = {Pbus:.0f} W")
print(f"hover t central {t_c:.2f} min; range {t_worst:.2f} (M_hi, FM .55, k 1.28) - {t_best:.2f} (M_lo, FM .65, k 1.0) min [calc]")
print(f"sigma {sigma:.4f}; rpm central {rpm:.0f} (CT/s .10), range {rpm_lo:.0f}-{rpm_hi:.0f}; tip {Om*R_rot:.0f} m/s")
print(f"torque per rotor {Q_rot:.2f} N m; per-rotor shaft {Psh/2:.0f} W; bus current at 30 V {Pbus/30:.0f} A")
endur_score = 10 * min(t_c / 8, 1)

# ---------------------------------------------------------------- 3. THRUST MARGIN, CONTROL
Q_lim = 3.6                        # [repo] ESC/motor torque limit; keep today's drive class, 2x ~365 g motors [repo flight]
Q_max = 0.85 * Q_lim
TW = Q_max / Q_rot                 # fixed pitch: T ~ Q
m_leg_mov = 0.30                   # kg per leg that can swing [calc from items: (0.90+0.32)/4]
stroke = 0.045                     # m CG travel of one leg [guessed]
M_legs = 4 * m_leg_mov * g * stroke * math.cos(math.radians(45))  # legs at 45 deg to the axes
h_tilt, tilt = 0.15, math.radians(3)
M_tilt = T * h_tilt * math.sin(tilt)  # C6 optional, NOT counted in baseline
print("\n=== CONTROL ===")
print(f"TW = 0.85*3.6/{Q_rot:.2f} = {TW:.2f} [calc]")
print(f"M_ctrl legs-as-mass = 4*0.30*9.81*0.045*cos45 = {M_legs:.2f} N m; with optional C6 head tilt +{M_tilt:.2f} = {M_legs+M_tilt:.2f} N m")
yaw, landing = 1, 2
ctrl_score = min(10, 4 * min(M_legs / 0.44, 1) + 3 * min((TW - 1) / 0.5, 1) + yaw + landing)

# ---------------------------------------------------------------- 4. CENTRIFUGAL
m_blade, r_cg_blade = 0.070, 0.21  # [guessed]; root ~0.03 m to tip 0.40 m
m_outer, r_cg_outer = 0.030, 0.31  # outer fold segment [guessed]
F_root = m_blade * Om**2 * r_cg_blade
F_fold = m_outer * Om**2 * r_cg_outer
F_45 = 0.045 * Om**2 * r_cg_blade
print("\n=== CENTRIFUGAL ===")
print(f"blade root F = 0.070*{Om:.0f}^2*0.21 = {F_root:.0f} N; mid fold hinge {F_fold:.0f} N; sweep 45 g blade {F_45:.0f} N")
cf_score = max(0, min(10, 10 * (1 - F_root / 3000)))  # no PETG path assumed (metal pins), no spinning electronics

# ---------------------------------------------------------------- 5. LEGS (five-bar, coaxial motors)
L1, L2 = 0.070, 0.130
def fk_ik(P):
    """return motor angles (th_a, th_b) for foot P in the leg plane (x out, z up), elbows on opposite sides."""
    d = np.hypot(*P); phi = math.atan2(P[1], P[0])
    a = math.acos((L1**2 + d**2 - L2**2) / (2 * L1 * d))
    return np.array([phi + a, phi - a])
def torques(P, F):
    eps = 1e-6
    Jinv = np.zeros((2, 2))
    for j in range(2):
        dP = np.zeros(2); dP[j] = eps
        Jinv[:, j] = (fk_ik(P + dP) - fk_ik(P - dP)) / (2 * eps)
    J = np.linalg.inv(Jinv)        # dP/dth
    return J.T @ F                  # joint torque balancing foot force F
W = M * g
Fz = W / 3                          # 3 feet down [brief]
worst, nominal = 0, None
for r in np.linspace(0.080, 0.097, 5):         # radial reach in stride incl. hip-yaw swing [calc]
    for fx in (-0.3 * Fz, 0.0, 0.3 * Fz):
        tau = np.abs(torques(np.array([r, -0.12]), np.array([fx, Fz])))
        if r == 0.080 and fx == 0.0:
            nominal = tau.max()
        worst = max(worst, tau.max())
yaw_tau = 0.3 * Fz * 0.097
TM = 4.9 / worst                    # STS3250 stall [repo]
print("\n=== LEGS ===")
print(f"W = {W:.1f} N, W/3 = {Fz:.1f} N; foot at 80-97 mm out, 120 mm below hip")
print(f"five-bar motor torque nominal {nominal:.2f} N m, worst (friction 0.3) {worst:.2f} N m; hip yaw {yaw_tau:.2f} N m; TM = 4.9/{worst:.2f} = {TM:.2f}")

# crawl gait static stability: feet at radius 0.186 m, 45 deg azimuths, stride 0.11, duty 0.75, body shift <= s_max
r_foot, step, s_max = 0.186, 0.11, 0.025   # [calc hip r 0.106 + 0.08], [concept], [guessed]
base_xy = {n: r_foot * np.array([math.cos(math.radians(a)), math.sin(math.radians(a))])
           for n, a in (("RF", -45), ("LF", 45), ("LH", 135), ("RH", -135))}
phase0 = {"LH": 0.0, "LF": 0.25, "RH": 0.5, "RF": 0.75}
def foot(n, t):
    p = (t - phase0[n]) % 1.0
    x = base_xy[n].copy()
    if p < 0.25:   # swing: foot goes from -step/2 to +step/2
        x[0] += -step / 2 + step * p / 0.25
        return x, False
    x[0] += step / 2 - step * (p - 0.25) / 0.75
    return x, True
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
ssm_min = 1e9
ssm_noshift = 1e9
for t in np.linspace(0.02, 0.98, 97):
    st = [foot(n, t)[0] for n in base_xy if foot(n, t)[1]]
    if len(st) != 3: continue
    best = max(sdist(c, st) for c in grid)
    ssm_min = min(ssm_min, best)
    ssm_noshift = min(ssm_noshift, sdist(np.zeros(2), st))
ssm_mm = ssm_min * 1000
v_walk = step / 2.2
print(f"SSM mid-stride, body shift <= 25 mm: {ssm_mm:.1f} mm (no shift: {ssm_noshift*1000:.1f} mm); v = 0.11/2.2 = {v_walk:.3f} m/s")
walk_score = 0 if ssm_mm <= 0 else 3 * min(TM / 2, 1) + 3 * min(ssm_mm / 30, 1) + 2 * min(3 / 3, 1) + 2 * min(v_walk / 0.10, 1)

# ---------------------------------------------------------------- 6. ROLLING (pendulum core)
m_shell = 1.0                       # [concept, guessed]
m_core = M - m_shell
e_max = 0.035                       # core CG below the cross axle [guessed]
T_pend = m_core * g * e_max * 0.7
T_grip = 0.5 * g * 0.164 / 0.15
T_drive = min(T_pend, T_grip)
crr = 0.01
br = (T_drive - crr * M * g * R_BALL) / (M * g * R_BALL)
slope = math.degrees(math.asin(br)) if br > 0 else 0.0
out_rpm = 60                        # gearmotor output [guessed]
v_top = out_rpm * 2 * math.pi / 60 * R_BALL
steer = 0.7
track = 2 * math.pi * R_BALL * 0.10           # 100 mm wide band incl. lean [guessed]
lid = math.pi * 0.045**2                      # 90 mm lid on the rolling great circle [guessed]
doors_in_track = 2 * 0.5 * 0.060 * 0.120      # 2 doors half in the band [guessed]
f_seam = (lid + doors_in_track) / track
s = 1 - min(f_seam / 0.3, 1)
m_add = 0.15 + 0.06 + 0.20 + 0.10 + 0.01 + 0.35   # axle frame, bearings, gearmotor, lean, encoder, extra skin
hold = m_core * g * e_max                       # gearmotor must hold the pendulum at 90 deg
print("\n=== ROLLING ===")
print(f"m_core {m_core:.2f} kg, T_pend = m*g*0.035*0.7 = {T_pend:.2f} N m (grip cap {T_grip:.2f}); gearmotor must give {hold:.2f} N m at full swing")
print(f"slope_max {slope:.1f} deg; v_top {v_top:.2f} m/s; f_seam {f_seam:.3f}, s {s:.2f}; m_add {m_add:.2f} kg")
roll_score = 5 * min(slope / 10, 1) + 2 * min(v_top / 1.0, 1) + steer + s + (1 - min(m_add / 0.3, 1))

# ---------------------------------------------------------------- 7. ACTUATORS / RISK
acts = {"rotor motors": 2, "leg servos (4 x yaw + 2 five-bar)": 12, "mast lift": 1,
        "rolling gearmotor": 1, "lean steering servo": 1}
N_act = sum(acts.values())
N_pass = 3   # blades fling out (centrifugal), blades fold (spring), doors close (spring): none locked or sensed
N_slide = 1  # telescoping mast carries thrust
N_index = 1  # shell must index doors/lid to the core
N_cross = 0
risk = max(0, min(10, 10 - 0.3 * max(N_act - 10, 0) - N_pass - 1.5 * N_slide - N_index - 2 * N_cross))
print("\n=== ACTUATORS ===")
print(acts, "N_act", N_act, "N_pass", N_pass, "N_slide", N_slide, "N_index", N_index, "N_cross", N_cross)

# ---------------------------------------------------------------- 8. BUILD
build = 10 - 1 - 1 - 2 - 1   # CFRP blade spars, machined hub lugs/pins, passive 2-seg blades need a spin rig, no stock FC for leg-mass control
print("\n=== SCORES ===")
sc = {"Rolling": (roll_score, .18), "Walking": (walk_score, .18), "Endurance": (endur_score, .15),
      "Control": (ctrl_score, .12), "Transform risk": (risk, .12), "Centrifugal": (cf_score, .08),
      "Mass": (mass_score, .07), "Build": (build, .10)}
for k_, (v, w) in sc.items():
    print(f"  {k_:15s} {v:5.2f}  (w {w})")
print(f"  weighted total {sum(v*w for v, w in sc.values()):.2f} / 10")
