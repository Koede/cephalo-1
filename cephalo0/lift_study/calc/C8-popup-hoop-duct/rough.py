"""C8 BOLD: single folding-blade rotor inside a pop-up spring-steel hoop shroud held by the legs.
ROUGH estimate only. Tags: [repo] project notes, [looked-up] sweep value from the brief,
[guessed] my guess, [calc] computed here, [concept] from the concept card.
rho 1.2, g 9.81 (brief).  Run:  python3 rough.py

Layout I had to assume (my reading of the card, needed to make it consistent):
 - One rotor motor on a short fixed mast stub (D1 direct drive gives TW < 1 here, so D3 geared 4.5:1 is scored) at the core's top pole. 3 two-segment
   folding blades, R 0.38 m, chord 50 mm. No slip ring (motor windings are on the fixed mast).
 - GEOMETRY CONFLICT in the card: a single flat hoop cannot be both the blade guard (it must sit at
   the disc plane, ABOVE the ball, z about +0.18 m) and the landing ring (it must be the LOWEST point,
   BELOW the ball bottom at z -0.15 m). Fix carried in the mass here: a pop-up "laundry hamper":
   top hoop R 0.40 at the disc, bottom hoop R 0.40 at z -0.20 m as the landing ring, a 0.40 m fabric
   wall between, 4 radial fabric stator fins inside the wall. The feet clip to the bottom hoop.
 - Legs: hips at latitude -45 deg (r 0.106, z -0.106) [guessed, as C2]. Hip yaw + five-bar (3 DOF).
   The struts must reach the bottom hoop at (0.40, -0.20): 0.309 m. So links L1 0.10, L2 0.23 [guessed],
   flown with elbows apart (+-30 deg) and both proximal links on hard stops (a straight, coincident
   five-bar is a mechanism, not a strut).
 - Rolling: Option 1 as C2: core hangs on a cross axle inside a rotating outer skin; a gearmotor turns
   the skin; lean steering reuses the C1b pack slide (axial shift).
"""
import math
import numpy as np

g, rho = 9.81, 1.2
R_BALL = 0.15

# ---------------------------------------------------------------- 1. MASS
base = 5.30                       # [repo, approx] closed-loop mass of today's robot
hoop_strip = 7850 * 2 * math.pi * 0.40 * 0.008 * 0.0006   # 8 x 0.6 mm spring steel, one hoop [calc, size guessed]
items = [  # (name, kg central, kg low, kg high, tag)
    ("remove 4 arm-blades incl. pocket servos", -1.500, -1.500, -1.500, "[repo body2: arms 1500 g]"),
    ("remove rotor cap/band/hubs/locks (2741 - 1500 - 730 g)", -0.511, -0.45, -0.55, "[calc from repo; assumes motors sit in rotor groups, unverified]"),
    ("remove both direct-drive motors 2 x 365 g (D1 fails TW, see below)", -0.730, -0.730, -0.730, "[repo flight study]"),
    ("D3: geared body motor ~1.2 N m peak (NO PART CHOSEN), as C5", 0.220, 0.18, 0.28, "[guessed]"),
    ("D3: 4.5:1 HTD belt stage, pulleys, idler", 0.080, 0.06, 0.12, "[guessed]"),
    ("remove one ESC", -0.035, -0.035, -0.035, "[repo 35 g each]"),
    ("8 five-bar servos STS3250 at 75 g (mass not verified)", 0.600, 0.54, 0.66, "[guessed]"),
    ("4 hip-yaw servos STS3215 55-69 g", 0.248, 0.22, 0.276, "[looked-up, sweep]"),
    ("leg links 100/230 mm, clevises, hard stops, bearings, toes, hoop clips", 0.460, 0.36, 0.58, "[guessed]"),
    ("leg hip mounts in core frame", 0.080, 0.06, 0.12, "[guessed]"),
    ("3 two-segment blades 0.35 m, chord 50 mm, CFRP spar, mid hinge", 0.210, 0.15, 0.27, "[guessed, 70 g each as C5]"),
    ("hub: machined fold lugs, pitch stops, mast stub", 0.120, 0.09, 0.16, "[guessed]"),
    (f"2 spring-steel hoops ({hoop_strip*1000:.0f} g each) + 1.0 m2 fabric wall + fins + sleeves + ties", 2 * hoop_strip + 0.15, 0.25, 0.45, "[calc hoop + guessed fabric 50-60 g/m2]"),
    ("4 control flaps on struts + 4 micro servos (10 g + 10 g each)", 0.080, 0.06, 0.12, "[guessed]"),
    ("4 foot clip latches (release/regrip the hoop to refold)", 0.060, 0.04, 0.08, "[guessed]"),
    ("cross stub axles + core frame for them", 0.150, 0.10, 0.20, "[guessed, as C2]"),
    ("2 shell bearings (small bore, < 40 mm)", 0.060, 0.04, 0.08, "[guessed, as C2]"),
    ("rolling gearmotor ~2 N m, ~60 rpm out (no part chosen)", 0.200, 0.15, 0.25, "[guessed, as C2]"),
    ("extra skin: outer rolling shell over a separate core frame", 0.350, 0.25, 0.50, "[guessed, as C2]"),
    ("4 leg doors, rotor lid, 270 mm hoop slot door, hinges, springs", 0.120, 0.08, 0.16, "[guessed]"),
    ("index encoder / hall", 0.010, 0.01, 0.02, "[guessed]"),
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
R_rot = 0.38                       # [concept]
A = math.pi * (R_rot**2 - R_BALL**2)
def hover(Mk, FM, k):
    T = Mk * g
    Pid = T**1.5 / math.sqrt(2 * rho * A)      # open rotor: 20 mm tip gap kills the duct gain [concept]
    Psh = k * Pid / FM
    Pbus = Psh / 0.83 + 30.0                   # 0.83 drive eff, 30 W fixed [brief]
    return T, Pid, Psh, Pbus, 60 * 60 / Pbus   # 60 Wh usable [repo]
FMc, kc = 0.60, 1.0                # single + stator, system FM [sweep]; k 1.0 single rotor [brief]
T, Pid, Psh, Pbus, t_c = hover(M, FMc, kc)
t_worst = hover(M_hi, 0.50, 1.28)[4]   # FM 0.50 low end [guessed]
t_best = hover(M_lo, 0.65, 1.00)[4]    # FM 0.65 high end [guessed]
t_duct = 3600 / ((T**1.5 / math.sqrt(4 * rho * A)) / 0.60 / 0.83 + 30)   # IF the duct worked (not scored)
nb, chord = 3, 0.050               # [guessed]
sigma = nb * chord / (math.pi * R_rot)
def omega_for(ct_s, Mk):
    OmR = math.sqrt(Mk * g / (ct_s * sigma * rho * math.pi * R_rot**2))
    return OmR / R_rot
Om = omega_for(0.10, M)            # CT/sigma 0.10 (0.08-0.12) [guessed]
rpm = Om * 60 / (2 * math.pi)
rpm_lo, rpm_hi = [omega_for(c, M) * 60 / (2 * math.pi) for c in (0.12, 0.08)]
Q_rot = Psh / Om
print("\n=== HOVER ===")
print(f"A = pi*(0.38^2-0.15^2) = {A:.4f} m2; T = {T:.1f} N; disc loading {T/A:.1f} N/m2")
print(f"P_ideal = T^1.5/sqrt(2*rho*A) = {Pid:.0f} W; P_shaft = 1.0*P_ideal/0.60 = {Psh:.0f} W; P_bus = Psh/0.83+30 = {Pbus:.0f} W")
print(f"hover t central {t_c:.2f} min; range {t_worst:.2f} (M_hi, FM .50, k 1.28) - {t_best:.2f} (M_lo, FM .65, k 1.0) min [calc]")
print(f"(not scored) if the duct gave sigma_e 1.0: {t_duct:.2f} min")
print(f"sigma {sigma:.4f}; rpm {rpm:.0f} (CT/s .10), range {rpm_lo:.0f}-{rpm_hi:.0f}; tip {Om*R_rot:.0f} m/s; tip gap 20 mm = {0.02/R_rot*100:.1f} % R")
print(f"rotor torque Q = P_shaft/Omega = {Q_rot:.2f} N m; bus {Pbus/30:.0f} A at 30 V (8S loaded, guessed)")
endur_score = 10 * min(t_c / 8, 1)

# ---------------------------------------------------------------- 3. THRUST MARGIN, CONTROL
Q_lim = 3.6                        # [repo] D1: 365 g direct-drive motor/ESC peak (180 s rating 3.14 N m [repo])
TW_D1 = 0.85 * Q_lim / Q_rot
TW_cont = 0.85 * 3.14 / Q_rot
ratio, eta_belt, Q_mot_lim = 4.5, 0.95, 1.2   # D3 [guessed, same as C5; no motor chosen]
TW = 0.85 * Q_mot_lim * ratio * eta_belt / Q_rot
vi = math.sqrt(T / (2 * rho * A))
q_far = T / A                      # 0.5*rho*(2 vi)^2, momentum far wake (criterion recipe)
q_near = 0.5 * rho * (1.6 * vi)**2 # vanes 0.1-0.35 m below the disc, wall limits contraction [guessed 1.6 vi]
S_flap = 0.20 * 0.06               # control flap per strut, 200 x 60 mm [guessed]
S_axis = 2 * S_flap                # two opposite flaps per axis
lever = 0.17                       # CG (near ball centre) to flap centre, vertical [calc from layout z -0.17]
M_vane = q_far * S_axis * 0.8 * lever
M_vane_near = q_near * S_axis * 0.8 * lever
M_slide = 0.44 * g * 0.030         # C1b pack slide [repo 0.44 kg, +-30 mm] = 0.13 N m
r_v = 0.27                         # stator fin centre radius [guessed]
S_fins = (Q_rot / r_v) / (q_near * 0.8)   # fabric fin area needed to hold rotor torque at CL 0.8
print("\n=== CONTROL ===")
print(f"D1 direct drive: TW = 0.85*3.6/{Q_rot:.2f} = {TW_D1:.2f}; on 180 s rating {TW_cont:.2f} -> CANNOT HOVER at this mass")
print(f"D3 geared (scored): TW = 0.85*1.2*4.5*0.95/{Q_rot:.2f} = {TW:.2f}; motor {Q_rot/ratio/eta_belt:.2f} N m at {rpm*ratio:.0f} rpm")
print(f"belt loss not in brief formula: with it P_bus {Psh/0.83/0.95+30:.0f} W, t {3600/(Psh/0.83/0.95+30):.2f} min")
print(f"v_i {vi:.2f} m/s; q_far = T/A {q_far:.0f} Pa; q_near(1.6 v_i) {q_near:.0f} Pa")
print(f"M_ctrl flaps (criterion: q_far*{S_axis:.3f}*0.8*0.17) = {M_vane:.2f} N m; at q_near {M_vane_near:.2f}; + slide {M_slide:.2f} N m")
print(f"anti-torque: {Q_rot:.2f}/{r_v} = {Q_rot/r_v:.1f} N -> fixed fabric fins {S_fins:.2f} m2 total at CL 0.8, q_near")
yaw = 1                            # flaps deflect together for yaw [concept]
landing = 2                        # lands on the bottom hoop, R 0.40 m, cannot topple [concept, needs the 2-hoop fix]
M_ctrl = M_vane + M_slide
ctrl_score = min(10, 4 * min(M_ctrl / 0.44, 1) + 3 * min((TW - 1) / 0.5, 1) + yaw + landing)
side_area = 0.80 * 0.40
F_gust = 0.5 * rho * 5**2 * side_area * 1.0     # 5 m/s gust, Cd 1.0 [guessed]
print(f"side area of the hamper {side_area:.2f} m2: 5 m/s gust {F_gust:.1f} N at ~0.1 m from CG -> {F_gust*0.1:.2f} N m")

# ---------------------------------------------------------------- 4. CENTRIFUGAL
m_blade = 0.070; r_root = 0.03; L_b = R_rot - r_root
F_root = m_blade * Om**2 * (r_root + L_b / 2)
F_mid = 0.035 * Om**2 * (r_root + 0.75 * L_b)
print("\n=== CENTRIFUGAL ===")
print(f"blade {L_b:.2f} m from r 0.03; root F = 0.070*{Om:.0f}^2*{r_root+L_b/2:.3f} = {F_root:.0f} N; mid hinge 0.035 kg -> {F_mid:.0f} N")
cf_score = max(0, min(10, 10 * (1 - F_root / 3000)))  # metal lugs assumed; no spinning electronics (outrunner on fixed mast)

# ---------------------------------------------------------------- 5. LEGS (five-bar, coaxial motors)
L1, L2 = 0.100, 0.230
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
depth = 0.14                       # foot below hip; ball bottom then 0.14+0.106-0.15 = 96 mm above floor [calc]
worst = 0; nominal = None
for r in np.linspace(0.080, 0.097, 5):
    for fx in (-0.3 * Fz, 0.0, 0.3 * Fz):
        tau = np.abs(torques(np.array([r, -depth]), np.array([fx, Fz])))
        if r == 0.080 and fx == 0.0: nominal = tau.max()
        worst = max(worst, tau.max())
yaw_tau = 0.3 * Fz * 0.097
TM = 4.9 / worst                    # STS3250 stall [repo]
# flight / landing: strut hip -> foot on bottom hoop
strut = math.hypot(0.40 - 0.106, -0.20 + 0.106)
ang = math.atan2(0.094, 0.294)
F_land = M * g / 4 * 2.0            # 2 g touch-down on the ring, 4 feet [guessed]
M_hip_land = F_land * math.cos(ang) * strut
print("\n=== LEGS ===")
print(f"W {W:.1f} N, W/3 {Fz:.1f} N; links 100/230; five-bar nominal {nominal:.2f}, worst {worst:.2f} N m; TM = 4.9/{worst:.2f} = {TM:.2f}")
print(f"hip yaw walking {yaw_tau:.2f} N m (STS3215 2.94 -> TM {2.94/yaw_tau:.1f})")
print(f"strut {strut:.3f} m at {math.degrees(ang):.0f} deg down; 2 g ring landing {F_land:.1f} N/foot -> {M_hip_land:.1f} N m at the hip: hard stops must carry it (servo 4.9)")
r_foot, step, s_max = 0.106 + 0.08, 0.11, 0.025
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
print(f"SSM mid-stride, body shift <= 25 mm: {ssm_mm:.1f} mm (no shift {ssm_noshift*1000:.1f} mm); v = 0.11/2.2 = {v_walk:.3f} m/s")
walk_score = 0 if ssm_mm <= 0 else 3 * min(TM / 2, 1) + 3 * min(ssm_mm / 30, 1) + 2 + 2 * min(v_walk / 0.10, 1)

# ---------------------------------------------------------------- 6. ROLLING (pendulum core, as C2)
m_shell = 1.0                       # [guessed, as C2]
m_core = M - m_shell
e_max = 0.030                       # core CG below the axle; less than C2's 35 mm since the coil sits on the centre plane [guessed]
T_pend = m_core * g * e_max * 0.7
T_grip = 0.5 * g * 0.164 / 0.15
T_drive = min(T_pend, T_grip)   # rolling gearmotor separate from the rotor drive
crr = 0.01
br = (T_drive - crr * M * g * R_BALL) / (M * g * R_BALL)
slope = math.degrees(math.asin(br)) if br > 0 else 0.0
v_top = 60 * 2 * math.pi / 60 * R_BALL          # gearmotor 60 rpm out [guessed]
steer = 0.7                                     # lean by axial pack shift
track = 2 * math.pi * R_BALL * 0.10             # 100 mm rolling band [guessed]
lid = math.pi * 0.045**2                        # 90 mm rotor lid on the great circle [guessed]
doors = 2 * 0.5 * 0.060 * 0.120                 # 2 leg doors half in the band [guessed, as C2]
slot = 0.270 * 0.020                            # hoop exit slot along the rolling great circle [guessed]
f_seam = (lid + doors + slot) / track
s = 1 - min(f_seam / 0.3, 1)
m_add = 0.15 + 0.06 + 0.20 + 0.01 + 0.35        # axle frame, bearings, gearmotor, encoder, extra skin
print("\n=== ROLLING ===")
print(f"m_core {m_core:.2f} kg; T_pend = {m_core:.2f}*9.81*0.030*0.7 = {T_pend:.2f} N m (grip cap {T_grip:.2f}); hold torque {m_core*g*e_max:.2f} N m")
print(f"slope_max {slope:.1f} deg; v_top {v_top:.2f} m/s; f_seam {f_seam:.3f}, s {s:.2f}; m_add {m_add:.2f} kg")
roll_score = 5 * min(slope / 10, 1) + 2 * min(v_top / 1.0, 1) + steer + s + (1 - min(m_add / 0.3, 1))

# ---------------------------------------------------------------- 7. ACTUATORS / RISK
acts = {"rotor motor": 1, "leg servos (4 yaw + 8 five-bar)": 12, "control flap servos": 4,
        "pack slide (C1b, also lean steer)": 2, "rolling gearmotor": 1, "foot clip latches": 4}
N_act = sum(acts.values())
N_pass = 3   # hoops spring open (shape and tip gap not sensed); blades fling out (CF, unlocked); doors spring shut
N_slide = 1  # pack slide carries the pack in flight
N_index = 1  # skin must index lid/doors/slot to the core
N_cross = 1  # refold: two of the four hoop clip points must swap sides (90 -> 270 deg), so legs cross
risk = max(0, min(10, 10 - 0.3 * max(N_act - 10, 0) - N_pass - 1.5 * N_slide - N_index - 2 * N_cross))
print("\n=== ACTUATORS ===")
print(acts, "N_act", N_act, "N_pass", N_pass, "N_slide", N_slide, "N_index", N_index, "N_cross", N_cross)
coil = 2 * 0.40 / 3
print(f"twist-fold coil diameter ~D/3 = {coil*1000:.0f} mm vs ball 300 mm (inner ~280 mm) [calc]")

# ---------------------------------------------------------------- 8. BUILD
build = max(0, 10 - 1 - 1 - 1 - 2 - 2 - 2)
# spring-steel hoops; CFRP spars; machined hub lugs; pop-up hoop needs a rig; passive 2-seg blades
# need a spin rig; fabric-fin stator anti-torque needs a thrust-stand rig. Firmware: ArduPilot
# SingleCopter frame believed to exist (UNVERIFIED, docs not reachable) -> no deduction.
print("\n=== SCORES ===")
sc = {"Rolling": (roll_score, .18), "Walking": (walk_score, .18), "Endurance": (endur_score, .15),
      "Control": (ctrl_score, .12), "Transform risk": (risk, .12), "Centrifugal": (cf_score, .08),
      "Mass": (mass_score, .07), "Build": (build, .10)}
for k_, (v, w) in sc.items():
    print(f"  {k_:15s} {v:5.2f}  (w {w})")
print(f"  weighted total {sum(v*w for v, w in sc.values()):.2f} / 10")
