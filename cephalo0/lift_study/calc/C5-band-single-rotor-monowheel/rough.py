"""C5 single 3-blade rotor on a spinning dome+equator band (band = rolling tyre); legs + vanes = stator.
ROUGH estimate only. Tags: [repo] project notes, [looked-up] sweep value from the brief,
[guessed] my guess, [calc] computed here, [concept] from the concept card.
rho 1.2, g 9.81 (brief).  Run:  python3 rough.py
Layout assumed here (my reading of the card, needed to make it consistent):
 - The rotor is the upper dome from lat -20 deg to the pole plus the band (lat -20..+20). It sits on a
   small pole bearing pair on a stator column, plus a ring of guide rollers at the lat -20 seam.
   The blades stow in grooves on that same rotating dome, so no indexing to the stator is needed.
 - The stator is the lower cap (lat < -20 deg) with the 4 leg doors, the pack, avionics, legs, vanes.
 - One geared body motor drives the rotor shaft by a 4.5:1 belt (D3). No slip ring.
"""
import math
import numpy as np

g, rho = 9.81, 1.2
R_BALL = 0.15

# ---------------------------------------------------------------- 1. MASS
base = 5.30                       # [repo, approx] closed-loop mass of today's robot
items = [  # (name, kg central, kg low, kg high, tag)
    ("remove 4 arm-blades incl. pocket servos", -1.500, -1.500, -1.500, "[repo body2: arms 1500 g]"),
    ("remove rotor cap/band/hubs/locks (2741 - 1500 - 730 g)", -0.511, -0.45, -0.55, "[calc from repo; assumes motors sit in rotor groups, unverified]"),
    ("remove both direct-drive motors 2 x 365 g", -0.730, -0.730, -0.730, "[repo flight study]"),
    ("remove one ESC", -0.035, -0.035, -0.035, "[repo 35 g each]"),
    ("stator skin smaller (lower cap only below lat -20)", -0.050, -0.02, -0.08, "[guessed]"),
    ("geared body motor, ~1.2 N m peak, ~7700 rpm (NO PART CHOSEN)", 0.220, 0.18, 0.28, "[guessed]"),
    ("4.5:1 HTD belt stage, pulleys, idler", 0.080, 0.06, 0.12, "[guessed]"),
    ("rotor shaft + pole bearing pair (small bore) + housing", 0.100, 0.08, 0.14, "[guessed]"),
    ("rotating dome+band shell 0.19 m2 at ~1.8 kg/m2 + band hoop + tread", 0.450, 0.35, 0.55, "[guessed]"),
    ("guide-roller ring at the rotor/stator seam (6 x 608 on printed race)", 0.100, 0.07, 0.14, "[guessed]"),
    ("3 two-segment blades 0.31 m, chord 50 mm, CFRP spar, mid hinge", 0.210, 0.15, 0.27, "[guessed, 70 g each]"),
    ("3 machined root lugs, springs, magnetic stow detents, CF hoop", 0.070, 0.05, 0.10, "[guessed]"),
    ("8 five-bar servos STS3250 at 75 g (mass not verified)", 0.600, 0.54, 0.66, "[guessed]"),
    ("4 hip-yaw servos STS3215 55-69 g", 0.248, 0.22, 0.276, "[looked-up, sweep]"),
    ("leg links 70/130 mm, clevises, hip yaw bearings (carry vane load), toes", 0.360, 0.28, 0.44, "[guessed]"),
    ("leg hip mounts in stator frame", 0.080, 0.06, 0.12, "[guessed]"),
    ("4 fold-out vane panels, 0.24 m2 total at ~0.6 kg/m2 + fold hinges", 0.170, 0.12, 0.26, "[guessed]"),
    ("third (axial) pack-slide axis for lean steering: servo + rail", 0.090, 0.07, 0.11, "[guessed]"),
    ("hall sensor for blade state + motor encoder for low-speed rolling", 0.020, 0.01, 0.03, "[guessed]"),
    ("4 door flaps, hinges, close springs", 0.080, 0.06, 0.10, "[guessed]"),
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
R_rot = 0.45                       # [concept]
A = math.pi * (R_rot**2 - R_BALL**2)
def hover(Mk, FM, k):
    T = Mk * g
    Pid = T**1.5 / math.sqrt(2 * rho * A)
    Psh = k * Pid / FM
    Pbus = Psh / 0.83 + 30.0       # 0.83 drive eff [repo], 30 W fixed [repo ~29.1 W]
    return T, Pid, Psh, Pbus, 60 * 60 / Pbus   # 60 Wh usable [repo]
FMc, kc = 0.60, 1.0                # single + stator, system FM [sweep]; k 1.0 single rotor [brief]
T, Pid, Psh, Pbus, t_c = hover(M, FMc, kc)
t_worst = hover(M_hi, 0.50, 1.28)[4]   # FM 0.50 low end [guessed]
t_best = hover(M_lo, 0.65, 1.00)[4]    # FM 0.65 high end [guessed]
nb, chord = 3, 0.050               # [concept]
sigma = nb * chord / (math.pi * R_rot)
def omega_for(ct_s, Mk):
    OmR = math.sqrt(Mk * g / (ct_s * sigma * rho * math.pi * R_rot**2))
    return OmR / R_rot
Om = omega_for(0.10, M)            # CT/sigma 0.10 (0.08-0.12) [guessed]
rpm = Om * 60 / (2 * math.pi)
rpm_lo, rpm_hi = [omega_for(c, M) * 60 / (2 * math.pi) for c in (0.12, 0.08)]
Q_rot = Psh / Om
ratio, eta_belt = 4.5, 0.95        # [guessed]
Q_mot = Q_rot / ratio / eta_belt
print("\n=== HOVER ===")
print(f"A = pi*(0.45^2-0.15^2) = {A:.4f} m2; T = {T:.1f} N; disc loading {T/A:.1f} N/m2")
print(f"P_ideal = T^1.5/sqrt(2*rho*A) = {Pid:.0f} W; P_shaft = 1.0*P_ideal/0.60 = {Psh:.0f} W; P_bus = Psh/0.83+30 = {Pbus:.0f} W")
print(f"hover t central {t_c:.2f} min; range {t_worst:.2f} (M_hi, FM .50, k 1.28) - {t_best:.2f} (M_lo, FM .65, k 1.0) min [calc]")
print(f"sigma {sigma:.4f}; rpm {rpm:.0f} (CT/s .10), range {rpm_lo:.0f}-{rpm_hi:.0f}; tip {Om*R_rot:.0f} m/s")
print(f"rotor torque {Q_rot:.2f} N m; motor torque {Q_mot:.2f} N m at {rpm*ratio:.0f} rpm; bus {Pbus/30:.0f} A at 30 V")
print(f"note: belt loss 5% not in the brief formula; with it P_bus {Psh/0.83/0.95+30:.0f} W, t {3600/(Psh/0.83/0.95+30):.2f} min")
endur_score = 10 * min(t_c / 8, 1)

# ---------------------------------------------------------------- 3. THRUST MARGIN, CONTROL
Q_mot_lim = 1.2                    # [guessed] design target motor peak torque, NO PART CHOSEN
Q_lim_rotor = Q_mot_lim * ratio * eta_belt
TW = 0.85 * Q_lim_rotor / Q_rot
vi = math.sqrt(T / (2 * rho * A))
q_far = 0.5 * rho * (2 * vi)**2    # = T/A, momentum theory far wake
q_near = 0.5 * rho * (1.6 * vi)**2 # vanes ~0.1-0.25 m below disc, partial contraction [guessed 1.6 vi]
S_tot = 0.24                       # [guessed, middle of sweep 0.16-0.36 m2]
S_axis = S_tot / 2                 # two opposite vanes per axis
lever = 0.18                       # CG to vane centre, vertical [guessed]
M_vane = q_far * S_axis * 0.8 * lever          # criterion recipe, CL 0.8
r_v = 0.28                         # vane centre radius [guessed]
CL_anti = (Q_rot / r_v) / (q_near * S_tot)     # CL spent holding rotor torque
dCL = max(0.0, 1.2 - CL_anti)      # CL_max 1.2 flat/cambered panel [guessed]
M_vane_net = q_near * S_axis * dCL * lever
M_slide = 0.44 * g * 0.030         # C1b pack slide [repo 0.44 kg, +-30 mm] = 0.13 N m
I_rot = 3 * 0.07 * (0.141**2 + 0.141 * 0.45 + 0.45**2) / 3 + 0.007   # blades + dome/band [guessed masses]
H = I_rot * Om
print("\n=== CONTROL ===")
print(f"TW = 0.85*{Q_mot_lim}*{ratio}*{eta_belt}/{Q_rot:.2f} = {TW:.2f} [calc; motor limit guessed]")
print(f"v_i {vi:.2f} m/s; q_far = T/A {q_far:.0f} Pa; q_near(1.6 v_i) {q_near:.0f} Pa")
print(f"M_ctrl vanes (criterion: q_far*0.12*0.8*0.18) = {M_vane:.2f} N m; + slide {M_slide:.2f} N m")
print(f"  honest: anti-torque uses CL {CL_anti:.2f}; spare dCL {dCL:.2f} at q_near -> {M_vane_net:.2f} N m")
print(f"rotor spin momentum H = {I_rot:.4f}*{Om:.0f} = {H:.1f} N m s (repo: controller loses damping at >= 0.5 N m s)")
print(f"precession rate with M_net: {M_vane_net/H:.2f} rad/s; spool-up reaction 3 N m vs feet friction 0.5*W*0.186 = {0.5*T*0.186:.1f} N m")
yaw, landing = 1, 2
M_ctrl = M_vane + M_slide
ctrl_score = min(10, 4 * min(M_ctrl / 0.44, 1) + 3 * min((TW - 1) / 0.5, 1) + yaw + landing)

# ---------------------------------------------------------------- 4. CENTRIFUGAL
m_blade = 0.070; r_h = R_BALL * math.cos(math.radians(20)); L_b = R_rot - r_h
F_root = m_blade * Om**2 * (r_h + L_b / 2)
F_mid = 0.035 * Om**2 * (r_h + 0.75 * L_b)
print("\n=== CENTRIFUGAL ===")
print(f"hinge r {r_h:.3f} m, blade {L_b:.3f} m; root F = 0.070*{Om:.0f}^2*{r_h+L_b/2:.3f} = {F_root:.0f} N; mid hinge {F_mid:.0f} N")
print(f"stow check: meridian arc band top->pole {R_BALL*math.radians(70):.3f} m vs blade {L_b:.3f} m -> Z-fold needed")
cf_score = max(0, min(10, 10 * (1 - F_root / 3000)))  # metal lugs + CF hoop assumed; no spinning electronics

# ---------------------------------------------------------------- 5. LEGS (five-bar, coaxial motors, as C2)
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
worst = 0; nominal = None
for r in np.linspace(0.080, 0.097, 5):
    for fx in (-0.3 * Fz, 0.0, 0.3 * Fz):
        tau = np.abs(torques(np.array([r, -0.12]), np.array([fx, Fz])))
        if r == 0.080 and fx == 0.0: nominal = tau.max()
        worst = max(worst, tau.max())
yaw_tau = 0.3 * Fz * 0.097
vane_hinge = q_near * (S_tot / 4) * 1.2 * 0.12   # vane lift x 0.12 m arm about hip yaw [guessed arm]
TM = 4.9 / worst
print("\n=== LEGS ===")
print(f"W {W:.1f} N, W/3 {Fz:.1f} N; five-bar nominal {nominal:.2f}, worst {worst:.2f} N m; TM = 4.9/{worst:.2f} = {TM:.2f}")
print(f"hip yaw walking {yaw_tau:.2f} N m, vane hinge in flight {vane_hinge:.2f} N m (STS3215 2.94) -> TM {2.94/max(yaw_tau,vane_hinge):.1f}")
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
print(f"SSM mid-stride, body shift <= 25 mm: {ssm_mm:.1f} mm (no shift {ssm_noshift*1000:.1f} mm); v = 0.11/2.2 = {v_walk:.3f} m/s")
walk_score = 0 if ssm_mm <= 0 else 3 * min(TM / 2, 1) + 3 * min(ssm_mm / 30, 1) + 2 + 2 * min(v_walk / 0.10, 1)

# ---------------------------------------------------------------- 6. ROLLING (monowheel band, stator pendulum)
m_mov, e_max = 0.44, 0.040         # pack+tray [repo], radial stroke +-40 mm [guessed]
T_pend = m_mov * g * e_max * 0.7
T_grip = 0.5 * g * 0.164 / 0.15
T_motor = 0.85 * Q_lim_rotor
T_drive = min(T_pend, T_grip, T_motor)
crr = 0.01
br = (T_drive - crr * M * g * R_BALL) / (M * g * R_BALL)
slope = math.degrees(math.asin(br)) if br > 0 else 0.0
v_top = 130 * 2 * math.pi / 60 * R_BALL        # [concept] band below 130 rpm
steer = 0.7                                    # lean by axial pack shift
e_down = m_mov * e_max / M; d_ax = m_mov * 0.020 / M   # 20 mm axial stroke [guessed]
lean = math.degrees(math.atan(d_ax / e_down))
w_band = 2 * R_BALL * math.sin(math.radians(20))
track = 2 * math.pi * R_BALL * w_band
f_seam = (3 * 0.030 * 0.020 + 3 * w_band * 0.002) / track   # 3 hinge pockets, 3 segment joints [guessed]
s = 1 - min(f_seam / 0.3, 1)
m_add = 0.09 + 0.03 + 0.05 + 0.01   # axial slide axis, tread, half the roller ring, encoder [guessed]
# legs-out variant (doors on the stator side face, not a closed ball; not scored)
T_legs = T_pend + 4 * 0.10 * g * 0.12 * 0.7
slope_legs = math.degrees(math.asin(max(0, (T_legs - crr * M * g * R_BALL) / (M * g * R_BALL))))
print("\n=== ROLLING ===")
print(f"T_pend = 0.44*9.81*0.040*0.7 = {T_pend:.3f} N m (grip cap {T_grip:.2f}, motor cap {T_motor:.2f}); Crr term {crr*M*g*R_BALL:.3f} N m")
print(f"slope_max {slope:.2f} deg; v_top {v_top:.2f} m/s; band {w_band*1000:.0f} mm wide, f_seam {f_seam:.3f}, s {s:.2f}; m_add {m_add:.2f} kg")
print(f"lean from 20 mm axial pack shift: e_down {e_down*1000:.1f} mm, d {d_ax*1000:.1f} mm -> {lean:.0f} deg; R/tan20 = {R_BALL/math.tan(math.radians(20)):.2f} m")
print(f"legs-out side-face variant (not closed ball): T {T_legs:.2f} N m, slope {slope_legs:.1f} deg")
roll_score = 5 * min(slope / 10, 1) + 2 * min(v_top / 1.0, 1) + steer + s + (1 - min(m_add / 0.3, 1))

# ---------------------------------------------------------------- 7. ACTUATORS / RISK
acts = {"rotor+rolling motor": 1, "leg servos (4 yaw + 8 five-bar)": 12, "pack slide (2 flight + 1 axial)": 3}
N_act = sum(acts.values())
N_pass = 3   # blade mid-span Z-fold flips out by CF (unlocked); vane panels spring out; doors spring shut
N_slide = 1  # pack slide carries the pack in flight
N_index = 0  # blades stow on the rotating dome itself
N_cross = 0  # blades above, legs/vanes below the disc
risk = max(0, min(10, 10 - 0.3 * max(N_act - 10, 0) - N_pass - 1.5 * N_slide - N_index - 2 * N_cross))
print("\n=== ACTUATORS ===")
print(acts, "N_act", N_act, "N_pass", N_pass, "N_slide", N_slide, "N_index", N_index, "N_cross", N_cross)

# ---------------------------------------------------------------- 8. BUILD
build = max(0, 10 - 1 - 1 - 1 - 2 - 2 - 1)
# CFRP spars/hoop; machined root lugs; >100 mm roller ring; passive 2-seg Z-fold blades need spin rig;
# leg-vane stator anti-torque on an open rotor needs a thrust-stand rig; large-H single rotor + vanes: no stock FC
print("\n=== SCORES ===")
sc = {"Rolling": (roll_score, .18), "Walking": (walk_score, .18), "Endurance": (endur_score, .15),
      "Control": (ctrl_score, .12), "Transform risk": (risk, .12), "Centrifugal": (cf_score, .08),
      "Mass": (mass_score, .07), "Build": (build, .10)}
for k_, (v, w) in sc.items():
    print(f"  {k_:15s} {v:5.2f}  (w {w})")
print(f"  weighted total {sum(v*w for v, w in sc.values()):.2f} / 10")
