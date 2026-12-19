"""C6 orange-peel eighths bulge roller + coax folding blades (R 0.40 m) + fresh 2-DOF yaw/lift legs.
ROUGH estimate only. Every input carries a tag:
[repo] project notes, [looked-up] sweep value from the brief, [guessed] my guess, [calc] computed here,
[sweep] value given in the concept/sweep brief (not re-derived here).
rho 1.2, g 9.81 (brief).  Run:  python3 rough.py
"""
import math
import numpy as np

g, rho = 9.81, 1.2
R_BALL = 0.15

# ---------------------------------------------------------------- 1. MASS
base = 5.30                       # [repo, approx] closed-loop mass of today's robot (5.26-5.42)
items = [  # (name, kg central, kg low, kg high, tag)
    ("remove 4 arm-blades incl. pocket servos", -1.500, -1.500, -1.500, "[repo body2: arms 1500 g]"),
    ("remove rotor bands/hubs/locks (rotor groups 2741 g - arms 1500 g - motors 730 g)", -0.511, -0.45, -0.55, "[calc from repo; same as C2, motors kept]"),
    ("remove battery steering stage", -0.150, -0.150, -0.150, "[repo flight: 150 g]"),
    ("8 leg servos STS3250 (hip yaw + lift) at 75 g (STS3250 mass NOT verified; STS3215 55-69 g)", 0.600, 0.56, 0.64, "[guessed]"),
    ("4 lift levers 0.10 m + shanks 0.12 m + outboard bearings + rubber feet", 0.240, 0.18, 0.32, "[guessed]"),
    ("4 hip brackets in the core frame", 0.080, 0.06, 0.12, "[guessed]"),
    ("4 lower-eighth carriers on the legs + toggle links for the 3-8 mm bulge", 0.160, 0.12, 0.22, "[guessed]"),
    ("4 upper-eighth bulge cam servos (STS3215 class 55-69 g) + cams", 0.300, 0.26, 0.34, "[looked-up servo, sweep] + [guessed] cams"),
    ("upper-eighth lift: 1 servo + screw + telescoping cap post", 0.200, 0.15, 0.27, "[guessed]"),
    ("eighth seam flanges, stiffeners, guides (8 rigid shells instead of one shell)", 0.150, 0.08, 0.25, "[guessed]"),
    ("4 two-segment folding blades, 70 g each (CFRP spar, mid hinge, spring)", 0.280, 0.20, 0.36, "[guessed, as C2]"),
    ("2 coax hubs, root fold hinges with metal pins, bearings", 0.120, 0.09, 0.16, "[guessed]"),
    ("short fixed mast + coax head frame (motors move up to the head)", 0.150, 0.10, 0.20, "[guessed]"),
    ("extra wiring (servo bus, motor leads up the mast)", 0.050, 0.03, 0.08, "[guessed]"),
]
M = base + sum(i[1] for i in items)
M_lo = 5.26 + sum(i[2] for i in items)
M_hi = 5.42 + sum(i[3] for i in items)
print("=== 1. MASS ===")
for n, c, lo, hi, t in items:
    print(f"  {c:+.3f} kg ({lo:+.2f}..{hi:+.2f})  {n}  {t}")
print(f"M central {M:.2f} kg, range {M_lo:.2f}-{M_hi:.2f} kg [calc]")
mass_score = max(0, min(10, 10 * (6.0 - M) / 1.2))

# ---------------------------------------------------------------- 2. HOVER
R_rot = 0.40                       # [sweep, concept]
A = math.pi * (R_rot**2 - R_BALL**2)

def hover(Mk, FM, k):
    T = Mk * g
    Pid = T**1.5 / math.sqrt(2 * rho * A)
    Psh = k * Pid / FM
    Pbus = Psh / 0.83 + 30.0       # 0.83 drive eff, 30 W fixed [brief]
    return T, Pid, Psh, Pbus, 60 * 60 / Pbus   # 60 Wh usable [repo]

FMc, kc = 0.65, 1.14               # folding FM central [sweep], coax k [sweep]
T, Pid, Psh, Pbus, t_c = hover(M, FMc, kc)
t_worst = hover(M_hi, 0.50, 1.28)[4]   # FM 0.50 low end of the concept's 0.5-0.65 [sweep]
t_best = hover(M_lo, 0.65, 1.00)[4]
nb, chord = 2, 0.050               # 2 blades per rotor, chord 50 mm [guessed]
sigma = nb * chord / (math.pi * R_rot)
def omega_for(ct_s, Mk):
    Ti = Mk * g / 2                # equal thrust split per rotor (rough)
    CT = ct_s * sigma
    return math.sqrt(Ti / (CT * rho * math.pi * R_rot**2)) / R_rot
Om = omega_for(0.10, M)            # CT/sigma 0.10 [guessed], range 0.08-0.12
rpm = Om * 60 / (2 * math.pi)
rpm_lo, rpm_hi = [omega_for(c, M) * 60 / (2 * math.pi) for c in (0.12, 0.08)]
Q_rot = Psh / 2 / Om
print("\n=== 2. HOVER ===")
print(f"A = pi*(0.40^2-0.15^2) = {A:.3f} m2; T = M g = {T:.1f} N")
print(f"P_ideal = T^1.5/sqrt(2 rho A) = {Pid:.0f} W; P_shaft = 1.14*P_ideal/0.65 = {Psh:.0f} W; P_bus = Psh/0.83+30 = {Pbus:.0f} W")
print(f"hover t central {t_c:.2f} min; range {t_worst:.2f} (M_hi, FM .50, k 1.28) - {t_best:.2f} (M_lo, FM .65, k 1.0) min")
print(f"sigma {sigma:.4f}; rpm {rpm:.0f} (CT/s .10), range {rpm_lo:.0f}-{rpm_hi:.0f}; tip speed {Om*R_rot:.0f} m/s")
print(f"torque per rotor Q = P_shaft/2/Omega = {Q_rot:.2f} N m (motor rated cont. 1.3 N m [repo, web])")
# wake blockage note: parked upper eighths if they sat beside the disc, not counted in the rule
endur_score = 10 * min(t_c / 8, 1)

# ---------------------------------------------------------------- 3. THRUST MARGIN, CONTROL
Q_lim = 3.6                        # [repo] ESC torque limit, today's motors kept
TW = 0.85 * Q_lim / Q_rot
m_leg_mov = 0.075 + 0.06 + 0.04 + 0.20   # lift servo + lever/shank + carrier + lower eighth shell 175-217 g [repo C3 shell] -> 0.375 kg
stroke = 0.040                     # leg CG travel from yaw swing [guessed]
M_ctrl = 4 * m_leg_mov * g * stroke * math.cos(math.radians(45))
print("\n=== 3. CONTROL ===")
print(f"TW = 0.85*3.6/{Q_rot:.2f} = {TW:.2f}")
print(f"M_ctrl legs as moving mass = 4*{m_leg_mov:.3f}*9.81*0.040*cos45 = {M_ctrl:.2f} N m")
yaw, landing = 1, 2                # differential coax torque [concept]; lands on legs [concept]
ctrl_score = min(10, 4 * min(M_ctrl / 0.44, 1) + 3 * min((TW - 1) / 0.5, 1) + yaw + landing)

# ---------------------------------------------------------------- 4. CENTRIFUGAL
m_blade, r_cg = 0.070, 0.21        # [guessed] root 0.03 m to tip 0.40 m
m_outer, r_out = 0.030, 0.31       # outer fold segment [guessed]
F_root = m_blade * Om**2 * r_cg
F_fold = m_outer * Om**2 * r_out
print("\n=== 4. CENTRIFUGAL ===")
print(f"root F = 0.070*{Om:.0f}^2*0.21 = {F_root:.0f} N; mid fold hinge = 0.030*{Om:.0f}^2*0.31 = {F_fold:.0f} N")
cf_score = max(0, min(10, 10 * (1 - F_root / 3000)))   # metal pins in metal/CF lugs, no spinning electronics [assumed]

# ---------------------------------------------------------------- 5. LEGS (hip yaw + lift lever)
L_lift, h_shank = 0.10, 0.12       # lift lever [sweep], shank below lever tip [guessed]
W = M * g; Fz = W / 3
tau_lift = Fz * L_lift + 0.3 * Fz * h_shank
tau_yaw = 0.3 * Fz * L_lift
TM = 4.9 / tau_lift                # STS3250 stall [repo]
print("\n=== 5. LEGS ===")
print(f"W/3 = {Fz:.1f} N; lift torque = Fz*0.10 + 0.3*Fz*0.12 = {tau_lift:.2f} N m; yaw {tau_yaw:.2f} N m; TM = 4.9/{tau_lift:.2f} = {TM:.2f}")
r_hip = 0.09                       # hip radius from axis [guessed]
r_foot, step, s_max = r_hip + L_lift, 0.137, 0.025   # step [sweep]; body shift [guessed]
yaw_half = math.asin(step / 2 / L_lift)
sag = L_lift * (1 - math.cos(yaw_half))
print(f"yaw swing +-{math.degrees(yaw_half):.0f} deg; foot arc sagitta (scuff/height change) {sag*1000:.0f} mm")
base_xy = {n: r_foot * np.array([math.cos(math.radians(a)), math.sin(math.radians(a))])
           for n, a in (("RF", -45), ("LF", 45), ("LH", 135), ("RH", -135))}
phase0 = {"LH": 0.0, "LF": 0.25, "RH": 0.5, "RF": 0.75}
def foot(n, t, stp):
    p = (t - phase0[n]) % 1.0
    x = base_xy[n].copy()
    if p < 0.25:
        x[0] += -stp / 2 + stp * p / 0.25
        return x, False
    x[0] += stp / 2 - stp * (p - 0.25) / 0.75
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
def ssm_for(stp):
    worst, worst0 = 1e9, 1e9
    for t in np.linspace(0.02, 0.98, 97):
        st = [foot(n, t, stp)[0] for n in base_xy if foot(n, t, stp)[1]]
        if len(st) != 3: continue
        worst = min(worst, max(sdist(c, st) for c in grid))
        worst0 = min(worst0, sdist(np.zeros(2), st))
    return worst * 1000, worst0 * 1000
ssm_mm, ssm0 = ssm_for(step)
v_walk = step / 2.2
ssm_s, _ = ssm_for(0.085)
print(f"SSM (feet r {r_foot:.2f} m, shift <= 25 mm): {ssm_mm:.1f} mm (no shift {ssm0:.1f} mm); v = 0.137/2.2 = {v_walk:.3f} m/s")
print(f"  alt. step 0.085 m (sagitta {L_lift*(1-math.cos(math.asin(0.0425/L_lift)))*1000:.0f} mm): SSM {ssm_s:.1f} mm, v {0.085/2.2:.3f} m/s")
DOF = 2
walk_score = 0 if (ssm_mm <= 0 or DOF < 2) else 3 * min(TM / 2, 1) + 3 * min(ssm_mm / 30, 1) + 2 * min(DOF / 3, 1) + 2 * min(v_walk / 0.10, 1)

# ---------------------------------------------------------------- 6. ROLLING (bulge)
crr, mu, Ic = 0.01, 0.5, 0.164     # [guessed, sweep]
MgR = M * g * R_BALL
def bulge(d):
    beta = math.acos(1 - d / R_BALL)
    T_ = MgR * math.sin(beta)
    br = (T_ - crr * MgR) / MgR
    return beta, T_, (math.degrees(math.asin(br)) if br > 0 else 0.0)
d_c, d_lo, d_hi = 0.0055, 0.003, 0.008   # [sweep 3-8 mm], central = midpoint [guessed]
beta, T_rule, slope = bulge(d_c)
T_grip = mu * g * Ic / R_BALL
T_drive = min(T_rule, T_grip)
br = (T_drive - crr * MgR) / MgR
slope = math.degrees(math.asin(br)) if br > 0 else 0.0
v_top = 0.13                       # [sweep 0.10-0.16]
steer = 0.7                        # [guessed] see note: direction is fixed by which eighth is under the contact
f_seam = 0.03                      # [guessed] 3 seam great circles, 2 mm gaps + bulge steps
s = 1 - min(f_seam / 0.3, 1)
m_add = 0.30 + 0.05                # upper cam servos + cams, lower toggle links (rolling only)
print("\n=== 6. ROLLING (rule) ===")
for dd in (d_lo, d_c, d_hi):
    b_, t_, sl_ = bulge(dd)
    print(f"  d {dd*1000:.1f} mm: beta {math.degrees(b_):.1f} deg, T = MgR sin(beta) = {t_:.2f} N m, slope {sl_:.1f} deg")
print(f"grip cap mu g Ic/R = {T_grip:.2f} N m; T_drive {T_drive:.2f} N m; slope {slope:.1f} deg; v {v_top} m/s; s {s:.2f}; m_add {m_add:.2f} kg")
roll_score = 5 * min(slope / 10, 1) + 2 * min(v_top / 1.0, 1) + steer + s + (1 - min(m_add / 0.3, 1))
# physics check: inside one eighth (90 deg of arc) the contact is on a translated sphere patch;
# moving the whole eighth by d only offsets its centre by d -> T <= M g d; seam tipping works only within beta of a seam.
T_int = M * g * d_c
sl_int = math.degrees(math.asin(max(d_c / R_BALL - crr, 0)))
dead = 90 - 2 * math.degrees(beta)
print("PHYSICS CHECK (not the rule):")
print(f"  mid-eighth torque <= M g d = {T_int:.2f} N m (d {d_c*1000:.1f} mm), sustained slope {sl_int:.1f} deg "
      f"(d 8 mm: {M*g*0.008:.2f} N m, {math.degrees(math.asin(0.008/0.15-crr)):.1f} deg)")
print(f"  seam tipping reaches only {math.degrees(beta):.0f} deg each side of a seam; {dead:.0f} deg of each 90 deg eighth has only the weak offset torque")
Fpush = M * g
print(f"  bulge must lift the ball: about {Fpush:.0f} N at the contact; lift servo at 0.10 m gives {4.9/0.10:.0f} N at stall -> needs a toggle >= 2:1")
roll_score_phys = 5 * min(sl_int / 10, 1) + 2 * min(v_top / 1.0, 1) + steer + s + (1 - min(m_add / 0.3, 1))

# ---------------------------------------------------------------- 7. ACTUATORS / RISK
acts = {"rotor motors": 2, "leg servos (4 yaw + 4 lift)": 8, "upper-eighth bulge cam servos": 4,
        "upper-eighth lift servo": 1}
N_act = sum(acts.values())
N_pass = 2   # blades unfold by centrifugal force, refold by spring: no lock, no sensing
N_slide = 1  # telescoping cap post holds the 4 upper eighths (~0.9 kg) in flight
N_index = 1  # blades must be clocked to their stow slots before the upper eighths close
N_cross = 0
risk = max(0, min(10, 10 - 0.3 * max(N_act - 10, 0) - N_pass - 1.5 * N_slide - N_index - 2 * N_cross))
print("\n=== 7. ACTUATORS ===")
print(acts, "N_act", N_act, "N_pass", N_pass, "N_slide", N_slide, "N_index", N_index, "N_cross", N_cross)

# ---------------------------------------------------------------- 8. BUILD
build = max(0, 10 - 1 - 1 - 2 - 2 - 1)   # CFRP spars; machined hub lugs; 2-seg blades spin rig; bulge-roll bench rig; no stock FC mixing
print("\n=== SCORES ===")
sc = {"Rolling": (roll_score, .18), "Walking": (walk_score, .18), "Endurance": (endur_score, .15),
      "Control": (ctrl_score, .12), "Transform risk": (risk, .12), "Centrifugal": (cf_score, .08),
      "Mass": (mass_score, .07), "Build": (build, .10)}
for k_, (v, w) in sc.items():
    print(f"  {k_:15s} {v:5.2f}  (w {w})")
tot = sum(v * w for v, w in sc.values())
print(f"  weighted total {tot:.2f} / 10")
print(f"  with physics-check rolling score {roll_score_phys:.2f}: total {tot + 0.18*(roll_score_phys-roll_score):.2f} / 10")
