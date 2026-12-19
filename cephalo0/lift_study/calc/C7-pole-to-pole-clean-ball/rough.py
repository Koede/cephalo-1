"""C7 pole-to-pole clean ball: telescoping coax blades out of the top pole,
fresh RRP legs out of the bottom pole, a rolling band between (lat +-50 deg).
ROUGH estimate only. Tags: [repo] project notes, [looked-up] sweep value from the brief,
[guessed] my guess, [calc] computed here. rho 1.2, g 9.81 (brief). Run: python3 rough.py
"""
import math
import itertools

g, rho, R_BALL = 9.81, 1.2, 0.15

# ------------------------------------------------------------------ 0. GEOMETRY CHECK OF THE STOWED BLADE
# A horizontal chord through the axis has half length sqrt(R^2 - z^2) <= 0.15 m, so a blade
# stowed flat from an on-axis hub can be at most ~0.12 m long (hub r 0.025). Instead the blades
# hang down from the mast head on flap hinges, around the mast, in the upper half: ~0.14 m nested.
R_rot, c_bl, r_hub = 0.50, 0.045, 0.025          # [concept] R, chord; hub radius [guessed]
L_nest, overlap = 0.14, 0.025                    # nested length, stage overlap [guessed]
span = R_rot - r_hub
n_stage = 1 + math.ceil((span - L_nest) / (L_nest - overlap))
mast_stroke = L_nest + 0.02                      # hub must lift the hanging blades clear of the lid [calc]
print("=== 0. STOW GEOMETRY ===")
print(f"flat stow from on-axis hub: max blade {math.sqrt(R_BALL**2-0.05**2)-r_hub:.3f} m at z 0.05 [calc]")
print(f"hanging stow L {L_nest} m -> sections needed = 1+ceil(({span:.3f}-{L_nest})/({L_nest}-{overlap})) = {n_stage} [calc]")
print(f"mast stroke >= {mast_stroke:.2f} m [calc]")

# ------------------------------------------------------------------ 1. MASS
base = 5.30  # [repo, approx] closed loop 5.26-5.42
items = [  # name, central, low, high, tag
    ("remove 4 arm-blades incl. pocket servos", -1.500, -1.500, -1.500, "[repo body2 s6: arms 1500 g]"),
    ("remove rotor bands/hubs/locks (rotor groups 2741 - arms 1500 - 2 motors 730 g)", -0.511, -0.55, -0.45, "[calc from repo; motors kept]"),
    ("battery 2-axis stage kept, radial stroke stretched to 60 mm", 0.030, 0.02, 0.05, "[guessed] (stage 150 g [repo] stays)"),
    (f"4 telescoping blades, {n_stage} sections, CFRP skins, spring latches, 90 g each", 0.360, 0.32, 0.52, "[looked-up sweep 90 g; range guessed]"),
    ("2 coax hubs: flap hinges (metal pins), cable spools, latch-release cables", 0.160, 0.12, 0.22, "[guessed]"),
    ("2 spool brake servos on the mast (STS3215 class 55-69 g)", 0.120, 0.11, 0.14, "[looked-up sweep]"),
    ("telescoping mast 0.16 m stroke + leadscrew actuator, top lid rides on head", 0.220, 0.18, 0.30, "[guessed]"),
    ("head tilt gimbal + 2 STS3215", 0.200, 0.17, 0.25, "[guessed] + [looked-up sweep]"),
    ("8 hip gimbal servos STS3250 at 75 g (mass NOT verified)", 0.600, 0.52, 0.66, "[guessed]"),
    ("4 two-stage self-locking leadscrew shanks incl. small gearmotor", 0.280, 0.22, 0.36, "[guessed]"),
    ("4 gimbal yokes with ball bearings, alu/CFRP tubes, feet", 0.280, 0.20, 0.36, "[guessed]"),
    ("bottom lid servo + hinge", 0.080, 0.06, 0.10, "[guessed]"),
    ("2 thin bearings ~190 mm bore (printed races + steel balls)", 0.180, 0.14, 0.40, "[guessed]; bought thin-section steel at high end"),
    ("band drive gearmotor + friction wheel", 0.100, 0.08, 0.14, "[guessed]"),
    ("band seam rings + core spine joining the two caps through the band", 0.150, 0.10, 0.25, "[guessed]"),
    ("extra wiring (mast, legs)", 0.060, 0.04, 0.08, "[guessed]"),
]
M = base + sum(i[1] for i in items)
M_lo = 5.26 + sum(i[2] for i in items)
M_hi = 5.42 + sum(i[3] for i in items)
print("\n=== 1. MASS ===")
for n, c, lo, hi, t in items:
    print(f"  {c:+.3f} kg  {n}  {t}")
print(f"M central {M:.2f} kg, range {M_lo:.2f}-{M_hi:.2f} kg [calc]")
mass_score = max(0, min(10, 10 * (6.0 - M) / 1.2))
print(f"Mass score {mass_score:.1f}")
m_roll_add = 0.180 + 0.100 + 0.150 + 0.030  # bearings, drive, seam rings/spine, longer stage stroke

# ------------------------------------------------------------------ 2. HOVER
A = math.pi * (R_rot**2 - R_BALL**2)
def hover(Mk, FM, k):
    T = Mk * g
    Pid = T**1.5 / math.sqrt(2 * rho * A)
    Psh = k * Pid / FM
    Pbus = Psh / 0.83 + 30.0               # 0.83 drive eff, ~30 W fixed [repo]
    return T, Pid, Psh, Pbus, 3600 / Pbus    # 60 Wh usable [repo]
T, Pid, Psh, Pbus, t_c = hover(M, 0.55, 1.14)    # telescoping FM 0.55, coax k 1.14 [sweep]
t_lo = hover(M_hi, 0.50, 1.28)[4]
t_hi = hover(M_lo, 0.60, 1.00)[4]
t_same_M = (hover(M, 0.50, 1.28)[4], hover(M, 0.60, 1.00)[4])
sigma = 2 * c_bl / (math.pi * R_rot)             # per rotor, 2 blades
def omega(ct_s, Mk):
    CT = ct_s * sigma
    return math.sqrt(Mk * g / 2 / (CT * rho * math.pi * R_rot**2)) / R_rot
Om = omega(0.10, M)                              # CT/sigma 0.10 [guessed]
rpm = Om * 30 / math.pi
rpm_rng = [omega(c, M) * 30 / math.pi for c in (0.12, 0.08)]
Q_rot = Psh / 2 / Om
print("\n=== 2. HOVER ===")
print(f"A = pi*(0.5^2-0.15^2) = {A:.4f} m2, T = {M:.2f}*9.81 = {T:.1f} N")
print(f"P_ideal = T^1.5/sqrt(2*1.2*A) = {Pid:.0f} W; P_shaft = 1.14*Pid/0.55 = {Psh:.0f} W; P_bus = Psh/0.83+30 = {Pbus:.0f} W")
print(f"t central {t_c:.2f} min; same M, FM .50-.60 & k 1.28-1.0: {t_same_M[0]:.2f}-{t_same_M[1]:.2f}; with mass range {t_lo:.2f}-{t_hi:.2f} min")
print(f"sigma {sigma:.4f}; rpm {rpm:.0f} (CT/sig .10), {rpm_rng[0]:.0f}-{rpm_rng[1]:.0f}; tip {Om*R_rot:.0f} m/s; Q/rotor {Q_rot:.2f} N m")
endur_score = 10 * min(t_c / 8, 1)

# ------------------------------------------------------------------ 3. CONTROL + THRUST MARGIN
Q_lim = 3.6                                       # [repo] ESC limit, same RO80 KV105-class motors [repo]
TW = 0.85 * Q_lim / Q_rot
h_head, tilt = 0.34, math.radians(3)              # head pivot ~0.31 above centre, CG ~0.03 below [guessed]; +-3 deg [guessed]
M_head = T * h_head * math.sin(tilt)
m_legswing, l_legcg, leg_tilt = 0.60, 0.12, math.radians(20)  # moving shank parts 4x0.15 kg [guessed]
M_legs = m_legswing * g * l_legcg * math.sin(leg_tilt)
M_ctrl = M_head + M_legs
print("\n=== 3. CONTROL ===")
print(f"TW = 0.85*3.6/{Q_rot:.2f} = {TW:.2f}")
print(f"M_head = {T:.1f}*0.34*sin3 = {M_head:.2f} N m; M_legs = 0.60*9.81*0.12*sin20 = {M_legs:.2f}; total {M_ctrl:.2f} N m")
ctrl_score = min(10, 4 * min(M_ctrl / 0.44, 1) + 3 * min(max(TW - 1, 0) / 0.5, 1) + 1 + 2)
print(f"control score {ctrl_score:.1f} (yaw 1 by coax differential, landing 2 on legs)")

# ------------------------------------------------------------------ 4. CENTRIFUGAL
m_bl, r_cg = 0.090, 0.22                          # [sweep 90 g]; r_cg [guessed]: heavy root section
F_root = m_bl * Om**2 * r_cg
m_out, r_out = 0.045, 0.36                        # outer half of the blade (sections 3-4), [guessed]
F_latch = m_out * Om**2 * r_out
cf_score = max(0, min(10, 10 * (1 - F_root / 3000)))
print("\n=== 4. CENTRIFUGAL ===")
print(f"blade root F = 0.09*{Om:.0f}^2*0.22 = {F_root:.0f} N; mid-span latch {F_latch:.0f} N; score {cf_score:.1f}")

# ------------------------------------------------------------------ 5. LEGS / WALKING
W = M * g
H = 0.257          # hip height above ground [calc: 0.12/tan25]
r_hip = 0.030      # hip gimbal radius from axis [guessed]
phi_max = math.radians(25)    # [concept] splay limit
reach = H * math.tan(phi_max)  # foot disc radius about hip projection
def hip_torque(d):             # d = horizontal hip->foot distance
    L = math.hypot(d, H)
    Fv, Fh = W / 3, 0.3 * W / 3
    return (Fv * d + Fh * H) # worst sign: friction adds  [calc, |r x F| in plane]
def ssm_crawl(a, s, e_max, n=25):
    """Crawl (one leg at a time) with a short 4-foot shift phase before each swing.
    Diagonal feet nominal at (+-a,+-a); body moves +x by s/4 during each swing.
    Per swing phase one body offset (dx,dy), |.|<=e_max, held through the swing.
    Feet must stay inside the reach disc about their hip. Returns (min SSM, max hip-foot d)."""
    h = r_hip / math.sqrt(2)
    hips = {"LF": (h, h), "RF": (h, -h), "LH": (-h, h), "RH": (-h, -h)}
    nom = {k: (math.copysign(a, v[0]), math.copysign(a, v[1])) for k, v in hips.items()}
    order = ["LH", "LF", "RH", "RF"]
    def side(p, q_, c):
        return ((q_[0]-p[0])*(c[1]-p[1]) - (q_[1]-p[1])*(c[0]-p[0])) / math.hypot(q_[0]-p[0], q_[1]-p[1])
    worst, dmax_all = 1e9, 0.0
    grid = [e_max * (2 * u / (n - 1) - 1) for u in range(n)]
    for j, sw in enumerate(order):
        best, best_d = -1.0, 0.0
        for dx, dy in itertools.product(grid, grid):
            if math.hypot(dx, dy) > e_max: continue
            m_phase, d_phase, ok = 1e9, 0.0, True
            for tau in (0.0, 1.0):
                feet = {}
                for i, k in enumerate(order):
                    if k == sw: continue
                    q = ((j - i - 1) % 4) + tau        # quarters since touchdown, 0..3
                    feet[k] = (nom[k][0] + s / 2 - s * q / 3.0, nom[k][1])
                for k, f in feet.items():
                    d = math.hypot(f[0] - (hips[k][0] + dx), f[1] - (hips[k][1] + dy))
                    if d > reach: ok = False
                    d_phase = max(d_phase, d)
                P = list(feet.values()); cg = (dx, dy)
                sgn = 1 if side(P[0], P[1], P[2]) > 0 else -1
                m = min(sgn * side(P[0], P[1], cg), sgn * side(P[1], P[2], cg), sgn * side(P[2], P[0], cg))
                m_phase = min(m_phase, m)
            if ok and m_phase > best:
                best, best_d = m_phase, d_phase
        worst = min(worst, best)
        dmax_all = max(dmax_all, best_d)
    return worst, dmax_all

print("\n=== 5. WALKING ===")
print(f"H {H:.3f} m, reach about hip projection {reach:.3f} m [calc]")
best = None
for a in [0.06, 0.07, 0.08, 0.09, 0.10]:
    for s in [0.04, 0.06, 0.08, 0.10, 0.12, 0.14]:
        ss, dmx = ssm_crawl(a, s, 0.04)
        if ss <= 0: continue
        print(f"  foot a {a:.2f} (r {a*math.sqrt(2):.3f}) step {s:.2f}: SSM {ss*1000:.0f} mm, max hip-foot d {dmx:.3f} m, hip torque {hip_torque(dmx):.2f} N m")
        if ss >= 0.025 and hip_torque(dmx) <= 4.9 / 1.5 and (best is None or s > best[1]):
            best = (a, s, ss, dmx)
a, s, ss, d_max = best
Tq = hip_torque(d_max)
TM50, TM15 = 4.9 / Tq, 2.94 / Tq
t_swing = 0.75   # [calc] 50 mm up+down at 67 mm/s (screw 1000 rpm x 4 mm/rev, both [guessed])
t_shift = 0.30   # [guessed] 4-foot body shift before each swing
cyc = 4 * (t_swing + t_shift)
v = s / cyc
walk_score = 3 * min(TM50 / 2, 1) + 3 * min(ss / 0.030, 1) + 2 * 1 + 2 * min(v / 0.10, 1)
print(f"chosen (SSM>=25 mm, TM>=1.5): foot a {a} m (r {a*math.sqrt(2):.3f}), step {s} m, SSM {ss*1000:.0f} mm, d_max {d_max:.3f} m")
print(f"hip torque worst = W/3*d + 0.3*W/3*H = {W/3:.1f}*{d_max:.3f} + {0.3*W/3:.1f}*{H:.3f} = {Tq:.2f} N m")
print(f"standing (4 feet, W/4, nominal d {(a-r_hip/math.sqrt(2))*math.sqrt(2):.3f}): {W/4*(a-r_hip/math.sqrt(2))*math.sqrt(2):.2f} N m held by each hip servo")
print(f"TM STS3250 {TM50:.2f}, STS3215 {TM15:.2f}; cycle 4*(0.75+0.30) = {cyc:.1f} s; v = {s}/{cyc:.1f} = {v:.3f} m/s; score {walk_score:.1f}")

# ------------------------------------------------------------------ 6. ROLLING
m_pack, e_pack = 0.44, 0.060       # [repo] pack mass; radial stroke [guessed]
m_legs_in, e_legs_in = 0.92, 0.030 # stowed leg bundle tilted inside the lower cap [guessed]
me = m_pack * e_pack + m_legs_in * e_legs_in
I_c, mu, Crr = 0.164, 0.5, 0.01
T_grip = mu * g * I_c / R_BALL
T_drive = min(me * g * 0.7, T_grip)
slope = math.degrees(math.asin(max(0, (T_drive - Crr * M * g * R_BALL) / (M * g * R_BALL))))
n_band = 60                       # band output rpm [guessed: geared motor + friction wheel]
v_top = n_band * 2 * math.pi / 60 * R_BALL
steer = 0.7                       # lean (pack along axis)
band_area = 2 * math.pi * R_BALL * 2 * R_BALL * math.sin(math.radians(50))
seam_area = 2 * 2 * math.pi * R_BALL * math.cos(math.radians(50)) * 0.002   # 2 mm edge gaps
f_seam = seam_area / band_area
s_sm = 1 - min(f_seam / 0.3, 1)
roll_score = 5 * min(slope / 10, 1) + 2 * min(v_top, 1) + steer + s_sm + (1 - min(m_roll_add / 0.3, 1))
print("\n=== 6. ROLLING ===")
print(f"sum m*e = 0.44*0.06 + 0.92*0.03 = {me:.4f} kg m; T = {me:.4f}*9.81*0.7 = {T_drive:.3f} N m (grip cap {T_grip:.2f})")
print(f"slope_max {slope:.1f} deg; v_top {v_top:.2f} m/s; f_seam {f_seam:.3f}; m_add {m_roll_add:.2f} kg; score {roll_score:.1f}")
# pack needed for 10 deg: T = M g R (sin10 + Crr)/0.7
need = M * g * R_BALL * (math.sin(math.radians(10)) + Crr)
print(f"10 deg would need {need:.2f} N m sustained -> m*e {need/(g*0.7):.3f} kg m (an internal wheel-cart or bigger offset)")

# ------------------------------------------------------------------ 7. ACTUATORS / RISK / BUILD
acts = {"rotor motors": 2, "mast lift": 1, "spool brakes": 2, "head tilt": 2, "bottom lid": 1,
        "hip gimbal servos": 8, "leg leadscrew motors": 4, "band drive": 1, "pack stage": 2}
N_act = sum(acts.values())
N_pass = 2     # blade latch engagement per rotor inferred from spool payout only
N_slide = 4 * (n_stage - 1) + 4 * 2 + 1   # blade section joints, leg stages, mast
N_index, N_cross = 1, 0
risk = 10 - 0.3 * max(N_act - 10, 0) - N_pass - 1.5 * N_slide - N_index - 2 * N_cross
build = 10 - 1 - 2 - 2 - 1   # CFRP telescoping blades; 2 bearings >100 mm; spin rig for centrifugal telescoping; non-stock FC
print("\n=== 7. ACTUATORS / RISK / BUILD ===")
print(f"N_act {N_act} {acts}")
print(f"N_pass {N_pass}, N_slide {N_slide} (per joint), N_index {N_index}, N_cross {N_cross} -> risk raw {risk:.1f}, score {max(0,min(10,risk)):.1f}")
print(f"N_slide by type (blade, leg, mast) 3 -> raw {10-0.3*(N_act-10)-N_pass-4.5-N_index:.1f}")
print(f"build score {build}")
