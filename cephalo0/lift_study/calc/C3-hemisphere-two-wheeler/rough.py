"""C3 hemisphere two-wheeler: the two hemispheres are the coax rotor hubs AND the drive wheels.
ROUGH estimate only. Tags: [repo] project notes, [looked-up] sweep value from the brief,
[guessed] my guess, [calc] computed here, [concept] value given in the concept text.
rho 1.2, g 9.81 (brief).  Run:  python3 rough.py

Geometry assumed here (my choices, all [guessed] unless tagged):
- Fixed internal axle pole to pole. Each hemisphere turns on it (small-bore bearings) and is the
  bell of a hub outrunner whose stator sits on the axle (D1). No electronics spin (P1).
- A fixed equatorial band 40 mm tall (half width a = 20 mm) is recessed. On its side the ball rests
  on the two hemisphere rims next to the band: a two-wheeler with a 40 mm track.
- Each hemisphere has 2 straight one-piece blades (chord 60 mm), hinged on a canted axis at the rim
  (r 0.15 m), stowed in open meridional chord grooves (up to 44 mm deep). Tip radius 0.37 m.
- One fixed-body servo per hemisphere opens both blades through an index coupling while the rotor is
  parked, and the end of its stroke drives the root bolts home (same servo, read back by position).
- Four legs from band pockets: hip yaw + five-bar (L1 85 mm, L2 160 mm), STS3250.
- Pack shifter: 2-axis stage, 0.55 kg moving [concept], +-90 mm on the long axis [concept],
  +-45 mm on the cross axis (leg pockets limit it) [guessed].
"""
import math
import numpy as np

g, rho = 9.81, 1.2
R_BALL = 0.15

# ---------------------------------------------------------------- 1. MASS
base = 5.30                       # [repo, approx] closed-loop mass of today's robot
items = [  # (name, kg central, kg low, kg high, tag)
    ("remove 4 arm-blades incl. their 12 pocket servos", -1.500, -1.500, -1.500, "[repo body2 s.6: arms 1500 g]"),
    ("remove 2 rotor boards (30 g each)", -0.060, -0.060, -0.060, "[repo body2 s.5]"),
    ("remove 2 slip rings (mass not in notes)", -0.080, -0.050, -0.100, "[guessed]"),
    ("remove today's +-30 mm pack stage mechanism", -0.150, -0.150, -0.150, "[repo flight: 150 g]"),
    ("shell: no arm tub liners, but chord grooves + rib per groove", -0.050, -0.120, 0.050, "[guessed]"),
    ("fixed band ring + band-to-axle frame + 4 axle bearings", 0.120, 0.090, 0.160, "[guessed]"),
    ("12 leg servos STS3250 at 75 g (mass not verified; STS3215 55-69 g)", 0.900, 0.800, 1.000, "[guessed]"),
    ("leg links 85/160 mm, clevises, outboard bearings, toes, 4 legs", 0.360, 0.280, 0.450, "[guessed]"),
    ("leg pockets / hip mounts in band", 0.080, 0.060, 0.110, "[guessed]"),
    ("4 straight blades 60 g (printed, CF rod spar)", 0.240, 0.200, 0.300, "[guessed]"),
    ("4 canted root hinges + bolts + 2 aluminium rim tie rings", 0.160, 0.120, 0.220, "[guessed]"),
    ("2 blade opener servos STS3215 + index couplings + push rods", 0.170, 0.150, 0.200, "[looked-up 55-69 g servo + guessed]"),
    ("2-axis long-stroke stage (+-90 / +-45 mm) replacing today's", 0.250, 0.200, 0.300, "[guessed]"),
    ("2 rotor position encoders for low-rpm sensored FOC", 0.020, 0.015, 0.030, "[guessed]"),
    ("motor thermal fix: longer stators (A +56 g, B +28 g)", 0.040, 0.000, 0.084, "[repo body2 s.5, central half-used]"),
]
M = base + sum(i[1] for i in items)
M_lo = base + sum(i[2] for i in items)
M_hi = base + sum(i[3] for i in items)
print("=== 1. MASS ===")
for n, c, lo, hi, t in items:
    print(f"  {c:+.3f} kg ({lo:+.3f}..{hi:+.3f})  {n}  {t}")
print(f"M central {M:.2f} kg, range {M_lo:.2f}-{M_hi:.2f} kg [calc] = 5.30 + sum(items)")
mass_score = max(0, min(10, 10 * (6.0 - M) / 1.2))
print(f"Mass score = 10*(6.0-{M:.2f})/1.2 = {mass_score:.2f}")

# ---------------------------------------------------------------- 2. HOVER
R_rot = 0.37                      # [guessed in concept range 0.36-0.40]; blade 0.22 m fits a 0.236 m meridian
blade_len = R_rot - R_BALL
meridian = math.pi / 2 * R_BALL
sag = R_BALL * (1 - math.cos(math.radians(45)))   # groove depth for a straight blade along a 90 deg arc
A = math.pi * (R_rot**2 - R_BALL**2)

def hover(Mk, FM, k, Rr=R_rot):
    Ar = math.pi * (Rr**2 - R_BALL**2)
    T = Mk * g
    Pid = T**1.5 / math.sqrt(2 * rho * Ar)
    Psh = k * Pid / FM
    Pbus = Psh / 0.83 + 30.0       # 0.83 drive eff [repo], 30 W fixed [repo ~29.1 W]
    return T, Pid, Psh, Pbus, 60 * 60 / Pbus   # 60 Wh usable [repo]

FMc, kc = 0.65, 1.14              # folding FM central [sweep], coax k [sweep]
T, Pid, Psh, Pbus, t_c = hover(M, FMc, kc)
t_worst = hover(M_hi, 0.50, 1.28, 0.36)[4]   # FM 0.50 = concept's own guess, R 0.36
t_best = hover(M_lo, 0.65, 1.00, 0.38)[4]
nb, chord = 2, 0.060              # blades per rotor [concept], chord [guessed]
sigma = nb * chord / (math.pi * R_rot)
def omega_for(ct_s, Mk):
    Ti = Mk * g / 2               # even split per rotor (rough)
    CT = ct_s * sigma
    return math.sqrt(Ti / (CT * rho * math.pi * R_rot**2)) / R_rot
Om = omega_for(0.10, M)           # CT/sigma 0.10 (0.08-0.12) [guessed]
rpm = Om * 60 / (2 * math.pi)
rpm_lo, rpm_hi = [omega_for(c, M) * 60 / (2 * math.pi) for c in (0.12, 0.08)]
Q_rot = Psh / 2 / Om
print("\n=== 2. HOVER ===")
print(f"blade {blade_len*1000:.0f} mm vs meridian {meridian*1000:.0f} mm; straight-blade groove depth {sag*1000:.0f} mm [calc]")
print(f"A = pi*(0.37^2-0.15^2) = {A:.3f} m2; T = M*g = {T:.1f} N")
print(f"P_ideal = T^1.5/sqrt(2*rho*A) = {Pid:.0f} W; P_shaft = 1.14*P_ideal/0.65 = {Psh:.0f} W; P_bus = Psh/0.83+30 = {Pbus:.0f} W")
print(f"hover t central {t_c:.2f} min; range {t_worst:.2f} (M_hi, FM .50, k 1.28, R .36) - {t_best:.2f} (M_lo, FM .65, k 1.0, R .38) [calc]")
print(f"sigma {sigma:.3f}; rpm central {rpm:.0f} (CT/sigma .10), range {rpm_lo:.0f}-{rpm_hi:.0f}; tip {Om*R_rot:.0f} m/s")
print(f"torque per rotor Q = (P_shaft/2)/Omega = {Q_rot:.2f} N m; bus current at 30 V ~{Pbus/30:.0f} A")
endur_score = 10 * min(t_c / 8, 1)

# ---------------------------------------------------------------- 3. THRUST MARGIN, CONTROL
Q_lim = 3.6                       # [repo] ESC limit (motor peak ~10 s); motor rated only 1.3 N m [repo body2 thermal]
Q_max = 0.85 * Q_lim
TW = Q_max / Q_rot
m_sh, e_long, e_cross = 0.55, 0.090, 0.045
M_long = m_sh * g * e_long
M_cross = m_sh * g * e_cross
M_ctrl = min(M_long, M_cross)
cg_trim_mm = m_sh * e_cross / M * 1000   # CG authority on the weak axis
print("\n=== 3. CONTROL ===")
print(f"TW = 0.85*3.6/{Q_rot:.2f} = {TW:.2f} [calc]")
print(f"M_ctrl long axis 0.55*9.81*0.090 = {M_long:.2f} N m; cross axis 0.55*9.81*0.045 = {M_cross:.2f} N m; per-axis min {M_ctrl:.2f}")
print(f"CG trim authority (weak axis) {cg_trim_mm:.1f} mm vs 1.5 mm needed [calc]")
yaw, landing = 1, 0               # yaw by differential rotor torque; takes off from and lands on the spinning lower pole
ctrl_score = min(10, 4 * min(M_ctrl / 0.44, 1) + 3 * min(max(TW - 1, 0) / 0.5, 1) + yaw + (2 if landing else 0))

# ---------------------------------------------------------------- 4. CENTRIFUGAL
m_blade = 0.060                   # [guessed] (sweep thin blade 45 g)
r_cg = R_BALL + blade_len / 2     # [calc] hinge at the rim
F_cf = m_blade * Om**2 * r_cg
F_cf_hi = 0.075 * omega_for(0.08, M_hi)**2 * r_cg
M_root = (T / 4) * (blade_len * 0.6)   # thrust moment on the bolt, lift centroid at 60 % span [guessed]
print("\n=== 4. CENTRIFUGAL ===")
print(f"F_cf = 0.060*{Om:.0f}^2*{r_cg:.2f} = {F_cf:.0f} N (75 g, CT/sigma .08, M_hi: {F_cf_hi:.0f} N); rim tie carries the pair")
print(f"thrust moment on each root bolt ~{M_root:.2f} N m")
cf_score = max(0, min(10, 10 * (1 - F_cf / 3000)))   # metal lug + aluminium ring path, no spinning electronics

# ---------------------------------------------------------------- 5. LEGS (five-bar, coaxial motors)
L1, L2 = 0.085, 0.160
def fk_ik(P):
    d = np.hypot(*P); phi = math.atan2(P[1], P[0])
    a = math.acos((L1**2 + d**2 - L2**2) / (2 * L1 * d))
    return np.array([phi + a, phi - a])
def torques(P, F):
    eps = 1e-6
    Jinv = np.zeros((2, 2))
    for j in range(2):
        dP = np.zeros(2); dP[j] = eps
        Jinv[:, j] = (fk_ik(P + dP) - fk_ik(P - dP)) / (2 * eps)
    J = np.linalg.inv(Jinv)
    return J.T @ F
W = M * g
Fz = W / 3                        # 3 feet down [brief]
z_foot = -0.175                   # hip on the band at the equator; lower pole 0.150 below + 25 mm clearance
worst, nominal = 0, None
for r in np.linspace(0.100, 0.114, 5):    # radial reach incl. +-55 mm fore-aft by hip yaw [calc]
    for fx in (-0.3 * Fz, 0.0, 0.3 * Fz):
        tau = np.abs(torques(np.array([r, z_foot]), np.array([fx, Fz])))
        if r == 0.100 and fx == 0.0:
            nominal = tau.max()
        worst = max(worst, tau.max())
yaw_tau = 0.3 * Fz * 0.114
TM = min(4.9 / worst, 4.9 / yaw_tau)      # STS3250 stall 4.9 N m [repo]
print("\n=== 5. LEGS ===")
print(f"W = {W:.1f} N, W/3 = {Fz:.1f} N; foot 100-114 mm out, 175 mm below hip; reach {math.hypot(0.114,0.175)*1000:.0f} of {(L1+L2)*1000:.0f} mm")
print(f"five-bar motor torque nominal {nominal:.2f}, worst (friction 0.3) {worst:.2f} N m; hip yaw {yaw_tau:.2f} N m; TM = {TM:.2f}")

r_foot, step, s_max = 0.130 + 0.100, 0.11, 0.025   # hip r 0.13 [guessed], step [guessed], body shift [guessed]
base_xy = {n: r_foot * np.array([math.cos(math.radians(a)), math.sin(math.radians(a))])
           for n, a in (("RF", -45), ("LF", 45), ("LH", 135), ("RH", -135))}
phase0 = {"LH": 0.0, "LF": 0.25, "RH": 0.5, "RF": 0.75}
def foot(n, t):
    p = (t - phase0[n]) % 1.0
    x = base_xy[n].copy()
    if p < 0.25:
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
ssm_min, ssm_noshift = 1e9, 1e9
for t in np.linspace(0.02, 0.98, 97):
    st = [foot(n, t)[0] for n in base_xy if foot(n, t)[1]]
    if len(st) != 3: continue
    ssm_min = min(ssm_min, max(sdist(c, st) for c in grid))
    ssm_noshift = min(ssm_noshift, sdist(np.zeros(2), st))
ssm_mm = ssm_min * 1000
v_walk = step / 2.2
print(f"SSM mid-stride, shift <= 25 mm: {ssm_mm:.1f} mm (no shift {ssm_noshift*1000:.1f} mm); v = 0.11/2.2 = {v_walk:.3f} m/s")
walk_score = 0 if ssm_mm <= 0 else 3 * min(TM / 2, 1) + 3 * min(ssm_mm / 30, 1) + 2 * min(3 / 3, 1) + 2 * min(v_walk / 0.10, 1)

# ---------------------------------------------------------------- 6. ROLLING (hemispheres = wheels, body = pendulum)
# In flight the body CG must sit on the axle (1.5 mm), so the only pendulum offset is the shifter.
T_pend = m_sh * g * e_long * 0.7
T_grip = 0.5 * g * 0.164 / 0.15
T_motor = 0.85 * 1.3              # 85 % of motor continuous (rated 1.3 N m [repo]); ESC 3.6 [repo]
T_drive = min(T_pend, T_grip, T_motor)
crr = 0.01
br = (T_drive - crr * M * g * R_BALL) / (M * g * R_BALL)
slope = math.degrees(math.asin(br)) if br > 0 else 0.0
out_rpm = 130                     # [concept]
v_top = out_rpm * 2 * math.pi / 60 * R_BALL
steer = 0.7
a_half = 0.020
r_rim = math.sqrt(R_BALL**2 - a_half**2)
track = 2 * (2 * math.pi * r_rim)            # two rim tracks (length; width cancels)
f_seam = 4 * chord / track                    # each of 4 blade roots crosses one rim track
s = 1 - min(f_seam / 0.3, 1)
m_add = 0.10 + 0.02               # extra stroke on the stage beyond flight need [guessed]; encoders
well = (R_BALL - r_rim) * 1000
tip_lat = g * a_half / r_rim
print("\n=== 6. ROLLING ===")
print(f"T_pend = 0.55*9.81*0.09*0.7 = {T_pend:.2f} N m; grip cap {T_grip:.2f}; motor cap {T_motor:.2f}; T_drive {T_drive:.2f}")
print(f"slope_max = asin(({T_drive:.2f}-0.01*{M:.2f}*9.81*0.15)/({M:.2f}*9.81*0.15)) = {slope:.1f} deg")
print(f"v_top = 130 rpm * 0.15 = {v_top:.2f} m/s; f_seam = 4*0.06/{track:.2f} = {f_seam:.3f}, s {s:.2f}; m_add {m_add:.2f} kg")
print(f"rim radius {r_rim*1000:.1f} mm, side-rest well {well:.1f} mm deep; lateral tip at {tip_lat:.1f} m/s2; axial CG tip-off at +-20 mm")
roll_score = 5 * min(slope / 10, 1) + 2 * min(v_top / 1.0, 1) + steer + s + (1 - min(m_add / 0.3, 1))

# ---------------------------------------------------------------- 7. ACTUATORS / RISK
acts = {"rotor/wheel motors": 2, "leg servos (4 x yaw + 2 five-bar)": 12,
        "blade opener + bolt servos": 2, "pack stage servos": 2}
N_act = sum(acts.values())
N_pass, N_slide, N_index, N_cross = 0, 0, 1, 1
risk = max(0, min(10, 10 - 0.3 * max(N_act - 10, 0) - N_pass - 1.5 * N_slide - N_index - 2 * N_cross))
print("\n=== 7. ACTUATORS ===")
print(acts, "N_act", N_act, "N_pass", N_pass, "N_slide", N_slide, "N_index", N_index, "N_cross", N_cross)

# ---------------------------------------------------------------- 8. BUILD
build = 10 - 1 - 2 - 1   # machined Al rim rings/lugs; printed hemisphere rotor with folding blades needs a spin rig; no stock FC
print("\n=== SCORES ===")
sc = {"Rolling": (roll_score, .18), "Walking": (walk_score, .18), "Endurance": (endur_score, .15),
      "Control": (ctrl_score, .12), "Transform risk": (risk, .12), "Centrifugal": (cf_score, .08),
      "Mass": (mass_score, .07), "Build": (build, .10)}
for k_, (v, w) in sc.items():
    print(f"  {k_:15s} {v:5.2f}  (w {w})")
print(f"  weighted total {sum(v*w for v, w in sc.values()):.2f} / 10")
