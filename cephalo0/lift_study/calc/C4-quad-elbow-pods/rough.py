"""C4-quad-elbow-pods rough estimate.
Four 12 in folding props, one motor on each leg elbow, no axis rotor. Peel-down eighths hang below as landing gear.
Serial 3-DOF legs (hip yaw, hip lift, knee, passive ankle), spring-balanced hip, hip lock per leg. Sphero-style rolling carriage + slug.
Tags: [repo] project notes, [calc] computed here, [guessed] my assumption, [looked-up] none used (no web look-up done, no part spec invented).
Run: python3 rough.py
"""
import math
import numpy as np

RHO, G = 1.2, 9.81
PACK_WH, ETA, P_FIX = 60.0, 0.83, 30.0     # [brief recipe]
R_BALL = 0.15

# ------------------------------------------------------------ 1. MASS
BASE = 5.30                                  # [repo] start point
rem = [  # (what, kg, tag)
 ("remove 4 arm-blades with pocket servos (arms 1500 g)", -1.500, "[repo body2]"),
 ("remove rotor bands/hubs/locks (2741-1500-730 g)", -0.511, "[repo body2, calc]"),
 ("remove 2 axis motors", -0.730, "[repo body2]"),
 ("remove battery steering stage", -0.150, "[repo flight]"),
 ("remove mast, ESC decks, slip-ring brush carrier", -0.650, "[guessed]"),
]
add = [
 ("4 lower eighths, hollow PETG 2 mm, top open, 175 g each", 0.700, "[repo claws]"),
 ("12 leg servos STS3215-class at 60 g (55-69 g range)", 0.720, "[repo range, guessed 60 g]"),
 ("4 hip locks (latch + micro actuator)", 0.200, "[guessed]"),
 ("leg structure: hip brackets, 0.30 m CFRP thigh, parallelogram, shank, hanger, hip spring", 0.720, "[guessed]"),
 ("4 motor mount plates + prop fold hardware + rim pocket covers", 0.120, "[guessed]"),
 ("4 flight outrunners at 95 g", 0.380, "[guessed]"),
 ("4 ESCs at 30 g", 0.120, "[guessed]"),
 ("4 folding 12 in props at 25 g", 0.100, "[guessed]"),
 ("flex wiring across 3 hip joints x 4 legs", 0.100, "[guessed]"),
 ("rolling: gimbal cradle + carriage frame", 0.120, "[guessed]"),
 ("rolling: 2 gearmotors + wheels", 0.200, "[guessed]"),
 ("rolling: slug", 0.500, "[guessed]"),
 ("rolling: pendulum park latch", 0.040, "[guessed]"),
]
kept = BASE + sum(r[1] for r in rem)
M = kept + sum(a[1] for a in add)
M_roll = sum(a[1] for a in add if a[0].startswith("rolling"))
M_noroll = M - M_roll
print("=== 1. MASS ===")
print(f"base {BASE:.3f}  removals {sum(r[1] for r in rem):+.3f}  remaining core (shell dome, pack 0.44, avionics) {kept:.3f}")
for n, k, t in add: print(f"  {k:+.3f}  {n} {t}")
print(f"M total {M:.3f} kg; without rolling {M_noroll:.3f}; rolling {M_roll:.3f}; delta vs 5.3 = {M-BASE:+.3f} kg; hover change at -1.19 min/kg = {-1.19*(M-BASE):+.2f} min [calc]")
Mlo, Mhi = M - 0.35, M + 0.45            # [guessed] range
print(f"range {Mlo:.2f}-{Mhi:.2f} kg [guessed]")
W = M * G

# ------------------------------------------------------------ 2. HOVER
D_PROP = 12 * 0.0254                     # 12 in = 0.3048 m
A_ONE = math.pi * (D_PROP / 2) ** 2
A = 4 * A_ONE
print("\n=== 2. HOVER ===")
print(f"A_eff = 4*pi*(0.3048/2)^2 = {A:.3f} m2 (one prop {A_ONE:.4f})")
def hover(Mk, FM, k=1.0, wh=PACK_WH, extra_N=0.0):
    T = Mk * G + extra_N
    Pid = T ** 1.5 / math.sqrt(2 * RHO * A)
    Psh = k * Pid / FM
    bus = Psh / ETA + P_FIX
    return T, Pid, Psh, bus, wh * 60 / bus
T, Pid, Psh, bus, t60 = hover(M, 0.60)
print(f"T = {T:.1f} N; P_ideal {Pid:.0f} W; P_shaft (FM .60, k 1) {Psh:.0f} W; bus {bus:.0f} W; {t60:.2f} min on 60 Wh; {hover(M,0.60,wh=100)[4]:.2f} min on 100 Wh")
for FM in (0.45, 0.60):
    r = hover(M, FM)
    print(f"  sensitivity FM {FM:.2f}: shaft {r[2]:.0f} W bus {r[3]:.0f} W {r[4]:.2f} min (60 Wh) {hover(M,FM,wh=100)[4]:.2f} min (100 Wh)")
print(f"  at 5.3 kg (concept text): {hover(5.3,0.60)[4]:.2f} min FM .60, {hover(5.3,0.45)[4]:.2f} min FM .45")
print(f"  M range {Mlo:.2f}-{Mhi:.2f}: {hover(Mhi,0.60)[4]:.2f}-{hover(Mlo,0.60)[4]:.2f} min FM .60")
# download on the eighths hanging in the prop wake
vi = math.sqrt(T / (2 * RHO * A))
A_e, CD = math.pi * R_BALL ** 2 / 4, 1.0     # quarter-disc top face [repo claws 17670 mm2]; Cd guessed
def download(CDe, kw):
    return 4 * 0.5 * RHO * (kw * vi) ** 2 * CDe * A_e
Dn = download(CD, 1.4)
print(f"  induced velocity vi = sqrt(T/(2 rho A)) = {vi:.2f} m/s; wake at eighth 1.4*vi = {1.4*vi:.1f} m/s [guessed contraction]")
print(f"  DOWNLOAD on 4 eighths = 4*0.5*rho*(1.4 vi)^2*Cd*A_top = {Dn:.1f} N ({100*Dn/T:.0f} % of T), Cd 1.0 [guessed], A_top 0.01767 m2 [repo]; range Cd 0.5..1.17, wake 1.0..2.0 vi: {download(0.5,1.0):.1f}..{download(1.17,2.0):.1f} N")
rd = hover(M, 0.60, extra_N=Dn)
print(f"  with download: T = {rd[0]:.1f} N, bus {rd[3]:.0f} W, {rd[4]:.2f} min (60 Wh), FM .45: {hover(M,0.45,extra_N=Dn)[4]:.2f} min")
# rpm and torque (12 in prop, CT 0.11 on n [guessed])
CT = 0.11
def rpm_for(Tp): return 60 * math.sqrt(Tp / (CT * RHO * D_PROP ** 4))
Tp = T / 4
rpm_h = rpm_for(Tp); om_h = rpm_h * 2 * math.pi / 60
Qp = (Psh / 4) / om_h
print(f"  per prop T {Tp:.1f} N; rpm = 60*sqrt(T/(CT rho D^4)) = {rpm_h:.0f} (CT .11 guessed); shaft/prop {Psh/4:.0f} W; torque {Qp:.3f} N m")

# ------------------------------------------------------------ 3. THRUST MARGIN + CONTROL
print("\n=== 3. THRUST MARGIN ===")
P_PK, FM_PK = 600.0, 0.50                 # motor peak shaft W [guessed class]; FM derated at peak [guessed]
def Tprop(P, FM): return (P * FM) ** (2 / 3) * (2 * RHO * A_ONE) ** (1 / 3)
Tmax_m = 4 * Tprop(P_PK, FM_PK)
P_bus_pack = 30 * 2.7 * 26.0              # 30 C [guessed], 26 V sagged [guessed]
P_sh_pack = (P_bus_pack - P_FIX) * ETA / 4
Tmax_p = 4 * Tprop(P_sh_pack, FM_PK)
print(f"motor peak {P_PK:.0f} W shaft each (guessed class): Tmax = 4*(P*FM)^(2/3)*(2 rho A1)^(1/3) = {Tmax_m:.0f} N; Tmax/W = {Tmax_m/W:.2f}; Tmax/52 N = {Tmax_m/52:.2f}")
print(f"pack 30 C (81 A x 26 V = {P_bus_pack:.0f} W bus) gives {P_sh_pack:.0f} W/prop: Tmax = {Tmax_p:.0f} N; Tmax/W = {Tmax_p/W:.2f}; Tmax/52 N = {Tmax_p/52:.2f}")
rpm_pk = rpm_for(Tmax_m / 4)
print(f"rpm at peak {rpm_pk:.0f}; bus at peak = {4*P_PK/ETA+P_FIX:.0f} W = {(4*P_PK/ETA+P_FIX)/26:.0f} A at 26 V = {(4*P_PK/ETA+P_FIX)/26/2.7:.0f} C (pack limit is the real limit)")
# control authority: X frame, props at r_e = 0.31 m, azimuth 45 deg
r_e = 0.31; arm = r_e * math.cos(math.radians(45))
req = 0.3
def roll_auth(frac): return 4 * frac * (W / 4) * arm       # left pair +, right pair -
print(f"props at r {r_e} m, azimuth 45 deg: roll/pitch lever {arm:.3f} m")
for fr in (0.05, 0.20):
    print(f"  roll/pitch authority at +-{fr*100:.0f} % differential = 4*{fr}*(W/4)*{arm:.3f} = {roll_auth(fr):.2f} N m = {roll_auth(fr)/req:.1f} x 0.3")
auth_rp = roll_auth(0.20)
yaw = lambda d: 4 * Qp * d
print(f"  yaw authority = 4*Q*d: d 0.05 (10 % torque difference) {yaw(0.05):.3f} N m; d 0.20 {yaw(0.20):.3f} N m = {yaw(0.20)/req:.2f} x 0.3 (weak axis, Q = {Qp:.3f} N m)")
print(f"  required 0.104 + 0.09 + 30 % = {(0.104+0.09)*1.3:.2f} N m [brief 0.3]")
print(f"  build CG tolerance = authority/(M g): {auth_rp/W*1000:.0f} mm at +-20 % ({roll_auth(0.05)/W*1000:.0f} mm at +-5 %); required 0.3 -> {req/W*1000:.1f} mm")
print("  rotating-joint crossings: 0 slip rings; 12 conductors (4 legs x DC+, DC-, signal) cross 3 limited-rotation hip joints each (flex wire)")
print("  loops needing an unvalidated model: 1 (leg/lock compliance and backlash with prop on the elbow)")

# ------------------------------------------------------------ 4. LOADS IN FLIGHT
print("\n=== 4. FLIGHT LOADS ===")
m_bl, r_cg_bl = 0.012, 0.07                # one blade of a 25 g 12 in folding prop [guessed]
F_h = m_bl * om_h ** 2 * r_cg_bl
om_pk = rpm_pk * 2 * math.pi / 60
F_pk = m_bl * om_pk ** 2 * r_cg_bl
print(f"folding-prop blade root: F = m w^2 r = 0.012*{om_h:.0f}^2*0.07 = {F_h:.0f} N hover ({F_h/1000:.2f} x 1000 N); {F_pk:.0f} N at peak rpm {rpm_pk:.0f}")
print(f"  4 mm steel pin double shear = F/2/12.6 = {F_h/2/12.6:.1f} MPa hover, {F_pk/2/12.6:.1f} MPa peak")
lever = r_e - R_BALL
M_h = Tp * lever
M_pk = Tmax_m / 4 * lever
print(f"thrust moment on hip-lift axis = T_prop*(0.31-0.15) = {Tp:.1f}*{lever:.2f} = {M_h:.2f} N m hover; {M_pk:.2f} N m at peak (unrated side load 1.9-3.1 N m; STS3215 stall 2.94)")
lock_r = 0.025
print(f"hip lock pin at {lock_r*1000:.0f} mm arm [guessed]: {M_h/lock_r:.0f} N hover, {M_pk/lock_r:.0f} N peak; 4 mm pin shear {M_pk/lock_r/2/12.6:.1f} MPa peak")
cap_insert = 1.7 * 1100                    # [calc] repo SF 1.7 at about 1100 N load -> ~1870 N capacity (assumed)
print(f"PETG insert capacity ~ {cap_insert:.0f} N [calc from repo SF 1.7 at ~1100 N, assumed]; SF at lock peak load = {cap_insert/(M_pk/lock_r):.1f}, hover {cap_insert/(M_h/lock_r):.1f}")
print(f"hip-yaw axis sees prop reaction torque {Qp:.2f} N m hover, {Qp*(Tmax_m/4/Tp)**1.5:.2f} N m peak [calc, Q ~ T^1.5] -> yaw also needs the lock")
print("servo shaft flight load if the lock is open or slips: lift axis as above; with a rigid lock about 0")

# ------------------------------------------------------------ 5. LEGS (3-leg stance, 40 mm shift)
print("\n=== 5. WALKING ===")
r_f = r_e                                   # foot under the elbow
a = r_f / math.sqrt(2)
feet = {"P1": np.array([a, a]), "P2": np.array([-a, a]), "P3": np.array([-a, -a])}   # leg at (a,-a) lifted
def edist(c, A_, B_, O_):
    e = B_ - A_; n = np.array([-e[1], e[0]]) / np.linalg.norm(e)
    if np.dot(O_ - A_, n) < 0: n = -n
    return float(np.dot(c - A_, n))
def stance(shift_mm):
    cen = sum(feet.values()) / 3
    u = cen / np.linalg.norm(cen)
    cg = u * shift_mm / 1000
    P = list(feet.values())
    m = min(edist(cg, P[i], P[(i + 1) % 3], P[(i + 2) % 3]) for i in range(3))
    # statics: 3 vertical forces
    Amat = np.array([[1, 1, 1], [P[0][0], P[1][0], P[2][0]], [P[0][1], P[1][1], P[2][1]]])
    F = np.linalg.solve(Amat, np.array([W, W * cg[0], W * cg[1]]))
    return cg, m * 1000, F
cg0, m0, F0 = stance(0)
cg, marg, F = stance(40)
print(f"no shift: CG on the P1-P3 diagonal, margin {m0:.1f} mm (square footprint, CG at centre)")
print(f"40 mm shift: margin {marg:.1f} mm; foot loads {np.round(F,1)} N (W = {W:.1f} N, fractions {np.round(F/W,3)})")
Fw = float(max(F))
H, off = 0.25, r_f - R_BALL                 # hip height [guessed], horizontal hip-to-foot [calc]
tau = Fw * off + 0.3 * Fw * H
nom = (W / 4) * off + 0.3 * (W / 4) * H
spring = 0.8 * nom                           # spring balances 80 % of 4-leg standing torque [guessed]
tau_s = tau - spring
cl = lambda t: (t / 1.09) ** 2 * 4.44
print(f"worst leg F = {Fw:.1f} N; tau = F*{off:.2f} + 0.3*F*{H:.2f} = {tau:.2f} N m (no reduction)")
print(f"  4-leg nominal torque {nom:.2f} N m; spring balance 80 % = {spring:.2f} N m [guessed]; servo sees {tau_s:.2f} N m")
print(f"  ratio to 0.98 rated: {tau_s/0.98:.2f}; to 2.94 stall: {tau_s/2.94:.2f}; copper loss = (tau/1.09)^2*4.44 = {cl(tau_s):.1f} W per servo")
for lab, tt in (("no spring", tau), ("spring + 2:1 reduction [sens.]", tau_s / 2)):
    print(f"  sens. {lab}: {tt:.2f} N m, {tt/0.98:.2f} x rated, {tt/2.94:.2f} x stall, {cl(tt):.1f} W")
# narrower walking stance with props folded
for rf2 in (0.25, 0.22):
    a2 = rf2 / math.sqrt(2); Pn = [np.array([a2, a2]), np.array([-a2, a2]), np.array([-a2, -a2])]
    cen = sum(Pn) / 3; cg2 = cen / np.linalg.norm(cen) * 0.04
    Am = np.array([[1, 1, 1], [Pn[0][0], Pn[1][0], Pn[2][0]], [Pn[0][1], Pn[1][1], Pn[2][1]]])
    F2 = np.linalg.solve(Am, np.array([W, W * cg2[0], W * cg2[1]]))
    o2 = rf2 - R_BALL
    t2 = max(F2) * o2 + 0.3 * max(F2) * H
    nom2 = (W / 4) * o2 + 0.3 * (W / 4) * H
    ts2 = t2 - 0.8 * nom2
    print(f"  narrow walking stance r_foot {rf2}: F {max(F2):.1f} N, tau {t2:.2f}, with spring {ts2:.2f} N m = {ts2/0.98:.2f} x rated, {ts2/2.94:.2f} x stall")
stride, t_cycle = 0.12, 3.2
print(f"crawl: stride {stride} m (hip yaw +-{math.degrees(math.asin(stride/2/off)):.0f} deg on a {off:.2f} m thigh), cycle 4 x (0.5 s swing + 0.3 s shift) = {t_cycle} s [guessed]; v = {stride/t_cycle:.3f} m/s [calc]")
print("DOF per leg: 3 controlled (hip yaw, hip lift, knee); ankle passive")

# ------------------------------------------------------------ 6. ROLLING
print("\n=== 6. ROLLING ===")
crr = 0.01
e_pack, e_slug, e_cr = 0.08, 0.11, 0.09
m_pack, m_slug, m_cr = 0.44, 0.50, 0.12 + 0.20 * 0.5   # cradle+carriage + half of drive motors on the pendulum [guessed]
me = m_pack * e_pack + m_slug * e_slug + m_cr * e_cr
m_pen = m_pack + m_slug + m_cr
T_drive = me * G
slope = math.degrees(math.asin(max(me / (M * R_BALL) - crr, 0)))
print(f"pendulum mass {m_pen:.2f} kg; m*e = {me:.4f} kg m (pack {m_pack}@{e_pack}, slug {m_slug}@{e_slug}, cradle {m_cr:.2f}@{e_cr}) [guessed offsets]")
print(f"T = m e g = {T_drive:.2f} N m; max slope = asin(m e/(M R) - Crr) = {slope:.1f} deg (concept claim 7-10 deg)")
r_w, rpm_w = 0.02, 500.0                   # wheel radius, wheel no-load rpm [guessed]
v_top = rpm_w * 2 * math.pi / 60 * r_w * R_BALL / 0.147
th_ss = math.degrees(math.asin((crr * M * G * R_BALL) / T_drive))
print(f"top speed (wheel 500 rpm no load, r_w 20 mm, shell inner R 0.147) = {v_top:.2f} m/s [guessed motors]; steady pendulum angle for Crr {th_ss:.1f} deg (swing limit not binding)")
print("steering: two-wheel carriage turns in place (min radius ~0), then rolls any heading; not strictly holonomic [guessed, Sphero-style]")
print(f"added mass {M_roll:.2f} kg (pack 0.44 reused, not counted); reuse of flight/leg actuators 0 of 2 gearmotors (0 %)")
seam_cross = 2 + 2 + 0.5
print(f"seams: step ~0.3 mm [guessed], limit 0.15 mm [repo]; 0.5 mm costs 4.3 N [repo]; crossings per turn ~{seam_cross:.1f} (equator 2, eighth meridians ~2, rim pockets ~0.5) [guessed]; 4 rim-pocket bumps ~3 mm [guessed]")
print(f"retract to axis: gimbal park, tolerance needed {auth_rp/W*1000:.0f} mm (diff thrust) vs 1.5 mm repo limit; park to ~2 mm is enough")

# ------------------------------------------------------------ 7. ACTUATORS / RISK / BUILD
print("\n=== 7. ACTUATORS ===")
act = {"leg servos": 12, "hip locks": 4, "flight motors": 4, "rolling gearmotors": 2, "pendulum park latch": 1}
N_act = sum(act.values()); N_unp = 6; N_rot = 0; N_sp = 8
risk = N_act + 3 * N_unp + 3 * N_rot + 2 * N_sp
print(act, "total", N_act)
print(f"unproven {N_unp}: elbow prop FM + download, hip lock under thrust moment, parallelogram motor level + pocket stow, spring-balanced hip, pendulum on seamed peel shell, leg compliance in the attitude loop")
print(f"rotating-frame electronics {N_rot}; single points {N_sp} (4 motor+ESC, 4 hip locks; FC and pack common to all)")
print(f"risk index = {N_act} + 3*{N_unp} + 3*{N_rot} + 2*{N_sp} = {risk}")
print("\n=== 8. BUILD ===")
parts, cem, types, bench, tight = 30, 3, 3, 5, 4
bi = parts / 10 + 3 * cem + 2 * bench + tight
print(f"parts {parts}, custom electromech {cem}, servo types {types}, bench tests {bench}, tight steps {tight}: index = {parts}/10 + 3*{cem} + 2*{bench} + {tight} = {bi:.1f}")
