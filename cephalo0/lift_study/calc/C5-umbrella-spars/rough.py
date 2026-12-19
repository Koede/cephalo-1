"""C5-umbrella-spars rough estimate. Legs as rotor spars: thighs swing out as radial spars,
blades hinged at thigh tips, coax tip r 0.50 m. Peel-down eighths tuck at lower pole in flight.
Tags: [repo] cephalo0 notes / C1 rough.py, [calc] formula shown, [guessed] assumption, [looked-up] none used.
Run: python3 rough.py
"""
import math
RHO, G = 1.2, 9.81
PACK_WH, BUS_FIXED_W, ETA = 60.0, 30.0, 0.83

# ---------------- 1. MASS BUDGET (every split [guessed] unless noted) ----------------
items = {
 "upper dome shell (PETG, stays)":                         (0.42, "guessed"),
 "4 peel-down eighths (closed lower shell, 0.09 each)":    (0.36, "guessed"),
 "hub rings x2 + bearings (counter-rotating)":             (0.35, "guessed"),
 "4 thigh spars (CFRP tube + printed ends, 0.10 each)":    (0.40, "guessed"),
 "4 shins / knee links (0.06 each)":                       (0.24, "guessed"),
 "4 foil blades 0.26 m + fold hinge (0.07 each)":          (0.28, "guessed"),
 "12 leg servos STS3215 + horns (0.062 each)":             (0.744,"guessed; ~55 g bare is unverified, C1 used 0.069 each incl. horns [repo]"),
 "4 strut lock pins + drivers (0.02 each)":                (0.08, "guessed"),
 "2 flight outrunners":                                    (0.80, "repo C1 value"),
 "belts + pulleys":                                        (0.12, "guessed"),
 "2 ESCs + wiring (on core, not rotating)":                (0.20, "guessed (C1 0.30 incl housings)"),
 "mast + core bearings":                                   (0.30, "repo C1 value"),
 "pass-through / slip ring (stopped use only)":            (0.15, "guessed (C1 0.30)"),
 "control: XY moving-mass stage, 2 servos + rails":        (0.34, "guessed (C1 0.45)"),
 "pack 8S 2.7 Ah":                                         (0.44, "criteria value"),
 "avionics":                                               (0.20, "repo C1 value"),
 "ROLLING: latched slug (concept text)":                   (0.50, "guessed, concept text"),
 "ROLLING: slug rail + retract servo + latch":             (0.12, "guessed"),
 "ROLLING: rolling-band cap / contact ring":               (0.10, "guessed"),
}
M = sum(v for v, _ in items.values())
print("== MASS (kg) ==")
for k, (v, t) in items.items(): print(f"  {k:55s} {v:6.3f}  [{t}]")
print(f"  TOTAL M = {M:.3f} kg ; delta vs 5.3 = {M-5.3:+.2f} kg ; hover change at -1.19 min/kg [repo envelope] = {-1.19*(M-5.3):+.2f} min")
W = M * G

# ---------------- 2. HOVER ----------------
R_TIP, R_HUB_HOLE = 0.50, 0.24
A_EFF = math.pi * R_TIP**2                       # [calc] one coax disk, full circle
A_ANN = math.pi * (R_TIP**2 - R_HUB_HOLE**2)     # [calc] annulus swept by blades only (pessimistic sensitivity)
def hover(Mm, k, FM, wh=PACK_WH, A=A_EFF):
    T = Mm*G
    Pid = T**1.5/math.sqrt(2*RHO*A)
    Psh = Pid*k/FM
    bus = Psh/ETA + BUS_FIXED_W
    return T, Pid, Psh, bus, wh*3600/bus/60   # minutes
print(f"\n== HOVER == A_eff={A_EFF:.3f} m2, annulus {A_ANN:.3f} m2, T=W={W:.1f} N")
T, Pid, *_ = hover(M, 1, 1)
print(f" P_ideal = T^1.5/sqrt(2*1.2*A) = {T:.1f}^1.5/sqrt(2*1.2*{A_EFF:.3f}) = {Pid:.0f} W")
for FM in (0.55, 0.45, 0.60):
    for k in (1.0, 1.12, 1.28):
        T, Pid, Psh, bus, mn = hover(M, k, FM)
        print(f"   FM {FM:.2f} k {k:.2f}: shaft {Psh:6.0f} W bus {bus:6.0f} W  {mn:4.2f} min (60Wh)  {hover(M,k,FM,100)[4]:4.2f} min (100Wh)")
print(" annulus-area sensitivity (k 1.28):", {FM: round(hover(M,1.28,FM,A=A_ANN)[4],2) for FM in (0.45,0.55,0.60)}, "min on 60 Wh")
vi = math.sqrt(W/(2*RHO*A_EFF))
Cd, Aball = 0.47, math.pi*0.15**2
D1 = 0.5*RHO*vi**2*Cd*Aball
print(f" download on ball/eighths in wake: v_i={vi:.2f} m/s; D=0.5*rho*vi^2*Cd(0.47 guessed)*pi*0.15^2 = {D1:.2f} N; x1.4^2 wake contraction -> {D1*1.96:.2f} N ({D1/W*100:.1f}-{D1*1.96/W*100:.1f} % of W) [guessed Cd]")

# rotor speed and torque. Blade area per rotor: 2 blades x 0.26 m x chord. [guessed chord, CL]
def rotor(Mm, rpm=None, chord=0.065, CL=0.65, k=1.28, FM=0.55):
    T = Mm*G; Trot = T/2
    r_rms = math.sqrt(0.25*(R_TIP**4-R_HUB_HOLE**4)/(0.5*(R_TIP**2-R_HUB_HOLE**2)))  # area-weighted rms radius
    S = 2*0.26*chord
    if rpm is None:
        V = math.sqrt(Trot/(0.5*RHO*S*CL)); w = V/r_rms; rpm = w*60/(2*math.pi)
    w = rpm*2*math.pi/60
    Psh = hover(Mm, k, FM)[2]
    Q = Psh/2/w
    return rpm, w, Q, r_rms, S
rpm_b, w_b, Q_b, r_rms, S = rotor(M)
print(f"\n== ROTOR == r_rms {r_rms:.3f} m, blade area/rotor {S:.4f} m2 (chord 0.065 guessed, CL 0.65 guessed)")
print(f" rpm from blade-element T/2 = 0.5*rho*S*CL*(w*r_rms)^2 -> {rpm_b:.0f} rpm ; concept text says ~1150")
RPM = 1150.0
rpm, w, Q, *_ = rotor(M, RPM)
print(f" Using concept 1150 rpm: w={w:.1f} rad/s. Q per rotor = P_shaft(k1.28,FM0.55)/2/w = {Q:.2f} N m ; at k1.12: {hover(M,1.12,0.55)[2]/2/w:.2f}; concept text says 2.1 (not reproduced)")
for FM in (0.45,0.55,0.60):
    print(f"   FM {FM}: Q/rotor {hover(M,1.28,FM)[2]/2/w:.2f} N m at 1150 rpm")
# thrust margin: Q ~ T at fixed CL (P~T^1.5, w~T^0.5)
Qlim = 3.6
tm = Qlim/Q
Tmax = tm*W
print(f"\n== THRUST MARGIN ==\n Q ~ T (P~T^1.5, w~T^0.5). Tmax/W at 3.6 N m/rotor at the rotor shaft = 3.6/{Q:.2f} = {tm:.2f}; Tmax = {Tmax:.0f} N; Tmax/52N = {Tmax/52:.2f}")
BELT = 2.0   # [guessed] belt reduction motor->hub ring
tm_b = Qlim*BELT*0.95/Q
print(f" with {BELT:.0f}:1 belt [guessed], 3.6 N m at the motor -> {Qlim*BELT*0.95:.1f} N m at ring: Tmax/W = {tm_b:.2f}; but power limit: P at Tmax = P_h*tm^1.5 = {hover(M,1.28,0.55)[2]*tm_b**1.5:.0f} W shaft")
Pbus_lim = 33.6*50
print(f"   bus power for 1.3x thrust = {hover(M,1.28,0.55)[2]*1.3**1.5/ETA+30:.0f} W (~ {(hover(M,1.28,0.55)[2]*1.3**1.5/ETA+30)/29.6:.0f} A at 29.6 V) [calc]")
# rpm needed for Q to give 1.3 margin at 3.6 N m rotor shaft
w13 = hover(M,1.28,0.55)[2]/2/(Qlim/1.3); print(f" rpm needed so rotor-shaft margin = 1.3: {w13*60/2/math.pi:.0f} rpm (hinge loads scale x{(w13/w)**2:.2f})")

# ---------------- 3. CONTROL AUTHORITY ----------------
req = 0.3
m_pack = 0.44
tau_stage = m_pack*G*0.030
dQ = 0.10*Q*2        # +-10 % rotor torque differential [guessed]
print(f"\n== CONTROL ==\n roll/pitch: moving pack m g dx = {m_pack}*{G}*0.030 = {tau_stage:.3f} N m (repo C1 0.13); ratio to 0.3 = {tau_stage/req:.2f}")
print(f" yaw: differential torque +-10 % each rotor [guessed] = 2*0.10*{Q:.2f} = {dQ:.2f} N m; ratio {dQ/req:.2f} (thrust-neutral)")
print(f" build CG tolerance = {tau_stage/W*1000:.2f} mm (stage only)")
print(" rotating-joint crossings in flight: 0 powered paths (motors/ESC on core, belts to rings, pawls passive); 12 unpowered servos ride the rings; slip ring spins above 250-800 rpm rating unless lifted [repo] -> wear risk")
print(" attitude loops needing unvalidated model: 3 (roll, pitch moving-mass on a coax with CG 1.5 mm; yaw differential)")

# ---------------- 4. FLIGHT LOADS ----------------
print("\n== FLIGHT LOADS at %.0f rpm, w=%.1f rad/s ==" % (RPM, w))
m_blade, r_blade = 0.07, 0.24+0.13
F_blade = m_blade*w*w*r_blade
# strut root (hip-lift hinge): everything outboard of it
outboard = [(0.10,0.10+0.07,"thigh"),(0.06,0.17,"shin folded on thigh"),(0.07,r_blade,"blade"),(0.062,0.22,"knee servo"),(0.09,0.08,"eighth at pole end of shin")]
sum_mr = sum(m*r for m,r,_ in outboard)
F_root = w*w*sum_mr
print(f" blade hinge: F = {m_blade}*{w:.1f}^2*{r_blade} = {F_blade:.0f} N ({F_blade/1000:.2f} x 1000 N); x1.5 blade mass -> {1.5*F_blade:.0f} N")
print(f" strut root (hip-lift hinge): sum(m r) = {sum_mr:.4f} kg m -> F = {F_root:.0f} N ({F_root/1000:.2f} x 1000 N)")
for nm, F in (("blade hinge", F_blade), ("strut root", F_root)):
    print(f"   {nm}: 4 mm steel pin double shear = {F:.0f}/2/12.6 = {F/2/12.6:.0f} MPa")
print(f"   PETG insert SF ~ 1.7 x 1158 N / {F_root:.0f} N = {1.7*1158/F_root:.2f} [guessed scaling of repo SF 1.7 at 1158 N L0 bolts]")
# aero moment per thigh
T_b = W/4
r_cp = 0.75*(R_TIP**4-R_HUB_HOLE**4)/(R_TIP**3-R_HUB_HOLE**3)
M_blade_hinge = T_b*(r_cp-0.24)
M_hip = T_b*(r_cp-0.10)
w_flap = w
I_b = m_blade*0.26**2/3
beta = M_blade_hinge/(I_b*w*w + m_blade*0.24*0.13*w*w)
print(f" thrust per blade {T_b:.1f} N, CP radius {r_cp:.3f} m; blade-root moment {M_blade_hinge:.2f} N m; thrust moment at hip-lift axis {M_hip:.2f} N m (vs 1.9-3.1 unrated side load: {M_hip/3.1:.1f}-{M_hip/1.9:.1f}x)")
print(f" free-flap coning angle ~ {math.degrees(beta):.1f} deg [calc, rigid blade, offset hinge included]")
print(f" hip-yaw axis sees rotor drag moment Q/2 = {Q/2:.2f} N m per thigh if not locked (STS3215 rated 0.98) -> yaw needs its own lock (+4 pins)")
print(f" radial load {F_root:.0f} N on hip-lift shaft if servo shaft is the hinge: moment on shaft at 10 mm lever = {F_root*0.01:.1f} N m")

# ---------------- 5. WALKING ----------------
print("\n== WALKING (3-leg stance, CG shifted 40 mm toward support centre) ==")
Rf, shift, Rhip, h = 0.22, 0.04, 0.10, 0.22
d = Rf-Rhip
F_B = W*shift/Rf
F_AC = (W-F_B)/2
tau = F_AC*d + 0.3*F_AC*h
print(f" W={W:.1f} N; feet at r={Rf} m on 4 legs at 90 deg, 3 feet used; hip r {Rhip}, offset d={d:.2f}, hip height {h}")
print(f" F_B (on shift axis) = W*{shift}/{Rf} = {F_B:.1f} N ; F_A=F_C = (W-F_B)/2 = {F_AC:.1f} N")
print(f" tau = F*d + 0.3*F*h = {F_AC:.1f}*{d:.2f} + 0.3*{F_AC:.1f}*{h} = {tau:.2f} N m (direct drive, strut hinge = servo shaft, ratio 1)")
print(f" tau/0.98 = {tau/0.98:.2f} ; tau/2.94 = {tau/2.94:.2f} ; copper loss = ({tau:.2f}/1.09)^2*4.44 = {(tau/1.09)**2*4.44:.0f} W per servo")
need = tau/(0.8*0.98); print(f" reduction needed for 0.8 x rated: {need:.1f}:1 ; with 6:1 gear (+0.07 kg x4 guessed): tau {tau/6:.2f} N m = {tau/6/0.98:.2f} x rated, loss {(tau/6/1.09)**2*4.44:.1f} W; mass +0.28 -> M {M+0.28:.2f}")
# stability margin: 4 feet on circle r=Rf; support triangle (Rf,0),(0,Rf),(-Rf,0); CG nominally on the hypotenuse
m1 = shift; m2 = (Rf-shift)/math.sqrt(2)
print(f" static margin: CG on hypotenuse nominally; after 40 mm shift distance to hypotenuse = {m1*1000:.0f} mm, to other edges {m2*1000:.0f} mm -> margin {min(m1,m2)*1000:.0f} mm [calc]")
print(" DOF per leg: 3 controlled (hip yaw, hip lift, knee) + passive ankle")
stride, t_leg, t_shift = 0.08, 1.0, 0.5
cyc = 4*t_leg + 4*t_shift
print(f" crawl one leg at a time: stride {stride} m [guessed], 1.0 s per leg step + 0.5 s body shift x4 = {cyc:.1f} s/cycle [guessed] -> {stride/cyc*1000:.0f} mm/s; with 6:1 gear servo speed /6 -> cycle ~{4*t_leg*6/2+4*t_shift:.0f}+ s (slower)")

# ---------------- 6. ROLLING ----------------
R, CRR = 0.15, 0.01
m_off = 0.44+0.50; e = 0.10
Tc = m_off*e*G
s = math.asin(m_off*e/(M*R)); smax = s - CRR
print("\n== ROLLING ==")
print(f" offset mass m={m_off:.2f} kg (pack+slug) at e={e} m: drive torque T = m e g = {Tc:.2f} N m ; slope = asin(m e/(M R)) = {math.degrees(s):.2f} deg, with Crr 0.01 -> {math.degrees(smax):.2f} deg")
v = 2.0
Fres = CRR*W + 0.5*RHO*0.47*math.pi*R**2*v**2
print(f" top speed 2.0 m/s [guessed, pendulum swing limit]; resistance at 2 m/s = Crr*W + drag = {Fres:.2f} N -> {Fres*R:.3f} N m at contact = {Fres*R/Tc*100:.0f} % of pendulum torque; shell {v/R*60/2/math.pi:.0f} rpm, motor {v/R*60/2/math.pi*BELT:.0f} rpm at {BELT:.0f}:1 belt (<< no-load, so not motor-limited)")
a_lat = G*math.tan(smax); print(f" lean steering a_lat = g tan(slope) = {a_lat:.2f} m/s2 ; min turn radius at 1 m/s = {1/a_lat:.1f} m; NOT omnidirectional (single-axis drive + lateral pack shift)")
print(f" added mass 0.50+0.12+0.10 = 0.72 kg [guessed]; stage + flight motors + belts + hub reused: 6 of 7 rolling actuators reused (86 %), 1 new (slug servo/latch)")
print(f" seam step cost 4.3 N per 0.5 mm [criteria]; 0.3 mm guessed step -> ~{4.3*0.3/0.5:.1f} N per seam hit; seams crossing contact path per turn ~8 (4 eighth meridian seams + 4 thigh grooves) [guessed]; protrusions ~1 mm (lock-pin heads, hip bosses) [guessed]")
print(" retract slug to axis within 1.5 mm: needs a cone-locating latch; no prior art in sweeps -> unproven")
print(f" energy: roll {Fres*v:.1f} W vs hover bus {hover(M,1.28,0.55)[3]:.0f} W -> {hover(M,1.28,0.55)[3]/(Fres*v):.0f}x cheaper [calc, before motor loss]")

# ---------------- 7. RISK / BUILD ----------------
servos, motors, pins, stage, slug = 12, 2, 4, 2, 2
act = servos+motors+pins+stage+slug
unproven, rot_servos, single = 7, 12, 10
print("\n== RISK ==")
print(f" actuators = {servos} leg servos + {motors} flight motors + {pins} strut lock pins + {stage} stage servos + {slug} slug (servo + latch) = {act}")
print(" unproven (7): coax 0.5 m foil rotor with guessed FM 0.55; blade fold/unfold + hinge flap; thigh spar + lock pin under 1 kN; centrifugal pawls D6; 12 servos on spinning rings (balance, slip-ring pass-through); lower unit as roll body driven by flight motors; moving-mass hold of hover (reviewer: not yet held)")
print(f" rotating-frame electronics: 0 powered, {rot_servos} unpowered servos on rings (headline counts {rot_servos})")
print(" single points (10): 4 strut-root pin/hinge units, 2 flight motor chains, 2 belts, 1 stage, 1 slug latch")
print(f" risk index = {act} + 3*{unproven} + 3*{rot_servos} + 2*{single} = {act+3*unproven+3*rot_servos+2*single} ; if unpowered servos not counted: {act+3*unproven+2*single}")
print(" first killer test: whirl stand with one thigh+blade+servo+pin at 1150-1330 rpm (1.0-1.3 kN root, 350-470 N blade hinge, measure thrust, FM) ; and CAD stowage check of thigh+shin+blade+eighth in a 0.30 m ball")
parts, em, bench, tight = 42, 3, 6, 5
print(f"\n== BUILD == parts {parts}, custom EM {em} (pass-through, lock-pin driver, centrifugal pawl/latch), servo types 1 (STS3215; pins via cam), bench tests {bench}, tight steps {tight}")
print(f" build index = {parts}/10 + 3*{em} + 2*{bench} + {tight} = {parts/10+3*em+2*bench+tight:.1f}")
