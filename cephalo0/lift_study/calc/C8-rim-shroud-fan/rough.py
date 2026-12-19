"""C8-rim-shroud-fan rough estimate. Cephalo-0 lift study.
Tags: [calc] formula+inputs shown, [repo] from project files, [guessed] my assumption, [looked-up] none used.
Run: python3 rough.py
"""
import math
RHO, G = 1.2, 9.81
R_BALL = 0.15

# ---------------- 1. MASS BUDGET (kg) ----------------
mass = [
 ("upper dome shell 2 mm PETG hollow half sphere", 2*math.pi*R_BALL**2*0.002*1270, "calc 2 pi R^2 x 2 mm x 1270 kg/m3"),
 ("4 lower eighths, hollow 2 mm walls (4 x 0.217)", 4*0.217, "repo claws.md R3 217 g closed"),
 ("equator band, 4 segments, 80 mm x 2 mm", 2*math.pi*R_BALL*0.08*0.002*1270, "calc"),
 ("4 gap-filler plates (band opens 0.15->0.22 m)", 0.08, "guessed"),
 ("rim motor: magnet ring + winding", 0.40, "calc (concept)"),
 ("fan rotor hub/ring + sleeve", 0.12, "guessed"),
 ("6 fan blades x 25 g (CFRP/PETG)", 6*0.025, "guessed"),
 ("stator swirl vanes in band", 0.08, "guessed"),
 ("ring bearing / guide rollers", 0.06, "guessed"),
 ("4 band-lift arms (4 x (55 g servo + 35 g arm))", 4*(0.055+0.035), "repo servo 55 g + guessed arm"),
 ("blade-fold servo + ring", 0.10, "guessed"),
 ("12 leg servos STS3215 x 55 g", 12*0.055, "repo"),
 ("leg links, hip/knee brackets, toggle links (4 x 0.12)", 4*0.12, "guessed"),
 ("ESC for rim drive", 0.10, "guessed"),
 ("4 exit flaps + micro servos", 0.09, "guessed"),
 ("moving-mass XY stage hardware (+-60 mm)", 0.18, "repo 150 g mech widened, guessed"),
 ("battery pack 8S 2.7 Ah", 0.44, "repo"),
 ("avionics", 0.15, "guessed"),
 ("wiring + fasteners + inserts", 0.15, "guessed"),
 ("latched slug (rolling pendulum + flight trim mass)", 0.50, "guessed (concept)"),
 ("core/rotor clutch + core frame", 0.12, "guessed"),
 ("8 latches (4 eighth, 4 band) with drivers", 0.12, "guessed"),
 ("structure margin", 0.20, "guessed"),
]
M = sum(m for _, m, _ in mass)
print("== MASS ==")
for n, m, t in mass: print(f"  {m:6.3f}  {n}  [{t}]")
print(f"  TOTAL M = {M:.2f} kg;  delta vs 5.3 = {M-5.3:+.2f} kg;  repo-slope hover change = {-1.19*(M-5.3):+.2f} min [calc -1.19 min/kg]")
W = M*G
print(f"  W = M g = {W:.1f} N")

# ---------------- 2. HOVER ----------------
def hover(r, FM, k=1.0, sigma=1.1, Wh=60.0, T=None, hub=0.0):
    T = W if T is None else T
    A = math.pi*(r**2-hub**2)*sigma
    Pid = T**1.5/math.sqrt(2*RHO*A)
    Psh = Pid*k/FM
    Pbus = Psh/0.83+30
    return A, Pid, Psh, Pbus, Wh*3600/Pbus/60
print("\n== HOVER (T=Mg, sigma 1.1, k=1) ==")
TIP = 110.0
res = {}
for r in (0.22, 0.25):
    for FM in (0.45, 0.55, 0.60):
        A, Pid, Psh, Pb, mn = hover(r, FM)
        mn100 = hover(r, FM, Wh=100)[4]
        om = TIP/r; rpm = om*60/2/math.pi; Q = Psh/om
        res[(r, FM)] = (Psh, Q, mn)
        print(f" r={r} FM={FM}: A_eff={A:.4f} Pideal={Pid:.0f} Pshaft={Psh:.0f} Pbus={Pb:.0f} W  {mn:.2f} min (60Wh) {mn100:.2f} min (100Wh); at tip {TIP:.0f} m/s: {rpm:.0f} rpm Q={Q:.2f} N m")
# what FM would the concept's 3.8-4.3 min need?
for r in (0.22, 0.25):
    for target in (3.8, 4.3):
        Pbus = 60*3600/(target*60); Psh = (Pbus-30)*0.83
        Pid = hover(r, 1.0)[1]
        print(f" implied FM for {target} min at r={r}: {Pid/Psh:.2f}")
# download from wake on the ball (list as a separate figure)
Ae = 1.1*math.pi*0.22**2
ve = math.sqrt(W/(RHO*Ae)); q = 0.5*RHO*ve**2
D = 0.4*q*math.pi*R_BALL**2
print(f" duct exit v={ve:.1f} m/s q={q:.0f} Pa (repo wake est 151 Pa); download D=Cd q A, Cd 0.4 [guessed], A=pi 0.15^2 -> {D:.1f} N ({D/W*100:.1f} % of W)")
for Dd in (D, 15.0):
    print(f"   endurance with T=W+{Dd:.1f} N, r=0.22, FM 0.55: {hover(0.22,0.55,T=W+Dd)[4]:.2f} min; r=0.25: {hover(0.25,0.55,T=W+Dd)[4]:.2f} min")
print(f"   annulus check (hub r 0.04): r=0.22 FM0.55 {hover(0.22,0.55,hub=0.04)[4]:.2f} min")

# ---------------- 3. THRUST MARGIN ----------------
print("\n== THRUST MARGIN ==")
Psh, Qh, _ = res[(0.22, 0.55)]
for Qmax, name in ((2.8, "rim motor 2.8 N m [calc, idealised]"), (3.6, "ESC/3.6 N m convention [repo]")):
    Tmax = W*Qmax/Qh   # fixed-pitch fan, T proportional to Q
    print(f" {name}: Q_hover={Qh:.2f} N m ({Qh/Qmax*100:.0f} % of limit); Tmax={Tmax:.1f} N; Tmax/W={Tmax/W:.2f}; Tmax/52 N={Tmax/52:.2f}  [calc T_max = W x Qmax/Qh]")
for FM in (0.45, 0.60):
    Qx = res[(0.22, FM)][1]; print(f"   FM {FM}: Q_hover={Qx:.2f} N m, Tmax/W at 2.8 N m = {2.8/Qx:.2f}")
# faster fan option: tip 150 m/s
om2 = 150/0.22; Q2 = Psh/om2
print(f" option tip 150 m/s: {om2*60/2/math.pi:.0f} rpm, Q_hover={Q2:.2f}, Tmax/W at 2.8 = {2.8/Q2:.2f}; centrifugal x{(150/110)**2:.2f}")
# rim motor
print(f" rim motor check: T=sigma 2 pi R^2 L = 2600 x 2pi x 0.13^2 x 0.01 = {2600*2*math.pi*0.13**2*0.01:.2f} N m; copper at Q_hover ~ 11 W x (Q/2.8)^2 = {11*(Qh/2.8)**2:.1f} W [calc]")
# control authority
mst = 0.44+0.15+0.50   # pack + avionics + slug on the stage
au_mm = mst*G*0.06
ve2 = ve
Sflap, CL, arm = 6e-4, 1.0, 0.20
Mflap = q*Sflap*CL*arm
pair = 2*Mflap/2  # one pair (two flaps in differential) -> use 1 flap equivalent each side; keep simple
print(f" moving mass: {mst:.2f} kg x g x 0.06 m = {au_mm:.3f} N m ; ratio to 0.3 = {au_mm/0.3:.2f}")
print(f" flap: q S CL arm = {q:.0f} x 6e-4 x 1.0 x 0.20 = {Mflap:.3f} N m each; pair (differential) {2*Mflap:.3f}; repo claims 0.13 per pair")
roll = au_mm+2*Mflap
Fflap = q*Sflap*CL
yaw = 4*Fflap*arm
print(f" roll/pitch authority = {roll:.3f} N m ({roll/0.3:.2f} x 0.3); yaw (4 flaps tangential, F={Fflap:.3f} N, arm 0.2) = {yaw:.3f} N m ({yaw/0.3:.2f} x 0.3). Net rim-fan swirl torque cancelled by stator vanes.")
print(f" build CG tolerance = authority/(M g) = {roll/W*1000:.1f} mm (roll/pitch); yaw n/a")
Irot = 0.18*0.13**2 + 0.15*0.13**2 + 0.12*0.10**2
omh = TIP/0.22
print(f" rotor inertia ~{Irot:.4f} kg m2 [guessed masses], H = I w = {Irot*omh:.2f} N m s [calc]; gyro torque at 0.5 rad/s pitch rate = {Irot*omh*0.5:.2f} N m")

# ---------------- 4. CENTRIFUGAL / FLIGHT LOADS ----------------
print("\n== FLIGHT LOADS ==")
mb, rcg = 0.025, 0.13
Fb = mb*omh**2*rcg
print(f" blade root: m={mb} kg, r_cg={rcg} m, w={omh:.0f} rad/s ({omh*60/2/math.pi:.0f} rpm) -> F={Fb:.0f} N = {Fb/1000:.2f} x 1000 N baseline")
print(f"   4 mm steel pin double shear = F/2/12.6 = {Fb/2/12.6:.1f} MPa; PETG insert SF scaled from repo 1.7 @1000 N = {1.7*1000/Fb:.2f}")
mring = 0.18; Rm = 0.13
Fh = mring*omh**2*Rm/(2*math.pi)
print(f" magnet-ring hoop tension (0.18 kg at R 0.13): m w^2 R/2pi = {Fh:.0f} N in the sleeve; surface speed {omh*Rm:.0f} m/s")
arm_load = W/4; moment = arm_load*0.07
print(f" band-lift arm: axial {arm_load:.1f} N each, offset 0.07 m [guessed] -> {moment:.2f} N m on arm servo shaft if not latched (vs 1.9-3.1 unrated)")
eig_drag = D/4*0.10
print(f" leg servo shafts in flight: eighths latched closed; wake drag moment about hip ~ D/4 x 0.10 m = {eig_drag:.2f} N m (locked, so servo ~0)")

# ---------------- 5. LEG SERVO TORQUE, STABILITY, CRAWL ----------------
print("\n== WALKING (3-leg stance, CG shifted 40 mm) ==")
rf, rh, Hh = 0.24, 0.15, 0.24   # foot radius, hip radius, hip height [guessed]
feet = [(0, rf), (-rf, 0), (0, -rf)]     # leg at +x lifted
cg = (-0.04, 0.0)
# statics
# sum F = W; sum F x = W cgx; sum F y = W cgy
import itertools
def solve3(A, b):
    import copy
    n=3; M_=[A[i][:]+[b[i]] for i in range(n)]
    for i in range(n):
        p=max(range(i,n), key=lambda r: abs(M_[r][i])); M_[i],M_[p]=M_[p],M_[i]
        for r in range(n):
            if r!=i:
                f=M_[r][i]/M_[i][i]
                for c in range(i,n+1): M_[r][c]-=f*M_[i][c]
    return [M_[i][n]/M_[i][i] for i in range(n)]
A=[[1,1,1],[f[0] for f in feet],[f[1] for f in feet]]
F = solve3(A,[W,W*cg[0],W*cg[1]])
print(f" foot loads (N): {[round(x,1) for x in F]}  worst = {max(F):.1f} N = {max(F)/W:.3f} W  [calc statics]")
Fw = max(F); off = rf-rh
tau_raw = Fw*off + 0.3*Fw*Hh
print(f" raw hip-lift tau = F x (r_foot-r_hip) + 0.3 F H = {Fw:.1f} x {off:.2f} + 0.3 x {Fw:.1f} x {Hh:.2f} = {tau_raw:.2f} N m")
ratio = 0.18/1.95
tau = tau_raw*ratio
print(f" with A6 toggle (servo holds {ratio*100:.1f} % [repo 0.18/1.95]): tau = {tau:.2f} N m; /0.98 = {tau/0.98:.2f}; /2.94 = {tau/2.94:.2f}; copper = (tau/1.09)^2 x 4.44 = {(tau/1.09)**2*4.44:.2f} W")
print(f"   without toggle: tau/0.98 = {tau_raw/0.98:.2f}, /2.94 = {tau_raw/2.94:.2f}, copper {(tau_raw/1.09)**2*4.44:.0f} W")
# margin: distance from CG to edges of triangle
def dist_edge(p, a, b):
    ax,ay=a; bx,by=b; px,py=p
    dx,dy=bx-ax,by-ay
    return abs(dx*(ay-py)-(ax-px)*dy)/math.hypot(dx,dy)
edges=[(feet[0],feet[1]),(feet[1],feet[2]),(feet[2],feet[0])]
marg=min(dist_edge(cg,a,b) for a,b in edges)
print(f" static margin = {marg*1000:.1f} mm  [calc]")
mleg = 0.217+0.12+0.055+0.055
print(f" unloaded leg lift torque ~ m_leg g L = {mleg:.2f} x 9.81 x 0.12 = {mleg*G*0.12:.2f} N m ({mleg*G*0.12/0.98:.2f} of rated)")
stride = 2*(rf-rh)*math.sin(math.radians(35))
tleg = 0.5+0.7+0.5+0.8
cyc = 4*tleg
print(f" stride = 2 x {rf-rh:.2f} x sin35 = {stride:.3f} m; per leg 0.5 lift+0.7 swing+0.5 lower+0.8 body shift = {tleg:.1f} s [guessed]; cycle {cyc:.1f} s -> {stride/cyc*100:.2f} cm/s")

# ---------------- 6. ROLLING ----------------
print("\n== ROLLING ==")
m_off, e = mst, 0.06
Troll = m_off*e*G
a = 0.0
x = m_off*e/(M*R_BALL)
alpha_nocrr = math.degrees(math.asin(x))
# solve sin a + Crr cos a = x
Crr = 0.01
alpha = math.degrees(math.asin(x/math.sqrt(1+Crr**2)) - math.atan(Crr))
alpha45 = math.degrees(math.asin(x*math.sin(math.radians(45))/math.sqrt(1+Crr**2)) - math.atan(Crr))
print(f" T = m e g = {m_off:.2f} x {e} x 9.81 = {Troll:.2f} N m (of 2.8 N m rim motor = {Troll/2.8*100:.0f} %; concept said 0.8-0.9)")
print(f" max slope: asin(m e/(M R)) = asin({x:.4f}) = {alpha_nocrr:.1f} deg; with Crr 0.01 = {alpha:.1f} deg at 90 deg swing, {alpha45:.1f} deg at 45 deg swing limit")
Fdrive = Troll/R_BALL
print(f" drive force at contact = T/R = {Fdrive:.1f} N; Crr drag {Crr*W:.2f} N; a 0.15 mm seam step ~ {4.3*0.15/0.5:.1f} N pull (linear scale of repo 0.5 mm = 4.3 N [guessed scaling])")
Tpend45 = Troll*math.sin(math.radians(45)); Troll_res = Crr*W*R_BALL
cdA = 0.47*math.pi*R_BALL**2
vdrag = math.sqrt((Tpend45-Troll_res)/(0.5*RHO*cdA*R_BALL))
print(f" drag-limited speed at 45 deg swing: sqrt((T sin45 - Crr M g R)/(0.5 rho CdA R)) = {vdrag:.1f} m/s [calc]; practical pendulum-dynamics cap 2-3 m/s [guessed]")
v=3.0; Proll = (Crr*W+0.5*RHO*cdA*v**2)*v+30
print(f" roll power at 3 m/s = {Proll:.0f} W incl 30 W fixed; hover bus {res[(0.22,0.55)][0]/0.83+30:.0f} W; ratio {(res[(0.22,0.55)][0]/0.83+30)/Proll:.0f}x [calc]")
# steering with fallback axial slug offset
dx_ax = 0.04
phi = math.degrees(math.atan2(0.5*dx_ax, m_off*e))
print(f" steering: stage is XY normal to the axle, so NO axial offset in baseline -> no turning. Fallback axial slug +-40 mm: tilt phi=atan(0.5x0.04/{m_off*e:.3f})={phi:.1f} deg, min turn radius R/tan(phi) = {R_BALL/math.tan(math.radians(phi)):.2f} m, non-holonomic, contact leaves the 80 mm band")
added = 0.50+0.12
print(f" added rolling mass: slug 0.50 + clutch 0.12 = {added:.2f} kg (0.12 if slug counted as flight trim); reuse by mass = {(0.40+0.18+0.44+0.5+0.15)/(0.40+0.18+0.44+0.5+0.15+0.12)*100:.0f} %")

# ---------------- 7. ACTUATORS / RISK / EFFORT ----------------
print("\n== ACTUATORS, RISK, EFFORT ==")
servos = 12+4+1+4+2
act = servos+1+1+8
unproven, rotelec, single = 8, 0, 5
risk = act+3*unproven+3*rotelec+2*single
print(f" servos {servos} (12 leg, 4 band lift, 1 blade fold, 4 flap, 2 stage) + 1 rim motor + 1 clutch + 8 latches = {act}")
print(f" risk index = {act} + 3x{unproven} + 3x{rotelec} + 2x{single} = {risk}")
parts, custom_em, bench, tight = 30, 2, 6, 5
print(f" build index = {parts}/10 + 3x{custom_em} + 2x{bench} + {tight} = {parts/10+3*custom_em+2*bench+tight}")
