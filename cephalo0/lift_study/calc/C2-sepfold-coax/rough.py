"""C2-sepfold-coax: rough estimate. Dome blade-garage coax, legs-only peel eighths.
Tags: [repo] project notes (stage4/cephalo0-body2.md, stage7/cephalo0-rev6.md,
stage7/cephalo0-review-mech-elec.md, stage1/cephalo0-flight.md), [calc] computed here,
[looked-up] none used (no web access needed), [guessed] my guess, [concept] from the brief.
Air 1.2 kg/m3, g 9.81.  Run: python3 rough.py
"""
import math
G, RHO, RB = 9.81, 1.2, 0.15

# ------------------------------------------------------------ 1. MASS (kg)
# (name, central, low, high, tag)
items = [
 ("pack 8S 2.7 Ah",                                    0.440, 0.440, 0.440, "[repo]"),
 ("steering stage mechanism (existing, 2 servos)",     0.150, 0.150, 0.150, "[repo flight]"),
 ("rest of fixed body: upper dome, avionics, mast, bearings, 2 ESC, BMS, harness", 2.262-0.440-0.150, 1.60, 1.80, "[repo body2 fixed body 2262 g minus pack minus stage]"),
 ("2 hub outrunners on the mast (2 x 365 g)",          0.730, 0.700, 0.800, "[repo flight, sized not chosen]"),
 ("stage widened to +-60 mm",                          0.050, 0.030, 0.080, "[guessed]"),
 ("lower shell, 4 eighths: 2 pi R^2 x 2 mm x 1.27 g/cm3", 2*math.pi*RB**2*0.002*1270, 0.30, 0.42, "[calc]"),
 ("eighth ribs and hip ears",                          0.050, 0.03, 0.08, "[guessed]"),
 ("12 leg servos STS3215 at 55 g",                     12*0.055, 12*0.055, 12*0.069, "[repo servos.py 55 g; 69 g high]"),
 ("leg links, yoke bearings, torsion springs, ankles, 4 legs", 0.300, 0.22, 0.40, "[guessed]"),
 ("harness for 12 leg servos",                         0.050, 0.03, 0.08, "[guessed]"),
 ("4 foil blades 50 g (CFRP skin)",                    0.200, 0.12, 0.32, "[guessed]"),
 ("4 blade fold hinges, stops, pawls, springs (20 g each)", 0.080, 0.05, 0.12, "[guessed]"),
 ("2 blade hubs + bearings",                           0.120, 0.09, 0.16, "[guessed]"),
 ("2 pawl release mechanisms",                         0.060, 0.04, 0.09, "[guessed]"),
 ("dome blade garage (grooves, ribs, doors)",          0.080, 0.05, 0.12, "[guessed]"),
 ("polar axle gearmotor",                              0.200, 0.15, 0.25, "[concept, guessed]"),
 ("retractable slug",                                  0.500, 0.40, 0.60, "[concept, guessed]"),
 ("slug mover + latch",                                0.080, 0.05, 0.12, "[guessed]"),
 ("core frame, axle, 2 bearings",                      0.150, 0.10, 0.22, "[guessed]"),
 ("slip ring 150 rpm",                                 0.030, 0.02, 0.05, "[guessed]"),
 ("shell-to-core flight lock",                         0.030, 0.02, 0.05, "[guessed]"),
]
raw   = sum(i[1] for i in items); raw_lo = sum(i[2] for i in items); raw_hi = sum(i[3] for i in items)
MARG = 1.05                                    # [repo body2: closed loop = raw x 1.05 + 7 g ballast]
M, M_lo, M_hi = raw*MARG, raw_lo*MARG, raw_hi*MARG
print("=== 1 MASS ===")
for n,c,lo,hi,t in items: print(f"  {c:6.3f} ({lo:.3f}-{hi:.3f}) kg  {n}  {t}")
print(f"raw {raw:.3f}; x1.05 closed-loop [repo] -> M = {M:.2f} kg (range {M_lo:.2f}-{M_hi:.2f}) [calc]")
print(f"delta vs 5.3 kg = {M-5.3:+.2f} kg -> hover {-1.19*(M-5.3):+.2f} min at -1.19 min/kg [repo envelope]")
rolling_new = 0.200+0.500+0.080+0.150+0.030+0.050   # polar motor, slug, mover, core frame, slip ring, stage widening
print(f"rolling hardware added mass {rolling_new:.2f} kg (+ 0.03 flight lock) [calc]")
W = M*G
print(f"W = {W:.1f} N")

# ------------------------------------------------------------ 2. HOVER
E, ETA, PFIX = 60.0, 0.83, 30.0
def hover(m, R, FM, k, Wh=60.0, extra_T=0.0):
    A = math.pi*(R**2-RB**2)                  # annulus: ball fills the hub; coax = one disk
    T = m*G + extra_T
    Pid = T**1.5/math.sqrt(2*RHO*A)
    Ps = Pid*k/FM
    Pb = Ps/ETA + PFIX
    return dict(A=A, T=T, Pid=Pid, Ps=Ps, Pb=Pb, t=Wh*60/Pb)
print("\n=== 2 HOVER (M = %.2f kg) ===" % M)
tab = {}
for R in (0.40, 0.33):
    for FM in (0.65, 0.60, 0.45):
        for k in (1.12, 1.28):
            h = hover(M, R, FM, k); tab[(R,FM,k)] = h
            print(f" r {R:.2f} FM {FM:.2f} k {k:.2f}: A {h['A']:.3f} Pid {h['Pid']:.0f} Psh {h['Ps']:.0f} Pbus {h['Pb']:.0f} W  {h['t']:.2f} min (60 Wh), {hover(M,R,FM,k,100)['t']:.2f} min (100 Wh)")
# wake download on the ball: v_i in annulus, ball in the hub hole sees ~1 v_i (near) to 2 v_i (far wake)
A4 = math.pi*(0.40**2-RB**2); vi = math.sqrt(M*G/(2*RHO*A4)); Aball = math.pi*RB**2
dl_lo = 0.5*RHO*vi**2*0.4*Aball; dl_hi = 0.5*RHO*(2*vi)**2*0.4*Aball
print(f" v_i {vi:.1f} m/s; ball download (Cd 0.4 [guessed], v = 1..2 v_i): {dl_lo:.1f} to {dl_hi:.1f} N")
hd = hover(M, 0.40, 0.60, 1.28, extra_T=dl_hi)
print(f" rank case with worst download added to T: {hd['t']:.2f} min (vs {tab[(0.40,0.60,1.28)]['t']:.2f})")

# rpm, torque, thrust margin
NB, CH, R0, CL = 2, 0.055, 0.14, 0.60         # 2 blades per rotor [concept], chord [concept], hinge r [guessed], mean CL [guessed]
def omega(T, R, CLm=CL):
    # dT/blade = 0.5 rho Om^2 c CL (R^3-r0^3)/3 ; each rotor carries T/2
    return math.sqrt((T/2)/(NB*0.5*RHO*CH*CLm*(R**3-R0**3)/3))
print("\n=== 3 RPM, TORQUE, THRUST MARGIN ===")
for R, FM in ((0.40, 0.60), (0.40, 0.45), (0.33, 0.45)):
    h = tab[(R,FM,1.28)]
    Om = omega(h['T'], R); Q = h['Ps']/(2*Om)
    Qc = 3.6/Q                                            # Q ~ T at fixed pitch
    Sc = (215.0/Om)**2                                    # 2053 rpm max speed [repo flight s.]
    print(f" r {R} FM {FM}: {Om*60/2/math.pi:.0f} rpm, Q {Q:.2f} N m per rotor ({100*Q/3.6:.0f} % of 3.6), Tmax/W torque-limit {Qc:.2f}, speed-limit {Sc:.2f}, -> {min(Qc,Sc):.2f}; vs 52 N point {min(Qc,Sc)*W/52:.2f}")
Om = omega(W, 0.40); Qh = tab[(0.40,0.60,1.28)]['Ps']/(2*Om)
# balanced CL where both limits meet
P = tab[(0.40,0.60,1.28)]['Ps']; Ob = (215.0**2*P/7.2)**(1/3)
print(f" best balance: Omega {Ob*60/2/math.pi:.0f} rpm gives Tmax/W {(215/Ob)**2:.2f} (CL ~{CL*(Om/Ob)**2:.2f} needed) [calc]")
print(f" hub motor copper at hover scaled from repo 80 W at 2.78 N m: {80*(Qh/2.78)**2:.0f} W per motor; Q/1.3 continuous = {Qh/1.3:.2f}x [repo review]")
# control authority
STAGE_DX, M_PACK = 0.060, 0.44
roll = M_PACK*G*STAGE_DX
yaw = 0.5*Qh                                              # A +25 %, B -25 %: difference 0.5 Q [calc]
REQ = 0.104+0.09+0.3*(0.104+0.09)                          # ~0.25; brief rounds to 0.3
print(f" authority roll/pitch {roll:.3f} N m = {roll/0.3:.2f} x 0.3; yaw {yaw:.2f} N m = {yaw/0.3:.1f} x 0.3; CG tolerance {roll/W*1000:.1f} mm; crossings 0; unvalidated loops 3")

# ------------------------------------------------------------ 4. CENTRIFUGAL HINGE LOADS
print("\n=== 4 FLIGHT LOADS ===")
for mb, tag in ((0.050,"central"),(0.080,"printed blade")):
    rcg = R0 + (0.40-R0)*0.45                               # [guessed] 45 % of blade length (root heavy)
    F = mb*Om**2*rcg
    print(f" blade {mb*1000:.0f} g r_cg {rcg:.3f} m {Om*60/2/math.pi:.0f} rpm: F {F:.0f} N = {F/1000:.2f} x 1000 N; 4 mm pin shear {F/2/12.6:.1f} MPa; PETG lug bearing (4 mm pin, 6 mm) {F/(4*6):.1f} MPa -> SF {45/(F/24):.1f} vs 45 MPa [repo assumed]")
Tbl = W/4; print(f" root flap moment per blade {Tbl*0.27:.1f} N m (thrust {Tbl:.1f} N x 0.27 m) [calc]")
Fe = dl_hi/4
print(f" servo shaft in flight: wake {Fe:.2f} N x 0.10 m = {Fe*0.10:.2f} N m + eighth weight {0.10*G*0.10:.2f} N m -> <= {Fe*0.10+0.10*G*0.10:.2f} N m vs 1.9-3.1 unrated; zero with a closed-pose stop")

# ------------------------------------------------------------ 5. WALKING
print("\n=== 5 WALKING ===")
HIP_H, L1, ANG = 0.22, 0.06, math.radians(20)             # hip height [guessed], upper link, drop angle
off = L1*math.cos(ANG); rfoot = RB+off
feet = [(rfoot,0),(0,rfoot),(-rfoot,0)]                    # 4 legs at 90 deg, one lifted
cg = (0.0, 0.04)                                           # CG shifted 40 mm toward the support centre
# vertical foot loads by statics (3 unknowns)
import itertools
a,b,c = feet
Aeq = [[1,1,1],[a[0],b[0],c[0]],[a[1],b[1],c[1]]]; beq = [W, W*cg[0], W*cg[1]]
def solve3(A,b):
    import copy
    n=3; M_=[A[i][:]+[b[i]] for i in range(n)]
    for i in range(n):
        p=max(range(i,n),key=lambda r:abs(M_[r][i])); M_[i],M_[p]=M_[p],M_[i]
        for r in range(n):
            if r!=i:
                f=M_[r][i]/M_[i][i]; M_[r]=[x-f*y for x,y in zip(M_[r],M_[i])]
    return [M_[i][3]/M_[i][i] for i in range(n)]
F3 = solve3(Aeq,beq); Fw = max(F3)
tau_un = Fw*off + 0.3*Fw*HIP_H
F4 = W/4; tau4 = F4*off + 0.3*F4*HIP_H
s = tau_un/(2*tau4)                                        # spring fraction that balances stance vs swing leg
tau_sp = tau_un - s*tau4
print(f" foot radius {rfoot*1000:.0f} mm, hip-foot offset {off*1000:.0f} mm, hip height {HIP_H*1000:.0f} mm; loads {[round(f,1) for f in F3]} N (worst {Fw:.1f} N = {Fw/W:.2f} W)")
for lab, t in (("no spring", tau_un), (f"torsion spring fraction {s:.2f} of the 4-leg torque ({tau4:.2f} N m)", tau_sp)):
    print(f" hip lift tau {lab}: {t:.2f} N m = {t/0.98:.2f} x rated 0.98, {t/2.94:.2f} x stall 2.94, copper {(t/1.09)**2*4.44:.1f} W")
print(f" knee (lateral term only, 0.3 F x 0.19 m): {0.3*Fw*0.19:.2f} N m")
def dist_edge(p,q,r):
    (x1,y1),(x2,y2)=q,r; return abs((y2-y1)*p[0]-(x2-x1)*p[1]+x2*y1-y2*x1)/math.hypot(x2-x1,y2-y1)
marg = min(dist_edge(cg,a,b),dist_edge(cg,b,c),dist_edge(cg,c,a))
print(f" static margin with 40 mm shift: {marg*1000:.0f} mm; with no shift {min(dist_edge((0,0),a,b),dist_edge((0,0),b,c),dist_edge((0,0),c,a))*1000:.0f} mm")
S = 0.10; t_cyc = 4*(0.4+0.3+0.3+0.3)+0.5+0.5            # 4 x (shift, lift, swing, lower) + body push + settle
print(f" crawl: stride {S*1000:.0f} mm, cycle {t_cyc:.1f} s -> {S/t_cyc*1000:.1f} mm/s [calc, timings guessed]; servo no load 269 deg/s [repo], hip yaw arc {math.degrees(S/rfoot):.0f} deg")

# ------------------------------------------------------------ 6. ROLLING
print("\n=== 6 ROLLING ===")
m_pack, e_pack, m_slug, e_slug = 0.44, 0.060, 0.50, 0.110
me = m_pack*e_pack + m_slug*e_slug
tau_c = me*G
x = me/(M*RB)
th = 0.0
for _ in range(60):
    th = math.asin(min(1, x - 0.01*math.cos(th)))
print(f" m e = {me*1000:.1f} g m, drive torque at contact (axle) {tau_c:.2f} N m; sin = {x:.3f}; max slope {math.degrees(math.asin(x)):.1f} deg no Crr, {math.degrees(th):.1f} deg with Crr 0.01")
Kt, Nr, V = 0.025, 30.0, 12.0
w0 = V/Kt/Nr; stall = Kt*(V/1.0)*Nr*0.85 if False else 1.0
tau_roll = 0.01*M*G*RB; drag = 0.5*RHO*0.47*math.pi*RB**2*1.9**2*RB
v0 = w0*RB; vtop = 0.8*v0
print(f" gearmotor [guessed] Kt {Kt}, 30:1, 12 V: no-load {w0*60/2/math.pi:.0f} rpm -> {v0:.1f} m/s; 80 % = {vtop:.1f} m/s; flat torque {tau_roll+drag:.3f} N m -> pendulum {math.degrees(math.asin((tau_roll+drag)/tau_c)):.1f} deg")
amax = tau_c*math.sin(math.radians(40))/(M*RB)
print(f" pendulum swing 40 deg limit: a_max {amax:.2f} m/s2 -> {vtop/amax:.1f} s to top speed")
print(f" steering: lateral stage shift +-60 mm, car-like, NOT omnidirectional, min turn radius ~0.6 m [guessed]")
reuse = 0.15/(0.15+rolling_new)
print(f" added rolling mass {rolling_new:.2f} kg; reuse share by mass {100*reuse:.0f} % (steering stage only)")
print(" seams: equator seam lies on the contact path; 4 meridian seam ends cross per turn; protrusions 0.5 mm (hip ears) [guessed]; step 0.3 mm printed [guessed] vs 0.15 limit -> ~2.6 N pull by linear scaling of 4.3 N at 0.5 mm [guessed scaling]")
print(f" slug retract: 0.5 mm latch repeat x 0.5 kg / {M:.1f} kg = {0.5*0.0005/M*1000:.2f} mm CG error (limit 1.5): yes")

# ------------------------------------------------------------ 7. ACTUATORS / RISK / BUILD
print("\n=== 7 RISK AND BUILD ===")
act = dict(leg_servos=12, flight_motors=2, stage_servos=2, polar_gearmotor=1, blade_release=2, slug_mover=1, slug_latch=1, shell_core_lock=1)
n_act = sum(act.values()); unproven, rot_elec, spf = 6, 0, 5
print(f" actuators {n_act} {act}\n unproven {unproven}: foil FM 0.60 guessed; blade fold+pawl on curved dome; blades clear turning shell in core; fresh 3-DOF sprung leg; slug/axle roll+steer; D1 hub-motor thermal at 2x continuous (+moving-mass/coax-yaw loops)")
print(f" rotating-frame electronics 0; single-point flight failures {spf} (motor+ESC A, motor+ESC B, any blade hinge/pawl, moving-mass stage, shell-core lock)")
print(f" risk index = {n_act} + 3x{unproven} + 3x{rot_elec} + 2x{spf} = {n_act+3*unproven+3*rot_elec+2*spf}")
parts = 34; em = 4; bench = 5; tight = 5
print(f" build index = {parts}/10 + 3x{em} + 2x{bench} + {tight} = {parts/10+3*em+2*bench+tight:.1f}  (parts 34, custom electromech 4: hub outrunner pair, pawl release, slug mover/latch, leg torsion spring; 1 servo type; tests: whirl stand, spin rig, motor thermal, leg torque rig, roll seam/slope)")
