"""C7-slow-wings-belt rough estimate.
Long slow coax wings (tip r 0.50 m, 2 blades/rotor, 3-segment fold), body-fixed belt drive,
flexure swashplate, peel-down eighths as pure legs (hip yaw + coaxial five-bar), stage-circle rolling.
Tags: [repo] cephalo0 notes / concept text, [calc] formula shown, [guessed] assumption, [criteria] given by the task.
Run: python3 rough.py
"""
import math
import numpy as np
RHO, G = 1.2, 9.81
PACK_WH, BUS_FIXED_W, ETA = 60.0, 30.0, 0.83

# ---------------- 1. MASS BUDGET ----------------
PETG = 1270.0; T_SHELL = 0.002                       # kg/m3 [guessed], 2 mm [guessed]
half_sphere_area = 2*math.pi*0.15**2                 # [calc] 0.1414 m2
m_eighths = half_sphere_area*T_SHELL*PETG            # [calc] 0.36 kg
items = [
 ("upper dome shell + blade grooves + rim ring",  half_sphere_area*T_SHELL*PETG + 0.12, "[calc] 0.36 + [guessed] 0.12 groove/rim"),
 ("4 peel-down eighths (pure legs)",               m_eighths,                           "[calc] half sphere 0.1414 m2 x 2 mm x 1270"),
 ("12 STS3215 leg servos @0.055",                  12*0.055,                            "[guessed] 55 g each, unverified"),
 ("five-bar links, hip-yaw brackets, ankles",      0.30,                                "[guessed]"),
 ("2 flight motors, ~0.6 N m cont. @3900 rpm",     2*0.35,                              "[guessed] 50 mm stator class outrunner"),
 ("2 ESCs",                                        0.12,                                "[guessed]"),
 ("4 blades (3 CFRP/foam segments, hinges, springs)", 4*0.075,                          "[guessed] 75 g each"),
 ("shaft-in-tube mast, bearings, pulleys, belts",  0.32,                                "[guessed]"),
 ("flexure swashplates (2) + 2 STS3215 + rods",    0.25,                                "[guessed]"),
 ("rolling stage (widened +-100 mm, 2 STS3215)",   0.30,                                "[guessed]"),
 ("pack 8S 2.7Ah",                                 0.44,                                "[criteria]"),
 ("avionics, servo bus, BEC, wiring",              0.30,                                "[guessed]"),
 ("fasteners, inserts, feet pads",                 0.15,                                "[guessed]"),
]
subtotal = sum(v for _, v, _ in items)
cont = 0.10*subtotal                               # [guessed] 10 % growth contingency
M = subtotal + cont
print("== MASS (kg) ==")
for n, v, t in items: print(f"  {n:52s} {v:6.3f}  {t}")
print(f"  {'contingency 10 %':52s} {cont:6.3f}  [guessed]")
print(f"  TOTAL M = {M:.3f} kg ; delta vs 5.3 = {M-5.3:+.2f} kg -> {-1.19*(M-5.3):+.2f} min [repo slope -1.19 min/kg]")
W = M*G; print(f"  W = {W:.1f} N")

# ---------------- 2. HOVER ----------------
def hover(Mk, R, k, FM, wh=PACK_WH):
    A = math.pi*R**2
    T = Mk*G
    Pid = T**1.5/math.sqrt(2*RHO*A)
    Psh = Pid*k/FM
    bus = Psh/ETA + BUS_FIXED_W
    return T, A, Pid, Psh, bus, wh*60/bus
print("\n== HOVER (A_eff = coax disk, pi R^2) ==")
for R in (0.50, 0.60):
    T, A, Pid, Psh, bus, mn = hover(M, R, 1.28, 0.70)
    print(f" R={R:.2f} A={A:.3f} m2 T={T:.1f} N Pideal={Pid:.0f} W")
    for FM in (0.70, 0.60, 0.45):
        for k in (1.12, 1.28):
            T, A, Pid, Psh, bus, mn = hover(M, R, k, FM)
            print(f"   FM {FM:.2f} k {k:.2f}: shaft {Psh:5.0f} W bus {bus:5.0f} W  {mn:5.2f} min (60 Wh)  {hover(M,R,k,FM,100)[5]:5.2f} min (100 Wh)")
print(" same recipe at M=5.3 kg R=0.50 FM 0.70 k 1.28: %.2f min; at M=%.2f: %.2f min" % (hover(5.3,0.5,1.28,0.7)[5], M, hover(M,0.5,1.28,0.7)[5]))
print(" FM 0.60 vs 0.70 loss at M, R0.5, k1.28: %.0f %%" % (100*(1-hover(M,0.5,1.28,0.6)[5]/hover(M,0.5,1.28,0.7)[5])))
# rpm / torque from blade loading. 2 blades, chord 0.06
R, c, Nb = 0.50, 0.06, 2
A = math.pi*R**2
sigma = Nb*c/(math.pi*R)                      # [calc] 0.0764 per rotor
CL_mean = 0.80                                # [guessed] design mean CL (low Re ~2e5)
CT = CL_mean*sigma/6                          # [calc] CL_mean = 6 CT/sigma
T_rot = W/2                                   # [guessed] equal split between coax rotors
tipv = math.sqrt(T_rot/(CT*RHO*A)); Om = tipv/R; rpm = Om*60/(2*math.pi)
T_, A_, Pid, Psh, bus, mn = hover(M, 0.5, 1.28, 0.70)
Q = Psh/2/Om
print(f"\n sigma={sigma:.4f}, CT={CT:.4f}, tip speed {tipv:.1f} m/s, hover rpm {rpm:.0f} (concept 870-1150), Q/rotor = {Psh/2:.0f} W / {Om:.1f} rad/s = {Q:.2f} N m (concept 2.1-2.3)")
Mach = tipv/340; Re = tipv*c/1.5e-5
print(f" tip Mach {Mach:.2f}, Re(tip) {Re:.1e} [calc, nu 1.5e-5]")
# blade-element sanity of k/FM = 1.83
Pid_ = Pid
for kap in (1.15, 1.25):
    for cd in (0.012, 0.020):
        P0 = sigma*cd/8*RHO*A*tipv**3*2           # both rotors
        ratio = kap*1.28 + P0/Pid_
        print(f"   BE check kappa {kap} Cd0 {cd}: P_shaft/P_ideal = {ratio:.2f} (concept k/FM = {1.28/0.70:.2f}) -> equiv FM {1.28/ratio:.2f}")
# motors / belt
ratio_belt = 4.0; eta_belt = 0.97
Qm = Q/ratio_belt/eta_belt; rpm_m = rpm*ratio_belt
print(f" belt 4:1 (eta 0.97 [guessed]): motor {Qm:.3f} N m @ {rpm_m:.0f} rpm = {Qm*rpm_m*2*math.pi/60:.0f} W each; belt tension at 127 mm pulley {Q/0.0635:.0f} N [calc]")
# download
vi = math.sqrt(W/(2*RHO*A)); S = math.pi*0.15**2
for f in (1.0, 1.4):
    print(f" download on closed ball in wake: vi={vi:.2f} m/s x{f}: D = 0.5*1.2*0.47*{S:.4f}*({vi*f:.2f})^2 = {0.5*RHO*0.47*S*(vi*f)**2:.2f} N (Cd 0.47 [guessed]); eighths closed: included, +0 extra [guessed]")

# ---------------- 3. THRUST MARGIN AND CONTROL ----------------
print("\n== THRUST MARGIN ==")
Qlim = 3.6                                       # [criteria] ESC limit per rotor
print(f" Q hover {Q:.2f}; T ~ Q at fixed CT, CQ (fixed pitch, rpm change) -> Tmax/W = {Qlim}/{Q:.2f} = {Qlim/Q:.2f}; Tmax = {W*Qlim/Q:.1f} N; Tmax/52N = {W*Qlim/Q/52:.2f}")
print(f" rpm at Tmax {rpm*math.sqrt(Qlim/Q):.0f}; motor {rpm*math.sqrt(Qlim/Q)*4:.0f} rpm, motor torque {Qlim/4/eta_belt:.2f} N m = {Qlim/4/eta_belt/Qm:.2f} x hover (motor peak is the real limit, not ESC; 'about 1x continuous' holds only in hover)")
tau_sw = 0.88                                    # N m per deg [criteria]
print(" control authority (needed 0.3 N m):")
for d in (0.34, 3.0, 6.0):
    print(f"   swash +-{d:.2f} deg x 0.88 = {tau_sw*d:.2f} N m -> ratio {tau_sw*d/0.3:.1f}; CG build tolerance {tau_sw*d/W*1000:.0f} mm")
a_lift = 5.0
Mbe = (Nb/2)*0.5*RHO*a_lift*c*Om**2*math.radians(1)*R**4/4
print(f"   blade-element cross-check, 1 deg cyclic, 1 rotor: {Mbe:.2f} N m (a=5.0 [guessed]); 2 rotors {2*Mbe:.2f} vs 0.88 [criteria]")
dy = 0.05; Qy = Q*((1+dy)**2-(1-dy)**2)
print(f"   yaw: differential rpm +-5 % at equal thrust: dQ = Q*((1.05)^2-(0.95)^2) = {Qy:.2f} N m -> ratio {Qy/0.3:.1f}; +-10 % {Q*((1.1)**2-(0.9)**2):.2f} N m")
Irot = 2*(1/3)*0.075*0.5**2
print(f"   rotor inertia 2*(1/3)*0.075*0.25 = {Irot:.4f} kg m2 [guessed blade m]; yaw dQ accel {Qy/Irot:.0f} rad/s2")
print(" stage trim: 0.44 kg x 0.1 m x g = %.2f N m at +-100 mm (slow CG trim, also covers 2 mm CG error 0.104 N m with 5 mm)" % (0.44*0.1*G))
print(" rotating-joint electrical/signal crossings: 0 (motors, ESCs, swash servos all body-fixed); mechanical push-rods cross 2 swash bearings")
print(" attitude loops needing unvalidated model: 2 (roll, pitch via swash+flexible blade); yaw by rpm differential uses known inertia")

# ---------------- 4. HINGE LOADS ----------------
print("\n== HINGE / CENTRIFUGAL ==")
m_seg = 0.025                                    # [guessed] 25 g per segment (blade 75 g)
rc = [0.085, 0.255, 0.42]                         # [calc] segment centres, 3 x 0.17 m from axis (tip 0.51 m, pole hub)
def hl(rpmx):
    w = rpmx*2*math.pi/60
    F1 = m_seg*w*w*sum(rc); F2 = m_seg*w*w*(rc[1]+rc[2]); F3 = m_seg*w*w*rc[2]
    return F1, F2, F3
for tag, rp in (("hover", rpm), ("Tmax", rpm*math.sqrt(Qlim/Q)), ("overspeed 1.3x hover", 1.3*rpm)):
    F1, F2, F3 = hl(rp)
    print(f" {tag:22s} rpm {rp:5.0f}: root hinge {F1:5.0f} N (ratio to 1000 N {F1/1000:.2f}), mid {F2:4.0f} N, tip hinge {F3:4.0f} N; 4 mm steel pin shear {F1/2/12.6:.1f} MPa")
F1h = hl(rpm)[0]
Lblade = T_rot/2*(2/3*0.5)                         # lift per blade x 2/3 R
couple = Lblade/0.020
print(f" lift bending at root fold hinge: {T_rot/2:.1f} N x 0.333 m = {Lblade:.1f} N m -> 20 mm lug couple {couple:.0f} N [guessed lug]; vector sum with centrifugal {math.hypot(F1h,couple):.0f} N at hover, {math.hypot(hl(rpm*math.sqrt(Qlim/Q))[0], couple*Qlim/Q):.0f} N at Tmax")
print(f" PETG insert SF scaled from repo 1.7 @1000 N: {1.7*1000/F1h:.1f} (centrifugal only); {1.7*1000/math.hypot(F1h,couple):.1f} (with lift couple) [calc, linear scaling]")
# bearing stress on PETG lug: F/(d t)
print(f" lug bearing stress 4 mm pin x 6 mm lug: {F1h/(4*6):.1f} MPa at hover (cf Cephalo-3 8-27 MPa) [calc]")
mE = m_eighths/4
print(f" leg servo shaft flight load: eighth weight {mE*G:.2f} N x 0.07 m = {mE*G*0.07:.2f} N m; 3 g landing {3*mE*G*0.07:.2f} N m; aero in wake negligible ({0.55/4*0.07:.2f} N m) -> vs 1.9-3.1 unrated: <0.2 [calc, 0.07 m arm guessed], no thrust load on legs")
print(" swash servos: pitch-link loads, not thrust; blade pitch moment guessed < 0.05 N m")

# ---------------- 5. LEG TORQUE / STABILITY ----------------
print("\n== WALKING (3-leg stance, CG 40 mm toward support centre) ==")
d_h = 0.08; reach = 0.233; h_h = math.sqrt(reach**2 - d_h**2)   # [guessed] foot 80 mm outboard of hip; reach 233 mm [concept]
r_hip = 0.15; r_foot = r_hip + d_h
feet = np.array([[r_foot,0],[0,r_foot],[-r_foot,0]])   # 4 legs at 90 deg, leg at 270 deg lifted
cg = np.array([0,0.04])
def pdist(p, a, b):
    ab=b-a; t=np.dot(p-a,ab)/np.dot(ab,ab); t=min(1,max(0,t)); return np.linalg.norm(p-(a+t*ab))
# signed distance to edge lines (inside positive)
def edge_dist(p,a,b,c):
    n=np.array([-(b-a)[1],(b-a)[0]]); n=n/np.linalg.norm(n)
    if np.dot(c-a,n)<0: n=-n
    return float(np.dot(p-a,n))
margin = min(edge_dist(cg,feet[i],feet[(i+1)%3],feet[(i+2)%3]) for i in range(3))
# leg forces by statics: sum F = W, moments about CG = 0
Amat = np.array([[1,1,1],[feet[0,0]-cg[0],feet[1,0]-cg[0],feet[2,0]-cg[0]],[feet[0,1]-cg[1],feet[1,1]-cg[1],feet[2,1]-cg[1]]])
Fl = np.linalg.solve(Amat, np.array([W,0,0]))
Fw = Fl.max()
print(f" geometry: hip radius {r_hip} m, foot {d_h*1000:.0f} mm outboard (horizontal), hip height sqrt(0.233^2-0.08^2)={h_h*1000:.0f} mm [guessed split of 233 mm reach]; feet radius {r_foot:.2f} m")
print(f" leg loads {np.round(Fl,1)} N (W={W:.1f}); worst F = {Fw:.1f} N = {Fw/W:.2f} W; stability margin = {margin*1000:.0f} mm [calc, nominal CG on base edge before the 40 mm shift]")
tau_hip = Fw*d_h + 0.3*Fw*h_h
print(f" criterion formula: tau_hip = F*d + 0.3*F*h = {Fw:.1f}*{d_h} + 0.3*{Fw:.1f}*{h_h:.3f} = {tau_hip:.2f} N m total about hip")
# five-bar jacobian
L1, L2 = 0.120, 0.153                                 # L1+L2 = 0.273 = concept full reach [guessed split]
def fk(t1,t2):
    E1=L1*np.array([math.sin(t1),-math.cos(t1)]); E2=L1*np.array([math.sin(t2),-math.cos(t2)])
    dvec=E2-E1; dd=np.linalg.norm(dvec); a=dd/2; hh=math.sqrt(max(L2**2-a**2,0)); mid=(E1+E2)/2
    n=np.array([-dvec[1],dvec[0]])/dd
    P1=mid+hh*n; P2=mid-hh*n
    return P1 if P1[1]<P2[1] else P2
def ik(P):
    sols=[]
    for s in (1,-1):
        pass
    r=np.linalg.norm(P); phi=math.atan2(P[0],-P[1])      # angle of P from straight down
    cosg=(L1**2+r**2-L2**2)/(2*L1*r); g=math.acos(cosg)
    return phi+g, phi-g                                   # two proximal angles
P0=np.array([d_h,-h_h]); t1,t2=ik(P0)
chk=fk(t1,t2)
e=1e-6; J=np.zeros((2,2))
for j in range(2):
    dt=[0,0]; dt[j]=e
    J[:,j]=(fk(t1+dt[0],t2+dt[1])-fk(t1,t2))/e
# distal-to-proximal angle (singularity indicator): full extension reach/(L1+L2)
print(f" five-bar L1 {L1}, L2 {L2}: IK angles {math.degrees(t1):.1f}, {math.degrees(t2):.1f} deg, FK check err {np.linalg.norm(chk-P0)*1000:.3f} mm; reach {np.linalg.norm(P0)/(L1+L2)*100:.0f} % of full extension; det J = {np.linalg.det(J):.4f} m2")
worst=None
for hs in (+1,-1):
    f = np.array([hs*0.3*Fw, Fw])                         # ground force on foot (N), horizontal 0.3 F worst sign
    tau = J.T@f
    if worst is None or max(abs(tau))>max(abs(worst)): worst=tau
tmax=max(abs(worst))
print(f" servo torques (J^T f, worst sign): {np.round(worst,2)} N m; sum {abs(worst.sum()):.2f} (formula {tau_hip:.2f}) ; worst servo {tmax:.2f} N m")
print(f"   tau/0.98 rated = {tmax/0.98:.2f}; tau/2.94 stall = {tmax/2.94:.2f}; copper loss per servo (tau/1.09)^2*4.44 = {(tmax/1.09)**2*4.44:.1f} W; both hip servos of 3 legs: {6*(tmax/1.09)**2*4.44:.0f} W [calc]")
print(f"   equal share of formula tau: {tau_hip/2:.2f} N m each ({tau_hip/2/0.98:.2f} x rated); concept said 1.0 N m (= {1.0/0.98:.2f}x), needs hip arm {2*1.0/Fw*1000:.0f} mm vs mine {(d_h+0.3*h_h)*1000:.0f} mm")
tau_yaw = 0.3*Fw*d_h
print(f" hip-yaw servo: 0.3 F x {d_h} m = {tau_yaw:.2f} N m ({tau_yaw/0.98:.2f} x rated)")
Fel = abs(worst)/L1                                       # link force ~ tau/L1 (upper bound, link normal to force)
print(f" servo shaft radial load via horn: ~tau/L1 = {Fel} N; side-load moment at 12 mm overhang {max(Fel)*0.012:.2f} N m (cf 1.9-3.1 unrated; Cephalo-3 lesson: support each servo output in an outboard bearing)")
Wh = lambda n: n
yaw_step = 2*0.08*math.sin(math.radians(35)); 
stride = 2*d_h*math.sin(math.radians(35))
cyc = 4*(0.4+0.6+0.4+0.6)                                 # per leg: lift, swing, lower, body shift [guessed s]
print(f" crawl: hip yaw +-35 deg [guessed] on {d_h} m arm -> stride {stride*1000:.0f} mm per leg; one-leg-at-a-time cycle {cyc:.0f} s [guessed] -> body {stride*1000:.0f} mm / cycle = {stride/cyc*1000:.0f} mm/s ({stride/cyc*3.6:.2f} km/h)")
print(" DOF per leg (controlled) = 3 (hip yaw + two five-bar), passive ankle not counted")

# ---------------- 6. ROLLING ----------------
Rb = 0.15; CRR = 0.01
m_s, e_s = 0.44, 0.100
Tc = m_s*e_s*G
s_geo = m_s*e_s/(M*Rb); a_geo = math.degrees(math.asin(s_geo)); a_crr = math.degrees(math.asin(s_geo-CRR))
print("\n== ROLLING ==")
print(f" T = m e g = {m_s}*{e_s}*{G} = {Tc:.2f} N m ; asin(m e/(M R)) = asin({s_geo:.4f}) = {a_geo:.2f} deg ; with Crr 0.01: asin({s_geo:.4f}-0.01) = {a_crr:.2f} deg")
rpm_stage = 45.0
v = rpm_stage*2*math.pi/60*Rb
print(f" top speed: pack must circle at wheel rate; STS3215 ~45 rpm no-load [guessed] -> v = {rpm_stage}*2pi/60*{Rb} = {v:.2f} m/s; rolling drag at 0.7 m/s: Crr {CRR*W:.2f} N, aero {0.5*RHO*0.47*math.pi*Rb**2*0.7**2:.3f} N -> {CRR*W*Rb:.3f} N m (margin {Tc/(CRR*W*Rb):.1f}x torque)")
a_lat = G*math.tan(math.radians(a_crr))
print(f" steering: lateral lean a = g tan(slope) = {a_lat:.2f} m/s2 -> turn radius at 0.7 m/s = {0.7**2/a_lat:.1f} m [guessed lean model]; stage plane is normal to mast so NOT omnidirectional; wedge-tumble spin-in-place slow")
print(" added mass: ~0.10 kg beyond flight stage (widening to +-100 mm) [guessed]; pack 0.44 kg reused as slug (100 %); stage servos dedicated; leg servos reused only for tumble")
print(f" seam/protrusion: stow step limit 0.15 mm [repo] -> pull ~{4.3*0.15/0.5:.1f} N each (linear from 4.3 N @0.5 mm [criteria]); crossings per turn worst ~10 (4 eighth seams + 2 equator + 4 blade grooves) [guessed]; groove protrusion 0 if blade stack recessed")
stack = 3*0.005
print(f" stow check: 4 blades x 0.51 m x 0.06 m = {4*0.51*0.06:.3f} m2 vs dome area {half_sphere_area:.3f} m2 ({4*0.51*0.06/half_sphere_area*100:.0f} %) if laid flat, impossible; Z-fold of 3 gives {4*0.17*0.06:.3f} m2 and a {stack*1000:.0f} mm stack (3 x 5 mm [guessed]) that must be recessed into the dome")
print(" stage returns to centre by index; resolution 360/4096 deg on 20 mm radius = %.3f mm, backlash ~0.3 mm [guessed] -> inside 1.5 mm CG tolerance" % (2*math.pi*0.02/4096*1000))

# ---------------- 7. RISK / BUILD ----------------
print("\n== RISK ==")
actu = dict(leg_servos=12, swash_servos=2, stage_servos=2, flight_motors=2, latches_with_driver=0)
A_n = sum(actu.values())
unproven = ["3-seg fold blade, centrifugal unlock + spring refold + stow in dome", "FM 0.70 / k 1.28 polar on 0.06 m chord at Re 2e5 (needs whirl stand)", "flexure swashplate at 0.34 deg resolution on coax", "coaxial five-bar hip near singularity (reach 85 %)", "wedge-tumble rescue gait (H)"]
rot, single = 0, 12
print(f" actuators {A_n} {actu}")
print(f" unproven {len(unproven)}: {unproven}")
print(f" single points {single}: 2 motor+ESC, 2 belts, 2 swash servos, 1 swash flexure, 1 shaft-in-tube/bearings, 4 blade root hinge sets (pack common to all, excluded)")
print(f" risk index = {A_n} + 3*{len(unproven)} + 3*{rot} + 2*{single} = {A_n+3*len(unproven)+3*rot+2*single}")
parts, em, bench, tight = 94, 3, 5, 6
print(f" build index = {parts}/10 + 3*{em} + 2*{bench} + {tight} = {parts/10+3*em+2*bench+tight:.1f}")
print(" parts: dome 1, eighths 4, legs 8x4=32, blade segments 12 + hinge sets 16, hubs/tubes/mounts 8, swash 8, stage 8, trays/rings 5 = 94 [guessed count]")
print(" custom electromech 3: shaft-in-tube belt drive unit, flexure swashplate, stage-circle carriage; servo types 1 (STS3215); bench 5: whirl stand+flutter, spin rig for fold hinges, five-bar leg load, swash flexure, belt layout/efficiency; tight steps 6")
