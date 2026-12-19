"""C3 single rotor + four peel-down eighths as swirl vanes. Rough estimate.
Tags: [calc] [repo] [guessed] [looked-up]. Air 1.2, g 9.81."""
import math
RHO, G = 1.2, 9.81

# ---------- mass budget (kg) ----------
mass = [  # name, kg, tag
 ("upper dome shell + garage + blade slots", 0.55, "guessed"),
 ("4 eighths (printed/CFRP wedges, double as vanes)", 0.60, "guessed"),
 ("12 leg servos (STS3215-class, ~55 g each, unverified)", 0.66, "guessed"),
 ("leg links, cable sectors 2.5:1, brackets", 0.30, "guessed"),
 ("hub outrunner (3.6 N m class)", 0.60, "guessed"),
 ("ESC", 0.15, "guessed"),
 ("3 folding blades + hub + fold hinges + pawls", 0.35, "guessed"),
 ("mast + bearings", 0.20, "guessed"),
 ("pack 8S 2.7 Ah", 0.44, "repo"),
 ("avionics + wiring", 0.25, "guessed"),
 ("moving-mass stage (X-Y, +-60 mm)", 0.25, "guessed"),
 ("rolling: latched slug", 0.50, "guessed"),
 ("rolling: dog clutch + shell-core lock + slug retract", 0.22, "guessed"),
 ("fasteners, seals, misc", 0.25, "guessed"),
]
M = sum(m[1] for m in mass)
print("== MASS ==")
for n,k,t in mass: print(f"  {n:58s} {k:5.2f} [{t}]")
print(f"  TOTAL M = {M:.2f} kg ; delta vs 5.3 = {M-5.3:+.2f} kg ; hover change at -1.19 min/kg = {-(M-5.3)*1.19:+.2f} min [calc]")
roll_added = 0.50+0.22
W = M*G

# ---------- hover ----------
def hover(M, r, FM, k=1.0, Wh=60.0, extra_N=0.0):
    T = M*G + extra_N
    A = math.pi*r*r
    Pid = T**1.5/math.sqrt(2*RHO*A)
    Psh = Pid*k/FM
    bus = Psh/0.83 + 30.0
    return T, A, Pid, Psh, bus, Wh*3600/bus/60.0
print("\n== HOVER (k=1.0, one rotor) ==")
for r in (0.40,0.45,0.50):
    for FM in (0.60,0.45):
        T,A,Pid,Psh,bus,mn = hover(M,r,FM)
        mn100 = hover(M,r,FM,Wh=100)[5]
        print(f" r={r:.2f} FM={FM:.2f} T={T:.1f}N A={A:.3f} Pid={Pid:.0f}W Psh={Psh:.0f}W bus={bus:.0f}W  {mn:.2f} min (60Wh) {mn100:.2f} min (100Wh)")
R0=0.45
T,A,Pid,Psh,bus,mn = hover(M,R0,0.60)
print(f" HEADLINE r=0.45 FM0.60: {mn:.2f} min")
# sphere download in slipstream
vi = math.sqrt(T/(2*RHO*A))
v_s = 2*vi
sph_dl = 0.5*RHO*v_s**2*math.pi*0.15**2*0.47
print(f" induced v_i={vi:.1f} m/s, far wake 2v_i={v_s:.1f}; sphere download (CD 0.47 guessed)={sph_dl:.1f} N [calc]")
vane_dl = 4*2*0.5*RHO*v_s**2*0.005*0.0177*0.5   # edge-on skin friction, Cf 0.005
print(f" vane edge-on skin-friction download (4 vanes, 2 faces, Cf 0.005, half immersed)={vane_dl:.2f} N [calc]")
mn_dl = hover(M,R0,0.60,extra_N=sph_dl)[5]
print(f" sensitivity: T = W + sphere download -> {mn_dl:.2f} min")

# rotor torque / rpm (CT guessed)
CT = 0.0127
def rotor(r, T, P):
    A = math.pi*r*r
    wR = math.sqrt(T/(RHO*A*CT)); w = wR/r
    return wR, w, w*60/(2*math.pi), P/w
print("\n== ROTOR rpm, torque, thrust margin (CT=0.0127 guessed; Q/T const for fixed geometry) ==")
for r in (0.40,0.45,0.50):
    T_,A_,Pid_,Psh_,bus_,mn_ = hover(M,r,0.60)
    wR,w,rpm,Q = rotor(r,T_,Psh_)
    Tmax = T_*3.6/Q
    print(f" r={r:.2f}: tip {wR:.0f} m/s, {rpm:.0f} rpm, Q_hover={Q:.2f} N m ({Q/3.6*100:.0f}% of 3.6), Tmax={Tmax:.1f} N, Tmax/W={Tmax/T_:.2f}, hover min {mn_:.2f}")
wR,w,rpm,Q = rotor(R0,T,Psh)
Tmax = T*3.6/Q
print(f" HEADLINE r=0.45: {rpm:.0f} rpm, Q={Q:.2f}, Tmax/W={Tmax/W:.2f} (need 1.3 -> Q_hover<= {3.6/1.3:.2f})")
print(f" shaft power at ESC limit = {3.6*w*math.sqrt(3.6/Q):.0f} W [calc]")

# ---------- centrifugal hinge loads ----------
print("\n== CENTRIFUGAL (blade fold hinge) ==")
mb, rcg = 0.05, 0.255
F = mb*w*w*rcg
print(f" blade m={mb} kg [guessed], r_cg={rcg} m (hinge at 0.06 + 0.39*0.5) [guessed], w={w:.0f} rad/s -> F={F:.0f} N = {F/1000:.2f} x 1000 N baseline [calc]")
print(f" 4 mm steel pin double shear = {F/2/12.6:.1f} MPa [calc]; PETG insert SF scaled from repo 1.7@1000N = {1.7*1000/F:.1f} [calc]")
H = 3*mb*(0.45**2)/3*w + 0
print(f" rotor angular momentum ~ {3*mb*0.45**2/3*w:.2f} N m s (blade I=mL^2/3) [calc]")
mb2=0.06; print(f" sens: 60 g blade -> {mb2*w*w*rcg:.0f} N")

# ---------- vane torque ----------
print("\n== SWIRL VANES (settle the open conflict) ==")
Rr=0.15; Sface=math.pi*Rr*Rr/4
mdot = RHO*A*vi
K = Q/mdot
va = 1.5*vi
for imm in (0.5,1.0):
    for arm in (0.12,):
        rr=0.12
        vt=K/rr
        q=0.5*RHO*(va**2+vt**2)
        CN=1.1
        Fv=q*Sface*imm*CN
        tq=4*Fv*arm
        print(f" immersion {imm}: S_eff={Sface*imm:.4f} m2, q={q:.0f} Pa (va {va:.1f}, vtheta {vt:.1f}), F/vane={Fv:.2f} N, 4 vanes x arm {arm} = {tq:.2f} N m ({tq/Q*100:.0f}% of Q) [calc; CN, va guessed]")
mom = Q*(math.pi*Rr**2)/A
print(f" momentum bound: vanes sweep {math.pi*Rr**2:.3f} of {A:.3f} m2 -> max {mom:.2f} N m if swirl uniform K [calc]")
need = Q/(q*1.1)
print(f" required S_eff*arm total = {need:.3f} m3 ; available {4*Sface*0.5*0.12:.4f}-{4*Sface*0.12:.4f} -> short by {need/(4*Sface*0.12):.1f}-{need/(4*Sface*0.5*0.12):.1f}x [calc]")
vane_tq_max = 4*q*Sface*1.0*1.1*0.12
print(f" yaw: best vane torque {vane_tq_max:.2f} N m vs trim need {Q:.2f} -> trim deficit {Q-vane_tq_max:.2f} N m")
# servo shaft flight moment
Fv_full = q*Sface*1.0*1.1
sh = Fv_full*0.12
print(f" hip-yaw shaft flight moment = F x ~0.12 m lever = {sh:.2f} N m vs 1.9-3.1 unrated [calc]")

# ---------- control authority ----------
print("\n== CONTROL AUTHORITY ==")
req=0.3
mm = 0.44*G*0.06
print(f" moving mass pack 0.44 kg x g x 0.06 m = {mm:.2f} N m = {mm/req:.2f} x 0.3 ; CG tol = {mm/W*1000:.1f} mm [calc]")
print(f" swashplate upgrade +-1.5 deg x 0.88 N m/deg = {1.5*0.88:.2f} N m ({1.5*0.88/req:.1f}x) [repo 0.88 coax figure, applicability guessed]")
print(f" gyro rate from pack stage alone = {mm/(3*mb*0.45**2/3*w):.2f} rad/s steady precession [calc]")

# ---------- legs ----------
print("\n== LEGS (4 peel legs, 3 DOF, 3-leg stance, CG shifted 40 mm) ==")
rim=0.15; off=0.08; h=0.15; rf=rim+off; red=2.5; shift=0.040
feet=[(rf,0),(0,rf),(-rf,0)]  # leg at 270 deg lifted
cg=(0,shift)
# solve loads
F2 = W*shift/rf; F1=F3=(W-F2)/2
Fw = max(F1,F2,F3)
tau = Fw*off + 0.3*Fw*h
tauS = tau/red
print(f" foot r={rf:.2f} m, hip h={h:.2f} m, offset {off:.2f} [guessed geometry]; loads {F1:.1f}/{F2:.1f}/{F3:.1f} N, worst F={Fw:.1f} N [calc]")
print(f" tau_joint={tau:.2f} N m; servo tau (/2.5)={tauS:.2f} N m; /0.98={tauS/0.98:.2f}; /2.94={tauS/2.94:.2f}; unreduced/0.98={tau/0.98:.2f}")
print(f" copper loss per loaded servo = {(tauS/1.09)**2*4.44:.1f} W (unreduced {(tau/1.09)**2*4.44:.1f} W)")
# margin to edges of triangle
def dist(p,a,b):
    (x,y),(x1,y1),(x2,y2)=p,a,b
    return abs((y2-y1)*x-(x2-x1)*y+x2*y1-y2*x1)/math.hypot(y2-y1,x2-x1)
ds=[dist(cg,feet[i],feet[(i+1)%3]) for i in range(3)]
print(f" edge distances mm: {[round(d*1000) for d in ds]} -> margin {min(ds)*1000:.0f} mm [calc]; with stage +-60 mm: {0.06*1000:.0f} mm")
S=2*rf*math.sin(math.radians(15)); cyc=4*0.6
print(f" crawl: hip yaw +-15 deg at r {rf:.2f} -> stride {S*1000:.0f} mm; 4 swings x 0.6 s = {cyc:.1f} s cycle [guessed]; speed {S/cyc*1000:.0f} mm/s [calc]")

# ---------- rolling ----------
print("\n== ROLLING ==")
m_off=0.44+0.50; e=0.09; Rs=0.15; Crr=0.01
Tc=m_off*e*G
a=m_off*e/(M*Rs)
slope=math.degrees(math.asin(a)-Crr)
print(f" offset mass {m_off:.2f} kg at e={e} m [guessed]: torque m e g={Tc:.2f} N m; sin(slope)={a:.3f}; max slope ~{slope:.1f} deg incl Crr 0.01 [calc]")
phi=math.radians(45)
Fd=Tc*math.sin(phi)/Rs
cd_a=0.5*RHO*math.pi*Rs**2*0.47
vtop=math.sqrt(max(Fd-Crr*W,0)/cd_a)
print(f" pendulum swing limit 45 deg: contact force {Fd:.1f} N; aero+Crr limit v={vtop:.1f} m/s; practical cap ~2.5 m/s [guessed] (1 m/s = {1/Rs*60/(2*math.pi):.0f} rpm shell)")
print(f" slug retract tolerance: 1.5 mm CG -> slug position {1.5*M/0.5:.1f} mm [calc]")
print(f" reuse share by mass: motor 0.60 + pack 0.44 over (+new 0.72) = {(0.60+0.44)/(0.60+0.44+0.72)*100:.0f}% [calc]")
print(" seams: cut at equator -> 4 meridian crossings/rev + equator seam along path; cut at -20 deg lat -> 0 crossings [geometry]")

# ---------- actuator count ----------
act = {"leg servos":12,"moving-mass stage X,Y":2,"flight motor":1,"dog clutch":1,"shell-core lock":1,"slug retract":1,"garage hatch/blade latch":1}
n=sum(act.values()); unproven=5; rot=0; single=5
print("\n== RISK ==")
print(f" actuators {n}; index = {n} + 3x{unproven} + 3x{rot} + 2x{single} = {n+3*unproven+3*rot+2*single}")
parts=70; elec=2; bench=5; tight=5
print(f" build index = {parts}/10 + 3x{elec} + 2x{bench} + {tight} = {parts/10+3*elec+2*bench+tight:.0f}")
