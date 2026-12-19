# Shell and rotor layout and drive: options sweep. Hand calcs only.
import math
rho,g=1.2,9.81
eta_drive=0.83; P_fixed=30.0; E_pack=60.0
T=51.6                      # N hover thrust, 5.26 kg [repo rev6]
QA=QB=2.74                  # N m per rotor [repo rev6 16 deg]
nA,nB=1744,2045             # rpm [repo]
R=0.33                      # m rotor tip radius, from tip speed 54-64 m/s at 1575/1805 rpm [repo flight] -> 0.327/0.339
w=lambda n:n*2*math.pi/60
out={}
def hover(Pshaft,eta=eta_drive):
    Pbus=Pshaft/eta+P_fixed
    return Pbus, E_pack*60/Pbus   # minutes (usable 60 Wh)
A=math.pi*R**2
Pid=T**1.5/math.sqrt(2*rho*A)
Pcoax=QA*w(nA)+QB*w(nB)
kappa=1.15; kint=1.16
Pi_coax=kint*kappa*Pid; P0_coax=Pcoax-Pi_coax
print(f"disk A={A:.3f} m2 ideal single-rotor induced {Pid:.0f} W; coax shaft {Pcoax:.0f} W; induced(k1.15*1.16) {Pi_coax:.0f} W; profile {P0_coax:.0f} W")
Pb,t=hover(Pcoax); print(f"O1 baseline coax: bus {Pb:.0f} W, hover {t:.2f} min")
# O2 rotor-side battery: servo hold power in flight
nserv_rotor=8   # per rotor (2 arms x 4 joints) [guessed layout]
I_idle=0.08     # A per STS3215 holding behind stops [guessed]
Vs=12.0
P_rotor=nserv_rotor*I_idle*Vs
Wh_flight=P_rotor*4/60
print(f"O2 rotor-side servo hold {P_rotor:.1f} W per rotor, {Wh_flight:.2f} Wh per 4-min flight; 2S 300mAh = {7.4*0.3:.2f} Wh")
# slip ring surface speed
for name,d,n in [("12 mm capsule at rated 300 rpm",0.012,300),("12 mm capsule at 2045 rpm",0.012,2045),("35 mm drum on mast at 2045 rpm",0.035,2045),("38 mm CENO through-bore at rated 3000",0.038,3000)]:
    print(f"slip surface speed {name}: {math.pi*d*n/60:.2f} m/s")
# O3 belt drive: motor torque at ratios
for ratio in (2,3):
    for KV,V in ((170,29.6),(170,44.4)):
        Kt=60/(2*math.pi*KV)
        tq=QB/ratio; nm=nB*ratio
        print(f"O3 ratio {ratio} KV{KV} {V}V: motor {tq:.2f} N m at {nm:.0f} rpm, {tq/Kt:.1f} A phase-equiv, P {tq*w(nm):.0f} W, no-load {KV*V:.0f} rpm")
# belt speed: 40T HTD5M pulley pd 63.66 mm at 6135 rpm
print(f"O3 belt speed HTD5M 40T at 6135 rpm {math.pi*0.06366*6135/60:.1f} m/s; at rotor pulley")
# O4 rim drive pitch speed at seams
for pol in (63.847,86.574):
    r=0.150*math.sin(math.radians(pol)); 
    print(f"O4 seam polar {pol}: r {r*1000:.1f} mm, pitch speed at 2045 rpm {r*w(2045):.1f} m/s, tangential force for 2.74 N m {QB/r:.1f} N")
# O5 single rotor, 2 blades + stator vanes
Om0=(w(nA)+w(nB))/2
Om1=math.sqrt(2)*Om0
P0_1=P0_coax/2*2**1.5
Pi_1=kappa*Pid
P1=P0_1+Pi_1; Q1=P1/Om1
print(f"O5 single 2-blade rotor: {Om1*60/2/math.pi:.0f} rpm, P {P1:.0f} W (+{(P1/Pcoax-1)*100:.0f}%), Q {Q1:.2f} N m")
Pb,t=hover(P1); print(f"   bus {Pb:.0f} W hover {t:.2f} min")
vi=math.sqrt(T/(2*rho*A)); vs=2*vi; q=0.5*rho*vs**2
rv=0.20; F=Q1/rv; S=2*0.15*0.07
print(f"   vi {vi:.1f} m/s, far wake {vs:.1f} m/s, q {q:.0f} Pa; vane force {F:.1f} N at r {rv}; CL needed with S {S:.3f} m2 = {F/(q*S):.2f}")
# swirl available: Q = mdot * r^2 * omega_swirl ; check flywheel alternative
for tfl in (60,180):
    H=Q1*tfl; I=H/w(10000)
    print(f"   flywheel to absorb {Q1:.1f} N m for {tfl}s: H {H:.0f} N m s, I at 10000 rpm {I:.3f} kg m2 (ring r 0.12 m mass {I/0.12**2:.1f} kg)")
# O6 hemispheres: plane spacing
print(f"O6 plane spacing exits at polar 60/120: {2*0.15*math.cos(math.radians(60))*1000:.0f} mm ({2*0.15*math.cos(math.radians(60))/R:.2f} R); baseline 57 mm [repo] = {0.057/R:.2f} R")
# gyro couple
H=4.83
for q_ in (1,2):
    for span in (0.0132,0.030):
        print(f"gyro: H {H} at {q_} rad/s = {H*q_:.1f} N m; bearing pair span {span*1000:.0f} mm -> {H*q_/span:.0f} N")
# O8 monocopter
I_tot=4*0.0217*0.9+0.012   # four arms ~ A-arm inertia ; shell [guessed]
Om=w(1890); Htot=I_tot*Om
Q4=2*QA; rp=0.25
Fp=Q4/rp; vp=rp*Om; mp=0.040
print(f"O8 monocopter: I {I_tot:.3f} kg m2, H {Htot:.1f} N m s, tilt 1 rad/s needs {Htot:.1f} N m; tip-prop force {Fp:.1f} N at {vp:.1f} m/s; useful power {Q4*Om:.0f} W; prop eta 0.6 -> {Q4*Om/0.6:.0f} W shaft; centrifugal on 40 g motor {mp*rp*Om**2:.0f} N")
Pb,t=hover(Q4*Om/0.6); print(f"   bus {Pb:.0f} W hover {t:.2f} min")
# hub motor copper heat check reference
