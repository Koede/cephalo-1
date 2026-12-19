# Mechanism numbers for the pitch options. Hand calcs only.
import math, importlib.util
spec=importlib.util.spec_from_file_location("ps","pitch_sweep.py")
rho=1.2; Om=1744*2*math.pi/60; OmB=2045*2*math.pi/60
print("Omega A %.1f rad/s, B %.1f rad/s"%(Om,OmB))
# 1 bore play -> angle: theta = clearance / engaged length
for cl,L in [(0.20,4.0),(0.15,4.0),(0.10,8.0),(0.02,8.0),(0.01,6.0)]:
    print("bore play: diametral clearance %.2f mm over %.1f mm -> %.2f deg [calc atan(cl/L)]"%(cl,L,math.degrees(math.atan(cl/L))))
# 2 wedge stop preloaded by propeller moment
Mp=1.42   # N m per blade propeller moment at hover [repo rev6 table]
for lev in (0.015,0.025):
    print("wedge stop: lever %.0f mm -> stop force %.0f N [calc Mp/lever]"%(lev*1e3,Mp/lev))
for tol in (0.1,0.2):
    print("wedge face tol %.1f mm over 15 mm lever -> %.2f deg [calc]"%(tol,math.degrees(math.atan(tol/15))))
print("M3 set screw 0.5 mm pitch, 1/8 turn = 0.0625 mm over 15 mm -> %.2f deg per 1/8 turn [calc]"%math.degrees(math.atan(0.0625/15)))
# 3 passive centrifugal twist: propeller-moment stiffness
th=math.radians(16)
K=Mp/(math.sin(th)*math.cos(th))  # = Om^2 dI
dI=K/Om**2
print("propeller stiffness Om^2 dI = %.2f N m/rad, dI = %.2e kg m2 per blade [calc Mp/(sin cos)]"%(K,dI))
L=12.9  # N lift per blade (25.8/2)
for dx in (0.002,0.004,0.008):
    print("  centre of pressure shift %.0f mm -> %.3f N m -> pitch drift %.2f deg if passive [calc L dx / (K cos2th)]"%(dx*1e3,L*dx,math.degrees(L*dx/(K*math.cos(2*th)))))
for d in (0.03,0.04):
    print("  pitch weight to hold 16 deg: arm %.0f mm normal to chord -> %.3f kg per blade [calc dI/d^2]"%(d*1e3,dI/d**2))
# 4 active feather servo
cf=1310   # N root pull at hover [repo rev6 A j2]
C0=14000  # N 51100 static rating [looked-up search summary NSK/FAG]
print("feather thrust bearing: 1310 N vs C0 14 kN -> static SF %.1f [calc]"%(C0/cf))
cf2=cf*(2060/1625)**2
print("  at 2060 rpm (scaled from 1625 rpm repo load): %.0f N, SF %.1f [calc F~Om^2]"%(cf2,C0/cf2))
Maero=L*0.25*0.08*0.5  # feather axis at 3/8 c: lift at ~c/4 => 0.125c offset [guessed]
Mtot=Mp+Maero
for ratio in (1,3):
    print("  servo hold torque with %d:1 printed gear: %.2f N m (STS3215 rated 0.98, stall 2.94 [looked-up prior study]) [calc]"%(ratio,Mtot/ratio))
print("  encoder 4096 counts/rev -> %.3f deg; through 3:1 -> %.3f deg [calc]"%(360/4096,360/4096/3))
m_arm=0.055+0.020+0.035   # servo + 51100 + housing/gear [guessed except servo 55 g looked-up]
print("  added mass per arm %.3f kg, 4 arms %.2f kg [calc sum, guessed parts]"%(m_arm,4*m_arm))
for dm in (0.44,0.20,0.15,0.30):
    f=((5.26+dm)/5.26)**1.5
    print("  hover power x%.3f for +%.2f kg (P~W^1.5) [calc]"%(f,dm))
# servo power in rotating frame
print("  servo hold power est 4 x 0.3 A x 12 V = %.1f W [guessed current]"%(4*0.3*12))
# 5 cam/slider collective per rotor
F=2*Mtot/0.015
print("slider: 2 blades x %.2f N m / 15 mm horn = %.0f N [calc]"%(Mtot,F))
print("  servo on 20 mm arm: %.2f N m direct, %.2f with 3:1 lever [calc]"%(F*0.02,F*0.02/3))
# 6 knuckle twist / camber by knuckles: centrifugal restoring moment of a bent knuckle
for mo,rc,l in [(0.24,0.27,0.06),(0.12,0.30,0.03)]:
    Fc=mo*Om**2*rc
    kdeg=Fc*l*math.radians(1)
    print("knuckle: outboard %.2f kg at r %.2f m, cg %.0f mm out -> F %.0f N, %.2f N m per deg of bend [calc m Om^2 r * l * sin(b)]"%(mo,rc,l*1e3,Fc,kdeg))
    bmax=math.degrees(math.asin(2.94/(Fc*l)))
    for skew in (20,30,45):
        print("   max bend at STS3215 stall 2.94 N m: %.2f deg -> pitch change with knuckle skew %d deg: %.2f deg [calc b sin(skew)]"%(bmax,skew,bmax*math.sin(math.radians(skew))))
# 7 shell camber
Rs=0.150
for w in (0.08,0.10,0.12):
    s=Rs-math.sqrt(Rs**2-(w/2)**2)
    print("sphere-shell camber: chord %.0f mm sag %.2f mm = %.1f %% c, alpha_L0 = -2h/c = %.1f deg [calc]"%(w*1e3,s*1e3,s/w*100,-math.degrees(2*s/w)))
# servo inside segment: thickness
for w in (0.08,0.10,0.12):
    t=0.0247+0.004
    print("STS3215 24.7 mm [looked-up] + 2x2 mm walls = %.1f mm thick -> t/c %.2f at chord %.0f mm [calc]"%(t*1e3,t/w,w*1e3))
# 8 torque modulation cyclic
Mneed=(0.06,0.13)   # N m attitude need [repo flight]
auth=5.3/6          # N m per deg cyclic, swashplate estimate [repo flight]
for M in Mneed:
    cyc=M/auth
    a=math.radians(cyc)*Om**2
    for Ih in (0.003,0.006,0.012):
        print("cyclic: need %.2f N m -> %.3f deg cyclic -> hub accel amp %.0f rad/s2; I_hub %.3f -> %.2f N m at %.1f Hz [calc, blade inertial (nu<<Om), skew 45]"%(M,cyc,a,Ih,Ih*a,Om/2/math.pi))
# lag frequency with hinge at shell radius
e=0.12; xg=0.09; kg2=0.09**2+0.04**2/12*0   # blade cg 90 mm outboard of hinge [guessed]
nu=math.sqrt(e*xg/(xg**2+0.05**2))
print("lag frequency ratio nu/Om with hinge offset %.2f m, cg %.2f m, radius of gyration about cg 50 mm: %.2f per rev [calc sqrt(e x/(x^2+k^2))]"%(e,xg,nu))
