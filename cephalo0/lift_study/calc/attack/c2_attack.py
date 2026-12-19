# Scratch attack on C2 (dome-garage coax). Own arithmetic. Imports a COPY of scoring_peel (sp_copy.py), never the original.
import math, copy, sys
sys.path.insert(0, '.')
import sp_copy as S
G,RHO,RB=9.81,1.2,0.15
print("== 1 MASS recompute from rough.py items ==")
items=[0.440,0.150,2.262-0.440-0.150,0.730,0.050,2*math.pi*RB**2*0.002*1270,0.050,12*0.055,0.300,0.050,0.200,0.080,0.120,0.060,0.080,0.200,0.500,0.080,0.150,0.030,0.030]
raw=sum(items); print(" raw %.3f  x1.05 = %.3f"%(raw,raw*1.05))
roll_hw=0.200+0.500+0.080+0.150+0.030+0.050+0.030
print(" rolling-specific hardware (polar motor, slug, mover, core frame, slip ring, stage widening, flight lock) = %.2f kg raw, %.2f with margin"%(roll_hw,roll_hw*1.05))
M=6.29;W=M*G
# real-motor mass: hover torque vs vendor continuous
Qh=2.89
for cont,mass in ((1.3,0.352),(3.14,0.365)):
    scale=Qh/cont
    print(" motor cont %.2f N m (%.0f g): hover = %.2fx continuous; mass if scaled with torque = %.0f g each (vs 365 assumed) -> delta both %+.2f kg x1.05"%(cont,mass*1e3,scale,mass*scale*1e3,(mass*scale-0.365)*2*1.05))
print("\n== 2 HOVER/MARGIN vs FM, annulus, pack ==")
def hover(M,R,FM,k,Wh=60,annulus=False,Pfix=30,eta=0.83):
    A=math.pi*(R**2-(RB**2 if annulus else 0)); T=M*G
    Pid=T**1.5/math.sqrt(2*RHO*A); Ps=Pid*k/FM; Pb=Ps/eta+Pfix
    return Ps,Pb,Wh*60/Pb
def margins(M,Ps,om,Qlim=3.6,Plim=774.,Pmax=2106.,eta=0.83,Pav=30):
    tq=Qlim/(Ps/2/om); pw=(Plim/(Ps/2))**(2/3); pk=((Pmax-Pav)*eta/Ps)**(2/3); return tq,pw,pk
om0=1865*2*math.pi/60
for FM in (0.45,0.50,0.55,0.60,0.68):
    Ps,Pb,t=hover(6.29,0.40,FM,1.28)
    tq,pw,pk=margins(M,Ps,om0)
    print(" FM %.2f: Psh %.0f W bus %.0f W %.2f min | torque cap %.2f power cap %.2f pack30C %.2f -> Tmax/W %.2f ; current %.0f A at 26 V"%(FM,Ps,Pb,t,tq,pw,pk,min(tq,pw,pk),Pb/26))
Ps,Pb,t=hover(6.29,0.40,0.50,1.28,annulus=True); print(" annulus (ball hole) FM0.50: %.0f W, %.2f min"%(Pb,t))
# pack sag: 60 mohm
Ps,Pb,t=hover(6.29,0.40,0.50,1.28)
I=Pb/26; print(" I2R with 60 mohm pack (repo review value): %.0f W extra at %.0f A; usable 85%%: minutes %.2f"%(I*I*0.06,I,0.85*60*60/(Pb+I*I*0.06)))
print("\n== 3 control and climb budget on the margin ==")
Psh=1130.; per=Psh/2
# yaw 0.4Qh: rotor A +20% Q  (Q ~ w^2 at fixed pitch)
for dq in (0.1,0.2,0.25):
    w=math.sqrt(1+dq); print(" yaw trim rotor +%.0f%% torque -> power %.0f W per rotor (cap 774), thrust change +%.0f%% on that rotor"%(dq*100,per*w**3,dq*100))
for a in (1.0,2.0,3.0):
    f=1+a/G; Q=2.89*f; P=per*f**1.5
    print(" climb %.0f m/s2: T/W %.2f -> torque %.2f N m (limit 3.6), power %.0f W (774)"%(a,f,Q,P))
print("\n== 4 THERMAL scaled from repo review (vendor R case 109 W at 2.74 N m hit 130 C at 144 s; repo-R 77 W 94 C at 164 s) ==")
for lab,p0,T164 in (("repo R",77,94),("vendor R",109,144)):
    p=p0*(2.89/2.74)**2; rise=(T164-25)*(p/p0)
    print(" %s: copper %.0f W at 2.89 N m; scaled winding at 164 s ~ %.0f C (crude linear-in-power scaling, 25 C ambient)"%(lab,p,25+rise))
print(" hover time claimed 2.59 min = %.0f s; vendor-R abort (130 C) would come at roughly %.0f s if rise ~ linear in time (crude)"%(2.59*60, 144*((130-25)/((144-25)*(121/109)))*(164/164)*1.0))
print("\n== 5 ROTOR, BLADE, UNBALANCE, KE ==")
R=0.40;c=0.055;Nb=2;sig=Nb*c/(math.pi*R);Om=om0;Vt=Om*R
CT=(M*G/2)/(RHO*math.pi*R**2*Vt**2)
print(" sigma %.4f tip %.0f m/s (M %.2f) CT %.4f CT/sigma %.3f -> mean CL ~ %.2f ; Re(0.75R) %.2e"%(sig,Vt,Vt/340,CT,CT/sig,6*CT/sig,1.2*0.75*Vt*c/1.8e-5))
mb=0.05; r0=0.14; rcg=r0+(R-r0)*0.45; Fc=mb*Om**2*rcg
print(" one blade centrifugal %.0f N at hover; at Tmax(1.23) %.0f N; at 1.3x rpm spin test %.0f N; unbalance if ONE blade of a rotor is not deployed = %.0f N rotating at %.0f Hz = %.0f m/s2 on %.2f kg"%(Fc,Fc*1.23,Fc*1.69,Fc,Om/2/math.pi,Fc/M,M))
Ib=mb*((R-r0)**2/12+rcg**2)
print(" blade I about axis %.4f kgm2; 4 blades KE %.0f J; tip speed %.0f m/s; disc plane height with ball on floor ~ %.2f m"%(Ib,0.5*4*Ib*Om**2,Vt,0.30))
print("\n== 6 STOW GEOMETRY on R=0.15 dome ==")
meridian=RB*math.pi/2
print(" pole-to-equator meridian arc %.3f m ; blade outboard of r0=0.14 is %.2f m, full 0.40-0.05=%.2f m"%(meridian,R-0.14,R-0.05))
for rh in (0.0,0.05,0.10,0.14):
    phi=math.asin(rh/RB); arc_to_pole=RB*phi; arc_to_eq=RB*(math.pi/2-phi)
    print("  hinge at r=%.2f m on dome (polar angle %.0f deg, %.0f mm below pole): arc to pole %.3f, arc to equator %.3f"%(rh,math.degrees(phi),1e3*(RB-math.sqrt(RB**2-rh**2)),arc_to_pole,arc_to_eq))
areaD=2*math.pi*RB**2
for L in (0.26,0.35,0.40):
    print("  4 blades 0.055 x %.2f = %.3f m2 = %.0f %% of dome area %.3f m2"%(L,4*0.055*L,100*4*0.055*L/areaD,areaD))
print("\n== 7 WALKING recheck ==")
rf=0.206;Fw=0.5*W*(1-0.04/rf);d=0.056;h=0.22
t3=Fw*(d+0.3*h);t4=W/4*(d+0.3*h);s=min(1,t3/(2*t4));tau=t3-s*t4
print(" Fw %.1f N, hip tau no spring %.2f, spring %.2f (%.2fx rated %.2fx stall). knee lateral 0.3*F*0.19 = %.2f N m (%.2fx rated, no spring)"%(Fw,t3,tau,tau/0.98,tau/2.94,0.3*Fw*0.19,0.3*Fw*0.19/0.98))
print(" spring torque to be reacted in closed ball/flight: s*tau4 = %.2f N m per hip x4 hips (servo holds %.0f%% of rated continuous in flight unless a latch is added)"%(s*t4,100*s*t4/0.98))
print(" dynamic touchdown x1.5 on no-spring torque %.2f vs stall 2.94; with spring (sw leg) %.2f"%(1.5*t3,1.5*tau))
print("\n== 8 ROLLING recheck ==")
me=0.44*0.06+0.5*0.10; x=me/(M*RB); print(" me %.4f x %.3f slope %.2f deg ; drive torque max %.2f N m; seam pull 2.6 N (C2's own) vs max tangential force at 90deg %.1f N"%(me,x,math.degrees(math.asin(x/math.sqrt(1+1e-4))-math.atan(0.01)),me*G,me*G/RB))
