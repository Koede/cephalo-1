import math, sys, copy, importlib.util
sys.path.insert(0,'/mnt/project-files/cephalo0/lift_study/calc')
import scoring_peel as S
RHO,G=1.2,9.81
# 1 mass
adds=[0.7,0.72,0.2,0.72,0.12,0.38,0.12,0.1,0.1,0.12,0.2,0.5,0.04]
print("sum adds",sum(adds),"(M_EXTRA used 4.320)")
print("M_EXTRA used",S.M_EXTRA, "with 4.02:",0.05*(sum(adds)-0.06))
res,tot=S.run(dict(fm=1,mass=1,servo=1))
r=res["C4-quad-elbow-pods"]; print("C4 M",r["M"],"tot",tot["C4-quad-elbow-pods"],{k:round(r[k]["score"],2) for k in S.WEIGHTS})
print({k:round(v,3) for k,v in tot.items()})
print("walk",r["walk"])
print("ctrl",r["ctrl"]["tmax_w"],r["ctrl"]["yaw_Nm"],r["ctrl"]["roll_pitch_Nm"],r["hover"]["caps"])
# 2 geometry: prop disc vs thigh
Rp=0.1524; rh=0.15; re=0.31; ang=math.radians(25)
tan=math.tan(ang)
ze=-(re-rh)*tan
print("elbow drop",ze, "thigh length for 0.16 horiz",0.16/math.cos(ang),"horiz for 0.30 m thigh",0.30*math.cos(ang))
for hp in (0.0,0.04,0.07,0.075,0.1):
    zp=ze+hp
    # thigh z at disc inner edge
    r_in=re-Rp
    zt=-(r_in-rh)*tan
    # radius where thigh crosses prop plane
    rc=rh+(-zp)/tan if zp<0 else rh
    print(f"prop plane {hp*1000:.0f} mm above elbow: z_plane {zp*1000:.1f} mm; thigh z at disc inner edge r={r_in:.3f}: {zt*1000:.1f} mm; thigh crosses plane at r={rc:.3f} (inside disc if between {r_in:.3f} and {re+Rp:.3f}): {r_in<=rc<=re}")
# 3 download with cup, various Cd, wake factors
M=r["M"]; T=M*G; A=4*math.pi*Rp**2; vi=math.sqrt(T/(2*RHO*A)); Ae=math.pi*0.15**2/4
for Cd in (1.0,1.4,2.0):
    for kw in (1.0,1.4,2.0):
        D=4*0.5*RHO*(kw*vi)**2*Cd*Ae
        print(f"download Cd {Cd} wake {kw} vi: {D:.1f} N ({100*D/T:.0f}%)")
# hover with download at FM .5
def minutes(T,FM=0.5,A=A,k=1.0,wh=60):
    P=T**1.5/math.sqrt(2*RHO*A)*k/FM/0.83+30
    return wh*60/P
for D in (0,6.7,16,22):
    print("hover min with download",D, round(minutes(T+D),2))
# 4 Q ~ T scaling
Q_h=0.303; ratio=1.77
print("Q peak T^1.5:",Q_h*ratio**1.5," Q~T:",Q_h*ratio)
# tip speed
om=6692*2*math.pi/60; print("tip speed",om*Rp, "Mach",om*Rp/340, "peak rpm 8901 tip",8901*2*math.pi/60*Rp)
# 5 pack
for S_,V,Ah in ((8,3.7,2.7),(6,3.7,2.7),(8,3.6,2.7)):
    print(S_,"S energy Wh",S_*V*Ah)
print("6S loaded 21.5V 30C bus", 81*21.5, "shaft",(81*21.5-30)*0.83, "Tmax/W vs hover shaft 1060:", ((81*21.5-30)*0.83/(S.run()[0]['C4-quad-elbow-pods']['hover']['Psh']))**(2/3))
h=res["C4-quad-elbow-pods"]["hover"]; print("C4 Psh",h["Psh"],"caps",h["caps"],"minutes",h["minutes"])
# bus current hover
print("hover bus W",h["Pbus"],"A at 26V",h["Pbus"]/26,"C",h["Pbus"]/26/2.7, "A at 21.5V",h["Pbus"]/21.5)
# 6 sagitta for 160 mm folded prop
for L in (0.16,0.20):
    print("sagitta chord",L, 0.15-math.sqrt(0.15**2-(L/2)**2))
# 7 thrust moment with 0.30 m thigh
for lever in (0.16,0.272):
    print("lever",lever,"hover M",14.2*lever*(M/5.779), "peak at 1.32:",1.32*T/4*lever)
# 8 yaw lock
print("peak thrust 1.32 per prop",1.32*T/4,"moment",1.32*T/4*0.16)
# ranking sensitivities
def rerun(mod):
    old=copy.deepcopy(S.C)
    mod(S.C)
    rr,tt=S.run(dict(fm=1,mass=1,servo=1))
    S.C.clear(); S.C.update(old)
    return {k:round(v,2) for k,v in sorted(tt.items(),key=lambda kv:-kv[1])}
print("base",rerun(lambda c:None))
print("C4 parts 90",rerun(lambda c:c["C4-quad-elbow-pods"].update(parts=90)))
print("C4 parts 90, em 5",rerun(lambda c:c["C4-quad-elbow-pods"].update(parts=90,em=5)))
print("C4 walk with lock (relief toggle, d same)",rerun(lambda c:c["C4-quad-elbow-pods"].update(relief="toggle")))
# hover with download baked: lower fm effective
def dl(c):
    S.C["C4-quad-elbow-pods"]["M_stated"]+=0.0
print("C4 FM .45 (download proxy)",{k:round(v,2) for k,v in S.run(dict(fm=0.9,mass=1,servo=1))[1].items()})
