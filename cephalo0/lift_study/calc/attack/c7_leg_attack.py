import math, numpy as np
G=9.81; M=4.9119; W=M*G
L1,L2=0.120,0.153
def ik(P):
    r=np.linalg.norm(P); phi=math.atan2(P[0],-P[1])
    g=math.acos((L1**2+r**2-L2**2)/(2*L1*r)); return phi+g, phi-g
def fk(t1,t2):
    E1=L1*np.array([math.sin(t1),-math.cos(t1)]); E2=L1*np.array([math.sin(t2),-math.cos(t2)])
    dv=E2-E1; dd=np.linalg.norm(dv); a=dd/2; hh=math.sqrt(max(L2**2-a**2,0)); mid=(E1+E2)/2
    n=np.array([-dv[1],dv[0]])/dd; P1=mid+hh*n; P2=mid-hh*n
    return P1 if P1[1]<P2[1] else P2
def tau(P,f):
    t1,t2=ik(P); e=1e-6; J=np.zeros((2,2))
    for j in range(2):
        dt=[0,0]; dt[j]=e; J[:,j]=(fk(t1+dt[0],t2+dt[1])-fk(t1,t2))/e
    return J.T@f, np.linalg.det(J), np.linalg.norm(P)/(L1+L2)
rf=0.23
Fw=0.5*W*(1-0.04/rf)
print(f"M {M} W {W:.1f}  worst 3-leg stance leg load Fw={Fw:.1f} N")
print("-- study model: end effector = ground foot at (0.08,-0.219) --")
for mu in (0.3,0.5,0.8):
    best=0
    for s in (1,-1):
        t,dj,ext=tau(np.array([0.08,-0.219]),np.array([s*mu*Fw,Fw])); best=max(best,max(abs(t)))
    print(f"  mu {mu}: worst servo {best:.2f} Nm ({best/0.98:.2f}x rated, {best/2.94:.2f}x stall) ext {ext:.0%}")
print("-- ankle model: wedge 0.150 m high hangs from ankle; end effector (0.08, -(0.219-0.150)) --")
for mu in (0.0,0.1,0.3):
    best=0
    for s in (1,-1):
        P=np.array([0.08,-0.069]); t,dj,ext=tau(P,np.array([s*mu*Fw,Fw])); best=max(best,max(abs(t)))
    print(f"  horizontal/vertical {mu}: worst servo {best:.2f} Nm  extension {ext:.0%} detJ {dj:.4f}")
print("-- stand-up, study's own foot-as-end-effector model, 4 legs share W/4, foot slides from under the ball to d=0.08 --")
F4=W/4
for d,h in ((-0.15,0.15),(-0.08,0.17),(0.0,0.19),(0.04,0.205),(0.08,0.219)):
    P=np.array([d,-h])
    out=[]
    for mu in (0.3,0.8):
        best=0
        for s_ in (1,-1):
            t,dj,ext=tau(P,np.array([s_*mu*F4,F4])); best=max(best,max(abs(t)))
        out.append(round(best,2))
    print(f"  foot d={d:+.2f} h={h:.3f}: ext {np.linalg.norm(P)/(L1+L2):.0%} worst servo mu0.3/0.8 = {out} Nm")
print("-- foot friction horizontal on STS3215 yaw: tangential 0.5F at 0.08 m:", 0.5*Fw*0.08)
print("-- out-of-plane bending: tangential force 0.3F x ankle depth 0.219 ->", 0.3*Fw*0.219, "N m about radial axis on servo bearings")
# stance margin
print("-- stability margin geometry: feet at r=0.23, 3 stance legs, CG on the edge when centred --")
feet=np.array([[.23,0],[0,.23],[-.23,0]])
for sh in (0.04,):
    cg=np.array([0,sh]); print("  margin to nearest edge", sh*1000,"mm; tilt tolerance at CG height 0.2 m:", math.degrees(math.atan(sh/0.2)),"deg")
# energy/thermal
for tq in (2.45,1.0):
    print(f"  hold {tq} Nm: copper {(tq/1.09)**2*4.44:.1f} W per servo; 3 servos {3*(tq/1.09)**2*4.44:.0f} W")
