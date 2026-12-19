# Blade pitch and flat-blade aero options sweep. Hand calcs only. Plain BEMT with Prandtl tip loss.
import math, json
rho,g=1.2,9.81; mu=1.8e-5
eta=0.83; Pfix=30.0; E=60.0
W=51.6            # N, 5.26 kg [repo rev6]
T1=W/2            # N per rotor, equal split [calc]
R=0.33; r0=0.12   # m tip [repo sweep], root at shell exit [guessed]
c=0.08; Nb=2      # chord 80 mm [repo], 2 blades per rotor [repo]
A=math.pi*R**2
def polar(name):
    # returns f(alpha rad)->(cl,cd)
    if name=="repo_plan":   a,a0,clmax,cd0,k=5.0,0.0,0.9,0.114,0.03   # [repo flight study planning polar]
    if name=="thin_flat":   a,a0,clmax,cd0,k=5.0,0.0,0.75,0.025,None  # t/c~2-3 % sharp edges [guessed, trend Pelletier-Mueller]
    if name=="shell_camber":a,a0,clmax,cd0,k=5.0,-2*0.067,1.1,0.035,0.02 # 6.7 % sphere sag camber, alpha_L0=-2h/c thin-airfoil [calc]; cd0,clmax [guessed]
    if name=="servo_slab":  a,a0,clmax,cd0,k=4.0,0.0,0.8,0.20,0.03   # t/c 0.33 rounded LE slab [guessed]
    def f(al):
        cl=a*(al-a0)
        if abs(cl)>clmax:   # flat-plate blend after stall
            clp=math.copysign(clmax,cl)*0.85; cl=clp
            cd=max(cd0,1.9*math.sin(abs(al))**1.0*abs(math.sin(al)))+cd0
            return cl,cd
        if k is None: cd=cd0+abs(cl*math.tan(abs(al)))*0.6   # partial loss of LE suction [guessed 0.6]
        else: cd=cd0+k*cl*cl
        return cl,cd
    return f
def rotor(theta_deg,Om,pol,N=60):
    f=polar(pol); th=math.radians(theta_deg); T=Q=0.0
    dr=(R-r0)/N
    for i in range(N):
        r=r0+(i+0.5)*dr; sig=Nb*c/(2*math.pi*r)
        lam=0.05
        for _ in range(200):
            phi=math.atan2(lam*Om*R,Om*r)
            F=2/math.pi*math.acos(math.exp(-Nb/2*(1-r/R)/max(r/R*math.sin(phi),1e-4)))
            cl,cd=f(th-phi)
            U2=(Om*r)**2+(lam*Om*R)**2
            dTb=0.5*rho*U2*c*Nb*(cl*math.cos(phi)-cd*math.sin(phi))*dr
            # momentum: dT=4 pi r rho F v^2 dr
            v=math.sqrt(max(dTb,0)/(4*math.pi*r*rho*F*dr)) if dTb>0 else 0
            lnew=v/(Om*R); 
            if abs(lnew-lam)<1e-7: break
            lam=0.5*lam+0.5*lnew
        T+=dTb; Q+=0.5*rho*U2*c*Nb*(cl*math.sin(phi)+cd*math.cos(phi))*r*dr
    return T,Q
def trim(theta,pol,T=T1):
    lo,hi=50.0,800.0
    for _ in range(60):
        m=0.5*(lo+hi); t,q=rotor(theta,m,pol)
        if t<T: lo=m
        else: hi=m
    t,q=rotor(theta,m,pol)
    P=q*m; FM=T**1.5/math.sqrt(2*rho*A)/P
    return m*60/2/math.pi,q,P,FM
out={}
print("Re at 0.75R, 1744 rpm: %.2e [calc rho V c/mu]"%(rho*(1744*2*math.pi/60*0.75*R)*c/mu))
for pol in ["repo_plan","thin_flat","shell_camber","servo_slab"]:
    rows=[]
    for th in [6,8,10,12,13,14,16,18,19,20,22,24]:
        rpm,q,P,FM=trim(th,pol); rows.append((th,rpm,q,P,FM))
    out[pol]=rows
    print("\npolar",pol," isolated rotor 25.8 N: theta, rpm, Q N m, P W, FM")
    for r_ in rows: print("  %4.0f %7.0f %6.3f %7.1f %5.3f"%r_)
# anchor to rev6: 16 deg repo_plan -> 1744/2045 rpm, 2.74 N m, coax shaft 1087 W [repo]
b=[r_ for r_ in out["repo_plan"] if r_[0]==16][0]
print("\nanchor: isolated repo_plan 16 deg rpm %.0f Q %.3f; scale rpm x%.3f(A) Q x%.3f"%(b[1],b[2],1744/b[1],2.74/b[2]))
def scaled(pol,th):
    r_=[x for x in out[pol] if x[0]==th][0]
    rA=1744*r_[1]/b[1]; rB=2045*r_[1]/b[1]; Q=2.74*r_[2]/b[2]
    Psh=1087*r_[3]/b[3]; Pbus=Psh/eta+Pfix; tmin=E*60/Pbus
    return rA,rB,Q,Q/3.6*100,Psh,tmin,r_[4]
print("\nscaled to rev6 coax (A rpm, B rpm, Q N m, %ESC 3.6, shaft W, hover min 60Wh, FM isolated)")
res={}
for pol in out:
    for th in [10,12,13,14,16,18,19,20,22]:
        s=scaled(pol,th); res[f"{pol}_{th}"]=s
        print("  %-13s %2d deg: %5.0f %5.0f %5.2f %4.0f%% %6.0f W %4.2f min FM %.3f"%(pol,th,*s))
# pitch error sensitivity around 16 deg (repo_plan) and around 13/19
print("\npitch error effect (repo_plan, scaled)")
for th0 in (16,):
    for d in (-3,-2,2,3):
        th=th0+d
        if th in [13,14,18,19]:
            s=scaled("repo_plan",th); s0=scaled("repo_plan",th0)
            print("  %d%+d: rpm A %+.1f%%, Q %+.1f%% -> %.2f N m (%.0f%% ESC), hover %.2f min"%(th0,d,(s[0]/s0[0]-1)*100,(s[2]/s0[2]-1)*100,s[2],s[3],s[5]))
json.dump({"isolated":out,"scaled":res},open("/mnt/project-files/cephalo0/lift_study/v2/calc/pitch/pitch_sweep_out.json","w"),indent=1)
