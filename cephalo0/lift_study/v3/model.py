"""Cephalo-0 whole-vehicle design model: arms are blades on rotating shell sections, legs, and fold up into a rolling ball.
Every table value is [guessed] or [recall] unless a comment says [repo]. Nothing here is measured. Hand-built analytic model, not a simulation of hardware.
"""
import numpy as np, math, itertools, random
from bem import hover
from stow import stow
RHO=1.2; G=9.81

# ---------- joint motor classes (mass kg, stall N m, no-load rad/s, cost USD, size mm) ----------
JM={
 'STS3215':   dict(m=0.055,stall=2.94,w=4.7,cost=25,dim=(45,35,25),exotic=0),   # stall [repo], rest recall
 'STS3250':   dict(m=0.075,stall=4.9, w=3.0,cost=40,dim=(46,38,26),exotic=0),   # stall implied by repo 2.3 N m = 47 % [repo]
 'DS3225':    dict(m=0.060,stall=2.45,w=4.5,cost=18,dim=(40,40,20),exotic=0),
 'MG996R':    dict(m=0.055,stall=1.0, w=5.2,cost=6, dim=(40,37,20),exotic=0),
 'MG90S':     dict(m=0.0134,stall=0.22,w=10.0,cost=4,dim=(23,12,29),exotic=0),   # [recall] 2.2 kg-cm @4.8 V, 13.4 g, ~0.1 s/60deg
 'SCS0009':   dict(m=0.0045,stall=0.15,w=10.0,cost=9,dim=(23,29,12),exotic=0),
 'N20worm':   dict(m=0.012,stall=0.35,w=1.5,cost=7, dim=(30,12,10),exotic=0),
 'XL430':     dict(m=0.057,stall=1.4, w=6.0,cost=50,dim=(46,34,28),exotic=0),
 'NEMA17-10': dict(m=0.30, stall=2.5, w=2.0,cost=55,dim=(60,42,42),exotic=0),
 'RMD-X6':    dict(m=0.50, stall=9.0, w=8.0,cost=350,dim=(70,70,40),exotic=0),
}
# ---------- flight motor classes ----------
FMT={
 'T4006':  dict(m=0.095,Pc=220, Pp=420, Qp=0.85,rpm=9000,cost=65),
 'T5008':  dict(m=0.155,Pc=350, Pp=750, Qp=1.6, rpm=8000,cost=100),
 'T6007':  dict(m=0.26, Pc=600, Pp=1150,Qp=2.6, rpm=3800,cost=150),
 'T8108':  dict(m=0.47, Pc=1100,Pp=1900,Qp=4.6, rpm=2400,cost=210),
}
HINGE={'printed':(1500,0.0,0.0),'steel-yoke':(3000,0.04,6.0),'alu-bracket':(5000,0.09,14.0)}   # root hinge: allowable N [guessed], mass kg, cost USD per arm
DRIVE={ # ratio, efficiency, mass kg per rotor, cost
 'direct':(1,1.00,0.0,0), 'belt2':(2,0.96,0.06,12), 'belt3':(3,0.96,0.08,15), 'belt4':(4,0.95,0.09,15), 'gear5':(5,0.90,0.12,40)}
PT={ # power transfer to the rotating sections: mass, cost, rpm limit, custom
 'slipring':(0.05,20,800,0), 'pogo':(0.02,10,1e9,0), 'rotor_batt':(0.12,25,1e9,0), 'contactless':(0.04,40,1e9,1)}
LOCK={'pin':(0.03,12),'hirth':(0.05,8),'dog':(0.06,15)}
PM={'cant':(2.5,0.0,0.0),'servo':(0.5,0.035,10.0),'passive':(1.5,0.01,2.0)}   # pitch method: error deg, mass kg per arm, cost per arm
ATT={ # attitude control: mass, cost, authority N m (given by function below for move_mass), custom
 'move_mass':(0.15,30,None,0), 'swash':(0.14,45,1.2,0), 'torque_cyclic':(0.0,5,0.4,1), 'vanes':(0.08,15,0.10,0)}

# ---------- arm geometry ----------
def arm_dims(g):
    return g['seg_w'],g['seg_l'],g['seg_t']

def seg_mass(w,l,t):
    A=2*(w*l+w*t+l*t); return A*0.002*1270*0.8   # 2 mm printed wall, 80 % fill factor [guessed]

def motor_fits(mname,g):
    w,l,t=g['seg_w']*1000,g['seg_l']*1000,g['seg_t']*1000
    box=sorted([w-6,l-4,t-4],reverse=True); mot=sorted(JM[mname]['dim'],reverse=True)
    return all(m<=b for m,b in zip(mot,box))

# ---------- legs ----------
_ws_cache={}
def workspace(a,b,D,alo=-25,ahi=80,blo=-45,bhi=45):
    key=(round(a,3),round(b,3),round(D,3))
    if key in _ws_cache: return _ws_cache[key]
    A=np.radians(np.linspace(alo,ahi,106)); B=np.radians(np.linspace(blo,bhi,91))
    AA,BB=np.meshgrid(A,B,indexing='ij')
    x=a*np.cos(AA)+b*np.sin(BB); z=a*np.sin(AA)+b*np.cos(BB)   # drop below hip
    ok=np.abs(z-D)<0.004
    if ok.sum()<2: res=(0.0,0.0,0.0,float(z.max()))
    else:
        xs=x[ok]; xmin,xmax=xs.min(),xs.max()
        # foot lift: how much the drop can shrink at the stance x
        res=(float(xmin),float(xmax),float(max(0.0,D-z[(np.abs(x-0.5*(xmin+xmax))<0.004)].min()) if (np.abs(x-0.5*(xmin+xmax))<0.004).any() else 0.0),float(z.max()))
    _ws_cache[key]=res; return res

def hull_margin(P):
    P=sorted(map(tuple,P))
    if len(P)<3: return -1.0
    def cross(o,a,b): return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
    lo=[]
    for p in P:
        while len(lo)>=2 and cross(lo[-2],lo[-1],p)<=0: lo.pop()
        lo.append(p)
    up=[]
    for p in reversed(P):
        while len(up)>=2 and cross(up[-2],up[-1],p)<=0: up.pop()
        up.append(p)
    H=lo[:-1]+up[:-1]
    if len(H)<3: return -1.0
    m=1e9
    for i in range(len(H)):
        p,q=H[i],H[(i+1)%len(H)]; d=(q[0]-p[0],q[1]-p[1]); n=math.hypot(*d)
        s=(d[0]*(0-p[1])-d[1]*(0-p[0]))/n   # signed distance of the origin (CG) to edge (positive = inside for CCW)
        m=min(m,s)
    return m

def stability(n,r_hip,x_foot,yaw_deg):
    best=-1e9
    ang0=[2*math.pi*i/n+math.pi/4 for i in range(n)]
    rest=ang0[1:]   # leg 0 lifted
    signs=[(1,)] if yaw_deg==0 else list(itertools.product((-1,1),repeat=len(rest)))
    for sg in signs:
        P=[]
        for a,s in zip(rest,sg if yaw_deg else [0]*len(rest)):
            hx,hy=r_hip*math.cos(a),r_hip*math.sin(a)
            ya=a+s*math.radians(yaw_deg)       # yawed leg direction
            P.append((hx+x_foot*math.cos(ya),hy+x_foot*math.sin(ya)))
        best=max(best,hull_margin(P))
    return best

def leg_eval(L,g,Rball,mass,arm_mass,n,D_override=None):
    """L: leg option. returns dict of walking metrics for the vehicle."""
    l=g['seg_l']; m=L['stance_m']
    if m>g['segs']: return dict(ok=False,why='stance segments exceed arm segments')
    a=math.ceil(m/2)*l; b=(m//2)*l
    al=math.radians(L['alpha']); be=math.radians(L['beta'])
    Dreq=Rball*(1+0.574)+0.02
    if D_override is not None: Dreq=D_override
    x=a*math.cos(al)+b*math.sin(be); drop=a*math.sin(al)+b*math.cos(be)
    # stance pose is the pose that reaches the required drop; if the pose gives less drop, extend by choosing alpha such that drop=Dreq
    # solve alpha for drop = Dreq with beta fixed
    sol=None
    for adeg in np.linspace(5,80,151):
        z=a*math.sin(math.radians(adeg))+b*math.cos(be)
        if z>=Dreq: sol=adeg;break
    if sol is None: return dict(ok=False,why='legs too short to lift the ball %.0f mm: max drop %.0f'%(Dreq*1000,(a+b*math.cos(be))*1000))
    al=math.radians(sol); x=a*math.cos(al)+b*math.sin(be)
    F3=mass*G/(3 if n>=4 else 2)   # on 3 legs (4+ legs); 3-leg robots lift one leg too: 2 legs bear it
    Wl=arm_mass*G                    # weight of the arm itself on the hip [N]
    Th=F3*x+0.5*Wl*x*0.5
    Tk=F3*abs(b*math.sin(be))+0.5*Wl*0.25*b
    if L['spring']: Th*=0.6
    hm=JM[L['hip']]; dm=JM[L['dist']]
    hold_h=hm['stall']/2.0; hold_d=dm['stall']/2.0
    marg_h=hold_h/max(Th,1e-6); marg_d=hold_d/max(Tk,1e-6)
    r_hip=0.82*Rball
    yaw=12.0 if L['yaw']=='turret' else 0.0
    marg_stab=stability(n,r_hip,x,yaw)*1000   # mm (geometric)
    xmin,xmax,lift,zmax=workspace(a,b,Dreq)
    stroke=(xmax-xmin)*(1.0+0.12*(L['k']-2))
    wmin=0.6*min(hm['w'],dm['w'])
    vf=0.5*wmin*(a+b)
    t_sw=(stroke+2*max(lift,0.02))/max(vf,1e-6)
    t_cycle=n*t_sw+stroke/(0.3*vf)
    speed=stroke/t_cycle*1000   # mm/s
    dof=L['k']+(1 if L['yaw']=='turret' else 0)+(0.5 if L['yaw']=='section' else 0)
    return dict(ok=True,a=a,b=b,x=x,alpha=sol,drop=drop if False else Dreq,Th=Th,Tk=Tk,marg_h=marg_h,marg_d=marg_d,stab=marg_stab,
                stroke=stroke*1000,lift=lift*1000,speed=speed,dof=dof)

def arm_eval(L,S,g,n):
    """mass, cost, motors, CG radius fraction of one arm; both leg option and blade option matter."""
    w,l,t=arm_dims(g); sm=seg_mass(w,l,t)*g['segs']
    hm=JM[L['hip']]; dm=JM[L['dist']]
    k=L['k']; segs=g['segs']
    motors=[]   # (mass, cost, fraction of arm length where it sits)
    # stance-chain joints: hip + (k-1) distal
    if L['act']=='segment':
        motors.append((hm['m'],hm['cost'],0.0))
        for j in range(1,k): motors.append((dm['m'],dm['cost'],j/segs))
        extra_mass=0.0; extra_cost=0.0
    else: # belt/cable root: all stance motors clustered at the hip, transmission along the arm
        for j in range(k): motors.append((hm['m'] if j==0 else dm['m'],hm['cost'] if j==0 else dm['cost'],0.0))
        extra_mass=0.03*k; extra_cost=6.0*k
    rem=segs-k
    if rem>0:
        if L['rem']=='individual':
            for j in range(rem): motors.append((dm['m'],dm['cost'],(k+j)/segs))
        else:
            motors.append((dm['m'],dm['cost'],0.5)); extra_mass+=0.02*rem; extra_cost+=2.0*rem
    if L['yaw']=='turret': motors.append((hm['m'],hm['cost'],0.0)); extra_mass+=0.03
    if g.get('double_fold'): motors.append((dm['m'],dm['cost'],0.5))
    mm=sum(x[0] for x in motors); mc=sum(x[1] for x in motors)
    wiring=0.015*segs
    hg=HINGE[g.get('hinge','printed')]
    arm_mass=sm+mm+extra_mass+wiring+hg[1]
    # CG radius from arm root (fraction of arm length) for centrifugal load
    mom=sm*0.5+sum(x[0]*x[2] for x in motors)+ (extra_mass+wiring)*0.4
    cgf=mom/arm_mass
    return dict(mass=arm_mass,cost=mc+extra_cost+segs*3.0+hg[2],cgf=cgf,motors=len(motors),motor_mass=mm,seg_mass=sm)

# ---------- rolling ----------
def roll_eval(Rl,mass,Rball,legmass_total,flight_motor_Qp,Qhover):
    t=Rl['type']; M=mass
    out=dict(added_mass=0.0,added_cost=0.0,extra_motors=0,slope=0.0,speed=0.0,note='',needs_tip=False,steer=True)
    if t in ('pendulum1','pendulum2'):
        mp=Rl['mp']; e=Rl['e']*Rball; mo=JM[Rl['motor']]
        s=min(1.0,0.8*mp*e/(M*Rball)); out['slope']=math.degrees(math.asin(s))
        out['speed']=min(mo['w']*Rl['gear_inv']*Rball*0.5, 0.8*math.sqrt(max(s,0.01)*G*Rball)*2)  # drive-speed or pendulum swing limit
        out['added_mass']=mp*(0.0 if Rl['uses_battery'] else 1.0)+mo['m']*(2 if t=='pendulum2' else 1)+0.12
        out['added_cost']=mo['cost']*(2 if t=='pendulum2' else 1)+15; out['extra_motors']=2 if t=='pendulum2' else 1
        out['steer']=(t=='pendulum2')
        out['note']='%s %.2f kg at %.2f R'%(t,mp,Rl['e'])
    elif t=='cart':
        mc=Rl['mp']; mo=JM[Rl['motor']]
        s=min(1.0,0.8*0.9*mc/M); out['slope']=math.degrees(math.asin(s))
        out['speed']=min(mo['w']*0.5*Rl['wheel_r']*2,1.5)
        out['added_mass']=mc+2*mo['m']+0.1*(1 if True else 0)-(mc if Rl['uses_battery'] else 0)
        out['added_cost']=2*mo['cost']+20; out['extra_motors']=2
    elif t=='bandwheel':   # flight motors drive the band like a wheel; ball lies on its band with the mast horizontal
        Fq=min(flight_motor_Qp, 2.6)/Rball*0.9
        s=min(1.0,Fq/(M*G)); out['slope']=math.degrees(math.asin(s)); out['speed']=min(2.5,1.5)
        out['added_mass']=0.04; out['added_cost']=10; out['extra_motors']=0; out['needs_tip']=True; out['steer']=False
        out['note']='band wheel, needs mast horizontal'
    elif t=='slider':      # battery slides two axes: tumble by moving the CG
        mb=Rl['mp']; d=Rl['e']*Rball; s=min(1.0,0.5*mb*d/(M*Rball)); out['slope']=math.degrees(math.asin(s)); out['speed']=0.08
        out['added_mass']=0.1; out['added_cost']=25; out['extra_motors']=2
    elif t=='armshift':    # arms (with a motor per joint) move their own mass to tumble the ball
        d=0.6*Rball*Rl['frac']; s=min(1.0,0.5*legmass_total*d/(M*Rball)); out['slope']=math.degrees(math.asin(s)); out['speed']=0.06
        out['note']='uses leg motors'
    elif t=='reaction':    # reaction wheel on a horizontal axis
        mo=JM[Rl['motor']]; Iw=Rl['mp']*0.04**2*0.5*0+0.5*Rl['mp']*0.05**2
        s=min(1.0,0.35*Rl['mp']*0.1/(M*Rball)*8); out['slope']=math.degrees(math.asin(min(s,0.3))); out['speed']=0.4
        out['added_mass']=Rl['mp']+mo['m']+0.05; out['added_cost']=mo['cost']+10; out['extra_motors']=1; out['steer']=False
    return out

def leg_eval_multi(L,g,Rball,mass,arm_mass,n,rootinfo,nr,apr):
    """v3.5: legs root at different heights/radii on the stacked rotor sections. rootinfo=[(r0,z)] per rotor.
    Required drop from a root = ball-centre height + root z (roots below the centre need shorter legs).
    Stability is computed from the real foot polygon (one leg lifted at a time, CG at the axis)."""
    H=Rball*(1+0.574)+0.02
    res=[]
    for (r0,z) in rootinfo:
        best=None
        for m in range(2,g['segs']+1):          # each rotor's legs use as many segments as the drop needs; the rest stay folded up
            L2=dict(L); L2['stance_m']=m; L2['k']=L['k']
            q=leg_eval(L2,g,Rball,mass,arm_mass,n,D_override=max(0.05,H+z))
            if not q['ok']: continue
            score=min(q['marg_h'],q['marg_d'])
            if best is None or (score>=1.0 and (best[0]<1.0 or q['Th']<best[1]['Th'])) or (best[0]<1.0 and score>best[0]): best=(score,q)
        if best is None: return leg_eval(L,g,Rball,mass,arm_mass,n,D_override=max(0.05,H+z))
        res.append(best[1])
    for r in res:
        if not r['ok']: return r
    out=dict(res[0]); 
    for key in ('marg_h','marg_d','speed','stroke','lift'): out[key]=min(r[key] for r in res)
    for key in ('Th','Tk'): out[key]=max(r[key] for r in res)
    feet=[]
    for k,(r0,z) in enumerate(rootinfo):
        for j in range(apr):
            az=math.radians((k+nr*j)*360.0/n)
            rr=r0+res[k]['x']; feet.append((rr*math.cos(az),rr*math.sin(az)))
    m=1e9
    for i in range(len(feet)):
        P=[f for q,f in enumerate(feet) if q!=i]
        m=min(m,hull_margin(P))
    out['stab']=m*1000; out['x']=min(r['x'] for r in res)
    return out

# ---------- whole vehicle ----------
def evaluate(V,full=False):
    g=V['g']; L=V['L']; S=V['S']; Rl=V['R']; Rb_ball=g['R']; Wh=V['Wh']; PERT=V.get('pert',{})
    n=S['n_rotors']*S['arms_per_rotor']; nr=S['n_rotors']; apr=S['arms_per_rotor']
    res=dict(id=V['id'],n_arms=n); fails=[]; warns=[]
    # --- geometry gates
    if apr<2: fails.append('G3 one blade per rotor'); 
    arm_len=g['segs']*g['seg_l']
    if g['seg_w']<g['seg_l']-1e-9: fails.append('G3 segment not wider than long (Forest: wider than they are long)')
    stow_max=(1.3 if g.get('double_fold') else 0.75)*math.pi*Rb_ball
    if arm_len>stow_max: fails.append('G3 arm longer than the stow arc (%.0f > %.0f mm)'%(arm_len*1000,stow_max*1000))
    stow_len=(math.ceil(g['segs']/2)*2*g['seg_l']) if g.get('double_fold') else arm_len   # an odd arm folds at a joint: the longer half sets the arc
    st_ok,st_roots,st_arc=stow(round(Rb_ball,4),round(g['seg_w'],4),nr,apr,round(stow_len,4),bool(g.get('double_fold')),round(g['seg_t'],4))
    if not st_ok: fails.append('G3 arms cannot all stow in their own meridian slots (arc %.0f deg)'%st_arc)
    root_r=[Rb_ball*math.cos(rt[0]) for rt in st_roots] if st_ok else [0.82*Rb_ball*0.9]*nr
    cos_lat=0.82*(0.92 if nr==3 else 1.0)
    avail=0.85*2*math.pi*Rb_ball*cos_lat
    need=apr*g['seg_w']*(2 if g.get('double_fold') else 1)
    if need>avail: fails.append('G3 arms do not fit around the section (%.0f > %.0f mm)'%(need*1000,avail*1000))
    sag=Rb_ball-math.sqrt(Rb_ball**2-(g['seg_w']/2)**2)
    if sag>0.35*g['seg_t']: fails.append('G3 wide segment sagitta %.1f mm too big for t'%(sag*1000))
    for mn in {L['hip'],L['dist']}:
        if not motor_fits(mn,g): fails.append('G3 %s motor does not fit a %.0fx%.0fx%.0f segment'%(mn,g['seg_w']*1000,g['seg_l']*1000,g['seg_t']*1000)); break
    r_in=Rb_ball-g['seg_t']*(2 if g.get('double_fold') else 1)-0.004   # v3.3: a double-folded arm stacks two layers in the shell
    cav=4/3*math.pi*r_in**3*1000
    need_cav=1.8+Wh/250*1.5+0.3*nr
    if cav<need_cav: fails.append('G3 cavity %.1f L < %.1f L'%(cav,need_cav))
    # --- mass loop
    arm=arm_eval(L,S,g,n); mass=5.3
    Dr=DRIVE[S['drive']]; fm=FMT[S['motor']]; pt=PT[S['pt']]; lk=LOCK[S['lock']]
    for _ in range(8):
        fixed=0.65*(Rb_ball/0.15)**2+0.35+0.15*nr
        batt=Wh/140.0
        flight_hw=nr*(fm['m']+0.06+Dr[2]+lk[0]+pt[0])+n*PM[S['pm']][1]
        att=ATT[S['att']]; att_m=att[0]
        rl=roll_eval(Rl,mass,Rb_ball,arm['mass']*n,fm['Qp']*Dr[0],0)
        mass_new=(fixed+batt+n*arm['mass']+flight_hw+att_m+rl['added_mass']+(0.12*nr if S['pt']=='rotor_batt' else 0))*PERT.get('mass',1.0)
        if abs(mass_new-mass)<1e-3: mass=mass_new;break
        mass=0.5*mass+0.5*mass_new
    res['mass']=mass
    # --- G1 flight
    chord=g['seg_w']; cd0=min(0.2,max(0.05,(0.045+0.15*g['seg_t']/chord)*PERT.get('cd0',1.0)))
    kappa={1:1.0,2:1.28,3:1.5}[nr]
    T=mass*G/nr
    Rbs=[r0+arm_len*0.97 for r0 in root_r]
    hs=[hover(T,Rk,chord,apr,S['pitch'],r0,cd0,kappa) for Rk,r0 in zip(Rbs,root_r)]
    hps=[hover(T,Rk,chord,apr,S['pitch']-PM[S['pm']][0],r0,cd0*1.3,kappa) for Rk,r0 in zip(Rbs,root_r)]
    if any(x is None for x in hs) or any(x is None for x in hps):
        res.update(ok=False,fails=['G1 blade produces no thrust']); return res
    h=dict(max(hs,key=lambda x:x['Q'])); hp=dict(max(hps,key=lambda x:x['Q'])); Rb=min(Rbs)
    h['rpm']=max(x['rpm'] for x in hs); h['omega']=max(x['omega'] for x in hs)     # v3.4: the smallest disk spins fastest; gate on it
    hp['rpm']=max(x['rpm'] for x in hps); hp['omega']=max(x['omega'] for x in hps)
    Pshaft=sum(x['P'] for x in hs); Pshaft_p=sum(x['P'] for x in hps)
    Pmax=max(x['P'] for x in hs)
    eta=0.83*Dr[1]
    Pel=Pshaft/eta+30.0; Pel_p=Pshaft_p/eta+30.0
    t_hover=Wh*0.85*PERT.get('energy',1.0)*60/Pel; t_hover_p=Wh*0.85*PERT.get('energy',1.0)*60/Pel_p
    Qm=h['Q']/Dr[0]; Qm_p=hp['Q']/Dr[0]
    margin_P=(fm['Pp']*nr/max(Pshaft_p,1e-6))**(2/3)
    margin_Q=(fm['Qp']*Dr[0]/max(hp['Q'],1e-6))
    margin=min(margin_P,margin_Q)
    cont_ok=Pmax<=0.8*fm['Pc']
    rpm=h['rpm']; rpm_motor=rpm*Dr[0]
    if rpm_motor>0.8*fm['rpm']: fails.append('G1 motor rpm %.0f > 80%% of no-load %.0f'%(rpm_motor,fm['rpm']))
    if t_hover<1.5: fails.append('G1 hover %.2f min < 1.5'%t_hover)
    if t_hover_p<1.0: fails.append('G1 pessimistic hover %.2f min < 1.0 (pitch error, cd0 x1.3)'%t_hover_p)
    if margin<1.25: fails.append('G1 thrust margin %.2f < 1.25'%margin)
    if not cont_ok: fails.append('G1 hover power %.0f W per motor over 80%% of continuous %.0f W'%(Pmax,fm['Pc']))
    if S['pt']=='slipring' and rpm>pt[2]: fails.append('G4 slip ring rated %d rpm, rotor turns %.0f'%(pt[2],rpm))
    if nr==1: fails.append('G1 single rotor: no yaw authority (vanes about 0.1-0.6 N m vs %.1f N m rotor torque)'%h['Q'])
    # attitude authority
    if S['att']=='move_mass':
        auth=(Wh/140.0)*G*S['move_d']
    else: auth=att[2]
    if auth<0.2: fails.append('G1 attitude authority %.2f N m < 0.2'%auth)
    # --- G4 loads
    Fc=max(arm['mass']*x['omega']**2*(r0+arm['cgf']*arm_len) for x,r0 in zip(hs,root_r)); Fc13=Fc*1.69
    allow=float(HINGE[g.get('hinge','printed')][0])
    if Fc>allow/1.5: fails.append('G4 centrifugal root load %.0f N > %.0f N (hinge %s)'%(Fc,allow/1.5,g.get('hinge','printed')))
    if Fc13>allow/1.1: warns.append('1.3x overspeed load %.0f N is over the hinge limit'%Fc13)
    # --- G2 legs
    if st_ok:
        rootinfo=[(Rb_ball*math.cos(rt[0]),Rb_ball*math.sin(rt[0])) for rt in st_roots]
        lg=leg_eval_multi(L,g,Rb_ball,mass,arm['mass'],n,rootinfo,nr,apr)
    else:
        lg=leg_eval(L,g,Rb_ball,mass,arm['mass'],n)
    if not lg['ok']: fails.append('G2 '+lg['why']); 
    else:
        if lg['dof']<3: fails.append('G2 leg DOF %.1f < 3'%lg['dof'])
        if lg['marg_h']<1.0: fails.append('G2 hip torque %.2f N m > half stall %.2f'%(lg['Th'],JM[L['hip']]['stall']/2))
        if lg['marg_d']<1.0: fails.append('G2 knee torque %.2f N m > half stall %.2f'%(lg['Tk'],JM[L['dist']]['stall']/2))
        stab=lg['stab']+((Wh/140.0)/mass*S['move_d']*1000.0 if S['att']=='move_mass' else 0)   # CG shift from sliding the pack, mm (v3.1 fix: was a flat +40)
        if stab<20: fails.append('G2 one-leg-lift stability margin %.0f mm < 20'%stab)
        if lg['speed']<5: fails.append('G2 walking speed %.1f mm/s < 5'%lg['speed'])
        if lg['stroke']<30: fails.append('G2 step stroke %.0f mm < 30'%lg['stroke'])
    # --- G5 build
    cost=(n*(arm['cost']+PM[S['pm']][2])+nr*(fm['cost']+Dr[3]+lk[1]+pt[1]+60)+att[1]+Wh*1.4+rl['added_cost']+150+60+n*10)
    custom=pt[3]+att[3]*0.5+(1 if (JM[L['hip']]['exotic'] or JM[L['dist']]['exotic']) else 0)
    if S['att']=='torque_cyclic': warns.append('flap hinges are custom work')
    if cost>3000: fails.append('G5 cost $%.0f > 3000'%cost)
    if custom>=1: fails.append('G5 custom part (%s)'%S['pt'])
    # --- rolling (one line)
    rl=roll_eval(Rl,mass,Rb_ball,arm['mass']*n,fm['Qp']*Dr[0],h['Q'])
    roll_ok=(rl['slope']>=5 or rl['speed']>=0.2)
    res.update(dict(ok=len(fails)==0,fails=fails,warns=warns,hover=t_hover,hover_p=t_hover_p,margin=margin,rpm=rpm,FM=h['FM'],Pshaft=Pshaft,Pel=Pel,tip_alpha=h['tip_alpha'],
                    Rb=Rb,Fc=Fc,auth=auth,cost=cost,n_motors=n*arm['motors']+nr+rl['extra_motors'],arm_mass=arm['mass'],
                    leg=lg,roll=rl,roll_ok=roll_ok,cav=cav,t_cd0=cd0,arm_len=arm_len))
    return res
