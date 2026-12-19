"""Peel-down leg: range of motion, step, stability, torque. Cephalo-0 (C7 leg). All numbers tagged in the study file.
Planar leg in the vertical plane of the hip yaw direction: x outward from the hip, z up.
Joints per leg: hip yaw (vertical axis at the rim), hip lift (alpha, thigh angle below horizontal), knee (beta, shin tilt from vertical), passive hanging ankle.
"""
import numpy as np, json
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Circle, Wedge

R=150.0           # ball radius [mm] [stated]
L1=100.0          # thigh [mm] [assumed, repo claws used 90]
L2=60.0           # shin [mm] [assumed]
DW=120.0          # ankle to wedge pole, hanging wedge [mm] [assumed: wedge is ~150 deep, ankle sits 30 mm below the rim]
ALPHA=(-25.0,80.0)  # hip lift range, deg, + is thigh below horizontal [assumed servo range 270 deg minus linkage]
BETA=(-45.0,45.0)   # knee range from vertical [assumed]
M=5.3; G=9.81

def foot(alpha,beta,yaw=0.0):
    a=np.radians(alpha); b=np.radians(beta)
    x=L1*np.cos(a)+L2*np.sin(b)
    z=-(L1*np.sin(a)+L2*np.cos(b)+DW)
    return x,z

# workspace
A=np.linspace(*ALPHA,181); B=np.linspace(*BETA,91)
pts=np.array([foot(a,b) for a in A for b in B])
# stand pose: foot 80 mm out beyond the rim? choose stance
def solve_for(x_t,z_t):
    best=None
    for a in A:
        for b in B:
            x,z=foot(a,b)
            e=np.hypot(x-x_t,z-z_t)
            if best is None or e<best[0]: best=(e,a,b)
    return best
# stance: hip height above floor H such that feet are at r_f=231 from axis -> x = 231-150=81 mm from hip
x_st=81.0
res={}
# choose hip height giving alpha ~ 45, beta~ 0
for H in np.arange(150,300,2):
    e,a,b=solve_for(x_st,-H)
    if e<0.8: res.setdefault('stance',[]).append((H,a,b))
st=res['stance']
H0,a0,b0=min(st,key=lambda t:abs(t[1]-45)) if st else (0,0,0)
# step: constant height H0, foot x range
xs=[]
for x_t in np.arange(-100,300,2):
    e,a,b=solve_for(x_t,-H0)
    if e<0.8: xs.append((x_t,a,b))
xmin=min(x[0] for x in xs); xmax=max(x[0] for x in xs)
# lift clearance: at x_st, how high can foot raise (z up) keeping x
lift=0
for dz in np.arange(0,120,2):
    e,a,b=solve_for(x_st,-H0+dz)
    if e<0.8: lift=dz
# hip yaw range
YAW=(-40.0,40.0)  # deg [assumed; neighbours' eighth hips are 90 deg apart, 80 deg total sweep leaves clearance]
# torque: foot load F on 3 legs, hip lift torque = F*x_foot_from_hip (vertical load, friction ignored)
F3=M*G/3.0; F4=M*G/4.0
x0,z0=foot(a0,b0)
tau_lift3=F3*x0/1000; tau_lift4=F4*x0/1000
# knee torque: load F at foot, knee at thigh end; horizontal distance knee->foot = L2 sin b
tau_knee3=F3*abs(L2*np.sin(np.radians(b0)))/1000
# stability
r_f=R+x0
def margin(psi,rf):
    ang=np.radians([135-psi,225,315+psi]); P=np.c_[rf*np.cos(ang),rf*np.sin(ang)]
    m=1e9
    for i in range(3):
        p,q=P[i],P[(i+1)%3]; d=q-p; n=np.array([-d[1],d[0]])/np.linalg.norm(d)
        s=np.dot(-p,n)  # origin relative to edge
        m=min(m,abs(s)) if True else m
    # inside test
    s=[(P[(i+1)%3][0]-P[i][0])*(-P[i][1])-(P[(i+1)%3][1]-P[i][1])*(-P[i][0]) for i in range(3)]
    inside=all(v>0 for v in s) or all(v<0 for v in s)
    return (m if inside else -m)
marg={psi:margin(psi,r_f) for psi in (0,5,10,15,20)}
out=dict(H0=H0,alpha_stand=a0,beta_stand=b0,foot_x_from_hip=x0,foot_r=r_f,step_x_min=xmin,step_x_max=xmax,step_stroke=xmax-xmin,max_foot_lift=lift,
 tau_hip_lift_4legs=tau_lift4,tau_hip_lift_3legs=tau_lift3,tau_knee_3legs=tau_knee3,margin_by_yaw_deg=marg,yaw_range=YAW)
json.dump(out,open('/mnt/project-files/cephalo0/lift_study/calc/legs/peel_leg_out.json','w'),indent=1,default=float)
print(json.dumps(out,indent=1,default=float))

# ---------- figure
fig,ax=plt.subplots(1,4,figsize=(21,5.6))
def draw_leg(axx,a,b,ghost=False,col='tab:blue',hipx=R,hipz=0.0,H=0):
    ax_=np.radians(a); bb=np.radians(b)
    kx=hipx+L1*np.cos(ax_); kz=hipz-L1*np.sin(ax_)
    fx=kx+L2*np.sin(bb); fz=kz-L2*np.cos(bb)
    axx.plot([hipx,kx,fx],[hipz,kz,fz],'-o',color=col,lw=4,ms=7,alpha=0.35 if ghost else 1)
    # wedge hanging from ankle (profile triangle: wide at top, pole at bottom)
    w=44
    wedge=Polygon([[fx-w,fz],[fx+w,fz],[fx,fz-DW]],closed=True,fc='#f4c27a' if not ghost else '#f4c27a55',ec='k',lw=1)
    axx.add_patch(wedge)
    return (hipx,hipz),(kx,kz),(fx,fz-DW)
# (a) ball
a0x=ax[0]; a0x.set_title('1. Closed ball: eighths are the lower half',fontsize=11)
a0x.add_patch(Wedge((0,0),R,0,180,fc='#cfd8e3',ec='k')); a0x.add_patch(Wedge((0,0),R,180,360,fc='#f4c27a',ec='k'))
for x in (-75,0,75): a0x.plot([x,x],[0,-np.sqrt(R**2-x**2)],'k:',lw=0.8)
a0x.text(0,70,'fixed dome\n(blades folded in grooves)',ha='center'); a0x.text(0,-70,'4 eighths\n(curved face out, pole down)',ha='center',fontsize=9)
a0x.set_xlim(-200,330); a0x.set_ylim(-330,200)
# (b) peel sequence
bx=ax[1]; bx.set_title('2. Peel out and down (hip lift, then knee)',fontsize=11)
bx.add_patch(Wedge((0,0),R,0,180,fc='#cfd8e3',ec='k'))
for (alpha,beta,col,lab) in [(-20,-20,'0.7','folded: thigh up in shell slot'),(25,-10,'tab:green','half open'),(a0,b0,'tab:blue','stand')]:
    draw_leg(bx,alpha,beta,ghost=(col!='tab:blue'),col=col)
bx.set_xlim(-200,330); bx.set_ylim(-330,200); bx.text(-190,170,'ghosts: folded, half open',fontsize=9)
# (c) workspace
cx=ax[2]; cx.set_title(f'3. Foot workspace (hip at 0): step {xmax-xmin:.0f} mm, lift {lift:.0f} mm',fontsize=11)
cx.scatter(pts[:,0],pts[:,1],s=1,c='#9ecae1'); cx.axhline(-H0,color='r',lw=1,ls='--'); cx.text(-95,-H0+5,f'stance height {H0:.0f} mm',color='r',fontsize=9)
cx.plot([xmin,xmax],[-H0,-H0],'r-',lw=4); cx.plot(0,0,'ko'); cx.set_aspect('equal'); cx.set_xlim(-130,200); cx.set_ylim(-330,20)
# (d) top view
dx=ax[3]; dx.set_title(f'4. One leg up: hip yaw 10 deg gives {marg[10]:.0f} mm margin (0 deg: {marg[0]:.0f})',fontsize=11)
dx.add_patch(Circle((0,0),R,fc='#e8eef5',ec='k'))
for i,ang in enumerate([45,135,225,315]):
    r=np.radians(ang); dx.plot(r_f*np.cos(r),r_f*np.sin(r),'o',color='lightgray' if ang==45 else 'tab:blue',ms=11)
    dx.plot([R*np.cos(r),r_f*np.cos(r)],[R*np.sin(r),r_f*np.sin(r)],'-',color='gray',lw=1)
psi=10; angs=np.radians([135-psi,225,315+psi]); Pp=np.c_[r_f*np.cos(angs),r_f*np.sin(angs)]
dx.add_patch(Polygon(Pp,closed=True,fc='none',ec='tab:green',lw=2)); dx.plot(Pp[:,0],Pp[:,1],'s',color='tab:green')
dx.plot(0,0,'r*',ms=14); dx.set_aspect('equal'); dx.set_xlim(-300,300); dx.set_ylim(-300,300)
dx.text(-290,-285,'light dot = lifted leg; green = support triangle; star = CG',fontsize=9)
for a_ in ax: a_.grid(alpha=0.2)
plt.tight_layout(); plt.savefig('/mnt/project-files/cephalo0/lift_study/fig_peel_legs.png',dpi=130)
