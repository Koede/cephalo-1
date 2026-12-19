import numpy as np, math
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
R=0.18; SL=0.08; SW=0.09; ST=0.028; NS=4
# sections by latitude (deg): dome fixed, band A, band B, cap
SEC=[('fixed upper body (eye)',90,28,'#d9d9d9'),('rotor 1 band',28,-4,'#7fb2e5'),('rotor 2 band',-4,-34,'#8fd19e'),('rotor 3 cap',-34,-90,'#f2b27a')]
ARMCOL=['#2d6cb0','#2f9a4c','#d9772b']; ROOT_LAT=[12,-19,-52]
AZ=[0,60,120]
def U(a): return np.array([math.cos(a),math.sin(a),0.0])
def box(p,u,w,L,W,T):
    u=u/np.linalg.norm(u); w=w-np.dot(w,u)*u; w/=np.linalg.norm(w); t=np.cross(u,w)
    c=[]
    for a in (0,L):
        for b in (-W/2,W/2):
            for d in (-T/2,T/2): c.append(p+a*u+b*w+d*t)
    c=np.array(c); idx=[(0,1,3,2),(4,5,7,6),(0,1,5,4),(2,3,7,6),(0,2,6,4),(1,3,7,5)]
    return [c[list(i)] for i in idx]
def add(ax,faces,col,alpha=1.0):
    ax.add_collection3d(Poly3DCollection(faces,facecolor=col,edgecolor='#222',linewidth=.5,alpha=alpha))
def sphere(ax,alpha=1.0,slots=True):
    for name,lat0,lat1,col in SEC:
        th=np.linspace(math.radians(lat1),math.radians(lat0),14); ph=np.linspace(0,2*np.pi,60)
        T,P=np.meshgrid(th,ph)
        ax.plot_surface(R*np.cos(T)*np.cos(P),R*np.cos(T)*np.sin(P),R*np.sin(T),color=col,alpha=alpha,linewidth=0,antialiased=True,shade=True)
    # eye on fixed body facing -y
    e=np.array([0,-1,0.0]); eyec=R*np.array([0,-math.cos(math.radians(55)),math.sin(math.radians(55))])
    ax.scatter(*eyec,s=260,c='black',depthshade=False); ax.scatter(*(eyec*1.01),s=70,c='#4aa3ff',depthshade=False)
    # central mast hint
def arm_roots():
    out=[]
    for k in range(3):
        for s in (0,1):
            az=math.radians(AZ[k]+180*s); lat=math.radians(ROOT_LAT[k])
            out.append((k,az,lat))
    return out
def setup(ax,lim=0.55,zlo=-0.4,zhi=0.4,elev=22,azim=-60):
    ax.set_xlim(-lim,lim); ax.set_ylim(-lim,lim); ax.set_zlim(zlo,zhi); ax.set_box_aspect((2*lim,2*lim,zhi-zlo)); ax.view_init(elev,azim); ax.set_axis_off()
def ball(ax):
    sphere(ax)
    for k,az,lat in arm_roots():
        # arm folded flush on the surface: a strip following the meridian slot, drawn as thin boxes tangent to the sphere
        for i in range(NS):
            la=lat+math.radians(i*SL/R*57.3*0)  # same lat; stack along the meridian toward the pole it stows to
        # draw 4 segments along the meridian from root latitude upward (toward the pole) for upper, downward for lower
        d=1 if k==0 else -1 if k==2 else (1 if (math.degrees(az)%360)<180 else -1)
        for i in range(NS):
            l0=lat+d*(i*SL/R); l1=lat+d*((i+1)*SL/R*0.98); lm=(l0+l1)/2
            p=(R+ST/2)*np.array([math.cos(lm)*math.cos(az),math.cos(lm)*math.sin(az),math.sin(lm)])
            tang=np.array([-math.sin(az),math.cos(az),0.0])
            mer=np.array([-math.sin(lm)*math.cos(az),-math.sin(lm)*math.sin(az),math.cos(lm)])*d
            add(ax,box(p-mer*SL/2,mer,tang,SL*0.98,SW,ST),ARMCOL[k])
    setup(ax,lim=0.26,zlo=-0.24,zhi=0.24)
def fly(ax,elev=22):
    sphere(ax)
    for k,az,lat in arm_roots():
        r0=R*math.cos(lat); z0=R*math.sin(lat)
        u=U(az); tang=np.array([-math.sin(az),math.cos(az),0.0]); pitch=math.radians(20)
        w=math.cos(pitch)*tang+math.sin(pitch)*np.array([0,0,1.0])
        for i in range(NS):
            p=np.array([0,0,z0])+u*(r0+i*SL*1.0)
            add(ax,box(p,u,w,SL*0.96,SW,ST),ARMCOL[k])
    # rotation arrows
    th=np.linspace(0,1.6*np.pi,40)
    for k,zz,sgn in [(0,0.19,1),(1,-0.2,-1),(2,-0.58,1)]:
        pass
    setup(ax,lim=0.52,zlo=-0.3,zhi=0.3,elev=elev)
def walk(ax,elev=18,azim=-60):
    ground=0.0
    # ball centre height so that lowest leg foot touches ground: legs all have 4 segments; feet z = root z - drop
    sphere(ax)
    alpha=math.radians(64); a=2*SL; b=2*SL
    feet=[]
    for k,az,lat in arm_roots():
        r0=R*math.cos(lat); z0=R*math.sin(lat); u=U(az); tang=np.array([-math.sin(az),math.cos(az),0.0])
        # thigh: 2 segments out and down 64 deg; shin: 2 segments vertical
        dth=u*math.cos(alpha)-np.array([0,0,1.0])*math.sin(alpha)
        p=np.array([0,0,z0])+u*r0
        for i in range(2):
            add(ax,box(p+dth*i*SL,dth,tang,SL*0.96,SW,ST),ARMCOL[k])
        knee=p+dth*a
        for i in range(2):
            add(ax,box(knee-np.array([0,0,1.0])*i*SL,-np.array([0,0,1.0]),tang,SL*0.96,SW*0.8,ST),ARMCOL[k])
        feet.append((knee[0],knee[1],knee[2]-b))
    fz=np.array([f[2] for f in feet]).mean()
    xs=[f[0] for f in feet]; ys=[f[1] for f in feet]
    gx,gy=np.meshgrid([-0.5,0.5],[-0.5,0.5]); ax.plot_surface(gx,gy,np.full_like(gx,fz),color='#cfd8cf',alpha=.5,linewidth=0)
    for f in feet: ax.scatter(*f,s=18,c='k',depthshade=False)
    setup(ax,lim=0.42,zlo=-0.62,zhi=0.22,elev=elev,azim=azim)
def panel(fn,title,out,size=(6,6),**kw):
    fig=plt.figure(figsize=size); ax=fig.add_subplot(111,projection='3d'); fn(ax,**kw); ax.set_title(title,fontsize=11); fig.tight_layout(); fig.savefig(out,dpi=170); plt.close(fig)
panel(ball,'C045 ball mode: arms folded flush, ball 360 mm','c045_ball.png')
panel(fly,'C045 flight: 3 rotor sections spin, 6 arms are the blades (pitched 20 deg)','c045_fly.png')
panel(walk,'C045 walking: sections locked, 6 arms are legs (thigh 2 segments, shin 2)','c045_walk.png')
panel(fly,'Flight, from the side','c045_fly_side.png',elev=2)
panel(walk,'Walking, from the side','c045_walk_side.png',elev=2,azim=-90)
fig=plt.figure(figsize=(15,5.2))
for i,(fn,t,kw) in enumerate([(ball,'1. Ball',{}),(fly,'2. Fly',{}),(walk,'3. Walk',{})]):
    ax=fig.add_subplot(1,3,i+1,projection='3d'); fn(ax,**kw); ax.set_title(t,fontsize=13)
fig.suptitle('Cephalo-0 best fit C045: 360 mm ball, 3 rotor sections, 6 arms of 4 stubby segments',fontsize=12); fig.tight_layout(); fig.savefig('c045_three_poses.png',dpi=150)
print('ok')
