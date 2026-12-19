import json, math, sys
import numpy as np
sys.path.insert(0,'..')
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from model import leg_eval
B=json.load(open('../best_fit.json')); V=B['V']; g=V['g']; L=V['L']
R=g['R']; SL=g['seg_l']; SW=g['seg_w']; ST=g['seg_t']; NS=g['segs']; DF=g['double_fold']
roots=[(math.radians(l),m,o) for l,m,o in B['stow_roots_deg']]     # (lat rad, direction mask, azimuth offset index)
COL=['#d9772b','#2d6cb0','#2f9a4c']; SECC=['#d9d9d9','#7fb2e5','#8fd19e','#f2b27a']
# section boundaries (deg): fixed above b3; band3 between b2..b3; band2 b1..b2; cap below b1
lat=[math.degrees(r[0]) for r in roots]
bnd=[(lat[0]+lat[1])/2,(lat[1]+lat[2])/2,lat[2]+22]
SECS=[(bnd[2],90,SECC[0]),(bnd[1],bnd[2],SECC[3-0-1] if False else '#8fd19e'),(bnd[0],bnd[1],'#7fb2e5'),(-90,bnd[0],'#f2b27a')]
def U(a): return np.array([math.cos(a),math.sin(a),0.0])
def box(p,u,w,Ln,W,T):
    u=u/np.linalg.norm(u); w=w-np.dot(w,u)*u; w=w/np.linalg.norm(w); t=np.cross(u,w); c=[]
    for a in (0,Ln):
        for b in (-W/2,W/2):
            for d in (-T/2,T/2): c.append(p+a*u+b*w+d*t)
    c=np.array(c); idx=[(0,1,3,2),(4,5,7,6),(0,1,5,4),(2,3,7,6),(0,2,6,4),(1,3,7,5)]
    return [c[list(i)] for i in idx]
class Scene:
    def __init__(s): s.polys=[]; s.cols=[]; s.pts=[]
    def add(s,faces,col,lw=.4):
        for f in faces: s.polys.append(f); s.cols.append(col)
    def sphere(s,zshift=0.0):
        for lat0,lat1,col in [(a,b,c) for a,b,c in SECS]:
            n=max(2,int((lat1-lat0)/4)); th=np.radians(np.linspace(lat0,lat1,n+1)); ph=np.linspace(0,2*np.pi,48)
            for i in range(n):
                for j in range(47):
                    q=[]
                    for (t,p) in [(th[i],ph[j]),(th[i],ph[j+1]),(th[i+1],ph[j+1]),(th[i+1],ph[j])]:
                        q.append(R*np.array([math.cos(t)*math.cos(p),math.cos(t)*math.sin(p),math.sin(t)])+np.array([0,0,zshift]))
                    shade=0.75+0.25*max(0,math.cos(th[i]+0.3))*(0.6+0.4*math.cos(ph[j]+0.5))
                    s.polys.append(np.array(q)); s.cols.append(tuple(np.clip(np.array(matplotlib.colors.to_rgb(col))*shade,0,1)))
        # eye
        e=R*np.array([0,-math.cos(math.radians(62)),math.sin(math.radians(62))])+np.array([0,0,zshift]); s.pts.append((e,'black',260)); s.pts.append((e*1.01+np.array([0,0,zshift*0.0]),'#4aa3ff',70))
    def draw(s,ax,lim,zlo,zhi,elev,azim):
        pc=Poly3DCollection(s.polys,facecolors=s.cols,edgecolors=s.cols,linewidths=.15); ax.add_collection3d(pc)
        for p,c,sz in s.pts: ax.scatter(*p,s=sz,c=c,depthshade=False)
        ax.set_xlim(-lim,lim); ax.set_ylim(-lim,lim); ax.set_zlim(zlo,zhi); ax.set_box_aspect((2*lim,2*lim,zhi-zlo)); ax.view_init(elev,azim); ax.set_axis_off()
def arms():
    for k,(l,mask,off) in enumerate(roots):
        for j in range(2):
            az=math.radians(off*60+180*j); d=1 if (mask>>j)&1 else -1
            yield k,j,az,l,d
def ball(zs=0.0):
    """Ball mode: the arms ARE the sphere surface. Each sphere facet inside an arm strip is coloured as that arm (flush, no bumps).
    Fold layer 2 is underneath and not visible. Seams between segments drawn as dark lines."""
    sc=Scene(); per=(NS+1)//2
    armlist=list(arms())
    def classify(t,p):
        for k,j,az,l,d in armlist:
            hw=(SW/2)/(R*max(math.cos(t),1e-3))
            dd=abs((p-az+math.pi)%(2*math.pi)-math.pi)
            if dd>hw: continue
            x=(t-l)*d                      # distance along the arm in rad (positive = away from the root)
            if x< -0.03 or x>per*SL/R: continue
            if abs(x)<0.03 and x<0.03: return '#222222'     # root hinge band
            seam=(x/(SL/R))%1.0
            if seam>0.965 or seam<0.01: return '#222222'
            return COL[k]
        return None
    for lat0,lat1,col in SECS:
        n=max(2,int((lat1-lat0)/2)); th=np.radians(np.linspace(lat0,lat1,n+1)); ph=np.linspace(0,2*np.pi,121)
        for i in range(n):
            for j in range(120):
                tm=(th[i]+th[i+1])/2; pm=(ph[j]+ph[j+1])/2
                c=classify(tm,pm); base=c if c else col
                q=[R*np.array([math.cos(t)*math.cos(p),math.cos(t)*math.sin(p),math.sin(t)]) for (t,p) in [(th[i],ph[j]),(th[i],ph[j+1]),(th[i+1],ph[j+1]),(th[i+1],ph[j])]]
                shade=0.78+0.22*max(0,math.cos(tm+0.3))*(0.6+0.4*math.cos(pm+0.5))
                sc.polys.append(np.array(q)); sc.cols.append(tuple(np.clip(np.array(matplotlib.colors.to_rgb(base))*shade,0,1)))
    e=R*np.array([0,-math.cos(math.radians(62)),math.sin(math.radians(62))]); sc.pts.append((e,'black',260)); sc.pts.append((e*1.01,'#4aa3ff',70))
    return sc
def fly():
    sc=Scene(); sc.sphere()
    for k,j,az,l,d in arms():
        r0=R*math.cos(l); z0=R*math.sin(l); u=U(az); tang=np.array([-math.sin(az),math.cos(az),0.0]); pit=math.radians(20)
        w=math.cos(pit)*tang+math.sin(pit)*np.array([0,0,1.0])
        for i in range(NS): sc.add(box(np.array([0,0,z0])+u*(r0+i*SL),u,w,SL*0.97,SW,ST),COL[k])
    return sc
def legs_info():
    H=R*(1+0.574)+0.02; info=[]
    for l,mask,off in roots:
        z=R*math.sin(l); best=None
        for m in range(2,NS+1):
            L2=dict(L); L2['stance_m']=m
            q=leg_eval(L2,g,R,B['eval']['mass'],B['eval']['arm_mass'],6,D_override=max(0.05,H+z))
            if not q['ok']: continue
            sc_=min(q['marg_h'],q['marg_d'])
            if best is None or (sc_>=1 and (best[0]<1 or q['Th']<best[1]['Th'])) or (best[0]<1 and sc_>best[0]): best=(sc_,q,m)
        info.append(best)
    return H,info
def walk():
    sc=Scene(); sc.sphere(); H,info=legs_info(); feet=[]
    for k,j,az,l,d in arms():
        _,q,m=info[k]; a=q['a']; b=q['b']; al=math.radians(q['alpha'])
        r0=R*math.cos(l); z0=R*math.sin(l); u=U(az); tang=np.array([-math.sin(az),math.cos(az),0.0]); up=np.array([0,0,1.0])
        dth=u*math.cos(al)-up*math.sin(al); p=np.array([r0*math.cos(az),r0*math.sin(az),z0])
        na=math.ceil(m/2); nb=m//2
        for i in range(na): sc.add(box(p+dth*i*SL,dth,tang,SL*0.97,SW,ST),COL[k])
        knee=p+dth*a
        for i in range(nb): sc.add(box(knee-up*i*SL,-up,tang,SL*0.97,SW*0.85,ST),COL[k])
        foot=knee-up*b; feet.append(foot)
        # unused segments folded back over the thigh
        out=u*math.sin(al)+up*math.cos(al)
        for i in range(NS-m): sc.add(box(p+dth*(a-(i+1)*SL)+out*(ST*1.05),dth,tang,SL*0.97,SW,ST),COL[k])
    fz=np.mean([f[2] for f in feet]); 
    return sc,fz,info,H
def panel(scene,path,title,lim,zlo,zhi,elev,azim,size=(6,6),ground=None,note=None):
    fig=plt.figure(figsize=size); ax=fig.add_subplot(111,projection='3d')
    if ground is not None:
        gx,gy=np.meshgrid([-lim,lim],[-lim,lim]); ax.plot_surface(gx,gy,np.full_like(gx,ground),color='#cdd6cd',alpha=.55,linewidth=0)
    scene.draw(ax,lim,zlo,zhi,elev,azim); ax.set_title(title,fontsize=12)
    ax.set_position([0,0,1,0.93]); fig.text(.5,.02,note or 'orange = bottom cap rotor, blue = lower band rotor, green = upper band rotor, grey = fixed body with eye',ha='center',fontsize=8); fig.savefig(path,dpi=170); plt.close(fig)
sb=ball(); sf=fly(); sw,fz,info,H=walk()
e=B['eval']
panel(sb,'best_ball.png','1. Ball: arms lie flush, outer faces form the sphere',0.2,-0.2,0.2,20,-55,note='smooth sphere: arms are curved-faced segments in slots; fold layers sit underneath')
panel(sb,'best_ball_side.png','Ball, side view',0.2,-0.2,0.2,0,20)
panel(sb,'best_ball_bottom.png','Ball, from below',0.2,-0.2,0.2,-80,-55)
panel(sf,'best_fly.png','2. Fly: three rotor sections spin',0.6,-0.3,0.3,24,-55)
panel(sf,'best_fly_top.png','Flight from above',0.62,-0.34,0.34,90,-90)
panel(sw,'best_walk.png','3. Walk: sections locked, arms are legs',0.36,-0.34,0.2,20,-55,ground=fz)
panel(sw,'best_walk_side.png','Walking, from the side',0.34,-0.34,0.2,3,-90,ground=fz)
fig=plt.figure(figsize=(16,5.6))
for i,(sc_,t,kw) in enumerate([(sb,'1. Ball',dict(lim=0.2,zlo=-0.2,zhi=0.2,elev=20,azim=-55)),(sf,'2. Fly',dict(lim=0.62,zlo=-0.34,zhi=0.34,elev=24,azim=-55)),(sw,'3. Walk',dict(lim=0.36,zlo=-0.34,zhi=0.2,elev=20,azim=-55))]):
    ax=fig.add_subplot(1,3,i+1,projection='3d')
    if i==2:
        gx,gy=np.meshgrid([-kw['lim'],kw['lim']],[-kw['lim'],kw['lim']]); ax.plot_surface(gx,gy,np.full_like(gx,fz),color='#cdd6cd',alpha=.55,linewidth=0)
    sc_.draw(ax,**kw); ax.set_title(t,fontsize=15)
fig.suptitle('Cephalo-0 best fit C002: 360 mm ball, 3 rotor sections, 6 arms of 5 segments (80 long x 90 wide x 36 thick), folded in half',fontsize=12)
fig.subplots_adjust(0,0,1,0.9,wspace=0); fig.savefig('best_three_poses.png',dpi=150); plt.close(fig)
print('stance per rotor:',[(m,round(q['alpha']),round(q['x'],3),round(q['Th'],2)) for _,q,m in info],'ball centre height',round(H,3),'ground z',round(fz,3))
