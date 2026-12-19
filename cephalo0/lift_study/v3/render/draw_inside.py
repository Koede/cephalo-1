import json, math, sys
import numpy as np
sys.path.insert(0,'..')
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Wedge, Rectangle, Circle, Polygon
from model import JM
B=json.load(open('../best_fit.json')); V=B['V']; g=V['g']; L=V['L']
R=g['R']*1000; ST=g['seg_t']*1000; SL=g['seg_l']*1000; SW=g['seg_w']*1000; NS=g['segs']; DF=g['double_fold']
roots=[(l,m,o) for l,m,o in B['stow_roots_deg']]
nA=math.ceil(NS/2) if DF else NS; nBseg=NS-nA
COL=['#d9772b','#2d6cb0','#2f9a4c']; NAME=['cap rotor','lower-band rotor','upper-band rotor']
hip=JM[L['hip']]; knee=JM[L['dist']]
fig=plt.figure(figsize=(18,7.2))
# ---------- A: meridian section through the cap-rotor arm (az 0)
ax=fig.add_subplot(1,3,1); ax.set_aspect('equal'); ax.set_title('A. Cut along one arm (to scale, mm)',fontsize=12)
ax.add_patch(Circle((0,0),R,fill=False,lw=1.5,color='k'))
for k,(lat,mask,off) in enumerate(roots):
    pass
k=0; lat,mask,off=roots[k]; d=1
def pt(r,la): return (r*math.cos(math.radians(la)),r*math.sin(math.radians(la)))
def band(r0,r1,la0,la1,col,alpha=.9,hatch=None):
    ax.add_patch(Wedge((0,0),r1,la0,la1,width=r1-r0,facecolor=col,edgecolor='k',lw=.6,alpha=alpha,hatch=hatch))
st=lambda i: lat+math.degrees(i*SL/R)
# layer A (outer): segments 0..nA-1 ; layer B beneath: the last nBseg segments folded back under the last nBseg of layer A
for i in range(nA): band(R-ST,R,st(i),st(i+1)-0.4,COL[k])
for j in range(nBseg):
    i=nA-1-j         # station under segment i
    band(R-2*ST,R-ST,st(i),st(i+1)-0.4,'#f0b27a' if k==0 else COL[k],alpha=.75)
# fold knuckle at the far end
fa=st(nA); fx,fy=pt(R-ST,fa); ax.add_patch(Circle((fx,fy),ST*0.55,facecolor='#555',edgecolor='k',zorder=5))
# root hinge
rx,ry=pt(R-ST/2,lat); ax.add_patch(Circle((rx,ry),ST*0.45,facecolor='#222',zorder=6)); ax.annotate('root hinge',(rx,ry),xytext=(rx-110,ry-20),fontsize=9,arrowprops=dict(arrowstyle='-',lw=.6))
# servos at each joint: root (hip class) then knuckles (knee class), drawn inside the segment just before the joint, radial size = servo thickness
def servo(la_center,r_mid,sd,col='#e6e6e6'):
    a,b_,c=sorted(sd['dim'],reverse=True)    # along arm (longest), across, radial (smallest... use mid for radial)
    along=a; radial=c if c<ST-4 else ST-6
    cx,cy=pt(r_mid,la_center); th=math.radians(la_center+90)
    corners=[(-along/2,-radial/2),(along/2,-radial/2),(along/2,radial/2),(-along/2,radial/2)]
    # arm axis direction at this latitude = tangent
    tx,ty=-math.sin(math.radians(la_center)),math.cos(math.radians(la_center)); nx,ny=math.cos(math.radians(la_center)),math.sin(math.radians(la_center))
    pts=[(cx+u*tx+v*nx,cy+u*ty+v*ny) for u,v in corners]
    ax.add_patch(Polygon(pts,closed=True,facecolor=col,edgecolor='k',lw=.8,zorder=7))
    return radial
servo(st(0.5),R-ST/2,hip,'#ffd966')
for i in range(1,NS): 
    if i<=nA: servo(st(i)-math.degrees(15/R),R-ST/2,knee,'#cfe8ff')
# inner free sphere and mast / motors / pack (to scale, placement is a guess)
rin=R-(2 if DF else 1)*ST-4
ax.add_patch(Circle((0,0),rin,fill=False,ls='--',lw=1,color='gray')); ax.text(-rin*0.95,-rin*0.2,'free\ninterior\nr=%.0f'%rin,fontsize=8,color='gray')
ax.add_patch(Rectangle((-10,-rin+8),20,2*rin-16,facecolor='#999',edgecolor='k',lw=.6)); ax.text(12,rin-30,'mast D20',fontsize=7)
for zc,lab in [(-110,'cap motor'),(-30,'band-1 motor'),(50,'band-2 motor')]:
    ax.add_patch(Rectangle((-34.5,zc-15),69,30,facecolor='#c0392b',alpha=.55,edgecolor='k',lw=.6)); ax.text(38,zc-4,lab+' D69x30',fontsize=7)
ax.add_patch(Rectangle((-50,90-70),100,50,facecolor='#8e44ad',alpha=.45,edgecolor='k')); ax.text(-48,32,'pack 100x50',fontsize=7)
ax.set_xlim(-R-20,R+20); ax.set_ylim(-R-20,R+20); ax.set_xlabel('mm from the axis'); ax.set_ylabel('mm height')
ax.text(-R,R-25,'outer layer = ball surface, buried layer under it;\nyellow = root servo, blue = knuckle servos, grey = fold knuckle',fontsize=8)
# ---------- B: horizontal slice at the busiest latitude
ax=fig.add_subplot(1,3,2); ax.set_aspect('equal'); ax.set_title('B. Slice at latitude -30 deg (to scale, mm)',fontsize=12)
lat0=-30.0; cl=math.cos(math.radians(lat0)); rho0=R*cl
ax.add_patch(Circle((0,0),rho0,fill=False,lw=1.5,color='k'))
def present(k,j):
    la,mask,off=roots[k]; d=1 if (mask>>j)&1 else -1
    arcA=math.degrees(nA*SL/R); lo,hi=(la,la+arcA) if d>0 else (la-arcA,la)
    return lo<=lat0<=hi, off*60+180*j
ints=[]
for k in range(3):
    for j in range(2):
        pr,az=present(k,j)
        if not pr: continue
        for layer,(r_out,r_in_) in enumerate([(rho0,rho0-ST/cl),(rho0-ST/cl,rho0-2*ST/cl)]):
            if layer==1:
                la,mask,off=roots[k]; d=1 if (mask>>j)&1 else -1
                # buried layer covers only the part of the arm folded back
                s_=((lat0-la)*d)/math.degrees(SL/R)
                if nBseg==0 or not (nA-nBseg<=s_<=nA): continue
            rm=(r_out+r_in_)/2; hw=math.degrees((SW/2)/rm)
            ax.add_patch(Wedge((0,0),r_out,az-hw,az+hw,width=r_out-r_in_,facecolor=COL[k] if layer==0 else '#f0b27a',edgecolor='k',lw=.6,alpha=.85 if layer==0 else .6))
            ints.append((layer,az-hw,az+hw,k,j))
bad=[]
for a in range(len(ints)):
    for b_ in range(a+1,len(ints)):
        A_=ints[a];B_=ints[b_]
        if A_[0]!=B_[0]: continue
        lo=max(A_[1],B_[1]); hi=min(A_[2],B_[2])
        if hi>lo+1e-6: bad.append((A_,B_))
rfree=rho0-2*ST/cl-4
ax.add_patch(Circle((0,0),rfree,fill=False,ls='--',color='gray')); ax.add_patch(Circle((0,0),10,facecolor='#999',edgecolor='k'))
ax.add_patch(Circle((0,0),34.5+10,fill=False,ls=':',color='#c0392b')); ax.text(-rfree,rfree-8,'a D69 motor beside the mast needs r=%.0f; free circle r=%.0f'%(34.5*2+10,rfree),fontsize=7,color='#c0392b')
ax.set_xlim(-rho0-15,rho0+15); ax.set_ylim(-rho0-15,rho0+15)
ax.text(-rho0,-rho0-10,'overlapping pockets in the same layer: %d'%len(bad),fontsize=9,color='red' if bad else 'green')
# ---------- C: unrolled pocket map
ax=fig.add_subplot(1,3,3); ax.set_title('C. Pocket map, surface unrolled (angle vs latitude)',fontsize=12)
for k in range(3):
    la,mask,off=roots[k]
    for j in range(2):
        d=1 if (mask>>j)&1 else -1; az=off*60+180*j
        for lat_ in np.linspace(la,la+d*math.degrees(nA*SL/R),60):
            c_=math.cos(math.radians(lat_)); 
            for layer,rr in [(0,R-ST/2),(1,R-1.5*ST)]:
                hw=math.degrees((SW/2)/(rr*c_))
                ax.plot([az-hw,az+hw],[lat_,lat_],color=COL[k] if layer==0 else '#f0b27a',alpha=.35 if layer==0 else .25,lw=2)
ax.set_xlim(-60,420); ax.set_ylim(-90,90); ax.set_xlabel('azimuth deg'); ax.set_ylabel('latitude deg'); ax.grid(alpha=.3)
ax.text(-55,-85,'colour: outer layer; wider orange band under it = buried layer',fontsize=8)
fig.suptitle('Cephalo-0 best fit: how the folded arms, servos, mast, motors and pack sit inside (rough to-scale sections, guessed component sizes)',fontsize=12)
fig.tight_layout(); fig.savefig('best_inside.png',dpi=130); print('pockets overlapping in slice:',len(bad),'| free interior r',round(rin),'| arm layers',nA,'+',nBseg)
