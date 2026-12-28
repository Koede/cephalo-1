import json, math, sys, numpy as np
from PIL import Image
import rt, ballsurf as bs
NEWLAT=[-65.9,-40.5,-15.0]
bs.LAT=NEWLAT; bs.roots=[(math.radians(NEWLAT[k]),m,o) for k,(l_,m,o) in enumerate(bs.roots)]; bs.BND=[(NEWLAT[0]+NEWLAT[1])/2,(NEWLAT[1]+NEWLAT[2])/2,NEWLAT[2]+22]
import io,contextlib
with contextlib.redirect_stdout(io.StringIO()): from torque_2r import knee_T
B=json.load(open('../best_fit.json')); g=B['V']['g']
R=bs.R; SL=bs.SL; SW=bs.SW; ST=g['seg_t']*1000; NS=g['segs']
H=300.0; FOOTR=36.0; A_SEG,B_SEG=1,2; 
F=B['eval']['mass']*9.81/3
def ik(rx,zh,xf,zf,a,b):
    """planar 2R from hip (rx,zh) to foot (xf,zf); returns knee (x,z) with lower knee torque."""
    dx,dz=xf-rx,zf-zh; d=math.hypot(dx,dz); A=math.acos(max(-1,min(1,(a*a+d*d-b*b)/(2*a*d)))); base=math.atan2(dz,dx); best=None
    for s in (1,-1):
        th=base+s*A; kx,kz=rx+a*math.cos(th),zh+a*math.sin(th); e=abs(xf-kx)
        if best is None or e<best[0]: best=(e,(kx,kz))
    return best[1],F*best[0]/1000
def nominal_reach(k):
    r=R*math.cos(math.radians(bs.LAT[k])); z=H+R*math.sin(math.radians(bs.LAT[k])); D=z-FOOTR
    bestw=None
    for h in range(30,91):
        q=knee_T(A_SEG*SL,B_SEG*SL,D,h)
        if q and (bestw is None or q[0]<bestw[0]): bestw=(q[0],h)
    return bestw[1]
NST=[2,1,0]   # arm segments left stowed on the sphere before the hip joint (cap, lower band, upper band)
def build(lift=(),mode='walk',reach_over=None):
    sc=rt.Scene(); C=np.array([0,0,H])
    sc.sphere(C,R,colfn=bs.make_colfn(mode,present={(k,j):NST[k] for k in range(3) for j in range(2)}),spec=.12)
    info=[]
    for k,j,az,l,d in bs.arms():
        u=np.array([math.cos(az),math.sin(az),0.0]); t=np.array([-math.sin(az),math.cos(az),0.0]); up=np.array([0,0,1.0])
        lh=bs.LAT[k]+math.degrees(NST[k]*SL/R); rx=R*math.cos(math.radians(lh)); zh=H+R*math.sin(math.radians(lh)); LEFT=NS-NST[k]-A_SEG-B_SEG; h=(reach_over or {}).get((k,j),57.0)
        lifted=(k,j) in lift; rf=ST; xf=rx+h; zf=rf+(55 if lifted else 0)
        (kx,kz),Tk=ik(rx,zh,xf,zf,A_SEG*SL,B_SEG*SL)
        W=lambda x,z: C*0+u*x+up*z+np.array([0,0,0.0])
        hip=W(rx,zh); knee=W(kx,kz); foot=W(xf,zf)
        col=bs.ARM[k]*0.75+0.12; dark=np.array([.16,.17,.19]); 
        def seg(p0,p1,off_sign,i,n,colr):
            dvec=(p1-p0); L=np.linalg.norm(dvec); dv=dvec/L; nrm=np.cross(dv,t); nrm/=np.linalg.norm(nrm)
            return dv,nrm
        # thigh
        dv=(knee-hip)/np.linalg.norm(knee-hip); nv=np.cross(dv,t); nv/=np.linalg.norm(nv)
        sc.box(hip+dv*SL/2,[dv,t,nv],[SL/2-1.0,SW/2,ST/2],col)
        sc.cyl(hip,t,17,SW/2+5,dark); sc.cyl(knee,t,17,SW/2+5,dark)
        # shin + leftover folded back along it
        sv=(foot-knee); Ls=np.linalg.norm(sv); sv/=Ls; sn=np.cross(sv,t); sn/=np.linalg.norm(sn)
        if sn@u<0: sn=-sn        # sn points outboard
        for i in range(B_SEG):
            c0=knee+sv*(i*SL+SL/2)*(Ls/(B_SEG*SL))
            sc.box(c0-sn*ST/2,[sv,t,sn],[SL/2-1.0,SW/2,ST/2],col)
        for i in range(LEFT):
            c0=foot-sv*(i*SL+SL/2)*(Ls/(B_SEG*SL))
            sc.box(c0+sn*ST/2,[sv,t,sn],[SL/2-1.0,SW/2,ST/2],col*0.85)
        sc.cyl(foot,t,rf,SW/2-1,col*0.62)
        info.append(dict(k=k,j=j,h=h,Tk=Tk,Th=F*h/1000,knee=(kx,kz),hip=(rx,zh),foot=(xf,zf)))
    return sc,info
def shot(sc,path,az=-55,el=16,dist=1500,N=900,fov=30,target=(0,0,190),light=(-0.5,-0.7,0.8)):
    a=math.radians(az); e=math.radians(el); tgt=np.array(target,float); cam=tgt+dist*np.array([math.cos(e)*math.cos(a),math.cos(e)*math.sin(a),math.sin(e)])
    img=rt.render(sc,cam,tgt,fov,N,light,ground=0.0,shadow_samples=5)
    Image.fromarray((img*255).astype(np.uint8)).save(path); return path
if __name__=='__main__':
    T2=[(0,1),(2,1),(1,0)]
    sc,info=build()
    for i in info: print(i['k'],i['j'],'reach %d'%i['h'],'hip %.2f Nm'%i['Th'],'knee %.2f Nm'%i['Tk'])
    shot(sc,'walk_stand_f.png',az=-38,el=20,dist=1650,N=1000)
    sc2,_=build(lift=T2); shot(sc2,'walk_lift_f.png',az=-38,el=20,dist=1650,N=1000)
    shot(sc2,'walk_lift_side_f.png',az=-100,el=6,dist=1750,N=1000,target=(0,0,170))
