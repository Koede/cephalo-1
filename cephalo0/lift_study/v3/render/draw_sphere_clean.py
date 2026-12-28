"""Clean ball-mode render: analytic ray-cast sphere, flush arm panels, grooves, soft light. Reads ../best_fit.json."""
import json, math, sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont
B=json.load(open('../best_fit.json')); g=B['V']['g']
R=g['R']*1000; SL=g['seg_l']*1000; SW=g['seg_w']*1000; NS=g['segs']
per=(NS+1)//2 if g['double_fold'] else NS
roots=[(math.radians(l),m,o) for l,m,o in B['stow_roots_deg']]
lat_deg=[l for l,_,_ in B['stow_roots_deg']]
BND=[(lat_deg[0]+lat_deg[1])/2,(lat_deg[1]+lat_deg[2])/2,lat_deg[2]+22]
ARM=[np.array(c)/255 for c in [(214,120,52),(55,112,176),(64,150,84)]]
BODY=np.array([0.90,0.91,0.92]); GROOVE=np.array([0.08,0.08,0.09])
STYLE=dict(tint=0.55)
def ss(a,b,x): t=np.clip((x-a)/(b-a),0,1); return t*t*(3-2*t)
def arms():
    for k,(l,mask,off) in enumerate(roots):
        for j in range(2):
            yield k,math.radians(off*60+180*j),l,(1 if (mask>>j)&1 else -1)
def render(elev,azim,N=900,SS=2,eye_az=-90.0):
    n=N*SS; ext=1.12*R
    xs=(np.arange(n)+0.5)/n*2*ext-ext; U,Vv=np.meshgrid(xs,-xs)
    e=math.radians(elev); a=math.radians(azim)
    f=-np.array([math.cos(e)*math.cos(a),math.cos(e)*math.sin(a),math.sin(e)])   # camera looks along f
    rt=np.cross(f,[0,0,1.0]); rt/=np.linalg.norm(rt); up=np.cross(rt,f)
    r2=U**2+Vv**2; hit=r2<R*R; zd=np.sqrt(np.maximum(R*R-r2,0))
    P=U[...,None]*rt+Vv[...,None]*up+zd[...,None]*(-f)
    Nn=P/R; lat=np.arcsin(np.clip(P[...,2]/R,-1,1)); az=np.arctan2(P[...,1],P[...,0])
    px=2*ext/n   # mm per sample
    col=np.broadcast_to(BODY,(n,n,3)).copy(); occ=np.zeros((n,n)); groove=np.zeros((n,n))
    cl=np.maximum(np.cos(lat),0.02)
    # shell split rings (hidden where arms cover)
    ring=np.zeros((n,n))
    for b in BND: ring=np.maximum(ring,1-ss(0.5,1.1,np.abs(np.radians(lat*180/np.pi-b))*R))
    ring=np.maximum(ring,0)
    cover=np.zeros((n,n))
    for k,ar,l,d in arms():
        dd=np.abs((az-ar+np.pi)%(2*np.pi)-np.pi); lat_mm=dd*R*cl     # across-the-arm distance
        along=(lat-l)*d*R                                              # along the arm from root
        L=per*SL
        d_edge=np.minimum.reduce([SW/2-lat_mm,along,L-along])           # >0 inside the arm
        inside=ss(-0.4,0.4,d_edge)
        # segment seams
        s=np.mod(along,SL); sd=np.minimum(s,SL-s); seam=(1-ss(0.5,1.0,sd))*(along>0)*(along<L)*(SW/2-lat_mm>0)
        # root hinge band
        hinge=(along>-6)&(along<6)&(SW/2-lat_mm>-2)
        tint=ARM[k]*STYLE['tint']+BODY*(1-STYLE['tint'])
        m=inside[...,None]
        col=col*(1-m)+tint*m
        cover=np.maximum(cover,inside)
        gl=(1-ss(0.5,1.1,np.abs(d_edge)))                              # outline groove
        groove=np.maximum(groove,gl); groove=np.maximum(groove,seam*0.8)
        occ=np.maximum(occ,(1-ss(0.5,3.0,np.abs(d_edge)))*0.5)
        hm=ss(0.2,0.9,hinge.astype(float))
        col=col*(1-hm[...,None]*0.8)+GROOVE*hm[...,None]*0.8
    ringv=ring*(1-cover)
    groove=np.maximum(groove,ringv*0.9)
    occ=np.maximum(occ,ringv*0.4)
    col=col*(1-0.35*occ[...,None])
    col=col*(1-groove[...,None])+GROOVE*groove[...,None]
    # eye on the fixed body, ring + lens + highlight
    el=math.radians(62); ea=math.radians(eye_az); E=np.array([math.cos(el)*math.cos(ea),math.cos(el)*math.sin(ea),math.sin(el)])
    ang=np.arccos(np.clip((Nn*E).sum(-1),-1,1))*R   # arc distance in mm from eye centre
    ring_mm=26; lens_mm=19
    col=col*(1-ss(ring_mm+0.6,ring_mm-0.6,ang)[...,None])+np.array([0.25,0.26,0.28])*ss(ring_mm+0.6,ring_mm-0.6,ang)[...,None]
    lm=ss(lens_mm+0.6,lens_mm-0.6,ang)[...,None]
    lens=np.array([0.04,0.06,0.10])+np.array([0.10,0.35,0.7])*np.exp(-(ang/9)**2)[...,None]
    col=col*(1-lm)+lens*lm
    # lighting
    Ld=np.array([-0.45,-0.55,0.70]); Ld=Ld[0]*(-rt*-1)*0+Ld  # light in camera frame
    Lw=Ld[0]*rt+Ld[1]*(-f)*-1*0+Ld[2]*up+ (-Ld[1])*(-f)  # x right, y toward camera(-Ld[1] makes it front-lit), z up
    Lw/=np.linalg.norm(Lw)
    dif=np.clip((Nn*Lw).sum(-1),0,1); amb=0.45+0.12*Nn[...,2]
    H=Lw+(-f); H/=np.linalg.norm(H); spec=np.clip((Nn*H).sum(-1),0,1)**40
    spec=spec*(1-0.8*groove)*(0.55+0.45*(1-(col.mean(-1)<0.2)))
    rim=(1-np.clip((Nn*(-f)).sum(-1),0,1))**3
    shade=(amb+0.62*dif)[...,None]
    img=np.clip(col*shade+0.22*spec[...,None]+0.10*rim[...,None],0,1)
    # background + soft ground shadow
    bg=np.ones((n,n,3))
    sh=np.exp(-((U/(0.95*R))**2+((Vv+ext*0.0+1.18*R*(0.0))/(0.18*R)+ (1.0)*0)**2))*0  # (disabled)
    out=np.where(hit[...,None],img,bg)
    edge=np.clip((R-np.sqrt(r2))/ (1.5*px),0,1)
    out=out*edge[...,None]+bg*(1-edge[...,None])*0+np.where(hit[...,None],0,bg)*(1-edge[...,None])
    # anti-alias by block-averaging
    out=out.reshape(N,SS,N,SS,3).mean((1,3))
    return (np.clip(out,0,1)*255).astype(np.uint8)
def montage(views,path,title,N=700):
    ims=[Image.fromarray(render(*v[:2],N=N,eye_az=v[3] if len(v)>3 else -90)) for v in views]
    W=N*len(ims); canvas=Image.new('RGB',(W,N+90),'white'); d=ImageDraw.Draw(canvas)
    try: F=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',26); F2=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',20)
    except: F=F2=None
    d.text((20,12),title,fill=(30,30,30),font=F)
    for i,(im,v) in enumerate(zip(ims,views)):
        canvas.paste(im,(i*N,70)); d.text((i*N+N//2-60,N+55),v[2],fill=(60,60,60),font=F2)
    canvas.save(path)
if __name__=='__main__':
    tag=sys.argv[1] if len(sys.argv)>1 else 'v1'
    Image.fromarray(render(18,-60,N=1100)).save('clean_ball_%s.png'%tag)
    montage([(18,-60,'three-quarter'),(0,-90,'front (eye side)'),(0,90,'back'),(-70,-60,'from below')],'clean_ball_views_%s.png'%tag,'Cephalo-0 ball mode: arms lie flush, grooves show arm edges, segment joints and rotor section splits')
