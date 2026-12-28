"""Tiny numpy ray tracer: spheres (with a colour function), oriented boxes (bevel-darkened edges), finite cylinders, ground plane, soft shadows."""
import numpy as np, math
def norm(v): return v/np.linalg.norm(v,axis=-1,keepdims=True)
class Scene:
    def __init__(s): s.prims=[]
    def sphere(s,c,r,colfn=None,col=(.8,.8,.8),spec=.2): s.prims.append(dict(k='s',c=np.array(c,float),r=r,colfn=colfn,col=np.array(col,float),spec=spec))
    def box(s,c,axes,hs,col,spec=.25,bevel=1.6): s.prims.append(dict(k='b',c=np.array(c,float),A=np.array(axes,float),hs=np.array(hs,float),col=np.array(col,float),spec=spec,bevel=bevel))
    def cyl(s,c,axis,r,hl,col,spec=.3):
        a=np.array(axis,float); a/=np.linalg.norm(a); t=np.cross(a,[0,0,1.0]) if abs(a[2])<.99 else np.cross(a,[1.0,0,0]); t/=np.linalg.norm(t); u=np.cross(a,t)
        s.prims.append(dict(k='c',c=np.array(c,float),A=np.array([t,u,a]),r=r,hl=hl,col=np.array(col,float),spec=spec))
def hit_prim(p,O,D):
    n=len(D); INF=1e18; t=np.full(n,INF); N=np.zeros((n,3)); aux=np.zeros((n,3))
    if O.ndim==1: O=np.tile(O,(n,1))
    if p['k']=='s':
        oc=O-p['c']; b=(D*oc).sum(1); c=(oc*oc).sum(1)-p['r']**2; disc=b*b-c; ok=disc>0; sq=np.sqrt(np.where(ok,disc,0)); t0=-b-sq; t0=np.where(t0>1e-6,t0,-b+sq)
        ok&=t0>1e-6; t=np.where(ok,t0,INF); P=O+D*t[:,None]; N=(P-p['c'])/p['r']; aux=P-p['c']
    elif p['k']=='b':
        A=p['A']; o=(O-p['c'])@A.T; d=D@A.T; d=np.where(np.abs(d)<1e-9,1e-9,d); inv=1/d
        t1=(-p['hs']-o)*inv; t2=(p['hs']-o)*inv; tmn=np.minimum(t1,t2); tmx=np.maximum(t1,t2)
        tin=tmn.max(1); tout=tmx.min(1); ok=(tout>tin)&(tout>1e-6)&(tin>1e-6); t=np.where(ok,tin,INF)
        ax=tmn.argmax(1); Nl=np.zeros((n,3)); Nl[np.arange(n),ax]=-np.sign(d[np.arange(n),ax]); N=Nl@A
        q=(o+d*t[:,None])/p['hs']; df=p['hs']*(1-np.abs(q)); df.sort(1); aux=np.stack([df[:,1],np.zeros(n),np.zeros(n)],1)
    else:
        A=p['A']; o=(O-p['c'])@A.T; d=D@A.T; r=p['r']; hl=p['hl']
        a_=d[:,0]**2+d[:,1]**2; b_=o[:,0]*d[:,0]+o[:,1]*d[:,1]; c_=o[:,0]**2+o[:,1]**2-r*r; disc=b_*b_-a_*c_; ok=(disc>0)&(a_>1e-12)
        sq=np.sqrt(np.where(ok,disc,0)); ts=(-b_-sq)/np.where(a_>1e-12,a_,1); z=o[:,2]+d[:,2]*ts; oks=ok&(ts>1e-6)&(np.abs(z)<=hl)
        t=np.where(oks,ts,INF); Nl=np.zeros((n,3)); Nl[:,0]=o[:,0]+d[:,0]*ts; Nl[:,1]=o[:,1]+d[:,1]*ts; Nl/=r
        for sgn in (-1,1):
            tc=(sgn*hl-o[:,2])/np.where(np.abs(d[:,2])<1e-9,1e-9,d[:,2]); x=o[:,0]+d[:,0]*tc; y=o[:,1]+d[:,1]*tc
            okc=(tc>1e-6)&(x*x+y*y<=r*r)&(tc<t); t=np.where(okc,tc,t); Nl[okc]=[0,0,sgn]
        N=Nl@A; aux=np.zeros((n,3))
    return t,N,aux
def trace(sc,O,D,ground=None):
    n=len(D); INF=1e18; best=np.full(n,INF); idx=np.full(n,-1); NN=np.zeros((n,3)); AUX=np.zeros((n,3))
    for i,p in enumerate(sc.prims):
        t,N,aux=hit_prim(p,O,D); m=t<best; best=np.where(m,t,best); idx=np.where(m,i,idx); NN[m]=N[m]; AUX[m]=aux[m]
    if ground is not None:
        tg=-(O[2]-ground)/np.where(np.abs(D[:,2])<1e-9,1e-9,D[:,2]); mg=(tg>1e-6)&(tg<best); best=np.where(mg,tg,best); idx=np.where(mg,-2,idx); NN[mg]=[0,0,1]
    return best,idx,NN,AUX
def render(sc,cam_pos,target,fov,N,light,ground=0.0,shadow_samples=4,bg=(1,1,1),sky=0.5,gfade=900,gcol=(.80,.84,.80)):
    cam_pos=np.array(cam_pos,float); target=np.array(target,float); f=norm((target-cam_pos)[None])[0]; rt=norm(np.cross(f,[0,0,1.0])[None])[0]; up=np.cross(rt,f)
    s=math.tan(math.radians(fov)/2); xs=(np.arange(N)+0.5)/N*2-1; U,V=np.meshgrid(xs*s,-xs*s)
    D=norm((f[None,None,:]+U[...,None]*rt+V[...,None]*up).reshape(-1,3)); O=cam_pos
    t,idx,Nrm,aux=trace(sc,O,D,ground)
    hit=idx!=-1; P=O+D*np.where(hit,t,0)[:,None]
    col=np.tile(np.array(bg,float),(len(D),1)); spec=np.zeros(len(D))
    base=np.zeros((len(D),3)); gl=np.zeros(len(D)); 
    for i,p in enumerate(sc.prims):
        m=idx==i
        if not m.any(): continue
        if p['k']=='s' and p['colfn'] is not None:
            c,g_=p['colfn'](aux[m]); base[m]=c; gl[m]=g_
        else:
            base[m]=p['col']
            if p['k']=='b':
                ed=1-np.clip((aux[m,0]-0.0)/p['bevel'],0,1)*1.0; ed=np.clip(1-(aux[m,0]/p['bevel']),0,1)
                base[m]=base[m]*(1-0.45*ed[:,None])
        spec[m]=p['spec']
    mg=idx==-2; base[mg]=np.array(gcol)
    L=norm(np.array(light,float)[None])[0]
    # soft shadows
    sh=np.zeros(len(D)); rng=np.random.RandomState(1)
    pts=P+Nrm*0.05
    for sidx in range(shadow_samples):
        j=L[None,:]+rng.normal(0,0.07,(len(D),3)); Dl=j/np.linalg.norm(j,axis=1,keepdims=True)
        tl,il,_,_=trace(sc,pts[hit|mg][:1]*0+0,Dl[:1],None) if False else (None,None,None,None)
        # trace shadow rays from many origins: loop prims with per-ray origins
        blocked=np.zeros(len(D),bool)
        for p in sc.prims:
            tt=hit_prim_origin(p,pts,Dl); blocked|=tt
        sh+=blocked
    sh/=shadow_samples
    shi=sh.reshape(N,N); k=np.ones(5)/5; shi=np.apply_along_axis(lambda m: np.convolve(np.pad(m,2,mode='edge'),k,'valid'),0,shi); shi=np.apply_along_axis(lambda m: np.convolve(np.pad(m,2,mode='edge'),k,'valid'),1,shi); sh=shi.reshape(-1)
    dif=np.clip((Nrm@L),0,1); amb=0.50+0.12*Nrm[:,2]
    shade=amb+0.60*dif*(1-sh)
    H=norm(L[None]-D); sp=np.clip((Nrm*H).sum(1),0,1)**30*spec*(1-sh)
    out=base*(shade[:,None])*(1-0.35*gl[:,None]*0)+0.25*sp[:,None]
    # ground fade
    rg=np.hypot(P[:,0]-target[0],P[:,1]-target[1]); fade=np.clip(1-(rg/gfade)**2,0,1)
    out=np.where(mg[:,None],out*fade[:,None]+np.array(bg)*(1-fade[:,None]),out)
    img=np.where(((idx!=-1)|True)[:,None],out,col)
    img=np.where((idx==-1)[:,None],np.array(bg),img)
    return np.clip(img.reshape(N,N,3),0,1)
def hit_prim_origin(p,O,D):
    """any-hit test with per-ray origins (O: (n,3))."""
    n=len(D)
    if p['k']=='s':
        oc=O-p['c']; b=(D*oc).sum(1); c=(oc*oc).sum(1)-p['r']**2; disc=b*b-c; return (disc>0)&(-b-np.sqrt(np.maximum(disc,0))>1e-3)
    if p['k']=='b':
        A=p['A']; o=(O-p['c'])@A.T; d=D@A.T; d=np.where(np.abs(d)<1e-9,1e-9,d); inv=1/d
        t1=(-p['hs']-o)*inv; t2=(p['hs']-o)*inv; tin=np.minimum(t1,t2).max(1); tout=np.maximum(t1,t2).min(1); return (tout>tin)&(tout>1e-4)&(tin>1e-4)
    A=p['A']; o=(O-p['c'])@A.T; d=D@A.T; r=p['r']; hl=p['hl']
    a_=d[:,0]**2+d[:,1]**2; b_=o[:,0]*d[:,0]+o[:,1]*d[:,1]; c_=o[:,0]**2+o[:,1]**2-r*r; disc=b_*b_-a_*c_; ok=(disc>0)&(a_>1e-12)
    sq=np.sqrt(np.where(ok,disc,0)); ts=(-b_-sq)/np.where(a_>1e-12,a_,1); z=o[:,2]+d[:,2]*ts
    return ok&(ts>1e-4)&(np.abs(z)<=hl)
