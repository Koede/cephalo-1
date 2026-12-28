import math, numpy as np, json
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
B=json.load(open('../best_fit.json')); R=B['V']['g']['R']*1000
arc=math.degrees(80/R); nst=[2,1,0]
rr=[R*math.cos(math.radians(B['stow_roots_deg'][k][0]+nst[k]*arc)) for k in range(3)]
reach=[57,57,57]; rn=[rr[k]+reach[k] for k in range(3)]
rmin=[rr[k]+30 for k in range(3)]; rmax=[rr[k]+90 for k in range(3)]
COL=['#d9772b','#2d6cb0','#2f9a4c']; NAME=['cap','lower band','upper band']
def sim(L,head,strides=6):
    d=np.array([math.cos(math.radians(head)),math.sin(math.radians(head))]); b=np.zeros(2)
    stance={0:0,2:120,1:240}; F={k:rn[k]*np.array([math.cos(math.radians(a)),math.sin(math.radians(a))]) for k,a in stance.items()}
    rec=[]; minm=1e9; ok=True; rmax_seen=[0]*3; rmin_seen=[1e9]*3
    for s in range(strides):
        for t in np.linspace(0,1,11):
            bt=b+L*t*d; pts=[]
            for k in range(3):
                p=F[k]-bt; rad=np.linalg.norm(p); rmax_seen[k]=max(rmax_seen[k],rad); rmin_seen[k]=min(rmin_seen[k],rad)
                if rad<rmin[k]-1e-6 or rad>rmax[k]+1e-6: ok=False
                pts.append(p)
            area=(pts[1][0]-pts[0][0])*(pts[2][1]-pts[0][1])-(pts[2][0]-pts[0][0])*(pts[1][1]-pts[0][1]); sg=1 if area>0 else -1; m=1e9
            for i in range(3):
                p1,p2=pts[i],pts[(i+1)%3]; dx,dy=p2-p1; n=math.hypot(dx,dy); m=min(m,sg*(dx*(0-p1[1])-dy*(0-p1[0]))/n)
            minm=min(minm,m)
        rec.append((b.copy(),dict(F)))
        b=b+L*d; newF={}
        for k in range(3):
            p=F[k]-b; u=-p/np.linalg.norm(p); newF[k]=b+u*min(max(rn[k],rmin[k]),rmax[k])
        F=newF
    return rec,ok,minm,rmin_seen,rmax_seen
if __name__=='__main__':
    L=25; rec,ok,m,a,bb=sim(L,0,6)
    print('stride',L,'ok',ok,'min tilt margin %.0f mm'%m,'reach seen',[ (round(x),round(y)) for x,y in zip(a,bb)])
    for head in range(0,360,45):
        r_,ok_,m_,_,_=sim(L,head,8); print('heading',head,ok_,round(m_))
    fig,ax=plt.subplots(1,2,figsize=(14,6.4))
    a0=ax[0]; a0.set_aspect('equal'); a0.set_title('Footprints walking +x, 25 mm per step (top view, mm)')
    for s,(b,F) in enumerate(rec):
        a0.plot(b[0],b[1],'k.',ms=4)
        for k in range(3): a0.plot(F[k][0],F[k][1],'o',color=COL[k],ms=6+ (0 if s%2==0 else 0),mfc=COL[k] if s%2==0 else 'white')
    a0.plot([r[0][0] for r in rec],[r[0][1] for r in rec],'k-',lw=1)
    a0.add_patch(plt.Circle((rec[-1][0][0],0),180,fill=False,ls='--',color='gray'))
    a0.set_xlabel('filled = tripod A feet, hollow = tripod B feet; each foot stays put while the body moves'); 
    a1=ax[1]; a1.set_aspect('equal'); a1.set_title('One instant: each rotor section turns so its two legs point at its planted foot')
    b,F=rec[2]; bt=b+0.5*L*np.array([1,0])
    for k in range(3):
        p=F[k]-bt; u=p/np.linalg.norm(p); a1.plot([-u[0]*rmax[k],u[0]*rmax[k]],[-u[1]*rmax[k],u[1]*rmax[k]],color=COL[k],lw=4,alpha=.5,label=NAME[k]+' section')
        a1.plot(*(bt+p),'o',color=COL[k],ms=9); a1.plot(*(bt-u*rn[k]),'o',mfc='white',mec=COL[k],ms=9)
    a1.add_patch(plt.Circle(bt,180,fill=False,ls='--',color='gray')); a1.plot(*bt,'k+',ms=12); a1.legend(loc='lower right'); a1.set_xlim(bt[0]-330,bt[0]+330); a1.set_ylim(-330,330)
    a1.set_xlabel('filled = foot on the ground, hollow = foot lifted on the opposite side of the same section')
    fig.tight_layout(); fig.savefig('gait_footprints_d.png',dpi=130)
