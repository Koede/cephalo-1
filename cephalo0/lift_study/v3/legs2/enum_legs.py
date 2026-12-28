"""Clean-leg enumeration: each leg is ONE straight strut of m segments (all other arm segments fold back along it),
hip pitch only needed to stand. Checks drop, hip torque, tripod stability. Guessed servo limits (STS3250 hold ~2.45 N m)."""
import json, math, itertools
B=json.load(open('../best_fit.json')); g=B['V']['g']
R=g['R']*1000; SL=g['seg_l']*1000; NS=g['segs']; M=B['eval']['mass']
roots=[l for l,_,_ in B['stow_roots_deg']]; offs=[o for _,_,o in B['stow_roots_deg']]
z=[R*math.sin(math.radians(l)) for l in roots]; r=[R*math.cos(math.radians(l)) for l in roots]
F=M*9.81/3; TLIM=2.45; legw=0.08*9.81   # strut weight ~80 g (3.5 segments of ~25 g incl. servo)
print('root z',[round(v) for v in z],'root r',[round(v) for v in r],'load per stance leg %.1f N'%F)
def tri_margin(pts):
    # distance from origin (COM) to each edge of the triangle, signed (positive inside)
    m=1e9
    for i in range(3):
        (x1,y1),(x2,y2)=pts[i],pts[(i+1)%3]
        dx,dy=x2-x1,y2-y1; n=math.hypot(dx,dy); m=min(m,(dx*(0-y1)-dy*(0-x1))/n)
    return m
res=[]
for H in range(240,431,5):
    for ms in itertools.product(range(3,6),repeat=3):
        ok=True; leg=[]
        for k in range(3):
            D=H+z[k]; L=SL*ms[k]
            if D>L or D<=0 or (NS-ms[k])>ms[k]: ok=False;break
            gam=math.acos(D/L); h=L*math.sin(gam); T=F*h/1000+legw*h/2/1000
            if T>TLIM: ok=False;break
            leg.append((ms[k],math.degrees(gam),h,T,r[k]+h))
        if not ok: continue
        # tripods: section k carries legs at azimuth offs[k]*60 and +180
        marg=1e9
        for flip in (0,1):
            pts=[]
            for k in range(3):
                az=math.radians(offs[k]*60+180*((flip+ (0 if k==0 else 1 if k==1 else 0)) %2))
                pts.append(None)
            # T1 azimuths 0,120,240 ; T2 180,300,60: section0(off0): 0/180; section2(off2): 120/300; section1(off1): 240/60
            seq={0:(0,180),2:(120,300),1:(240,60)}
            pts=[(leg[k][4]*math.cos(math.radians(seq[k][flip])),leg[k][4]*math.sin(math.radians(seq[k][flip]))) for k in range(3)]
            marg=min(marg,tri_margin(pts))
        res.append((marg,H,ms,[(round(a),round(b)) for a,b,*_ in leg],[round(l[2]) for l in leg],[round(l[3],2) for l in leg],[round(l[4]) for l in leg]))
res.sort(key=lambda t:-t[0])
print('feasible',len(res))
for t in res[:12]: print('stab %.0f mm | H %d | segs %s | (m,tilt deg) %s | hip reach mm %s | hip Nm %s | foot radius %s'%t)
