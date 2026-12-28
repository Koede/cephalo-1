import math, json, itertools
B=json.load(open('../best_fit.json')); g=B['V']['g']; R=g['R']*1000; SL=g['seg_l']*1000
z=[R*math.sin(math.radians(l)) for l,_,_ in B['stow_roots_deg']]; r=[R*math.cos(math.radians(l)) for l,_,_ in B['stow_roots_deg']]
F=B['eval']['mass']*9.81/3   # tripod stance load per leg
def knee_T(a,b,D,h):
    """2R leg: hip at origin, foot at (h, -D); thigh a, shin b. return (knee torque N m, hip torque, ok) over both elbow choices (min knee)."""
    d=math.hypot(h,D)
    if d>a+b or d<abs(a-b): return None
    # angle at hip between hip->foot line and thigh
    cosA=(a*a+d*d-b*b)/(2*a*d); A=math.acos(max(-1,min(1,cosA)))
    base=math.atan2(-D,h); best=None
    for s in (+1,-1):
        th=base+s*A; kx=a*math.cos(th)            # knee horizontal position
        e=abs(h-kx)                                 # horizontal distance knee->foot
        Tk=F*e/1000
        if best is None or Tk<best: best=Tk
    return best, F*h/1000
print('load per stance leg %.1f N, hold limits (half stall): STS3250 2.45, STS3215 1.47, DS3225 1.22, XL430 0.7, MG996R 0.5, MG90S 0.11'%F)
for H in (290,300,310,320):
    print('--- body height H=%d'%H)
    for k in range(3):
        D=H+z[k]; out=[]
        for m in range(2,6):
            for a in range(1,m):
                b=m-a; A_=a*SL; B_=b*SL
                # window of reach around the shin-vertical point
                ok0=None
                for h0 in range(0,100,5):
                    q=knee_T(A_,B_,D,h0)
                    if q and q[0]<0.05: ok0=h0;break
                if ok0 is None: continue
                row=[]
                for w in (30,45):
                    worst=0;ok=True
                    for h in range(max(0,ok0-w),ok0+w+1,5):
                        q=knee_T(A_,B_,D,h)
                        if not q or q[1]>2.45: ok=False;break
                        worst=max(worst,q[0])
                    row.append(round(worst,2) if ok else None)
                out.append((m,a,b,ok0,row))
        print(' rotor',k,'drop %d root r %d:'%(D,r[k]),' | '.join('%d+%d segs: vertical shin at reach %d mm, knee Nm @+-30/45 mm %s'%(a,b,h0,row) for m,a,b,h0,row in out[:5]))
