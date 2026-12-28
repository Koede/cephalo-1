"""Rotary tripod gait check. Each rotor section carries 2 opposite legs; its yaw angle points the section's stance leg at its planted foot.
Per leg only reach (radial) + lift are actuated; the section yaw is the lateral DoF (already exists for flight).
Body (x,y,heading) moves by L per stride; partners land on the opposite side of the line through the body axis."""
import math, json, numpy as np, sys
B=json.load(open('../best_fit.json')); g=B['V']['g']; R=g['R']*1000
lat=[l for l,_,_ in B['stow_roots_deg']]; rr=[R*math.cos(math.radians(l)) for l in lat]
x=[1000*B['leg']['x']*s for s in (0.5,1.0,1.08)]      # placeholder, replaced below
def run(rho_nom,rmin,rmax,L,head,strides=8,margin_req=15.0):
    """rho_nom/rmin/rmax per section (mm from axis). Section k legs sit at azimuth (0,60,120)[k]+{0,180} initially (order A cap, B band2, C band3)."""
    az0=[0,60,120]
    # tripod 1: A@0, C@120, B@240 ; partner = opposite
    feet={}
    b=np.zeros(2); d=np.array([math.cos(math.radians(head)),math.sin(math.radians(head))])
    stance={0:0,2:120,1:240}       # section -> azimuth of planted leg (body frame heading 0 = +x of world at start)
    F={k:b+rho_nom[k]*np.array([math.cos(math.radians(a)),math.sin(math.radians(a))]) for k,a in stance.items()}
    minmargin=1e9; worst=None; rad_ok=True; yaw=[[] for _ in range(3)]
    for s in range(strides):
        # stance phase: body moves from b to b+L*d in 20 steps
        for t in np.linspace(0,1,21):
            bt=b+L*t*d; pts=[]
            for k in range(3):
                p=F[k]-bt; rad=np.linalg.norm(p)
                if rad<rmin[k]-1e-6 or rad>rmax[k]+1e-6: rad_ok=False; worst=(s,k,round(rad,1),'reach')
                pts.append(p); yaw[k].append(math.degrees(math.atan2(p[1],p[0]))%180)
            # stability: COM at body centre inside the triangle of the 3 planted feet
            m=1e9
            area=(pts[1][0]-pts[0][0])*(pts[2][1]-pts[0][1])-(pts[2][0]-pts[0][0])*(pts[1][1]-pts[0][1]); sg=1 if area>0 else -1
            for i in range(3):
                p1,p2=pts[i],pts[(i+1)%3]; dx,dy=p2-p1; n=math.hypot(dx,dy); m=min(m,sg*(dx*(0-p1[1])-dy*(0-p1[0]))/n)
            if m<minmargin: minmargin=m
        b=b+L*d
        # swap: partners land opposite the planted feet through the body centre
        newF={}
        for k in range(3):
            p=F[k]-b; u=-p/np.linalg.norm(p); rad=min(max(rho_nom[k],rmin[k]),rmax[k]); newF[k]=b+u*rad
        # at touchdown instant both feet of each pair are collinear with b by construction
        F=newF
    return rad_ok,minmargin,worst,yaw
if __name__=='__main__':
    rn=[121,256,301]   # nominal foot radii of the current best fit stance (root r + horizontal reach)
    print('root r',[round(v) for v in rr])
    rmin=[rr[k]+0.15*(rn[k]-rr[k]) for k in range(3)]; rmax=[rr[k]+min(91,1.5*(rn[k]-rr[k])) for k in range(3)]
    print('reach range',[ (round(a),round(b_)) for a,b_ in zip(rmin,rmax)])
    for head in range(0,180,15):
        out=[]
        for L in (10,20,30,40,60):
            ok,m,w,yaw=run(rn,rmin,rmax,L,head)
            out.append((L,ok,round(m)))
        print('heading',head,out)
