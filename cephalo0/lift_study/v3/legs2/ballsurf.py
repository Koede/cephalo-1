"""Ball surface colour as a function of sphere-local points. mode 'ball': arms flush on surface; mode 'walk': arms gone, empty pockets."""
import json, math, numpy as np
B=json.load(open('../best_fit.json')); g=B['V']['g']
R=g['R']*1000; SL=g['seg_l']*1000; SW=g['seg_w']*1000; NS=g['segs']; per=(NS+1)//2 if g['double_fold'] else NS
roots=[(math.radians(l),m,o) for l,m,o in B['stow_roots_deg']]; LAT=[l for l,_,_ in B['stow_roots_deg']]
BND=[(LAT[0]+LAT[1])/2,(LAT[1]+LAT[2])/2,LAT[2]+22]
ARM=[np.array(c)/255 for c in [(214,120,52),(55,112,176),(64,150,84)]]
BODY=np.array([0.90,0.91,0.92]); GROOVE=np.array([0.08,0.08,0.09]); POCKET=np.array([0.52,0.54,0.57]); TINT=0.55
def ss(a,b,x): t=np.clip((x-a)/(b-a),0,1); return t*t*(3-2*t)
def arms():
    for k,(l,mask,off) in enumerate(roots):
        for j in range(2): yield k,j,math.radians(off*60+180*j),l,(1 if (mask>>j)&1 else -1)
def make_colfn(mode='ball',eye_az=-90.0,present=None):
    """present: optional set of (k,j) arms still stowed in 'walk' mode (default none)."""
    def fn(P):
        n=len(P); Nn=P/np.linalg.norm(P,axis=1,keepdims=True); lat=np.arcsin(np.clip(Nn[:,2],-1,1)); az=np.arctan2(Nn[:,1],Nn[:,0]); cl=np.maximum(np.cos(lat),0.02)
        col=np.tile(BODY,(n,1)); groove=np.zeros(n); cover=np.zeros(n)
        ring=np.zeros(n)
        for b in BND: ring=np.maximum(ring,1-ss(0.5,1.1,np.abs(lat*180/np.pi-b)*np.pi/180*R))
        for k,j,ar,l,d in arms():
            dd=np.abs((az-ar+np.pi)%(2*np.pi)-np.pi); lat_mm=dd*R*cl; along=(lat-l)*d*R; L=per*SL
            d_edge=np.minimum(np.minimum(SW/2-lat_mm,along),L-along); inside=ss(-0.4,0.4,d_edge)
            nst=None
            if mode=='ball': nst=per
            elif present is not None: nst=present.get((k,j),0)
            if mode!='ball':     # empty pocket first
                depth=ss(0.0,8.0,d_edge); pk=POCKET*(0.72+0.28*depth)[:,None]; col=col*(1-inside[:,None])+pk*inside[:,None]
                groove=np.maximum(groove,1-ss(0.5,1.4,np.abs(d_edge)))
                hinge=((np.abs(along)<7)&(SW/2-lat_mm>-2)).astype(float); col=col*(1-0.9*hinge[:,None])+np.array([.35,.36,.4])*0.9*hinge[:,None]
            if nst:
                Ls=nst*SL; d_st=np.minimum(np.minimum(SW/2-lat_mm,along),Ls-along); ins=ss(-0.4,0.4,d_st)
                tint=ARM[k]*TINT+BODY*(1-TINT); col=col*(1-ins[:,None])+tint*ins[:,None]
                s_=np.mod(along,SL); sd=np.minimum(s_,SL-s_); seam=(1-ss(0.5,1.0,sd))*(along>0)*(along<Ls)*(SW/2-lat_mm>0)
                groove=np.maximum(groove,np.maximum(1-ss(0.5,1.1,np.abs(d_st)),seam*0.8))
                hinge=((along>-6)&(along<6)&(SW/2-lat_mm>-2)).astype(float); col=col*(1-0.8*hinge[:,None])+GROOVE*0.8*hinge[:,None]
            cover=np.maximum(cover,inside)
        groove=np.maximum(groove,ring*(1-cover)*0.9)
        col=col*(1-groove[:,None])+GROOVE*groove[:,None]
        el=math.radians(62); ea=math.radians(eye_az); E=np.array([math.cos(el)*math.cos(ea),math.cos(el)*math.sin(ea),math.sin(el)])
        ang=np.arccos(np.clip(Nn@E,-1,1))*R
        w=ss(26.6,25.4,ang)[:,None]; col=col*(1-w)+np.array([.25,.26,.28])*w
        lm=ss(19.6,18.4,ang)[:,None]; lens=np.array([0.04,0.06,0.10])+np.array([0.10,0.35,0.7])*np.exp(-(ang/9)**2)[:,None]; col=col*(1-lm)+lens*lm
        return col,groove
    return fn
