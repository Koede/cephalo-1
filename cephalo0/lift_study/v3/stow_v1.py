"""Stow-envelope gate (v3.2): can n arms of width w and arc length alpha lie flat on the sphere in their own meridian slots?
Each arm lies along a meridian from its root latitude, going up or down. At every latitude the stowed slots present must fit
into the circumference (95 %). Rotor sections are stacked bands: roots of rotor 1..n must rise in order, >= min_sec apart."""
import math, functools
import numpy as np
LATS=np.radians(np.arange(-87.5,88,2.5))
@functools.lru_cache(maxsize=None)
def stow(R,w,n_rot,apr,arc_len,double_fold,min_sec=0.07,clear=0.004):
    al=arc_len/(2.0 if double_fold else 1.0)/R       # arc in rad along the meridian
    cap=0.95*2*math.pi*R*np.cos(LATS)
    need=w+clear
    grid=[math.radians(x) for x in range(-80,71,5)]
    gap=min_sec/R
    best=[None]
    def occ_add(occ,lam,d):
        lo,hi=(lam,lam+al) if d>0 else (lam-al,lam)
        m=(LATS>=lo-1e-9)&(LATS<=hi+1e-9)
        o=occ+m*need
        return o
    def dfs(k,prev,occ,roots):
        if k==n_rot:
            best[0]=roots; return True
        for lam in grid:
            if prev is not None and lam<prev+gap-1e-9: continue
            if k==n_rot-1 and lam+0.5*gap>math.radians(72): continue
            if k==0 and lam-0.5*gap<math.radians(-84): continue
            # choose dirs for the apr arms of this rotor: try all
            for mask in range(2**apr):
                o=occ; ok=True
                for j in range(apr):
                    d=1 if (mask>>j)&1 else -1
                    o=occ_add(o,lam,d)
                if (o<=cap+1e-9).all():
                    if dfs(k+1,lam,o,roots+[(lam,mask)]): return True
        return False
    ok=dfs(0,None,np.zeros_like(LATS),[])
    return ok,best[0],math.degrees(al)
if __name__=='__main__':
    print(stow(0.18,0.09,3,2,0.32,False))
    print(stow(0.18,0.09,2,3,0.32,False))
    print(stow(0.15,0.09,2,2,0.3,False))
    print(stow(0.18,0.09,3,2,0.32,True))
    print(stow(0.21,0.09,3,2,0.32,False))
