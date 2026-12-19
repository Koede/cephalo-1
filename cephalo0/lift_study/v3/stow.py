"""Stow gate v2 (2026-12-18, after Forest: "you can't even roll as a ball").
Arms lie flat and FLUSH in their own meridian slots, outer face on the sphere. Checks: (1) every arm's strip (constant width w+clearance
in mm) must be narrower than the circumference at every latitude it covers; (2) at every latitude, strips of different arms must not overlap
in azimuth. Rotor sections are stacked bands: roots rise bottom to top, >= min_sec apart. Each rotor's arms are evenly spaced in azimuth;
rotors take different azimuth offsets (all permutations tried). Arm arc on the sphere = length (halved if folded in two)."""
import math, functools, itertools
import numpy as np
LATS=np.radians(np.arange(-87.5,88,2.5))
@functools.lru_cache(maxsize=None)
def stow(R,w,n_rot,apr,arc_len,double_fold,st=0.036,min_sec=0.07,clear=0.004):
    al=arc_len/(2.0 if double_fold else 1.0)/R
    n=n_rot*apr; need=w+clear
    r_eff=R-(1.5 if double_fold else 0.5)*st               # radius of the deepest layer's mid plane (the buried fold layer is narrower in angle)
    half=need/2.0/np.maximum(r_eff*np.cos(LATS),1e-6)      # half azimuth width at each latitude, rad
    grid=[math.radians(x) for x in range(-80,71,5)]
    gap=min_sec/R
    res=[None]
    def present(lam,d):
        lo,hi=(lam,lam+al) if d>0 else (lam-al,lam)
        return (LATS>=lo-1e-9)&(LATS<=hi+1e-9)
    def azsep(a,b):
        d=abs(a-b)%(2*math.pi); return min(d,2*math.pi-d)
    def ok_new(placed,az,m):
        if (half[m]>=math.pi/2-1e-6).any(): return False       # strip wider than the circle at that latitude
        for az2,m2 in placed:
            both=m&m2
            if both.any() and (azsep(az,az2)<half[both]+half[both]-1e-9).any(): return False
        return True
    def dfs(k,prev,placed,roots,used):
        if k==n_rot: res[0]=roots; return True
        for off in range(n_rot):
            if off in used: continue
            for lam in grid:
                if prev is not None and lam<prev+gap-1e-9: continue
                if k==n_rot-1 and lam+0.5*gap>math.radians(72): continue
                if k==0 and lam-0.5*gap<math.radians(-84): continue
                for mask in range(2**apr):
                    new=[]; ok=True
                    for j in range(apr):
                        d=1 if (mask>>j)&1 else -1
                        az=2*math.pi*(off/n_rot/apr+ j/apr)
                        m=present(lam,d)
                        if not ok_new(placed+new,az,m): ok=False;break
                        new.append((az,m))
                    if ok and dfs(k+1,lam,placed+new,roots+[(lam,mask,off)],used|{off}): return True
        return False
    ok=dfs(0,None,[],[],frozenset())
    return ok,(res[0] if ok else None),math.degrees(al)
if __name__=='__main__':
    print(stow(0.18,0.11,3,2,0.4,True))
    print(stow(0.18,0.09,3,2,0.32,False))
    print(stow(0.18,0.09,2,3,0.32,False))
    print(stow(0.21,0.09,3,2,0.4,True))
