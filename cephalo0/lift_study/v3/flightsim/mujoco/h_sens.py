import numpy as np, math
from mj_sim import Flight, G, run
fl=Flight(ballast=(0,0,0.13)); I=np.array(fl.Irot)
print('M %.2f Tmax %s'%(fl.M, fl.Tmax.round(1)))
for f in (0.8,0.9,1.0,1.1,1.15):
    W=np.sqrt(fl.allocate(fl.M*G*f,0)/fl.kT)
    print('thrust %.0f%% of weight: rpm %s  H_net %+.2f N m s   u %s'%(f*100,(W*60/6.283).round(0),float(np.sum(fl.s*I*W)),(fl.allocate(fl.M*G*f,0)/fl.Tmax).round(2)))
for bal in [(0,0,0),(0,0,0.13)]:
    f=Flight(ballast=bal); f.Kth=1.0
    log,c=run(f,lambda t:{},60,5)
    print('ballast',bal[2],'hover 60 s: Wh %.2f -> %.2f min on 85 Wh; crash %s; margin min %.2f'%(f.Wh,85/f.Wh,c,1/max(max(r[6]) for r in log)))
