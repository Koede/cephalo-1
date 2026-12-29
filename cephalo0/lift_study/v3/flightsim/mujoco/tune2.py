import numpy as np
from multiprocessing import Pool
from mj_sim import Flight, run
def job(a):
    Kv,Kth,Kw,ff,trav,env=a
    fl=Flight(travel=trav); fl.Kv=Kv; fl.Kth=Kth; fl.Kw=Kw; fl.ffdes=ff; fl.env.update(env)
    log,c=run(fl,lambda t:{},60,1.0)
    pos=np.array([r[1] for r in log]); v=np.array([r[2] for r in log])
    return (Kv,Kth,Kw,ff,trav,env,'maxdist %.1f'%np.abs(pos[:,:2]).max(),'end v %.2f'%float(np.hypot(*v[-5:,:2].mean(0))),'rms v %.2f'%float(np.sqrt((v[20:,:2]**2).mean())),'maxtilt %.1f'%max(r[3] for r in log),c)
if __name__=='__main__':
    jobs=[]
    for Kv in (0.15,0.05):
        for Kth in (0.6,0.25):
            for Kw in (8,3):
                for ff in (True,False):
                    jobs.append((Kv,Kth,Kw,ff,0.03,{'wind':6}))
    with Pool(6) as p:
        for r in p.map(job,jobs): print(*r)
