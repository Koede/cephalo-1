import numpy as np, sys
from multiprocessing import Pool
from mj_sim import Flight, run
def job(a):
    Kv,Kth,trav,env=a
    fl=Flight(travel=trav); fl.Kv=Kv; fl.Kth=Kth; fl.env.update(env)
    log,c=run(fl,lambda t:{},50,1.0)
    pos=np.array([r[1] for r in log]); v=np.array([r[2] for r in log])
    return (Kv,Kth,trav,env,'maxdist %.1f'%np.abs(pos[:,:2]).max(),'rms v %.2f'%float(np.sqrt((v[10:,:2]**2).mean())),'maxtilt %.1f'%max(r[3] for r in log),'crash',c)
if __name__=='__main__':
    jobs=[(Kv,Kth,0.03,{'wind':6}) for Kv in (0.5,0.25,0.12,0.06) for Kth in (0.9,0.4)]
    jobs+= [(Kv,0.4,0.03,{'gust':3}) for Kv in (0.25,0.12,0.06)]
    jobs+= [(Kv,0.4,0.06,{'gust':4}) for Kv in (0.25,0.12,0.06)]
    with Pool(6) as p:
        for r in p.map(job,jobs): print(*r)
