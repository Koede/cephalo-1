import math, numpy as np
from multiprocessing import Pool
from mj_sim import Flight, run
def job(a):
    name,kw,env,tiltdeg=a
    fl=Flight(**kw); fl.env.update(env)
    if tiltdeg:
        h=math.radians(tiltdeg)/2; fl.d.qpos[3:7]=[math.cos(h),math.sin(h),0,0]
    log,c=run(fl,lambda t:{},60,0.5)
    pos=np.array([r[1] for r in log]); tl=[r[3] for r in log]
    rec=next((r[0] for r in log if r[0]>1 and r[3]<2.0),None)
    return dict(name=name,maxdist=round(float(np.abs(pos[:,:2]).max()),1),maxtilt=round(max(tl),1),recover_t=rec,zmin=round(float(pos[:,2].min()),2),crash=c)
if __name__=='__main__':
    jobs=[('gust 7',{},{'gust':7},0),('gust 10',{},{'gust':10},0),('wind 10',{},{'wind':10},0),('wind 12',{},{'wind':12},0),
          ('kick 10 deg',{},{},10),('kick 20 deg',{},{},20),('kick 30 deg',{},{},30),('kick 20 deg, 60 mm',{'travel':0.06},{},20),('kick 30 deg, 60 mm',{'travel':0.06},{},30),
          ('kick 20 deg, drag+30',{'drag30':True},{},20),('gust 5 drag+30',{'drag30':True},{'gust':5},0)]
    with Pool(6) as p:
        for r in p.map(job,jobs): print(r)
