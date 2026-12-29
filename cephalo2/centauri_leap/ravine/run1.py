import sys,time,json,numpy as np,cProfile,pstats
import course as CO, walker as W
c=CO.ravine(); T=CO.Terrain(c); P=dict(W.P0); P.update(json.loads(sys.argv[1]) if len(sys.argv)>1 else {})
t=time.time(); pl=W.Plan(T,P,x_goal=8.0,body=W.body_env(c)); print(pl.report(),'%.1f'%(time.time()-t),flush=True)
for st in pl.steps:
    pass
i=pl.miss.max(1).argsort()[-1]; print('worst miss at x',pl.tx[i],pl.t[i])
w=W.Walk(c,pl,P); t=time.time(); pr=cProfile.Profile(); pr.enable(); r=w.run(tmax=float(sys.argv[2]) if len(sys.argv)>2 else None); pr.disable(); print({k:(v if not isinstance(v,np.floating) else float(v)) for k,v in r.items() if not k.endswith('_all')},'%.1f'%(time.time()-t)); pstats.Stats(pr).sort_stats('tottime').print_stats(8)
