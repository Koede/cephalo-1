import sys,time,json,numpy as np
import course as CO, walker as W
def run(kind,v,par={},goal=2.2,rec=False,tmax=None,plan_only=False,**k):
    t=time.time(); c=CO.test(kind,v,**k); T=CO.Terrain(c); P=dict(W.P0,stride=.18,Ts=.5,Td=.15); P.update(par); pl=W.Plan(T,P,x_goal=goal,body=W.body_env(c)); t1=time.time(); rp=pl.report()
    if plan_only: return pl,rp
    w=W.Walk(c,pl,P,rec=rec); r=w.run(tmax=tmax); r['plan']=rp; r['t']=(round(t1-t,1),round(time.time()-t1,1)); return pl,w,r
if __name__=='__main__':
    kind,v=sys.argv[1],float(sys.argv[2]); pl,w,r=run(kind,v,json.loads(sys.argv[3]) if len(sys.argv)>3 else {})
    print(kind,v,'OK' if r['ok'] else 'FELL %.1f'%r['fell'],{k:(float(x) if isinstance(x,np.floating) else x) for k,x in r.items() if k in('x','v','peak','rms','track_mm','tilt_deg','acc_rms','slip_mm','strike','bus_A','t','plan','grf','sat','lock_Nm')})
