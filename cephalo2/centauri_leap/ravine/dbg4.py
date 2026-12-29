import sys,json,numpy as np,course as CO,walker as W,mujoco,time
x0,x1,t0,t1=map(float,sys.argv[1:5]); par=json.loads(sys.argv[5]) if len(sys.argv)>5 else {}
sd=int(sys.argv[6]) if len(sys.argv)>6 else 3; mu=float(sys.argv[7]) if len(sys.argv)>7 else .7; c=CO.ravine(sd,**(json.loads(sys.argv[8]) if len(sys.argv)>8 else {})); T=CO.Terrain(c); P=dict(W.P0,stride=.18,Ts=.5,Td=.15); P.update(par); pl=W.Plan(T,P,x_goal=x1,x0=x0,body=W.body_env(c)); print(pl.report()); w=W.Walk(c,pl,P,friction=mu); r=w.run(tmax=t1+.4 if t1>0 else None)
print({k:(float(v) if isinstance(v,np.floating) else v) for k,v in r.items() if not k.endswith('_all')})
if t1<=0:
    if r['ok']: sys.exit()
    t1=r['fell']; t0=t1-1.0
for st in pl.steps:
    if t0-1.5<st['t0']<t1+.5: print(st['l'],'%.2f-%.2f'%(st['t0'],st['t1']),st['a'].round(3),'->',st['b'].round(3),'zp',round(st['zp'],3))
nq=w.m.nq
for f in w.frames[::3]:
    if t0<=f[0]<=t1:
        q=f[1:1+nq]; fc=f[1+nq:5+nq]; i=int(f[0]/pl.dt+.5); w.d.qpos[:]=q; mujoco.mj_kinematics(w.m,w.d); mujoco.mj_comPos(w.m,w.d); com=w.d.subtree_com[1]
        print('%.2f'%f[0],'com',((com[:2]-pl.c[i])*1e3).round(0),'z',round((q[2]-pl.z[i])*1e3),'rot',(2*np.degrees(q[4:7])).round(1),'F',fc.round(0),''.join(str(int(pl.con[l][i])) for l in W.LEGS),'foot err',[tuple(((w.d.site_xpos[w.ji[l]['site']]-pl.fp[l][i])*1e3).round(0).astype(int).tolist()) for l in W.LEGS])
