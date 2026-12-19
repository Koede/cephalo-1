import json, random, time
from optimize import *
random.seed(7)

raw=json.load(open('combos_raw.json'))
raw.sort(key=lambda x:(x['nf'],-x['hover']))
starts=[x['V'] for x in raw[:300]]
pool={}; k=0; t0=time.time(); okstarts=0
for si,V in enumerate(starts):
    cur=V; r,vc=ev(cur)
    if r is None: continue
    for it in range(700):
        W=mutate(cur); W['id']='P%03d_%03d'%(si,it)
        r2,v2=ev(W)
        if r2 is None: continue
        k+=1
        if v2<=vc or random.random()<0.03: cur,vc,r=W,v2,r2
        if r2['ok']:
            key=json.dumps([W['g'],{a:b for a,b in W['L'].items() if a not in('id','name')},{a:b for a,b in W['S'].items() if a not in('id','name')},{a:b for a,b in W['R'].items() if a not in('id','name')},W['Wh']],sort_keys=True,default=float)
            pool[key]=dict(V=W,viol=v2)
    if vc==0: okstarts+=1
print('evals',k,'starts reaching pass',okstarts,'unique passing designs',len(pool),round(time.time()-t0),'s')
json.dump(list(pool.values()),open('opt_pass2.json','w'),default=float)
