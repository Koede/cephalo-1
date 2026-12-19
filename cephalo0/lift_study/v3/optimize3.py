import json, random, time, copy
from optimize import *
random.seed(31)
PERT={'mass':1.15,'cd0':1.3,'energy':0.8}
def evp(V):
    W=copy.deepcopy(V); W['pert']=PERT
    return ev(W)
raw=json.load(open('combos_raw.json'))
raw.sort(key=lambda x:(x['nf'],-x['hover']))
prev=[x['V'] for x in json.load(open('opt_pass2.json'))]
starts=[x['V'] for x in raw[:150]]+prev[:200]
pool={}; k=0; t0=time.time(); ns=0
for si,V in enumerate(starts):
    V=copy.deepcopy(V); V.pop('pert',None)
    cur=V; r,vc=evp(cur)
    if r is None: continue
    for it in range(600):
        W=mutate(cur); W['id']='Q%03d_%03d'%(si,it)
        r2,v2=evp(W)
        if r2 is None: continue
        k+=1
        if v2<=vc or random.random()<0.03: cur,vc,r=W,v2,r2
        if r2['ok']:
            key=json.dumps([W['g'],{a:b for a,b in W['L'].items() if a not in('id','name')},{a:b for a,b in W['S'].items() if a not in('id','name')},{a:b for a,b in W['R'].items() if a not in('id','name')},W['Wh']],sort_keys=True,default=float)
            pool[key]=dict(V=W,viol=v2)
    if vc==0: ns+=1
print('evals',k,'starts reaching robust pass',ns,'unique robust designs',len(pool),round(time.time()-t0),'s')
json.dump(list(pool.values()),open('opt_pass3.json','w'),default=float)
