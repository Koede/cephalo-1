import json, random, time, copy, sys
from optimize import *
random.seed(int(sys.argv[1]) if len(sys.argv)>1 else 41)
MODE=sys.argv[2] if len(sys.argv)>2 else 'robust'
PERT={'mass':1.15,'cd0':1.3,'energy':0.8} if MODE=='robust' else {}
def evp(V):
    W=copy.deepcopy(V); W['pert']=PERT
    return ev(W)
starts=[]
import glob
for f in ['opt_pass2.json','opt_pass3.json','opt_pass4_base.json','opt_pass4_base_prev.json','opt_pass4_robust.json','opt_pass4_base_11.json','opt_pass4_base_12.json']:
    for x in json.load(open(f)):
        V=copy.deepcopy(x['V']); V.pop('pert',None); 
        r=evaluate(V)
        if r['ok']: starts.append(V)
random.shuffle(starts); starts=starts[:int(sys.argv[4]) if len(sys.argv)>4 else len(starts)]
ITER=int(sys.argv[3]) if len(sys.argv)>3 else 2500
print('starts',len(starts),flush=True)
pool={}; t0=time.time(); k=0
for si,V in enumerate(starts):
    cur=V; r,vc=evp(cur)
    for it in range(ITER):
        W=mutate(cur); W['id']='X%03d_%04d'%(si,it)
        r2,v2=evp(W)
        if r2 is None: continue
        k+=1
        if v2<=vc or random.random()<0.03: cur,vc,r=W,v2,r2
        if r2['ok']:
            key=json.dumps([W['g'],{a:b for a,b in W['L'].items() if a not in('id','name')},{a:b for a,b in W['S'].items() if a not in('id','name')},{a:b for a,b in W['R'].items() if a not in('id','name')},W['Wh']],sort_keys=True,default=float)
            pool[key]=dict(V=W,viol=v2)
    print(si,'viol',round(vc,2),'pool',len(pool),round(time.time()-t0),flush=True)
    json.dump(list(pool.values()),open('opt_pass4_%s_%s.json'%(MODE,sys.argv[1]),'w'),default=float)
json.dump(list(pool.values()),open('opt_pass4_%s_%s.json'%(MODE,sys.argv[1]),'w'),default=float)
print('done',k,len(pool))
