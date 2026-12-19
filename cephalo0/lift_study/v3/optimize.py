import json, random, math, time, sys, copy
from model import *
from run_study import LC,SC,RC,geo
random.seed(23)
def viol(V,r):
    if 'hover' not in r: return 99.0
    v=float(len(r['fails']))
    g=V['g']; allow=HINGE[g.get('hinge','printed')][0]/1.5
    v+=max(0,1.5-r['hover'])/1.5+max(0,1.0-r['hover_p'])+max(0,1.25-r['margin'])/1.25+max(0,r['Fc']/allow-1)*0.3+max(0,0.2-r['auth'])/0.2
    lg=r['leg']
    if lg['ok']: v+=max(0,1-lg['marg_h'])+max(0,1-lg['marg_d'])+max(0,20-lg['stab'])/20+max(0,3-lg['dof'])
    return v
def mutate(V):
    W=copy.deepcopy(V); g=W['g']
    c=random.random()
    if c<0.35:
        f=random.choice(['R','seg_l','seg_w','seg_t','arm_len','double_fold','hinge'])
        if f=='R': g['R']=random.choice([0.13,0.15,0.18,0.21,0.24])
        elif f=='seg_l': g['seg_l']=random.choice([0.04,0.05,0.06,0.08,0.10])
        elif f=='seg_w': g['seg_w']=random.choice([0.07,0.09,0.11,0.13])
        elif f=='seg_t': g['seg_t']=random.choice([0.028,0.036,0.044])
        elif f=='arm_len': g['_al']=random.choice([0.30,0.36,0.42,0.50,0.60])
        elif f=='double_fold': g['double_fold']=not g['double_fold']
        elif f=='hinge': g['hinge']=random.choice(['printed','steel-yoke','alu-bracket'])
        al=g.get('_al',g['segs']*g['seg_l']); g['_al']=al; g['segs']=max(3,round(al/g['seg_l']))
    elif c<0.40:
        W['L']['dist']=random.choice(['SCS0009','MG90S','DS3225','MG996R'])
        if random.random()<0.5: W['L']['hip']=random.choice(['DS3225','STS3215','STS3250','MG996R'])
    elif c<0.45: W['Wh']=random.choice([40,60,80,100,120])
    elif c<0.62: W['L']=dict(random.choice(LC))
    elif c<0.84: W['S']=random.choice(SC)
    else: W['R']=random.choice(RC)
    W['L']['stance_m']=min(W['L']['stance_m'],g['segs']); W['L']['k']=min(W['L']['k'],W['L']['stance_m'])
    return W
def ev(V):
    try: r=evaluate(V)
    except Exception: return None,None
    return r,viol(V,r)
if __name__=='__main__':
    raw=json.load(open('combos_raw.json'))
    raw.sort(key=lambda x:(x['nf'],x['hover']*-1))
    starts=[x['V'] for x in raw[:40]]
    pool={}   # id -> (viol,V,r)
    t0=time.time(); k=0
    for si,V in enumerate(starts):
        cur=V; r,vc=ev(cur)
        if r is None: continue
        for it in range(260):
            W=mutate(cur); W['id']='O%02d_%03d'%(si,it)
            r2,v2=ev(W)
            if r2 is None: continue
            k+=1
            if v2<=vc or random.random()<0.02:
                cur,vc,r=W,v2,r2
            if r2['ok']: pool[json.dumps([W['g'],W['L'],W['S'],W['R'],W['Wh']],sort_keys=True,default=float)]=(v2,W,r2)
        print('start',si,'final viol',round(vc,2),'ok' if r and r['ok'] else '','pool',len(pool),round(time.time()-t0),'s',flush=True)
    json.dump([dict(V=W,viol=v) for v,W,r in pool.values()],open('opt_pass.json','w'),default=float)
    print('evaluations',k,'passing designs',len(pool))
