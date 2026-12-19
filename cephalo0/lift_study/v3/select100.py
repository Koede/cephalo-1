import json, random, math, copy
import numpy as np
from model import evaluate, HINGE
random.seed(5)
import glob
pool=[x for f in sorted(glob.glob('opt_pass*.json')) for x in json.load(open(f))]
rows=[]; seen=set(); robust_ids=set()
PERT={'mass':1.15,'cd0':1.3,'energy':0.8}
import copy
for x in pool:
    V=x['V']; V=copy.deepcopy(V); V.pop('pert',None)
    key=json.dumps([V['g'],{a:b for a,b in V['L'].items() if a not in('id','name')},{a:b for a,b in V['S'].items() if a not in('id','name')},{a:b for a,b in V['R'].items() if a not in('id','name')},V['Wh']],sort_keys=True,default=float)
    if key in seen: continue
    seen.add(key); r=evaluate(V)
    if r['ok']:
        W=copy.deepcopy(V); W['pert']=PERT
        if evaluate(W)['ok']: robust_ids.add(len(rows))
        rows.append((V,r))
print('unique passing',len(rows),'robust',len(robust_ids))
print('pass pool',len(rows))
import zlib
def h(x,m): return (zlib.crc32(str(x).encode())%m)/m
def feat(V,r):
    g,L,S,R=V['g'],V['L'],V['S'],V['R']
    return [g['R']/0.21, g['seg_l']/0.08, g['seg_w']/0.11, g['segs']/12, V['Wh']/100, S['n_rotors']/3, S['arms_per_rotor']/3,
            h(S['drive'],7), h(S['motor'],5), h(S['pt'],5), h(S['att'],5), h(S['pm'],5), h(S['lock'],5),
            L['k']/4, h(L['hip'],5), h(L['dist'],5), h(L['yaw'],3), h(R['type'],7), r['mass']/12, r['hover']/5]
F=np.array([feat(V,r) for V,r in rows])
# farthest point, start from best hover_p
idx=sorted(robust_ids)[:60]
if not idx: idx=[int(np.argmax([r['hover_p'] for V,r in rows]))]
d=np.min(np.linalg.norm(F[:,None,:]-F[idx][None,:,:],axis=2),axis=1)
while len(idx)<min(100,len(rows)):
    i=int(np.argmax(d)); idx.append(i); d=np.minimum(d,np.linalg.norm(F-F[i],axis=1))
sel=[rows[i] for i in idx]
print('selected',len(sel))
json.dump([dict(V=V) for V,r in sel],open('combined100.json','w'),default=float)
