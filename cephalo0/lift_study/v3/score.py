import json, random, math, copy
import numpy as np
from model import evaluate, HINGE
random.seed(11); np.random.seed(11)
sel=[x['V'] for x in json.load(open('combined100.json'))]
for i,V in enumerate(sel): V['id']='C%03d'%(i+1)
def metrics(V):
    r=evaluate(V); g=V['g']
    allow=HINGE[g['hinge']][0]/1.5
    lg=r['leg']
    return r,dict(hover_p=r['hover_p'],hover=r['hover'],margin=r['margin'],walk=lg['speed'],stab=lg['stab'],cost=r['cost'],motors=r['n_motors'],
        hinge=1-r['Fc']/allow,mass=r['mass'],roll=(1.0 if r['roll_ok'] else 0.0)*min(1,r['roll']['slope']/15)+0.0)
perts=[{'mass':1.15},{'cd0':1.3},{'energy':0.8},{'mass':1.15,'cd0':1.3,'energy':0.8}]
def robfrac(V):
    k=0
    for p in perts:
        W=copy.deepcopy(V); W['pert']=p; k+=1 if evaluate(W)['ok'] else 0
    return k/4
base=[]
for V in sel:
    r,m=metrics(V); m['robust']=robfrac(V); base.append((r,m))
keys=['hover_p','margin','walk','stab','cost','motors','hinge','mass','roll','robust']
benefit={'hover_p':1,'margin':1,'walk':1,'stab':1,'cost':-1,'motors':-1,'hinge':1,'mass':-1,'roll':1,'robust':1}
W0={'hover_p':.20,'margin':.10,'walk':.12,'stab':.06,'cost':.10,'motors':.08,'hinge':.08,'mass':.06,'roll':.06,'robust':.14}
def topsis(M,W):
    X=np.array([[m[k] for k in keys] for r,m in M],float)
    X=np.clip(X,None,[10,3,200,200,1e9,1e9,1,100,1,1])    # cap runaway values
    N=X/np.linalg.norm(X,axis=0); w=np.array([W[k] for k in keys]); w=w/w.sum()
    N=N*w; sg=np.array([benefit[k] for k in keys])
    best=np.where(sg>0,N.max(0),N.min(0)); worst=np.where(sg>0,N.min(0),N.max(0))
    db=np.linalg.norm(N-best,axis=1); dw=np.linalg.norm(N-worst,axis=1); return dw/(db+dw)
sc=topsis(base,W0)
# weight sensitivity: random +-30 % on each weight, and one-at-a-time double/halve
top_counts=np.zeros(len(sel)); T=2000
for _ in range(T):
    W={k:W0[k]*random.uniform(0.7,1.3) for k in keys}; s=topsis(base,W); top_counts[np.argmax(s)]+=1
# perturbation robustness: re-run with each pert and keep fraction passed
rob=[]
for V in sel:
    ok=[]
    for p in perts:
        W=copy.deepcopy(V); W['pert']=p; r=evaluate(W); ok.append(1 if r['ok'] else 0)
    rob.append(ok)
rob=np.array(rob)
order=np.argsort(-sc)
out=[]
for rank,i in enumerate(order):
    V=sel[i]; r,m=base[i]
    out.append(dict(id=V['id'],rank=rank+1,topsis=float(sc[i]),win_share=float(top_counts[i]/T),rob=rob[i].tolist(),V=V,metrics={k:float(v) for k,v in m.items()},
        mass=float(r['mass']),n_arms=int(r['n_arms']),hover=float(r['hover']),rpm=float(r['rpm']),Pel=float(r['Pel']),Fc=float(r['Fc']),FM=float(r['FM']),Rb=float(r['Rb']),
        leg={k:(v if isinstance(v,(str,bool)) else float(v)) for k,v in r['leg'].items()},roll={k:(v if isinstance(v,(str,bool)) else float(v)) for k,v in r['roll'].items()},warns=r['warns']))
json.dump(out,open('scored100.json','w'),default=float,indent=1)
print('rank id topsis win% rob  hoverP margin walk stab cost motors hinge mass')
for o in out[:15]:
    m=o['metrics']; print(o['rank'],o['id'],round(o['topsis'],3),round(100*o['win_share']),o['rob'],round(m['hover_p'],2),round(m['margin'],2),round(m['walk'],1),round(m['stab']),round(m['cost']),int(m['motors']),round(m['hinge'],2),round(m['mass'],2))
print('robust to all 4 perts:',int((rob.sum(1)==4).sum()),'of',len(sel))
