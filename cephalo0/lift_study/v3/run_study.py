import json, random, math, time, sys, copy
from model import *
random.seed(11)
cat=json.load(open('catalogs.json')); LC,SC,RC=cat['L'],cat['S'],cat['R']
def geo(R,seg_l,seg_w,seg_t,arm_len,double,hinge='steel-yoke'):
    return dict(R=R,seg_l=seg_l,seg_w=seg_w,seg_t=seg_t,segs=max(3,round(arm_len/seg_l)),double_fold=double,hinge=hinge)
REFG=geo(0.15,0.05,0.09,0.036,0.40,False)
REFS=dict(n_rotors=2,arms_per_rotor=2,pitch=16,pm='cant',drive='belt3',motor='T5008',pt='pogo',lock='pin',att='move_mass',move_d=0.05)
REFL=dict(k=3,yaw='turret',act='segment',hip='STS3250',dist='STS3215',rem='ganged',stance_m=5,alpha=60,beta=10,spring=1)
REFR=dict(type='pendulum1',mp=0.5,e=0.5,motor='STS3215',gear_inv=1.0,uses_battery=True,wheel_r=0.03,frac=1.0)
def run(g,L,S,R,Wh,i='x'):
    return evaluate(dict(id=i,g=g,L=L,S=S,R=R,Wh=Wh))
# ---- catalog tables (each option judged in a reference vehicle)
legt=[];spint=[];rolt=[]
for L in LC:
    r=run(REFG,L,REFS,REFR,60); lg=r['leg']
    f=[x for x in r['fails'] if x.startswith('G2')]
    legt.append(dict(id=L['id'],name=L['name'],ok=bool(lg['ok']) and not f,dof=lg.get('dof'),Th=lg.get('Th'),Tk=lg.get('Tk'),stab=lg.get('stab'),speed=lg.get('speed'),stroke=lg.get('stroke'),arm_mass=r['arm_mass'],arm_cost=None,fails=f))
for S in SC:
    r=run(REFG,REFL,S,REFR,60)
    if 'hover' not in r: spint.append(dict(id=S['id'],name=S['name'],ok=False,fails=r['fails'])); continue
    f=[x for x in r['fails'] if x[:2] in ('G1','G4')]
    spint.append(dict(id=S['id'],name=S['name'],ok=not f,hover=r['hover'],hover_p=r['hover_p'],margin=r['margin'],rpm=r['rpm'],Fc=r['Fc'],auth=r['auth'],mass=r['mass'],fails=f))
for R in RC:
    r=run(REFG,REFL,REFS,R,60); rl=r['roll']
    rolt.append(dict(id=R['id'],name=R['name'],slope=rl['slope'],speed=rl['speed'],added_mass=rl['added_mass'],added_cost=rl['added_cost'],motors=rl['extra_motors'],steer=rl['steer'],needs_tip=rl['needs_tip'],ok=(rl['slope']>=5 or rl['speed']>=0.2)))
json.dump(dict(legs=legt,spin=spint,roll=rolt),open('catalog_tests.json','w'),indent=1,default=float)
print('legs ok',sum(x['ok'] for x in legt),'/100  spin ok',sum(x['ok'] for x in spint),'/100  roll ok',sum(x['ok'] for x in rolt),'/100')
# ---- combos: random whole vehicles
def rand_vehicle(i):
    L=random.choice(LC); S=random.choice(SC); R=random.choice(RC)
    Rb=random.choice([0.13,0.15,0.18,0.21]); sl=random.choice([0.04,0.05,0.06,0.08]); sw=random.choice([0.07,0.09,0.11]); st=random.choice([0.028,0.036,0.044])
    al=random.choice([0.30,0.36,0.42,0.50,0.60]); dbl=random.random()<0.25; Wh=random.choice([40,60,80,100])
    g=geo(Rb,sl,sw,st,al,dbl,random.choice(['printed','steel-yoke','alu-bracket']))
    L=dict(L); L['stance_m']=min(L['stance_m'],g['segs']); L['k']=min(L['k'],L['stance_m'])
    return dict(id='V%05d'%i,g=g,L=L,S=S,R=R,Wh=Wh)
N=int(sys.argv[1]) if len(sys.argv)>1 else 20000
t0=time.time(); rec=[]
for i in range(N):
    V=rand_vehicle(i)
    try: r=evaluate(V)
    except Exception as e: continue
    if 'hover' not in r: continue
    lg=r['leg']
    rec.append(dict(V=V,hover=r['hover'],hover_p=r['hover_p'],margin=r['margin'],mass=r['mass'],cost=r['cost'],fails=r['fails'],nf=len(r['fails']),ok=r['ok'],
        speed=lg.get('speed',0) if lg['ok'] else 0,stab=lg.get('stab',-99) if lg['ok'] else -99,Th=lg.get('Th',0) if lg['ok'] else 0,dof=lg.get('dof',0) if lg['ok'] else 0,
        Fc=r['Fc'],n_motors=r['n_motors'],roll_slope=r['roll']['slope'],roll_speed=r['roll']['speed'],roll_ok=r['roll_ok'],rpm=r['rpm'],auth=r['auth'],cav=r['cav'],FM=r['FM']))
    if i%5000==4999: print(i+1,'done',round(time.time()-t0),'s, pass so far',sum(x['ok'] for x in rec))
json.dump(rec,open('combos_raw.json','w'),default=float)
print('evaluated',len(rec),'passing all gates',sum(x['ok'] for x in rec),'in',round(time.time()-t0),'s')
import collections
c=collections.Counter()
for x in rec:
    for f in x['fails']: c[f.split(' ')[0]+' '+' '.join(f.split(' ')[1:4])]+=1
print(c.most_common(12))
nf=collections.Counter(x['nf'] for x in rec); print('fails histogram',sorted(nf.items())[:8])
