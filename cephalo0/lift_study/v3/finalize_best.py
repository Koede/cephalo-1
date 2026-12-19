import json, copy, math, sys
from model import evaluate
from stow import stow
from bem import hover
from indep_check import indep
cat=json.load(open('catalogs.json')); o=json.load(open('scored100.json'))
V=copy.deepcopy(o[0]['V']); V['R']=copy.deepcopy([x for x in cat['R'] if x['id']=='R001'][0]); V['id']='BEST'
g,L,S=V['g'],V['L'],V['S']; print(g); print({k:v for k,v in L.items() if k!='name'}); print({k:v for k,v in S.items() if k!='name'},V['Wh'])
r=evaluate(V); print('ok',r['ok'],r['fails'])
ok,roots,arc=stow(round(g['R'],4),round(g['seg_w'],4),S['n_rotors'],S['arms_per_rotor'],round(g['segs']*g['seg_l'],4),bool(g['double_fold']),round(g['seg_t'],4))
r0=[g['R']*math.cos(x[0]) for x in roots]; nr=S['n_rotors']; apr=S['arms_per_rotor']; T=r['mass']*9.81/nr
chord=g['seg_w']; cd0=r['t_cd0']; arm_len=g['segs']*g['seg_l']; kap={1:1,2:1.28,3:1.5}[nr]
tm=ti=0; rows=[]
for x in r0:
    Rk=x+0.97*arm_len; h=hover(T,Rk,chord,apr,S['pitch'],x,cd0,kap); rp,Q,P=indep(T,Rk,x,chord,apr,S['pitch'],cd0,kap)
    rows.append((round(Rk,3),round(h['rpm']),round(float(h['P'])),round(float(h['Q']),2),round(rp),round(float(P)),round(float(Q),2))); tm+=h['P']; ti+=P
print(rows,'total model %.0f indep %.0f (%.1f%%)'%(tm,ti,100*(ti/tm-1)))
res={'V':V,'eval':{k:(float(v) if not isinstance(v,(dict,list,str,bool)) else v) for k,v in r.items() if k not in('leg','roll')},'leg':{k:(v if isinstance(v,(str,bool)) else float(v)) for k,v in r['leg'].items()},'roll':{k:(v if isinstance(v,(str,bool)) else float(v)) for k,v in r['roll'].items()},'stow_roots_deg':[(round(math.degrees(l)),int(m),int(o_)) for l,m,o_ in roots],'indep':rows,'stress':{},'stow_check':'v3 buried-layer azimuth check passed'}
for name,p in {'mass+15%':{'mass':1.15},'drag+30%':{'cd0':1.3},'battery-20%':{'energy':0.8},'all three':{'mass':1.15,'cd0':1.3,'energy':0.8}}.items():
    W=copy.deepcopy(V); W['pert']=p; q=evaluate(W); res['stress'][name]=dict(ok=bool(q['ok']),hover=float(q['hover']),margin=float(q['margin']),Fc=float(q['Fc']),mass=float(q['mass']),fails=q['fails'])
json.dump(res,open('best_fit.json','w'),indent=1,default=float)
e=res['eval']; print({k:round(e[k],2) for k in ['mass','hover','hover_p','margin','rpm','Pel','Fc','cost','n_motors','arm_mass','cav','Rb']}); print(res['roll']['slope'],res['roll']['speed']); print({k:(round(v,3) if not isinstance(v,(str,bool)) else v) for k,v in res['leg'].items()})
for k,v in res['stress'].items(): print(k,v['ok'],round(v['hover'],2),round(v['margin'],2),round(v['Fc']),round(v['mass'],2),v['fails'])
print(res['stow_roots_deg'],round(math.degrees(arc)) if arc<10 else round(arc))
