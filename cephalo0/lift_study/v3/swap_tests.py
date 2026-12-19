import json, copy
from model import evaluate
cat=json.load(open('catalogs.json')); o=json.load(open('scored100.json'))
base=o[0]['V']; out={'base':base['id'],'L':[],'S':[],'R':[]}
for k in 'LSR':
    for opt in cat[k]:
        V=copy.deepcopy(base); V[k]=copy.deepcopy(opt)
        if k=='L': V['L']['stance_m']=min(V['L']['stance_m'],V['g']['segs']); V['L']['k']=min(V['L']['k'],V['L']['stance_m'])
        if k=='S' and V['S']['n_rotors']*V['S']['arms_per_rotor']!=6: pass
        try: r=evaluate(V)
        except Exception as e: out[k].append(dict(id=opt['id'],name=opt['name'],ok=False,fails=['error %s'%e])); continue
        row=dict(id=opt['id'],name=opt['name'],ok=bool(r['ok']),fails=r['fails'][:3])
        if 'hover' in r:
            row.update(hover=float(r['hover']),hover_p=float(r['hover_p']),margin=float(r['margin']),mass=float(r['mass']),cost=float(r['cost']),Fc=float(r['Fc']))
            lg=r.get('leg',{}); 
            if lg.get('ok'): row.update(walk=float(lg['speed']),stab=float(lg['stab']),Th=float(lg['Th']),Tk=float(lg['Tk']),dof=float(lg['dof']))
            row.update(slope=float(r['roll']['slope']),rspeed=float(r['roll']['speed']),roll_ok=bool(r['roll_ok']))
        out[k].append(row)
json.dump(out,open('swap_tests.json','w'),indent=1)
for k in 'LSR': print(k,'pass in winner body:',sum(x['ok'] for x in out[k]),'of 100')
