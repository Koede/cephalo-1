import json, collections, re
import numpy as np
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
o=json.load(open('scored100.json')); sw=json.load(open('swap_tests.json')); cat=json.load(open('catalogs.json'))
p2=json.load(open('opt_pass2.json')); p3=json.load(open('opt_pass3.json'))
# ---- fig 1 funnel
fig,ax=plt.subplots(figsize=(9,4.2))
labs=['whole designs drawn at random (0 pass)','local-search evaluations (about)','distinct designs passing every gate on the final model','...also passing all three stress cases at once (none)','100 chosen for the final ranking','best fit']
vals=[26000,1500000,381,0,100,1]
cols=['#999','#999','#4a7','#2a6','#48c','#c42']
ys=list(range(len(vals)))[::-1]
ax.barh(ys,[np.log10(max(v,1))+0.3 for v in vals],color=cols)
for y,l,v in zip(ys,labs,vals): ax.text(np.log10(max(v,1))+0.4,y,f'{v:,}  {l}',va='center',fontsize=8.5)
ax.set_xlim(0,13); ax.set_xticks([]); ax.set_yticks([]); ax.set_title('How 26,000 random bodies narrowed to one (bar length is log scale)',fontsize=10)
for sp in ('top','right','bottom','left'): ax.spines[sp].set_visible(False)
plt.tight_layout(); plt.savefig('fig_funnel.png',dpi=160); plt.close()
# ---- fig 2 scatter
fig,ax=plt.subplots(figsize=(7,5))
for w in o:
    m=w['metrics']; rb=sum(w['rob'])
    ax.scatter(m['walk'],m['hover_p'],s=25+m['cost']/40,c='#2a6' if rb==4 else '#c93' if rb>=2 else '#c55',alpha=.7,edgecolor='k',linewidth=.3)
b=o[0]['metrics']; ax.scatter(b['walk'],b['hover_p'],s=260,marker='*',c='#c22',edgecolor='k',zorder=5)
ax.annotate('best fit '+o[0]['id'],(b['walk'],b['hover_p']),xytext=(8,8),textcoords='offset points',fontsize=8)

ax.set_xlabel('walking speed, mm/s (model)'); ax.set_ylabel('hover minutes, pessimistic (drag x1.3, pitch error)')
ax.set_title('100 whole designs: orange passes 2 of 3 stress cases or better, red fewer',fontsize=9)
ax.grid(alpha=.3); plt.tight_layout(); plt.savefig('fig_100_designs.png',dpi=160); plt.close()
# ---- fig 3 swap tests
fig,axs=plt.subplots(1,2,figsize=(9,3.8))
for ax,k,tt in zip(axs,'LS',['100 leg options, each swapped into the best body (C001)','100 spin options, same test']):
    c=collections.Counter()
    for x in sw[k]:
        if x['ok']: c['passes everything']+=1
        else:
            f=re.sub(r'G\d ','',x['fails'][0]) if x['fails'] else 'other'
            f=re.sub(r'[\d.]+','#',f)
            key=('arm too heavy for hinge' if 'centrifugal' in f else 'legs too short' if 'too short' in f else 'motor does not fit' if 'fit' in f else 'hip too weak' if 'hip torque' in f else 'motor too fast' if 'motor rpm' in f else 'power / thrust margin' if ('power' in f or 'margin' in f) else 'no yaw / attitude / custom part' if ('yaw' in f or 'attitude' in f or 'custom' in f or 'slip' in f) else 'other')
            c[key]+=1
    items=c.most_common(); ax.barh([i[0] for i in items][::-1],[i[1] for i in items][::-1],color='#48c'); ax.set_title(tt,fontsize=9); ax.tick_params(labelsize=8)
plt.tight_layout(); plt.savefig('fig_swap.png',dpi=160); plt.close()
print('figs done')
# ---- appendix md
def row_l(x,L):
    return f"| {x['id']} | {x['name']} | {'**pass**' if x['ok'] else 'no: '+x['fails'][0][3:60] if x['fails'] else 'no'} | {x.get('walk',float('nan')):.0f} | {x.get('Th',float('nan')):.2f} |"
A=['# 100 + 100 + 100 + 100 options, full lists (appendix)\n','Test = each option swapped into the best-fit body (C045) one at a time. "no:" gives the first gate it broke. All numbers are my own model, nothing is measured.\n','## 100 ways to make the legs\n','| id | option | result | walk mm/s | hip N m |','|---|---|---|---|---|']
for x in sw['L']: A.append(row_l(x,None))
A+=['\n## 100 ways to make it spin as the rotor\n','| id | option | result | hover min | thrust margin |','|---|---|---|---|---|']
for x in sw['S']: A.append(f"| {x['id']} | {x['name']} | {'**pass**' if x['ok'] else 'no: '+(x['fails'][0][3:60] if x['fails'] else '')} | {x.get('hover',float('nan')):.1f} | {x.get('margin',float('nan')):.2f} |")
A+=['\n## 100 ways to roll (one scored line only)\n','| id | option | climbs deg | speed m/s | works |','|---|---|---|---|---|']
for x in sw['R']: A.append(f"| {x['id']} | {x['name']} | {x.get('slope',float('nan')):.0f} | {x.get('rspeed',float('nan')):.2f} | {'yes' if x.get('roll_ok') else 'weak'} |")
A+=['\n## 100 whole designs doing all three, ranked\n','Columns: ball diameter mm, rotors x blades, battery Wh, rolling type, mass kg, hover minutes (central / pessimistic), thrust margin, walk mm/s, parts cost USD (guessed), robust = passes all 4 stress cases, score = TOPSIS 0 to 1.\n','| rank | id | ball | rotors x blades | Wh | roll | kg | hover min | margin | walk | $ | robust | score |','|---|---|---|---|---|---|---|---|---|---|---|---|---|']
for w in o:
    V=w['V']; m=w['metrics']
    A.append(f"| {w['rank']} | {w['id']} | {int(V['g']['R']*2000)} | {V['S']['n_rotors']}x{V['S']['arms_per_rotor']} | {V['Wh']} | {V['R']['type']} | {w['mass']:.1f} | {m['hover']:.1f} / {m['hover_p']:.1f} | {m['margin']:.2f} | {m['walk']:.0f} | {m['cost']:.0f} | {sum(w['rob'])}/4 | {w['topsis']:.2f} |")
open('cephalo0-100-ways-appendix.md','w').write('\n'.join(A))
print('appendix written',len(A))
