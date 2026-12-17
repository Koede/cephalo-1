import json, re, copy
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

ROOT = '/home/user/cephalo-1/hand-exo/study/'
def drawing(cid):
    t = open(ROOT + f'refine/{cid}.md').read()
    return json.loads(re.search(r'```DRAWING\s*(\{.*?\})\s*```', t, re.S).group(1))

def shift(d, names, dx):
    for view in d.values():
        for e in view:
            if e['name'] in names:
                e['x0'] += dx; e['x1'] += dx

# Accepted review fixes that move parts (study section 8): wrist pods pulled toward the elbow
D = {}
D['C2'] = drawing('C2')
shift(D['C2'], {'wrist strap','wrist pod housing','BT2.0 300 mAh cell','PCM + fuse + switch'}, -30)
for v in D['C2'].values():
    for e in v:
        if e['name'] == 'wrist-plate lead': e['x0'] -= 30
        if e['name'] == 'armour cover': e['x0'] = -85
D['C6'] = drawing('C6')
D['C7'] = drawing('C7')
shift(D['C7'], {'wrist strap','wrist pod housing','LiPo 500 mAh','XIAO + DRV8833 + PTC'}, -43)
for v in D['C7'].values():
    for e in v:
        if e['name'] == 'LiPo 500 mAh': e['name'] = 'high-C cell'
        if e['name'] == 'coiled cord': e['x0'] -= 43

COL = dict(body='#f2d7c4', shell='#9aa3ad', battery='#d62728', electronics='#2ca02c',
           motor='#7b4fa0', module='#1f77b4', tool='#ff7f0e')
TITLE = {
 'C2': 'PICK  C2 Pointer Half-Gauntlet\nsplint on the finger, tendon extends the bit',
 'C6': 'BACKUP  C6 Switchblade Sixth Digit\narm swings over a bare finger',
 'C7': 'C7 Dock and Draw (changes the goal)\ndriver slides on a back-of-hand rail',
}
NOTE = {
 'C2': 'Score 69.5 (calc) | 0.157 N·m cap, 115 rpm at 0.1 N·m\nfinger 60 g, total 139 g, $185 (calc/guess)\nbit stowed x 85, extended x 112 (dashed = stowed)',
 'C6': 'Score 68.6 (calc) | 0.157 N·m cap, 121 rpm\nfinger 0 g, total 154 g, $205 (calc/guess)\nsafety check 4 fails by design (dashed = stowed arm)',
 'C7': 'Score 62.3 docked / 73.2 drawn-and-held (calc)\nfinger 12 g, total 146 g, $179 (calc/guess)\ndocked bit 0.05 N·m only (dashed = parked)',
}
# labels: (element name, text, text x, text y) per view
LAB = {
 'C2': {'side': [('H4 bit (extended)','bit out x 112',95,48),('driver module shell','driver module',20,48),
                 ('BT2.0 300 mAh cell','cell at wrist',-200,48),('fingertip cup + petals','cup + petals',70,-34),
                 ('radial hinge boss + drum r13','MCP hinge + drum',-40,-34)],
        'top':  [('DPDT dead-man rocker ring','thumb rocker ring',40,-70),('radial flange + web saddle','thumb-web saddle',-70,40)]},
 'C6': {'side': [('H4 bit','bit x 120',100,48),('ES08MA II servo','swing servo',-40,48),
                 ('STOWED driver module','stowed module',-150,55),('cell BT2.0 300 mAh','cell at wrist',-120,-34),
                 ('thrust cup + petals','thrust cup',75,-34)],
        'top':  [('rocker ring (middle finger)','rocker ring',30,-70),('radial outrigger + V-block','V-block landing',-20,44)]},
 'C7': {'side': [('bit (extended)','bit x 110',100,48),('driver module (extended)','Xiaomi-core module',20,52),
                 ('high-C cell','cell at wrist',-215,48),('fingertip cup + petals','cup + petals',55,-34),
                 ('rail end hood','rail hood',-110,58)],
        'top':  [('thumb dead-man paddle','thumb paddle',-10,44),('dorsal plate','dorsal plate',-80,-72)]},
}
XL, ZL, YL = (-232, 130), (-42, 62), (-82, 52)

fig = plt.figure(figsize=(19, 8.4))
gs = fig.add_gridspec(3, 3, height_ratios=[ZL[1]-ZL[0], YL[1]-YL[0], 26], hspace=0.16, wspace=0.05,
                      left=0.03, right=0.99, top=0.84, bottom=0.02)
for j, cid in enumerate(['C2','C6','C7']):
    for i, view in enumerate(['side','top']):
        ax = fig.add_subplot(gs[i, j])
        lo, hi = ('z0','z1') if view == 'side' else ('y0','y1')
        els = D[cid][view]
        els = sorted(els, key=lambda e: 0 if e['kind']=='body' else 1)
        for e in els:
            ghost = ('ghost' in e['name']) or ('STOWED' in e['name'])
            c = COL.get(e['kind'], '#cccccc')
            ax.add_patch(Rectangle((e['x0'], e[lo]), e['x1']-e['x0'], e[hi]-e[lo],
                         facecolor='none' if ghost else c, edgecolor=c if ghost else '#333333',
                         lw=1.4 if ghost else 0.5, ls='--' if ghost else '-',
                         alpha=1.0 if e['kind']!='body' else 0.9, zorder=1 if e['kind']=='body' else 2))
        byname = {e['name']: e for e in D[cid][view]}
        for name, txt, tx, ty in LAB[cid][view]:
            e = byname[name]
            px, py = (e['x0']+e['x1'])/2, (e[lo]+e[hi])/2
            ax.annotate(txt, (px, py), (tx, ty), fontsize=8.5, ha='center', va='center',
                        arrowprops=dict(arrowstyle='-', lw=0.7, color='#222222'),
                        bbox=dict(boxstyle='round,pad=0.15', fc='white', ec='none', alpha=0.85), zorder=5)
        ax.axvline(0, color='k', lw=0.4, ls=':'); ax.axvline(94, color='k', lw=0.4, ls=':')
        ax.set_xlim(*XL); ax.set_ylim(*(ZL if view=='side' else YL)); ax.set_aspect('equal')
        ax.set_xticks(range(-200, 131, 50)); ax.tick_params(labelsize=7)
        ax.set_yticks([-40, 0, 40] if view=='side' else [-80,-40, 0, 40])
        if j == 0:
            ax.set_ylabel('side: z (mm)' if view=='side' else 'top: y (mm, + thumb)', fontsize=9)
        else:
            ax.set_yticklabels([])
        if i == 0:
            ax.set_title(TITLE[cid], fontsize=11, fontweight='bold' if j==0 else 'normal',
                         color='#0b5d1e' if j==0 else 'black')
            ax.text(0, ZL[0]+3, 'MCP', fontsize=7, ha='center'); ax.text(96, ZL[0]+3, 'fingertip', fontsize=7, ha='left')
        else:
            ax.set_xlabel('x along the index finger from the MCP knuckle (mm)', fontsize=8.5)
        yb = (ZL if view=='side' else YL)[0] + 5
        ax.plot([-225, -175], [yb, yb], 'k-', lw=2)
        ax.text(-170, yb, '50 mm', fontsize=7.5, ha='left', va='center')
    axn = fig.add_subplot(gs[2, j]); axn.axis('off')
    axn.text(0.5, 0.95, NOTE[cid], ha='center', va='top', fontsize=9.5, transform=axn.transAxes)
handles = [Rectangle((0,0),1,1,fc=c,ec='#333') for c in COL.values()]
fig.legend(handles, ['hand / arm','printed shell','LiPo cell','electronics','motor / servo','tool module','bit'],
           loc='upper center', ncol=7, fontsize=9, bbox_to_anchor=(0.5, 0.905), frameon=False)
fig.suptitle('Which of the three attacked leaders should Forest build?  To-scale side and top views on a typical adult right hand, '
             'same mm scale in every panel (bar = 50 mm).\nDrawn from the refine DRAWING blocks, with the wrist pods moved toward the elbow as the reviews required. '
             'Hand sizes are estimates (guess), to be measured on Forest.', fontsize=11.5, y=0.99)
fig.savefig(ROOT + 'fig/fig1_concepts.png', dpi=110)
print('fig1 done')

# ---------------- fig2: comparison table ----------------
hdr = ['Concept', 'K1 (22)\nT N·m / rpm / defl mm', 'K2 (20)\nsafety passes /8', 'K3 (18)\nwish pts /12',
       'K4 (15)\nm_f g / m_t g / p_c kPa / don s − tasks', 'K5 (12)\nded. + hours', 'K6 (8)\nswap s / seat / types',
       'K7 (5)\nUSD', 'FINAL\ntotal', 'SCORE-stage\nas fixed', 'Status']
rows = [
 ['C2 Pointer Half-Gauntlet', '0.157 / 115 / >1 (yaw) → 4.71', '8 after fixes → 10', '12 → 10.0', '60 / 139 / 4.0 / 23 − 4 → 5.87', '4 + 80 h → 3', '3 / pass / 4 → 9.0', '185 → 3.07', '69.5', '67.1', 'PICK (refined, attacked)'],
 ['C6 Switchblade Sixth Digit', '0.157 / 121 / 1.9 → 4.71', '7 (check 4 fails) → 8.75', '10 → 8.33', '0 / 154 / 3 / 18 − 2 → 8.30', '3 + 94 h → 4', '3 / pass / 4 → 9.0', '205 → 2.53', '68.6', '68.3', 'BACKUP (refined, attacked)'],
 ['C4 Hidden Blade', '0.20 / 153 / 2.54 → 6.00', '10 after fixes', '10 → 8.33', '4.5 / 175.5 / 5.0 / 30 − 2 → 7.37', '6 + 100 h → 0', '5 / pass / 4 → 8.33', '207 → 2.48', '67.2', '67.2', 'rough only, not attacked'],
 ['C8 Zero-Power baseline', '0.24 / 15 (as 0) / 1.17 → 4.80', '10 after fixes', '7 → 5.83', '46.9 / 81.2 / 5.0 / 20 − 4 → 6.92', '5 + 59 h → 4', '3 / pass / 4 → 9.0', '92 → 6.49', '66.7', '66.7', 'baseline to beat'],
 ['C5 Knuckle Bevel', '0.20 / 171 / 1.05 → 6.00', '10 after fixes', '10 → 8.33', '51.2 / 212 / 5.0 / 21 − 2 → 6.01', '6 + 158 h → 0', '3 / pass / 4 → 9.0', '254 → 1.23', '65.0', '65.0', 'rough only'],
 ['C7 Dock and Draw (docked)', '0.05 / 170 / ±4 → 1.0', '8 after fixes → 10', '11 → 9.17', '12 / 146 / 6.1 / 19.5 − 4 → 7.44', '5 + 70 h → 3', '3 / pass / 4 → 9.0', '179 → 3.23', '62.3', '71.7', 'refined, attacked; drops'],
 ['   same, module drawn and held', '0.20 / 113 / 0.1 → 8.0', '10', '8 → 6.67', 'as above', 'as above', 'as above', 'as above', '(73.2)', '-', 'changes the goal: not ranked'],
 ['C3 Mark Gauntlet', '0.234 / 74 / 0.87 → 5.68', '10 after fixes', '11 → 9.17', '55.8 / 272.5 / 7.7 / 37 − 4 → 3.73', '7 + 191 h → 0', '5 / pass / 4 → 8.33', '297 → 0.08', '61.3', '61.3', 'out (mass, hours, cost)'],
 ['C1 Ring Driver', '0.050 / n.r. / 0.87 → 0.0', '10 after fixes', '7 → 5.83', '46.4 / 82.5 / 6.9 / 16 − 4 → 6.76', '4 + 50 h → 5', '3 / pass / 4 → 9.0', '136 → 4.60', '56.1', '56.1', 'out (cannot reach 0.1 N·m)'],
]
fig2, ax = plt.subplots(figsize=(21, 6.4)); ax.axis('off')
tb = ax.table(cellText=rows, colLabels=hdr, loc='center', cellLoc='center',
              colWidths=[0.15,0.115,0.1,0.06,0.16,0.07,0.09,0.055,0.05,0.06,0.13])
tb.auto_set_font_size(False); tb.set_fontsize(9); tb.scale(1, 2.35)
for (r, c), cell in tb.get_celld().items():
    cell.set_edgecolor('#999999')
    if r == 0:
        cell.set_facecolor('#e8e8e8'); cell.set_text_props(fontweight='bold'); cell.set_height(cell.get_height()*1.35)
    elif r == 1:
        cell.set_facecolor('#cdeccd'); cell.set_text_props(fontweight='bold')
    elif r == 2:
        cell.set_facecolor('#fff4cc')
    elif r == 7:
        cell.set_text_props(style='italic', color='#555555')
    if c == 0 and r > 0: cell._loc = 'left'; cell.get_text().set_ha('left')
ax.set_title('All eight concepts after refine and attack: corrected scores (calc) with the pick tinted green and the backup yellow.\n'
             'Each cell: raw figure → 0-10 score. Weights in brackets sum to 100. C2, C6, C7 carry the review corrections; the others keep their SCORE-stage as-fixed values (not attacked).\n'
             'Tags: torque, rpm, deflection, totals (calc); motor and driver specs (looked up: pololu.com, mi.com); masses mostly (guess) summed (calc); times, hours (guess); prices partly (looked up), rest (guess).',
             fontsize=10.5, loc='left')
fig2.savefig(ROOT + 'fig/fig2_comparison.png', dpi=110, bbox_inches='tight')
print('fig2 done')
