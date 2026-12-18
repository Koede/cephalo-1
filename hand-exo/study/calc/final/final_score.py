"""Final-stage corrected scores and sensitivity (calc).
Leaders C2, C6, C7 are corrected for the accepted review findings (study section 8).
C1, C3, C4, C5, C8 keep their as-fixed SCORE-stage values (not refined, not attacked).
All per-criterion inputs are tagged in hand-exo-options-study.md."""
W = dict(K1=22, K2=20, K3=18, K4=15, K5=12, K6=8, K7=5)

def k1(T, rpm_ok=True, defl_pen=0):
    if T <= 0.05: s = 3*T/0.05
    elif T <= 0.10: s = 3 + (T-0.05)/0.05*2
    elif T <= 0.20: s = 5 + (T-0.10)/0.10*3
    else: s = min(10, 8 + (T-0.20)/0.10*2)
    s -= 0 if rpm_ok else 2
    return max(0, s - defl_pen)

def k5(ded, h): return max(0, 10 - ded - max(0, int((h-20)//20)))

def k7(usd):
    pts = [(40,10),(80,7),(150,4),(300,0)]
    if usd <= 40: return 10
    for (a,sa),(b,sb) in zip(pts, pts[1:]):
        if usd <= b: return sa + (usd-a)/(b-a)*(sb-sa)
    return 0

def mf(g):  # finger mass sub-score
    pts=[(15,10),(30,7),(50,4),(80,0)]
    if g<=15: return 10
    for (a,sa),(b,sb) in zip(pts,pts[1:]):
        if g<=b: return sa+(g-a)/(b-a)*(sb-sa)
    return 0
def mt(g):
    pts=[(80,10),(150,7),(250,4),(400,0)]
    if g<=80: return 10
    for (a,sa),(b,sb) in zip(pts,pts[1:]):
        if g<=b: return sa+(g-a)/(b-a)*(sb-sa)
    return 0
def don(s):
    pts=[(10,10),(30,6),(60,2),(120,0)]
    if s<=10: return 10
    for (a,sa),(b,sb) in zip(pts,pts[1:]):
        if s<=b: return sa+(s-a)/(b-a)*(sb-sa)
    return 0

# ---- corrected leaders (base = accepted fixes applied) ----
# C2: gearbox cap 1.1 A -> 0.157 N.m (Pololu 20 kg.mm limit), yaw -> defl > 1 mm (-2)
C2_K4 = (mf(57.3+3) + mt(129+10) + 10 + (don(23)-4))/4
C2 = dict(K1=k1(0.157,True,2), K2=10, K3=10.0, K4=C2_K4, K5=k5(4,80), K6=9.0, K7=k7(185))
# C6: same motor cap; yaw from bit offset -> -2 kept until a palm strut is proven; check 4 inherent
C6 = dict(K1=k1(0.157,True,2), K2=8.75, K3=8.33, K4=8.30, K5=k5(3,94), K6=9.0, K7=k7(205))
# C7 docked (finger-aimed) mode, light 0.05 N.m, +-4 mm wobble; fixes for checks 4/8, wrist, cell, pins
C7_K4 = 7.69 - 0.25   # palmar extend cable blocks mug grip (1 more task)
C7d = dict(K1=k1(0.05,True,2), K2=10, K3=9.17, K4=C7_K4, K5=k5(5,70), K6=9.0, K7=k7(179))
C7h = dict(C7d, K1=8.0, K3=10*8/12)   # drawn and held: changes the goal
rough = {
 'C1': dict(K1=0.0, K2=10, K3=5.83, K4=6.76, K5=5, K6=9.00, K7=4.60),
 'C3': dict(K1=5.68,K2=10, K3=9.17, K4=3.73, K5=0, K6=8.33, K7=0.08),
 'C4': dict(K1=6.00,K2=10, K3=8.33, K4=7.37, K5=0, K6=8.33, K7=2.48),
 'C5': dict(K1=6.00,K2=10, K3=8.33, K4=6.01, K5=0, K6=9.00, K7=1.23),
 'C8': dict(K1=4.80,K2=10, K3=5.83, K4=6.92, K5=4, K6=9.00, K7=6.49),
}
hours = dict(C1=(4,50),C2=(4,80),C3=(7,191),C4=(6,100),C5=(6,158),C6=(3,94),C7=(5,70),C8=(5,59))
base = dict(rough); base.update(C2=C2, C6=C6, C7=C7d)

def total(s, w=W): return sum(w[k]*s[k] for k in w)/sum(w.values())*10
def rew(k, f):
    w = dict(W); w[k] = W[k]*f
    rest = 100 - w[k]; o = sum(W[j] for j in W if j != k)
    for j in W:
        if j != k: w[j] = W[j]*rest/o
    return w

print('Per-criterion (calc):')
for n in sorted(base):
    s = base[n]; print(n, {k: round(v,2) for k,v in s.items()}, 'TOTAL', round(total(s),1))
print('C7 drawn (goal-changing variant):', {k: round(v,2) for k,v in C7h.items()}, 'TOTAL', round(total(C7h),1))

def variant(fn):
    b = {n: dict(s) for n,s in base.items()}; fn(b); return b
cases = {}
cases['Base'] = (base, W)
cases['K1 x1.3'] = (base, rew('K1',1.3))
cases['K1 x0.7'] = (base, rew('K1',0.7))
cases['K3 x1.3'] = (base, rew('K3',1.3))
cases['K2 x1.3'] = (base, rew('K2',1.3))
def gear(b):
    for n in ('C2','C6'): b[n]['K1'] = k1(0.196,True,2)
cases['Pololu run at 0.196 N.m (spare modules)'] = (variant(gear), W)
def yaw(b):
    for n in ('C2','C6'): b[n]['K1'] += 1
cases['Yaw fix proven (-1 not -2) C2, C6'] = (variant(yaw), W)
def pulp(b):
    for n in ('C2','C6'): b[n]['K1'] = max(0, b[n]['K1']-2)
cases['Fingertip push area 100 mm2 (C2, C6 -2)'] = (variant(pulp), W)
def push(b):
    for n in ('C1','C4','C7'): b[n]['K1'] = max(0, b[n]['K1']-2)
cases['Push-path gate (C1, C4, C7 docked -2)'] = (variant(push), W)
def tis07(b):
    b['C8']['K1'] += 1; b['C5']['K1'] += 1
cases['Tissue x0.7'] = (variant(tis07), W)
def tis13(b): b['C3']['K1'] -= 1
cases['Tissue x1.3'] = (variant(tis13), W)
for f in (0.7, 1.3):
    def hh(b, f=f):
        for n,(d,h) in hours.items(): b[n]['K5'] = k5(d, 20+(h-20)*f) if h>20 else b[n]['K5']
    cases[f'Build hours x{f}'] = (variant(hh), W)

top3 = {n:0 for n in base}
lead = []
print('\nSensitivity (calc):')
for name,(b,w) in cases.items():
    r = sorted(((total(s,w),n) for n,s in b.items()), reverse=True)
    for _,n in r[:3]: top3[n] += 1
    lead.append(r[0][0]-r[1][0])
    print(f'{name:45s}', '  '.join(f'{n} {t:.1f}' for t,n in r[:5]))
print('\nTop-3 counts over', len(cases), 'cases:', top3)
print('Lead of 1st over 2nd: min %.1f max %.1f' % (min(lead), max(lead)))
print('C7 drawn would score %.1f (goal-changing, not ranked)' % total(C7h))
