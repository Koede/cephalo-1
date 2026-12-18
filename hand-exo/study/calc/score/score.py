"""SCORE stage: re-score C1-C8 on one common rule set (seed.md section 3) from the rough calc figures,
with consistency corrections, as-specified and as-fixed variants, and sensitivity runs.
All raw inputs below come from calc/C*/out.txt (tags there); corrections are marked CORR."""
import math

W = dict(K1=22, K2=20, K3=18, K4=15, K5=12, K6=8, K7=5)

def lin(x, pts):
    pts = sorted(pts)
    if x <= pts[0][0]: return pts[0][1]
    if x >= pts[-1][0]: return pts[-1][1]
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        if x0 <= x <= x1: return y0 + (y1 - y0) * (x - x0) / (x1 - x0)

def k1(T, rpm, defl, push_fail=False, push_gate=False):
    s = lin(T, [(0.0, 0), (0.05, 3), (0.10, 5), (0.20, 8), (0.30, 10)])
    if rpm < 100: s -= 2
    if rpm > 300: s -= 1
    if defl > 1.0: s -= 2
    elif defl >= 0.5: s -= 1
    if push_gate and push_fail: s -= 2
    return max(0.0, s)

def k4(mf, mt, pc, tdd, blocked):
    a = lin(mf, [(15, 10), (30, 7), (50, 4), (80, 0)])
    b = lin(mt, [(80, 10), (150, 7), (250, 4), (400, 0)])
    c = lin(pc, [(4, 10), (8, 7), (16, 3), (34, 0)])
    d = max(0.0, lin(tdd, [(10, 10), (30, 6), (60, 2), (120, 0)]) - blocked)
    return (a + b + c + d) / 4, (a, b, c, d)

def k5(ded, hours):
    return max(0, 10 - ded - max(0, math.floor((hours - 20) / 20)))

def k6(swap, seat, types):
    a = lin(swap, [(2, 10), (5, 7), (15, 3), (30, 0)])
    return (a + seat + min(10, 2 * types)) / 3

def k7(usd):
    return lin(usd, [(40, 10), (80, 7), (150, 4), (300, 0)])

# raw figures per concept. defl split: (total, tissue_roll_term) so tissue compliance can be scaled.
# push_fail = the 30 N push path exceeds its skin limit (8 kPa >5 s, 16 kPa <=5 s, 200 kPa fingertip cap)
C = {
 'C1': dict(T=0.05, rpm=0, defl=(0.87, 0.79), K2=7, K3=7, mf=46.4, mt=82.5, pc=6.9, tdd=16, blk=4,
            ded=4, h=50, swap=3, seat=10, types=4, usd=136, push_fail=True),   # ring back pad 20 kPa
 'C2': dict(T=0.234, rpm=74, defl=(1.07, 0.40), K2=7, K3=11, mf=46.1, mt=118, pc=5.0, tdd=20, blk=4,
            ded=5, h=87, swap=4, seat=10, types=4, usd=187, push_fail=False),
 'C3': dict(T=0.234, rpm=74, defl=(0.87, 0.20), K2=6, K3=11, mf=55.8, mt=272.5, pc=7.7, tdd=37, blk=4,
            ded=7, h=191, swap=5, seat=10, types=4, usd=297, push_fail=False),
 'C4': dict(T=0.20, rpm=153, defl=(2.54, 0.35), K2=6, K3=10, mf=4.5, mt=170.5, pc=5.0, tdd=30, blk=2,
            ded=5, h=100, swap=5, seat=10, types=4, usd=204, push_fail=True),   # bracer 14 kPa for 7.8 s
 'C5': dict(T=0.20, rpm=171, defl=(1.05, 0.38), K2=7, K3=10, mf=51.2, mt=205.7, pc=5.0, tdd=18, blk=2,
            ded=6, h=158, swap=3, seat=10, types=4, usd=251, push_fail=False),
 'C6': dict(T=0.234, rpm=74, defl=(0.92, 0.30), K2=5, K3=9, mf=0.0, mt=122, pc=5.0, tdd=15, blk=2,
            ded=4, h=88, swap=3, seat=10, types=4, usd=189, push_fail=True),    # web loops 31/19 kPa
 'C7': dict(T=0.20, rpm=170, defl=(0.05, 0.0), K2=5, K3=8, mf=13.1, mt=154.5, pc=4.7, tdd=19, blk=3,
            ded=5, h=66, swap=1, seat=5, types=4, usd=132, push_fail=False),   # drawn (held) mode
 'C8': dict(T=0.24, rpm=0, defl=(1.17, 0.40), K2=7, K3=7, mf=46.9, mt=80.2, pc=5.0, tdd=20, blk=4,
            ded=5, h=59, swap=3, seat=10, types=4, usd=92, push_fail=False),
}
# uniform cheap fixes (as-fixed variant): cell to wrist pod (+6 g, +3 s, +$3), TPU-edged/damped snap,
# lace ILIMIT + outward-only flaps, C4 mechanical fist retract (+5 g, +1 bench test, +$3),
# C6 bumper+stop (check 4 stays failed: inherent), C7 forearm holster (+5 g, +3 s, +$2, aim point lost).
FIX = {
 'C1': dict(K2=8, mf=47.0, mt=83.1),
 'C2': dict(K2=8, mt=124, tdd=23, usd=190),
 'C3': dict(K2=8),
 'C4': dict(K2=8, mt=175.5, ded=6, usd=207),
 'C5': dict(K2=8, mt=212, tdd=21, usd=254),
 'C6': dict(K2=7, mt=128, tdd=18, usd=192),
 'C7': dict(K2=8, K3=7, mt=159.5, tdd=22, usd=134),
 'C8': dict(K2=8, mt=81.2),
}

def score(c, tissue=1.0, hours=1.0, push_gate=False, c7_k1=None):
    d_tot, d_roll = c['defl']
    defl = d_tot + d_roll * (tissue - 1)
    s = {}
    s['K1'] = k1(c['T'], c['rpm'], defl, c['push_fail'], push_gate)
    if c7_k1 is not None: s['K1'] = c7_k1
    s['K2'] = 10 * c['K2'] / 8
    s['K3'] = 10 * c['K3'] / 12
    s['K4'], sub = k4(c['mf'], c['mt'], c['pc'], c['tdd'], c['blk'])
    s['K5'] = k5(c['ded'], c['h'] * hours)
    s['K6'] = k6(c['swap'], c['seat'], c['types'])
    s['K7'] = k7(c['usd'])
    return s, sub, defl

def total(s, w=W):
    return sum(w[k] * s[k] for k in w) / 10

def wscale(key, f):
    w = dict(W); w[key] = W[key] * f
    rest = (100 - w[key]) / (100 - W[key])
    for k in W:
        if k != key: w[k] = W[k] * rest
    return w

out = []
P = lambda *a: out.append(' '.join(str(x) for x in a))
spec = {k: dict(v) for k, v in C.items()}
fixd = {k: {**v, **FIX[k]} for k, v in C.items()}

for label, D in (('AS SPECIFIED', spec), ('AS FIXED (uniform cheap fixes)', fixd)):
    P(f"\n== {label} ==")
    P("id   K1    K2    K3    K4    K5    K6    K7   TOTAL   | K4 subs (mf, mt, pc, don-blk) | defl")
    for k, c in D.items():
        s, sub, defl = score(c)
        P(f"{k}  " + "  ".join(f"{s[x]:4.2f}" for x in W) + f"  {total(s):5.1f}   | " +
          ", ".join(f"{v:.2f}" for v in sub) + f" | {defl:.2f}")

P("\n== SENSITIVITY (as-fixed) ==")
cases = {
 'base': dict(),
 'K1 w x1.3 (28.6, others renormalised)': dict(w=wscale('K1', 1.3)),
 'K1 w x0.7 (15.4, others renormalised)': dict(w=wscale('K1', 0.7)),
 'tissue compliance x0.7': dict(tissue=0.7),
 'tissue compliance x1.3': dict(tissue=1.3),
 'build hours x0.7': dict(hours=0.7),
 'build hours x1.3': dict(hours=1.3),
 'push-path gate (-2 K1 if push over skin limit)': dict(push_gate=True),
 'K3 w x1.3 (23.4)': dict(w=wscale('K3', 1.3)),
 'C7 K1 scored finger-aimed only (docked 5.0)': dict(c7=5.0),
}
tops = {}
for name, a in cases.items():
    w = a.get('w', W)
    res = {}
    for k, c in fixd.items():
        s, _, _ = score(c, tissue=a.get('tissue', 1.0), hours=a.get('hours', 1.0),
                        push_gate=a.get('push_gate', False),
                        c7_k1=a.get('c7') if k == 'C7' else None)
        res[k] = total(s, w)
    rank = sorted(res, key=res.get, reverse=True)
    tops[name] = rank[:3]
    P(f"{name:48s} " + "  ".join(f"{k} {res[k]:.1f}" for k in rank))
P("\ntop-3 frequency over all cases:")
from collections import Counter
cnt = Counter(x for t in tops.values() for x in t)
P(", ".join(f"{k}:{v}/{len(cases)}" for k, v in cnt.most_common()))
print("\n".join(out))
open(__file__.replace('score.py', 'out.txt'), 'w').write("\n".join(out) + "\n")
