"""Retune the autopilot for the ballast variants (net spin momentum ~0 or ~2)."""
import math, sys, numpy as np
from multiprocessing import Pool
from mj_sim import Flight, run
TESTS = [('kick30', {}, 30, 25), ('gust10', {'gust': 10}, 0, 40), ('wind12', {'wind': 12}, 0, 40), ('gust5', {'gust': 5}, 0, 40)]
def job(a):
    bal, gains, tn, trav = a
    t = next(t for t in TESTS if t[0] == tn)
    fl = Flight(ballast=(0, 0, bal), travel=trav); fl.Kv, fl.Kth, fl.Kw = gains; fl.env.update(t[1])
    if t[2]:
        h = math.radians(t[2]) / 2; fl.d.qpos[3:7] = [math.cos(h), math.sin(h), 0, 0]
    log, c = run(fl, lambda x: {}, t[3], 0.25)
    pos = np.array([r[1] for r in log]); tl = [r[3] for r in log]
    rec = next((r[0] for r in log if r[0] > 0.5 and r[3] < 2.0), None)
    return a, dict(drift=round(float(np.abs(pos[:, :2]).max()), 1), maxtilt=round(max(tl), 1), rec=None if rec is None else round(rec, 1), crash=None if c is None else round(c, 1))
if __name__ == '__main__':
    CASES = [('base H3.7, 30 mm, Kth .6', 0.0, 0.03, (0.15, 0.6, 3.0)), ('base H3.7, 30 mm, Kth 1', 0.0, 0.03, (0.15, 1.0, 3.0)), ('base H3.7, 100 mm, Kth 1', 0.0, 0.10, (0.15, 1.0, 3.0)),
             ('half ballast H2, 30 mm, Kth 1', 0.06, 0.03, (0.15, 1.0, 3.0)), ('full ballast H0, 30 mm, Kth 1', 0.13, 0.03, (0.15, 1.0, 3.0)),
             ('full ballast H0, 20 mm, Kth 1', 0.13, 0.02, (0.15, 1.0, 3.0)), ('full ballast H0, 12 mm, Kth 1', 0.13, 0.012, (0.15, 1.0, 3.0))]
    jobs = [(c[1], c[3], t[0], c[2]) for c in CASES for t in TESTS]
    with Pool(4) as p: res = p.map(job, jobs)
    for c in CASES:
        print(c[0])
        for a, r in res:
            if a[0] == c[1] and a[1] == c[3] and a[3] == c[2]: print('   %-7s %s' % (a[2], r))
