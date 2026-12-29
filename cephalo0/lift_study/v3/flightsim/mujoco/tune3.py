"""Retune the autopilot for the ballast variants (net spin momentum ~0 or ~2)."""
import math, sys, numpy as np
from multiprocessing import Pool
from mj_sim import Flight, run
TESTS = [('kick30', {}, 30, 25), ('gust10', {'gust': 10}, 0, 40), ('wind12', {'wind': 12}, 0, 40), ('gust5', {'gust': 5}, 0, 40)]
def job(a):
    bal, gains, tn = a
    t = next(t for t in TESTS if t[0] == tn)
    fl = Flight(ballast=(0, 0, bal)); fl.Kv, fl.Kth, fl.Kw = gains; fl.env.update(t[1])
    if t[2]:
        h = math.radians(t[2]) / 2; fl.d.qpos[3:7] = [math.cos(h), math.sin(h), 0, 0]
    log, c = run(fl, lambda x: {}, t[3], 0.25)
    pos = np.array([r[1] for r in log]); tl = [r[3] for r in log]
    rec = next((r[0] for r in log if r[0] > 0.5 and r[3] < 2.0), None)
    return a, dict(drift=round(float(np.abs(pos[:, :2]).max()), 1), maxtilt=round(max(tl), 1), rec=None if rec is None else round(rec, 1), crash=None if c is None else round(c, 1))
if __name__ == '__main__':
    bal = float(sys.argv[1])
    G = [(0.15, 0.6, 3.0), (0.10, 0.6, 3.0), (0.25, 0.6, 3.0), (0.15, 1.0, 3.0), (0.15, 1.5, 5.0), (0.10, 1.0, 5.0), (0.15, 1.0, 5.0), (0.25, 1.0, 5.0), (0.15, 1.0, 8.0), (0.10, 1.5, 8.0)]
    jobs = [(bal, g, t[0]) for g in G for t in TESTS]
    with Pool(4) as p: res = p.map(job, jobs)
    for g in G:
        print('gains Kv %.2f Kth %.1f Kw %.0f' % g)
        for a, r in res:
            if a[1] == g: print('   %-7s %s' % (a[2], r))
