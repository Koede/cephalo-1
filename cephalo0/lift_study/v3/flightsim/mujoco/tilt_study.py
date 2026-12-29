"""Does cancelling the rotors' net spin momentum (tip ballast on the upper band) fix upset recovery?"""
import math, sys, numpy as np
from multiprocessing import Pool
from mj_sim import Flight, run
CONF = {'base H3.7': dict(), 'ballast .06 H2': dict(ballast=(0,0,0.06)), 'ballast .13 H0': dict(ballast=(0,0,0.13)), 'ballast .2 H-2': dict(ballast=(0,0,0.20)),
        'ballast .13 H0 60mm': dict(ballast=(0,0,0.13), travel=0.06)}
TESTS = [('hover', {}, 0, 30), ('kick 10', {}, 10, 30), ('kick 20', {}, 20, 30), ('kick 30', {}, 30, 30), ('kick 45', {}, 45, 30),
         ('gust 5', {'gust': 5}, 0, 40), ('gust 7', {'gust': 7}, 0, 40), ('gust 10', {'gust': 10}, 0, 40), ('wind 12', {'wind': 12}, 0, 40),
         ('drag+30 gust 5', {'gust': 5}, 0, 40, {'drag30': True}), ('drag+30 kick 20', {}, 20, 40, {'drag30': True}),
         ('mass+15 hover', {}, 0, 20, {'mass_scale': 1.15}), ('mass+8 kick 10', {}, 10, 30, {'mass_scale': 1.08})]
def job(a):
    cn, tn = a
    kw = dict(CONF[cn]); t = next(t for t in TESTS if t[0] == tn); name, env, kick, T = t[:4]; kw.update(t[4] if len(t) > 4 else {})
    fl = Flight(**kw); fl.env.update(env)
    if kick:
        h = math.radians(kick) / 2; fl.d.qpos[3:7] = [math.cos(h), math.sin(h), 0, 0]
    log, c = run(fl, lambda t: {}, T, 0.25)
    pos = np.array([r[1] for r in log]); tl = [r[3] for r in log]
    rec = next((r[0] for r in log if r[0] > 0.5 and r[3] < 2.0), None)
    return cn, tn, dict(drift=round(float(np.abs(pos[:, :2]).max()), 1), maxtilt=round(max(tl), 1), rec=None if rec is None else round(rec, 1), crash=None if c is None else round(c, 1))
if __name__ == '__main__':
    cs = sys.argv[1:] or list(CONF)
    jobs = [(c, t[0]) for c in cs for t in TESTS]
    with Pool(4) as p:
        res = p.map(job, jobs)
    for c in cs:
        print('==', c)
        for cn, tn, r in res:
            if cn == c: print('  %-9s %s' % (tn, r))
