import math, sys, json, numpy as np
from multiprocessing import Pool
from mj_sim import Flight, run

def job(a):
    name, kw, env, scr, T = a
    fl = Flight(**kw); fl.env.update(env)
    sc = {'hover': lambda t: {}, 'maneuver': lambda t: ({'fwd': 0.8} if 6 < t < 18 else ({'yaw': 0.5} if 26 < t < 32 else {}))}[scr]
    log, crash = run(fl, sc, T, 1.0)
    pos = np.array([r[1] for r in log]); tilt = max(r[3] for r in log)
    drift = float(np.hypot(*pos[-1][:2])); zmin = float(pos[:, 2].min())
    return dict(name=name, drift=round(drift, 1), maxtilt=round(tilt, 1), zmin=round(zmin, 2), crash=crash, t=round(fl.t, 1), Wh=round(fl.Wh, 1),
                umax=round(float(max(r[6].max() for r in log)), 2))

if __name__ == '__main__':
    jobs = []
    for trav in (0.03, 0.06, 0.10):
        for g in (2, 3, 4, 5):
            jobs.append((f'travel{int(trav*1000)} gust{g}', dict(travel=trav), dict(gust=g), 'hover', 60))
    jobs += [('baseline hover', {}, {}, 'hover', 60), ('wind 6', {}, dict(wind=6), 'hover', 60), ('wind 8', {}, dict(wind=8), 'hover', 60), ('wind 4 + gust 2', {}, dict(wind=4, gust=2), 'hover', 60),
             ('maneuver', {}, {}, 'maneuver', 45),
             ('mass+15 hover', dict(mass_scale=1.15), {}, 'hover', 40), ('drag+30 hover', dict(drag30=True), {}, 'hover', 40),
             ('lone=cap gust3', dict(lone=0), dict(gust=3), 'hover', 60), ('lone=lower gust3', dict(lone=1), dict(gust=3), 'hover', 60)]
    with Pool(6) as p:
        res = p.map(job, jobs)
    for r in res: print(r)
    json.dump(res, open('mj_results.json', 'w'), indent=1)
