#!/usr/bin/env python3
"""The whole ravine again on random versions of it: other rubble and walls, other grip, a few percent more or less weight.
    python3 robust.py PARAMS.json OUT.json [first] [last]"""
import os
for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"): os.environ[k] = "1"
import sys, json, time, collections, multiprocessing as mp, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import course as CO, walker as W, tune
def one(a):
    par, i = a; g = np.random.default_rng(900 + i); mu, ms = round(float(g.uniform(.55, .8)), 2), round(float(g.uniform(.97, 1.05)), 3); t = time.time()
    try:
        c = CO.ravine(100 + i); P = {**tune.BASE, **par}; pl = W.Plan(CO.Terrain(c), P, x_goal=8.0, body=W.body_env(c)); r = W.Walk(c, pl, P, friction=mu, mass=ms, rec=False).run()
    except Exception as e: return dict(seed=100 + i, mu=mu, mass=ms, ok=False, why=repr(e)[:80])
    return dict(seed=100 + i, mu=mu, mass=ms, ok=bool(r["ok"]) and r["x"] > 7.8, x=r["x"], T=r["T"], replans=r["replans"], rms=max(r["rms"]), I=r["bus_A"], body=sorted(k for k in r["strike"] if k.startswith("b_")), events=dict(collections.Counter(e[1] for e in r["events"])), wall=round(time.time() - t))
if __name__ == "__main__":
    a, b = (int(x) for x in (sys.argv[3:5] or (0, 24))); par = json.load(open(sys.argv[1])); out = []
    with mp.Pool(4) as p:
        for r in p.imap(one, [(par, i) for i in range(a, b)]): out.append(r); print(r, flush=True); json.dump(out, open(sys.argv[2], "w"), indent=0)
    k = [r for r in out if r["ok"]]; print("%d of %d get through" % (len(k), len(out)), "mean %.0f s" % np.mean([r["T"] for r in k]) if k else "", "rock touches in", sum(bool(r.get("body")) for r in out))
