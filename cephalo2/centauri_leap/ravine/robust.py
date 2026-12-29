#!/usr/bin/env python3
"""The whole ravine again on random versions of it: other rubble and walls, other grip, a few percent more or less weight.
    python3 robust.py PARAMS.json OUT.json [first] [last] [map error in mm] [push in N s]
map error: the robot plans on a height map that is wrong by that much (the rock it walks on is not). push: a sideways or fore-aft shove
of that size every 8 s, spread over 0.2 s.""" 
import os
for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"): os.environ[k] = "1"
import sys, json, time, collections, multiprocessing as mp, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import course as CO, walker as W, tune
def one(a):
    par, i, err, push = a; g = np.random.default_rng(900 + i); mu, ms = round(float(g.uniform(.55, .8)), 2), round(float(g.uniform(.97, 1.05)), 3); t = time.time()
    try:
        c = CO.ravine(100 + i); P = {**tune.BASE, **par}; T = CO.Terrain(c); T = T.misread(err * 1e-3, g) if err else T; ang = g.uniform(0, 2 * np.pi, 40); F = push / .2
        def kick(t, d): k = int(t // 8); f = F if t > 4 and t % 8 < .2 else 0.; d.xfrc_applied[1, 0] = f * np.cos(ang[k]); d.xfrc_applied[1, 1] = f * np.sin(ang[k])
        pl = W.Plan(T, P, x_goal=8.0, body=W.body_env(c)); r = W.Walk(c, pl, P, friction=mu, mass=ms, rec=False, kick=kick if push else None).run()
    except Exception as e: return dict(seed=100 + i, mu=mu, mass=ms, ok=False, why=repr(e)[:80])
    return dict(seed=100 + i, mu=mu, mass=ms, ok=bool(r["ok"]) and r["x"] > 7.8, x=r["x"], T=r["T"], replans=r["replans"], rms=max(r["rms"]), I=r["bus_A"], body=sorted(k for k in r["strike"] if k.startswith("b_")), events=dict(collections.Counter(e[1] for e in r["events"])), wall=round(time.time() - t))
if __name__ == "__main__":
    a, b, err, push = [float(x) for x in sys.argv[3:7]] + [0, 24, 0, 0][len(sys.argv) - 3:]; a, b = int(a), int(b); par = json.load(open(sys.argv[1])); out = []
    with mp.Pool(4) as p:
        for r in p.imap(one, [(par, i, err, push) for i in range(a, b)]): out.append(r); print(r, flush=True); json.dump(out, open(sys.argv[2], "w"), indent=0)
    k = [r for r in out if r["ok"]]; print("%d of %d get through" % (len(k), len(out)), "mean %.0f s" % np.mean([r["T"] for r in k]) if k else "", "rock touches in", sum(bool(r.get("body")) for r in out))
