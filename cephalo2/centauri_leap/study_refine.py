#!/usr/bin/env python3
"""Second pass of the back-joint / leg-torque study.  For each case: try every other case's best bound on it (warm start
from the best of them), re-tune 30 iterations, then re-record the winner and check how robust it is: 12 runs with every
timing/gain parameter jittered by up to +-3 % (median and worst span and air travel).  -> study/results2.json"""
import os, sys, json
os.environ["CENT_STUDY"] = "1"
import numpy as np, multiprocessing as mp
import leap
from study_back_legs import LEGKS, SPINES, OUT, summary, build

if __name__ == "__main__":
    iters = int(sys.argv[1]) if len(sys.argv) > 1 else 30
    keys = ["s%d_k%g" % (nm, k) for k in LEGKS for nm in SPINES]
    P = {k: json.load(open(os.path.join(OUT, "params_%s.json" % k))) for k in keys if os.path.exists(os.path.join(OUT, "params_%s.json" % k))}
    fn = os.path.join(OUT, "results2.json"); R = json.load(open(fn)) if os.path.exists(fn) else {}
    rng = np.random.default_rng(3)
    with mp.Pool(4) as pool:
        for key in keys:
            if key in R or key not in P: continue
            nm, k = int(key.split("_")[0][1:]), float(key.split("_k")[1]); xm = build(nm, k)
            cands = [P[c]["x"] for c in P]
            C = pool.map(leap._eval, [(np.array(x), xm) for x in cands])
            i = int(np.argmin([c[0] for c in C])); x0, c0 = cands[i], C[i][0]
            b = leap.search(iters, 11, x0, sigma=0.12, xml=xm)
            xb, cb = (b[1], b[0]) if b[0] < c0 else (x0, c0)
            res, o, sim = leap.report(xb, xm)
            span = leap.HI - leap.LO
            J = [np.clip(np.array(xb) + rng.uniform(-0.03, 0.03, len(xb)) * span, leap.LO, leap.HI) for _ in range(12)]
            Rj = pool.map(leap.Rollout_eval_full if hasattr(leap, "Rollout_eval_full") else leap._eval, [(x, xm) for x in J])
            dists = sorted(r[1] for r in Rj); costs = sorted(r[0] for r in Rj)
            s = summary(res); s.update(search_cost=round(cb, 3), warm_from=list(P)[i],
                                       jitter=dict(span_mm_median=round(1e3 * float(np.median(dists))), span_mm_worst=round(1e3 * dists[0]),
                                                   cost_median=round(float(np.median(costs)), 3), cost_worst=round(costs[-1], 3),
                                                   ok_runs=int(sum(c < 1.0 for c in costs))))
            R[key] = s
            json.dump(dict(cost=cb, x=list(map(float, xb)), params=leap.pdict(np.array(xb))), open(os.path.join(OUT, "params2_%s.json" % key), "w"), indent=1, default=float)
            json.dump(R, open(fn, "w"), indent=1, default=float)
            print("%-12s span %4d air %4d flight %3d rise %3d push %s sat %.2f cost %.3f (search %.3f) jitter ok %d/12 span med %d" % (
                key, s["span_mm"], s["air_travel_mm"], s["flight_ms"], s["rise_mm"], s["push_ms"], s["push_saturated_share"], s["cost"], cb,
                s["jitter"]["ok_runs"], s["jitter"]["span_mm_median"]), flush=True)
