#!/usr/bin/env python3
"""How far each kind of obstacle can go before the walk fails: one obstacle on flat ground, three random layouts for each size.
A size counts as passed when all layouts end standing at the goal and nothing but legs touched rock.
    python3 limits.py PARAMS.json OUT.json [kind ...]"""
import os
for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"): os.environ[k] = "1"
import sys, json, time, multiprocessing as mp, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import course as CO, walker as W
GRID = dict(rubble=(.045, .055, .065, .075, .085, .10, .115, .13), up=(.08, .10, .12, .14, .16), down=(.10, .12, .14, .16, .18), hole=(.64, .60, .57, .55, .54, .535),
            roof=(.735, .72, .71, .70, .69), pots=(.06, .08, .10, .12), loose=(.035, .05, .065, .08))
def one(a):
    kind, v, seed, par = a; t = time.time()
    try:
        c = CO.test(kind, v, seed); T = CO.Terrain(c); P = dict(W.P0, stride=.18, Ts=.5, Td=.15); P.update(par); pl = W.Plan(T, P, x_goal=2.3 if kind != "roof" else 2.6, body=W.body_env(c)); r = W.Walk(c, pl, P, rec=False).run()
    except Exception as e: return kind, v, seed, dict(ok=False, why="no plan: " + repr(e)[:60])
    body = {k: s for k, s in r["strike"].items() if k.startswith("b_")}; sl = [round(pl.slack * 1e3, 1), round(pl.vslack * 1e3, 1), round(float(pl.miss.max()) * 1e3, 1)]
    ok = bool(r["ok"]) and r["x"] > 2.2 and not body
    return kind, v, seed, dict(ok=ok, why="" if ok else ("body touched rock " + ", ".join(sorted(body))[:60] if body and r["ok"] else "fell at x %.2f" % r["x"]), v=round(r["x"] / r["T"], 3), peak=max(r["peak"]), rms=max(r["rms"]), slack=sl, ev=sum(e[1] != "late" for e in r.get("events", [])), wall=round(time.time() - t, 1))
if __name__ == "__main__":
    par = json.load(open(sys.argv[1])) if os.path.exists(sys.argv[1]) else {}; kinds = sys.argv[3:] or list(GRID); J = [(k, v, s, par) for k in kinds for v in GRID[k] for s in (3, 7, 12)]; t = time.time()
    with mp.Pool(4) as p: R = p.map(one, J, chunksize=1)
    out = {}
    for k in kinds:
        out[k] = []
        for v in GRID[k]: q = [r[3] for r in R if r[0] == k and r[1] == v]; out[k].append(dict(size=v, passed=sum(x["ok"] for x in q), runs=q)); print(k, round(v * 1e3), "%d/3" % out[k][-1]["passed"], [x["why"] for x in q if not x["ok"]], "v", [x.get("v") for x in q], "peak", [x.get("peak") for x in q], "slack", q[0].get("slack"), flush=True)
    json.dump(out, open(sys.argv[2], "w"), indent=1); print("%.0f s" % (time.time() - t))
