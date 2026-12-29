#!/usr/bin/env python3
"""Tune the walk: CMA-ES over gait timing, step placement, body path and gains, scored on the ravine's own sections plus other
rubble (another random seed), worn-out grip and a heavier robot, so the walk is not fitted to one lucky layout.
    python3 tune.py ITERS [START.json] [OUT.json]        python3 tune.py score PARAMS.json"""
import os
for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"): os.environ[k] = "1"
import sys, json, time, copy, numpy as np, multiprocessing as mp, functools
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import course as CO, walker as W
#        name: (low, high, log scale)
SPACE = dict(stride=(.10, .30, 0), Ts=(.30, .90, 1), Td=(.02, .30, 0), clear=(.015, .060, 0), margin=(.012, .050, 0), h=(-.045, .008, 0), wfoot=(.2, 4, 1), edge=(.2, 4, 1), shin=(.2, 4, 1), waccx=(.1, 10, 1), wz=(.1, 10, 1), wpitch=(.1, 10, 1),
             xshift=(-.03, .03, 0), kpj=(200, 520, 1), kdj=(4, 11, 1), kpst=(15, 200, 1), kdst=(.8, 6, 1), kpc=(20, 160, 1), kdc=(6, 28, 1), kpr=(300, 2000, 1), kdr=(25, 140, 1), wtau=(.01, .25, 1), fold=(0, 30, 0), ramp=(.05, .20, 0), follow=(0, 1, 0), dive=(0, .02, 0), seek=(.1, .6, 1))
BASE = dict(W.P0, stride=.18, Ts=.5, Td=.15)
#        course seed, kwargs, x0, x1, friction, mass
SUITE = [("rubble", 3, {}, .20, 2.45, .7, 1.0), ("ledges", 3, {}, 1.95, 3.35, .7, 1.0), ("hole+crawl", 3, {}, 3.0, 5.55, .7, 1.0), ("potholes+drop", 3, {}, 5.0, 7.3, .7, 1.0), ("loose", 3, {}, 6.95, 8.0, .7, 1.0),
         ("rubble B", 11, dict(rubble=.065), .33, 2.40, .55, 1.0), ("drops B", 11, {}, 5.10, 7.3, .7, 1.05), ("hole+crawl B", 11, {}, 3.27, 5.4, .6, 1.03)]
#        shorter stretches of the same kinds of ground, for the search itself; the full suite checks the winner
QUICK = [("rubble", 3, {}, .35, 1.65, .7, 1.0), ("rubble B", 11, dict(rubble=.065), .40, 1.75, .55, 1.0), ("ledges", 3, {}, 2.0, 3.1, .7, 1.0), ("crawl B", 11, {}, 4.1, 5.0, .6, 1.03), ("potholes+drop", 3, {}, 5.65, 7.2, .7, 1.0), ("loose", 7, {}, 6.95, 7.9, .7, 1.04)]


@functools.lru_cache(8)
def ground(seed, kw): c = CO.ravine(seed, **dict(kw)); return c, CO.Terrain(c), W.body_env(c)


def crop(c, x0, x1):
    """only the solids the robot can touch between x0 and x1: same physics, faster."""
    c = copy.copy(c); c.p = [p for p in c.p if p["kind"] != "wall" and (p["v"][:, 0].max() + p.get("pos", [0])[0] > x0 - .75) and (p["v"][:, 0].min() + p.get("pos", [0])[0] < x1 + .85)]; return c


def one(a):
    P, (name, seed, kw, x0, x1, mu, mass) = a[:2]; full = len(a) > 2; t = time.time()
    try:
        c, T, env = ground(seed, tuple(kw.items())); pl = W.Plan(T, P, x_goal=x1, x0=x0, body=env); r = W.Walk(crop(c, x0, x1), pl, P, friction=mu, rec=False, mass=mass).run()
    except Exception as e: return dict(name=name, J=140., ok=False, err=repr(e)[:80])
    L = x1 - x0; dn = max(r["x"] - x0, 0) / L; body = sum(v[0] * .01 + v[1] * 4 for k, v in r["strike"].items() if k.startswith("b_")); limb = sum(v[0] * .004 + v[1] * 2 for k, v in r["strike"].items() if not k.startswith("b_"))
    pk = np.array(r["peak_all"]); rm = np.array(r["rms_all"]); slip = sum(r["slip_mm"]) / 1e3 / L
    parts = dict(time=5.0 * r["T"] / L / 10, rms=8 * float(np.maximum(rm - .75, 0).sum()) + 1.5 * float(rm.max()), sat=60 * r["sat"] + 3 * float((pk > .98).sum()) / 4, ev=1.0 * sum(e[1] != "late" for e in r["events"]), smooth=4.0 * r["acc_rms"], slip=5 * slip, hit=min(body, 25) + min(limb, 12), track=.06 * r["track_mm"] + .5 * r["tilt_deg"], plan=.12 * max(pl.slack * 1e3 - 2, 0) + .15 * max(pl.vslack * 1e3 - 3, 0) + .03 * float(pl.miss.max() * 1e3))
    J = sum(parts.values()) if r["ok"] else 60 + 60 * (1 - dn)
    J = float(J) if np.isfinite(J) else 140.
    return dict(name=name, J=round(J, 2), ok=r["ok"], dn=round(dn, 2), T=r["T"], v=round((r["x"] - x0) / max(r["T"], .1), 3), parts={k: round(v, 2) for k, v in parts.items()}, wall=round(time.time() - t, 1), r=r if full else None)


def enc(P): return np.array([((np.log(P[k] / a) / np.log(b / a)) if lg else (P[k] - a) / (b - a)) for k, (a, b, lg) in SPACE.items()])
def dec(z):
    P = dict(BASE); z = np.clip(z, 0, 1)
    for v, (k, (a, b, lg)) in zip(z, SPACE.items()): P[k] = float(a * (b / a) ** v if lg else a + (b - a) * v)
    return P


def score(rs): return float(np.mean([r["J"] for r in rs]) + .25 * max(r["J"] for r in rs))


if __name__ == "__main__":
    N = int(os.environ.get("NPROC", "4"))
    with mp.Pool(N) as pool:
        if sys.argv[1] == "score":
            P = dict(BASE); P.update(json.load(open(sys.argv[2])) if len(sys.argv) > 2 and os.path.exists(sys.argv[2]) else {}); rs = pool.map(one, [(P, s, 1) for s in SUITE], chunksize=1)
            for r in rs: print({k: v for k, v in r.items() if k != "r"}, r["r"]["events"] if r.get("r") else "")
            print("score %.2f" % score(rs)); sys.exit()
        import cma
        P = dict(BASE); P.update(json.load(open(sys.argv[2])) if len(sys.argv) > 2 and os.path.exists(sys.argv[2]) else {}); out = sys.argv[3] if len(sys.argv) > 3 else "tuned.json"; z0 = np.clip(enc(P), .02, .98); lam = int(os.environ.get("LAM", "12"))
        es = cma.CMAEvolutionStrategy(z0, float(os.environ.get("SIG", "0.14")), dict(bounds=[0, 1], popsize=lam, seed=int(os.environ.get("SEED", "5")), verbose=-9)); best = (1e9, None); t0 = time.time()
        for it in range(int(sys.argv[1])):
            Z = es.ask()
            if it == 0: Z[0] = z0
            Ps = [dec(z) for z in Z]; jobs = [(p, s) for p in Ps for s in QUICK]; rs = pool.map(one, jobs, chunksize=1); n = len(QUICK); J = [score(rs[i * n:(i + 1) * n]) for i in range(len(Ps))]; es.tell(Z, J); i = int(np.argmin(J))
            if it == 0: print("start", round(J[0], 2), [r["J"] for r in rs[:n]], flush=True)
            if J[i] < best[0]: best = (J[i], Ps[i]); json.dump(Ps[i], open(os.path.join(HERE, out), "w"), indent=1)
            print(it, "best %.2f this %.2f mean %.2f" % (best[0], J[i], np.mean(J)), [r["J"] for r in rs[i * n:(i + 1) * n]], "v", [r.get("v") for r in rs[i * n:(i + 1) * n]], "%.0f s" % (time.time() - t0), flush=True)
