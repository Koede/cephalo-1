#!/usr/bin/env python3
"""hand3 grasp test: one parameter set -> three bars (D20, D28, D38) x the bench loads -> PASS / FAIL against the targets.

    python3 grasp_test.py                       # the tuned configuration (PRESETS["c_tuned"], from grasp_presets.json)
    python3 grasp_test.py hubc                  # a preset by name (see PRESETS)
    python3 grasp_test.py c_tuned order=base_first hold=1.0,0.9 ext=0.01,0.004,0.006 lever=6,4,3 cap=0.7,0.7
    python3 grasp_test.py my_params.json        # a JSON file with any of the keys below
    options:  --all (also across / roll / push)   --jobs N   --json out.json   --robust (repeat with the bar 1.5 mm off
              centre, 3 deg skewed and friction 0.6; the table then shows the worst case)   --quiet

Parameter keys (grasp_bench.DEFAULTS):
    routing   "C" (base cord: lag + K1; curl cord: K2 + K3) or "C2" (base cord: lag + K1 + K3; curl cord: K2)
    lever     [K1, K2, K3] cord levers, mm          e_lag  cord offset at the lag pin, mm
    ext       [K1, K2, K3] extensor pretensions, N m       lag_spring  N m
    order     "base_first" (C2: hook first) | "curl_first" (C2: wrap first) | "together"
    cap       [base, curl] force cap while closing, fraction of the rated cord force (31.9 N per finger)
    hold      [base, curl] hold force, fraction of rated
    k         [base, curl] TPU link stiffness, N/mm        mu  friction        dy_mm, yaw_deg  bar placement error
The independent bench cases run as parallel processes (--jobs, default = CPU count)."""
import os, sys, json, time, copy
import multiprocessing as mp
import numpy as np
import grasp_bench as G

TARGETS = dict(pull=dict(D20=9.5, D28=12.0, D38=12.0), lever=dict(D28=0.25))        # N, N m: load at which the bar moves 3 mm / 5 deg
RATED = G.F_RATED                                                                  # 31.9 N per finger, each ring
TRAVEL_MAX = dict(base=18.5, curl=8.5)                                             # mm ("about")
PRESETS = dict(
    hubc=G.params(),
    c2_wrap=G.params(name="C2, curl ring first (wrap first), hub C springs", routing="C2", order="curl_first"),
    c2_hook=G.params(name="C2, base ring first (hook first), hub C springs", routing="C2", order="base_first"),
    c2_both=G.params(name="C2, both rings together, hub C springs", routing="C2", order="together"),
)
try: PRESETS.update({k: G.params(**v) for k, v in json.load(open(os.path.join(G.HERE, "grasp_presets.json"))).items()})
except FileNotFoundError: pass
MAIN = ("pull", "along", "lever", "twist")


def evaluate(p, tests=MAIN, bars=tuple(G.BARS), jobs=None, pool=None):
    """Run bars x tests for one parameter set (in parallel) -> {bar: {test: result}}."""
    work = [(p, b, t, TARGETS.get(t, {}).get(b)) for b in bars for t in tests]
    if pool is not None: res = pool.map(G.case, work)
    elif (jobs or mp.cpu_count()) > 1:
        with mp.Pool(jobs or mp.cpu_count()) as po: res = po.map(G.case, work)
    else: res = [G.case(w) for w in work]
    out = {b: {} for b in bars}
    for b, t, r in res: out[b][t] = r
    return out


def summary(p, res):
    """Numbers the targets are checked on."""
    lim = lambda b, t: (res[b][t]["limit"] if res[b][t]["limit"] is not None else float("inf"))
    rest = np.array([[np.array(res[b][t]["rest_force"]).max(0) for t in res[b]] for b in res])        # (bars, tests, 2)
    rest_mean = np.array([[np.array(res[b][t]["rest_force"]).mean(0) for t in res[b]] for b in res])
    trav = np.array([[res[b][t]["travel_mm"] for t in res[b]] for b in res])
    s = dict(pull={b: lim(b, "pull") for b in res}, lever={b: lim(b, "lever") for b in res if "lever" in res[b]},
             rest_force_max=rest.max((0, 1)).tolist(), rest_force_mean=rest_mean.max((0, 1)).tolist(), travel_need=trav.max((0, 1)).tolist(), travel_full=G.full_travel_mm(p))
    s["min_pull"] = min(s["pull"].values())
    chk = {}
    for b, v in TARGETS["pull"].items():
        if b in res: chk[f"pull-off {b} >= {v} N"] = (s["pull"][b] >= v, f"{s['pull'][b]:.1f} N ({res[b]['pull']['mode'] or 'held to 48 N'})")
    for b, v in TARGETS["lever"].items():
        if b in res and "lever" in res[b]: chk[f"lever {b} >= {v} N m"] = (s["lever"][b] >= v, f"{s['lever'][b]:.2f} N m")
    for i, nm in enumerate(("base", "curl")):
        chk[f"{nm} cord at rest <= {RATED} N per finger"] = (s["rest_force_max"][i] <= RATED, f"max {s['rest_force_max'][i]:.1f} N, ring mean {s['rest_force_mean'][i]:.1f} N")
        chk[f"{nm} ring travel <= {TRAVEL_MAX[nm]} mm"] = (s["travel_need"][i] <= TRAVEL_MAX[nm], f"needs {s['travel_need'][i]:.1f} mm in these grasps (all joints at their stops: {s['travel_full'][i]:.1f} mm)")
    s["checks"] = chk; s["ok"] = all(v[0] for v in chk.values())
    return s


def worst(results):
    """Element-wise worst case over several result sets (same bars and tests): lowest limit, highest force and travel."""
    out = copy.deepcopy(results[0])
    for r in results[1:]:
        for b in out:
            for t in out[b]:
                a, c = out[b][t], r[b][t]
                la = a["limit"] if a["limit"] is not None else float("inf"); lc = c["limit"] if c["limit"] is not None else float("inf")
                if lc < la: a["limit"], a["mode"], a["fold"] = c["limit"], c["mode"], c["fold"]
                a["rest_force"] = np.maximum(np.array(a["rest_force"]), np.array(c["rest_force"])).tolist()
                a["travel_mm"] = np.maximum(a["travel_mm"], c["travel_mm"]).tolist(); a["peak_force"] = np.maximum(a["peak_force"], c["peak_force"]).tolist()
    return out


def table(p, res, s, tests=MAIN):
    u = {t: G.TESTS[t][2] for t in tests}
    L = [f"{p.get('name', 'parameter set')}",
         f"  routing {p['routing']}   levers K1/K2/K3 {p['lever']} mm, lag offset {p['e_lag']} mm   extensors K1/K2/K3 {p['ext']} N m, lag {p['lag_spring']} N m",
         f"  pull order {p['order']}   close caps base/curl {p['cap']} x rated   hold base/curl {p['hold']} x rated ({p['hold'][0] * RATED:.1f} / {p['hold'][1] * RATED:.1f} N per finger)   friction {p['mu']}", "",
         "  bar   " + "".join(f"{G.TEST_NAMES[t] + ' (' + u[t] + ')':>32s}" for t in tests) + "    fold K1/K2/K3 (deg)   rest cord base/curl (N)"]
    for b in res:
        cells = []
        for t in tests:
            r = res[b][t]; v = r["limit"]
            cells.append(f"{(f'{v:.2f}' if u[t] == 'N m' else f'{v:.1f}') + ' [' + r['mode'] + ']' if v is not None else '> ' + str(G.TESTS[t][1] * 6):>32s}")
        r0 = res[b][tests[0]]
        L.append(f"  {b:5s} " + "".join(cells) + f"    {r0['fold'][0]:4.0f} {r0['fold'][1]:4.0f} {r0['fold'][2]:4.0f}        {np.array(r0['rest_force']).max(0)[0]:5.1f} / {np.array(r0['rest_force']).max(0)[1]:5.1f}")
    L += ["", "  [3 mm] / [5 deg] = which limit the bar reached first", ""]
    for k, (ok, txt) in s["checks"].items(): L.append(f"  {'PASS' if ok else 'FAIL'}  {k:38s} {txt}")
    L.append(f"\n  RESULT: {'PASS' if s['ok'] else 'FAIL'}   smallest pull-off over the bars {s['min_pull']:.1f} N")
    return "\n".join(L)


def parse(argv):
    p = None; opt = dict(all=False, jobs=None, json=None, robust=False, quiet=False); kv = {}
    it = iter(argv)
    for a in it:
        if a == "--all": opt["all"] = True
        elif a == "--robust": opt["robust"] = True
        elif a == "--quiet": opt["quiet"] = True
        elif a == "--jobs": opt["jobs"] = int(next(it))
        elif a == "--json": opt["json"] = next(it)
        elif "=" in a:
            k, v = a.split("=", 1)
            if k not in G.DEFAULTS: sys.exit(f"unknown parameter {k}; keys: {sorted(G.DEFAULTS)}")
            d = G.DEFAULTS[k]
            kv[k] = [float(x) for x in v.split(",")] if isinstance(d, list) else (v if isinstance(d, str) else (v.lower() in ("1", "true", "yes") if isinstance(d, bool) else float(v)))
        elif a.endswith(".json"): p = G.params(**json.load(open(a)))
        elif a in PRESETS: p = copy.deepcopy(PRESETS[a])
        else: sys.exit(f"unknown preset {a}; presets: {sorted(PRESETS)}")
    if p is None: p = copy.deepcopy(PRESETS.get("c_tuned", PRESETS["hubc"]))
    if kv: p.update(kv); p["name"] = p.get("name", "") + "  + " + " ".join(f"{k}={v}" for k, v in kv.items())
    return p, opt


ROBUST = [dict(), dict(dy_mm=1.5), dict(dy_mm=-1.5), dict(yaw_deg=3.0), dict(yaw_deg=-3.0), dict(mu=0.6)]


def main(argv):
    p, opt = parse(argv); tests = MAIN + (("across", "roll", "push") if opt["all"] else ()); t0 = time.time()
    if max(p["hold"]) > 1.0 + 1e-9 or max(p["cap"]) > 1.0 + 1e-9: print("warning: cap / hold above the rated cord force")
    with mp.Pool(opt["jobs"] or mp.cpu_count()) as pool:
        if opt["robust"]:
            sets = [evaluate(dict(p, **v), tests, pool=pool) for v in ROBUST]; res = worst(sets)
        else: res = evaluate(p, tests, pool=pool)
    s = summary(p, res)
    if not opt["quiet"]:
        if opt["robust"]: print("worst case over: nominal, bar +-1.5 mm off centre, bar skewed +-3 deg, friction 0.6\n")
        print(table(p, res, s, tests)); print(f"  ({len(res) * len(tests) * (len(ROBUST) if opt['robust'] else 1)} bench cases, {time.time() - t0:.0f} s)")
    if opt["json"]: json.dump(dict(params=p, results=res, summary=dict(s, checks={k: [bool(v[0]), v[1]] for k, v in s["checks"].items()})), open(opt["json"], "w"), indent=1, default=float)
    return 0 if s["ok"] else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
