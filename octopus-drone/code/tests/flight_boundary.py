"""Pass-boundary map for hand3 on the full robot: robust verdict = a level passes only if all perturbation variants pass.
usage: python3 boundary.py [--jobs 2] [--variants 3] [--reuse]
Variants: H3_VAR=k lengthens the idle before take-off by 0.13 s x k (hand3_fly.py); v0 is the unperturbed day mission.
Order: low v0 for every case, then low v1/v2 for cases still passing, then mid/high (v0 then variants) for cases that
passed low robustly.  A case that fails a level stops there (fail is final).  Results: runs/bnd_<case>/<level>[_v<k>]/,
table in runs/boundary_summary.txt / .json."""
import os, sys, json, time, argparse
import numpy as np
import flight_test as FT

HERE = FT.HERE
TM = os.path.join(HERE, "hand3", "hand3_thrust_cad_measured.json")
CASES = [  # name, mass g, COM mm, scale, thrust file, note
    ("374_54.5", 374, 54.5, 1.0, None, "baseline (hub C doc)"),
    ("385_55", 385, 55.0, 1.0, None, ""),
    ("392_55", 392, 55.0, 1.0, None, "geometry-harness hand"),
    ("392_52", 392, 52.0, 1.0, None, "COM 3 mm closer"),
    ("392_55_meas", 392, 55.0, 1.0, TM, "current blade, measured knuckle drag (x1.026 / 1.020, q/T 0.0301 / 0.0266)"),
    ("392_55_hubbody", 392, 55.0, 21.53 / 20.67, TM, "hub C body under the rotor (21.53 / 24.84 N, x1.065)"),
    ("G_396.8_58.5_r41", 396.8, 58.5, 1.0, os.path.join(HERE, "hand3", "hand3_thrust_cad_hand3e_r41.json"), "hand3e final with springs (21.48 / 24.76 N), yaw-yield fix", {"H3_BO_MM": "96"}),
    ("G_400_59_r41", 400.0, 59.0, 1.0, os.path.join(HERE, "hand3", "hand3_thrust_cad_hand3e_r41.json"), "margin case, yaw-yield fix", {"H3_BO_MM": "96"}),
    ("F_391.5_57.8_r41", 391.5, 57.8, 1.0, os.path.join(HERE, "hand3", "hand3_thrust_cad_hand3e_r41.json"), "hand3e final, r 41 body thrust file (21.48 / 24.76 N), yaw-yield fix", {"H3_BO_MM": "96"}),
    ("F_395_58_r41", 395.0, 58.0, 1.0, os.path.join(HERE, "hand3", "hand3_thrust_cad_hand3e_r41.json"), "margin case, same thrust file, yaw-yield fix", {"H3_BO_MM": "96"}),
    ("E_391.5_57.8_meas", 391.5, 57.8, 1.0, os.path.join(HERE, "hand3", "hand3_thrust_cad_hand3e.json"), "hand3e final (blade 96 mm, measured drag 20.67 / 23.80 N)", {"H3_BO_MM": "96"}),
    ("E_391.5_57.8_body41", 391.5, 57.8, 21.53 / 20.67, os.path.join(HERE, "hand3", "hand3_thrust_cad_hand3e.json"), "hand3e, r 41 body (21.53 / 24.84 N)", {"H3_BO_MM": "96"}),
    ("C2_391_56.6_meas", 391, 56.6, 1.0, TM, "hub C2 (stack +4 mm, blade 96 mm), measured drag", {"H3_BO_MM": "96"}),
    ("C2_391_56.6_hubbody", 391, 56.6, 21.53 / 20.67, TM, "hub C2, hub C body thrust", {"H3_BO_MM": "96"}),
]
CRIT = ["complete", "tilt", "legs", "ceiling", "esc", "bus"]


def rdir(c, lvl, k):
    return os.path.join(HERE, "runs", "bnd_" + c[0], lvl + (f"_v{k}" if k else ""))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--jobs", type=int, default=2); ap.add_argument("--variants", type=int, default=3)
    ap.add_argument("--reuse", action="store_true"); ap.add_argument("--only", default=""); ap.add_argument("--all", action="store_true", help="run every level and variant even after a failure"); a = ap.parse_args()
    global CASES
    if a.only: CASES = [c for c in CASES if c[0] in a.only.split(",")]
    plan = FT.programs()["day"]; base = json.load(open(FT.BASE))
    # the existing baseline runs are v0 of the first case
    src = os.path.join(HERE, "runs", "hubc_374_54.5_baseline")
    for lvl in ("low", "mid", "high"):
        d = rdir(CASES[0], lvl, 0)
        if CASES[0][0] == "374_54.5" and not os.path.exists(d) and os.path.exists(src): os.makedirs(os.path.dirname(d), exist_ok=True); os.symlink(os.path.join(src, lvl), d)
    R = {}                                   # (case, lvl, k) -> analysis
    failed = set(); done = {}

    def result(c, lvl, k):
        r = FT.analyse(rdir(c, lvl, k), lvl, "day", plan, base); r["pass"] = all(r["ok"].get(x, False) for x in CRIT); return r

    def have(c, lvl, k):
        return os.path.exists(os.path.join(rdir(c, lvl, k), "h3fly_%s_day.json" % lvl))

    stages = [("low", [0])] + [("low", list(range(1, a.variants)))] + [(l, list(range(a.variants))) for l in ("mid", "high")]
    t0 = time.time()
    for lvl, ks in stages:
        todo = []
        for c in CASES:
            if not a.all:
                if c[0] in failed: continue
                if lvl != "low" and not all(R.get((c[0], "low", k), {}).get("pass") for k in range(a.variants)): continue
                if lvl == "high" and not all(R.get((c[0], "mid", k), {}).get("pass") for k in range(a.variants)): continue
            for k in ks:
                if have(c, lvl, k) or a.reuse: continue
                todo.append((c, k))
        run = []
        while todo or run:
            while todo and len(run) < a.jobs:
                c, k = todo.pop(0)
                p, lg = FT.launch(rdir(c, lvl, k), lvl, "day", c[1], c[2], c[3], os.path.join(HERE, "poses4.json"), var=k, tcad=c[4], extra=(c[6] if len(c) > 6 else None))
                run.append((c, k, p, lg))
            time.sleep(2.0)
            for it in list(run):
                if it[2].poll() is not None:
                    it[3].close(); run.remove(it); print(f"  {it[0][0]} {lvl} v{it[1]} done at {time.time() - t0:.0f} s", flush=True)
        for c in CASES:
            for k in ks:
                if have(c, lvl, k):
                    R[(c[0], lvl, k)] = r = result(c, lvl, k)
                    if not r["pass"]: failed.add(c[0])
        print(f"stage {lvl} {ks} finished at {time.time() - t0:.0f} s; failed so far: {sorted(failed)}", flush=True)
    # ---- table
    L = [f"hand3 pass boundary, day mission, documented poses; robust = all {a.variants} variants pass (idle before take-off +0.13 s x k)",
         f"{'case':16s} {'lvl':4s} {'var':3s} | {'take-off':>8s} {'north':>6s} {'east':>6s} {'hover':>6s} {'land':>6s} | {'t>=.98':>6s} {'(lift':>5s} {'+ td)':>5s} | {'tilt':>4s} {'packA':>5s} {'minV':>5s} {'ESC':>4s} | verdict"]
    S = {}
    for c in CASES:
        for lvl in ("low", "mid", "high"):
            rs = [(k, R[(c[0], lvl, k)]) for k in range(a.variants) if (c[0], lvl, k) in R]
            for k, r in rs:
                if r.get("crashed"): L.append(f"{c[0]:16s} {lvl:4s} v{k}  | crashed"); continue
                fl = [h for _, h in r["fly"]] + [None, None]
                L.append(f"{c[0]:16s} {lvl:4s} v{k}  | {FT.f2(r['takeoff']):>8s} {FT.f2(fl[0]):>6s} {FT.f2(fl[1]):>6s} {FT.f2(r['hover']):>6s} {FT.f2(r['land']):>6s} | "
                         f"{r['t_ceil']:6.2f} {r['t_ceil_liftoff']:5.2f} {r['t_ceil_touchdown']:5.2f} | {r['tilt_air']:4.1f} {r['pack_A']:5.0f} {r['v_min']:5.2f} {r['esc_over']:4.2f} | "
                         + ("pass" if r["pass"] else "FAIL: " + "; ".join(r["why"])))
            if rs:
                ok = [r for _, r in rs if not r.get("crashed")]
                rob = len(rs) == a.variants and all(r["pass"] for _, r in rs)
                spread = dict(fly_max=[min(r["fly_max"] for r in ok), max(r["fly_max"] for r in ok)] if ok else None,
                              t_ceil=[min(r["t_ceil"] for r in ok), max(r["t_ceil"] for r in ok)] if ok else None,
                              t_lift=[min(r["t_ceil_liftoff"] for r in ok), max(r["t_ceil_liftoff"] for r in ok)] if ok else None,
                              t_td=[min(r["t_ceil_touchdown"] for r in ok), max(r["t_ceil_touchdown"] for r in ok)] if ok else None)
                S.setdefault(c[0], {})[lvl] = dict(n=len(rs), robust_pass=rob, spread=spread)
                if ok:
                    L.append(f"{'':16s} {lvl:4s} {'all':3s} | fly-leg max {spread['fly_max'][0]:.2f}-{spread['fly_max'][1]:.2f}, t>=0.98 {spread['t_ceil'][0]:.2f}-{spread['t_ceil'][1]:.2f} s "
                             f"(lift-off {spread['t_lift'][0]:.2f}-{spread['t_lift'][1]:.2f}, touchdown {spread['t_td'][0]:.2f}-{spread['t_td'][1]:.2f}) -> "
                             + ("ROBUST PASS" if rob else ("FAIL" if any(not r["pass"] for _, r in rs) else f"incomplete ({len(rs)}/{a.variants})")))
    L.append("verdicts: " + "; ".join(f"{c[0]} " + "/".join(f"{l} {'P' if S.get(c[0], {}).get(l, {}).get('robust_pass') else ('F' if l in S.get(c[0], {}) else '-')}" for l in ("low", "mid", "high")) for c in CASES))
    txt = "\n".join(L); print(txt)
    open(os.path.join(HERE, "runs", "boundary_summary%s.txt" % ("_" + a.only.replace(",", "+") if a.only else "")), "w").write(txt + "\n")
    json.dump(dict(cases=[dict(name=c[0], mass_g=c[1], com_mm=c[2], scale=c[3], tcad=c[4], note=c[5], env=(c[6] if len(c) > 6 else {})) for c in CASES], summary=S,
                   runs={f"{k[0]}|{k[1]}|v{k[2]}": v for k, v in R.items()}), open(os.path.join(HERE, "runs", "boundary_summary%s.json" % ("_" + a.only.replace(",", "+") if a.only else "")), "w"), indent=1, default=str)


if __name__ == "__main__":
    main()
