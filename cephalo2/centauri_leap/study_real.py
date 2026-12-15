#!/usr/bin/env python3
"""Study, last step: the bound on real off-the-shelf motors picked from the torque targets (study/results2.json).
  fore shoulder q0: RobStride 04 direct (was RobStride 03)       fore flex q1: RobStride 04 on the 46:22 belt (unchanged)
  hind hip q0:      RobStride 03 direct (was RobStride 06)       hind flex q1: RobStride 06 with a 1.5:1 reduction (was direct)
  back joint:       RobStride 04 direct, 120 N m, 990 deg/s no-load at 39.6 V
Same study rules (80 % torque, 85 % speed).  -> study/real.json, study/params_real.json"""
import os, sys, json, subprocess
os.environ.update(CENT_STUDY="1", CENT_SPINE_WFREE="990", CENT_INFO="study_real_info.json")
HERE = os.path.dirname(os.path.abspath(__file__))
ACT = "fore.q0=RobStride 04:1;hind.q0=RobStride 03:1;hind.q1=RobStride 06:1.5"
xm = "study_real.xml"
if __name__ == "__main__":     # build first: sim_core reads the motor table (CENT_INFO) when leap is imported
    subprocess.run([sys.executable, "build_model.py"], cwd=HERE, check=True, capture_output=True,
                   env=dict(os.environ, CENT_SPINE_NM="120", CENT_LEGK="1", CENT_XML=xm, CENT_ACT=ACT))
import numpy as np, multiprocessing as mp
import leap
from study_back_legs import OUT, summary
if __name__ == "__main__":
    P = [json.load(open(os.path.join(OUT, f)))["x"] for f in sorted(os.listdir(OUT)) if f.startswith("params2_")]
    with mp.Pool(4) as pool: C = pool.map(leap._eval, [(np.array(x), xm) for x in P])
    i = int(np.argmin([c[0] for c in C])); x0, c0 = P[i], C[i][0]
    b = leap.search(int(sys.argv[1]) if len(sys.argv) > 1 else 50, 5, x0, sigma=0.15, xml=xm)
    xb, cb = (b[1], b[0]) if b[0] < c0 else (x0, c0)
    res, o, sim = leap.report(xb, xm)
    rng = np.random.default_rng(3); span = leap.HI - leap.LO
    J = [np.clip(np.array(xb) + rng.uniform(-0.03, 0.03, len(xb)) * span, leap.LO, leap.HI) for _ in range(12)]
    with mp.Pool(4) as pool: Rj = pool.map(leap._eval, [(x, xm) for x in J])
    d = sorted(r[1] for r in Rj); c = sorted(r[0] for r in Rj)
    s = summary(res); s.update(act=ACT, search_cost=round(cb, 3), joints=res["joints"],
                               jitter=dict(span_mm_median=round(1e3 * float(np.median(d))), span_mm_worst=round(1e3 * d[0]), ok_runs=int(sum(v < 1.0 for v in c))))
    json.dump(s, open(os.path.join(OUT, "real.json"), "w"), indent=1, default=float)
    json.dump(dict(cost=cb, x=list(map(float, xb)), params=leap.pdict(np.array(xb))), open(os.path.join(OUT, "params_real.json"), "w"), indent=1, default=float)
    print(json.dumps({k: v for k, v in s.items() if k != "joints"}, default=float))
