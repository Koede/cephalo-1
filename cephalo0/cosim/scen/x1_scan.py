"""X1 convention scan: the numba motor model and the circuit's BLDC_EXT may define the zero of the electrical angle and its direction differently.  Replays 0.1 s at 200 rpm with electrical angle offsets of 0, 90, 180, 270 deg and
both rotation signs and reports the torque agreement of each.  python3 scen/x1_scan.py   (about 4 min, one job at a time).  The result chooses the convention used by x1_circuit.py (a convention, not a criterion)."""
import os, sys, subprocess, json
import numpy as np
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); TR = os.path.join(HERE, "traces")
inp = os.path.join(TR, "X1_record.npz"); rec = np.load(inp); R0 = rec["r0"]
s0, n = 20000, 1000; te_m = R0[s0:s0 + n, 9]; res = []
PTS = [tuple(int(v) for v in a.split(":")) for a in sys.argv[1:]] or [(g, o) for g in (1, -1) for o in (0, 90, 180, 270)]   # optional args sgn:off ... (e.g. 1:90 -1:0)
for sgn, off in PTS:
    if True:
        outp = os.path.join(TR, f"X1_scan_{sgn}_{off}.npz")
        env = dict(os.environ, X1_OFF_DEG=str(off), X1_SIGN=str(sgn))
        subprocess.run([sys.executable, "-P", os.path.join(HERE, "scen", "x1_replay.py"), inp, outp, str(s0), str(n)], env=env, capture_output=True, text=True)
        q = np.load(outp); te_c = q["te"]; k = min(len(te_c), n); sk = 300
        d = te_c[sk:k] - te_m[sk:k]; pk = float(np.max(np.abs(te_m[sk:k]))); res.append(dict(sign=sgn, off_deg=off, n=int(k), rms=float(np.sqrt(np.mean(d ** 2))), rel=float(np.sqrt(np.mean(d ** 2)) / pk), mean_c=float(np.mean(te_c[sk:k])), mean_m=float(np.mean(te_m[sk:k]))))
        print(res[-1], flush=True)
json.dump(res, open(os.path.join(TR, "X1_scan" + ("" if len(sys.argv) < 2 else "_" + "_".join(a.replace(":", "p") for a in sys.argv[1:])) + ".json"), "w"), indent=1)
