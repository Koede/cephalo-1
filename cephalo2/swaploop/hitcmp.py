"""hitcmp.py: per-hit peak loads (monitor ratios) in a 0.5 s window after each impact, for runs/hits/<tag>.json."""
import json, glob, sys, numpy as np
CH = ["gear", "servo", "tip_Nm", "slip", "joint_F", "link_MPa"]
rows = {}
for tag in [l.strip() for l in open("runs/hits/list.txt")]:
    r = json.load(open(f"runs/hits/{tag}.json")); d = np.load(glob.glob(f"runs/hits/mon_{tag}/*.npz")[0]); t = d["t"]
    out = dict(kg=r["robot_kg"], tilt_air=r["tilt_max_air"], tilt=r["tilt_max"])
    for k, th, arm, kind in r["hits"]:
        w = (t > th - 0.02) & (t < th + 0.5)
        for c in CH: out[f"{kind}_{c}"] = float(d[c][w].max())
    # body tilt right after the hits (from the flight log)
    f = np.load(f"runs/hits/{tag}.npz"); ft = f["t"]; h0 = r["hits"][0][1]
    out["tilt_hits"] = float(f["tilt"][(ft > h0) & (ft < r["hits"][-1][1] + 1.0)].max())
    rows[tag] = out
json.dump(rows, open("runs/hits/hitcmp.json", "w"), indent=1)
print(f"{'build':30s} {'kg':>6s} {'tilt@hits':>9s} | side: gear servo tip slip | radial: gear servo tip slip | flight tilt")
for tag, o in rows.items():
    print(f"{tag:30s} {o['kg']:6.2f} {o['tilt_hits']:9.1f} | {o['side_gear']:.2f} {o['side_servo']:.2f} {o['side_tip_Nm']:.2f} {o['side_slip']:.2f} | "
          f"{o['radial_gear']:.2f} {o['radial_servo']:.2f} {o['radial_tip_Nm']:.2f} {o['radial_slip']:.2f} | {o['tilt']:.1f}")
