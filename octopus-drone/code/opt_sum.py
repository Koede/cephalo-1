import json, sys, glob, re, numpy as np
# python3 opt_sum.py <tag> <case>: success, lock time, retries, worst twist/servo/thrust over the seeds
tag, case = sys.argv[1], sys.argv[2]
rows = []
for f in sorted(glob.glob(f"claw6_v6_{case}_{tag}_*_2clasps.json")):
    d = json.load(open(f)); ev = d["events"]; ph = d["phases"]
    lock = ev.get("lock"); tw = max((abs(v["yaw_deg"]) for k, v in ph.items() if k.startswith(("CLASP", "UNTWIST", "REEL"))), default=0)
    rows.append((f.split("_")[-2], lock, len(ev.get("retries", [])), tw, max(v["arm_force"] for v in ph.values()), max(v["T_frac"] for v in ph.values()), abs(ev.get("seated", {}).get("yaw_deg", 0))))
for r in rows:
    print(f"seed {r[0]:>2}: {'lock %5.1f s' % r[1] if r[1] else 'MISS      '}  retries {r[2]}  twist {r[3]:4.2f}°  seated {r[6]:5.3f}°  servo {100*r[4]:3.0f}%  thrust {100*r[5]:3.0f}%")
L = [r[1] for r in rows if r[1]]
print(f"{tag} {case}: {len(L)}/{len(rows)} lock, mean lock {np.mean(L) if L else 0:.2f} s, max {max(L) if L else 0:.1f} s, retries {sum(r[2] for r in rows)}, worst twist {max(r[3] for r in rows):.2f}°")
