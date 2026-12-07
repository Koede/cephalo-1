"""Rotor sweep with the voxel checker: blades of one rotor turned through 360 deg (6 deg steps) in the propeller pose against
the fixed body and the other rotor (body3 robot MJCF by default).  Run: XML=... python3 rev_geom_sweep.py"""
import os, sys, json, math, time
import numpy as np
src = open("/home/user/cephalo-1/cephalo0/review_mech_elec/rev_geom_voxel.py").read().split('if __name__ == "__main__":')[0]
g = {"__file__": "/home/user/cephalo-1/cephalo0/review_mech_elec/rev_geom_voxel.py", "__name__": "rgv"}
exec(compile(src, "rgv", "exec"), g)
objs, segs = g["build_objs"]()
g["pose_joints"]("propeller", 1, 1)
step = 6
res = {"A": [], "B": []}
t0 = time.time()
for grp in ("A", "B"):
    for deg in range(0, 360, step):
        rz = {"F": 0.0, "A": 0.0, "B": 0.0}
        rz[grp] = math.radians(deg)
        r = g["test_pose"](objs, segs, f"sweep{grp}{deg}", rz=rz, which=grp, sub_stride=3)
        # only count pairs of the swept blade against bodies that do not rotate with it
        for x in r:
            if x["other"].startswith(f"{grp}:") or x["other"].startswith("seg:a"):
                if x["other"].startswith(f"{grp}:"):
                    continue
            if x["hits"] > 0:
                res[grp].append(dict(deg=deg, seg=x["seg"], other=x["other"], hits=x["hits"], depth=x.get("depth_mm")))
        clr = [x for x in r if x["hits"] == 0 and "min_clear_mm" in x and not x["other"].startswith(f"{grp}:") and np.isfinite(x["min_clear_mm"])]
        if clr:
            m = min(clr, key=lambda x: x["min_clear_mm"])
            res.setdefault("minclear_" + grp, []).append((deg, m["seg"], m["other"], m["min_clear_mm"]))
    print(grp, "done", round(time.time() - t0), "s; hits", len(res[grp]), flush=True)
json.dump(res, open(os.path.join(os.path.dirname(g["__file__"]), os.environ.get("OUTJSON", "rev_geom_sweep.json")), "w"), indent=1, default=float)
for grp in ("A", "B"):
    hh = {}
    for h in res[grp]:
        k = (h["seg"], h["other"]); hh.setdefault(k, []).append((h["deg"], h["hits"], h["depth"]))
    for k, v in sorted(hh.items(), key=lambda kv: -max(x[1] for x in kv[1]))[:10]:
        print(grp, k, "angles", [x[0] for x in v][:12], "max hits", max(x[1] for x in v), "max depth", max((x[2] or 0) for x in v))
    mc = res.get("minclear_" + grp, [])
    if mc:
        print(grp, "smallest clearance", min(mc, key=lambda x: x[3]))
