"""Run only the sprinting long jump and add it to agility.json and the viewer data (agility.py's main does the same in a full run).
    python3 sprint_addon.py            -> the rated jump at the empty-pack bus (39.6 V)
    CENT_BUS=48 python3 sprint_addon.py -> the same search with the motors at a charged-pack bus voltage (key sprint48)"""
import json, os, numpy as np
import legs_motion as M
BUS = float(os.environ.get("CENT_BUS", "0")); KEY = "sprint%d" % round(BUS) if BUS else "sprint"; CK = "sprint_jump_%dV" % round(BUS) if BUS else "sprint_jump"
if BUS: M.S.BUS_V = BUS
import agility as A
cap, r, a, trials = A.sprint_jump(tries=((1.8, 0.8), (1.6, 0.9), (2.0, 0.8), (1.8, 0.9))) if BUS else A.sprint_jump(); A.brief("sprint jump", a)
print({k: (round(v, 3) if isinstance(v, float) else v) for k, v in cap.items()}); print([t for t in trials if t[5] is True or len(t) == 5])
num = lambda o: float(o) if isinstance(o, (np.floating, np.integer)) else str(o)
o = json.load(open(os.path.join(A.HERE, "agility.json"))); o["capabilities"][CK] = cap; o[KEY + "_trials"] = trials; o["results"][KEY] = a
json.dump(o, open(os.path.join(A.HERE, "agility.json"), "w"), indent=1, default=num)
p = os.path.join(A.HERE, "viewer_agility", "agility_data.js"); pre = "window.AGI = "; d = json.loads(open(p).read()[len(pre):-1])
pk = lambda f: dict(b=[round(v_, 1) for v_ in f["b"][:3]] + [round(f["b"][3], 2), round(f["b"][4], 2)],
                    l=[[round(l["q0"], 2), round(l["q1"], 2), 0, int(l["st"]), round(l["hp"], 2), round(l["yaw"], 2), round(l["abd"], 2), round(l["hr"], 2)] for l in f["l"]])
d["motions"][KEY] = dict(dt=2 * A.DT, frames=[pk(f) for f in r["frames"][::2]]); d["cap"][CK] = json.loads(json.dumps(cap, default=num))
d["results"][KEY] = json.loads(json.dumps(dict(time_s=a["time_s"], abd=a["abduction"], dist=a.get("distance")), default=num))
open(p, "w").write(pre + json.dumps(d, separators=(",", ":")) + ";")
with open(os.path.join(A.HERE, ("agility_sprint_jump_%dV.csv" % round(BUS) if BUS else "agility_sprint_jump.csv")), "w") as fc:
    fc.write(",".join(["t_s", "x_mm", "y_mm", "z_mm", "heading_deg", "speed_m_s", "mode"] + ["%s_%s" % (n, j) for n in ("FL", "FR", "HL", "HR") for j in ("swing_deg", "twist_deg", "pivot_deg", "flex_deg", "hoof_pitch_deg", "stance")]) + "\n")
    for f in r["frames"]:
        row = ["%.4f" % f["t"], "%.1f" % f["b"][0], "%.1f" % f["b"][1], "%.1f" % f["b"][2], "%.2f" % f["b"][3], "%.3f" % f["v"], f["mode"]]
        for l in f["l"]: row += ["%.2f" % l["abd"], "%.2f" % l["yaw"], "%.2f" % l["q0"], "%.2f" % l["q1"], "%.2f" % l["hp"], "%d" % l["st"]]
        fc.write(",".join(row) + "\n")
i = next(i for i, f in enumerate(r["frames"]) if f["mode"] == "flight" and f["bound"] == 1); print("flight starts at viewer frame", i // 2, "of", len(r["frames"]) // 2)
