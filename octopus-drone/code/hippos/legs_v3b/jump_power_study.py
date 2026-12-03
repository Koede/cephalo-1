import sys, json, numpy as np
sys.path[:0] = ["/home/claude/octodrone/centaur/legs_v3", "/home/claude/octodrone", "/home/claude/octodrone/centaur"]
cfg = json.loads(sys.argv[1])
import legs_motion as M
S = M.S
if "bus" in cfg: S.BUS_V = cfg["bus"]
if "knee" in cfg: M.ACTS["knee"]["front"] = cfg["knee"][0]; M.ACTS["ratio"]["front"] = cfg["knee"][1]
import agility as A
if "knee" in cfg: A.SPD["fore"]["q1"] = A.W_FREE(cfg["knee"][0]) / cfg["knee"][1]
if "q1max" in cfg: A.V.RANGE["fore"]["q1"] = (50, cfg["q1max"]); A.V.RANGE["hind"]["q1"] = (50, max(146, cfg["q1max"]))
rule = cfg.get("rule", 1.5); best = None; rows = []
for vx in cfg.get("vxs", (1.6, 1.8, 2.0, 2.2)):
    for k in (0.8, 0.9, 1.0):
        sq = A.sprint_seq(1.3, vx, k * A.VZ); r = A.run(A.Path([("line", 3.24), ("line", 4.5)]), vcap=1.3, leaps=[(3.24, sq, True)]); a = A.analyze(r, dist=False)
        sm = a["speed_margin_min"]; km = min(sm, key=sm.get); npl = min(sum(l["st"] for l in f["l"]) for f in r["frames"] if f["mode"] == "push" and f["bound"] == 0)
        pl = A.leap_plan(sq, 1.3, True)[0][1]; L = vx * pl["tf"] * 1e3
        good = a["ik_fail"] == 0 and not a["limit_violations"] and sm[km] >= rule and npl >= 2
        rows.append((vx, k, round(L), good, sm[km], km, a["limit_violations"], a["ik_fail"]))
        if good and (best is None or L > best[0]): best = (L, vx, k, sm[km], km, pl["tf"], A.MASS * (A.A_NET + A.G) * k * A.VZ)
ev = M.evaluate()
print(json.dumps(dict(cfg=cfg, VZ=A.VZ, stroke=A.STROKE, A_NET=A.A_NET, spd_fq1=A.SPD["fore"]["q1"], best=best, bus_A=(best[6] / 0.8 / S.BUS_V if best else None), rows=[r_ for r_ in rows if r_[3]],
                      jump_mm=ev["jump_mm"], worst=str(ev["worst"])[:300], fails=str(ev["fails"])[:500], stand=str(ev["stand_joint_Nm"])[:200]), default=float))
