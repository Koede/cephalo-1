"""Table of the controller-set campaign:  python3 summarize_ctl.py [set1,set2,...]   reads out/ctl/<set>/*.json and prints one row per set and case; writes out/ctl_summary.json"""
import os, sys, json, glob
PHYS = os.path.dirname(os.path.abspath(__file__))
def J(set_, name):
    p = os.path.join(PHYS, "out", "ctl", set_, name)
    return json.load(open(p)) if os.path.exists(p) else None
def row(set_):
    r = {}
    t = J(set_, "S4_takeoff_cup.json")
    if t: r["takeoff"] = dict(lifted=t["lifted"], t_lift=t["t_lift_s"], reach_s=t["z_reach_s"], tilt_lift=t["tilt_max_lift_deg"], drift3=t["drift_3s_m"], hold8_rms=(t["hover_last8"]["x_rms"], t["hover_last8"]["y_rms"]), hold8_tilt=t["hover_last8"]["tilt_max_deg"], stage=t["hover_last8"]["steer_frac_max"], torque=t["torque_peak_Nm"])
    h = J(set_, "S4_hold.json")
    if h: r["hold"] = dict(rms=(h["stats"]["x_rms"], h["stats"]["y_rms"]), tilt=h["stats"]["tilt_max_deg"], stage=h["stats"]["steer_frac_max"], torque=h["stats"]["torque_max"], ibus=h["stats"]["ibus_max"])
    i = J(set_, "S4_impulse.json")
    if i: r["tap"] = dict(tilt=i["stats"]["tilt_max_deg"], excursion=i["stats"]["xy_max"], t_back=i["t_back"], stage=i["stats"]["steer_frac_max"])
    y = J(set_, "S4_yaw.json")
    if y: r["yaw"] = dict(t_reach=y["t_reach"], tilt=y["stats"]["tilt_max_deg"], excursion=y["stats"]["xy_max"])
    for name in ("S4_draught_1.json", "S4_draught.json", "S4_draught_hi.json"):
        d = J(set_, name)
        if d:
            for u, v in d.items(): r[f"draught_{u}"] = dict(tilt=v["tilt_max_deg"], excursion=v["xy_max"], xy_end=v["xy_end"], stage=v["steer_frac_max"])
    for name in ("S4_cg.json", "S4_cg_3.json", "S4_cg_hi.json"):
        d = J(set_, name)
        if d:
            for e, v in d.items(): r[f"cg_{float(e) * 1e3:.0f}mm"] = dict(tilt=v["tilt_max_deg"], rms=(v["x_rms"], v["y_rms"]), xy_max=v["xy_max"], xy_end=v["xy_end"], stage=v["steer_frac_max"])
    l = J(set_, "S5_landing_bare.json")
    if l: r["landing"] = dict(vz=l["touchdown"]["vz"], tilt=l["touchdown"]["tilt"], blade_N=l["blade_force_peak_N"], slide=l["slide_m"], end_tilt=l["tilt_end_deg"])
    return r
if __name__ == "__main__":
    sets = sys.argv[1].split(",") if len(sys.argv) > 1 else sorted(os.listdir(os.path.join(PHYS, "out", "ctl")))
    out = {s: row(s) for s in sets}
    json.dump(out, open(os.path.join(PHYS, "out", "ctl_summary.json"), "w"), indent=1)
    cases = []
    for s in sets:
        for k in out[s]:
            if k not in cases: cases.append(k)
    for c in cases:
        print(f"-- {c}")
        for s in sets:
            v = out[s].get(c)
            print(f"   {s:10s}", "-" if v is None else ", ".join(f"{k} {tuple(round(x, 3) for x in a) if isinstance(a, tuple) else (round(a, 3) if isinstance(a, float) else a)}" for k, a in v.items()))
