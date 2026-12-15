#!/usr/bin/env python3
"""Design study (2026-12-15): how much back-joint torque and how much stronger leg motors a long, smooth bound needs.

Each case is the rev D leap model with (a) the body split at a powered pitch joint between the leg pairs ("back joint",
peak torque SPINE_NM, 0 = rigid body as built) and (b) every leg motor LEGK times stronger at the same speed, its mass
growing in step (65 N m/kg).  The bound is re-tuned for every case (CMA-ES from the rev C leap) with every motor held to
80 % of its peak torque and 85 % of its no-load speed, so a result never leans on the last of a motor.  Load, current,
tendon, stop and contact monitors run on every rollout, as in leap.py.
    CENT_STUDY=1 python3 study_back_legs.py [iters]   -> study/results.json, study/params_*.json
Only the leap model changes; the leg and body CAD are untouched."""
import os, sys, json, subprocess, time
os.environ["CENT_STUDY"] = "1"
import numpy as np
import leap

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.join(HERE, "study")
LEGKS = [1.0, 1.5, 2.0, 3.0]; SPINES = [0, 60, 120, 240]
X0 = leap.pad(json.load(open(os.path.join(HERE, "best_params_revC.json")))["x"])


def build(nm, k):
    xm = "study_s%d_k%g.xml" % (nm, k)
    env = dict(os.environ, CENT_SPINE_NM=str(nm), CENT_LEGK=str(k), CENT_XML=xm)
    subprocess.run([sys.executable, "build_model.py"], cwd=HERE, env=env, check=True, capture_output=True)
    return xm


def summary(res):
    j = res["joints"]
    return dict(legk=res["legk"], spine_nm=res["spine_nm"], m_total_kg=res["m_total_kg"],
                span_mm=round(res["leap_length_m"] * 1e3), air_travel_mm=round(res["air_travel_m"] * 1e3),
                flight_ms=round(res["flight_time_s"] * 1e3), rise_mm=round(res["com_rise_m"] * 1e3),
                ext_err_deg=res["extension"]["err_min_deg"], push_ms={k: (None if v is None else round(v * 1e3)) for k, v in res["push_s"].items()},
                push_saturated_share=res["push_saturated_share"], speed_frac_max=res["speed_frac_max"],
                peak_Nm={k: v["peak_Nm"] for k, v in j.items()}, peak_frac={k: v["peak_frac"] for k, v in j.items()},
                spine_range_deg=j.get("spine_q", {}).get("range_used_deg"),
                fore_landing_bw=res["landing_force_peak_bw"]["fore"], hind_landing_bw=res["landing_force_peak_bw"]["hind"],
                bus_A_peak=res["bus_A_peak"], tendon_SF=res["tendon_SF"], stop_load_Nm=max(v["stop_load_Nm"] for v in j.values()),
                pitch_range_deg=res["pitch_range_deg"], body_floor_contact=res["body_floor_contact"], leg_leg_min_mm=res["leg_leg_min_mm"],
                final=res["final"], cost=res["cost"])


if __name__ == "__main__":
    iters = int(sys.argv[1]) if len(sys.argv) > 1 else 40
    os.makedirs(OUT, exist_ok=True); fn = os.path.join(OUT, "results.json")
    R = json.load(open(fn)) if os.path.exists(fn) else {}
    for k in LEGKS:
        for nm in SPINES:
            key = "s%d_k%g" % (nm, k)
            if key in R: continue
            xm = build(nm, k); t0 = time.time()
            b = leap.search(iters, 7, X0, sigma=0.2, xml=xm)
            res, o, sim = leap.report(b[1], xm)
            json.dump(dict(x=b[1], cost=b[0], params=leap.pdict(np.array(b[1]))), open(os.path.join(OUT, "params_%s.json" % key), "w"), indent=1, default=float)
            R[key] = summary(res); R[key]["search_s"] = round(time.time() - t0)
            json.dump(R, open(fn, "w"), indent=1, default=float)
            r = R[key]
            print("%-12s span %4d air %4d flight %3d rise %3d push %s sat %.2f cost %.3f" % (key, r["span_mm"], r["air_travel_mm"], r["flight_ms"], r["rise_mm"], r["push_ms"], r["push_saturated_share"], r["cost"]), flush=True)
