"""Part-swap loop evaluator for Cephalo-2 (2026-12-03).

python3 loop.py eval <build.json> <tag>     -> runs/<tag>/summary.json (+ per-flight json/npz and monitor output)
python3 loop.py cmp <tagA> <tagB>           -> side-by-side table

Each build flies three programs in parallel (c2fly.py): liftoff at full charge, the 0.8 m 'short' hop at full charge
and the same hop at 50 % charge.  Static metrics (no sim):
  * mass (the sim's robot mass);
  * full-throttle T/W at full (25.2 V open circuit) and half charge (22.8 V), with pack sag: every hand at its LOW
    ceiling and the rotor at its ceiling, both scaled (V/22.2)^1.5, current from P = K T^1.5 (+150 W servos/avionics),
    V = Voc - R I iterated (same shape as /mnt/project-files/thrust-to-weight/cephalo2_pack_sag.py; R = pack_R/packs + bus_R);
  * hover time to 80 % of capacity from the sim's mean hover pack current (liftoff run).
"""
import os, sys, json, subprocess
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
G = 9.81
RUNS = [("liftoff", 1.0), ("liftoff", 0.5), ("short", 1.0)]   # short hop: watch only (its landing flips every build, see README)


def static(b, mass):
    """Same model as cephalo2_pack_sag.py: hand full-throttle current 54.4 A (low, hand3_thrust_cad.json) x (V/22.2)^0.5,
    rotor rotor_W_full (1400 W) + 150 W, thrust (V/22.2)^1.5."""
    import hand3_params as HP
    T_low = HP.T["low"] * b.get("hand_T_scale", 1.0); I_h = HP.TC["low"]["I_A"] * b.get("hand_I_scale", 1.0)
    R = b["pack_R"] / b["packs"] + b.get("bus_R", 0.0)
    out = {}
    for name, voc in (("full", 25.2), ("half", 22.8)):
        V = voc
        for _ in range(60):
            I = 8 * I_h * (V / 22.2) ** 0.5 + (b.get("rotor_W_full", 1400.0) + 150.0) / V
            V = voc - R * I
        s = (V / 22.2) ** 1.5
        out[f"tw_{name}"] = (8 * T_low * s + b["rotor_T"] * s) / (mass * G)
        out[f"V_{name}"] = V; out[f"I_{name}"] = I
    return out


def evaluate(build_path, tag):
    b = json.load(open(build_path))
    d = os.path.join(HERE, "runs", tag); os.makedirs(d, exist_ok=True)
    json.dump(b, open(os.path.join(d, "build.json"), "w"), indent=1)
    procs = []
    for prog, soc in RUNS:
        out = os.path.join(d, f"{prog}_{int(soc * 100)}.json")
        log = open(out[:-5] + ".log", "w")
        procs.append((prog, soc, out, subprocess.Popen([sys.executable, os.path.join(HERE, "c2fly.py"), os.path.join(d, "build.json"), prog, str(soc), out],
                                                       stdout=log, stderr=subprocess.STDOUT)))
    flights = {}
    for prog, soc, out, p in procs:
        p.wait()
        key = f"{prog}_{int(soc * 100)}"
        try:
            r = json.load(open(out)); r.pop("stats", None)
        except Exception:
            r = dict(error=True)
        mon = {}
        md = os.path.join(d, "mon_" + key)
        for f in (os.listdir(md) if os.path.isdir(md) else []):
            if f.endswith(".json"):
                w = json.load(open(os.path.join(md, f)))["worst"]
                mon = {k: round(v["ratio"], 3) for k, v in w.items()}
        r["monitor"] = mon
        r["overs"] = sorted(k for k, v in mon.items() if v > 1.0)
        r["ok"] = (not r.get("error")) and (not r.get("refused")) and r.get("z_max", 0) > 0.6 and r.get("tilt_max", 99) < 25 and p.returncode == 0
        flights[key] = r
    mass = flights["liftoff_100"].get("robot_kg")
    st = static(b, mass) if mass else {}
    lo = flights["liftoff_100"]
    hov_A = lo.get("hover_pack_A")
    st["hover_min"] = 0.8 * b["packs"] * b["pack_Ah"] / hov_A * 60 if hov_A else None
    summ = dict(tag=tag, mass=mass, **st,
                all_ok=all(f["ok"] for k, f in flights.items() if k.startswith("liftoff")),
                overs=sorted(set(o for f in flights.values() for o in f["overs"])),
                n_over=sum(len(f["overs"]) for f in flights.values()),
                tilt_air_max=max(f.get("tilt_max_air") or 0 for f in flights.values()),
                fan_ratio_air_mean=float(np.mean([f.get("fan_ratio_air_mean") or 0 for f in flights.values()])),
                min_V=min(f.get("min_V", 0) for f in flights.values()),
                worst={k: max(f["monitor"].get(k, 0) for f in flights.values()) for k in sorted({k for f in flights.values() for k in f["monitor"]})},
                flights=flights)
    json.dump(summ, open(os.path.join(d, "summary.json"), "w"), indent=1)
    return summ


def line(s):
    return (f"{s['tag']:28s} m {s['mass']:.3f} kg | T/W {s['tw_full']:.3f} / {s['tw_half']:.3f} | hover {s['hover_min'] or 0:.2f} min | "
            f"ok {s['all_ok']} | overs {s['n_over']} {s['overs']} | tilt {s['tilt_air_max']:.1f} | thrust use {s['fan_ratio_air_mean']:.3f} | minV {s['min_V']:.2f}")


if __name__ == "__main__":
    sys.path.insert(0, os.path.dirname(HERE)); os.chdir(os.path.dirname(HERE))
    if sys.argv[1] == "eval":
        s = evaluate(os.path.join(HERE, sys.argv[2]) if not os.path.isabs(sys.argv[2]) else sys.argv[2], sys.argv[3]); print(line(s))
        print({k: v for k, v in s["worst"].items() if v > 0.85})
    elif sys.argv[1] == "cmp":
        A, B = [json.load(open(os.path.join(HERE, "runs", t, "summary.json"))) for t in sys.argv[2:4]]
        print(line(A)); print(line(B))
        for k in sorted(set(A["worst"]) | set(B["worst"])):
            a, b_ = A["worst"].get(k, 0), B["worst"].get(k, 0)
            if max(a, b_) > 0.8 or abs(a - b_) > 0.05: print(f"   {k:14s} {a:.3f} -> {b_:.3f}")
