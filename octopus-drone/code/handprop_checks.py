"""Hand-prop fit and motion checks on the true solids (handprop.py).  Gap < 0 means overlap volume (mm^3)."""
import sys, json, pickle
import numpy as np
import handprop as H

SEARCH = 8.0


def bb_far(a, b, tol):
    A, Bb = a.bounding_box(), b.bounding_box()
    return any(A[i] > Bb[i + 3] + tol or Bb[i] > A[i + 3] + tol for i in range(3))


def gap(a, b):
    if bb_far(a, b, SEARCH):
        return SEARCH
    v = (a ^ b).volume()
    return -v if v > 1e-3 else a.min_gap(b, SEARCH)


def worst(pairs):
    out = {}
    for name, a, b in pairs:
        g = gap(a, b)
        if g < out.get(name, 99):
            out[name] = round(float(g), 2)
    return out


def merge(dst, src):
    for k, v in src.items():
        dst[k] = min(dst.get(k, 99), v)


ROT = lambda A: {n: m for n, m in A.items() if n.startswith(("hub", "saddle", "grip", "s", "ring", "hw_tube", "hw_guide", "hw_nut", "hw_motor")) and not n.startswith("stand")}
STA = lambda A: {n: m for n, m in A.items() if n.startswith(("fork", "stand", "hw_rod"))}
res = {}

# 1. flight spin: rotating parts against stationary parts (4-fold symmetric: 0..90 deg)
w = {}
for sp in np.arange(0, 90, 6.0):
    A = H.assemble(spin=sp)
    R, St = ROT(A), STA(A)
    pairs = []
    for rn, rm in R.items():
        grp = "blade" if rn[0] == "s" and rn[1].isdigit() else rn.rstrip("0123456789_").replace("hw_", "")
        for sn, sm in St.items():
            pairs.append((f"{grp} vs {sn.replace('hw_', '').rstrip('-10123456789')}", rm, sm))
    merge(w, worst(pairs))
res["1 flight spin, rotating vs stationary (mm)"] = dict(sorted(w.items(), key=lambda kv: kv[1])[:8])

# 2. internal fits in flight (rotor parts against each other)
A = H.assemble()
fits = [("grip eye vs hub lower", A["grip0"], A["hub_lower"]), ("grip vs hub upper", A["grip0"], A["hub_upper"]),
        ("grip vs lag tube", A["grip0"], A["hw_tube0"]), ("scale 1 vs grip", A["s0_1"], A["grip0"]), ("scale 2 vs scale 1", A["s0_2"], A["s0_1"]),
        ("scale 10 vs scale 9", A["s0_10"], A["s0_9"]), ("scale 1 vs hub", A["s0_1"], A["hub_lower"] + A["hub_upper"]),
        ("saddle vs nut", A["saddle"], A["hw_nut"]), ("saddle vs tubes", A["saddle"], A["hw_tube0"] + A["hw_tube1"]),
        ("ring vs motor bell", A["ring_A"], A["hw_motor"]), ("ring vs hub lower", A["ring_A"], A["hub_lower"]),
        ("ring vs guide pins (sliding fit)", A["ring_A"], A["hw_guide0"] + A["hw_guide1"]), ("ring A vs ring B", A["ring_A"], A["ring_B"]),
        ("fork vs ring (running gap)", A["fork_A"], A["ring_A"]), ("fork vs guide rods (sliding fit)", A["fork_A"], A["hw_rod1-1"] + A["hw_rod11"]),
        ("hub lower vs motor bell", A["hub_lower"], A["hw_motor"])]
res["2 fits in flight (mm)"] = worst(fits)

# 3. lag swing (blades straight): 0 -> hand position
w = {}
for lg in np.linspace(0, 1, 9):
    A = H.assemble(lag=lg)
    pairs = []
    for k in range(4):
        pairs += [("grip vs hub lower (stop posts)", A[f"grip{k}"], A["hub_lower"]), ("grip vs hub upper", A[f"grip{k}"], A["hub_upper"]),
                  ("grip vs saddle", A[f"grip{k}"], A["saddle"])]
        for k2 in range(k + 1, 4):
            pairs.append(("grip vs neighbour grip", A[f"grip{k}"], A[f"grip{k2}"]))
            for j in (1, 2, 3, 6, 10):
                for j2 in (1, 2, 3, 6, 10):
                    pairs.append(("blade vs neighbour blade", A[f"s{k}_{j}"], A[f"s{k2}_{j2}"]))
        for j in (1, 2):
            pairs += [("scale vs hub", A[f"s{k}_{j}"], A["hub_lower"] + A["hub_upper"]), ("scale vs saddle", A[f"s{k}_{j}"], A["saddle"]),
                      ("scale vs lag tubes", A[f"s{k}_{j}"], A[f"hw_tube{(k + 1) % 4}"] + A[f"hw_tube{(k + 3) % 4}"])]
    merge(w, worst(pairs))
res["3 lag swing 0 -> hand (mm)"] = w

# 4. curl: one finger, every knuckle 0 -> TH_MAX; neighbours in a scale chain
w = {}
for th in np.linspace(0, H.TH_MAX, 7):
    A = H.assemble(lag=1.0, curl=th)
    pairs = [("scale 1 vs grip", A["s0_1"], A["grip0"])]
    for j in range(2, H.NJ + 1):
        pairs.append(("scale vs next scale", A[f"s0_{j}"], A[f"s0_{j - 1}"]))
    for j in range(1, H.NJ + 1):
        pairs += [("curled scale vs hub", A[f"s0_{j}"], A["hub_lower"] + A["hub_upper"]), ("curled scale vs saddle", A[f"s0_{j}"], A["saddle"])]
    r = worst(pairs)
    w[f"curl {th:.0f} deg"] = r
res["4 curl sweep, one finger (mm)"] = {k: v for k, v in w.items() if k in ("curl 0 deg", "curl 18 deg", f"curl {H.TH_MAX:.0f} deg")}

# 5. pull stroke: rings and forks 0 -> travel
w = {}
for pu in np.linspace(0, H.RING["travel"], 7):
    A = H.assemble(pullA=pu, pullB=pu)
    pairs = [("ring vs motor", A["ring_A"], A["hw_motor"]), ("ring vs stand", A["ring_A"], A["stand"]), ("fork vs stand", A["fork_A"], A["stand"]),
             ("fork vs ring", A["fork_A"], A["ring_A"]), ("fork A vs fork B", A["fork_A"], A["fork_B"]), ("fork vs hub", A["fork_A"], A["hub_lower"])]
    merge(w, worst(pairs))
res["5 pull stroke 0 -> 30 mm (mm)"] = w

json.dump(res, open("handprop_checks.json", "w"), indent=1)
print(json.dumps(res, indent=1))
