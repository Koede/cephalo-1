"""Key-hub fit and motion checks on the true solids (keyhub.py).  Positive = clearance (mm); negative = overlap volume (mm^3)."""
import json
import numpy as np
import keyhub as K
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


res = {}
ROTN = ("hub", "saddle", "grip", "s0", "s1", "s2", "s3", "cage", "hoop", "key_", "hw_motor", "hw_nut", "hw_tube", "hw_hpins", "hw_kscrew")
STAN = ("shoe", "stand", "hw_rod")
grp = lambda n: "blade" if n[0] == "s" and n[1].isdigit() else n.replace("hw_", "").rstrip("0123456789_-")


def rot_vs_sta(A, skip=()):
    pairs = []
    for rn, rm in A.items():
        if not rn.startswith(ROTN) or rn in skip:
            continue
        for sn, sm in A.items():
            if sn.startswith(STAN):
                pairs.append((f"{grp(rn)} vs {grp(sn)}", rm, sm))
    return worst(pairs)


# 0. parts
rep = K.export()
res["0 parts"] = {n: f"watertight {r['watertight']}, bodies {r['bodies']}, {r['vol_mm3']} mm3" for n, r in rep.items() if not n.startswith(("scale", "pad"))}

# 1. flight: everything home and locked, shoe parked, rotor turning (two-fold symmetric)
w = {}
for sp in np.arange(0, 180, 5.0):
    merge(w, rot_vs_sta(K.assemble(spin=sp)))
res["1 flight spin, rotating vs stationary"] = dict(sorted(w.items(), key=lambda kv: kv[1])[:8])

# 2. static fits, flight state (keys seated: checked 0.05 mm below the seat, where the load faces just separate)
A = K.assemble(cords=True)
keys = list(K.KEYS)
fits = [("cage vs motor bell", A["cage"], A["hw_motor"]),
        ("hoop vs cage (post sockets)", A["hoop"], A["cage"]), ("hoop vs stand", A["hoop"], A["stand"]), ("cage vs stand", A["cage"], A["stand"]),
        ("grip vs lower plate", A["grip0"], A["cage"]), ("grip vs upper plate (stop posts touch)", A["grip0"], A["hub_upper"]),
        ("grip vs lag tube", A["grip0"], A["hw_tube0"]), ("shoe vs guide rods (sliding fit)", A["shoe"], A["hw_rod1-1"] + A["hw_rod11"]),
        ("hoop pins (press fit) vs hoop + posts", A["hw_hpins"], A["hoop"] + A["cage"]), ("upper plate core vs lower plate (clamped)", A["hub_upper"], A["cage"])]
for n in keys:
    fits += [(f"key {K.kind(n)} vs motor bell", A[f"key_{n}"], A["hw_motor"]),              (f"key {K.kind(n)} vs cage flange/posts (home)", A[f"key_{n}"], A["cage"])]
    for n2 in keys:
        if n2 > n:
            fits.append(("key vs neighbour key (home)", A[f"key_{n}"], A[f"key_{n2}"]))
for k in range(4):
    others = sum((A[f"key_{n}"] for n in keys if n != f"T{k}"), H.mf.Manifold())
    fits += [("tendon vs cage", A[f"cord_t{k}"], A["cage"]), ("tendon vs other keys", A[f"cord_t{k}"], others), ("tendon vs motor bell", A[f"cord_t{k}"], A["hw_motor"])]
    sk = "SA" if k in (0, 3) else "SB"
    others = sum((A[f"key_{n}"] for n in keys if n != sk), H.mf.Manifold())
    fits += [("spread cord vs cage", A[f"cord_s{k}"], A["cage"]), ("spread cord vs other keys", A[f"cord_s{k}"], others),
             ("spread cord vs motor bell", A[f"cord_s{k}"], A["hw_motor"])]
res["2 fits, flight state"] = worst(fits)

# 3. blade swing 0 -> hand with the new plate bosses, ears and cage
w = {}
for a in (0, 1, 2):
    for b in (0, 1):
        for fa in np.linspace(0, 1, 5) if a == 2 else [0]:
            pos = dict(SA=a, SB=b)
            A = K.assemble(pos=pos)
            if a == 2:                                           # intermediate swing angles too
                A = K.assemble(pos=pos)
            pairs = []
            for k in range(4):
                pairs += [("grip vs lower plate (ears)", A[f"grip{k}"], A["cage"]), ("grip vs hub upper", A[f"grip{k}"], A["hub_upper"]),
                          ("grip vs cage", A[f"grip{k}"], A["cage"]), ("blade root scale vs lower plate", A[f"s{k}_1"], A["cage"]),
                          ("blade vs shoe (parked)", A[f"s{k}_1"] + A[f"s{k}_2"] + A[f"grip{k}"], A["shoe"])]
            merge(w, worst(pairs))
# fine sweep of the swing itself (keys ignored)
Pp = K.parts()
for k in range(4):
    for f in np.linspace(0, 1, 13):
        g = H.app(Pp["grip"], H.G_frame(k, H.LAGS[k] * f))
        s1 = H.app(Pp["scale01"] + Pp["pad01"], H.scale_frames(k, H.LAGS[k] * f, 0.0)[0])
        merge(w, worst([("grip vs lower plate (ears)", g, Pp["cage"]), ("blade root scale vs lower plate", s1, Pp["cage"]),
                        ("grip vs cage", g, Pp["cage"])]))
res["3 blade swing"] = w

# 4. key travel on its rack
w = {}
for n in ("T0", "T1", "SA", "SB"):
    kd = K.kind(n); lab = f"key {kd}{'' if kd != 'T' else n[1]}"
    others = lambda A: sum((A[f"key_{m}"] for m in keys if m != n), H.mf.Manifold())
    for i in range(K.NPOS[kd]):
        A = K.assemble(spin=-K.KEYS[n], pos={n: i}, sel=n, unlock=0.0, over=0.05, hw=True)
        merge(w, worst([(f"{lab} locked, every tooth: vs cage", A[f"key_{n}"], A["cage"]), (f"{lab} vs hoop", A[f"key_{n}"] + A[f"hw_kscrew_{n}"], A["hoop"]),
                        (f"{lab} vs motor/stand", A[f"key_{n}"] + A[f"hw_kscrew_{n}"], A["hw_motor"] + A["stand"]),
                        (f"{lab} vs other keys", A[f"key_{n}"], others(A))]))
        for u in (0.25, 0.5, 0.75):                              # meshing in / out at the over-push height
            A = K.assemble(spin=-K.KEYS[n], pos={n: i}, sel=n, unlock=u, over=K.OVER, hw=False, stand=False)
            merge(w, worst([(f"{lab} while the wrist turns (teeth passing)", A[f"key_{n}"], A["cage"])]))
    top = K.travel(n, K.NPOS[kd] - 1)
    for z in np.arange(0, top + 0.01, 0.25):                     # sliding unmeshed, continuous
        A = K.assemble(spin=-K.KEYS[n], pos={n: z / K.PITCH[kd]}, sel=n, unlock=1.0, hw=False, stand=False)
        merge(w, worst([(f"{lab} sliding unmeshed: vs cage", A[f"key_{n}"], A["cage"]), (f"{lab} sliding unmeshed: vs other keys", A[f"key_{n}"], others(A))]))
res["4 key travel"] = dict(sorted(w.items()))

# 5. shoe on each key (top and bottom of travel, meshed and unmeshed): shoe against everything else
w = {}
for n in keys:
    kd = K.kind(n)
    for i in (0, K.NPOS[kd] - 1):
        for u in (0.0, 1.0):
            A = K.assemble(spin=-K.KEYS[n], pos={n: i}, sel=n, unlock=u, over=K.OVER if u else 0.0, shoe_on=True)
            pairs = [("shoe notch vs fin (side fit)", A["shoe"], A[f"key_{n}"])]
            for rn, rm in A.items():
                if rn.startswith(ROTN) and rn != f"key_{n}":
                    pairs.append((f"shoe vs {grp(rn)}", A["shoe"], rm))
            pairs.append(("shoe vs stand", A["shoe"], A["stand"]))
            merge(w, worst(pairs))
res["5 shoe engaged"] = dict(sorted(w.items(), key=lambda kv: kv[1])[:10])

# 6. poses: wrist turning with keys latched down (rotating vs stationary), and the posed solids against each other
for name, pos in K.POSES.items():
    if name == "flight":
        continue
    w = {}
    for sp in np.arange(0, 360, 7.5):
        merge(w, rot_vs_sta(K.assemble(spin=sp, pos=pos)))
    A = K.assemble(pos=pos)
    pairs = []
    fing = lambda k: sum((A[f"s{k}_{j}"] for j in range(1, K.NJ + 1)), H.mf.Manifold())
    F = [fing(k) for k in range(4)]
    for k in range(4):
        pairs += [("finger vs hub / saddle / nut", F[k], A["cage"] + A["hub_upper"] + A["saddle"] + A["hw_nut"]),
                  ("finger vs cage / keys / shoe", F[k], A["cage"] + A["shoe"] + sum((A[f"key_{n}"] for n in keys), H.mf.Manifold())),
                  ("grip vs lower plate", A[f"grip{k}"], A["cage"])]
        for k2 in range(k + 1, 4):
            pairs.append(("finger vs finger", F[k] + A[f"grip{k}"], F[k2] + A[f"grip{k2}"]))
    ww = worst(pairs)
    res[f"6 pose '{name}' {pos}"] = dict(wrist_turn_rotating_vs_stationary=dict(sorted(w.items(), key=lambda kv: kv[1])[:4]), solids=ww,
                                         curl_deg={f"finger{k}": [round(float(x), 1) for x in K.free_curl(K.travel(f'T{k}', pos.get(f'T{k}', 0)))] for k in range(4) if pos.get(f"T{k}", 0)})

res["7 planned key moves"] = {f"{a} -> {b}": K.plan(K.POSES[a], K.POSES[b]) for a, b in (("flight", "hand"), ("flight", "peace"), ("peace", "point"), ("point", "flight"))}
json.dump(res, open("keyhub_checks.json", "w"), indent=1, default=str)
for k, v in res.items():
    print("\n" + k)
    if isinstance(v, dict):
        for a, b in v.items():
            print(f"   {a}: {b}")
