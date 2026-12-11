"""Empty-hand curl range of hand3 S3 (hub v3 + D winches + S3 cam sleeve), all four fingers curling together, at each of the
four grip layouts, and one finger alone.  Same solids the full-robot viewer draws (hand3_draw_s3.py): S3 roots, pins,
lead screws and sliders, cage, discs, heel, cam sleeve, and each finger with its phalanges, pads, return bands and dowels.
Every pair of parts is intersected (manifold3d) at each curl step; pairs that already touch straight (fits) are reported at
their straight value and only an increase counts.  Writes curl_range_s3.json.   python3 curl_range_s3.py  (~3 min)
2026-12-11."""
import os, sys, json
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "hand3e"))
import hand3_design as H, hand3_cad as C, hand3_hub_v3 as V3, hand3_multidigit as MD, hand3_cam_s3 as S

STEPS = np.round(np.arange(0.0, 1.0001, 0.05), 2)
TOL = 0.05                                                    # mm3 of new overlap counted as contact


def U(L):
    out = None
    for m in L: out = m if out is None else out + m
    return out


def hub(u):
    return {"heel": C.parts()["heel"], "base disc": S.base_disc_s3(), "top disc": V3.top_disc(), "cage": V3.cage_v3(),
            "sleeve": S.sleeve().translate([0, 0, S.sleeve_dz(u)])}


def root(a):
    return U([S.root_s3(a), S.pin().rotate([0, 0, a]), MD.screw().rotate([0, 0, a]), MD.slider(0.0).rotate([0, 0, a])])


def finger(a, c):
    return U(list(V3.finger(a, tuple(f * c for f in H.FOLD_MAX)).values()))


def scan(azs, u, movers):
    """movers: indices of the fingers that curl.  Returns the first curl with new contact and what touches."""
    fixed = dict(hub(u)); fixed.update({f"root {k}": root(a) for k, a in enumerate(azs)})
    still = {f"finger {k}": finger(a, 0.0) for k, a in enumerate(azs) if k not in movers}
    base = {}
    for c in STEPS:
        mv = {f"finger {k}": finger(azs[k], c) for k in movers}
        others = dict(fixed); others.update(still)
        hits = {}
        names = list(mv)
        for i, n in enumerate(names):
            for o, m in list(others.items()) + [(x, mv[x]) for x in names[i + 1:]]:
                v = (mv[n] ^ m).volume(); key = f"{n} x {o}"
                if c == 0.0: base[key] = v
                elif v - base.get(key, 0.0) > TOL: hits[key] = round(v - base.get(key, 0.0), 2)
        if hits: return dict(first_contact_curl=float(c), clear_to=float(round(c - 0.05, 2)), hits=hits)
    return dict(first_contact_curl=None, clear_to=1.0, hits={})


if __name__ == "__main__":
    res = {"fold_max_deg": H.FOLD_MAX, "winch_reaches_curl": 1.0, "layouts": {}}
    for (name, _), u in zip(S.LAYOUTS, S.PRE_U):
        azs = [float(a) for a in S.theta_at(u)]
        r = scan(azs, u, range(4)); r["root_az"] = azs; res["layouts"][name] = r
        print(name, r, flush=True)
    cu = S.PRE_U[[l[0] for l in S.LAYOUTS].index("cross")]
    res["solo (cross, finger 0)"] = scan([float(a) for a in S.theta_at(cu)], cu, [0])
    print("solo", res["solo (cross, finger 0)"], flush=True)
    res["safe_curl_all_layouts"] = min(r["clear_to"] for r in res["layouts"].values())
    json.dump(res, open("curl_range_s3.json", "w"), indent=1)
    print("safe curl, all four fingers, every layout:", res["safe_curl_all_layouts"])
