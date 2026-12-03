#!/usr/bin/env python3
"""Clearance of the rev A leg assembly: exact solid-to-solid distances (manifold min_gap; no booleans) between every pair of
bulk parts (printed structure, motors, servos, push rod) that sit on different joint nodes, over the joint ranges.
Pairs that touch by design are listed in TOUCH.  Bounding-box intervals prune the pairs first."""
import json, itertools, numpy as np, os, sys
import hippos_legs_cad as C
HERE = os.path.dirname(os.path.abspath(__file__)); SEARCH = 25.0
TOUCH = [("plates A + B", "pivot motor"), ("joint motor", "yaw yoke"), ("yaw yoke", "abduction cradle"), ("hoof", "pastern"), ("hoof", "hoof"), ("cannon", "pastern"), ("forearm (", "fore cannon")]
BULK = lambda p: (p["group"] in ("structure", "actuators") or "push rod" in p["name"])

def touch(a, b):
    return any((x in a and y in b) or (x in b and y in a) for x, y in TOUCH)

def worst(kind, p, only=None):
    L = C.FORE if kind == "fore" else C.HIND
    T = C.fk(C.TREE[kind], p)
    items = []
    for q in L.parts:
        if BULK(q):
            m = q["solid"].transform(T[q["node"]][:3, :4]); bb = m.bounding_box()
            items.append((q["name"], q["node"], m, np.array(bb[:3]), np.array(bb[3:])))
    best = (SEARCH, None, None)
    for (na, ka, a, lo_a, hi_a), (nb, kb, b, lo_b, hi_b) in itertools.combinations(items, 2):
        if ka == kb or touch(na, nb): continue
        if only and not only(na, nb): continue
        if np.any(lo_a - hi_b > best[0]) or np.any(lo_b - hi_a > best[0]): continue        # interval prune
        g = a.min_gap(b, best[0])
        if g < best[0]: best = (g, na, nb)
    return best

if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) > 1 else "scan"
    out = {}
    for kind in ("fore", "hind"):
        st = C.STAND[kind]
        if mode == "scan":
            # leg plane: flex limit as a function of pitch
            for q0 in ((3, 30, 60) if kind == "fore" else (-7, 30, 65)):
                row = []
                for q1 in range(50, 176, 6):
                    g = worst(kind, dict(q0=q0, q1=q1))
                    row.append((q1, round(g[0], 1), (g[1] or "")[:22], (g[2] or "")[:22]))
                print(kind, "q0", q0, [(a, b) for a, b, *_ in row]); print("     first clash:", next((r for r in row if r[1] < 1.0), None), "| tightest", min(row, key=lambda r: r[1]), flush=True)
            for q0 in ((3, 30, 60) if kind == "fore" else (-7, 30, 65)):
                row = []
                for yaw in (-25, -15, -5, 5, 15, 25):
                    for abd in (-10, 10):
                        g = worst(kind, dict(q0=q0, q1=st["q1"], yaw=yaw, abd=abd))
                        row.append((yaw, abd, round(g[0], 1), (g[1] or "")[:20], (g[2] or "")[:20]))
                print(kind, "q0", q0, "yaw/abd:", [(a, b, c) for a, b, c, *_ in row]); print("     worst:", min(row, key=lambda r: r[2]), flush=True)
            if kind == "fore":
                for q1 in (60, 85, 120, 150):
                    row = [(f, round(worst(kind, dict(q0=30, q1=q1, fold=f))[0], 1)) for f in range(0, 151, 15)]
                    print("fore fold at q1", q1, row, flush=True)
