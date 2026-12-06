"""Measured blade incidence of the deployed Cephalo-0 arms, from the posed CAD solids (not from the intended cant).

For every blade segment of each group, in propeller mode:
  * lateral axis  = (centroid of the +y lateral face vertices - centroid of the -y lateral face vertices), normalised (the lateral faces are the planes y = +-40 of the stowed segment)
  * incidence     = elevation of the lateral axis above the horizontal, sign so that + means the leading edge of that rotor is up (A: +y edge up, B: -y edge up)
  * span axis     = difference of the centroids of successive segments (elevation = coning, azimuth = sweep from the slot meridian)
python3 rev6_incidence.py [cantA cantB]  -> prints the table, writes rev6_incidence.json
"""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import rev6_joints as J0
import rev6_features as F
C = J0.C


def measure(g):
    Pa = F.Pa_of(g); segs = J0.build_group(Pa)[0]; Ms = J0.poses("propeller", Pa); j0 = J0.EXIT_J[g] if g == "A" else J0.EXIT_J[g]
    lead = +1.0 if g == "A" else -1.0          # arm-frame side of the leading edge
    rows = []; cen = []
    for i in range(j0, Pa["n_seg"]):
        V0 = C.verts(segs[i]); V = (np.c_[V0, np.ones(len(V0))] @ Ms[i][:3].T)
        sp = V0[:, 1] > 39.9; sm = V0[:, 1] < -39.9
        if sp.sum() < 3 or sm.sum() < 3: continue
        lat = V[sp].mean(0) - V[sm].mean(0); lat /= np.linalg.norm(lat)
        pitch = math.degrees(math.asin(np.clip(lat[2] * lead, -1, 1)))
        c = V.mean(0); cen.append(c)
        rows.append(dict(seg=i, incidence_deg=pitch, lateral_axis=[round(float(x), 4) for x in lat], centroid_mm=[round(float(x), 1) for x in c]))
    cen = np.array(cen)
    for k, r in enumerate(rows):
        if k + 1 < len(rows):
            d = cen[k + 1] - cen[k]; r["span_elev_deg"] = math.degrees(math.asin(d[2] / np.linalg.norm(d))); r["span_azimuth_deg"] = math.degrees(math.atan2(d[1], d[0]))
    return rows


if __name__ == "__main__":
    a = [float(x) for x in sys.argv[1:3]] if len(sys.argv) > 2 else None
    if a: J0.configure(a[0], a[1], leg_A=-134.56)
    out = {}
    for g in "AB":
        rows = measure(g); out[g] = rows
        print(f"group {g}  cant {J0.CANT[g]:+.2f} deg  exit swing {J0.deltas('propeller', F.Pa_of(g))[J0.EXIT_J[g]]:.2f} deg")
        for r in rows:
            print("  seg %d  incidence %6.2f deg  span elevation %s  span azimuth %s" % (r["seg"], r["incidence_deg"], "%.2f" % r["span_elev_deg"] if "span_elev_deg" in r else "  -  ", "%.2f" % r["span_azimuth_deg"] if "span_azimuth_deg" in r else "  -  "))
    json.dump(out, open(os.path.join(HERE, "rev6_incidence.json"), "w"), indent=1)
