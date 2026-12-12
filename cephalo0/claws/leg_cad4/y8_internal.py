"""leg_cad4 y8: internal clearance of ALL leg parts (links, chains, sprockets, key, pin, stud, cage, tensioner shoes, lock housings and brackets) over 21 poses.
nominal (mg = 0): any overlap outside the DESIGNED pairs; grown (mg = 0.25 on every part, i.e. a 0.5 mm separation test): overlaps point at clearances under 0.5 mm.  [CAD]"""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad4")
from y0_lib import *
geo = dict(GEO_NEW, a_c=FINAL["a_c"]); ly = layers(FINAL["WC"], FINAL["tc"]); LOCK = dict(which=("shoulder", "elbow"))
tens = dict(s1=(3.22, 3.22), s2=(2.47, 2.47))
def pairs(sol, thr):
    W = {n: m for n, (m, g) in sol.items()}; names = list(W); out = {}
    bb = {n: W[n].bounding_box() for n in names}
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if (a, b) in DESIGNED or (b, a) in DESIGNED: continue
            ba, bb_ = bb[a], bb[b]
            if any(ba[j] > bb_[j + 3] or bb_[j] > ba[j + 3] for j in range(3)): continue
            v = vol(W[a] ^ W[b])
            if v > thr: out[f"{a} x {b}"] = round(v, 2)
    return out
rows = []
for t in np.linspace(0, 1, 21):
    k = kin(t, geo, DP_NEW)
    nom = pairs(build4(k, DP_NEW, geo, ly, tens, 0.0, LOCK), 0.05); grn = pairs(build4(k, DP_NEW, geo, ly, tens, 0.25, LOCK), 0.05)
    rows.append(dict(t=float(t), nominal=nom, grown_0p5=grn)); print(round(t, 2), "nominal", nom, "| grown", len(grn), flush=True)
agg = {}
for r in rows:
    for kk, v in r["grown_0p5"].items(): agg[kk] = max(agg.get(kk, 0), v)
save4("y8_internal", dict(rows=rows, grown_max_by_pair=agg, nominal_any=sorted({kk for r in rows for kk in r["nominal"]})))
print("grown max by pair:", agg)
