"""check3 k3: the tensioner in its LOADED state.  A double-acting shoe with one spring: when the load flips one strand is tight (pad pushed back to 0) and the other strand carries ALL the slack, bulging by delta_single = sqrt((C/2 + S/2)^2 - (C/2)^2), 1.41x the symmetric figure.  The builder only ran the symmetric (both pads at delta) shapes.  Raw collisions here."""
import sys, os, math, json
sys.dont_write_bytecode = True; os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/check3")
from k2_cad import *
import k2_cad as K

def shoe2(c0, c1, t0, t1, dp, dm):
    e = np.asarray(c1) - np.asarray(c0); C = np.linalg.norm(e); e = e / C; M = 0.5 * (np.asarray(c0) + np.asarray(c1)); ang = math.degrees(math.atan2(e[1], e[0]))
    edge = RP - PLATE_H / 2; tm = 0.5 * (t0 + t1); parts_ = [box(-4, 4, t0, t1, -3.5, 3.5)]
    for s, delta in ((1, dp), (-1, dm)):
        yo = edge + delta; yi = yo - 2.0
        parts_.append(box(-1.5, 1.5, tm - 1.5, tm + 1.5, min(s * 3.0, s * yi), max(s * 3.0, s * yi))); parts_.append(box(-3.0, 3.0, t0, t1, min(s * yi, s * yo), max(s * yi, s * yo)))
    return union(parts_).rotate([0, -ang, 0]).translate([M[0], 0, M[1]])
def bulge2(c0, c1, t0, t1, dp, dm, rad):
    e = np.asarray(c1) - np.asarray(c0); C = np.linalg.norm(e); e = e / C; n = np.array([-e[1], e[0]]); M = 0.5 * (np.asarray(c0) + np.asarray(c1)); out = []
    for s, delta in ((1, dp), (-1, dm)):
        pts = [np.asarray(c0) + s * RP * n, M + s * (RP + delta) * n, np.asarray(c1) + s * RP * n]; out.append(mf.Manifold.batch_hull([cyl(q, t0, t1, rad) for q in pts]))
    return union(out)
def parts2(k, st1, st2):
    P = K.parts(k, tens=False); s1, s2 = LY["stage1"], LY["stage2"]; P0, E, A = k["P0"], k["E"], k["A"]; mid = 0.5 * (P0 + E)
    P["tens1"] = (union([shoe2(P0, E, *s1, *st1), cyl(mid, LY["link1"][1], s1[0], 2.5)]), "leg"); P["tens2"] = (shoe2(E, A, *s2, *st2), "leg")
    P["bulge1"] = (bulge2(P0, E, *s1, *st1, PLATE_H / 2), "leg"); P["bulge2"] = (bulge2(E, A, *s2, *st2, PLATE_H / 2), "leg"); return P
def single(C, S): h = C / 2; return math.sqrt((h + S / 2) ** 2 - h ** 2)
S_new = 0.45; S_worn = (0.45 + 0.002 * 38 * 6.35, 0.45 + 0.002 * 26 * 6.35)
D1s, D2s = single(92.0, S_new), single(53.9, S_new); D1w, D2w = single(92.0, S_worn[0]), single(53.9, S_worn[1])
print("symmetric", round(K.D1, 2), round(K.D2, 2), " single-strand new", round(D1s, 2), round(D2s, 2), " worn", round(D1w, 2), round(D2w, 2))
env = Env(); res = dict(single_new=(D1s, D2s), single_worn=(D1w, D2w), symmetric_new=(K.D1, K.D2)); NAMED = [0.0, 0.08, 0.22, 0.45, 0.65, 0.85, 1.0]
def run(lab, st1, st2):
    rows = []
    for t in NAMED:
        k = kin(t); P = parts2(k, st1, st2); T = (k["du"], k["dz"]); mov = wu(P, ("leg", "claw")); allp = wu(P, ("leg", "claw", "dome"))
        rows.append(dict(t=t, vs_dome=round(vol(mov ^ env.dome), 1), vs_own_claw=round(vol(allp ^ claw_pos(env.claw0, *T, 0)), 1), vs_other_claws=round(sum(vol(allp ^ claw_pos(env.claw0, *T, kk)) for kk in (1, 2, 3)), 1),
                         vs_other_legs=round(sum(vol(allp ^ wu(P, ("leg", "claw", "dome"), leg)) for leg in (1, 2, 3)), 1), outside=round(vol(allp - env.ball), 2) if t == 0 else None))
    res[lab] = rows; print(lab, [(r["t"], r["vs_dome"], r["vs_own_claw"], r["vs_other_claws"], r["vs_other_legs"], r["outside"]) for r in rows], flush=True)
run("sym_new", (K.D1, K.D1), (K.D2, K.D2))
for lab, a, b in (("A_plus_new", (D1s, 0.0), (D2s, 0.0)), ("A_minus_new", (0.0, D1s), (0.0, D2s)), ("A_plus_worn", (D1w, 0.0), (D2w, 0.0)), ("A_minus_worn", (0.0, D1w), (0.0, D2w))): run(lab, a, b)
json.dump(res, open("/home/user/cephalo-1/cephalo0/claws/check3/k3_results.json", "w"), indent=1)
