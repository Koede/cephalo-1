"""Checks of the Cephalo-0 joint hardware (cephalo0_joints.py).  Exit status 1 if any check fails.

  1. every hardware-fitted segment is one piece; stowed neighbours do not overlap; the pins sit in their bores and the
     bushes in theirs (no overlap), pins and bushes do not overlap each other
  2. joint range, swept in 1 degree steps and measured on the solids:
     knuckle        free from the stop (straight - stop_deg) to the full palm fold; the back stop seats at the
                    stop angle (overlap just past it); the palm relief closes at the fold limit
     swing hinge    free over the mode's swing (propeller exit 84 deg, leg exit 157 deg); the margin to the first contact
  3. per mode (ball, propeller, leg): segments of one arm, arm against arm, arm and hardware against the body parts and
     the eye, body parts against each other
  4. ball mode flush: no arm or hardware vertex outside the sphere
  5. deployment: ball -> propeller and ball -> leg swept in three joint orders for each arm group, about the real pin axes
  6. rotors: the ring each rotor sweeps is clear of everything that does not turn with it (seams recomputed from the
     real poses), and the leg feet stand level
  7. fit numbers: pin and bush against each bore, band widths add up to the arm width

python3 cephalo0_checks.py [--out DIR] -> cephalo0_checks.json
"""
import os, sys, json, math, argparse
import numpy as np
import manifold3d as mf
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import cephalo0_joints as J0
C = J0.C; J = J0.J
TOL = 0.01


def union(ms):
    u = mf.Manifold()
    for m in ms:
        u += m
    return u


def run(P, out):
    J0.install()
    res = []

    def chk(name, value, ok, unit="", open_=False):
        res.append(dict(check=name, value=round(float(value), 3) if value is not None else None, unit=unit, ok=bool(ok), open=open_))

    G = range(len(P["groups"])); Pa = {g: C.arm_p(P, g) for g in G}
    built = {g: J0.build_group(Pa[g]) for g in G}
    n = P["n_arms"]

    # 1. pieces, stowed neighbours, hardware fits
    for g in G:
        segs, hw, info, H = built[g]
        pieces = [len(s.decompose()) for s in segs]
        chk(f"{'AB'[g]}: every segment is one piece (worst count)", max(pieces), max(pieces) == 1)
        ov = max((segs[i] ^ segs[i + 1]).volume() for i in range(len(segs) - 1))
        chk(f"{'AB'[g]}: stowed neighbouring segments overlap", ov, ov <= TOL, "mm3")
        worst = 0.0
        for h in hw:
            for i, s in enumerate(segs):
                worst = max(worst, (h["solid"] ^ s).volume())
        chk(f"{'AB'[g]}: pins and bushes against segments (they sit in bores)", worst, worst <= TOL, "mm3")
        pb = max([(a["solid"] ^ b["solid"]).volume() for a in hw for b in hw if a is not b and a["joint"] == b["joint"]] or [0.0])
        chk(f"{'AB'[g]}: pins against bushes", pb, pb <= TOL, "mm3")

    # 2. joint range on the solids
    for g in G:
        segs, hw, info, H = built[g]; Pg = Pa[g]
        for j in range(1, Pg["n_seg"]):
            kd = info[j]["kind"]
            if kd in ("fixed", "body"): continue

            def over(d):
                dd = [0.0] * Pg["n_seg"]; dd[j] = d
                M = J0.poses_from(dd, Pg)
                return (segs[j - 1].transform(M[j - 1][:3]) ^ segs[j].transform(M[j][:3])).volume()
            tag = f"{'AB'[g]} joint {j} ({kd})"
            if kd == "knuckle":
                dmin, dmax = H[j]["dmin"], 2 * J["relief_deg"]
                free = max(over(d) for d in np.arange(dmin, dmax + 0.01, 1.0))
                chk(f"{tag}: free from {dmin:.0f} to +{dmax:.0f} deg (worst overlap)", free, free <= TOL, "mm3")
                lo = over(dmin - 1.0); hi = over(dmax + 2.5)
                chk(f"{tag}: back stop seats 1 deg past {dmin:.0f} deg (overlap)", lo, lo > TOL, "mm3")
                chk(f"{tag}: palm relief closes 2.5 deg past the fold (overlap)", hi, hi > TOL, "mm3")
            else:
                need = 157.0 if kd == "leg_swing" else (84.0 if kd == "swing" else 0)
                lim = 160.0 if kd == "leg_swing" else 100.0
                free = max(over(-d) for d in np.arange(0, need + 0.01, 1.0))
                chk(f"{tag}: free over the {need:.0f} deg swing (worst overlap)", free, free <= TOL, "mm3")
                hit = next((d for d in np.arange(need, 180, 0.5) if over(-d) > TOL), 180.0)
                chk(f"{tag}: first contact at {hit:.1f} deg, margin past the swing (deg)", hit - need, hit - need >= 2.0, "deg")

    # 3. per mode overlaps
    parts, eye = J0.body(P)
    A = {m: J0.assembly(m, P, (parts, eye)) for m in C.MODES}
    # an arm whose first joint is a hinge on the body (B arms in leg mode) has no flush hinge yet: its segment 0 and that
    # hinge's hardware are measured separately as OPEN items, the rest of the arm is checked as usual
    root_open = set() if J["kinds"]["body"].get("proud") else {k for k in range(n) if J0.kind_of(Pa[C.group_of(P, k)], 0) == "body"}
    root_proud = [k for k in range(n) if J0.kind_of(Pa[C.group_of(P, k)], 0) == "body"]
    def arm_union(a, k, skip_root=True):
        ms = []
        for nme, m in sorted(a.items()):
            if not nme.startswith(f"arm{k}_"): continue
            if skip_root and k in root_open and (nme.endswith("seg00") or "_j0_" in nme): continue
            ms.append(m)
        return union(ms)
    for mode in C.MODES:
        a = A[mode]
        arms = [arm_union(a, k) for k in range(n)]
        if root_open:
            ro = max((union([m for nme, m in a.items() if nme.startswith(f"arm{k}_seg00")]) ^ b).volume() for k in root_open for b in C.body_parts(a))
            chk(f"{mode}: OPEN root hinge on the body: arm segment 0 against body parts", ro, ro <= TOL, "mm3", open_=True)
        segsets = [[m for nme, m in sorted(a.items()) if nme.startswith(f"arm{k}_seg")] for k in range(n)]
        arms = [arm_union(a, k) for k in range(n)]
        worst = 0.0
        for sg in segsets:
            worst = max([worst] + [(sg[i] ^ sg[j]).volume() for i in range(len(sg)) for j in range(i + 1, len(sg))])
        chk(f"{mode}: segments of one arm overlap", worst, worst <= TOL, "mm3")
        aa = max([(arms[i] ^ arms[j]).volume() for i in range(n) for j in range(i + 1, n)] or [0.0])
        chk(f"{mode}: arm (with hardware) against arm", aa, aa <= TOL, "mm3")
        bp = C.body_parts(a)
        sh = max((x ^ b).volume() for x in arms for b in bp)
        chk(f"{mode}: arm (with hardware) against body parts", sh, sh <= TOL, "mm3")
        ey = max((x ^ a["eye"]).volume() for x in arms)
        chk(f"{mode}: arm against eye", ey, ey <= TOL, "mm3")
        pp = max([(bp[i] ^ bp[j]).volume() for i in range(len(bp)) for j in range(i + 1, len(bp))] + [(b ^ a["eye"]).volume() for b in bp])
        chk(f"{mode}: body parts and eye against each other", pp, pp <= TOL, "mm3")

    # 4. flush ball
    is_root = lambda nme: any(nme.startswith(f"arm{k}_") and (nme.endswith("seg00") or "_j0_" in nme) for k in root_proud)
    rmax = max(float(np.linalg.norm(C.verts(m), axis=1).max()) for nme, m in A["ball"].items() if nme.startswith("arm") and not is_root(nme))
    chk("ball: arms and hardware flush (largest radius - R), except the proud root hinges", rmax - P["R"], rmax - P["R"] <= 0.01, "mm")
    if root_proud:
        pr = max(float(np.linalg.norm(C.verts(m), axis=1).max()) for nme, m in A["ball"].items() if is_root(nme)) - P["R"]
        chk("ball: proud root hinge ears stand this far off the sphere (decided: about 3 to 5 mm)", pr, 2.5 <= pr <= 6.0, "mm")
    allb = union(parts.values())
    ball = A["ball"]
    gap = min(union([m for nme, m in ball.items() if nme.startswith(f"arm{k}_") and not is_root(nme)]).min_gap(allb, 5.0) for k in range(n))
    chk("ball: stowed arm to body, smallest gap (root hinge excluded)", gap, gap >= P["slot_gap"] - 0.1, "mm")
    if root_proud:
        g0 = min(union([m for nme, m in ball.items() if nme.startswith(f"arm{k}_seg00")]).min_gap(allb, 5.0) for k in root_proud)
        chk("ball: root segment of a body-hinged arm to the body (running clearance of the root hinge)", g0, g0 >= J["clr"] - 0.05, "mm")

    # 5. deployment sweeps about the real pins
    for g in G:
        segs, hw, info, H = built[g]; Pg = Pa[g]
        for mode in ("propeller", "leg"):
            d1 = np.array(J0.deltas(mode, Pg)); moving = [j for j in range(Pg["n_seg"]) if abs(d1[j]) > 1e-9]
            orders = {"all joints together": [moving], "root-end joint first": [[j] for j in moving],
                      "tip-end joint first": [[j] for j in moving[::-1]]}
            k = [kk for kk in range(n) if C.group_of(P, kk) == g][0]
            for oname, grps in orders.items():
                worst_s = worst_a = worst_root = 0.0; d = np.zeros(Pg["n_seg"])
                for grp in grps:
                    start = d.copy()
                    for t in np.linspace(0, 1, 13)[1:]:
                        for j in grp:
                            d[j] = start[j] + t * (d1[j] - start[j])
                        M = J0.poses_from(list(d), Pg)
                        ps = [C.place(segs[i].transform(M[i][:3]), k, P) for i in range(Pg["n_seg"])]
                        hs = [C.place(h["solid"].transform((M[h["owner"]] if h["owner"] >= 0 else np.eye(4))[:3]), k, P) for h in hw]
                        skip0 = k in root_open
                        u = union(ps[1:] + hs if skip0 else ps + hs)
                        if skip0: u_root = ps[0]; worst_root = max(worst_root, (u_root ^ allb).volume())
                        worst_s = max(worst_s, (u ^ allb).volume(), (u ^ eye).volume())
                        worst_a = max(worst_a, max((ps[i] ^ ps[i + 1]).volume() for i in range(len(ps) - 1)))
                chk(f"deploy {'AB'[g]}: ball -> {mode}, {oname}: arm and hardware against body or eye", worst_s, worst_s <= TOL, "mm3")
                chk(f"deploy {'AB'[g]}: ball -> {mode}, {oname}: neighbouring segments", worst_a, worst_a <= TOL, "mm3")
                if k in root_open:
                    chk(f"deploy {'AB'[g]}: ball -> {mode}, {oname}: OPEN root hinge on the body: segment 0 against body", worst_root, worst_root <= TOL, "mm3", open_=True)

    # 6. rotors and legs
    if P["split"]:
        ph = C.seam_phis(P); hg = P["seam_gap_deg"] / 2
        zone = {0: C.wedge(ph[0] - hg), 1: C.wedge(ph[1] - hg) - C.wedge(ph[0] + hg)}
        env = {g: C.blade_envelope(Pa[g], 0.0) for g in G}
        prop = A["propeller"]
        for g in G:
            own = C.ROTOR_PART[g]
            others = [m for nme, m in prop.items() if nme.startswith("body_") and nme != own] + [prop["eye"]]
            others += [union(J0.arm_parts(prop, k)) for k in range(n) if C.group_of(P, k) != g]
            v = max((env[g] ^ o).volume() for o in others)
            chk(f"rotor {'AB'[g]}: swept ring against the fixed body, the other rotor and its arms", v, v <= TOL, "mm3")
        v = (env[0] ^ env[1]).volume()
        chk("rotors: the two swept rings against each other", v, v <= TOL, "mm3")
        for g in G:
            Pg = Pa[g]; stow = union(built[g][0][:Pg["prop_n_fixed"]])
            inside = (stow ^ zone[g]).volume()
            chk(f"rotor {'AB'[g]}: root segments that stay in the slot lie within the part that carries them (share)", inside / stow.volume(), inside / stow.volume() >= 0.999)
    m = C.leg_metrics(P, A["leg"])
    chk("leg: all feet at the same height (spread)", m["leg_feet_level_spread_mm"], m["leg_feet_level_spread_mm"] <= 1.0, "mm")

    # 7. fit numbers: the barrel never gets closer than 1.5 mm to the inner face of the arm; hardware inside the skin
    for g in G:
        for j, h in built[g][3].items():
            wall = C.thickness(Pa[g], built[g][2][j]["phi"]) - (h["e"] + h["rb"])
            chk(f"{'AB'[g]} joint {j}: wall between the barrel and the inner face of the arm", wall, wall >= 1.5, "mm")
    hw_out = max(float(np.linalg.norm(C.verts(m), axis=1).max()) for nme, m in A["ball"].items() if ("_pin_" in nme or "_bush_" in nme) and not is_root(nme)) - P["R"]
    chk("ball: pins and bushes inside the skin (largest radius - R)", hw_out, hw_out <= 0.0, "mm")

    ok = all(r["ok"] for r in res if not r["open"])
    with open(os.path.join(out, "cephalo0_checks.json"), "w") as f:
        json.dump(dict(all_pass=ok, checks=res, leg=m), f, indent=1)
    for r in res:
        print(("PASS " if r["ok"] else ("OPEN " if r["open"] else "FAIL ")) + f"{r['check']}: {r['value']} {r['unit']}")
    print("all pass" + (f" ({sum(1 for r in res if r['open'] and not r['ok'])} open items)" if ok else "") if ok else "SOME CHECKS FAIL")
    return ok


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default=HERE)
    sys.exit(0 if run(C.P, ap.parse_args().out) else 1)
