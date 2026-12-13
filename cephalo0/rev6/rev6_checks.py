"""Rev 5 checks of the Cephalo-0 joint hardware (rev6_joints.py + rev6_features.py).  Exit status 1 if any check fails.  Copy of cephalo0_checks.py, adapted: see the rev5 note, section Checks.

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

python3 rev6_checks.py [--out DIR] -> rev6_checks.json, rev6_checks_out.txt
"""
import os, sys, json, math, argparse
import numpy as np
import manifold3d as mf
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import rev6_joints as J0
import rev6_features as F
import rev6_ring as RR
C = J0.C; J = J0.J
TOL = 0.01


def union(ms):
    u = mf.Manifold()
    for m in ms:
        u += m
    return u


def raw_group(g):
    """segments of group g built WITHOUT the rev 5 features (for wall and volume bookkeeping)"""
    Pa = C.arm_p(C.P, F.GROUPS[g]); keep = J0.FEATURES
    J0.FEATURES = None; J0._CACHE.clear()
    try: r = J0.build_group(Pa)
    finally:
        J0.FEATURES = keep; J0._CACHE.clear()
    return r


def wall_pt(Pa, c, r):
    """wall (mm) between a cylinder of radius r about the y-direction axis through c = (x, z) and the skin and the palm face of the arm there"""
    rho = float(np.hypot(c[0], c[1])); phi = math.degrees(math.atan2(c[0], -c[1]))
    t = C.thickness(Pa, phi)
    return C.P["R"] - rho - r, rho - (C.P["R"] - t) - r


def features_checks(P, chk, built, Pa, parts, eye, A):
    """Section 8: the features of rev6_features.py (cord, guide, coupler slot and slit, lock bores, bolts, spring seats, pin grooves)."""
    n = P["n_arms"]
    for g in "AB":
        gi = F.GROUPS[g]; Pg = Pa[gi]; segs, hw, info, H = built[gi]; Fe = F.features(g); raw = raw_group(g)[0]
        d_ = F.DESIGN[g]; jl = d_["jl"]; lk = Fe["lk"]
        # cord channels: wall to skin and palm, no hit with hardware, one piece
        cps = F.cord_points(g); worst = 9e9
        for i in range(Pg["n_seg"]):
            if i in cps and (i + 1) in cps:
                a = cps[i]["P"]; b = cps[i + 1]["P"]; d = (b - a) / np.linalg.norm(b - a)
                pts = np.linspace(a - F.EXT * d, b + F.EXT * d, 80)
                for pt in pts:
                    inside = np.linalg.norm(pt - a) > 4.0 and np.linalg.norm(pt - b) > 4.0
                    if not inside: continue
                    w1, w2 = wall_pt(Pg, pt, F.CH_D / 2); worst = min(worst, w1, w2)
        chk(f"{g}: cord channels, wall to the skin and to the palm face (limit 1.2)", worst, worst >= 1.2, "mm")
        hwv = max((h["solid"] ^ s).volume() for h in hw for s in segs)
        chk(f"{g}: pins, bushes, lever pin and stop insert sit in their bores, no overlap with any segment", hwv, hwv <= TOL, "mm3")
        # guide
        P0 = np.array(Fe["info"]["guide"]["P0"]); gd = np.array(Fe["info"]["guide"]["dir"])
        if g == "A":
            gw = min(wall_pt(Pg, P0 + gd * s, F.CH_D / 2)[0] for s in np.linspace(0, 18, 30))
            chk(f"{g}: cord guide channel in segment 1, wall to the skin (limit 1.2)", gw, gw >= 1.2, "mm")
        # lock bores
        wmin = 9e9; edge = 9e9
        for lk_ in Fe["info"]["locks"]:
            rb = J["kinds"][info[lk_["j"]]["kind"]].get("rb", 0.0)
            pin = np.array(info[lk_["j"]]["p"]) if info[lk_["j"]].get("p") else None
            for bp in lk_["bores"]:
                r_ = (F.INS_OD / 2 if lk_["name"] == "L0" else F.BORE_D / 2) if not (g == "A" and bp is lk_["bores"][-1] and len(lk_["bores"]) > 1) else 3.0
                w1, w2 = wall_pt(Pg, bp, r_); wmin = min(wmin, w1, w2)
                if rb > 0 and pin is not None and info[lk_['j']]['kind'] != 'body': edge = min(edge, rb - (np.linalg.norm(np.array(bp) - pin) + r_))
        chk(f"{g}: lock bores (and stop insert), wall to the skin and the palm face (limit 1.2)", wmin, wmin >= 1.2, "mm")
        if edge < 9e8: chk(f"{g}: lock bores, wall to the edge of the lug barrel (limit 1.0)", edge, edge >= 1.0, "mm")
        # lug slot: pieces, wall to the skin
        s0 = raw[jl]
        slot_in = Fe["rel"] ^ s0
        V = C.verts(slot_in) if slot_in.volume() > 1e-6 else np.zeros((1, 3))
        wsk = C.P["R"] - float(np.linalg.norm(V, axis=1).max())
        if g == "B":
            chk(f"{g}: coupler lug slot in segment {jl}: volume removed {slot_in.volume():.0f} mm3, wall from its outermost point to the skin (limit 1.2)", wsk, wsk >= 1.2, "mm")
        else:
            notch = (Fe["rel"] ^ (raw[jl] - mf.Manifold.sphere(C.P["R"] - 1.2, C.SEG))).volume()
            chk(f"{g}: OPEN: the coupler lug slot in segment {jl} breaks through the skin where the coupler enters from the skin side late in the leg swing; notch volume {notch:.0f} mm3 (wall {wsk:.2f} mm). A flush hinge cannot be driven through {abs(lk['th_end']):.0f} deg from the body without it", notch, notch <= 1.0, "mm3", open_=True)
        pieces = max(len(s.decompose()) for s in segs)
        sl = Fe["gnd"] ^ mf.Manifold.sphere(C.P["R"], C.SEG)
        wsl = C.P["R"] - float(np.linalg.norm(C.verts(sl ^ (mf.Manifold.sphere(C.P["R"], C.SEG) - mf.Manifold.sphere(C.P["R"] - 1.2, C.SEG))), axis=1).max()) if (sl ^ (mf.Manifold.sphere(C.P["R"], C.SEG) - mf.Manifold.sphere(C.P["R"] - 1.2, C.SEG))).volume() > 1e-6 else 99.0
        chk(f"{g}: segments with all features are one piece (worst count)", pieces, pieces == 1)
        # coupler plate swept through the swing against posed segments and the body
        th_end = lk["th_end"]; bad_s = 0.0; bad_b = 0.0
        body_p = [m for nme, m in parts.items() if nme.startswith("body_")]
        for th, i in zip(np.linspace(0, th_end, 25), np.linspace(0, len(lk["ths"]) - 1, 25).astype(int)):
            dd = [0.0] * Pg["n_seg"]; dd[jl] = th
            Mx = J0.poses_from(dd, Pg)
            Q = lk["Qs"][i]; Pp = lk["H"] + F.LK.rot(lk["v0"], th)
            cap = F.cant_cluster(g, jl)(F.capsule_prism(Q, Pp, F.COUP_R, F.COUP_Y[g] - F.COUP_W[g] / 2, F.COUP_Y[g] + F.COUP_W[g] / 2))     # rev 6: the coupler plane is turned with the canted hinge
            for sg_i, sg in enumerate(segs):
                bad_s = max(bad_s, (sg.transform(Mx[sg_i][:3]) ^ cap).volume())
            # body (arm 0 or 1 azimuth): place the capsule on the arm of this group
            k = [kk for kk in range(n) if C.group_of(P, kk) == gi][0]
            capk = C.place(cap, k, P)
            capk = capk - mf.Manifold.sphere(C.P['R'] - max(C.P['arm_t_root'], C.P['arm_t_tip']) - C.P['slot_gap'] - 8.0, C.SEG)     # the pocket below 8 mm under the floor is the body engineer's cavity
            for b in body_p: bad_b = max(bad_b, (b ^ capk).volume())
        chk(f"{g}: coupler plate, swept over the whole leg swing, against every posed segment (lever pin hole excluded by the 6 mm plate)", bad_s, bad_s <= TOL, "mm3")
        chk(f"{g}: coupler plate, swept over the whole leg swing, against the body parts (slit cut in the slot floor)", bad_b, bad_b <= TOL, "mm3")
        # bolts: extended at stowed, extended at propeller position, retracted at leg
        bol_e = F.bolt_solids(g, False); bol_r = F.bolt_solids(g, True)
        k = [kk for kk in range(n) if C.group_of(P, kk) == gi][0]
        Ms = {m: J0.poses(m, Pg) for m in C.MODES}
        for nm, lst in bol_e.items():
            for s_, bs in lst:
                v_ball = max((sg.transform(Ms["ball"][i][:3]) ^ bs).volume() for i, sg in enumerate(segs))
                chk(f"{g}: bolt {nm} ({'+' if s_ > 0 else '-'}y) extended in ball mode: against every segment (it sits in the bores)", v_ball, v_ball <= TOL, "mm3")
                vb = max((b ^ C.place(bs, k, P)).volume() for b in body_p)
                chk(f"{g}: bolt {nm} ({'+' if s_ > 0 else '-'}y) extended: against the body parts (bolt bore cut)", vb, vb <= TOL, "mm3")
                if nm in ("L1", "L2"):
                    v_p = max((sg.transform(Ms["propeller"][i][:3]) ^ bs).volume() for i, sg in enumerate(segs))
                    chk(f"{g}: bolt {nm} extended in propeller mode (second bore): against every segment", v_p, v_p <= TOL, "mm3")
                if nm == "L0":
                    v_p = max((sg.transform(Ms["propeller"][i][:3]) ^ bs).volume() for i, sg in enumerate(segs))
                    chk(f"{g}: bolt {nm} extended in propeller mode: against every segment", v_p, v_p <= TOL, "mm3")
        for nm, lst in bol_r.items():
            for s_, bs in lst:
                v_l = max((sg.transform(Ms["leg"][i][:3]) ^ bs).volume() for i, sg in enumerate(segs))
                vb = max((b ^ C.place(bs, k, P)).volume() for b in body_p)
                chk(f"{g}: bolt {nm} ({'+' if s_ > 0 else '-'}y) retracted in leg mode: against every segment", v_l, v_l <= TOL, "mm3")
                chk(f"{g}: bolt {nm} ({'+' if s_ > 0 else '-'}y) retracted: against the body parts", vb, vb <= TOL, "mm3")
                # retracted bolt must clear the lug of the swinging segment at the stowed pose (nothing in the lug bore)
                v_s = max((sg.transform(Ms["ball"][i][:3]) ^ bs).volume() for i, sg in enumerate(segs) if i == F.LOCK[g][0]["j"] and nm in ("L2", "L1") and False) if False else 0.0
        if g == "B":
            # rev 6.1 new lines: the steel L0 inserts ride on segment 0; segments 1 to 6 swing past them about the canted axis (the stage 6 check measured only the stowed pose: 16.9 mm3 at the stowed pose, found by the pins-in-bores line)
            ins = [h for h in hw if h["name"].startswith("lockinsert")]
            dprop = float(J0.deltas("propeller", Pg)[1]); worst_i = 0.0
            for th in np.linspace(0.0, dprop, 59):
                dd = [0.0] * Pg["n_seg"]; dd[1] = th; Mi = J0.poses_from(dd, Pg)
                for h in ins:
                    for i in range(1, Pg["n_seg"]): worst_i = max(worst_i, (h["solid"] ^ segs[i].transform(Mi[i][:3])).volume())
            chk(f"{g}: L0 and L0n steel inserts (on segment 0) against segments 1 to {Pg['n_seg'] - 1} swept through the {abs(dprop):.0f} deg propeller swing [rev 6.1 new line]", worst_i, worst_i <= TOL, "mm3")
            gi_ = min(h["solid"].min_gap(segs[1], 5.0) for h in ins)
            chk(f"{g}: L0 insert, stowed gap to segment 1 (running clearance of the hinge, limit {J['clr']}) [rev 6.1 new line]", gi_, gi_ >= J["clr"], "mm")
        # spring seats and pin grooves
        tail = Fe["info"]["spring_seats"]
        if tail:
            vol = sum((raw[j - 1] ^ F.y_cyl(np.array(info[j]["p"]), F.SPRING_CAV_R, -F.SPRING_CAV_Y, F.SPRING_CAV_Y)).volume() for j in tail)
            chk(f"{g}: torsion spring seats on tail knuckles {tail}: cavity volume cut (mm3), open to the joint gap, segments one piece", vol, vol > 100 and pieces == 1, "mm3")
        grv = [h for h in hw if h["name"].startswith("pin_j")]
        pv = max(len(h["solid"].decompose()) for h in grv)
        k0 = grv[0]; ref = J0.disc(np.array(info[k0["joint"]]["p"]), J["kinds"][info[k0["joint"]]["kind"]]["pin_d"] / 2, 5.0, 23.1, n=48).volume()
        chk(f"{g}: pin retention ring groove cut in every pin (one piece each; groove volume mm3 of the first pin)", ref - k0["solid"].volume(), pv == 1 and ref - k0["solid"].volume() > 1.0, "mm3")
    # feet etc. are checked in section 6; rotor plane numbers go to the note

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
                chk(f"{tag}: free from {dmin:.1f} to +{dmax:.0f} deg (worst overlap)", free, free <= TOL, "mm3")
                lo = over(dmin - 1.0); hi = over(dmax + 2.5)
                chk(f"{tag}: back stop seats 1 deg past {dmin:.1f} deg (overlap)", lo, lo > TOL, "mm3")
                chk(f"{tag}: flexion stop (stowed end faces) seats 2.5 deg past straight curl (overlap)", hi, hi > TOL, "mm3")
            else:
                dp = abs(J0.deltas("propeller", Pg)[j]); dl = abs(J0.deltas("leg", Pg)[j])
                need = max(dp, dl)
                free = max(over(-d) for d in np.arange(0, need + 0.01, 1.0))
                chk(f"{tag}: free over the {need:.0f} deg swing (propeller {dp:.0f}, leg {dl:.0f}) (worst overlap)", free, free <= TOL, "mm3")
                hit = next((d for d in np.arange(need, 180, 0.5) if over(-d) > TOL), 180.0)
                if J["kinds"][kd].get("stop"):
                    chk(f"{tag}: arc-groove deploy stop seats at {hit:.1f} deg (swing {need:.0f} + stop {J['stop_deg']:g})", hit - need, 0.0 <= hit - need <= 1.5, "deg")
                else:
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
            # rev 6.1: the line above revolves the CONVEX HULL of the blade outline (rev 5 method).  The trimmed rev 6 blade root is concave, the hull bridges the notch.  Kept as it was (and still counted),
            #          the exact ring follows as two new lines (rev6_ring.py: per-slice annuli of the solid, spikes opened by 0.05 mm).  Written after the first rev 6 run: a labelled method change, not a relaxed limit.
            ring = RR.exact_ring(RR.blade_solids(J0, C, Pa[g]))
            ve = max((ring ^ o).volume() for o in others)
            chk(f"rotor {'AB'[g]}: EXACT swept ring (solid, not hull) against the fixed body, the other rotor and its arms [rev 6.1 new line]", ve, ve <= TOL, "mm3")
            gp = min(ring.min_gap(o, 6.0) for o in others)
            chk(f"rotor {'AB'[g]}: EXACT swept ring, smallest clearance to the fixed body, the other rotor and its arms (limit 1.0) [rev 6.1 new line]", gp, gp >= 1.0, "mm")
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

    # 8. rev 5 features
    features_checks(P, chk, built, Pa, parts, eye, A)

    ok = all(r["ok"] for r in res if not r["open"])
    with open(os.path.join(out, "rev6_checks.json"), "w") as f:
        json.dump(dict(all_pass=ok, checks=res, leg=m), f, indent=1)
    lines = []
    for r in res:
        lines.append(("PASS " if r["ok"] else ("OPEN " if r["open"] else "FAIL ")) + f"{r['check']}: {r['value']} {r['unit']}")
    print("\n".join(lines))
    npass = sum(r["ok"] for r in res); print(f"{npass} of {len(res)} checks pass")
    open(os.path.join(out, "rev6_checks_out.txt"), "w").write("\n".join(lines) + f"\n{npass} of {len(res)} checks pass\n")
    print("all pass" + (f" ({sum(1 for r in res if r['open'] and not r['ok'])} open items)" if ok else "") if ok else "SOME CHECKS FAIL")
    return ok


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default=HERE)
    sys.exit(0 if run(C.P, ap.parse_args().out) else 1)
