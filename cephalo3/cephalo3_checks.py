"""Checks of the Cephalo-3 concept mockup (cephalo3_mockup.py).  Exit status 1 if any check fails.

  1. per mode: every pair of parts that must not touch (segments of one arm, arm against arm, arms against body parts
     and eye, body parts against each other)
  2. ball mode: the stowed arms are flush (no vertex outside the sphere) and stay slot_gap clear of the body
  3. the body parts: one piece each, the expected genus (no slot bridged over), slots do not run into each other
  4. rotors (split ball): the ring each rotor's blades sweep is clear of everything that does not turn with it, and the
     root segments that stay in the slot lie within the part that carries them
  5. deployment: ball -> propeller and ball -> leg swept in three joint orders for each arm group, parts parked
  6. leg mode: the feet are the lowest point, level with each other, and the render puts them on the ground
  7. every joint stays within its range (cannot close tighter than the stowed curl)
  8. every number the concept note quotes is the number in cephalo3_mockup.json

python3 cephalo3_checks.py [--out DIR] -> cephalo3_checks.json
"""
import os, sys, json, math, argparse
import numpy as np
import manifold3d as mf
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import cephalo3_mockup as C

TOL = 0.01          # mm3


def union(ms):
    u = mf.Manifold()
    for m in ms:
        u += m
    return u


def run(P, out):
    res = []

    def chk(name, value, ok, unit=""):
        res.append(dict(check=name, value=round(float(value), 3) if value is not None else None, unit=unit, ok=bool(ok)))

    G = range(len(P["groups"])); Pa = {g: C.arm_p(P, g) for g in G}
    segs = {g: C.stowed_segments(Pa[g]) for g in G}
    parts, eye = C.body(P)
    A = {m: C.assembly(m, P, segs, (parts, eye)) for m in C.MODES}
    n = P["n_arms"]

    # 1. overlaps per mode
    for mode in C.MODES:
        a = A[mode]
        arms = [union(C.arm_parts(a, k)) for k in range(n)]
        worst_seg = 0.0
        for k in range(n):
            sg = C.arm_parts(a, k)
            worst_seg = max([worst_seg] + [(sg[i] ^ sg[j]).volume() for i in range(len(sg)) for j in range(i + 1, len(sg))])
        chk(f"{mode}: segments of one arm overlap", worst_seg, worst_seg <= TOL, "mm3")
        aa = max([(arms[i] ^ arms[j]).volume() for i in range(n) for j in range(i + 1, n)] or [0.0])
        chk(f"{mode}: arm against arm", aa, aa <= TOL, "mm3")
        bp = C.body_parts(a)
        sh = max((x ^ b).volume() for x in arms for b in bp)
        chk(f"{mode}: arm against body parts", sh, sh <= TOL, "mm3")
        ey = max((x ^ a["eye"]).volume() for x in arms)
        chk(f"{mode}: arm against eye", ey, ey <= TOL, "mm3")
        pp = max([(bp[i] ^ bp[j]).volume() for i in range(len(bp)) for j in range(i + 1, len(bp))] + [(b ^ a["eye"]).volume() for b in bp])
        chk(f"{mode}: body parts and eye against each other", pp, pp <= TOL, "mm3")

    # 2. ball mode flush and clear
    arms_b = [union(C.arm_parts(A["ball"], k)) for k in range(n)]
    rmax = max(float(np.linalg.norm(C.verts(x), axis=1).max()) for x in arms_b)
    chk("ball: arms flush (largest arm radius - R)", rmax - P["R"], rmax - P["R"] <= 0.01, "mm")
    allb = union(parts.values())
    gap = min(x.min_gap(allb, 5.0) for x in arms_b)
    chk("ball: stowed arm to body, smallest gap", gap, gap >= P["slot_gap"] - 0.1, "mm")
    gap_e = arms_b[0].min_gap(eye, 5.0)
    chk("ball: stowed arm 0 to eye, smallest gap", gap_e, gap_e >= P["slot_gap"] - P["eye_proud"] - 0.1, "mm")

    # 3. body parts: one piece each; genus 0 for caps, 1 for the band (no slot bridged over)
    want = {"shell": 0, "body_lower": 0, "body_mid": 1, "body_upper": 0}
    for nm, m in parts.items():
        chk(f"body: {nm} is one piece", len(m.decompose()), len(m.decompose()) == 1)
        chk(f"body: {nm} genus (expected {want[nm]})", m.genus(), m.genus() == want[nm])
    cut = [C.place(C.slot_cutter(Pa[C.group_of(P, k)]), k, P) for k in range(n)]
    ss = max([(cut[i] ^ cut[j]).volume() for i in range(n) for j in range(i + 1, n)] or [0.0])
    chk("body: slots overlap each other", ss, ss <= TOL, "mm3")

    # 4. rotors: the ring each rotor's blades sweep against everything that does not turn with it
    if P["split"]:
        ph = C.seam_phis(P); hg = P["seam_gap_deg"] / 2
        zone = {0: C.wedge(ph[0] - hg), 1: C.wedge(ph[1] - hg) - C.wedge(ph[0] + hg)}
        env = {g: C.blade_envelope(Pa[g], 0.0) for g in G}
        prop = A["propeller"]
        for g in G:
            own = C.ROTOR_PART[g]
            others = [m for nm, m in prop.items() if nm.startswith("body_") and nm != own] + [prop["eye"]]
            others += [union(C.arm_parts(prop, k)) for k in range(n) if C.group_of(P, k) != g]
            v = max((env[g] ^ o).volume() for o in others)
            chk(f"rotor {'AB'[g]}: swept ring against the fixed body, the other rotor and its arms", v, v <= TOL, "mm3")
        v = (env[0] ^ env[1]).volume()
        chk("rotors: the two swept rings against each other", v, v <= TOL, "mm3")
        for g in G:
            Pg = Pa[g]; stow = union(segs[g][:Pg["prop_n_fixed"]])
            inside = (stow ^ zone[g]).volume()
            chk(f"rotor {'AB'[g]}: root segments that stay in the slot lie within the part that carries them (share)", inside / stow.volume(), inside / stow.volume() >= 0.999)

    # 5. deployment sweeps: headings interpolated from stowed to the target in three joint orders, parts parked
    for g in G:
        Pg = Pa[g]
        h0 = C.stowed_headings(Pg)
        q0, _, _ = C.chain("ball", Pg)
        L = 2 * P["R"] * math.sin(math.radians(P["seg_deg"]) / 2)
        k = [kk for kk in range(n) if C.group_of(P, kk) == g][0]

        def posed(h):
            q = [q0[0]]
            for x in h:
                q.append(q[-1] + L * np.array([math.cos(math.radians(x)), math.sin(math.radians(x))]))
            return [C.place(segs[g][i].transform(C.xz_transform(h[i] - h0[i], q0[i], q[i])), k, P) for i in range(Pg["n_seg"])]

        for mode in ("propeller", "leg"):
            b0 = np.array(C.joint_bends("ball", Pg)); b1 = np.array(C.joint_bends(mode, Pg))
            moving = [j for j in range(Pg["n_seg"]) if abs(b1[j] - b0[j]) > 1e-9]
            orders = {"all joints together": [moving], "root-end joint first": [[j] for j in moving],
                      "tip-end joint first": [[j] for j in moving[::-1]]}
            for oname, groups in orders.items():
                worst_s = worst_a = 0.0
                b = b0.copy()
                for grp in groups:
                    start = b.copy()
                    for t in np.linspace(0, 1, 13)[1:]:
                        for j in grp:
                            b[j] = start[j] + t * (b1[j] - start[j])
                        h = np.cumsum(b) + h0[0] - P["seg_deg"] / 2
                        ps = posed(list(h)); u = union(ps)
                        worst_s = max(worst_s, (u ^ allb).volume(), (u ^ eye).volume())
                        worst_a = max(worst_a, max((ps[i] ^ ps[i + 1]).volume() for i in range(len(ps) - 1)))
                chk(f"deploy {'AB'[g]}: ball -> {mode}, {oname}: arm against body or eye", worst_s, worst_s <= TOL, "mm3")
                chk(f"deploy {'AB'[g]}: ball -> {mode}, {oname}: neighbouring segments", worst_a, worst_a <= TOL, "mm3")

    # 6. leg contact
    m = C.leg_metrics(P, A["leg"])
    Vall = np.concatenate([C.verts(x) for x in A["leg"].values()])
    chk("leg: feet are the lowest point (lowest of all parts - lowest arm point)", Vall[:, 2].min() - m["leg_lowest_z_mm"],
        abs(Vall[:, 2].min() - m["leg_lowest_z_mm"]) <= 0.05, "mm")
    chk("leg: all feet at the same height (spread)", m["leg_feet_level_spread_mm"], m["leg_feet_level_spread_mm"] <= 1.0, "mm")
    lift = P["R"] + m["leg_ground_clearance_mm"]
    chk("leg: render lift puts the feet on the ground", m["leg_lowest_z_mm"] + lift, abs(m["leg_lowest_z_mm"] + lift) <= 0.1, "mm")

    # 7. joint ranges: finger knuckles.  Every joint but the exit joint (the swing joint where the blade or leg leaves the
    #    slot) curls at most fold_max and stops at the straight line (back stop)
    fm = C.fold_max(P)
    for g in G:
        for mode in C.MODES:
            b = C.joint_bends(mode, Pa[g]); ex = C.exit_joint(mode, Pa[g])
            rest = [x for i, x in enumerate(b) if i != ex]
            chk(f"{'AB'[g]} {mode}: no knuckle curls past fold_max (largest bend, deg)", max(rest), max(rest) <= fm + 1e-9, "deg")
            chk(f"{'AB'[g]} {mode}: no knuckle bends back past the stop (smallest bend, deg)", min(rest), min(rest) >= -P["stop_deg"] - 1e-9, "deg")
    # a joint at fold_max must not make neighbouring segments touch
    for g in G:
        Pg = Pa[g]; h0 = C.stowed_headings(Pg); q0, _, _ = C.chain("ball", Pg)
        L = 2 * P["R"] * math.sin(math.radians(P["seg_deg"]) / 2); k = [kk for kk in range(n) if C.group_of(P, kk) == g][0]
        h = [h0[0]] + [h0[0] + i * fm for i in range(1, Pg["n_seg"])]
        q = [q0[0]]
        for x in h:
            q.append(q[-1] + L * np.array([math.cos(math.radians(x)), math.sin(math.radians(x))]))
        ps = [segs[g][i].transform(C.xz_transform(h[i] - h0[i], q0[i], q[i])) for i in range(Pg["n_seg"])]
        ov = max((ps[i] ^ ps[i + 1]).volume() for i in range(len(ps) - 1))
        chk(f"{'AB'[g]}: all joints curled to fold_max ({fm:.0f} deg), neighbouring segments", ov, ov <= TOL, "mm3")

    # 8. the note quotes the JSON
    note = os.path.join(HERE, "cephalo3-concept.md"); js = os.path.join(out, "cephalo3_mockup.json")
    if os.path.exists(note) and os.path.exists(js):
        N = json.load(open(js)); txt = open(note).read()
        quoted = {"propeller_diameter_mm": "{:.0f} mm", "rotor_spacing_mm": "{:.0f} mm",
                  "leg_ground_clearance_mm": "{:.0f} mm", "leg_foot_circle_radius_mm": "{:.0f} mm",
                  "leg_tip_angle_deg": "{:.0f}°", "arm_length_mm": "{:.0f} mm",
                  "interior_clear_sphere_radius_mm": "{:.0f} mm", "interior_cavity_volume_l": "{:.1f} L"}
        miss = [k for k, f in quoted.items() if k in N and f.format(N[k]) not in txt]
        chk("note quotes the JSON (" + (", ".join(miss) or "all found") + ")", len(miss), not miss)

    ok = all(r["ok"] for r in res)
    with open(os.path.join(out, "cephalo3_checks.json"), "w") as f:
        json.dump(dict(all_pass=ok, checks=res), f, indent=1)
    for r in res:
        print(("PASS " if r["ok"] else "FAIL ") + f"{r['check']}: {r['value']} {r['unit']}")
    print("all pass" if ok else "SOME CHECKS FAIL")
    return ok


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default=HERE)
    sys.exit(0 if run(C.P, ap.parse_args().out) else 1)
