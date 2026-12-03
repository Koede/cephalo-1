"""Checks of the Cephalo-3 concept mockup (cephalo3_mockup.py).  Exit status 1 if any check fails.

  1. per mode: every pair of parts that must not touch (segments of one arm, arm against arm, arm against shell and eye)
  2. ball mode: the stowed arms are flush (no vertex outside the sphere) and stay slot_gap clear of the shell
  3. the body: one piece, genus 0 (no slot bridged over), slots do not run into each other
  4. deployment: ball -> propeller and ball -> leg swept in three joint orders, no overlap with the shell or within the arm
  5. leg mode: the feet are the lowest point and the render puts them on the ground
  6. every joint stays within its range (cannot close tighter than the stowed curl)
  7. every number the concept note quotes is the number in cephalo3_mockup.json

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


def arm_parts(A, k, P):
    return [A[f"arm{k}_seg{i:02d}"] for i in range(P["n_seg"])]


def run(P, out):
    res = []

    def chk(name, value, ok, unit=""):
        res.append(dict(check=name, value=round(float(value), 3) if value is not None else None, unit=unit, ok=bool(ok)))

    segs = C.stowed_segments(P); shell, eye = C.body(P)
    A = {m: C.assembly(m, P, segs, (shell, eye)) for m in C.MODES}
    n = P["n_arms"]

    # 1. overlaps per mode
    for mode in C.MODES:
        a = A[mode]
        arms = [union(arm_parts(a, k, P)) for k in range(n)]
        segs0 = arm_parts(a, 0, P)
        adj = max([(segs0[i] ^ segs0[j]).volume() for i in range(len(segs0)) for j in range(i + 1, len(segs0))] or [0.0])
        chk(f"{mode}: segments of one arm overlap", adj, adj <= TOL, "mm3")
        aa = max([(arms[i] ^ arms[j]).volume() for i in range(n) for j in range(i + 1, n)] or [0.0])
        chk(f"{mode}: arm against arm", aa, aa <= TOL, "mm3")
        sh = max((x ^ a["shell"]).volume() for x in arms)
        chk(f"{mode}: arm against shell", sh, sh <= TOL, "mm3")
        ey = max((x ^ a["eye"]).volume() for x in arms)
        chk(f"{mode}: arm against eye", ey, ey <= TOL, "mm3")

    # 2. ball mode flush and clear
    arms_b = [union(arm_parts(A["ball"], k, P)) for k in range(n)]
    rmax = max(float(np.linalg.norm(C.verts(x), axis=1).max()) for x in arms_b)
    chk("ball: arms flush (largest arm radius - R)", rmax - P["R"], rmax - P["R"] <= 0.01, "mm")
    gap = min(x.min_gap(shell, 5.0) for x in arms_b)
    chk("ball: stowed arm to shell, smallest gap", gap, gap >= P["slot_gap"] - 0.1, "mm")
    gap_e = arms_b[0].min_gap(eye, 5.0)
    chk("ball: stowed arm 0 to eye, smallest gap", gap_e, gap_e >= P["slot_gap"] - P["eye_proud"] - 0.1, "mm")

    # 3. body
    chk("body: number of pieces", len(shell.decompose()), len(shell.decompose()) == 1)
    chk("body: genus (0 = no slot bridged over)", shell.genus(), shell.genus() == 0)
    cut = C.slot_cutter(P)
    ss = (cut ^ C.place(cut, 1, P)).volume() if n > 1 else 0.0
    chk("body: neighbouring slots overlap", ss, ss <= TOL, "mm3")

    # 4. deployment sweeps: headings interpolated from stowed to the target in three joint orders
    h0 = C.stowed_headings(P)
    q0, _, _ = C.chain("ball", P)
    L = 2 * P["R"] * math.sin(math.radians(P["seg_deg"]) / 2)

    def posed(h):
        q = [q0[0]]
        for x in h:
            q.append(q[-1] + L * np.array([math.cos(math.radians(x)), math.sin(math.radians(x))]))
        return [segs[i].transform(C.xz_transform(h[i] - h0[i], q0[i], q[i])) for i in range(P["n_seg"])]

    for mode in ("propeller", "leg"):
        h1 = C.headings(mode, P)
        b0 = np.array(C.joint_bends("ball", P)); b1 = np.array(C.joint_bends(mode, P))
        moving = [j for j in range(P["n_seg"]) if abs(b1[j] - b0[j]) > 1e-9]
        orders = {"all joints together": [moving], "root-end joint first": [[j] for j in moving],
                  "tip-end joint first": [[j] for j in moving[::-1]]}
        for oname, groups in orders.items():
            worst_s = worst_a = 0.0
            b = b0.copy()
            for g in groups:
                start = b.copy()
                for t in np.linspace(0, 1, 13)[1:]:
                    for j in g:
                        b[j] = start[j] + t * (b1[j] - start[j])
                    h = np.cumsum(b) + h0[0] - P["seg_deg"] / 2
                    ps = posed(list(h))
                    worst_s = max(worst_s, (union(ps) ^ shell).volume(), (union(ps) ^ eye).volume())
                    worst_a = max(worst_a, max((ps[i] ^ ps[i + 1]).volume() for i in range(len(ps) - 1)))
            chk(f"deploy ball -> {mode}, {oname}: arm against shell or eye", worst_s, worst_s <= TOL, "mm3")
            chk(f"deploy ball -> {mode}, {oname}: neighbouring segments", worst_a, worst_a <= TOL, "mm3")

    # 5. leg contact
    m = C.leg_metrics(P, A["leg"])
    Vall = np.concatenate([C.verts(x) for x in A["leg"].values()])
    chk("leg: feet are the lowest point (lowest of all parts - lowest arm point)", Vall[:, 2].min() - m["leg_lowest_z_mm"],
        abs(Vall[:, 2].min() - m["leg_lowest_z_mm"]) <= 0.05, "mm")
    lift = C.P["R"] + m["leg_ground_clearance_mm"]
    chk("leg: render lift puts the feet on the ground", m["leg_lowest_z_mm"] + lift, abs(m["leg_lowest_z_mm"] + lift) <= 0.1, "mm")

    # 6. joint ranges
    for mode in C.MODES:
        mx = max(C.joint_bends(mode, P))
        chk(f"{mode}: no joint closes past the stowed curl (largest bend, deg)", mx, mx <= P["seg_deg"] + 1e-9, "deg")

    # 7. the note quotes the JSON
    note = os.path.join(HERE, "cephalo3-concept.md"); js = os.path.join(out, "cephalo3_mockup.json")
    if os.path.exists(note) and os.path.exists(js):
        N = json.load(open(js)); txt = open(note).read()
        quoted = {"propeller_diameter_mm": "{:.0f} mm", "propeller_blade_length_mm": "{:.0f} mm",
                  "leg_ground_clearance_mm": "{:.0f} mm", "leg_foot_circle_radius_mm": "{:.0f} mm",
                  "leg_tip_angle_deg": "{:.0f}°", "arm_length_mm": "{:.0f} mm",
                  "interior_clear_sphere_radius_mm": "{:.0f} mm", "interior_cavity_volume_l": "{:.1f} L"}
        miss = [k for k, f in quoted.items() if f.format(N[k]) not in txt]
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
