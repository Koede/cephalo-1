"""One-clasp docking, flying arms re-fanned without breaking the 16-arm interleave (2026-11-12).

refan.py made each drone mirror-symmetric about its clasp arm; that puts arm 4 of both drones on the same azimuth and
they collide (refan_pick.py found no clear pair).  Here every flying arm keeps the docked pose's yaw sense (all arms
turned the same way, +15 deg, as dock_pose.py's +11.25 deg): A's and B's arms stay interleaved, and only each arm's
hub RADIUS is chosen (0.30-0.46 m) so that 7 props carry each drone as evenly as possible.
python3 refan2.py -> refan_pose.json
"""
import json, itertools
import numpy as np
import cephalo4 as C
import dock_pose as DP
import refan as RF
import refan_pick as RP

D_YAW = 15
OPTS = {dn: [o for o in json.load(open(f"refan_{dn}.json"))["opts"] if o["d"] == D_YAW] for dn in "AB"}


def qs_of(dn, pick, qcl):
    return [qcl] + [np.radians(OPTS[dn][k]["q"]) for k in pick]


def tables():
    """Clearances (m) between every A arm/option and every B arm/option, over the reel-in (worst of three gaps):
    arm-arm, A arm to B disc, B arm to A disc.  Index 0 = the clasp arm (its pose follows the gap)."""
    n = len(OPTS["A"])
    T = np.full((8, n, 8, n), 1e9)
    for k in RP.KS:
        sep = RF.SEPS[k]; PBv = np.array([0, 0, -sep])
        A, B = {}, {}
        for i in range(8):
            for a in range(n):
                qa = RF.QCL[k] if i == 0 else np.radians(OPTS["A"][a]["q"]); qb = RF.QCL[k] if i == 0 else np.radians(OPTS["B"][a]["q"])
                A[i, a] = (C.arm_capsules(i, qa, np.zeros(3))[:2], DP.hub(i, qa)); B[i, a] = (C.arm_capsules(i, qb, PBv, DP.RB)[:2], DP.hub(i, qb, PBv, DP.RB))
        for i, a, j, b in itertools.product(range(8), range(n), range(8), range(n)):
            if i == 0 and j == 0:
                continue
            (P1, r1), (h1, u1) = A[i, a]; (P2, r2), (h2, u2) = B[j, b]
            d = (np.linalg.norm(P1[:, None] - P2[None], axis=2) - r1[:, None] - r2[None]).min()
            if j:
                d = min(d, (np.linalg.norm(DP.disc_pts(h2, u2)[:, None] - P1[None], axis=2) - r1[None]).min())
            if i:
                d = min(d, (np.linalg.norm(DP.disc_pts(h1, u1)[:, None] - P2[None], axis=2) - r2[None]).min())
            T[i, a, j, b] = min(T[i, a, j, b], d)
    return T


def ranked(dn, keep=3000):
    opts = OPTS[dn]; n = len(opts)
    hub = np.zeros((8, n, 3)); mom = np.zeros((8, n, 3)); mas = np.zeros((8, n))
    for i in range(1, 8):
        for k, o in enumerate(opts):
            q = np.radians(o["q"]); P, m = RF.arm_pts(i, q)
            hub[i, k] = DP.hub(i, q)[0]; mom[i, k] = (P * m[:, None]).sum(0); mas[i, k] = m.sum()
    m_fix = RF.M_TOT - 4 * RF.M_BLADE
    combos = np.array(list(itertools.product(range(n), repeat=7)))
    worst = np.zeros(len(combos))
    for qcl in (RF.QCL[0], RF.QCL[-1]):
        P0, m0 = RF.arm_pts(0, qcl)
        M = (P0 * m0[:, None]).sum(0) + sum(mom[i, combos[:, i - 1]] for i in range(1, 8))
        ma = m0.sum() + sum(mas[i, combos[:, i - 1]] for i in range(1, 8))
        com = (M + (m_fix - ma)[:, None] * np.array([0, 0, 0.06])) / m_fix
        cen = sum(hub[i, combos[:, i - 1]] for i in range(1, 8)) / 7
        worst = np.maximum(worst, np.linalg.norm((cen - com)[:, :2], axis=1))
    order = np.argsort(worst)[:3000]
    res = []
    for c in combos[order]:
        T = 0.0
        for qcl in (RF.QCL[0], RF.QCL[-1]):
            qs = qs_of(dn, c, qcl); _, com, _ = RF.drone_mass(qs)
            T = max(T, RF.hover_alloc(np.array([DP.hub(i, qs[i])[0] for i in range(8)]), com, stopped=(0,))[0])
        res.append((T + 3 * max(0, max(opts[k]["load_stall"] for k in c) - 0.45), T, c))
    res.sort(key=lambda r: r[0])
    return res


def own_ok(dn, c):
    cl = min((RF.own_clear(qs_of(dn, c, RF.QCL[k]), dn) for k in RP.KS), key=lambda r: min(r.values()))
    return cl, cl["disc_disc"] > 0.008 and cl["arm_disc"] > 0.015 and cl["arm_arm"] > 0.010 and cl["fist_disc"] > 0.015 and cl["arm_body"] > 0.010


if __name__ == "__main__":
    TB = tables(); print("tables done", flush=True)
    RA_, RB_ = ranked("A"), ranked("B")
    CA = np.array([r[2] for r in RA_]); CB = np.array([r[2] for r in RB_])
    SA = np.array([r[0] for r in RA_]); SB = np.array([r[0] for r in RB_])
    zero = np.zeros(len(CB), int)
    best = []
    for ia, ca in enumerate(CA):
        ca8 = np.r_[0, ca]
        dmin = np.full(len(CB), 1e9)
        for i in range(8):
            for j in range(8):
                if i == 0 and j == 0:
                    continue
                bj = zero if j == 0 else CB[:, j - 1]
                dmin = np.minimum(dmin, TB[i, ca8[i], j, bj])
        ok = np.where(dmin > 0.012)[0]
        for ib in ok[:3]:
            best.append((max(SA[ia], SB[ib]), ia, int(ib), float(dmin[ib])))
        if len(best) > 400:
            break
    best.sort()
    print(len(best), "cross-clear pairs; best scores", [round(b[0], 2) for b in best[:5]], flush=True)
    pick = None
    for sc, ia, ib, dm in best:
        clA, okA = own_ok("A", CA[ia]); clB, okB = own_ok("B", CB[ib])
        if okA and okB:
            pick = (ia, ib, dm, clA, clB); break
    ia, ib, dm, clA, clB = pick
    out = {}
    for dn, c, R_, cl in (("A", CA[ia], RA_[ia], clA), ("B", CB[ib], RB_[ib], clB)):
        qs = qs_of(dn, c, RF.QCL[0])
        out[dn] = [np.degrees(q).round(2).tolist() for q in qs]
        out[dn + "_hub_r"] = [None] + [OPTS[dn][k]["r"] for k in c]
        out[dn + "_T_max_N"] = round(R_[1], 2); out[dn + "_load_stall"] = round(max(OPTS[dn][k]["load_stall"] for k in c), 2)
        out[dn + "_own_clear_mm"] = {k: round(x * 1e3, 1) for k, x in cl.items()}
    out["yaw_deg"] = D_YAW; out["cross_clear_mm"] = round(dm * 1e3, 1)
    out["W_N"] = round(RF.W, 1); out["even_7_N"] = round(RF.W / 7, 2); out["even_6_N"] = round(RF.W / 6, 2)
    out["note"] = "arm 0 entry = clasp pose at 200 mm (the sim uses the clasp arm as a wrist body)"
    json.dump(out, open("refan_pose.json", "w"), indent=1)
    print(json.dumps({k: v for k, v in out.items() if k not in ("A", "B")}, indent=1))
