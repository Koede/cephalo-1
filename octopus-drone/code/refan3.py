"""One-clasp docking: re-fan the 7 flying arms of both drones (radius AND azimuth), coordinate descent (2026-11-12).

refan2.py (radius only, interleave kept) reaches 20.0 N per prop: only 4 % better than 6 props.  Here each arm picks
from 15 IK solutions (hub radius 0.30-0.46 m x yaw +5 / +15 / +25 deg; the docked pose uses +11.25), so the 7 hubs can
crowd toward the stopped one.  Pairwise clearance tables (own drone and cross-drone, worst over the reel-in) make every
move cheap to check; the score is the hover allocation (refan.hover_alloc) with the COM recomputed.
python3 refan3.py -> refan_pose.json
"""
import json, itertools
import numpy as np
import cephalo4 as C
import scabbard as S
import dock_pose as DP
import refan as RF
import refan_pick as RP

D_SET = (5, 15, 25)
RAW = {dn: json.load(open(f"refan_{dn}.json"))["opts"] for dn in "AB"}
OPTS = {dn: [o for o in RAW[dn] if o["d"] in D_SET] for dn in "AB"}
N = len(OPTS["A"])
assert [(o["r"], o["d"]) for o in OPTS["A"]] == [(o["r"], o["d"]) for o in OPTS["B"]]


def geo(dn, k_sep):
    """Per arm i (0 = clasp arm) and option: capsules and hub, in A's frame at that gap."""
    sep = RF.SEPS[k_sep]; PBv = np.array([0, 0, -sep]); B = dn == "B"
    out = {}
    for i in range(8):
        for a in range(N):
            q = RF.QCL[k_sep] if i == 0 else np.radians(OPTS[dn][a]["q"])
            if B:
                out[i, a] = (C.arm_capsules(i, q, PBv, DP.RB)[:2], DP.hub(i, q, PBv, DP.RB))
            else:
                out[i, a] = (C.arm_capsules(i, q, np.zeros(3))[:2], DP.hub(i, q))
            if i == 0:
                break
    return out


def pair_clear(g1, g2, discs1=True, discs2=True, plan=False):
    (P1, r1), (h1, u1) = g1; (P2, r2), (h2, u2) = g2
    d = (np.linalg.norm(P1[:, None] - P2[None], axis=2) - r1[:, None] - r2[None]).min()
    if discs2:
        d = min(d, (np.linalg.norm(DP.disc_pts(h2, u2)[:, None] - P1[None], axis=2) - r1[None]).min())
    if discs1:
        d = min(d, (np.linalg.norm(DP.disc_pts(h1, u1)[:, None] - P2[None], axis=2) - r2[None]).min())
    if plan and discs1 and discs2:
        d = min(d, np.linalg.norm(h1[:2] - h2[:2]) - 2 * S.XL["R"] - 0.003)     # discs of one ring: plan gap (20 mm margin applied below)
    return d


def build_tables():
    own = {dn: np.full((8, N, 8, N), 1e9) for dn in "AB"}; cross = np.full((8, N, 8, N), 1e9)
    for k in RP.KS:
        G = {dn: geo(dn, k) for dn in "AB"}
        for dn in "AB":
            for i, j in itertools.combinations(range(8), 2):
                for a in range(1 if i == 0 else N):
                    for b in range(N):
                        own[dn][i, a, j, b] = min(own[dn][i, a, j, b], pair_clear(G[dn][i, a], G[dn][j, b], i != 0, True, i != 0))
        for i, j in itertools.product(range(8), range(8)):
            if i == 0 and j == 0:
                continue
            for a in range(1 if i == 0 else N):
                for b in range(1 if j == 0 else N):
                    cross[i, a, j, b] = min(cross[i, a, j, b], pair_clear(G["A"][i, a], G["B"][j, b], i != 0, j != 0))
        print("tables, gap", round(RF.SEPS[k], 3), flush=True)
    return own, cross


FIST = {}


def fist_table():
    """Closed claws (a 65 mm ball round the clasp point) against each flying arm's disc and capsules, worst over the reel-in."""
    out = {dn: np.full((8, N), 1e9) for dn in "AB"}
    for k in RP.KS:
        G = {dn: geo(dn, k) for dn in "AB"}
        (_, _), (h0, u0) = G["A"][0, 0]; fc = h0 + 0.5 * RF.CP.G_C * u0
        for dn in "AB":
            for j in range(1, 8):
                for b in range(N):
                    (P, r), (h, u) = G[dn][j, b]
                    d = min(np.linalg.norm(DP.disc_pts(h, u) - fc, axis=1).min(), (np.linalg.norm(P - fc, axis=1) - r).min()) - RF.CP.R_FIST
                    out[dn][j, b] = min(out[dn][j, b], d)
    return out


def score(dn, c):
    T = 0.0
    for qcl in (RF.QCL[0], RF.QCL[-1]):
        qs = [qcl] + [np.radians(OPTS[dn][k]["q"]) for k in c]
        _, com, _ = RF.drone_mass(qs)
        T = max(T, RF.hover_alloc(np.array([DP.hub(i, qs[i])[0] for i in range(8)]), com, stopped=(0,))[0])
    load = max(OPTS[dn][k]["load_stall"] for k in c)
    return T + (100.0 if load > 0.45 else 0.0), T, load


def feasible(dn, c, other, own, cross, m_own=0.012, m_cross=0.012):
    c8 = [0] + list(c)
    if FIST and min(FIST[dn][j, c8[j]] for j in range(1, 8)) < 0.015:
        return False
    for i, j in itertools.combinations(range(8), 2):
        if own[dn][i, c8[i], j, c8[j]] < m_own:
            return False
    o8 = [0] + list(other)
    for i, j in itertools.product(range(8), range(8)):
        if i == 0 and j == 0:
            continue
        a, b = (c8[i], o8[j]) if dn == "A" else (o8[i], c8[j])
        ii, jj = (i, j) if dn == "A" else (i, j)
        if (cross[i, a, j, b] if dn == "A" else cross[i, o8[i], j, c8[j]]) < m_cross:
            return False
    return True


if __name__ == "__main__":
    import os
    if os.path.exists("refan3_tables.npz"):
        z = np.load("refan3_tables.npz"); own = dict(A=z["ownA"], B=z["ownB"]); cross = z["cross"]
    else:
        own, cross = build_tables()
        np.savez_compressed("refan3_tables.npz", ownA=own["A"], ownB=own["B"], cross=cross)
    FIST.update(fist_table())
    start = json.load(open("refan2_pose.json"))                         # refan2 result (all +15 deg): a feasible start
    idx = lambda dn, r, d: [k for k, o in enumerate(OPTS[dn]) if o["r"] == r and o["d"] == d][0]
    cur = {dn: [idx(dn, r, 15) for r in start[dn + "_hub_r"][1:]] for dn in "AB"}
    for dn in "AB":
        assert feasible(dn, cur[dn], cur["B" if dn == "A" else "A"], own, cross), dn
    sc = {dn: score(dn, cur[dn]) for dn in "AB"}
    print("start", {dn: round(sc[dn][1], 2) for dn in "AB"}, flush=True)
    for sweep in range(6):
        moved = False
        for dn in ("A", "B"):
            oth = cur["B" if dn == "A" else "A"]
            for i in range(7):
                for k in range(N):
                    if k == cur[dn][i]:
                        continue
                    c = list(cur[dn]); c[i] = k
                    if not feasible(dn, c, oth, own, cross):
                        continue
                    s = score(dn, c)
                    if s[0] < sc[dn][0] - 1e-3:
                        cur[dn], sc[dn], moved = c, s, True
            # pairs of arms (mirror-ish neighbours) move together: escapes single-move dead ends
            for i, j in ((0, 6), (1, 5), (2, 4)):
                for ki, kj in itertools.product(range(N), range(N)):
                    c = list(cur[dn]); c[i], c[j] = ki, kj
                    if c == cur[dn] or not feasible(dn, c, oth, own, cross):
                        continue
                    s = score(dn, c)
                    if s[0] < sc[dn][0] - 1e-3:
                        cur[dn], sc[dn], moved = c, s, True
        print("sweep", sweep, {dn: (round(sc[dn][1], 2), round(sc[dn][2], 2), [(OPTS[dn][k]["r"], OPTS[dn][k]["d"]) for k in cur[dn]]) for dn in "AB"}, flush=True)
        if not moved:
            break
    out = {}
    for dn in "AB":
        qs = [RF.QCL[0]] + [np.radians(OPTS[dn][k]["q"]) for k in cur[dn]]
        cl = min((RF.own_clear([RF.QCL[k]] + qs[1:], dn) for k in RP.KS), key=lambda r: min(r.values()))
        out[dn] = [np.degrees(q).round(2).tolist() for q in qs]
        out[dn + "_hubs"] = [None] + [dict(r=OPTS[dn][k]["r"], yaw_deg=OPTS[dn][k]["d"]) for k in cur[dn]]
        out[dn + "_T_max_N"] = round(sc[dn][1], 2); out[dn + "_load_stall"] = round(sc[dn][2], 2)
        out[dn + "_own_clear_mm"] = {k: round(x * 1e3, 1) for k, x in cl.items()}
    worst = None
    for k in RP.KS:
        r = RP.cross([RF.QCL[k]] + [np.radians(OPTS["A"][kk]["q"]) for kk in cur["A"]], [RF.QCL[k]] + [np.radians(OPTS["B"][kk]["q"]) for kk in cur["B"]], RF.SEPS[k])
        worst = r if worst is None else {kk: min(worst[kk], r[kk]) for kk in r}
    out["cross_clear_mm"] = {k: round(x * 1e3, 1) for k, x in worst.items()}
    out["W_N"] = round(RF.W, 1); out["even_7_N"] = round(RF.W / 7, 2); out["even_6_N"] = round(RF.W / 6, 2)
    out["note"] = "arm 0 entry = clasp pose at 200 mm (the sim uses the clasp arm as a wrist body)"
    json.dump(out, open("refan_pose.json", "w"), indent=1)
    print(json.dumps({k: v for k, v in out.items() if k not in ("A", "B")}, indent=1))
