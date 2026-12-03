"""Pick the re-fanned flying poses of both drones together (cross-drone clearances over the whole reel-in).
The mirror symmetry puts arm 4 of both drones on the same azimuth, where they collide; so arm 4 is re-chosen from the
whole IK grid for each drone (any radius / azimuth), with the allocation re-solved.
python3 refan_pick.py -> refan_pose.json"""
import json, itertools
import numpy as np
import cephalo4 as C
import dock_pose as DP
import refan as RF

RA, RB = json.load(open("refan_A.json")), json.load(open("refan_B.json"))
KS = (0, len(RF.SEPS) // 2, len(RF.SEPS) - 1)


def caps(qs, sep, B):
    PBv = np.array([0, 0, -sep])
    if B:
        return [(C.arm_capsules(i, qs[i], PBv, DP.RB)[:2], DP.hub(i, qs[i], PBv, DP.RB)) for i in range(8)]
    return [(C.arm_capsules(i, qs[i], np.zeros(3))[:2], DP.hub(i, qs[i])) for i in range(8)]


def cross(qA, qB, sep):
    a, b = caps(qA, sep, False), caps(qB, sep, True)
    PBv = np.array([0, 0, -sep]); res = dict(arm_arm=1e9, arm_disc=1e9, disc_body=1e9, arm_body=1e9)
    for (i, ((P1, r1), (h1, u1))), (j, ((P2, r2), (h2, u2))) in itertools.product(enumerate(a), enumerate(b)):
        if i == 0 and j == 0:
            continue                                                    # the two clasp arms meet on purpose
        res["arm_arm"] = min(res["arm_arm"], (np.linalg.norm(P1[:, None] - P2[None], axis=2) - r1[:, None] - r2[None]).min())
        if j:
            res["arm_disc"] = min(res["arm_disc"], (np.linalg.norm(DP.disc_pts(h2, u2)[:, None] - P1[None], axis=2) - r1[None]).min())
        if i:
            res["arm_disc"] = min(res["arm_disc"], (np.linalg.norm(DP.disc_pts(h1, u1)[:, None] - P2[None], axis=2) - r2[None]).min())
    for i, ((P1, r1), (h1, u1)) in enumerate(a):
        res["arm_body"] = min(res["arm_body"], DP.mantle_clear(P1, r1, PBv, DP.RB))
        if i:
            dp = DP.disc_pts(h1, u1); res["disc_body"] = min(res["disc_body"], DP.mantle_clear(dp, np.zeros(len(dp)), PBv, DP.RB))
    for j, ((P2, r2), (h2, u2)) in enumerate(b):
        res["arm_body"] = min(res["arm_body"], DP.mantle_clear(P2, r2, np.zeros(3), np.eye(3)))
        if j:
            dp = DP.disc_pts(h2, u2); res["disc_body"] = min(res["disc_body"], DP.mantle_clear(dp, np.zeros(len(dp)), np.zeros(3), np.eye(3)))
    return res


def with4(R, g, k4):
    return [RF.qs_of(R["opts"], g["pick"][:3] + [k4], RF.QCL[k]) for k in KS]


def variants(dn, R):
    """Every good pick with every arm-4 option: hover allocation + own clearance."""
    out = []
    for g in R["good"]:
        for k4, o in enumerate(R["opts"]):
            T = 0.0
            for qs in with4(R, g, k4)[::2]:
                m, com, _ = RF.drone_mass(qs)
                T = max(T, RF.hover_alloc(np.array([DP.hub(i, qs[i])[0] for i in range(8)]), com, stopped=(0,))[0])
            if T > RF.W / 7 * 1.08:
                continue
            out.append(dict(g=g, k4=k4, T=T, load=max(g["load"], o["load_stall"])))
    out.sort(key=lambda v: v["T"] + 3 * max(0, v["load"] - 0.45))
    good = []
    for v in out:
        cl = min((RF.own_clear(qs, dn) for qs in with4(R, v["g"], v["k4"])), key=lambda r: min(r.values()))
        if cl["disc_disc"] > 0.008 and cl["arm_disc"] > 0.015 and cl["arm_arm"] > 0.010 and cl["fist_disc"] > 0.015 and cl["arm_body"] > 0.010:
            v["clear"] = cl; good.append(v)
        if len(good) >= 60:
            break
    print(dn, len(out), "allocations within 8 % of W/7;", len(good), "clear their own drone", flush=True)
    return good


if __name__ == "__main__":
    VA, VB = variants("A", RA), variants("B", RB)
    best = None
    def quick(QA, QB):                       # arm 4 of A against arm 4 of B (the pair that meets on the mirror axis), docked gap
        sep = RF.SEPS[KS[-1]]; PBv = np.array([0, 0, -sep])
        (P1, r1, _), (P2, r2, _) = C.arm_capsules(4, QA[-1][4], np.zeros(3)), C.arm_capsules(4, QB[-1][4], PBv, DP.RB)
        h1, u1 = DP.hub(4, QA[-1][4]); h2, u2 = DP.hub(4, QB[-1][4], PBv, DP.RB)
        return min((np.linalg.norm(P1[:, None] - P2[None], axis=2) - r1[:, None] - r2[None]).min(),
                   (np.linalg.norm(DP.disc_pts(h2, u2)[:, None] - P1[None], axis=2) - r1[None]).min(),
                   (np.linalg.norm(DP.disc_pts(h1, u1)[:, None] - P2[None], axis=2) - r2[None]).min())
    
    
    pairs = [(va, vb) for va, vb in itertools.product(VA, VB) if quick(with4(RA, va["g"], va["k4"]), with4(RB, vb["g"], vb["k4"])) > 0.012]
    pairs.sort(key=lambda p: max(p[0]["T"], p[1]["T"]) + 4.0 * max(p[0]["load"], p[1]["load"]))
    print(len(pairs), "pairs pass the arm-4 check", flush=True)
    for va, vb in pairs[:80]:
        QA, QB = with4(RA, va["g"], va["k4"]), with4(RB, vb["g"], vb["k4"])
        worst = None
        for n, k in enumerate(KS):
            r = cross(QA[n], QB[n], RF.SEPS[k]); worst = r if worst is None else {kk: min(worst[kk], r[kk]) for kk in r}
            if min(worst.values()) < 0.010:
                break
        if min(worst.values()) < 0.010:
            continue
        own = min(min(va["clear"].values()), min(vb["clear"].values()))
        score = max(va["T"], vb["T"]) + 4.0 * max(va["load"], vb["load"]) - 10 * min(min(worst.values()), own, 0.04)
        if best is None or score < best[0]:
            best = (score, va, vb, worst); print("pair", va["g"]["pick"][:3], va["k4"], vb["g"]["pick"][:3], vb["k4"], round(max(va["T"], vb["T"]), 2), {k: round(v * 1e3) for k, v in worst.items()}, flush=True)
    _, va, vb, worst = best
    out = {}
    for dn, v, R in (("A", va, RA), ("B", vb, RB)):
        pick = v["g"]["pick"][:3] + [v["k4"]]
        qs = RF.qs_of(R["opts"], pick, RF.QCL[0])
        out[dn] = [np.degrees(q).round(2).tolist() for q in qs]
        out[dn + "_groups"] = [dict(arms=a, r=R["opts"][k]["r"], daz_deg=R["opts"][k]["d"]) for a, k in zip(("1+7", "2+6", "3+5", "4"), pick)]
        out[dn + "_T_max_N"] = round(v["T"], 2); out[dn + "_load_stall"] = round(v["load"], 2)
        out[dn + "_own_clear_mm"] = {k: round(x * 1e3, 1) for k, x in v["clear"].items()}
    out["cross_clear_mm"] = {k: round(x * 1e3, 1) for k, x in worst.items()}
    out["W_N"] = round(RF.W, 1); out["note"] = "arm 0 entry = clasp pose at 200 mm (the sim uses the clasp arm as a wrist body)"
    json.dump(out, open("refan_pose.json", "w"), indent=1)
    print(json.dumps({k: v for k, v in out.items() if k not in ("A", "B")}, indent=1))
