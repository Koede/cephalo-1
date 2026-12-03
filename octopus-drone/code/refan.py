"""One-clasp docking: re-fan the 7 flying arms so 7 claw-props share the weight (2026-11-12).

With two clasps (arms 0 and 4) each drone flies on 6 props for the whole dock: 79 % of the claw-prop ceiling in hover,
100 % if the props deliver 80 % (it falls).  With ONE clasp (arm 0 only) and the other arms left where they are, a
stopped prop is as bad as two: the opposite prop has to idle to keep the moments balanced.  So the 7 flying arms move
their hubs (radius and azimuth, same height, thrust axis vertical) until 7 props carry the drone evenly.

Search: arms are mirror-symmetric about the clasp arm (arm 8-i = arm i with its yaw joints negated), so 4 groups
(arms 1+7, 2+6, 3+5, 4) each pick a hub radius and azimuth shift from an IK grid solved once (dock_pose.solve:
position + thrust axis + static servo load).  Score = the highest per-prop thrust a bounded allocation needs for
hover (both COM and hubs move with the arms), subject to clearances: discs of the same drone, every arm against every
disc and arm of both drones, the clasp arm and the closed claws.
python3 refan.py A|B  ->  refan_A.json / refan_B.json        (python3 refan.py check: both together)
"""
import sys, json, itertools
import numpy as np
from scipy.optimize import linprog
import cephalo4 as C
import scabbard as S
import dock_pose as DP
import claw_pose as CP

MIR = np.array([1, -1, 1, -1, 1, -1, 1, -1.0])
POSE = json.load(open("dock_pose.json")); CLAW = json.load(open("claw_pose.json"))
QCL = [np.radians(np.array(q)) for q in CLAW["q"]]; SEPS = np.array(CLAW["seps"])
R_GRID = (0.30, 0.34, 0.38, 0.42, 0.46)
D_GRID = (-25, -15, -5, 0, 5, 15, 25)
Z = dict(A=POSE["zA"], B=POSE["zB"])
AX = dict(A=np.array([0, 0, 1.0]), B=np.array([0, 0, -1.0]))      # thrust axis in the drone's own frame
M_TOT = S.robot_mass()[0]
M_BLADE = S.masses()[1]["blade"]
W = M_TOT * C.G
T_CEIL = S.XL["T_MAX"]
E = np.array([np.cos(np.radians(22.5)), np.sin(np.radians(22.5)), 0])


def arm_pts(i, q):
    segs, tip = C.arm_fk(i, q)
    P, m, _ = C.arm_points(segs, tip)
    return np.array(P), np.array(m)


def drone_mass(qs):
    """qs: 8 joint vectors.  Total mass (with blades), COM, inertia about the COM (body frame) and hub positions."""
    P, m = [np.array([0, 0, 0.060])], [0.0]
    for i in range(8):
        Pi, mi = arm_pts(i, qs[i]); P += list(Pi); m += list(mi)
    m[0] = M_TOT - 4 * M_BLADE - sum(m[1:])
    P, m = np.array(P), np.array(m)
    com = (P * m[:, None]).sum(0) / m.sum(); d = P - com
    I = (m[:, None, None] * ((d * d).sum(1)[:, None, None] * np.eye(3) - d[:, :, None] * d[:, None, :])).sum(0)
    I += m[0] * np.diag([(3 * 0.11 ** 2 + 0.22 ** 2) / 12] * 2 + [0.5 * 0.11 ** 2])
    return m.sum(), com, I


def hover_alloc(hubs, com, stopped=()):
    """Least possible max thrust per prop (N) for hover: sum = W, no roll/pitch moment about the COM."""
    n = len(hubs); xy = hubs[:, :2] - com[:2]
    c = np.r_[np.zeros(n), 1.0]
    A_ub = np.c_[np.eye(n), -np.ones(n)]; b_ub = np.zeros(n)
    A_eq = np.vstack([np.r_[np.ones(n), 0], np.r_[xy[:, 0], 0], np.r_[xy[:, 1], 0]]); b_eq = np.array([W, 0, 0])
    bounds = [(0, 0) if k in stopped else (0, None) for k in range(n)] + [(0, None)]
    r = linprog(c, A_ub=A_ub, b_ub=b_ub, A_eq=A_eq, b_eq=b_eq, bounds=bounds, method="highs")
    return (r.x[-1], r.x[:n]) if r.success else (1e9, None)


def grid(dn):
    out = []
    for r, d in itertools.product(R_GRID, D_GRID):
        b = DP.solve(r, Z[dn], np.radians(d), AX[dn])
        if b is None:
            continue
        q = b[1]
        out.append(dict(r=r, d=d, q=np.degrees(q).round(3).tolist(), load_stall=float(DP.load(q, AX[dn])[0])))
        print(dn, r, d, "ok", round(out[-1]["load_stall"], 2), flush=True)
    return out


def qs_of(opts, pick, qcl):
    """8 joint vectors: arm 0 in the clasp pose, groups (1,7) (2,6) (3,5) mirrored, 4 alone."""
    qs = [None] * 8; qs[0] = qcl
    for g, k in enumerate(pick):
        q = np.radians(opts[k]["q"])
        i = g + 1; qs[i] = q
        if i != 4:
            qs[8 - i] = q * MIR
    return qs


def own_clear(qs, dn):
    """Same-drone checks: disc to disc (plan, same ring), every arm to every other drone-own disc, arm to arm, claw ball."""
    hubs = [DP.hub(i, qs[i]) for i in range(8)]
    caps = [C.arm_capsules(i, qs[i], np.zeros(3))[:2] for i in range(8)]
    res = dict(disc_disc=1e9, arm_disc=1e9, arm_arm=1e9, fist_disc=1e9, arm_body=1e9)
    for i, j in itertools.combinations(range(1, 8), 2):
        res["disc_disc"] = min(res["disc_disc"], np.linalg.norm(hubs[i][0][:2] - hubs[j][0][:2]) - 2 * S.XL["R"])
    for i in range(8):
        P1, r1 = caps[i]
        res["arm_body"] = min(res["arm_body"], DP.mantle_clear(P1, r1, np.zeros(3), np.eye(3)))
        for j in range(1, 8):
            if i == j:
                continue
            dp = DP.disc_pts(*hubs[j])
            res["arm_disc"] = min(res["arm_disc"], (np.linalg.norm(dp[:, None] - P1[None], axis=2) - r1[None]).min())
        for j in range(i + 1, 8):
            P2, r2 = caps[j]
            res["arm_arm"] = min(res["arm_arm"], (np.linalg.norm(P1[:, None] - P2[None], axis=2) - r1[:, None] - r2[None]).min())
    h0, u0 = hubs[0]; fc = h0 + 0.5 * CP.G_C * u0
    for j in range(1, 8):
        res["fist_disc"] = min(res["fist_disc"], np.linalg.norm(DP.disc_pts(*hubs[j]) - fc, axis=1).min() - CP.R_FIST)
    return res


def search(dn, opts, top=40):
    """Score every combination by the hover allocation (both clasp-arm extremes), keep the best that clear."""
    n = len(opts); ks = range(n)
    k4 = [k for k in ks if opts[k]["d"] == 0]
    pre = {}
    for k in ks:                                  # per-option geometry for arm i (and its mirror)
        q = np.radians(opts[k]["q"])
        for i in range(1, 5):
            Pi, mi = arm_pts(i, q); h = DP.hub(i, q)[0]
            ent = dict(mp=(Pi * mi[:, None]).sum(0), m=mi.sum(), hubs=[h])
            if i != 4:
                Pm, mm = arm_pts(8 - i, q * MIR); ent["mp"] = ent["mp"] + (Pm * mm[:, None]).sum(0); ent["m"] += mm.sum(); ent["hubs"].append(DP.hub(8 - i, q * MIR)[0])
            pre[(i, k)] = ent
    base = {}
    for s_i, qcl in ((0, QCL[0]), (1, QCL[-1])):
        P0, m0 = arm_pts(0, qcl); base[s_i] = ((P0 * m0[:, None]).sum(0), m0.sum())
    m_core_fixed = M_TOT - 4 * M_BLADE
    cands = []
    for k1, k2, k3 in itertools.product(ks, ks, ks):
        hubs3 = pre[(1, k1)]["hubs"] + pre[(2, k2)]["hubs"] + pre[(3, k3)]["hubs"]
        hh = np.array(hubs3)
        dd = np.linalg.norm(hh[:, None, :2] - hh[None, :, :2], axis=2) + np.eye(6) * 9
        if dd.min() < 2 * S.XL["R"] + 0.008:
            continue
        for k4_ in k4:
            hub4 = pre[(4, k4_)]["hubs"][0]
            hl = np.vstack([hh, hub4])
            d4 = np.linalg.norm(hh[:, :2] - hub4[:2], axis=1).min()
            if d4 < 2 * S.XL["R"] + 0.008:
                continue
            worst = 0.0
            for s_i in (0, 1):
                mp = base[s_i][0] + sum(pre[(i, k)]["mp"] for i, k in ((1, k1), (2, k2), (3, k3), (4, k4_)))
                ma = base[s_i][1] + sum(pre[(i, k)]["m"] for i, k in ((1, k1), (2, k2), (3, k3), (4, k4_)))
                com = (mp + (m_core_fixed - ma) * np.array([0, 0, 0.060])) / m_core_fixed
                xy = hl[:, :2] - com[:2]
                # quick bound: equal thrust needs the centroid on the COM; along E only (mirror symmetry)
                worst = max(worst, abs(xy.mean(0) @ E[:2]))
            cands.append((worst, k1, k2, k3, k4_))
    cands.sort()
    print(dn, len(cands), "candidates; best centroid offsets (mm):", [round(c[0] * 1e3, 1) for c in cands[:5]], flush=True)
    out = []
    for c in cands[:top * 6]:
        pick = c[1:]
        worstT = 0.0
        for qcl in (QCL[0], QCL[-1]):
            qs = qs_of(opts, pick, qcl)
            m, com, _ = drone_mass(qs)
            hubs = np.array([DP.hub(i, qs[i])[0] for i in range(8)])
            Tm, _ = hover_alloc(hubs, com, stopped=(0,))
            worstT = max(worstT, Tm)
        load = max(opts[k]["load_stall"] for k in pick)
        out.append(dict(pick=list(pick), T_max=worstT, load=load))
    out.sort(key=lambda x: x["T_max"] + 3.0 * max(0.0, x["load"] - 0.45))
    good = []
    for o in out:
        cl = min((own_clear(qs_of(opts, o["pick"], q), dn) for q in (QCL[0], QCL[len(QCL) // 2], QCL[-1])), key=lambda r: min(r.values()))
        o["clear"] = {k: round(v * 1e3, 1) for k, v in cl.items()}
        if cl["disc_disc"] > 0.008 and cl["arm_disc"] > 0.015 and cl["arm_arm"] > 0.010 and cl["fist_disc"] > 0.015 and cl["arm_body"] > 0.010:
            good.append(o)
            print(dn, o, flush=True)
        if len(good) >= top // 4:
            break
    return good


if __name__ == "__main__":
    dn = sys.argv[1]
    opts = grid(dn)
    good = search(dn, opts)
    json.dump(dict(opts=opts, good=good), open(f"refan_{dn}.json", "w"), indent=1)
