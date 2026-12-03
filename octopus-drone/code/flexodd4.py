"""Odd flex-flight modes (second batch): poses that are not on the flex4 height track.
  * hub_xyz()   arm joint angles for any hub position (body frame) and thrust axis, yaw joints included
  * extents()   size of the whole robot in a pose (thickness across a vertical plane, height, width)
  * BLADE       every arm folded into one vertical slab (optimised with CMA-ES for the thinnest slab that still has
                roll authority): flies edge-on through a slit
  * PANCAKE     the lowest pose: nothing above the dome or below the EDF, flies through a letterbox slot
  * QUAD STACK, PINWHEEL, FOUNTAIN, SIDECAR, TREE, PRINGLE, CLIFF  (static), FLAP, JELLYFISH, TWIST, PIROUETTE (dynamic)
python3 flexodd4.py blade        optimise the blade pose -> flexodd_blade.json
python3 flexodd4.py modes        build + check every odd mode -> flexodd_modes.json (+ flexodd_poses.npz)
"""
import os, sys, json
os.environ.setdefault("CEPH_PROP", "xl"); os.environ.setdefault("CEPH_PACKS", "2")
import numpy as np
import cephalo4 as C
import body4 as B4
import states4 as ST
import flex4 as F

D = C.DEG
Z3, I3, UP = F.Z3, F.I3, F.UP
YSEEDS = [np.radians(s) for s in ([-6.9, 0, -25.8, 0, -57.0, 0, -0.3, 0], [-40, 0, -60, 0, 20, 0, -10, 0], [-55, 0, -35, 0, -30, 0, 30, 0],
                                  [-50, 25, -40, 60, -20, 30, 20, 0], [-50, -25, -40, -60, -20, -30, 20, 0],
                                  [-30, 28, -30, 80, -30, 40, 0, 0], [-30, -28, -30, -80, -30, -40, 0, 0],
                                  [-58, 20, -60, 40, -30, 60, 60, 0], [-58, -20, -60, -40, -30, -60, 60, 0],
                                  [20, 0, 30, 0, -70, 0, -70, 0], [0, 25, -20, 50, -60, 30, -10, 0], [0, -25, -20, -50, -60, -30, -10, 0])]


def hub_xyz(i, tgt, axis=UP, q0=None, seeds=None, need=None, soft=False):
    """Joint angles for arm i with its hub at tgt (body frame) and thrust axis `axis`.  Among the seeds that reach the
    target, the one with the best single-arm score (own-disc and body clearance, thrust the arm can carry) wins.
    soft=True: the target is only a wish (the axis is held, the hub goes as near as the arm reaches)."""
    best = None
    for s in ([q0] if q0 is not None else []) + (YSEEDS if seeds is None else seeds):
        q = s.copy(); tg = np.asarray(tgt, float)
        for rnd in range(4 if soft else 1):
            for _ in range(40):
                q = B4.ik(i, tg, axis, q, s, Z3, I3, lead=C.BLADE_OFF, iters=3, w_ax=40.0 if soft else 4.0, w_reg=0.004)
            h, u = F.hub_of(i, q)
            ea = float(np.degrees(np.arccos(np.clip(u @ axis, -1, 1))))
            if ea < 0.5: break
            tg = 0.5 * (tg + h)                      # out of reach: pull the wish toward where the hub got to
        e = float(np.linalg.norm(h - tgt))
        if (e > 2e-3 and not soft) or ea > 1.0:
            sc = 1e3 + (e * 10 + ea * 10 if soft else e * 1e3 + ea)
        else:
            P, r, _ = ST.arm_pts(i, Z3, I3, q, np.zeros(8))
            ss = np.linspace(C.S_J[0] + 0.015, C.SPIGOT, 36); sel = np.concatenate([ss < C.S_J[6] - 0.005, [False] * 3])
            cb = C.body_clearance(P, r, Z3).min(); cd = F.disc_dist(P[sel], r[sel], h, u).min()
            cap = F.thrust_window(i, q)[1]
            sc = (2.0 * e if soft else 0.0) + 300 * max(0.015 - cb, 0) + 300 * max(0.020 - cd, 0) + 0.05 * max(20 - cap, 0) + (need(q) if need else 0.0)
        if best is None or sc < best[0]: best = (sc, q, e, ea)
        if q0 is not None and s is q0 and sc < 1e-6: break
    return best[1], best[2], best[3], best[0]


def extents(Q, dead=()):
    """Bounding box of the whole robot (arms with their radii, spinning discs, body) in the body frame (m)."""
    lo = np.array([-0.125, -0.125, -0.092]); hi = np.array([0.125, 0.125, 0.156])
    for i in range(8):
        P, r, _ = ST.arm_pts(i, Z3, I3, Q[i], np.zeros(8))
        lo = np.minimum(lo, (P - r[:, None]).min(0)); hi = np.maximum(hi, (P + r[:, None]).max(0))
        h, u = F.hub_of(i, Q[i])
        dp = F.disc_pts(h, u) if i not in dead else h[None]
        lo = np.minimum(lo, dp.min(0)); hi = np.maximum(hi, dp.max(0))
    return lo, hi


# ------------------------------------------------------------------ BLADE: all arms in one vertical slab
def blade_Q(x, rot=0.0, q_prev=None):
    """x = 4 hubs (x, y, z) for arms 0, 7, 1, 6 in a frame rotated `rot` about z; arms 4, 3, 5, 2 are their images under
    a half turn about the body axis (same joint angles), so the pose is balanced by construction."""
    Rz = B4.Rz(rot); Q = np.zeros((8, 8)); bad = 0.0
    for k, i in enumerate((0, 7, 1, 6)):
        q, e, ea, sc = hub_xyz(i, Rz @ x[3 * k:3 * k + 3], q0=None if q_prev is None else q_prev[i], soft=True)
        Q[i] = q; Q[(i + 4) % 8] = q; bad += sc
    return Q, bad


def blade_cost(x, rot=0.0, full=False):
    Q, bad = blade_Q(x, rot)
    if bad > 500: return (1e4 + bad) if not full else None
    Rz = B4.Rz(rot)
    g = F.check_config(Q)
    pen = sum(400 * max(need - g[k], 0) for k, need in (("arm", 0.014), ("body", 0.014), ("disc_arm", 0.022), ("disc_body", 0.022), ("disc_disc", 0.022)))
    # thickness across the slab (frame y)
    th = 0.125
    for i in range(8):
        P, r, _ = ST.arm_pts(i, Z3, I3, Q[i], np.zeros(8))
        th = max(th, float((np.abs((P @ Rz)[:, 1]) + r).max()))
        h, u = F.hub_of(i, Q[i]); th = max(th, float(np.abs((F.disc_pts(h, u) @ Rz)[:, 1]).max()))
    r = F.hover_lp_caps(Q, g, (), True, 1.0)
    pen += 3.0 * max(4.5 - r["auth"], 0) + 20 * max(r["util"] - 0.75, 0) + bad
    if full: return dict(Q=Q, geo=g, lp=r, thick=2 * th, pen=pen)
    return 2 * th + pen


def optimise_blade(rot, x0, iters=36, pop=10, seed=1):
    import cma
    from multiprocessing import Pool
    es = cma.CMAEvolutionStrategy(x0, 0.05, dict(popsize=pop, seed=seed, verbose=-9))
    best = (1e9, None)
    with Pool(2) as P:
        for it in range(iters):
            X = es.ask(); J = P.starmap(blade_cost, [(x, rot) for x in X]); es.tell(X, J)
            k = int(np.argmin(J))
            if J[k] < best[0]: best = (J[k], np.array(X[k]))
            if it % 5 == 0: print(f"rot {np.degrees(rot):.1f} it {it} best {best[0]:.3f}", flush=True)
    return best


# ------------------------------------------------------------------ the odd modes
def _same(q):
    return np.tile(q, (8, 1))


def _arm0(r, z, daz=0.0, axis=UP, soft=False):
    """Pose of arm 0 with its hub at radius r, height z, azimuth offset daz (same joint angles serve every arm).
    Without an azimuth offset the planar solver of flex4 is used, so the yaw joints stay at zero."""
    if abs(daz) < 1e-9:
        q, e, ea = F.hub_pose(0, r, z, axis=axis)
        assert e < 3e-3 and ea < 1.2, ("arm0 planar", r, z, e, ea)
        return q
    a = F.az_of(0, daz)
    q, e, ea, sc = hub_xyz(0, np.array([r * np.cos(a), r * np.sin(a), z]), axis, soft=soft)
    assert (e < 3e-3 or (soft and e < 0.02)) and ea < 1.2, ("arm0", r, z, daz, e, ea)
    return q


def build_poses():
    P = {}
    P["PANCAKE"] = _same(_arm0(0.44, 0.12))
    hi, lo = _arm0(0.30, 0.45, np.radians(22.5), soft=True), _arm0(0.40, 0.14, np.radians(-22.5), soft=True)
    P["QUAD STACK"] = np.array([hi if i % 2 == 0 else lo for i in range(8)])
    P["PINWHEEL"] = _same(_arm0(0.36, F.Z_TULIP, np.radians(26)))
    a = F.az_of(0); rad = np.array([np.cos(a), np.sin(a), 0])
    P["FOUNTAIN"] = _same(_arm0(0.36, 0.33, axis=np.sin(20 * D) * rad + np.cos(20 * D) * UP))
    T = F.mode_Q("TULIP"); Q = np.zeros((8, 8))
    for i in range(8):
        q, e, ea, sc = hub_xyz(i, F.hub_of(i, T[i])[0] + [0.10, 0, -0.06], soft=True)
        assert ea < 1.2, ("sidecar", i, e, ea)        # hubs go as far as each arm reaches
        Q[i] = q
    P["SIDECAR"] = Q
    tier = {0: (0.19, 0.47), 4: (0.19, 0.47), 2: (0.27, 0.37), 6: (0.27, 0.37), 1: (0.35, 0.25), 5: (0.35, 0.25), 3: (0.42, 0.12), 7: (0.42, 0.12)}
    P["TREE"] = np.array([_arm0(*tier[i]) for i in range(8)])
    P["PRINGLE"] = F.config([float(0.21 + 0.21 * np.cos(2 * (F.az_of(i) - F.az_of(0)))) for i in range(8)])
    P["CLIFF"] = F.config([0.42] * 4 + [0.03] * 4)
    B = json.load(open("flexodd_blade.json"))
    ok = {k: v for k, v in B.items() if v["Q"] is not None and v["pen"] < 1e-3}
    k = min(ok, key=lambda k: ok[k]["thick"])
    P["BLADE"] = np.array(ok[k]["Q"]); P["_blade_rot"] = np.array([np.radians(float(k))])
    return P


TEXT = {
    "PANCAKE": "flat: nothing above the dome or below the fan duct, 0.25 m tall instead of 0.46 m",
    "BLADE": "all 8 tentacles folded into one vertical slab: edge-on it is {thick:.2f} m thick",
    "QUAD STACK": "arms pair up into 4 overlapping two-rotor stacks, like an X8 multirotor",
    "PINWHEEL": "every arm swept 26 deg sideways, like a spiral galaxy",
    "FOUNTAIN": "all thrust axes splayed 20 deg outward",
    "SIDECAR": "all rotors shifted {shift:.0f} mm to one side; the body hangs off-centre",
    "TREE": "four tiers of opposite pairs, narrow at the top",
    "PRINGLE": "saddle: two opposite arms high, the two across them low",
    "CLIFF": "one half of the arms high, the other half low",
}
LEAN = {"BLADE": 4.0, "QUAD STACK": 8.0, "TREE": 10.0, "PINWHEEL": 15.0, "SIDECAR": 15.0}
_P = None


def poses():
    global _P
    if _P is None:
        if os.path.exists("flexodd_poses.npz"):
            _P = dict(np.load("flexodd_poses.npz"))
        else:
            _P = build_poses(); np.savez("flexodd_poses.npz", **_P)
    return _P


def blade_rot():
    return float(poses()["_blade_rot"][0])


def thickness(Q, rot):
    Rz = B4.Rz(rot); th = 0.125
    for i in range(8):
        P, r, _ = ST.arm_pts(i, Z3, I3, Q[i], np.zeros(8))
        th = max(th, float((np.abs((P @ Rz)[:, 1]) + r).max()))
        h, u = F.hub_of(i, Q[i]); th = max(th, float(np.abs((F.disc_pts(h, u) @ Rz)[:, 1]).max()))
    return 2 * th


ODD = ["PANCAKE", "PINWHEEL", "QUAD STACK", "FOUNTAIN", "SIDECAR", "TREE", "PRINGLE", "CLIFF", "BLADE"]


def register():
    """Add the odd modes to flex4.MODES (specs = explicit joint angles) so flexsim4 can fly them."""
    P = poses()
    for n in ODD:
        txt = TEXT[n].format(thick=thickness(P[n], blade_rot()), shift=1000 * float(np.mean([F.hub_of(i, P[n][i])[0][0] for i in range(8)])))
        F.MODES[n] = dict(specs=[P[n][i] for i in range(8)], text=txt, **({"lean": LEAN[n]} if n in LEAN else {}))
    return P


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "blade":
        out = {}
        # start guesses: arms 0/7 reach out along +x at two heights, arms 1/6 curl up over the dome; y staggered +-
        for rot, x0 in ((0.0, [0.47, 0.07, 0.30, 0.27, -0.07, 0.40, 0.10, 0.08, 0.52, 0.30, -0.08, 0.20]),
                        (np.radians(22.5), [0.50, 0.07, 0.30, 0.28, -0.07, 0.42, 0.09, 0.08, 0.52, 0.30, -0.08, 0.22])):
            J, x = optimise_blade(rot, np.array(x0))
            r = blade_cost(x, rot, full=True)
            print(f"rot {np.degrees(rot):.1f}: cost {J:.3f}", None if r is None else (f"thickness {r['thick']:.3f} pen {r['pen']:.3f} auth {r['lp']['auth']:.1f} util {r['lp']['util']:.2f}", {k: round(r['geo'][k] * 1000) for k in ('arm', 'body', 'disc_arm', 'disc_body', 'disc_disc')}))
            out[f"{np.degrees(rot):.1f}"] = dict(x=x.tolist(), J=float(J), thick=None if r is None else r["thick"], pen=None if r is None else float(r["pen"]),
                                                 Q=None if r is None else r["Q"].tolist())
        json.dump(out, open("flexodd_blade.json", "w"), indent=1)
    elif cmd == "modes":
        if os.path.exists("flexodd_poses.npz"): os.remove("flexodd_poses.npz")
        P = register(); out = {}
        for n in ODD:
            r = F.evaluate(F.MODES[n]["specs"]); g = r["geo"]; lo, hi = extents(P[n]); L = F.servo_loads(P[n], r["f"])
            one = [F.best_recovery(F.MODES[n]["specs"], (k,))[1]["grade"] for k in range(8)]
            edf = F.evaluate(F.MODES[n]["specs"], edf_ok=False)["grade"]
            out[n] = dict(z=g["hubs"][:, 2].tolist(), f=r["f"].tolist(), edf=r["edf"], util=r["util"], auth=r["auth"], cap=r["cap"].tolist(), grade=r["grade"],
                          arm=g["arm"], body=g["body"], disc_arm=g["disc_arm"], disc_body=g["disc_body"], disc_disc=g["disc_disc"], wake=g["wake"].tolist(),
                          size=(hi - lo).tolist(), height=float(hi[2] - lo[2]), spread=float(np.ptp(g["hubs"][:, 2])), servo=float(L.max()),
                          one_rotor_out=int(sum(x == 2 for x in one)), edf_out=int(edf), com=g["com"].tolist(), text=F.MODES[n]["text"])
            print(f"{n:11s} grade {r['grade']} | size {hi[0] - lo[0]:.2f} x {hi[1] - lo[1]:.2f} x {hi[2] - lo[2]:.2f} m | thrust {r['f'].min():4.1f}..{r['f'].max():4.1f} N EDF {r['edf']:4.1f} | util {r['util']:.2f} "
                  f"auth {r['auth']:4.1f} | servo {L.max():.2f} | arm {g['arm'] * 1000:4.0f} body {g['body'] * 1000:4.0f} disc-arm {g['disc_arm'] * 1000:4.0f} disc-body {g['disc_body'] * 1000:4.0f} "
                  f"disc-disc {g['disc_disc'] * 1000:4.0f} | wake {g['wake'].max():.2f} | 1 rotor out ok {sum(x == 2 for x in one)}/8, EDF out grade {edf}")
        print("blade thickness", round(thickness(P["BLADE"], blade_rot()), 3), "rot", np.degrees(blade_rot()))
        json.dump(out, open("flexodd_modes.json", "w"), indent=1)
