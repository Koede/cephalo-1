"""Turn sim4 qpos frames into robot states (body pose, per-arm joint + clutch angles) and run the geometric checks.

Checks over a run (sim4_*.npz or body4_*.npz): neighbouring arms, arms to the body, arms above the floor and, with the
eyestalks on the robot (cephalo4.SENSES), arms / pods / claw-props to the eyestalks:
  eyes_rest  stalks at their rest gaze        eyes_tuck  stalks tucked
  eyes_any   stalks anywhere inside their limits (15 deg pan x 10 deg tilt grid); 'eyes_any_frac' = share of the frames
             in which some allowed gaze would come within 8 mm of an arm (the gaze must be restricted there)
"""
import numpy as np, mujoco
import cephalo4 as C
import sim4 as S

_M = S.build()
JA = np.array([[_M.joint(f"q{i}_{k}a").qposadr[0] for k in range(C.NJ)] for i in range(8)])
CQ = {(i, k): _M.joint(f"c{i}_{k}").qposadr[0] for i in range(8) for k in range(C.NJ) if C.CLUTCH_FRAC[k] > 0}
IMP = _M.joint("impj").qposadr[0]


def state(qpos):
    p = qpos[0:3].copy()
    R = np.zeros(9); mujoco.mju_quat2Mat(R, qpos[3:7]); R = R.reshape(3, 3)
    q = 2 * qpos[JA]
    c = np.zeros((8, C.NJ))
    for (i, k), a in CQ.items():
        c[i, k] = qpos[a]
    return p, R, q, c, qpos[IMP:IMP + 3].copy()


def arm_pts(i, p, R, q, c, n=36):
    segs, tip = C.arm_fk(i, q, p, R, clutch=c)
    ss = np.linspace(C.S_J[0] + 0.015, C.SPIGOT, n)
    P = np.array([C.at_s(segs, s)[0] for s in ss])
    r = np.interp(ss, [0, 0.2, C.SPIGOT], [0.024, 0.022, 0.017])
    Rt, pt = tip
    pod = pt + Rt[:, 0] * np.array([0.0, 0.015, 0.03])[:, None]
    return np.vstack([P, pod]), np.concatenate([r, [0.016] * 3]), tip


def claw_pts(tip, fan_on):
    """Check spheres for the claw-prop: a ring on the spinning disc, or one sphere around the folded fingers."""
    Rt, pt = tip
    u = Rt[:, 0]; hub = pt + u * C.BLADE_OFF
    if fan_on:
        a = np.linspace(0, 2 * np.pi, 16, endpoint=False)
        return hub + C.CLAW_R * (np.cos(a)[:, None] * Rt[:, 1] + np.sin(a)[:, None] * Rt[:, 2]), np.full(16, 0.006)
    return (hub + u * 0.4 * C.CLAW_R)[None], np.array([0.6 * C.CLAW_R])        # 45 mm for the 6 in claw, 57 mm for the XL


def eye_sets():
    """Body-frame check spheres of the 4 eyestalks: at rest, tucked, and over a grid of every allowed gaze."""
    import eyes4 as E
    assert abs(C.M_EYESTALK - E.M_STALK) < 1e-6, "cephalo4.M_EYESTALK must equal eyes4.M_STALK"
    sets = {}
    for name, ang in (("eyes_rest", E.REST), ("eyes_tuck", E.TUCK)):
        pr = [E.stalk_points(k, *ang) for k in range(E.N_EYE)]
        sets[name] = (np.vstack([a for a, _ in pr]), np.concatenate([b for _, b in pr]))
    Ps, rs = [], []
    for pn in np.radians(np.arange(-135, 136, 15)):
        for el in np.arange(E.elev_min(pn), E.ELEV_LIM[1] + 1e-9, np.radians(10)):
            for k in range(E.N_EYE):
                P, r = E.stalk_points(k, pn, el); Ps.append(P); rs.append(r)
    sets["eyes_any"] = (np.vstack(Ps), np.concatenate(rs))
    return sets


def check(npz):
    Z = np.load(npz)
    worst = dict(nb=9.0, body=9.0, floor=9.0)
    at = {}
    eyes = eye_sets() if C.SENSES else {}
    for k in eyes:
        worst[k] = 9.0
    n_close = 0
    fan = Z["fan"] if "fan" in Z.files else None
    for j, (t, qp) in enumerate(zip(Z["t"], Z["qpos"])):
        p, R, q, c, _ = state(qp)
        pts = [arm_pts(i, p, R, q[i], c[i]) for i in range(8)]
        for i in range(8):
            P, r, _ = pts[i]; P2, r2, _ = pts[(i + 1) % 8]
            dd = np.linalg.norm(P[:, None] - P2[None], axis=2) - r[:, None] - r2[None]
            if dd.min() < worst["nb"]: worst["nb"] = dd.min(); at["nb"] = (t, i)
            # body clearance from just past the root pivot boss (the root stub sits in the porthole)
            db = C.body_clearance((P - p) @ R, r, np.zeros(3)).min()     # in the body frame
            if db < worst["body"]: worst["body"] = db; at["body"] = (t, i)
            fl = (P[:-3, 2] - r[:-3]).min()      # arm structure (not the toes) above the floor
            if fl < worst["floor"]: worst["floor"] = fl; at["floor"] = (t, i)
        if eyes:
            A, ra, own = [], [], []
            for i in range(8):
                P, r, tip = pts[i]
                Pc, rc = claw_pts(tip, fan is not None and fan[j][i] > 1.0)
                A += [P, Pc]; ra += [r, rc]; own += [np.full(len(P) + len(Pc), i)]
            A = (np.vstack(A) - p) @ R; ra = np.concatenate(ra); own = np.concatenate(own)
            near = np.linalg.norm(A - [0, 0, 0.13], axis=1) - ra < 0.21          # nothing farther can reach a stalk
            if near.any():
                A, ra, own = A[near], ra[near], own[near]
                for k, (E_P, E_r) in eyes.items():
                    dd = np.linalg.norm(E_P[:, None] - A[None], axis=2) - E_r[:, None] - ra[None]
                    m = dd.min()
                    if m < worst[k]: worst[k] = m; at[k] = (t, int(own[dd.min(0).argmin()]))
                    if k == "eyes_any" and m < 0.008: n_close += 1
    if eyes:
        worst["eyes_any_frac"] = n_close / len(Z["t"])
    return worst, at


if __name__ == "__main__":
    import sys
    w, a = check(sys.argv[1] if len(sys.argv) > 1 else "sim4_mid.npz")
    for k in w:
        if k == "eyes_any_frac":
            print(f"frames where an allowed gaze would come within 8 mm of an arm: {w[k]*100:.1f} %")
        elif k in a:
            print(f"min {k} clearance {w[k]*1000:.1f} mm at t {a[k][0]:.2f} arm {a[k][1]}")
        else:
            print(f"min {k} clearance > 200 mm")
