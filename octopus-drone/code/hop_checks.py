"""Hop checks over every recorded frame: clearances (arm-arm, arm-body, arm structure above the floor, claw-prop discs
of thrusting arms), and the servo torque-speed line (available speed = no-load speed x (1 - load / stall), 12 V
datasheets: STS3250 451 deg/s, STS3215 270 deg/s; demand = larger of commanded and actual joint speed)."""
import os, sys, json
for _k, _v in dict(CEPH_PROP="xl", CEPH_PACKS="1", CEPH_J1="STS3250", CEPH_CLAW_R="0.0953").items(): os.environ.setdefault(_k, _v)
import numpy as np
import cephalo4 as C, states4 as ST

NPZ = sys.argv[1] if len(sys.argv) > 1 else "hop4.npz"
Z = np.load(NPZ); T = Z["t"]
WNL = np.radians([451.0 if s == "STS3250" else 270.0 for s in C.SERVO])
worst = dict(nb=9.0, body=9.0, floor=9.0, disc=9.0, env=0.0); at = {}; ENV = []
for j in range(0, len(T), 1):
    p, R, q, c, _ = ST.state(Z["qpos"][j])
    pts = [ST.arm_pts(i, p, R, q[i], c[i], n=28) for i in range(8)]
    for i in range(8):
        P, r, tip = pts[i]
        for k in range(i + 1, 8):
            P2, r2, _ = pts[k]
            dd = (np.linalg.norm(P[:, None] - P2[None], axis=2) - r[:, None] - r2[None]).min()
            if dd < worst["nb"]: worst["nb"] = dd; at["nb"] = (T[j], f"arms {i}-{k}")
        db = C.body_clearance((P - p) @ R, r, np.zeros(3)).min()
        if db < worst["body"]: worst["body"] = db; at["body"] = (T[j], f"arm {i}")
        fl = (P[:-3, 2] - r[:-3]).min()
        if fl < worst["floor"]: worst["floor"] = fl; at["floor"] = (T[j], f"arm {i}")
    # spinning claw-prop discs (thrust > 1 N) against every other arm's structure and disc
    hubs = {}
    for i in range(8):
        Rt, pt = pts[i][2]
        hubs[i] = (pt + Rt[:, 0] * C.BLADE_OFF, Rt[:, 0])
    for i in range(8):
        if Z["fan"][j][i] < 1.0: continue
        h, ax = hubs[i]
        for k in range(8):
            if k == i: continue
            P2, r2, _ = pts[k]
            rel = P2 - h; axial = rel @ ax; radial = np.linalg.norm(rel - np.outer(axial, ax), axis=1)
            # distance from points to the disc (radius CLAW_R, zero thickness)
            dd = np.where(radial <= C.CLAW_R, np.abs(axial), np.hypot(radial - C.CLAW_R, axial)) - r2
            if dd.min() < worst["disc"]: worst["disc"] = dd.min(); at["disc"] = (T[j], f"disc {i} vs arm {k}")
    # torque-speed line
    dem = np.maximum(np.abs(Z["qdcmd"][j]), np.abs(Z["qdm"][j]))
    av = WNL[None, :] * (1 - np.clip(Z["load"][j], 0, 0.999))
    e = np.where(Z["load"][j] < 0.98, dem / av, 0.0)
    ENV.append(e.max())
    if e.max() > worst["env"]:
        ii, kk = np.unravel_index(e.argmax(), e.shape); worst["env"] = float(e.max())
        at["env"] = (T[j], f"arm {ii} j{kk}: {np.degrees(dem[ii, kk]):.0f} deg/s at {Z['load'][j][ii, kk]:.2f} x stall ({Z['phase'][j]})")
for k, v in worst.items():
    print(f"{k:6s} {'%.1f mm' % (v * 1000) if k != 'env' else '%.2f x available' % v}  at t {at[k][0]:.2f}  {at[k][1]}")
ENV = np.array(ENV); print(f"torque-speed: frames over the line {(ENV > 1).sum()} of {len(ENV)}; over 0.85: {(ENV > 0.85).sum()}")
for ph in dict.fromkeys(Z["phase"]):
    k = Z["phase"] == ph; print(f"   {ph:8s} max {ENV[k].max():.2f} x available")
json.dump({k: [float(worst[k]), float(at[k][0]), at[k][1]] for k in worst}, open(NPZ.replace(".npz", "_checks.json"), "w"), indent=1)
