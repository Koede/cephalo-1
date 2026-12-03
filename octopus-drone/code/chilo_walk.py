"""Chilo-1 wave walk in MuJoCo: stand -> straight metachronal walk -> spine-steered left arc -> stop.
python3 chilo_walk.py            writes chilo_walk.npz (30 fps states) and chilo_walk.json (metrics)
Open loop: foot targets are planned in each segment's frame (no state feedback), servos are stall-limited position loops.
"""
import json, sys
import numpy as np
import mujoco
import chilo1 as C

FPS = 30
T_STAND, T_RAMP, T_ARC0, T_ARC1, T_STOP, T_END = 1.0, 1.8, 7.5, 10.5, 17.0, 19.5
R_TURN = 0.80
W = C.Wave()


def mj(x):
    x = np.clip(x, 0, 1)
    return x * x * x * (10 - 15 * x + 6 * x * x)


def amp(t):
    return mj((t - T_STAND) / T_RAMP) * (1 - mj((t - T_STOP) / T_RAMP))


def kap(t):
    return mj((t - T_ARC0) / (T_ARC1 - T_ARC0)) / R_TURN


def phase_name(t):
    if t < T_STAND: return "STAND (12 feet down)"
    if t < T_ARC0: return "WAVE WALK: straight"
    if t < T_STOP: return "WAVE WALK: spine-steered left arc, R 0.8 m"
    if t < T_STOP + T_RAMP: return "SLOWING TO A STOP"
    return "STAND"


def run(save=True):
    m = C.build(); d = mujoco.MjData(m)
    jl = C.joint_list(); nu = m.nu
    qadr = np.array([m.joint(j).qposadr[0] for j, _ in jl])
    stall = np.array([C.SV[C.SERVO_OF[k]][1] for _, k in jl]); rated = np.array([C.SV[C.SERVO_OF[k]][0] for _, k in jl])
    kinds = [k for _, k in jl]
    legs = [(i, s) for i in range(C.NSEG) for s in (1, -1)]
    foot_g = [m.geom(f"{C.leg_name(i, s)}_ft").id for i, s in legs]
    seg_b = [m.body(f"seg{i}").id for i in range(C.NSEG)]

    def targets(t, dt):
        a, k = amp(t), kap(t)
        P, sw = W.step(dt, a, k)
        u = np.zeros(nu); u[0:10:2] = C.spine_yaw(k)
        for li, (i, s) in enumerate(legs):
            u[10 + 3 * li: 13 + 3 * li] = C.leg_ik(P[li], s)
        return u, [x and a > 0.02 for x in sw]

    W.reset()
    u0, _ = targets(0, 0)
    d.qpos[qadr] = u0; d.qpos[2] = C.H_STAND + 0.002
    mujoco.mj_forward(m, d)
    n_steps = int(round(T_END / C.DT)); every = int(round(1 / (FPS * C.DT)))
    clock = 0.0; u_prev = u0.copy()
    rec = dict(qpos=[], t=[], sw=[], load=[], nfeet=[], com=[], clock=[])
    F = np.zeros((n_steps, nu)); spd = np.zeros((n_steps, nu)); nfeet = np.zeros(n_steps, int)
    hmin, tilt = [], []
    c6 = np.zeros(6)
    for k in range(n_steps):
        t = k * C.DT
        u, sw = targets(t, C.DT); clock = W.clock
        spd[k] = (u - u_prev) / C.DT; u_prev = u
        d.ctrl[:] = u
        mujoco.mj_step(m, d)
        F[k] = d.actuator_force
        down = np.zeros(12, bool)
        for ci in range(d.ncon):
            con = d.contact[ci]
            for g in (con.geom1, con.geom2):
                if g in foot_g:
                    mujoco.mj_contactForce(m, d, ci, c6)
                    if c6[0] > 0.3: down[foot_g.index(g)] = True
        nfeet[k] = down.sum()
        if k % every == 0:
            rec["qpos"].append(d.qpos.copy()); rec["t"].append(t); rec["sw"].append(sw); rec["nfeet"].append(down.copy())
            rec["load"].append(np.abs(d.actuator_force) / stall); rec["com"].append(d.subtree_com[1].copy()); rec["clock"].append(clock)
            hmin.append(min(d.xpos[b][2] for b in seg_b))
            tilt.append(max(np.degrees(np.arccos(np.clip(d.xmat[b].reshape(3, 3)[2, 2], -1, 1))) for b in seg_b))
    for k_ in rec: rec[k_] = np.array(rec[k_])
    if save: np.savez_compressed("chilo_walk.npz", **rec, fps=FPS)

    # ---------------- metrics
    walk = slice(int(T_STAND / C.DT), int((T_STOP + T_RAMP) / C.DT))
    out = {"mass_kg": float(m.body_subtreemass[1]), "gait": dict(T=W.T, duty=W.duty, stride_mm=W.stride * 1e3, lift_mm=W.lift * 1e3,
           speed_cm_s=W.speed() * 100, swing_s=W.T * (1 - W.duty))}
    for kind in ("cx", "fm", "tb", "sy", "sp"):
        ix = [j for j, kk in enumerate(kinds) if kk == kind]
        out[kind] = dict(servo=C.SERVO_OF[kind], peak_x_stall=float((np.abs(F[walk][:, ix]) / stall[ix]).max()),
                         p95_x_stall=float(np.percentile(np.abs(F[walk][:, ix]) / stall[ix], 95)),
                         rms_x_rated=float((np.sqrt((F[walk][:, ix] ** 2).mean(0)) / rated[ix]).max()),
                         peak_cmd_deg_s=float(np.degrees(np.abs(spd[walk][:, ix]).max())))
    stand = slice(int(0.6 / C.DT), int(T_STAND / C.DT))
    out["stand_worst_x_stall"] = float((np.abs(F[stand]) / stall).max())
    out["feet_down_min"] = int(nfeet[walk].min()); out["feet_down_mean"] = float(nfeet[walk].mean())
    com = rec["com"]; q = rec["qpos"]
    i0, i1, i2 = int(T_STAND * FPS), int(T_ARC0 * FPS), len(com) - 1
    out["straight_dist_m"] = float(np.linalg.norm(com[i1, :2] - com[i0, :2]))
    asked = sum(W.speed(amp(k * C.DT)) * C.DT for k in range(int(T_STAND / C.DT), int(T_ARC0 / C.DT)))
    out["straight_asked_m"] = float(asked)
    out["straight_side_drift_mm"] = float(abs(com[i1, 1] - com[i0, 1]) * 1e3)

    def yaw(qq):
        w, x, y, z = qq[3:7]
        return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    sya = np.array([m.joint(f"sy{i}").qposadr[0] for i in range(1, C.NSEG)])
    turn = np.degrees(np.unwrap([yaw(qq) + np.mean(np.concatenate([[0], np.cumsum(qq[sya])])) for qq in q]))   # mean segment heading
    out["turn_deg"] = float(turn[i2] - turn[i1])
    out["turn_asked_deg"] = float(np.degrees(sum(W.speed(amp(k * C.DT)) * kap(k * C.DT) * C.DT for k in range(int(T_ARC0 / C.DT), n_steps))))
    out["seg_height_mm"] = [float(np.min(hmin[i0:]) * 1e3), float(np.max(hmin[i0:]) * 1e3)]
    out["max_tilt_deg"] = float(np.max(tilt))

    # ---------------- clearances on the recorded frames (drawn/collision geometry, mj_geomDistance)
    def geoms_of(prefix):
        return [g for g in range(m.ngeom) if m.geom(g).name.startswith(prefix)]
    lg = {(i, s): geoms_of(C.leg_name(i, s) + "_") for i, s in legs}
    shells = {i: [m.geom(f"s{i}_shell").id, m.geom(f"s{i}_plate").id] for i in range(C.NSEG)}
    ft = np.zeros(6); dd = mujoco.MjData(m)
    c_leg, c_body = 1.0, 1.0; w_leg = w_body = None
    for fi, qq in enumerate(q):
        dd.qpos[:] = qq; mujoco.mj_kinematics(m, dd)
        for s in (1, -1):
            for i in range(C.NSEG - 1):
                for a in lg[(i, s)]:
                    for b in lg[(i + 1, s)]:
                        x = mujoco.mj_geomDistance(m, dd, a, b, 0.2, ft)
                        if x < c_leg: c_leg, w_leg = x, (C.leg_name(i, s), C.leg_name(i + 1, s), float(rec["t"][fi]))
        for (i, s), gs in lg.items():
            for a in gs:
                if m.geom(a).name.endswith(("_cxb", "_cxs")): continue          # the coxa bracket sits on its own segment
                for j in range(C.NSEG):
                    for b in shells[j]:
                        x = mujoco.mj_geomDistance(m, dd, a, b, 0.2, ft)
                        if x < c_body: c_body, w_body = x, (m.geom(a).name, f"seg{j}", float(rec["t"][fi]))
    out["clear_adjacent_legs_mm"] = [c_leg * 1e3, w_leg]; out["clear_leg_to_segments_mm"] = [c_body * 1e3, w_body]
    if save:
        json.dump(out, open("chilo_walk.json", "w"), indent=1)
        print(json.dumps(out, indent=1))
    return out


if __name__ == "__main__":
    run()
