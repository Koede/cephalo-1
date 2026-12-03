"""Hand-clasp docking (Forest's idea): two opposite arms of each drone take hold of the partner's arms, pull the
bodies together and turn them to the 45 deg docking offset; then cones, blades, lock, and the hands let go.

python3 clasp4.py [base|pess|rough|rough3]   ->  clasp4_<case>.npz / .json       (cases as in dock4.py)

Built on dock4.py (same bodies, props, controllers, pad contact, cone law, lock joint).  New here:
  * props 0 and 4 of each drone are stopped from the reach until the hands have let go: 6 props carry each drone;
  * each clasp (2 of them, at azimuth 22.5 and 202.5 deg, r 0.48 m, in the mid-plane) is a spring-damper between the
    point drone A's arm is holding and the point drone B's arm is holding.  The arms are force-limited position
    actuators: 600 N/m, 40 N s/m, at most 5 N per clasp and 3 N along the axis (clasp_pose.py: 4.4 / 6.1 / 2.9 N
    radial / tangential / axial with the worst servo at 0.6 x stall).  Stiffness and damping are control assumptions;
  * the commanded separation of both arm pairs shrinks from 200 to 68 mm (reel-in); B's flight controller follows the
    same reference, and its yaw reference is released so the hands alone turn it;
  * B deliberately holds 8 deg of yaw error until the clasp, to test the rotational lock;
  * yaw torque comes from leaning the claw axes (up to 8 deg, 0.1 s lag), as in the project's flight controller.  It
    has to: the two stopped props of a drone spin the same way, so prop reaction torque alone cannot balance yaw on 6.
The grip itself is not simulated (no fingers): a clasp is made when the two held points are within 100 mm (the arms
steer the hands onto each other; real robot: tip cameras).  The bodies keep the docked-flight mass distribution.
"""
import sys, json, time
import numpy as np
import mujoco
import scabbard as S
import dock4 as D
import clasp_pose as CP

CASE = D.CASE
DT, GAP, STROKE = D.DT, D.GAP, D.STROKE
import os
K_T, C_T, F_T, F_AX = 600.0, 40.0, 5.0, 3.0
if os.environ.get("CLASP_OFF"):          # control run: same sequence, hands exert no force
    K_T = C_T = 0.0; CASE = CASE + "_nohands"
CATCH = 0.100          # each hand can move 50 mm off its nominal point to meet the other (root yaw 6 deg)
YAW_OFF = np.radians(8.0)
CL = [0, 4]


def run():
    model = mujoco.MjModel.from_xml_string(D.xml()); data = mujoco.MjData(model)
    bA, bB = model.body("A").id, model.body("B").id
    RX, rotz, quintic, vee = D.RX, D.rotz, D.quintic, D.vee
    mA, mB, comA, comB, IA, IB, hubsA, hubsB, MB = D.mA, D.mB, D.comA, D.comB, D.IA, D.IB, D.hubsA, D.hubsB, D.M_BLADE
    RB0 = rotz(np.radians(45) + YAW_OFF) @ RX
    qB0 = np.zeros(4); mujoco.mju_mat2Quat(qB0, RB0.flatten())
    data.qpos[0:3] = [0, 0, 1.5]; data.qpos[3:7] = [1, 0, 0, 0]
    data.qpos[11:14] = [0.05, 0.035, 1.5 - 0.20]; data.qpos[14:18] = qB0
    mujoco.mj_forward(model, data)
    spin = np.array([1, -1] * 4, float)
    cA = D.Ctl(mA + 4 * MB, IA, hubsA - comA, spin, kp=(9.0, 9.0, 9.0), kd=(5.4, 5.4, 5.4))
    cB = D.Ctl(mB + 4 * MB, RX @ IB @ RX.T, (hubsB - comB) @ RX.T, -spin, kp=(16.0, 16.0, 12.0), kd=(7.5, 7.5, 6.5))
    RBA = rotz(np.pi / 4) @ RX; pBA = np.array([0, 0, -GAP])
    mP = mA + mB + 8 * MB
    comP = ((mA + 4 * MB) * comA + (mB + 4 * MB) * (RBA @ comB + pBA)) / mP
    par = lambda m, d: m * ((d @ d) * np.eye(3) - np.outer(d, d))
    IP = IA + par(mA + 4 * MB, comA - comP) + RBA @ IB @ RBA.T + par(mB + 4 * MB, RBA @ comB + pBA - comP)
    cP = D.Ctl(mP, IP, np.vstack([hubsA - comP, (hubsB @ RBA.T + pBA) - comP]), np.concatenate([spin, -spin]), kp=(3.0, 3.0, 4.0), kd=(3.2, 3.2, 3.6), kR=50.0, kw=12.0)
    for cc in (cA, cB, cP):
        cc.lean = True
    T = np.concatenate([cA.Ti, cB.Ti]); Tc = T.copy(); tz = np.zeros(2)
    az = np.radians(22.5) + np.pi * np.arange(2)
    anchor = lambda sep_c: np.stack([CP.R_C * np.cos(az), CP.R_C * np.sin(az), np.full(2, -sep_c / 2)], 1)
    t_reach, t_clasp, t_reel, T_reel = 2.5, 4.5, 5.3, 3.6
    t_ext = t_reel + T_reel + 0.7
    t_end = 23.0
    clasped = locked = released = aborted = False
    t_lock = t_rel = 1e9
    events = {}; rel_lock = None
    K_LIN, K_ROT = 2.0e5, 2.0e3
    C_LIN, C_ROT = 2 * 0.7 * np.sqrt(K_LIN * mA / 2), 2 * 0.7 * np.sqrt(K_ROT * 0.25)
    rng = np.random.default_rng(7); ou = np.zeros((2, 3)); meas = np.zeros(4)
    log = dict(t=[], qpos=[], T=[], phase=[], wrench=[], mis=[], tilt=[], tie=[], sep_c=[], prop=[], clasped=[])
    nstep = int(t_end / DT); every = int(round(1 / 60 / DT)); t0 = time.time()
    for k in range(nstep):
        t = k * DT
        pA, pB = data.xpos[bA].copy(), data.xpos[bB].copy()
        RA, RB = data.xmat[bA].reshape(3, 3).copy(), data.xmat[bB].reshape(3, 3).copy()
        cAw, cBw = data.xipos[bA].copy(), data.xipos[bB].copy()
        vA6, vB6 = np.zeros(6), np.zeros(6)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, bA, vA6, 0)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, bB, vB6, 0)
        wA, wB = vA6[:3], vB6[:3]
        vAc = vA6[3:] + np.cross(wA, cAw - pA); vBc = vB6[3:] + np.cross(wB, cBw - pB)
        prel = RA.T @ (pB - pA); Rrel = RA.T @ RB @ RBA.T
        e_lat = prel[:2].copy(); sep = -prel[2]; e_ax = prel[2] + GAP
        e_yaw = np.arctan2(Rrel[1, 0], Rrel[0, 0]); e_tilt = np.arccos(np.clip(Rrel[2, 2], -1, 1))
        yawA = np.arctan2(RA[1, 0], RA[0, 0]); RcB = RB @ RX; yawB = np.arctan2(RcB[1, 0], RcB[0, 0])
        # ---------------- references
        phase = "STATION"; stroke_d = 0.0; wrench = np.zeros(6); tie = np.zeros(2)
        sep_c = 0.20
        if t >= t_reach:
            phase = "REACH: two arms each, props stopped"
        if clasped or released:
            s, _, _ = quintic(t, t_reel, T_reel); sep_c = 0.20 + (GAP - 0.20) * s
            phase = "CLASPED" if t < t_reel else ("REEL IN + TWIST" if t < t_reel + T_reel else "SEATED ON THE CONES")
        # clasp-arm props: off from the reach, back on after the release
        s_off, _, _ = quintic(t, t_reach, 0.8); s_on, _, _ = quintic(t, t_rel + 1.4, 0.8)
        pf = 1.0 - s_off + s_on
        for c in (cA, cB):
            c.hi[CL] = D.T_CEIL * pf; c.lo[CL] = min(D.T_MIN, D.T_CEIL * pf)
        cP.hi[[0, 4, 8, 12]] = D.T_CEIL * pf; cP.lo[[0, 4, 8, 12]] = min(D.T_MIN, D.T_CEIL * pf)
        # ---------------- clasp
        aA = pA + anchor(sep_c) @ RA.T; aB = pB + anchor(sep_c) @ RB.T
        if (not clasped) and (not released) and (not aborted) and abs(t - t_clasp) < DT / 2:
            dist = np.linalg.norm(aB - aA, axis=1)
            events["clasp"] = dict(t=t, hand_gap_mm=[float(x * 1e3) for x in dist], lat_mm=float(np.linalg.norm(e_lat) * 1e3), yaw_deg=float(np.degrees(e_yaw)), sep_mm=float(sep * 1e3))
            if dist.max() < CATCH:
                clasped = True
            else:
                aborted = True; events["abort"] = "hands out of reach"
        # ---------------- extend / lock / release
        if clasped and abs(t - t_ext) < DT / 2 and not (np.linalg.norm(e_lat) < 0.002 and abs(e_ax) < 0.0015 and abs(np.degrees(e_yaw)) < 3.0):
            aborted = True; events["abort"] = dict(t=t, lat_mm=float(np.linalg.norm(e_lat) * 1e3), axial_mm=float(e_ax * 1e3), yaw_deg=float(np.degrees(e_yaw)))
        if abs(t - t_ext) < DT / 2:
            events["seated"] = dict(t=t, lat_mm=float(np.linalg.norm(e_lat) * 1e3), axial_mm=float(e_ax * 1e3), yaw_deg=float(np.degrees(e_yaw)), tilt_rel_deg=float(np.degrees(e_tilt)))
        if t >= t_ext and not aborted:
            s, _, _ = quintic(t, t_ext, 2.8); stroke_d = STROKE * s
            if not locked:
                phase = "EXTEND"
        if (not locked) and (not aborted) and t >= t_ext + 2.9 and min(data.qpos[7:11].min(), data.qpos[18:22].min()) > STROKE - 0.002:
            ok = np.linalg.norm(e_lat) < 0.0025 and abs(np.degrees(e_yaw)) < 5.0 and abs(e_ax) < 0.003
            events["lock_try"] = dict(t=t, lat_mm=float(np.linalg.norm(e_lat) * 1e3), yaw_deg=float(np.degrees(e_yaw)), axial_mm=float(e_ax * 1e3), ok=bool(ok))
            if ok:
                locked = True; t_lock = t; t_rel = t + 0.5; rel_lock = (prel.copy(), (RA.T @ RB).copy()); events["lock"] = t
                p_pair0 = (cAw * (mA + 4 * MB) + cBw * (mB + 4 * MB)) / mP; yaw_pair0 = yawA
            else:
                aborted = True
        if locked and clasped and t >= t_rel:
            clasped = False; released = True; events["release"] = t
        # ---------------- control
        if locked:
            phase = "LOCKED" if not released else ("HANDS LET GO, PROPS BACK" if t < t_rel + 2.4 else "DOCKED CLIMB, 16 PROPS")
            pP = (cAw * (mA + 4 * MB) + cBw * (mB + 4 * MB)) / mP; vP = (vAc * (mA + 4 * MB) + vBc * (mB + 4 * MB)) / mP
            p_d = p_pair0.copy(); v_d = np.zeros(3); a_d = np.zeros(3)
            s, sd, sdd = quintic(t, t_rel + 2.6, 2.6); p_d[2] += 0.5 * s; v_d[2] += 0.5 * sd; a_d[2] += 0.5 * sdd
            Tc, tilt = cP(pP, vP, RA, wA, p_d, v_d, a_d, yaw_pair0); tzc = np.array([cP.tz, 0.0])
        else:
            if aborted:
                phase = "ABORT"; sep_c = 0.20
            TA, tilt = cA(cAw, vAc, RA, wA, np.array([0, 0, 1.5]) + RA @ comA, np.zeros(3), np.zeros(3), 0.0)
            sep_f = sep_c - (0.001 if t >= t_reel + T_reel else 0.0)
            pd_B = pA + RA @ np.array([0, 0, -sep_f]) + meas[:3] * np.array([1, 1, 0])
            yaw_d = yawB if clasped else yawA + np.pi / 4 + YAW_OFF + meas[3]
            push = np.array([0, 0, 6.0]) if (t >= t_reel + T_reel and not aborted) else np.zeros(3)
            TB, _ = cB(cBw, vBc, RcB, wB, pd_B + RB @ comB, vAc, np.zeros(3), yaw_d, extra_F=-push)
            Tc = np.concatenate([TA, TB]); tzc = np.array([cA.tz, cB.tz])
        T += (np.clip(Tc, 0, None) - T) * DT / D.TAU_T; tz += (tzc - tz) * DT / 0.10        # lean through j7: 0.1 s lag (est.)
        # ---------------- forces
        data.xfrc_applied[:] = 0
        def apply(b, hubs_w, axis, Ts, spins):
            tau = sum(np.cross(h - data.xipos[b], axis * f) for h, f in zip(hubs_w, Ts)) + axis * (D.Q_PER_T * (spins * Ts).sum())
            data.xfrc_applied[b, :3] += axis * Ts.sum(); data.xfrc_applied[b, 3:] += tau
        apply(bA, pA + hubsA @ RA.T, RA[:, 2], T[:8], spin)
        apply(bB, pB + hubsB @ RB.T, -RB[:, 2], T[8:], -spin)
        data.xfrc_applied[bA, 3:] += RA[:, 2] * tz[0]; data.xfrc_applied[bB, 3:] += -RB[:, 2] * tz[1]
        if D.ROUGH:
            ou += (-ou / 0.5) * DT + D.F_TURB * np.sqrt(2 * DT / 0.5) * rng.standard_normal((2, 3))
            meas += (-meas / 0.2) * DT + np.array([1e-3, 1e-3, 1e-3, np.radians(0.3)]) * np.sqrt(2 * DT / 0.2) * rng.standard_normal(4)
            data.xfrc_applied[bA, :3] += ou[0]; data.xfrc_applied[bB, :3] += ou[1]
        if clasped:
            for j in range(2):
                vAp = vA6[3:] + np.cross(wA, aA[j] - pA); vBp = vB6[3:] + np.cross(wB, aB[j] - pB)
                F = RA.T @ (K_T * (aB[j] - aA[j]) + C_T * (vBp - vAp))             # on A, in A's frame
                F[2] = np.clip(F[2], -F_AX, F_AX)
                n = np.linalg.norm(F)
                if n > F_T:
                    F *= F_T / n
                tie[j] = np.linalg.norm(F); Fw = RA @ F
                data.xfrc_applied[bA, :3] += Fw; data.xfrc_applied[bA, 3:] += np.cross(aA[j] - data.xipos[bA], Fw)
                data.xfrc_applied[bB, :3] -= Fw; data.xfrc_applied[bB, 3:] -= np.cross(aB[j] - data.xipos[bB], Fw)
        if (not locked) and (not aborted) and abs(e_ax) < S.CONE_H * 1e-3 and np.linalg.norm(e_lat) < S.CONE_CAPTURE * 1e-3 and t > t_reel:
            vrel = RA.T @ (vB6[3:] - vA6[3:])
            f = RA @ np.array([-5000.0 * e_lat[0] - 60 * vrel[0], -5000.0 * e_lat[1] - 60 * vrel[1], 0])
            data.xfrc_applied[bB, :3] += f; data.xfrc_applied[bB, 3:] += np.cross(pB - data.xipos[bB], f)
            data.xfrc_applied[bA, :3] -= f; data.xfrc_applied[bA, 3:] -= np.cross(pB - data.xipos[bA], f)
            tq = RA[:, 2] * (-6.0 * e_yaw - 0.3 * ((wB - wA) @ RA[:, 2]))
            data.xfrc_applied[bB, 3:] += tq; data.xfrc_applied[bA, 3:] -= tq
        if locked:
            pj = pA + RA @ np.array([0, 0, -GAP / 2])
            dp = RA.T @ (pB - pA) - rel_lock[0]
            Rerr = rel_lock[1].T @ (RA.T @ RB); th = 0.5 * vee(Rerr - Rerr.T)
            vj = (vB6[3:] + np.cross(wB, pj - pB)) - (vA6[3:] + np.cross(wA, pj - pA))
            F = RA @ (-K_LIN * dp) - C_LIN * vj; M = RA @ (rel_lock[1] @ (-K_ROT * th)) - C_ROT * (wB - wA)
            data.xfrc_applied[bB, :3] += F; data.xfrc_applied[bB, 3:] += M + np.cross(pj - data.xipos[bB], F)
            data.xfrc_applied[bA, :3] -= F; data.xfrc_applied[bA, 3:] -= M + np.cross(pj - data.xipos[bA], F)
            wrench = np.concatenate([RA.T @ F, RA.T @ M])
        data.ctrl[:] = stroke_d
        mujoco.mj_step(model, data)
        if k % every == 0:
            log["t"].append(t); log["qpos"].append(data.qpos.copy()); log["T"].append(T.copy()); log["phase"].append(phase); log["wrench"].append(wrench)
            log["mis"].append([e_lat[0], e_lat[1], e_ax, e_yaw, e_tilt]); log["tilt"].append(tilt); log["tie"].append(tie.copy()); log["sep_c"].append(sep_c)
            log["prop"].append(pf); log["clasped"].append(clasped)
    print(f"sim {t_end:.0f} s in {time.time()-t0:.0f} s wall")
    o = {k: np.array(v) for k, v in log.items()}
    np.savez_compressed(f"clasp4_{CASE}.npz", **o)
    summarize(o, events)


def summarize(o, events):
    t, ph, mis, T, tie = o["t"], o["phase"], o["mis"], o["T"], o["tie"]
    res = dict(case=CASE, T_ceiling=D.T_CEIL, events=events, phases={})
    for name in dict.fromkeys(ph):
        m = ph == name
        res["phases"][name] = dict(t0=float(t[m][0]), t1=float(t[m][-1]), lat_mm=float(np.hypot(mis[m, 0], mis[m, 1]).max() * 1e3),
                                   yaw_deg=float(np.abs(np.degrees(mis[m, 3])).max()), tilt_rel_deg=float(np.degrees(mis[m, 4]).max()), body_tilt_deg=float(o["tilt"][m].max()),
                                   T_max=float(T[m].max()), T_frac=float(T[m].max() / D.T_CEIL), sat=float((T[m] > D.T_CEIL - 0.05).any(1).mean()),
                                   tie_max=float(tie[m].max()), tie_sat=float((tie[m] > F_T - 0.01).any(1).mean()))
    c = o["clasped"].astype(bool)
    if c.any():
        res["clasp_s"] = float(t[c][-1] - t[c][0]); res["six_prop_s"] = float((o["prop"] < 0.5).sum() / 60.0)
        res["clasp_T_mean"] = float(T[c][:, [1, 2, 3, 5, 6, 7, 9, 10, 11, 13, 14, 15]].mean())
    json.dump(res, open(f"clasp4_{CASE}.json", "w"), indent=1)
    print("events:", json.dumps(events, default=float)[:900])
    print(f"{'phase':36s} {'t':>11s} {'lat mm':>7s} {'yaw':>6s} {'rel tilt':>8s} {'tilt':>5s} {'T max':>6s} {'%ceil':>5s} {'sat %t':>6s} {'hand N':>6s} {'hand sat %t':>11s}")
    for k, v in res["phases"].items():
        print(f"{k:36s} {v['t0']:5.1f}-{v['t1']:5.1f} {v['lat_mm']:7.2f} {v['yaw_deg']:6.2f} {v['tilt_rel_deg']:8.2f} {v['body_tilt_deg']:5.1f} {v['T_max']:6.1f} {100*v['T_frac']:5.0f} {100*v['sat']:6.0f} {v['tie_max']:6.1f} {100*v['tie_sat']:11.0f}")
    if c.any():
        print(f"clasped {res['clasp_s']:.1f} s; on 6 props per drone {res['six_prop_s']:.1f} s, mean thrust of the flying props while clasped {res['clasp_T_mean']:.1f} N")


if __name__ == "__main__":
    run()
