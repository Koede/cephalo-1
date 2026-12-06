"""Cord length versus joint angle: MuJoCo tendon geometry (wrap cylinders at the lever radius) against the hand calculation dL = -lever x dq.
Joint angles are set by hand ONLY in this kinematic check (mj_forward); no dynamics.  Writes tendon_check.json."""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np, mujoco
import arms_common as AC, arms_cad as CD, mjcf_gen as G


def run(verbose=True):
    res = {}
    for g in "AB":
        xml, L0 = G.build(g, "prop", spin=False, name=f"arm_{g}_tendon_check", j3_stop=False)
        m = mujoco.MjModel.from_xml_path(os.path.join(G.HERE, "mjcf", f"arm_{g}_tendon_check.xml"))
        d = mujoco.MjData(m)
        cps = CD.cord_points(g)
        mujoco.mj_forward(m, d); Lref = float(d.ten_length[0])
        res[g] = {"L_stowed_mm": Lref * 1e3, "joints": {}}
        for j in sorted(cps):
            jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"j{j}")
            lo, hi = m.jnt_range[jid]
            lever = cps[j]["lever"]
            qs = np.linspace(0, math.degrees(lo) if abs(lo) < 3 else lo, 7)  # range is in rad (model loaded in radians)
            rows = []
            for q in np.linspace(0, lo, 7):
                d.qpos[:] = m.qpos0; d.qpos[m.jnt_qposadr[jid]] = q
                mujoco.mj_forward(m, d)
                dL = (float(d.ten_length[0]) - Lref) * 1e3
                hand = -lever * q
                rows.append((math.degrees(q), dL, hand))
            err = max(abs(r[1] - r[2]) for r in rows)
            res[g]["joints"][j] = dict(lever_mm=lever, kind=AC.group(g)[2][j]["kind"], q_end_deg=rows[-1][0], dL_engine_mm=rows[-1][1], dL_hand_mm=rows[-1][2], max_err_mm=err,
                                       rows=[list(map(float, r)) for r in rows])
            if verbose:
                print(f"  arm {g} joint {j} ({res[g]['joints'][j]['kind']:9s}) lever {lever:5.2f}: at q={rows[-1][0]:7.1f} deg engine dL {rows[-1][1]:6.2f} mm, hand {rows[-1][2]:6.2f} mm, max err {err:.2f} mm")
        # all joints together in the propeller pose and the leg pose
        for mode in ("propeller", "leg"):
            dl = AC.deltas_mine(g, mode)
            d.qpos[:] = m.qpos0
            for j in sorted(cps):
                jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"j{j}")
                d.qpos[m.jnt_qposadr[jid]] = math.radians(dl[j])
            # joints without a cord (rigid in this chain) are not joints in the model
            mujoco.mj_forward(m, d)
            dL = (float(d.ten_length[0]) - Lref) * 1e3
            hand = sum(-cps[j]["lever"] * math.radians(dl[j]) for j in cps)
            res[g][f"pose_{mode}"] = dict(dL_engine_mm=dL, dL_hand_mm=hand)
            if verbose:
                print(f"  arm {g} pose {mode:9s}: engine dL {dL:6.2f} mm, hand {hand:6.2f} mm")
    json.dump(res, open(os.path.join(HERE, "tendon_check.json"), "w"), indent=1)
    return res


if __name__ == "__main__":
    run()
