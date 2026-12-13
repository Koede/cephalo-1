"""Calibration of the flight controller constants from the assembled MuJoCo robot (physics/mjcf/cephalo0_phys.xml).   python3 identify.py   (about 20 s)

What is computed (nothing here moves the robot; a scratch MjData at the deployed pose is used for geometry and mass, exactly like AeroMJ.calibrate):
  1. mass, centre of gravity, transverse inertia about the CG, spin inertia of rotor A and B about the mast, yaw inertia of the fixed body, and the stage masses (steering authority),
  2. the aero Jacobian J = d[thrust, yaw moment on the body] / d[OmA, OmB] and the hover speeds at the real mass, from AeroMJ (the MuJoCo blade-segment aero) with the blades at the deployed pose,
  3. the same two numbers from flight/aero.py Pair (the flight study model) for the same speeds: the validation of AeroMJ.
Result: flight2/identified.json.   Stage 6: blade frames from the rev 6 CAD (incidence 16.0 deg from the canted exit hinges, rev6/cephalo0-rev6.md), not the 18 deg of the flight study.
"""
import os, sys, json, math
import numpy as np
import mujoco
HERE = os.path.dirname(os.path.abspath(__file__)); PHYS = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, PHYS)
import plant as PL
import aero_mj
FLIGHT = os.path.abspath(os.path.join(PHYS, "..", "flight"))
sys.path.insert(0, FLIGHT)
G = 9.81


def deployed_data(m):
    d = mujoco.MjData(m)
    for g in "AB":
        for k in aero_mj.ARMS[g]:
            for j, deg in aero_mj.NOMINAL[g].items():
                jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"a{k}_j{j}")
                if jid >= 0: d.qpos[m.jnt_qposadr[jid]] = math.radians(deg)
    mujoco.mj_forward(m, d)
    return d


def descendants(m, b):
    out = {b}
    for i in range(m.nbody):
        p = m.body_parentid[i]
        if i != 0 and p in out: out.add(i)
    changed = True
    while changed:
        changed = False
        for i in range(1, m.nbody):
            if m.body_parentid[i] in out and i not in out: out.add(i); changed = True
    return out


def inertia_about(m, d, bodies, point, axis=None):
    I = np.zeros((3, 3)); mass = 0.0
    for b in bodies:
        mb = m.body_mass[b]
        if mb <= 0: continue
        R = d.ximat[b].reshape(3, 3); Iw = R @ np.diag(m.body_inertia[b]) @ R.T
        r = d.xipos[b] - point
        I += Iw + mb * (np.dot(r, r) * np.eye(3) - np.outer(r, r)); mass += mb
    return I, mass


def main(extra_mass=0.25, which="plan"):
    import aero as AERO
    pol = aero_mj.plan_polar() if which == "plan" else AERO.POLAR_STUDY
    p = PL.RobotPlant(aero=True, incidence_deg=-1.0, extra_mass_kg=extra_mass, polar=pol)      # stage 6: CAD frames of rev 6 (16.0 deg)
    m = p.m; d = deployed_data(m)
    out = {"extra_mass_kg": extra_mass}
    allb = list(range(1, m.nbody))
    mass = float(sum(m.body_mass[b] for b in allb))
    cg = sum(m.body_mass[b] * d.xipos[b] for b in allb) / mass
    I_cg, _ = inertia_about(m, d, allb, cg)
    out["mass_kg"] = mass; out["cg_m"] = cg.tolist(); out["I_cg"] = I_cg.tolist()
    out["I_t_kgm2"] = float(0.5 * (I_cg[0, 0] + I_cg[1, 1])); out["I_z_kgm2"] = float(I_cg[2, 2])
    RA = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "rotorA"); RB = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "rotorB")
    for nm, b in (("A", RA), ("B", RB)):
        ds = descendants(m, b); I, ms = inertia_about(m, d, ds, np.array([0.0, 0.0, d.xipos[b][2]]))
        out[f"I_{nm}_mast"] = float(I[2, 2]); out[f"m_{nm}"] = float(ms)
    fixed = set(allb) - descendants(m, RA) - descendants(m, RB)
    I, ms = inertia_about(m, d, fixed, np.array([0.0, 0.0, 0.0])); out["I_body_yaw"] = float(I[2, 2]); out["m_body"] = float(ms)
    # stage masses and axes
    for nm, jn in (("X", "slideX"), ("Y", "slideY")):
        jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, jn); b = m.jnt_bodyid[jid]
        ms = float(sum(m.body_mass[i] for i in descendants(m, b)))
        out[f"stage{nm}_mass_kg"] = ms; out[f"stage{nm}_axis"] = m.jnt_axis[jid].tolist(); out[f"stage{nm}_cg_per_mm_slide"] = ms / mass
    out["steer_slide_travel_mm"] = 40.0 * math.sin(0.86552) * 1.0
    # ---- aero Jacobian at the deployed pose
    ae = p.aero
    def loads(OmA, OmB, z=50.0):
        dd = deployed_data(m)
        dd.qvel[p.d_adr("hingeA")] = OmA; dd.qvel[p.d_adr("hingeB")] = -OmB          # rotor B turns -z
        mujoco.mj_fwdVelocity(m, dd)
        ae.v_state = {"A": None, "B": None}
        for it in range(40):                                                          # dynamic inflow state to steady: apply repeatedly with dt = 5 tau
            o = ae.apply(dd, dd.qvel[p.d_adr("hingeA")], dd.qvel[p.d_adr("hingeB")], dt=0.05, z_floor=-z)
        return o
    def TM(OmA, OmB):
        o = loads(OmA, OmB)
        return np.array([o["A"]["T"] + o["B"]["T"], o["A"]["Mz"] + o["B"]["Mz"]]), o
    W = mass * G
    # Newton for T = W and net body yaw moment 0
    x = np.array([165.0, 189.0])
    for it in range(8):
        f, _ = TM(*x); r = f - np.array([W, 0.0])
        J = np.zeros((2, 2)); h = 0.5
        for j in range(2):
            dx = np.zeros(2); dx[j] = h
            J[:, j] = (TM(*(x + dx))[0] - TM(*(x - dx))[0]) / (2 * h)
        x = x - np.linalg.solve(J, r)
        if np.linalg.norm(r) < 1e-3: break
    f, o = TM(*x)
    out["hover_rad_s"] = x.tolist(); out["hover_rpm"] = (x * 30 / math.pi).tolist(); out["J_thrust_yaw_per_OmAB"] = J.tolist(); out["weight_N"] = W
    out["T_A_N"] = o["A"]["T"]; out["T_B_N"] = o["B"]["T"]; out["Mz_A"] = o["A"]["Mz"]; out["Mz_B"] = o["B"]["Mz"]
    out["mix_inverse"] = np.linalg.inv(J).tolist()
    # ---- validation against the flight-study aero model for the same speeds
    sys.path.insert(0, FLIGHT)
    import aero
    P = aero.Pair(n_sub=2, kappa=0.7, pitch_deg=16.0, tip_scale=aero.HINGE_SCALE, polar=pol)
    oA, oB = P.hover(x[0], x[1])
    out["study_aero"] = dict(T_A=float(oA["T"]), T_B=float(oB["T"]), Q_A=float(oA["Q"]), Q_B=float(oB["Q"]))
    out["mj_vs_study_thrust_pct"] = [100 * (o["A"]["T"] / oA["T"] - 1), 100 * (o["B"]["T"] / oB["T"] - 1)]
    # added after the first stage 6 test run (the line above came out +7.4 % on A, limit 6 %): the same comparison with the study chord in AeroMJ
    # (fixed 16.0 deg on a horizontal chord, incidence_deg = 16.0).  It separates the implementation from the rev 6 CAD frame geometry.
    p16 = PL.RobotPlant(aero=True, incidence_deg=16.0, extra_mass_kg=extra_mass, polar=pol); m16 = p16.m
    dd = deployed_data(m16); dd.qvel[p16.d_adr("hingeA")] = x[0]; dd.qvel[p16.d_adr("hingeB")] = -x[1]; mujoco.mj_fwdVelocity(m16, dd)
    p16.aero.v_state = {"A": None, "B": None}
    for it in range(40): o16 = p16.aero.apply(dd, dd.qvel[p16.d_adr("hingeA")], dd.qvel[p16.d_adr("hingeB")], dt=0.05, z_floor=-50.0)
    out["mj_fixed16_vs_study_thrust_pct"] = [100 * (o16["A"]["T"] / oA["T"] - 1), 100 * (o16["B"]["T"] / oB["T"] - 1)]
    out["note"] = "AeroMJ evaluated statically at the deployed pose (blade joints at the CAD stops, rotor speeds as set), 40 inflow iterations, no ground; Pair.hover from flight/aero.py with 16 deg incidence (rev 6 CAD frames in the plant; the study Pair uses its own radii, so a few percent of difference is geometry)"
    out["polar"] = which
    json.dump(out, open(os.path.join(HERE, "identified.json" if which == "plan" else "identified_study_polar.json"), "w"), indent=1)
    for k, v in out.items():
        if not isinstance(v, (list, dict)) or k in ("hover_rpm", "mj_vs_study_thrust_pct", "study_aero", "J_thrust_yaw_per_OmAB", "cg_m"): print(k, v)
    return out


if __name__ == "__main__":
    main(which="study"); main(which="plan")
