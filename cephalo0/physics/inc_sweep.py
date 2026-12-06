"""Hover trim of the assembled rev 6 robot versus blade incidence, from the MuJoCo blade-segment aero (AeroMJ) on the deployed CAD pose, no ground effect.
Newton on (OmA, OmB) for thrust = weight (5.26 kg incl. the 0.25 kg margin) and zero net yaw moment on the body, as flight2/identify.py.
Rows: fixed pitch INC on a horizontal chord (flight-study frame, the pose is the rev 6 pose) and the CAD frames (true: the incidence of the canted hinge is in the segment frames, INC = -1).
python3 inc_sweep.py  -> out/inc_sweep.json (about 2 min)"""
import os, sys, json, math, time
import numpy as np, mujoco
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, "flight2"))
import plant as PL, aero_mj, identify as ID
G = 9.81


def trim(inc, mass=5.26):
    p = PL.RobotPlant(aero=True, incidence_deg=inc, extra_mass_kg=0.25, polar=aero_mj.plan_polar())
    m = p.m; ae = p.aero
    W = float(sum(m.body_mass[1:])) * G
    def TM(OmA, OmB):
        dd = ID.deployed_data(m); dd.qvel[p.d_adr("hingeA")] = OmA; dd.qvel[p.d_adr("hingeB")] = -OmB
        mujoco.mj_fwdVelocity(m, dd); ae.v_state = {"A": None, "B": None}
        for it in range(40): o = ae.apply(dd, dd.qvel[p.d_adr("hingeA")], dd.qvel[p.d_adr("hingeB")], dt=0.05, z_floor=-50.0)
        return np.array([o["A"]["T"] + o["B"]["T"], o["A"]["Mz"] + o["B"]["Mz"]]), o
    x = np.array([170.0, 196.0])
    for it in range(14):
        f, o = TM(*x); r = f - np.array([W, 0.0])
        if np.linalg.norm(r) < 2e-3: break
        J = np.zeros((2, 2)); h = 0.5
        for j in range(2):
            dx = np.zeros(2); dx[j] = h; J[:, j] = (TM(*(x + dx))[0] - TM(*(x - dx))[0]) / (2 * h)
        x = x - 0.8 * np.linalg.solve(J, r); x = np.clip(x, 60, 420)
    f, o = TM(*x)
    # torque on each rotor = -Mz of its own aero load about its hub (positive = air resists)
    return dict(inc=inc, weight_N=W, rpmA=float(x[0] * 30 / math.pi), rpmB=float(x[1] * 30 / math.pi), TA=float(o["A"]["T"]), TB=float(o["B"]["T"]), QA=float(abs(o["A"]["Mz"])), QB=float(abs(o["B"]["Mz"])), resid=float(np.linalg.norm(f - np.array([W, 0.0]))))


if __name__ == "__main__":
    rows = []
    for inc in ([float(a) for a in sys.argv[1:]] if len(sys.argv) > 1 else [-1, 0, 8, 10, 12, 14, 16, 18]):
        t0 = time.time(); r = trim(inc); r["frac_of_3.6"] = max(r["QA"], r["QB"]) / 3.6; rows.append(r)
        print("inc %5.1f: rpm %.0f / %.0f  Q %.3f / %.3f N m (%.0f %% of 3.6)  T %.1f + %.1f N  resid %.3f  (%.0f s)" % (inc, r["rpmA"], r["rpmB"], r["QA"], r["QB"], 100 * r["frac_of_3.6"], r["TA"], r["TB"], r["resid"], time.time() - t0), flush=True)
        json.dump(rows, open(os.path.join(HERE, "out", "inc_sweep.json"), "w"), indent=1)
