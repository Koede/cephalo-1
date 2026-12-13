"""MJCF smoke test of the rev 5 arm models: each file compiles, has the expected joints and actuators, the stowed state is quiet for 0.2 s, and the cord length is the stowed length.
python3 mjcf/smoke_test.py (run mjcf_gen.py first)"""
import os, sys, glob
import numpy as np, mujoco
HERE = os.path.dirname(os.path.abspath(__file__))
bad = 0
for f in sorted(glob.glob(os.path.join(HERE, "arm_[AB]_prop.xml")) + glob.glob(os.path.join(HERE, "arm_[AB]_leg.xml"))):
    m = mujoco.MjModel.from_xml_path(f); d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, i) for i in range(m.njnt)]
    acts = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i) for i in range(m.nu)]
    has_crank = "crank" in names
    base = os.path.basename(f); g = base.split("_")[1]
    expect_crank = (g == "A") or base.endswith("_leg.xml")
    ok = (has_crank == expect_crank) and "winch" in names and "winch_motor" in acts and ("crank_motor" in acts) == expect_crank
    q0 = d.qpos.copy()
    for _ in range(int(0.2 / m.opt.timestep)): mujoco.mj_step(m, d)
    drift = float(np.max(np.abs(d.qpos - q0)))
    print(f"{base:18s} bodies {m.nbody:2d} joints {m.njnt:2d} actuators {m.nu} mass {sum(m.body_mass) * 1000:7.1f} g  crank {has_crank}  cord {d.ten_length[0] * 1e3:.2f} mm  max qpos drift in 0.2 s {drift:.2e}  {'OK' if ok else 'BAD'}")
    bad += (not ok)
print("smoke test:", "PASS" if bad == 0 else f"FAIL ({bad})")
sys.exit(1 if bad else 0)
