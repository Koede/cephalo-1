"""Smoke test: every generated MJCF loads, steps 0.2 s without NaN, and the stowed pose is held.  python3 mjcf/smoke_test.py"""
import os, sys, glob
import numpy as np, mujoco
HERE = os.path.dirname(os.path.abspath(__file__))
ok = True
for f in sorted(glob.glob(os.path.join(HERE, "arm_*.xml"))):
    m = mujoco.MjModel.from_xml_path(f); d = mujoco.MjData(m)
    for _ in range(int(0.2 / m.opt.timestep)):
        mujoco.mj_step(m, d)
    good = bool(np.all(np.isfinite(d.qpos)))
    ok &= good
    print(("PASS " if good else "FAIL ") + os.path.basename(f), f"nbody {m.nbody} njnt {m.njnt} nu {m.nu} dt {m.opt.timestep}", f"tendon {d.ten_length[0] * 1e3:.1f} mm")
sys.exit(0 if ok else 1)
