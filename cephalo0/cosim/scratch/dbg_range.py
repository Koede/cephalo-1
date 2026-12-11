import sys, os
sys.path.insert(0, "/home/user/cephalo-1/cephalo0/cosim")
from cs import world, fw
import numpy as np, mujoco
w = world.World(aero=False, seed=1, record_every_us=20000)
w.run(1.0)
print("ground: plant range", w.sens["range"], "flow", w.sens["flow"]["valid"], "sb tel", [int(x) for x in w.sb.telemetry()[:12]])
p = w.p
for k in range(3): p.d.qpos[k] += 0.0
p.d.qpos[2] += 0.45; mujoco.mj_forward(p.m, p.d)
for i in range(12):
    w.run(0.05)
    tr = w.truth()
    print(f"t={w.t_us*1e-6:.2f} z_belly={tr['pos'][2]-0.15:.3f} plant range={w.sens['range']['m']:.3f} sb tel={[int(x) for x in w.sb.telemetry()[:12]]} hal={w.sb.hal_stats()[:8]}")
