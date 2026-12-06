import sys
sys.path.insert(0, "/home/user/cephalo-1/cephalo0/cosim")
from cs import world, fw
import numpy as np
w = world.World(aero=False, seed=1, record_every_us=20000)
orig = w.sync_inputs
def patched(first=False):
    orig(first)
    w.sb.lib.cx_tof_set(w.sb.p, 1000, 0, 1)
w.sync_inputs = patched
w.run(1.0)
r = []
for i in range(40):
    w.run(0.05); d = w.sb.sb_dbg(); r.append(d)
    if i % 4 == 0: print([round(x, 3) for x in d])
a = np.array(r); print("range_m mean", a[:, 0].mean(), "std", a[:, 0].std(), "min", a[:, 0].min(), "acc z mean", a[:, 4].mean(), "acc x std", a[:, 2].std())
