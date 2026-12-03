import sys, mujoco, numpy as np, mjviz, fiddlehead as F
def snaps(handle, case, design, times, tag, D=None, eye=(0.05, -0.20, 0.06), tgt=(0.0, 0, 0.025), dx=0.0):
    cap = {}
    orig = mujoco.mj_step
    def st(m, d):
        orig(m, d)
        for t in times:
            if t not in cap and d.time >= t:
                cap[t] = 1
                mjviz.snap(m, d, f"fh_{tag}_{t:.2f}.png", eye, tgt, W=640, H=400)
    mujoco.mj_step = st
    try:
        r = F.run_case(handle, case, design, dx=dx, D=D)
    finally:
        mujoco.mj_step = orig
    return r
if __name__ == "__main__":
    print(snaps(sys.argv[1], sys.argv[2], sys.argv[3], [float(x) for x in sys.argv[4:]], sys.argv[3]))
