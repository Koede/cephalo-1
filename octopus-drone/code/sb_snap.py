import sys, numpy as np, mujoco, mjviz, render, scaleblade as S
from PIL import Image
def grid(handle, yaw, case, times, out, p=S.P, dx=0.0, eyes=(((0.0,-0.26,0.03),(0,0,0.03)),((0.26,0.0,0.03),(0,0,0.03)))):
    ims = {}
    def hook(m, d, t):
        for tt in times:
            if tt not in ims and t >= tt:
                ims[tt] = [Image.fromarray(render.render(mjviz.mj_scene(m, d).prims, render.Camera(e, g, 30), 400, 300, ss=2)) for e, g in eyes]
    r = S.run_case(handle, yaw, case, p, dx=dx, hook=hook)
    s = Image.new('RGB', (400 * len(times), 300 * len(eyes)))
    for i, tt in enumerate(times):
        for j, im in enumerate(ims.get(tt, [])): s.paste(im, (i * 400, j * 300))
    s.save(out); return r
if __name__ == "__main__":
    print(grid(sys.argv[1], float(sys.argv[2]), sys.argv[3], [float(x) for x in sys.argv[5:]], sys.argv[4]))
