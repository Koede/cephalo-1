"""Render shovel-bench states with the CAD."""
import sys
import numpy as np
from PIL import Image
import mujoco
import snapdigit as S
import snapviz as V
import shovel_bench as B
from geom import frustum, merge
from render import Camera, render


def handle_mesh(h, pos, q, L=0.30):
    R = np.zeros(9); mujoco.mju_quat2Mat(R, q); R = R.reshape(3, 3)
    ax = R[:, 0]
    L = h.get("L", L)
    if h["kind"] == "round":
        return frustum(pos - ax * L / 2, pos + ax * L / 2, h["r"], h["r"], (0.70, 0.52, 0.30), n=28, stripes=10, c2=(0.62, 0.45, 0.25))
    a, b = h["a"], h["b"]; r = min(a, b)
    off = (R[:, 1] * (a - r)) if a >= b else (R[:, 2] * (b - r))
    return merge([frustum(pos + s * off - ax * L / 2, pos + s * off + ax * L / 2, r, r, (0.70, 0.52, 0.30), n=24) for s in (-1, 1, 0)])


def frame(st, handle, yaw, W=960, H=540, cam=((0.16, -0.20, 0.10), (0, 0, 0.025))):
    Rp = S.rotm([0, 0, 1], np.radians(yaw)) @ np.diag([1.0, -1, -1])
    sc = V.scene(spin=0, a1=st["a1"][0], a2=st["a2"][0], u=float(np.clip(st["u"], 0, 1)), origin=st["pod"], Rpod=Rp,
                 show_servo=False, a1s=st["a1"], a2s=st["a2"])
    p = np.array(st["obj"]); p[2] = max(p[2], 0.02)
    sc.add(handle_mesh(B.HANDLES[handle], p, st["objq"]))
    return render(sc.prims, Camera(*cam, 34), W, H, ss=2, fog=(5, 12))


if __name__ == "__main__":
    S.build_parts()
    handle, yaw, case, design = sys.argv[1], float(sys.argv[2]), sys.argv[3], sys.argv[4]
    _, rec = B.run_case(handle, yaw, case, design, record=True)
    for t in map(float, sys.argv[5:]):
        st = min(rec, key=lambda r: abs(r["t"] - t))
        print(t, [round(a) for a in st["a1"]], [round(a) for a in st["a2"]], np.round(st["obj"] * 1e3, 1))
        Image.fromarray(frame(st, handle, yaw)).save(f"sh_{handle}_{int(yaw)}_{design}_{t:.1f}.png")
