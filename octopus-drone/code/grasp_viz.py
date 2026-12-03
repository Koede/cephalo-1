"""Render grasp-sim states with the full CAD (snapviz).  python3 grasp_viz.py variant obj t1 t2 ..."""
import sys
import numpy as np
from PIL import Image
import snapdigit as S
import snapviz as V
import grasp_sim as G
from geom import box, sphere, frustum
from render import Camera, render

RPOD = np.diag([1.0, -1.0, -1.0])          # pod z -> world -z (claw points down)


def obj_mesh(obj, pos, q):
    od = G.OBJECTS[obj]
    import mujoco
    R = np.zeros(9); mujoco.mju_quat2Mat(R, q); R = R.reshape(3, 3)
    if od["kind"] == "ball":
        return sphere(pos, od["r"], (0.20, 0.70, 0.35), n=28, m=16, R=R, col2=(0.12, 0.50, 0.25), checker=6)
    if od["kind"] == "cyl":
        a = R @ np.array([0, 1.0, 0])
        return frustum(pos - a * od["h"] / 2, pos + a * od["h"] / 2, od["r"], od["r"], (0.85, 0.35, 0.25), n=28, stripes=8, c2=(0.7, 0.25, 0.2))
    return box(pos, R, [2 * od["a"]] * 3, (0.30, 0.45, 0.85))


def frame(st, obj, W=960, H=540, cam=None, table=True, label=None):
    sc = V.scene(spin=0, a1=st["a1"][0], a2=st["a2"][0], u=float(np.clip(st["u"], 0, 1)), origin=st["pod"],
                 Rpod=RPOD, show_servo=True, a1s=st["a1"], a2s=st["a2"])
    sc.add(obj_mesh(obj, st["obj"], st["objq"]))
    if table and st.get("table_z", 0) > -0.04:
        tz = st.get("table_z", 0)
        sc.add(frustum(np.array([0, 0, tz - 0.06]), np.array([0, 0, tz]), 0.004, 0.004, (0.55, 0.45, 0.35), n=16))
    eye, tgt = cam or ((0.20, -0.30, 0.20), (0, 0, 0.07))
    return render(sc.prims, Camera(eye, tgt, 32), W, H, ss=2, fog=(5, 12))


if __name__ == "__main__":
    S.build_parts()
    var, obj = sys.argv[1], sys.argv[2]
    ts = [float(x) for x in sys.argv[3:]]
    _, rec, _ = G.run(var, obj, record=True)
    for t in ts:
        st = min(rec, key=lambda r: abs(r["t"] - t))
        Image.fromarray(frame(st, obj)).save(f"g_{var}_{obj}_{t:.1f}.png")
