"""Renders of the true CAD solids (handprop.assemble)."""
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import handprop as H
from geom import Scene
from render import Camera, render

COL = {"hub": (0.62, 0.64, 0.68), "saddle": (0.20, 0.55, 0.85), "grip": (0.80, 0.80, 0.78), "ring": (0.95, 0.60, 0.15), "fork": (0.35, 0.65, 0.40),
       "stand": (0.45, 0.47, 0.52), "hw_motor": (0.16, 0.16, 0.18), "hw_nut": (0.75, 0.75, 0.78), "hw_tube": (0.78, 0.80, 0.84),
       "hw_guide": (0.78, 0.80, 0.84), "hw_rod": (0.78, 0.80, 0.84)}


def prims(m, col, z0=0.11):
    me = m.to_mesh()
    V = np.asarray(me.vert_properties)[:, :3].astype(float) * 1e-3 + [0, 0, z0]
    F = np.asarray(me.tri_verts).astype(np.int64)
    return V, F, np.tile(np.asarray(col, float), (len(F), 1))


def scene(pads_pink=True, **kw):
    Pp = H.parts()
    A = H.assemble(**kw)
    sc = Scene()
    for n, m in A.items():
        if n[0] == "s" and n[1].isdigit():
            continue
        key = next((k for k in COL if n.startswith(k)), None)
        sc.add(prims(m, COL.get(key, (0.8, 0.8, 0.8))))
    lag = kw.get("lag", 0.0); curl = kw.get("curl", 0.0); spin = kw.get("spin", 0.0)
    cu = np.broadcast_to(np.asarray(curl, float).reshape(-1, 1) if np.ndim(curl) == 1 else np.asarray(curl, float), (4, H.NJ))
    Rs = H.T(H.rot([0, 0, 1], spin))
    for k in range(4):
        for j, M in enumerate(H.scale_frames(k, H.LAGS[k] * lag, cu[k])):
            sc.add(prims(H.app(Pp[f"scale{j + 1:02d}"], Rs @ M), (0.93, 0.93, 0.90) if j % 2 == 0 else (0.86, 0.87, 0.85)))
            sc.add(prims(H.app(Pp[f"pad{j + 1:02d}"], Rs @ M), (0.86, 0.42, 0.50)), same=True)
    return sc


if __name__ == "__main__":
    W, Hh = 800, 560
    graded = [[30, 30, 28, 26, 24, 22, 20, 18, 16, 14]] * 4
    shots = [("Flight: blades radial, joints butted straight", dict(), (0.26, -0.30, 0.30), (0, 0, 0.10), 34),
             ("Stopped: blades swung into a hand (two against two)", dict(lag=1.0), (0.26, -0.30, 0.30), (0, 0, 0.10), 34),
             ("Rings pulled 20 mm: fingers curling (CAD pose)", dict(lag=1.0, curl=graded, pullA=20, pullB=20), (0.20, -0.26, 0.20), (0, 0, 0.12), 34),
             ("Close-up: hub, lag pins, grips, scales, pads", dict(lag=0.0, stand=False), (0.075, -0.085, 0.165), (0.018, 0.012, 0.113), 30)]
    fb = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 20)
    sheet = Image.new("RGB", (2 * W, 2 * Hh))
    for i, (title, kw, eye, tgt, fov) in enumerate(shots):
        img = Image.fromarray(render(scene(**kw).prims, Camera(eye, tgt, fov), W, Hh, ss=2, fog=(4, 12)))
        d = ImageDraw.Draw(img); d.rectangle([0, 0, W, 34], fill=(255, 255, 255)); d.text((10, 6), title, font=fb, fill=(20, 20, 30))
        sheet.paste(img, ((i % 2) * W, (i // 2) * Hh))
    sheet.save("handprop_cad.png")
