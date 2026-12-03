"""Renders of the Cephalo-3 concept mockup (cephalo3_mockup.py) with the project's rasterizer (../cephalo2/render.py), life size.
python3 cephalo3_render.py -> cephalo3_ball.png, cephalo3_propeller.png, cephalo3_leg.png, cephalo3_modes.png"""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(os.path.dirname(HERE), "cephalo2"))
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import render as RD
import cephalo3_mockup as C

S = 0.001
COL = dict(shell=[0.80, 0.82, 0.85], eye=[0.08, 0.10, 0.14], arm=[0.92, 0.50, 0.16], arm2=[0.80, 0.40, 0.12])
N = C.numbers(); R = C.P["R"]
# height of the sphere centre above the ground in each mode
LIFT = dict(ball=R, propeller=R + 350.0, leg=R + N["leg_ground_clearance_mm"])
TITLE = dict(ball="Ball mode: arms stowed in their slots",
             propeller="Propeller mode: arms level from the equator",
             leg="Leg mode: arms curl down to feet")


def prims(mode):
    out = []; pid = 20
    for n, m in C.assembly(mode).items():
        me = m.to_mesh(); V = np.asarray(me.vert_properties)[:, :3].copy(); V[:, 2] += LIFT[mode]; V *= S
        F = np.asarray(me.tri_verts).astype(np.int64)
        c = COL["shell"] if n == "shell" else COL["eye"] if n == "eye" else COL["arm" if int(n.split("seg")[1]) % 2 == 0 else "arm2"]
        pid += 1; out.append((V, F, np.tile(np.asarray(c, float), (len(F), 1)), pid))
    return out


def shot(mode, W=900, H=820):
    z = LIFT[mode] * S
    cam = RD.Camera([1.25, -0.55, z + 0.55], [0.0, 0.0, z - 0.03], 34.0)
    img = Image.fromarray(RD.render(prims(mode), cam, W, H, ss=2, fog=(4.0, 12.0)))
    d = ImageDraw.Draw(img); d.rectangle([0, 0, W, 44], fill=(255, 255, 255))
    d.text((14, 10), TITLE[mode], fill=(20, 20, 20), font=ImageFont.load_default(size=22))
    img.save(os.path.join(HERE, f"cephalo3_{mode}.png")); print(mode)
    return img


if __name__ == "__main__":
    ims = [shot(m) for m in ("ball", "propeller", "leg")]
    strip = Image.new("RGB", (sum(i.width for i in ims), ims[0].height), "white")
    x = 0
    for i in ims:
        strip.paste(i, (x, 0)); x += i.width
    strip.save(os.path.join(HERE, "cephalo3_modes.png"))
