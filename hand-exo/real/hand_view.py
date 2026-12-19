"""Quick views of a manifold or dict of colored manifolds with the project rasterizer. Units mm in, metres to renderer."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "cephalo2"))
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import render as RD
S = 0.01; LIFT = 90.0
def prims(items):
    out = []; pid = 20
    for m, col in items:
        me = m.to_mesh(); V = np.asarray(me.vert_properties)[:, :3].copy(); V[:, 2] += LIFT; V *= S
        F = np.asarray(me.tri_verts).astype(np.int64)
        if len(F) == 0: continue
        pid += 1; out.append((V, F, np.tile(np.asarray(col, float), (len(F), 1)), pid))
    return out
def shot(items, eye, target, path, title="", fov=30.0, W=1400, H=1000):
    e = np.asarray(eye, float).copy(); t = np.asarray(target, float).copy(); e[2] += LIFT; t[2] += LIFT
    cam = RD.Camera(e * S, t * S, fov)
    img = Image.fromarray(RD.render(prims(items), cam, W, H, ss=2, fog=(30.0, 120.0)))
    if title:
        d = ImageDraw.Draw(img); d.rectangle([0, 0, W, 48], fill=(255, 255, 255))
        d.text((14, 11), title, fill=(20, 20, 20), font=ImageFont.load_default(size=22))
    img.save(path); print(path)
