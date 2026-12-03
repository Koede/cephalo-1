"""Renders of the key-hub CAD solids (keyhub.assemble)."""
import sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import keyhub as K
import handprop as H
from geom import Scene
from render import Camera, render

COL = {"hub": (0.62, 0.64, 0.68), "saddle": (0.20, 0.55, 0.85), "grip": (0.80, 0.80, 0.78), "cage": (0.30, 0.42, 0.62), "hoop": (0.22, 0.30, 0.46),
       "key_T": (0.95, 0.60, 0.15), "key_S": (0.35, 0.72, 0.40), "shoe": (0.85, 0.22, 0.22), "stand": (0.45, 0.47, 0.52),
       "hw_motor": (0.16, 0.16, 0.18), "hw_nut": (0.75, 0.75, 0.78), "hw_tube": (0.78, 0.80, 0.84), "hw_rod": (0.78, 0.80, 0.84),
       "hw_cscrew": (0.1, 0.1, 0.1), "hw_hscrew": (0.1, 0.1, 0.1), "hw_kscrew": (0.1, 0.1, 0.1), "cord_t": (0.98, 0.95, 0.4), "cord_s": (0.5, 1.0, 0.6)}


def prims(m, col, z0=0.11):
    me = m.to_mesh()
    V = np.asarray(me.vert_properties)[:, :3].astype(float) * 1e-3 + [0, 0, z0]
    F = np.asarray(me.tri_verts).astype(np.int64)
    return V, F, np.tile(np.asarray(col, float), (len(F), 1))


def scene(hide=(), **kw):
    Pp = K.parts()
    A = K.assemble(**kw)
    sc = Scene()
    for n, m in A.items():
        if (n[0] == "s" and n[1].isdigit()) or n.startswith(hide):
            continue
        key = next((k for k in COL if n.startswith(k)), None)
        sc.add(prims(m, COL.get(key, (0.8, 0.8, 0.8))))
    if "blades" in hide:
        return sc
    pos = dict({n: 0 for n in K.KEYS}, **(kw.get("pos") or {}))
    lag = K.lag_of(pos)
    spin = kw.get("spin", 0.0) - (kw.get("unlock", 0.0) * K.DELTA if kw.get("sel") else 0.0)
    Rs = H.T(H.rot([0, 0, 1], spin))
    for k in range(4):
        cu = K.free_curl(K.travel(f"T{k}", pos[f"T{k}"]))
        for j, M in enumerate(H.scale_frames(k, H.LAGS[k] * lag[k], cu)):
            sc.add(prims(H.app(Pp[f"scale{j + 1:02d}"], Rs @ M), (0.93, 0.93, 0.90) if j % 2 == 0 else (0.86, 0.87, 0.85)))
            sc.add(prims(H.app(Pp[f"pad{j + 1:02d}"], Rs @ M), (0.86, 0.42, 0.50)), same=True)
    return sc


SHOTS = [
    ("Under the hub: cage, 4 tendon keys (orange), 2 spread keys (green), one shoe (red)", dict(cords=True, hide=("blades", "grip")),
     (0.105, -0.115, 0.085), (0.0, 0.0, 0.088), 30),
    ("Setting a finger: shoe holds key T3 at tooth 7, wrist turned 3.4 deg, teeth unmeshed", dict(spin=-K.KEYS["T3"], pos=dict(SA=2, SB=1, T3=7), sel="T3", unlock=1.0, over=K.OVER, shoe_on=True, cords=True, hide=("blades", "grip", "stand")),
     (0.125, -0.105, 0.105), (0.020, 0.0, 0.082), 30),
    ("Peace sign: pair A at the V tooth and straight, pair B curled (keys latched, shoe parked)", dict(pos=K.POSES["peace"]), (0.27, -0.20, 0.33), (0.025, 0, 0.115), 27),
    ("Point: finger 0 straight, three fingers curled", dict(pos=K.POSES["point"]), (0.27, -0.20, 0.33), (0.025, 0, 0.115), 27),
]

if __name__ == "__main__":
    W, Hh = 800, 560
    fb = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 15)
    only = [int(a) for a in sys.argv[1:]] or range(len(SHOTS))
    sheet = Image.new("RGB", (2 * W, 2 * Hh))
    for i in only:
        title, kw, eye, tgt, fov = SHOTS[i]
        img = Image.fromarray(render(scene(**kw).prims, Camera(eye, tgt, fov), W, Hh, ss=2, fog=(4, 12)))
        d = ImageDraw.Draw(img); d.rectangle([0, 0, W, 30], fill=(255, 255, 255)); d.text((8, 6), title, font=fb, fill=(20, 20, 30))
        img.save(f"kh_shot{i}.png")
        sheet.paste(img, ((i % 2) * W, (i // 2) * Hh))
    if len(list(only)) == len(SHOTS):
        sheet.save("keyhub_cad.png")
