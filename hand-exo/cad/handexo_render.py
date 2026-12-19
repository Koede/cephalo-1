"""Renders of the Pointer Half-Gauntlet with the project rasterizer (cephalo2/render.py). python3 handexo_render.py"""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "cephalo2"))
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import render as RD
import handexo_cad as C

S = 0.01; LIFT = 45.0
COL = dict(body=[0.93, 0.74, 0.62], shell=[0.78, 0.80, 0.84], pad=[0.20, 0.22, 0.25], battery=[0.80, 0.18, 0.15], electronics=[0.15, 0.55, 0.30],
           motor=[0.50, 0.30, 0.70], module=[0.15, 0.45, 0.85], tool=[0.95, 0.55, 0.12], steel=[0.65, 0.67, 0.72])
HAND_PARTS = ("forearm", "hand_back", "hand_index", "hand_middle", "hand_ring", "hand_little", "hand_thumb")


def prims(A, hide=(), cut=None, hand_col=None, lift=LIFT):
    out = []; pid = 20
    for n, (m, g, k) in A.items():
        if n in hide:
            continue
        if cut is not None:
            m = m ^ cut
            if m.is_empty(): continue
        me = m.to_mesh(); V = np.asarray(me.vert_properties)[:, :3].copy(); V[:, 2] += lift; V *= S
        F = np.asarray(me.tri_verts).astype(np.int64)
        if len(F) == 0: continue
        c = COL[k] if not (hand_col is not None and n in HAND_PARTS) else hand_col
        if n.startswith("laser_diode") : c = [1.0, 0.1, 0.1]
        pid += 1; out.append((V, F, np.tile(np.asarray(c, float), (len(F), 1)), pid))
    return out


def shot(A, eye, target, name, title, fov=30.0, W=1400, H=1000, **kw):
    e = np.asarray(eye, float).copy(); t = np.asarray(target, float).copy(); e[2] += LIFT; t[2] += LIFT
    cam = RD.Camera(e * S, t * S, fov)
    img = Image.fromarray(RD.render(prims(A, **kw), cam, W, H, ss=2, fog=(30.0, 120.0)))
    d = ImageDraw.Draw(img); d.rectangle([0, 0, W, 48], fill=(255, 255, 255))
    d.text((14, 11), title, fill=(20, 20, 20), font=ImageFont.load_default(size=22))
    img.save(os.path.join(HERE, name)); print(name)


def moved(A, dz=0.0, names=()):
    B = dict(A)
    for n in names:
        if n in B:
            m, g, k = B[n]; B[n] = (m.translate((0, 0, dz)), g, k)
    return B


if __name__ == "__main__":
    Ast = C.posed(C.assembly(0.0, "driver"), 60.0)                 # finger curled 60 deg: tendon has pulled the bit back (stowed)
    Aex = C.assembly(C.coupled_s(0.0) if hasattr(C, "coupled_s") else 27.2, "driver")   # finger straight: bit paid out 27.2 mm
    A0 = C.assembly(0.0, "driver")
    shot(Ast, [150, -330, 190], [-30, -5, 0], "handexo_1_stowed.png",
         "Finger curled 60 deg: the tendon has pulled the bit back; petals closed (typical hand, est.)")
    shot(Aex, [200, 200, 140], [60, 0, 12], "handexo_2_extended.png",
         "Finger straight (pointing): the tendon pays the bit out 27 mm to x 112, 18 mm past the fingertip", fov=26)
    mods = ("mod_shell", "mod_lid", "mod_motor", "mod_motor_shaft", "mod_coupler", "mod_hextube", "mod_rod", "mod_bit")
    B = moved(A0, 38.0, mods)
    shot(B, [-10, 230, 140], [55, 0, 25], "handexo_3_module_off.png",
         "Holster module lifted off the dovetail seat for the view (it really slides forward): 6 pogo pins on the seat floor", fov=28)
    L = C.assembly(0.0, "laser"); T = C.assembly(0.0, "tester")
    shot(L, [200, 200, 140], [50, 0, 15], "handexo_4_laser.png", "Same seat, laser module (Picotronic DI650-1-3 class 2 diode)", fov=26)
    shot(T, [200, 200, 140], [50, 0, 15], "handexo_5_tester.png", "Same seat, battery-tester module with two probes", fov=26)
    shot(A0, [-30, -0.1, 560], [-30, 0, 0], "handexo_6_top.png", "Top view (plate, wrist pod, splint, module, cup), finger straight, bit stowed", fov=28)
