"""Renders of the revolver tool hand (toolhand_r2_cad.py) on the coupler rev B.7 hand base, with the project's
rasterizer (../render.py).  Drawn 10 x life size so the renderer's ground and fog fit; lifted 40 mm so the coupler clears the ground.
python3 toolhand_r2_render.py -> toolhand_r2_1..4.png"""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE))
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import manifold3d as mf
import render as RD
import toolhand_r2_cad as C
import toolhand_r2_coupler_fit as F

S = 0.01; LIFT = 40.0
COL = dict(frame=[0.22, 0.23, 0.26], cyl=[0.62, 0.66, 0.72], servo=[0.10, 0.22, 0.55], tool=[0.85, 0.55, 0.16], tool_on=[0.88, 0.30, 0.18],
           cart=[0.35, 0.37, 0.40], barrel=[0.24, 0.50, 0.82], feed=[0.18, 0.60, 0.40], steel=[0.66, 0.68, 0.72], coupler=[0.55, 0.57, 0.60],
           belt=[0.12, 0.12, 0.12], gear=[0.80, 0.80, 0.84])


def colour(n, sel):
    if n.startswith("cart"):
        return COL["tool_on"] if int(n[4:]) == sel else COL["tool"]
    if n.startswith("hw_motor"): return COL["servo"]
    if n in ("rail", "rail_low", "carriage", "feed_base"): return COL["feed"]
    if n == "cylinder": return COL["cyl"]
    if n == "spindle": return COL["barrel"]
    if n in ("worm", "feed_screw", "feed_gear_b") or n.startswith(("pinion", "feed_idler")): return COL["gear"]
    if n.startswith(("hw_brg", "hw_pin")): return COL["steel"]
    if n.startswith(("hw_post", "hw_xiao", "hw_driver")): return COL["belt"]
    if n.startswith("coupler"): return COL["coupler"]
    return COL["frame"]


def coupler_parts():
    import handmount_b as HB
    d = C.DELTA
    return {"coupler_hand_base": F.to_hand(HB.hand_base(), d), "coupler_collar": F.to_hand(HB.collar(0.0), d),
            "coupler_socket": F.to_hand(HB.arm_socket(), d), "coupler_nose": F.to_hand(HB.nose_ring(), d)}


def prims(parts, sel, cut=None):
    out = []; pid = 20
    for n, m in parts.items():
        if cut is not None:
            m = m ^ cut
            if m.is_empty():
                continue
        me = m.to_mesh(); V = np.asarray(me.vert_properties)[:, :3].copy(); V[:, 2] += LIFT; V *= S
        Fc = np.asarray(me.tri_verts).astype(np.int64)
        if len(Fc) == 0:
            continue
        pid += 1; out.append((V, Fc, np.tile(np.asarray(colour(n, sel), float), (len(Fc), 1)), pid))
    return out


def shot(parts, sel, eye, target, name, title, fov=30.0, cut=None, W=1280, H=1100):
    e = np.asarray(eye, float); t = np.asarray(target, float); e[2] += LIFT; t[2] += LIFT
    cam = RD.Camera(e * S, t * S, fov)
    img = Image.fromarray(RD.render(prims(parts, sel, cut), cam, W, H, ss=2, fog=(30.0, 90.0)))
    d = ImageDraw.Draw(img); d.rectangle([0, 0, W, 50], fill=(255, 255, 255))
    d.text((16, 12), title, fill=(20, 20, 20), font=ImageFont.load_default(size=22))
    img.save(os.path.join(HERE, name)); print(name)


def parts_at(**kw):
    A = C.assembly(**kw)
    p = {n: m for n, (m, g) in A.items()}
    p.update(coupler_parts())
    return p


if __name__ == "__main__":
    park = parts_at()
    shot(park, -1, [260, -260, 200], [-3, 0, 72], "toolhand_r2_1.png",
         "R2-lite parked: five tools in the cylinder, barrel empty (N20 gearmotors blue)")
    out = parts_at(sel=2, s=C.STROKE)
    shot(out, 2, [-280, 240, 230], [-3, 0, 85], "toolhand_r2_2.png",
         "R2-lite chuck fed into the barrel (red) by the lead-screw arm (69 mm stroke)")
    half = C.box(-200, 200, -200, 0.0, -100, 400)                                     # keep y < 0: section on the tool axis
    mid = parts_at(sel=0, s=35.0)
    shot(mid, 0, [30, 260, 120], [-3, 0, 80], "toolhand_r2_3.png",
         "Section on the tool axis, cartridge half way: screw, nut and arm inside the cylinder, bulkhead, barrel on two 6704 bearings", cut=half)
    zcut = C.box(-200, 200, -200, 200, -100, 90.0)
    low = {n: m for n, m in parts_at(phi=36.0).items() if n not in ("cylinder", "bulkhead", "housing", "housing_top", "cap", "spindle", "rail", "rail_low") and not n.startswith(("cart", "hw_post", "pinion", "hw_motor_spin", "hw_brg_pinion", "hw_brg_barrel"))}
    shot(low, -1, [-150, 170, 150], [-14, 4, 12], "toolhand_r2_4.png",
         "Rear plate level: selector N20 + worm, feed gear train and feed N20, XIAO and drivers (cylinder hidden)", cut=zcut)
