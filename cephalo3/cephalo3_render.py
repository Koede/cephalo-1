"""Pictures of the Cephalo-3 concept mockup (cephalo3_mockup.py) with the project rasterizer (../cephalo2/render.py), life size.
Needs numba and pillow >= 10.1 (bash cephalo2/setup_env.sh).

python3 cephalo3_render.py [--out DIR] -> cephalo3_modes.png (three modes, three-quarter view)
                                          cephalo3_sketch_compare.png (each sketch view beside the model from the same side)
"""
import os, sys, argparse
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(os.path.dirname(HERE), "cephalo2"))
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import render as RD
import cephalo3_mockup as C

S = 0.001
COL = dict(shell=[0.80, 0.82, 0.85], body_upper=[0.80, 0.82, 0.85], body_lower=[0.55, 0.68, 0.82], body_mid=[0.70, 0.80, 0.62],
           eye=[0.08, 0.10, 0.14], arm=[0.92, 0.50, 0.16], arm2=[0.80, 0.40, 0.12])
SKETCH = os.path.join(HERE, "cephalo3_sketch.jpg")
# crop boxes in cephalo3_sketch.jpg (1532 x 2040, upright)
CROPS = dict(ball=(425, 150, 1225, 850), propeller=(150, 750, 1150, 1425), leg=(425, 1425, 975, 2040), inset=(1050, 1575, 1375, 1925))


def lifts(P, N):
    return dict(ball=P["R"], propeller=2.33 * P["R"], leg=-N["leg_lowest_z_mm"])


def titles(P, N):
    return dict(ball="Ball mode: arms stowed flush in their slots",
                propeller=(f"Propeller: blue and green turn opposite ways, {N['propeller_diameter_mm']:.0f} mm"
                           if P["split"] else f"Propeller mode: {N['propeller_diameter_mm']:.0f} mm across"),
                leg=f"Leg mode: ball {N['leg_ground_clearance_mm']:.0f} mm off the ground")


def prims(A, lift):
    out = []; pid = 20
    for n, m in A.items():
        me = m.to_mesh(); V = np.asarray(me.vert_properties)[:, :3].copy(); V[:, 2] += lift; V *= S
        F = np.asarray(me.tri_verts).astype(np.int64)
        c = COL[n] if n in COL else COL["arm" if int(n.split("seg")[1]) % 2 == 0 else "arm2"]
        pid += 1; out.append((V, F, np.tile(np.asarray(c, float), (len(F), 1)), pid))
    return out


def shot(A, lift, eye, target, fov, W, H, title=None):
    cam = RD.Camera(np.asarray(eye) * S, np.asarray(target) * S, fov)
    img = Image.fromarray(RD.render(prims(A, lift), cam, W, H, ss=2, fog=(4.0, 12.0)))
    if title:
        d = ImageDraw.Draw(img); d.rectangle([0, 0, W, 44], fill=(255, 255, 255))
        d.text((14, 10), title, fill=(20, 20, 20), font=ImageFont.load_default(size=22))
    return img


def render_all(P, out):
    N, A = C.numbers(P)
    LIFT = lifts(P, N); T = titles(P, N)
    ext = max(P["R"], N["propeller_diameter_mm"] / 2, N["leg_max_reach_radius_mm"])
    ims = []
    for mode in C.MODES:
        z = LIFT[mode]
        ims.append(shot(A[mode], z, [3.7 * ext, -1.6 * ext, z + 1.6 * ext], [0, 0, z - 0.09 * ext], 34.0, 900, 820, T[mode]))
    strip = Image.new("RGB", (sum(i.width for i in ims), ims[0].height), "white")
    x = 0
    for i in ims:
        strip.paste(i, (x, 0)); x += i.width
    strip.save(os.path.join(out, "cephalo3_modes.png")); print("cephalo3_modes.png")

    if not os.path.exists(SKETCH):
        print("no", SKETCH, "- comparison sheet skipped"); return
    sk = Image.open(SKETCH).convert("RGB")
    d = 12 * P["R"]; zl = LIFT["leg"]
    # (sketch crop, mode, label, camera position, target, half-height of the view in mm)
    views = [("ball", "ball", "front, slightly from above", [d, 0, P["R"] + 0.25 * d], [0, 0, P["R"]], 1.15 * P["R"]),
             ("propeller", "propeller", "side, from +y (arm 0 on the left)", [0, d, LIFT["propeller"] + 0.02 * d],
              [0, 0, LIFT["propeller"]], 0.75 * N["propeller_diameter_mm"] / 2),
             ("leg", "leg", "side, from +y", [0, d, zl + 0.05 * d], [0, 0, (zl + P["R"]) / 2], 0.62 * (zl + P["R"])),
             ("inset", "leg", "front, eye towards the camera", [d, 0, zl + 0.12 * d], [0, 0, (zl + P["R"]) / 2], 0.62 * (zl + P["R"]))]
    H = 520; rows = []
    for crop, mode, label, eye, tgt, half in views:
        c = sk.crop(CROPS[crop]); c = c.resize((int(c.width * H / c.height), H))
        z = LIFT[mode]
        fov = 2 * np.degrees(np.arctan(half / np.linalg.norm(np.asarray(eye) - np.asarray(tgt))))
        r = shot(A[mode], z, eye, tgt, fov, 620, H)
        row = Image.new("RGB", (c.width + r.width + 30, H + 34), "white")
        row.paste(c, (0, 34)); row.paste(r, (c.width + 30, 34))
        dr = ImageDraw.Draw(row); f = ImageFont.load_default(size=20)
        dr.text((6, 6), f"sketch: {crop}", fill=(20, 20, 20), font=f)
        dr.text((c.width + 36, 6), f"model: {mode} mode, {label}", fill=(20, 20, 20), font=f)
        rows.append(row)
    Wt = max(r.width for r in rows)
    sheet = Image.new("RGB", (Wt, sum(r.height + 10 for r in rows)), "white")
    y = 0
    for r in rows:
        sheet.paste(r, (0, y)); y += r.height + 10
    sheet.save(os.path.join(out, "cephalo3_sketch_compare.png")); print("cephalo3_sketch_compare.png")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default=HERE)
    render_all(C.P, ap.parse_args().out)
