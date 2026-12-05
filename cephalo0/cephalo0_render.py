"""Pictures of the Cephalo-0 joints (cephalo0_joints.py) with the project rasterizer (../cephalo2/render.py).
Needs numba and pillow >= 10.1 (bash cephalo2/setup_env.sh).

python3 cephalo0_render.py [--out DIR]
  cephalo0_knuckle_sections.png   one knuckle cut through the lug band and the cheek band at three angles
  cephalo0_swing_sections.png     the leg-exit swing hinge cut the same way at four angles up to 157 deg
  cephalo0_knuckle_exploded.png   one knuckle taken apart: upstream segment, downstream segment, pins, bushes
  cephalo0_modes.png              ball, propeller and leg mode with the real hinge hardware
  cephalo0_leg_joints.png         close-up of a leg: every knuckle and the swing hinge
  cephalo0_root_hinge_sections.png, cephalo0_root_hinge.png   the proud pin hinge at the band-mounted leg roots (arms 1 and 3)
"""
import os, sys, argparse, math
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(os.path.dirname(HERE), "cephalo2"))
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import manifold3d as mf
import render as RD
import cephalo0_joints as J0
C = J0.C
S = 0.001
LIFT = 3000.0
COL = dict(U=[0.93, 0.52, 0.16], D=[0.20, 0.55, 0.66], pin=[0.22, 0.24, 0.28], bush=[0.86, 0.66, 0.20],
           shell=[0.80, 0.82, 0.85], body_upper=[0.80, 0.82, 0.85], body_lower=[0.55, 0.68, 0.82], body_mid=[0.70, 0.80, 0.62],
           eye=[0.08, 0.10, 0.14], arm=[0.92, 0.50, 0.16], arm2=[0.80, 0.40, 0.12])
FONT = lambda n=20: ImageFont.load_default(size=n)


def prim(m, col, pid, lift=(0.0, 0.0, 0.0)):
    me = m.to_mesh(); V = np.asarray(me.vert_properties)[:, :3].copy() + np.asarray(lift); V *= S
    F = np.asarray(me.tri_verts).astype(np.int64)
    return (V, F, np.tile(np.asarray(col, float), (len(F), 1)), pid)


def shot(prims, eye, target, half, W, H, title=None, lift=(0, 0, 0), ground=True):
    d = np.linalg.norm(np.asarray(eye, float) - np.asarray(target, float))
    fov = 2 * math.degrees(math.atan(half / d))
    cam = RD.Camera((np.asarray(eye) + lift) * S, (np.asarray(target) + lift) * S, fov)
    img = Image.fromarray(RD.render(prims, cam, W, H, ss=2, fog=(8.0, 30.0)))
    if title:
        dr = ImageDraw.Draw(img); dr.rectangle([0, 0, W, 34], fill=(255, 255, 255)); dr.text((10, 6), title, fill=(20, 20, 20), font=FONT(19))
    return img


def keep_y_above(m, y):
    return m ^ mf.Manifold.cube((900, 900, 900), center=True).translate([0, y + 450, 0])


def section_row(Pa, j, deltas, ycuts, half, W=520, H=440, labels=None):
    segs, hw, info, H_ = J0.build_group(Pa)
    p = np.array([J0.pivot(info[j]["phi"], info[j]["e"])]).ravel()
    rows = []
    for yc in ycuts:
        row = []
        for d in deltas:
            dd = [0.0] * Pa["n_seg"]; dd[j] = d
            M = J0.poses_from(dd, Pa)
            prims = []
            parts = [(segs[j - 1].transform(M[j - 1][:3]), COL["U"]), (segs[j].transform(M[j][:3]), COL["D"])]
            for h in hw:
                if h["joint"] == j:
                    Mo = M[h["owner"]][:3] if h["owner"] >= 0 else np.eye(4)[:3]
                    parts.append((h["solid"].transform(Mo), COL["bush"] if "bush" in h["name"] else COL["pin"]))
            for i, (m, c) in enumerate(parts):
                prims.append(prim(keep_y_above(m, yc), c, 21 + i, (0, 0, LIFT)))
            eye = [p[0], yc - 900.0, p[1]]; tgt = [p[0], yc, p[1]]
            row.append(shot(prims, eye, tgt, half, W, H, f"{d:+.0f} deg, cut at y = {yc:.1f} mm", (0, 0, LIFT)))
        rows.append(row)
    return rows


def sheet(rows, title, path, legend=None):
    w = sum(i.width for i in rows[0]); h = sum(r[0].height for r in rows)
    top = 52
    sh = Image.new("RGB", (w, h + top + (34 if legend else 0)), "white")
    dr = ImageDraw.Draw(sh); dr.text((10, 12), title, fill=(20, 20, 20), font=FONT(26))
    y = top
    for r in rows:
        x = 0
        for i in r:
            sh.paste(i, (x, y)); x += i.width
        y += r[0].height
    if legend:
        dr.text((10, y + 6), legend, fill=(40, 40, 40), font=FONT(18))
    sh.save(path); print(os.path.basename(path))


def knuckle_sections(out):
    P = C.P; Pa = C.arm_p(P, 0)
    rows = section_row(Pa, 6, [0.0, -12.0, 36.0], [12.3, 20.1], 26.0)
    sheet(rows, "Cephalo-0 knuckle (arm A, joint 6): section through the lug band (top) and the cheek band (bottom)", os.path.join(out, "cephalo0_knuckle_sections.png"),
          "orange = upstream segment, teal = downstream segment, brass = bush, dark = dowel pin.  0 = stowed in the ball, -12 = straight (propeller), +36 = full palm fold.  Skin is on the right, palm side on the left.")


def swing_sections(out):
    P = C.P; Pa = C.arm_p(P, 0)
    rows = section_row(Pa, 3, [0.0, -60.0, -120.0, -157.0], [12.3], 42.0, W=520, H=470)
    sheet(rows, "Cephalo-0 leg-exit swing hinge (arm A, joint 3): section through the lug band", os.path.join(out, "cephalo0_swing_sections.png"),
          "The 14 to 15 mm barrel on the upstream segment (orange) fills the skin that the downstream segment (teal) gives up, so it can swing 157 deg about a pin 3.5 mm under the skin.")


def exploded(out):
    P = C.P; Pa = C.arm_p(P, 0); j = 6
    segs, hw, info, H = J0.build_group(Pa)
    t, nrm = H[j]["t"], H[j]["nrm"]; p = H[j]["p"]
    sh = lambda m, dx, dy, dz: m.translate([dx, dy, dz])
    ts = lambda s: (t * s)
    prims = []
    U = segs[j - 1].translate([*(-ts(34)).tolist()[:1], 0, (-ts(34)).tolist()[1]])
    D = segs[j].translate([*(ts(34)).tolist()[:1], 0, (ts(34)).tolist()[1]])
    prims += [prim(U, COL["U"], 21, (0, 0, LIFT)), prim(D, COL["D"], 22, (0, 0, LIFT))]
    pid = 23
    for h in hw:
        if h["joint"] != j: continue
        sgn = 1.0 if (h["solid"].bounding_box()[1] + h["solid"].bounding_box()[4]) > 0 else -1.0
        ext = 30.0 if "pin" in h["name"] else 34.0
        mv = h["solid"].translate([0, sgn * ext, 0])
        prims.append(prim(mv, COL["bush"] if "bush" in h["name"] else COL["pin"], pid, (0, 0, LIFT))); pid += 1
    views = [("from outside, above the hinge", [1, 0.9, 0.62]), ("from the palm side", [-0.55, 0.9, -0.62])]
    imgs = []
    u_out = -nrm
    for title, v in views:
        d = np.array([u_out[0] * v[0] * 1.0 + t[0] * 0.0, v[1], u_out[1] * v[0]]) if v[0] > 0 else np.array([nrm[0] * -v[0], v[1], nrm[1] * -v[0]])
        d = d / np.linalg.norm(d); eye = np.array([p[0], 0, p[1]]) + 700 * d
        imgs.append(shot(prims, eye, [p[0], 0, p[1]], 95.0, 900, 720, "Knuckle exploded, " + title, (0, 0, LIFT)))
    sheet([imgs], "Cephalo-0 knuckle taken apart (arm A, joint 6)", os.path.join(out, "cephalo0_knuckle_exploded.png"),
          "orange = upstream segment (centre and cheek barrels, pad groove), teal = downstream segment (lug barrels, stop pad), brass bushes, dark dowel pins.")


def mode_prims(A, lift):
    out = []; pid = 20
    for nme, m in A.items():
        if nme in COL: c = COL[nme]
        elif "_pin_" in nme: c = COL["pin"]
        elif "_bush_" in nme: c = COL["bush"]
        else: c = COL["arm" if int(nme.split("seg")[1]) % 2 == 0 else "arm2"]
        pid += 1; out.append(prim(m, c, pid, (0, 0, lift)))
    return out


def modes(out):
    P = C.P; J0.install()
    parts = J0.body(P)
    A = {m: J0.assembly(m, P, parts) for m in C.MODES}
    leg = C.leg_metrics(P, A["leg"])
    dia = 2 * max(float(np.hypot(C.verts(m)[:, 0], C.verts(m)[:, 1]).max()) for nme, m in A["propeller"].items() if nme.startswith("arm"))
    lifts = dict(ball=P["R"], propeller=2.33 * P["R"], leg=-leg["leg_lowest_z_mm"])
    ext = max(P["R"], dia / 2, leg["leg_max_reach_radius_mm"])
    titles = dict(ball="Ball mode: arms flush, hinge lines only", propeller=f"Propeller mode: {dia:.0f} mm across", leg=f"Leg mode: ball {leg['leg_ground_clearance_mm']:.0f} mm off the ground")
    ims = []
    for mode in C.MODES:
        z = lifts[mode]
        cam = RD.Camera(np.array([3.7 * ext, -1.6 * ext, z + 1.6 * ext]) * S, np.array([0, 0, z - 0.09 * ext]) * S, 34.0)
        img = Image.fromarray(RD.render(mode_prims(A[mode], z), cam, 900, 820, ss=2, fog=(4.0, 12.0)))
        dr = ImageDraw.Draw(img); dr.rectangle([0, 0, 900, 44], fill=(255, 255, 255)); dr.text((14, 10), titles[mode], fill=(20, 20, 20), font=FONT(22))
        ims.append(img)
    sheet([ims], "Cephalo-0 with real joint hardware", os.path.join(out, "cephalo0_modes.png"))
    # close-up of one leg
    z = lifts["leg"]; k = 0
    sub = {n: m for n, m in A["leg"].items() if n.startswith(f"arm{k}_")}
    Vs = np.concatenate([C.verts(m) for m in sub.values()]); c = Vs.mean(0)
    prims = mode_prims(sub, z)
    ims = []
    for title, d in (("leg 0 from the side", [0, 1, 0.25]), ("leg 0 from the front, outside", [1, 0.35, 0.3])):
        d = np.array(d) / np.linalg.norm(d); tgt = np.array([c[0], c[1], c[2] + z])
        ims.append(shot(prims, tgt + 1500 * d, tgt, 170.0, 900, 900, title))
    sheet([ims], "Cephalo-0 leg: swing hinge at the top, knuckles down the leg", os.path.join(out, "cephalo0_leg_joints.png"))


def keep_x_below(m, x):
    return m ^ mf.Manifold.cube((1200, 1200, 1200), center=True).translate([x - 600, 0, 0])


def root_hinge(out):
    """The proud pin hinge at the root of arms 1 and 3 (band-mounted legs): sections through lug and cheek, close-ups."""
    P = C.P; J0.install()
    parts, eye = J0.body(P); k = 1; gi = C.group_of(P, k); Pa = C.arm_p(P, gi)
    segs, hw, info, H = J0.build_group(Pa)
    p0 = np.array(J0.pivot(info[0]["phi"], info[0]["e"])).ravel()
    def pose(d0):
        dd = [0.0] * Pa["n_seg"]; dd[0] = d0
        return J0.poses_from(dd, Pa)
    def arm_solids(d0, nseg=3):
        M = pose(d0); out_ = []
        for i in range(nseg):
            out_.append((C.place(segs[i].transform(M[i][:3]), k, P), COL["U" if i == 0 else "D"]))
        for h in hw:
            if h["joint"] != 0: continue
            Mo = M[h["owner"]][:3] if h["owner"] >= 0 else np.eye(4)[:3]
            out_.append((C.place(h["solid"].transform(Mo), k, P), COL["bush"] if "bush" in h["name"] else COL["pin"]))
        return out_
    shell = parts["body_mid"]; lower = parts["body_lower"]; upper = parts["body_upper"]
    rows = []
    for yc in (12.0, 19.5):
        row = []
        for d0, lab in ((0.0, "ball"), (-80.0, "80 deg out"), (-156.0, "leg")):
            sol = [(shell, COL["body_mid"]), (lower, COL["body_lower"])] + arm_solids(d0)
            prims = [prim(keep_x_below(m, -yc), c, 21 + i, (0, 0, LIFT)) for i, (m, c) in enumerate(sol)]
            tgt = np.array([-yc, p0[0], p0[1]]); eye_ = tgt + np.array([900.0, 0, 0])
            row.append(shot(prims, eye_, tgt, 34.0, 520, 440, f"{lab}, cut at y = {yc:.1f} mm", (0, 0, LIFT)))
        rows.append(row)
    sheet(rows, "Cephalo-0 proud root hinge (arm 1): section through the lug band (top) and the cheek ear (bottom)", os.path.join(out, "cephalo0_root_hinge_sections.png"),
          "orange = root segment, teal = next segment, green = band (rotor B), blue = cap, brass = bush, dark = dowel pin.  The pin is on the skin line; the ears stand about 4 mm proud.  Skin is on the right.")
    # outside views, ball and leg
    ims = []
    for d0, lab, ev in ((0.0, "ball: two ears stand 4 mm proud, everything else flush", [1.0, 0.9, 0.55]), (-156.0, "leg: the segment has swung down and out on the pin", [1.0, 0.9, 0.55])):
        sol = [(shell, COL["body_mid"]), (lower, COL["body_lower"]), (upper, COL["body_upper"])] + arm_solids(d0, nseg=4)
        prims = [prim(m, c, 21 + i, (0, 0, LIFT)) for i, (m, c) in enumerate(sol)]
        pg = C.place(mf.Manifold.cube((1, 1, 1)), k, P)
        ang = math.radians(90.0)
        tgt = np.array([0.0, p0[0], p0[1]]); d = np.array([-0.35, 0.55, 0.75]) if d0 == 0 else np.array([-0.9, 0.35, 0.25])
        d = d / np.linalg.norm(d)
        ims.append(shot(prims, tgt + 600 * d, tgt, 70.0 if d0 == 0 else 120.0, 900, 800, lab, (0, 0, LIFT)))
    sheet([ims], "Cephalo-0 proud root hinge, from outside (arm 1)", os.path.join(out, "cephalo0_root_hinge.png"))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default=HERE)
    a = ap.parse_args()
    J0.install()
    knuckle_sections(a.out); swing_sections(a.out); exploded(a.out); modes(a.out); root_hinge(a.out)
