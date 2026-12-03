"""Renders of the modular hand connector (handmount.py): CAD sheet and the push-twist-click video (kinematic).
  python3 handmount_render.py sheet            -> handmount_cad.png
  python3 handmount_render.py still <t>        -> hm_still_<t>.png
  python3 handmount_render.py chunk <i> <n>    -> hm_part<i>.mp4
  python3 handmount_render.py join <n>         -> cephalo1_hand_connector.mp4
"""
import os
import subprocess
import sys
import numpy as np
import manifold3d as mf
from PIL import Image, ImageDraw, ImageFont
import handmount as H
from geom import Scene, frustum, box, torus, merge
from render import Camera, render

P = H.P
Z0 = 200.0                      # mm: height of the mouth face above the floor in the scene
COL = dict(socket=(0.55, 0.60, 0.70), base=(0.95, 0.60, 0.18), latch=(0.90, 0.36, 0.22), pcb=(0.10, 0.45, 0.25), gold=(0.92, 0.76, 0.25),
           oring=(0.10, 0.10, 0.11), arm=(0.62, 0.64, 0.68), screw=(0.13, 0.13, 0.14))
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
FONTR = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FPS = 30
S_, HB_, LT_, PINB_, PADB_, RINGS_ = H.arm_socket(), H.hand_body(), H.latch(), H.pin_board(), H.pad_board(), H.pad_rings()
CUTBOX = mf.Manifold.cube([120, 60, 120]).translate([-60, 0, -60])            # removes y > 0 (the cut face then faces the light)


def prims(m, col, dz=0.0, cut=False):
    if cut:
        m = m - CUTBOX
    me = m.to_mesh()
    V = (np.asarray(me.vert_properties)[:, :3].astype(float) + [0, 0, Z0 + dz]) * 1e-3
    F = np.asarray(me.tri_verts).astype(np.int64)
    n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]); n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-15
    C = np.tile(np.asarray(col, float), (len(F), 1)) * (1 + 0.8 * np.clip(-n[:, 2], 0, 1))[:, None]      # floor bounce light for undersides
    return V, F, np.clip(C, 0, 1)


def scene(theta=0.0, dz=0.0, defl=0.0, cut=False, ex=0.0, arm=True, hand=True, socket=True):
    """ex: exploded-view spread (mm)."""
    sc = Scene()
    zt = P["z_top"]
    if socket:
        sc.add(prims(S_, COL["socket"], cut=cut))
        sc.add(prims(PINB_, COL["pcb"], dz=ex * 0.6, cut=cut))
        comp = float(np.clip(P["pogo_mid"] - dz, 0.0, P["pogo_max"])) if hand else 0.0
        for p in H.pogo_pins(comp):
            sc.add(prims(p, COL["gold"], dz=ex * 0.6, cut=cut), same=True)
        sx, sy = P["screw_xy"]
        for x in (-sx, sx):
            for y in (-sy, sy):
                if cut and y > 0:
                    continue
                c = np.array([x, y, Z0 + P["z_plate"]]) * 1e-3
                sc.add(frustum(c - [0, 0, 0.00165], c, 0.00285, 0.00285, COL["screw"], n=18))
    if arm:
        c = np.array([0, 0, Z0 + zt + 3.0 + 16.0 + ex * 1.4]) * 1e-3
        y0 = 0.0 if cut else -1.0
        if not cut:
            sc.add(frustum(c - [0.050, 0, 0], c + [0.030, 0, 0], 0.016, 0.016, COL["arm"], n=40))
            sc.add(box(np.array([0, 0, Z0 + zt + 1.5 + ex * 1.4]) * 1e-3, np.eye(3), [0.046, 0.032, 0.003], COL["arm"]))
        else:
            sc.add(box(np.array([0, -8.0, Z0 + zt + 1.5 + ex * 1.4]) * 1e-3, np.eye(3), [0.046, 0.016, 0.003], COL["arm"]))
            sc.add(box(np.array([-10, -8.0, Z0 + zt + 9.0 + ex * 1.4]) * 1e-3, np.eye(3), [0.080, 0.016, 0.012], COL["arm"]))
    if hand:
        d = dz + ex
        sc.add(prims(H.place(HB_, theta, d), COL["base"], cut=cut))
        sc.add(prims(H.place(H.flex_latch(LT_, defl), theta, d), COL["latch"], cut=cut))
        sc.add(prims(H.place(PADB_, theta, d - ex * 0.45), COL["pcb"], cut=cut))
        for r in RINGS_:
            sc.add(prims(H.place(r, theta, d - ex * 0.45), COL["gold"], cut=cut), same=True)
        zo = -P["gap"] - P["og_depth"] + P["oring_cs"] / 2 - d + ex * 0.25
        if not cut:
            sc.add(torus(np.array([0, 0, Z0 + zo]) * 1e-3, [0, 0, 1], (P["oring_id"] + P["oring_cs"]) / 2e3, P["oring_cs"] / 2e3, COL["oring"], n=60, m=10))
        else:
            rm = (P["oring_id"] + P["oring_cs"]) / 2
            for s in (-1, 1):
                c = np.array([s * rm, -0.2, Z0 + zo]) * 1e-3
                sc.add(frustum(c, c - [0, 0.002, 0], P["oring_cs"] / 2e3, P["oring_cs"] / 2e3, COL["oring"], n=16))
    return sc


def shot(sc, eye, tgt, fov, W, Hh):
    return Image.fromarray(render(sc.prims, Camera(np.array(eye) * 1e-3, np.array(tgt) * 1e-3, fov), W, Hh, ss=2, fog=(4, 12)))


def label(img, text, size=15, y=0, h=30):
    d = ImageDraw.Draw(img)
    d.rectangle([0, y, img.width, y + h], fill=(255, 255, 255))
    d.text((8, y + 6), text, font=ImageFont.truetype(FONT, size), fill=(20, 20, 30))
    return img


CAM_OUT = ((-70, 120, Z0 - 62), (0, 2, Z0 - 1), 30)       # from below, on the latch side
CAM_CUT = ((14, 150, Z0 + 26), (0, 0, Z0 + 0.5), 20)     # looking at the cut face


def sheet():
    W, Hh = 800, 560
    shots = [
        ("Exploded: tip-bay pad, pin board + 5 spring pins, socket, O-ring, pad board, hand base", scene(theta=-P["twist"], ex=18.0),
         (-95, 150, Z0 + 55), (0, 0, Z0 + 2), 28),
        ("Cut through the locked connector: lugs on the 45 deg lips, pins on the ring pads", scene(cut=True), *CAM_CUT),
        ("Socket from below: 3 entry slots (one wide = key), draw-in ramps, keeper on the rim", scene(hand=False, arm=True),
         (-48, 60, Z0 - 105), (0, 0, Z0 + 3), 26),
        ("Hand base: 3 lugs, O-ring, 5 ring pads, spring latch with tooth and thumb tab", scene(socket=False, arm=False, dz=0.0),
         (-60, 95, Z0 + 75), (0, 3, Z0 - 2), 26),
    ]
    out = Image.new("RGB", (2 * W, 2 * Hh))
    for i, (t, sc, eye, tgt, fov) in enumerate(shots):
        img = label(shot(sc, eye, tgt, fov, W, Hh), t, 14)
        img.save(f"hm_shot{i}.png")
        out.paste(img, ((i % 2) * W, (i // 2) * Hh))
    out.save("handmount_cad.png")


# ---------------------------------------------------------------- video
def ease(u):
    u = np.clip(u, 0, 1)
    return u * u * (3 - 2 * u)


TW = np.load("handmount_twist.npy") if os.path.exists("handmount_twist.npy") else None
T_END = 9.0


def state(t):
    """(theta, dz, latch deflection, caption)"""
    tw = P["twist"]; sq = H.squeeze()
    if t < 1.6:
        return -tw, 16.0 + (sq - 16.0) * ease(t / 1.6), 0.0, "1  Push in: lugs pass the slots, spring pins meet their rings"
    if t < 2.1:
        return -tw, sq, 0.0, "1  Push in: lugs pass the slots, spring pins meet their rings"
    if t < 4.7:
        th = -tw + tw * ease((t - 2.1) / 2.6)
        d = float(np.interp(th, TW[:, 0], TW[:, 4]))
        if th > TW[-1, 0] - 0.5:
            d = 0.0
        return th, H.ramp_dz(th), d, "2  Twist 60 deg: ramps draw the hand in, the latch rides over the keeper"
    if t < 5.9:
        return 0.0, 0.0, 0.0, "3  Click: latch tooth behind the keeper. Locked"
    if t < 6.4:
        return 0.0, 0.0, 1.6 * ease((t - 5.9) / 0.5), "4  Release: pull the tab out, twist back"
    if t < 7.7:
        th = -tw * ease((t - 6.4) / 1.3)
        d = 1.6 if th > -34 else max(0.0, 1.6 - (-34 - th) * 0.4)
        return th, H.ramp_dz(th), d, "4  Release: pull the tab out, twist back"
    return -tw, sq + (16.0 - sq) * ease((t - 7.7) / 1.3), 0.0, "5  Pull the hand off"


def frame(t):
    th, dz, d, cap = state(t)
    W, Hh = 640, 660
    a = shot(scene(th, dz, d), *CAM_OUT, W, Hh)
    b = shot(scene(th, dz, d, cut=True), *CAM_CUT, W, Hh)
    img = Image.new("RGB", (1280, 720), (255, 255, 255))
    img.paste(a, (0, 60)); img.paste(b, (640, 60))
    dr = ImageDraw.Draw(img)
    f1 = ImageFont.truetype(FONT, 22); f2 = ImageFont.truetype(FONTR, 15); f3 = ImageFont.truetype(FONT, 15)
    dr.text((14, 8), "Cephalo-1 modular hand connector", font=f1, fill=(20, 20, 30))
    dr.text((14, 36), cap, font=f3, fill=(170, 60, 20))
    dr.text((660, 8), "Cut view", font=f1, fill=(20, 20, 30))
    comp = float(np.clip(P["pogo_mid"] - dz, 0.0, P["pogo_max"]))
    dr.text((660, 36), f"turn {th + P['twist']:4.0f} / 60 deg   below home {dz:5.2f} mm   pin travel {comp:4.2f} mm   latch out {d:3.1f} mm", font=f2, fill=(40, 40, 50))
    dr.rectangle([0, 694, 1280, 720], fill=(245, 245, 245))
    dr.text((14, 698), "Kinematic animation of the CAD solids (no forces simulated). Latch bend drawn as a rigid turn about its root.", font=f2, fill=(90, 90, 100))
    dr.line([(640, 60), (640, 694)], fill=(200, 200, 205), width=2)
    return img


def chunk(i, n):
    nf = int(T_END * FPS)
    idx = [k for k in range(nf) if k * n // nf == i]
    tmp = f"hm_part{i}.tmp.mp4"
    p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1280x720", "-r", str(FPS), "-i", "-",
                          "-c:v", "libx264", "-crf", "18", "-preset", "veryfast", "-pix_fmt", "yuv420p", tmp], stdin=subprocess.PIPE)
    for k in idx:
        p.stdin.write(np.asarray(frame(k / FPS)).tobytes())
    p.stdin.close()
    if p.wait() == 0:
        os.replace(tmp, f"hm_part{i}.mp4")
        print("chunk", i, "done", len(idx), "frames")


def join(n):
    open("hm_list.txt", "w").write("".join(f"file 'hm_part{i}.mp4'\n" for i in range(n)))
    subprocess.check_call(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", "hm_list.txt", "-c", "copy", "cephalo1_hand_connector.mp4"])


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "sheet":
        sheet()
    elif cmd == "still":
        frame(float(sys.argv[2])).save(f"hm_still_{sys.argv[2]}.png")
    elif cmd == "chunk":
        chunk(int(sys.argv[2]), int(sys.argv[3]))
    elif cmd == "join":
        join(int(sys.argv[2]))
