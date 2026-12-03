"""Render sheet of the three hands and the tip pad on the connector (hands.py), and the screw-picker clip.
  python3 hands_render.py                      -> hands_cad.png
  python3 hands_render.py still <t> | chunk <i> <n> | join <n>   -> cephalo1_screw_picker.mp4 (kinematic)
"""
import numpy as np
from PIL import Image
import handmount as H
import hands as HD
import handmount_render as R
from geom import Scene, frustum

P = H.P; Z0 = R.Z0
COLS = {"print": (0.95, 0.60, 0.18), "hw": (0.20, 0.20, 0.22), "STS3215": (0.16, 0.16, 0.18), "SG92R": (0.15, 0.35, 0.75), "tentacle": (0.86, 0.42, 0.50),
        "tentacle_root": (0.80, 0.38, 0.46), "magnet": (0.80, 0.80, 0.84), "pump_ZR370": (0.30, 0.32, 0.36), "cup_10mm": (0.85, 0.25, 0.20),
        "buck_5V": (0.10, 0.45, 0.25), "mosfet_driver": (0.10, 0.25, 0.55), "cable": (0.95, 0.95, 0.9), "spool": (0.98, 0.80, 0.30),
        "servo_cap": (0.85, 0.50, 0.12), "plunger": (0.98, 0.80, 0.30), "pushrod": (0.75, 0.75, 0.78), "horn": (0.9, 0.9, 0.9), "root_bolts": (0.7, 0.7, 0.72)}


def scene(parts, pad=True, tube=True, ex=0.0):
    sc = R.scene(arm=False)
    if pad:
        sc.add(R.prims(HD.tip_pad(), (0.62, 0.64, 0.68), dz=ex))
    if tube:
        c = np.array([0, 0, Z0 + P["z_top"] + HD.TP["t0"] + 16.0 + 2.2 * ex]) * 1e-3
        sc.add(frustum(c - [0.075, 0, 0], c + [0.045, 0, 0], 0.016, 0.016, (0.55, 0.57, 0.62), n=40))
    for n, v in (parts or {}).items():
        if n == "_info":
            continue
        sc.add(R.prims(v[0], COLS.get(n, COLS[v[1]])))
    for s in HD.base_screws() if parts else []:
        sc.add(R.prims(s, (0.1, 0.1, 0.1)))
    return sc


# ---------------------------------------------------------------- picker clip (kinematic)
import os, subprocess, sys
from PIL import ImageDraw, ImageFont
T_END, FPS = 6.5, 30
TIPZ = HD.picker()["_info"]["nose_tip_z"]


def prim_at(m, col, off):
    V, F, C = R.prims(m, col)
    return V + (np.array(off) - [0, 0, Z0]) * 1e-3, F, C


def pk_state(t):
    """(hand x, nose-tip height above the floor, magnet retract, screw position or None = on the magnet, caption)"""
    e = R.ease
    if t < 1.5:
        return 0.0, 40 + (3.3 - 40) * e(t / 1.5), 0.0, (0.0, 1.5), "1  Lower the nose onto the screw (magnet out)"
    if t < 1.9:
        return 0.0, 3.3, 0.0, None, "2  The magnet takes the screw"
    if t < 3.4:
        u = e((t - 1.9) / 1.5)
        return 60 * u, 3.3 + 41.7 * u, 0.0, None, "3  Carry it"
    if t < 4.3:
        r = 8.0 * e((t - 3.4) / 0.9)
        if r < 5.0:
            return 60.0, 45.0, r, None, "4  Micro servo pulls the magnet back 8 mm: the nose rim strips the screw off"
        tf = (t - 3.4) - 0.9 * 0.5 - 0.1
        z = max(1.5, 45.0 - 1.5 - 0.5 * 9810 * max(tf, 0) ** 2)
        return 60.0, 45.0, r, (60.0, z), "4  Micro servo pulls the magnet back 8 mm: the nose rim strips the screw off"
    if t < 5.3:
        return 60.0, 45.0, 8.0, (60.0, 1.5), "5  Screw dropped"
    return 60.0, 45.0, 8.0 * (1 - e((t - 5.3) / 0.9)), (60.0, 1.5), "6  Magnet out again"


FIXED = None


def pk_frame(t):
    global FIXED
    x, tip, ret, scr, cap = pk_state(t)
    off = [x, 0.0, tip - TIPZ]
    if FIXED is None:
        FIXED = [(R.S_, R.COL["socket"]), (HD.tip_pad(), (0.62, 0.64, 0.68)), (H.hand_body(), R.COL["base"]), (H.latch(), R.COL["latch"])] + [(s, (0.1, 0.1, 0.1)) for s in HD.base_screws()]
    sc = Scene()
    for m, c in FIXED:
        sc.add(prim_at(m, c, off))
    for n, v in HD.picker(ret).items():
        if n != "_info":
            sc.add(prim_at(v[0], COLS.get(n, COLS[v[1]]), off))
    c = (np.array(off) + [0, 0, P["z_top"] + HD.TP["t0"] + 16.0]) * 1e-3
    sc.add(frustum(c - [0.075, 0, 0], c + [0.045, 0, 0], 0.016, 0.016, (0.55, 0.57, 0.62), n=40))
    ny = HD.PK["ny"]
    sp = np.array([x, ny, tip - 1.5]) if scr is None else np.array([scr[0], ny, scr[1]])
    sp = sp * 1e-3
    sc.add(frustum(sp - [0.005, 0, 0], sp + [0.005, 0, 0], 0.0015, 0.0015, (0.75, 0.76, 0.80), n=14))
    sc.add(frustum(sp + [0.005, 0, 0], sp + [0.007, 0, 0], 0.00275, 0.00275, (0.75, 0.76, 0.80), n=14), same=True)
    img = Image.new("RGB", (1280, 720), (255, 255, 255))
    img.paste(R.shot(sc, (30, 340, 120), (30, 0, 68), 30, 1280, 634), (0, 60))
    d = ImageDraw.Draw(img)
    d.text((14, 8), "Cephalo-1 screw-picker hand", font=ImageFont.truetype(R.FONT, 22), fill=(20, 20, 30))
    d.text((14, 36), cap, font=ImageFont.truetype(R.FONT, 15), fill=(170, 60, 20))
    d.text((760, 36), f"nose {tip:5.1f} mm above the floor   magnet back {ret:3.1f} / 8 mm", font=ImageFont.truetype(R.FONTR, 15), fill=(40, 40, 50))
    d.rectangle([0, 694, 1280, 720], fill=(245, 245, 245))
    d.text((14, 698), "Kinematic animation of the CAD solids: magnet pull and screw motion are drawn, not simulated. M3 x 10 steel screw. Arm not shown.", font=ImageFont.truetype(R.FONTR, 15), fill=(90, 90, 100))
    return img


def pk_chunk(i, n):
    nf = int(T_END * FPS); idx = [k for k in range(nf) if k * n // nf == i]
    tmp = f"pk_part{i}.tmp.mp4"
    p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1280x720", "-r", str(FPS), "-i", "-",
                          "-c:v", "libx264", "-crf", "18", "-preset", "veryfast", "-pix_fmt", "yuv420p", tmp], stdin=subprocess.PIPE)
    for k in idx:
        p.stdin.write(np.asarray(pk_frame(k / FPS)).tobytes())
    p.stdin.close()
    if p.wait() == 0:
        os.replace(tmp, f"pk_part{i}.mp4")


if __name__ == "__main__" and len(sys.argv) > 1:
    if sys.argv[1] == "still":
        pk_frame(float(sys.argv[2])).save(f"pk_still_{sys.argv[2]}.png")
    elif sys.argv[1] == "chunk":
        pk_chunk(int(sys.argv[2]), int(sys.argv[3]))
    elif sys.argv[1] == "join":
        n = int(sys.argv[2])
        open("pk_list.txt", "w").write("".join(f"file 'pk_part{i}.mp4'\n" for i in range(n)))
        subprocess.check_call(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", "pk_list.txt", "-c", "copy", "cephalo1_screw_picker.mp4"])
    sys.exit(0)

if __name__ == "__main__":
    W, Hh = 800, 560
    fh = HD.fiddlehead(); pk = HD.picker(); su = HD.suction()
    shots = [
        ("Fiddlehead hand: STS3215 winch and spool in the hand, tentacle root in a fork (tentacle drawn straight)", scene(fh), (-250, 330, Z0 - 30), (-75, 0, Z0 - 8), 30),
        ("Screw picker: N52 magnet on a plunger in the nose, micro servo pulls it back 8 mm to drop the screw", scene(pk), (-120, 190, Z0 - 85), (0, 0, Z0 - 34), 30),
        ("Suction hand: 4.5 V vacuum pump, MOSFET switch, 10 mm cup on a printed stem", scene(su), (115, 150, Z0 - 85), (0, -5, Z0 - 28), 30),
        ("Tip pad: saddle for the 32 mm tip bay, 4 M3 inserts, clamp grooves for a bench tube", scene(None, ex=14.0), (-120, 150, Z0 + 95), (0, 0, Z0 + 14), 28),
    ]
    out = Image.new("RGB", (2 * W, 2 * Hh))
    for i, (t, sc, eye, tgt, fov) in enumerate(shots):
        img = R.label(R.shot(sc, eye, tgt, fov, W, Hh), t, 13)
        out.paste(img, ((i % 2) * W, (i // 2) * Hh))
    out.save("hands_cad.png")
