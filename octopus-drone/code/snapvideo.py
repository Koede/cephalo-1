"""Snap-Digit claw-prop video (1280x720, 30 fps).
Part A: flight spin with both joints seated -> spin-down -> root fold -> knuckle snap/curl -> reopen.
Part B: side by side grasp of a 45 mm, 100 g ball (MuJoCo grasp_sim): current root-fold claw vs Snap-Digit.
Usage: python3 snapvideo.py prep | chunk i n | join n
"""
import os
import sys
import json
import pickle
import subprocess
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import snapdigit as S
import snapviz as V
import grasp_sim as G
import grasp_viz as GV
from render import Camera, render

W, H, FPS = 1280, 720, 30
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FONTB = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
OBJ = "ball45_100g"


def ease(x):
    x = np.clip(x, 0, 1)
    return x * x * (3 - 2 * x)


def part_a():
    fr = []
    L0 = V.tendon_len(S.PRECONE, S.PRECONE)
    spin = 0.0
    for i in range(int(6.0 * FPS)):
        t = i / FPS
        a1 = a2 = S.PRECONE
        if t < 2.0:
            spin += 13.0; mode = "FLIGHT (rotation shown slowed): centrifugal force seats both joints"
        elif t < 2.8:
            spin += 13.0 * (1 - ease((t - 2.0) / 0.8)); mode = "Motor stops"
        elif t < 4.0:
            a1 = S.PRECONE + (70 - S.PRECONE) * ease((t - 2.8) / 1.0); mode = "Servo pulls the slider: roots fold first (light spring)"
        elif t < 4.8:
            a1 = 70; a2 = S.PRECONE + (80 - S.PRECONE) * ease((t - 4.0) / 0.6); mode = "Tension passes the tape's snap moment: knuckles curl"
        else:
            s = ease((t - 4.8) / 1.0); a1 = 70 + (S.PRECONE - 70) * s; a2 = 80 + (S.PRECONE - 80) * s
            mode = "Slider released: the tape springs straight, the roots reseat"
        u = (L0 - V.tendon_len(a1, a2)) / S.SKIRT["travel"]
        ang = 25 + 12 * t
        eye = (0.25 * np.cos(np.radians(ang)), 0.25 * np.sin(np.radians(ang)) - 0.0, 0.43)
        fr.append(dict(part="A", t=t, spin=spin % 120, a1=a1, a2=a2, u=float(np.clip(u, 0, 1)), mode=mode, eye=eye))
    return fr


def part_b():
    recs = {}
    for var in ("rigid", "snap"):
        _, rec, _ = G.run(var, OBJ, record=True)
        recs[var] = rec
    fr = []
    t0, t1 = 0.3, 5.0
    n = int((t1 - t0) * FPS)
    for i in range(n):
        t = t0 + i / FPS
        st = {v: min(recs[v], key=lambda r: abs(r["t"] - t)) for v in recs}
        fr.append(dict(part="B", t=t, st=st))
    return fr


def phase(t):
    T = [(0.4, "Open the roots to ring the ball"), (1.4, "Descend"), (2.4, "Close (servo at its torque limit)"),
         (2.6, "Let go of the ball"), (3.4, "Lift 10 cm"), (4.0, "Hold"), (4.6, "Shake +-1 cm at 2 Hz"), (9, "")]
    for tt, s in T:
        if t < tt:
            return s
    return ""


def draw_a(img, f):
    d = ImageDraw.Draw(img)
    fb = ImageFont.truetype(FONTB, 30); fn = ImageFont.truetype(FONT, 20); fs = ImageFont.truetype(FONT, 16)
    d.text((28, 22), "Snap-Digit claw-prop (Cephalo-1)", font=fb, fill=(20, 20, 30))
    d.text((28, 62), f["mode"], font=fn, fill=(30, 30, 40))
    d.text((28, H - 112), f"root fold {f['a1']:5.1f} deg    knuckle {f['a2']:5.1f} deg    slider {f['u'] * S.SKIRT['travel']:4.1f} mm",
           font=fn, fill=(30, 30, 40))
    d.text((28, H - 80), "Knuckle: steel tape-measure strip (8 mm, 6 mm waist) + printed tongue seat, 2 deg precone.  "
           "1 x Feetech STS3032 micro servo in the tip bay.", font=fs, fill=(50, 50, 60))
    d.text((28, H - 56), "Seat lock (centrifugal / thrust moment, any rpm): knuckle x2.3, root x3.0 (est.).  "
           "Kinematic animation of the CAD; moments are estimates.", font=fs, fill=(50, 50, 60))
    return img


def draw_b(img, f):
    d = ImageDraw.Draw(img)
    fb = ImageFont.truetype(FONTB, 24); fn = ImageFont.truetype(FONT, 18); fs = ImageFont.truetype(FONT, 15)
    d.text((24, 16), "Grasp test: 45 mm, 100 g ball (MuJoCo, same servo, same tendon)", font=fb, fill=(20, 20, 30))
    d.text((24, 50), f"t {f['t']:.2f} s   {phase(f['t'])}", font=fn, fill=(30, 30, 40))
    for k, (var, title) in enumerate((("rigid", "Current: root fold only"), ("snap", "Snap-Digit: root + tape knuckle"))):
        x0 = k * W // 2 + 24
        st = f["st"][var]
        d.text((x0, 86), title, font=fn, fill=(20, 20, 30))
        held = st["obj"][2] > st["pod"][2] - 0.08
        d.text((x0, H - 76), f"root {st['a1'][0]:5.1f}   knuckle {st['a2'][0]:5.1f} deg", font=fs, fill=(40, 40, 50))
        status = "ball in claw" if held else "DROPPED"
        d.text((x0, H - 52), status, font=fn, fill=(20, 120, 40) if held else (190, 30, 30))
    d.line([(W // 2, 80), (W // 2, H - 20)], fill=(120, 120, 120), width=2)
    d.text((24, H - 26), "Results over 5 approach errors: root-fold claw 0/5; Snap-Digit 5/5 (balls 20-45 mm, 25 mm box).  "
           "Contact is box geometry, friction 0.6 (est.).", font=fs, fill=(60, 60, 70))
    return img


def render_frame(f):
    if f["part"] == "A":
        sc = V.scene(spin=f["spin"], a1=f["a1"], a2=f["a2"], u=f["u"], origin=(0, 0, 0.30), show_servo=True)
        img = render(sc.prims, Camera(f["eye"], (0, 0, 0.29), 34), W, H, ss=2, fog=(5, 12))
        return np.asarray(draw_a(Image.fromarray(img), f))
    panels = []
    for var in ("rigid", "snap"):
        st = f["st"][var]
        sc = V.scene(spin=0, a1=st["a1"][0], a2=st["a2"][0], u=float(np.clip(st["u"], 0, 1)), origin=st["pod"],
                     Rpod=GV.RPOD, show_servo=True, a1s=st["a1"], a2s=st["a2"])
        p = np.array(st["obj"], float); p[2] = max(p[2], G.OBJECTS[OBJ]["r"])     # the sim has no floor: rest it on the floor
        sc.add(GV.obj_mesh(OBJ, p, st["objq"]))
        zc = st["pod"][2] - 0.045
        panels.append(render(sc.prims, Camera((0.19, -0.28, zc + 0.06), (0, 0, zc), 34), W // 2, H, ss=2, fog=(5, 12)))
    return np.asarray(draw_b(Image.fromarray(np.concatenate(panels, 1)), f))


if __name__ == "__main__":
    cmd = sys.argv[1]
    S.build_parts()
    if cmd == "prep":
        frames = part_a() + part_b()
        pickle.dump(frames, open("snapvideo_frames.pkl", "wb"))
        print(len(frames), "frames")
    elif cmd == "still":
        frames = pickle.load(open("snapvideo_frames.pkl", "rb"))
        for i in map(int, sys.argv[2:]):
            Image.fromarray(render_frame(frames[i])).save(f"vstill_{i}.png")
    elif cmd == "chunk":
        i, n = int(sys.argv[2]), int(sys.argv[3])
        frames = pickle.load(open("snapvideo_frames.pkl", "rb"))
        a, b = len(frames) * i // n, len(frames) * (i + 1) // n
        out = f"snapvideo_{i}.part.mp4"
        p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
                              "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-crf", "18", "-preset", "veryfast",
                              "-pix_fmt", "yuv420p", out], stdin=subprocess.PIPE)
        for f in frames[a:b]:
            p.stdin.write(render_frame(f).astype(np.uint8).tobytes())
        p.stdin.close()
        if p.wait() == 0:
            os.rename(out, f"snapvideo_{i}.mp4")
    elif cmd == "join":
        n = int(sys.argv[2])
        open("snapvideo_list.txt", "w").write("".join(f"file 'snapvideo_{i}.mp4'\n" for i in range(n)))
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", "snapvideo_list.txt",
                        "-c", "copy", "cephalo1_snap_digit_clawprop.mp4"], check=True)
        print("joined")
