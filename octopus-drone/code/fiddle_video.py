"""Fiddlehead hand video (1280x720, 30 fps): stowed coil unfurls (kinematic), then MuJoCo wraps of three shovel handles
with the 12 N pull applied.  python3 fiddle_video.py prep | chunk i n | join n"""
import os, sys, pickle, subprocess
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import fiddlehead as F, fiddle_viz as V, shovel_bench as B
from geom import Scene
from render import Camera, render

W, H, FPS = 1280, 720, 30
D = dict(F.BASE); D.update(F.DESIGNS["fh4"])
FB = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"; FN = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
CLIPS = [("round32", "pull", "Round ash shaft, 32 mm"), ("oval28x38", "side", "Oval shaft 28 x 38 mm, pulled sideways"),
         ("dgrip28", "lift", "D-grip crossbar, 28 mm, pulled up")]


def base_for(handle):
    hh0 = B.HANDLES[handle].get("r", B.HANDLES[handle].get("b"))
    segs0, _ = F.geometry(D)
    h_at = np.interp(D["xs"], [g["s"] for g in segs0], [g["h"] for g in segs0]) * 1e-3
    return np.array([-D["xs"] * 1e-3, 0, 2 * hh0 + h_at + D["gap"] * 1e-3])


def prep():
    frames = []
    b0 = base_for("round32")
    for i in range(int(1.6 * FPS)):                     # unfurl: shock cord unrolls the coil, base first (kinematic)
        t = i / FPS; s = np.clip(t / 1.4, 0, 1); s = s * s * (3 - 2 * s)
        q = [36.0 * (1 - np.clip(s * 1.6 - 0.6 * (D["N"] - 1 - k) / (D["N"] - 1), 0, 1)) for k in range(D["N"] - 1)]
        frames.append(dict(kind="unfurl", q=q, base=b0 + [0, 0, 0.06 * (1 - s)], t=t, cam=t))
    tc = 1.6
    for handle, case, title in CLIPS:
        r, rec, m = F.run_case(handle, case, "fh4", record=True)
        jq = [m.joint(f"tj{k}").qposadr[0] for k in range(1, D["N"])]
        for st in rec:
            if st["t"] > 2.75:
                break
            if 1.3 < st["t"] < 1.7 and int(st["t"] * 30) % 2:      # trim the quiet settle a little
                continue
            frames.append(dict(kind="sim", handle=handle, case=case, title=title, t=st["t"], q=[float(np.degrees(st["q"][a])) for a in jq],
                               obj=st["obj"], objq=st["objq"], base=base_for(handle), res=r, cam=tc))
            tc += 1 / FPS
    pickle.dump(frames, open("fiddle_frames.pkl", "wb"))
    print(len(frames), "frames")


def draw(img, f):
    d = ImageDraw.Draw(img)
    fb = ImageFont.truetype(FB, 30); fn = ImageFont.truetype(FN, 20); fs = ImageFont.truetype(FN, 16)
    d.text((28, 22), "Cephalo-1 hand: fiddlehead tentacle + Snap-Digit claw-prop", font=fb, fill=(20, 20, 30))
    if f["kind"] == "unfurl":
        d.text((28, 62), "Flight: rolled up under the tip bay. Grip: the cable eases off and the shock cord unrolls it (kinematic)", font=fn, fill=(30, 30, 40))
    else:
        t = f["t"]
        if t < 1.3:
            ph = "Cable pulls (100 N, STS3215 winch): the bend starts at the thick base and travels to the tip"
        elif t < 1.7:
            ph = "Holder let go: only the tentacle holds the 0.4 kg handle"
        else:
            ld = {"pull": "12 N down", "side": "12 N sideways", "lift": "12 N up"}[f["case"]]
            ph = f"Load: {ld} ramped on the handle"
        d.text((28, 62), f"{f['title']}  -  {ph}", font=fn, fill=(30, 30, 40))
        r = f["res"]
        d.text((28, H - 84), f"MuJoCo, t {t:.2f} s.  This load case: moved {r['move_mm']:.1f} mm, turned {r['turn_deg']:.1f} deg (pass: < 10 mm, < 10 deg)",
               font=fs, fill=(40, 40, 50))
    d.text((28, H - 58), "20 printed PETG wedge segments on a TPU backbone, 230 mm, log-spiral taper 0.22; 1 mm Dyneema; 2 mm shock-cord preload (est. 0.035 N m per joint)",
           font=fs, fill=(50, 50, 60))
    d.text((28, H - 34), "Shovel campaign: 6 handle types x 3 placement errors x 6 load cases (12 N pull/up/side, 6 N slide, 0.3 N m roll, 1 N m pitch)",
           font=fs, fill=(50, 50, 60))
    return img


def render_frame(f):
    sc = Scene()
    Tb = np.eye(4); Tb[:3, 3] = np.asarray(f["base"]) * 1e3
    V.tentacle(sc, Tb, f["q"]); V.arm_tip(sc, Tb)
    if f["kind"] == "sim":
        p = np.array(f["obj"]); p[2] = max(p[2], 0.015)
        V.shovel(sc, p, f["objq"], f["handle"])
    a = np.radians(-118 + 3.5 * f["cam"])
    eye = (0.27 * np.cos(a), 0.27 * np.sin(a), 0.10)
    img = render(sc.prims, Camera(eye, (-0.015, 0.0, 0.04), 34), W, H, ss=2, fog=(4, 12))
    return np.asarray(draw(Image.fromarray(img), f))


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "prep":
        prep()
    elif cmd == "still":
        fr = pickle.load(open("fiddle_frames.pkl", "rb"))
        for i in map(int, sys.argv[2:]):
            Image.fromarray(render_frame(fr[i])).save(f"fvs_{i}.png")
    elif cmd == "chunk":
        i, n = int(sys.argv[2]), int(sys.argv[3])
        fr = pickle.load(open("fiddle_frames.pkl", "rb"))
        a, b = len(fr) * i // n, len(fr) * (i + 1) // n
        out = f"fiddle_{i}.part.mp4"
        p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS),
                              "-i", "-", "-c:v", "libx264", "-crf", "18", "-preset", "veryfast", "-pix_fmt", "yuv420p", out], stdin=subprocess.PIPE)
        for f in fr[a:b]:
            p.stdin.write(render_frame(f).astype(np.uint8).tobytes())
        p.stdin.close()
        if p.wait() == 0:
            os.rename(out, f"fiddle_{i}.mp4")
    elif cmd == "join":
        n = int(sys.argv[2])
        open("fiddle_list.txt", "w").write("".join(f"file 'fiddle_{i}.mp4'\n" for i in range(n)))
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", "fiddle_list.txt", "-c", "copy",
                        "cephalo1_fiddlehead_hand.mp4"], check=True)
