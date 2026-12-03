"""Video of the hop (hop4.npz): real-time pass, then slow-motion replays (1/10) of the push-off and the touchdown.
python3 hop_video.py still <t> [w h]   -> hopstill_<t>.png
python3 hop_video.py chunk <i> <n>     -> hvchunk_<i>.mp4
python3 hop_video.py join <n>          -> cephalo1_hop.mp4"""
import os, sys, subprocess, json
for _k, _v in dict(CEPH_PROP="xl", CEPH_PACKS="1", CEPH_J1="STS3250", CEPH_CLAW_R="0.0953").items():
    os.environ.setdefault(_k, _v)
import numpy as np
from PIL import Image, ImageDraw
import cephalo4 as C
from render import Camera, render
import viz4 as V
import states4 as ST

NPZ = os.environ.get("HOP_NPZ", "hop4.npz")
Z = np.load(NPZ); J = json.load(open(NPZ.replace(".npz", ".json")))
T = Z["t"]; N0 = len(T)
W, H = int(os.environ.get("HOP_W", 1920)), int(os.environ.get("HOP_H", 1080))
OUT = os.environ.get("HOP_OUT", "cephalo1_hop.mp4")
EV = J["ev"]
TITLE = os.environ.get("HOP_TITLE", "Hop: push off the 4 rear claw-props, land on the 4 front ones")
B1 = int(os.environ.get("HOP_BASE", 0))          # arm numbers shown from 0 (code) or 1 (Forest's numbering)
FRONT, REAR = [6, 7, 0, 1], [2, 3, 4, 5]

# ---------------------------------------------------------------- frame sequence
SEQ = []                                        # (frame index, mode)
grid = np.arange(0.3, T[-1] + 1e-6, 1 / 30)
idx = np.searchsorted(T, grid - 1e-6); idx = np.clip(idx, 0, N0 - 1)
for j in idx: SEQ.append((int(j), "rt"))
for _ in range(20): SEQ.append((int(idx[-1]), "rt"))
dense = np.where(Z["dense"])[0]
t_push0 = EV["push"] - 0.15
rep1 = [j for j in dense if t_push0 <= T[j] <= EV["air"] + 0.25]
t_tc = EV.get("touch", T[-1])
rep2 = [j for j in dense if t_tc - 0.02 <= T[j] <= t_tc + 0.40]
for j in rep1: SEQ.append((int(j), "slow1"))
for j in rep2: SEQ.append((int(j), "slow2"))
NF = len(SEQ)

# smoothed camera target
_com = Z["com"]
def cam_target(j):
    k = (T >= T[j] - 0.6) & (T <= T[j] + 0.6)
    w = np.exp(-((T[k] - T[j]) / 0.35) ** 2); p = (_com[k] * w[:, None]).sum(0) / w.sum()
    return np.array([p[0], p[1], max(p[2] - 0.08, 0.20)])


def spin_fold(j):
    dt = np.diff(T[:j + 1], prepend=T[0])
    spin = (np.sqrt(np.clip(Z["fan"][:j + 1], 0, None)) * dt[:, None]).sum(0) * 9.0
    fold = np.radians(60) * (1 - np.clip(Z["fan"][j] / 2.5, 0, 1))
    return spin, fold


def role(i, j):
    f = Z["fan"][j][i]
    if Z["foot"][j][i] > 3: return "foot"
    if f > 1: return "prop"
    return "-"


def frame(s):
    j, mode = SEQ[s]; t = T[j]
    st = ST.state(Z["qpos"][j]); spin, fold = spin_fold(j)
    S = V.scene_from_state(st, t, spin, fold, Z["fan"][j], Z["edf"][j])
    tgt = cam_target(j)
    if mode == "rt":
        az = np.radians(242 + 6.0 * np.sin(t / 3.0)); dist = 2.55; el = 0.42
    else:
        az = np.radians(255 if mode == "slow1" else 230); dist = 1.75; el = 0.30
    cam = Camera(tgt + np.array([np.cos(az) * dist, np.sin(az) * dist, el * dist]), tgt, fov_deg=44)
    img = render(S.prims, cam, W, H, ss=2, ground=(tgt[0], tgt[1]), fog=(5.0, 14.0))
    im = Image.fromarray(img); d = ImageDraw.Draw(im, "RGBA")
    sc = W / 1920
    d.rectangle([0, 0, W, int(60 * sc)], fill=(20, 22, 26, 205))
    d.text((int(22 * sc), int(14 * sc)), "CEPHALO-1  |  " + TITLE, font=V.F_B, fill=(240, 240, 240))
    # status panel
    x0, y0 = int(18 * sc), int(76 * sc)
    d.rectangle([x0, y0, x0 + int(760 * sc), y0 + int(372 * sc)], fill=(255, 255, 255, 210), outline=(60, 60, 60, 255))
    y = y0 + 10
    lab = str(Z["label"][j])
    if B1:                                             # labels written with code numbers -> Forest's 1..8
        lab = (lab.replace("arms 1 + 5, then 3 + 7 unfurl (Forest's 2, 4, 6, 8)", "arms 2 + 6, then 4 + 8 unfurl")
                  .replace("legs 0, 2, 4, 6", "legs 1, 3, 5, 7"))
    d.text((x0 + 14, y), lab, font=V.F_M, fill=(15, 15, 15)); y += 38
    if mode != "rt":
        d.text((x0 + 14, y), "SLOW MOTION 1/10  -  " + ("push-off" if mode == "slow1" else "touchdown"), font=V.F_M, fill=(200, 30, 30)); y += 34
    com = Z["com"][j]; v = Z["vel"][j]
    rows = [f"t {t:5.2f} s    CoM height {com[2]:.2f} m    travelled {com[0] - Z['com'][0][0]:+.2f} m",
            f"speed fwd {v[0]:+.2f}  up {v[2]:+.2f} m/s    body pitch {Z['pitch'][j]:+5.1f} deg (nose down +)",
            "claw-props (N):  " + "  ".join(f"{i + B1}:{Z['fan'][j][i]:4.1f}" if Z['fan'][j][i] > 0.5 else f"{i + B1}: -- " for i in range(8)),
            "feet (N):        " + "  ".join(f"{i + B1}:{Z['foot'][j][i]:4.0f}" if Z['foot'][j][i] > 0.5 else f"{i + B1}: -- " for i in range(8)),
            (f"claw lean (thrust vectoring) {np.degrees(np.arctan(Z['lean'][j])):+5.1f} deg    " if abs(Z['lean']).max() > 0 else "") + f"EDF {Z['edf'][j]:4.1f} N",
            f"pack {Z['V'][j]:4.1f} V  {Z['I'][j]:4.0f} A   claw-prop ceiling {Z['fmax'][j]:4.1f} N",
            f"worst servo {Z['servo_arm'][j].max():.2f} x stall    clutch slip {Z['slip_arm'][j].max():4.1f} deg"]
    for r in rows:
        d.text((x0 + 14, y), r, font=V.F_S, fill=(30, 30, 30)); y += int(30 * sc)
    # arm role map (top right)
    cx, cy, rr = W - int(150 * sc), int(210 * sc), int(95 * sc)
    d.ellipse([cx - rr - 40, cy - rr - 40, cx + rr + 40, cy + rr + 40], fill=(255, 255, 255, 200), outline=(60, 60, 60, 255))
    d.text((cx - 80, cy - rr - 36), "arms (arrow = travel)", font=V.F_S, fill=(30, 30, 30))
    ha = np.radians(float(os.environ.get("HOP_HEAD", 0.0)))
    d.line([cx, cy, cx + (rr + 34) * np.cos(ha), cy - (rr + 34) * np.sin(ha)], fill=(200, 40, 40), width=3)
    d.ellipse([cx - 22, cy - 22, cx + 22, cy + 22], fill=(200, 200, 200, 255))
    for i in range(8):
        a = np.radians(22.5 + 45 * i); px, py = cx + rr * np.cos(a), cy - rr * np.sin(a)
        rl = role(i, j)
        col = (60, 140, 230) if rl == "prop" else ((230, 140, 30) if rl == "foot" else (150, 150, 150))
        d.line([cx + 22 * np.cos(a), cy - 22 * np.sin(a), px, py], fill=col, width=4)
        d.ellipse([px - 17, py - 17, px + 17, py + 17], fill=col)
        d.text((px - 6, py - 11), str(i + B1), font=V.F_S, fill=(255, 255, 255))
    d.text((cx - rr - 30, cy + rr + 46), "blue thrusting   orange foot", font=V.F_S, fill=(30, 30, 30))
    d.rectangle([0, H - int(38 * sc), W, H], fill=(20, 22, 26, 200))
    d.text((int(14 * sc), H - int(31 * sc)), "MuJoCo full-robot sim (rev 4 + XL 7.5 in claw-props, 1 pack, 10.9 kg): servo stall limits, detent clutches, "
           "battery sag, prop torque. " + os.environ.get("HOP_NOTE", "") + "Masses, thrust and clutch values are estimates. " + ("Real time." if mode == "rt" else "Recorded at 300 fps."),
           font=V.F_S, fill=(230, 230, 230))
    return np.asarray(im)


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "still":
        t = float(sys.argv[2]); s = min(range(NF), key=lambda k: abs(T[SEQ[k][0]] - t) + (0 if SEQ[k][1] == "rt" else 9))
        Image.fromarray(frame(s)).save(f"hopstill_{t:.2f}.png"); print("saved", NF, "frames total")
    elif cmd == "chunk":
        ci, n = int(sys.argv[2]), int(sys.argv[3]); ids = np.array_split(np.arange(NF), n)[ci]
        out = f"hvchunk_{ci:02d}.part.mp4"
        ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", "30", "-i", "-",
                               "-c:v", "libx264", "-crf", "18", "-preset", "veryfast", "-pix_fmt", "yuv420p", out], stdin=subprocess.PIPE)
        for s in ids: ff.stdin.write(frame(s).tobytes())
        ff.stdin.close()
        if ff.wait() == 0: os.replace(out, f"hvchunk_{ci:02d}.mp4")
    elif cmd == "join":
        n = int(sys.argv[2])
        open("hvchunks.txt", "w").write("".join(f"file 'hvchunk_{i:02d}.mp4'\n" for i in range(n)))
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", "hvchunks.txt", "-c", "copy", OUT], check=True)
