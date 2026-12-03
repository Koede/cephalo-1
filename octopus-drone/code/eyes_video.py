"""Eyestalk demo video (kinematic): wake up from the tuck, look around, track a ball, look down in flight, stereo, tuck.

python3 eyes_video.py still <t>          -> eyes_still_<t>.png
python3 eyes_video.py chunk <i> <n>      -> eyes_chunk_<i>.mp4
python3 eyes_video.py join <n>           -> cephalo1_eyestalks.mp4
The arms are posed, not simulated (stand pose, a stand -> flight blend, the tulip flight pose).  Eye servos follow
rate- and acceleration-limited references (eyes4.EYE_RATE / EYE_ACC, assumed).
"""
import os, sys, subprocess, numpy as np
from PIL import Image, ImageDraw
import cephalo4 as C
import eyes4 as E
from geom import frustum, sphere, Scene
from render import Camera, render
from viz4 import body_mesh, arm_mesh, font

W_IMG, H_IMG, FPS = 1920, 1080, 30
T_END = 19.0
DEG = np.pi / 180
Q_STAND = np.radians(E.POSES["stand"]); Q_FLY = np.radians(E.POSES["flight (tulip)"])
T_UP0, T_UP1 = 10.6, 12.6           # stand -> flight blend
RED = [0.88, 0.15, 0.12]


def smooth(x):
    x = np.clip(x, 0, 1)
    return x * x * x * (10 - 15 * x + 6 * x * x)


def body_state(t):
    w = smooth((t - T_UP0) / (T_UP1 - T_UP0))
    p = np.array([0.0, 0.0, 0.300 + 0.60 * w])
    return p, np.eye(3), (1 - w) * Q_STAND + w * Q_FLY, w


def ball(t):
    """World position of the tracked ball (None when absent)."""
    if not 6.4 <= t <= 10.4:
        return None
    u = (t - 6.4) / 4.0
    a = np.radians(-40 + 250 * smooth(u))
    return np.array([0.75 * np.cos(a), 0.75 * np.sin(a), 0.42 + 0.22 * np.sin(2 * np.pi * u)])


def targets(t):
    """Commanded (pan, elev) per eye + a state label per eye + gaze target (world) or None."""
    p, R, _, w = body_state(t)
    ang = np.zeros((4, 2)); lab = [""] * 4; tgt = [None] * 4
    for k in range(4):
        if t < 1.2 + 0.3 * k or t > 16.6 + 0.3 * k:
            ang[k] = E.TUCK; lab[k] = "tucked"
        elif t < 3.2:
            ang[k] = E.REST; lab[k] = "awake"
        elif t < 6.4:                                       # each eye wanders on its own, like a snail's
            ph = 2 * np.pi * (t - 3.2) / 3.2
            ang[k] = [np.radians(62) * np.sin(ph + k * 1.7), np.radians(38) + np.radians(34) * np.sin(1.5 * ph + k * 2.3)]
            lab[k] = "looking around"
        elif t <= 10.4:
            b = (ball(t) - p) @ R
            a = E.look_at(k, b)
            v = b - E.pivot(k)
            want = (np.arctan2(v[1], v[0]) - E.AZ[k] + np.pi) % (2 * np.pi) - np.pi
            if abs(want) <= np.radians(95):
                ang[k] = a; lab[k] = "tracking"; tgt[k] = ball(t)
            else:
                ang[k] = E.REST; lab[k] = "watching its side"
        elif t < 13.6:                                      # take-off: every eye watches the ground under its side
            g = np.array([0.55 * np.cos(E.AZ[k]), 0.55 * np.sin(E.AZ[k]), -p[2]])
            ang[k] = E.look_at(k, g); lab[k] = "watching the ground"
        elif t < 16.6:
            if k in (0, 1):                                 # two neighbours converge on one point: stereo
                pt = np.array([0.50, 0.50, 0.15]) + np.array([0.12 * np.sin(2.2 * (t - 13.6)), -0.12 * np.sin(2.2 * (t - 13.6)), 0.10 * np.sin(3.1 * (t - 13.6))])
                ang[k] = E.look_at(k, pt); lab[k] = "stereo pair"; tgt[k] = p + R @ pt
            else:
                ph = 2 * np.pi * (t - 13.6) / 3.0
                ang[k] = [np.radians(55) * np.sin(ph + k), np.radians(5) + np.radians(20) * np.sin(ph * 0.5)]; lab[k] = "looking around"
    return E.pair_clip(ang), lab, tgt


def simulate():
    """Servo-like tracking of the commanded angles (2nd-order, rate and acceleration limited) at 240 Hz."""
    n = int(T_END * FPS) + 1
    x = np.tile(E.TUCK, (4, 1)).astype(float); v = np.zeros((4, 2))
    out = np.zeros((n, 4, 2)); wn = 22.0; dt = 1.0 / 240
    for j in range(n):
        out[j] = x
        for s in range(8):
            cmd, _, _ = targets(j / FPS + s * dt)
            a = np.clip(wn * wn * (cmd - x) - 2 * wn * v, -E.EYE_ACC, E.EYE_ACC)
            v = np.clip(v + a * dt, -E.EYE_RATE, E.EYE_RATE); x = x + v * dt
    return out


_ANG = None


def angles():
    global _ANG
    if _ANG is None:
        if os.path.exists("eyes_angles.npy"):
            _ANG = np.load("eyes_angles.npy")
        else:
            _ANG = simulate(); np.save("eyes_angles.npy", _ANG)
    return _ANG


F_T, F_B, F_M, F_S = font(34, True), font(26, True), font(22), font(18)
NAMES = ["front", "left", "back", "right"]


def hud(img, t, ang, lab, w):
    im = Image.fromarray(img); d = ImageDraw.Draw(im, "RGBA")
    d.rectangle([0, 0, W_IMG, 64], fill=(20, 22, 26, 200))
    d.text((24, 12), "CEPHALO-1  |  eyestalks: 4 crab/snail eyes, one per side, each on its own pan/tilt (proposed)", font=F_B, fill=(240, 240, 240))
    d.rectangle([20, 80, 700, 420], fill=(255, 255, 255, 205), outline=(60, 60, 60, 255))
    mode = "Standing" if w < 0.02 else ("Take-off (posed)" if w < 0.98 else "Flight pose (posed)")
    d.text((36, 92), mode, font=F_T, fill=(20, 20, 20))
    d.text((36, 140), f"t = {t:5.2f} s", font=F_M, fill=(40, 40, 40))
    rows = [("Per eye", "2 x Feetech STS3032 + XIAO ESP32S3 Sense"), ("Stalk", "TPU 95A tube Ø14, 90 mm; eye ball Ø36"),
            ("Limits", "pan ±135°, tilt −15…+95° (rises round the dome)"), ("Mass (est.)", f"{E.M_STALK*1000:.0f} g each, +{4*E.M_STALK*1000:.0f} g on the robot"),
            ("Tilt servo load", f"{E.loads()['tilt_static_x_stall']:.2f} × stall at 1 g"), ("Min gap to arms", "15 mm (stand / flight / unfurl samples)")]
    y = 178
    for k_, v_ in rows:
        d.text((36, y), k_, font=F_M, fill=(70, 70, 70)); d.text((230, y), v_, font=F_M, fill=(15, 15, 15)); y += 38
    x0, y0 = W_IMG - 600, 80
    d.rectangle([x0, y0, W_IMG - 20, y0 + 230], fill=(255, 255, 255, 205), outline=(60, 60, 60, 255))
    d.text((x0 + 14, y0 + 8), "Eye        pan        tilt       doing", font=F_S, fill=(30, 30, 30))
    for k in range(4):
        yy = y0 + 44 + k * 44
        d.text((x0 + 14, yy), NAMES[k], font=F_M, fill=(40, 40, 40))
        d.text((x0 + 100, yy), f"{np.degrees(ang[k, 0]):+5.0f}°", font=F_M, fill=(15, 15, 15))
        d.text((x0 + 200, yy), f"{np.degrees(ang[k, 1]):+5.0f}°", font=F_M, fill=(15, 15, 15))
        d.text((x0 + 300, yy), lab[k], font=F_M, fill=(180, 60, 20) if lab[k] in ("tracking", "stereo pair") else (60, 60, 60))
    d.rectangle([0, H_IMG - 40, W_IMG, H_IMG], fill=(20, 22, 26, 190))
    d.text((24, H_IMG - 32), "Kinematic animation: arms are posed, not simulated. Eye servos follow 240°/s, 2400°/s² limited references (assumed). "
           "Masses are estimates.", font=F_S, fill=(230, 230, 230))
    return np.asarray(im)


def render_frame(j):
    t = j / FPS
    ang = angles()[j]
    _, lab, tgt = targets(t)
    p, R, q, w = body_state(t)
    S = Scene()
    body_mesh(S, p, R, edf_ang=t * 40.0 * (w > 0.05))
    fold = np.radians(60) * (1 - smooth(w * 2.5))
    for i in range(8):
        arm_mesh(S, i, p, R, q, np.zeros(C.NJ), 55.0 * t * (w > 0.2) + i, fold, w > 0.4)
    for k in range(4):
        E.eye_mesh(S, k, ang[k, 0], ang[k, 1], p, R)
        pv, d, eye = E.eye_fk(k, ang[k, 0], ang[k, 1], p, R)
        if lab[k] != "tucked":                               # gaze ray
            far = eye + d * 0.30 if tgt[k] is None else tgt[k]
            S.add(frustum(eye + d * 0.02, far, 0.0016, 0.0016, [0.98, 0.80, 0.20] if tgt[k] is None else RED, n=6, caps=False))
    b = ball(t)
    if b is not None:
        S.add(sphere(b, 0.03, RED, n=16, m=10))
    if 13.6 <= t < 16.6 and tgt[0] is not None:
        S.add(sphere(tgt[0], 0.014, RED, n=12, m=8))
    az = np.radians(215 + 5.0 * t)
    c = np.array([p[0], p[1], p[2] + 0.11])
    dist = 1.25 + 0.30 * w
    cam = Camera(c + np.array([np.cos(az) * dist, np.sin(az) * dist, 0.62 - 0.25 * w]), c, fov_deg=40)
    img = render(S.prims, cam, W_IMG, H_IMG, ss=2, ground=(0.0, 0.0), fog=(4.0, 12.0))
    return hud(img, t, ang, lab, w)


def chunk(ci, n):
    N = int(T_END * FPS) + 1
    idx = np.array_split(np.arange(N), n)[ci]
    out = f"eyes_chunk_{ci:02d}.part.mp4"
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W_IMG}x{H_IMG}",
                           "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-crf", "18", "-preset", "veryfast", "-pix_fmt", "yuv420p", out],
                          stdin=subprocess.PIPE)
    for j in idx:
        ff.stdin.write(render_frame(j).tobytes())
    ff.stdin.close(); rc = ff.wait()
    if rc == 0:
        os.replace(out, f"eyes_chunk_{ci:02d}.mp4")
    print("chunk", ci, "rc", rc, len(idx), "frames")


def join(n):
    with open("eyes_chunks.txt", "w") as f:
        for i in range(n):
            f.write(f"file 'eyes_chunk_{i:02d}.mp4'\n")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", "eyes_chunks.txt", "-c", "copy",
                    "cephalo1_eyestalks.mp4"], check=True)


def check():
    """Clearance of the actual video motion: every frame, every stalk vs arms (true pose), dome and neighbours."""
    A = angles(); w_arm = w_dome = w_pair = 9.0
    for j in range(len(A)):
        _, _, q, w = body_state(j / FPS)
        Pa, ra = E.arm_cloud(np.degrees(q), w > 0.4, arms=range(8))
        pts = [E.stalk_points(k, *A[j, k]) for k in range(4)]
        full = [E.stalk_points(k, *A[j, k], s0=0.0) for k in range(4)]
        for k in range(4):
            P, r = pts[k]
            w_arm = min(w_arm, (np.linalg.norm(P[:, None] - Pa[None], axis=2) - r[:, None] - ra[None]).min())
            w_dome = min(w_dome, C.body_clearance(P, r, np.zeros(3)).min())
            Q, rq = full[(k + 1) % 4]; P, r = full[k]
            w_pair = min(w_pair, (np.linalg.norm(P[:, None] - Q[None], axis=2) - r[:, None] - rq[None]).min())
    v = np.abs(np.diff(A, axis=0)).max() * FPS
    print(f"video motion: min gap arms {w_arm*1000:.0f} mm, dome {w_dome*1000:.1f} mm, stalk-stalk {w_pair*1000:.0f} mm; peak eye rate {np.degrees(v):.0f} deg/s")


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "still":
        t = float(sys.argv[2]); Image.fromarray(render_frame(int(round(t * FPS)))).save(f"eyes_still_{t:.1f}.png")
    elif cmd == "chunk":
        chunk(int(sys.argv[2]), int(sys.argv[3]))
    elif cmd == "join":
        join(int(sys.argv[2]))
    elif cmd == "check":
        check()
