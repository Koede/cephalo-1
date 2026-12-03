"""Video of the tripod take-off (MuJoCo states from tripod4.py): resting on the folded Trivet rotor -> arms unfurl ->
claw-props unload the tripod -> lift-off -> the rotor unfolds in the air -> spins up -> hover -> climb.

python3 tripod_video.py still <t> [case]      -> tripod_still_<t>.png
python3 tripod_video.py chunk <i> <n> [case]  -> tripod_chunk_<i>.mp4
python3 tripod_video.py join <n> [case]       -> cephalo1_tripod_takeoff.mp4
"""
import os, sys, subprocess, json, numpy as np
from PIL import Image, ImageDraw
CASE = sys.argv[-1] if sys.argv[-1] in ("base", "pess", "soc60") else "base"
_argv = sys.argv; sys.argv = [sys.argv[0], CASE]
import tripod4 as P
sys.argv = _argv
import cephalo4 as C
import trivet as T
import viz4 as V4
from geom import frustum, sphere, torus, Scene
from render import Camera, render

W_IMG, H_IMG = 1920, 1080
FPS = 30
COL = dict(blade=[0.16, 0.17, 0.19], toe=[0.95, 0.55, 0.15], link=[0.78, 0.80, 0.83], runner=[0.95, 0.80, 0.25], hub=[0.62, 0.64, 0.68],
           mast=[0.45, 0.47, 0.52], cage=[0.55, 0.57, 0.60], motor=[0.15, 0.20, 0.42], shaft=[0.80, 0.82, 0.85])
Z = np.load(f"tripod4_{CASE}.npz")
INFO = json.load(open(f"tripod4_{CASE}.json"))
PARTS = None


def mesh_of(man):
    me = man.to_mesh()
    return np.asarray(me.vert_properties)[:, :3] * 1e-3, np.asarray(me.tri_verts).astype(np.int64)


def build_parts():
    body, toe = T.blade_solids(); sleeve, lugs = T.runner_solids(0.0); core, cheeks = T.hub_solids(); mast, cage, motor = T.static_solids()
    link = T.link_solid(np.array([0.0, 0.0]), np.array([T.L_LINK, 0.0]))
    return {k: mesh_of(v) for k, v in dict(blade=body, toe=toe, runner=sleeve + lugs, hub=core + cheeks, mast=mast, cage=cage, motor=motor,
                                           link=link, shaft=T.shaft_solid()).items()}


def Rz(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def Ry(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def add(S, name, Rl, pl, pb, Rb, same=False):
    """Part in the rotor frame (Rl, pl) placed on the body (pb, Rb); the rotor frame sits Z_HINGE below the plate."""
    V, F = PARTS[name]
    Vb = V @ Rl.T + pl + [0, 0, T.Z_HINGE * 1e-3]
    S.add((Vb @ Rb.T + pb, F, np.tile(COL[name], (len(F), 1))), same=same)


def trivet_mesh(S, pb, Rb, betas, psi, rpm):
    beta = float(np.mean(betas))
    s = T.TRAVEL if beta > T.BETA_L - 0.05 else float(np.clip(T.drop_of_beta(beta), 0, T.TRAVEL))
    h = T.H_F - s
    I, z0 = np.eye(3), np.zeros(3)
    for n in ("cage", "motor", "mast"):
        add(S, n, I, z0, pb, Rb)
    Rp = Rz(psi)
    add(S, "shaft", Rp, z0, pb, Rb); add(S, "hub", Rp, z0, pb, Rb)
    add(S, "runner", Rp, np.array([0, 0, h * 1e-3]), pb, Rb)
    A = np.array([T.R_RUN, h])
    for k in range(3):
        bk = float(betas[k])
        B = T.horn_pin(bk); th = -np.arctan2(B[1] - A[1], B[0] - A[0])
        Rk = Rz(psi + k * 2 * np.pi / 3)
        Rbl = Rk @ Ry(bk * T.DEG); pbl = Rk @ np.array([T.R_H * 1e-3, 0, 0])
        add(S, "blade", Rbl, pbl, pb, Rb, same=k > 0); add(S, "toe", Rbl, pbl, pb, Rb, same=k > 0)
        add(S, "link", Rk @ Ry(th), Rk @ np.array([A[0] * 1e-3, 0, A[1] * 1e-3]), pb, Rb, same=k > 0)
    if rpm > 900:
        S.add(torus(pb + Rb @ [0, 0, T.Z_HINGE * 1e-3], Rb[:, 2], T.R_TIP * 1e-3, 0.0018, [0.35, 0.37, 0.40], n=72, m=4))


def body_mesh(S, p, R):
    T_ = lambda v: p + R @ np.asarray(v, float)
    S.add(frustum(T_([0, 0, 0]), T_([0, 0, 0.006]), 0.125, 0.125, V4.GREY, n=48))
    V, F, Cc = sphere(np.zeros(3), 1.0, V4.WHITE, n=40, m=20)
    V[:, 2] = np.maximum(V[:, 2], 0.0)
    S.add(((V * [0.125, 0.125, 0.150] + [0, 0, 0.006]) @ R.T + p, F, Cc))
    S.add(torus(T_([0, 0, 0.118]), R[:, 2], 0.058, 0.006, V4.GREY, ref=R[:, 0]))
    for i in range(8):
        a = np.radians(22.5 + 45 * i); d = np.array([np.cos(a), np.sin(a), 0])
        S.add(frustum(T_(d * 0.100 + [0, 0, 0.039]), T_(d * 0.110 + [0, 0, 0.039]), 0.031, 0.031, V4.DARK, n=20), same=i > 0)


SPIN = None


def claw_spin():
    """Visual claw spin angle (integrates sqrt(thrust)) and fold (60 deg folded until the claw-prop spins)."""
    dt = np.diff(Z["t"], prepend=0)
    return np.cumsum(np.sqrt(np.clip(Z["fan"], 0, None)) * dt[:, None], 0) * 9.0


def frame(j):
    global PARTS, SPIN
    if PARTS is None:
        PARTS = build_parts(); SPIN = claw_spin()
    p, R, q, c = Z["p"][j], Z["R"][j], Z["q"][j], Z["c"][j]
    rpm = float(Z["rpm"][j]); t = float(Z["t"][j])
    psi = float(Z["psi_rel"][j]) if rpm < 300 else 0.31 * 2 * np.pi * j
    S = Scene()
    body_mesh(S, p, R)
    trivet_mesh(S, p, R, Z["beta"][j], psi, rpm)
    fan = Z["fan"][j]
    fold = np.radians(60) * (1 - np.clip(fan / 2.5, 0, 1))
    for i in range(8):
        V4.arm_mesh(S, i, p, R, q[i], c[i], SPIN[j][i], fold[i], fan[i] > 1.0)
    cam = camera(t, p)
    img = render(S.prims, cam, W_IMG, H_IMG, ss=2, ground=(p[0], p[1]), fog=(4.0, 12.0))
    return hud(img, j)


def mjs(u):
    u = np.clip(u, 0, 1); return u ** 3 * (10 - 15 * u + 6 * u * u)


def camera(t, p):
    keys = [(0.0, 205, 1.55, 0.42, 0.22), (3.5, 225, 1.65, 0.45, 0.30), (5.6, 238, 1.95, 0.40, 0.45), (7.8, 250, 1.30, 0.45, 0.62),
            (10.3, 268, 1.75, 0.70, 0.66), (12.8, 290, 2.15, 0.85, 0.72), (19.5, 330, 2.35, 1.10, 0.95)]
    for (t0, *a), (t1, *b) in zip(keys[:-1], keys[1:]):
        if t <= t1:
            u = mjs((t - t0) / (t1 - t0)); az, dist, ez, tz = [x + (y - x) * u for x, y in zip(a, b)]
            break
    else:
        _, az, dist, ez, tz = keys[-1]
    tz = max(tz, p[2] - 0.05)
    a = np.radians(az)
    eye = np.array([p[0] + np.cos(a) * dist, p[1] + np.sin(a) * dist, ez + (p[2] - 0.30) * 0.6])
    tgt = np.array([p[0], p[1], tz])
    r = np.cross(tgt - eye, [0, 0, 1.0]); r /= np.linalg.norm(r)
    off = r * 0.10 * np.linalg.norm(tgt - eye)
    return Camera(eye - off, tgt - off, fov_deg=40)


F_B, F_M, F_S = V4.font(26, True), V4.font(22), V4.font(18)


def hud(img, j):
    im = Image.fromarray(img); d = ImageDraw.Draw(im, "RGBA")
    ph = int(Z["ph"][j])
    d.rectangle([0, 0, W_IMG, 64], fill=(20, 22, 26, 200))
    d.text((24, 12), "CEPHALO-1  |  Take-off from the Trivet tripod on the claw-props, then the belly rotor unfolds in the air",
           font=F_B, fill=(240, 240, 240))
    d.rectangle([20, 80, 860, 440], fill=(255, 255, 255, 205), outline=(60, 60, 60, 255))
    y = 92
    d.text((36, y), f"{ph + 1}  {P.PHASES[ph]}", font=F_B, fill=(20, 20, 20)); y += 44
    d.text((36, y), f"t = {Z['t'][j]:5.2f} s", font=F_M, fill=(40, 40, 40)); y += 36
    fan = Z["fan"][j]; on = fan > 0.5
    rows = [("Robot (est.)", f"{INFO['m']:.2f} kg, XL claw-props, 1 pack"),
            ("Tripod load", f"{Z['legF'][j]:.0f} N" if ph < 3 else "airborne"),
            ("Belly rotor", f"{Z['rpm'][j]:.0f} rpm  {Z['Tr'][j]:.1f} N  droop {np.mean(Z['beta'][j]):.1f} deg"),
            ("Claw-props", (f"{fan[on].mean():.1f} N each ({fan.max() / Z['fmax'][j] * 100:.0f} % of max)" if on.any() else "stopped, fingers folded")),
            ("Yaw hold", f"lean {Z['lean'][j]:+.1f} deg vs {Z['tau'][j]:.2f} N m, heading {Z['yaw'][j]:+.1f} deg"),
            ("Pack", f"{Z['V'][j]:.1f} V   {Z['I'][j]:.0f} A   {Z['soc'][j] * 100:.0f} %"),
            ("Worst servo / body tilt", f"{Z['servo'][j]:.2f} x stall   /   {Z['tilt'][j]:.1f} deg")]
    for a, b in rows:
        d.text((36, y), a, font=F_M, fill=(70, 70, 70)); d.text((330, y), b, font=F_M, fill=(15, 15, 15)); y += 38
    subs = ["Toes rest on the floor, so the arms carry nothing; the robot stands on its folded propeller",
            "Arms lift their toes and unfurl root to tip in a wave: 1+5, 2+6, 3+7, 0+4",
            "XL claw-props spin up and take the weight off the three blade-legs",
            "Lift-off sensed; it climbs 40 cm so the folded legs are well clear of the floor",
            "The motor turns forward: the runner climbs the fixed mast thread and pulls the legs up into a rotor",
            "Off the thread, centrifugal force seats the blades; the motor's reaction torque is held by leaning every claw axis",
            "Rotor carries 46 N of the 110 N; each claw-prop only 8 N",
            "Climb on rotor + claw-props", "Hover"]
    d.rectangle([20, H_IMG - 100, W_IMG - 20, H_IMG - 52], fill=(255, 255, 255, 205), outline=(60, 60, 60, 255))
    d.text((36, H_IMG - 92), subs[ph], font=F_M, fill=(150, 30, 20))
    d.rectangle([0, H_IMG - 40, W_IMG, H_IMG], fill=(20, 22, 26, 190))
    d.text((24, H_IMG - 32), "MuJoCo full-robot sim. Thrusts, masses, pack resistance and motor limits are estimates; screw/toggle linkage rigid; "
           "lift-off sensed from contact force (real robot: IMU + ToF).", font=F_S, fill=(230, 230, 230))
    return np.asarray(im)


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "still":
        t = float(sys.argv[2]); j = int(np.argmin(np.abs(Z["t"] - t)))
        Image.fromarray(frame(j)).save(f"tripod_still_{t:.1f}.png"); print("saved", j, Z["t"][j])
    elif cmd == "chunk":
        ci, n = int(sys.argv[2]), int(sys.argv[3])
        idx = np.array_split(np.arange(len(Z["t"])), n)[ci]
        out = f"tripod_chunk_{ci:02d}.part.mp4"
        ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W_IMG}x{H_IMG}", "-r", str(FPS),
                               "-i", "-", "-c:v", "libx264", "-crf", "18", "-preset", "veryfast", "-pix_fmt", "yuv420p", out], stdin=subprocess.PIPE)
        for j in idx:
            ff.stdin.write(frame(j).tobytes())
        ff.stdin.close(); rc = ff.wait()
        if rc == 0:
            os.replace(out, f"tripod_chunk_{ci:02d}.mp4")
        print("chunk", ci, "rc", rc, len(idx), "frames")
    elif cmd == "join":
        n = int(sys.argv[2])
        with open("tripod_chunks.txt", "w") as f:
            for i in range(n):
                f.write(f"file 'tripod_chunk_{i:02d}.mp4'\n")
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", "tripod_chunks.txt", "-c", "copy",
                        "cephalo1_tripod_takeoff.mp4"], check=True)
