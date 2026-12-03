"""Chilo-1 walk video from chilo_walk.npz (MuJoCo states).  1920x1080, 30 fps.
python3 chilo_video.py still <t> [png]   |   chunk <i> <n>   |   join <n>
"""
import os, subprocess, sys, json
import numpy as np
import mujoco
from PIL import Image, ImageDraw, ImageFont
import chilo1 as C, chilo_walk as CW
from geom import box, frustum, sphere, merge, Scene
from render import Camera, render

W_, H_ = 1920, 1080
OUT = "chilo1_wave_walk.mp4"
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans%s.ttf"
INK, DIM, GOLD, ORG, GRN = (28, 34, 40), (95, 105, 115), (214, 150, 20), (225, 110, 25), (40, 150, 90)


def font(sz, bold=False):
    try:
        return ImageFont.truetype(FONT % ("-Bold" if bold else ""), sz)
    except OSError:
        return ImageFont.truetype("arial.ttf", sz)


def scene(m, d):
    sc = Scene(); last = -1
    for g in range(m.ngeom):
        if m.geom_rgba[g][3] == 0:
            continue
        p = d.geom_xpos[g].copy(); R = d.geom_xmat[g].reshape(3, 3).copy(); s = m.geom_size[g]; col = m.geom_rgba[g][:3]
        t = m.geom_type[g]; z = R[:, 2]
        if t == mujoco.mjtGeom.mjGEOM_BOX:
            mesh = box(p, R, 2 * s, col)
        elif t == mujoco.mjtGeom.mjGEOM_CYLINDER:
            mesh = frustum(p - z * s[1], p + z * s[1], s[0], s[0], col, n=20)
        elif t == mujoco.mjtGeom.mjGEOM_CAPSULE:
            mesh = merge([frustum(p - z * s[1], p + z * s[1], s[0], s[0], col, n=12, caps=False),
                          sphere(p - z * s[1], s[0], col, n=12, m=6), sphere(p + z * s[1], s[0], col, n=12, m=6)])
        else:
            mesh = sphere(p, s[0], col, n=14, m=8)
        b = m.geom_bodyid[g]
        sc.add(mesh, same=(b == last)); last = b
    return sc


class Ctx:
    def __init__(self):
        self.m = C.build(); self.d = mujoco.MjData(self.m)
        z = np.load("chilo_walk.npz")
        self.q, self.t, self.sw, self.load, self.down, self.com = z["qpos"], z["t"], z["sw"], z["load"], z["nfeet"], z["com"]
        self.met = json.load(open("chilo_walk.json"))
        k = np.ones(31) / 31
        pad = np.pad(self.com, ((15, 15), (0, 0)), mode="edge")
        self.cs = np.stack([np.convolve(pad[:, j], k, mode="valid") for j in range(3)], 1)      # smoothed camera target
        self.kinds = [kk for _, kk in C.joint_list()]
        self.N = len(self.t)

    def frame(self, f):
        m, d = self.m, self.d
        d.qpos[:] = self.q[f]; mujoco.mj_kinematics(m, d)
        t = float(self.t[f]); u = f / (self.N - 1)
        tgt = self.cs[f] * [1, 1, 0] + [0, 0, 0.07]
        az = np.radians(-62 + 74 * u); el = np.radians(24)
        eye = tgt + 1.45 * np.array([np.cos(az) * np.cos(el), np.sin(az) * np.cos(el), np.sin(el)])
        prims = scene(m, d).prims
        img = Image.fromarray(render(prims, Camera(eye, tgt, 34), W_, H_, ss=2, fog=(4, 11)))
        top = Image.fromarray(render(prims, Camera(self.cs[f] * [1, 1, 0] + [-0.001, 0, 2.3], self.cs[f] * [1, 1, 0], 30, up=(0, 1, 0)), 500, 500, ss=2, fog=(6, 12)))
        img.paste(top, (W_ - 500 - 36, H_ - 500 - 36))
        dr = ImageDraw.Draw(img)
        dr.rectangle([W_ - 536, H_ - 536, W_ - 36, H_ - 36], outline=INK, width=3)
        dr.text((W_ - 526, H_ - 530), "TOP VIEW", font=font(20, True), fill=INK)
        # ---- header
        dr.text((40, 30), "CHILO-1", font=font(54, True), fill=INK)
        dr.text((300, 52), "centipede sibling of Cephalo-1: first walk", font=font(28), fill=DIM)
        dr.text((40, 104), CW.phase_name(t), font=font(34, True), fill=ORG)
        g = self.met["gait"]
        lines = ["t = %4.1f s" % t,
                 "6 segments, 12 legs, 46 servos, %.1f kg (est.)" % self.met["mass_kg"],
                 "wave runs head to tail, left/right in antiphase",
                 "cycle %.1f s, stride %.0f mm, lift %.0f mm, %.1f cm/s" % (g["T"], g["stride_mm"], g["lift_mm"], g["speed_cm_s"]),
                 "spine yaw %.1f deg per joint" % abs(np.degrees(C.spine_yaw(CW.kap(t))))]
        for i, s in enumerate(lines):
            dr.text((40, 160 + 34 * i), s, font=font(24), fill=INK)
        # ---- footfall diagram (head at the top)
        x0, y0 = 150, 440
        dr.text((40, y0 - 78), "FEET ON THE FLOOR: %d of 12" % self.down[f].sum(), font=font(24, True), fill=INK)
        for i in range(C.NSEG):
            yy = y0 + 46 * i
            dr.rounded_rectangle([x0 - 26, yy - 17, x0 + 26, yy + 17], 6, fill=(34, 78, 84))
            for s in (1, -1):
                li = 2 * i + (0 if s > 0 else 1); xx = x0 - s * 62
                col = GOLD if C.is_flyer(i, s) else ORG
                dr.line([x0 - s * 26, yy, xx + s * 14, yy], fill=col, width=4)
                if self.down[f][li]:
                    dr.ellipse([xx - 14, yy - 14, xx + 14, yy + 14], fill=col, outline=INK, width=2)
                else:
                    dr.ellipse([xx - 14, yy - 14, xx + 14, yy + 14], outline=col, width=3)
        dr.text((x0 - 22, y0 - 42), "head", font=font(18), fill=DIM)
        dr.ellipse([40, y0 + 290, 62, y0 + 312], fill=GOLD); dr.text((72, y0 + 288), "claw-prop leg (XL Snap-Digit folded, unbuilt)", font=font(20), fill=INK)
        dr.ellipse([40, y0 + 322, 62, y0 + 344], fill=ORG); dr.text((72, y0 + 320), "plain foot", font=font(20), fill=INK)
        # ---- servo loads
        yb = y0 + 380
        dr.text((40, yb), "SERVO LOAD NOW (x stall)", font=font(24, True), fill=INK)
        names = {"cx": "coxa yaw  STS3215", "fm": "femur     STS3250", "tb": "tibia     STS3215", "sy": "spine yaw STS3215", "sp": "spine pitch STS3250"}
        for r, (kk, nm) in enumerate(names.items()):
            v = float(self.load[f][[j for j, x in enumerate(self.kinds) if x == kk]].max()); yy = yb + 40 + 32 * r
            dr.text((40, yy), nm, font=font(20), fill=INK)
            dr.rectangle([270, yy + 4, 470, yy + 22], outline=DIM, width=2)
            dr.rectangle([270, yy + 4, 270 + int(200 * min(v, 1)), yy + 22], fill=GRN if v < 0.6 else ORG)
            dr.text((482, yy), "%.2f" % v, font=font(20), fill=INK)
        dr.text((40, H_ - 62), "MuJoCo simulation, open-loop gait, stall-limited STS servos, friction 1.0.  Masses and pods are estimates; no parts printed yet.",
                font=font(20), fill=DIM)
        return np.asarray(img)


def enc(path):
    return subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W_}x{H_}", "-r", "30", "-i", "-",
                             "-c:v", "libx264", "-crf", "18", "-preset", "veryfast", "-pix_fmt", "yuv420p", path], stdin=subprocess.PIPE)


if __name__ == "__main__":
    cx = Ctx(); cmd = sys.argv[1]
    if cmd == "still":
        f = int(round(float(sys.argv[2]) * 30)); out = sys.argv[3] if len(sys.argv) > 3 else f"chilo_still_{f:04d}.png"
        Image.fromarray(cx.frame(min(f, cx.N - 1))).save(out); print(out)
    elif cmd == "chunk":
        i, n = int(sys.argv[2]), int(sys.argv[3]); fr = np.array_split(np.arange(cx.N), n)[i]
        p = enc(f"chilo_c{i}.part.mp4")
        for f in fr:
            p.stdin.write(cx.frame(f).tobytes())
        p.stdin.close()
        if p.wait() == 0: os.replace(f"chilo_c{i}.part.mp4", f"chilo_c{i}.mp4")
    elif cmd == "join":
        n = int(sys.argv[2])
        open("chilo_list.txt", "w").write("".join(f"file 'chilo_c{i}.mp4'\n" for i in range(n)))
        subprocess.check_call(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", "chilo_list.txt", "-c", "copy", OUT]); print(OUT)
