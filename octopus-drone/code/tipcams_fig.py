"""Figure for the tentacle-tip cameras: flight pose and guard pose with the tip-camera view cones, and coverage maps.
python3 tipcams4.py figure  (or python3 tipcams_fig.py) -> cephalo1_tipcams.png
"""
import numpy as np
from PIL import Image, ImageDraw
import cephalo4 as C
import eyes4 as E
import tipcams4 as T
from geom import frustum, box, Scene, frame_z
from render import Camera, render
from viz4 import body_mesh, arm_mesh, font

DEG = np.pi / 180
YEL = [0.98, 0.80, 0.20]
F_B, F_M, F_S = font(26, True), font(20), font(16)
COLS = {0: (70, 72, 78), 1: (60, 120, 210), 2: (240, 150, 40), 3: (70, 180, 110)}     # nobody, stalks, tips, both


def scene(q_deg, p, stalk_ang, fan):
    q_all = np.radians(q_deg) if np.ndim(q_deg) == 2 else np.tile(np.radians(q_deg), (8, 1))
    S = Scene(); R = np.eye(3)
    body_mesh(S, p, R, 0.0)
    for i in range(8):
        arm_mesh(S, i, p, R, q_all[i], np.zeros(C.NJ), 0.4 * i, 0.0 if fan else np.radians(60), fan)
        o, n = T.tip_cam(i, q_all[i])
        o = p + o; segs, _ = C.arm_fk(i, q_all[i]); _, Rl = C.at_s(segs, T.S_CAM)
        S.add(box(o - n * 0.004, np.stack([Rl[:, 0], np.cross(n, Rl[:, 0]), n], 1), [0.020, 0.018, 0.008], [0.10, 0.10, 0.12]))
        S.add(frustum(o, o + n * 0.005, 0.005, 0.006, [0.15, 0.62, 0.72], n=12))
        Rc = frame_z(n, Rl[:, 0]); ca = T.CONE["wide"]; L = 0.22
        rim = []
        for a in np.linspace(0, 2 * np.pi, 25):
            d = Rc @ np.array([np.sin(ca) * np.cos(a), np.sin(ca) * np.sin(a), np.cos(ca)])
            rim.append(o + d * L)
        for j in range(0, 24, 6):
            S.add(frustum(o + n * 0.006, rim[j], 0.0012, 0.0012, YEL, n=5, caps=False), same=j > 0)
        for j in range(24):
            S.add(frustum(rim[j], rim[j + 1], 0.0012, 0.0012, YEL, n=5, caps=False), same=True)
    for k in range(4):
        E.eye_mesh(S, k, stalk_ang[0], stalk_ang[1], p, R)
    return S


def panel(q_deg, p, stalk_ang, fan, title, sub, az=215, dist=1.45, h=0.55, W=960, H=640):
    S = scene(q_deg, p, stalk_ang, fan)
    c = p + np.array([0, 0, 0.17])
    cam = Camera(c + np.array([np.cos(az * DEG) * dist, np.sin(az * DEG) * dist, h]), c, fov_deg=40)
    im = Image.fromarray(render(S.prims, cam, W, H, ss=2, ground=(0.0, 0.0), fog=(4.0, 12.0)))
    d = ImageDraw.Draw(im, "RGBA")
    d.rectangle([0, 0, W, 66], fill=(20, 22, 26, 200))
    d.text((16, 6), title, font=F_B, fill=(240, 240, 240)); d.text((16, 40), sub, font=F_S, fill=(220, 220, 220))
    return im


def map_image(q_deg, tucked, title, W=960, H=330):
    D = T.sphere_dirs(9000)
    cv = T.coverage(q_deg, D, faces=("ventral",), tucked=tucked)
    code = cv["stalk"].astype(int) + 2 * cv["tip_ventral_wide"].astype(int)
    im = Image.new("RGB", (W, H), (245, 245, 243)); d = ImageDraw.Draw(im)
    x0, y0, w, h = 70, 44, W - 90, H - 84
    az = np.degrees(np.arctan2(D[:, 1], D[:, 0])); el = np.degrees(np.arcsin(D[:, 2]))
    for a, e, c in zip(az, el, code):
        x = x0 + (a + 180) / 360 * w; y = y0 + (90 - e) / 180 * h
        rx = 4.2 / max(np.cos(e * DEG), 0.15)
        d.ellipse([x - rx, y - 3.2, x + rx, y + 3.2], fill=COLS[int(c)])
    d.rectangle([x0, y0, x0 + w, y0 + h], outline=(40, 40, 40))
    d.text((x0, 8), title, font=F_M, fill=(20, 20, 20))
    for e in (90, 30, 0, -30, -90):
        y = y0 + (90 - e) / 180 * h; d.text((8, y - 9), f"{e:+d}°", font=F_S, fill=(60, 60, 60))
    for a in (-180, -90, 0, 90, 180):
        x = x0 + (a + 180) / 360 * w; d.text((x - 18, y0 + h + 4), f"{a:+d}°", font=F_S, fill=(60, 60, 60))
    lx = x0 + 150
    for lab, c in (("nobody", 0), ("eyestalks only", 1), ("tip cameras only", 2), ("both", 3)):
        d.rectangle([lx, y0 + h + 26, lx + 16, y0 + h + 40], fill=COLS[c]); d.text((lx + 22, y0 + h + 22), lab, font=F_S, fill=(30, 30, 30))
        lx += 60 + 9 * len(lab)
    return im


def main():
    a = panel(E.POSES["flight (tulip)"], np.array([0, 0, 0.9]), E.REST, True, "Flight: a camera on every tentacle tip",
              "ventral face, tilted 35° toward the root, 120° wide lens (yellow cones). Tips look out and down; stalks look around.", h=0.35, dist=1.7)
    b = panel(T.GUARD, np.array([0, 0, 0.098]), E.TUCK, False, "Guard pose: arms closed over the tucked eyestalks",
              "the arms hide the stalks; the 8 tip cameras keep watching outward. Posed, not simulated.", h=0.75, dist=1.5)
    ma = map_image(E.POSES["flight (tulip)"], False, "Flight: which directions can be seen (azimuth × elevation, distant scenery)")
    mb = map_image(T.GUARD, True, "Guard pose, stalks tucked: which directions can be seen")
    out = Image.new("RGB", (1920, 640 + 330), (245, 245, 243))
    out.paste(a, (0, 0)); out.paste(b, (960, 0)); out.paste(ma, (0, 640)); out.paste(mb, (960, 640))
    out.save("cephalo1_tipcams.png"); print("saved cephalo1_tipcams.png")


if __name__ == "__main__":
    main()
