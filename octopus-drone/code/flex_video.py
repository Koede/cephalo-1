"""Flex-flight video and stills (1920x1080, 30 fps; HUD laid out on a 1280x720 grid and scaled by K).
python3 flex_video.py still <scene> <t>        -> fstill_<scene>_<t>.png      (scene: tour | fail | edf)
python3 flex_video.py chunk <scene> <i> <n>    -> fchunk_<scene>_<i>.mp4
python3 flex_video.py join <n_tour> <n_fail> <n_edf>   -> cephalo1_flex_flight.mp4
python3 flex_video.py gallery                  -> cephalo1_flex_modes.png (the 9 modes, static poses)
"""
import os, sys, subprocess, json
os.environ.setdefault("CEPH_PROP", "xl"); os.environ.setdefault("CEPH_PACKS", "2")
import numpy as np
from PIL import Image, ImageDraw
import cephalo4 as C
import flex4 as F                                   # sets C.CLAW_R to the 7.5 in claw-prop
import flexsim4 as FS
import states4 as ST
import viz4 as V
from geom import frustum, Scene, sphere
from render import Camera, render

W, H = 1920, 1080
K = W / 1280
TITLE = dict(carry="SIDECAR CARRY: 0.5 kg box, two right arms", stow="SIDECAR STOW: box over the dome onto the shoulders of arms 1 + 2", odd="ODD MODES, BATCH 2", tour="1 / 3  MODE TOUR", fail="2 / 3  ROTOR FAILURES (3 adjacent rotors, one after another)", edf="3 / 3  EDF FAILURE, THEN A ROTOR")
F_H, F_B, F_M, F_S, F_X = (V.font(int(30 * K), True), V.font(int(20 * K), True), V.font(int(17 * K)), V.font(int(14 * K)), V.font(int(12 * K)))
_Z = {}


def load(scene):
    if scene not in _Z:
        Z = np.load(f"flexsim_{scene}.npz", allow_pickle=True)
        dt = np.diff(Z["t"], prepend=0)
        spin = np.cumsum(np.sqrt(np.clip(Z["fan"], 0, None)) * dt[:, None], 0) * 9.0
        _Z[scene] = (Z, spin, json.load(open(f"flexsim_{scene}.json")))
    return _Z[scene]


def robot_scene(p, R, q, c, t, spin, fan, edf, dead, work=False):
    """work=True: stopped rotors are arms working as hands (claw folded, not drawn as failed)."""
    S = Scene()
    V.body_mesh(S, p, R, edf_ang=t * 40.0 * (edf > 1))
    for i in range(8):
        fold = np.radians(60) if dead[i] else np.radians(60) * (1 - np.clip(fan[i] / 2.5, 0, 1))
        V.arm_mesh(S, i, p, R, q[i], c[i], spin[i], fold, fan[i] > 1.0, warn=bool(dead[i]) and not work)
    return S


class Scaled:
    """ImageDraw wrapper: coordinates are given on the 1280x720 layout grid."""

    def __init__(self, d): self.d = d

    def _s(self, xy): return [float(v) * K for v in xy]

    def rectangle(self, xy, **k): self.d.rectangle(self._s(xy), **k)

    def ellipse(self, xy, **k): self.d.ellipse(self._s(xy), **k)

    def line(self, xy, width=1, **k): self.d.line(self._s(xy), width=max(1, int(round(width * K))), **k)

    def text(self, xy, s, **k): self.d.text((xy[0] * K, xy[1] * K), s, **k)

    def textlength(self, s, font): return self.d.textlength(s, font=font) / K


def hud(img, scene, Z, j, hz):
    im = Image.fromarray(img); d = Scaled(ImageDraw.Draw(im, "RGBA"))
    W, H = 1280, 720                                  # layout grid
    d.rectangle([0, 0, W, 40], fill=(20, 22, 26, 205))
    d.text((14, 8), "CEPHALO-1 FLEX FLIGHT  |  rotors at unequal heights", font=F_B, fill=(240, 240, 240))
    d.text((W - 14 - d.textlength(TITLE[scene], font=F_M), 10), TITLE[scene], font=F_M, fill=(200, 205, 215))
    # left panel
    d.rectangle([12, 52, 560, 232], fill=(255, 255, 255, 205), outline=(60, 60, 60, 255))
    d.text((24, 58), str(Z["label"][j]), font=F_H, fill=(20, 20, 20))
    d.text((24, 96), str(Z["sub"][j]), font=F_S, fill=(60, 60, 60))
    note = str(Z["note"][j])
    if note: d.text((24, 118), note, font=F_M, fill=(190, 25, 25))
    exy = np.linalg.norm(Z["com"][j][:2] - Z["xyref"][j]) * 100
    live = ~Z["dead"][j]
    edf_txt = "FAILED" if Z["edf_dead"][j] else f"{Z['edf'][j]:4.1f} N"
    rows = [f"t {Z['t'][j]:5.1f} s    height {Z['qpos'][j][2]:.2f} m    position error {exy:4.1f} cm    tilt {Z['tilt'][j]:4.1f} deg",
            f"rotor heights spread {np.ptp(hz[live]) * 1000:4.0f} mm    thrust {Z['fan'][j][live].min():4.1f} .. {Z['fan'][j][live].max():4.1f} N",
            f"EDF {edf_txt}    battery {Z['V'][j]:4.1f} V  {Z['I'][j]:3.0f} A  {Z['soc'][j] * 100:3.0f} %    worst servo {Z['servo_arm'][j].max():.2f} x stall"]
    for n, s in enumerate(rows):
        d.text((24, 146 + 26 * n), s, font=F_S, fill=(30, 30, 30))
    # right panel: per-rotor height (dot on a rail) and thrust (bar)
    x0, y0, x1, y1 = W - 392, 52, W - 12, 300
    d.rectangle([x0, y0, x1, y1], fill=(255, 255, 255, 205), outline=(60, 60, 60, 255))
    d.text((x0 + 12, y0 + 6), "per rotor: height above plate (mm) / thrust (N)", font=F_S, fill=(30, 30, 30))
    top, bot = y0 + 44, y1 - 34
    zlo, zhi = -0.15, 0.50
    yz = lambda z: bot - (np.clip(z, zlo, zhi) - zlo) / (zhi - zlo) * (bot - top)
    d.line([x0 + 30, yz(0), x1 - 10, yz(0)], fill=(150, 150, 150, 255), width=1)
    d.text((x0 + 6, yz(0) - 7), "0", font=F_X, fill=(90, 90, 90)); d.text((x0 + 4, yz(0.4) - 7), "400", font=F_X, fill=(90, 90, 90))
    for i in range(8):
        cx = x0 + 52 + i * 43
        d.line([cx - 9, top, cx - 9, bot], fill=(170, 170, 170, 255), width=1)
        dead = bool(Z["dead"][j][i])
        y = yz(hz[i])
        work = scene in ("carry", "stow")
        d.ellipse([cx - 15, y - 6, cx - 3, y + 6], fill=((120, 120, 120) if work else (200, 40, 40)) if dead else (35, 95, 190), outline=(20, 20, 20))
        # thrust bar 0..28 N with the arm's ceiling tick
        fh = lambda f: bot - np.clip(f, 0, 28) / 28.0 * (bot - top)
        d.rectangle([cx + 2, top, cx + 14, bot], outline=(140, 140, 140))
        if not dead:
            f = float(Z["fan"][j][i]); frac = f / max(float(Z["cap"][j][i]), 1e-6)
            col = (40, 160, 70) if frac < 0.7 else ((230, 160, 30) if frac < 0.95 else (210, 40, 40))
            d.rectangle([cx + 2, fh(f), cx + 14, bot], fill=col)
            yc = fh(float(Z["cap"][j][i])); d.line([cx, yc, cx + 16, yc], fill=(20, 20, 20, 255), width=2)
            d.text((cx - 12, bot + 16), f"{f:2.0f}", font=F_X, fill=(30, 30, 30))
        elif work:
            d.text((cx - 16, bot + 16), "HAND", font=F_X, fill=(70, 70, 70))
        else:
            d.line([cx + 2, top, cx + 14, bot], fill=(200, 40, 40, 255), width=2); d.line([cx + 14, top, cx + 2, bot], fill=(200, 40, 40, 255), width=2)
            d.text((cx - 14, bot + 16), "OUT", font=F_X, fill=(190, 25, 25))
        d.text((cx - 6, bot + 3), str(i), font=F_X, fill=(30, 30, 30))
    d.rectangle([0, H - 26, W, H], fill=(20, 22, 26, 200))
    foot = ("MuJoCo full-robot sim, real time. The box rests on the two arms by contact; the hands hold it through spring ties (no finger model). "
            "Thrust and masses are estimates." if scene == "carry" else
            "MuJoCo full-robot sim, real time. The box rests on arms 1 + 2 and the dome by contact (friction 0.8); the hands hold it through spring ties "
            "(no finger model). Thrust and masses are estimates." if scene == "stow" else
            "MuJoCo full-robot sim, real time: gravity, battery sag, prop reaction torque. Thrust, masses, wake loss, failure detection time "
            "are estimates. Black tick = thrust the arm can carry in its pose.")
    d.text((10, H - 21), foot, font=F_X, fill=(230, 230, 230))
    return np.asarray(im)


def frame(scene, j):
    Z, spin, J = load(scene)
    p, R, q, c, _ = ST.state(Z["qpos"][j])
    t = float(Z["t"][j])
    S = robot_scene(p, R, q, c, t, spin[j], Z["fan"][j], Z["edf"][j], Z["dead"][j], work=scene in ("carry", "stow"))
    if scene in ("carry", "stow"):                   # the box and the two pedestals (carry4 / stow4)
        import carry4 as K
        from geom import box as gbox
        global _BX
        if "_BX" not in globals(): _BX = np.load(f"{scene}_box.npz")
        S.add(gbox(_BX["p"][j], _BX["R"][j], K.BOX, [0.80, 0.62, 0.38]))
        for x in (0.0, K.DEST_X):
            S.add(frustum([x, K.Y_PED, 0], [x, K.Y_PED, K.Z_PED], K.PED_R, K.PED_R, [0.55, 0.57, 0.60], n=24))
    hz = np.array([F.hub_of(i, q[i])[0][2] for i in range(8)])
    if scene == "tour":                              # the two gap posts
        for x in (-FS.GAP_W / 2, FS.GAP_W / 2):
            S.add(frustum([x, FS.GAP_Y, 0], [x, FS.GAP_Y, 2.0], 0.02, 0.02, [0.85, 0.45, 0.15], n=12))
    tgt = np.array([p[0], p[1], p[2] + 0.17])
    az = np.radians(215 + 5.0 * t)
    lab = str(Z["label"][j])
    if scene == "carry": az = np.radians(232 + 3.2 * t)      # stay on the box side
    cam_h, cam_d = 0.40, 2.0
    if scene == "stow":                              # follow the box: pedestal side, round the front as it crosses the dome, shelf side from above
        from scipy.interpolate import PchipInterpolator
        key = np.array([[0, 235, 0.45, 2.0], [8, 251, 0.45, 2.0], [13.6, 385, 0.95, 1.8], [21, 400, 0.85, 1.8], [30.8, 425, 0.85, 1.8], [38.3, 415, 0.95, 1.8],
                        [44.6, 292, 0.5, 2.0], [54.7, 262, 0.45, 2.0]])
        a_, cam_h, cam_d = PchipInterpolator(key[:, 0], key[:, 1:])(min(t, 54.7)); az = np.radians(a_)
    if scene == "odd" and 17.45 < t < 43.6:          # orbit the other way round here, so the slit wall never hides the robot
        u = np.clip((t - 17.45) / 26.15, 0, 1); az = np.radians(302.25 - 229.25 * u ** 3 * (10 - 15 * u + 6 * u * u))
    if scene == "odd":                               # letterbox beams + posts, slit wall panels (flexoddsim4)
        import flexoddsim4 as OS
        from geom import box
        for sg in (-1, 1):
            S.add(box([0, OS.BOX_Y, OS.BOX_ZC + sg * (OS.BOX_H / 2 + 0.025)], np.eye(3), [2.6, 0.05, 0.05], [0.85, 0.45, 0.15]))
            S.add(frustum([sg * 1.3, OS.BOX_Y, 0], [sg * 1.3, OS.BOX_Y, OS.BOX_ZC + OS.BOX_H / 2 + 0.05], 0.02, 0.02, [0.55, 0.57, 0.60], n=10))
            c = OS.SLIT_C + sg * (OS.SLIT_W / 2 + 0.45) * OS.NRM
            Rw = np.stack([[OS.DIR[0], OS.DIR[1], 0], [OS.NRM[0], OS.NRM[1], 0], [0, 0, 1.0]], 1)
            S.add(box([c[0], c[1], 0.95], Rw, [0.04, 0.9, 1.9], [0.85, 0.45, 0.15]))
    if scene == "odd" and lab.startswith("PANCAKE: through"):     # side-on, along the beams: shows the height of the slot
        tg = np.array([0.0, 0.5 * p[1] + 0.5 * OS.BOX_Y, 1.03])
        cam = Camera([-3.3, OS.BOX_Y - 0.5, 1.20], tg, fov_deg=40)
    elif scene == "odd" and lab.startswith("BLADE: sideways"):    # from above and behind, along the blade's plane
        e = OS.P_SLIT0 - 0.9 * OS.DIR; tg = 0.5 * (p[:2] + OS.SLIT_C)
        cam = Camera([e[0], e[1], 3.4], [tg[0], tg[1], 1.1], fov_deg=40)
    elif scene == "tour" and str(Z["label"][j]).startswith("NARROW: through"):
        az = np.radians(255)                         # look along the flight path, from above, through the posts
        cam = Camera(tgt + np.array([np.cos(az) * 2.1, np.sin(az) * 2.1, 1.15]), tgt, fov_deg=40)
    else:
        cam = Camera(tgt + np.array([np.cos(az) * cam_d, np.sin(az) * cam_d, cam_h]), tgt, fov_deg=40)
    img = render(S.prims, cam, W, H, ss=2, ground=(p[0], p[1]), fog=(5.0, 14.0))
    return hud(img, scene, Z, j, hz)


def gallery(names=None, src="flex_modes.json", out_name="cephalo1_flex_modes.png"):
    modes = json.load(open(src)); tiles = []
    p = np.array([0, 0, 0.55]); R = np.eye(3)
    for name in (names or F.ORDER):
        Q = F.mode_Q(name); m = modes[name]
        S = robot_scene(p, R, Q, np.zeros((8, 8)), 0.0, np.zeros(8), np.array(m["f"]), 30.0, np.zeros(8, bool))
        tgt = p + [0, 0, 0.17]; a = np.radians(200)
        cam = Camera(tgt + np.array([np.cos(a) * 1.5, np.sin(a) * 1.5, 0.22]), tgt + [0, 0, 0.04], fov_deg=40)
        im = Image.fromarray(render(S.prims, cam, 640, 360, ss=2, ground=(0, 0), fog=(5.0, 14.0))); d = ImageDraw.Draw(im, "RGBA")
        d.rectangle([0, 0, 640, 54], fill=(255, 255, 255, 190))
        d.text((10, 4), name, font=F_B, fill=(20, 20, 20))
        cap = (f"{m['size'][0]:.2f} x {m['size'][1]:.2f} m across, {m['size'][2]:.2f} m tall   hover {min(m['f']):.1f}-{max(m['f']):.1f} N per rotor" if "size" in m else
               f"rotor heights span {m['spread'] * 1000:.0f} mm   width {m['footprint']:.2f} m   {min(m['f']):.0f}-{max(m['f']):.0f} N each")
        d.text((10, 30), cap, font=F_S, fill=(40, 40, 40))
        tiles.append(im)
    out = Image.new("RGB", (1920, 1080))
    for k, im in enumerate(tiles): out.paste(im, ((k % 3) * 640, (k // 3) * 360))
    out.save(out_name)


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "still":
        Z = load(sys.argv[2])[0]; j = int(np.argmin(np.abs(Z["t"] - float(sys.argv[3])))); Image.fromarray(frame(sys.argv[2], j)).save(f"fstill_{sys.argv[2]}_{sys.argv[3]}.png")
    elif cmd == "chunk":
        scene, ci, n = sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
        N = len(load(scene)[0]["t"]); idx = np.array_split(np.arange(N), n)[ci]
        out = f"fchunk_{scene}_{ci:02d}.part.mp4"
        ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", "30", "-i", "-",
                               "-c:v", "libx264", "-crf", "18", "-preset", "veryfast", "-pix_fmt", "yuv420p", out], stdin=subprocess.PIPE)
        for j in idx: ff.stdin.write(frame(scene, j).tobytes())
        ff.stdin.close()
        if ff.wait() == 0: os.replace(out, f"fchunk_{scene}_{ci:02d}.mp4")
    elif cmd == "join":
        lines = [f"file 'fchunk_{sc}_{i:02d}.mp4'\n" for sc, n in zip(("tour", "fail", "edf"), map(int, sys.argv[2:5])) for i in range(n)]
        open("fchunks.txt", "w").write("".join(lines))
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", "fchunks.txt", "-c", "copy", "cephalo1_flex_flight.mp4"], check=True)
    elif cmd == "gallery":
        gallery()
    elif cmd == "gallery2":                          # the odd modes of flexodd4
        import flexodd4 as O
        O.register(); gallery(O.ODD, "flexodd_modes.json", "cephalo1_flex_odd_modes.png")
    elif cmd == "join1":                             # single-scene video: join1 <scene> <n> <out.mp4>
        open("fchunks.txt", "w").write("".join(f"file 'fchunk_{sys.argv[2]}_{i:02d}.mp4'\n" for i in range(int(sys.argv[3]))))
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", "fchunks.txt", "-c", "copy", sys.argv[4]], check=True)
