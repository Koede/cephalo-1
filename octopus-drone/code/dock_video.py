"""Video of the Scabbard rotor and the Scabbard dock (1920x1080, 30 fps).

  scene 1 (0-16.5 s)  one drone, mantle cut away: blades slide out of the dome, swing out, spin, fold to the leg
                      stand, and stow again.  KINEMATIC CAD animation (no dynamics).
  scene 2 (34 s)      two drones from the MuJoCo run dock4_<case>.npz: station, close, blades into each other's
                      sockets, lock, docked flight on 16 claw-props, gust, unlock, part.
python3 dock_video.py still <scene> <t> [case]      check frame -> still_<scene>_<t>.png
python3 dock_video.py chunk <i> <n> [case]          frames of chunk i of n -> dockvid_<i>.mp4
python3 dock_video.py join <n> [case]               -> cephalo1_scabbard_dock.mp4
"""
import sys, os, json, subprocess
import numpy as np
from PIL import ImageDraw
import cephalo4 as C
import scabbard as S
import dock_pose as DP
import mesh3d as M3

FPS = 30
T1 = 16.5
CASE = "base"
POSE = json.load(open("dock_pose.json"))
QA, QB = np.radians(POSE["qA"]), np.radians(POSE["qB"])
Q_TULIP = np.radians([-6.9, 0, -25.8, 0, -57.0, 0, -0.3, 0])
RX = np.diag([1.0, -1.0, -1.0])
COL = dict(A=(0.93, 0.56, 0.24), B=(0.27, 0.56, 0.86), plate=(0.62, 0.64, 0.67), cage=(0.20, 0.62, 0.60), hub=(0.22, 0.23, 0.26),
           barrel=(0.85, 0.72, 0.25), blade=(0.13, 0.14, 0.16), bladeB=(0.92, 0.93, 0.95), arm=(0.30, 0.32, 0.36), pod=(0.16, 0.17, 0.19),
           rod=(0.75, 0.77, 0.80), elev=(0.80, 0.33, 0.55), pin=(0.90, 0.16, 0.14), motor=(0.35, 0.36, 0.40), disc=(0.55, 0.60, 0.68))


def rotz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def roty(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def quat2mat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Parts:
    """Triangle sets of one drone in its body frame (m), built once."""
    def __init__(self):
        self.plate = M3.man_tris(S.plate_solid()); self.cage = M3.man_tris(S.cage_solid()); self.motor = M3.man_tris(S.motor_solid())
        self.mantle = M3.man_tris(S.mantle_solid(True)); self.hub = M3.man_tris(S.hub_solid())
        self.barrel = M3.man_tris(S.barrel_solid()); self.blade = M3.man_tris(S.blade_solid()); self.eye = M3.man_tris(S.eyelet_solid())
        self.rods = M3.man_tris(S.rods_solid(None)[0]); self.ring = M3.man_tris(S.fold_ring(S.Z_FOL_UP))
        self.elev = M3.man_tris(S.elevator_solid(0.0))
        self.pins = [M3.man_tris(S.four(S.latch_pin(r), 45.0)) for r in (0.0, S.PIN_OUT + 0.6)]
        self.arms = {}

    def arm_tris(self, key, q):
        if key not in self.arms:
            tr, pods, discs = [], [], []
            for i in range(8):
                segs, (R, p) = C.arm_fk(i, q)
                ss = np.linspace(0.0, C.SPIGOT, 46)
                P = np.array([C.at_s(segs, s)[0] for s in ss])
                tr.append(M3.tube(P, np.interp(ss, [0, 0.2, C.SPIGOT], [0.016, 0.015, 0.013]), 10))
                for k in range(8):                                # servo bodies (STS3215 45.2 x 24.7 x 35), one in each link
                    c, Rk = C.at_s(segs, C.S_J[k] - (45.2 / 2 - 11.4) * 1e-3)
                    hs = np.array([0.0226, 0.0124, 0.0175]) if C.TYP[k] == "p" else np.array([0.0226, 0.0175, 0.0124])
                    tr.append(M3.box(c, Rk, hs))
                h = p + R[:, 0] * C.BLADE_OFF
                pods.append(M3.tube(np.array([p, h + R[:, 0] * 0.012]), 0.019, 12))
                discs.append(M3.disc(h + R[:, 0] * 0.006, R[:, 0], S.XL["R"], 30))
                discs.append(M3.disc(h + R[:, 0] * 0.004, R[:, 0], S.XL["R"], 30, S.XL["R"] - 0.004))
            self.arms[key] = (np.concatenate(tr), np.concatenate(pods), np.concatenate(discs))
        return self.arms[key]


PARTS = None


def add_drone(sc, R, p, name, q_arm, u, beta, psi=0.0, u_elev=None, rod_beta=90.0, pins=0, rpm=0.0, mantle_alpha=0.5, key="x", arm_alpha=1.0):
    """Add one drone to the scene.  u = blade lift (mm) above seated, beta = droop (deg), psi = rotor azimuth (deg)."""
    P = PARTS
    T = lambda tr: M3.xf(tr, R, p)
    sc.add(T(P.plate), COL["plate"]); sc.add(T(P.cage), COL["cage"]); sc.add(T(P.motor), COL["motor"])
    sc.add(T(P.mantle), COL[name], mantle_alpha)
    a, pods, discs = P.arm_tris(key, q_arm)
    sc.add(T(a), COL["arm"], arm_alpha); sc.add(T(pods), COL["pod"], arm_alpha); sc.add(T(discs), COL["disc"], 0.25)
    sc.add(T(P.pins[pins]), COL["pin"])
    zc = S.Z_FOL_UP if rod_beta is None else min(S.Z_H + S.follower_z(rod_beta), S.Z_FOL_UP)
    dz = np.array([0, 0, (zc - S.Z_FOL_UP) * 1e-3])
    sc.add(T(P.rods + dz), COL["rod"]); sc.add(T(P.ring + dz), COL["rod"])
    ue = u if u_elev is None else u_elev
    sc.add(T(P.elev + np.array([0, 0, ue * 1e-3])), COL["elev"])
    Rp = rotz(np.radians(psi))
    sc.add(T(P.hub @ Rp.T), COL["hub"])
    Rb = roty(np.radians(beta)); off = np.array([S.R_S, 0, S.Z_H]) * 1e-3
    for k in range(4):
        Rk = rotz(np.radians(psi + 90 * k))
        sc.add(T((P.barrel @ Rb.T + off) @ Rk.T), COL["barrel"])
        bl = ((P.blade - np.array([u * 1e-3, 0, 0])) @ Rb.T + off) @ Rk.T
        sc.add(T(bl), COL["blade"] if name == "A" else COL["bladeB"])
        sc.add(T(((P.eye - np.array([u * 1e-3, 0, 0])) @ Rb.T + off) @ Rk.T), (0.85, 0.65, 0.2))
    if rpm > 400:
        sc.add(T(M3.disc(np.array([0, 0, S.Z_H * 1e-3]), np.array([0, 0, 1.0]), S.R_TIP * 1e-3, 64, 0.085)), (0.5, 0.52, 0.56), 0.25)


# ------------------------------------------------------------------ scene 1 timeline (kinematic)
def lerp(t, t0, t1, a, b):
    s = np.clip((t - t0) / (t1 - t0), 0, 1); s = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5
    return a + (b - a) * s


def scene1_state(t):
    u, beta, ue, rod, rpm, psi = S.U_STOW, 90.0, None, 90.0, 0.0, 0.0
    if t < 1.5:
        lab = "STOWED: four blades stand in their scabbards inside the mantle"
    elif t < 4.5:
        u = lerp(t, 1.5, 4.5, S.U_STOW, 0.0); lab = "SLIDE: the elevator pushes the blades 194 mm down through the trunnions"
    elif t < 5.0:
        u = 0.0; beta = rod = lerp(t, 4.5, 5.0, 90, S.BETA_UNHOOK); ue = 0.0; lab = "SEATED: the push rods let the blades swing out; the head lips slide off the elevator toes"
    elif t < 5.4:
        u = 0.0; beta = rod = S.BETA_UNHOOK; ue = lerp(t, 5.0, 5.4, 0, 14); lab = "SEATED: the elevator fingers lift clear"
    elif t < 6.6:
        u = 0.0; beta = rod = lerp(t, 5.4, 6.4, S.BETA_UNHOOK, 1.0); ue = 14.0; lab = "SWING OUT: springs raise the blades to the flight stop as the push rods rise"
        if t > 6.4:
            rod = None
    elif t < 9.6:
        u, beta, ue, rod = 0.0, 1.0, 14.0, None
        tt = t - 6.6
        w = 4144.0 * (lerp(tt, 0, 1.0, 0, 1) - lerp(tt, 2.0, 3.0, 0, 1))
        rpm = w
        psi = np.degrees(np.trapezoid([4144.0 / 60 * 2 * np.pi * (lerp(x, 0, 1.0, 0, 1) - lerp(x, 2.0, 3.0, 0, 1)) for x in np.linspace(0, tt, 60)], np.linspace(0, tt, 60)))
        tot = 4144.0 / 60 * 360 * 2.0
        psi = psi * (np.round(tot / 90) * 90 / tot)             # park on the index
        lab = "ROTOR: 21.9 in, 4 blades, on the T-Motor MN605-S; nothing stationary touches it"
    elif t < 12.0:
        u, ue = 0.0, 14.0; beta = rod = lerp(t, 9.6, 10.8, 1.0, S.BETA_L); lab = "LEG STAND: the push rods set 60 deg droop; lead screws hold it with no power"
    elif t < 13.4:
        u = 0.0; beta = rod = lerp(t, 12.0, 12.6, S.BETA_L, S.BETA_UNHOOK) if t < 12.6 else lerp(t, 13.0, 13.4, S.BETA_UNHOOK, 90.0)
        ue = lerp(t, 12.6, 13.0, 14.0, 0.0); lab = "FOLD: back to hanging; the lips hook under the elevator toes"
    else:
        u = lerp(t, 13.4, 16.0, 0.0, S.U_STOW); lab = "STOW: the elevator pulls the blades back up into the mantle"
    return dict(u=u, beta=beta, ue=ue, rod=rod, rpm=rpm, psi=psi, label=lab)


def frame_scene1(t):
    st = scene1_state(t)
    sc = M3.Scene()
    p = np.array([0, 0, 1.10])
    add_drone(sc, np.eye(3), p, "A", Q_TULIP, st["u"], st["beta"], st["psi"], st["ue"], st["rod"], 0, st["rpm"], 0.25, "tulip", 0.5)
    az = np.radians(-52 + 10 * np.sin(2 * np.pi * t / T1))
    tg = p + np.array([0, 0, 0.0])
    cam = M3.Camera(tg + 1.12 * np.array([np.cos(az), np.sin(az), -0.10]), tg, 40)
    img = sc.render(cam, tile=0.25)
    d = ImageDraw.Draw(img)
    hud_head(d, "SCABBARD ROTOR", "one drone, mantle cut away  |  KINEMATIC CAD animation (no dynamics)", t)
    f = M3.font(22); fb = M3.font(26, True)
    d.rectangle([40, 930, 1880, 1040], fill=(250, 250, 252)); d.rectangle([40, 930, 52, 1040], fill=(237, 143, 61))
    d.text((70, 942), st["label"], fill=(20, 24, 30), font=fb)
    d.text((70, 990), f"blade lift {st['u']:5.0f} mm    droop {st['beta']:4.0f} deg    rotor {st['rpm']:5.0f} rpm    push rods {'retracted' if st['rod'] is None else 'on the cam'}"
           f"    elevator {'hooked' if st['ue'] is None or st['ue'] < 0.5 else 'lifted'}", fill=(60, 66, 76), font=f)
    legend(d, 1500, 120)
    return img


def legend(d, x, y):
    f = M3.font(20)
    rows = [("blade (PA-CF, 222 mm)", COL["blade"]), ("trunnion barrel", COL["barrel"]), ("hub on the motor bell", COL["hub"]), ("scabbard cage: 4 own + 4 guest", COL["cage"]),
            ("elevator ring + fingers", COL["elev"]), ("push rods + fold ring", COL["rod"]), ("latch pins (guest sockets)", COL["pin"])]
    d.rectangle([x - 16, y - 14, x + 390, y + 30 * len(rows) + 6], fill=(250, 250, 252))
    for i, (txt, c) in enumerate(rows):
        d.rectangle([x, y + 30 * i + 3, x + 22, y + 30 * i + 21], fill=tuple(int(255 * v) for v in c))
        d.text((x + 34, y + 30 * i), txt, fill=(30, 34, 40), font=f)


def hud_head(d, title, sub, t):
    d.rectangle([0, 0, 1920, 84], fill=(24, 27, 33))
    d.text((40, 12), "CEPHALO-1", fill=(237, 143, 61), font=M3.font(34, True))
    d.text((270, 12), title, fill=(245, 246, 248), font=M3.font(34, True))
    d.text((270, 54), sub, fill=(170, 176, 186), font=M3.font(20))
    d.text((1760, 26), f"t {t:5.1f} s", fill=(245, 246, 248), font=M3.font(28))


# ------------------------------------------------------------------ scene 2 (sim)
SIM = None
NOTE = dict(rough=" with 0.5 N rms turbulence and sensing noise", rough3=" with 1.5 N rms turbulence", pess=", claw-props at 80 %")


def load_sim():
    global SIM
    if SIM is None:
        o = np.load(f"dock4_{CASE}.npz", allow_pickle=True)
        SIM = {k: o[k] for k in o.files}; SIM["json"] = json.load(open(f"dock4_{CASE}.json"))
    return SIM


def frame_scene2(t):
    o = load_sim()
    i = int(np.clip(np.searchsorted(o["t"], t), 0, len(o["t"]) - 1))
    qp = o["qpos"][i]; ph = str(o["phase"][i])
    pA, RA = qp[0:3], quat2mat(qp[3:7]); pB, RB = qp[11:14], quat2mat(qp[14:18])
    sA, sB = qp[7:11].mean() * 1e3, qp[18:22].mean() * 1e3
    lockt = o["json"]["events"].get("lock", 1e9); unl = o["json"]["events"].get("unlock", 1e9)
    locked = lockt <= t < unl
    tip_at_pin = S.STROKE_DOCK - (S.INSERT - S.LATCH_Z) - 4
    pinsA = 1 if (tip_at_pin < sB < S.STROKE_DOCK - 0.8 and not locked) or (t >= unl and sB > tip_at_pin - 20) else 0
    pinsB = 1 if (tip_at_pin < sA < S.STROKE_DOCK - 0.8 and not locked) or (t >= unl and sA > tip_at_pin - 20) else 0
    sc = M3.Scene()
    # camera: close on the joint until 10.6 s, wide for the flight, close again for the unlock
    wclose = 1.0 - lerp(t, 10.4, 12.0, 0, 1) + lerp(t, 26.2, 27.4, 0, 1) - lerp(t, 31.0, 32.5, 0, 1)
    aa = 0.5 if wclose > 0.5 else 1.0
    add_drone(sc, RA, pA, "A", QA, S.U_STOW - sA, 90.0, 0.0, None, 90.0, pinsA, 0.0, 0.5, "A", aa)
    add_drone(sc, RB, pB, "B", QB, S.U_STOW - sB, 90.0, 0.0, None, 90.0, pinsB, 0.0, 0.5, "B", aa)
    joint = 0.5 * (pA + pB)
    az = np.radians(-58 + 14 * np.sin(2 * np.pi * t / 34.0))
    dirv = np.array([np.cos(az), np.sin(az), 0.0])
    eye_c = joint + 0.92 * dirv + np.array([0, 0, 0.10]); eye_w = joint + 1.95 * dirv + np.array([0, 0, 0.45])
    tgt_w = joint + np.array([0, 0, 0.05])
    eye = wclose * eye_c + (1 - wclose) * eye_w
    cam = M3.Camera(eye, wclose * joint + (1 - wclose) * tgt_w, 40)
    img = sc.render(cam, tile=0.5)
    d = ImageDraw.Draw(img)
    hud_head(d, "SCABBARD DOCK", f"two drones, MuJoCo{NOTE.get(CASE, '')}: rigid bodies in the docked-flight arm pose; blade/socket contact not simulated; lock = stiff joint", t)
    f = M3.font(20); fb = M3.font(28, True)
    d.rectangle([28, 104, 560, 668], fill=(250, 250, 252))
    d.text((48, 116), ph, fill=(20, 24, 30), font=fb)
    d.text((48, 154), "LOCKED: 8 latch pins" if locked else ("lock open" if t < lockt else "UNLOCKED"), fill=(200, 40, 30) if locked else (90, 96, 106), font=M3.font(22, True))
    mis = o["mis"][i]; W = o["wrench"][i]; T = o["T"][i]
    lat = np.hypot(mis[0], mis[1]) * 1e3
    M3.bar(d, 48, 222, 490, 14, sA / S.STROKE_DOCK, (40, 44, 50), "blade stroke, drone A (orange)", f"{sA:5.0f} / 108 mm", f)
    M3.bar(d, 48, 276, 490, 14, sB / S.STROKE_DOCK, (150, 156, 166), "blade stroke, drone B (blue)", f"{sB:5.0f} / 108 mm", f)
    M3.bar(d, 48, 330, 490, 14, lat / 10.0, (52, 140, 200), "off centre (line: 7.6 mm cone capture)", f"{lat:4.2f} mm", f, 0.76)
    M3.bar(d, 48, 384, 490, 14, abs(np.degrees(mis[3])) / 8.0, (52, 140, 200), "yaw error (line: 5.75 deg capture)", f"{abs(np.degrees(mis[3])):4.2f} deg", f, 5.75 / 8)
    r = S.R_S * 1e-3
    tie = abs(W[2]) / 8 + np.hypot(W[3], W[4]) / (4 * r)
    M3.bar(d, 48, 438, 490, 14, np.linalg.norm(W[:3]) / 60.0, (200, 90, 60), "force through the joint", f"{np.linalg.norm(W[:3]):5.1f} N", f)
    M3.bar(d, 48, 492, 490, 14, tie / 100.0, (200, 90, 60), "worst blade tie (pin holds 980 N est.)", f"{tie:5.1f} N", f)
    d.text((48, 520), f"claw-prop thrust, % of {o['json']['T_ceiling']:.1f} N ceiling", fill=(30, 34, 40), font=f)
    for k in range(16):
        x = 48 + 30 * k + (12 if k >= 8 else 0); h = int(86 * np.clip(T[k] / o["json"]["T_ceiling"], 0, 1))
        d.rectangle([x, 552, x + 20, 638], fill=(225, 228, 232))
        d.rectangle([x, 638 - h, x + 20, 638], fill=tuple(int(255 * v) for v in (COL["A"] if k < 8 else COL["B"])))
    d.text((48, 642), f"A  {T[:8].mean():4.1f} N mean", fill=(60, 66, 76), font=M3.font(17)); d.text((300, 642), f"B  {T[8:].mean():4.1f} N mean", fill=(60, 66, 76), font=M3.font(17))
    if 0 <= t - lockt < 1.2:
        d.rectangle([690, 120, 1330, 190], fill=(200, 40, 30)); d.text((720, 134), "CLICK: mutual lock, no power needed", fill=(255, 255, 255), font=M3.font(28, True))
    if 23.6 <= t < 24.6:
        d.rectangle([760, 120, 1160, 190], fill=(52, 100, 180)); d.text((790, 134), "GUST: 20 N for 0.6 s", fill=(255, 255, 255), font=M3.font(28, True))
    return img


def frames():
    n1 = int(T1 * FPS); o = load_sim(); n2 = int(o["t"][-1] * FPS)
    return [(1, k / FPS) for k in range(n1)] + [(2, k / FPS) for k in range(n2)]


def render(scene, t):
    return frame_scene1(t) if scene == 1 else frame_scene2(t)


if __name__ == "__main__":
    cmd = sys.argv[1]
    PARTS = Parts()
    if cmd == "still":
        scene, t = int(sys.argv[2]), float(sys.argv[3])
        if len(sys.argv) > 4:
            CASE = sys.argv[4]
        render(scene, t).save(f"still_{scene}_{t:.1f}.png")
    elif cmd == "chunk":
        i, n = int(sys.argv[2]), int(sys.argv[3])
        if len(sys.argv) > 4:
            CASE = sys.argv[4]
        fr = frames(); lo, hi = len(fr) * i // n, len(fr) * (i + 1) // n
        part = f"dockvid_{i}.part.mp4"
        p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1920x1080", "-r", str(FPS), "-i", "-",
                              "-c:v", "libx264", "-crf", "18", "-preset", "veryfast", "-pix_fmt", "yuv420p", part], stdin=subprocess.PIPE)
        for j in range(lo, hi):
            p.stdin.write(np.asarray(render(*fr[j])).tobytes())
            if (j - lo) % 20 == 0:
                print(f"chunk {i}: {j-lo}/{hi-lo}", flush=True)
        p.stdin.close()
        if p.wait() == 0:
            os.rename(part, f"dockvid_{i}.mp4")
    elif cmd == "join":
        n = int(sys.argv[2])
        open("dockvid_list.txt", "w").write("".join(f"file 'dockvid_{i}.mp4'\n" for i in range(n)))
        subprocess.check_call(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", "dockvid_list.txt", "-c", "copy", "cephalo1_scabbard_dock.mp4"])
        print("wrote cephalo1_scabbard_dock.mp4")
