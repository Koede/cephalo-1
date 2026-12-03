"""'Connect from anywhere' videos: two upright drones, one flips on the way, they pair up and lock (2026-11-12).

python3 connect_video.py show still <t> | show chunk <i> <n> | show join <n>    -> cephalo1_connect_show.mp4
python3 connect_video.py grid still <t> | grid chunk <i> <n> | grid join <n>    -> cephalo1_connect_grid.mp4

Stage 1 is meet5.py (rigid-body flight sim: level out, flip on the way, rise under the host, settle into the docking
layout), stage 2 is claw5.py started from meet5's hand-over (claw clasp, reel-in, blades, latch pins), placed in the
world at A's hand-over pose.  Stage 3 (show only) is kinematic: arm 0 swings back, the pair climbs away as one.
Drone bodies, attitudes and prop gating come from the sims; arm joint angles from the solved paths (the sims carry
the arms' masses and hub positions, not the arm joint dynamics).
"""
import sys, os, json, subprocess
import numpy as np
from PIL import Image, ImageDraw
import cephalo4 as C
import scabbard as S
import mesh3d as M3
import dock_video as V
import clasp_video as CV
import claw5_video as CV5
import assemble_video as AV
import xlclaw_cad as XC                      # grippers: the real Snap-Digit CAD (x 1.25) on the F90, not the simplified lofts
XC.install()
_draw_arm0 = AV.draw_arm


def _draw_arm_tape(sc, dn, i, q, bR, bp, spin, s_max=None):
    """assemble_video.draw_arm + the steel tape strips on the stopped (straight) fingers."""
    _draw_arm0(sc, dn, i, q, bR, bp, spin, s_max)
    if s_max is None and spin < 0.98:
        sc.add(M3.xf(_flat_tape(), *AV.pod_frame(i, q, bR, bp)[:2]), XC.TAPE_COL)


_FT = None


def _flat_tape():
    global _FT
    if _FT is None:
        m = XC.meshes(); out = []
        pin = np.array([AV.XL.R_PIN, 0, AV.XL.Z_PIN]) * AV.XL.MM
        Ry = AV.XL.rotm([0, -1, 0], np.radians(AV.XL.PRECONE)); Rk = AV.XL.rotm(AV.XL.AX_K, np.radians(AV.XL.PRECONE))
        for k in range(3):
            Rz = AV.XL.rotm([0, 0, 1], np.radians(120 * k)); Rp = Rz @ Ry; pp = Rz @ pin
            pd = pp + Rp @ ((AV.XL.PIV - np.array([AV.XL.R_PIN, 0, AV.XL.Z_PIN])) * AV.XL.MM); Rd = Rp @ Rk
            out += [m["tape_p"] @ Rp.T + pp, m["tape_d"] @ Rd.T + pd, XC.free_tape((Rp, pp), (Rd, pd))]
        _FT = np.concatenate(out)
    return _FT


AV.draw_arm = _draw_arm_tape

FPS = 30
HANDS = int(os.environ.get("HANDS", 1))          # 2: arms 0 and 4 are both hands (frame lock)
SUF = "" if HANDS == 1 else "2"
HAND_ARMS = (0,) if HANDS == 1 else (0, 4)
ROLE = {("A", 0): 0, ("B", 0): 1} if HANDS == 1 else {("A", 0): 0, ("A", 4): 1, ("B", 0): 2, ("B", 4): 3}
WDN = ("A", "B") if HANDS == 1 else ("A", "A", "B", "B")
Z = np.load("flip5_path.npz"); ST = np.load(f"flip5_settle{SUF}.npz")
QA_UP = np.tile(np.radians(json.load(open("dock_pose.json"))["qA"]), (8, 1))
QDOCK = {"A": np.radians(json.load(open("dock_pose.json"))["qA"]), "B": np.radians(json.load(open("dock_pose.json"))["qB"])}
PATHS = [QA_UP[None], Z["Q"], ST["A"], ST["B"]]
RX = np.diag([1.0, -1.0, -1.0])
CACHE = {}


def rotz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def arm_q(cfg):
    k, s = int(cfg[0]), float(cfg[1])
    Q = PATHS[k]; n = len(Q) - 1
    if n == 0:
        return Q[0]
    x = np.clip(s, 0, 1) * n; i = int(min(np.floor(x), n - 1)); f = x - i
    return Q[i] * (1 - f) + Q[i + 1] * f


class Case:
    def __init__(self, name):
        self.name = name
        self.m = dict(np.load(f"meet5_{name}{SUF}.npz", allow_pickle=True))
        self.mj = json.load(open(f"meet5_{name}{SUF}.json"))
        cn = f"claw5_rough_{name}" if HANDS == 1 else f"claw6_v6_rough_{name}2_2clasps"       # v6: hands on their real arms
        o = dict(np.load(cn + ".npz", allow_pickle=True)); o["json"] = json.load(open(cn + ".json"))
        h = self.mj["handover"]
        Rw = rotz(np.radians(h["yawA_deg"])); ow = np.array(h["oA"]) - Rw @ np.array([0, 0, 1.5])      # claw5 frame -> world
        self.Rw, self.ow = Rw, ow
        q = o["qpos"].copy()
        for a in (0, 11):
            q[:, a:a + 3] = q[:, a:a + 3] @ Rw.T + ow
            for i in range(len(q)):
                R = V.quat2mat(q[i, a + 3:a + 7]); qq = np.zeros(4)
                import mujoco
                mujoco.mju_mat2Quat(qq, (Rw @ R).ravel()); q[i, a + 3:a + 7] = qq
        o["qpos"] = q
        for k in ("wpos", "bpos"):
            o[k] = o[k] @ Rw.T + ow
        for k in ("wmat", "bmat"):
            sh = o[k].shape; M = o[k].reshape(-1, 3, 3); o[k] = np.einsum("ij,njk->nik", Rw, M).reshape(sh)
        self.o = o
        self.t1 = float(self.m["t_end"])
        ev = o["json"]["events"]
        self.t_lock = self.t1 + ev.get("lock", 1e9); self.t_rel = self.t1 + ev.get("release", 1e9)
        self.t2 = self.t1 + min(ev.get("release", 9.0) + 1.3, float(o["t"][-1]))
        self.qprev = {}

    def stage(self, t):
        return 1 if t < self.t1 else (2 if t < self.t2 else 3)


def draw_meet(sc, c, t):
    m = c.m; i = int(np.clip(np.searchsorted(m["t"], t), 0, len(m["t"]) - 1))
    for dn in ("A", "B"):
        R = m["R" + dn][i]; p = m["p" + dn][i]; q = arm_q(m["cfg" + dn][i]); g = m["g" + dn][i]
        V.add_drone(sc, R, p, dn, QDOCK[dn], S.U_STOW, 90.0, 0.0, None, 90.0, 0, 0.0, 0.5, "none")
        for a in range(8):
            AV.draw_arm(sc, dn, a, q[a], R, p, float(g[a]))
    return 0.5 * (m["pA"][i] + m["pB"][i]), str(m["phase"][i])


def claw_parts(sc, o, i, link_alpha=1.0):
    """CV5.claw_parts with any number of logged wrists (two hands: A0, A4, B0, B4)."""
    if CV5.MESH is None:
        CV5.MESH = CV5.XL.meshes()
    MESH = CV5.MESH
    names = [str(x) for x in o["bname"]]
    for b, nm in enumerate(names):                 # tape strips: bonded parts + the free fold between each finger's phalanges
        if "prox" in nm:
            Rp, pp = o["bmat"][i, b].reshape(3, 3), o["bpos"][i, b]
            bd = names.index(nm.replace("prox", "dist")); Rd, pd = o["bmat"][i, bd].reshape(3, 3), o["bpos"][i, bd]
            sc.add(np.concatenate([M3.xf(MESH["tape_p"], Rp, pp), M3.xf(MESH["tape_d"], Rd, pd), XC.free_tape((Rp, pp), (Rd, pd))]), XC.TAPE_COL)
    for b, nm in enumerate(o["bname"]):
        nm = str(nm); dn = nm[1]
        key = "prox" if "prox" in nm else "dist" if "dist" in nm else "rotor" if nm.endswith("rotor") else "slider"
        col = CV5.TCOL[dn] if key in ("prox", "dist") else ((0.62, 0.64, 0.68) if key == "rotor" else tuple(0.55 * v for v in CV5.TCOL[dn]))
        sc.add(M3.xf(MESH[key], o["bmat"][i, b].reshape(3, 3), o["bpos"][i, b]), col)
    for wi, dn in enumerate(WDN):
        R = o["wmat"][i, wi].reshape(3, 3); p = o["wpos"][i, wi]
        sc.add(M3.xf(MESH["stator"], R, p), (0.15, 0.16, 0.18))
        sc.add(M3.xf(M3.tube(np.array([[0, 0, -0.040], [0, 0, -0.075]]), 0.019, 12), R, p), V.COL["pod"], link_alpha)       # the pod mount, as on every arm


def draw_dock(sc, c, ts, inset=False):
    o = c.o; i = int(np.clip(np.searchsorted(o["t"], ts), 0, len(o["t"]) - 1)); qp = o["qpos"][i]
    pA, RA, pB, RB = qp[0:3], V.quat2mat(qp[3:7]), qp[11:14], V.quat2mat(qp[14:18])
    sA, sB = qp[7:11].mean() * 1e3, qp[18:22].mean() * 1e3
    locked = ts >= o["json"]["events"].get("lock", 1e9)
    tip_at_pin = S.STROKE_DOCK - (S.INSERT - S.LATCH_Z) - 4
    pins = lambda s_: 1 if (tip_at_pin < s_ < S.STROKE_DOCK - 0.8 and not locked) else 0
    for dn, R_, p_, s_, so in (("A", RA, pA, sA, sB), ("B", RB, pB, sB, sA)):
        qs = arm_q([2 if dn == "A" else 3, 1.0])
        V.add_drone(sc, R_, p_, dn, QDOCK[dn], S.U_STOW - s_, 90.0, 0.0, None, 90.0, pins(so), 0.0, 0.5, "none")
        for a in range(8):
            if a not in HAND_ARMS:
                AV.draw_arm(sc, dn, a, qs[a], R_, p_, 1.0)
    claw_parts(sc, o, i)
    for (dn, ai), wi in ROLE.items():     # the hand arms exactly as simulated: joint angles from the sim, pod on the spigot
        Rd, pd = (RA, pA) if dn == "A" else (RB, pB)
        q = o["hq"][i, wi]; c.qprev[(dn, ai)] = q
        sc.add(M3.xf(CV.one_arm(ai, q)[0], Rd, pd), V.COL["arm"])
    return 0.5 * (pA + pB), str(o["phase"][i]), (o, i)


def draw_away(sc, c, t):
    o = c.o; i = len(o["t"]) - 1
    k = int(np.clip(np.searchsorted(o["t"], c.t2 - c.t1), 0, i)); qp = o["qpos"][k]
    pA0, RA0, pB0, RB0 = qp[0:3], V.quat2mat(qp[3:7]), qp[11:14], V.quat2mat(qp[14:18])
    e = t - c.t2
    back = AV.ease(e / 1.6); spin0 = AV.ease((e - 1.4) / 0.6); refan = AV.ease((e - 1.0) / 1.6); s = AV.ease(max(0.0, e - 1.6) / 3.0)
    ctr = 0.5 * (pA0 + pB0); Rz = rotz(np.radians(35) * s); dp = np.array([0.35, 0.25, 0.45]) * s
    qcl = c.qprev
    for dn, p0, R0, s_ in (("A", pA0, RA0, qp[7:11].mean() * 1e3), ("B", pB0, RB0, qp[18:22].mean() * 1e3)):
        R_ = Rz @ R0; p_ = Rz @ (p0 - ctr) + ctr + dp
        qf = arm_q([2 if dn == "A" else 3, 1.0])
        qs = [qf[a] + (QDOCK[dn] - qf[a]) * refan for a in range(8)]
        for ha in HAND_ARMS:
            qs[ha] = qcl.get((dn, ha), qf[ha]) + (QDOCK[dn] - qcl.get((dn, ha), qf[ha])) * back
        V.add_drone(sc, R_, p_, dn, QDOCK[dn], S.U_STOW - s_, 90.0, 0.0, None, 90.0, 0, 0.0, 0.5, "none")
        for a in range(8):
            AV.draw_arm(sc, dn, a, qs[a], R_, p_, spin0 if a in HAND_ARMS else 1.0)
    return ctr + dp


CAP1 = {"LEVEL OUT, CLOSE IN": "'Connect': both level out from wherever they are; the lower one (blue) becomes the one that flips",
        "FLIP ON THE WAY": "Blue flips over on the way: the body rolls 180 deg, the arms keep every prop pointing up",
        "RISE UNDER THE HOST": "Blue rises under orange without stopping, already turned 45 deg to it",
        "SETTLE: HANDS OUT, 7 PROPS": "Both stop prop 0 and reach it out as a hand; 7 props each carry the drone",
        "SETTLE: TWO HANDS OUT, 6 PROPS": "Both stop props 0 and 4 and reach them out as two hands; 6 props each carry the drone"}
CAP2 = {"ARMS OUT, PROPS 0 AND 4 STOPPING": "Hands out and open", "CLAWS LINE UP": "The claws hold 115 mm apart until the hubs line up",
        "CLAWS TOGETHER": "Lined up: the open claws close in, finger between finger", "CLASP: the claws close": "Clasp: each claw closes round the other's motor",
        "UNTWIST": "Clasped", "REEL IN": "Reel in: 200 -> 68 mm; the blades start sliding down", "SEATED ON THE CONES": "Seated on the centring cones",
        "EXTEND": "Each drone's blades slide into the other's empty slits", "LOCKED": "Click: 8 latch pins.  One drone", "CLAWS LET GO": "The claws let go"}


if HANDS == 2:
    CAP2.update({"ARMS OUT, PROPS 0 AND 4 STOPPING": "Two hands out and open", "CLAWS LINE UP": "Both claw pairs hold 115 mm apart until both line up",
                 "CLAWS TOGETHER": "Both lined up: the open claws close in", "CLASP: the claws close": "Two clasps, 0.72 m apart: the frames are locked to each other",
                 "UNTWIST": "Clasped twice: no twist left to take out", "REEL IN": "Reel in on both hands: 200 -> 68 mm"})


def render_case(c, t, W, H, inset=True, cam_az=-70.0, label=None):
    sc = M3.Scene(); ins = None
    st = c.stage(t)
    if st == 1:
        ctr, ph = draw_meet(sc, c, t); cap = CAP1.get(ph, ph); src = "flight sim (meet5), 0.5 N rms gusts"
        m = c.m; i = int(np.clip(np.searchsorted(m["t"], t), 0, len(m["t"]) - 1)); sep = np.linalg.norm(m["pA"][i] - m["pB"][i])
    elif st == 2:
        ctr, ph, ins = draw_dock(sc, c, t - c.t1); cap = CAP2.get(ph, ph); src = "MuJoCo docking sim (" + ("claw6: hands on their real 8-servo arms" if HANDS == 2 else "claw5") + "), 0.5 N rms gusts"; sep = 0.25
    else:
        ctr = draw_away(sc, c, t); cap = "One drone: 25.6 kg, 16 claw-props"; src = "kinematic"; sep = 0.25
    # camera: smooth follow (target and distance low-passed over the whole clip)
    key = (c.name, W)
    sm = CACHE.get(key)
    if sm is None or t < sm[0]:
        sm = [t, ctr.copy(), 1.6 + 1.1 * sep]
    a = min(1.0, (t - sm[0]) / 0.6) if t > sm[0] else 1.0
    sm[1] = sm[1] + (ctr - sm[1]) * a; sm[2] = sm[2] + (1.6 + 1.1 * sep - sm[2]) * a * 0.5; sm[0] = t; CACHE[key] = sm
    az = np.radians(cam_az + 10 * np.sin(2 * np.pi * t / 25.0))
    cam = M3.Camera(sm[1] + sm[2] * np.array([np.cos(az), np.sin(az), 0.26]), sm[1], 42, W, H)
    img = sc.render(cam, tile=0.5)
    d = ImageDraw.Draw(img)
    if inset and ins is not None:
        o, i = ins
        s2 = M3.Scene(); claw_parts(s2, o, i, link_alpha=0.5)
        cw = 0.5 * (o["wpos"][i, ROLE[("A", 0)]] + o["wpos"][i, ROLE[("B", 0)]]); e = np.array([np.cos(az), np.sin(az), 0.2]); e /= np.linalg.norm(e)
        im2 = s2.render(M3.Camera(cw + 0.23 * e, cw, 40, 520, 380), tile=0.1, ground_z=cw[2] - 0.4)
        x0, y0 = W - 560, H - 480
        img.paste(im2, (x0, y0)); d.rectangle([x0, y0, x0 + 520, y0 + 380], outline=(24, 27, 33), width=3)
        d.rectangle([x0, y0, x0 + 520, y0 + 30], fill=(24, 27, 33)); d.text((x0 + 10, y0 + 4), "the claw clasp, close up", fill=(245, 246, 248), font=M3.font(18, True))
    return img, cap, src


def show_frame(t, c):
    img, cap, src = render_case(c, t, 1920, 1080)
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, 1920, 70], fill=(18, 20, 26))
    d.text((40, 16), "CEPHALO-1", fill=(237, 143, 61), font=M3.font(30, True))
    d.text((240, 16), "'CONNECT': ONE FLIPS, THEY PAIR UP IN MID-AIR" + ("  (TWO HANDS)" if HANDS == 2 else ""), fill=(245, 246, 248), font=M3.font(30, True))
    d.text((1660, 20), f"t {t:5.1f} s", fill=(200, 204, 210), font=M3.font(24))
    d.rectangle([0, 1000, 1920, 1080], fill=(18, 20, 26))
    d.text((40, 1012), cap, fill=(245, 246, 248), font=M3.font(26, True))
    d.text((40, 1048), src, fill=(150, 156, 166), font=M3.font(19))
    if c.t_lock <= t < c.t_lock + 1.0:
        d.rectangle([660, 100, 1260, 166], fill=(200, 40, 30)); d.text((690, 114), "CLICK: 8 latch pins", fill=(255, 255, 255), font=M3.font(30, True))
    return img


GRID = ["rand1", "rand3", "rand5", "rand11"]


def grid_frame(t, cases):
    img = Image.new("RGB", (1920, 1080), (18, 20, 26))
    for k, c in enumerate(cases):
        tt = min(t, c.t2 - 1e-3)
        im, cap, src = render_case(c, tt, 952, 470, inset=False, cam_az=-70 + 25 * k)
        x0, y0 = 8 + 960 * (k % 2), 70 + 505 * (k // 2)
        img.paste(im, (x0, y0))
        d = ImageDraw.Draw(img)
        st = c.mj["start"]
        lab = f"start {k + 1}: {np.linalg.norm(np.array(st['A']['p']) - np.array(st['B']['p'])):.1f} m apart, moving {np.linalg.norm(st['A']['v']):.1f} / {np.linalg.norm(st['B']['v']):.1f} m/s, tilted {st['tilt_deg'][0]:.0f} / {st['tilt_deg'][1]:.0f} deg"
        d.rectangle([x0, y0 + 470, x0 + 952, y0 + 502], fill=(28, 31, 38))
        status = "LOCKED" if t >= c.t_lock else ("flip" if c.stage(tt) == 1 and c.m["phase"][int(np.clip(np.searchsorted(c.m['t'], tt), 0, len(c.m['t']) - 1))] == "FLIP ON THE WAY" else "")
        d.text((x0 + 10, y0 + 475), lab, fill=(225, 228, 233), font=M3.font(17))
        if status:
            d.text((x0 + 860, y0 + 475), status, fill=(237, 143, 61) if status == "LOCKED" else (120, 180, 240), font=M3.font(18, True))
    d = ImageDraw.Draw(img)
    d.text((30, 16), "CEPHALO-1", fill=(237, 143, 61), font=M3.font(28, True))
    d.text((220, 16), "'CONNECT' FROM FOUR DIFFERENT STARTS (OF 13 SIMULATED, ALL LOCKED)", fill=(245, 246, 248), font=M3.font(28, True))
    d.text((1700, 20), f"t {t:5.1f} s", fill=(200, 204, 210), font=M3.font(22))
    return img


def main():
    mode, cmd = sys.argv[1], sys.argv[2]
    V.PARTS = V.Parts(); V.PARTS.arms["none"] = (np.zeros((0, 3, 3)),) * 3
    if mode == "show":
        cases = [Case("show")]; T_END = cases[0].t2 + 4.6
        fr = lambda t: show_frame(t, cases[0]); out = f"cephalo1_connect_show{'_2hands' if HANDS == 2 else ''}.mp4"; fps = 30
    else:
        cases = [Case(n) for n in GRID]; T_END = max(c.t2 for c in cases) + 1.0
        fr = lambda t: grid_frame(t, cases); out = "cephalo1_connect_grid.mp4"; fps = 24
    if cmd == "still":
        fr(float(sys.argv[3])).save(f"{mode}{SUF}_still_{float(sys.argv[3]):.1f}.png")
    elif cmd == "chunk":
        i, n = int(sys.argv[3]), int(sys.argv[4])
        nf = int(T_END * fps); lo, hi = nf * i // n, nf * (i + 1) // n
        part = f"{mode}{SUF}vid_{i}.part.mp4"
        p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1920x1080", "-r", str(fps), "-i", "-",
                              "-c:v", "libx264", "-crf", "18", "-preset", "veryfast", "-pix_fmt", "yuv420p", part], stdin=subprocess.PIPE)
        for j in range(max(0, lo - fps), hi):                         # warm up the camera smoothing on the previous second
            img = fr(j / fps)
            if j >= lo:
                p.stdin.write(np.asarray(img).tobytes())
            if (j - lo) % 20 == 0:
                print(f"chunk {i}: {j-lo}/{hi-lo}", flush=True)
        p.stdin.close()
        if p.wait() == 0:
            os.rename(part, f"{mode}{SUF}vid_{i}.mp4")
    elif cmd == "join":
        n = int(sys.argv[3])
        open(f"{mode}{SUF}vid_list.txt", "w").write("".join(f"file '{mode}{SUF}vid_{i}.mp4'\n" for i in range(n)))
        subprocess.check_call(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", f"{mode}{SUF}vid_list.txt", "-c", "copy", out])
        print("wrote", out)


if __name__ == "__main__":
    main()
