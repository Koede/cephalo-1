"""Video of hand-clasp docking from clasp4_<case>.npz (1920x1080, 30 fps, 23 s).
python3 clasp_video.py still <t> [case] | chunk <i> <n> [case] | join <n>   ->  cephalo1_hand_clasp_dock.mp4
Hands are drawn schematically (open fingers, then a cuff round the partner's wrist): the grip is not simulated.
"""
import sys, os, json, subprocess
import numpy as np
from PIL import ImageDraw
import cephalo4 as C
import scabbard as S
import mesh3d as M3
import dock_video as V
import clasp_pose as CP

FPS = 30
CASE = "rough3"
CL = (0, 4)
TAB = json.load(open("clasp_pose.json"))
QTAB = np.radians(np.array(TAB["q"])); SEPS = np.array(TAB["seps"])
HAND = (0.78, 0.30, 0.50)
SIM = None


def load():
    global SIM
    if SIM is None:
        o = np.load(f"clasp4_{CASE}.npz", allow_pickle=True)
        SIM = {k: o[k] for k in o.files}; SIM["json"] = json.load(open(f"clasp4_{CASE}.json"))
    return SIM


def one_arm(i, q):
    segs, (R, p) = C.arm_fk(i, q)
    ss = np.linspace(0.0, C.SPIGOT, 46)
    P = np.array([C.at_s(segs, s)[0] for s in ss])
    tr = [M3.tube(P, np.interp(ss, [0, 0.2, C.SPIGOT], [0.016, 0.015, 0.013]), 10)]
    for k in range(8):
        c, Rk = C.at_s(segs, C.S_J[k] - (45.2 / 2 - 11.4) * 1e-3)
        tr.append(M3.box(c, Rk, np.array([0.0226, 0.0124, 0.0175]) if C.TYP[k] == "p" else np.array([0.0226, 0.0175, 0.0124])))
    h = p + R[:, 0] * C.BLADE_OFF
    pod = M3.tube(np.array([p, h + R[:, 0] * 0.012]), 0.019, 12)
    return np.concatenate(tr), pod, h, R


def six(key, q):
    if key not in V.PARTS.arms:
        tr, pods, discs = [], [], []
        for i in range(8):
            if i in CL:
                continue
            a, pod, h, R = one_arm(i, q)
            tr.append(a); pods.append(pod)
            discs.append(M3.disc(h + R[:, 0] * 0.006, R[:, 0], S.XL["R"], 30)); discs.append(M3.disc(h + R[:, 0] * 0.004, R[:, 0], S.XL["R"], 30, S.XL["R"] - 0.004))
        V.PARTS.arms[key] = (np.concatenate(tr), np.concatenate(pods), np.concatenate(discs))


def hand_tris(h, R, state):
    """state: 0 = open hand (4 fingers splayed), 1 = clasped (fingers closed + cuff)."""
    u, a, b = R[:, 0], R[:, 1], R[:, 2]
    sp = np.radians(38 if state == 0 else 10)
    out = []
    for k in range(4):
        ph = np.pi / 4 + np.pi / 2 * k
        d = u * np.cos(sp) + (a * np.cos(ph) + b * np.sin(ph)) * np.sin(sp)
        out.append(M3.tube(np.array([h, h + d * 0.05, h + (d * 0.6 + u * 0.4) * 0.10]), 0.006, 8))
    if state == 1:
        th = np.linspace(0, 2 * np.pi, 25)
        out.append(M3.tube(h + u * 0.045 + 0.034 * (np.outer(np.cos(th), a) + np.outer(np.sin(th), b)), 0.007, 8))
    return np.concatenate(out)


def clasp_q(t, q_fly, sep, e_yaw, t_rel):
    qc = np.array([np.interp(np.clip(sep, SEPS[-1], SEPS[0]), SEPS[::-1], QTAB[::-1, j]) for j in range(8)])
    qc[1] += 0.5 * e_yaw * CP.R_C / (CP.R_C - C.ROOT_R)
    if t < 2.5:
        return q_fly, 2
    if t < 4.5:
        return q_fly + (qc - q_fly) * V.lerp(t, 2.5, 4.4, 0, 1), 2 if t < 3.2 else 0
    if t < t_rel:
        return qc, 1
    s = V.lerp(t, t_rel + 0.2, t_rel + 2.0, 0, 1)
    return qc + (q_fly - qc) * s, 0 if t < t_rel + 1.5 else 2


def frame(t):
    o = load(); P = V.PARTS
    i = int(np.clip(np.searchsorted(o["t"], t), 0, len(o["t"]) - 1))
    qp = o["qpos"][i]; ph = str(o["phase"][i]); mis = o["mis"][i]; T = o["T"][i]; tie = o["tie"][i]
    pA, RA = qp[0:3], V.quat2mat(qp[3:7]); pB, RB = qp[11:14], V.quat2mat(qp[14:18])
    sA, sB = qp[7:11].mean() * 1e3, qp[18:22].mean() * 1e3
    ev = o["json"]["events"]; t_lock = ev.get("lock", 1e9); t_rel = ev.get("release", 1e9)
    locked = t >= t_lock
    sep = S.GAP * 1e-3 - mis[2]
    tip_at_pin = S.STROKE_DOCK - (S.INSERT - S.LATCH_Z) - 4
    pinsA = 1 if (tip_at_pin < sB < S.STROKE_DOCK - 0.8 and not locked) else 0
    pinsB = 1 if (tip_at_pin < sA < S.STROKE_DOCK - 0.8 and not locked) else 0
    six("A6", V.QA); six("B6", V.QB)
    sc = M3.Scene()
    V.add_drone(sc, RA, pA, "A", V.QA, S.U_STOW - sA, 90.0, 0.0, None, 90.0, pinsA, 0.0, 0.5, "A6")
    V.add_drone(sc, RB, pB, "B", V.QB, S.U_STOW - sB, 90.0, 0.0, None, 90.0, pinsB, 0.0, 0.5, "B6")
    for name, R, p, qf in (("A", RA, pA, V.QA), ("B", RB, pB, V.QB)):
        q, st = clasp_q(t, qf, sep, mis[3], t_rel)
        for a_i in CL:
            a, pod, h, Rt = one_arm(a_i, q)
            sc.add(M3.xf(a, R, p), V.COL[name]); sc.add(M3.xf(pod, R, p), V.COL["pod"])
            if st == 2:
                sc.add(M3.xf(np.concatenate([M3.disc(h + Rt[:, 0] * 0.006, Rt[:, 0], S.XL["R"], 30), M3.disc(h + Rt[:, 0] * 0.004, Rt[:, 0], S.XL["R"], 30, S.XL["R"] - 0.004)]), R, p), V.COL["disc"], 0.25)
            else:
                sc.add(M3.xf(hand_tris(h, Rt, st), R, p), HAND)
    joint = 0.5 * (pA + pB)
    dist = 1.75 - 0.25 * V.lerp(t, 9.0, 10.5, 0, 1) + 0.45 * V.lerp(t, 15.0, 17.0, 0, 1)
    az = np.radians(-67.5 + 16 * np.sin(2 * np.pi * (t - 2) / 26.0))
    cam = M3.Camera(joint + dist * np.array([np.cos(az), np.sin(az), 0.20]), joint + np.array([0, 0, 0.03]), 40)
    img = sc.render(cam, tile=0.5)
    d = ImageDraw.Draw(img)
    V.hud_head(d, "HAND-CLASP DOCKING", "MuJoCo, 1.5 N rms turbulence (the case that missed without hands).  Clasp = force-limited tie, 5 N; fingers not simulated; arms drawn from the planned poses", t)
    f = M3.font(20); fb = M3.font(26, True)
    d.rectangle([28, 104, 560, 716], fill=(250, 250, 252))
    d.text((48, 114), ph.split(":")[0], fill=(20, 24, 30), font=fb)
    clasped = bool(o["clasped"][i])
    hs = "HANDS CLASPED: 2 arms of each drone" if clasped else ("hands let go" if t >= t_rel else ("reaching" if t >= 2.5 else "all 8 props flying"))
    d.text((48, 150), ("LOCKED: 8 latch pins   |   " if locked else "") + hs, fill=(200, 40, 30) if (locked or clasped) else (90, 96, 106), font=M3.font(19, True))
    lat = np.hypot(mis[0], mis[1]) * 1e3; yaw = abs(np.degrees(mis[3]))
    M3.bar(d, 48, 214, 490, 14, (sep * 1e3 - 68) / 132.0, (120, 126, 136), "gap between the plates", f"{sep*1e3:5.0f} mm (docked: 68)", f)
    M3.bar(d, 48, 268, 490, 14, yaw / 10.0, (52, 140, 200), "twist error (starts at 8 deg on purpose)", f"{yaw:4.2f} deg", f)
    M3.bar(d, 48, 322, 490, 14, lat / 20.0, (52, 140, 200), "off centre (line: 7.6 mm cone catch)", f"{lat:4.1f} mm", f, 0.38)
    M3.bar(d, 48, 376, 490, 14, tie[0] / 5.0, HAND_RGB, "hand pull, clasp 1 (limit 5 N)", f"{tie[0]:3.1f} N", f)
    M3.bar(d, 48, 430, 490, 14, tie[1] / 5.0, HAND_RGB, "hand pull, clasp 2 (limit 5 N)", f"{tie[1]:3.1f} N", f)
    M3.bar(d, 48, 484, 490, 14, sA / S.STROKE_DOCK, (40, 44, 50), "blade stroke, drone A", f"{sA:4.0f} / 108 mm", f)
    M3.bar(d, 48, 538, 490, 14, sB / S.STROKE_DOCK, (150, 156, 166), "blade stroke, drone B", f"{sB:4.0f} / 108 mm", f)
    ceil = o["json"]["T_ceiling"]
    d.text((48, 566), f"thrust, % of {ceil:.1f} N (grey: stopped, it is a hand)", fill=(30, 34, 40), font=f)
    for k in range(16):
        x = 48 + 30 * k + (12 if k >= 8 else 0); hh = int(86 * np.clip(T[k] / ceil, 0, 1))
        off = (k % 8) in CL and o["prop"][i] < 0.5
        d.rectangle([x, 598, x + 20, 684], fill=(190, 194, 200) if off else (225, 228, 232))
        d.rectangle([x, 684 - hh, x + 20, 684], fill=tuple(int(255 * v) for v in (V.COL["A"] if k < 8 else V.COL["B"])))
    fly = [k for k in range(16) if not ((k % 8) in CL and o["prop"][i] < 0.5)]
    d.text((48, 690), f"{len(fly)} props flying, mean {T[fly].mean():4.1f} N, max {T[fly].max():4.1f} N", fill=(60, 66, 76), font=M3.font(17))
    if 0 <= t - 4.5 < 1.2:
        d.rectangle([690, 120, 1250, 190], fill=HAND_RGB); d.text((720, 134), "CLASP: wrist to wrist, two pairs", fill=(255, 255, 255), font=M3.font(28, True))
    if 0 <= t - t_lock < 1.2:
        d.rectangle([690, 120, 1330, 190], fill=(200, 40, 30)); d.text((720, 134), "CLICK: blades locked, hands let go", fill=(255, 255, 255), font=M3.font(28, True))
    return img


HAND_RGB = tuple(int(255 * v) for v in HAND)

if __name__ == "__main__":
    cmd = sys.argv[1]
    V.PARTS = V.Parts()
    if cmd == "still":
        if len(sys.argv) > 3:
            CASE = sys.argv[3]
        frame(float(sys.argv[2])).save(f"cstill_{float(sys.argv[2]):.1f}.png")
    elif cmd == "chunk":
        i, n = int(sys.argv[2]), int(sys.argv[3])
        if len(sys.argv) > 4:
            CASE = sys.argv[4]
        nf = int(load()["t"][-1] * FPS); lo, hi = nf * i // n, nf * (i + 1) // n
        part = f"claspvid_{i}.part.mp4"
        p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1920x1080", "-r", str(FPS), "-i", "-",
                              "-c:v", "libx264", "-crf", "18", "-preset", "veryfast", "-pix_fmt", "yuv420p", part], stdin=subprocess.PIPE)
        for j in range(lo, hi):
            p.stdin.write(np.asarray(frame(j / FPS)).tobytes())
            if (j - lo) % 20 == 0:
                print(f"chunk {i}: {j-lo}/{hi-lo}", flush=True)
        p.stdin.close()
        if p.wait() == 0:
            os.rename(part, f"claspvid_{i}.mp4")
    elif cmd == "join":
        n = int(sys.argv[2])
        open("claspvid_list.txt", "w").write("".join(f"file 'claspvid_{i}.mp4'\n" for i in range(n)))
        subprocess.check_call(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", "claspvid_list.txt", "-c", "copy", "cephalo1_hand_clasp_dock.mp4"])
        print("wrote cephalo1_hand_clasp_dock.mp4")
