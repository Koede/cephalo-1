"""Video of the real hand grab from grab4_<case>.npz (1920x1080, 30 fps): wide view + two close-ups of the grasps.
python3 grab_video.py still <t> [case] | chunk <i> <n> [case] | join <n>   ->  cephalo1_hand_grab_dock.mp4
Tentacle segments, wrists and grip sections are drawn from the simulation's own bodies, frame by frame.  The four
clasping arms are drawn by inverse kinematics onto the simulated wrist poses (their joints are not in the sim).
"""
import sys, os, json, subprocess
import numpy as np
from scipy.optimize import least_squares
from PIL import ImageDraw
import cephalo4 as C
import scabbard as S
import mesh3d as M3
import dock_video as V
import clasp_video as CV
import grab_pose as GP

FPS = 30
CASE = "rough3"
TAB = json.load(open("grab_pose.json"))
QG, QH = np.radians(np.array(TAB["qG"])), np.radians(np.array(TAB["qH"])); SEPS = np.array(TAB["seps"])
ROLE = {("A", 0): ("G", 0), ("A", 4): ("H", 1), ("B", 4): ("G", 2), ("B", 0): ("H", 3)}      # (role, index into the logged wrists AG, AH, BG, BH)
TCOL = dict(A=(0.98, 0.72, 0.38), B=(0.45, 0.72, 0.96))
SIM = None; QPREV = {}


def load():
    global SIM
    if SIM is None:
        o = np.load(f"grab4_{CASE}.npz", allow_pickle=True)
        SIM = {k: o[k] for k in o.files}; SIM["json"] = json.load(open(f"grab4_{CASE}.json"))
    return SIM


def ik_arm(i, role, c, xdir, zdir, q0):
    lo, hi = C.LIM.T
    def res(q):
        _, (R, p) = C.arm_fk(i, q)
        if role == "H":
            return np.concatenate([(p - GP.S_BAR * R[:, 0] - c) * 200, (R[:, 0] - xdir) * 20, [(R[:, 2] @ zdir - 1.0) * 3], 0.1 * (q - q0)])
        return np.concatenate([(p - GP.S_GRIP * R[:, 0] - c) * 200, (R[:, 0] - xdir) * 20, (R[:, 2] - zdir) * 20, 0.1 * (q - q0)])
    return least_squares(res, np.clip(q0, lo + 1e-4, hi - 1e-4), bounds=(lo, hi), max_nfev=60).x


def arm_to(i, q, s_max):
    segs, _ = C.arm_fk(i, q)
    ss = np.linspace(0.0, s_max, 32)
    P = np.array([C.at_s(segs, s)[0] for s in ss])
    tr = [M3.tube(P, 0.015, 10)]
    for k in range(8):
        sk = C.S_J[k] - (45.2 / 2 - 11.4) * 1e-3
        if sk + 0.02 < s_max:
            c, Rk = C.at_s(segs, sk)
            tr.append(M3.box(c, Rk, np.array([0.0226, 0.0124, 0.0175]) if C.TYP[k] == "p" else np.array([0.0226, 0.0175, 0.0124])))
    return np.concatenate(tr)


def geoms(sc, o, i):
    for g in range(len(o["gtype"])):
        p = o["gpos"][i, g]; R = o["gmat"][i, g].reshape(3, 3); sz = o["gsize"][g]; bn = str(o["gbody"][g])
        if o["gtype"][g] == 6:                                        # box: a tentacle segment
            sc.add(M3.box(p, R, sz), TCOL[bn[1]])
        else:                                                         # capsule: grip section, pod, link stub
            col = (0.80, 0.82, 0.85) if bn[1] == "H" and sz[0] < 0.017 and sz[1] < 0.03 else (V.COL["pod"] if sz[0] > 0.018 else V.COL[bn[0]])
            hl = sz[1] + 0.8 * sz[0]                                  # the capsule's round ends are part of the body: draw their length
            sc.add(M3.tube(np.array([p - R[:, 2] * hl, p + R[:, 2] * hl]), sz[0], 14), col)
            for e in (-1, 1):
                sc.add(M3.disc(p + e * R[:, 2] * hl, R[:, 2], sz[0], 14), col)


def frame(t):
    o = load(); P = V.PARTS
    i = int(np.clip(np.searchsorted(o["t"], t), 0, len(o["t"]) - 1))
    qp = o["qpos"][i]; ph = str(o["phase"][i]); mis = o["mis"][i]; T = o["T"][i]
    pA, RA = qp[0:3], V.quat2mat(qp[3:7]); pB, RB = qp[11:14], V.quat2mat(qp[14:18])
    sA, sB = qp[7:11].mean() * 1e3, qp[18:22].mean() * 1e3
    ev = o["json"]["events"]; t_lock = ev.get("lock", 1e9); t_rel = ev.get("release", 1e9)
    locked = t >= t_lock
    sep = S.GAP * 1e-3 - mis[2]
    tip_at_pin = S.STROKE_DOCK - (S.INSERT - S.LATCH_Z) - 4
    pinsA = 1 if (tip_at_pin < sB < S.STROKE_DOCK - 0.8 and not locked) else 0
    pinsB = 1 if (tip_at_pin < sA < S.STROKE_DOCK - 0.8 and not locked) else 0
    CV.six("A6", V.QA); CV.six("B6", V.QB)
    sc = M3.Scene()
    V.add_drone(sc, RA, pA, "A", V.QA, S.U_STOW - sA, 90.0, 0.0, None, 90.0, pinsA, 0.0, 0.5, "A6")
    V.add_drone(sc, RB, pB, "B", V.QB, S.U_STOW - sB, 90.0, 0.0, None, 90.0, pinsB, 0.0, 0.5, "B6")
    geoms(sc, o, i)
    for (dn, ai), (role, wi) in ROLE.items():
        Rd, pd = (RA, pA) if dn == "A" else (RB, pB)
        wp = Rd.T @ (o["wpos"][i, wi] - pd); wR = Rd.T @ o["wmat"][i, wi].reshape(3, 3)
        if role == "G":
            c = wp + 0.025 * wR[:, 0] + 0.016 * wR[:, 2]; xdir = -wR[:, 0]
        else:
            c = wp; xdir = wR[:, 0]
        key = (dn, ai)
        q0 = QPREV.get(key)
        if q0 is None:
            tab = QG if role == "G" else QH
            q0 = np.array([np.interp(np.clip(sep, SEPS[-1], SEPS[0]), SEPS[::-1], tab[::-1, j]) for j in range(8)])
        # the pose tables are for arm 0; arm 4 is the same arm turned 180 deg, so solve in arm 0's frame
        if ai == 4:
            Rz = np.diag([-1.0, -1.0, 1.0]); c0, x0, z0 = Rz @ c, Rz @ xdir, Rz @ wR[:, 2]
        else:
            c0, x0, z0 = c, xdir, wR[:, 2]
        q = ik_arm(0, role, c0, x0, z0, q0); QPREV[key] = q
        sc.add(M3.xf(arm_to(ai, q, 0.440 if role == "G" else 0.332), Rd, pd), tuple(0.75 * v for v in V.COL[dn]))      # beyond that it is the sim's own wrist
    joint = 0.5 * (pA + pB)
    az = np.radians(-67.5 + 12 * np.sin(2 * np.pi * t / 20.0))
    cam = M3.Camera(joint + 1.7 * np.array([np.cos(az), np.sin(az), 0.22]) + np.array([0.28, 0, 0]), joint + np.array([0.28, 0, 0.02]), 40)
    img = sc.render(cam, tile=0.5)
    # close-ups of the two grasps
    for k, (wi, up, lab) in enumerate(((0, 0.40, "clasp 1: A's tentacle on B's wrist"), (2, -0.30, "clasp 2: B's tentacle on A's wrist"))):
        cw = o["wpos"][i, wi]; r = cw - joint; r[2] = 0; r /= np.linalg.norm(r); tg = np.array([-r[1], r[0], 0])
        eye = cw + 0.30 * (0.80 * r + (0.55 if k == 0 else -0.55) * tg + np.array([0, 0, up]))
        ins = sc.render(M3.Camera(eye, cw + np.array([0, 0, -0.012 if k == 0 else 0.012]), 42, 620, 440), tile=0.5)
        x0, y0 = 1280, 104 + 470 * k
        img.paste(ins, (x0, y0))
        d0 = ImageDraw.Draw(img); d0.rectangle([x0, y0, x0 + 620, y0 + 440], outline=(24, 27, 33), width=3)
        d0.rectangle([x0, y0, x0 + 620, y0 + 34], fill=(24, 27, 33)); d0.text((x0 + 12, y0 + 6), lab, fill=(245, 246, 248), font=M3.font(20, True))
    d = ImageDraw.Draw(img)
    V.hud_head(d, "HAND GRAB DOCKING", f"MuJoCo{V.NOTE.get(CASE, '')}.  Tentacles, wrists and the grasp are the simulation's own bodies and contacts; arm links drawn by IK onto the simulated wrists", t)
    f = M3.font(20); fb = M3.font(25, True)
    d.rectangle([28, 104, 560, 746], fill=(250, 250, 252))
    d.text((48, 114), ph, fill=(20, 24, 30), font=fb)
    curl = o["curl"][i]; slip = o["slip"][i]; af = o["arm_force"][i]
    hs = ("LOCKED: 8 latch pins" if locked else "") + ("   tentacles open" if t >= t_rel + 0.4 else ("   BOTH WRISTS HELD" if min(curl) > 300 else ""))
    d.text((48, 150), hs.strip(), fill=(200, 40, 30), font=M3.font(19, True))
    lat = np.hypot(mis[0], mis[1]) * 1e3; yaw = abs(np.degrees(mis[3]))
    M3.bar(d, 48, 214, 490, 14, o["cable"][i] / 100.0, (120, 60, 140), "cable tension, both tentacles", f"{o['cable'][i]:4.0f} N", f)
    M3.bar(d, 48, 268, 490, 14, max(curl[0], 0) / 684.0, TCOL["A"] and (240, 160, 70), "A's tentacle curl", f"{curl[0]:4.0f} deg", f)
    M3.bar(d, 48, 322, 490, 14, max(curl[1], 0) / 684.0, (90, 150, 230), "B's tentacle curl (684 = empty coil)", f"{curl[1]:4.0f} deg", f)
    M3.bar(d, 48, 376, 490, 14, max(slip) / 10.0, (200, 90, 60), "wrist slip inside the worse grasp", f"{max(slip):3.1f} mm", f)
    M3.bar(d, 48, 430, 490, 14, max(af) / 6.0, (200, 90, 60), "hardest-working arm (limit 6 N)", f"{max(af):3.1f} N", f)
    M3.bar(d, 48, 484, 490, 14, yaw / 10.0, (52, 140, 200), "twist error (starts at 8 deg on purpose)", f"{yaw:4.2f} deg", f)
    M3.bar(d, 48, 538, 490, 14, lat / 20.0, (52, 140, 200), "off centre (line: 7.6 mm cone catch)", f"{lat:4.1f} mm", f, 0.38)
    M3.bar(d, 48, 592, 490, 14, (sep * 1e3 - 68) / 132.0, (120, 126, 136), "gap between the plates", f"{sep*1e3:5.0f} mm (docked: 68)", f)
    M3.bar(d, 48, 646, 490, 14, 0.5 * (sA + sB) / S.STROKE_DOCK, (40, 44, 50), "blade stroke", f"{0.5*(sA+sB):4.0f} / 108 mm", f)
    fly = [k for k in range(16) if (k % 8) not in (0, 4) or o["prop"][i] > 0.5]
    ceil = o["json"]["T_ceiling"]
    M3.bar(d, 48, 700, 490, 14, T[fly].max() / ceil, (237, 143, 61), f"{len(fly)} props flying, hardest one", f"{100*T[fly].max()/ceil:3.0f} % of {ceil:.1f} N", f)
    if 0 <= t - t_lock < 1.2:
        d.rectangle([580, 120, 1240, 190], fill=(200, 40, 30)); d.text((604, 134), "CLICK: blades locked, tentacles let go", fill=(255, 255, 255), font=M3.font(28, True))
    return img


if __name__ == "__main__":
    cmd = sys.argv[1]
    V.PARTS = V.Parts()
    if cmd == "still":
        if len(sys.argv) > 3:
            CASE = sys.argv[3]
        frame(float(sys.argv[2])).save(f"gstill_{float(sys.argv[2]):.1f}.png")
    elif cmd == "chunk":
        i, n = int(sys.argv[2]), int(sys.argv[3])
        if len(sys.argv) > 4:
            CASE = sys.argv[4]
        nf = int(load()["t"][-1] * FPS); lo, hi = nf * i // n, nf * (i + 1) // n
        part = f"grabvid_{i}.part.mp4"
        p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1920x1080", "-r", str(FPS), "-i", "-",
                              "-c:v", "libx264", "-crf", "18", "-preset", "veryfast", "-pix_fmt", "yuv420p", part], stdin=subprocess.PIPE)
        for j in range(lo, hi):
            p.stdin.write(np.asarray(frame(j / FPS)).tobytes())
            if (j - lo) % 20 == 0:
                print(f"chunk {i}: {j-lo}/{hi-lo}", flush=True)
        p.stdin.close()
        if p.wait() == 0:
            os.rename(part, f"grabvid_{i}.mp4")
    elif cmd == "join":
        n = int(sys.argv[2])
        open("grabvid_list.txt", "w").write("".join(f"file 'grabvid_{i}.mp4'\n" for i in range(n)))
        subprocess.check_call(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", "grabvid_list.txt", "-c", "copy", "cephalo1_hand_grab_dock.mp4"])
        print("wrote cephalo1_hand_grab_dock.mp4")
