"""Video of the optimised claw clasp dock (claw5.py) from claw5_<case>.npz (1920x1080, 30 fps).
python3 claw5_video.py still <t> [case] | chunk <i> <n> [case] | join <n>   ->  cephalo1_claw_clasp_dock_v5.mp4
The claws are drawn as the refactored XL claw-prop (xlclaw.meshes: airfoil fingers, hub, palm towers, skirt, F90 motor)
at the simulation's own body poses, frame by frame.  The 7 flying arms of each drone are drawn in their re-fanned pose
(refan_pose.json); the clasp arm is drawn by inverse kinematics onto the simulated wrist (arm joints are not in the sim).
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
import claw_pose as HP
import xlclaw as XL

FPS = 30
CASE = "rough3"
TAB = json.load(open("claw_pose.json"))
QT = np.radians(np.array(TAB["q"])); SEPS = np.array(TAB["seps"])
ROLE = {("A", 0): 0, ("B", 0): 1}      # index into the logged wrists A0, B0
RFP = json.load(open("refan_pose.json"))
MESH = None
TCOL = dict(A=(0.98, 0.72, 0.38), B=(0.45, 0.72, 0.96))
SIM = None; QPREV = {}


def load():
    global SIM
    if SIM is None:
        o = np.load(f"claw5_{CASE}.npz", allow_pickle=True)
        SIM = {k: o[k] for k in o.files}; SIM["json"] = json.load(open(f"claw5_{CASE}.json"))
    return SIM


def ik_arm(i, c, xdir, q0):
    lo, hi = C.LIM.T
    def res(q):
        _, (R, p) = C.arm_fk(i, q)
        return np.concatenate([(p + C.BLADE_OFF * R[:, 0] - c) * 200, (R[:, 0] - xdir) * 20, 0.1 * (q - q0)])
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


def draw_geom(sc, o, i, g, alpha=1.0):
    p = o["gpos"][i, g]; R = o["gmat"][i, g].reshape(3, 3); sz = o["gsize"][g]; bn = str(o["gbody"][g]); dn = bn.lstrip("c")[0]
    if o["gtype"][g] == 6:                                            # finger phalanx (or a palm tower)
        sc.add(M3.box(p, R, sz), TCOL[dn])
    elif o["gtype"][g] == 5:                                          # hub, palm cap, motor head, skirt
        col = tuple(0.55 * v for v in TCOL[dn])
        sc.add(M3.tube(np.array([p - R[:, 2] * sz[1], p + R[:, 2] * sz[1]]), sz[0], 20), col, alpha)
        for e in (-1, 1):
            sc.add(M3.disc(p + e * R[:, 2] * sz[1], R[:, 2], sz[0], 20), col, alpha)
    else:                                                             # tip section of the arm
        col = tuple(0.75 * v for v in V.COL[dn]); hl = sz[1] + 0.8 * sz[0]
        sc.add(M3.tube(np.array([p - R[:, 2] * hl, p + R[:, 2] * hl]), sz[0], 14), col, alpha)


def claw_parts(sc, o, i, which=("A", "B"), link_alpha=1.0):
    """The two claws at the simulation's own body poses (rotor, skirt, fingers), motors and tip sections at the wrists."""
    global MESH
    if MESH is None:
        MESH = XL.meshes()
    for b, nm in enumerate(o["bname"]):
        nm = str(nm); dn = nm[1]
        if dn not in which:
            continue
        key = "prox" if "prox" in nm else "dist" if "dist" in nm else "rotor" if nm.endswith("rotor") else "slider"
        col = TCOL[dn] if key in ("prox", "dist") else ((0.62, 0.64, 0.68) if key == "rotor" else tuple(0.55 * v for v in TCOL[dn]))
        sc.add(M3.xf(MESH[key], o["bmat"][i, b].reshape(3, 3), o["bpos"][i, b]), col)
    for wi, dn in enumerate(("A", "B")):
        if dn not in which:
            continue
        R = o["wmat"][i, wi].reshape(3, 3); p = o["wpos"][i, wi]
        sc.add(M3.xf(MESH["stator"], R, p), (0.15, 0.16, 0.18))
        sc.add(M3.xf(M3.tube(np.array([[0, 0, -0.040], [0, 0, -0.150]]), 0.018, 14), R, p), tuple(0.75 * v for v in V.COL[dn]), link_alpha)


def fly_arms(key, qs):
    if key not in V.PARTS.arms:
        tr, pods, discs = [], [], []
        for i in range(1, 8):
            a, pod, h, R = CV.one_arm(i, np.radians(qs[i]))
            tr.append(a); pods.append(pod)
            discs.append(M3.disc(h + R[:, 0] * 0.006, R[:, 0], S.XL["R"], 30)); discs.append(M3.disc(h + R[:, 0] * 0.004, R[:, 0], S.XL["R"], 30, S.XL["R"] - 0.004))
        V.PARTS.arms[key] = (np.concatenate(tr), np.concatenate(pods), np.concatenate(discs))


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
    fly_arms("A7", RFP["A"]); fly_arms("B7", RFP["B"])
    sc = M3.Scene()
    V.add_drone(sc, RA, pA, "A", V.QA, S.U_STOW - sA, 90.0, 0.0, None, 90.0, pinsA, 0.0, 0.5, "A7")
    V.add_drone(sc, RB, pB, "B", V.QB, S.U_STOW - sB, 90.0, 0.0, None, 90.0, pinsB, 0.0, 0.5, "B7")
    claw_parts(sc, o, i)
    for (dn, ai), wi in ROLE.items():
        Rd, pd = (RA, pA) if dn == "A" else (RB, pB)
        wp = Rd.T @ (o["wpos"][i, wi] - pd); wR = Rd.T @ o["wmat"][i, wi].reshape(3, 3)
        c = wp; xdir = wR[:, 2]
        key = (dn, ai)
        q0 = QPREV.get(key)
        if q0 is None:
            q0 = np.array([np.interp(np.clip(sep, SEPS[-1], SEPS[0]), SEPS[::-1], QT[::-1, j]) for j in range(8)])
        if ai == 4:                    # the pose table is for arm 0; arm 4 is the same arm turned 180 deg
            Rz = np.diag([-1.0, -1.0, 1.0]); c0, x0 = Rz @ c, Rz @ xdir
        else:
            c0, x0 = c, xdir
        q = ik_arm(0, c0, x0, q0); QPREV[key] = q
        sc.add(M3.xf(arm_to(ai, q, 0.33), Rd, pd), tuple(0.75 * v for v in V.COL[dn]))      # beyond that it is the sim's own tip section
    joint = 0.5 * (pA + pB)
    az = np.radians(-67.5 + 12 * np.sin(2 * np.pi * t / 20.0))
    cam = M3.Camera(joint + 1.7 * np.array([np.cos(az), np.sin(az), 0.22]) + np.array([0.28, 0, 0]), joint + np.array([0.28, 0, 0.02]), 40)
    img = sc.render(cam, tile=0.5)
    # close-ups: the clasp from two sides
    cw = 0.5 * (o["wpos"][i, 0] + o["wpos"][i, 1])
    for k, (e, lab) in enumerate((((1, -0.6, 0.15), "the clasp, from the side"), ((-0.7, 1, -0.30), "the clasp, other side"))):
        s2 = M3.Scene()
        claw_parts(s2, o, i, link_alpha=0.5)
        ins = s2.render(M3.Camera(cw + 0.22 * np.array(e) / np.linalg.norm(e), cw, 40, 620, 440), tile=0.1, ground_z=cw[2] - 0.4)
        x0, y0 = 1280, 104 + 470 * k
        img.paste(ins, (x0, y0))
        d0 = ImageDraw.Draw(img); d0.rectangle([x0, y0, x0 + 620, y0 + 440], outline=(24, 27, 33), width=3)
        d0.rectangle([x0, y0, x0 + 620, y0 + 34], fill=(24, 27, 33)); d0.text((x0 + 12, y0 + 6), lab, fill=(245, 246, 248), font=M3.font(20, True))
    d = ImageDraw.Draw(img)
    V.hud_head(d, "ONE CLAW CLASP, 7 PROPS EACH", f"MuJoCo{V.NOTE.get(CASE, '')}.  XL claw-props (F90 motor), rotors free while closing.  Claws are sim bodies and contacts; arm links drawn by IK", t)
    f = M3.font(20); fb = M3.font(25, True)
    d.rectangle([28, 104, 560, 746], fill=(250, 250, 252))
    d.text((48, 114), ph, fill=(20, 24, 30), font=fb)
    curl = o["curl"][i]; slip = o["slip"][i]; af = o["arm_force"][i]
    hs = ("LOCKED: 8 latch pins" if locked else "") + ("   claws open" if t >= t_rel + 0.4 else ("   CLASPED" if min(curl) > 120 and min(o["nhook"][i]) > 0 else ""))
    d.text((48, 150), hs.strip(), fill=(200, 40, 30), font=M3.font(19, True))
    lat = np.hypot(mis[0], mis[1]) * 1e3; yaw = abs(np.degrees(mis[3]))
    M3.bar(d, 48, 214, 490, 14, o["cable"][i] / 100.0, (120, 60, 140), "claw servo travel, both claws", f"{o['cable'][i]:4.0f} %", f)
    M3.bar(d, 48, 268, 490, 14, max(curl[0], 0) / 165.0, (240, 160, 70), "upper claw fold (165 = empty)", f"{curl[0]:3.0f} deg", f)
    M3.bar(d, 48, 322, 490, 14, max(curl[1], 0) / 165.0, (90, 150, 230), "lower claw finger fold", f"{curl[1]:3.0f} deg", f)
    M3.bar(d, 48, 376, 490, 14, max(slip) / 10.0, (200, 90, 60), "slip inside the worse clasp", f"{max(slip):3.1f} mm", f)
    M3.bar(d, 48, 430, 490, 14, max(af) / 6.0, (200, 90, 60), "hardest-working arm (limit 6 N)", f"{max(af):3.1f} N", f)
    M3.bar(d, 48, 484, 490, 14, yaw / 10.0, (52, 140, 200), "twist error (B starts 8 deg off)", f"{yaw:4.2f} deg", f)
    M3.bar(d, 48, 538, 490, 14, lat / 20.0, (52, 140, 200), "off centre (line: 7.6 mm cone catch)", f"{lat:4.1f} mm", f, 0.38)
    M3.bar(d, 48, 592, 490, 14, (sep * 1e3 - 68) / 132.0, (120, 126, 136), "gap between the plates", f"{sep*1e3:5.0f} mm (docked: 68)", f)
    M3.bar(d, 48, 646, 490, 14, 0.5 * (sA + sB) / S.STROKE_DOCK, (40, 44, 50), "blade stroke", f"{0.5*(sA+sB):4.0f} / 108 mm", f)
    fly = [k for k in range(16) if (k % 8) != 0 or o["prop"][i] > 0.5]
    ceil = o["json"]["T_ceiling"]
    M3.bar(d, 48, 700, 490, 14, T[fly].max() / ceil, (237, 143, 61), f"{len(fly)} props flying, hardest one", f"{100*T[fly].max()/ceil:3.0f} % of {ceil:.1f} N", f)
    if 0 <= t - t_lock < 1.2:
        d.rectangle([580, 120, 1240, 190], fill=(200, 40, 30)); d.text((604, 134), "CLICK: blades locked, claws let go", fill=(255, 255, 255), font=M3.font(28, True))
    return img


if __name__ == "__main__":
    cmd = sys.argv[1]
    V.PARTS = V.Parts()
    if cmd == "still":
        if len(sys.argv) > 3:
            CASE = sys.argv[3]
        frame(float(sys.argv[2])).save(f"c5still_{float(sys.argv[2]):.1f}.png")
    elif cmd == "chunk":
        i, n = int(sys.argv[2]), int(sys.argv[3])
        if len(sys.argv) > 4:
            CASE = sys.argv[4]
        nf = int(load()["t"][-1] * FPS); lo, hi = nf * i // n, nf * (i + 1) // n
        part = f"claw5vid_{i}.part.mp4"
        p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1920x1080", "-r", str(FPS), "-i", "-",
                              "-c:v", "libx264", "-crf", "18", "-preset", "veryfast", "-pix_fmt", "yuv420p", part], stdin=subprocess.PIPE)
        for j in range(lo, hi):
            p.stdin.write(np.asarray(frame(j / FPS)).tobytes())
            if (j - lo) % 20 == 0:
                print(f"chunk {i}: {j-lo}/{hi-lo}", flush=True)
        p.stdin.close()
        if p.wait() == 0:
            os.rename(part, f"claw5vid_{i}.mp4")
    elif cmd == "join":
        n = int(sys.argv[2])
        open("claw5vid_list.txt", "w").write("".join(f"file 'claw5vid_{i}.mp4'\n" for i in range(n)))
        subprocess.check_call(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", "claw5vid_list.txt", "-c", "copy", "cephalo1_claw_clasp_dock_v5.mp4"])
        print("wrote cephalo1_claw_clasp_dock_v5.mp4")
