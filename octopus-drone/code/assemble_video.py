"""Full render: two Cephalo-1 drones fly in and assemble into one in mid-air (1920x1080, 30 fps).

python3 assemble_video.py still <t> | chunk <i> <n> | join <n>   ->  cephalo1_assemble_midair.mp4

Segments (labelled on screen):
  1  0-5 s     kinematic   the two drones fly in; B is already flying inverted (its flight pose with the tips turned
                           over: dock_pose.json qB; the mid-air flip itself is in flip-and-inverted-walk.md)
  2  5-7.5 s   kinematic   arm 0 of each drone stops its prop and swings out to the clasp; the 7 other arms move to
                           the re-fanned pose (refan_pose.json): joint-space interpolation, not simulated
  3  7.5-19 s  MuJoCo      claw5.py rough3 (1.5 N rms gusts): stand-off, line-up, claws clasp, reel-in, cones,
                           blades extend, 8 latch pins click, claws let go.  Drones, claws and the lock are the sim's;
                           the clasp arms are drawn by IK onto the simulated wrists
  4  19-24 s   kinematic   arm 0 swings back and spins up, the arms return to the docked flight pose: one 16-prop
                           drone climbs away and turns
"""
import sys, os, json, subprocess
import numpy as np
from PIL import ImageDraw
import cephalo4 as C
import scabbard as S
import mesh3d as M3
import dock_video as V
import clasp_video as CV
import xlclaw as XL
import claw5_video as CV5

FPS = 30
CV5.CASE = "rough3"
POSE = json.load(open("dock_pose.json")); RFP = json.load(open("refan_pose.json"))
QDOCK = {"A": np.radians(POSE["qA"]), "B": np.radians(POSE["qB"])}
QFAN = {dn: [np.radians(q) for q in RFP[dn]] for dn in "AB"}
RX = np.diag([1.0, -1.0, -1.0])
T1, T2 = 5.0, 7.5
SIM_END = 11.6
T3 = T2 + SIM_END
T4 = T3 + 5.0
GREY = (0.62, 0.64, 0.68)


def rotz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def ease(x):
    x = float(np.clip(x, 0, 1)); return 10 * x ** 3 - 15 * x ** 4 + 6 * x ** 5


def sim():
    return CV5.load()


def sim_state(ts):
    o = sim(); i = int(np.clip(np.searchsorted(o["t"], ts), 0, len(o["t"]) - 1))
    qp = o["qpos"][i]
    return o, i, qp[0:3].copy(), V.quat2mat(qp[3:7]), qp[11:14].copy(), V.quat2mat(qp[14:18]), qp[7:11].mean() * 1e3, qp[18:22].mean() * 1e3


# ---------------------------------------------------------------- the clasp arm at the first and last sim frames (IK)
def clasp_q(ts):
    o, i, pA, RA, pB, RB, _, _ = sim_state(ts)
    out = {}
    for dn, wi, Rd, pd in (("A", 0, RA, pA), ("B", 1, RB, pB)):
        wp = Rd.T @ (o["wpos"][i, wi] - pd); wR = Rd.T @ o["wmat"][i, wi].reshape(3, 3)
        sep = S.GAP * 1e-3 - o["mis"][i][2]
        q0 = np.array([np.interp(np.clip(sep, CV5.SEPS[-1], CV5.SEPS[0]), CV5.SEPS[::-1], CV5.QT[::-1, j]) for j in range(8)])
        out[dn] = CV5.ik_arm(0, wp, wR[:, 2], q0)
    return out


QCL = {}


def qcl(key):
    if key not in QCL:
        QCL[key] = clasp_q(0.0 if key == "start" else SIM_END)
    return QCL[key]


# ---------------------------------------------------------------- drawing
MESH = None
FLAT = None


def flat_claw():
    """Rotor hub + three straight fingers at their seats, in the pod frame (z = pod axis)."""
    global FLAT
    if FLAT is None:
        ms = XL.meshes(); out = [ms["rotor"]]
        pin = np.array([XL.R_PIN, 0, XL.Z_PIN]) * XL.MM
        Ry = XL.rotm([0, -1, 0], np.radians(XL.PRECONE)); Rk = XL.rotm(XL.AX_K, np.radians(XL.PRECONE))
        for k in range(3):
            Rz = XL.rotm([0, 0, 1], np.radians(120 * k))
            Rp = Rz @ Ry; pp = Rz @ pin
            out.append(ms["prox"] @ Rp.T + pp)
            pd = pp + Rp @ ((XL.PIV - np.array([XL.R_PIN, 0, XL.Z_PIN])) * XL.MM)
            out.append(ms["dist"] @ (Rp @ Rk).T + pd)
        FLAT = (np.concatenate(out), ms["stator"], ms["rotor"])
    return FLAT


def pod_frame(i, q, bR, bp):
    segs, (R, p) = C.arm_fk(i, q)
    h = p + R[:, 0] * C.BLADE_OFF
    z = R[:, 0]; x = R[:, 1]; y = np.cross(z, x)
    Rp = np.stack([x, y, z], 1)
    return bR @ Rp, bR @ h + bp, bR @ R, bR @ p + bp


def draw_arm(sc, dn, i, q, bR, bp, spin, s_max=None):
    """Arm links + servos, pod with motor and hub, and either a spinning disc (spin 0..1 = disc opacity) or the
    straight fingers of the stopped claw."""
    a, pod, h, R = CV.one_arm(i, q) if s_max is None else (CV5.arm_to(i, q, s_max), None, None, None)
    sc.add(M3.xf(a, bR, bp), V.COL["arm"] if s_max is None else tuple(0.75 * c for c in V.COL[dn]))
    if s_max is not None:
        return
    Rp, hp, _, _ = pod_frame(i, q, bR, bp)
    claw, stator, hub = flat_claw()
    sc.add(M3.xf(stator, Rp, hp), (0.15, 0.16, 0.18))
    sc.add(M3.xf(M3.tube(np.array([[0, 0, -0.040], [0, 0, -0.075]]), 0.019, 12), Rp, hp), V.COL["pod"])
    if spin > 0.02:
        sc.add(M3.xf(M3.disc(np.array([0, 0, 0.004]), np.array([0, 0, 1.0]), S.XL["R"], 36), Rp, hp), (0.55, 0.57, 0.60), 0.25 * spin)
        sc.add(M3.xf(hub, Rp, hp), GREY)
    if spin < 0.98:
        sc.add(M3.xf(claw, Rp, hp), CV5.TCOL[dn])


def drone(sc, dn, bR, bp, qs, spins, u_blade, clasp_drawn=False, sA_pins=0):
    V.add_drone(sc, bR, bp, dn, QDOCK[dn], u_blade, 90.0, 0.0, None, 90.0, sA_pins, 0.0, 0.5, "none")
    for i in range(8):
        if clasp_drawn and i == 0:
            continue
        draw_arm(sc, dn, i, qs[i], bR, bp, spins[i])


def lerpq(qa, qb, s):
    return [a + (b - a) * s for a, b in zip(qa, qb)]


# ---------------------------------------------------------------- kinematic flight paths (end exactly on the sim's first / last frame)
def path_pre(t):
    _, _, pA0, RA0, pB0, RB0, _, _ = sim_state(0.0)
    s = ease(t / T1)
    pA = pA0 + np.array([-1.3, 0.25, 0.20]) * (1 - s)
    pB = pB0 + np.array([1.3, -0.15, -0.15]) * (1 - s)
    yawA = np.radians(-35) * (1 - s)
    yawB = np.radians(53 + 70 * (1 - s))
    RA = rotz(yawA) @ RA0
    RB = rotz(yawB) @ RX
    if t >= T1:
        RA, RB = RA0, RB0
    else:
        bob = 0.012 * np.sin(2 * np.pi * t / 2.3)
        pA = pA + np.array([0, 0, bob]); pB = pB + np.array([0, 0, -bob])
    return pA, RA, pB, RB


def path_post(t):
    _, _, pA0, RA0, pB0, RB0, _, _ = sim_state(SIM_END)
    e = t - T3; s = ease(max(0.0, e - 1.6) / 3.4)
    c = 0.5 * (pA0 + pB0)
    Rz = rotz(np.radians(35) * s)
    dp = np.array([0.35, 0.25, 0.45]) * s
    return Rz @ (pA0 - c) + c + dp, Rz @ RA0, Rz @ (pB0 - c) + c + dp, Rz @ RB0


# ---------------------------------------------------------------- one frame
def frame(t):
    P = V.PARTS
    P.arms["none"] = (np.zeros((0, 3, 3)),) * 3
    sc = M3.Scene()
    inset = None
    if t < T2:
        pA, RA, pB, RB = path_pre(min(t, T1))
        s2 = ease((t - T1) / (T2 - T1)) if t > T1 else 0.0
        sp0 = 1 - ease((t - T1) / 0.8) if t > T1 else 1.0                         # arm 0's prop spins down first
        swing = ease((t - T1 - 0.6) / (T2 - T1 - 0.6)) if t > T1 + 0.6 else 0.0
        for dn, R_, p_ in (("A", RA, pA), ("B", RB, pB)):
            qs = lerpq([QDOCK[dn]] * 8, QFAN[dn], s2)
            qs[0] = QDOCK[dn] + (qcl("start")[dn] - QDOCK[dn]) * swing
            drone(sc, dn, R_, p_, qs, [sp0] + [1.0] * 7, S.U_STOW)
        if t < T1:
            cap, src = "Two drones fly in.  The lower one is already flying upside down: its arms curl over so its props still push up", "kinematic"
        else:
            cap, src = "Arm 0 of each drone stops its prop and swings out as a hand; the other 7 arms crowd toward it so 7 props share the weight", "kinematic (joint interpolation)"
        joint = 0.5 * (pA + pB)
    elif t < T3:
        ts = t - T2
        o, i, pA, RA, pB, RB, sA, sB = sim_state(ts)
        ev = o["json"]["events"]; locked = ts >= ev.get("lock", 1e9)
        tip_at_pin = S.STROKE_DOCK - (S.INSERT - S.LATCH_Z) - 4
        pins = lambda s_: 1 if (tip_at_pin < s_ < S.STROKE_DOCK - 0.8 and not locked) else 0
        for dn, R_, p_, s_, so in (("A", RA, pA, sA, sB), ("B", RB, pB, sB, sA)):
            drone(sc, dn, R_, p_, QFAN[dn], [0.0] + [1.0] * 7, S.U_STOW - s_, clasp_drawn=True, sA_pins=pins(so))
        CV5.claw_parts(sc, o, i)
        for (dn, ai), wi in CV5.ROLE.items():
            Rd, pd = (RA, pA) if dn == "A" else (RB, pB)
            wp = Rd.T @ (o["wpos"][i, wi] - pd); wR = Rd.T @ o["wmat"][i, wi].reshape(3, 3)
            q0 = CV5.QPREV.get((dn, ai), qcl("start")[dn])
            q = CV5.ik_arm(0, wp, wR[:, 2], q0); CV5.QPREV[(dn, ai)] = q
            sc.add(M3.xf(CV5.arm_to(ai, q, 0.33), Rd, pd), V.COL["arm"])
        ph = str(o["phase"][i])
        cap = {"ARMS OUT, PROPS 0 AND 4 STOPPING": "Hands out, open.  Drone B arrived 25 mm off and 8 deg twisted",
               "CLAWS LINE UP": "B takes out its own twist; the claws hold 115 mm apart, open, until the hubs line up",
               "CLAWS TOGETHER": "Lined up: the open claws close in, finger between finger",
               "CLASP: the claws close": "Clasp: both claws close round each other's motor; the rotors turn freely and index themselves",
               "UNTWIST": "Clasped: one rigid link between the two drones",
               "REEL IN": "Reel in: 200 -> 68 mm, the clasp keeps them centred in the gusts; the blades start sliding down",
               "SEATED ON THE CONES": "Seated on the centring cones",
               "EXTEND": "The four blades of each drone slide into the other drone's empty slits",
               "LOCKED": "Click: 8 latch pins.  The two drones are one",
               "CLAWS LET GO": "The claws let go and open"}.get(ph, ph)
        src = "MuJoCo simulation, 1.5 N rms gusts"
        joint = 0.5 * (pA + pB)
        inset = (o, i, joint)
    else:
        pA, RA, pB, RB = path_post(min(t, T4))
        e = t - T3
        back = ease(e / 1.6); spin0 = ease((e - 1.4) / 0.6); refan = ease((e - 1.0) / 1.6)
        o, i, *_ = sim_state(SIM_END)
        sA, sB = o["qpos"][i][7:11].mean() * 1e3, o["qpos"][i][18:22].mean() * 1e3
        for dn, R_, p_, s_ in (("A", RA, pA, sA), ("B", RB, pB, sB)):
            qs = lerpq(QFAN[dn], [QDOCK[dn]] * 8, refan)
            qs[0] = qcl("end")[dn] + (QDOCK[dn] - qcl("end")[dn]) * back
            drone(sc, dn, R_, p_, qs, [spin0] + [1.0] * 7, S.U_STOW - s_)
        cap = "Arm 0 swings back and spins up; the arms return to the docked flight pose: one drone, 16 props" if e < 2.4 else "One drone: 25.6 kg, 16 claw-props, locked by 8 blades"
        src = "kinematic"
        joint = 0.5 * (pA + pB)
    # camera: a slow orbit that widens for the fly-in and the fly-away
    wide = 1.0 - ease((t - 3.0) / 3.5) + ease((t - T3 - 1.0) / 3.0)
    dist = 1.75 + 2.3 * wide
    az = np.radians(-70 + 28 * np.sin(2 * np.pi * t / 30.0) + 18 * t / T4)
    tgt = joint + np.array([0.12 * (1 - wide), 0, 0.02])
    cam = M3.Camera(tgt + dist * np.array([np.cos(az), np.sin(az), 0.20 + 0.05 * wide]), tgt, 40)
    img = sc.render(cam, tile=0.5)
    d = ImageDraw.Draw(img)
    if inset is not None:
        o, i, jt = inset
        s2 = M3.Scene(); CV5.claw_parts(s2, o, i, link_alpha=0.5)
        cw = 0.5 * (o["wpos"][i, 0] + o["wpos"][i, 1])
        ins = s2.render(M3.Camera(cw + 0.23 * np.array([0.85, -0.5, 0.18]) / np.linalg.norm([0.85, -0.5, 0.18]), cw, 40, 560, 400), tile=0.1, ground_z=cw[2] - 0.4)
        x0, y0 = 1330, 610
        img.paste(ins, (x0, y0)); d.rectangle([x0, y0, x0 + 560, y0 + 400], outline=(24, 27, 33), width=3)
        d.rectangle([x0, y0, x0 + 560, y0 + 32], fill=(24, 27, 33)); d.text((x0 + 12, y0 + 5), "the claw clasp, close up", fill=(245, 246, 248), font=M3.font(19, True))
    d.rectangle([0, 0, 1920, 70], fill=(18, 20, 26))
    d.text((40, 16), "CEPHALO-1", fill=(237, 143, 61), font=M3.font(30, True))
    d.text((240, 16), "TWO DRONES BECOME ONE, IN MID-AIR", fill=(245, 246, 248), font=M3.font(30, True))
    d.text((1660, 20), f"t {t:5.1f} s", fill=(200, 204, 210), font=M3.font(24))
    w = 1920
    d.rectangle([0, 1000, w, 1080], fill=(18, 20, 26))
    d.text((40, 1012), cap, fill=(245, 246, 248), font=M3.font(26, True))
    d.text((40, 1048), src, fill=(150, 156, 166), font=M3.font(19))
    if t >= T2 and t < T3:
        o = sim(); ev = o["json"]["events"]
        if 0 <= (t - T2) - ev.get("lock", 1e9) < 1.0:
            d.rectangle([660, 100, 1260, 166], fill=(200, 40, 30)); d.text((690, 114), "CLICK: 8 latch pins", fill=(255, 255, 255), font=M3.font(30, True))
    return img


if __name__ == "__main__":
    V.PARTS = V.Parts()
    cmd = sys.argv[1]
    if cmd == "still":
        frame(float(sys.argv[2])).save(f"astill_{float(sys.argv[2]):.1f}.png")
    elif cmd == "chunk":
        i, n = int(sys.argv[2]), int(sys.argv[3])
        nf = int(T4 * FPS); lo, hi = nf * i // n, nf * (i + 1) // n
        part = f"asmvid_{i}.part.mp4"
        p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", "1920x1080", "-r", str(FPS), "-i", "-",
                              "-c:v", "libx264", "-crf", "18", "-preset", "veryfast", "-pix_fmt", "yuv420p", part], stdin=subprocess.PIPE)
        for j in range(lo, hi):
            p.stdin.write(np.asarray(frame(j / FPS)).tobytes())
            if (j - lo) % 20 == 0:
                print(f"chunk {i}: {j-lo}/{hi-lo}", flush=True)
        p.stdin.close()
        if p.wait() == 0:
            os.rename(part, f"asmvid_{i}.mp4")
    elif cmd == "join":
        n = int(sys.argv[2])
        open("asmvid_list.txt", "w").write("".join(f"file 'asmvid_{i}.mp4'\n" for i in range(n)))
        subprocess.check_call(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", "asmvid_list.txt", "-c", "copy", "cephalo1_assemble_midair.mp4"])
        print("wrote cephalo1_assemble_midair.mp4")
