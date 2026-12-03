"""Rev 4 meshes and HUD fonts (local working copy of the mesh part of the project's viz4.py, used by hop_video.py)."""
import os, numpy as np
from PIL import ImageFont
import cephalo4 as C
from geom import frustum, sphere, torus, box, frame_z, rot, Scene

WHITE = [0.92, 0.92, 0.90]; GREY = [0.55, 0.57, 0.60]; DARK = [0.20, 0.21, 0.23]; ORANGE = [0.95, 0.55, 0.15]
BLUE = [0.22, 0.42, 0.78]; STEEL = [0.70, 0.72, 0.75]; YEL = [0.95, 0.85, 0.35]; RED = [0.88, 0.15, 0.12]
BLADE = [0.25, 0.27, 0.30]
SCOL = {"STS3215": BLUE, "STS3250": [0.28, 0.29, 0.32]}


def body_mesh(S, p, R, edf_ang):
    def T(v):
        return p + R @ np.asarray(v, float)
    S.add(frustum(T([0, 0, 0]), T([0, 0, 0.006]), 0.125, 0.125, GREY, n=48))
    V, F, Cc = sphere(np.zeros(3), 1.0, WHITE, n=40, m=20)
    V[:, 2] = np.maximum(V[:, 2], 0.0)
    V = (V * [0.125, 0.125, 0.150] + [0, 0, 0.006]) @ R.T + p
    S.add((V, F, Cc))
    S.add(torus(T([0, 0, 0.118]), R[:, 2], 0.058, 0.006, GREY, ref=R[:, 0]))
    for i in range(8):
        a = np.radians(22.5 + 45 * i); d = np.array([np.cos(a), np.sin(a), 0])
        S.add(frustum(T(d * 0.100 + [0, 0, 0.039]), T(d * 0.110 + [0, 0, 0.039]), 0.031, 0.031, DARK, n=20), same=i > 0)
    S.add(frustum(T([0, 0, -0.004]), T([0, 0, -0.092]), 0.055, 0.047, DARK, n=32))
    S.add(torus(T([0, 0, -0.004]), R[:, 2], 0.051, 0.005, GREY, ref=R[:, 0]))
    for k in range(12):
        a = edf_ang + k * np.pi / 6
        d = R @ np.array([np.cos(a), np.sin(a), 0])
        S.add(box(T([0, 0, -0.088]) + d * 0.022, frame_z(R[:, 2], d), [0.04, 0.008, 0.002], STEEL), same=k > 0)


def arm_mesh(S, i, p, R, q, c, spin, fold, fan_on, warn=False):
    segs, (Rt, pt) = C.arm_fk(i, q, p, R, clutch=c)
    jf = C.joint_frames(segs)
    ss = np.linspace(0.0, C.SPIGOT, 34)
    P = [C.at_s(segs, s)[0] for s in ss]
    for k in range(len(P) - 1):
        r = float(np.interp(ss[k], [0, C.SPIGOT], [0.013, 0.008]))
        S.add(frustum(P[k], P[k + 1], r, r, WHITE, n=12), same=k > 0)
    for k in range(C.NJ):
        n = C.SERVO[k]
        L, Wd, H = np.array(C.SV[n][3:]) * 1e-3
        sc = C.S_J[k] - (L / 2 - 0.0114)
        cpos, Rl = C.at_s(segs, sc)
        ax = Rl[:, 1] if C.TYP[k] == "p" else Rl[:, 2]
        o = np.cross(ax, Rl[:, 0])
        S.add(box(cpos, np.stack([Rl[:, 0], o, ax], 1), [L, Wd, H * 0.92], SCOL[n]))
        for sg in (-1, 1):
            S.add(box(cpos + o * sg * (Wd / 2 + 0.0025) - Rl[:, 0] * 0.004, np.stack([Rl[:, 0], o, ax], 1), [L + 0.006, 0.004, H * 0.80], WHITE), same=sg > 0)
        cj, axj, Rc = jf[k]
        hw = H / 2
        if C.CLUTCH_FRAC[k] > 0:
            rc = 0.019 if n == "STS3215" else 0.025
            S.add(frustum(cj + axj * (hw + 0.001), cj + axj * (hw + 0.007), rc, rc, ORANGE, n=22, c2=[0.75, 0.40, 0.10], stripes=4, ref=Rc[:, 0]))
            pd, Rd = C.at_s(segs, C.S_J[k] + 0.026)
            S.add(box(pd + axj * (hw + 0.010), np.stack([Rd[:, 0], np.cross(axj, Rd[:, 0]), axj], 1), [0.050, 0.010, 0.006], [0.80, 0.45, 0.12]))
            S.add(frustum(pd + Rd[:, 0] * 0.022 + axj * (hw + 0.007), pd + Rd[:, 0] * 0.022 + axj * (hw + 0.014), 0.005, 0.005, STEEL, n=12))
        else:
            S.add(frustum(cj + axj * (hw + 0.001), cj + axj * (hw + 0.005), 0.012, 0.012, DARK, n=16))
        S.add(frustum(cj - axj * (hw + 0.006), cj - axj * (hw + 0.001), 0.011, 0.011, GREY, n=16))
        pd2, Rd2 = C.at_s(segs, C.S_J[k] + 0.012)
        od = np.cross(axj, Rd2[:, 0])
        for sg in (-1, 1):
            S.add(box(pd2 + axj * sg * (hw + 0.0035 + (0.008 if sg > 0 and C.CLUTCH_FRAC[k] > 0 else 0)), np.stack([Rd2[:, 0], od, axj], 1),
                      [0.034, 0.020, 0.003], WHITE), same=sg > 0)
    u = Rt[:, 0]
    S.add(box(pt - u * 0.012, Rt, [0.024, 0.024, 0.016], [0.35, 0.36, 0.40]))
    S.add(frustum(pt, pt + u * 0.004, 0.018, 0.018, DARK, n=16))
    S.add(frustum(pt + u * 0.004, pt + u * 0.026, 0.0145, 0.0145, RED if warn else GREY, n=18))
    hub = pt + u * C.BLADE_OFF
    S.add(frustum(pt + u * 0.026, hub + u * 0.004, 0.006, 0.006, DARK, n=10))
    e1 = Rt[:, 1]; e2 = Rt[:, 2]
    for b in range(3):
        a = spin + b * 2 * np.pi / 3
        rd = np.cos(a) * e1 + np.sin(a) * e2
        bd = np.cos(fold) * rd + np.sin(fold) * u
        cb = hub + bd * C.CLAW_R / 2
        side = np.cross(u, rd)
        S.add(box(cb, np.stack([bd, side, np.cross(bd, side)], 1) @ rot([1, 0, 0], 0.35), [C.CLAW_R, 0.017, 0.0025], BLADE))
        S.add(sphere(hub + bd * C.CLAW_R, 0.004, DARK, n=8, m=6), same=True)
    if fan_on:
        S.add(torus(hub + u * 0.002, u, C.CLAW_R, 0.0012, [0.35, 0.37, 0.40], n=40, m=4))


def scene_from_state(st, t, spin, fold, fan, edf, imp=None):
    p, R, q, c = st[:4]
    S = Scene()
    body_mesh(S, p, R, edf_ang=t * 40.0 * (edf > 1))
    for i in range(8):
        arm_mesh(S, i, p, R, q[i], c[i], spin[i], fold[i], fan[i] > 1.0)
    return S


def font(sz, bold=False):
    for f in ([("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"), "C:/Windows/Fonts/arialbd.ttf"] if bold else []) + ["/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "C:/Windows/Fonts/arial.ttf"]:
        if os.path.exists(f):
            return ImageFont.truetype(f, sz)
    return ImageFont.load_default()


F_T, F_B, F_M, F_S = font(34, True), font(26, True), font(22), font(18)
