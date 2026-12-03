"""Trivet rotor video: flight -> rotor stops -> motor screws the legs down -> body settles on the tripod -> 8 free arms.

python3 trivet_video.py check            -> clearances over the whole timeline
python3 trivet_video.py still <t>        -> trivet_still_<t>.png
python3 trivet_video.py chunk <i> <n>    -> trivet_chunk_<i>.mp4
python3 trivet_video.py join <n>         -> cephalo1_trivet_rotor.mp4
Kinematic animation (no dynamics); the numbers on the HUD come from trivet.py.
"""
import os, sys, subprocess, numpy as np
from PIL import Image, ImageDraw
import cephalo4 as C
import trivet as T
import trivet_checks as TC
import viz4 as V4
from geom import frustum, sphere, torus, Scene
from render import Camera, render

W_IMG, H_IMG = (int(v) for v in os.environ.get("CEPH_RES", "1920x1080").split("x"))
K = H_IMG / 1080.0
FPS = 30
T_A, T_B, T_C, T_D, T_E, T_END = 3.5, 6.0, 11.0, 13.0, 18.5, 21.5
H_HI, H_TRI = TC.H_HANDOVER, T.PLATE_H * 1e-3
COL = dict(blade=[0.16, 0.17, 0.19], toe=[0.95, 0.55, 0.15], link=[0.78, 0.80, 0.83], runner=[0.95, 0.80, 0.25], hub=[0.62, 0.64, 0.68],
           mast=[0.45, 0.47, 0.52], cage=[0.55, 0.57, 0.60], motor=[0.15, 0.20, 0.42], shaft=[0.80, 0.82, 0.85])


def mesh_of(man):
    me = man.to_mesh()
    return np.asarray(me.vert_properties)[:, :3] * 1e-3, np.asarray(me.tri_verts).astype(np.int64)


def build_parts():
    body, toe = T.blade_solids(); sleeve, lugs = T.runner_solids(0.0); core, cheeks = T.hub_solids(); mast, cage, motor = T.static_solids()
    link = T.link_solid(np.array([0.0, 0.0]), np.array([T.L_LINK, 0.0]))
    return {k: mesh_of(v) for k, v in dict(blade=body, toe=toe, runner=sleeve + lugs, hub=core + cheeks, mast=mast, cage=cage, motor=motor,
                                           link=link, shaft=T.shaft_solid()).items()}


PARTS = None
Q_HI = None
QD = None


def setup():
    global PARTS, Q_HI, QD
    PARTS = build_parts()
    hs = np.linspace(H_TRI, H_HI, 9)
    QD = (hs, np.array([TC.stand_pose(h)[0] for h in hs]))
    Q_HI = QD[1][-1]


def Rz(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def Ry(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def add(S, name, R, p, body_p, col=None, same=False):
    V, F = PARTS[name]
    Vw = (V @ R.T + p + [0, 0, T.Z_HINGE * 1e-3]) + body_p
    S.add((Vw, F, np.tile(COL[col or name], (len(F), 1))), same=same)


def trivet_mesh(S, body_p, s, psi, ring=False):
    beta, h = T.beta_of_drop(s)
    I, z0 = np.eye(3), np.zeros(3)
    for n in ("cage", "motor", "mast"):
        add(S, n, I, z0, body_p)
    Rp = Rz(psi)
    add(S, "shaft", Rp, z0, body_p); add(S, "hub", Rp, z0, body_p)
    add(S, "runner", Rp, np.array([0, 0, h * 1e-3]), body_p)
    A = np.array([T.R_RUN, h]); B = T.horn_pin(beta); th = -np.arctan2(B[1] - A[1], B[0] - A[0])
    for k in range(3):
        Rk = Rz(psi + k * 2 * np.pi / 3)
        Rb = Rk @ Ry(beta * T.DEG); pb = Rk @ np.array([T.R_H * 1e-3, 0, 0])
        add(S, "blade", Rb, pb, body_p, same=k > 0); add(S, "toe", Rb, pb, body_p, same=k > 0)
        add(S, "link", Rk @ Ry(th), Rk @ np.array([A[0] * 1e-3, 0, A[1] * 1e-3]), body_p, same=k > 0)
    if ring:
        S.add(torus(body_p + [0, 0, T.Z_HINGE * 1e-3], [0, 0, 1], T.R_TIP * 1e-3, 0.0018, [0.35, 0.37, 0.40], n=72, m=4))
    return beta, h


def body_mesh(S, p):
    S.add(frustum(p, p + [0, 0, 0.006], 0.125, 0.125, V4.GREY, n=48))
    V, F, Cc = sphere(np.zeros(3), 1.0, V4.WHITE, n=40, m=20)
    V[:, 2] = np.maximum(V[:, 2], 0.0)
    S.add((V * [0.125, 0.125, 0.150] + [0, 0, 0.006] + p, F, Cc))
    S.add(torus(p + [0, 0, 0.118], [0, 0, 1], 0.058, 0.006, V4.GREY))
    for i in range(8):
        a = np.radians(22.5 + 45 * i); d = np.array([np.cos(a), np.sin(a), 0])
        S.add(frustum(p + d * 0.100 + [0, 0, 0.039], p + d * 0.110 + [0, 0, 0.039], 0.031, 0.031, V4.DARK, n=20), same=i > 0)


def mj(u):
    u = np.clip(u, 0, 1); return u * u * u * (10 - 15 * u + 6 * u * u)


def unfurl(q0, q1, u):
    """Root-to-tip unfurl (take-off v7 style): each pitch joint starts 6 % after the one before."""
    q = q0.copy()
    for k in range(8):
        q[k] = q0[k] + (q1[k] - q0[k]) * mj((u - 0.06 * (k // 2)) / 0.82)
    return q


def state(t):
    """Everything a frame needs: body height, arm poses, claw fold/spin, rotor drop/azimuth, labels."""
    st = dict(t=t, spin=np.zeros(8), fold=np.full(8, np.radians(60)), fan=np.zeros(8), ring=False, rpm=0.0, turns=0.0)
    q_tri = np.array([np.interp(H_TRI, QD[0], QD[1][:, k]) for k in range(8)])
    if t < T_A:                                             # flight
        st.update(z=0.95 + 0.01 * np.sin(1.5 * t), q=[TC.TULIP] * 8, s=0.0, psi=t * 6.0 * 2 * np.pi * 0.31, ring=True, rpm=T.rpm_for(46.0),
                  phase="FLIGHT", sub="Belly rotor carries 46 N of the hover (est.); 8 claw-props carry 7.3 N each",
                  spin=np.full(8, t * 55.0), fold=np.zeros(8), fan=np.full(8, 7.3))
    elif t < T_B:                                           # landed on the arms, rotor coasts down, blades droop
        u = (t - T_A) / (T_B - T_A)
        rpm = 900 * (1 - mj(u)) ** 2
        s = T.THREAD_CLR * mj((u - 0.55) / 0.45)
        st.update(z=H_HI, q=[Q_HI] * 8, s=s, psi=2.2 * 2 * np.pi * (u - u * u / 2) * 2, rpm=rpm, phase="1  LANDED ON THE ARMS, ROTOR STOPS",
                  sub="Below ~270 rpm the blades droop 6 deg and the runner's thread meets the mast thread")
    elif t < T_C:                                           # reverse turns
        u = mj((t - T_B) / (T_C - T_B))
        s = T.THREAD_CLR + (T.TRAVEL - T.THREAD_CLR) * u
        st.update(z=H_HI, q=[Q_HI] * 8, s=s, psi=2.2 * 2 * np.pi - T.TURNS * 2 * np.pi * u, turns=T.TURNS * u,
                  phase="2  MOTOR TURNS BACKWARD 5.6 TURNS", sub="The runner screws itself down the fixed mast; links push the horns out; blades become legs")
    elif t < T_D:                                           # settle on the tripod
        u = mj((t - T_C) / (T_D - T_C - 0.4))
        z = H_HI + (H_TRI - H_HI) * u
        q = np.array([np.interp(z, QD[0], QD[1][:, k]) for k in range(8)])
        st.update(z=z, q=[q] * 8, s=T.TRAVEL, psi=2.2 * 2 * np.pi - T.TURNS * 2 * np.pi, turns=T.TURNS, phase="3  TOGGLE LOCKED, BODY SETTLES ON THE TRIPOD",
                  sub="Links lie flat, 1.2 mm over centre: leg loads cancel inside the runner, nothing is held by power")
    else:                                                   # arms free
        qs, fold = [], np.zeros(8)
        for i in range(8):
            order = {1: 0, 5: 0, 2: 1, 6: 1, 3: 2, 7: 2, 0: 3, 4: 3}[i]
            u = (t - T_D - 0.5 * order) / 2.6
            q = unfurl(q_tri, TC.TULIP, u)
            ramp = mj((t - T_E) / 1.0)
            ph = 2 * np.pi * 0.45 * (t - T_E) + i * np.pi / 4
            q = q + ramp * np.radians([0, 10 * np.sin(ph), 0, 14 * np.sin(ph - 0.8), 0, 14 * np.sin(ph - 1.6), 0, 10 * np.sin(ph - 2.4)])
            qs.append(q); fold[i] = np.radians(60) * (1 - mj(u * 1.5))
        st.update(z=H_TRI, q=qs, s=T.TRAVEL, psi=2.2 * 2 * np.pi - T.TURNS * 2 * np.pi, turns=T.TURNS, fold=fold,
                  phase="4  ALL 8 ARMS FREE", sub="Standing on the propeller: no thrust, no servo holding the body up")
    return st


def camera(t, z):
    def cam(az, dist, ez, tz):
        a = np.radians(az)
        return np.array([np.cos(a) * dist, np.sin(a) * dist, ez]), np.array([0, 0, tz])
    if t < T_A:
        e, g = cam(200 + 9 * t, 2.25, z - 0.38, z - 0.02)
    else:
        keys = [(T_A, cam(262, 1.70, 0.45, 0.26)), (T_B, cam(270, 1.00, 0.17, 0.18)), (T_C, cam(270, 0.92, 0.16, 0.17)),
                (T_D, cam(273, 1.25, 0.30, 0.20)), (T_E, cam(300, 2.15, 0.78, 0.36)), (T_END, cam(322, 2.15, 0.78, 0.36))]
        for (t0, a), (t1, b) in zip(keys[:-1], keys[1:]):
            if t <= t1:
                u = mj((t - t0) / (t1 - t0)); e = a[0] + (b[0] - a[0]) * u; g = a[1] + (b[1] - a[1]) * u
                break
    r = np.cross(g - e, [0, 0, 1.0]); r /= np.linalg.norm(r)           # slide the view so the robot sits right of the HUD panel
    off = r * 0.10 * np.linalg.norm(g - e)
    return Camera(e - off, g - off, fov_deg=40)


def scene(st):
    S = Scene(); p = np.array([0, 0, st["z"]])
    body_mesh(S, p)
    beta, h = trivet_mesh(S, p, st["s"], st["psi"], st["ring"])
    for i in range(8):
        V4.arm_mesh(S, i, p, np.eye(3), st["q"][i], np.zeros(8), st["spin"][i], st["fold"][i], st["fan"][i] > 1.0)
    return S, beta, h


F_T, F_B, F_M, F_S = (V4.font(int(34 * K), True), V4.font(int(26 * K), True), V4.font(int(22 * K)), V4.font(int(18 * K)))
NUM = None


def hud(img, st, beta, h):
    global NUM
    if NUM is None:
        L, _ = T.loads(); NUM = (L, T.robot_numbers())
    L, RN = NUM
    im = Image.fromarray(img); d = ImageDraw.Draw(im, "RGBA")
    k = lambda v: int(v * K)
    d.rectangle([0, 0, W_IMG, k(64)], fill=(20, 22, 26, 200))
    d.text((k(24), k(12)), "CEPHALO-1  |  Trivet rotor: a 22 in belly propeller whose three blades fold down into a tripod", font=F_B, fill=(240, 240, 240))
    d.rectangle([k(20), k(80), k(900), k(396)], fill=(255, 255, 255, 205), outline=(60, 60, 60, 255))
    y = k(92)
    d.text((k(36), y), st["phase"], font=F_B, fill=(20, 20, 20)); y += k(46)
    rows = [("Blade droop", f"{beta:4.1f} deg"), ("Runner below flight position", f"{T.H_F - h:4.1f} mm of {T.TRAVEL:.1f}"),
            ("Motor turns (backward)", f"{st['turns']:.1f} of {T.TURNS:.1f}"), ("Rotor speed", f"{st['rpm']:.0f} rpm"),
            ("Thrust, max (est.)", f"{L['flight']['T_max']:.0f} N at {RN['p_trivet_max']/1000:.1f} kW   (EDF: 42 N at {RN['p_edf_max']/1000:.1f} kW)"),
            ("Tripod", f"feet r {T.FOOT_R:.0f} mm, plate {T.PLATE_H:.0f} mm up"),
            ("Link load, static", f"{L['leg']['static, 3 legs']['link']:.0f} N each, cancels in the runner")]
    for a, b in rows:
        d.text((k(36), y), a, font=F_M, fill=(70, 70, 70)); d.text((k(400), y), b, font=F_M, fill=(15, 15, 15)); y += k(34)
    d.rectangle([k(20), H_IMG - k(100), W_IMG - k(20), H_IMG - k(52)], fill=(255, 255, 255, 205), outline=(60, 60, 60, 255))
    d.text((k(36), H_IMG - k(92)), st["sub"], font=F_M, fill=(150, 30, 20))
    d.rectangle([0, H_IMG - k(40), W_IMG, H_IMG], fill=(20, 22, 26, 190))
    d.text((k(24), H_IMG - k(32)), "Kinematic animation, not a dynamics simulation. Thrust and power are estimates scaled from T-Motor's P22x6.6 test data; "
           "masses from CAD volumes; loads from statics.", font=F_S, fill=(230, 230, 230))
    return np.asarray(im)


def frame(t):
    st = state(t)
    S, beta, h = scene(st)
    img = render(S.prims, camera(t, st["z"]), W_IMG, H_IMG, ss=2, fog=(4.0, 12.0))
    return hud(img, st, beta, h)


def check():
    """Arm tip / arm body against the floor and the blades over the timeline."""
    worst_floor, worst_blade = 1e9, 1e9
    for t in np.arange(T_A, T_END, 0.1):
        st = state(t); beta, _ = T.beta_of_drop(st["s"])
        for i in range(8):
            foot, _ = C.tip_point(i, st["q"][i], np.array([0, 0, st["z"]]))
            P, r, _ = C.arm_capsules(i, st["q"][i], np.array([0, 0, st["z"]]))
            worst_floor = min(worst_floor, foot[2], (P[:, 2] - r).min())
            E = TC.blade_envelope([beta]); Pb = P - [0, 0, st["z"]]
            dd = np.hypot(np.hypot(Pb[:, 0], Pb[:, 1])[:, None] - E[None, :, 0], Pb[:, 2][:, None] - E[None, :, 1]) - E[None, :, 2] - r[:, None]
            worst_blade = min(worst_blade, dd.min())
    print(f"timeline check: lowest arm point {worst_floor*1000:.1f} mm above the floor (feet rest at ~0); arm to blades >= {worst_blade*1000:.1f} mm")


if __name__ == "__main__":
    cmd = sys.argv[1]; setup()
    if cmd == "check":
        check()
    elif cmd == "still":
        import time; t0 = time.time()
        t = float(sys.argv[2]); Image.fromarray(frame(t)).save(f"trivet_still_{t:.1f}.png"); print("saved", t, f"{time.time()-t0:.1f} s")
    elif cmd == "chunk":
        ci, n = int(sys.argv[2]), int(sys.argv[3])
        idx = np.array_split(np.arange(int(T_END * FPS)), n)[ci]
        out = f"trivet_chunk_{ci:02d}.part.mp4"
        ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W_IMG}x{H_IMG}", "-r", str(FPS),
                               "-i", "-", "-c:v", "libx264", "-crf", "18", "-preset", "veryfast", "-pix_fmt", "yuv420p", out], stdin=subprocess.PIPE)
        for j in idx:
            ff.stdin.write(frame(j / FPS).tobytes())
        ff.stdin.close(); rc = ff.wait()
        if rc == 0:
            os.replace(out, f"trivet_chunk_{ci:02d}.mp4")
        print("chunk", ci, "rc", rc, len(idx), "frames")
    elif cmd == "join":
        n = int(sys.argv[2])
        with open("trivet_chunks.txt", "w") as f:
            for i in range(n):
                f.write(f"file 'trivet_chunk_{i:02d}.mp4'\n")
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", "trivet_chunks.txt", "-c", "copy",
                        "cephalo1_trivet_rotor.mp4"], check=True)
