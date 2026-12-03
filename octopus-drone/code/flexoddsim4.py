"""Odd flex modes flown in the full-robot MuJoCo model (flexsim4.Flex): PANCAKE through a letterbox slot, PINWHEEL and
the TWIST, QUAD STACK, FOUNTAIN, SIDECAR, TREE, PRINGLE with a 360 deg PIROUETTE, CLIFF, FLAP, JELLYFISH, and BLADE
edge-on through a slit.   python3 flexoddsim4.py  -> flexsim_odd.npz / .json     (python3 flexoddsim4.py check)"""
import os, sys, json
os.environ.setdefault("CEPH_PROP", "xl"); os.environ.setdefault("CEPH_PACKS", "2")      # before body4 is imported
import numpy as np
import cephalo4 as C
import body4 as B4
import states4 as ST
import flex4 as F
import flexodd4 as O
import flexsim4 as FS

P = O.register()
ROT = O.blade_rot()
# obstacles (world frame).  Letterbox: two beams along x at y = BOX_Y, the slot between them is BOX_H high.
BOX_Y, BOX_H, BOX_ZC = 1.30, 0.38, 1.00 + 0.032
# Slit: two wall panels; the robot flies along DIR (the blade's own plane) through a gap SLIT_W wide.
SLIT_W = float(np.ceil((O.thickness(P["BLADE"], ROT) + 0.14) * 20) / 20)
DIR = np.array([np.cos(ROT), np.sin(ROT)]); NRM = np.array([-np.sin(ROT), np.cos(ROT)])
P_SLIT0 = np.array([0.0, 2 * BOX_Y]); SLIT_C = P_SLIT0 + 1.30 * DIR
mj5 = FS.mj5


class FuncPlan:
    """Arm poses as a function of time: qfun(s) -> (8, 8) joint angles, s = time since the start."""

    def __init__(self, t0, T, qfun, end):
        self.t0, self.T, self.qfun, self.end, self.t1 = t0, T, qfun, end, t0 + T

    def q(self, t): return self.qfun(float(np.clip(t - self.t0, 0, self.T)))

    def end_specs(self): return list(self.end)


def env(s, T, ramp=1.0):
    return mj5(s / ramp) * (1 - mj5((s - (T - ramp)) / ramp))


def track_dyn(label, sub, T, zfun):
    """Dynamic mode on the height track from the tulip: zfun(s, i) -> hub height offset from the tulip."""
    def f(S, t):
        S.label, S.sub, S.note = label, sub, ""; S.mode = "TULIP"; S.lean_next = np.radians(F.LEAN_DEFAULT)
        S.set_plan(FuncPlan(t, T, lambda s: np.array([F.q_track(F.Z_TULIP + zfun(s, i)) for i in range(8)]), [F.Z_TULIP] * 8))
    return f


_TW = None


def twist_table():
    """Arm 0 poses for hub azimuth offsets -26 .. +26 deg at the tulip height (same branch throughout)."""
    global _TW
    if _TW is None:
        dz = np.radians(np.arange(0, 27, 2.0)); qs = {0.0: F.q_track(F.Z_TULIP)}
        for sg in (1, -1):
            q = qs[0.0]
            for d in dz[1:]:
                a = F.az_of(0, sg * d)
                q, e, ea, sc = O.hub_xyz(0, np.array([0.36 * np.cos(a), 0.36 * np.sin(a), F.Z_TULIP]), q0=q)
                assert e < 3e-3 and ea < 1.2
                qs[sg * d] = q
        ks = sorted(qs); _TW = (np.array(ks), np.array([qs[k] for k in ks]))
    return _TW


def twist(label, sub, T, amp_deg=24.0, period=3.0):
    def f(S, t):
        ks, Qs = twist_table()
        S.label, S.sub, S.note = label, sub, ""; S.mode = "TULIP"; S.lean_next = np.radians(F.LEAN_DEFAULT); S.g["lean_max"] = np.radians(15)
        def qf(s):
            d = np.radians(amp_deg) * env(s, T) * np.sin(2 * np.pi * s / period)
            return np.tile(np.array([np.interp(d, ks, Qs[:, k]) for k in range(8)]), (8, 1))
        S.set_plan(FuncPlan(t, T, qf, [F.Z_TULIP] * 8))
    return f


def spin(turn_deg, T):
    def f(S, t):
        y, vy, ay = S.yawplan.at(t); S.yawplan = B4.Quintic(t, T, y, y + np.radians(turn_deg), vy, ay)
        S.note = f"PIROUETTE: {turn_deg:.0f} deg turn in {T:.0f} s"
    return f


def fly_to(xy, T):
    def f(S, t):
        p, v, a = S.xyplan.at(t); S.xyplan = B4.Quintic(t, T, p, np.asarray(xy, float), v, a)
    return f


def breath(v):
    def f(S, t): S.breath = v
    return f


def script():
    s = []; t = 1.0
    go, lab = FS.go_mode, FS.set_label
    s.append((t, go("PANCAKE", 2.0))); t += 2.9
    s.append((t, lab("PANCAKE: through the letterbox", F.MODES["PANCAKE"]["text"], f"slot {BOX_H:.2f} m high (the usual flight pose is 0.46 m tall)")))
    s.append((t, fly_to([0, 2 * BOX_Y], 7.0))); t += 7.4
    s.append((t, go("PINWHEEL", 2.2, 0.0))); t += 3.6
    s.append((t, go("TULIP", 1.6, 0.0))); t += 2.1
    s.append((t, twist("TWIST", "all arms sweep left and right together, +-24 deg", 6.0))); t += 6.2
    for n, hold in (("QUAD STACK", 1.8), ("FOUNTAIN", 1.6), ("SIDECAR", 1.8), ("TREE", 1.8), ("PRINGLE", 0.6)):
        s.append((t, go(n, 2.2))); t += 2.7 + hold
    s.append((t, spin(360, 6.0))); t += 6.4
    s.append((t, go("CLIFF", 1.8))); t += 4.0
    s.append((t, go("TULIP", 1.6))); t += 2.1
    wing = lambda i: abs(np.sin(F.az_of(i) - ROT))
    s.append((t, track_dyn("FLAP", "two wings of four arms beat up and down", 7.0,
                           lambda sx, i: -0.13 * mj5(sx / 1.0) * (1 - mj5((sx - 6.0) / 1.0)) + 0.13 * env(sx, 7.0) * wing(i) * np.sin(2 * np.pi * sx / 3.0)))); t += 7.2
    s.append((t, track_dyn("JELLYFISH", "all rotors pulse up and down together", 7.0,
                           lambda sx, i: -0.12 * mj5(sx / 1.0) * (1 - mj5((sx - 6.0) / 1.0)) + 0.14 * env(sx, 7.0) * np.sin(2 * np.pi * sx / 3.0)))); t += 7.2
    s.append((t, breath(0.3))); s.append((t, go("BLADE", 2.6, 0.0))); t += 3.8
    s.append((t, lab("BLADE: sideways through the slit", F.MODES["BLADE"]["text"], f"slit {SLIT_W:.2f} m wide (the usual flight pose is 0.91 m wide)")))
    s.append((t, fly_to(P_SLIT0 + 2.6 * DIR, 8.0))); t += 8.6
    s.append((t, go("TULIP", 2.4, 0.0))); s.append((t + 2.4, breath(1.0))); t += 3.6
    return s, t


def obstacle_check(npz="flexsim_odd.npz"):
    """Clearance to the letterbox beams (vertical) and the slit walls (sideways) over every frame."""
    Z = np.load(npz, allow_pickle=True); box = (9.0, 0.0); slit = (9.0, 0.0)
    th = np.linspace(0, 2 * np.pi, 16, endpoint=False)
    body = np.vstack([[0, 0, 0.156]] + [[0.125 * np.cos(a), 0.125 * np.sin(a), z] for a in th for z in (0.0, 0.08)] + [[0.055 * np.cos(a), 0.055 * np.sin(a), -0.092] for a in th])
    for j in range(len(Z["t"])):
        p, R, q, c, _ = ST.state(Z["qpos"][j])
        near_box = abs(p[1] - BOX_Y) < 0.75; near_slit = abs((p[:2] - SLIT_C) @ DIR) < 0.75
        if not (near_box or near_slit): continue
        pts = [p + body @ R.T]; rad = [np.zeros(len(body))]
        for i in range(8):
            Pa, r, _ = ST.arm_pts(i, p, R, q[i], c[i]); pts.append(Pa); rad.append(r)
            h, u = F.hub_of(i, q[i] + c[i]); dp = p + F.disc_pts(h, u) @ R.T; pts.append(dp); rad.append(np.zeros(len(dp)))
        X = np.vstack(pts); r = np.concatenate(rad)
        if near_box:
            m = np.abs(X[:, 1] - BOX_Y) < 0.025 + r                       # beams are 50 mm square
            if m.any():
                d = min((X[m, 2] - r[m]).min() - (BOX_ZC - BOX_H / 2), (BOX_ZC + BOX_H / 2) - (X[m, 2] + r[m]).max())
                if d < box[0]: box = (float(d), float(Z["t"][j]))
        if near_slit:
            al = (X[:, :2] - SLIT_C) @ DIR; lat = (X[:, :2] - SLIT_C) @ NRM
            m = np.abs(al) < 0.02 + r                                    # walls are 40 mm thick
            if m.any():
                d = SLIT_W / 2 - (np.abs(lat[m]) + r[m]).max()
                if d < slit[0]: slit = (float(d), float(Z["t"][j]))
    return box, slit


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "check":
        b, sl = obstacle_check(); print(f"letterbox clearance {b[0] * 1000:.0f} mm (t {b[1]:.1f}) | slit clearance {sl[0] * 1000:.0f} mm (t {sl[1]:.1f}) | slit {SLIT_W} m")
        json.dump(dict(box=b, slit=sl, slit_w=SLIT_W, box_h=BOX_H), open("flexsim_odd_obst.json", "w"))
    else:
        sc, t_end = script()
        S = FS.Flex(1.0); S.hold_axis = True
        frames, stats = S.run(sc, t_end)
        for k, s in stats.items():
            if not isinstance(s, dict): continue
            print(f"{k:34s} {s['t0']:5.1f}-{s['t1']:5.1f} s | pos err mean {s['exy_sum'] / max(s['n'], 1) * 100:4.1f} max {s['exy'] * 100:4.1f} cm | alt {s['ez'] * 100:4.1f} cm | tilt {s['tilt']:4.1f} | yaw {s['yaw']:4.1f} | "
                  f"rotors {s['fan_min']:4.1f}..{s['fan_max']:4.1f} N sat {s['sat']} | servo {s['servo']:.2f} | slip {s['slip']:.1f} | {s['vmin']:.1f} V {s['imax']:.0f} A")
        FS.save(frames, stats, S, "odd")
