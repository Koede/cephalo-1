"""Revolver tool hand: timed motion sim of the tool-change cycle on the real CAD (toolhand_revolver_cad.py).  (2026-12-11)

What it does
  1. Builds a real-time timeline of the three axes with trapezoidal moves at the servos' real speeds:
       selector STS3032 turns the 5-chamber cylinder (station = chamber on the tool axis),
       feed STS3032 drives the GT2 belt carriage 90 mm (cartridge from its chamber into the barrel and back),
       spin ST3215-HS turns the barrel 1:1 (only with the cartridge fully in; stops at 0 or 180 deg so the ribs line up).
     Demo: parked -> chuck out, drill -> bit holder out, drive a screw -> magnet poker out, pull -> park.
  2. Loads along the timeline (overload monitor, project rule): torque each servo needs (load + reflected rotor inertia,
     friction, work torque or push) against what it can give at that speed, current, 10 s rms against rated torque,
     12 V pin current, finger push, lip pull, coupler twist.
  3. Sequencing rules checked at every 1 ms step (cylinder still while a tool is out, ribs aligned whenever a cartridge
     crosses between chamber and barrel, finger in the neck while spinning).
  4. Collision checks by coordinate ranges (project rule): every part is cut into 0.5 mm z slabs (exact CAD cross-sections);
     feed = pure z translation, so slabs are compared polygon to polygon at every 0.5 mm of stroke; turns (cylinder about
     its axis, barrel and spin gear about theirs) compare radial intervals of each slab first and only sample the angle where
     the intervals overlap.  Cross-check: exact solid overlaps (manifold booleans) at every 5th video frame.
  5. Writes the viewer data (toolhand_revolver_sim_site/) and toolhand_revolver_sim.json + toolhand_revolver_sim_loads.png.

python3 toolhand_revolver_sim.py            (about 2-3 min, most of it the slab checks)
python3 toolhand_revolver_sim.py --fast     (skips the slab sweep checks)
Frame: tool-hand frame of the CAD (z = 0 at the hand base bottom face, +z toward the tool).  mm, g, s, N, N m.
Values marked est. are estimates; servo figures are datasheet values as used across the project.
"""
import os, sys, json, math, base64, itertools, time
import numpy as np
import manifold3d as mf

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.dirname(HERE))
import toolhand_revolver_cad as C
import toolhand_revolver_checks as K

P = C.P
G = 9.81
FPS = 30
DT = 0.001

# ------------------------------------------------------------------ servos (datasheet, as used in toolhand_barrel_study.py / _checks.py)
SERVO = {
    "STS3032": dict(V=6.0, stall=0.44, rated=0.147, rpm=111.0, I_stall=1.2, I_idle=0.10,          # I_idle est.
                    J_rotor_refl=3.5e-4),   # est.: coreless rotor ~2e-8 kg m2 x (gear ratio ~130)^2, at the output shaft
    "ST3215-HS": dict(V=12.0, stall=1.96, rated=0.65, rpm=106.0, I_stall=2.4, I_idle=0.15,
                      J_rotor_refl=1.0e-3),  # est.: ~3e-8 kg m2 x (ratio ~180)^2
}
BUCK_EFF = 0.90                       # 12 V -> 6 V buck feeding the two STS3032 (est.)
PIN_LIMIT_A = 5.2                     # 12 V pogo pin, as assumed for coupler rev B.7
COUPLER_TWIST = 1.9                   # N m, coupler rev B design twist
SPEED_FRAC = 0.85                     # cruise at 85 % of no-load speed so torque is left at speed
MU = 0.20                             # printed-on-printed sliding friction (est.)
PUSH_N, PULL_N = 8.0, 15.0            # work push (drill / screw), magnet / hook pull

R_P = P["pulley_pd"] / 2              # 9.55 mm
FEED_RATIO = P["fg_z"][0] / P["fg_z"][1]   # servo gear z30 -> pulley gear z15: pulley turns 2x the servo
R_I = P["idler_pd"] / 2


# ------------------------------------------------------------------ inertia and masses from the CAD
def _mass_props():
    """Rotating inertias (kg m2) and moving mass (kg) from CAD volumes; tools at their bought masses spread over their modelled solid."""
    B = C.base()
    def J_about(m, dens, cx, cy, mass=None):
        me = m.to_mesh(); V = np.asarray(me.vert_properties)[:, :3]; F = np.asarray(me.tri_verts)
        import trimesh
        t = trimesh.Trimesh(V - [cx, cy, 0], F, process=False)
        vol = t.volume / 1e9                                                   # m3
        mm = mass if mass is not None else vol * dens * 1e3                   # kg (dens in g/cm3)
        Izz = t.moment_inertia_frame(np.eye(4))[2, 2] / max(t.volume, 1e-9) * mm * 1e-6   # about the z axis through (cx, cy); mm2 -> m2
        return mm, Izz
    out = {}
    cyl_m, cyl_J = J_about(B["cyl"], 1.20, C.CX, 0.0)
    carts = []
    for k in range(P["n"]):
        mc, _ = J_about(B["carts"][k], 1.20, 0, 0)
        mt = C.TOOLS[k][1] / 1000.0
        m_k = mc + mt + (0.0006 if k == 4 else 0.0)
        carts.append(m_k)
    J_carts = sum(m * (C.E / 1000.0) ** 2 for m in carts)                       # point masses at the chamber radius (own spin inertia ~1e-6, ignored)
    out["cyl_mass"] = cyl_m; out["J_cyl_load"] = cyl_J + J_carts; out["cart_mass"] = carts
    sp_m, sp_J = J_about(B["sp"], 1.20, 0, 0)
    sg_m, sg_J = J_about(B["spin_gear"], 1.20, C.SPIN_C[0], C.SPIN_C[1])
    out["J_spin_load"] = sp_J + sg_J                                           # 1:1, both at the barrel speed
    out["J_cart_spin"] = [m * (0.006) ** 2 / 2 for m in carts]                # cartridge + tool as a 6 mm solid cylinder (est.)
    car_m, _ = J_about(B["car"], 1.20, 0, 0)
    out["carriage_mass"] = car_m
    out["belt_pulley_mass"] = 0.0026 + 0.003                                   # belt + idler/pulley rim share (est.)
    return out


MP = None


def mp():
    global MP
    if MP is None:
        MP = _mass_props()
    return MP


# ------------------------------------------------------------------ motion profiles
def trapezoid(d, vmax, amax):
    """Signed distance d, top speed vmax > 0, acceleration amax > 0.  Returns (T, f(t) -> (pos, vel, acc))."""
    D = abs(d); sg = 1.0 if d >= 0 else -1.0
    if D < 1e-12:
        return 0.0, lambda t: (0.0, 0.0, 0.0)
    ta = vmax / amax
    if amax * ta * ta >= D:                                                    # triangle
        ta = math.sqrt(D / amax); vp = amax * ta; tc = 0.0
    else:
        vp = vmax; tc = (D - amax * ta * ta) / vmax
    T = 2 * ta + tc
    def f(t):
        t = min(max(t, 0.0), T)
        if t < ta:
            return sg * 0.5 * amax * t * t, sg * amax * t, sg * amax
        if t < ta + tc:
            return sg * (0.5 * amax * ta * ta + vp * (t - ta)), sg * vp, 0.0
        u = T - t
        return sg * (D - 0.5 * amax * u * u), sg * amax * u, -sg * amax
    return T, f


class OverloadError(RuntimeError):
    pass


def profile(d, vmax, accel_fn, a_brake, dt=1e-4):
    """Time-optimal point-to-point move of signed distance d.  Accelerates at accel_fn(|v|) (the motor's torque-speed line,
    minus the static load) up to vmax, brakes at a_brake (a servo can brake above its motoring line).
    Returns (T, f(t) -> (pos, vel, acc))."""
    D = abs(d); sg = 1.0 if d >= 0 else -1.0
    if D < 1e-12:
        return 0.0, lambda t: (0.0, 0.0, 0.0)
    x = v = 0.0; X = [0.0]; V = [0.0]; A = []
    while x < D - 1e-9:
        rem = D - x
        if v * v / (2 * a_brake) >= rem - v * dt * 0.5:                        # brake now
            a = -min(v * v / (2 * max(rem, 1e-9)), 1.5 * a_brake)
        else:
            a = max(0.0, min(accel_fn(v), (vmax - v) / dt))
        v2 = max(v + a * dt, 0.0)
        x += 0.5 * (v + v2) * dt; v = v2
        if v <= 1e-9 and a <= 0:
            if D - x < 1e-3:                                                   # stopped short by rounding: creep the last micrometre
                x = D
            else:
                raise OverloadError("axis cannot move: static load at or above the usable torque")
        X.append(min(x, D)); V.append(v); A.append(a)
        if len(X) > 2e6:
            raise RuntimeError("profile did not converge")
    A.append(0.0)
    X = np.array(X); V = np.array(V); A = np.array(A); V[-1] = 0.0
    T = (len(X) - 1) * dt; tt = np.arange(len(X)) * dt
    def f(t):
        if t >= T:
            return sg * D, 0.0, 0.0
        i = min(int(t / dt), len(X) - 1)
        return sg * float(np.interp(t, tt, X)), sg * float(V[i]), sg * float(A[i])
    return T, f


MOTOR_USE = 0.80        # accelerate with up to 80 % of the torque the motor can give at that speed
BRAKE_USE = 0.60        # brake with up to 60 % of stall torque


def limits():
    """Per-axis top speed, inertia and static load; the acceleration comes from the torque-speed line at run time."""
    M = mp(); S3, SH = SERVO["STS3032"], SERVO["ST3215-HS"]
    r_s = FEED_RATIO * R_P / 1000.0
    m_eff = (max(M["cart_mass"]) + M["carriage_mass"] + M["belt_pulley_mass"]) + S3["J_rotor_refl"] / r_s ** 2
    return dict(sel=SPEED_FRAC * S3["rpm"] * 6.0, feed=SPEED_FRAC * S3["rpm"] / 60.0 * 2 * math.pi * r_s * 1000.0,
                spin=SPEED_FRAC * SH["rpm"] * 6.0, m_eff_feed=m_eff, r_s=r_s,
                J_sel=M["J_cyl_load"] + S3["J_rotor_refl"], J_spin=M["J_spin_load"] + SH["J_rotor_refl"] + max(M["J_cart_spin"]))


def axis_fns(L, axis, static_tq):
    """accel_fn(v) and a_brake for an axis, in deg/s2 (turns) or mm/s2 (feed).  static_tq: N m at the servo shaft (load torque)."""
    S3, SH = SERVO["STS3032"], SERVO["ST3215-HS"]
    if axis == "cyl":
        sv, J, k = S3, L["J_sel"], 1.0                                       # k: unit of v per rad/s of the servo shaft
        conv = math.degrees(1.0)
    elif axis == "spin":
        sv, J, conv = SH, L["J_spin"], math.degrees(1.0)
    else:
        sv = S3; J = L["m_eff_feed"] * L["r_s"] ** 2; conv = L["r_s"] * 1000.0  # mm per rad of the feed servo
    w0 = sv["rpm"] * 2 * math.pi / 60.0
    def accel(v):
        w = v / conv
        tq = MOTOR_USE * sv["stall"] * max(0.0, 1.0 - w / w0) - static_tq
        return max(tq, 0.0) / J * conv
    a_brake = (BRAKE_USE * sv["stall"]) / J * conv
    return accel, a_brake


# ------------------------------------------------------------------ timeline
TOOL_SHORT = ["bit holder (Wera 893/4/1 K)", "square drive (Wera 870/1) + socket", "mini keyless chuck + 2 mm drill",
              "magnet poker / hook", "spare insert bit"]


def station_angle(k):
    """Cylinder turn (deg) that puts chamber k on the tool axis, inside the selector's +-144 deg."""
    a = (-72.0 * k) % 360.0
    return a - 360.0 if a > 180.0 else a


class Timeline:
    def __init__(self):
        self.segs = []   # dict(t0, T, axis, f, x0, label, work)
        self.t = 0.0
        self.x = dict(cyl=0.0, s=0.0, spin=0.0)
        self.sel = -1                                                          # chamber whose cartridge is on the feed (-1 none)
        self.marks = []

    def mark(self, name):
        self.marks.append([name, round(self.t, 3)])
        self.L = limits()

    def add(self, axis, target, label, rpm=None, work=None):
        w = work or {}
        key = {"cyl": "sel", "s": "feed", "spin": "spin"}[axis]
        v = self.L[key]
        M = mp(); S3 = SERVO["STS3032"]
        if axis == "s":
            m = (M["cart_mass"][self.sel] if self.sel >= 0 else 0.0) + M["carriage_mass"]
            static = (m * G + MU * 0.5) * self.L["r_s"]                         # tool up (worst) + slide friction
        elif axis == "cyl":
            static = 0.005
        else:
            static = w.get("torque", 0.0) + 0.01 + MU * w.get("push", 0.0) * 0.006
            sv = SERVO["ST3215-HS"]                                            # loaded speed on the torque-speed line, 5 % under it
            v = min(v, 0.95 * sv["rpm"] * 6.0 * (1.0 - static / (MOTOR_USE * sv["stall"])))
        if rpm is not None:
            v = min(v, rpm * 6.0)
        sv = SERVO["ST3215-HS"] if axis == "spin" else SERVO["STS3032"]
        if static >= MOTOR_USE * sv["stall"] or v <= 0:
            raise OverloadError(f"{label}: static load {static:.3f} N m at the servo is over {MOTOR_USE} x stall ({MOTOR_USE * sv['stall']:.3f} N m)")
        accel, a_brake = axis_fns(self.L, axis, static)
        d = target - self.x[axis]
        T, f = profile(d, v, accel, a_brake)
        self.segs.append(dict(t0=self.t, T=T, axis=axis, f=f, x0=self.x[axis], label=label, work=w, sel=self.sel, vmax=v))
        self.t += T; self.x[axis] = target
        return T

    def hold(self, dur, label, work=None):
        self.segs.append(dict(t0=self.t, T=dur, axis=None, f=None, x0=None, label=label, work=work or {}, sel=self.sel))
        self.t += dur

    def pause(self, dur=0.04):                                                 # bus latency + servo settle between moves (est.)
        self.hold(dur, "settle")

    def change_to(self, k, name):
        t0 = self.t
        if self.x["s"] > 0:
            self.add("s", 0.0, f"retract: finger pulls the cartridge back into its chamber"); self.pause()
        self.sel = -1
        tgt = station_angle(k)
        if abs(tgt - self.x["cyl"]) > 1e-9:
            self.add("cyl", tgt, f"select: selector turns the cylinder, chamber {k + 1} to the tool axis"); self.pause()
        self.sel = k
        self.add("s", float(C.STROKE), f"feed: belt carriage pushes the {name} 90 mm into the barrel"); self.pause()
        return self.t - t0

    def spin(self, turns_half, rpm, label, work):
        """Spin a whole number of half turns so the barrel stops with the ribs aligned (0 or 180 deg)."""
        tgt = self.x["spin"] + 180.0 * turns_half
        return self.add("spin", tgt, label, rpm=rpm, work=work)

    def state(self, t):
        """Axis positions, velocities, accelerations, the active segment."""
        x = dict(self.x0)
        v = dict(cyl=0.0, s=0.0, spin=0.0); a = dict(cyl=0.0, s=0.0, spin=0.0)
        seg = self.segs[-1]
        for sg in self.segs:
            if sg["axis"] is not None:
                if t >= sg["t0"] + sg["T"]:
                    x[sg["axis"]] = sg["x0"] + sg["f"](sg["T"])[0]
                elif t >= sg["t0"]:
                    p, vv, aa = sg["f"](t - sg["t0"])
                    x[sg["axis"]] = sg["x0"] + p; v[sg["axis"]] = vv; a[sg["axis"]] = aa
            if sg["t0"] <= t < sg["t0"] + sg["T"]:
                seg = sg
        return x, v, a, seg


def demo():
    tl = Timeline(); tl.x0 = dict(tl.x)
    tl.mark("parked"); tl.hold(0.6, "parked: five tools stored in the cylinder, barrel empty")
    ch = {}
    tl.mark("select + feed the chuck"); ch["park -> chuck"] = tl.change_to(2, "chuck")
    tl.mark("drill")
    tl.spin(5, 100.0, "drill: 2 mm hole at 0.15 N m (barrel ~90 rpm), finger holds the 8 N push", dict(torque=0.15, push=PUSH_N))
    tl.pause(0.1)
    tl.mark("swap to the bit holder"); ch["chuck -> bit holder"] = tl.change_to(0, "bit holder")
    tl.mark("drive a screw")
    tl.spin(4, 60.0, "drive a screw: 60 rpm at 0.3 N m, 8 N push", dict(torque=0.30, push=PUSH_N))
    tl.mark("seat it"); tl.spin(1, 40.0, "seat the screw: 1.0 N m (arm's sustained limit)", dict(torque=1.00, push=PUSH_N))
    tl.pause(0.1)
    tl.mark("swap to the magnet"); ch["bit holder -> magnet"] = tl.change_to(3, "magnet poker")
    tl.mark("15 N pull")
    tl.hold(0.9, "magnet / hook: 15 N pull taken by the barrel lip, not the feed", dict(pull=PULL_N))
    t0 = tl.t; tl.mark("retract + park")
    tl.add("s", 0.0, "retract: finger pulls the cartridge back into its chamber"); tl.pause(); tl.sel = -1
    tl.add("cyl", 0.0, "park: cylinder back to chamber 1"); tl.pause()
    ch["magnet -> parked"] = tl.t - t0
    tl.hold(0.6, "parked")
    return tl, ch


# ------------------------------------------------------------------ loads along the timeline
def loads(tl, ts):
    M = mp(); L = tl.L; S3, SH = SERVO["STS3032"], SERVO["ST3215-HS"]
    r_s = FEED_RATIO * R_P / 1000.0                                            # m of belt per rad of feed servo
    rows = []
    cart_rot_state = {}
    for t in ts:
        x, v, a, seg = tl.state(t)
        w = seg["work"]; sel = seg["sel"]
        # selector: cylinder + stored cartridges + reflected rotor, bearing/rail friction (est. 0.005 N m)
        al = math.radians(a["cyl"]); om = math.radians(v["cyl"])
        tq_sel = tl.L["J_sel"] * al + (0.005 * np.sign(om) if abs(om) > 1e-6 else 0.0)
        # feed: moving mass, gravity (tool up, worst), slide friction; work push goes through the finger
        m_cart = M["cart_mass"][sel] if sel >= 0 else 0.0
        m_eff = m_cart + M["carriage_mass"] + M["belt_pulley_mass"] + S3["J_rotor_refl"] / r_s ** 2
        acc = a["s"] / 1000.0; vel = v["s"] / 1000.0
        F = m_eff * acc + (m_cart + M["carriage_mass"]) * G + (MU * 0.5 * np.sign(vel) if abs(vel) > 1e-6 else 0.0) + w.get("push", 0.0)
        tq_feed = F * r_s
        F_belt = (m_cart + M["carriage_mass"] + M["belt_pulley_mass"]) * acc + (m_cart + M["carriage_mass"]) * G + (MU * 0.5 * np.sign(vel) if abs(vel) > 1e-6 else 0.0) + w.get("push", 0.0)   # the rotor's inertia stays inside the servo
        F_finger = m_cart * (acc + G) + (MU * 0.3 * np.sign(vel) if abs(vel) > 1e-6 else 0.0) + w.get("push", 0.0)   # what the finger itself carries
        # spin: barrel + spin gear + cartridge + reflected rotor; work torque; finger friction on the turning cartridge
        al = math.radians(a["spin"]); om = math.radians(v["spin"])
        J = M["J_spin_load"] + SH["J_rotor_refl"] + (M["J_cart_spin"][sel] if sel >= 0 else 0.0)
        tq_work = w.get("torque", 0.0) if abs(om) > 1e-6 else 0.0
        tq_fric = (0.01 + MU * w.get("push", 0.0) * 0.006) * np.sign(om) if abs(om) > 1e-6 else 0.0
        tq_spin = J * al + tq_work + tq_fric
        tq_twist = (M["J_spin_load"] + (M["J_cart_spin"][sel] if sel >= 0 else 0.0)) * al + tq_work + tq_fric   # reaction on the coupler; reflected rotor excluded (est.)
        def avail(sv, omega_rad):
            w0 = sv["rpm"] * 2 * math.pi / 60.0
            return sv["stall"] * max(0.0, 1.0 - abs(omega_rad) / w0)
        rows.append(dict(t=t, cyl=x["cyl"], s=x["s"], spin=x["spin"], w_cyl=v["cyl"], v_s=v["s"], w_spin=v["spin"],
                         tq_sel=tq_sel, tq_feed=tq_feed, tq_spin=tq_spin, F_feed=F, F_belt=F_belt, F_finger=F_finger, tq_twist=tq_twist,
                         av_sel=avail(S3, math.radians(v["cyl"])), av_feed=avail(S3, vel / r_s), av_spin=avail(SH, math.radians(v["spin"])),
                         pull=w.get("pull", 0.0), push=w.get("push", 0.0), label=seg["label"], sel=sel))
    for r in rows:
        r["I_sel"] = S3["I_idle"] + (S3["I_stall"] - S3["I_idle"]) * min(1.0, abs(r["tq_sel"]) / S3["stall"])
        r["I_feed"] = S3["I_idle"] + (S3["I_stall"] - S3["I_idle"]) * min(1.0, abs(r["tq_feed"]) / S3["stall"])
        r["I_spin"] = SH["I_idle"] + (SH["I_stall"] - SH["I_idle"]) * min(1.0, abs(r["tq_spin"]) / SH["stall"])
        r["I_pin"] = r["I_spin"] + (r["I_sel"] + r["I_feed"]) * S3["V"] / 12.0 / BUCK_EFF + 0.02
    return rows


def rms_window(ts, y, win=10.0):
    """Trailing rms over win seconds; the demo is shorter than 10 s, so it is repeated back to back (duty as a continuous loop)."""
    y = np.asarray(y); T = ts[-1] - ts[0] + (ts[1] - ts[0])
    reps = int(math.ceil(win / T)) + 1
    Y = np.tile(y, reps); n = int(round(win / (ts[1] - ts[0])))
    c = np.cumsum(np.concatenate([[0.0], Y ** 2]))
    r = np.sqrt((c[n:] - c[:-n]) / n)
    return float(r.max())


# ------------------------------------------------------------------ sequencing rules
def rule_checks(tl, ts):
    bad = []
    z_enter = C.STROKE - P["cart_L"] - 0.5                                     # past this the cartridge front is in the barrel
    for t in ts:
        x, v, a, seg = tl.state(t)
        if abs(x["cyl"]) > 144.0 + 1e-6:
            bad.append((round(t, 3), "cylinder beyond the selector's +-144 deg"))
        if x["s"] > 1e-6 and (seg["sel"] < 0 or abs(x["cyl"] - station_angle(seg["sel"])) > 1e-6 or abs(v["cyl"]) > 1e-9):
            bad.append((round(t, 3), "the chamber of the cartridge that is out is not on the tool axis, or the cylinder turns"))
        if 1e-6 < x["s"] < C.STROKE - 1e-6 and (abs(((x["spin"] + 90.0) % 180.0) - 90.0) > 1e-6):
            bad.append((round(t, 3), "barrel ribs not aligned while a cartridge is between chamber and barrel"))
        if abs(v["spin"]) > 1e-9 and 1e-6 < x["s"] < C.STROKE - 1e-6:
            bad.append((round(t, 3), "barrel turning while the cartridge is part way"))
        if abs(v["spin"]) > 1e-9 and x["s"] > z_enter and abs(v["s"]) > 1e-9:
            bad.append((round(t, 3), "spin and feed at once"))
        if seg["work"] and x["s"] < C.STROKE - 1e-6:
            bad.append((round(t, 3), "work load with the tool not fully out"))
    return bad


# ------------------------------------------------------------------ poses (4x4) for every part
def Rz(deg, c=(0.0, 0.0)):
    a = math.radians(deg); ca, sa = math.cos(a), math.sin(a)
    M = np.eye(4); M[:2, :2] = [[ca, -sa], [sa, ca]]
    M[:2, 3] = np.array(c) - M[:2, :2] @ np.array(c)
    return M


def Ry(rad, c=(0.0, 0.0)):
    """Rotation about +y through (x, z) = c."""
    ca, sa = math.cos(rad), math.sin(rad)
    M = np.eye(4); M[0, 0] = ca; M[0, 2] = sa; M[2, 0] = -sa; M[2, 2] = ca
    cx, cz = c; M[0, 3] = cx - (ca * cx + sa * cz); M[2, 3] = cz - (-sa * cx + ca * cz)
    return M


def Tz(z):
    M = np.eye(4); M[2, 3] = z
    return M


def T3(x, y, z):
    M = np.eye(4); M[:3, 3] = [x, y, z]
    return M


class Poser:
    """Poses of every moving part.  turns[k] = how far cartridge k has turned with the barrel so far (deg); it keeps that turn
    when it goes back into its chamber (the barrel always stops at a multiple of 180 deg, so the grooves still meet the ribs)."""
    def poses(self, x, sel, turns=None):
        turns = turns or [0.0] * P["n"]
        cyl_turn = x["cyl"]; s = x["s"]; spin = x["spin"]
        out = {}
        out["cylinder"] = Rz(cyl_turn, (C.CX, 0.0))
        out["carriage"] = Tz(C.finger_z(s))
        out["spindle"] = Rz(spin)
        out["spin_gear"] = Rz(-spin, C.SPIN_C)
        pa = s / R_P                                                            # pulley turn (rad); inner belt run moves +z with the carriage
        out["hw_pulley"] = Ry(pa, (C.pulley_x(), P["pulley_z"]))
        out["feed_gear_small"] = out["hw_pulley"]
        fx, fz = C.feed_servo_c()
        out["feed_gear_big"] = Ry(-pa / FEED_RATIO, (fx, fz))
        out["hw_idler"] = Ry(s / R_I, (C.idler_x(), P["idler_z"]))
        for k in range(P["n"]):
            if k == sel and s > 1e-9:
                M = T3(0, 0, P["z_cyl0"] + s) @ Rz(turns[k])
            else:
                th = 72.0 * k + cyl_turn
                t = math.radians(th)
                M = T3(C.CX + C.E * math.cos(t), C.E * math.sin(t), P["z_cyl0"]) @ Rz(th + turns[k])
            out["cart%d" % k] = M
        return out


def cart_turns(tl, t):
    """Turn of each cartridge up to time t: the sum of the barrel moves made while it was in the barrel."""
    out = [0.0] * P["n"]
    for sg in tl.segs:
        if sg["axis"] == "spin" and sg["sel"] >= 0 and t >= sg["t0"]:
            out[sg["sel"]] += sg["f"](min(t - sg["t0"], sg["T"]))[0]
    return out


def ref_parts():
    """name -> (manifold in its reference pose, colour, group, metal).  Reference = CAD pose at cyl 0, s 0, spin 0;
    cartridges in their local frame (rear face at z 0, on the axis)."""
    B = C.base(); out = {}
    COLS = dict(frame="#3a3d44", servo="#1d3f8f", steel="#a9aeb6", carbon="#202226", belt="#151515", gear="#d5d7dc", cyl="#9aa6b4",
                barrel="#3d86d6", feed="#2f9a63", cart="#55595f", tool="#e39a2c", coupler="#8b9097")
    for n, (m, mat, kind) in B["fixed"].items():
        if n.startswith(("hw_selector", "hw_spin_servo", "hw_feed_servo")): c, g, me = COLS["servo"], "servos", False
        elif n == "hw_belt": c, g, me = COLS["belt"], "feed", False
        elif n in ("hw_pulley", "hw_idler", "feed_gear_small", "feed_gear_big"): c, g, me = COLS["gear"], "feed", n.startswith("hw")
        elif n == "rail": c, g, me = COLS["feed"], "frame", False
        elif n.startswith("hw_post") or n == "hw_rod_1": c, g, me = COLS["carbon"], "frame", False
        elif n.startswith(("hw_rod", "hw_shaft", "hw_brg")): c, g, me = COLS["steel"], "frame", True
        elif n == "hw_regulator": c, g, me = "#2c6e3a", "frame", False
        elif n in ("housing", "housing_top", "cap", "bulkhead"): c, g, me = COLS["frame"], "housing", False
        else: c, g, me = COLS["frame"], "frame", False
        out[n] = (m, c, g, me)
    out["cylinder"] = (B["cyl"], COLS["cyl"], "cylinder", False)
    out["carriage"] = (B["car"], COLS["feed"], "feed", False)
    out["spindle"] = (B["sp"], COLS["barrel"], "barrel", False)
    out["spin_gear"] = (B["spin_gear"], COLS["gear"], "barrel", False)
    for k in range(P["n"]):
        out["cart%d" % k] = (B["carts"][k], COLS["cart"], "tools", False)
        out["tool%d" % k] = (tool_detail(k), COLS["tool"], "tools", True)
    return out


def tool_detail(k):
    """The CAD's tool cylinder with a recognisable tip (cosmetic only; length and radius as the CAD)."""
    name, m, Lt, r = C.TOOLS[k]
    z0, z1 = P["cart_L"], P["cart_L"] + Lt
    base = C.hexprism(6.35, P["cart_L"] - P["hex_depth"], P["cart_L"])
    if k == 0:   # bit holder sleeve + Phillips bit
        b = C.cyl(r, z0, z1 - 18) + C.hexprism(6.35, z1 - 18, z1 - 6) + mf.Manifold.cylinder(6, 3.2, 0.4, 24).translate([0, 0, z1 - 6])
    elif k == 1:  # square drive + socket
        b = C.cyl(4.0, z0, z0 + 14) + C.cyl(r, z0 + 14, z1)
        b -= C.hexprism(8.0, z1 - 8, z1 + 1)
    elif k == 2:  # keyless chuck + drill
        b = C.cyl(r, z0, z0 + 30) + mf.Manifold.cylinder(8, r, 2.5, 36).translate([0, 0, z0 + 30]) + C.cyl(1.0, z0 + 38, z1, n=16)
    elif k == 3:  # magnet poker with hook
        b = C.cyl(r, z0, z0 + 6) + C.cyl(2.0, z0 + 6, z1 - 3, n=20) + C.cyl(3.5, z1 - 3, z1, n=24)
    else:         # spare bit
        b = C.hexprism(6.35, z0, z1 - 6) + mf.Manifold.cylinder(6, 3.2, 0.5, 6).translate([0, 0, z1 - 6])
    return base + b


def coupler_ref():
    try:
        import toolhand_revolver_coupler_fit as F
        import handmount_b as HB
        d = C.DELTA
        return {"coupler hand base": (F.to_hand(HB.hand_base(), d), "#8b9097", "coupler", False),
                "coupler collar": (F.to_hand(HB.collar(0.0), d), "#6f757d", "coupler", False)}
    except Exception as e:  # coupler not needed for the checks
        print("coupler parts skipped:", e)
        return {}


def pose_of(name, PZ):
    if name.startswith("tool"):
        return PZ["cart" + name[4:]]
    return PZ.get(name, np.eye(4))


# ------------------------------------------------------------------ collision check by coordinate ranges (z slabs)
DZ = 0.5


def _poly(cs):
    from shapely.geometry import Polygon
    g = None
    for ring in cs.to_polygons():
        if len(ring) < 3:
            continue
        p = Polygon(ring).buffer(0)
        g = p if g is None else g.symmetric_difference(p)
    return g


_GID = {}


def gid(g):
    """Same id for identical cross-sections (rounded to 1 um), so repeated slab pairs are measured once."""
    import shapely
    k = shapely.to_wkb(shapely.set_precision(g, 0.001), hex=True)
    return _GID.setdefault(k, len(_GID))


_DCACHE = {}


def gdist(g, ig, f, i_f):
    key = (ig, i_f)
    if key not in _DCACHE:
        d = g.distance(f)
        a = g.intersection(f).area if d <= 1e-9 else 0.0
        _DCACHE[key] = (d, a)
    return _DCACHE[key]


def slabs(m, z0=None, z1=None):
    """z -> shapely geometry of the exact cross-section at slab centres (k + 0.5) * DZ."""
    bb = m.bounding_box(); lo = z0 if z0 is not None else bb[2]; hi = z1 if z1 is not None else bb[5]
    out = {}
    k0, k1 = int(math.floor(lo / DZ)), int(math.ceil(hi / DZ))
    for k in range(k0, k1):
        z = (k + 0.5) * DZ
        g = _poly(m.slice(z))
        if g is not None and not g.is_empty:
            out[k] = g
    return out


def radial_interval(g, c):
    from shapely.geometry import Point
    pc = Point(c)
    rmin = 0.0 if g.contains(pc) else g.distance(pc)
    rmax = g.hausdorff_distance(pc)
    return rmin, rmax


def check_translate(moving, fixed, dz_list, allowed=()):
    """moving: name -> manifold (reference); fixed: name -> manifold.  Pure +z translation by each dz (multiples of DZ).
    Returns min gap per (moving, fixed) pair over all dz and the list of overlaps (area > 0.01 mm2)."""
    from shapely.strtree import STRtree
    FS = {n: slabs(m) for n, m in fixed.items()}
    MS = {n: slabs(m) for n, m in moving.items()}
    by_k = {}
    for n, d in FS.items():
        for k, g in d.items():
            by_k.setdefault(k, []).append((n, g, gid(g), g.bounds))
    MSI = {n: {k: (g, gid(g), g.bounds) for k, g in d.items()} for n, d in MS.items()}
    gaps = {}; hits = []
    for dz in dz_list:
        sh = int(round(dz / DZ))
        for mn, d in MSI.items():
            for k, (g, ig, bx) in d.items():
                kk = k + sh
                for fn, fg, i_f, fb in by_k.get(kk, []):
                    if (mn, fn) in allowed:
                        continue
                    if bx[0] - 6 > fb[2] or fb[0] - 6 > bx[2] or bx[1] - 6 > fb[3] or fb[1] - 6 > bx[3]:
                        continue                                              # more than 6 mm apart in x or y: not a near pair
                    dist, a = gdist(g, ig, fg, i_f)                           # pure z move: the section itself is unchanged
                    key = (mn, fn)
                    if dist < gaps.get(key, (1e9,))[0]:
                        gaps[key] = (dist, dz, kk * DZ + DZ / 2)
                    if a > 0.01:
                        hits.append((mn, fn, round(dz, 2), round(kk * DZ + DZ / 2, 2), round(a, 3)))
    return gaps, hits


def check_rotate(moving, fixed, centre, angles, allowed=()):
    """moving parts turn about the z axis through centre (x, y) by each angle in `angles` (deg).  Radial interval first,
    angle sampling only where the intervals overlap."""
    from shapely import affinity
    FS = {n: slabs(m) for n, m in fixed.items()}
    MS = {n: slabs(m) for n, m in moving.items()}
    gaps = {}; hits = []
    for mn, d in MS.items():
        for k, g in d.items():
            r0, r1 = radial_interval(g, centre)
            for fn, fd in FS.items():
                if (mn, fn) in allowed or k not in fd:
                    continue
                fg = fd[k]; f0, f1 = radial_interval(fg, centre)
                key = (mn, fn)
                if f0 > r1 or r0 > f1:                                        # radial ranges apart: clear at every angle
                    gap = f0 - r1 if f0 > r1 else r0 - f1
                    if gap < gaps.get(key, (1e9,))[0]:
                        gaps[key] = (gap, "any angle", k * DZ + DZ / 2)
                    continue
                for an in angles:                                             # ranges overlap: sample the turn
                    gm = affinity.rotate(g, an, origin=centre)
                    dist = gm.distance(fg)
                    if dist < gaps.get(key, (1e9,))[0]:
                        gaps[key] = (dist, an, k * DZ + DZ / 2)
                    if dist <= 1e-9:
                        a = gm.intersection(fg).area
                        if a > 0.01:
                            hits.append((mn, fn, an, round(k * DZ + DZ / 2, 2), round(a, 3)))
    return gaps, hits


def slab_checks():
    """The three motions of the cycle, each against everything that stays still during it."""
    B = C.base(); fx = {n: m for n, (m, mat, kind) in B["fixed"].items()}
    allowed_pairs = set()
    for p in set(K.ALLOWED) | {frozenset(("hw_brg_barrel_rear", "spindle")), frozenset(("hw_brg_barrel_front", "spindle"))}:   # bearing inner rings turn with the spindle
        a, b = tuple(p); allowed_pairs.add((a, b)); allowed_pairs.add((b, a))
    res = {}
    full = lambda k, crot=0.0: (B["carts"][k] + B["tools"][k]).rotate([0, 0, crot])
    # 1. feed, every chamber, barrel stopped at 0 and at 180 deg; carriage and cartridge move together
    feed_gaps = {}; feed_hits = []
    dz = [i * DZ for i in range(int(C.STROKE / DZ) + 1)]
    for k in range(P["n"]):
        for spin in (0.0, 180.0):
            A = C.assembly(phi=0.0, sel=k, s=0.0, spin=spin)
            fixed = {n: m for n, (m, g) in A.items() if g in ("fixed", "cylinder", "barrel") or (g.startswith("cart") and g != "cart%d" % k)}
            moving = {"cart%d" % k: A["cart%d" % k][0], "carriage": A["carriage"][0]}
            t0 = time.time()
            gaps, hits = check_translate(moving, fixed, dz, allowed_pairs | {("carriage", "hw_rod_0"), ("carriage", "hw_rod_1")})
            print("  feed check chamber %d barrel %d: %.1f s, %d hits" % (k + 1, spin, time.time() - t0, len(hits)), flush=True)
            feed_hits += [(k, spin) + h for h in hits]
            for key, v in gaps.items():
                if v[0] < feed_gaps.get(key, (1e9,))[0]:
                    feed_gaps[key] = (round(v[0], 3), "chamber %d, barrel %d deg, stroke %.1f, z %.2f" % (k + 1, spin, v[1], v[2]))
    # axial pass: the slabs only see in-plane gaps, so measure exact 3D gaps (manifold min_gap) at both ends of the stroke,
    # where the axial gaps (finger to spindle rear face, flange to bulkhead, cartridge to rail) are set
    ax = {}
    for k in range(P["n"]):
        for s_ in (0.0, float(C.STROKE)):
            A = C.assembly(phi=0.0, sel=k, s=s_, spin=0.0)
            mv = {"cart%d" % k: A["cart%d" % k][0], "carriage": A["carriage"][0]}
            for fn, (fm, g) in A.items():
                if fn in mv or (fn, "carriage") in allowed_pairs or fn in ("hw_rod_0", "hw_rod_1"):
                    continue
                for mn, mm in mv.items():
                    gap = mm.min_gap(fm, 2.0)
                    if gap < 2.0 and gap < ax.get((mn[:4] if mn.startswith("cart") else mn, fn), (9e9,))[0]:
                        ax[(mn[:4] if mn.startswith("cart") else mn, fn)] = (round(gap, 3), "chamber %d, stroke %.0f" % (k + 1, s_))
    res["exact 3D gaps at the stroke ends"] = sorted(([a, b, g, w] for (a, b), (g, w) in ax.items()), key=lambda r: r[2])[:12]
    res["note"] = "slab gaps are in-plane (x-y) gaps within 0.5 mm z slabs; axial gaps are the exact 3D ones at the stroke ends"
    res["feed"] = dict(hits=feed_hits, closest=sorted(([a, b, g, w] for (a, b), (g, w) in feed_gaps.items()), key=lambda r: r[2])[:12])
    # 2. cylinder turn -144..+144 deg with all five cartridges stored, carriage parked, barrel empty
    A = C.assembly(phi=0.0, sel=0, s=0.0, spin=0.0)
    moving = {n: m for n, (m, g) in A.items() if g == "cylinder" or g.startswith("cart")}
    fixed = {n: m for n, (m, g) in A.items() if n not in moving}
    gaps, hits = check_rotate(moving, fixed, (C.CX, 0.0), [a * 0.5 for a in range(-288, 289)], allowed_pairs)
    res["cylinder turn"] = dict(hits=hits, closest=sorted(([a, b, round(g, 3), "angle %s, z %.2f" % (w, z)] for (a, b), (g, w, z) in gaps.items()), key=lambda r: r[2])[:12])
    # 3. barrel spin with each tool in it, carriage at the top (finger in the neck), 0..360 deg
    sp_gaps = {}; sp_hits = []
    for k in range(P["n"]):
        A = C.assembly(phi=0.0, sel=k, s=float(C.STROKE), spin=0.0)
        moving = {"spindle": A["spindle"][0], "cart%d" % k: A["cart%d" % k][0]}
        fixed = {n: m for n, (m, g) in A.items() if n not in moving and n != "spin_gear"}
        gaps, hits = check_rotate(moving, fixed, (0.0, 0.0), [a * 1.0 for a in range(0, 360)], allowed_pairs)
        sp_hits += [(k,) + h for h in hits]
        for key, v in gaps.items():
            if v[0] < sp_gaps.get(key, (1e9,))[0]:
                sp_gaps[key] = (round(v[0], 3), "tool %d in the barrel, angle %s, z %.2f" % (k + 1, v[1], v[2]))
        if k == 0:                                                            # spin gear about its own shaft (tooth mesh with the barrel gear is allowed)
            g2, h2 = check_rotate({"spin_gear": A["spin_gear"][0]}, {n: m for n, m in fixed.items() if n != "spindle"}, C.SPIN_C, [a * 1.0 for a in range(0, 360)], allowed_pairs)
            sp_hits += [(k,) + h for h in h2]
            for key, v in g2.items():
                sp_gaps[key] = (round(v[0], 3), "spin gear, angle %s, z %.2f" % (v[1], v[2]))
    res["barrel spin"] = dict(hits=sp_hits, closest=sorted(([a, b, g, w] for (a, b), (g, w) in sp_gaps.items()), key=lambda r: r[2])[:12])
    return res


BEARING_FITS = {frozenset(("hw_brg_barrel_rear", "spindle")), frozenset(("hw_brg_barrel_front", "spindle"))}


def exact_frame_checks(tl, ts_frames, every=5):
    """Exact solid overlaps (manifold booleans) at every `every`-th frame: every pair with a moving member."""
    hits = []; n = 0
    PZ = Poser()
    for i, t in enumerate(ts_frames):
        if i % every:
            continue
        x, v, a, seg = tl.state(t)
        sel = seg["sel"] if x["s"] > 1e-9 else -1
        A = C.assembly(phi=0.0, sel=0, s=0.0, spin=0.0)
        poses = PZ.poses(x, sel, cart_turns(tl, t))
        B = C.base(); asm = {}
        for nme, (m, g) in A.items():
            if g == "fixed" and nme != "spin_gear":
                M = poses.get(nme)
                asm[nme] = (m, "fixed") if M is None else (m.transform(M[:3, :4]), "mv_" + nme)
        asm["cylinder"] = (B["cyl"].transform(poses["cylinder"][:3, :4]), "cylinder")
        asm["carriage"] = (B["car"].transform(poses["carriage"][:3, :4]), "carriage")
        asm["spindle"] = (B["sp"].transform(poses["spindle"][:3, :4]), "barrel")
        asm["spin_gear"] = (B["spin_gear"].transform(poses["spin_gear"][:3, :4]), "spin_gear")
        for k in range(P["n"]):
            asm["cart%d" % k] = ((B["carts"][k] + B["tools"][k]).transform(poses["cart%d" % k][:3, :4]), "cart%d" % k)
        moving = {g for nme, (m, g) in asm.items() if g != "fixed"}
        for a_, b_, vol in K.pair_overlaps(asm, moving=moving):
            if frozenset((a_, b_)) in BEARING_FITS:                         # bearing inner rings turn with the spindle
                continue
            hits.append((round(t, 3), a_, b_, vol))
        n += 1
    return n, hits


# ------------------------------------------------------------------ main
def build():
    tl, changes = demo()
    T_END = tl.t
    ts = np.arange(0.0, T_END, DT)
    rows = loads(tl, ts)
    rules = rule_checks(tl, ts)
    return tl, changes, ts, rows, rules


def summary(tl, changes, ts, rows, rules):
    S3, SH = SERVO["STS3032"], SERVO["ST3215-HS"]
    def peak(key, avkey=None, sv="STS3032"):
        i = int(np.argmax([abs(r[key]) for r in rows])); r = rows[i]
        d = dict(peak=round(abs(r[key]), 4), at_s=round(r["t"], 3), during=r["label"])
        if avkey:
            vk = {"tq_sel": "w_cyl", "tq_feed": "v_s", "tq_spin": "w_spin"}[key]
            mot = lambda rr: rr[key] * rr[vk] > 0 or abs(rr[vk]) < 1e-9          # motoring (braking can exceed the line)
            ratio = [abs(rr[key]) / max(rr[avkey], 1e-9) if mot(rr) else abs(rr[key]) / SERVO[sv]["stall"] for rr in rows]
            j = int(np.argmax(ratio)); rr = rows[j]
            d["worst_need_over_available"] = round(ratio[j], 3); d["worst_at_s"] = round(rr["t"], 3); d["worst_during"] = rr["label"]
        return d
    L = tl.L
    out = {
        "timeline_s": round(tl.t, 3),
        "axis limits used": {"selector top speed (deg/s)": round(L["sel"]), "feed top speed (mm/s)": round(L["feed"], 1),
                             "spin top speed (deg/s)": round(L["spin"]),
                             "accelerate with / brake with (share of the motor's torque)": [MOTOR_USE, BRAKE_USE],
                             "feed effective mass incl. reflected rotor (kg, est.)": round(L["m_eff_feed"], 3),
                             "selector inertia load + rotor (kg m2)": [round(mp()["J_cyl_load"], 7), SERVO["STS3032"]["J_rotor_refl"]],
                             "spin inertia load + rotor (kg m2)": [round(mp()["J_spin_load"], 7), SERVO["ST3215-HS"]["J_rotor_refl"]],
                             "spin speeds reached in the work moves (rpm)": sorted({round(sg["vmax"] / 6.0, 1) for sg in tl.segs if sg["axis"] == "spin"})},
        "tool changes (s)": {k: round(v, 3) for k, v in changes.items()},
        "selector STS3032 torque (N m)": peak("tq_sel", "av_sel"),
        "feed STS3032 torque (N m)": peak("tq_feed", "av_feed"),
        "spin ST3215-HS torque (N m)": peak("tq_spin", "av_spin", "ST3215-HS"),
        "10 s rms torque / rated (demo looped)": {
            "selector": round(rms_window(ts, [r["tq_sel"] for r in rows]) / S3["rated"], 2),
            "feed": round(rms_window(ts, [r["tq_feed"] for r in rows]) / S3["rated"], 2),
            "spin": round(rms_window(ts, [r["tq_spin"] for r in rows]) / SH["rated"], 2)},
        "12 V pin current peak (A) / limit": [round(max(r["I_pin"] for r in rows), 2), PIN_LIMIT_A],
        "coupler twist peak in the demo (N m) / design": [round(max(abs(r["tq_twist"]) for r in rows), 3), COUPLER_TWIST],
        "coupler twist if the spin servo stalls (jammed or seated screw) (N m) / design": [SERVO["ST3215-HS"]["stall"], COUPLER_TWIST],
        "note": "need/available while motoring is 0.8 by construction: every move accelerates on 80 % of the torque-speed line; a move whose static load exceeds that raises OverloadError",
        "finger force peak (N): cartridge inertia + weight (tool up) + friction + work push": round(max(abs(r["F_finger"]) for r in rows), 2),
        "belt force peak (N)": round(max(abs(r["F_belt"]) for r in rows), 2),
        "lip pull (N)": PULL_N,
        "sequencing rule violations": rules[:20],
        "n_rule_violations": len(rules),
    }
    return out


def pack_viewer(tl, rows, site=os.path.join(HERE, "toolhand_revolver_sim_site")):
    parts = ref_parts(); parts.update(coupler_ref())
    names = list(parts)
    ts = np.arange(0.0, tl.t, 1.0 / FPS)
    PZ = Poser(); frames = np.zeros((len(ts), len(names), 12), np.float32); hud = []
    idx = np.searchsorted([r["t"] for r in rows], ts).clip(0, len(rows) - 1)
    for i, t in enumerate(ts):
        x, v, a, seg = tl.state(t)
        sel = seg["sel"] if x["s"] > 1e-9 else -1
        pz = PZ.poses(x, sel, cart_turns(tl, t))
        for j, n in enumerate(names):
            frames[i, j] = pose_of(n, pz)[:3, :4].reshape(-1)
        r = rows[idx[i]]
        hud.append(dict(k=seg["sel"], ph=seg["label"], tool=(TOOL_SHORT[seg["sel"]] if seg["sel"] >= 0 else "none (parked)"),
                        cyl=round(x["cyl"], 1), s=round(x["s"], 1), spin=round(x["spin"] % 360.0, 0), rpm=round(v["spin"] / 6.0, 0),
                        tsel=round(abs(r["tq_sel"]) / SERVO["STS3032"]["stall"], 3), tfeed=round(abs(r["tq_feed"]) / SERVO["STS3032"]["stall"], 3),
                        tspin=round(abs(r["tq_spin"]) / SERVO["ST3215-HS"]["stall"], 3), ipin=round(r["I_pin"], 2),
                        push=r["push"], pull=r["pull"]))
    P_ = []
    for n in names:
        m, col, g, metal = parts[n]
        me = m.to_mesh(); V = np.asarray(me.vert_properties)[:, :3].astype(np.float32); F = np.asarray(me.tri_verts).astype(np.uint32)
        P_.append(dict(n=n, g=g, c=col, metal=bool(metal), o=1.0,
                       v=base64.b64encode(V.tobytes()).decode(), t=base64.b64encode(F.tobytes()).decode()))
    marks = tl.marks
    data = dict(names=names, parts=P_, nf=len(ts), fps=FPS, frames=base64.b64encode(frames.tobytes()).decode(), hud=hud, marks=marks,
                meta=dict(stroke=C.STROKE, T=round(tl.t, 2)))
    os.makedirs(site, exist_ok=True)
    with open(os.path.join(site, "sim_data.js"), "w") as f:
        f.write("window.SIM=" + json.dumps(data, separators=(",", ":")) + ";")
    tpl = open(os.path.join(HERE, "toolhand_revolver_sim_template.html")).read()
    open(os.path.join(site, "index.html"), "w").write(tpl)
    return len(names), len(ts), os.path.getsize(os.path.join(site, "sim_data.js"))


def plot(rows, tl, path=os.path.join(HERE, "toolhand_revolver_sim_loads.png")):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    t = np.array([r["t"] for r in rows]); S3, SH = SERVO["STS3032"], SERVO["ST3215-HS"]
    fig, ax = plt.subplots(5, 1, figsize=(12, 11), sharex=True)
    ax[0].plot(t, [r["cyl"] for r in rows], label="cylinder turn (deg)"); ax[0].plot(t, [r["s"] for r in rows], label="feed (mm)")
    ax[0].plot(t, [r["spin"] / 10.0 for r in rows], label="barrel angle / 10 (deg)"); ax[0].legend(loc="upper left", fontsize=8); ax[0].set_ylabel("axes")
    for a_, key, av, sv, name in ((ax[1], "tq_sel", "av_sel", S3, "selector STS3032"), (ax[2], "tq_feed", "av_feed", S3, "feed STS3032"), (ax[3], "tq_spin", "av_spin", SH, "spin ST3215-HS")):
        a_.plot(t, [abs(r[key]) for r in rows], label="needed"); a_.plot(t, [r[av] for r in rows], "--", label="available at that speed")
        a_.axhline(sv["rated"], color="orange", lw=0.8, label="rated"); a_.axhline(sv["stall"], color="red", lw=0.8, label="stall")
        a_.set_ylabel(name + "\nN m", fontsize=8); a_.legend(loc="upper left", fontsize=7, ncol=4)
    ax[4].plot(t, [r["I_pin"] for r in rows], label="12 V pin"); ax[4].plot(t, [r["I_spin"] for r in rows], label="spin servo")
    ax[4].plot(t, [r["I_feed"] for r in rows], label="feed (6 V)"); ax[4].plot(t, [r["I_sel"] for r in rows], label="selector (6 V)")
    ax[4].axhline(PIN_LIMIT_A, color="red", lw=0.8, label="pin limit"); ax[4].set_ylabel("A"); ax[4].legend(loc="upper left", fontsize=7, ncol=5)
    ax[4].set_xlabel("time (s), real speed")
    for sg in tl.segs:
        if sg["label"] != "settle":
            for a_ in ax: a_.axvline(sg["t0"], color="#ccc", lw=0.5, zorder=0)
    fig.suptitle("Revolver tool hand: loads along the demo cycle (est. rotor inertias, friction)")
    fig.tight_layout(); fig.savefig(path, dpi=110); plt.close(fig)


if __name__ == "__main__":
    t0 = time.time()
    tl, changes, ts, rows, rules = build()
    out = summary(tl, changes, ts, rows, rules)
    print(json.dumps(out, indent=1))
    plot(rows, tl)
    np_, nf, sz = pack_viewer(tl, rows)
    print("viewer:", np_, "parts,", nf, "frames,", round(sz / 1e6, 2), "MB")
    if "--fast" not in sys.argv:
        tf = np.arange(0.0, tl.t, 1.0 / FPS)
        n, ex = exact_frame_checks(tl, tf, every=5)
        out["exact solid overlaps at frames"] = dict(frames_checked=n, hits=ex)
        print("exact frames", n, "hits", ex[:10])
        sc = slab_checks()
        out["slab checks (0.5 mm z slabs)"] = sc
        for k, v in sc.items():
            print(k, (("hits:", v["hits"][:5], "closest:", v["closest"][:4]) if isinstance(v, dict) else v))
    out["run_s"] = round(time.time() - t0, 1)
    if "--fast" not in sys.argv:                                               # --fast (viewer only) leaves the full check record alone
        json.dump(out, open(os.path.join(HERE, "toolhand_revolver_sim.json"), "w"), indent=1, default=str)
