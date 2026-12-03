"""hand3 servo drum v2 + arm mount (2026-11-14).  Replaces the rev C 'first solid' pack frame, whose servo mounts waited for
measured servos.  Everything here is printable in resin (CF resin for the frame and collar); bought parts are named.

Servo mounting (no ears used, so the design does not depend on the ear pattern):
  - snip the two mounting ears off each micro servo flush with the case (the ears would run into the tier plates);
  - each servo slides in radially from outside between two rails (case width + SV_CLR) until its inner end meets two stop
    posts; the tier plates hold it top and bottom (case length + 0.7 mm);
  - a printed keeper plate across the case's shaft-end face (window for the spool) holds it on its stops with two M2 x 6
    screws into bosses on the rails.
  The cord pull (up to ~70 N, along the pod axis) goes into the plates; the spool torque goes into the rails.
Measure the servos when they arrive and set SV_DIM: the rails, stops and slots follow.

Arm mount: the hand replaces the arm's tip pod and sits on the arm's Ø32 tip-bay tube (as the tip pad assumes).
  - spine Ø24 (was Ø20) runs from the bottom plate to the motor plate and carries the hand: motor (4 x M3 on 19 x 19) on top,
    collar on the bottom (3 x M3 into epoxied knurled inserts in the spine);
  - collar: split clamp on the Ø32 tube (2 x M3 pinch screws + nuts) with a Ø3 cross pin through collar and tube against
    the motor's reaction torque;
  - wires (3 motor phases, servo bus, Hall index sensor) run down the Ø14 spine bore into the arm; servo cables enter the
    spine through windows between the servos.
The bayonet connector (Ø32, 5 pins, 5.2 A) cannot carry the hand: the motor alone needs 55 A.

python3 hand3_pack2.py -> hand3_pack2_stl/, hand3_pack2.json (checks), hand3_pack2.png
"""
import os, json
import numpy as np
import manifold3d as mf
import hand3_design as H
import hand3_cad as C
from hand3_finger import cyl, box, rot, T, app, to_trimesh

M_ = mf.Manifold
# ---------------------------------------------------------------- servo case (measure and update)
SV_DIM = {"STS3032": (23.2, 12.1, 28.5), "SCS0009": (23.2, 12.1, 25.25)}   # length (pod axis), width (tangential), height (radial), ears off
SV_CLR = 0.3            # total side clearance in the rails (resin prints close to size)
R_TOP = H.PACK["spool_r_pos"] - 2.0          # case top face (shaft end): 46.5 rev C, 42.5 rev D
Z_TIER = {1: (2.5, 26.4), 2: (27.4, 51.5)}   # tier gaps between the plates
RAIL_T = 1.2
SPINE = dict(r=12.0, bore=7.0)
MOTOR_HOLE_R = 19.0 / 2 * np.sqrt(2)        # 19 x 19 mm square -> r 13.43
INS = dict(r=9.5, d=4.0, depth=7.0, az=(90.0, 210.0, 330.0))              # M3 knurled inserts (epoxied) in the spine bottom
COLLAR = dict(bore=32.2, od=40.0, L=22.0, flange=4.0, slit=2.0, pin=3.0)
SOLID_R = 18.0                               # plates solid to this radius (motor screws, inserts)


def servo_kind(c):
    return "SCS0009" if c["role"] == "tip" else "STS3032"


def servo_box(c, dz=0.0, dr=0.0):
    L, W, Hh = SV_DIM[servo_kind(c)]; z0 = Z_TIER[c["tier"]][0] + 0.35
    return app(box([R_TOP - Hh + dr, -W / 2, z0 + dz], [R_TOP + dr, W / 2, z0 + L + dz]), T(rot("z", c["az"])))


def pack_frame2():
    m = C.pack_frame()
    # spine Ø24 with the Ø14 wire bore, solid plate centres to r 18
    m += cyl(SPINE["r"], 0.0, 9.0, n=96) + cyl(10.0, 0.0, 54.0, n=96) + cyl(SOLID_R, 0.0, 2.5, n=96) + cyl(SOLID_R, 51.5, 54.0, n=96)   # Ø24 only round the inserts
    m -= cyl(SPINE["bore"], -1, 60, n=64)
    for a in INS["az"]:                                                      # collar screws into the spine bottom
        p = INS["r"] * np.array([np.cos(np.radians(a)), np.sin(np.radians(a))])
        m -= cyl(INS["d"] / 2, -1, INS["depth"], c=(p[0], p[1], 0), n=24)
    for k in range(4):                                                       # motor 19 x 19, M3 clearance, heads under the plate
        a = np.radians(45 + 90 * k); p = MOTOR_HOLE_R * np.array([np.cos(a), np.sin(a)])
        m -= cyl(1.65, 45, 60, c=(p[0], p[1], 0), n=24)
    m -= app(box([13.5, -3.5, 50.0], [19.5, 3.5, 56.0]), T(rot("z", 90.0)))      # motor wires: through the top plate beside the motor base
    for c in H.CHANNELS:
        L, W, Hh = SV_DIM[servo_kind(c)]; z0, z1 = Z_TIER[c["tier"]]; r_in = R_TOP - Hh
        A = T(rot("z", c["az"])); w2 = W / 2 + SV_CLR / 2
        ra = R_TOP - 11.0                                                       # rails only over the outer 10 mm (light)
        rails = box([ra, w2, z0 - 0.1], [R_TOP - 1.0, w2 + RAIL_T, z1 + 0.1]) + box([ra, -w2 - RAIL_T, z0 - 0.1], [R_TOP - 1.0, -w2, z1 + 0.1])
        zm = 0.5 * (z0 + z1)
        stops = box([r_in - 1.55, -5.5, z0 - 0.1], [r_in - 0.15, 5.5, z1 + 0.1]) - box([r_in - 3, -2.0, zm - 4.0], [r_in + 1, 2.0, zm + 4.0])   # stop wall on the spoke, cable notch
        m += app(rails + stops, A) + keeper_bosses(c)
    # cable windows in the spine: one per servo, at mid-tier height, facing the servo's inner end
    for c in H.CHANNELS:
        z0, z1 = Z_TIER[c["tier"]]; zm = 0.5 * (z0 + z1)
        m -= app(box([SPINE["bore"] - 1, -2.5, zm - 4], [SPINE["r"] + 1, 2.5, zm + 4]), T(rot("z", c["az"] + 11.0)))
    return m


KEEP = dict(t=1.2, y=9.6, win=(5.2, 5.6), screw_y=7.9, boss=(4.5, 3.2))   # keeper plate thickness, half width, spool window half sizes (y, z), M2 position


def keeper(c):
    """Printed keeper plate across the case's shaft-end face, two M2 x 6 screws (radial) into bosses on the rails.
    The window lets the spool through; the cord runs up outside it (r 48.5)."""
    L, W, Hh = SV_DIM[servo_kind(c)]; z0 = Z_TIER[c["tier"]][0] + 0.35; zs = z0 + 11.6
    K = KEEP; m = box([R_TOP, -K["y"], z0 + 0.5], [R_TOP + K["t"], K["y"], z0 + L - 0.5])
    m -= box([R_TOP - 1, -K["win"][0], zs - K["win"][1]], [R_TOP + 3, K["win"][0], zs + K["win"][1]])
    m -= box([R_TOP - 1, -3.7, zs], [R_TOP + 3, 3.7, z0 + L + 1])        # open at the top: the claw bar comes down to here at full stroke
    for s_ in (-1, 1):
        m -= cyl(1.1, R_TOP - 1, R_TOP + 3, "x", (0, s_ * K["screw_y"], zs), n=16)
    return app(m, T(rot("z", c["az"])))


def keeper_bosses(c):
    L, W, Hh = SV_DIM[servo_kind(c)]; z0, z1 = Z_TIER[c["tier"]]; zs = z0 + 0.35 + 11.6; w2 = W / 2 + SV_CLR / 2
    K = KEEP; m = None
    for s_ in (-1, 1):
        y0, y1 = sorted((s_ * w2, s_ * (w2 + K["boss"][1])))
        b = box([R_TOP - K["boss"][0] - 1.0, y0, zs - 4.0], [R_TOP - 0.05, y1, zs + 4.0]) - cyl(0.8, R_TOP - 6, R_TOP + 1, "x", (0, s_ * K["screw_y"], zs), n=16)
        m = b if m is None else m + b
    return app(m, T(rot("z", c["az"])))


def collar():
    """Split clamp on the arm's Ø32 tube, flange up against the spine; print flange down."""
    D = COLLAR; z0 = -D["flange"] - D["L"]
    m = cyl(D["od"] / 2, z0, 0.0, n=96) - cyl(D["bore"] / 2, z0 - 1, -D["flange"], n=96) - cyl(SPINE["bore"], -10, 1, n=64)
    m += box([D["od"] / 2 - 2, -7.5, z0], [D["od"] / 2 + 6.5, 7.5, z0 + 14.0])                         # pinch lug
    m -= box([D["bore"] / 2 - 1, -D["slit"] / 2, z0 - 1], [D["od"] / 2 + 7, D["slit"] / 2, -D["flange"] - 0.01])   # slit
    for zc in (z0 + 4.0, z0 + 10.5):
        m -= cyl(1.65, -9, 9, "y", (D["od"] / 2 + 2.5, 0, zc), n=24)                                      # M3 pinch screws
        m -= app(cyl(3.2, 0, 3, "y", (0, 0, 0), n=6), T(t=[D["od"] / 2 + 2.5, 4.6, zc]))                   # nut pocket (M3, 5.5 AF)
    m -= cyl(D["pin"] / 2 + 0.05, -30, 30, "y", (0, 0, z0 + 16.5), n=24)                                 # Ø3 cross pin (drill the arm tube on assembly)
    for a in INS["az"]:
        p = INS["r"] * np.array([np.cos(np.radians(a)), np.sin(np.radians(a))])
        m -= cyl(1.7, -10, 1, c=(p[0], p[1], 0), n=24) + cyl(3.1, -10, -D["flange"] + 1.6, c=(p[0], p[1], 0), n=32)   # M3 button head counterbore
    return m


def checks():
    rep = {}
    F = pack_frame2(); rep["frame_bodies"] = len(F.decompose()); rep["frame_g_CFresin"] = round(F.volume() * 1.24e-3, 1)
    hw = C.hardware()
    # servos vs frame, servos vs servos, spools vs frame
    worst = 0.0; per = {}
    boxes = {c["name"]: servo_box(c) for c in H.CHANNELS}
    for n, b in boxes.items():
        v = (b ^ F).volume(); per[n] = round(v, 3); worst = max(worst, v)
    rep["servo_frame_overlap_mm3_max"] = round(worst, 3); faz = C.follower_az()
    names = list(boxes); sv = 0.0
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            sv = max(sv, (boxes[names[i]] ^ boxes[names[j]]).volume())
    rep["servo_servo_overlap_mm3"] = round(sv, 3)
    sp = max((m ^ F).volume() for k, (m, rot_, _) in hw.items() if k.startswith("spool"))
    rep["spool_frame_overlap_mm3"] = round(sp, 3)
    # insertion: each servo slides out radially 30 mm without hitting the frame (rails guide it)
    ins = 0.0
    for c in H.CHANNELS:
        for dr in np.linspace(0.5, 30, 12):
            ins = max(ins, (servo_box(c, dr=dr) ^ F).volume())
    rep["servo_insertion_overlap_mm3"] = round(ins, 3)
    # claw bars at both ends of their stroke, motor, cage, followers
    bars = 0.0
    for c, a in zip(H.CHANNELS, faz):
        cb = C.claw_bar(c, a)
        for pull in (0.0, H.HUB["follow_travel"]):
            bars = max(bars, (app(cb, T(t=[0, 0, -pull])) ^ F).volume())
    rep["clawbar_frame_overlap_mm3"] = round(bars, 3)
    keeps = {c["name"]: keeper(c) for c in H.CHANNELS}; kk = list(keeps.values())
    rep["keeper_frame_overlap_mm3"] = round(max((k_ ^ F).volume() for k_ in kk), 3)
    rep["keeper_servo_overlap_mm3"] = round(max((k_ ^ b).volume() for k_ in kk for b in boxes.values()), 3)
    rep["keeper_keeper_overlap_mm3"] = round(max((kk[i] ^ kk[j]).volume() for i in range(len(kk)) for j in range(i + 1, len(kk))), 3)
    rep["keeper_spool_overlap_mm3"] = round(max((k_ ^ m).volume() for k_ in kk for n_, (m, _, _) in hw.items() if n_.startswith("spool")), 3)
    rep["keeper_clawbar_overlap_mm3"] = round(max((k_ ^ app(C.claw_bar(c, a), T(t=[0, 0, -p]))).volume() for k_ in kk for c, a in zip(H.CHANNELS, faz) for p in (0.0, H.HUB["follow_travel"])), 3)
    cords = [app(cyl(0.3, 0.0, 75.0, c=(H.PACK["spool_r_pos"], 0, 0), n=12), T(rot("z", c["az"]))) for c in H.CHANNELS]
    rep["keeper_cord_overlap_mm3"] = round(max((k_ ^ cd).volume() for k_ in kk for cd in cords), 3)
    rep["keeper_g_each"] = round(kk[0].volume() * 1.18e-3, 2)
    rep["motor_frame_overlap_mm3"] = round((hw["motor_base"][0] ^ F).volume(), 3)
    rep["cage_frame_overlap_mm3"] = round((C.cage() ^ F).volume(), 3)
    Cl = collar(); rep["collar_frame_overlap_mm3"] = round((Cl ^ F).volume(), 3); rep["collar_g_CFresin"] = round(Cl.volume() * 1.24e-3, 1)
    rep["collar_bodies"] = len(Cl.decompose())
    # smallest gaps: servo boxes grown by g still free of the frame (except rails/stops/plates by design) -> report rail fit
    rep["rail_clearance_total_mm"] = SV_CLR
    rep["tier_gap_clearance_mm"] = {t: round(z1 - z0 - SV_DIM["STS3032"][0], 2) for t, (z0, z1) in Z_TIER.items()}
    # loads (estimates): collar screws and inserts, clamp
    M_bend = 0.57 * 9.81 * 3.0 * 0.045 + 0.4          # 3 g on the hand COM + gyroscopic 0.4 N m (est.)
    rep["mount_bending_Nm_est"] = round(M_bend, 2)
    rep["insert_tension_N"] = round(M_bend / (1.5 * INS["r"] * 1e-3), 0)
    rep["motor_reaction_Nm"] = 0.63
    rep["per_servo_overlap"] = per
    return rep, F, Cl


def render(F, Cl, path="hand3_pack2.png"):
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    import matplotlib.patches as mp
    hw = C.hardware(); L = np.array([0.35, -0.45, 0.82]); L /= np.linalg.norm(L)
    def add(ax, m, col, a=1.0):
        if m.is_empty(): return
        t = to_trimesh(m); tri = t.vertices[t.faces]; sh = 0.45 + 0.55 * np.clip(t.face_normals @ L, 0, 1)
        ax.add_collection3d(Poly3DCollection(tri, facecolors=np.c_[np.outer(sh, col), np.full(len(sh), a)], linewidths=0))
    COLS = dict(frame=(0.62, 0.64, 0.68), collar=(0.72, 0.50, 0.28), sts=(0.15, 0.40, 0.80), scs=(0.15, 0.65, 0.40), keep=(0.95, 0.55, 0.15), spool=(0.95, 0.85, 0.25), motor=(0.15, 0.15, 0.17))
    fig = plt.figure(figsize=(18, 9))
    cut = lambda m, z: m.trim_by_plane([0, 0, -1], -z)
    views = [("Whole drum: frame, 14 servos, keepers, motor, arm collar", None, 24, -50, 62, 30),
             ("Lower tier cut open (z < 27): rails, stops, keepers, spine", 27.0, 75, -90, 58, 10),
             ("Frame alone (print in CF resin)", "frame", 30, -60, 62, 30)]
    for i, (title, mode, el, az, lim, zc) in enumerate(views):
        ax = fig.add_subplot(1, 3, i + 1, projection="3d")
        if mode == "frame":
            add(ax, F, COLS["frame"]); add(ax, Cl, COLS["collar"])
        else:
            zz = 1e3 if mode is None else mode
            add(ax, cut(F, zz), COLS["frame"]); add(ax, cut(Cl, zz), COLS["collar"])
            for c in H.CHANNELS:
                add(ax, cut(servo_box(c), zz), COLS["sts"] if servo_kind(c) == "STS3032" else COLS["scs"]); add(ax, cut(keeper(c), zz), COLS["keep"])
            for k, (m, _, _) in hw.items():
                if k.startswith("spool"): add(ax, cut(m, zz), COLS["spool"])
            if mode is None: add(ax, hw["motor_base"][0], COLS["motor"]); add(ax, hw["motor_bell"][0], COLS["motor"])
        ax.set_xlim(-lim, lim); ax.set_ylim(-lim, lim); ax.set_zlim(zc - lim, zc + lim); ax.set_box_aspect((1, 1, 1)); ax.view_init(el, az); ax.set_axis_off(); ax.set_title(title, fontsize=12)
    fig.legend(handles=[mp.Patch(color=COLS[k], label=v) for k, v in (("frame", "drum frame v2, CF resin"), ("collar", "arm collar, CF resin"), ("sts", "Feetech STS3032 (ears snipped)"),
               ("scs", "Feetech SCS0009 (ears snipped)"), ("keep", "keeper plate, resin, 2 x M2x6"), ("spool", "spool"), ("motor", "motor SE 2816"))], loc="lower center", ncol=7, fontsize=11, frameon=False)
    plt.tight_layout(rect=(0, 0.05, 1, 1)); plt.savefig(path, dpi=105)


if __name__ == "__main__":
    rep, F, Cl = checks()
    for k, v in rep.items():
        if k != "per_servo_overlap": print(k, v)
    json.dump(rep, open("hand3_pack2.json", "w"), indent=1)
    os.makedirs("hand3_pack2_stl", exist_ok=True)
    to_trimesh(F).export("hand3_pack2_stl/hand3_pack_frame_v2_CFresin.stl")
    to_trimesh(Cl.rotate([180, 0, 0])).export("hand3_pack2_stl/hand3_arm_collar_CFresin.stl")
    kp = app(keeper(H.CHANNELS[1]), T(rot("z", -H.CHANNELS[1]["az"])))
    to_trimesh(kp.rotate([0, -90, 0])).export("hand3_pack2_stl/hand3_servo_keeper_x14_resin.stl")
    render(F, Cl)
