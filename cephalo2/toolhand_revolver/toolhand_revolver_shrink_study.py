"""Shrinking the revolver tool hand with printed custom parts: options design study (before any CAD).

Question: how do we make the revolver (cephalo2/toolhand_revolver, rev 1: 347 g, body 202 mm long, 54 mm reach) smaller,
using 3D-printed custom parts (gears, worm, pulley seats, cradles) around small stock motors?

Frame: z = tool axis, z = 0 = bottom face of the coupler's hand base, +z away from the arm; the cylinder axis sits at x = -E.  mm, g, N, N m.
Every bought part is a stock item (Feetech servos, Pololu N20 micro metal gearmotors, stock GT2 pulleys, 6704 bearings, a
Seeed XIAO RP2040 and Pololu drivers); every custom part is printed.  Numbers marked est. are estimates.

Outputs: toolhand_revolver_shrink_study.json, _scene.json, _page.html, .png (figure) and _plots.png (mass, spin torque-speed, times).
"""
import json, math, os
import numpy as np
import toolhand_revolver_cad as C

HERE = os.path.dirname(os.path.abspath(__file__))
G = 9.81
E = C.E
RHO = 1.20e-3

# ------------------------------------------------------------------ requirements (from the sim of rev 1)
REQ = dict(
    spin_work_points=[dict(name="drill 2 mm", Nm=0.15, rpm=100), dict(name="drive a screw", Nm=0.30, rpm=60), dict(name="seat the screw", Nm=1.00, rpm=40)],
    seat_torque_Nm=1.00, torque_margin=1.25, push_N=8.0, pull_N=15.0, pin_current_A=5.2, mass_cap_g=350, mass_target_g=335,
    change_target_s=1.0, coupler_twist_Nm=1.9, arm_continuous_Nm=1.0,
)
# ------------------------------------------------------------------ bought parts (datasheet; est. where marked)
ST3215 = dict(mass=68.0, V=12.0, stall_Nm=1.96, rated_Nm=0.65, rpm=106.0, stall_A=2.4, box=(45.2, 24.7, 35.0), shaft_off=12.35)
STS = dict(mass=20.0, V=6.0, stall_Nm=0.44, rated_Nm=0.147, rpm=111.0, stall_A=1.2, box=(23.2, 12.1, 28.5))
# Pololu micro metal gearmotor, 12 V HPCB (pololu.com/product/3042/specs, datasheet 0J1487): ratio -> (no-load rpm, stall kg cm)
N20 = {30: (1100, 0.39), 50: (650, 0.67), 75: (450, 1.0), 100: (330, 1.3), 150: (220, 1.8), 210: (160, 2.5), 250: (130, 3.0), 298: (110, 3.3)}
N20_LIMIT_Nm = 20e-3 * G            # gearbox instantaneous torque limit, 20 kg mm (0.196 N m); Pololu advises <= 25 % of stall current continuous
N20_MASS, N20_ENC_MASS = 9.5, 10.5  # g (9.5 g quoted for 150:1; the encoder version adds ~1 g, est.)
N20_STALL_A = 0.75                  # A at 12 V (150:1 datasheet value, used for all ratios, est.)
N20_BODY, N20_LEN, N20_LEN_ENC = (12.0, 10.0), 25.6, 32.5
KGCM = 0.0980665


def n20_stall_Nm(ratio):
    return N20[ratio][1] * KGCM


# ------------------------------------------------------------------ printed-part stress helpers (Lewis, est.)
def lewis_MPa(F, b, m, z):
    Y = 0.1 + 0.0094 * min(z, 40) if z < 40 else 0.48          # crude Lewis form factor, 20 deg
    Y = {10: 0.176, 12: 0.2, 15: 0.222, 16: 0.226, 18: 0.24, 20: 0.26, 24: 0.28, 30: 0.29, 40: 0.32, 60: 0.34}.get(z, 0.25)
    return F / (b * m * Y)


# ------------------------------------------------------------------ the five tools, shortened (cartridge holds the bit directly)
LONG_PROT = [t[2] for t in C.TOOLS]                 # 55, 38, 55, 40, 22 mm
SHORT_PROT = [34.0, 30.0, 34.0, 30.0, 22.0]         # est.: insert bits in a magnetic hex socket, short square adapter, short chuck
CART_L = C.P["cart_L"]


def geom(z_cyl0, prot_max):
    ch_L = CART_L + prot_max + 3.0
    z1 = z_cyl0 + ch_L
    z_sp0 = z1 + 8.0
    return dict(z_cyl0=z_cyl0, ch_L=ch_L, z1=z1, z_sp0=z_sp0, stroke=z_sp0 - z_cyl0, tip=z_sp0 + CART_L + prot_max)


# ------------------------------------------------------------------ 3D sketch primitives
def cyl(p0, p1, r, c, label=""):
    return dict(t="cyl", p0=[float(x) for x in p0], p1=[float(x) for x in p1], r=float(r), c=c, label=label)


def box(c0, size, c, label=""):
    return dict(t="box", c=[float(x) for x in c0], s=[float(x) for x in size], col=c, label=label)


COL = dict(base="#8a8f98", housing="#b9c2cc", servo="#2f3a4a", tool="#d08a2c", tool_on="#e0522f", spindle="#3d7fd1",
           cam="#7a4fc9", feed="#2e9c6a", motor="#c2417a")


def scene(c):
    g = geom(c["z_cyl0"], max(c["prot"]))
    z0, z1, zsp = g["z_cyl0"], g["z1"], g["z_sp0"]
    s = [cyl((0, 0, -8.3), (0, 0, 0), 20.6, COL["base"], "coupler hand base (rev B.7)"),
         cyl((-E / 2, 0, 0), (-E / 2, 0, 3), 30.0, COL["base"], "rear plate")]
    Rc = E + 8.6
    s.append(cyl((-E, 0, z0), (-E, 0, z1), Rc, COL["housing"], "revolver cylinder, 5 chambers"))
    for k in range(5):
        a = math.radians(72 * k)
        x, y = -E + E * math.cos(a), E * math.sin(a)
        r_t = C.TOOLS[k][3]
        if k == 0:
            continue
        s.append(cyl((x, y, z0 + 1), (x, y, z0 + 1 + CART_L), 7.2, COL["tool"], "stored cartridge"))
        s.append(cyl((x, y, z0 + 1 + CART_L), (x, y, z0 + 1 + CART_L + c["prot"][k]), r_t, COL["tool"], "stored tool"))
    s.append(cyl((-E / 2, 0, z1), (-E / 2, 0, z1 + 2.5), Rc, COL["housing"], "bulkhead"))
    s.append(cyl((0, 0, zsp), (0, 0, zsp + 30), 10.5, COL["spindle"], "spinning barrel"))
    s.append(cyl((0, 0, zsp + 0.5), (0, 0, zsp + 0.5 + CART_L), 7.2, COL["tool_on"], "cartridge in barrel"))
    s.append(cyl((0, 0, zsp + 0.5 + CART_L), (0, 0, g["tip"]), C.TOOLS[0][3], COL["tool_on"], "tool out"))
    post_R = 26.5 if c["key"] == "R0" else 24.5
    for ang in (100, 180, 260):
        a = math.radians(ang)
        s.append(cyl((-E + post_R * math.cos(a), post_R * math.sin(a), z0), (-E + post_R * math.cos(a), post_R * math.sin(a), z1 + 2.5), 2.0, COL["housing"], "post"))
    s.append(box((21, 0, (z0 + zsp + 8) / 2), (6, 14, zsp + 8 - z0), COL["feed"], "belt carriage rail"))
    # selector
    if c["sel"] == "sts":
        s.append(box((-E, 0, 3.5 + 14.25), (23.2, 12.1, 28.5), COL["servo"], "selector servo STS3032"))
    else:
        s.append(cyl((-E, 0, 5.5), (-E, 0, 10.5), 7.5, COL["cam"], "printed worm wheel (z15 m1 b5), under the cylinder's bottom web"))
        xw = -E + 11.5
        s.append(cyl((xw, -5, 8), (xw, 5, 8), 4.0, COL["cam"], "printed 1-start worm"))
        s.append(box((xw, 5.6 + N20_LEN_ENC / 2, 8), (N20_BODY[0], N20_LEN_ENC, N20_BODY[1]), COL["motor"], "selector N20 30:1 (Pololu 12 V HPCB, encoder)"))
    # feed
    if c["feed"] == "sts":
        xf, zf = (34, 188) if c["key"] == "R0" else (36, zsp + 14.25)
        zpul = 161.0 if c["key"] == "R0" else zsp + 18
        s.append(box((xf, 0, zf), (12.1, 23.2, 28.5), COL["servo"], "feed servo STS3032 (2:1 gears to a 30T GT2 pulley)"))
        s.append(cyl((21, -6, zpul), (21, 6, zpul), 9.55, COL["feed"], "GT2 pulley 30T"))
    else:
        d = c["feed_dir"]
        zp = zsp + 14
        s.append(cyl((21, -d * 3, zp), (21, -d * 9, zp), 5.6, COL["feed"], "GT2 16T pulley, direct on the motor shaft"))
        s.append(box((21, d * (N20_LEN_ENC / 2 - 3), zp), (N20_BODY[0], N20_LEN_ENC, N20_BODY[1]), COL["motor"], "feed N20 100:1 (Pololu 12 V HPCB, encoder)"))
    # spin
    if c["spin"] == "st1":
        pd = 30.0
        s.append(cyl((0, 0, zsp + 5), (0, 0, zsp + 15), pd / 2 + 1.5, COL["cam"], "spin gear m1.5 z20"))
        s.append(box((ST3215["box"][0] / 2 - ST3215["shaft_off"], -pd, zsp + 15 + 17.5), ST3215["box"], COL["servo"], "spin servo ST3215-HS (shaft down)"))
    elif c["spin"] == "st_tuck":
        pd = 27.0                                                    # m1.5 z18, face 14: stress at the 1.96 N m stall is the limit
        s.append(cyl((0, 0, zsp + 30), (0, 0, zsp + 44), pd / 2 + 1.5, COL["cam"], "spin gear m1.5 z18 b14, on the barrel nose"))
        s.append(box((ST3215["box"][0] / 2 - ST3215["shaft_off"], -pd, zsp - 5 + 17.5), ST3215["box"], COL["servo"], "spin servo ST3215-HS (shaft up, beside the barrel)"))
    else:
        s.append(cyl((0, 0, zsp + 23), (0, 0, zsp + 31), 17.4, COL["cam"], "printed barrel ring gear z42 m0.8"))
        for ang in (90, 150, 210, 270):
            a = math.radians(ang)
            x, y = 21.6 * math.cos(a), 21.6 * math.sin(a)
            s.append(box((x, y, zsp + 22 - N20_LEN / 2), (12, 12, N20_LEN), COL["motor"], "spin N20 100:1 (Pololu 12 V HPCB)"))
            s.append(cyl((x, y, zsp + 22), (x, y, zsp + 31), 4.4, COL["cam"], "pinion z12"))
    return s


# ------------------------------------------------------------------ range-math overlap check on the sketches
def _bb(p):
    if p["t"] == "box":
        c, h = np.array(p["c"]), np.array(p["s"]) / 2
        return c - h, c + h
    a, b = np.array(p["p0"]), np.array(p["p1"])
    r = np.array([p["r"], p["r"], p["r"]]) * (np.abs(b - a) < 1e-9)
    return np.minimum(a, b) - r, np.maximum(a, b) + r


def _hit(a, b):
    """Overlap by coordinate ranges; a z-axis cylinder against a box is tested exactly (circle vs rectangle)."""
    (l1, h1), (l2, h2) = _bb(a), _bb(b)
    ov = np.minimum(h1, h2) - np.maximum(l1, l2)
    if not (ov > 0.05).all():
        return False
    for cy, bx in ((a, b), (b, a)):
        if cy["t"] == "cyl" and bx["t"] == "box":
            p0, p1 = np.array(cy["p0"]), np.array(cy["p1"])
            if abs(p0[0] - p1[0]) < 1e-9 and abs(p0[1] - p1[1]) < 1e-9:
                lo, hi = _bb(bx)
                dx = max(lo[0] - p0[0], 0.0, p0[0] - hi[0]); dy = max(lo[1] - p0[1], 0.0, p0[1] - hi[1])
                return math.hypot(dx, dy) < cy["r"] - 0.05
    return True


ALLOWED = [("worm", "worm wheel"), ("pulley", "motor"), ("pinion", "ring gear"), ("pinion", "motor"), ("gear", "servo"), ("pulley", "feed servo"),
           ("tool", "cartridge"), ("cartridge", "tool"), ("stored cartridge", "stored tool"), ("worm", "motor"), ("barrel", "cartridge"), ("barrel", "tool"),
           ("tool out", "cartridge in barrel"), ("spinning barrel", "gear"), ("cartridge in barrel", "gear"), ("tool out", "gear"), ("tool out", "spinning barrel"), ("rear plate", "coupler"), ("revolver cylinder", "stored"),
           ("revolver cylinder", "post"), ("bulkhead", "revolver cylinder"), ("bulkhead", "post"), ("post", "stored"), ("revolver cylinder", "bulkhead"),
           ("worm wheel", "revolver cylinder"), ("rear plate", "worm"), ("rear plate", "selector"), ("rear plate", "revolver cylinder"), ("rear plate", "post"),
           ("rear plate", "stored"), ("rear plate", "belt carriage rail"), ("belt carriage rail", "post"), ("pinion", "spinning barrel")]


def overlaps(sc):
    hits = []
    for i, a in enumerate(sc):
        for b in sc[i + 1:]:
            la, lb = a["label"], b["label"]
            if any((x in la and y in lb) or (x in lb and y in la) for x, y in ALLOWED):
                continue
            if _hit(a, b):
                hits.append("%s | %s" % (la, lb))
    return hits


# ------------------------------------------------------------------ motion models
def feed_time(stroke, v0_mm_s, frac=0.85, acc=3000.0):
    v = v0_mm_s * frac
    return stroke / v + v / acc if stroke > v * v / acc else 2 * math.sqrt(stroke / acc)


def fit_line(Ts, w0, T):
    """Speed (rpm) at load torque T on a linear torque-speed line, 0 above stall."""
    return max(0.0, w0 * (1.0 - T / Ts))


def spin_config(label, n, ratio, stage, eta=0.85):
    rpm0, kgcm = N20[ratio]
    Ts = n * kgcm * KGCM * stage * eta
    w0 = rpm0 / stage
    per = lambda T: T / (n * stage * eta)                   # torque each gearbox sees
    pts = []
    for p in REQ["spin_work_points"]:
        w = fit_line(Ts, w0, p["Nm"])
        pts.append(dict(name=p["name"], Nm=p["Nm"], want_rpm=p["rpm"], rpm=round(w, 1), gearbox_frac_of_stall=round(per(p["Nm"]) / (kgcm * KGCM), 2),
                        gearbox_frac_of_limit=round(per(p["Nm"]) / N20_LIMIT_Nm, 2)))
    return dict(label=label, stall_Nm=Ts, rpm0=w0, points=pts, n=n, ratio=ratio, stage=stage,
                continuous_Nm=n * 0.25 * kgcm * KGCM * stage * eta, gearbox_stall_over_limit=kgcm * KGCM / N20_LIMIT_Nm, current_stall_A=n * N20_STALL_A)


def servo_line(label):
    Ts, w0 = ST3215["stall_Nm"], ST3215["rpm"]
    pts = [dict(name=p["name"], Nm=p["Nm"], want_rpm=p["rpm"], rpm=round(fit_line(Ts, w0, p["Nm"]), 1)) for p in REQ["spin_work_points"]]
    return dict(label=label, stall_Nm=Ts, rpm0=w0, points=pts, continuous_Nm=ST3215["rated_Nm"], n=1, current_stall_A=ST3215["stall_A"])


# ------------------------------------------------------------------ the options
def make(key, name, short, principle, cfg, sel, feed, spin, tools):
    g = geom(cfg["z_cyl0"], max(cfg["prot"]))
    cfg = dict(cfg, key=key, sel=sel, feed=feed, spin=spin)
    ch_scale = g["ch_L"] / 82.0
    parts = []          # (group, name, mass g, z centre mm)

    def add(grp, nm, m, z):
        parts.append((grp, nm, float(m), float(z)))
    zc = (g["z_cyl0"] + g["z1"]) / 2
    zsp = g["z_sp0"]
    # --- printed
    add("printed", "rear plate", 12.8 if sel == "sts" else 10.0, 1.5)
    add("printed", "cylinder (+ worm wheel)", 21.0 * ch_scale + (3.0 if sel == "worm" else 0.0), zc)
    add("printed", "C-rail", 3.1 * ch_scale, zc)
    add("printed", "bulkhead", 5.5, g["z1"] + 1.2)
    add("printed", "housing, cheeks and cradles", 14.0 if key == "R0" else (10.0 * ch_scale + 4.0 if key == "R1" else 11.0 * ch_scale + 3.0), (g["z_cyl0"] + zsp + 30) / 2)
    add("printed", "cap", 0.7, zsp + 29)
    add("printed", "spindle (barrel)", 10.3, zsp + 15)
    gear = {"st1": 7.2, "st_tuck": 6.9, "n20x4": 3.6 + 4 * 0.4}[spin]
    add("printed", "spin gear / ring gear + pinions", gear, zsp + {"n20x4": 27, "st1": 10, "st_tuck": 37}[spin])
    add("printed", "feed gears z30/z15" if feed == "sts" else "latch + pulley seat", 4.9 if feed == "sts" else 1.0, zsp + 8)
    add("printed", "carriage with finger", 4.4 * (1.0 if key == "R0" else 0.85), (g["z_cyl0"] + zsp) / 2)
    add("printed", "worm" if sel == "worm" else "-", 1.0 if sel == "worm" else 0.0, 6.5)
    add("printed", "cartridges x5", 22.5, zc)
    # --- bought
    zspin = zsp + {"n20x4": 7, "st1": 32, "st_tuck": 12.5}[spin]
    if spin in ("st1", "st_tuck"):
        add("servo / motor", "spin servo ST3215-HS", ST3215["mass"], zspin)
    else:
        add("servo / motor", "4x N20 100:1 (spin)", 4 * N20_MASS, zsp + 9)
    if sel == "sts":
        add("servo / motor", "selector servo STS3032", STS["mass"], 18)
    else:
        add("servo / motor", "selector N20 30:1 + enc", N20_ENC_MASS, 6.5)
    if feed == "sts":
        add("servo / motor", "feed servo STS3032", STS["mass"], 188 if key == "R0" else zsp + 14)
    else:
        add("servo / motor", "feed N20 100:1 + enc", N20_ENC_MASS, zsp + 14)
    if key in ("R0", "R1"):
        add("electronics", "6 V buck + wiring", 6.0, 20)
    elif key == "R2":
        add("electronics", "XIAO RP2040, 4 drivers, hall + AS5600, wiring", 10.0, zsp + 5)
    else:
        add("electronics", "XIAO RP2040, 2 drivers, hall, wiring", 7.0, zsp + 5)
    add("hardware", "bearings 6704 x2", 10.0, zsp + 8)
    add("hardware", "GT2 belt, pulleys / idler", 12.1 if feed == "sts" else 5.0, zsp / 2)
    add("hardware", "guide rods", 7.5 if key == "R0" else 5.6, zsp / 2)
    add("hardware", "carbon posts x3", 6.9 if key == "R0" else 5.2, zc)
    add("hardware", "screws, magnets, inserts, latch spring", 9.8 if key == "R0" else 9.0, zsp / 2)
    add("tools", "five tools", 80.0 if tools == "long" else 64.0, zc + 30)
    mass = sum(p[2] for p in parts)
    com_z = sum(p[2] * p[3] for p in parts) / mass
    groups = {}
    for grp, _, m, _ in parts:
        groups[grp] = groups.get(grp, 0.0) + m
    # --- envelope
    body_top = 202.0 if key == "R0" else (zsp + 44.0 if spin == "st_tuck" else zsp + 33.0)
    pd_s = {"st1": 30.0, "st_tuck": 27.0}.get(spin)
    reach_servo = math.hypot(ST3215["box"][0] - ST3215["shaft_off"], pd_s + ST3215["box"][1] / 2) if pd_s else 0.0     # far corner of the servo box
    reach = max(reach_servo, E + (26.5 if key == "R0" else 24.5) + 2.0 if key != "R0" else 45.0, 40.0 if feed == "n20" else 0.0)
    # --- times (tool changes): rev 1 sim gives turn 0.31 s, feed 0.532 s for 90 mm
    t_turn_sts, t_feed_sts = 0.310, 0.532
    if feed == "sts":
        t_feed = t_feed_sts if key == "R0" else feed_time(g["stroke"], 222.0) + 0.532 - feed_time(90.0, 222.0)
    else:
        t_feed = feed_time(g["stroke"], N20[100][0] / 60 * 2 * math.pi * (16 * 2 / math.pi / 2), 0.85)      # 16T GT2, r = 5.09 mm
        t_feed += 0.08                                                                                          # rotor + latch settle (est.)
    if sel == "sts":
        t_turn = t_turn_sts
    else:
        w0 = N20[30][0] / 15.0 * 6.0                                                                            # deg/s, 15:1 worm
        t_turn = 144.0 / (0.85 * w0) + 0.10
    park = t_feed + t_turn
    anyany = 2 * t_feed + t_turn
    pin_stall = ST3215["stall_A"] if spin in ("st1", "st_tuck") else 4 * N20_STALL_A
    pin_stall += (2 * STS["stall_A"] * 6.0 / 12.0 / 0.9 if sel == "sts" else N20_STALL_A) + (0 if False else 0)
    pin_stall += (0.0 if feed == "sts" else N20_STALL_A)
    if feed == "sts" and sel != "sts":
        pin_stall += STS["stall_A"] * 6.0 / 12.0 / 0.9
    sc = scene(cfg)
    return dict(key=key, name=name, short=short, principle=principle, mass_g=mass, mass_groups=groups, parts=parts, tool_tip_z=g["tip"],
                env_len=body_top, env_r=reach, stroke=g["stroke"], chamber_L=g["ch_L"], com_z=com_z, moment_Nm=mass / 1000 * G * com_z / 1000,
                change_s=(anyany, anyany), park_to_tool_s=park, feed_s=t_feed, turn_s=t_turn, pin_stall_A=pin_stall, cfg=cfg, scene=sc)


def build_options():
    o0 = make("R0", "Revolver as built (rev 1)", "As built", "Five chambers, a STS3032 turns the cylinder, a belt carriage driven by a second STS3032 pushes the cartridge 90 mm, an ST3215-HS spins the barrel 1:1.",
              dict(z_cyl0=36.0, prot=LONG_PROT), "sts", "sts", "st1", "long")
    o1 = make("R1", "Tuck: same servos, short tools", "Tuck", "Keep the three servos and the belt. Shorten the tools (the cartridge holds the bit directly), move the feed servo down beside the barrel, shrink the spin gear to z18 and put the servo beside the barrel, shaft up.",
              dict(z_cyl0=36.0, prot=SHORT_PROT), "sts", "sts", "st_tuck", "short")
    o2 = make("R2", "Micro-motors everywhere (printed worm and ring gear)", "All N20", "Six Pololu N20 gearmotors. A printed worm and wheel turn the cylinder, a 16T GT2 pulley sits right on the feed motor, four motors turn a printed ring gear on the barrel. Short tools.",
              dict(z_cyl0=14.0, prot=SHORT_PROT, feed_dir=-1), "worm", "n20", "n20x4", "short")
    o3 = make("R3", "Hybrid: keep the ST3215-HS for spin, N20 for the rest", "Hybrid", "N20 + printed worm turns the cylinder, N20 + 16T pulley feeds. The proven ST3215-HS keeps the spin job, tucked beside the barrel. Short tools.",
              dict(z_cyl0=14.0, prot=SHORT_PROT, feed_dir=1), "worm", "n20", "st_tuck", "short")
    return [o0, o1, o2, o3]


# ------------------------------------------------------------------ per-option text, kill checks and checks
def annotate(opts, spin_cfgs):
    by = {o["key"]: o for o in opts}
    r2spin = spin_cfgs["N20x4_100_3.5"]
    seat_i = [p for p in r2spin["points"] if p["name"] == "seat the screw"][0]
    by["R0"].update(motors=["ST3215-HS spin (1:1 gears)", "STS3032 selector", "STS3032 feed (2:1 gears, belt)"], kill=[],
                    risk="3.5 mm of mass margin; body 202 mm, 54 mm reach.", pros=["Built, sim-checked, 0 collisions", "All servos on one bus, position feedback"],
                    cons=["202 mm long: the feed servo and pulley sit above the barrel", "54 mm reach (spin servo)", "347 g, 3 g under the cap"])
    by["R1"].update(motors=["ST3215-HS spin (z18 gears)", "STS3032 selector", "STS3032 feed (2:1 gears, belt)"], kill=[],
                    risk="Shorter tools: bits must reach (est. 34 mm out of the cartridge). The z18 gear stress limit keeps the reach at 51 mm.",
                    pros=["No new electronics: same bus and servos", "Shorter by 42 mm from tools alone", "Smallest redesign: CAD edits only"],
                    cons=["Still three servos: selector servo is 28 mm of the stack", "Reach only 51 mm: the ST3215-HS box sets it, and the gear stress stops a tighter tuck", "Tools are shorter (shorter reach for deep screws)"])
    by["R2"].update(motors=["4x N20 100:1 spin (3.5:1 printed ring gear)", "N20 30:1 selector (printed worm)", "N20 100:1 feed (16T GT2 on the shaft)", "XIAO RP2040 + 4 drivers + hall + AS5600"],
                    kill=[], risk="Six motors and a custom controller board: the whole hand moves from servo bus to PWM control. Seat torque runs the spin gearboxes at %d%% of stall." % round(seat_i["gearbox_frac_of_stall"] * 100),
                    pros=["Shortest and slimmest: 41 mm reach", "Lightest wiring-free motion train, all printed gears", "Worm self-locks the cylinder"],
                    cons=["Spin: 4 motors, seat torque at %d%% of gearbox stall (short bursts only)" % round(seat_i["gearbox_frac_of_stall"] * 100),
                          "Needs barrel angle sensing (AS5600) and a motor-control board", "Printed worm and ring gear accuracy; backlash reaches the cartridge entry (needs the front pin to locate)"])
    by["R3"].update(motors=["ST3215-HS spin (z18 gears)", "N20 30:1 selector (printed worm)", "N20 100:1 feed (16T GT2 on the shaft)", "XIAO RP2040 + 2 drivers + hall"],
                    kill=[], risk="N20s need a small controller that bridges to the servo bus; reach stays at 51 mm because of the ST3215-HS.",
                    pros=["Same tool tip height as R2 (141 mm)", "Keeps the 1.96 N m / 106 rpm spin that the sim was run against", "Only two N20s and a driver board to add", "No 6 V buck needed"],
                    cons=["Reach 51 mm (spin servo), not 41", "Mixed bus: a small MCU bridges the N20 loops", "Worm and latch are new printed parts to tune"])
    return opts


def decisions():
    """One small comparison per design decision, with the numbers behind it."""
    sel_w = 144.0
    d = []
    # Selector
    d.append(dict(decision="Cylinder selector", options=[
        dict(key="S0", name="STS3032 direct (as built)", height_mm=28.5, mass_g=20.0, stall_Nm=0.44, turn_144_s=0.31, holds_unpowered="no (servo holds)",
             verdict="Works; 28.5 mm of the stack"),
        dict(key="S1", name="N20 30:1 + printed 1-start worm, wheel z15 (15:1)", height_mm=6.0, mass_g=10.5 + 4.0,
             stall_Nm=round(n20_stall_Nm(30) * 15 * 0.38, 3), turn_144_s=round(144 / (0.85 * N20[30][0] / 15 * 6) + 0.10, 2),
             holds_unpowered="yes (efficiency ~0.38 < 0.5 self-locks)", verdict="Recommended: -22 mm of height, needs a home sensor"),
        dict(key="S2", name="N20 + printed 5-slot Geneva", height_mm=8.0, mass_g=10.5 + 3.0, stall_Nm=None, turn_144_s=0.85,
             holds_unpowered="yes (the wheel locks)", verdict="Positive indexing, but one direction only: up to 4 steps (288 deg) for a change")]))
    # Feed
    pd = 16 * 2 / math.pi
    v0 = N20[100][0] / 60 * 2 * math.pi * pd / 2
    F = n20_stall_Nm(100) / (pd / 2 / 1000)
    d.append(dict(decision="Feed (cartridge push, 8 N work push, 15 N pull)", options=[
        dict(key="F0", name="STS3032 + z30/z15 gears + 30T pulley (as built)", mass_g=20.0 + 4.9 + 6, stall_N=round(0.44 * 2 / (19.1 / 2) * 1000 / 1.0, 1), v_mm_s=222, hold_8N="1.04x rated torque: hot",
             verdict="Works; servo and pulley set the top of the body"),
        dict(key="F1", name="N20 100:1 + 16T GT2 on the shaft, printed latch", mass_g=10.5 + 1.0 + 2.0, stall_N=round(F, 1), v_mm_s=round(v0), hold_8N="%d%% of stall: use the latch for the work push" % round(8 / F * 100),
             verdict="Recommended: the motor lies beside the barrel, no gears"),
        dict(key="F2", name="N20 + printed 2 mm lead screw", mass_g=10.5 + 3.0, stall_N=None, v_mm_s=round(N20[30][0] / 60 * 2 * 0.85, 1), hold_8N="self-locking",
             verdict="Killed: %.1f s per stroke, target change time is 1 s" % (69 / (N20[30][0] / 60 * 2 * 0.85)))]))
    return d


def shared_checks(spin_cfgs):
    # worm
    lam = math.degrees(math.atan(1 * math.pi * 1.0 / (math.pi * 8.0)))
    rho = math.degrees(math.atan(0.2))
    eta_w = math.tan(math.radians(lam)) / math.tan(math.radians(lam + rho))
    T_cyl = 0.02       # est.: friction + accel of 5 cartridges, 120 g at 14 mm radius over 0.3 s, plus 4 N latch drag at the ring radius
    T_avail = n20_stall_Nm(30) * 15 * eta_w
    # ring gear teeth stress, R2: 4 pinions z12 m0.8 b8 against z42, at motor stall
    F_t = n20_stall_Nm(100) / (12 * 0.8 / 2 / 1000)
    sig_ring = lewis_MPa(F_t, 8.0, 0.8, 12)
    sig_servo = lewis_MPa(ST3215["stall_Nm"] / (18 * 1.5 / 2 / 1000), 14.0, 1.5, 18)
    # feed belt force: 8 N push + cartridge weight and friction
    r2, r1 = spin_cfgs["N20x4_100_3.5"], spin_cfgs["ST3215"]
    # spin load on the coupler: reaction of the spin motors and the cylinder inertia are small; seat 1.0 N m is reacted as twist
    return {
        "worm lead angle (deg) / printed efficiency at mu 0.2 / self-locking if < 0.5": [round(lam, 1), round(eta_w, 2), eta_w < 0.5],
        "cylinder turn load est. (N m) vs worm stall output (N m)": [T_cyl, round(T_avail, 3)],
        "worm tooth stress at motor stall, wheel z15 m1 b5 (MPa, est.)": round(lewis_MPa(n20_stall_Nm(30) * 15 * eta_w / (15 / 2 / 1000), 5.0, 1.0, 15), 1),
        "R2 ring-gear tooth stress at one N20 stall, pinion z12 m0.8 b8 (MPa)": round(sig_ring, 1),
        "R1/R3 z18 m1.5 b14 gear tooth stress at ST3215-HS stall 1.96 N m (MPa); z16 b10 would give 48": round(sig_servo, 1),
        "printed allowable used (MPa)": 30.0,
        "N20 gearbox limit (N m) / 150:1 stall (N m) / 210:1 stall (N m)": [round(N20_LIMIT_Nm, 3), round(n20_stall_Nm(150), 3), round(n20_stall_Nm(210), 3)],
        "ratios 210:1 and up stall above the gearbox limit": "so the study uses 150:1 and lower",
        "feed belt force: 8 N push + moving mass (N)": 8.5,
        "12 V pin rating (A)": REQ["pin_current_A"],
        "twist at the coupler in the seat move (N m)": "unchanged: 1.0 N m seat torque is reacted by the hand, same as rev 1 (1.02 of 1.9)",
    }


def spin_options():
    return {"ST3215": servo_line("ST3215-HS 1:1 (R0, R1, R3)"),
            "N20x2_150_5": spin_config("2x N20 150:1 + 5:1 ring", 2, 150, 5.0),
            "N20x4_100_3.5": spin_config("4x N20 100:1 + 3.5:1 ring (R2)", 4, 100, 3.5),
            "N20x2_100_3.5": spin_config("2x N20 100:1 + 3.5:1 ring", 2, 100, 3.5)}


def main():
    spin_cfgs = spin_options()
    opts = annotate(build_options(), spin_cfgs)
    rec = "R3"
    for o in opts:
        o["sketch_overlaps"] = overlaps(o["scene"])
        o["kill"] = list(o.get("kill", []))
        r = o["pin_stall_A"]
        if r > REQ["pin_current_A"]:
            o["kill"].append("12 V pin current with every motor stalled %.1f A > 5.2 A" % r)
    # kill: spin torque margin for R2
    r2 = spin_cfgs["N20x4_100_3.5"]
    r2["torque_margin"] = r2["stall_Nm"] / REQ["seat_torque_Nm"]
    out = dict(question="How do we shrink the revolver tool hand with printed custom parts and small stock motors?", recommended=rec, requirements=REQ,
               spin=spin_cfgs, decisions=decisions(), shared_checks=shared_checks(spin_cfgs),
               short_tools=dict(prot_mm=SHORT_PROT, long_prot_mm=LONG_PROT, chamber_L=[geom(0, max(SHORT_PROT))["ch_L"], 82.0], stroke_mm=[geom(0, max(SHORT_PROT))["stroke"], 90.0]),
               options=[{k: (round(v, 2) if isinstance(v, float) else v) for k, v in o.items() if k not in ("scene", "cfg")} for o in opts])
    json.dump(out, open(os.path.join(HERE, "toolhand_revolver_shrink_study.json"), "w"), indent=1, default=lambda x: round(float(x), 3))
    json.dump([dict(key=o["key"], name=o["name"], prims=o["scene"]) for o in opts], open(os.path.join(HERE, "toolhand_revolver_shrink_scene.json"), "w"))
    figure(opts, rec)
    plots(opts, spin_cfgs)
    page = open(os.path.join(HERE, "toolhand_revolver_shrink_page.template.html")).read()
    page = page.replace("/*SCENE*/", open(os.path.join(HERE, "toolhand_revolver_shrink_scene.json")).read()).replace("/*STUDY*/", open(os.path.join(HERE, "toolhand_revolver_shrink_study.json")).read())
    open(os.path.join(HERE, "toolhand_revolver_shrink_page.html"), "w").write(page)
    for o in opts:
        print("%s %-34s %5.0f g  tip %4.0f  body %4.0f  reach %4.1f  park %.2f s  any %.2f s  M %.2f N m  pin %.1f A  overlaps %s  kill %s" % (
            o["key"], o["short"], o["mass_g"], o["tool_tip_z"], o["env_len"], o["env_r"], o["park_to_tool_s"], o["change_s"][1], o["moment_Nm"], o["pin_stall_A"], o["sketch_overlaps"], o["kill"]))
        print("    groups", {k: round(v, 1) for k, v in o["mass_groups"].items()}, "feed %.2f turn %.2f stroke %.0f chamber %.0f" % (o["feed_s"], o["turn_s"], o["stroke"], o["chamber_L"]))
    for k, v in spin_cfgs.items():
        print(k, round(v["stall_Nm"], 2), "N m stall,", round(v["rpm0"]), "rpm no-load,", [(p["name"], p["rpm"]) for p in v["points"]], [p.get("gearbox_frac_of_stall") for p in v["points"]])
    print(json.dumps(out["shared_checks"], indent=1))
    print(json.dumps(out["decisions"], indent=1)[:3000])


def wrap(t, w=40):
    import textwrap
    return "\n".join(textwrap.wrap(t, w))


def figure(opts, rec):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    fig = plt.figure(figsize=(22, 13))
    gs = fig.add_gridspec(2, len(opts), height_ratios=(1.5, 1.0), hspace=0.02, wspace=0.05)
    fig.suptitle("Cephalo-2 revolver tool hand: how do we shrink it with printed parts and small stock motors?  (3D sketches to one scale, mm; z = 0 at the coupler's hand base)", fontsize=14)
    for i, o in enumerate(opts):
        ax = fig.add_subplot(gs[0, i], projection="3d")
        for p in o["scene"]:
            if p["t"] == "cyl":
                p0, p1 = np.array(p["p0"]), np.array(p["p1"]); d = p1 - p0; L = np.linalg.norm(d)
                if L < 1e-6:
                    continue
                w = d / L; a = np.array([1, 0, 0]) if abs(w[0]) < 0.9 else np.array([0, 1, 0])
                u = np.cross(w, a); u /= np.linalg.norm(u); v = np.cross(w, u)
                th = np.linspace(0, 2 * np.pi, 20)
                ring = lambda c: [c + p["r"] * (math.cos(t) * u + math.sin(t) * v) for t in th]
                r0, r1 = ring(p0), ring(p1)
                quads = [[r0[j], r0[j + 1], r1[j + 1], r1[j]] for j in range(len(th) - 1)]
                ax.add_collection3d(Poly3DCollection(quads, facecolor=p["c"], edgecolor="none", alpha=0.35 if p["c"] == COL["housing"] else 0.92))
            else:
                c, s = np.array(p["c"]), np.array(p["s"]) / 2
                V = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * s + c
                F = [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4], [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]]
                ax.add_collection3d(Poly3DCollection([[V[k] for k in f] for f in F], facecolor=p["col"], edgecolor="none", alpha=0.85))
        ax.set_xlim(-60, 60); ax.set_ylim(-60, 60); ax.set_zlim(-10, 210)
        ax.set_box_aspect((1, 1, 1.83), zoom=1.12); ax.view_init(18, -60)
        ax.set_title("%s  %s%s" % (o["key"], o["short"], "  (Recommended)" if o["key"] == rec else ""), fontsize=12, color="#1d6b3a" if o["key"] == rec else "black")
        ax.tick_params(labelsize=7)
    rows = [("Mass (g, est.)", lambda o: "%.0f" % o["mass_g"]),
            ("Tool tip from base (mm)", lambda o: "%.0f" % o["tool_tip_z"]),
            ("Body length (mm)", lambda o: "%.0f" % o["env_len"]),
            ("Widest reach from axis (mm)", lambda o: "%.0f" % o["env_r"]),
            ("Change from parked / tool to tool (s)", lambda o: "%.2f / %.2f" % (o["park_to_tool_s"], o["change_s"][1])),
            ("Motors (servos + N20)", lambda o: {"R0": "3 servos", "R1": "3 servos", "R2": "6 N20", "R3": "1 servo + 2 N20"}[o["key"]]),
            ("12 V stall current, all motors (A)", lambda o: "%.1f" % o["pin_stall_A"]),
            ("Moment at coupler, flat (N m)", lambda o: "%.2f" % o["moment_Nm"]),
            ("Main risk", lambda o: wrap(o["risk"]))]
    ax = fig.add_subplot(gs[1, :]); ax.axis("off")
    cells = [[f(o) for o in opts] for _, f in rows]
    tb = ax.table(cellText=cells, rowLabels=[r[0] for r in rows], colLabels=["%s %s" % (o["key"], o["short"]) for o in opts], loc="upper center", cellLoc="center")
    tb.auto_set_font_size(False); tb.set_fontsize(9); tb.scale(1, 2.0)
    for (r, c), cell in tb.get_celld().items():
        if r == len(rows):
            cell.set_height(cell.get_height() * 2.6)
    for j, o in enumerate(opts):
        if o["key"] == rec:
            for i in range(len(rows) + 1):
                tb[(i, j)].set_facecolor("#dff2e3")
    plt.tight_layout(rect=(0, 0, 1, 0.95))
    plt.savefig(os.path.join(HERE, "toolhand_revolver_shrink_study.png"), dpi=110)
    plt.close(fig)


def plots(opts, spin_cfgs):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 3, figsize=(20, 6))
    grp_col = {"printed": "#7a8aa0", "servo / motor": "#c2417a", "electronics": "#e0a030", "hardware": "#8fb7a5", "tools": "#d08a2c"}
    bottom = np.zeros(len(opts))
    for g, c in grp_col.items():
        v = np.array([o["mass_groups"].get(g, 0.0) for o in opts])
        ax[0].bar([o["key"] + " " + o["short"] for o in opts], v, bottom=bottom, color=c, label=g)
        bottom += v
    for i, o in enumerate(opts):
        ax[0].text(i, bottom[i] + 8, "%.0f g" % o["mass_g"], ha="center")
    ax[0].axhline(350, color="#a02020", ls="--", lw=1); ax[0].text(3.45, 336, "cap 350 g", ha="right", color="#a02020", fontsize=9)
    ax[0].set_ylabel("mass (g, est.)"); ax[0].set_title("Where the mass goes"); ax[0].set_ylim(0, 400); ax[0].legend(fontsize=8, ncol=5, loc="upper center")
    # spin torque-speed
    cols = {"ST3215": "#1f6f4a", "N20x2_150_5": "#a02020", "N20x4_100_3.5": "#2f6fb0", "N20x2_100_3.5": "#c9892b"}
    for k, v in spin_cfgs.items():
        T = np.linspace(0, v["stall_Nm"], 50)
        ax[1].plot(T, [fit_line(v["stall_Nm"], v["rpm0"], t) for t in T], color=cols[k], label="%s (stall %.2f N m)" % (v["label"], v["stall_Nm"]), lw=2)
    for p in REQ["spin_work_points"]:
        ax[1].plot(p["Nm"], p["rpm"], "k*", ms=11)
        ax[1].annotate(p["name"], (p["Nm"], p["rpm"]), textcoords="offset points", xytext=(6, 6), fontsize=8)
    ax[1].set_xlabel("torque at the barrel (N m)"); ax[1].set_ylabel("speed (rpm)"); ax[1].set_title("Spin: torque-speed lines vs the work points of the sim (stars)")
    ax[1].legend(fontsize=8); ax[1].set_xlim(0, 2.1); ax[1].set_ylim(0, 125)
    # times
    x = np.arange(len(opts)); w = 0.38
    ax[2].bar(x - w / 2, [o["park_to_tool_s"] for o in opts], w, label="from parked", color="#2e9c6a")
    ax[2].bar(x + w / 2, [o["change_s"][1] for o in opts], w, label="tool to tool", color="#3d7fd1")
    ax[2].axhline(REQ["change_target_s"], color="#a02020", ls="--", lw=1); ax[2].text(3.4, REQ["change_target_s"] + 0.03, "1 s target", ha="right", color="#a02020", fontsize=9)
    ax[2].set_xticks(x); ax[2].set_xticklabels([o["key"] + " " + o["short"] for o in opts]); ax[2].set_ylabel("tool change (s)"); ax[2].set_title("Tool change time"); ax[2].legend(fontsize=8)
    plt.tight_layout()
    plt.savefig(os.path.join(HERE, "toolhand_revolver_shrink_plots.png"), dpi=110)
    plt.close(fig)


if __name__ == "__main__":
    main()
