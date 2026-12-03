#!/usr/bin/env python3
"""Hippos-1 legs v3 (concept B + added DOFs), full assembly model rev A (2026-11-19).
Single source of the leg geometry: every part is a manifold3d solid, authored in the leg's REST frame (mm):
origin = pitch pivot, x forward, y outboard (left leg), z up, all segments hanging straight down (-z).
Joints are a tree of rotations about points in rest coordinates (NODES); Python (checks) and the viewer (JS) evaluate
the same tree.  Bought parts are drawn at their datasheet envelopes.
Layers along y at the pivot: motor 1 (pivot RS03 fore / RS06 hind) from -19 inboard | plate A -19..-13 | pulley / crank
-12..14 | plate B 15..21 | motor 2 (RS06) 21..70 | stub to the outboard yoke cheek 75..81.  The middle segment has one arm
each side of the upper segment (23..35 and -45..-33), because the belt and push rod run between the plates.
    python3 hippos_legs_cad.py -> legs_cad.json (tree, parts, masses)"""
import os, json, importlib.util, io, contextlib
import numpy as np
from manifold3d import Manifold

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("S", os.path.join(HERE, "legs_v3_study.py")); S = importlib.util.module_from_spec(spec)
with contextlib.redirect_stdout(io.StringIO()):
    spec.loader.exec_module(S)
O = S.OPT["B"]
D2R = np.pi / 180
SEG = 40

# ------------------------------------------------------------------ dimensions (mm)
LEG = {}
for name, key in (("fore", "front"), ("hind", "rear")):
    m = O["legs"][key]
    LEG[name] = dict(L1=m.l1 * 1e3, L2=m.l2 * 1e3, L3=m.l3 * 1e3, delta=m.delta / D2R,
                     pivot=np.array([O["pivot"][key][0] * 1e3, S.Y_TRACK * 1e3, O["pivot"][key][1] * 1e3]))
LEG["fore"]["LC"] = S.CARPUS * LEG["fore"]["L3"]          # elbow to carpus
RS06 = dict(r=44.0, t=49.0, m=0.621); RS03 = dict(r=53.0, t=56.0, m=0.880); RS02 = dict(r=39.25, t=45.5, m=0.405)
STS = dict(a=45.2, b=24.7, c=35.0, m=0.055)               # STS3215 case
Y_A, Y_B = (-19.0, -13.0), (15.0, 21.0)                   # the two plates of the upper segment
Y_M2 = (21.0, 70.0)
Y_CH_OUT = (75.0, 81.0)
Y_DRUM = (-31.0, -19.0)                                   # tendon drums (elbow / hock slaving), r 30
Y_ARM_O, Y_ARM_I = (23.0, 35.0), (-45.0, -33.0)           # humerus arms straddle the scapula (belt runs between the plates)
R_DRUM = 30.0
R_PLATE = 46.0
YAW_C = 138.0                                             # belt centres yaw hub to RS02 (28T : 56T, 2:1)
ABD_AX = np.array([-65.0, 22.0])                          # abduction axis (y, z) in rest coords, along x
X_LUG_F, X_LUG_R = (76.0, 84.0), (-192.0, -184.0)
BEAM_Y = (-88.0, -76.0)
ROCK_PIV = np.array([-310.0, -70.0])                      # sling rocker pivot (x, z), axis y (front only)
HOOF_H = 24.0                                             # ball centre above the sole
L_PAST, A_PAST = 40.0, 35.0                               # pastern length and its forward angle from the column


def stack_dims(a1):
    """Heights and widths that follow the pivot motor's size (RS06 r 44 / RS03 r 53)."""
    zf = max(R_PLATE, a1["r"]) + 2.0
    return dict(Z_FLANGE=(zf, zf + 4), Z_HUB=(zf + 4, zf + 40), Z_BELT=(zf + 14, zf + 32), Z_DECK=(zf + 41, zf + 47),
                Y_M1=(-19.0 - a1["t"], -19.0), Y_CH_IN=(-19.0 - a1["t"] - 7, -19.0 - a1["t"] - 1), BEAM_Z=(-a1["r"] - 26, -a1["r"] - 14))


# ------------------------------------------------------------------ solid helpers
def cyl_y(r, y0, y1, x=0.0, z=0.0, seg=SEG):
    return Manifold.cylinder(y1 - y0, r, r, seg).rotate([-90, 0, 0]).translate([x, y0, z])


def cyl_x(r, x0, x1, y=0.0, z=0.0, seg=SEG):
    return Manifold.cylinder(x1 - x0, r, r, seg).rotate([0, 90, 0]).translate([x0, y, z])


def cyl_z(r, z0, z1, x=0.0, y=0.0, seg=SEG, r1=None):
    return Manifold.cylinder(z1 - z0, r, r if r1 is None else r1, seg).translate([x, y, z0])


def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def hull(*ms):
    return Manifold.batch_hull(list(ms))


def union(ms):
    return Manifold.batch_boolean(list(ms), __import__("manifold3d").OpType.Add) if len(ms) > 1 else ms[0]


def rod(a, b, r, seg=20):
    a, b = np.asarray(a, float), np.asarray(b, float); d = b - a; L = np.linalg.norm(d); z = d / L
    t = np.cross(z, [0, 1, 0] if abs(z[1]) < 0.9 else [1, 0, 0]); t /= np.linalg.norm(t); s = np.cross(z, t)
    M = np.column_stack([t, s, z, a])
    return Manifold.cylinder(L, r, r, seg).transform(M)


def plate_y(pts, y0, y1):
    """Hull of y-cylinders: pts = [(x, z, r), ...]."""
    return hull(*[cyl_y(r, y0, y1, x, z) for x, z, r in pts])


def belt_loop(c1, r1, c2, r2, y0, y1, t=2.0):
    """Timing belt as the hull band around two pulleys (in the x-z plane), thickness t."""
    outer = hull(cyl_y(r1 + t, y0, y1, *c1), cyl_y(r2 + t, y0, y1, *c2))
    inner = hull(cyl_y(r1, y0 - 1, y1 + 1, *c1), cyl_y(r2, y0 - 1, y1 + 1, *c2))
    return outer - inner


def belt_loop_z(c1, r1, c2, r2, z0, z1, t=2.0):
    outer = hull(cyl_z(r1 + t, z0, z1, *c1), cyl_z(r2 + t, z0, z1, *c2))
    inner = hull(cyl_z(r1, z0 - 1, z1 + 1, *c1), cyl_z(r2, z0 - 1, z1 + 1, *c2))
    return outer - inner


def pd(z):
    return z * 5.0 / np.pi


COL = dict(pacf="#2c2f34", light="#dfe3e8", act="#17181a", servo="#2a5fb0", belt="#3b3b3b", steel="#9aa3ad", carbon="#22252a", tpu="#e08a2e",
           line="#2e9e5b", spring="#c9a227", hoof="#444a52", bearing="#b8c0c8", orange="#d4572a", gas="#7a8794", shell="#dfe5ec", pod="#c9d2dc", octo="#f0a060")


class Leg:
    """Collects parts: (name, node, group, colour, solid, printed, mass_kg or None)."""
    def __init__(s, kind):
        s.kind = kind; s.parts = []; s.struts = []; s.toggles = []; s.g = LEG[kind]

    def add(s, name, node, group, col, solid, printed=False, mass=None):
        s.parts.append(dict(name=name, node=node, group=group, col=COL[col], solid=solid, printed=printed, mass=mass))


def upper_stack(L, hip_act):
    """Yoke, motors, upper segment (scapula / femur) with its two plates, and the body-side yaw + abduction hardware."""
    g = L.g; L1 = g["L1"]; kind = L.kind
    a1 = hip_act; K = stack_dims(a1); L.K = K
    Z_FLANGE, Z_HUB, Z_BELT, Z_DECK, Y_M1, Y_CH_IN, BEAM_Z = (K[k] for k in ("Z_FLANGE", "Z_HUB", "Z_BELT", "Z_DECK", "Y_M1", "Y_CH_IN", "BEAM_Z"))
    # ---- yoke (rotates in yaw): flange, hub with the 56T pulley, two cheeks
    cheek = lambda y: hull(box(-32, 32, y[0], y[1], Z_FLANGE[0], Z_FLANGE[1]), cyl_y(24, y[0], y[1], 0, 0))
    yoke = union([cyl_z(44, *Z_FLANGE), box(-32, 32, Y_CH_IN[0], Y_CH_OUT[1], Z_FLANGE[0], Z_FLANGE[1]), cheek(Y_CH_IN), cheek(Y_CH_OUT),
                  cyl_z(41.9, *Z_HUB) - cyl_z(32.6, Z_HUB[0] + 4, Z_HUB[1] + 1)])
    yoke = yoke - cyl_y(12.6, Y_CH_OUT[0] - 1, Y_CH_OUT[1] + 1)                       # 6805 seat for the outboard stub
    L.add("yaw yoke + 56T hub", "yoke", "structure", "pacf", yoke, True)
    L.add("pivot motor " + ("RS03" if a1 is RS03 else "RS06"), "yoke", "actuators", "act", cyl_y(a1["r"], *Y_M1), mass=a1["m"])
    L.add("yaw bearings 2 x 61810", "cradle", "hardware", "bearing", cyl_z(32.5, Z_HUB[0] + 6, Z_HUB[0] + 13) + cyl_z(32.5, Z_HUB[0] + 26, Z_HUB[0] + 33) - cyl_z(25, Z_HUB[0] + 5, Z_HUB[0] + 34), mass=0.104)
    L.add("stub bearing 6805", "yoke", "hardware", "bearing", cyl_y(18.5, 75, 82) - cyl_y(12.5, 74, 83), mass=0.021)
    # ---- upper segment: plates A and B joined by edge webs, drum A, motor 2 on plate B with its stub
    re_ = 50.0
    if kind == "fore":      # belt between the plates: webs on both edges (the +x one only far from the pivot: it passes under the yaw hub)
        pts = [(0, 0, R_PLATE), (0, -L1, re_)]
        webs = [box(-50, -44, Y_A[0], Y_B[1], -L1 + 12, -52), box(44, 50, Y_A[0], Y_B[1], -L1 + 12, -100)]
    else:                   # push rod on the +x side, tibia folds to -x: one web, on the +x edge, outside the rod
        pts = [(0, 0, R_PLATE), (0, -L1, re_), (32, -62, 24), (32, -L1 + 14, 24)]
        webs = [box(50, 56, Y_A[0], Y_B[1], -L1 + 14, -62)]
    up = union([plate_y(pts, *Y_A), plate_y(pts, *Y_B)] + webs) - cyl_y(13, Y_B[0] - 1, Y_B[1] + 1) - cyl_y(18.5, Y_A[0] - 1, Y_B[1] + 1, 0, -L1)
    up = up + (cyl_y(R_DRUM, Y_DRUM[0], Y_DRUM[1] + 0.5, 0, -L1) - cyl_y(13.5, Y_DRUM[0] - 1, Y_DRUM[1] + 1, 0, -L1))     # tendon drum A, fixed to the upper segment
    L.add(("scapula" if kind == "fore" else "femur") + " (plates A + B, drum A)", "upper", "structure", "orange", up, True)
    L.add("joint motor RS06 (rides on the upper segment)", "upper", "actuators", "act", cyl_y(RS06["r"], *Y_M2) + cyl_y(12.5, 70, 81), mass=RS06["m"])
    # ---- cradle (rotates in abduction): fixed yaw spindle, deck, RS02 bracket, lugs to the abduction axis
    xr = -YAW_C; ya = ABD_AX[0]
    deck = hull(cyl_z(46, *Z_DECK), cyl_z(44, Z_DECK[0], Z_DECK[1], xr, 0))
    spindle = cyl_z(25, Z_HUB[0] + 4, Z_DECK[0] + 1) - cyl_z(19, Z_HUB[0] - 2, Z_DECK[1] + 1)
    lug = lambda xs: hull(box(xs[0], xs[1], ya - 14, ya + 14, Z_DECK[0], Z_DECK[1]), cyl_x(14, xs[0], xs[1], ya, ABD_AX[1]))
    arm_f = hull(box(X_LUG_F[0], X_LUG_F[1], ya - 14, ya + 14, *Z_DECK), box(0, 30, ya - 14, 0, *Z_DECK))
    arm_r = box(X_LUG_R[0], xr, ya - 14, 14, *Z_DECK)
    zr = Z_BELT[0] - 2                                                     # RS02 output face (pulley above it)
    rs02_ring = cyl_z(RS02["r"] + 5, zr - 6, zr, xr, 0) - cyl_z(RS02["r"] + 0.3, zr - 7, zr + 1, xr, 0)
    posts = [box(xr + sx * 29.5 - 4, xr + sx * 29.5 + 4, sy * 29.5 - 4, sy * 29.5 + 4, zr - 6, Z_DECK[0] + 1) for sx in (-1, 1) for sy in (-1, 1)]
    cradle = union([deck, spindle, lug(X_LUG_F), lug(X_LUG_R), arm_f, arm_r, rs02_ring] + posts)
    cradle = cradle - cyl_x(7.6, X_LUG_R[0] - 1, X_LUG_F[1] + 1, ya, ABD_AX[1])
    L.add("abduction cradle (deck, yaw spindle, lugs)", "cradle", "structure", "light", cradle, True)
    L.add("yaw motor RS02 (hung, output up)", "cradle", "actuators", "act", cyl_z(RS02["r"], zr - RS02["t"], zr, xr, 0), mass=RS02["m"])
    L.add("yaw pulley 28T", "cradle", "drive", "steel", cyl_z(pd(28) / 2, Z_BELT[0] - 1, Z_BELT[1] + 1, xr, 0), mass=0.03)
    L.add("yaw belt 5M 15 mm (28T : 56T)", "cradle", "drive", "belt", belt_loop_z((0, 0), pd(56) / 2, (xr, 0), pd(28) / 2, Z_BELT[0] + 1.5, Z_BELT[1] - 1.5), mass=0.03)
    # ---- carrier: two brackets on the body frame (abduction motor + rear journal, front journal).  No beam: anything
    # under or beside the stack is in the leg's way when it yaws inward.  The front sling rocker is not in this build.
    abd = RS06 if kind == "fore" else RS02
    xa0 = X_LUG_R[0] - 5 - abd["t"]
    rear = hull(cyl_x(abd["r"] + 3, xa0 - 8, xa0, ya, ABD_AX[1]), box(xa0 - 8, xa0, ya - 45, ya - 20, ABD_AX[1] - 30, ABD_AX[1] + 30))
    front = hull(cyl_x(13, X_LUG_F[1] + 2, X_LUG_F[1] + 12, ya, ABD_AX[1]), box(X_LUG_F[1] + 2, X_LUG_F[1] + 12, ya - 30, ya - 14, ABD_AX[1] - 12, ABD_AX[1] + 40))
    L.add("hip bracket, rear (abduction motor mount)", "rocker", "structure", "pacf", rear, True)
    L.add("hip bracket, front (journal)", "rocker", "structure", "pacf", front, True)
    L.add("abduction motor " + ("RS06" if abd is RS06 else "RS02"), "rocker", "actuators", "act", cyl_x(abd["r"], xa0, xa0 + abd["t"], ya, ABD_AX[1]), mass=abd["m"])
    L.add("abduction shaft 15 mm + 2 x 6802", "rocker", "hardware", "steel", cyl_x(7.5, X_LUG_R[0] - 5, X_LUG_F[1] + 6, ya, ABD_AX[1])
          - cyl_x(7.6, X_LUG_R[1] + 4, X_LUG_F[0] - 4, ya, ABD_AX[1]), mass=0.06)


def middle_arms(L, zS, zJ, tag, head_r):
    """Middle segment (humerus / tibia) as a shaft through the upper segment's bearings with one arm each side of it."""
    shaft = cyl_y(12.5, Y_ARM_I[0], Y_ARM_O[1], 0, zS)
    L.add(tag + " shaft 25 mm", "middle", "hardware", "steel", shaft, mass=0.09)
    for nm, yy in (("outer", Y_ARM_O), ("inner", Y_ARM_I)):
        arm = plate_y([(0, zS, 18), (0, zJ, 14)], *yy) - cyl_y(5.05, yy[0] - 1, yy[1] + 1, 0, zJ)
        L.add(f"{tag} arm, {nm}", "middle", "structure", "pacf", arm, True)


def column_head(zJ):
    """Head of the lower segment between the middle segment's arms: eye, drum B, neck."""
    h = union([cyl_y(16, -20.5, 21, 0, zJ), cyl_y(R_DRUM, Y_DRUM[0], -20.5, 0, zJ), hull(cyl_y(16, -13, 13, 0, zJ), box(-12, 12, -13, 13, zJ - 34, zJ - 24))])
    return h - cyl_y(5.05, -32, 22, 0, zJ)


def distal(L, node, z_top, length, tag):
    """Cannon + fetlock + pastern + ball-joint hoof below a joint at z_top; the column's ground point is z_top - length."""
    zF = z_top - length
    ball = np.array([0.0, 0.0, zF + HOOF_H])
    d = np.array([np.sin(A_PAST * D2R), 0.0, -np.cos(A_PAST * D2R)])
    fet = ball - L_PAST * d
    can = union([cyl_y(11, -7, 7, 0, z_top), box(-9, 9, -7, 7, z_top - 22, z_top), rod([0, 0, z_top - 15], fet + [0, 0, 20], 11), hull(cyl_y(10, -13, -8, fet[0], fet[2]), box(fet[0] - 9, fet[0] + 9, -13, -8, fet[2] + 8, fet[2] + 20)),
                 hull(cyl_y(10, 8, 13, fet[0], fet[2]), box(fet[0] - 9, fet[0] + 9, 8, 13, fet[2] + 8, fet[2] + 20)), box(fet[0] - 9, fet[0] + 9, -13, 13, fet[2] + 14, fet[2] + 22)])
    L.add(tag + " cannon (22 mm tube, fetlock fork)", node, "structure", "carbon", can, True)
    L.add(tag + " fetlock spring in the cannon", node, "hardware", "spring", rod(np.array([0, 0, z_top - 14]) * 0.75 + fet * 0.25, np.array([0, 0, z_top - 14]) * 0.3 + fet * 0.7, 7.5), mass=0.027)
    horn = fet - 20 * np.array([d[2] * -1, 0, d[0]]) * np.array([1, 0, 1])
    horn = fet + 20 * np.array([-np.cos(A_PAST * D2R), 0, -np.sin(A_PAST * D2R)])
    past = union([cyl_y(8, -7.5, 7.5, fet[0], fet[2]), rod(fet, ball, 7), rod(fet, horn, 4.5), Manifold.sphere(11, 32).translate(list(ball))])
    L.add(tag + " pastern (sesamoid horn, ball housing)", "pastern", "structure", "pacf", past, True)
    L.add(tag + " hoof ball joint SKF GE 8 E", "pastern", "hardware", "bearing", Manifold.sphere(8, 24).translate(list(ball)), mass=0.008)
    core = cyl_z(25, zF + 6, zF + 20, r1=21).translate([ball[0], 0, 0]) - Manifold.sphere(12, 32).translate(list(ball))
    L.add(tag + " hoof core", "hoof", "structure", "hoof", core, True)
    L.add(tag + " hoof shoe (TPU 95A)", "hoof", "structure", "tpu", cyl_z(26, zF, zF + 6).translate([ball[0], 0, 0]), True)
    L.add(tag + " hoof centring ring (TPU)", "hoof", "structure", "tpu", cyl_z(17, zF + 20, zF + 25).translate([ball[0], 0, 0]) - cyl_z(11.5, zF + 19, zF + 26).translate([ball[0], 0, 0]), True)
    return fet, ball, horn


def servo_box(x0, z_top, y0=-STS["c"] / 2, side=1):
    """STS3215 case standing along z on the +x (side=1) or -x face."""
    x1 = x0 + side * STS["b"]
    return box(min(x0, x1), max(x0, x1), y0, y0 + STS["c"], z_top - STS["a"], z_top)


def build_fore():
    L = Leg("fore"); g = L.g; L1, L2, LC, L3 = g["L1"], g["L2"], g["LC"], g["L3"]
    upper_stack(L, RS03)
    zS, zE, zC = -L1, -L1 - L2, -L1 - L2 - LC
    # shoulder drive: 36T on the joint motor, 54T on the humerus shaft, 25 mm 5M belt between the plates
    L.add("shoulder drive pulley 36T", "drive", "drive", "steel", cyl_y(pd(36) / 2, -12, 14) + cyl_y(12, 14, 21), mass=0.05)
    L.add("shoulder belt 5M 25 mm (36T : 54T)", "upper", "drive", "belt", belt_loop((0, 0), pd(36) / 2, (0, zS), pd(54) / 2, -11.5, 13.5), mass=0.06)
    L.add("shoulder bearings 2 x 6805", "upper", "hardware", "bearing", cyl_y(18.5, Y_A[0], Y_A[1]).translate([0, 0, zS]) + cyl_y(18.5, Y_B[0], Y_B[1]).translate([0, 0, zS]) - cyl_y(12.5, -20, 22, 0, zS), mass=0.042)
    L.add("shoulder pulley 54T", "middle", "drive", "steel", cyl_y(pd(54) / 2, -12, 14, 0, zS), mass=0.09)
    middle_arms(L, zS, zE, "humerus", 18)
    L.add("carpus servo STS3215 (on the humerus)", "middle", "actuators", "servo", box(-STS["c"] / 2, STS["c"] / 2, Y_ARM_O[1], Y_ARM_O[1] + STS["b"], zS - 54 - STS["a"], zS - 54), mass=STS["m"])
    L.add("carpus release cable", "middle", "drive", "line", rod([0, 40, zS - 99], [0, 22, zE], 1.0, 8))
    # tendon pair along the humerus: drum A (scapula) to drum B (column), uncrossed so the column stays parallel to the scapula
    L.add("elbow tendons Dyneema 3 mm (parallel pair)", "middle", "drive", "line",
          union([rod([sx * R_DRUM, y, zS], [sx * R_DRUM, y, zE], 1.5, 8) for sx, y in ((1, -28), (-1, -22))]), mass=0.004)
    fa = union([column_head(zE), rod([0, 0, zE - 28], [0, 0, zC + 18], 11), hull(box(-11, 11, -13, -8, zC + 12, zC + 24), cyl_y(11, -13, -8, 0, zC)),
                hull(box(-11, 11, 8, 13, zC + 12, zC + 24), cyl_y(11, 8, 13, 0, zC)), box(-11, 11, -13, 13, zC + 16, zC + 26)])
    L.add("forearm (elbow head, drum B, carpus fork)", "lower", "structure", "carbon", fa, True)
    L.add("elbow pin 10 mm + 2 x 6802", "lower", "hardware", "steel", cyl_y(5, Y_ARM_I[0], Y_ARM_O[1], 0, zE), mass=0.05)
    L.add("fetlock servo STS3215 (on the forearm)", "lower", "actuators", "servo", servo_box(12, zE - 45, side=1), mass=STS["m"])
    L.add("fetlock flexor line (to the carpus axis)", "lower", "drive", "line", rod([24, 0, zE - 90], [0, 0, zC], 1.0, 8))
    L.add("carpus pin 10 mm + 2 x 6800", "lower", "hardware", "steel", cyl_y(5, -13, 13, 0, zC), mass=0.03)
    fet, ball, horn = distal(L, "cannon", zC, L3 - LC, "fore")
    L.struts.append(dict(name="shoulder gas spring", a=("upper", [-30, 42, zS + 70]), b=("middle", [-12, 42, zS - 28]), r=6, col=COL["gas"]))
    L.struts.append(dict(name="fetlock flexor line", a=("cannon", [0, 0, zC]), b=("pastern", [float(v) for v in horn]), r=1.0, col=COL["line"]))
    L.toggles.append(dict(name="carpus toggle strut", a=("lower", [-6, 0, zC + 34]), b=("cannon", [-6, 0, zC - 34]), l=34.3, r=3.5, col="#c0392b", axis=[0, 1, 0], side=-1))
    L.joints = dict(zS=zS, zE=zE, zC=zC, fet=fet, ball=ball)
    return L


def build_hind():
    L = Leg("hind"); g = L.g; L1, L2, L3 = g["L1"], g["L2"], g["L3"]
    upper_stack(L, RS06)
    zS, zH = -L1, -L1 - L2
    # stifle drive: 1:1 parallelogram push rod, cranks 40 mm between the plates.  Rest crank direction: perpendicular to the femur at q1 = 110 deg
    a0 = -110.0 * D2R
    c0 = 40.0 * np.array([np.cos(a0), 0.0, -np.sin(a0)])
    crank = lambda z: hull(cyl_y(14, -12, -2, 0, z), cyl_y(7, -12, -2, c0[0], z + c0[2])) + cyl_y(4, -12, 11, c0[0], z + c0[2])
    L.add("stifle drive crank 40 mm", "drive", "drive", "steel", crank(0.0) + cyl_y(10, -2, 21), mass=0.05)
    L.add("stifle push rod 10 x 8 carbon", "rodn", "drive", "carbon", rod(c0 + [0, 6, 0], c0 + [0, 6, zS], 5), mass=0.03)
    L.add("stifle bearings 2 x 6805", "upper", "hardware", "bearing", cyl_y(18.5, Y_A[0], Y_A[1]).translate([0, 0, zS]) + cyl_y(18.5, Y_B[0], Y_B[1]).translate([0, 0, zS]) - cyl_y(12.5, -20, 22, 0, zS), mass=0.042)
    L.add("stifle driven crank 40 mm", "middle", "drive", "steel", crank(zS), mass=0.04)
    middle_arms(L, zS, zH, "tibia", 18)
    L.add("fetlock servo STS3215 (on the tibia)", "middle", "actuators", "servo", box(-STS["c"] / 2, STS["c"] / 2, Y_ARM_O[1], Y_ARM_O[1] + STS["b"], zS - 54 - STS["a"], zS - 54), mass=STS["m"])
    L.add("fetlock flexor line (to the hock axis)", "middle", "drive", "line", rod([0, 40, zS - 99], [0, 22, zH], 1.0, 8))
    L.add("hock tendons Dyneema 3 mm (parallel pair)", "middle", "drive", "line",
          union([rod([sx * R_DRUM, y, zS], [sx * R_DRUM, y, zH], 1.5, 8) for sx, y in ((1, -28), (-1, -22))]), mass=0.004)
    L.add("hock head (eye, drum B)", "lower", "structure", "carbon", column_head(zH), True)
    L.add("hock pin 10 mm + 2 x 6800", "lower", "hardware", "steel", cyl_y(5, Y_ARM_I[0], Y_ARM_O[1], 0, zH), mass=0.04)
    fet, ball, horn = distal(L, "lower", zH - 28, L3 - 28, "hind")
    L.struts.append(dict(name="stifle gas spring", a=("upper", [30, 42, zS + 70]), b=("middle", [12, 42, zS - 28]), r=6, col=COL["gas"]))
    L.struts.append(dict(name="fetlock flexor line", a=("lower", [0, 0, zH]), b=("pastern", [float(v) for v in horn]), r=1.0, col=COL["line"]))
    L.joints = dict(zS=zS, zH=zH, fet=fet, ball=ball, c0=c0)
    return L


# ------------------------------------------------------------------ joint tree (same for Python and the viewer)
# node: (parent, origin in rest coords, axis, {param: coefficient}, constant deg).  Angles in degrees.
def tree(kind, L):
    g = LEG[kind]; j = L.joints
    fore = kind == "fore"
    N = {
        "rocker": ("leg", [ROCK_PIV[0], 0, ROCK_PIV[1]], "y", {"sling": 1.0}, 0.0),
        "cradle": ("rocker", [0, ABD_AX[0], ABD_AX[1]], "x", {"abd": 1.0}, 0.0),
        "yoke": ("cradle", [0, 0, 0], "z", {"yaw": 1.0}, 0.0),
        "upper": ("yoke", [0, 0, 0], "y", {"q0": -1.0}, 0.0),
        "drive": ("upper", [0, 0, 0], "y", {"q1": 1.5 if fore else 1.0}, 0.0),
        "middle": ("upper", [0, 0, j["zS"]], "y", {"q1": 1.0}, 0.0),
        "lower": ("middle", [0, 0, j["zE"] if fore else j["zH"]], "y", {"q1": -1.0}, -g["delta"]),
    }
    last = "lower"
    if fore:
        N["cannon"] = ("lower", [0, 0, j["zC"]], "y", {"fold": 1.0}, 0.0); last = "cannon"
    else:
        N["rodn"] = ("drive", [float(j["c0"][0]), 0, float(j["c0"][2])], "y", {"q1": -1.0}, 0.0)
    N["pastern"] = (last, [float(j["fet"][0]), 0, float(j["fet"][2])], "y", {"fet": 1.0}, 0.0)
    N["hoofp"] = ("pastern", [float(j["ball"][0]), 0, float(j["ball"][2])], "y", {"hp": 1.0}, 0.0)
    N["hoof"] = ("hoofp", [float(j["ball"][0]), 0, float(j["ball"][2])], "x", {"hr": 1.0}, 0.0)
    return N


def rot(axis, deg):
    a = deg * D2R; c, s = np.cos(a), np.sin(a)
    R = {"x": [[1, 0, 0], [0, c, -s], [0, s, c]], "y": [[c, 0, s], [0, 1, 0], [-s, 0, c]], "z": [[c, -s, 0], [s, c, 0], [0, 0, 1]]}[axis]
    M = np.eye(4); M[:3, :3] = R
    return M


def fk(N, p):
    """Node -> 4x4 (rest coords to leg coords) for the parameter dict p (deg)."""
    T = {"leg": np.eye(4)}
    def get(n):
        if n in T:
            return T[n]
        par, o, ax, coef, const = N[n]
        ang = const + sum(c * p.get(k, 0.0) for k, c in coef.items())
        A = np.eye(4); A[:3, 3] = o; B = np.eye(4); B[:3, 3] = -np.asarray(o, float)
        T[n] = get(par) @ A @ rot(ax, ang) @ B
        return T[n]
    for n in N:
        get(n)
    return T


def mesh_of(m):
    me = m.to_mesh()
    return np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts)


FORE, HIND = build_fore(), build_hind()
TREE = {"fore": tree("fore", FORE), "hind": tree("hind", HIND)}
STAND = {}
for kind, key in (("fore", "front"), ("hind", "rear")):
    m = O["legs"][key]; q = m.ik(O["x0"][key], -O["pivot"][key][1]) / D2R
    STAND[kind] = dict(q0=float(q[0]), q1=float(q[1]))

PRINT_RHO, PRINT_FILL = 1.20e-6, 0.55                       # kg/mm3 PA-CF; printed parts as shells + infill (est.)


def masses(L):
    rows = []
    for p in L.parts:
        v = p["solid"].volume()
        m = p["mass"] if p["mass"] is not None else (v * PRINT_RHO * PRINT_FILL if p["printed"] else 0.0)
        rows.append((p["name"], p["node"], bool(p["printed"]), round(v / 1e3, 1), round(m, 3)))
    return rows


if __name__ == "__main__":
    out = {}
    for L in (FORE, HIND):
        rows = masses(L); bad = [p["name"] for p in L.parts if p["solid"].is_empty() or (p["printed"] and len(p["solid"].decompose()) != 1)]
        tot = sum(r[4] for r in rows) + 0.045 + 0.055             # gas spring, toggle / lines / fasteners (est.)
        below = sum(r[4] for r in rows if r[1] in ("upper", "drive", "middle", "lower", "cannon", "pastern", "hoof", "hoofp", "rodn"))
        out[L.kind] = dict(parts=rows, total=round(tot, 3), swinging=round(below, 3), not_single_body=bad)
        print(L.kind, "parts", len(rows), "total %.2f kg, pitching with the leg %.2f kg" % (tot, below), "not single body:", bad)
        for r in rows:
            print("   %-52s %-8s %s %7.1f cm3 %6.0f g" % (r[0], r[1], "P" if r[2] else " ", r[3], r[4] * 1e3))
    out["four_legs"] = round(2 * out["fore"]["total"] + 2 * out["hind"]["total"], 2)
    print("four legs with yaw, abduction, carriers:", out["four_legs"], "kg")
    json.dump(out, open(os.path.join(HERE, "legs_cad.json"), "w"), indent=1)
