"""Hand-prop (four scale-blade fingers on a 10 in rotor): true-solid CAD, single source of truth for the printed parts.
Dimensions shared with the grasp simulation come from scaleblade.P.  All mm.

Pod frame: z = 0 is the top face of the motor bell (prop seat), +z = thrust = grip side, rotor axis = z.
Motor: 2807 class, body dia 34 x 20.5, M5 shaft 15 mm exposed, 4 x M3 on a 19 mm circle (Hobbywing XRotor 2807 data).
Blade k: lag pin (4 mm stainless tube) at r 20, azimuth AZ[k].  Lag frame G: origin on the pin axis at z = Z_R, x radial.
Chain frame C: origin on the first knuckle pin axis (G x = X0), x along the span, y along the chord (leading edge +y),
z = blade normal (front = grip face); C is pitched PITCH deg about its x axis.  Knuckle pins lie along y at C x = j * PJ.
Scale j (1..NJ) turns about knuckle pin j-1 toward +z by up to TH_MAX.
"""
import os
import numpy as np
import manifold3d as mf
import trimesh
import scaleblade as S

P = S.P
R_PIN, R_TIP, AZ, LAGS = P["R_PIN"], P["R_TIP"], P["AZ"], P["LAGS"]
PITCH, TH_MAX = P["PITCH"], P["TH_MAX"]
X0 = P["JOINTS"][0] - R_PIN                   # lag pin -> first knuckle pin (12.0)
PJ = P["JOINTS"][1] - P["JOINTS"][0]          # knuckle pitch (9.5)
NJ = len(P["JOINTS"])                         # 10 knuckles, 10 scales
L_TIP = R_TIP - P["JOINTS"][-1]               # tip scale length (11.0)
ZD = P["SPINE_IN"]                            # knuckle pin axis above the back face (1.6)
D_KN = 1.0                                    # knuckle pin: 1.0 mm music wire
D_CORD = 1.7                                  # two ligament cords (1.5 mm Dyneema) outside the knuckle pins, see yc()
TONGUE_T, TONGUE_L = 0.6, 3.2
Z_R = 4.5                                     # lag-grip mid height
Z_DOWEL = Z_R - 0.8                           # knuckle pin line height (pod z) at the root
PLATE_LO, SLOT, PLATE_UP = (0.0, 2.0), (2.0, 7.0), (7.0, 9.2)
DISC_R, LOBE_R, CORE_R = 16.5, 5.0, 10.5
EYE_R, EYE_H = 4.7, 4.8
TUBE_OD, TUBE_ID, TUBE_Z = 4.0, 3.0, (0.0, 11.0)
BELL_R, BELL_Z, SHAFT_R, SHAFT_Z = 17.0, (-20.5, 0.0), 2.5, 15.0
NUT_Z = (9.2, 13.2)
RAIL_X, RAIL_L, RAIL_R = P["RAIL_X"], P["RAIL_L"], P["RAIL_R"]
RAIL_Z = Z_R + P["RAIL_Z"]                    # 15.5
LUG_L, LUG_W = 8.0, 3.0                       # tail lug on the grip eye (lag stops, spring hook)
POST_R, POST_D, POST_OFF = 1.5, 6.5, 3.0      # lag stop posts
GUIDE_R, GUIDE_AZ = 21.0, [70.0, -70.0, 110.0, 250.0]      # short ring-locating pins (2 mm dowels)
RING = dict(ri=18.0, ro=24.5, h=5.0, flange_ro=29.0, flange_t=2.0, z_top=-5.5, travel=30.0, half_span=78.0)
FORK = dict(ri=26.0, ro=34.0, t=3.0, gap=1.0, arm_r=42.0, rod_y=12.0, rod_d=3.0)


# ------------------------------------------------------------------ helpers
def cyl(p0, p1, r, n=32):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0; L = np.linalg.norm(d); z = d / L
    ref = np.array([1.0, 0, 0]) if abs(z[0]) < 0.9 else np.array([0, 1.0, 0])
    x = ref - z * (ref @ z); x /= np.linalg.norm(x)
    R = np.stack([x, np.cross(z, x), z], 1)
    return mf.Manifold.cylinder(L, r, r, n).transform(np.column_stack([R, p0]).tolist())


def box(lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    return mf.Manifold.cube((hi - lo).tolist()).translate(lo.tolist())


def rot(axis, deg):
    a = np.asarray(axis, float); a /= np.linalg.norm(a); t = np.radians(deg)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * K @ K


def T(R=np.eye(3), t=(0, 0, 0)):
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = t
    return M


def app(m, M):
    return m.transform(np.asarray(M)[:3].tolist())


def sector(ri, ro, a0, a1, z0, z1, n=48):
    """Annular sector (degrees), built from a polygon."""
    a = np.radians(np.linspace(a0, a1, n))
    pts = np.concatenate([np.stack([ro * np.cos(a), ro * np.sin(a)], 1), np.stack([ri * np.cos(a[::-1]), ri * np.sin(a[::-1])], 1)])
    return mf.Manifold.extrude(mf.CrossSection([pts.tolist()]), z1 - z0).translate([0, 0, z0])


def chord(r):
    return S.chord(r, P)


def thick(r):
    return S.thick(r, P)


# ------------------------------------------------------------------ blade section and scales (chain frame C / scale frame)
def section(r, n=7):
    """Blade section polygon (y, z) at radius r: flat back at z = -ZD, flat top from 10 % to the nose, round leading edge
    (+y), 1.2 mm trailing edge.  Convex."""
    c, t = chord(r), thick(r)
    top = t - ZD
    pts = [(-c / 2, -ZD), (-c / 2, -ZD + 1.2), (-0.4 * c, top), (c / 2 - t / 2 - 0.01, top)]
    for a in np.linspace(90, -90, n)[1:]:                       # leading-edge round
        rr = t / 2
        pts.append((c / 2 - rr + rr * np.cos(np.radians(a)), -ZD + rr + rr * np.sin(np.radians(a))))
    return np.array(pts)


def slab(x0, x1, r0, r1):
    s0, s1 = section(r0), section(r1)
    pts = np.concatenate([np.column_stack([np.full(len(s0), x0), s0]), np.column_stack([np.full(len(s1), x1), s1])])
    return mf.Manifold.hull_points(pts.tolist())


def yc(r):
    """Half spacing of the two ligament cords at radius r (they sit 1.9 mm in from the chord ends)."""
    return 0.5 * chord(r) - 1.9


def kn_len(r):
    """Knuckle pin length at radius r: fills the width between the cords."""
    return 2 * yc(r) - 2.4


def end_cuts(body, x_in, x_out, r_in, r_out, inboard=True, outboard=True):
    """Knuckle features at the ends of a piece whose knuckle pins are at x_in / x_out."""
    big = 40.0
    if inboard:
        # front relief: everything inboard of the plane through the pin axis sloped TH_MAX/2 away from the joint
        cut = app(box([-big, -big, 0], [0, big, big]), T(rot([0, 1, 0], TH_MAX / 2 + 0.25)))
        body -= app(cut, T(t=[x_in, 0, 0]))
        body -= box([x_in - big, -big, -big], [x_in + 0.15, big, 0.0])                 # 0.3 mm gap behind the pin axis
        kl = kn_len(r_in)
        body -= cyl([x_in, -kl / 2 - 0.2, 0], [x_in, kl / 2 + 0.2, 0], D_KN / 2 + 0.05, 20)
        body -= box([x_in - 1, -(yc(r_in) - 1.3), -ZD - 1], [x_in + TONGUE_L + 0.4, yc(r_in) - 1.3, -ZD + TONGUE_T + 0.05])   # tongue pocket
    if outboard:
        cut = app(box([0, -big, 0], [big, big, big]), T(rot([0, 1, 0], -TH_MAX / 2 - 0.25)))
        body -= app(cut, T(t=[x_out, 0, 0]))
        body -= box([x_out - 0.15, -big, -big], [x_out + big, big, 0.0])
        kl = kn_len(r_out)
        body -= cyl([x_out, -kl / 2 - 0.2, 0], [x_out, kl / 2 + 0.2, 0], D_KN / 2 + 0.05, 20)
        body += box([x_out - 1.0, -(yc(r_out) - 1.6), -ZD], [x_out + TONGUE_L, yc(r_out) - 1.6, -ZD + TONGUE_T])            # back-stop tongue
    return body


def cord_holes(body, x0, x1, r0, r1):
    """Two straight cord holes that follow the chord taper (r0, r1 = blade radius at x0, x1)."""
    for sy in (-1, 1):
        a = np.array([x0, sy * yc(r0), 0.0]); b = np.array([x1, sy * yc(r1), 0.0]); d = (b - a) / np.linalg.norm(b - a)
        body -= cyl(a - d * 1.5, b + d * 1.5, D_CORD / 2, 16)
    return body


def fence_h(r):
    return float(np.interp(r, [R_PIN, R_TIP], P["FENCE"]))


def fence(body, xm, r, hole=True):
    """Tendon guide: a post on the front face at the trailing side with a 1.3 mm hole along the span."""
    c, t = chord(r), thick(r)
    y = -0.5 * c + 1.5
    zt = t - ZD
    h = fence_h(r)
    post = box([xm - 1.5, y - 1.3, zt - 2.0], [xm + 1.5, y + 1.3, zt + h + 1.2])
    body += post
    if hole:
        body -= cyl([xm - 3, y, zt + h], [xm + 3, y, zt + h], 0.65, 14)
    return body


def pad_h(r):
    return float(np.interp(r, [R_PIN, R_TIP], P["PAD_H"]))


def pad_span(L, r, last=False):
    """x-range of the pad on a scale of length L: cut back at the knuckles so neighbouring pads clear at the curl stop."""
    m = (thick(r) - ZD + pad_h(r)) * np.tan(np.radians(TH_MAX / 2)) + 0.2
    return m, (L - 1.0 if last else L - m)


def pad_recess(body, x0, x1, r, last=False):
    c, t = chord(r), thick(r)
    a, b = pad_span(x1 - x0, r, last)
    return body - box([x0 + a - 0.15, -0.31 * c - 0.15, t - ZD - 0.4], [x0 + b + 0.15, 0.41 * c + 0.15, t - ZD + 2])


def pad(j):
    """TPU finger pad for scale j (scale frame): sits 0.4 mm into the recess, cord tunnel 1.2 mm below its top."""
    last = j == NJ
    L = L_TIP if last else PJ
    r0 = P["JOINTS"][j - 1]; r = r0 + L / 2
    c, t, ph = chord(r), thick(r), pad_h(r)
    a, b = pad_span(L, r, last)
    zf = t - ZD
    body = box([a, -0.31 * c, zf - 0.4], [b, 0.41 * c, zf + ph])
    yc = -0.105 * c
    body -= cyl([a - 1, yc, zf + ph - 1.2], [b + 1, yc, zf + ph - 1.2], 0.7, 14)
    for yy in (-0.2 * c, 0.15 * c):                               # two shallow grooves leave three grip ridges
        body -= box([a - 1, yy - 0.6, zf + ph - 0.5], [b + 1, yy + 0.6, zf + ph + 1])
    return body


def scale(j):
    """Scale j (1..NJ) in its own frame: origin on its inboard knuckle pin."""
    last = j == NJ
    L = L_TIP if last else PJ
    r0 = P["JOINTS"][j - 1]; r1 = r0 + L
    body = slab(0.0, L, r0, r1)
    body = end_cuts(body, 0.0, L, r0, r1, inboard=True, outboard=not last)
    body = cord_holes(body, 0.0, L, r0, r1)
    body = pad_recess(body, 0.0, L, 0.5 * (r0 + r1), last)
    if last:                                                    # knot pockets for the two ligament cords
        for sy in (-1, 1):
            body -= cyl([L - 2.6, sy * yc(r1), 0], [L + 1, sy * yc(r1), 0], 1.7, 16)
    return body


def grip():
    """Root grip in the lag frame G (origin on the lag pin axis at Z_R)."""
    eye = cyl([0, 0, -EYE_H / 2], [0, 0, EYE_H / 2], EYE_R, 40)
    lug = box([-LUG_L, -LUG_W / 2, -EYE_H / 2], [0, LUG_W / 2, EYE_H / 2])
    # pitched block from G x = 5.3 to the first knuckle pin, built in the chain frame
    xb = 5.3 - X0
    blk = slab(xb, 0.0, R_PIN + 5.3, R_PIN + X0)
    blk = end_cuts(blk, xb, 0.0, R_PIN + 5.3, R_PIN + X0, inboard=False, outboard=True)
    blk = cord_holes(blk, xb + 2.4, 0.0, R_PIN + 7.7, R_PIN + X0)
    for sy in (-1, 1):                                          # knot pockets, open to the back
        blk -= box([xb + 0.8, sy * yc(R_PIN + 7.7) - 1.7, -ZD - 1], [xb + 3.4, sy * yc(R_PIN + 7.7) + 1.7, 1.7])
    web = box([3.0, -4.0, -EYE_H / 2], [6.6, 4.0, EYE_H / 2])   # joins the eye to the pitched block
    g = eye + lug + web + app(blk, chain_in_G())
    g -= cyl([0, 0, -5], [0, 0, 5], TUBE_OD / 2 + 0.08, 32)
    g -= cyl([-LUG_L + 1.3, -3, 0], [-LUG_L + 1.3, 3, 0], 0.6, 12)     # spring hook hole
    return g


def chain_in_G():
    return T(rot([1, 0, 0], PITCH), [X0, 0, Z_DOWEL - Z_R])


# ------------------------------------------------------------------ kinematics
def G_frame(k, lag_deg):
    a = np.radians(AZ[k])
    pin = np.array([R_PIN * np.cos(a), R_PIN * np.sin(a), Z_R])
    return T(rot([0, 0, 1], AZ[k] + lag_deg), pin)


def scale_frames(k, lag_deg, curl):
    """Pod-frame transforms of scales 1..NJ for joint angles curl (deg, scalar or list of NJ)."""
    th = np.broadcast_to(np.asarray(curl, float), (NJ,))
    M = G_frame(k, lag_deg) @ chain_in_G()
    out = []
    for j in range(NJ):
        M = M @ T(rot([0, -1, 0], th[j]), [0 if j == 0 else PJ, 0, 0])
        out.append(M.copy())
    return out


# ------------------------------------------------------------------ hub, saddle, rings, forks, stand
def stop_posts(k):
    """Two lag stop posts for blade k (pod frame xy): at lag 0 and at lag LAGS[k]."""
    L = LAGS[k]; a = np.radians(AZ[k])
    pin = np.array([R_PIN * np.cos(a), R_PIN * np.sin(a)])
    out = []
    for lam, s in ((0.0, -np.sign(L)), (L, np.sign(L))):       # s = +1 blocks increasing lag
        Rm = rot([0, 0, 1], AZ[k] + lam)[:2, :2]
        out.append(pin + Rm @ np.array([-POST_D, 0]) + s * (Rm @ np.array([0, -POST_OFF])))
    return out


def hub_lower():
    h = cyl([0, 0, PLATE_LO[0]], [0, 0, PLATE_LO[1]], DISC_R, 64) + cyl([0, 0, PLATE_LO[1] - 0.1], [0, 0, SLOT[1]], CORE_R, 48)
    for k in range(4):
        a = np.radians(AZ[k]); p = [R_PIN * np.cos(a), R_PIN * np.sin(a)]
        h += cyl([*p, PLATE_LO[0]], [*p, PLATE_LO[1]], LOBE_R, 32)
        for q in stop_posts(k):
            h += cyl([*q, PLATE_LO[1] - 0.1], [*q, SLOT[1]], POST_R, 16)
            h += cyl([*q, PLATE_LO[0]], [*q, PLATE_LO[1]], 3.0, 20)          # foot pad under the post, joined to the pin lobe
    for az in GUIDE_AZ:
        a = np.radians(az); p = [GUIDE_R * np.cos(a), GUIDE_R * np.sin(a)]
        h += cyl([*p, -5.0], [*p, PLATE_LO[1]], 3.2, 24)
        h += app(box([14.0, -2.5, PLATE_LO[0]], [GUIDE_R, 2.5, PLATE_LO[1]]), T(rot([0, 0, 1], az)))      # bridge from the disc to the pin boss
    h -= cyl([0, 0, -1], [0, 0, 12], SHAFT_R + 0.1, 32)
    for k in range(4):
        a = np.radians(AZ[k]); p = [R_PIN * np.cos(a), R_PIN * np.sin(a)]
        h -= cyl([*p, -1], [*p, 12], TUBE_OD / 2 - 0.02, 24)
    for az in GUIDE_AZ:
        a = np.radians(az); p = [GUIDE_R * np.cos(a), GUIDE_R * np.sin(a)]
        h -= cyl([*p, -6], [*p, 1.2], 0.98, 16)                 # press fit for 2 mm dowels
    for sy in (-1, 1):
        h -= cyl([0, sy * 7.5, 2.5], [0, sy * 7.5, 12], 0.8, 12)  # M2 self-tapping pilot (saddle + upper plate screws)
    return h


def hub_upper():
    h = cyl([0, 0, PLATE_UP[0]], [0, 0, PLATE_UP[1]], DISC_R, 64)
    for k in range(4):
        a = np.radians(AZ[k]); p = [R_PIN * np.cos(a), R_PIN * np.sin(a)]
        h += cyl([*p, PLATE_UP[0]], [*p, PLATE_UP[1]], LOBE_R, 32)
    h -= cyl([0, 0, 0], [0, 0, 12], SHAFT_R + 0.1, 32)
    for k in range(4):
        a = np.radians(AZ[k]); p = [R_PIN * np.cos(a), R_PIN * np.sin(a)]
        h -= cyl([*p, 0], [*p, 12], TUBE_OD / 2 - 0.02, 24)
    for sy in (-1, 1):
        h -= cyl([0, sy * 7.5, 0], [0, sy * 7.5, 12], 1.15, 12)
    return h


def saddle():
    s = cyl([0, 0, PLATE_UP[1]], [0, 0, PLATE_UP[1] + 2.0], 11.0, 48) - cyl([0, 0, 0], [0, 0, 20], 5.6, 32)
    for sx in (-1, 1):
        s += cyl([sx * RAIL_X, -RAIL_L, RAIL_Z], [sx * RAIL_X, RAIL_L, RAIL_Z], RAIL_R, 24)
        for sy in (-1, 1):
            s += box([sx * RAIL_X - 1.6, sy * 5.5 - 1.6, PLATE_UP[1] + 0.5], [sx * RAIL_X + 1.6, sy * 5.5 + 1.6, RAIL_Z])
    for sy in (-1, 1):
        s -= cyl([0, sy * 7.5, 0], [0, sy * 7.5, 30], 1.15, 12)
    return s


def half_ring(side):
    """Rotating cord half-ring; side +1 = pair A (+x), -1 = pair B.  Modelled with its top at z = 0."""
    c = 0.0 if side > 0 else 180.0
    hs = RING["half_span"]
    r = sector(RING["ri"], RING["ro"], c - hs, c + hs, -RING["h"], 0.0)
    r += sector(RING["ro"] - 0.5, RING["flange_ro"], c - hs, c + hs, -RING["h"], -RING["h"] + RING["flange_t"])
    for k in range(4):
        if np.cos(np.radians(AZ[k] - c)) > 0:
            a = np.radians(AZ[k]); p = [R_PIN * np.cos(a), R_PIN * np.sin(a)]
            r -= cyl([*p, -10], [*p, 1], 0.7, 12)               # tendon
            r -= cyl([*p, -10], [*p, -2.2], 1.7, 16)            # knot pocket
    for az in GUIDE_AZ:
        if np.cos(np.radians(az - c)) > 0:
            a = np.radians(az); p = [GUIDE_R * np.cos(a), GUIDE_R * np.sin(a)]
            r -= cyl([*p, -10], [*p, 1], 1.12, 16)
    return r


def fork(side):
    """Stationary pull fork half, modelled with the ring top at z = 0 (so it rides gap above the flange)."""
    c = 0.0 if side > 0 else 180.0
    z0 = -RING["h"] + RING["flange_t"] + FORK["gap"]
    f = sector(FORK["ri"], FORK["ro"], c - 68, c + 68, z0, z0 + FORK["t"])
    lip = sector(RING["flange_ro"] + 0.8, FORK["ro"], c - 68, c + 68, -RING["h"] - 1.0, z0 + 0.1)
    arm = box([FORK["ro"] - 3, -FORK["rod_y"] - 4.5, z0], [FORK["arm_r"] + 4.5, FORK["rod_y"] + 4.5, z0 + FORK["t"]])
    bush = mf.Manifold()
    for sy in (-1, 1):
        bush += cyl([FORK["arm_r"], sy * FORK["rod_y"], z0 - 9.0], [FORK["arm_r"], sy * FORK["rod_y"], z0 + FORK["t"]], 3.6, 24)
    tab = box([FORK["arm_r"] - 2.5, -2.5, z0 - 9.0], [FORK["arm_r"] + 2.5, 2.5, z0])
    part = arm + bush + tab
    for sy in (-1, 1):
        part -= cyl([FORK["arm_r"], sy * FORK["rod_y"], z0 - 12], [FORK["arm_r"], sy * FORK["rod_y"], z0 + 6], FORK["rod_d"] / 2 + 0.12, 20)
    part -= cyl([FORK["arm_r"], -4, z0 - 6.0], [FORK["arm_r"], 4, z0 - 6.0], 1.05, 14)        # M2 clevis pin for the pull rod
    if side < 0:
        part = app(part, T(rot([0, 0, 1], 180)))
    return f + lip + part


def bench_stand():
    """Bench stand: motor plate (4 x M3 on a 19 mm circle), column, base with four 3 mm guide rods for the two forks."""
    zt = BELL_Z[0]
    s = cyl([0, 0, zt - 3.0], [0, 0, zt], 17.3, 64) + cyl([0, 0, -80.0], [0, 0, zt - 2.9], 16.0, 48)
    s += box([-52, -22, -84.0], [52, 22, -79.9])
    s -= cyl([0, 0, -85], [0, 0, zt - 3.0], 12.5, 40)
    s -= cyl([0, 0, -30], [0, 0, 0], 4.5, 24)                                        # shaft / wire clearance
    for a in (45, 135, 225, 315):
        p = [9.5 * np.cos(np.radians(a)), 9.5 * np.sin(np.radians(a))]
        s -= cyl([*p, zt - 4], [*p, zt + 1], 1.7, 16)
    s -= box([-16.1, -5, zt - 14], [16.1, 5, zt - 3.0])                              # screwdriver / wire window
    for sx in (-1, 1):
        for sy in (-1, 1):
            s -= cyl([sx * FORK["arm_r"], sy * FORK["rod_y"], -90], [sx * FORK["arm_r"], sy * FORK["rod_y"], -70], FORK["rod_d"] / 2 - 0.03, 20)
        s -= cyl([sx * FORK["arm_r"], 0, -90], [sx * FORK["arm_r"], 0, -70], 1.5, 16)   # pull-cord hole
        for sy in (-1, 1):
            s -= cyl([sx * 30, sy * 16, -90], [sx * 30, sy * 16, -70], 2.2, 16)         # bench screws
    return s


# ------------------------------------------------------------------ reference hardware (not printed)
def hardware():
    hw = dict(motor=cyl([0, 0, BELL_Z[0]], [0, 0, BELL_Z[1]], BELL_R, 64) + cyl([0, 0, 0], [0, 0, SHAFT_Z], SHAFT_R, 24),
              nut=cyl([0, 0, NUT_Z[0]], [0, 0, NUT_Z[1]], 4.6, 6))
    for k in range(4):
        a = np.radians(AZ[k]); p = [R_PIN * np.cos(a), R_PIN * np.sin(a)]
        hw[f"tube{k}"] = cyl([*p, TUBE_Z[0]], [*p, TUBE_Z[1]], TUBE_OD / 2, 24) - cyl([*p, -1], [*p, 12], TUBE_ID / 2, 16)
    for i, az in enumerate(GUIDE_AZ):
        a = np.radians(az); p = [GUIDE_R * np.cos(a), GUIDE_R * np.sin(a)]
        hw[f"guide{i}"] = cyl([*p, -12.0], [*p, 1.0], 1.0, 16)
    for sx in (-1, 1):
        for sy in (-1, 1):
            hw[f"rod{sx}{sy}"] = cyl([sx * FORK["arm_r"], sy * FORK["rod_y"], -84], [sx * FORK["arm_r"], sy * FORK["rod_y"], -3.5], FORK["rod_d"] / 2, 16)
    return hw


_PARTS = None


def parts():
    global _PARTS
    if _PARTS is None:
        _PARTS = dict(grip=grip(), hub_lower=hub_lower(), hub_upper=hub_upper(), saddle=saddle(), ring_A=half_ring(1), ring_B=half_ring(-1),
                      fork_A=fork(1), fork_B=fork(-1), stand=bench_stand())
        # bench stand-in for the motor: same body size, M5 x 45 bolt through the stand plate as the shaft
        _PARTS["motor_dummy"] = cyl([0, 0, BELL_Z[0]], [0, 0, BELL_Z[1]], BELL_R, 64) - cyl([0, 0, -30], [0, 0, 1], 2.65, 24)
        for j in range(1, NJ + 1):
            _PARTS[f"scale{j:02d}"] = scale(j)
            _PARTS[f"pad{j:02d}"] = pad(j)
    return _PARTS


def assemble(spin=0.0, lag=0.0, curl=0.0, pullA=0.0, pullB=0.0, hw=True, stand=True):
    """lag: fraction 0..1 of LAGS; curl: deg per knuckle (scalar, per-blade list, or 4 x NJ); pull: ring travel mm."""
    Pp = parts()
    Rs = T(rot([0, 0, 1], spin))
    out = {"hub_lower": app(Pp["hub_lower"], Rs), "hub_upper": app(Pp["hub_upper"], Rs), "saddle": app(Pp["saddle"], Rs)}
    cu = np.broadcast_to(np.asarray(curl, float).reshape(-1, 1) if np.ndim(curl) == 1 else np.asarray(curl, float), (4, NJ))
    for k in range(4):
        out[f"grip{k}"] = app(Pp["grip"], Rs @ G_frame(k, LAGS[k] * lag))
        for j, M in enumerate(scale_frames(k, LAGS[k] * lag, cu[k])):
            out[f"s{k}_{j + 1}"] = app(Pp[f"scale{j + 1:02d}"] + Pp[f"pad{j + 1:02d}"], Rs @ M)
    out["ring_A"] = app(Pp["ring_A"], Rs @ T(t=[0, 0, RING["z_top"] - pullA]))
    out["ring_B"] = app(Pp["ring_B"], Rs @ T(t=[0, 0, RING["z_top"] - pullB]))
    out["fork_A"] = app(Pp["fork_A"], T(t=[0, 0, RING["z_top"] - pullA]))
    out["fork_B"] = app(Pp["fork_B"], T(t=[0, 0, RING["z_top"] - pullB]))
    if stand:
        out["stand"] = Pp["stand"]
    if hw:
        for n, m in hardware().items():
            rotating = n.startswith(("tube", "guide", "nut")) or n == "motor"
            out["hw_" + n] = app(m, Rs) if rotating else m
    return out


def export(folder="handprop_stl"):
    os.makedirs(folder, exist_ok=True)
    rep = {}
    for n, m in parts().items():
        me = m.to_mesh()
        t = trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts), process=False)
        t.export(f"{folder}/handprop_{n}.stl")
        rep[n] = dict(watertight=bool(t.is_watertight), bodies=len(m.decompose()), vol_mm3=round(float(t.volume), 1),
                      size=[round(float(x), 1) for x in t.extents])
    return rep


if __name__ == "__main__":
    for n, r in export().items():
        print(f"{n:10s} watertight {r['watertight']}  bodies {r['bodies']}  {r['vol_mm3']:8.1f} mm3  {r['size']}")
