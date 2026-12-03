"""Snap-Digit claw-prop (concept C11): single source of truth for geometry, parts, kinematics and fit checks.

Each of the 3 blades of the 6 in claw-prop is a two-phalanx finger:
  proximal phalanx  r 13-44 mm, root flap pin (M2 steel) in the hub, 2 deg precone seat on the palm-cap stop
  knuckle           r 44-61 mm, a strip of steel tape-measure blade (12.7 mm, waist-trimmed to 8 mm) bonded on the front
                    face of both phalanges; a printed 'tongue' under it (part of the proximal) carries a key that the
                    distal phalanx seats on with 2 deg precone
  distal phalanx    r 61-76.2 mm
In flight, centrifugal force pulls both joints onto their seats harder than thrust lifts them (lock ratio ~2 at every
rpm), so the rotor is a rigid prop.  Stopped, one micro servo (Feetech STS3032, tip bay, behind the motor) pulls a
skirt slider that slides over the motor bell; three Dyneema tendons fold the proximals (root first), then snap and curl
the distals around the object (underactuated, adaptive).
Frames: pod frame, z = pod axis (+z = thrust = the side the fingers fold to), hub mid-plane z = 0.  Blade frame:
X = span, Y = tangential (leading edge side = +Y), Z = axial.  All CAD in mm.
"""
import numpy as np
import manifold3d as mf
import trimesh
import clawblade as B

# ------------------------------------------------------------------ parameters (mm)
R_TIP = 76.2
R_PIN, Z_PIN = 13.0, 1.5
R_K0, R_K1 = 44.0, 61.0            # knuckle fold zone (free tape)
LF = R_K1 - R_K0                   # 17 mm free tape
TAPE_R = B.TAPE_R * 1e3            # 12 mm fold radius ~ transverse radius
TAPE_T = B.TAPE_T * 1e3
TAPE_W, TAPE_WAIST = 8.0, B.TAPE_WAIST * 1e3     # 1/2 in tape trimmed to 8 mm (bond zones) and 6 mm (fold waist)
TAPE_BOND = (32.0, 69.0)           # tape from r 32 (bonded in the proximal, 12.7 wide) to r 69 (distal; 8 mm wide past r 44)
PRECONE = 2.0                      # deg, both seats
FOLD1_MAX, FOLD2_MAX = 85.0, 80.0  # root (post towers are the fist stop at 85-88 deg), knuckle (80 deg uses 16.8 of the 17 mm free tape)
HUB_R, HUB_Z = 18.5, (-3.0, 3.0)        # aluminium hub (printed CF-nylon for bench spins only)
BELL_R, BELL_Z = 13.95, (-17.0, -3.2)      # 2207 bell (27.9 mm)
STATOR_Z = (-24.0, -17.0)
POST_R, POST_Z = 7.9, 8.5          # tendon pulley pin (brass tube on M1.6 pin) on the palm cap
HOLE = (15.6, 6.0)                 # tendon hole through the hub (r, sideways offset)
SKIRT = dict(ri=14.5, ro=17.5, h=6.0, travel=20.0)    # 17.2 mm free full curl + overtravel so the servo never bottoms out    # rotating slider over the bell
BRG = dict(name="6707ZZ-class thin bearing 35x44x5 (est. 11 g)", ri=17.5, ro=22.0, w=5.0)
ROD_R, ROD_D = 24.5, 2.0           # two steel push-pull rods to the servo
SERVO = dict(name="Feetech STS3032 (bus servo, 0.441 N m stall, 20 g)", L=23.2, W=12.1, H=28.5, horn=8.0)
STALL = 0.441


def pitch(r):
    return np.radians(B.pitch_deg(r * 1e-3))


def chord(r):
    c = B.chord(r * 1e-3) * 1e3
    tip = np.clip((R_TIP - r) / 4.0, 0, 1)            # rounded tip
    return c * (0.45 + 0.55 * np.sqrt(tip))


def thick(r):
    return B.thick(r * 1e-3) * 1e3


def section(r, n=28):
    """Cambered airfoil polygon in (Y, Z) at radius r, pitched (leading edge +Y raised toward +Z)."""
    c, t, ph = chord(r), max(thick(r), 1.2), pitch(r)
    u = 0.5 * c * np.cos(np.linspace(0, np.pi, n))                  # +c/2 (LE) .. -c/2 (TE)
    s = np.clip(1 - (2 * u / c) ** 2, 0, 1)
    cam = 0.04 * c * s
    h = 0.5 * t * s ** 0.6 + 0.12
    up = np.stack([u, cam + h], 1)
    lo = np.stack([u[::-1], (cam - h)[::-1]], 1)
    P = np.concatenate([up, lo[1:-1]])
    Y = P[:, 0] * np.cos(ph) - P[:, 1] * np.sin(ph)
    Z = P[:, 0] * np.sin(ph) + P[:, 1] * np.cos(ph)
    return np.stack([Y, Z], 1)


def loft(rs, n=28):
    secs = [section(r, n) for r in rs]
    secs = [p if _area(p) > 0 else p[::-1] for p in secs]          # CCW seen from +X
    m = len(secs[0])
    V = np.concatenate([np.column_stack([np.full(m, r), s]) for r, s in zip(rs, secs)])
    F = []
    for k in range(len(rs) - 1):
        a, b = k * m, (k + 1) * m
        for i in range(m):
            j = (i + 1) % m
            F += [[a + i, b + j, b + i], [a + i, a + j, b + j]]
    c0 = len(V); c1 = c0 + 1
    V = np.vstack([V, [rs[0], *secs[0].mean(0)], [rs[-1], *secs[-1].mean(0)]])
    L = (len(rs) - 1) * m
    for i in range(m):
        j = (i + 1) % m
        F += [[c0, j, i], [c1, L + i, L + j]]
    return to_mf(V, np.array(F))


def _area(p):
    return 0.5 * np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1])


def to_mf(V, F):
    tm = trimesh.Trimesh(V, F, process=True)
    if tm.volume < 0:
        tm.invert()
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(tm.vertices, np.float32), tri_verts=np.asarray(tm.faces, np.uint32)))


def cube(c, size):
    s = np.asarray(size, float)
    return mf.Manifold.cube(s.tolist(), center=True).translate(list(map(float, c)))


def cyl(p0, p1, r, n=24):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0; L = np.linalg.norm(d)
    c = mf.Manifold.cylinder(L, r, r, n)
    Rm = frame(d)
    return c.transform(np.column_stack([Rm, p0]).tolist())


def frame(d):
    z = d / np.linalg.norm(d)
    ref = np.array([1.0, 0, 0]) if abs(z[0]) < 0.9 else np.array([0, 1.0, 0])
    x = ref - z * (ref @ z); x /= np.linalg.norm(x)
    return np.stack([x, np.cross(z, x), z], 1)


def rotm(axis, ang):
    a = np.asarray(axis, float); a /= np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K


def tf(R=np.eye(3), t=(0, 0, 0)):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = t
    return T


def apply(m, T):
    return m.transform(np.asarray(T)[:3].tolist())


def top_z(r):
    """Front-face (upper surface) height on the chord line at the section centre."""
    return 0.5 * max(thick(r), 1.2) + 0.12 + 0.04 * chord(r)


# ------------------------------------------------------------------ knuckle kinematics (exact tape fold)
PHK = pitch(R_K0)                                         # chord-plane pitch at the knuckle
T_K = np.array([1.0, 0, 0])
N_K = np.array([0, -np.sin(PHK), np.cos(PHK)])            # chord-plane normal toward the front
P_K0 = np.array([R_K0, 0, 0]) + N_K * top_z(R_K0)          # tape leaves the proximal here


def knuckle_T(theta_deg, s0=None):
    """Distal-phalanx transform (blade frame) for a fold of theta: a circular tape arc of radius TAPE_R that starts
    s0 into the free zone (default: centred), straight tape either side."""
    th = np.radians(theta_deg)
    arc = TAPE_R * abs(th)
    if s0 is None:
        s0 = max(0.0, 0.5 * (LF - arc))
    P0 = P_K0 + s0 * T_K
    C = P0 + TAPE_R * N_K
    Rm = rotm(np.cross(T_K, N_K), th)
    t2 = Rm @ T_K
    # rotate about C, then slide back along the new tangent by the arc length
    M = tf(Rm, C - Rm @ C)
    M[:3, 3] += -arc * t2
    # correction for s0: material before P0 stays put; rotation about C already maps P0 -> arc end
    return M


def tape_points(theta_deg, n=40):
    """Tape centre-line (blade frame) from r 32 to 70 for a fold of theta."""
    th = np.radians(theta_deg)
    arc = TAPE_R * abs(th)
    s0 = max(0.0, 0.5 * (LF - arc))
    pts = []
    for s in np.linspace(TAPE_BOND[0] - R_K0, TAPE_BOND[1] - R_K0, n):
        if s <= s0:
            p = P_K0 + s * T_K
        elif s <= s0 + arc:
            a = (s - s0) / TAPE_R
            p = P_K0 + s0 * T_K + TAPE_R * np.sin(a) * T_K + TAPE_R * (1 - np.cos(a)) * N_K
        else:
            M = knuckle_T(theta_deg)
            p = (M @ np.r_[P_K0 + s * T_K, 1])[:3]
        if s < 0:
            p = np.array([R_K0 + s, 0, 0]) + N_K * top_z(R_K0 + s) * 0 + np.array([0, -np.sin(pitch(R_K0 + s)), np.cos(pitch(R_K0 + s))]) * top_z(R_K0 + s)
        pts.append(p)
    return np.array(pts)


def root_T(a_deg):
    """Blade transform in the pod frame (blade 0 along +x) for a root fold a (deg, + = forward)."""
    R = rotm([0, -1, 0], np.radians(a_deg))          # rotating +X toward +Z about -Y
    piv = np.array([R_PIN, 0, Z_PIN])
    return tf(R, piv - R @ piv)


# ------------------------------------------------------------------ printed parts (blade frame, mm)
ANCHOR_R = R_K1 + 3.5
FL_H, AN_H = 3.0, 2.8                      # tendon height above the tape at the fairlead / anchor bridges
LUG_X0, LUG_W, SLOT_W = 9.5, 8.0, 8.5      # lug from r 9.5, 8 mm long on the pin (3x2 brass bushing)


def nrm_at(r):
    ph = pitch(r)
    return np.array([0, -np.sin(ph), np.cos(ph)])


def fence_pt(r, h):
    """Tendon guide point: trailing-edge side of the front face, h above the skin (blade frame)."""
    ph = pitch(r)
    cdir = np.array([0, np.cos(ph), np.sin(ph)])
    return np.array([r, 0, 0]) + cdir * fence_u(r) + nrm_at(r) * (top_z(r) - 0.3 + h)


def fence_u(r):
    return -0.5 * chord(r) + 1.3


def bridge(r, h, L=2.8):
    """Tendon guide fence at the trailing-edge side of the front face (keeps the grip face clear), h above the skin."""
    ph = pitch(r)
    R = rotm([1, 0, 0], ph)
    cdir = np.array([0, np.cos(ph), np.sin(ph)])
    ctr = np.array([r, 0, 0]) + cdir * fence_u(r) + nrm_at(r) * (top_z(r) + h / 2 - 0.9)
    return apply(cube([0, 0, 0], [L, 2.4, h + 1.8]), tf(R, ctr))


def proximal():
    rs = np.r_[np.linspace(19.0, 30, 6), np.linspace(31, R_K0 + 0.6, 7)]
    body = loft(rs)
    lug = cube([0.5 * (LUG_X0 + 20.5), 0, 1.0], [20.5 - LUG_X0, LUG_W, 4.0])          # root lug in the hub slot
    blend = cube([20.5, 0, 0.6], [3.0, LUG_W, 3.4])
    tongue, key = tongue_parts()
    tongue = apply(tongue + key, knuckle_T(PRECONE))                                 # precone the seat
    p = body + lug + blend + tongue
    # cuts: pin hole, tape recess, tendon hole through fairlead and horn region
    p = p - cyl([R_PIN, -5, Z_PIN], [R_PIN, 5, Z_PIN], 1.52)              # 3 mm brass bushing
    ph = pitch(38.0)
    rec = apply(cube([0, 0, 0], [R_K0 + 1 - TAPE_BOND[0] + 0.5, TAPE_W + 0.4, 0.5]),
                tf(rotm([1, 0, 0], ph), np.array([0.5 * (TAPE_BOND[0] + R_K0 + 1), 0, 0]) + np.array([0, -np.sin(ph), np.cos(ph)]) * (top_z(38) - 0.2)))
    p = p - rec
    p = p - rec + bridge(R_K0 - 4.0, FL_H + 0.8)                                             # tendon fairlead bridge over the tape
    p = p - apply(cyl([-2.5, 0, 0], [2.5, 0, 0], 0.45), tf(t=fence_pt(R_K0 - 4, FL_H)))
    return p


def distal():
    rs = np.r_[np.linspace(R_K1 + 0.3, R_TIP - 4, 8), np.linspace(R_TIP - 3, R_TIP - 0.05, 5)]
    body = loft(rs)
    d = body
    ph = pitch(66.0)
    rec = apply(cube([0, 0, 0], [TAPE_BOND[1] - R_K1 + 1.0, TAPE_W + 0.4, 0.5]),
                tf(rotm([1, 0, 0], ph), np.array([0.5 * (TAPE_BOND[1] + R_K1 - 1.0), 0, 0]) + np.array([0, -np.sin(ph), np.cos(ph)]) * (top_z(66) - 0.2)))
    d = d - rec
    d = d - rec + bridge(ANCHOR_R, AN_H + 0.8)                                              # tendon anchor bridge
    d = d - apply(cyl([-2.5, 0, 0], [2.5, 0, 0], 0.45), tf(t=fence_pt(ANCHOR_R, AN_H)))
    # seat pocket for the tongue key (back face), cut with the tongue in place at the seat
    return d


def distal_seated():
    """Distal minus the tongue+key envelope (seat pocket), placed at the seat (PRECONE)."""
    d = apply(distal(), knuckle_T(PRECONE))
    tg = tongue_envelope()
    return d - tg


def tongue_parts(grow=0.0, back=0.0):
    """Tongue (under the tape, r 43..60.6) and its key (r 60.6..63.2), proximal frame before the precone.
    grow inflates the key (clearance); back extends the key envelope toward the back face (pocket cut)."""
    phm = pitch(0.5 * (R_K0 + R_K1))
    Rt = rotm([1, 0, 0], phm)
    nrm = np.array([0, -np.sin(phm), np.cos(phm)])
    zc = top_z(R_K0) - 0.12 - 1.0 - 0.15            # tongue centre: 2 mm thick, just under the tape
    t0, t1 = R_K0 - 1.0, R_K1 - 0.4
    tongue = apply(cube([0, 0, 0], [t1 - t0, 7.5, 2.0]), tf(Rt, np.array([0.5 * (t0 + t1), 0, 0]) + nrm * zc))
    k0, k1 = t1 - 0.5, R_K1 + 2.2
    kz = top_z(R_K1) - 0.12 - 0.55 - 0.1           # key top 0.55 mm below the distal's front skin
    kh = 0.9 + back
    key = apply(cube([0, 0, 0], [k1 - k0 + 2 * grow, 3.0 + 2 * grow, kh + 2 * grow]),
                tf(Rt, np.array([0.5 * (k0 + k1), 0, 0]) + nrm * (kz - 0.45 - back / 2)))
    return tongue, key


def tongue_envelope():
    _, key = tongue_parts(grow=0.15, back=4.0)
    return apply(key, knuckle_T(PRECONE))


def hub():
    h = cyl([0, 0, HUB_Z[0]], [0, 0, HUB_Z[1]], HUB_R, 48)
    h = h - cyl([0, 0, -10], [0, 0, 10], 2.6)                           # M5 shaft
    for k in range(3):
        Rz = rotm([0, 0, 1], np.radians(120 * k))
        slot = apply(cube([R_PIN + 2.5, 0, 0], [15.0, SLOT_W, 20]), tf(Rz))
        pin = apply(cyl([R_PIN, -9, Z_PIN], [R_PIN, 9, Z_PIN], 1.0), tf(Rz))
        hole = apply(cyl([HOLE[0], HOLE[1], -6], [HOLE[0], HOLE[1], 6], 0.8), tf(Rz))
        key = apply(cyl([HOLE[0], -HOLE[1], -12], [HOLE[0], -HOLE[1], 6], 0.8), tf(Rz))   # skirt key-pin hole
        h = h - slot - pin - hole - key
    return h


def stop_z():
    """Height of the lug top over the stop footprint (r 6..9.8) with the blade on its seat (precone)."""
    T = root_T(PRECONE)
    pts = np.array([[x, y, 3.0] for x in (LUG_X0, 9.8) for y in (-LUG_W / 2, LUG_W / 2)])
    return float(max((T[:3, :3] @ p + T[:3, 3])[2] for p in pts))


def palm_cap():
    zs = stop_z()
    c = cyl([0, 0, HUB_Z[1]], [0, 0, HUB_Z[1] + 2.0], 11.5, 40) - cyl([0, 0, 0], [0, 0, 20], 4.6)
    for k in range(3):
        Rz = rotm([0, 0, 1], np.radians(120 * k))
        c = c - apply(cube([R_PIN + 2.5, 0, HUB_Z[1] + 1], [15.0, SLOT_W, 3.0]), tf(Rz))
    for k in range(3):
        Rz = rotm([0, 0, 1], np.radians(120 * k))
        x0, x1 = 5.6, 9.8
        tower = apply(cube([0.5 * (x0 + x1), 0, 0.5 * (zs + 10.4)], [x1 - x0, 6.4, 10.4 - zs]), tf(Rz))   # bottom face = root stop
        tower = tower - apply(cyl([POST_R, -5, POST_Z], [POST_R, 5, POST_Z], 0.85), tf(Rz))
        turn = apply(cube([HOLE[0] - 1.0, HOLE[1], HUB_Z[1] + 1.0], [3.4, 3.0, 2.0]), tf(Rz))
        turn = turn - apply(cyl([HOLE[0] - 1.6, HOLE[1] - 3, HUB_Z[1] + 1.4], [HOLE[0] - 1.6, HOLE[1] + 3, HUB_Z[1] + 1.4], 0.55), tf(Rz))
        c = c + tower + turn
    return c


def skirt():
    s = cyl([0, 0, -SKIRT["h"]], [0, 0, 0], SKIRT["ro"], 56) - cyl([0, 0, -10], [0, 0, 1], SKIRT["ri"], 56)
    for k in range(3):
        Rz = rotm([0, 0, 1], np.radians(120 * k))
        lug = apply(cube([HOLE[0] + 0.4, HOLE[1], 0.6], [3.2, 3.0, 1.2]), tf(Rz))
        lug = lug - apply(cyl([HOLE[0], HOLE[1], -2], [HOLE[0], HOLE[1], 3], 0.5), tf(Rz))
        s = s + lug
        s = s - apply(cyl([HOLE[0], -HOLE[1], -10], [HOLE[0], -HOLE[1], 2], 0.85), tf(Rz))
    return s


def ring():
    r = cyl([0, 0, -BRG["w"] - 1.0], [0, 0, 0], BRG["ro"] + 1.6, 56) - cyl([0, 0, -10], [0, 0, 1], BRG["ro"] - 0.6, 56)
    for k in range(2):
        a = np.radians(90 + 180 * k)
        e = np.array([np.cos(a), np.sin(a), 0])
        lug = cube(e * (ROD_R - 0.5) + [0, 0, -BRG["w"] / 2 - 0.5], [5.0, 5.0, BRG["w"] + 1.0])
        r = r + lug - cyl(e * ROD_R + [0, 0, -9], e * ROD_R + [0, 0, 2], ROD_D / 2 + 0.05)
    return r


# ------------------------------------------------------------------ assembly
SKIRT_TOP_OPEN = -7.0


def slider_z(u):
    """Skirt top height for slider command u in [0, 1] (0 = open/flight)."""
    return SKIRT_TOP_OPEN - SKIRT["travel"] * u


def assemble(spin_deg=0.0, a1=PRECONE, a2=PRECONE, u=0.0, parts=None):
    """Returns dict name -> Manifold in the pod frame (mm).  a1 root fold, a2 knuckle fold (deg)."""
    P = parts or PARTS
    out = {}
    Rs = tf(rotm([0, 0, 1], np.radians(spin_deg)))
    out["hub"] = apply(P["hub"], Rs)
    out["palm_cap"] = apply(P["palm_cap"], Rs)
    zs = slider_z(u)
    out["skirt"] = apply(P["skirt"], Rs @ tf(t=[0, 0, zs]))
    out["bell"] = apply(cyl([0, 0, BELL_Z[0]], [0, 0, BELL_Z[1]], BELL_R, 48), Rs)
    out["stator_base"] = cyl([0, 0, STATOR_Z[0]], [0, 0, STATOR_Z[1] - 0.3], 13.5, 48)
    out["bearing"] = cyl([0, 0, zs - 0.5 - BRG["w"]], [0, 0, zs - 0.5], BRG["ro"], 56) - cyl([0, 0, -40], [0, 0, 10], BRG["ri"] + 0.05, 56)
    out["ring"] = apply(P["ring"], tf(t=[0, 0, zs - 0.5]))
    for k in range(2):
        a = np.radians(90 + 180 * k)
        e = np.array([np.cos(a), np.sin(a), 0])
        out[f"rod{k}"] = cyl(e * ROD_R + [0, 0, zs - 0.5 - BRG["w"] - 1.0 + 0.5], e * ROD_R + [0, 0, -46], ROD_D / 2)
    A1 = np.broadcast_to(np.asarray(a1, float), (3,)); A2 = np.broadcast_to(np.asarray(a2, float), (3,))
    for k in range(3):
        Rb = Rs @ tf(rotm([0, 0, 1], np.radians(120 * k))) @ root_T(A1[k])
        out[f"prox{k}"] = apply(P["proximal"], Rb)
        out[f"dist{k}"] = apply(P["distal"], Rb @ knuckle_T(A2[k]))
        out[f"pin{k}"] = apply(cyl([R_PIN, -4.6, Z_PIN], [R_PIN, 4.6, Z_PIN], 0.98), Rs @ tf(rotm([0, 0, 1], np.radians(120 * k))))
    return out


PARTS = None


def build_parts():
    global PARTS
    d = apply(distal(), np.eye(4))
    PARTS = dict(hub=hub(), palm_cap=palm_cap(), skirt=skirt(), ring=ring(), proximal=proximal(),
                 distal=apply(distal_seated(), np.linalg.inv(knuckle_T(PRECONE))))
    return PARTS


if __name__ == "__main__":
    build_parts()
    for k, v in PARTS.items():
        print(k, f"vol {v.volume():.0f} mm3, genus {v.genus()}, mass {v.volume() * 1.3e-3:.2f} g (CF-PETG)")


def export_stls(folder="snapdigit_stl"):
    """Printable parts in mm, print orientation = as modelled (blades: print flat on the back face, front face up)."""
    import os
    os.makedirs(folder, exist_ok=True)
    P = PARTS or build_parts()
    out = {}
    for name in ("proximal", "distal", "hub", "palm_cap", "skirt", "ring"):
        me = P[name].to_mesh()
        t = trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts))
        path = f"{folder}/snapdigit_{name}.stl"
        t.export(path)
        out[name] = dict(watertight=bool(t.is_watertight), volume_mm3=round(float(t.volume), 1))
    return out
