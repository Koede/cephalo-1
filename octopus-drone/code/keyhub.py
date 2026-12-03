"""Key hub for the hand-prop: per-finger curl and finger spread from ONE pusher plus the motor used as a wrist.  True solids, mm.

Replaces the two cord half-rings and forks of handprop.py.  Under the hub hangs a rotating cage of eight posts around the motor
bell.  Six posts carry a buttress rack and a sliding key:
  T0..T3  tendon keys (under each lag pin): the finger's grip tendon is clamped to its key; 2 mm per tooth, 15 positions (28 mm)
  SA, SB  spread keys (pair A at az 0, pair B at az 180): two cords wrap the grip eyes of the pair; pulling swings both blades
          from the flight position toward the hand position (A: flat / V / hand, B: flat / hand)
A key is locked when its three teeth mesh with the post rack (key shifted toward -azimuth); cord tension seats the 10 deg hook.
One stationary shoe (az 0) drops onto the fin of whichever key the motor has turned under it.  With the shoe holding the key,
the motor turns the cage 3.4 deg to unmesh the teeth, the shoe sets the height, the motor turns back, the shoe lifts off.
Rotor spins counter-clockwise seen from above (leading edge +y), so spin-up pushes the keys INTO mesh.
Frames as in handprop.py: z = 0 top of the motor bell, +z thrust.  Key frame: origin on the rotor axis, x radial through its post,
z = 0 at the key top; identity = locked.
"""
import os
import numpy as np
import manifold3d as mf
import trimesh
import handprop as H
from handprop import cyl, box, rot, T, app, sector, P, AZ, LAGS, R_PIN, NJ

KEYS = dict(T0=45.0, T1=135.0, T2=225.0, T3=315.0, SA=0.0, SB=180.0)        # post azimuth of each key
POST_X, CORE_Y, TOOTH_D = (22.0, 25.2), (-2.5, 1.3), 1.2
R_MID = 0.5 * (POST_X[0] + POST_X[1])
SHIFT = 1.4                                                                  # tangential key shift to unmesh (mm at R_MID)
DELTA = float(np.degrees(SHIFT / R_MID))                                     # 3.40 deg of wrist
FL = dict(ri=21.8, ro=26.1, z=(-3.0, 0.0))                                   # cage top flange
KEY_H, KEY_TOP = 8.0, -3.5
HOOP_Z = (-42.5, -40.5)
WRAP_R = 4.3                                                                 # spread cord centre radius on the grip eye
PITCH = dict(T=2.0, SA=WRAP_R * np.radians(abs(LAGS[0])) / 2, SB=WRAP_R * np.radians(abs(LAGS[1])))     # 2.0, 1.84, 2.48
NPOS = dict(T=15, SA=3, SB=2)
HOOK = float(np.tan(np.radians(10.0)))
FL_ARC = 56.0                                                                # flange arcs reach +-56 deg about az 0 and 180
CORD_ANG, CORD_R = 110.0, 4.5                                                # spread cord hole in the lower plate (lag frame, toward the swing side)
PARK, NOTCH = -6.5, 2.5                                                      # shoe bottom when parked; notch depth
OVER = 0.4                                                                   # over-push that unloads the hook before the wrist turns


def kind(n):
    return "T" if n[0] == "T" else n


def prism_yz(pts, x0, x1):
    """Polygon given in (y, z), extruded along x."""
    m = mf.Manifold.extrude(mf.CrossSection([[list(map(float, q)) for q in pts]]), x1 - x0)
    return m.transform([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0]])


def post_tooth(z):
    """Rack tooth on the +y face of a post; z = height of its load (lower) face at the root."""
    y0, y1 = CORE_Y[1] - 0.05, CORE_Y[1] + TOOTH_D
    return prism_yz([(y0, z), (y1, z - TOOTH_D * HOOK), (y1, z + 0.25), (y0, z + 1.45)], *POST_X)


def key_tooth(z, x0, x1):
    """Key tooth (on the +y wall of the key window) that hangs under the post tooth whose load face is at z."""
    ya, yb = CORE_Y[1] + 0.42, CORE_Y[1] + TOOTH_D + 0.15
    up = lambda y: z - (y - CORE_Y[1]) * HOOK
    lo = lambda y: z - 0.1 - (y - CORE_Y[1])
    return prism_yz([(ya, lo(ya)), (yb, lo(yb)), (yb, up(yb)), (ya, up(ya))], x0, x1)


def rbox(lo, hi, r, n=24):
    """Box with its vertical edges rounded to radius r."""
    (x0, y0, z0), (x1, y1, z1) = lo, hi
    cs = mf.CrossSection([[[x0 + r, y0 + r], [x1 - r, y0 + r], [x1 - r, y1 - r], [x0 + r, y1 - r]]]).offset(r, mf.JoinType.Round, 2.0, n)
    return mf.Manifold.extrude(cs, z1 - z0).translate([0, 0, z0])


def rz(m, deg):
    return app(m, T(rot([0, 0, 1], deg)))


# ------------------------------------------------------------------ cage plate, hoop
def cage_plate():
    """Lower hub plate and key cage in ONE print: plate (z 0..2, sits on the motor bell), two flange arcs, six rack posts.
    Print plate down: the tooth load faces then face up and nothing needs support."""
    PL = H.PLATE_LO
    pins = [[R_PIN * np.cos(np.radians(a)), R_PIN * np.sin(np.radians(a))] for a in AZ]
    c = cyl([0, 0, PL[0]], [0, 0, PL[1]], H.DISC_R, 64)
    lobes = mf.Manifold()
    for k in range(4):
        c += cyl([*pins[k], PL[0]], [*pins[k], PL[1]], H.LOBE_R, 32)
        c += cyl([*cord_hole_xy(k), PL[0]], [*cord_hole_xy(k), PL[1]], 1.9, 20)          # ear for the spread cord hole
        lobes += cyl([*pins[k], -4], [*pins[k], 1], H.LOBE_R, 32)
    fl = sector(FL["ri"], FL["ro"], -FL_ARC, FL_ARC, FL["z"][0], FL["z"][1]) + sector(FL["ri"], FL["ro"], 180 - FL_ARC, 180 + FL_ARC, FL["z"][0], FL["z"][1])
    fl -= cyl([0, 0, FL["z"][1] - 0.7], [0, 0, 1], 40, 8) - lobes                         # top relieved 0.7 except under the pin lobes: blade roots swing over it
    c += fl
    for n, az in KEYS.items():
        p = box([POST_X[0], CORE_Y[0], HOOP_Z[0]], [POST_X[1], CORE_Y[1], FL["z"][0] + 0.1])
        for i in range(NPOS[kind(n)] + 2):
            p += post_tooth(KEY_TOP - 1.5 - i * PITCH[kind(n)])
        c += rz(p, az)
    c -= hoop_pins(0.53)
    c -= cyl([0, 0, -1], [0, 0, 12], H.SHAFT_R + 0.1, 32)
    for k in range(4):
        c -= cyl([*pins[k], -4], [*pins[k], 12], H.TUBE_OD / 2 - 0.02, 24)
        c -= cyl([*cord_hole_xy(k), -1], [*cord_hole_xy(k), 3], 0.6, 16)
    return c


def hoop_pins(r=0.5):
    """Two 1 mm music-wire cross pins (14 mm) that keep the hoop on the spread posts; they lie tangentially, so
    centrifugal force does not push them out."""
    zc = 0.5 * (HOOP_Z[0] + HOOP_Z[1])
    return sum((rz(cyl([R_MID, -12.6, zc], [R_MID, 2.4, zc], r, 16), az) for az in (KEYS["SA"], KEYS["SB"])), mf.Manifold())


def hoop():
    """Bottom hoop: a plain ring that slips over the six post ends after the keys are on and takes the posts'
    centrifugal load.  Prints flat."""
    h = cyl([0, 0, HOOP_Z[0]], [0, 0, HOOP_Z[1]], 26.4, 96) - cyl([0, 0, HOOP_Z[0] - 1], [0, 0, HOOP_Z[1] + 1], 20.8, 96)
    for az in KEYS.values():
        h -= rz(box([POST_X[0] - 0.15, CORE_Y[0] - 0.15, HOOP_Z[0] - 1], [POST_X[1] + 0.15, CORE_Y[1] + 0.15, HOOP_Z[1] + 1]), az)
    return h - hoop_pins(0.53)


# ------------------------------------------------------------------ keys (key frame, azimuth 0)
def _key_core(k, x_in):
    body = rbox([x_in, -6.15, -KEY_H], [27.6, 4.5, 0.0], 1.0)
    body ^= cyl([0, 0, -KEY_H - 1], [0, 0, 1], 27.4, 96)                                                         # round outer face: clears the parked shoe
    body -= box([POST_X[0] - 0.35, -4.25, -KEY_H - 1], [POST_X[1] + 0.35, CORE_Y[1] + TOOTH_D + 0.1, 1])        # window around the post
    for m in range(3):
        body += key_tooth(-1.5 - m * PITCH[k], POST_X[0] - 0.35, POST_X[1] + 0.35)
    body += prism_yz([(-1.2, -KEY_H), (1.2, -KEY_H), (1.2, -4.6), (0.6, -4.0), (-0.6, -4.0), (-1.2, -4.6)], 27.2, 31.0)   # fin for the shoe
    return body


def key_T():
    """Tendon key, one part for all four fingers.  The tendon comes down the hole; a stopper knot seats in the cone
    under the key (thread first, then knot)."""
    k = _key_core("T", 20.6) + rbox([18.0, -1.6, -KEY_H], [20.9, 1.6, 0.0], 0.8)
    k -= cyl([20.0, 0, -KEY_H - 1], [20.0, 0, 1], 0.6, 16)
    k -= mf.Manifold.cylinder(2.6, 1.2, 0.6, 24).translate([20.0, 0, -KEY_H - 0.01])
    return k


def key_S(k):
    """Spread key (k = 'SA' or 'SB'): two fairlead arms reach under the pair's cord holes; both cords clamp at the body
    (M2 screws, so the last tooth can be matched to the blade's stop post at assembly)."""
    s = _key_core(k, 18.0)
    hole_az = cord_hole_az()
    s += sector(17.8, 20.1, -hole_az - 3.5, hole_az + 3.5, -4.0, 0.0)
    for sg in (-1, 1):
        a = np.radians(sg * hole_az)
        s -= cyl([cord_hole_r() * np.cos(a), cord_hole_r() * np.sin(a), -5], [cord_hole_r() * np.cos(a), cord_hole_r() * np.sin(a), 1], 0.6, 16)
        s -= cyl([19.6, sg * 3.4, -KEY_H - 1], [19.6, sg * 3.4, -3.0], 0.8, 16)      # M2 x 5 clamp screws, from below
    return s


def cord_hole_xy(k):
    """Spread cord hole of blade k in the lower plate (pod xy)."""
    a = np.radians(AZ[k]); pin = np.array([R_PIN * np.cos(a), R_PIN * np.sin(a)])
    b = np.radians(AZ[k] + np.sign(LAGS[k]) * CORD_ANG)
    return pin + CORD_R * np.array([np.cos(b), np.sin(b)])


def cord_hole_az():
    x, y = cord_hole_xy(0)
    return float(np.degrees(np.arctan2(y, x)))


def cord_hole_r():
    return float(np.hypot(*cord_hole_xy(0)))


# ------------------------------------------------------------------ grip and lower hub plate (modified)
def grip():
    """Root grip with a cord rabbet round the bottom of the eye (spread cord wraps here at r 4.3) and two knot pockets
    (one used, by blade side)."""
    g = H.grip()
    zb = -H.EYE_H / 2
    g -= cyl([0, 0, zb - 0.1], [0, 0, zb + 1.0], 5.6, 48) - cyl([0, 0, zb - 1], [0, 0, zb + 2], 3.9, 48)
    for sg in (-1, 1):
        a = np.radians(sg * 120.0)
        g -= cyl([4.0 * np.cos(a), 4.0 * np.sin(a), zb - 0.1], [4.0 * np.cos(a), 4.0 * np.sin(a), zb + 2.4], 1.2, 20)
    return g


def hub_upper():
    """Upper hub plate, now carrying the core and the eight lag stop posts (they hang down into the slot), so the
    lower plate is flat and can be one print with the cage.  Print plate down (upside down)."""
    PU, SL = H.PLATE_UP, H.SLOT
    pins = [[R_PIN * np.cos(np.radians(a)), R_PIN * np.sin(np.radians(a))] for a in AZ]
    h = cyl([0, 0, PU[0]], [0, 0, PU[1]], H.DISC_R, 64) + cyl([0, 0, SL[0]], [0, 0, PU[0] + 0.1], H.CORE_R, 48)
    for k in range(4):
        h += cyl([*pins[k], PU[0]], [*pins[k], PU[1]], H.LOBE_R, 32)
        for q in H.stop_posts(k):
            h += cyl([*q, SL[0] + 0.1], [*q, PU[0] + 0.1], H.POST_R, 16) + cyl([*q, PU[0]], [*q, PU[1]], 3.0, 20)
    h -= cyl([0, 0, 0], [0, 0, 12], H.SHAFT_R + 0.1, 32)
    for k in range(4):
        h -= cyl([*pins[k], 0], [*pins[k], 12], H.TUBE_OD / 2 - 0.02, 24)
    for sy in (-1, 1):
        h -= cyl([0, sy * 7.5, 2.5], [0, sy * 7.5, 12], 0.8, 12)                     # M2 self-tapping pilot for the two saddle screws
    return h


# ------------------------------------------------------------------ shoe (stationary pusher), modelled with its bottom at z = 0
def shoe():
    F = H.FORK
    s = rbox([28.0, -3.5, 0.0], [40.0, 3.5, 3.0], 1.2)
    s -= box([27.8, -1.45, -0.1], [31.6, 1.45, NOTCH])
    s -= prism_yz([(-3.0, -0.1), (3.0, -0.1), (1.45, 1.3), (-1.45, 1.3)], 27.8, 31.6)                 # lead-in
    s += rbox([F["arm_r"] - 3.4, -F["rod_y"], 0.0], [F["arm_r"] + 3.4, F["rod_y"], 3.0], 1.0)
    for sy in (-1, 1):
        s += cyl([F["arm_r"], sy * F["rod_y"], -9.0], [F["arm_r"], sy * F["rod_y"], 3.0], 3.4, 32)
    s += rbox([F["arm_r"] - 2.5, -2.5, -9.0], [F["arm_r"] + 2.5, 2.5, 0.1], 1.0)
    for sy in (-1, 1):
        s -= cyl([F["arm_r"], sy * F["rod_y"], -12], [F["arm_r"], sy * F["rod_y"], 6], F["rod_d"] / 2 + 0.12, 20)
    s -= cyl([F["arm_r"], -4, -6.0], [F["arm_r"], 4, -6.0], 1.05, 14)                                  # M2 clevis pin for the push rod
    return s


# ------------------------------------------------------------------ parts, kinematics, assembly
_PARTS = None


def parts():
    global _PARTS
    if _PARTS is None:
        Hp = H.parts()
        _PARTS = dict(grip=grip(), hub_upper=hub_upper(), saddle=Hp["saddle"], cage=cage_plate(), hoop=hoop(),
                      key_T=key_T(), key_SA=key_S("SA"), key_SB=key_S("SB"), shoe=shoe(),
                      stand=Hp["stand"], motor_dummy=Hp["motor_dummy"])
        for j in range(1, NJ + 1):
            _PARTS[f"scale{j:02d}"] = Hp[f"scale{j:02d}"]; _PARTS[f"pad{j:02d}"] = Hp[f"pad{j:02d}"]
    return _PARTS


def key_part(n):
    return {"T": "key_T", "SA": "key_SA", "SB": "key_SB"}[kind(n)]


def travel(n, pos):
    return pos * PITCH[kind(n)]


def lag_of(pos):
    """Lag fraction (0 flight .. 1 hand) of each blade from the spread key positions."""
    a, b = pos.get("SA", 0) / (NPOS["SA"] - 1), pos.get("SB", 0) / (NPOS["SB"] - 1)
    return [a, b, b, a]


def cord_h():
    """Height of the grip tendon above each knuckle pin (mm)."""
    return np.array([H.thick(r) - H.ZD + H.pad_h(r) - 1.2 for r in P["JOINTS"]])


def free_curl(pull):
    """Joint angles (deg) of a finger curling in free air for a tendon pull (mm): equal joint springs, so each knuckle
    turns in proportion to its tendon height until it reaches the stop.  Kinematic estimate."""
    h = cord_h(); lo, hi = 0.0, 5.0
    for _ in range(60):
        c = 0.5 * (lo + hi)
        th = np.minimum(np.radians(H.TH_MAX), c * h)
        lo, hi = (c, hi) if (h * th).sum() < pull else (lo, c)
    return np.degrees(np.minimum(np.radians(H.TH_MAX), 0.5 * (lo + hi) * h))


def hardware():
    hw = H.hardware()
    hw = {n: m for n, m in hw.items() if n.startswith(("motor", "nut", "tube")) or n in ("rod1-1", "rod11")}
    hw["hpins"] = hoop_pins(0.5)
    return hw


def key_screws(n):
    """Clamp screw heads under a key (key frame)."""
    if kind(n) == "T":                                             # stopper knot in its cone
        return cyl([20.0, 0, -KEY_H + 0.1], [20.0, 0, -KEY_H + 1.6], 0.55, 12)
    return cyl([19.6, 3.4, -KEY_H - 1.6], [19.6, 3.4, -KEY_H], 1.9, 16) + cyl([19.6, -3.4, -KEY_H - 1.6], [19.6, -3.4, -KEY_H], 1.9, 16)


def assemble(spin=0.0, pos=None, curl=None, sel=None, unlock=0.0, over=0.0, shoe_on=False, hw=True, stand=True, cords=False):
    """pos: tooth index per key (default all 0 = flight).  curl: 4 x NJ deg (default: free curl from the tendon keys).
    sel: key under the shoe; unlock 0..1 = fraction of the wrist turn that unmeshes it; over = extra push (mm) on that key.
    The shoe stays at azimuth 0, so spin should bring the selected key there (spin = -KEYS[sel])."""
    Pp = parts(); pos = dict({n: 0 for n in KEYS}, **(pos or {}))
    lag = lag_of(pos)
    if curl is None:
        curl = [free_curl(travel(f"T{k}", pos[f"T{k}"])) for k in range(4)]
    cu = np.broadcast_to(np.asarray(curl, float), (4, NJ))
    cage_spin = spin - (unlock * DELTA if sel else 0.0)              # the cage turns back; the held key stays under the shoe
    Rs = T(rot([0, 0, 1], cage_spin))
    out = {n: app(Pp[n], Rs) for n in ("hub_upper", "saddle", "cage", "hoop")}
    for k in range(4):
        out[f"grip{k}"] = app(Pp["grip"], Rs @ H.G_frame(k, LAGS[k] * lag[k]))
        for j, M in enumerate(H.scale_frames(k, LAGS[k] * lag[k], cu[k])):
            out[f"s{k}_{j + 1}"] = app(Pp[f"scale{j + 1:02d}"] + Pp[f"pad{j + 1:02d}"], Rs @ M)
    for n, az in KEYS.items():
        held = n == sel
        M = T(rot([0, 0, 1], az + (spin if held else cage_spin)), [0, 0, KEY_TOP - travel(n, pos[n]) - (over if held else 0.0)])
        out[f"key_{n}"] = app(Pp[key_part(n)], M)
        if hw:
            out[f"hw_kscrew_{n}"] = app(key_screws(n), M)
    s = 0.0
    if sel and shoe_on:
        s = shoe_drop(sel, pos, over)                                # notch roof on the fin top
    out["shoe"] = app(Pp["shoe"], T(t=[0, 0, PARK - s]))
    if stand:
        out["stand"] = Pp["stand"]
    if hw:
        for n, m in hardware().items():
            out["hw_" + n] = m if n.startswith("rod") else app(m, Rs)
    if cords:
        for k in range(4):
            a = np.radians(AZ[k]); p = [R_PIN * np.cos(a), R_PIN * np.sin(a)]
            out[f"cord_t{k}"] = app(cyl([*p, KEY_TOP - travel(f"T{k}", pos[f"T{k}"])], [*p, 0.0], 0.4, 10), Rs)
            c = cord_hole_xy(k); sk = "SA" if k in (0, 3) else "SB"
            out[f"cord_s{k}"] = app(cyl([*c, KEY_TOP - travel(sk, pos[sk])], [*c, 0.0], 0.4, 10), Rs)
    return out


def shoe_drop(sel, pos, over=0.0):
    """Shoe travel below park when its notch roof sits on the fin of key sel."""
    return PARK + NOTCH - (KEY_TOP - 4.0 - travel(sel, pos.get(sel, 0)) - over)


POSES = {
    "flight": dict(),
    "hand":   dict(SA=2, SB=1),
    "peace":  dict(SA=1, SB=1, T1=7, T2=7),
    "point":  dict(SA=2, SB=1, T1=7, T2=7, T3=7),
}


def plan(p0, p1, wrist=0.0, w_speed=180.0, s_speed=40.0):
    """Key moves that take the hand from pose p0 to p1 with the least wrist travel: spread keys first when the blades
    must swing in (so curled fingers never sweep across each other), then the remaining keys in azimuth order from the
    current wrist angle.  Times are estimates from assumed speeds (wrist deg/s, shoe mm/s)."""
    need = [n for n in KEYS if p0.get(n, 0) != p1.get(n, 0)]
    first = [n for n in need if n[0] == "S" and p1.get(n, 0) > p0.get(n, 0)] + [n for n in need if n[0] == "T" and p1.get(n, 0) < p0.get(n, 0)]
    rest = [n for n in need if n not in first]
    steps, turn, stroke = [], 0.0, 0.0
    for group in (first, rest):
        left = list(group)
        while left:
            d = lambda n: min((-KEYS[n] - wrist) % 360, 360 - (-KEYS[n] - wrist) % 360)
            n = min(left, key=d); left.remove(n); dn = d(n)
            a, b = travel(n, p0.get(n, 0)), travel(n, p1.get(n, 0))
            st = 2 * (3.5 + max(a, b)) - 0 * abs(a - b)                       # down to the key, move it, back up to park
            turn += dn + 2 * DELTA; stroke += st; wrist = -KEYS[n] % 360
            steps.append((n, p0.get(n, 0), p1.get(n, 0), round(float(dn), 1), round(float(st), 1)))
    return dict(steps=steps, wrist_deg=round(float(turn), 1), shoe_mm=round(float(stroke), 1), time_s=round(float(turn / w_speed + stroke / s_speed), 1))


def export(folder="keyhub_stl"):
    os.makedirs(folder, exist_ok=True)
    rep = {}
    for n, m in parts().items():
        me = m.to_mesh()
        t = trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts), process=False)
        t.export(f"{folder}/keyhub_{n}.stl")
        rep[n] = dict(watertight=bool(t.is_watertight), bodies=len(m.decompose()), vol_mm3=round(float(t.volume), 1),
                      size=[round(float(x), 1) for x in t.extents])
    return rep


if __name__ == "__main__":
    for n, r in export().items():
        if not n.startswith(("scale", "pad")):
            print(f"{n:12s} watertight {r['watertight']}  bodies {r['bodies']}  {r['vol_mm3']:8.1f} mm3  {r['size']}")
    print("wrist turn to unmesh", round(DELTA, 2), "deg; pitches", {k: round(v, 2) for k, v in PITCH.items()},
          "cord hole az/r", round(cord_hole_az(), 1), round(cord_hole_r(), 2))
