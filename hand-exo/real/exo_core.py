"""Shared helpers for the real Pointer Half-Gauntlet CAD: solids, conformal warps, skin queries.

Frame (mm, g, N, N.mm): x along the index finger from the index MCP flexion axis (+ toward the tip),
y toward the thumb (radial), z up (dorsal).  Positive flex curls the finger toward the palm.
"""
import os, sys
import numpy as np
import manifold3d as mf
import trimesh
from scipy.interpolate import PchipInterpolator

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import hand_model as HM

M = mf.Manifold
CS = mf.CrossSection


# ------------------------------------------------------------------------------------------ primitives
def box(x0, x1, y0, y1, z0, z1):
    return M.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def cyl_x(x0, x1, cy, cz, r, seg=40):
    return M.cylinder(x1 - x0, r, r, seg).rotate((0, 90, 0)).translate((x0, cy, cz))


def cyl_y(y0, y1, cx, cz, r, seg=40):
    return M.cylinder(y1 - y0, r, r, seg).rotate((-90, 0, 0)).translate((cx, y0, cz))


def cyl_z(z0, z1, cx, cy, r, seg=32):
    return M.cylinder(z1 - z0, r, r, seg).translate((cx, cy, z0))


def hex_x(x0, x1, cy, cz, af):
    """hex prism along x, across flats af, flats facing +-z"""
    r = af / np.sqrt(3.0)
    c = M.cylinder(x1 - x0, r, r, 6)
    return c.rotate((0, 90, 0)).rotate((30.0, 0, 0)).translate((x0, cy, cz))


def union(*ms):
    out = None
    for m in ms:
        if m is None:
            continue
        out = m if out is None else out + m
    return out


def poly_prism_xy(pts, z0, z1):
    p = np.asarray(pts, float)
    if (p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1]).sum() < 0:
        p = p[::-1]
    return M.extrude(CS([p]), z1 - z0).translate((0, 0, z0))


def rrect_cs(x0, x1, y0, y1, r):
    sq = CS.square((x1 - x0 - 2 * r, y1 - y0 - 2 * r)).translate((x0 + r, y0 + r))
    return sq.offset(r, mf.JoinType.Round, 2.0, 24)


def rot_y(m, deg, pivot=(0.0, 0.0, 0.0)):
    px, py, pz = pivot
    return m.translate((-px, -py, -pz)).rotate((0, deg, 0)).translate((px, py, pz))


def vol(m):
    return float(m.volume())


def tube_path(pts, r, seg=12):
    """cylinders along a polyline (cord, wire, sleeve)"""
    out = None
    P = np.asarray(pts, float)
    for a, b in zip(P[:-1], P[1:]):
        d = b - a
        L = float(np.linalg.norm(d))
        if L < 1e-6:
            continue
        c = M.cylinder(L, r, r, seg)
        z = np.array([0, 0, 1.0])
        v = d / L
        ax = np.cross(z, v)
        s = float(np.linalg.norm(ax))
        ang = float(np.degrees(np.arctan2(s, z.dot(v))))
        if s > 1e-9:
            c = c.rotate_about_axis(ax / s, ang) if hasattr(c, "rotate_about_axis") else _rot_axis(c, ax / s, ang)
        elif v[2] < 0:
            c = c.rotate((180, 0, 0))
        out = union(out, c.translate(tuple(a)) + M.sphere(r, 8).translate(tuple(a)))
    return out


def _rot_axis(m, ax, ang_deg):
    a = np.radians(ang_deg)
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    R = np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K
    T = np.eye(4)
    T[:3, :3] = R
    return m.transform(T[:3, :])


# ------------------------------------------------------------------------------------------ hand, skin queries
H = HM.Hand()
FT = float(H.joints()["tip"][0])
_IDX = H._digit_profile("index")                 # seg, (hw, zd, zp) interpolators, x0, x1
_tab = np.array(H.hp["body_tab"], float)
_bitp = [PchipInterpolator(_tab[:, 0], _tab[:, i]) for i in range(1, 5)]


def set_hand(hp):
    """swap in another hand (HM.scaled_params(HL, HB)); returns FT"""
    global H, FT, _IDX, _tab, _bitp
    H = HM.Hand(hp)
    FT = float(H.joints()["tip"][0])
    _IDX = H._digit_profile("index")
    _tab = np.array(H.hp["body_tab"], float)
    _bitp = [PchipInterpolator(_tab[:, 0], _tab[:, i]) for i in range(1, 5)]
    return FT


def fp(x):
    """index finger half breadth, dorsal and palmar half heights at x (finger straight)"""
    x = np.clip(x, _IDX[2], _IDX[3])
    return float(_IDX[1][0](x)), float(_IDX[1][1](x)), float(_IDX[1][2](x))


def skin_top(X, Y, umax=0.80):
    """dorsal skin z over the hand body (vectorised); y is clamped to the interior so an offset plate does not dive at the edge"""
    X = np.asarray(X, float)
    Y = np.asarray(Y, float)
    Xc = np.clip(X, _tab[0, 0], _tab[-1, 0])
    hw, zd, zp, yc = [f(Xc) for f in _bitp]
    u = np.minimum(np.abs(Y - yc) / hw, umax)
    return zd * (1.0 - u ** HM.BODY_E) ** (1.0 / HM.BODY_E)


def conf_slab(cs, z_off, thick, fn=skin_top, edge=2.0):
    """flat slab (2-D outline cs extruded by thick) warped so its bottom follows fn(x, y) + z_off"""
    b = M.extrude(cs, thick).refine_to_length(edge)
    return b.warp_batch(lambda P: np.c_[P[:, 0], P[:, 1], P[:, 2] + fn(P[:, 0], P[:, 1]) + z_off])


def finger_loft(x0, x1, off, step=1.5, tip_clamp=None, fn=None):
    """solid tube around the straight index finger, offset by `off` from the skin (x0..x1).  Beyond tip_clamp the
    section is held at its value there, so a cup can run out past the dome equator."""
    xs = np.append(np.arange(x0, x1, step), x1)
    rings = []
    for x in xs:
        xq = x if tip_clamp is None else min(x, tip_clamp)
        hw, zd, zp = fp(xq)
        rings.append(HM.ring(np.array([x, 0.0, 0.0]), np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0]),
                             hw + off, zd + off, zp + off))
    return HM.to_manifold(HM.loft(rings))


def hand_manifold(**kw):
    return H.manifold(**kw)


def hand_part_manifolds(**kw):
    return {n: HM.to_manifold(m) for n, m in H.parts(**kw).items()}


def section_cs(x, parts=("body", "index", "middle", "ring", "little", "thumb"), flex=None):
    """2-D (y, z) outline of the hand at plane x (for hoop straps)"""
    out = None
    for n, m in hand_part_manifolds().items():
        if n not in parts:
            continue
        sl = m.slice(float(x)) if hasattr(m, "slice") else None
    return out
