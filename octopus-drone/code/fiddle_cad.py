"""Fiddlehead tentacle CAD: printable wedge segments (PETG cores), cable/backbone/shock-cord routing, STL export,
forward kinematics shared with the MuJoCo model (fiddlehead.py), and scene meshes for renders.

Per segment i (scale f = q^i): top (backbone) length l, inner face shorter by the wedge gap 2e (closes at theta_max),
height h, depth d (across the curl plane, along the handle).  Features:
  - backbone slot on the top for a 1.2 mm TPU 95A strip that runs the full length (the hinges are its flexure)
  - two 4 mm standoffs with a 2 mm shock cord along the back: uniform opening preload at every joint (0.035 N m est.),
    which makes the bend start at the thick base and travel to the tip (octopus-like), and unrolls it when released
  - cable channel at the inner wedge corners for 1.0 mm Dyneema (PTFE liner in the 6 biggest segments)
  - grip face: shallow grooves for a 1 mm TPU/silicone skin pad (cast or printed)
Units mm.  Frame: x along the straight tentacle, z = backbone side (curl toward -z), y across.
"""
import os
import numpy as np
import manifold3d as mf
import trimesh
import fiddlehead as F

D = dict(F.BASE); D.update(F.DESIGNS["fh4"])


def segments(D=D):
    segs, q = F.geometry(D)
    th = np.radians(D["theta_max"])
    out = []
    for g in segs:
        e = (g["h"] - 1.0) * np.tan(th / 2)
        out.append(dict(g, e=e))
    return out


def prism(poly_xz, d):
    """Extrude a polygon in the x-z plane by depth d along y (centred)."""
    cs = mf.CrossSection([[(float(x), float(z)) for x, z in poly_xz]])
    m = mf.Manifold.extrude(cs, d)                    # along +z of the section plane: (x, z)->(x, y), extrude along z
    # map section (u, v, w) = (x, z_sec, extrude) -> world (x, y, z) = (u, w - d/2, v)
    T = np.array([[1, 0, 0, 0], [0, 0, 1, -d / 2], [0, 1, 0, 0]], float)
    return m.transform(T.tolist())


def cyl_y(x, z, r, d):
    c = mf.Manifold.cylinder(d, r, r, 20).translate([0, 0, -d / 2])
    return c.transform(np.array([[1, 0, 0, x], [0, 0, 1, 0], [0, -1, 0, z]], float).tolist())


def cyl_x(y, z, r, x0, x1):
    c = mf.Manifold.cylinder(x1 - x0, r, r, 16)
    return c.transform(np.array([[0, 0, 1, x0], [0, 1, 0, y], [-1, 0, 0, z]], float).tolist())


def segment_solid(s, first=False, last=False):
    l, h, d, e = s["l"], s["h"], s["d"], s["e"]
    gap0 = 0.0 if first else e
    poly = [(0.15, 0.0), (gap0, -h), (l - e, -h), (l - 0.15, 0.0)]          # counter-clockwise in (x, z)
    body = prism(poly, d)
    # rounded skin edges: intersect with a slightly smaller rounded block (fillet-ish)
    bb = 0.5 * h
    # backbone slot (top), cable channel (inner corner line), shock-cord standoffs
    slot = mf.Manifold.cube([l + 2, min(8.0, 0.55 * d), 1.3]).translate([-1, -min(8.0, 0.55 * d) / 2, -1.25])
    body = body - slot
    rc = 0.65 if h > 6 else 0.55
    body = body - cyl_x(0.0, -(h - 1.0), rc, -1, l + 1)
    if h > 5:
        post = mf.Manifold.cylinder(4.0, 1.4, 1.1, 14).translate([l * 0.5, 0.0, 0.0])
        body = body + post - cyl_y(l * 0.5, 3.0, 0.9, 4.0)
    # grip-pad grooves on the inner face
    for k in (-1, 1):
        if d > 8:
            body = body - mf.Manifold.cube([max(l - e - gap0 - 1.0, 1.0), 1.2, 0.6]).translate([gap0 + 0.5, k * d * 0.3 - 0.6, -h - 0.3])
    if first:
        # root block: bolts to the winch cradle (2 x M3)
        body = body - cyl_y(l * 0.3, -h * 0.5, 1.6, d + 2) - cyl_y(l * 0.7, -h * 0.5, 1.6, d + 2)
    if last:
        body = body - cyl_y(l * 0.5, -h * 0.55, 0.7, d + 2)          # cable end knot cross-hole
    return body


def chain_T(q_deg, D=D):
    """Body frames (4x4) of every segment for joint angles q (deg, len N-1), same convention as the MuJoCo model."""
    segs = segments(D)
    hx = np.sin(np.radians(D.get("helix", 0.0))); hy = np.cos(np.radians(D.get("helix", 0.0)))
    ax = np.array([hx, hy, 0.0])
    T = np.eye(4); out = [T.copy()]
    for i in range(1, len(segs)):
        Tl = np.eye(4); Tl[0, 3] = segs[i - 1]["l"]
        a = np.radians(q_deg[i - 1])
        K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
        R = np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K
        Tr = np.eye(4); Tr[:3, :3] = R
        T = T @ Tl @ Tr
        out.append(T.copy())
    return out


_SOL = None


def solids():
    global _SOL
    if _SOL is None:
        segs = segments()
        _SOL = [segment_solid(s, i == 0, i == len(segs) - 1) for i, s in enumerate(segs)]
    return _SOL


def export(folder="fiddlehead_stl"):
    os.makedirs(folder, exist_ok=True)
    info = []
    tot = 0.0
    for i, m in enumerate(solids()):
        me = m.to_mesh()
        t = trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts))
        t.export(f"{folder}/fiddlehead_seg{i:02d}.stl")
        info.append(dict(i=i, watertight=bool(t.is_watertight), vol=round(float(t.volume), 1)))
        tot += t.volume
    return info, tot * 1.27e-3          # g in PETG


if __name__ == "__main__":
    info, g = export()
    print(f"{len(info)} segments, all watertight: {all(x['watertight'] for x in info)}, PETG mass {g:.1f} g")
    segs = segments()
    print("base l/h/d", round(segs[0]['l'], 1), round(segs[0]['h'], 1), round(segs[0]['d'], 1),
          " tip", round(segs[-1]['l'], 1), round(segs[-1]['h'], 1), round(segs[-1]['d'], 1))
