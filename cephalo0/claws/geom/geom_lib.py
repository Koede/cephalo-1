"""Cephalo-0 claw tetrapod study (no flight): shared helpers.  Frame: mm, +z up, ball centre at the origin.
Closed ball: fixed dome = sphere R=150 above z=0 (flat base at z=0); lower hemisphere = 4 lunes (octants), lune k covers azimuth [90k, 90k+90] deg, bisector 45+90k deg.
Everything here is written inside claws/geom only; nothing else in the repo is touched."""
import os, sys, math, json
sys.dont_write_bytecode = True
os.environ.setdefault("PYTHONDONTWRITEBYTECODE", "1")
import numpy as np
import manifold3d as mf

R = 150.0                       # ball radius [repo legs_up: R=150 mm]
OUT = "/home/user/cephalo-1/cephalo0/claws/geom"
RES = OUT + "/results"
FIG = OUT + "/figures"
NSEG = 256                      # sphere tessellation
os.makedirs(RES, exist_ok=True); os.makedirs(FIG, exist_ok=True)


def sphere(r=R, n=NSEG):
    return mf.Manifold.sphere(r, n)


def box(x0, x1, y0, y1, z0, z1):
    return mf.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def lune0(wall=0.0, n=NSEG):
    """octant x>=0, y>=0, z<=0 of the ball (outer solid) or its inward offset by `wall` (inner void of a hollow shell)."""
    w = wall
    return sphere(R - w, n) ^ box(w, R, w, R, -R, -w)


def rot_z(m, k):
    return m.rotate([0, 0, 90.0 * k])


def lune(k=0, wall=0.0, n=NSEG):
    return rot_z(lune0(wall, n), k)


def dome(n=NSEG):
    return sphere(R, n) ^ box(-R, R, -R, R, 0, R)


def mesh_np(m):
    me = m.to_mesh()
    V = np.array(me.vert_properties)[:, :3].astype(float)
    T = np.array(me.tri_verts).astype(int)
    return V, T


def mass_props(m):
    """volume, centroid from the closed triangle mesh (signed tetrahedra about the origin)."""
    V, T = mesh_np(m)
    a, b, c = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
    v6 = np.einsum('ij,ij->i', a, np.cross(b, c))
    vol = v6.sum() / 6.0
    cen = ((a + b + c) * v6[:, None]).sum(0) / (4.0 * v6.sum())   # tetra centroid (a+b+c)/4 weighted by v6
    return float(vol), cen


def link_box(p0, p1, w=14.0, t=10.0, azim_deg=45.0):
    """box for a straight link between two points of the radial plane (u, z), u = horizontal distance from the axis along azimuth azim_deg.
    w = tangential width (mm), t = thickness in the plane (mm).  Returns a manifold in 3D."""
    p0 = np.asarray(p0, float); p1 = np.asarray(p1, float)
    L = float(np.linalg.norm(p1 - p0)); ang = math.degrees(math.atan2(p1[1] - p0[1], p1[0] - p0[0]))
    b = mf.Manifold.cube([L, w, t]).translate([0, -w / 2, -t / 2])        # along +x, centred
    b = b.rotate([0, -ang, 0])                                            # rotation about y by -ang takes +x to (cos, 0, sin)
    b = b.translate([p0[0], 0, p0[1]])
    return b.rotate([0, 0, azim_deg])


def ik2(P0, A, L1, L2, up=True):
    """planar 2R IK from root P0 to attach point A; returns elbow point E (elbow above the root->A chord if up) or None if unreachable."""
    P0 = np.asarray(P0, float); A = np.asarray(A, float)
    d = A - P0; D = float(np.linalg.norm(d))
    if D > L1 + L2 + 1e-9 or D < abs(L1 - L2) - 1e-9 or D < 1e-9:
        return None
    a = (L1 ** 2 - L2 ** 2 + D ** 2) / (2 * D); h = math.sqrt(max(L1 ** 2 - a ** 2, 0.0))
    ex = d / D; n = np.array([-ex[1], ex[0]])          # n = chord rotated +90 deg (to the left of the chord)
    sgn = 1.0 if up else -1.0          # up=True: elbow on the LEFT of the chord P0->A (continuous branch: arch ^ when the chord heads outward and down)
    return P0 + a * ex + sgn * h * n


def save(name, obj):
    with open(f"{RES}/{name}.json", "w") as f:
        json.dump(obj, f, indent=1)
