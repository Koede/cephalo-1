"""Cord channels cut into copies of the segment solids, wall checks, and the cord path for the MuJoCo model.

The cord (one per arm, Dyneema-class braid, 1.0 mm [assumed spec]) runs on the PALM side of every knuckle in a straight Ø1.6 channel
at y = 0 in each segment.  Where it crosses a hinge it passes around the palm side of the barrel at lever l (knuckle 9.0 mm, swing hinge
barrel radius + 0.9 mm).  The channel is straight between the face points of two neighbouring joints; wall thickness is measured on
the solid (distance from the channel axis to the nearest surface of the uncut segment, minus the channel radius).

python3 arms_cad.py -> stl/*.stl, cord_paths.json, cad_out.txt
"""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import manifold3d as mf
import trimesh
import arms_common as AC

C = AC.C; R = AC.R
CH_D = 1.6               # channel diameter mm
CORD_D = 1.0             # cord diameter mm [assumed]
WALL_MIN = 1.2           # mm
KNUCKLE_LEVER = 10.5     # mm below the pin axis on the palm side [calc: socket radius 8.3 + channel radius 0.8 + web 1.4]
SWING_CLEAR = 0.9
EXT = 3.0                # channel runs this far through each face so it opens into the joint gap
END_SKIP = 4.0           # wall is not checked this close to the faces (the channel opens into the joint)

# rev 5: the cord channels, guides, slots and bores are cut in rev6_features.py (the CAD of record); the cord geometry below is read from there
import rev6_features as RF
CORD_LAST = RF.CORD_LAST
CORD_FIRST = RF.CORD_FIRST
KNUCKLE_LEVER = RF.KNUCKLE_LEVER


def frame(phi):
    a = math.radians(phi)
    return np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])      # along-arm t, palm normal n (toward the sphere centre)


lever_of = RF.lever_of
cord_points = RF.cord_points


def cylinder_between(p0, p1, r, y=0.0):
    """Manifold cylinder of radius r along the segment p0 -> p1 in the x-z plane at height y (mm)."""
    p0 = np.asarray(p0, float); p1 = np.asarray(p1, float)
    L = np.linalg.norm(p1 - p0); d = (p1 - p0) / L
    alpha = math.degrees(math.atan2(d[1], d[0]))
    cyl = mf.Manifold.cylinder(L, r, r, 24).rotate([0, 90, 0]).rotate([0, -alpha, 0])
    return cyl.translate([p0[0], y, p0[1]])


def channel_axis(g, i, cps):
    """Straight channel of segment i: from the cord point at joint i to the one at joint i+1, extended EXT mm through each face.
    Returns (p_start, p_end) or None if segment i is not crossed by the cord."""
    if i not in cps or (i + 1) not in cps:
        return None
    a = cps[i]["P"]; b = cps[i + 1]["P"]
    d = (b - a) / np.linalg.norm(b - a)
    return a - EXT * d, b + EXT * d


def signed_distance(mesh, pts):
    """Signed distance (+ inside) with no rtree: brute-force closest point plus a parity ray cast (Moller-Trumbore)."""
    _, dist, _ = trimesh.proximity.closest_point_naive(mesh, pts)
    tri = mesh.triangles                                  # (m, 3, 3)
    d = np.array([0.5773, 0.3711, 0.7316]); d = d / np.linalg.norm(d)
    inside = np.zeros(len(pts), bool)
    v0 = tri[:, 0]; e1 = tri[:, 1] - v0; e2 = tri[:, 2] - v0
    h = np.cross(d, e2); a = np.einsum("ij,ij->i", e1, h)
    ok = np.abs(a) > 1e-12
    for k, p in enumerate(pts):
        s_ = p - v0
        u = np.einsum("ij,ij->i", s_, h) / np.where(ok, a, 1.0)
        q = np.cross(s_, e1)
        v = (q @ d) / np.where(ok, a, 1.0)
        t = np.einsum("ij,ij->i", e2, q) / np.where(ok, a, 1.0)
        hit = ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-9)
        inside[k] = (hit.sum() % 2) == 1
    return np.where(inside, dist, -dist)


def wall_analytic(g, p0, p1, r, n=80):
    """Wall to the sphere skin and to the palm (inner) face along the channel axis, analytic: the slice is an annular sector."""
    Pa = AC.arm_params(g)
    pts = np.linspace(p0, p1, n)
    rho = np.hypot(pts[:, 0], pts[:, 1])
    phi = np.degrees(np.arctan2(pts[:, 0], -pts[:, 1]))
    t = np.array([C.thickness(Pa, p) for p in phi])
    outer = R - rho - r
    inner = rho - (R - t) - r
    return float(outer.min()), float(inner.min())


def wall_along(seg_mesh, p0, p1, r, n=60, skip=END_SKIP):
    """Wall (mm) along the channel axis: signed distance of sample points to the uncut segment surface, minus the channel radius.
    Points outside the solid (inside a joint gap) are not counted.  Returns (min wall, list of (s, wall))."""
    pts2 = np.linspace(p0, p1, n)
    L = np.linalg.norm(np.asarray(p1) - np.asarray(p0))
    pts = np.stack([pts2[:, 0], np.zeros(n), pts2[:, 1]], 1)
    sd = signed_distance(seg_mesh, pts)          # + inside
    s = np.linspace(0, L, n)
    ok = (s > skip) & (s < L - skip) & (sd > 0)
    w = sd - r
    if not ok.any():
        return None, []
    return float(w[ok].min()), [(float(a), float(b)) for a, b in zip(s[ok], w[ok])]


def run(out_dir=HERE):
    """Rev 5: the segments from rev6_joints already carry every feature; export them as stl/arm_{g}_seg{i}_cord.stl (name kept for mjcf_gen) and write the cord paths."""
    os.makedirs(os.path.join(out_dir, "stl"), exist_ok=True)
    lines = []; res = {}

    def P(s=""):
        lines.append(s); print(s)
    P("Cord paths of rev 5 (channels are cut in rev6_features.py; their wall checks are in rev6_checks.py), relief %.1f deg" % AC.J["relief_deg"])
    for g in "AB":
        segs, hw, info, H = AC.group(g)
        cps = cord_points(g)
        P(f"\nArm {g}: cord joints {sorted(cps)}")
        arm = dict(group=g, joints={}, segments={})
        for j, c in cps.items():
            arm["joints"][j] = dict(kind=info[j]["kind"], lever_mm=c["lever"], pin=[float(c["pin"][0]), float(c["pin"][1])], P=[float(c["P"][0]), float(c["P"][1])],
                                    t=[float(x) for x in c["t"]], n=[float(x) for x in c["n"]])
            P(f"  joint {j} ({info[j]['kind']:9s}) lever {c['lever']:.1f} mm")
        for i, s in enumerate(segs):
            AC.mesh_of(s).export(os.path.join(out_dir, "stl", f"arm_{g}_seg{i:02d}_cord.stl"))
            arm["segments"][i] = dict(i=i, pieces=len(s.decompose()), volume_mm3=float(s.volume()))
        res[g] = arm
    # cord length in each mode: hand calc, sum of lever x turn at every joint the cord crosses (from this work's deltas)
    for g in "AB":
        cps = cord_points(g)
        P(f"\nArm {g} cord length change from the stowed pose, hand calc (lever x delta):")
        arm = res[g]; arm["cord_dL_mm"] = {}
        for mode in ("ball", "propeller", "leg"):
            d = AC.deltas_mine(g, mode)
            dL = sum(-cps[j]["lever"] * math.radians(d[j]) for j in cps)          # negative delta = opening = cord path lengthens
            arm["cord_dL_mm"][mode] = float(dL)
            P(f"  {mode:9s}: {dL:6.1f} mm")
    json.dump(res, open(os.path.join(out_dir, "cord_paths.json"), "w"), indent=1, default=float)
    open(os.path.join(out_dir, "cad_out.txt"), "w").write("\n".join(lines) + "\n")
    return res


if __name__ == "__main__":
    run()
