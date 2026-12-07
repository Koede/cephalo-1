"""Cephalo-0 body2: search for a free straight path for the B cross torque tube (OD 5, along y, y -54..54) in the arm xz plane.
Obstacles (arm frame, projected on xz because the tube crosses every y): the rev 5 B pocket parts (servos, crank, coupler, bolts), the swept coupler plate
(rev5_features.coupler_sweeps), and the swept crank (crank STL turned about the crank axis through the linkage range).  Prints the free area and the best point.
Run: python3 tube_search.py"""
import os, sys, math, json
import numpy as np, manifold3d as mf, trimesh
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from body_params import *
import rev5_features as RF
from body_design import tube, cyl, box

def load(path):
    t = trimesh.load(path); return mf.Manifold(mf.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))

def proj_xz(m):
    """projection of a manifold onto the xz plane as a CrossSection with coordinates (x, z)"""
    return m.rotate([90, 0, 0]).project()          # y -> -z? rotate +90 about x: (x, y, z) -> (x, -z, y): project onto XY gives (x, y') = (x, -z)... mirrored below

def obstacles(g="B"):
    parts = [load(os.path.join(ARMS_PARTS, f)) for f in sorted(os.listdir(ARMS_PARTS)) if f.startswith(f"arm_{g}_")]
    lk = RF.linkage_for(g)
    rel, gnd = RF.coupler_sweeps(g, 60)
    crank = [load(os.path.join(ARMS_PARTS, f)) for f in sorted(os.listdir(ARMS_PARTS)) if f.startswith(f"arm_{g}_crank")][0]
    O = lk["O"]; dphi = float(lk["phi_end"] - lk["phi0"])
    sw = mf.Manifold()
    for a in np.linspace(0.0, dphi, 40):
        # crank turns about the y axis through O; sign checked against the coupler end Q (the linkage record)
        c = crank.translate([-O[0], 0, -O[1]]).rotate([0, -a, 0]).translate([O[0], 0, O[1]])
        sw += c
    return parts, gnd, sw

def main():
    parts, gnd, sw = obstacles("B")
    allobs = mf.Manifold()
    for p in parts: allobs += p
    allobs += gnd + sw
    # xz silhouette: rotate so that z maps to the 2D y: use rotate([-90,0,0]): (x, y, z) -> (x, z, -y)
    cs = allobs.rotate([-90, 0, 0]).project()
    free_zone = mf.CrossSection.circle(123.0 - 3.0, 128) - mf.CrossSection.circle(30.0, 64)
    # work in (x, z) with z = second coordinate of the projection
    bad = cs.offset(2.5 + 0.4, mf.JoinType.Round)
    # the tube must be below the slot floor (r_xz <= 123.5 - 3) and outside the stack zone; also inside the pocket-side half space x > 60
    zone = mf.CrossSection.circle(120.0, 128) - mf.CrossSection.circle(60.0, 64)
    half = mf.CrossSection.square([200, 200]).translate([0, -200])      # x >= 0, z <= 0 quadrant
    zone = zone ^ half
    free = zone - bad
    polys = free.to_polygons()
    out = dict(obstacle_area_mm2=cs.area(), free_area_mm2=free.area(), n_polys=len(polys))
    if len(polys):
        best = None
        for P in polys:
            P = np.asarray(P)
            if len(P) < 3: continue
            c = P.mean(axis=0)
            area = 0.5 * abs(np.dot(P[:, 0], np.roll(P[:, 1], -1)) - np.dot(P[:, 1], np.roll(P[:, 0], -1)))
            if best is None or area > best[0]: best = (area, c.tolist())
        out["largest_free_pocket"] = dict(area_mm2=best[0], centroid_xz=best[1])
    old = np.array([114.0, -28.0])
    d_old = None
    # distance of the old tube point to the obstacle
    circ = mf.CrossSection.circle(2.5, 48).translate(list(old))
    out["old_tube_overlap_mm2"] = (circ ^ cs).area()
    print(json.dumps(out, indent=1))
    json.dump(out, open(os.path.join(HERE, "out", "tube_search.json"), "w"), indent=1)

if __name__ == "__main__":
    main()
