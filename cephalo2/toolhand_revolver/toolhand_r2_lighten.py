"""Lightening helpers for the R2-lite CAD: shapely regions -> manifold pockets with an isogrid of ribs (2026-12-11).
A pocket region is the part's outline pulled in by a rim, minus keep-out zones (bearing seats, bosses, screw seats, anything that must stay solid),
minus a 3-direction rib grid; the cells that are left are cut out as pockets with rounded corners."""
import math
import numpy as np
import manifold3d as mf
from shapely.geometry import Polygon, MultiPolygon, Point, LineString, box as sbox
from shapely.geometry.polygon import orient
from shapely.ops import unary_union
from shapely import affinity


def footprint(m, holes=False):
    """Shapely geometry of the XY projection of a manifold (outer outline; holes=True keeps through-holes)."""
    G = None
    for q in m.project().to_polygons():
        pg = Polygon(q)
        if pg.area < 1e-6:
            continue
        G = pg if G is None else G.symmetric_difference(pg)
    if G is None:
        return Polygon()
    if holes:
        return G
    parts = [G] if isinstance(G, Polygon) else list(G.geoms)
    return unary_union([Polygon(p.exterior) for p in parts])


def to_manifold(geom, z0, z1):
    """Extrude a shapely Polygon / MultiPolygon (with holes) from z0 to z1."""
    polys = [geom] if isinstance(geom, Polygon) else [g for g in getattr(geom, "geoms", []) if isinstance(g, Polygon)]
    out = []
    for p in polys:
        if p.is_empty or p.area < 1e-6:
            continue
        p = orient(p, 1.0)
        rings = [list(p.exterior.coords)[:-1]] + [list(i.coords)[:-1] for i in p.interiors]
        out.append(mf.Manifold.extrude(mf.CrossSection(rings), z1 - z0).translate([0, 0, z0]))
    if not out:
        return None
    return mf.Manifold.batch_boolean(out, mf.OpType.Add) if len(out) > 1 else out[0]


def grid(bounds, rib=2.0, pitch=11.0, angles=(0.0, 60.0, 120.0), origin=(0.0, 0.0)):
    """Union of rib-wide lines in the given directions, spaced `pitch` apart, covering `bounds` (minx, miny, maxx, maxy)."""
    minx, miny, maxx, maxy = bounds
    R = math.hypot(maxx - minx, maxy - miny) + 2 * pitch
    cx, cy = (minx + maxx) / 2, (miny + maxy) / 2
    lines = []
    for a in angles:
        n = int(R / pitch) + 1
        for i in range(-n, n + 1):
            ln = LineString([(-R, i * pitch), (R, i * pitch)])
            lines.append(affinity.rotate(ln, a, origin=(0, 0)))
    g = unary_union(lines).buffer(rib / 2, cap_style=2)
    return affinity.translate(g, cx + origin[0], cy + origin[1])


def cells(region, rib=2.0, pitch=11.0, min_area=30.0, corner=0.8, angles=(0.0, 60.0, 120.0), origin=(0.0, 0.0)):
    """Isogrid pockets inside `region` (shapely): region minus rib grid, cells smaller than min_area dropped, corners rounded by `corner`."""
    if region.is_empty:
        return Polygon()
    g = grid(region.bounds, rib, pitch, angles, origin)
    c = region.difference(g)
    parts = [c] if isinstance(c, Polygon) else list(c.geoms)
    keep = []
    for p in parts:
        if not isinstance(p, Polygon):
            continue
        q = p.buffer(-corner).buffer(corner)
        qs = [q] if isinstance(q, Polygon) else list(getattr(q, "geoms", []))
        keep += [x for x in qs if isinstance(x, Polygon) and x.area >= min_area]
    return unary_union(keep) if keep else Polygon()
