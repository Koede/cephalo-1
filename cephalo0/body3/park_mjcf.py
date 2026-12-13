"""Cephalo-0 body3: contact geometry of the new park for the MuJoCo fragment (called by body_mjcf.py).  Everything is built from the numbers of body_params.PIN / PARK_B / SEAM and park_parts.SEAM_Z.
Frame of a pin unit: local x = tangential (the direction the rotor moves), local y = radial, z = mast axis; turned by (az - 90 deg) into the world.  Meshes are convex hulls written to mjcf/contact/ (mm).
  B park  pin on F (fixed), points up into the bush in the B drum flange (rotor B); surface = flange lower face; funnel on that face.
  A seam  two pins on rotor B point down into the lug bushes on rotor A; surface = lug upper face (16 mm wide, so only +-3.8 deg at r 121 can be pressed on); funnel on that face.
Joint convention in the model: q = 0 pin engaged (tip in the bush), q > 0 retracted along the retract axis; q_max = stroke.  Detent: frictionloss 8 N (bistable, holds at either end).
"""
import math
import numpy as np
import trimesh
from body_params import *
import park_parts as PP

def hull(points, path):
    h = trimesh.convex.convex_hull(np.asarray(points, float))
    h.export(path)

def rot_pts(pts, az_deg):
    """local (x tangential, y radial, z) -> world, turn (az - 90) about z"""
    t = math.radians(az_deg - 90.0); c, s = math.cos(t), math.sin(t)
    return [(x * c - y * s, x * s + y * c, z) for x, y, z in pts]

def wall_pts(sign, yc, half_y, z_surf, z_far, fd, bore, surf_top, x_out=8.0, mouth=None):
    """one convex wall (side of the bore) with the funnel: bore half width b = bore/2 at the far side of the funnel, mouth half width m at the surface.
    surf_top False: surface is the LOWER face (pin from below, B park): surface at z_surf, the wall extends upward to z_far.
    surf_top True : surface is the UPPER face (pin from above, seam): surface at z_surf, the wall extends downward to z_far."""
    b = bore / 2; m = (mouth if mouth else PIN["mouth_d"]) / 2
    dz = fd if not surf_top else -fd
    poly = [(sign * b, z_far), (sign * b, z_surf + dz), (sign * m, z_surf), (sign * x_out, z_surf), (sign * x_out, z_far)]
    pts = []
    for y in (yc - half_y, yc + half_y):
        for x, z in poly: pts.append((x, y, z))
    return pts

def pin_hull_pts(yc, z_tip, length, sgn):
    """tapered pin along z at (0, yc): sgn +1 tip is the TOP (pin points up), -1 tip is the BOTTOM.  Cone nose nose_len, tip diameter tip_d, land d."""
    r0, r1 = PIN["d"] / 2, PIN["tip_d"] / 2
    nl = PIN["nose_len"]
    zs = [(z_tip, r1), (z_tip - sgn * nl, r0), (z_tip - sgn * length, r0)]
    pts = []
    for z, r in zs:
        for a in np.linspace(0, 2 * math.pi, 17)[:-1]:
            pts.append((r * math.cos(a), yc + r * math.sin(a), z))
    return pts

def build(OUT, geoms, meshes):
    """adds contact meshes and geoms; returns dict of parameters used by the physics script."""
    import os
    cdir = os.path.join(OUT, "contact"); os.makedirs(cdir, exist_ok=True)
    bore = PIN["d"] + PIN["hole_clear"]
    fd = PP.funnel_depth(PIN["bush_od"], bore)
    info = {}
    # ------------------------------------------------------------------ B park: pin on F, flange on rotor B, az 90
    zf0, zl = 1.75, 6.5
    yc = PARK_B["r_land"]
    for s, nm in ((1, "parkB_wp"), (-1, "parkB_wn")):
        hull(wall_pts(s, yc, 6.0, zf0, zl, fd, bore, False), os.path.join(cdir, nm + ".stl"))
        meshes.append(f'<mesh name="{nm}" file="../mjcf/contact/{nm}.stl" scale="0.001 0.001 0.001"/>')
        geoms["rotorB"].append(f'<geom name="{nm}" type="mesh" mesh="{nm}" group="2" contype="2" conaffinity="1"/>')
    # the flange ring face, from 12 deg either side of the bush round the whole ring (convex 12 deg sectors, 24 to 34 mm)
    def sector(r0, r1, a0, a1, n=4):
        th = np.radians(np.linspace(a0, a1, n))
        return [(r1 * math.sin(t), r1 * math.cos(t)) for t in th] + [(r0 * math.sin(t), r0 * math.cos(t)) for t in th[::-1]]
    for k in range(28):
        nm = f"ringB_{k}"; poly = sector(24.0, 34.0, 12.0 + 12.0 * k, 24.0 + 12.0 * k)
        pts = [(x, y, z) for (x, y) in poly for z in (zf0, zl)]
        hull(pts, os.path.join(cdir, nm + ".stl"))
        meshes.append(f'<mesh name="{nm}" file="../mjcf/contact/{nm}.stl" scale="0.001 0.001 0.001"/>')
        geoms["rotorB"].append(f'<geom name="{nm}" type="mesh" mesh="{nm}" group="2" contype="2" conaffinity="1"/>')
    z_tip_eng = zl + 2.0
    hull(pin_hull_pts(yc, z_tip_eng, 18.0, +1), os.path.join(cdir, "pinB.stl"))
    meshes.append('<mesh name="pinB" file="../mjcf/contact/pinB.stl" scale="0.001 0.001 0.001"/>')
    geoms["lockB"].append('<geom name="pinB" type="mesh" mesh="pinB" group="2" contype="1" conaffinity="2"/>')
    info["B"] = dict(stroke_mm=8.5, tip_eng=z_tip_eng, surface_z=zf0, axis=(0, 0, -1), r=yc, com_shift=(0.0, 0.0, 8.5))
    # ------------------------------------------------------------------ A seam: pins on rotor B, lugs on rotor A
    Z = PP.SEAM_Z; zl0, zl1 = Z["lug"]
    stroke = Z["stroke"]; tip_ret = Z["tip_ret"]; tip_eng = tip_ret - stroke
    yc = PP.SEAM_R
    for i, az in enumerate(SEAM["az_deg"]):
        for s, nm in ((1, f"seam{i}_wp"), (-1, f"seam{i}_wn")):
            pts = rot_pts(wall_pts(s, yc, 6.0, zl1, zl0, fd, bore, True), az)
            hull(pts, os.path.join(cdir, nm + ".stl"))
            meshes.append(f'<mesh name="{nm}" file="../mjcf/contact/{nm}.stl" scale="0.001 0.001 0.001"/>')
            geoms["rotorA"].append(f'<geom name="{nm}" type="mesh" mesh="{nm}" group="2" contype="2" conaffinity="1"/>')
        nm = "pinA" if i == 0 else "pinA2"
        hull(rot_pts(pin_hull_pts(yc, tip_eng, Z["length"], -1), az), os.path.join(cdir, nm + ".stl"))
        meshes.append(f'<mesh name="{nm}" file="../mjcf/contact/{nm}.stl" scale="0.001 0.001 0.001"/>')
        geoms["lockA"].append(f'<geom name="{nm}" type="mesh" mesh="{nm}" group="2" contype="1" conaffinity="2"/>')
    info["A"] = dict(stroke_mm=stroke, tip_eng=tip_eng, surface_z=zl1, axis=(0, 0, 1), r=yc, com_shift=(0.0, 0.0, -stroke), lug_half_mm=8.0)
    return info
