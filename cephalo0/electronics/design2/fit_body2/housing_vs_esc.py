"""Runs the COPY of body2/body_housings.py (body_housings_copy.py, unchanged) with the real rev5 sizes and compares the lock-bolt housings, sleeves and levers of all four arms
(arm k = arm 0 turned by 90 k deg about z [assumed from body_housings.py docstring]) with the ESC box at azimuth 225 and 315 deg (body2 body_design.py: near edge 92 mm, box z 11 to 11 + H,
long side tangential).  Three box sizes (design2 v3 adds 58.5 x 49.9 x 16.4: 1.8 mm more under the board for the bottom side parts, see make_pcb.py; the body3 inner skin 148.8 mm is the 1.67 mm margin it quotes for the 14.6 box): body2 now (51.5 x 44 x 12) and the size the v2 ESC board needs (58.5 x 49.9 x 14.6: board 55.5 x 46.9 + 1.5 mm wall each side, tallest part 11.6 + 3 mm).
python3 housing_vs_esc.py   -> housing_vs_esc.json
"""
import json
import math
import os
import sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, "/home/user/cephalo-1/cephalo0/rev5")
import importlib.util
spec = importlib.util.spec_from_file_location("bhc", os.path.join(HERE, "body_housings_copy.py"))
H = importlib.util.module_from_spec(spec)
spec.loader.exec_module(H)

def rotz(v, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return np.stack([v[:, 0] * c - v[:, 1] * s, v[:, 0] * s + v[:, 1] * c, v[:, 2]], axis=1)

verts = []
for g in "AB":
    for p in H.housing_parts_clipped(g):
        m = p["solid"].to_mesh()
        v = np.asarray(m.vert_properties)[:, :3]
        for k in range(4):
            verts.append((g, p["name"], k, rotz(v, 90 * k)))

def box_dist(pts, az, U0, W, L, z0, z1):
    # box in its own frame: u (radial) U0..U0+W, v (tangential) +-L/2, z z0..z1 ; turn the points by -az
    q = rotz(pts, -az)
    du = np.maximum(np.maximum(U0 - q[:, 0], q[:, 0] - (U0 + W)), 0)
    dv = np.maximum(np.abs(q[:, 1]) - L / 2, 0)
    dz = np.maximum(np.maximum(z0 - q[:, 2], q[:, 2] - z1), 0)
    return np.sqrt(du ** 2 + dv ** 2 + dz ** 2)

out = {}
for name, (L, W, Hh) in {"body2_now_51.5x44x12": (51.5, 44.0, 12.0), "v2_needed_58.5x49.9x14.6": (58.5, 49.9, 14.6), "v3_recommended_58.5x49.9x16.4": (58.5, 49.9, 16.4)}.items():
    best = (1e9, None)
    for (g, nm, k, v) in verts:
        for az in (225, 315):
            d = float(box_dist(v, az, 92.0, W, L, 9.0, 11.0 + Hh).min())      # 9.0 = bottom of the 2 mm mounting plate
            if d < best[0]:
                best = (d, f"{g}:{nm} arm {k} box az {az}")
    # sphere margin of the far top corner (inner shell R_IN = 148.3)
    far = math.sqrt((92.0 + W) ** 2 + (L / 2) ** 2 + (11.0 + Hh) ** 2)
    out[name] = {"min_distance_housing_to_box_mm": round(best[0], 2), "closest": best[1], "far_top_corner_radius_mm": round(far, 2), "margin_to_inner_shell_148.3_mm": round(148.3 - far, 2), "margin_to_inner_shell_148.8_body3_mm": round(148.8 - far, 2),
                 "gap_to_tray_z29.5_mm": round(29.5 - (11.0 + Hh), 2)}
out["note"] = "[calc] vertex-to-box distance on the clipped housing solids (an upper bound on the true minimum distance by the mesh spacing); the tray height 29.5 is from body_checks.py (BD.Z_TRAY[0]) [repo] and is not re-derived here"
json.dump(out, open(os.path.join(HERE, "housing_vs_esc.json"), "w"), indent=1)
print(json.dumps(out, indent=1))
