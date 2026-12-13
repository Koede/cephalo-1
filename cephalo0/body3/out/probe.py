import sys, os, numpy as np, math, trimesh
sys.path.insert(0,'/home/user/cephalo-1/cephalo0/body3')
import body_design as BD
from body_params import *
import rev5_features as RF
parts, sh = BD.build()
dr, dz = 1.0, 1.0
nr, nz = 160, 160                  # r 0..160, z -160..0+? use z -150..+10
z0g = -150.0
def grid(): return np.zeros((nr, 170), bool)
G = {"A": grid(), "B": grid(), "F": grid()}
def add(g, mesh, ownr):
    pts = mesh.sample(max(2000, int(mesh.area * 3))) if mesh.area > 0 else mesh.vertices
    pts = np.vstack([pts, mesh.vertices])
    r = np.hypot(pts[:, 0], pts[:, 1]); z = pts[:, 2]
    ir = np.clip((r / dr).astype(int), 0, nr - 1); iz = np.clip(((z - z0g) / dz).astype(int), 0, 169)
    G[ownr][ir, iz] = True
skip = {"shell_cap", "shell_band", "shell_upper", "seam_cap_rim", "seam_band_lower_rim", "seam_band_upper_rim", "seam_upper_lower_rim", "band_ring_B", "eye_lens", "deck"}
for p in parts:
    if p.solid is None or p.name in skip or p.name.startswith("seam_") or p.name.startswith("park_") or p.name.startswith("snap_") or p.name.startswith("av_rib") or p.name in ("camera_bracket","eye_camera"): continue
    o = p.owner if p.owner in ("A", "B") else "F"
    if p.owner in ("MX", "MY", "CX", "CY"): continue
    add(None, BD.to_trimesh(p.solid), o)
# the arm pocket parts (rev5 STL, not canted) and rev6 bolts for the four arms
for fn in sorted(os.listdir(ARMS_PARTS)):
    if not fn.endswith(".stl") or "bolt" in fn: continue
    g = fn.split("_")[1]; t = trimesh.load(os.path.join(ARMS_PARTS, fn))
    for k in range(4):
        if "AB"[k % 2] != g: continue
        m = t.copy(); m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(90 * k), [0, 0, 1])); add(None, m, g)
np.save('/home/user/cephalo-1/cephalo0/body3/out/occ_A.npy', G["A"]); np.save('/home/user/cephalo-1/cephalo0/body3/out/occ_B.npy', G["B"]); np.save('/home/user/cephalo-1/cephalo0/body3/out/occ_F.npy', G["F"])
# report: for each radius band, the z extents of A, B, F occupancy
for r0, r1 in ((36, 43), (43, 60), (60, 86), (86, 110), (110, 126), (126, 134)):
    for o in "ABF":
        zs = np.where(G[o][r0:r1].any(axis=0))[0]
        print(f"r {r0:3d}-{r1:3d} {o}: z", (round(zs.min() + z0g), round(zs.max() + z0g + 1)) if len(zs) else None, "gaps >=6 mm:", end=" ")
        occ = G[o][r0:r1].any(axis=0); runs = []; s = None
        for i, v in enumerate(list(occ) + [True]):
            if not v and s is None: s = i
            if v and s is not None:
                if i - s >= 6: runs.append((s + z0g, i + z0g))
                s = None
        print(runs[:8])
