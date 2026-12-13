"""Independent interference and clearance check of the Cephalo-0 rev 6 arms against the body (reviewer script).

Method (different from rev6_checks.py, which uses manifold3d boolean volumes):
  * Poses come from forward kinematics of the whole-robot MJCF (rev6/phys6/mjcf/cephalo0_phys.xml: every arm segment, the
    shell, rotors, mast, boards ... as meshes) with joint angles set to the CAD stops of rev6/pose_table.json.  mj_kinematics
    only: no dynamics, no contact solver.  The MJCF is the physics engineer's copy of the CAD, so a CAD-vs-MJCF mismatch is
    NOT covered here (that is checked separately: radius of the stowed pose and blade radii against the CAD STL).
  * Each mesh is voxelised in its own frame (scanline parity along z, pitch PITCH mm, own code) -> boolean occupancy.
  * A moving mesh is represented by its SURFACE voxel centres.  A point set is mapped into the frame of another mesh and looked
    up in its occupancy: a hit means the surface of the moving part is inside the other solid (interpenetration).
  * Clearance: signed Euclidean distance transform of the other mesh in a cropped box, read at the moving points
    (resolution about PITCH/2).
Resolution: PITCH 0.5 mm, so overlaps below about 1 mm3 and clearances below about 0.3 mm are not resolved.  This script
reports counts of hit points and the deepest penetration, it does not claim slivers.
Run:  python3 rev_geom_voxel.py [pose-set]     (about 10 to 15 minutes; results in rev_geom_voxel.json)
"""
import os, sys, json, math, time, hashlib
import numpy as np
import mujoco
from scipy import ndimage as ndi

REV6 = os.environ.get("REV6_DIR", "/home/user/cephalo-1/cephalo0/rev6")
XML = os.environ.get("XML", os.path.join(REV6, "phys6", "mjcf", "cephalo0_phys.xml"))
OUT = os.path.dirname(os.path.abspath(__file__))
CACHE = os.path.join(os.environ.get("SCRATCH", "/tmp"), "voxcache_" + hashlib.md5(XML.encode()).hexdigest()[:6])
os.makedirs(CACHE, exist_ok=True)
PITCH = 0.5          # mm
M = 1000.0           # MJCF metres -> mm

m = mujoco.MjModel.from_xml_path(XML)
d = mujoco.MjData(m)
T = mujoco.mjtObj


def name(t, i):
    return mujoco.mj_id2name(m, t, i)


def mesh_vf(mid):
    va, vn = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
    fa, fn = m.mesh_faceadr[mid], m.mesh_facenum[mid]
    return m.mesh_vert[va:va + vn].astype(np.float64) * M, m.mesh_face[fa:fa + fn].astype(np.int64)


# ---------------------------------------------------------------------------------------------------- voxeliser
def voxelize(V, F, p=PITCH):
    """parity scanline along z. returns lo (3,), occupancy bool [nx,ny,nz]; voxel (i,j,k) has centre lo + (i+.5,j+.5,k+.5)*p."""
    lo = V.min(0) - 2 * p
    hi = V.max(0) + 2 * p
    n = np.ceil((hi - lo) / p).astype(int)
    nx, ny, nz = n
    jit = np.array([0.01137, 0.00713]) * p            # keep rays off vertices and edges that sit on grid lines
    A, B, C = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    col_hits, z_hits = [], []
    for a, b, c in zip(A, B, C):
        xs = np.array([a[0], b[0], c[0]]); ys = np.array([a[1], b[1], c[1]])
        i0 = max(int(np.floor((xs.min() - lo[0]) / p - 0.5 - jit[0] / p)), 0); i1 = min(int(np.ceil((xs.max() - lo[0]) / p - 0.5)) + 1, nx)
        j0 = max(int(np.floor((ys.min() - lo[1]) / p - 0.5 - jit[1] / p)), 0); j1 = min(int(np.ceil((ys.max() - lo[1]) / p - 0.5)) + 1, ny)
        if i1 <= i0 or j1 <= j0:
            continue
        I, J = np.meshgrid(np.arange(i0, i1), np.arange(j0, j1), indexing="ij")
        px = lo[0] + (I + 0.5) * p + jit[0]; py = lo[1] + (J + 0.5) * p + jit[1]
        d1 = (px - b[0]) * (a[1] - b[1]) - (a[0] - b[0]) * (py - b[1])
        d2 = (px - c[0]) * (b[1] - c[1]) - (b[0] - c[0]) * (py - c[1])
        d3 = (px - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (py - a[1])
        neg = (d1 < 0) | (d2 < 0) | (d3 < 0); pos = (d1 > 0) | (d2 > 0) | (d3 > 0)
        inside = ~(neg & pos)
        det = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
        if abs(det) < 1e-12:
            continue
        l1 = ((b[1] - c[1]) * (px - c[0]) + (c[0] - b[0]) * (py - c[1])) / det
        l2 = ((c[1] - a[1]) * (px - c[0]) + (a[0] - c[0]) * (py - c[1])) / det
        z = l1 * a[2] + l2 * b[2] + (1 - l1 - l2) * c[2]
        col_hits.append((I * ny + J)[inside]); z_hits.append(z[inside])
    col = np.concatenate(col_hits); z = np.concatenate(z_hits)
    order = np.lexsort((z, col)); col = col[order]; z = z[order]
    occ = np.zeros((nx * ny, nz + 1), np.int8)
    # pair hits inside each column
    uc, start, cnt = np.unique(col, return_index=True, return_counts=True)
    odd = 0
    for c0, s0, k in zip(uc, start, cnt):
        if k % 2:
            odd += 1
            k -= 1
        zz = z[s0:s0 + k]
        for a_, b_ in zip(zz[0::2], zz[1::2]):
            k0 = int(np.ceil((a_ - lo[2]) / p - 0.5)); k1 = int(np.floor((b_ - lo[2]) / p - 0.5))
            if k1 >= k0:
                occ[c0, max(k0, 0)] += 1; occ[c0, min(k1 + 1, nz)] -= 1
    occ = np.cumsum(occ, axis=1)[:, :nz] > 0
    return lo, occ.reshape(nx, ny, nz), odd


def get_grid(mid):
    f = os.path.join(CACHE, f"mesh{mid}_{PITCH}.npz")
    if os.path.exists(f):
        z = np.load(f); return z["lo"], z["occ"]
    V, F = mesh_vf(mid)
    lo, occ, odd = voxelize(V, F)
    vol = occ.sum() * PITCH ** 3
    np.savez_compressed(f, lo=lo, occ=occ, odd=odd, vol=vol)
    return lo, occ


def surface_points(mid):
    lo, occ = get_grid(mid)
    er = ndi.binary_erosion(occ, iterations=1, border_value=0)
    sh = occ & ~er
    idx = np.argwhere(sh)
    return lo + (idx + 0.5) * PITCH


# ---------------------------------------------------------------------------------------------------- geometry set-up
BODY_F = name(T.mjOBJ_BODY, 1)
bid = {name(T.mjOBJ_BODY, i): i for i in range(m.nbody)}


def mesh_geoms_of(bodies, groups=(1,)):
    out = []
    for g in range(m.ngeom):
        if m.geom_type[g] == 7 and name(T.mjOBJ_BODY, m.geom_bodyid[g]) in bodies and m.geom_group[g] in groups:
            out.append(g)
    return out


# object tables: list of (label, group-tag, geom id)
rotA_children = [n for n in bid if n.startswith("a0_") or n.startswith("a2_")]
rotB_children = [n for n in bid if n.startswith("a1_") or n.startswith("a3_")]
OBJ = {"F": [], "A": [], "B": []}
for g in mesh_geoms_of(["F"]):
    OBJ["F"].append(g)
for g in mesh_geoms_of(["rotorA"]):
    OBJ["A"].append(g)
for g in mesh_geoms_of(["rotorB"]):
    OBJ["B"].append(g)
for k in range(4):
    for g in mesh_geoms_of([f"a{k}_mount"], groups=(0, 1)):
        OBJ["A" if k in (0, 2) else "B"].append(g)
SEGS = {}
for k in range(4):
    for b in bid:
        if b.startswith(f"a{k}_seg"):
            SEGS[b] = mesh_geoms_of([b], groups=(0, 1))


def glabel(g):
    mid = m.geom_dataid[g]
    return name(T.mjOBJ_MESH, mid)


JID = {name(T.mjOBJ_JOINT, j): j for j in range(m.njnt)}


def setq(jn, deg):
    j = JID[jn]
    d.qpos[m.jnt_qposadr[j]] = math.radians(deg)


def pose_joints(mode, fS=1.0, fC=1.0, extra=None):
    """mode propeller or leg, fS the fraction of the swing joints, fC the fraction of the knuckle curl."""
    pt = json.load(open(os.path.join(REV6, "pose_table.json")))["arms"]
    d.qpos[:] = m.qpos0
    for k in range(4):
        a = pt[str(k % 2)]
        tgt = a["poses"][mode]["joints"]
        g = a["group"]
        swing = {"A": [2], "B": [0, 1]}[g]
        for j, v in tgt.items():
            jn = f"a{k}_j{j}"
            if jn not in JID:
                continue
            f = fS if int(j) in swing else fC
            setq(jn, v["cad_stop_deg"] * f)
    if extra:
        for jn, v in extra.items():
            setq(jn, v)
    mujoco.mj_kinematics(m, d)


def geom_world(g):
    return d.geom_xpos[g] * M, d.geom_xmat[g].reshape(3, 3)


def rotz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


class Obj:
    def __init__(self, g):
        self.g = g; self.mid = m.geom_dataid[g]
        self.lo, self.occ = get_grid(self.mid)
        self.lbl = glabel(g)
        bn = name(T.mjOBJ_BODY, m.geom_bodyid[g])
        self.arm = int(bn[1]) if bn.startswith("a") and bn[1].isdigit() else None
        V, _ = mesh_vf(self.mid)
        self.vmin = V.min(0); self.vmax = V.max(0)
        self._sp = None

    def sp(self):
        if self._sp is None:
            self._sp = surface_points(self.mid)
        return self._sp

    def pose(self):
        t, R = geom_world(self.g)
        return t, R

    def world_aabb(self, extra=0.0, rz=0.0):
        t, R = self.pose()
        c = np.array([[x, y, z] for x in (self.vmin[0], self.vmax[0]) for y in (self.vmin[1], self.vmax[1]) for z in (self.vmin[2], self.vmax[2])])
        w = (c @ R.T + t) @ rotz(rz).T
        return w.min(0) - extra, w.max(0) + extra

    def contains_pts(self, Pw):
        """Pw world points (n,3) -> (inside bool, local points)."""
        t, R = self.pose()
        Pl = (Pw - t) @ R
        idx = np.floor((Pl - self.lo) / PITCH).astype(int)
        ok = np.all((idx >= 0) & (idx < np.array(self.occ.shape)), axis=1)
        hit = np.zeros(len(Pw), bool)
        hit[ok] = self.occ[idx[ok, 0], idx[ok, 1], idx[ok, 2]]
        return hit

    def signed_clear(self, Pw, margin=8.0):
        """signed distance (mm) of world points to this solid, positive outside, only for points within margin of its box; others +inf."""
        t, R = self.pose()
        Pl = (Pw - t) @ R
        inb = np.all((Pl > self.lo + PITCH) & (Pl < self.lo + (np.array(self.occ.shape) - 1) * PITCH), axis=1)
        res = np.full(len(Pw), np.inf)
        if not inb.any():
            return res
        # crop around the points
        P = Pl[inb]
        lo_i = np.maximum(np.floor((P.min(0) - margin - self.lo) / PITCH).astype(int), 0)
        hi_i = np.minimum(np.ceil((P.max(0) + margin - self.lo) / PITCH).astype(int), np.array(self.occ.shape))
        sub = self.occ[lo_i[0]:hi_i[0], lo_i[1]:hi_i[1], lo_i[2]:hi_i[2]]
        if sub.size == 0:
            return res
        dout = ndi.distance_transform_edt(~sub) * PITCH
        din = ndi.distance_transform_edt(sub) * PITCH
        sd = dout - din
        ii = np.floor((P - self.lo) / PITCH).astype(int) - lo_i
        ii = np.clip(ii, 0, np.array(sub.shape) - 1)
        res[inb] = sd[ii[:, 0], ii[:, 1], ii[:, 2]]
        return res


def build_objs():
    objs = {k: [Obj(g) for g in v] for k, v in OBJ.items()}
    segs = {b: [Obj(g) for g in gs] for b, gs in SEGS.items()}
    return objs, segs


def moving_set(b):
    k = int(b[1]); i = int(b.split("seg")[1])
    return ("A" if k in (0, 2) else "B"), k, i


def rotor_rz(angA=0.0, angB=0.0):
    return {"F": 0.0, "A": angA, "B": angB}


def test_pose(objs, segs, tag, rz=None, which="all", sub_stride=1, detail=False):
    """For each moving segment: hits against every body object of F, A, B (with each group's rotor angle) and against the other
    segments (not the neighbours i+-1 of the same arm).  rz: rotor angle (rad) of groups A and B (the arms ride on their rotor)."""
    rz = rz or {"F": 0.0, "A": 0.0, "B": 0.0}
    res = []
    for b, objl in segs.items():
        grp, k, i = moving_set(b)
        if which != "all" and grp != which:
            continue
        for o in objl:
            P0 = o.sp()[::sub_stride]
            t, R = o.pose()
            Pw = (P0 @ R.T + t) @ rotz(rz[grp]).T       # world: segment in its rotor frame, then rotor angle
            lo_b = Pw.min(0) - 4; hi_b = Pw.max(0) + 4
            for G in ("F", "A", "B"):
                for ob in objs[G]:
                    # world box of the other body object: bring the moving points into G's frame
                    PwG = Pw @ rotz(rz[G]) if rz[G] != 0 else Pw      # inverse rotation of the group G
                    a_lo, a_hi = ob.world_aabb(extra=4.0)
                    if np.any(PwG.max(0) < a_lo) or np.any(PwG.min(0) > a_hi):
                        continue
                    if ob.arm == k and ob.lbl.startswith("arm_"):
                        continue          # own root segments: hinge neighbours by design (checked by rev6, not resolvable at this pitch)
                    # own mount segments (fixed segment 0/1 of this arm) are not neighbours of the swing joint, they are the root
                    hit = ob.contains_pts(PwG)
                    nh = int(hit.sum())
                    cl = ob.signed_clear(PwG[(PwG > a_lo - 1).all(1) & (PwG < a_hi + 1).all(1)]) if nh == 0 else None
                    rec = dict(tag=tag, seg=b, other=f"{G}:{ob.lbl}", hits=nh)
                    if nh:
                        sd = ob.signed_clear(PwG[hit])
                        rec["depth_mm"] = float(-sd.min()) if np.isfinite(sd.min()) else None
                        rec["hit_vol_mm3_est"] = nh * PITCH ** 3 * 2.0   # surface layer is 1 voxel thick: x2 is a rough volume proxy
                    elif cl is not None and len(cl):
                        rec["min_clear_mm"] = float(np.min(cl))
                    res.append(rec)
            # against other segments (all arms), not self
            for b2, objl2 in segs.items():
                if b2 == b:
                    continue
                grp2, k2, i2 = moving_set(b2)
                if k2 == k and abs(i2 - i) <= 1:
                    continue
                for o2 in objl2:
                    t2, R2 = o2.pose()
                    # bring points of o into frame of o2 (world coordinates incl. rotor angle of o2's group)
                    PwG = Pw @ rotz(rz[grp2])
                    a_lo, a_hi = o2.world_aabb(extra=4.0)
                    if np.any(PwG.max(0) < a_lo) or np.any(PwG.min(0) > a_hi):
                        continue
                    hit = o2.contains_pts(PwG)
                    nh = int(hit.sum())
                    rec = dict(tag=tag, seg=b, other=f"seg:{b2}", hits=nh)
                    if nh:
                        sd = o2.signed_clear(PwG[hit]); rec["depth_mm"] = float(-sd.min()) if np.isfinite(sd.min()) else None
                    else:
                        cl = o2.signed_clear(PwG[(PwG > a_lo - 1).all(1) & (PwG < a_hi + 1).all(1)])
                        if len(cl):
                            rec["min_clear_mm"] = float(np.min(cl))
                    res.append(rec)
    return res


def summarize(res, tag):
    hits = [r for r in res if r["hits"] > 0]
    clr = [r for r in res if r["hits"] == 0 and "min_clear_mm" in r and np.isfinite(r["min_clear_mm"])]
    clr.sort(key=lambda r: r["min_clear_mm"])
    print(f"[{tag}] pairs tested {len(res)}, with surface hits {len(hits)}; smallest clearances: " +
          "; ".join(f"{r['seg']}-{r['other']} {r['min_clear_mm']:.2f}" for r in clr[:4]))
    for r in sorted(hits, key=lambda r: -r["hits"])[:8]:
        print(f"      HIT {r['seg']} vs {r['other']}: {r['hits']} surface voxels, depth {r.get('depth_mm')}")
    return dict(tag=tag, n_pairs=len(res), hits=sorted(hits, key=lambda r: -r["hits"])[:20], clear=clr[:12])


if __name__ == "__main__":
    t0 = time.time()
    objs, segs = build_objs()
    print("objects", {k: len(v) for k, v in objs.items()}, "segments", len(segs), "build", round(time.time() - t0, 1), "s")
    summary = []
    which = sys.argv[1] if len(sys.argv) > 1 else "all"
    # 1 stowed
    pose_joints("propeller", 0, 0)
    summary.append(summarize(test_pose(objs, segs, "stowed"), "stowed"))
    # 2 propeller
    pose_joints("propeller", 1, 1)
    summary.append(summarize(test_pose(objs, segs, "propeller"), "propeller"))
    # 3 leg
    pose_joints("leg_end", 1, 1)
    summary.append(summarize(test_pose(objs, segs, "leg_end"), "leg_end"))
    # 4 mid-deploy and mid-swing, three orders
    for mode in ("propeller", "leg_end"):
        for f in (0.25, 0.5, 0.75):
            for nm, fs, fc in (("swing-only", f, 0.0), ("curl-first", f, 1.0), ("together", f, f)):
                tag = f"{mode}-{nm}-{f}"
                pose_joints(mode, fs, fc)
                summary.append(summarize(test_pose(objs, segs, tag, sub_stride=2), tag))
    json.dump(summary, open(os.path.join(OUT, os.environ.get("OUTJSON", "rev_geom_voxel.json")), "w"), indent=1, default=float)
    print("done", round(time.time() - t0, 1), "s")
