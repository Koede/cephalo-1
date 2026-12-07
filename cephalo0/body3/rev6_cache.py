"""Cache of the slow rev 6 body-side solids (swing pocket, body cutter) as STL in body3/cache.  Run once: python3 rev6_cache.py   (several minutes the first time)
Reads rev6_features (read only).  The solids are in the stowed arm frame, mm."""
import os, sys, time
import numpy as np
import manifold3d as mf, trimesh
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from body_params import *
import cephalo3_mockup as C
import rev6_features as RF
CACHE = os.path.join(HERE, "cache")

def _save(m, fn):
    me = m.to_mesh()
    trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts), process=False).export(os.path.join(CACHE, fn))

def _load(fn):
    t = trimesh.load(os.path.join(CACHE, fn))
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))

def get(kind, g):
    fn = f"{kind}_{g}.stl"
    if os.path.exists(os.path.join(CACHE, fn)): return _load(fn)
    os.makedirs(CACHE, exist_ok=True)
    t0 = time.time()
    m = RF.swing_pocket(g) if kind == "pocket" else RF.body_cutter(g, C.P)
    _save(m, fn); print(kind, g, "built in %.0f s" % (time.time() - t0), flush=True)
    return _load(fn)

if __name__ == "__main__":
    for kind in ("cutter", "pocket"):
        for g in "AB":
            m = get(kind, g); print(kind, g, "volume mm3 %.1f" % m.volume(), flush=True)
