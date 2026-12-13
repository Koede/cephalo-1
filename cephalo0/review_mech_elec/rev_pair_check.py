"""Exact volume overlap of one pair of MJCF meshes in a given pose via manifold3d (cross-check of a voxel hit).
usage: rev_pair_check.py <pose> <segment body> <other geom mesh name>"""
import sys, math, json, numpy as np, mujoco, manifold3d as mf
sys.argv += [] 
import importlib.util
spec = importlib.util.spec_from_file_location("rgv", "/home/user/cephalo-1/cephalo0/review_mech_elec/rev_geom_voxel.py")
rgv = importlib.util.module_from_spec(spec)
sys.modules["rgv"] = rgv
src = open(rgv.__spec__.origin).read().split('if __name__ == "__main__":')[0]
exec(compile(src, "rgv", "exec"), rgv.__dict__)
m, d = rgv.m, rgv.d
def world_mesh(g):
    V, F = rgv.mesh_vf(m.geom_dataid[g])
    t, R = rgv.geom_world(g)
    return V @ R.T + t, F
def manifold(g):
    V, F = world_mesh(g)
    mesh = mf.Mesh(vert_properties=V.astype(np.float32), tri_verts=F.astype(np.uint32))
    return mf.Manifold(mesh)
def find_geom(label, body=None):
    for g in range(m.ngeom):
        if m.geom_type[g] == 7 and rgv.glabel(g) == label and (body is None or rgv.name(rgv.T.mjOBJ_BODY, m.geom_bodyid[g]) == body):
            return g
if __name__ == "__main__":
    pose, segbody, other = sys.argv[1], sys.argv[2], sys.argv[3]
    fS, fC = (float(sys.argv[4]), float(sys.argv[5])) if len(sys.argv) > 5 else (1.0, 1.0)
    rgv.pose_joints(pose, fS, fC)
    gs = rgv.SEGS[segbody][0]
    go = find_geom(other)
    a, b = manifold(gs), manifold(go)
    inter = a ^ b
    print(pose, segbody, other, "overlap mm3 (manifold, MJCF meshes):", round(inter.volume(), 3), "vol seg", round(a.volume(), 1), "vol other", round(b.volume(), 1))
    bb = inter.bounding_box()
    print("overlap bbox", np.round(bb, 1))
