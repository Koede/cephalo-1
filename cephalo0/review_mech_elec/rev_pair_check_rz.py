"""Exact manifold3d overlap of a B-rotor segment mesh (turned by rz deg about z) against a fixed-frame mesh, propeller pose.
usage: XML=... SCRATCH=... python3 rev_pair_check_rz.py <segment body> <other mesh label> <deg> [deg ...]"""
import sys, math, numpy as np, manifold3d as mf
src = open("/home/user/cephalo-1/cephalo0/review_mech_elec/rev_geom_voxel.py").read().split('if __name__ == "__main__":')[0]
g = {"__file__": "/home/user/cephalo-1/cephalo0/review_mech_elec/rev_geom_voxel.py", "__name__": "rgv"}
exec(compile(src, "rgv", "exec"), g)
m = g["m"]; rgv = type("X", (), g)
g["pose_joints"]("propeller", 1, 1)
def rotz(a):
    c, s = math.cos(a), math.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
def world_mesh(gi, rz=0.0):
    V, F = g["mesh_vf"](m.geom_dataid[gi]); t, R = g["geom_world"](gi)
    W = (V @ R.T + t) @ rotz(rz).T
    return W, F
def manifold(W, F):
    return mf.Manifold(mf.Mesh(vert_properties=W.astype(np.float32), tri_verts=F.astype(np.uint32)))
def find_geom(label, body=None):
    for gi in range(m.ngeom):
        if m.geom_type[gi] == 7 and g["glabel"](gi) == label and (body is None or g["name"](g["T"].mjOBJ_BODY, m.geom_bodyid[gi]) == body):
            return gi
if __name__ == "__main__":
    segbody, other = sys.argv[1], sys.argv[2]
    gs = g["SEGS"][segbody][0]; go = find_geom(other)
    Wo, Fo = world_mesh(go); mo = manifold(Wo, Fo)
    for deg in sys.argv[3:]:
        Ws, Fs = world_mesh(gs, math.radians(float(deg)))
        ms = manifold(Ws, Fs)
        inter = ms ^ mo
        bb = inter.bounding_box() if inter.volume() > 0 else None
        print(f"{segbody} @ {deg} deg vs {other}: overlap {inter.volume():.2f} mm3  (seg {ms.volume():.0f}, other {mo.volume():.0f})", None if bb is None else np.round(bb, 1).tolist())
