"""Is the ball a ball?  Radius statistics of the stowed robot from the MJCF meshes (FK, joints at zero), vertex-exact (no voxels).
Also the radius of all group-1 body meshes, and the arm vertices separately, with the location of the largest radius.
Run: python3 rev_ball_radius.py [xml]"""
import sys, math, json, numpy as np, mujoco, os
xml = sys.argv[1] if len(sys.argv) > 1 else "/home/user/cephalo-1/cephalo0/rev6/phys6/mjcf/cephalo0_phys.xml"
m = mujoco.MjModel.from_xml_path(xml); d = mujoco.MjData(m)
d.qpos[:] = m.qpos0; mujoco.mj_kinematics(m, d)
M = 1000.0
# sphere centre: the free joint puts the robot at z = 0.15 in the file; use the F body position
bF = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "F")
c0 = d.xpos[bF] * M
print("F body position (mm)", np.round(c0, 3))
res = {}
for g in range(m.ngeom):
    if m.geom_type[g] != 7: continue
    bn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g])
    mid = m.geom_dataid[g]; nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, mid)
    if m.geom_group[g] not in (0, 1): continue
    if nm.startswith("ring") or nm.startswith("notch") or nm.startswith("hole"): continue
    V = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]].astype(float) * M
    W = V @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g] * M - c0
    r = np.linalg.norm(W, axis=1)
    i = int(np.argmax(r))
    res[f"{bn}:{nm}"] = (float(r.max()), np.round(W[i], 1).tolist())
top = sorted(res.items(), key=lambda kv: -kv[1][0])[:14]
for k, (r, p) in top: print(f"{r:8.3f}  {k:40s} at {p}")
arm = {k: v for k, v in res.items() if k.split(":")[1].startswith("arm_")}
print("arm segments: max radius %.3f mm, mean of per-mesh max %.3f" % (max(v[0] for v in arm.values()), np.mean([v[0] for v in arm.values()])))
print("segments over 150.00:", [(k, round(v[0], 3)) for k, v in arm.items() if v[0] > 150.0])
shell = {k: v for k, v in res.items() if "shell" in k}
print("shells:", {k: round(v[0], 3) for k, v in shell.items()})
