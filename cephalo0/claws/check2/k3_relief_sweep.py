"""Skeptic check2 k3: is the 41-pose relief a real envelope?  Rebuild relief (dome slot, own-claw groove, neighbour windows) from 41 poses and from 401 poses and test fine-grained poses; also relief with 0.5 mm clearance.
Imports the k2 builders (own code)."""
import os, sys, math, json, time
sys.dont_write_bytecode = True
os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/check2")
import numpy as np, manifold3d as mf
src = open("/home/user/cephalo-1/cephalo0/claws/check2/k2_cad_rebuild.py").read().split("W45 = lambda")[0]
exec(src)
W45 = lambda m, k=0: rotz(m, 45 + 90 * k)
claw0, dome0 = build(96)
pocket = servo(P0, (-1, 0), *LYc["body"], 1.0)
dome = dome0
for k in range(4): dome = dome - W45(pocket, k)
def relief(ts, mg=0.0):
    rd, ro, rn = [], [], []
    for t in ts:
        E, A, T = pose(t); pr = parts(E, A, mg)
        mov = mf.Manifold.batch_boolean([W45(m, 0) for n, (m, g) in pr.items() if g != "dome"], mf.OpType.Add)
        allp = mf.Manifold.batch_boolean([W45(m, 0) for n, (m, g) in pr.items()], mf.OpType.Add)
        x = mov ^ dome
        if not x.is_empty(): rd.append(x)
        for k in range(4):
            c = rotz(claw0.translate([T[0] * math.cos(math.radians(45)), T[0] * math.sin(math.radians(45)), T[1]]), 90 * k); y = allp ^ c
            if y.is_empty(): continue
            back = rotz(y.translate([-T[0] * math.cos(math.radians(45 + 90 * k)), -T[0] * math.sin(math.radians(45 + 90 * k)), -T[1]]), -90 * k)
            (ro if k == 0 else rn).append(back)
    U = lambda l: mf.Manifold.batch_boolean(l, mf.OpType.Add) if l else None
    return U(rd), U(ro), U(rn)
v = lambda m: 0.0 if m is None else float(m.volume())
out = {}
for lab, ts, mg in (("41poses", np.linspace(0, 1, 41), 0.0), ("401poses", np.linspace(0, 1, 401), 0.0), ("41poses_0p5mm_clearance", np.linspace(0, 1, 41), 0.5)):
    t0 = time.time(); RD, RO, RN = relief(ts, mg)
    skin = RD - mf.Manifold.sphere(R - WALL, 96) if RD is not None else None
    bb = lambda m: None if m is None else [round(float(x), 2) for x in (rotz(m, -45).bounding_box())]
    out[lab] = dict(dome_relief_mm3=v(RD), own_groove_mm3=v(RO), neigh_window_mm3=v(RN), skin_notch_mm3=v(skin), dome_relief_bbox_leg=bb(RD), skin_bbox_leg=bb(skin), secs=round(time.time() - t0, 1))
    print(lab, out[lab], flush=True)
    if lab == "41poses": R41 = (RD, RO, RN)
    if lab == "401poses": R401 = (RD, RO, RN)
# does the 41-pose relief leave residual collisions at odd poses (rel. to the 401-pose envelope)?
resid = {}
for t in (0.0125, 0.0375, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 0.95, 0.985):
    E, A, T = pose(t); pr = parts(E, A)
    mov = mf.Manifold.batch_boolean([W45(m, 0) for n, (m, g) in pr.items() if g != "dome"], mf.OpType.Add); allp = mf.Manifold.batch_boolean([W45(m, 0) for n, (m, g) in pr.items()], mf.OpType.Add)
    d_cut = dome - R41[0]; c0 = claw0 - R41[1]
    cl = rotz(c0.translate([T[0] * math.cos(math.radians(45)), T[0] * math.sin(math.radians(45)), T[1]]), 0)
    resid[t] = dict(dome=v(mov ^ d_cut), own=v(allp ^ cl))
out["residual_after_41pose_relief_at_other_poses"] = resid
print(resid)
# effect of the relief cuts on the claw wall: how much of the 2 mm meridian wall is removed (by volume) and over what height
RO = R41[1]; wall_vol = v(claw0)
out["claw_volume_mm3"] = wall_vol
json.dump(out, open("/home/user/cephalo-1/cephalo0/claws/check2/k3_results.json", "w"), indent=1)
