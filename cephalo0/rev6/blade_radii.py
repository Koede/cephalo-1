import sys, json, numpy as np
which = sys.argv[1]
if which == "rev4":
    sys.path.insert(0, "/home/user/cephalo-1/cephalo0"); sys.path.insert(0, "/home/user/cephalo-1/cephalo3")
    import cephalo0_joints as J0
else:
    sys.path.insert(0, "/home/user/cephalo-1/cephalo3"); sys.path.insert(0, "/home/user/cephalo-1/cephalo0/rev5")
    import rev6_joints as J0, rev6_features
C = J0.C; J0.install()
P = C.P
out = {}
for gi in range(2):
    Pa = C.arm_p(P, gi); segs, hw, info, H = J0.build_group(Pa)
    M = J0.poses("propeller", Pa); npf = Pa["prop_n_fixed"]
    rr = []; zz = []
    for i, s in enumerate(segs):
        if i < npf: continue
        V = C.verts(s.transform(M[i][:3])); rho = V[:, 0]; z = V[:, 2]     # arm in x-z plane: rho is x
        rr.append((rho.min(), rho.max())); zz.append((z.min(), z.max()))
    # first blade segment after the fixed ones: inner radius of the blade proper (all segments past the exit hinge)
    out["AB"[gi]] = dict(blade_r_min=float(min(a for a, b in rr)), blade_r_max=float(max(b for a, b in rr)), z_min=float(min(a for a, b in zz)), z_max=float(max(b for a, b in zz)),
                         n_fixed=npf, exit_hinge_xz=[float(v) for v in J0.pin_points(Pa)[npf if which == "rev4" and gi == 0 else (2 if gi == 0 else 1)]])
    # blade tip radius from the mast axis (the arm x coordinate is the radius from the mast)
print(which, json.dumps(out))
