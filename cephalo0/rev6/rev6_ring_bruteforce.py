"""Rev 6.1: independent check of the exact swept ring (rev6_ring.py).  Turn one rotor's blade about the rotor axis in 1.5 deg steps through 360 deg and intersect the solid blade
(segments after the fixed ones, as assembled) with every part of the other rotor and the fixed body.  No ring, no hull, no slices.  The overlap volume is taken at every step; the
smallest gap (manifold min_gap, search length 8 mm) at every step too.  A real collision of the two rotors in any relative pose shows as a volume above 0.01 mm3.
python3 rev6_ring_bruteforce.py   (about 3 min).  Writes rev6_ring_bruteforce_out.txt and rev6_ring_bruteforce.json"""
import os, sys, time, json
import numpy as np
import manifold3d as mf
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import rev6_joints as J0, rev6_features  # noqa: F401
C = J0.C; P = C.P; J0.install()
t0 = time.time(); STEP = 1.5
parts, eye = J0.body(P); prop = J0.assembly("propeller", P, (parts, eye))
out = {}; lines = []
for g in range(2):
    Pa = C.arm_p(P, g); arms = [k for k in range(P["n_arms"]) if C.group_of(P, k) == g]; oth = [k for k in range(P["n_arms"]) if C.group_of(P, k) != g]
    nf = Pa["prop_n_fixed"]
    blade = {k: mf.Manifold.batch_boolean([m for n, m in prop.items() if n.startswith(f"arm{k}_seg") and int(n[-2:]) >= nf], mf.OpType.Add) for k in arms[:1]}
    bl = blade[arms[0]]
    targets = {}
    for k in oth:
        targets[f"arm{k}_all"] = mf.Manifold.batch_boolean([m for n, m in prop.items() if n.startswith(f"arm{k}_")], mf.OpType.Add)
    for n, m in prop.items():
        if n.startswith("body_") and n != C.ROTOR_PART[g]: targets[n] = m
    targets["eye"] = prop["eye"]
    worst = {k: 0.0 for k in targets}; gap = {k: 9e9 for k in targets}; at = {k: None for k in targets}
    for psi in np.arange(0.0, 360.0, STEP):
        b = bl.rotate([0, 0, float(psi)])
        for k, t in targets.items():
            v = (b ^ t).volume(); worst[k] = max(worst[k], v)
            gp = b.min_gap(t, 8.0)
            if gp < gap[k]: gap[k] = gp; at[k] = float(psi)
    lines.append(f"rotor {'AB'[g]} blade (segments {nf}..{Pa['n_seg'] - 1} of arm {arms[0]}) turned through 360 deg in {STEP} deg steps against the other rotor and the fixed body:")
    for k in targets: lines.append(f"  {k:12s} worst overlap {worst[k]:.4f} mm3   smallest gap {gap[k]:.2f} mm (at {at[k]} deg)")
    out["AB"[g]] = dict(worst_overlap_mm3=worst, gap_mm=gap, gap_at_deg=at)
lines.append("%.0f s" % (time.time() - t0))
print("\n".join(lines)); open(os.path.join(HERE, "rev6_ring_bruteforce_out.txt"), "w").write("\n".join(lines) + "\n")
json.dump(out, open(os.path.join(HERE, "rev6_ring_bruteforce.json"), "w"), indent=1)
