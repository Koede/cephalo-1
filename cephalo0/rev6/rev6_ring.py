"""Rev 6.1: the exact ring a rotor's blades sweep.

The rev 5 check (cephalo3_mockup.blade_envelope) revolves the CONVEX HULL of the blade's (r, z) outline.  For a flat blade that is exact.  The rev 6 blade root is trimmed
by the seam relief (a concave notch in the (r, z) outline), so the hull bridges the notch and reports a collision with the B root hinge ears that the blade never reaches
(rev 6 note: 1138 mm3).  This module builds the ring from the solid itself.

Method (exact up to the slice step): a rigid body that turns about z sweeps the image of its (x, y, z) -> (hypot(x, y), z) map.  In a horizontal slice at height z the body is
a set of polygons; every polygon is connected and does not contain the axis, so the radius takes every value between the smallest distance of its boundary to the axis and the
largest.  The ring is the union over z of the annuli [rmin, rmax] of those polygons.  A slice polygon gets an opening of 0.05 mm first: the booleans of the trimmed blade leave
zero-width spikes whose vertices would otherwise widen the ring (the same spikes also lie in the hull of the rev 5 check).
python3 rev6_ring.py   prints the ring volumes and the clearance of both rotors for the rev 6.1 CAD
"""
import numpy as np
import manifold3d as mf


def slice_intervals(solids, z0, z1, dz=0.25, open_mm=0.05):
    out = {}
    zs = np.arange(z0, z1 + dz, dz)
    for m in solids:
        for z in zs:
            cs = m.slice(float(z))
            if cs.is_empty(): continue
            if open_mm > 0: cs = cs.offset(-open_mm, mf.JoinType.Miter, 2.0, 8).offset(open_mm, mf.JoinType.Miter, 2.0, 8)
            for poly in cs.to_polygons():
                P = np.asarray(poly)
                if len(P) < 3: continue
                A = P; B = np.roll(P, -1, axis=0); d = B - A; L2 = (d * d).sum(1); L2[L2 == 0] = 1e-12
                t = np.clip(-(A * d).sum(1) / L2, 0, 1); c = A + t[:, None] * d
                out.setdefault(round(float(z), 4), []).append((float(np.hypot(c[:, 0], c[:, 1]).min()), float(np.hypot(P[:, 0], P[:, 1]).max())))
    return out


def ring_from_intervals(iv, dz, seg=192):
    rects = [mf.CrossSection([[(a, z - dz / 2), (b, z - dz / 2), (b, z + dz / 2), (a, z + dz / 2)]]) for z, lst in iv.items() for (a, b) in lst]
    cs = mf.CrossSection.batch_boolean(rects, mf.OpType.Add) if len(rects) > 1 else rects[0]
    return mf.Manifold.revolve(cs, seg)


def exact_ring(solids, dz=0.25, seg=192):
    """ring (solid of revolution about z) swept by the union of `solids` (unplaced, in the frame where the rotor axis is z)"""
    V = np.concatenate([np.asarray(m.to_mesh().vert_properties)[:, :3] for m in solids])
    iv = slice_intervals(solids, V[:, 2].min() + 1e-3, V[:, 2].max() - 1e-3, dz)
    return ring_from_intervals(iv, dz, seg)


def blade_solids(J0, C, Pa, with_hardware=True):
    """posed solids of the blade of an arm group in propeller mode (segments after the fixed ones, plus the hardware that rides on them)"""
    segs, hw, info, H = J0.build_group(Pa); M = J0.poses("propeller", Pa); nf = Pa["prop_n_fixed"]
    out = [segs[i].transform(M[i][:3]) for i in range(nf, Pa["n_seg"])]
    if with_hardware:
        out += [h["solid"].transform(M[h["owner"]][:3]) for h in hw if h["owner"] >= nf and h["solid"].num_vert() > 0]
    return out


if __name__ == "__main__":
    import os, sys, time
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import rev6_joints as J0, rev6_features  # noqa: F401
    C = J0.C; P = C.P; J0.install(); t0 = time.time()
    parts, eye = J0.body(P); prop = J0.assembly("propeller", P, (parts, eye))
    for g in range(2):
        Pa = C.arm_p(P, g); ring = exact_ring(blade_solids(J0, C, Pa)); hull = C.blade_envelope(Pa, 0.0)
        others = {n: m for n, m in prop.items() if (n.startswith("body_") and n != C.ROTOR_PART[g]) or n == "eye"}
        for k in range(P["n_arms"]):
            if C.group_of(P, k) != g:
                for n, m in prop.items():
                    if n.startswith(f"arm{k}_"): others[n] = m
        ov = max((ring ^ m).volume() for m in others.values()); ovh = max((hull ^ m).volume() for m in others.values())
        gap = min(ring.min_gap(m, 6.0) for m in others.values())
        print("rotor", "AB"[g], "ring %.0f mm3 (hull %.0f)" % (ring.volume(), hull.volume()), "overlap exact %.3f hull %.3f mm3" % (ov, ovh), "min gap %.2f mm" % gap, "(%.0f s)" % (time.time() - t0))
