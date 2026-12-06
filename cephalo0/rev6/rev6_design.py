"""Derive the rev 6 hinge parameters from the incidence target, write rev6_config.json.
  cant_A, cant_B   cant of the exit hinge axis (deg) that gives the target blade incidence at the propeller stop (kinematics of the stowed frame, no solid)
  leg_A            swing of the A exit hinge in leg mode that puts the A feet at the height of the B feet (bisection on the posed solids)
python3 rev6_design.py [incidence_deg]   (default 16.0)
"""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
os.environ["REV6_CANT"] = "0,0"
import numpy as np
import rev6_joints as J
C = J.C
J.install()


def cant_for(g, target):
    Pa = C.arm_p(C.P, "AB".index(g)); sgn = 1.0 if g == "A" else -1.0
    lo, hi = 0.0, 40.0
    for _ in range(50):
        mid = 0.5 * (lo + hi); th, p, az = J.solve_prop_swing(Pa, sgn * mid)
        if abs(p) < target: lo = mid
        else: hi = mid
    return sgn * 0.5 * (lo + hi)


def lowest(mode, g):
    Pa = C.arm_p(C.P, "AB".index(g)); segs = J.build_group(Pa)[0]; Ms = J.poses(mode, Pa)
    return np.concatenate([C.verts(s.transform(Ms[i][:3])) for i, s in enumerate(segs)])[:, 2].min()


if __name__ == "__main__":
    target = float(sys.argv[1]) if len(sys.argv) > 1 else 16.0
    sref = [round(x, 3) for x in C.seam_phis(C.P)]           # seams of the rev 5 body (cant 0: REV6_CANT=0,0 above)
    J.SEAM_REF = None
    cA, cB = cant_for("A", target), cant_for("B", target)
    J.configure(cA, cB)
    zB = lowest("leg", "B"); lo, hi = -140.0, -134.0
    for _ in range(16):
        mid = 0.5 * (lo + hi); J.EXIT_ANGLE["A"]["leg"] = mid
        if lowest("leg", "A") < zB: lo = mid
        else: hi = mid
    cfg = dict(seam_ref=sref, incidence_target_deg=target, cant_A=round(cA, 3), cant_B=round(cB, 3), leg_A=round(mid, 3),
               prop_swing_A=round(J.EXIT_ANGLE["A"]["propeller"], 3), prop_swing_B=round(J.EXIT_ANGLE["B"]["propeller"], 3))
    json.dump(cfg, open(os.path.join(HERE, "rev6_config.json"), "w"), indent=1)
    print(cfg)
