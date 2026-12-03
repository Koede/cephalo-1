"""Frontal area of the knuckle hardware of the hand3 finger, measured on the finger solids of a design folder the same way
as check 9 of the project's hand3_cad_checks.py: projection along the chord (the flow direction) of the straight finger chain
(root grip turned back into the blade frame, phalanges 1-3, pads 1-3) inside a +-12 mm slab at each knuckle, minus the
projection of the clean lofted airfoil in the same slab.   python3 knuckle_area.py <design_folder>"""
import sys, os, importlib
import numpy as np


def load(folder):
    """Import hand3_design and hand3_finger from a design folder (fresh, so two folders can be compared in one process)."""
    folder = os.path.abspath(folder)
    for n in ("hand3_design", "hand3_finger"): sys.modules.pop(n, None)
    sys.path.insert(0, folder)
    try:
        H = importlib.import_module("hand3_design"); F = importlib.import_module("hand3_finger")
    finally:
        sys.path.remove(folder)
    return H, F


def frontal_areas(H, F, half_slab=12.0, extra=()):
    """[K1, K2, K3] frontal area beyond the clean airfoil, mm^2.  extra: more (radius, half-width) slabs, e.g. the root."""
    import manifold3d as mf
    M_ = mf.Manifold
    clean = F.loft(np.linspace(H.KN[0] - 12, H.R_TIP, 12), F.foil)
    view = F.T(F.rot("x", 90.0))                              # chain y -> z, then project along z
    chain = M_.compose([F.app(F.root_grip(), F.T(F.rot("x", -H.PITCH)))] + [F.phalanx(j) for j in range(3)] + [F.pad(j) for j in range(3)])
    fa = []
    for r, hw in [(k, half_slab) for k in H.KN] + list(extra):
        slab = F.box([r - hw, -30, -30], [r + hw, 30, 30])
        a_all = F.app((chain + clean) ^ slab, view).project().area(); a_clean = F.app(clean ^ slab, view).project().area()
        fa.append(round(float(a_all - a_clean), 1))
    return fa


if __name__ == "__main__":
    H, F = load(sys.argv[1] if len(sys.argv) > 1 else ".")
    print("LEVER", H.LEVER, "KN", H.KN, "PITCH", H.PITCH)
    print("knuckle frontal area beyond the airfoil (mm2):", frontal_areas(H, F))
