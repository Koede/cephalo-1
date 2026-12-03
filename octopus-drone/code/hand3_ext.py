"""hand3 rev D extensor springs (2026-11-14): the finger's return springs, drawn and sized (they were only a note before).
Each knuckle gets a bought silicone O-ring stretched over two mushroom pegs on the back (non-grip) face, one on each side of
the knuckle.  The band runs below the pin axis, so folding the finger stretches it and it pulls the finger straight.
Targets (from the rev D grasp model, hand3_mj.py): K1, K2 about 0.004 N m/rad, light preload; K3 0.02 N m preload and
0.01 N m/rad, so the middle joint closes first on the shared middle + tip cord and the tip wraps last.
python3 hand3_ext.py -> band sizing, fold-sweep collision check (hand3_ext.json)."""
import json
import numpy as np
import hand3_design as H
import hand3_finger as F
from hand3_finger import cyl, box, rot, T, app, about

KN = H.KN
E_TPU = 30.0                        # MPa, TPU 95A as printed: too stiff for these small springs (strands would be 0.2-0.3 mm)
E_SIL = 2.0                         # MPa, silicone 50-60A O-ring (est.: 1.5-3 MPa; tune with the ring sizes either side)
ORING = [(13.0, 1.0), (12.0, 1.0), (8.0, 1.5)]   # ID x cross-section, mm, for K1, K2, K3 (metric sizes)
PEG = dict(d=4.0, head=5.0, neck=1.6, head_t=0.6, embed=0.6)   # Ø4 neck: the two strands of the loop run at |y| ~2.3, over the lug barrels
POS = [(-9.0, 8.0), (-9.0, 8.0), (-9.0, 8.0)]     # peg x from each knuckle (proximal, distal), mm
TARGET = [dict(tau0=0.003, k=0.004), dict(tau0=0.003, k=0.004), dict(tau0=0.020, k=0.010)]   # N m, N m/rad


def zlow(x):
    P = F.foil(x); m = np.abs(P[:, 0]) < 1.5
    return float(P[m, 1].min())


def peg_base(j, side):
    """z of the back surface under a peg (phalanx frame).  K1 proximal peg sits on the root grip's fork."""
    x = KN[j] + POS[j][0 if side == "p" else 1]
    if j == 0 and side == "p": return x, -2.4          # root grip flat (pitched 16 deg; centre line)
    return x, zlow(x)


def peg(j, side):
    x, z0 = peg_base(j, side)
    m = cyl(PEG["d"] / 2, z0 - PEG["neck"], z0 + PEG["embed"], c=(x, 0, 0), n=24)
    m += cyl(PEG["head"] / 2, z0 - PEG["neck"] - PEG["head_t"], z0 - PEG["neck"], c=(x, 0, 0), n=24)
    return m


def _arc(c, r, t0, t1, n=181):
    t = np.radians(np.linspace(t0, t1, n)); return np.c_[c[0] + r * np.cos(t), c[1] + r * np.sin(t)]


def strand_path(j, fold_deg, s=0.6):
    """2-D (x, z) path of one strand at |y| ~2.3 (the lug zone): it lies on the convex outline, on the back (-z) side,
    of: the proximal peg neck, the proximal part's back (blade surface + stop bosses), the distal lug barrels + stop
    teeth (folded with the distal part), the distal part's back, the distal peg neck.  Angles t from +x towards +z."""
    xk = KN[j]; B = H.BARREL[j]; th = fold_deg; rs = s / 2
    xp, zp = peg_base(j, "p"); xd, zd = peg_base(j, "d")
    rp = PEG["d"] / 2 + rs
    P = [_arc((xp, zp - PEG["neck"] / 2), rp, 0, 360)]                               # proximal peg neck
    if j > 0: P.append(np.c_[np.linspace(xp, xk - B / 2 - 0.3, 8), [zlow(x) - rs for x in np.linspace(xp, xk - B / 2 - 0.3, 8)]])
    P.append(_arc((xk, 0), B / 2 + H.STOP_TOOTH + 0.6 + rs, 188, 233))              # proximal stop bosses (fixed)
    D = [_arc((0, 0), B / 2 + rs, 0, 360), _arc((0, 0), B / 2 + H.STOP_TOOTH + rs, 235, 270)]   # distal barrel + teeth, about the axis
    Dd = np.c_[np.linspace(xk + B / 2, xd, 8) - xk, [zlow(x) - rs for x in np.linspace(xk + B / 2, xd, 8)]]
    Dpeg = _arc((xd - xk, zd - PEG["neck"] / 2), rp, 0, 360)
    c, sn = np.cos(np.radians(th)), np.sin(np.radians(th)); R = np.array([[c, -sn], [sn, c]])      # fold: +x towards +z
    for q in D + [Dd, Dpeg]: P.append((R @ q.T).T + [xk, 0])
    pts = np.vstack(P)
    from scipy.spatial import ConvexHull
    h = ConvexHull(pts); v = list(h.vertices)                                          # counter-clockwise in (x, z)
    pc = np.array([xp, zp - PEG["neck"] / 2]); dc = (R @ np.array([xd - xk, zd - PEG["neck"] / 2])) + [xk, 0]
    onp = lambda i: abs(np.linalg.norm(pts[i] - pc) - rp) < 1e-6
    ond = lambda i: abs(np.linalg.norm(pts[i] - dc) - rp) < 1e-6
    k = next(n for n, i in enumerate(v) if onp(i))
    while onp(v[(k + 1) % len(v)]): k = (k + 1) % len(v)                   # last hull point on the proximal peg (tangent point)
    path = [pts[v[k]]]
    while not ond(v[k]):
        k = (k + 1) % len(v); path.append(pts[v[k]])
    path = np.array(path)
    path_len = float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1))) + 2 * np.pi * rp / 2   # + half a turn round each peg
    return path, path_len


def band_line(j, fold_deg):
    """Strand length (mm) and effective moment arm dL/dtheta (mm/rad) at this fold."""
    _, L = strand_path(j, fold_deg); _, L2 = strand_path(j, fold_deg + 2.0)
    return None, None, L, (L2 - L) / np.radians(2.0)


def size_band(j):
    """Loop band (two strands of square section s, in parallel) on the two pegs.  The torque is tau = F dL/dtheta, with L the
    strand path over the knuckle's back outline; F is set by the pre-stretch so that tau(0) and dtau/dtheta hit the target."""
    L0 = band_line(j, 0.0)[2]; h = band_line(j, 0.0)[3] * 1e-3            # m per rad at the straight finger = moment arm
    t = TARGET[j]
    k_lin = t["k"] / (h * h)                                               # N/m of the loop (both strands)
    F0 = t["tau0"] / h
    s0 = F0 / k_lin * 1e3                                                  # mm of pre-stretch
    Lfree = L0 - s0
    A_s = k_lin * 1e-3 * Lfree / (2 * E_TPU)                               # mm^2 per strand
    s = float(np.sqrt(A_s))
    def tau(f):
        _, _, L, arm = band_line(j, f); return 2 * E_TPU * s * s * (L - Lfree) / Lfree * arm * 1e-3
    Lmax = band_line(j, H.FOLD_MAX[j])[2]
    return dict(knuckle=f"K{j + 1}", arm_mm=round(h * 1e3, 2), arm_max_mm=round(band_line(j, H.FOLD_MAX[j])[3], 2), path_mm=round(L0, 2),
                free_len_mm=round(Lfree, 2), pre_stretch_mm=round(s0, 2), strand_mm=round(s, 2), F0_N=round(F0, 2), k_N_per_mm=round(k_lin * 1e-3, 3),
                strain_pre=round(s0 / Lfree, 2), strain_max=round((Lmax - Lfree) / Lfree, 2),
                tau_Nm_at_0_30_60_max=[round(tau(f), 4) for f in (0, 30, 60, H.FOLD_MAX[j])])


def oring(j, ring=None):
    """Torque curve of the chosen O-ring: loop centreline length pi (ID + cs) = 2 x Lfree (half-loop units of strand_path)."""
    ID, cs = ring or ORING[j]
    Lf = np.pi * (ID + cs) / 2; EA2 = 2 * E_SIL * np.pi * cs * cs / 4          # both strands
    def tau(f):
        _, _, L, arm = band_line(j, f); return max(L - Lf, 0) / Lf * EA2 * arm * 1e-3, (L - Lf) / Lf
    t = {f: tau(f) for f in (0, 30, 60, H.FOLD_MAX[j])}
    m_g = 1.15 * np.pi * (ID + cs) * np.pi * cs * cs / 4 / 1000
    rr = (KN[j] + 8.0) * 1e-3; w = 2 * np.pi * H.RPM_MAX / 60
    return dict(knuckle=f"K{j + 1}", ring=f"{ID:g} x {cs:g} silicone", tau0_Nm=round(t[0][0], 4), tau_max_Nm=round(t[H.FOLD_MAX[j]][0], 4),
                stiffness_Nm_per_rad=round((t[60][0] - t[0][0]) / np.radians(60), 4), strain_pre=round(t[0][1], 2), strain_max=round(t[H.FOLD_MAX[j]][1], 2),
                ring_g=round(m_g, 3), spin_pull_N=round(m_g * 1e-3 * w * w * rr, 1))


def check():
    """Band sizes; pegs (on their own part) must not hit the other part anywhere in the fold."""
    out = []
    parts = {-1: app(F.root_grip(), T(rot("x", -H.PITCH))), 0: F.phalanx(0), 1: F.phalanx(1), 2: F.phalanx(2)}
    for j in range(3):
        sz = size_band(j); w = 0.0
        for fd in np.linspace(0, H.FOLD_MAX[j], 10):
            A = about("y", -fd, [KN[j], 0, 0])
            w = max(w, (app(peg(j, "d"), A) ^ parts[j - 1]).volume(), (peg(j, "p") ^ app(parts[j], A)).volume(),
                    (app(peg(j, "d"), A) ^ peg(j, "p")).volume())
        out.append(dict(target=TARGET[j], ideal=sz, oring=oring(j), peg_overlap_mm3=round(w, 3)))
    return out


def _rotvec(k, deg):
    a = np.radians(deg); K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


if __name__ == "__main__":
    rep = check()
    for r in rep: print(r["oring"], "| pegs", r["peg_overlap_mm3"], "| target", r["target"])
    json.dump(rep, open("hand3_ext.json", "w"), indent=1)
