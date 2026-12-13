"""Real tooth and thread geometry for the R2-lite tool hand (2026-12-11): involute spur gears (profile shift, stub teeth), a 1-start worm, a 2-start buttress-like screw and its nut.
The CAD (toolhand_r2_cad.py) uses the spin pair with real teeth everywhere; the worm / wheel and screw / nut are tip-cylinder envelopes in the collision sweeps (those parts move
helically, which a static sweep cannot represent) and real in the exported STLs and in toolhand_r2_gearcheck.py (mesh clearance through a full tooth period).
Units mm, degrees.  Conventions: gear teeth are built in the XY plane about the gear centre c; a tooth centre sits at angle `tooth_at` (degrees, global)."""
import math
import numpy as np
import manifold3d as mf
from shapely.geometry import Polygon
import toolhand_r2_lighten as LT

ALPHA = math.radians(20.0)


def inv(a):
    return math.tan(a) - a


def gear_poly(z, m, x=0.0, ha=1.0, c=0.25, tooth_at=0.0, thin=0.0, center=(0.0, 0.0), n_flank=9, n_root=3, alpha=ALPHA):
    """Shapely polygon of an external involute gear.  x = profile shift (module units), ha = addendum coefficient, c = bottom clearance coefficient,
    thin = tooth thinning on the pitch circle (mm, for backlash).  Root radius is below the base circle for small z: the flank continues as a radial line (no undercut modelled)."""
    rp = z * m / 2.0; rb = rp * math.cos(alpha); ra = rp + (ha + x) * m; rf = rp - (ha + c - x) * m
    s = m * (math.pi / 2.0 + 2.0 * x * math.tan(alpha)) - thin
    def half(r):                                          # half tooth angle at radius r (rad)
        r = max(r, rb)
        return s / (2.0 * rp) + inv(alpha) - inv(math.acos(min(1.0, rb / r)))
    r0 = max(rb, rf)
    rs = np.linspace(r0, ra, n_flank)
    pts = []
    for k in range(z):
        th = math.radians(tooth_at) + 2.0 * math.pi * k / z
        left = [(r, th - half(r)) for r in rs]
        right = [(r, th + half(r)) for r in rs[::-1]]
        seq = []
        if rf < r0:
            seq.append((rf, th - half(r0)))
        seq += left
        seq += [(ra, th - half(ra) + (2 * half(ra)) * t) for t in (0.33, 0.67)]
        seq += right
        if rf < r0:
            seq.append((rf, th + half(r0)))
        pts += seq
        th2 = th + 2.0 * math.pi / z                          # root arc to the next tooth
        a0, a1 = th + half(r0), th2 - half(r0)
        for t in np.linspace(0, 1, n_root + 2)[1:-1]:
            pts.append((rf, a0 + (a1 - a0) * t))
    xy = [(center[0] + r * math.cos(a), center[1] + r * math.sin(a)) for r, a in pts]
    return Polygon(xy).buffer(0)


def gear_prism(poly, z0, z1):
    return LT.to_manifold(poly, z0, z1)


def mesh_cd(z1, x1, z2, x2, m, alpha=ALPHA):
    """Operating centre distance of a profile-shifted pair at zero backlash."""
    aw = _inv_inv(2.0 * (x1 + x2) * math.tan(alpha) / (z1 + z2) + inv(alpha))
    return m * (z1 + z2) / 2.0 * math.cos(alpha) / math.cos(aw)


def _inv_inv(v):
    lo, hi = 0.0, math.pi / 2 - 1e-3
    for _ in range(80):
        mid = (lo + hi) / 2
        if inv(mid) < v:
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2


# ---- threads: radius as a function of the axial coordinate u (period = pitch) -> cross-section polygon, extruded with a twist of 360 deg per lead
def thread_profile(pitch, r_major, r_minor, crest, root_flat_min=0.0):
    flank = (pitch - crest - root_flat_min) / 2.0                       # axial run of each flank
    def R(u):
        u = (u + pitch / 2.0) % pitch - pitch / 2.0                     # -pitch/2 .. pitch/2, tooth centred on 0
        a = abs(u)
        if a <= crest / 2.0:
            return r_major
        if a <= crest / 2.0 + flank:
            return r_major - (r_major - r_minor) * (a - crest / 2.0) / flank
        return r_minor
    return R


def thread_section(R, lead, n=360, dr=0.0, phase_deg=0.0):
    """Cross-section (z = 0) of a helical thread of the given lead, polygon from R(u): u = z - lead * phi / 360."""
    pts = []
    for i in range(n):
        phi = 360.0 * i / n
        u = -lead * (phi - phase_deg) / 360.0
        r = R(u) + dr
        a = math.radians(phi)
        pts.append((r * math.cos(a), r * math.sin(a)))
    return pts


def helical(pts, z0, z1, lead, c=(0.0, 0.0), divisions=None):
    """Extrude a thread cross-section with a twist of 360 deg per `lead` (right-hand helix: the section turns +phi as z grows); axis z through c."""
    h = z1 - z0
    nd = divisions if divisions else max(4, int(abs(h / lead) * 12))
    cs = mf.CrossSection([pts])
    m = mf.Manifold.extrude(cs, h, nd, 360.0 * h / lead)
    return m.translate([c[0], c[1], z0])


def screw_R(pitch=1.0, r_major=2.5, depth=0.5, crest=0.3):
    return thread_profile(pitch, r_major, r_major - depth, crest)


def worm_R(m=1.0, rp=4.0, ha=1.0, c=0.25, alpha=ALPHA, thin=0.05):
    """1-start axial-module worm: tooth (rack) thickness at the pitch radius p/2 - thin, flanks at the pressure angle."""
    p = math.pi * m; ra = rp + ha * m; rf = rp - (ha + c) * m; s = p / 2.0 - thin
    t = math.tan(alpha)
    def R(u):
        u = (u + p / 2.0) % p - p / 2.0; a = abs(u)
        if a <= s / 2.0 - (ra - rp) * t:
            return ra
        if a >= s / 2.0 + (rp - rf) * t:
            return rf
        return rp + (s / 2.0 - a) / t
    return R, p
