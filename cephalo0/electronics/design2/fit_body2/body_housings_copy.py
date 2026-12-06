"""Cephalo-0 body2: the lock bolt guide housings, the barrel-cam sleeves and levers, the B cross torque tube, and the wall doublers that rev 5 left undone.
All geometry is built in the arm frame (x outward, y across, z up, mm) for arm 0 of the group and then turned to each arm of the group (arm k at 90 k deg).
Bolts and their bores come from rev5 (rev5_features: BOLT_STROKE, BOLT_TIP_Y, BOLT_LEN, lock xz positions).  Everything else here is [assumed] design; the numbers
are checked in body_calcs.py (section 7: housing load path) and body_checks.py (fit, sweeps).

Concept (one line per part):
  bush        hardened steel sleeve OD 8, bore 4.1, from 0.3 mm outside the arm jaw face (y 40.3) to y 46.0; it carries the bolt shear.
  housing     6061 cylinder OD 12 from the wall doubler to y 62 (bore 4.1; the bolt tail runs in it when retracted); sits on the doubler.
  doubler     3 mm 6061 plate on the outside of the slot side wall (y 42.7 to 45.0 = 2.3 mm: it fills the pocket edge strip that the arm parts leave free), sector r 124 to 148.4,
              +-9 deg about the bolt: it spreads the bolt force into the wall and the skin.
  sleeve      barrel cam sleeve OD 16 / ID 12.2, y 50 to 60, turns on the housing; a helical groove (not drawn) moves a cross pin of the bolt.  8 to 9 mm stroke.
  lever       sleeve lever, 3 x 3 mm bar, 14 mm, at y 54 to 57, and the link rod OD 2 to the drive lever.
  A drive     SCS0009 shaft extension OD 3 from the servo face (y 42.65) to y 56, horn lever 14 mm, link to the sleeve lever.
  B drive     parallelogram link from the servo horn to a cross torque tube OD 5 along y at (118, -18) from y -54 to +54 (free path, found by search in the arm-frame
              pocket: no pocket part within 0.3 mm3); a lever at each end drives the sleeves of L0, L1 (+y) and L0n (-y).
"""
import math
import numpy as np
import manifold3d as mf

import rev5_features as RF

R_IN = 148.3
TORQUE_TUBE = (118.0, -18.0)             # B cross torque tube axis (x, z) in the arm frame [assumed; free path found by tube_search.py against the pocket parts AND the swept coupler and crank: 1.6 mm of silhouette gap]
# polar-angle limits of a doubler (deg): its rotor's shell between the seam rims.  Seams 63.8 / 86.6, seam gap 0.25 deg each side, rim 3 mm (1.16 deg), 0.2 deg margin.  [calc]
_S0, _S1, _G = 63.8, 86.6, 0.25
PHI_LIM = {"A": (0.0, _S0 - _G - 1.16 - 0.2), "B": (_S0 + _G + 1.16 + 0.2, _S1 - _G - 1.16 - 0.2)}

def _cyl_y(xz, r, y0, y1, n=40):
    """cylinder along +y from y0 to y1 at (x, z)"""
    h = y1 - y0
    m = mf.Manifold.cylinder(h, r, r, n).rotate([-90, 0, 0])          # axis +z -> +y
    return m.translate([xz[0], y0, xz[1]])

def _tube_y(xz, ro, ri, y0, y1, n=40):
    return _cyl_y(xz, ro, y0, y1, n) - _cyl_y(xz, ri, y0 - 1, y1 + 1, n)

def _bar_xz(p0, p1, w, y0, y1):
    """flat bar in an xz plane from p0 to p1 (x, z), width w in that plane, thickness y0..y1"""
    p0, p1 = np.array(p0, float), np.array(p1, float)
    d = p1 - p0; L = float(np.linalg.norm(d)); a = math.degrees(math.atan2(d[1], d[0]))
    b = mf.Manifold.cube([L, y1 - y0, w]).translate([0, y0, -w / 2])    # long along x, thick along y, w along z
    return b.rotate([0, -a, 0]).translate([p0[0], 0, p0[1]])            # rotation about y by -a turns +x toward +z for a > 0

def _sector_plate(xz_c, r0, r1, half_deg, y0, y1, sphere_r=R_IN, phi_lim=(0.0, 180.0)):
    """annular sector in the meridian plane, centred on the polar angle of xz_c, radius r0 to r1, +-half_deg, thickness y0..y1; clipped inside the sphere"""
    phi = math.degrees(math.atan2(xz_c[0], -xz_c[1]))             # polar angle from the bottom pole
    lo, hi = max(phi - half_deg, phi_lim[0]), min(phi + half_deg, phi_lim[1])
    pts = []
    for p in np.linspace(lo, hi, 13):
        a = math.radians(p); pts.append((r1 * math.sin(a), r1 * math.cos(a)))          # (x, -z): polygon coordinates for the rotate([-90..]) trick
    for p in np.linspace(hi, lo, 13):
        a = math.radians(p); pts.append((r0 * math.sin(a), r0 * math.cos(a)))
    cs = mf.CrossSection([[tuple(map(float, q)) for q in pts]])
    if cs.area() <= 0: cs = mf.CrossSection([[tuple(map(float, q)) for q in pts[::-1]]])
    m = cs.extrude(y1 - y0).rotate([-90, 0, 0]).translate([0, y0, 0])
    return m ^ mf.Manifold.sphere(sphere_r, 96)

def housing_parts(g):
    """Solids (arm frame) for group g.  Returns a list of dict(name, mat, solid, mass_g=None, prov, note, shellwall) for ONE arm of the group."""
    F = RF.features(g); locks = F["info"]["locks"]
    out = []
    servo_xz = {"A": (86.56302207244451, -72.63499989457895), "B": (101.72735047631578, -21.622815845046983)}[g]
    sleeves = []                                                       # (name, xz, side, sleeve lever tip)
    doub_sides = {}
    for lt in locks:
        nm = lt["name"]; bx, bz = lt["bolt"]
        for s in lt["sides"]:
            tag = nm + ("n" if (s < 0) else "")
            sg = 1.0 if s > 0 else -1.0
            ya = lambda a, b: (min(sg * a, sg * b), max(sg * a, sg * b))
            y0, y1 = ya(40.3, 46.0)
            bush = _tube_y((bx, bz), 4.0, 2.05, y0, y1)
            out.append(dict(name=f"bush_{tag}", mat="steel", solid=bush, prov="[assumed] hardened steel sleeve OD 8, bore 4.1, y 40.3 to 46.0 (0.3 mm from the arm jaw face)", note="bolt bearing sleeve", shellwall=True))
            y0, y1 = ya(42.7, 62.0)
            hs = _cyl_y((bx, bz), 6.0, y0, y1) ^ mf.Manifold.sphere(R_IN, 96)
            hs = hs - _cyl_y((bx, bz), 2.05, y0 - 1, y1 + 1)
            out.append(dict(name=f"housing_{tag}", mat="Al", solid=hs, prov="[assumed] 6061 cylinder OD 12, bore 4.1, y 42.7 to 62", note="bolt guide housing", shellwall=True))
            doub_sides.setdefault(sg, []).append((bx, bz))
            y0, y1 = ya(50.0, 60.0)
            sl = _tube_y((bx, bz), 8.0, 6.1, y0, y1)
            out.append(dict(name=f"cam_sleeve_{tag}", mat="PETG", solid=sl, mass_g=None, prov="[assumed] barrel cam sleeve OD 16 ID 12.2, y 50 to 60, PA-CF class (PETG density used)", note="turns on the housing, helical groove moves the bolt cross pin", shellwall=True))
            # sleeve lever points toward the drive: A toward the servo shaft, B toward the torque tube
            drv = np.array(servo_xz if g == "A" else TORQUE_TUBE, float)
            v = drv - np.array([bx, bz]); v = v / np.linalg.norm(v)
            tip = np.array([bx, bz]) + 14.0 * v
            yl0, yl1 = ya(54.0, 57.0)
            out.append(dict(name=f"cam_lever_{tag}", mat="steel", solid=_bar_xz(np.array([bx, bz]) + 7.0 * v, tip, 3.0, yl0, yl1), prov="[assumed] 3 x 3 mm lever, 14 mm from the sleeve axis, starts on the sleeve skin (r 7) so it does not cross the retracted bolt", note="sleeve lever", shellwall=True))
            sleeves.append((tag, (bx, bz), sg, tip))
    # one doubler per side of the slot: the sectors of every bolt on that side, minus the bolt holes of all of them (L0 passes through the L1 sector)
    for sg, lst in doub_sides.items():
        y0, y1 = (min(sg * 42.7, sg * 45.0), max(sg * 42.7, sg * 45.0))
        db = None
        for (bx, bz) in lst:
            sp = _sector_plate((bx, bz), 124.0, 148.4, 9.0, y0, y1, phi_lim=PHI_LIM[g])
            db = sp if db is None else db + sp
        for (bx, bz) in lst: db = db - _cyl_y((bx, bz), 2.2, y0 - 1, y1 + 1)
        out.append(dict(name=f"doubler_{'p' if sg > 0 else 'n'}", mat="Al", solid=db, prov="[assumed] 2.3 mm 6061 plate on the outer face of the slot wall: sector r 124 to 148.4, +-9 deg about each bolt, kept clear of the seam rims (PHI_LIM); one plate per slot side, bolt holes of all bolts on that side", note="wall doubler for the bolt force", shellwall=True))
    # drives
    if g == "A":
        sx, sz = servo_xz
        out.append(dict(name="Lk_shaft_extension", mat="steel", solid=_cyl_y((sx, sz), 1.5, 42.65, 56.5), prov="[assumed] OD 3 shaft extension from the SCS0009 +y face (y 42.65) to y 56.5", note="servo output extension", shellwall=True))
        tag, xz, sg, tip = sleeves[0]
        # horn lever from the servo shaft toward the sleeve lever tip, 14 mm
        d = np.array(tip) - np.array(servo_xz); d = d / np.linalg.norm(d)
        horn_tip = np.array(servo_xz) + 14.0 * d
        out.append(dict(name="Lk_horn", mat="steel", solid=_bar_xz(servo_xz, horn_tip, 3.0, 54.0, 57.0), prov="[assumed] horn lever 14 mm on the extension shaft", note="servo horn", shellwall=True))
        out.append(dict(name="Lk_link", mat="steel", solid=_bar_xz(horn_tip, tip, 2.0, 57.0, 59.0), prov="[assumed] OD 2 link", note="horn to sleeve lever", shellwall=True))
    else:
        tx, tz = TORQUE_TUBE
        out.append(dict(name="cross_torque_tube", mat="steel", solid=_cyl_y((tx, tz), 2.5, -54.0, 54.0), prov="[assumed] OD 5 steel tube/rod along y at (118, -18), y -54 to +54; free path by search against the rev 5 pocket parts", note="B cross drive shaft", shellwall=True))
        sx, sz = servo_xz
        # parallelogram link at the servo +y face: horn on the servo shaft (y -7.3 to -5), link to a lever on the tube at y -6.5 .. -4.5
        out.append(dict(name="Lk_horn", mat="steel", solid=_bar_xz(servo_xz, (tx, tz), 3.0, -7.3, -5.0), prov="[assumed] horn lever 14 mm from the SCS0009 shaft to the torque tube lever (single link plane)", note="servo horn and tube lever in one plate", shellwall=False))
        for sgn in (1, -1):
            for (tag, xz, sg, tip) in sleeves:
                if sg != sgn: continue
                yl0, yl1 = (54.0, 57.0) if sgn > 0 else (-57.0, -54.0)
                # tube lever at the same y plane, toward the sleeve lever tip
                d = np.array(tip) - np.array(TORQUE_TUBE); L = float(np.linalg.norm(d)); d = d / L
                lt_ = np.array(TORQUE_TUBE) + 12.0 * d
                out.append(dict(name=f"tube_lever_{tag}", mat="steel", solid=_bar_xz(TORQUE_TUBE, lt_, 3.0, yl0 - (3.0 if sgn > 0 else -3.0) * 0, yl1), prov="[assumed] lever on the torque tube", note="torque tube lever", shellwall=True))
                ya_ = (58.0, 60.0) if sgn > 0 else (-60.0, -58.0)
                out.append(dict(name=f"cam_link_{tag}", mat="steel", solid=_bar_xz(lt_, tip, 2.0, *ya_), prov="[assumed] OD 2 link", note="lever link", shellwall=True))
    return out


def housing_parts_clipped(g):
    """housing_parts with every solid cut by the inner shell sphere (R_IN): nothing leaves the ball.  The cut volume is recorded in 'clipped_mm3'."""
    out = []
    sph = mf.Manifold.sphere(R_IN, 128)
    for h in housing_parts(g):
        v0 = h["solid"].volume()
        s = h["solid"] ^ sph
        h = dict(h, solid=s, clipped_mm3=v0 - s.volume())
        out.append(h)
    return out


def bolt_skin_margin():
    """Retracted-bolt tails against the skin.  For each bolt (rev 5 BOLT_TIP_Y, BOLT_STROKE, BOLT_LEN): the farthest point of the retracted bolt from the ball centre, minus the
    inner skin radius 148.8 and the outer 150 (positive = outside).  Returns dict name -> dict."""
    import rev5_features as RF2
    res = {}
    for g in "AB":
        for lt in RF2.features(g)["info"]["locks"]:
            nm = lt["name"]; bx, bz = lt["bolt"]
            tail = RF2.BOLT_TIP_Y[nm] + RF2.BOLT_STROKE[nm] + RF2.BOLT_LEN[nm]
            rxz = math.hypot(bx, bz)
            # the farthest point on the end disc of the retracted bolt: axis point at (rxz, tail) plus the radius 2 outward
            far = math.hypot(rxz + 2.0, tail)
            ext_tail = RF2.BOLT_TIP_Y[nm] + RF2.BOLT_LEN[nm]
            res[nm] = dict(group=g, r_xz=round(rxz, 2), tail_retracted_y=tail, tail_extended_y=ext_tail, far_radius=round(far, 2),
                           beyond_inner_skin_mm=round(far - 148.8, 2), beyond_outer_skin_mm=round(far - 150.0, 2),
                           y_limit_for_inner_skin=round(math.sqrt(max(148.8 ** 2 - (rxz + 2.0) ** 2, 0.0)), 2), shift_in_needed_mm=round(max(far - 148.8, 0.0) * (rxz + 2.0) / far if far > 148.8 else 0.0, 2))
    return res
