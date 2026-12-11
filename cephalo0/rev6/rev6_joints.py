"""Cephalo-0 real joints: pinned knuckle and swing hinges for the sphere robot's segmented arms.

Cephalo-0 is the sphere robot first drawn as "Cephalo-3" (../cephalo3/cephalo3_mockup.py).  This module takes that
mockup's body, slots, rotors and segment slices and replaces the "joint = a line between two rigid slices" with real
hardware at every joint that moves:

  knuckle       the Cephalo-2 hand3 finger knuckle scaled to an 80 mm wide arm: a piano-style barrel and socket in
                alternating bands across the width, two dowel pins in brass bushings, a palm-side relief and an
                arc-groove back stop (the pad on one segment rides in a groove on the other; its ends are the stops).
  swing hinge   the same barrel and socket with a bigger barrel and no stop, for the joints where an arm leaves its slot
                (propeller exit, leg exit).  The 157 degree leg swing needs a 14 mm barrel: see cephalo0-joints.md.

Joint positions: a real pin cannot sit on the skin, so the pin axis is e below the outer skin (2.5 mm knuckle, 3.5 mm
swing hinge).  The poses are rebuilt as rotations about the pin axes in sequence, so every number (blade reach, leg
height) is recomputed from the real kinematics rather than copied from the line model.

Frame, units and arm parameters are those of cephalo3_mockup.py (mm, +z up, arm k at azimuth 360 k / n_arms).
python3 cephalo0_joints.py [--out DIR]  -> cephalo0_joints.json, hardware STLs in cephalo0_stl/
(checks: cephalo0_checks.py; pictures: cephalo0_render.py)
"""
import os, sys, json, math, argparse
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, "cephalo3"))
import numpy as np
import manifold3d as mf
import cephalo3_mockup as C

# arms 1 and 3 hinge at the skin line, arms 0 and 2 about a pin 3.5 mm under it: a 1 degree steeper first leg segment on A
# (84 instead of 85 deg) puts all four feet at the same height (the feet then stand on a 427 x 447 mm rectangle)
# ---- rev 5 geometry of record (see cephalo0-rev5.md).  Every value here is a parameter, not a script pose.
#   stance change (pending with Forest, recommended): 12 deg leg curl per knuckle, no palm relief; the stowed end faces are the flexion stop
#   group A (arms 0, 2): ONE exit hinge at joint 2 (54 deg) serves both the propeller exit and the leg exit (prop_n_fixed = leg_n_fixed = 2)
#   group B (arms 1, 3): unchanged hinge order (proud root hinge = leg exit first, joint 1 = propeller exit)
REV5 = dict(relief_deg=0.0, leg_curl_deg=12.0, stop_deg=0.5,
            A=dict(prop_n_fixed=2, leg_n_fixed=2, leg_first_deg=74.0),
            B=dict(root_deg=66.0, n_seg=7, prop_n_fixed=1, leg_n_fixed=0, leg_first_deg=84.0))
# ---- rev 6: canted exit hinge.  The pin axis of the exit hinge (A joint 2, B joint 1) is the stowed axis (along y) turned by CANT deg about the radial line through the hinge
#      (a rotation about the outward normal at the pin, so the axis stays in the tangent plane).  CANT = 0 gives the rev 5 geometry exactly (regression check in rev6_checks).
#      Sign: CANT_A > 0 puts the +y edge of an A blade up, CANT_B < 0 puts the -y edge of a B blade up, which is the leading edge of each rotor (rotor A turns +y, rotor B -y in the arm frame).
#      EXIT_ANGLE: swing of the exit hinge about its canted axis (deg, from stowed) at the propeller stop and in leg mode, found by rev6_joints.solve_exit_angles().
CANT = dict(A=0.0, B=0.0)
EXIT_J = dict(A=2, B=1)
EXIT_ANGLE = {}                 # g -> dict(propeller=..., leg=...)  (empty = use the planar rev 5 deltas)
C.P["relief_deg"] = REV5["relief_deg"]; C.P["leg_curl_deg"] = REV5["leg_curl_deg"]
C.P["groups"][0].update(REV5["A"]); C.P["groups"][1].update(REV5["B"])
R = C.P["R"]
SPH = mf.Manifold.sphere(R, C.SEG)

# ------------------------------------------------------------------ parameters
J = dict(
    clr=0.3,                       # running clearance between barrel and socket, and between bands (mm)
    # bands across the arm, centre out: a centre barrel on the upstream segment, then lug / cheek pairs alternating
    # (downstream lug 8 mm, upstream cheek 7 mm ...), each 0.3 mm from the next.  Only the first three bands carry the pin:
    # the skin falls away by y^2 / 2R across the width (1.8 mm at y = 23, 5.4 mm at the edge), so a straight pin axis
    # buried 3.5 to 4.5 mm under the skin at the centre would come out of the skin further out.
    centre_half=8.0, lug_w=8.0, cheek_w=7.0, pin_y=(5.0, 23.1),
    # kinds: pin axis depth below the skin e, barrel radius rb, pin and bush diameters
    kinds=dict(knuckle=dict(e=4.5, rb=8.0, pin_d=4.0, bush_od=6.0), swing=dict(e=4.5, rb=10.0, pin_d=4.0, bush_od=6.0),
               leg_swing=dict(e=3.5, rb=15.0, pin_d=3.0, bush_od=4.5), body=dict(e=0.0, rb=3.0, pin_d=3.0, bush_od=4.5, proud=True),   # arms 1 and 3 root: pin on the skin line, ears proud (Forest, 2026-12-05)
               exit=dict(e=4.5, rb=15.0, pin_d=4.0, bush_od=6.0),      # rev 5: the one exit hinge of arms 0 and 2: propeller exit AND leg exit, Ø4 pin, R15 barrel
               
               fixed=dict(e=0.0, rb=0.0, pin_d=0.0, bush_od=0.0)),
    relief_deg=0.0,                # rev 5: no palm relief (stowed end faces are the flexion stop); Stage 0 had 18
    stop_deg=0.5,                  # the back stop sits this far past the straight line (hand3: preload 2 deg)
    groove_depth=1.5, pad_half=10.0, pad_theta=60.0,     # arc-groove back stop
    pad_gap=0.3,
)


def kind_of(Pa, j):
    """What joint j (between segment j-1 and j; j=0 is segment 0 to the body) is, for an arm with parameters Pa."""
    pn, ln = Pa["prop_n_fixed"], Pa["leg_n_fixed"]
    if j == ln and j == pn: return "body" if j == 0 else "exit"      # rev 5: one hinge does both jobs
    if j == ln: return "body" if j == 0 else "leg_swing"
    if j == pn: return "swing"
    if j < min(pn, ln): return "fixed"
    if j == 0: return "fixed"
    return "knuckle"



def group_name(Pa):
    return "A" if Pa["n_seg"] == C.P["n_seg"] and Pa["root_deg"] == C.P["root_deg"] else "B"


def rot_about(axis, ang_deg, about):
    """4x4: right-handed rotation by ang_deg about the unit vector `axis` through the point `about` (3-vector, mm)."""
    k = np.asarray(axis, float); k = k / np.linalg.norm(k); a = math.radians(ang_deg)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    Rm = np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * (K @ K)
    M = np.eye(4); M[:3, :3] = Rm; ab = np.asarray(about, float); M[:3, 3] = ab - Rm @ ab
    return M


def cant_of(Pa, j):
    """cant (deg) of joint j of an arm with parameters Pa (0 for every joint but the exit hinge)."""
    g = group_name(Pa)
    return CANT[g] if j == EXIT_J[g] else 0.0


def cant_T(Pa, j):
    """4x4 that turns the straight (rev 5) hinge cluster of joint j into the canted one: rotation by +CANT about the outward radial line through the pin
    (the line goes through the sphere centre).  None when the joint is not canted."""
    d = cant_of(Pa, j)
    if abs(d) < 1e-9: return None
    phi = math.radians(C.joint_phis(Pa)[j]); r = np.array([math.sin(phi), 0.0, -math.cos(phi)])
    return rot_about(r, d, [0.0, 0.0, 0.0])


def axis_dir(Pa, j):
    """unit vector k such that a positive joint angle is a right-handed rotation by that angle about k.  Rev 5: (0, -1, 0) (ccw from +x toward +z).  Canted: the same turned by cant_T."""
    T = cant_T(Pa, j); k = np.array([0.0, -1.0, 0.0])
    return k if T is None else T[:3, :3] @ k


def tangent3(Pa, j):
    phi = math.radians(C.joint_phis(Pa)[j]); return np.array([math.cos(phi), 0.0, math.sin(phi)])

# ------------------------------------------------------------------ geometry helpers (stowed frame: arm in the x-z plane)
def frame(phi):
    a = math.radians(phi)
    t = np.array([math.cos(a), math.sin(a)])          # along the arm
    n = np.array([-math.sin(a), math.cos(a)])         # toward the sphere centre (palm side)
    return t, n


def pivot(phi, e):
    a = math.radians(phi)
    return np.array([(R - e) * math.sin(a), -(R - e) * math.cos(a)])


def prism(poly, y0, y1):
    """Polygon in the x-z plane (list of (x, z)) extruded over y in [y0, y1]."""
    cs = mf.CrossSection([[tuple(map(float, p)) for p in poly]])
    if cs.area() <= 0:
        cs = mf.CrossSection([[tuple(map(float, p)) for p in poly[::-1]]])
    return cs.extrude(y1 - y0).rotate([90, 0, 0]).translate([0, y1, 0])


def disc(c, r, y0, y1, n=96):
    return prism([(c[0] + r * math.cos(2 * math.pi * i / n), c[1] + r * math.sin(2 * math.pi * i / n)) for i in range(n)], y0, y1)


def sector(c, t, nrm, r1, r2, th0, th1, y0, y1, n=40):
    """Ring sector between radii r1..r2 and angles th0..th1 (deg) in the (along-arm t, palm nrm) frame at c."""
    th = np.radians(np.linspace(th0, th1, n))
    pt = lambda r, a: c + r * (math.cos(a) * t + math.sin(a) * nrm)
    poly = [pt(r2, a) for a in th] + [pt(r1, a) for a in th[::-1]]
    return prism(poly, y0, y1)


EXIT_BANDS = True         # rev 5: the exit hinge of group A has ONE wide downstream lug in the outer band (y 23.9 to 40): it carries the lever pin and the lock bores


def bands(Pa, kind=None):
    """Bands across the half width y >= 0: list of (owner, y0, y1, pinned); owner 'U' = barrel on the upstream segment,
    'D' = lug barrel on the downstream segment.  The centre band is mirrored (y from -centre_half to centre_half)."""
    h = Pa["arm_w"] / 2; cl = J["clr"]
    if kind == "exit" and EXIT_BANDS:
        c8 = J["centre_half"]; l8 = c8 + cl; y2 = l8 + J["lug_w"]; y3 = y2 + cl; y4 = y3 + J["cheek_w"]; y5 = y4 + cl
        return [("U", -c8, c8, True), ("D", l8, y2, True), ("D", -y2, -l8, True), ("U", y3, y4, True), ("U", -y4, -y3, True), ("D", y5, h, False), ("D", -h, -y5, False)]
    out = [("U", -J["centre_half"], J["centre_half"], True)]
    y = J["centre_half"] + cl; own = "D"
    while y < h - 1.0:
        w = J["lug_w"] if own == "D" else J["cheek_w"]
        y1 = y + w
        if y1 > h - 3.0: y1 = h
        out.append((own, y, y1, y1 <= J["pin_y"][1] + 0.6)); out.append((own, -y1, -y, y1 <= J["pin_y"][1] + 0.6))
        y = y1 + cl; own = "U" if own == "D" else "D"
    return out


def relief_cut(Pa, p, phi, side, depth=45.0):
    """Palm-side relief wedge with its apex on the pin axis (cephalo3's relief_wedge, apex moved from the skin)."""
    b = math.radians(J["relief_deg"]); t, nrm = frame(phi)
    e = math.radians(0.3)
    d1 = math.cos(e) * nrm - side * math.sin(e) * t
    d2 = math.cos(b) * nrm + side * math.sin(b) * t
    apex = p - 0.8 * nrm
    return prism([apex, apex + (depth + 1) * d1, apex + (depth + 1) * d2], -R, R)


# ------------------------------------------------------------------ one hinge: cuts and additions for the two segments
def hinge(Pa, phi, kind):
    """Features of the joint at polar angle phi.  Upstream segment U (nearer the root) carries the centre and cheek
    barrels; the downstream D carries the lug barrels.  Every barrel is clipped to the arm's envelope."""
    k = J["kinds"][kind]; e, rb = k["e"], k["rb"]; cl = J["clr"]
    p = pivot(phi, e); t, nrm = frame(phi); bd = bands(Pa, kind)
    proud = k.get("proud", False)
    env = C.band(Pa, phi - 16, phi + 16, R + rb + 8.0, 0.0, Pa["arm_w"], n=57)
    if not proud: env = env ^ SPH                 # a proud hinge keeps its ears outside the sphere
    jj = int(round((phi - Pa["root_deg"]) / Pa["seg_deg"]))
    TC = cant_T(Pa, jj)                           # rev 6: canted exit hinge; the straight cluster below is turned by TC about the radial line (None = rev 5)
    fin = (lambda m: m.transform(TC[:3])) if TC is not None else (lambda m: m)
    U_add = mf.Manifold(); D_cut = mf.Manifold(); D_add = mf.Manifold(); U_cut = mf.Manifold()
    for own, y0, y1, pinned in bd:
        if proud and not pinned: continue          # outside the pinned zone the skin is 2 mm or more below the pin axis
        if own == "U":
            U_add += fin(disc(p, rb, y0, y1)) ^ env
            D_cut += fin(disc(p, rb + cl, y0 - cl, y1 + cl))
        else:
            D_add += fin(disc(p, rb, y0, y1)) ^ env
            U_cut += fin(disc(p, rb + cl, y0 - cl, y1 + cl))
    out = dict(p=p, e=e, rb=rb, U_add=U_add, D_cut=D_cut, D_add=D_add, U_cut=U_cut, t=t, nrm=nrm, bands=bd)
    pin_r = k["pin_d"] / 2; bush_r = k["bush_od"] / 2
    pins = []; bushes = []; U_bore = mf.Manifold(); D_bore = mf.Manifold()
    ya, yb = J["pin_y"]
    for sgn in (1, -1):
        y0, y1 = (ya, yb) if sgn > 0 else (-yb, -ya)
        pins.append(fin(disc(p, pin_r, y0, y1, n=48))); U_bore += fin(disc(p, pin_r, y0, y1, n=48))
    for own, y0, y1, pinned in bd:
        if own == "D" and pinned:
            bushes.append(fin(disc(p, bush_r, y0, y1, n=48) - disc(p, pin_r, y0 - 1, y1 + 1, n=48))); D_bore += fin(disc(p, bush_r, y0, y1, n=48))
    out.update(pins=pins, bushes=bushes, U_bore=U_bore, D_bore=D_bore, T=TC)
    if kind == "knuckle" or k.get("stop"):
        th_p, ph_, gd = J["pad_theta"], J["pad_half"], J["groove_depth"]
        if kind == "knuckle": dmin = -(Pa["seg_deg"] + J["stop_deg"])
        else: dmin = deltas("propeller", Pa)[Pa["prop_n_fixed"]] - J["stop_deg"]      # swing hinge: the groove end is the deploy stop
        dmax = 2 * J["relief_deg"] + J["stop_deg"]
        g = mf.Manifold(); pad = mf.Manifold()
        for own, y0, y1, pinned in bd:
            if own == "U" and pinned and y0 > 0:                      # the pinned cheek band, both sides
                for (a, b) in ((y0, y1), (-y1, -y0)):
                    g += sector(p, t, nrm, rb - gd, rb + 0.5, th_p + dmin - ph_, th_p + dmax + ph_, a, b)
                    pad += sector(p, t, nrm, rb - gd + J["pad_gap"], rb + cl + 0.8, th_p - ph_, th_p + ph_, a, b)
        out.update(U_groove=g, D_pad=pad, dmin=dmin, dmax=dmax)
    return out


_CACHE = {}


def configure(cantA=None, cantB=None, leg_A=None):
    """Set the exit-hinge cants (deg) and the exit angles they imply: propeller swing from solve_prop_swing, leg swing of A from `leg_A` (deg, negative; None = keep
    the planar rev 5 value of the cant 0 geometry scaled by the feet-level search in leg_swing_for_level)."""
    if cantA is not None: CANT["A"] = float(cantA)
    if cantB is not None: CANT["B"] = float(cantB)
    _CACHE.clear()
    try:
        import rev6_features as _F
        _F._FEAT.clear(); _F._LK.clear()
    except Exception: pass
    EXIT_ANGLE.clear()
    for g in "AB":
        if abs(CANT[g]) < 1e-9: continue
        Pa = C.arm_p(C.P, "AB".index(g))
        th, pitch, az = solve_prop_swing(Pa, CANT[g])
        EXIT_ANGLE[g] = dict(propeller=th)
        EXIT_ANGLE[g]["leg"] = (leg_A if (g == "A" and leg_A is not None) else deltas_planar("leg", Pa)[EXIT_J[g]])
    return dict(CANT), {g: dict(v) for g, v in EXIT_ANGLE.items()}


def deltas_planar(mode, Pa):
    h = C.headings(mode, Pa); h0 = C.stowed_headings(Pa)
    return [(h[j] - h0[j]) - ((h[j - 1] - h0[j - 1]) if j else 0.0) for j in range(Pa["n_seg"])]


FEATURES = None          # set by rev6_features: callable(Pa, segs, hw, info, H) -> (segs, hw, info, H)
BODY_FEATURES = None     # set by rev6_features: callable(P, parts) -> parts (slits, holes, bolt bores in the body)


def build_group(Pa):
    """Hardware-fitted stowed segments of an arm and its hardware.  Returns (segs, hw) with
    hw = list of dict(name, owner, solid) (owner = index of the segment the part rides on) and per-joint info."""
    key = json.dumps({k: v for k, v in Pa.items() if k not in ("groups",)}, sort_keys=True, default=str)
    if key in _CACHE:
        return _CACHE[key]
    n = Pa["n_seg"]; ph = C.joint_phis(Pa)
    segs = C._stowed_raw(dict(Pa, relief_deg=0.0))
    for j in range(1, n):
        TC = cant_T(Pa, j)
        if TC is None: continue
        # the end face between segment j-1 and j is the plane through the sphere centre and the canted pin axis (normal = TC applied to the tangent), not the meridian plane
        phi = math.radians(ph[j]); tvec = np.array([math.cos(phi), 0.0, math.sin(phi)]); nc = TC[:3, :3] @ tvec
        e2 = np.cross(nc, [0.0, 1.0, 0.0]); e2 = e2 / np.linalg.norm(e2); e3 = np.cross(nc, e2)
        Bm = np.stack([nc, e2, e3], axis=1); Lh = 1200.0
        def half(sign):
            cube = mf.Manifold.cube([Lh, 2 * Lh, 2 * Lh], True).translate([sign * Lh / 2, 0, 0])
            Mx = np.hstack([Bm, np.zeros((3, 1))]); return cube.transform(Mx)
        both = segs[j - 1] + segs[j]
        segs[j - 1] = both ^ half(-1); segs[j] = both ^ half(+1)
    info = []; hw = []
    H = {}
    for j in range(n):
        kd = kind_of(Pa, j)
        info.append(dict(j=j, kind=kd, phi=ph[j]))
        if kd == "fixed":
            continue
        H[j] = hinge(Pa, ph[j], kd)
    # segment i is the downstream of joint i and the upstream of joint i+1
    for j, h in H.items():
        kd = kind_of(Pa, j)
        U, D = j - 1, j
        if J["relief_deg"] > 0 and kd == "knuckle":
            if U >= 0: segs[U] = segs[U] - relief_cut(Pa, h["p"], ph[j], -1)
            segs[D] = segs[D] - relief_cut(Pa, h["p"], ph[j], +1)
    for j, h in H.items():
        kd = kind_of(Pa, j); U, D = j - 1, j
        if U >= 0:
            s = segs[U] + h["U_add"]
            s = s - h["U_cut"]
            if "U_groove" in h: s = s - h["U_groove"]
            segs[U] = s - h["U_bore"]
        s = segs[D] - h["D_cut"]
        s = s + h["D_add"]
        if "D_pad" in h: s = s + h["D_pad"]
        segs[D] = s - h["D_bore"]
        hw += [dict(name=f"pin_j{j}_{'pm'[i]}", owner=U, solid=m, joint=j) for i, m in enumerate(h["pins"])]
        hw += [dict(name=f"bush_j{j}_{i}", owner=D, solid=m, joint=j) for i, m in enumerate(h["bushes"])]
        info[j].update(e=h["e"], rb=h["rb"], p=[round(float(x), 2) for x in h["p"]])
    res = (segs, hw, info, H)
    if FEATURES is not None: res = FEATURES(Pa, *res)       # rev 5: cord channels, lug slots, lock bores, spring seats, pin grooves (rev6_features.py)
    res = (seam_relief(Pa, res[0]),) + tuple(res[1:])         # rev 6: trim the blade root so that the seams stay where body2 has them
    res = (clean_pieces(res[0]),) + tuple(res[1:])           # rev 6: drop zero-volume sliver pieces that the canted cut planes leave (volume below 0.5 mm3)
    _CACHE[key] = res
    return res


SEAM_REF = None          # polar angle (deg) of the two body seams of the rev 5 body (set from rev6_config.json): the blade root is trimmed so that the canted blade does not push them up
RELIEF_LOG = {}


RELIEF_REACH = dict(A=8.0, B=0.4)


def seam_relief(Pa, segs):
    """Seam relief.  The canted exit hinge pitches the blade about its length axis, so the high edge of the root (A: +y edge, B: -y edge) rises 8 to 12 mm and, inside the sphere, climbs
    above the seam cone of body2 (A seam 63.85 -> 68 deg, B 86.6 -> 89.6 deg, which would put the B root hinge on the A cap).  The part of the DEPLOYED blade that lies inside the sphere above the
    rev 5 seam cone (less the 1 deg seam margin) is cut out of the segment (palm side, high edge).  Done in the deployed pose, mapped back to the stowed frame of each segment."""
    g = group_name(Pa)
    if abs(CANT[g]) < 1e-9 or not SEAM_REF: return segs
    lim = SEAM_REF["AB".index(g)] - C.P["seam_margin_deg"] - 0.02
    Ms = poses("propeller", Pa); wedge = C.wedge(lim); out = list(segs); vol = {}; sph_big = mf.Manifold.sphere(R + RELIEF_REACH[g], C.SEG)      # B: 0.4 mm past the skin so that no zero-thickness sliver stays on the sphere above the cone.  A: 8 mm past it, so that the raised root corner also clears the proud root hinge ears of B (r up to 154 mm, z -64 to -58 mm) that stand in the A rotor ring
    for i in range(EXIT_J[g], Pa["n_seg"]):
        reg = (segs[i].transform(Ms[i][:3]) ^ sph_big) - wedge
        v = reg.volume()
        if v > 0.5:
            # rev 6.1: cut with the CUTTER (sphere minus wedge) mapped to the stowed frame, not with the cut-out piece of the segment itself.  The stage 6 version mapped the cut-out piece back, so its faces
            # coincided with the segment faces to 1e-13 mm and the boolean left zero-thickness fins on the segment (zero volume, but min_gap 0.0 to the B band at 24 to 48 deg of relative rotor angle)
            Mi = np.linalg.inv(Ms[i] if Ms[i].shape[0] == 4 else np.vstack([Ms[i], [0, 0, 0, 1]]))
            cutter = (sph_big - wedge).transform(Mi[:3])
            out[i] = segs[i] - cutter
            vol[i] = round(v, 1)
    RELIEF_LOG[g] = vol
    return out


def seam_phis_vol(P, vtol=0.2):
    """Seams by VOLUME instead of by vertex: the smallest polar angle (deg) above which less than vtol mm3 of the deployed blade lies inside the sphere, plus the seam margin.  The vertex version of
    cephalo3 picks up zero-thickness boolean slivers on the relief cone (rev 6); the number is the same for solid geometry (checked at cant 0: rev 5 value)."""
    out = []
    for g in range(len(P["groups"])):
        Pa = C.arm_p(P, g); u = mf.Manifold()
        for m in arm_posed("propeller", Pa)[Pa["prop_n_fixed"]:]: u += m
        inside = u ^ mf.Manifold.sphere(P["R"], C.SEG)
        if inside.volume() < vtol: out.append(Pa["root_deg"] + Pa["prop_n_fixed"] * Pa["seg_deg"] + P["seam_margin_deg"]); continue
        lo, hi = 20.0, 120.0
        for _ in range(22):
            mid = 0.5 * (lo + hi)
            if (inside - C.wedge(mid)).volume() > vtol: lo = mid
            else: hi = mid
        top = max(hi, Pa["root_deg"] + Pa["prop_n_fixed"] * Pa["seg_deg"])
        out.append(top + P["seam_margin_deg"])
    return out


C.seam_phis_vertex = C.seam_phis
C.seam_phis = seam_phis_vol


def clean_pieces(segs, vmin=0.5):
    out = []
    for s in segs:
        parts = s.decompose()
        if len(parts) <= 1: out.append(s); continue
        keep = [p for p in parts if p.volume() > vmin]
        u = mf.Manifold()
        for p in keep: u += p
        out.append(u)
    return out


# ------------------------------------------------------------------ poses about the real pin axes
def deltas(mode, Pa):
    h = C.headings(mode, Pa); h0 = C.stowed_headings(Pa)
    d = [(h[j] - h0[j]) - ((h[j - 1] - h0[j - 1]) if j else 0.0) for j in range(Pa["n_seg"])]
    g = group_name(Pa)
    if abs(CANT[g]) > 1e-9 and g in EXIT_ANGLE and mode in EXIT_ANGLE[g]:
        d[EXIT_J[g]] = EXIT_ANGLE[g][mode]            # rev 6: the swing about the canted axis replaces the planar rev 5 swing
    return d


def solve_prop_swing(Pa, cant_deg):
    """swing (deg, negative) of the canted exit hinge at which the blade chord is horizontal, and the pitch and chord azimuth that result (deg).
    Pure kinematics of the stowed segment frame, no solid.  Pitch = elevation of the segment's +y axis."""
    g = group_name(Pa); j = EXIT_J[g]
    save = CANT[g]; CANT[g] = cant_deg
    try:
        h0 = C.stowed_headings(Pa)[j]; t = np.array([math.cos(math.radians(h0)), 0.0, math.sin(math.radians(h0))])
        k = axis_dir(Pa, j); yv = np.array([0.0, 1.0, 0.0])
        def z_of(theta): return (rot_about(k, theta, [0, 0, 0])[:3, :3] @ t)[2]
        lo, hi = -120.0, 0.0
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            if z_of(mid) > 0: hi = mid          # chord still above the horizontal: swing more (more negative)
            else: lo = mid
        th = 0.5 * (lo + hi); Rm = rot_about(k, th, [0, 0, 0])[:3, :3]
        tp = Rm @ t; yp = Rm @ yv
        return th, math.degrees(math.asin(yp[2])), math.degrees(math.atan2(tp[1], tp[0]))
    finally:
        CANT[g] = save


def pin_points(Pa):
    ph = C.joint_phis(Pa)
    return [pivot(ph[j], J["kinds"][kind_of(Pa, j)]["e"]) for j in range(Pa["n_seg"])]


def mat(theta, about):
    """4x4 matrix: rotate theta deg ccw in the x-z plane (from +x toward +z) about the point `about`."""
    M = np.eye(4); c, s = math.cos(math.radians(theta)), math.sin(math.radians(theta))
    M[:3, :3] = [[c, 0, -s], [0, 1, 0], [s, 0, c]]
    a = np.array([about[0], 0.0, about[1]]); M[:3, 3] = a - M[:3, :3] @ a
    return M


def poses_from(d, Pa):
    """cumulative pose of every segment: product of rotations about the real pin axes (rev 6: the exit hinge axis is canted)."""
    pts = pin_points(Pa); M = np.eye(4); out = []
    for j in range(Pa["n_seg"]):
        if cant_T(Pa, j) is None: Mj = mat(d[j], pts[j])
        else: Mj = rot_about(axis_dir(Pa, j), d[j], [pts[j][0], 0.0, pts[j][1]])
        M = M @ Mj; out.append(M.copy())
    return out


def poses(mode, Pa):
    return poses_from(deltas(mode, Pa), Pa)


def arm_posed(mode, Pa, segs=None):
    """Posed arm segments (no azimuth), same signature as cephalo3's arm()."""
    s = segs or build_group(Pa)[0]
    return [s[i].transform(M[:3]) for i, M in enumerate(poses(mode, Pa))]


# ------------------------------------------------------------------ hook the mockup's body / seams / assembly onto the real poses
C._stowed_raw = C.stowed_segments


def _stowed(Pa):
    return build_group(Pa)[0]


def install():
    C.stowed_segments = _stowed
    C.arm = lambda mode, P, segs=None: arm_posed(mode, P, segs)


def body(P):
    """cephalo3's body parts plus the root hinge ears and sockets that belong to the body (arms hinged on the body)."""
    install()
    parts, eye = C.body(P)
    for gi in range(len(P["groups"])):
        Pa = C.arm_p(P, gi)
        if kind_of(Pa, 0) != "body": continue
        h = build_group(Pa)[3][0]; nm = C.ROTOR_PART[gi] if P["split"] else "shell"
        for k in range(P["n_arms"]):
            if C.group_of(P, k) != gi: continue
            parts[nm] = (parts[nm] + C.place(h["U_add"], k, P)) - C.place(h["U_cut"], k, P) - C.place(h["U_bore"], k, P)
    if BODY_FEATURES is not None: parts = BODY_FEATURES(P, parts)
    return parts, eye


def assembly(mode, P, shell=None):
    """Named posed parts: body parts, eye, arm{k}_seg{i:02d} and arm{k}_j{j}_pin/bush hardware."""
    install()
    if shell is None: shell = body(P)
    parts = dict(shell[0]); parts["eye"] = shell[1]
    turn = {}
    if mode == "propeller" and P["split"]:
        turn = {0: P["prop_view_deg"], 1: -P["prop_view_deg"]}
        for gi, nme in C.ROTOR_PART.items():
            parts[nme] = parts[nme].rotate([0, 0, turn[gi]])
    for gi in range(len(P["groups"])):
        Pa = C.arm_p(P, gi); segs, hw, _, _ = build_group(Pa); M = poses(mode, Pa)
        for k in range(P["n_arms"]):
            if C.group_of(P, k) != gi: continue
            for i, s in enumerate(segs):
                parts[f"arm{k}_seg{i:02d}"] = C.place(s.transform(M[i][:3]), k, P).rotate([0, 0, turn.get(gi, 0.0)])
            for h in hw:
                Mo = M[h["owner"]][:3] if h["owner"] >= 0 else np.eye(4)[:3]       # owner -1: rides on the body part
                parts[f"arm{k}_{h['name']}"] = C.place(h["solid"].transform(Mo), k, P).rotate([0, 0, turn.get(gi, 0.0)])
    return parts


def is_hw(name):
    return "_pin_" in name or "_bush_" in name or ("_pin" in name.split("_", 1)[-1][:4]) or ("_bush" in name.split("_", 1)[-1][:5])


def arm_parts(A, k, hardware=None):
    out = []
    for n, m in sorted(A.items()):
        if not n.startswith(f"arm{k}_"): continue
        hwp = ("pin" in n.split("_", 1)[1][:3]) or ("bush" in n.split("_", 1)[1][:4])
        if hardware is None or hardware == hwp: out.append(m)
    return out


def joint_table(P):
    """Per joint: kind, position, hardware, range needed by the modes, wall, load and cord stroke."""
    rows = []
    pull = dict(A=1596.0, B=1333.0)          # blade root pull, N (rotor/coax_bands_out.txt, 3.82 kg, kappa 0.7)
    for gi in range(len(P["groups"])):
        Pa = C.arm_p(P, gi); segs, hw, info, H = build_group(Pa)
        dm = {m: deltas(m, Pa) for m in C.MODES}
        qp, _, L = C.chain("propeller", Pa); npf = Pa["prop_n_fixed"]
        r0 = float(qp[npf][0]); rt = r0 + L * (Pa["n_seg"] - npf)
        for j, inf in enumerate(info):
            k = J["kinds"][inf["kind"]]; row = dict(arm="AB"[gi], joint=j, kind=inf["kind"], phi_deg=inf["phi"])
            row["delta_deg"] = {m: round(dm[m][j], 1) for m in C.MODES}
            if inf["kind"] == "fixed":
                rows.append(row); continue
            t = C.thickness(Pa, inf["phi"])
            row.update(pin_axis_depth_mm=k["e"], barrel_radius_mm=k["rb"], pin_dia_mm=k["pin_d"], bush_od_mm=k["bush_od"],
                       arm_thickness_mm=round(t, 1))
            if inf["kind"] != "body":              # the proud root hinge sits outside the skin: no wall under it
                row["wall_under_barrel_mm"] = round(t - k["e"] - k["rb"], 1)
            rj = r0 + L * (j - npf) if j >= npf else r0
            f = pull["AB"[gi]] * (1 - (rj ** 2 - r0 ** 2) / (rt ** 2 - r0 ** 2)) if j >= npf else pull["AB"[gi]]
            row["tension_in_propeller_N"] = round(f)
            area = math.pi * k["pin_d"] ** 2 / 4
            row["pin_shear_MPa"] = round(f / (4 * area), 1)                       # two pins, double shear each
            row["bush_bearing_MPa"] = round(f / 2 / (k["pin_d"] * J["lug_w"]), 1)  # one lug per pin
            if inf["kind"] == "knuckle":
                lever = t - k["e"]
                row["cord_lever_mm"] = round(lever, 1)
                row["cord_stroke_full_fold_mm"] = round(lever * math.radians(2 * J["relief_deg"]), 1)
            rows.append(row)
    return rows


def numbers(P):
    install()
    A = {m: assembly(m, P) for m in C.MODES}
    out = {"params": J, "joints": joint_table(P)}
    out.update(C.leg_metrics(P, A["leg"]))
    prop = A["propeller"]
    rr = [float(np.hypot(C.verts(m)[:, 0], C.verts(m)[:, 1]).max()) for n_, m in prop.items() if n_.startswith("arm") and "_seg" in n_]
    out["propeller_diameter_mm"] = round(2 * max(rr), 1)
    out["seam_phi_deg"] = [round(x, 1) for x in C.seam_phis(P)]
    n_hw = {}
    for gi in range(len(P["groups"])):
        _, hw, _, _ = build_group(C.arm_p(P, gi)); cnt = sum(C.group_of(P, k) == gi for k in range(P["n_arms"]))
        for h in hw:
            kind = "pin" if h["name"].startswith("pin") else "bush"
            n_hw[kind] = n_hw.get(kind, 0) + cnt
    out["hardware_count"] = n_hw
    return out, A


def export_parts(P, out):
    import trimesh
    d = os.path.join(out, "cephalo0_stl"); os.makedirs(d, exist_ok=True)
    for f in os.listdir(d):
        if f.endswith(".stl"): os.remove(os.path.join(d, f))
    for gi in range(len(P["groups"])):
        Pa = C.arm_p(P, gi); segs, hw, info, H = build_group(Pa); cnt = sum(C.group_of(P, k) == gi for k in range(P["n_arms"]))
        q0, h0, _ = C.chain("ball", Pa)
        for i, m in enumerate(segs):
            loc = m.transform(C.xz_transform(-h0[i], q0[i], (0.0, 0.0)))
            C.mesh_of(loc).export(os.path.join(d, f"arm_{'AB'[gi]}_segment_{i:02d}_x{cnt}.stl"))
    for gi in range(len(P["groups"])):                           # rev 5: extra hardware made by the features (lever pin, steel stop insert), stowed frame, one per arm
        Pa = C.arm_p(P, gi); segs, hw, info, H = build_group(Pa)
        for h in hw:
            if h["name"].startswith(("leverpin", "stoppad")):
                C.mesh_of(h["solid"]).export(os.path.join(d, f"arm_{'AB'[gi]}_{h['name']}_x{sum(C.group_of(P, k) == gi for k in range(P['n_arms']))}.stl"))
    for kd, k in J["kinds"].items():
        if k["pin_d"] <= 0: continue
        ya, yb = J["pin_y"]
        pin = mf.Manifold.cylinder(yb - ya, k["pin_d"] / 2, k["pin_d"] / 2, 48).rotate([90, 0, 0]).translate([0, yb - ya, 0])
        C.mesh_of(pin).export(os.path.join(d, f"pin_{kd}_d{k['pin_d']:g}x{yb - ya:.1f}.stl"))
        bush = mf.Manifold.cylinder(J["lug_w"], k["bush_od"] / 2, k["bush_od"] / 2, 48) - mf.Manifold.cylinder(J["lug_w"] + 2, k["pin_d"] / 2, k["pin_d"] / 2, 48).translate([0, 0, -1])
        C.mesh_of(bush).export(os.path.join(d, f"bush_{kd}_od{k['bush_od']:g}_id{k['pin_d']:g}x{J['lug_w']:g}.stl"))


def main(out):
    import rev6_features            # noqa: F401  (installs the feature hooks)
    N, A = numbers(C.P)
    export_parts(C.P, out)
    with open(os.path.join(out, "cephalo0_joints.json"), "w") as f:
        json.dump(N, f, indent=1, default=float)
    for k, v in N.items():
        if k not in ("params", "joints"): print(f"{k:34s} {v}")
    for r in N["joints"]:
        print({a: b for a, b in r.items()})
    return N


def _load_config():
    """design of record: rev6_config.json (written by rev6_design.py); env REV6_CANT="a,b" overrides the cants (REV6_CANT=0,0 reproduces rev 5)"""
    cfg = {}
    p = os.path.join(HERE, "rev6_config.json")
    if os.path.exists(p): cfg = json.load(open(p))
    if os.environ.get("REV6_CANT"):
        a, b = [float(x) for x in os.environ["REV6_CANT"].split(",")]; cfg = dict(cfg, cant_A=a, cant_B=b)
    return cfg


CFG = _load_config()
SEAM_REF = CFG.get("seam_ref")
configure(CFG.get("cant_A", 0.0), CFG.get("cant_B", 0.0), leg_A=CFG.get("leg_A"))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default=HERE)
    import rev6_joints as _m            # run the imported module, not __main__: rev6_features hooks into the imported one, so the exported solids carry every feature
    _m.main(ap.parse_args().out)
