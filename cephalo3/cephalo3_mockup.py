"""Cephalo-3 concept mockup, from Forest's hand sketch "Cephalo-3 mockup" of 2026-12-03 (cephalo3_sketch.jpg).

A spherical body with one eye.  n_arms segmented arms lie flush in meridian slots.  Each arm is rooted on a ring near
the bottom of the ball and runs up its slot; its free tip stops short of the top, so the top cap carries no arm.  The eye
sits on the floor of the front arm's slot, above the equator, and is covered by that arm in ball mode.  Three modes, as on
the sketch:
  ball       every arm in its slot: a ball that can roll
  propeller  the upper part of each arm swings out of its slot below the equator and stands out level as a rotor blade.
             Forest 2026-12-03: the whole arm spins, and the body with the eye stays still.  So the ball is split into
             three parts by two conical seams: a bottom cap carrying arms 0 and 2 (rotor A), a band carrying arms 1
             and 3 (rotor B, turning the other way), and the fixed upper body with the eye.  Each arm's root segments
             stay in the slot of the part that carries it.  See cephalo3-rotor-study.md.
  leg        the parts are locked with the slots lined up; every arm leaves its slot at the same height and curves
             out and down to a foot below the ball

Each segment is a slice of the spherical shell (so the stowed arm is flush with the sphere) and is posed rigidly.  Every
hinge is on the outer skin at a segment boundary, with its axis normal to the arm's meridian plane, so a joint can open
outward freely but cannot close tighter than the stowed curl.  No hinge hardware, drive, hub or battery is drawn.

Frame (mm): origin at the sphere centre, +z up, arm k in the plane at azimuth 360 k / n_arms (arm 0 on +x, the front).
Angles along an arm's meridian are polar angles measured from the BOTTOM pole ("phi").  Arm k belongs to group
k % len(groups); a group's entries in P["groups"] override the arm keys of P for its arms (see arm_p()).

python3 cephalo3_mockup.py [--out DIR] [--assemblies] -> cephalo3_mockup.json, per-part STLs in cephalo3_stl/
(checks: cephalo3_checks.py; pictures: cephalo3_render.py)
"""
import os, json, math, argparse
import numpy as np
import manifold3d as mf

HERE = os.path.dirname(os.path.abspath(__file__))
SEG = 128          # circular segments of the sphere
ARC_N = 9          # polygon points along one segment's arc

P = dict(
    R=150.0,                    # sphere radius
    n_arms=4,                   # sketch: three arms visible from the front, two of them on the limbs -> four at 90 deg
    root_deg=30.0,              # arm root ring, polar angle from the bottom pole (sketch views: 16-56 deg)
    n_seg=10, seg_deg=12.0,     # segments per arm and the arc each covers: tip at 30 + 120 = 150 deg, 30 deg short of the top
    arm_w=80.0,                 # arm width: the wide lens of the ball view (Forest, 2026-12-04; a flat plate here, the section is not drawn)
    arm_t_root=25.0, arm_t_tip=13.0,   # radial thickness at the root and at the tip (the sketch draws the arm thinning)
    slot_gap=1.5,               # clearance between arm and slot on every side
    wall=2.0,                   # body wall under the slot floor, for the interior-volume figures only
    # propeller mode: segments that stay in the slot of the part that carries the arm
    prop_n_fixed=2,
    # joints are finger knuckles (Cephalo-2 hand3): a cord on the palm side curls them, they stop at the straight line
    # (back stop, stop_deg below straight) and the palm side of every segment end is relieved by relief_deg so a joint
    # curls up to fold_max = seg_deg + 2 relief_deg (hand3: 90, 90, 85; the slice shape limits this arm to less)
    relief_deg=18.0, stop_deg=2.0,
    # leg mode: segments that stay in the slot, angle of the first free segment below the horizontal, and the extra
    # downward turn at each following joint.  Group A leaves at the same height as group B (66 deg), so all four legs match
    leg_n_fixed=3, leg_first_deg=85.0, leg_curl_deg=6.0,
    # arm groups.  Group A (arms 0, 2) uses the keys above and rides on the bottom cap; group B (arms 1, 3) is rooted
    # higher on the band above it, so it is shorter.  Its root (66 deg) sits just above the first seam
    groups=[dict(), dict(root_deg=66.0, n_seg=7, prop_n_fixed=1, leg_n_fixed=0)],
    split=True,                 # split the ball into cap / band / fixed upper body (False: one solid shell)
    seam_margin_deg=1.0,        # seam this far above the highest point of the rotor's blade inside the sphere
    seam_gap_deg=0.5,           # gap between neighbouring body parts (about 1.3 mm at the surface)
    core_r=40.0, mast_r=10.0, mast_gap=1.0, mast_z=(-125.0, 45.0),   # hollow core and the fixed central mast
    prop_view_deg=20.0,         # pictures only: rotor A drawn turned +20 deg and rotor B -20 deg in propeller mode
    # eye: an upright oval on the slot floor of arm 0, eye_el above the equator
    eye_el=13.0, eye_w=27.0, eye_h=50.0, eye_t=6.0, eye_proud=0.5,
)
MODES = ("ball", "propeller", "leg")


# ------------------------------------------------------------------ validation
def validate(P):
    err = []
    if P["n_arms"] < 1: err.append("n_arms >= 1")
    if P["n_arms"] % len(P["groups"]): err.append("n_arms must be a multiple of the number of groups")
    if P["split"] and len(P["groups"]) != 2: err.append("split=True needs exactly two arm groups (one per rotor)")
    for g in range(len(P["groups"])):
        try:
            validate_arm(arm_p(P, g), P)
        except ValueError as e:
            err.append(f"group {g}: {e}")
    if P["eye_proud"] >= P["slot_gap"]: err.append("eye_proud < slot_gap (the stowed arm would hit the eye)")
    a0 = arm_p(P, 0)
    if not (a0["root_deg"] < 90 + P["eye_el"] < a0["root_deg"] + a0["n_seg"] * a0["seg_deg"]): err.append("the eye must lie on arm 0's slot floor")
    if err:
        raise ValueError("cephalo3 parameters: " + "; ".join(err))


def arm_p(P, g):
    """Parameters for an arm of group g: P with that group's overrides."""
    return dict(P, **P["groups"][g])


def group_of(P, k):
    return k % len(P["groups"])


def validate_arm(P, P0):
    err = []
    if not (0 < P["root_deg"] < 90): err.append("0 < root_deg < 90")
    tip = P["root_deg"] + P["n_seg"] * P["seg_deg"]
    if tip > 180 - P0["root_deg"]: err.append("the tip must stop as far from the top pole as the root is from the bottom (root_deg + n_seg seg_deg <= 180 - root_deg)")
    if not (0 <= P["prop_n_fixed"] < P["n_seg"]): err.append("0 <= prop_n_fixed < n_seg")
    if not (0 <= P["leg_n_fixed"] < P["n_seg"]): err.append("0 <= leg_n_fixed < n_seg")
    if P["leg_curl_deg"] > P["relief_deg"] * 2 + P["seg_deg"]: err.append("leg_curl_deg <= fold_max")
    if max(P["arm_t_root"], P["arm_t_tip"]) + P["slot_gap"] + P["wall"] >= P["R"]: err.append("arm_t + slot_gap + wall < R")
    tip0 = P0["root_deg"] + P0["n_seg"] * P0["seg_deg"]
    if tip > tip0 + 1e-9: err.append("an arm may not run further toward the top than group A's")
    if err:
        raise ValueError("; ".join(err))


# ------------------------------------------------------------------ kinematics in one arm's meridian plane (x = radius, z)
def sk(P, phi):
    """Point on the sphere at polar angle phi (deg) from the bottom pole, in the meridian plane."""
    a = math.radians(phi)
    return np.array([P["R"] * math.sin(a), -P["R"] * math.cos(a)])


def joint_phis(P):
    return [P["root_deg"] + i * P["seg_deg"] for i in range(P["n_seg"] + 1)]


def stowed_headings(P):
    """Heading of each segment's chord, deg above the horizontal (+x outward).  The chord from phi to phi + s has heading phi + s/2."""
    return [p + P["seg_deg"] / 2 for p in joint_phis(P)[:-1]]


def headings(mode, P):
    h0 = stowed_headings(P)
    if mode == "ball":
        return list(h0)
    if mode == "propeller":
        n = P["prop_n_fixed"]
        return h0[:n] + [0.0] * (P["n_seg"] - n)
    if mode == "leg":
        n = P["leg_n_fixed"]
        return h0[:n] + [-P["leg_first_deg"] + i * P["leg_curl_deg"] for i in range(P["n_seg"] - n)]
    raise ValueError(mode)


def chain(mode, P):
    """Joint positions (n_seg + 1, 2) in the meridian plane and segment headings.  Joints are on the outer skin."""
    L = 2 * P["R"] * math.sin(math.radians(P["seg_deg"]) / 2)
    h = headings(mode, P)
    q = [sk(P, P["root_deg"])]
    for a in h:
        q.append(q[-1] + L * np.array([math.cos(math.radians(a)), math.sin(math.radians(a))]))
    return np.array(q), h, L


def exit_joint(mode, P):
    """Index of the swing joint where the free part leaves the slot (it opens far past the finger knuckle's range)."""
    return {"ball": -1, "propeller": P["prop_n_fixed"], "leg": P["leg_n_fixed"]}[mode]


def joint_bends(mode, P):
    """Bend at each joint relative to the previous segment, deg, + = closing toward the body side (the stowed curl).
    Joint 0 is the root: bend relative to the stowed root segment."""
    h = headings(mode, P); h0 = stowed_headings(P)
    return [h[0] - h0[0] + P["seg_deg"] / 2] + [h[i] - h[i - 1] for i in range(1, len(h))]


# ------------------------------------------------------------------ solids
def thickness(P, phi):
    f = (phi - P["root_deg"]) / (P["n_seg"] * P["seg_deg"])
    return P["arm_t_root"] + (P["arm_t_tip"] - P["arm_t_root"]) * f


def band(P, phi0, phi1, r_out, inset, width, n=ARC_N):
    """Solid of revolution slice in the x-z plane between polar angles phi0..phi1, from radius r_out down to the arm's
    inner surface less `inset`, extruded +-width/2 in y."""
    ph = np.linspace(phi0, phi1, n)
    outer = [(r_out * math.sin(math.radians(p)), -r_out * math.cos(math.radians(p))) for p in ph]
    inner = [((P["R"] - thickness(P, p) - inset) * math.sin(math.radians(p)), -(P["R"] - thickness(P, p) - inset) * math.cos(math.radians(p))) for p in ph[::-1]]
    poly = inner[::-1] + outer[::-1]   # counter-clockwise in (x, z)
    cs = mf.CrossSection([poly])
    if cs.area() <= 0:
        cs = mf.CrossSection([poly[::-1]])
    assert cs.area() > 0
    # extrude along +z of the cross-section plane, then map (x, y_cs, z_ext) -> (x, z, y)
    return cs.extrude(width).translate([0, 0, -width / 2]).rotate([90, 0, 0])


def xz_transform(theta_deg, about, to):
    """3x4 matrix: rotate by theta (ccw in the x-z plane, from +x toward +z) about point `about`, then move it to `to`."""
    c, s = math.cos(math.radians(theta_deg)), math.sin(math.radians(theta_deg))
    Rm = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])
    a = np.array([about[0], 0.0, about[1]]); t = np.array([to[0], 0.0, to[1]])
    return np.hstack([Rm, (t - Rm @ a)[:, None]])


def fold_max(P):
    """Largest curl of one joint, deg: the stowed curl plus the palm-side relief on both segment ends."""
    return P["seg_deg"] + 2 * P["relief_deg"]


def relief_wedge(P, phi, side, depth=45.0):
    """Palm-side relief of one joint at polar angle phi: the triangle with its apex on the hinge (outer skin) between the
    radial end face and a line relief_deg beyond it, on the side (+1 the segment after the joint, -1 the one before)."""
    b = math.radians(P["relief_deg"]); a = math.radians(phi)
    H = np.array([P["R"] * math.sin(a), -P["R"] * math.cos(a)])
    inward = np.array([-math.sin(a), math.cos(a)]); tang = np.array([math.cos(a), math.sin(a)])
    e = math.radians(0.3)                                   # the cut starts 0.8 mm outside the skin and a hair beyond the end face,
    d1 = math.cos(e) * inward - side * math.sin(e) * tang   # so it never shares a face with the segment (no sliver faces)
    d2 = math.cos(b) * inward + side * math.sin(b) * tang
    apex = H - 0.8 * inward
    pts = [apex, apex + (depth + 1) * d1, apex + (depth + 1) * d2]
    cs = mf.CrossSection([[tuple(p) for p in pts]])
    if cs.area() <= 0:
        cs = mf.CrossSection([[tuple(p) for p in pts[::-1]]])
    return cs.extrude(2 * P["R"]).translate([0, 0, -P["R"]]).rotate([90, 0, 0])


def stowed_segments(P):
    sph = mf.Manifold.sphere(P["R"], SEG)
    ph = joint_phis(P)
    segs = []
    for i in range(P["n_seg"]):
        s = band(P, ph[i], ph[i + 1], P["R"] + 5.0, 0.0, P["arm_w"]) ^ sph
        if P["relief_deg"] > 0:
            if i > 0: s = s - relief_wedge(P, ph[i], +1)
            if i < P["n_seg"] - 1: s = s - relief_wedge(P, ph[i + 1], -1)
        segs.append(s)
    return segs


def arm(mode, P, segs=None):
    segs = segs or stowed_segments(P)
    q0, h0, _ = chain("ball", P)
    q, h, _ = chain(mode, P)
    return [segs[i].transform(xz_transform(h[i] - h0[i], q0[i], q[i])) for i in range(P["n_seg"])]


def place(m, k, P):
    return m.rotate([0, 0, 360.0 * k / P["n_arms"]])


def slot_cutter(P):
    g = P["slot_gap"]
    r_floor = P["R"] - max(P["arm_t_root"], P["arm_t_tip"]) - g
    gd = math.degrees(g / r_floor)          # end clearance measured at the slot floor
    ph = joint_phis(P)
    return band(P, ph[0] - gd, ph[-1] + gd, P["R"] + 8.0, g, P["arm_w"] + 2 * g, n=73)


def eye_solid(P):
    """Oval lens seated in arm 0's slot floor, its face following the floor eye_proud above it.
    Returns (eye, pocket cut into the body)."""
    phi = 90.0 + P["eye_el"]
    r_floor = P["R"] - thickness(P, phi) - P["slot_gap"]
    lens = mf.Manifold.sphere(1.0, 48).scale([P["eye_t"], P["eye_w"] / 2, P["eye_h"] / 2])
    lens = lens.translate([r_floor, 0, 0]).rotate([0, -P["eye_el"], 0])   # centred on the floor, eye_el above the equator
    above = band(P, P["root_deg"], P["root_deg"] + P["n_seg"] * P["seg_deg"], P["R"] + 8.0,
                 P["slot_gap"] - P["eye_proud"], P["arm_w"] + 2 * P["slot_gap"], n=73)
    return lens - above, lens


def verts(m):
    return np.asarray(m.to_mesh().vert_properties)[:, :3]


def wedge(phi, L=1000.0):
    """Solid of revolution holding every point whose polar angle from the bottom pole is below phi (deg)."""
    a = math.radians(phi)
    return mf.Manifold.revolve(mf.CrossSection([[(0, 0), (0, -L), (L * math.sin(a), -L * math.cos(a))]]), SEG)


def blade_points(Pa):
    """(r, z) of every vertex of one arm's free (blade) segments in propeller mode."""
    V = np.concatenate([verts(m) for m in arm("propeller", Pa)[Pa["prop_n_fixed"]:]])
    return np.stack([np.hypot(V[:, 0], V[:, 1]), V[:, 2]], 1)


def blade_envelope(Pa, gap):
    """The ring a rotor's blades sweep when it turns: the blade's (r, z) outline revolved about z, grown by gap."""
    cs = mf.CrossSection.hull_points(blade_points(Pa).tolist()).offset(gap, mf.JoinType.Round, 2.0, 24)
    return mf.Manifold.revolve(cs, SEG)


def seam_phis(P):
    """Polar angle of each seam: seam_margin_deg above the highest point of that rotor's blade that lies inside the sphere."""
    out = []
    for g in range(len(P["groups"])):
        Pa = arm_p(P, g)
        u = mf.Manifold()
        for m in arm("propeller", Pa)[Pa["prop_n_fixed"]:]:
            u += m
        V = verts(u ^ mf.Manifold.sphere(P["R"], SEG))           # the part of the blade that is inside the sphere
        top = Pa["root_deg"] + Pa["prop_n_fixed"] * Pa["seg_deg"]   # the exit hinge, where the blade leaves the skin
        if len(V): top = max(top, float(np.degrees(np.arctan2(np.hypot(V[:, 0], V[:, 1]), -V[:, 2])).max()))
        out.append(top + P["seam_margin_deg"])
    return out


ROTOR_PART = {0: "body_lower", 1: "body_mid"}


def body(P):
    """Body parts with the slots and the eye pocket cut.  Returns (dict name -> Manifold, eye).
    split=False: one part, "shell".  split=True: "body_lower" (bottom cap, turns with group A), "body_mid" (band, turns
    with group B the other way) and "body_upper" (fixed, with the eye and the central mast).  The fixed parts are cut
    clear of the ring each rotor's blades sweep."""
    s = mf.Manifold.sphere(P["R"], SEG)
    for k in range(P["n_arms"]):
        s -= place(slot_cutter(arm_p(P, group_of(P, k))), k, P)
    eye, pocket = eye_solid(arm_p(P, 0))
    s -= pocket
    if not P["split"]:
        return {"shell": s}, eye
    ph = seam_phis(P); g = P["seam_gap_deg"] / 2
    z0, z1 = P["mast_z"]
    mast = mf.Manifold.cylinder(z1 - z0, P["mast_r"], P["mast_r"], 48).translate([0, 0, z0])
    bore = mf.Manifold.cylinder(z1 - z0 + 2, P["mast_r"] + P["mast_gap"], P["mast_r"] + P["mast_gap"], 48).translate([0, 0, z0 - 1])
    s = s - mf.Manifold.sphere(P["core_r"], 64)
    env = [blade_envelope(arm_p(P, gi), P["slot_gap"]) for gi in range(2)]
    lower = (s ^ wedge(ph[0] - g)) - bore                           # the mast runs in a bore in the bottom cap
    mid = ((s ^ wedge(ph[1] - g)) - wedge(ph[0] + g)) - env[0]
    upper = ((s - wedge(ph[1] + g)) - env[0] - env[1]) + mast       # the mast is part of the fixed body
    return {"body_lower": lower, "body_mid": mid, "body_upper": upper}, eye


def body_parts(A):
    return [m for n, m in A.items() if n.startswith(("shell", "body_"))]


def assembly(mode, P, segs=None, shell=None):
    """Dict of named posed parts.  Arm parts are named arm{k}_seg{i:02d}.  segs: {group: stowed segments}."""
    validate(P)
    if shell is None:
        shell = body(P)
    parts = dict(shell[0]); parts["eye"] = shell[1]
    turn = {}
    if mode == "propeller" and P["split"]:
        turn = {0: P["prop_view_deg"], 1: -P["prop_view_deg"]}
        for gi, n in ROTOR_PART.items():
            parts[n] = parts[n].rotate([0, 0, turn[gi]])
    posed = {gi: arm(mode, arm_p(P, gi), (segs or {}).get(gi)) for gi in range(len(P["groups"]))}
    for k in range(P["n_arms"]):
        gi = group_of(P, k)
        for i, m in enumerate(posed[gi]):
            parts[f"arm{k}_seg{i:02d}"] = place(m, k, P).rotate([0, 0, turn.get(gi, 0.0)])
    return parts


def arm_parts(A, k):
    return [m for n, m in sorted(A.items()) if n.startswith(f"arm{k}_")]


# ------------------------------------------------------------------ numbers from the geometry
def leg_metrics(P, A):
    feet = []; zmins = []
    for k in range(P["n_arms"]):
        V = np.concatenate([verts(m) for m in arm_parts(A, k)])
        zk = float(V[:, 2].min()); zmins.append(zk)
        near = V[V[:, 2] < zk + 0.5]
        feet.append(near[:, :2].mean(0))
    feet = np.array(feet); zmin = min(zmins)
    rc = np.hypot(feet[:, 0], feet[:, 1])
    # tip-over margin: distance from the centre (centre of mass over the ball's centre) to the nearest edge of the feet polygon
    ang = np.arctan2(feet[:, 1], feet[:, 0]); poly = feet[np.argsort(ang)]
    margin = min(abs((b - a)[0] * (-a)[1] - (b - a)[1] * (-a)[0]) / np.linalg.norm(b - a) for a, b in zip(poly, np.roll(poly, -1, 0))) if len(poly) >= 3 else 0.0
    clear = -zmin - P["R"]
    Vall = np.concatenate([verts(m) for n, m in A.items() if n.startswith("arm")])
    return dict(leg_lowest_z_mm=round(zmin, 2), leg_feet_level_spread_mm=round(max(zmins) - zmin, 1),
                leg_ground_clearance_mm=round(clear, 1), leg_ground_clearance_over_R=round(clear / P["R"], 2),
                leg_foot_circle_radius_mm=round(float(rc.mean()), 1), leg_foot_circle_radius_over_R=round(float(rc.mean()) / P["R"], 2),
                leg_foot_radius_by_arm_mm=[round(float(x), 1) for x in rc],
                leg_tip_margin_mm=round(float(margin), 1),
                leg_tip_angle_deg=round(math.degrees(math.atan2(margin, P["R"] + clear)), 1),
                leg_max_reach_radius_mm=round(float(np.hypot(Vall[:, 0], Vall[:, 1]).max()), 1))


def numbers(P):
    validate(P)
    G = range(len(P["groups"])); Pa = {g: arm_p(P, g) for g in G}
    segs = {g: stowed_segments(Pa[g]) for g in G}; shell = body(P)
    A = {m: assembly(m, P, segs, shell) for m in MODES}
    out = {"params": dict(P)}
    q, h, L = chain("ball", Pa[0])
    out["segment_chord_mm"] = round(L, 1)
    out["arm_length_mm"] = round(L * P["n_seg"], 1)
    out["arm_length_over_R"] = round(L * P["n_seg"] / P["R"], 2)
    out["ball_diameter_mm"] = 2 * P["R"]
    out["tip_from_top_pole_deg"] = round(180 - joint_phis(Pa[0])[-1], 1)
    Vb = np.concatenate([verts(m) for n, m in A["ball"].items()])
    out["ball_max_radius_minus_R_mm"] = round(float(np.linalg.norm(Vb, axis=1).max() - P["R"]), 3)
    if P["split"]:
        out["seam_phi_deg"] = [round(x, 1) for x in seam_phis(P)]
        out["seam_z_mm"] = [round(-P["R"] * math.cos(math.radians(x)), 1) for x in out["seam_phi_deg"]]
    # each group (rotor)
    rot = []
    for g in G:
        Pg = Pa[g]; nP = Pg["prop_n_fixed"]
        qp, _, _ = chain("propeller", Pg); qb, _, _ = chain("ball", Pg)
        rz = blade_points(Pg)
        rot.append(dict(group="AB"[g], arms=[k for k in range(P["n_arms"]) if group_of(P, k) == g],
                        carried_by=ROTOR_PART[g] if P["split"] else "shell",
                        root_phi_deg=Pg["root_deg"], n_seg=Pg["n_seg"], arm_length_mm=round(L * Pg["n_seg"], 1),
                        root_ring_radius_mm=round(float(qb[0][0]), 1), root_ring_z_mm=round(float(qb[0][1]), 1),
                        exit_phi_deg=round(joint_phis(Pg)[nP], 1), blade_root_radius_mm=round(float(qp[nP][0]), 1),
                        blade_tip_radius_mm=round(float(rz[:, 0].max()), 1), blade_length_mm=round(L * (Pg["n_seg"] - nP), 1),
                        blade_z_range_mm=[round(float(rz[:, 1].min()), 1), round(float(rz[:, 1].max()), 1)],
                        joint_bend_deg={m: [round(b, 1) for b in joint_bends(m, Pg)] for m in MODES}))
    out["rotors"] = rot
    out["propeller_diameter_mm"] = round(2 * max(r["blade_tip_radius_mm"] for r in rot), 1)
    out["propeller_blade_length_mm"] = rot[0]["blade_length_mm"]
    if len(rot) > 1:
        out["rotor_spacing_mm"] = round(float(np.mean(rot[1]["blade_z_range_mm"]) - np.mean(rot[0]["blade_z_range_mm"])), 1)
    out.update(leg_metrics(P, A["leg"]))
    jb = [b for r in rot for v in r["joint_bend_deg"].values() for b in v]
    out["joint_min_bend_deg"] = min(jb)
    out["joint_max_bend_deg"] = fold_max(P)
    # slots and interior
    sph = mf.Manifold.sphere(P["R"], SEG)
    slots = mf.Manifold()
    for k in range(P["n_arms"]):
        slots += place(slot_cutter(Pa[group_of(P, k)]), k, P)
    out["slot_volume_share"] = round((sph ^ slots).volume() / sph.volume(), 3)
    out["slot_surface_share"] = round(sum((P["arm_w"] + 2 * P["slot_gap"]) * math.radians(Pa[group_of(P, k)]["n_seg"] * P["seg_deg"]) * P["R"] for k in range(P["n_arms"])) / (4 * math.pi * P["R"] ** 2), 3)
    out["slot_depth_mm"] = [P["arm_t_root"] + P["slot_gap"], P["arm_t_tip"] + P["slot_gap"]]
    core = P["R"] - max(P["arm_t_root"], P["arm_t_tip"]) - P["slot_gap"] - P["wall"]
    out["interior_clear_sphere_radius_mm"] = round(core, 1)
    out["interior_clear_sphere_volume_l"] = round(4 / 3 * math.pi * core ** 3 / 1e6, 2)
    cav = mf.Manifold.sphere(P["R"] - P["wall"], SEG)
    grown = mf.Manifold()
    for k in range(P["n_arms"]):
        grown += place(slot_cutter(dict(Pa[group_of(P, k)], slot_gap=P["slot_gap"] + P["wall"])), k, P)
    out["interior_cavity_volume_l"] = round((cav - grown).volume() / 1e6, 2)
    return out, A


# ------------------------------------------------------------------ export
def mesh_of(m):
    me = m.to_mesh()
    import trimesh
    return trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts), process=False)


def export(P, out_dir, A, assemblies=False):
    import trimesh
    d = os.path.join(out_dir, "cephalo3_stl"); os.makedirs(d, exist_ok=True)
    for f in os.listdir(d):
        if f.endswith(".stl"):
            os.remove(os.path.join(d, f))
    parts = []
    for n, m in A["ball"].items():
        if n.startswith(("shell", "body_")) or n == "eye":
            mesh_of(m).export(os.path.join(d, f"{n}.stl"))
            parts.append(dict(name=f"{n}.stl", count=1, volume_mm3=round(m.volume(), 1)))
    for g in range(len(P["groups"])):
        Pg = arm_p(P, g); cnt = sum(group_of(P, k) == g for k in range(P["n_arms"]))
        q0, h0, _ = chain("ball", Pg)
        for i, sgm in enumerate(stowed_segments(Pg)):
            # each segment in its own frame: root joint at the origin, chord along +x
            loc = sgm.transform(xz_transform(-h0[i], q0[i], (0.0, 0.0)))
            name = f"arm_{'AB'[g]}_segment_{i:02d}_x{cnt}.stl"
            mesh_of(loc).export(os.path.join(d, name))
            parts.append(dict(name=name, count=cnt, volume_mm3=round(sgm.volume(), 1)))
    if assemblies:
        for mode in MODES:
            trimesh.util.concatenate([mesh_of(m) for m in A[mode].values()]).export(os.path.join(d, f"assembly_{mode}.stl"))
    return parts


def main(P, out, assemblies=False):
    N, A = numbers(P)
    N["parts"] = export(P, out, A, assemblies)
    with open(os.path.join(out, "cephalo3_mockup.json"), "w") as f:
        json.dump(N, f, indent=1)
    for k, v in N.items():
        if k not in ("params", "parts", "rotors"):
            print(f"{k:36s} {v}")
    for r in N["rotors"]:
        print({k: v for k, v in r.items() if k != "joint_bend_deg"})
    return N


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=HERE)
    ap.add_argument("--assemblies", action="store_true", help="also write assembly_<mode>.stl (about 0.8 MB each)")
    a = ap.parse_args()
    main(P, a.out, a.assemblies)
