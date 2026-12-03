"""Cephalo-3 concept mockup, from Forest's hand sketch "Cephalo-3 mockup" of 2026-12-03 (cephalo3_sketch.jpg).

A spherical body with one eye.  n_arms segmented arms lie flush in meridian slots.  Each arm is rooted on a ring near
the bottom of the ball and runs up its slot; its free tip stops short of the top, so the top cap carries no arm.  The eye
sits on the floor of the front arm's slot, above the equator, and is covered by that arm in ball mode.  Three modes, as on
the sketch:
  ball       every arm in its slot: a ball that can roll
  propeller  the upper part of each arm swings out of its slot a little below the equator and stands out level; the
             root segments stay in the slot (Forest 2026-12-03: "whole arm spins", i.e. the arm is the rotor blade;
             how it is spun is not drawn, see cephalo3-concept.md)
  leg        the arms swing out of their slots from the root and curve out and down to feet below the ball

Each segment is a slice of the spherical shell (so the stowed arm is flush with the sphere) and is posed rigidly.  Every
hinge is on the outer skin at a segment boundary, with its axis normal to the arm's meridian plane, so a joint can open
outward freely but cannot close tighter than the stowed curl.  No hinge hardware, drive, hub or battery is drawn.

Frame (mm): origin at the sphere centre, +z up, arm k in the plane at azimuth 360 k / n_arms (arm 0 on +x, the front).
Angles along an arm's meridian are polar angles measured from the BOTTOM pole ("phi").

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
    arm_w=40.0,                 # arm width (parallel-sided strip)
    arm_t_root=25.0, arm_t_tip=13.0,   # radial thickness at the root and at the tip (the sketch draws the arm thinning)
    slot_gap=1.5,               # clearance between arm and slot on every side
    wall=2.0,                   # body wall under the slot floor, for the interior-volume figures only
    # propeller mode: segments that stay in the slot (sketch: four root segments stay, the rest stand out level)
    prop_n_fixed=4,
    # leg mode: segments that stay in the slot, angle of the first free segment below the horizontal, and the extra
    # downward turn at each following joint (chosen to match the standing inset: ball about 1 R up, feet about 1.3 R out)
    leg_n_fixed=2, leg_first_deg=40.0, leg_turn_deg=10.0,
    # eye: an upright oval on the slot floor of arm 0, eye_el above the equator
    eye_el=13.0, eye_w=27.0, eye_h=50.0, eye_t=6.0, eye_proud=0.5,
)
MODES = ("ball", "propeller", "leg")


# ------------------------------------------------------------------ validation
def validate(P):
    err = []
    if P["n_arms"] < 1: err.append("n_arms >= 1")
    if not (0 < P["root_deg"] < 90): err.append("0 < root_deg < 90")
    tip = P["root_deg"] + P["n_seg"] * P["seg_deg"]
    if tip > 180 - P["root_deg"]: err.append("the tip must stop as far from the top pole as the root is from the bottom (root_deg + n_seg seg_deg <= 180 - root_deg)")
    if not (0 <= P["prop_n_fixed"] < P["n_seg"]): err.append("0 <= prop_n_fixed < n_seg")
    if not (0 <= P["leg_n_fixed"] < P["n_seg"]): err.append("0 <= leg_n_fixed < n_seg")
    if P["leg_turn_deg"] < 0: err.append("leg_turn_deg >= 0 (a joint cannot close tighter than the stowed curl)")
    if max(P["arm_t_root"], P["arm_t_tip"]) + P["slot_gap"] + P["wall"] >= P["R"]: err.append("arm_t + slot_gap + wall < R")
    if not (P["root_deg"] < 90 + P["eye_el"] < tip): err.append("the eye must lie on arm 0's slot floor")
    if P["eye_proud"] >= P["slot_gap"]: err.append("eye_proud < slot_gap (the stowed arm would hit the eye)")
    if err:
        raise ValueError("cephalo3 parameters: " + "; ".join(err))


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
        return h0[:n] + [-(P["leg_first_deg"] + i * P["leg_turn_deg"]) for i in range(P["n_seg"] - n)]
    raise ValueError(mode)


def chain(mode, P):
    """Joint positions (n_seg + 1, 2) in the meridian plane and segment headings.  Joints are on the outer skin."""
    L = 2 * P["R"] * math.sin(math.radians(P["seg_deg"]) / 2)
    h = headings(mode, P)
    q = [sk(P, P["root_deg"])]
    for a in h:
        q.append(q[-1] + L * np.array([math.cos(math.radians(a)), math.sin(math.radians(a))]))
    return np.array(q), h, L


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


def stowed_segments(P):
    sph = mf.Manifold.sphere(P["R"], SEG)
    ph = joint_phis(P)
    return [band(P, ph[i], ph[i + 1], P["R"] + 5.0, 0.0, P["arm_w"]) ^ sph for i in range(P["n_seg"])]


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


def body(P):
    s = mf.Manifold.sphere(P["R"], SEG)
    cut = slot_cutter(P)
    for k in range(P["n_arms"]):
        s -= place(cut, k, P)
    eye, pocket = eye_solid(P)
    return s - pocket, eye


def assembly(mode, P, segs=None, shell=None):
    """Dict of named posed parts.  Arm parts are named arm{k}_seg{i:02d}."""
    validate(P)
    if shell is None:
        shell = body(P)
    parts = {"shell": shell[0], "eye": shell[1]}
    posed = arm(mode, P, segs)
    for k in range(P["n_arms"]):
        for i, g in enumerate(posed):
            parts[f"arm{k}_seg{i:02d}"] = place(g, k, P)
    return parts


# ------------------------------------------------------------------ numbers from the geometry
def verts(m):
    return np.asarray(m.to_mesh().vert_properties)[:, :3]


def leg_metrics(P, A):
    V = np.concatenate([verts(m) for n, m in A.items() if n.startswith("arm0_")])
    zmin = float(V[:, 2].min())
    near = V[V[:, 2] < zmin + 0.5]
    rc = float(np.hypot(near[:, 0], near[:, 1]).mean())                 # centre of the contact patch, arm 0
    n = P["n_arms"]
    margin = rc * math.cos(math.pi / n) if n >= 3 else 0.0             # centre of mass over the centre of the ball
    clear = -zmin - P["R"]
    return dict(leg_lowest_z_mm=round(zmin, 2), leg_ground_clearance_mm=round(clear, 1),
                leg_ground_clearance_over_R=round(clear / P["R"], 2),
                leg_foot_circle_radius_mm=round(rc, 1), leg_foot_circle_radius_over_R=round(rc / P["R"], 2),
                leg_neighbour_foot_spacing_mm=round(2 * rc * math.sin(math.pi / n), 1) if n >= 2 else None,
                leg_tip_margin_mm=round(margin, 1),
                leg_tip_angle_deg=round(math.degrees(math.atan2(margin, P["R"] + clear)), 1),
                leg_max_reach_radius_mm=round(float(np.hypot(V[:, 0], V[:, 1]).max()), 1))


def numbers(P):
    validate(P)
    segs = stowed_segments(P); shell = body(P)
    A = {m: assembly(m, P, segs, shell) for m in MODES}
    q, h, L = chain("ball", P)
    out = {"params": dict(P)}
    out["segment_chord_mm"] = round(L, 1)
    out["arm_length_mm"] = round(L * P["n_seg"], 1)
    out["arm_length_over_R"] = round(L * P["n_seg"] / P["R"], 2)
    out["ball_diameter_mm"] = 2 * P["R"]
    out["root_ring_radius_mm"] = round(float(q[0][0]), 1)
    out["root_ring_z_mm"] = round(float(q[0][1]), 1)
    out["tip_from_top_pole_deg"] = round(180 - joint_phis(P)[-1], 1)
    # ball mode: how round is it
    Vb = np.concatenate([verts(m) for n, m in A["ball"].items()])
    rb = np.linalg.norm(Vb, axis=1)
    out["ball_max_radius_minus_R_mm"] = round(float(rb.max() - P["R"]), 3)
    # propeller mode
    qp, hp, _ = chain("propeller", P)
    nP = P["prop_n_fixed"]
    Vp = np.concatenate([verts(A["propeller"][f"arm0_seg{i:02d}"]) for i in range(nP, P["n_seg"])])
    out["propeller_exit_phi_deg"] = round(joint_phis(P)[nP], 1)
    out["propeller_blade_root_radius_mm"] = round(float(qp[nP][0]), 1)
    out["propeller_blade_tip_radius_mm"] = round(float(np.hypot(Vp[:, 0], Vp[:, 1]).max()), 1)
    out["propeller_diameter_mm"] = round(2 * out["propeller_blade_tip_radius_mm"], 1)
    out["propeller_blade_length_mm"] = round(L * (P["n_seg"] - nP), 1)
    out["propeller_blade_z_range_mm"] = [round(float(Vp[:, 2].min()), 1), round(float(Vp[:, 2].max()), 1)]
    out["propeller_blade_root_z_over_R"] = round(float(qp[nP][1]) / P["R"], 2)
    # leg mode
    out.update(leg_metrics(P, A["leg"]))
    # joints: bend in each mode and travel from stowed
    jb = {m: [round(b, 1) for b in joint_bends(m, P)] for m in MODES}
    out["joint_bend_deg"] = jb
    trav = [max(abs(jb[m][j] - jb["ball"][j]) for m in MODES) for j in range(P["n_seg"])]
    out["joint_travel_from_stowed_deg"] = [round(t, 1) for t in trav]
    out["joint_min_bend_deg"] = min(min(v) for v in jb.values())
    out["joint_max_bend_deg"] = P["seg_deg"]
    # slots and interior
    sph = mf.Manifold.sphere(P["R"], SEG)
    slots = mf.Manifold()
    for k in range(P["n_arms"]):
        slots += place(slot_cutter(P), k, P)
    out["slot_volume_share"] = round((sph ^ slots).volume() / sph.volume(), 3)
    out["slot_surface_share"] = round(P["n_arms"] * (P["arm_w"] + 2 * P["slot_gap"]) * math.radians(P["n_seg"] * P["seg_deg"]) * P["R"] / (4 * math.pi * P["R"] ** 2), 3)
    out["slot_depth_mm"] = [P["arm_t_root"] + P["slot_gap"], P["arm_t_tip"] + P["slot_gap"]]
    core = P["R"] - max(P["arm_t_root"], P["arm_t_tip"]) - P["slot_gap"] - P["wall"]
    out["interior_clear_sphere_radius_mm"] = round(core, 1)
    out["interior_clear_sphere_volume_l"] = round(4 / 3 * math.pi * core ** 3 / 1e6, 2)
    cav = mf.Manifold.sphere(P["R"] - P["wall"], SEG)
    grown = mf.Manifold()
    Pg = dict(P, slot_gap=P["slot_gap"] + P["wall"])
    for k in range(P["n_arms"]):
        grown += place(slot_cutter(Pg), k, P)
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
    mesh_of(A["ball"]["shell"]).export(os.path.join(d, "shell.stl"))
    mesh_of(A["ball"]["eye"]).export(os.path.join(d, "eye.stl"))
    parts = []
    q0, h0, _ = chain("ball", P)
    for i, s in enumerate(stowed_segments(P)):
        # each segment in its own frame: root joint at the origin, chord along +x
        loc = s.transform(xz_transform(-h0[i], q0[i], (0.0, 0.0)))
        name = f"arm_segment_{i:02d}_x{P['n_arms']}.stl"
        mesh_of(loc).export(os.path.join(d, name))
        parts.append(dict(name=name, count=P["n_arms"], volume_mm3=round(s.volume(), 1)))
    if assemblies:
        for mode in MODES:
            trimesh.util.concatenate([mesh_of(m) for m in A[mode].values()]).export(os.path.join(d, f"assembly_{mode}.stl"))
    parts = [dict(name="shell.stl", count=1, volume_mm3=round(A["ball"]["shell"].volume(), 1)),
             dict(name="eye.stl", count=1, volume_mm3=round(A["ball"]["eye"].volume(), 1))] + parts
    return parts


def main(P, out, assemblies=False):
    N, A = numbers(P)
    N["parts"] = export(P, out, A, assemblies)
    with open(os.path.join(out, "cephalo3_mockup.json"), "w") as f:
        json.dump(N, f, indent=1)
    for k, v in N.items():
        if k not in ("params", "parts", "joint_bend_deg"):
            print(f"{k:36s} {v}")
    return N


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=HERE)
    ap.add_argument("--assemblies", action="store_true", help="also write assembly_<mode>.stl (about 0.8 MB each)")
    a = ap.parse_args()
    main(P, a.out, a.assemblies)
