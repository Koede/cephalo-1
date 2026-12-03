"""Cephalo-3 concept mockup, first pass from Forest's sketch of 2026-12-03 ("Cephalo-3 mockup").

A spherical body with one eye.  N_ARMS segmented arms are rooted at the top pole and lie in meridian slots, flush with
the sphere.  Three modes, as on the sketch:
  ball       every arm in its slot: a plain sphere that can roll
  propeller  each arm leaves its slot at the equator and points straight out, level
  leg        each arm leaves its slot at the equator and curls out and down to a foot below the sphere

Every dimension here is a placeholder chosen to match the proportions of the sketch (see cephalo3-concept.md).  Each arm
bends in its own meridian plane only: one hinge axis per joint, all parallel.  No drive, servo or winch is drawn.

Frame (mm): origin at the sphere centre, +z up, arm k in the plane at azimuth 360 k / N_ARMS, eye at EYE_AZ.
python3 cephalo3_mockup.py -> cephalo3_mockup.json, cephalo3_stl/, cephalo3_<mode>.png, cephalo3_modes.png
"""
import os, sys, json, math
import numpy as np
import manifold3d as mf

HERE = os.path.dirname(os.path.abspath(__file__))
SEG = 96

P = dict(
    R=150.0,                 # sphere radius
    n_arms=4,                # sketch shows three slots on the visible side and three to four legs
    root_deg=18.0,           # the arm roots sit on a hub ring this far from the top pole, so the arms do not meet at a point
    n_seg=8, seg_deg=18.0,   # segments per arm and the arc each one covers in its slot (18 + 8 x 18 = 162 deg from the pole)
    n_fixed=4,               # segments that stay in the slot in propeller and leg mode (18 + 4 x 18 = 90 deg: down to the equator)
    arm_w=40.0, arm_t=22.0,  # segment width (around the sphere) and thickness (radial)
    slot_gap=1.5,            # clearance between arm and slot
    hinge_r=5.0,             # hinge barrel radius (drawn only)
    eye_az=45.0, eye_el=18.0, eye_r=22.0,
    leg_bend=(-30.0, 10.0, 10.0, 10.0),   # leg mode: bend at each free joint, + = toward the body (deg)
)


def chain(bends, P=P):
    """Joint positions (r, z) and segment headings for one arm in its meridian plane.  The arm starts on the hub ring, root_deg from
    the top pole; bends[i] is the turn at joint i (i = 0 is the root), + = toward the body (the way the slot curves)."""
    L = 2 * P["R"] * math.sin(math.radians(P["seg_deg"]) / 2)          # chord of one segment on the sphere
    r0 = math.radians(P["root_deg"])
    r, z = P["R"] * math.sin(r0), P["R"] * math.cos(r0)
    pts = [(r, z)]; hd = []
    a = P["root_deg"]                                                         # heading below the horizontal, deg
    for b in bends:
        a += b
        r += L * math.cos(math.radians(a)); z -= L * math.sin(math.radians(a))
        pts.append((r, z)); hd.append(a)
    return np.array(pts), hd, L


def bends_for(mode, P=P):
    s = P["seg_deg"]
    slot = [s / 2] + [s] * (P["n_seg"] - 1)                            # chords of the circle
    nf = P["n_fixed"]
    if mode == "ball":
        return slot
    if mode == "propeller":
        return slot[:nf] + [-(P["root_deg"] + (nf - 0.5) * s)] + [0.0] * (P["n_seg"] - nf - 1)   # level from the equator outward
    if mode == "leg":
        return slot[:nf] + list(P["leg_bend"])
    raise ValueError(mode)


def segment(p0, p1, head, P=P, grow=0.0):
    """One segment as a box from joint p0 to p1 with its outer face on the chord, in the y = 0 plane (r = x)."""
    L = float(np.hypot(*(p1 - p0))); w, t = P["arm_w"] + 2 * grow, P["arm_t"] + grow
    b = mf.Manifold.cube([L + 2 * grow, w, t]).translate([-grow, -w / 2, -t])   # x along, z = 0 outer face, body side -z
    b += mf.Manifold.cylinder(P["arm_w"] + 2 * grow, P["hinge_r"] + grow, circular_segments=24).rotate([90, 0, 0]).translate([0, w / 2, -t / 2])
    return b.rotate([0, head, 0]).translate([p0[0], 0, p0[1]])


def arm(mode, P=P, grow=0.0):
    pts, hd, _ = chain(bends_for(mode, P), P)
    return [segment(pts[i], pts[i + 1], hd[i], P, grow) for i in range(len(hd))]


def body(P=P):
    """Sphere with the meridian slots cut by the stowed arms, plus the eye."""
    s = mf.Manifold.sphere(P["R"], SEG)
    cutter = mf.Manifold()
    for g in arm("ball", P, grow=P["slot_gap"]):
        cutter += g
    # open the slot to the outside: the chords sit just inside the sphere, so sweep the cutter outward a little
    cutter = cutter + cutter.scale([1.03, 1.0, 1.03])
    for k in range(P["n_arms"]):
        s -= cutter.rotate([0, 0, 360.0 * k / P["n_arms"]])
    eye = mf.Manifold.cylinder(8.0, P["eye_r"], circular_segments=48).rotate([0, 90, 0]).translate([P["R"] - 6.0, 0, 0])
    eye = eye.rotate([0, -P["eye_el"], 0]).rotate([0, 0, P["eye_az"]])
    return s - eye, eye ^ mf.Manifold.sphere(P["R"] + 1.5, SEG)


def assembly(mode, P=P):
    shell, eye = body(P)
    parts = {"shell": shell, "eye": eye}
    for k in range(P["n_arms"]):
        for i, g in enumerate(arm(mode, P)):
            parts[f"arm{k}_seg{i}"] = g.rotate([0, 0, 360.0 * k / P["n_arms"]])
    return parts


def numbers(P=P):
    out = {"params": P}
    _, _, L = chain(bends_for("ball", P), P)
    out["segment_length_mm"] = round(L, 1)
    out["arm_length_mm"] = round(L * P["n_seg"], 1)
    out["free_length_mm"] = round(L * (P["n_seg"] - P["n_fixed"]), 1)
    out["ball_diameter_mm"] = 2 * P["R"]
    pp, _, _ = chain(bends_for("propeller", P), P)
    out["propeller_span_mm"] = round(2 * pp[-1, 0], 1)
    out["propeller_arm_height_mm"] = round(float(pp[-1, 1]), 1)                 # tip z relative to the sphere centre
    pl, hl, _ = chain(bends_for("leg", P), P)
    foot_z = float(pl[:, 1].min())
    out["leg_foot_radius_mm"] = round(float(pl[-1, 0]), 1)
    out["leg_ground_clearance_mm"] = round(-foot_z - P["R"], 1)                 # sphere bottom above the feet
    out["leg_stance_width_mm"] = round(2 * float(pl[-1, 0]), 1)
    out["leg_max_reach_radius_mm"] = round(float(pl[:, 0].max()), 1)
    Lf = L * (P["n_seg"] - P["n_fixed"])
    out["leg_ground_clearance_max_mm"] = round(Lf - P["R"], 1)                  # free length hanging straight down from the equator
    out["slot_fraction_of_surface"] = round(P["n_arms"] * P["arm_w"] * math.radians(P["n_seg"] * P["seg_deg"]) * P["R"] / (4 * math.pi * P["R"] ** 2), 3)
    out["slot_depth_over_radius"] = round(P["arm_t"] / P["R"], 3)
    # arms meet at the pole: width available per arm at the first joint
    r1 = chain(bends_for("ball", P), P)[0][0, 0] - P["arm_t"] * math.cos(math.radians(P["root_deg"]))   # inner edge of the root
    out["arm_root_width_available_mm"] = round(2 * r1 * math.tan(math.pi / P["n_arms"]), 1)
    return out


if __name__ == "__main__":
    N = numbers()
    json.dump(N, open(os.path.join(HERE, "cephalo3_mockup.json"), "w"), indent=1)
    for k, v in N.items():
        if k != "params": print(f"{k:34s} {v}")
    os.makedirs(os.path.join(HERE, "cephalo3_stl"), exist_ok=True)
    import trimesh
    for mode in ("ball", "propeller", "leg"):
        A = assembly(mode)
        tot = mf.Manifold()
        for m in A.values(): tot += m
        me = tot.to_mesh()
        trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts)).export(os.path.join(HERE, "cephalo3_stl", f"cephalo3_{mode}.stl"))
        # stowed-arm check: do neighbouring arms or the shell overlap anything?
        if mode == "ball":
            arms = [mf.Manifold() for _ in range(P["n_arms"])]
            for n, m in A.items():
                if n.startswith("arm"): arms[int(n[3])] += m
            print("arm0 ^ arm1 volume mm3:", round((arms[0] ^ arms[1]).volume(), 1), "| arm0 ^ shell:", round((arms[0] ^ A["shell"]).volume(), 1))
