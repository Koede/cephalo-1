"""Cord channels cut into copies of the segment solids, wall checks, and the cord path for the MuJoCo model.

The cord (one per arm, Dyneema-class braid, 1.0 mm [assumed spec]) runs on the PALM side of every knuckle in a straight Ø1.6 channel
at y = 0 in each segment.  Where it crosses a hinge it passes around the palm side of the barrel at lever l (knuckle 9.0 mm, swing hinge
barrel radius + 0.9 mm).  The channel is straight between the face points of two neighbouring joints; wall thickness is measured on
the solid (distance from the channel axis to the nearest surface of the uncut segment, minus the channel radius).

python3 arms_cad.py -> stl/*.stl, cord_paths.json, cad_out.txt
"""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import manifold3d as mf
import trimesh
import arms_common as AC

C = AC.C; R = AC.R
CH_D = 1.6               # channel diameter mm
CORD_D = 1.0             # cord diameter mm [assumed]
WALL_MIN = 1.2           # mm
KNUCKLE_LEVER = 10.5     # mm below the pin axis on the palm side [calc: socket radius 8.3 + channel radius 0.8 + web 1.4]
SWING_CLEAR = 0.9
EXT = 3.0                # channel runs this far through each face so it opens into the joint gap
END_SKIP = 4.0           # wall is not checked this close to the faces (the channel opens into the joint)

# which joints the cord crosses, per arm (first moving joint ... last cord joint) -- set by the wall check below
CORD_LAST = {"A": 6, "B": 4}
CORD_FIRST = {"A": 2, "B": 0}


def frame(phi):
    a = math.radians(phi)
    return np.array([math.cos(a), math.sin(a)]), np.array([-math.sin(a), math.cos(a)])      # along-arm t, palm normal n (toward the sphere centre)


def lever_of(g, j):
    info = AC.group(g)[2][j]; kd = info["kind"]
    if kd == "knuckle": return KNUCKLE_LEVER
    if kd == "swing": return AC.J["kinds"][kd]["rb"] + SWING_CLEAR
    if kd == "leg_swing": return AC.J["kinds"][kd]["rb"] + 0.5          # cord rides in a groove on the 15 mm barrel, 0.5 mm above it
    if kd == "body": return AC.J["kinds"]["body"]["rb"] + SWING_CLEAR            # proud root hinge: ear radius 3 mm
    return None


def cord_points(g):
    """Face points P_j (x, z) of the cord at every cord joint j of arm g, stowed frame, plus the pin and frame vectors."""
    Pa = AC.arm_params(g); ph = C.joint_phis(Pa); pins = AC.pins(g)
    out = {}
    for j in range(CORD_FIRST[g], CORD_LAST[g] + 1):
        t, n = frame(ph[j]); l = lever_of(g, j)
        out[j] = dict(j=j, phi=ph[j], pin=pins[j], t=t, n=n, lever=l, P=pins[j] + l * n)
    return out


def cylinder_between(p0, p1, r, y=0.0):
    """Manifold cylinder of radius r along the segment p0 -> p1 in the x-z plane at height y (mm)."""
    p0 = np.asarray(p0, float); p1 = np.asarray(p1, float)
    L = np.linalg.norm(p1 - p0); d = (p1 - p0) / L
    alpha = math.degrees(math.atan2(d[1], d[0]))
    cyl = mf.Manifold.cylinder(L, r, r, 24).rotate([0, 90, 0]).rotate([0, -alpha, 0])
    return cyl.translate([p0[0], y, p0[1]])


def channel_axis(g, i, cps):
    """Straight channel of segment i: from the cord point at joint i to the one at joint i+1, extended EXT mm through each face.
    Returns (p_start, p_end) or None if segment i is not crossed by the cord."""
    if i not in cps or (i + 1) not in cps:
        return None
    a = cps[i]["P"]; b = cps[i + 1]["P"]
    d = (b - a) / np.linalg.norm(b - a)
    return a - EXT * d, b + EXT * d


def signed_distance(mesh, pts):
    """Signed distance (+ inside) with no rtree: brute-force closest point plus a parity ray cast (Moller-Trumbore)."""
    _, dist, _ = trimesh.proximity.closest_point_naive(mesh, pts)
    tri = mesh.triangles                                  # (m, 3, 3)
    d = np.array([0.5773, 0.3711, 0.7316]); d = d / np.linalg.norm(d)
    inside = np.zeros(len(pts), bool)
    v0 = tri[:, 0]; e1 = tri[:, 1] - v0; e2 = tri[:, 2] - v0
    h = np.cross(d, e2); a = np.einsum("ij,ij->i", e1, h)
    ok = np.abs(a) > 1e-12
    for k, p in enumerate(pts):
        s_ = p - v0
        u = np.einsum("ij,ij->i", s_, h) / np.where(ok, a, 1.0)
        q = np.cross(s_, e1)
        v = (q @ d) / np.where(ok, a, 1.0)
        t = np.einsum("ij,ij->i", e2, q) / np.where(ok, a, 1.0)
        hit = ok & (u >= 0) & (v >= 0) & (u + v <= 1) & (t > 1e-9)
        inside[k] = (hit.sum() % 2) == 1
    return np.where(inside, dist, -dist)


def wall_analytic(g, p0, p1, r, n=80):
    """Wall to the sphere skin and to the palm (inner) face along the channel axis, analytic: the slice is an annular sector."""
    Pa = AC.arm_params(g)
    pts = np.linspace(p0, p1, n)
    rho = np.hypot(pts[:, 0], pts[:, 1])
    phi = np.degrees(np.arctan2(pts[:, 0], -pts[:, 1]))
    t = np.array([C.thickness(Pa, p) for p in phi])
    outer = R - rho - r
    inner = rho - (R - t) - r
    return float(outer.min()), float(inner.min())


def wall_along(seg_mesh, p0, p1, r, n=60, skip=END_SKIP):
    """Wall (mm) along the channel axis: signed distance of sample points to the uncut segment surface, minus the channel radius.
    Points outside the solid (inside a joint gap) are not counted.  Returns (min wall, list of (s, wall))."""
    pts2 = np.linspace(p0, p1, n)
    L = np.linalg.norm(np.asarray(p1) - np.asarray(p0))
    pts = np.stack([pts2[:, 0], np.zeros(n), pts2[:, 1]], 1)
    sd = signed_distance(seg_mesh, pts)          # + inside
    s = np.linspace(0, L, n)
    ok = (s > skip) & (s < L - skip) & (sd > 0)
    w = sd - r
    if not ok.any():
        return None, []
    return float(w[ok].min()), [(float(a), float(b)) for a, b in zip(s[ok], w[ok])]


def run(out_dir=HERE):
    os.makedirs(os.path.join(out_dir, "stl"), exist_ok=True)
    lines = []; res = {}

    def P(s=""):
        lines.append(s); print(s)
    P("Cord channels and wall checks (Ø%.1f channel, cord Ø%.1f, wall limit %.1f mm), relief %.1f deg" % (CH_D, CORD_D, WALL_MIN, AC.J["relief_deg"]))
    for g in "AB":
        segs, hw, info, H = AC.group(g)
        cps = cord_points(g)
        P(f"\nArm {g}: cord joints {sorted(cps)}")
        arm = dict(group=g, joints={}, segments={})
        for j, c in cps.items():
            arm["joints"][j] = dict(kind=info[j]["kind"], lever_mm=c["lever"], pin=[float(c["pin"][0]), float(c["pin"][1])], P=[float(c["P"][0]), float(c["P"][1])],
                                    t=[float(x) for x in c["t"]], n=[float(x) for x in c["n"]])
        for i, s in enumerate(segs):
            ax = channel_axis(g, i, cps)
            tm = AC.mesh_of(s)
            cut = s
            row = dict(i=i, channel=None, wall_min_mm=None, hw_overlap_mm3=None)
            if ax is not None:
                p0, p1 = ax
                ch = cylinder_between(p0, p1, CH_D / 2)
                w_out, w_in = wall_analytic(g, p0, p1, CH_D / 2)
                w = min(w_out, w_in)
                hwv = 0.0
                for h in hw:
                    hwv = max(hwv, (h["solid"] ^ ch).volume())
                cut = s - ch
                row.update(channel=[[float(x) for x in p0], [float(x) for x in p1]], wall_min_mm=w, wall_skin_mm=w_out, wall_palm_mm=w_in, hw_overlap_mm3=hwv,
                           length_mm=float(np.linalg.norm(p1 - p0)), pieces=len(cut.decompose()))
                P(f"  seg {i:2d}: channel {np.linalg.norm(p1 - p0):5.1f} mm, wall to skin {w_out:.2f} mm, to palm face {w_in:.2f} mm, "
                  f"overlap with pins/bushes {hwv:.3f} mm3, pieces {row['pieces']}")
            arm["segments"][i] = row
            AC.mesh_of(cut).export(os.path.join(out_dir, "stl", f"arm_{g}_seg{i:02d}_cord.stl"))
        res[g] = arm
        # thinnest wall beyond the last cord joint: why the cord stops there
        j2 = CORD_LAST[g] + 1
        if j2 < len(segs):
            t, n = frame(C.joint_phis(AC.arm_params(g))[j2]); p = AC.pins(g)[j2]
            thick = AC.seg_thickness(g, C.joint_phis(AC.arm_params(g))[j2])
            e = AC.J["kinds"][info[j2]["kind"]]["e"]
            avail = thick - e - KNUCKLE_LEVER - CH_D / 2
            sag = (R - e - KNUCKLE_LEVER) * (1 - math.cos(math.radians(AC.arm_params(g)["seg_deg"] / 2)))
            P(f"  next joint {j2}: thickness {thick:.1f} mm, wall left under a lever-{KNUCKLE_LEVER:g} channel {avail - sag:.2f} mm (limit {WALL_MIN}) -> the cord ends at the joint before it")
            arm["next_joint_wall_mm"] = avail - sag
    # cord length in each mode: hand calc, sum of lever x turn at every joint the cord crosses (from this work's deltas)
    for g in "AB":
        cps = cord_points(g)
        P(f"\nArm {g} cord length change from the stowed pose, hand calc (lever x delta):")
        arm = res[g]; arm["cord_dL_mm"] = {}
        for mode in ("ball", "propeller", "leg"):
            d = AC.deltas_mine(g, mode)
            dL = sum(-cps[j]["lever"] * math.radians(d[j]) for j in cps)          # negative delta = opening = cord path lengthens
            arm["cord_dL_mm"][mode] = float(dL)
            P(f"  {mode:9s}: {dL:6.1f} mm")
    json.dump(res, open(os.path.join(out_dir, "cord_paths.json"), "w"), indent=1, default=float)
    open(os.path.join(out_dir, "cad_out.txt"), "w").write("\n".join(lines) + "\n")
    return res


if __name__ == "__main__":
    run()
