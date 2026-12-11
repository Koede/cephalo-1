"""G1: wedge (lune) geometry on the R=150 sphere, pole contact, hollow printed shell estimate."""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/geom")
from geom_lib import *

res = {"R_mm": R, "tags": "[CAD]=manifold3d mesh (256-seg sphere, inscribed so ~0.04 pct low), [calc]=closed form"}
L = lune0()
V, T = mesh_np(L)
a, b, c = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
cen = (a + b + c) / 3
rad = np.linalg.norm(V, axis=1)
top = (np.abs(a[:, 2]) < 1e-6) & (np.abs(b[:, 2]) < 1e-6) & (np.abs(c[:, 2]) < 1e-6)
vx = (np.abs(a[:, 0]) < 1e-6) & (np.abs(b[:, 0]) < 1e-6) & (np.abs(c[:, 0]) < 1e-6)
vy = (np.abs(a[:, 1]) < 1e-6) & (np.abs(b[:, 1]) < 1e-6) & (np.abs(c[:, 1]) < 1e-6)
curved = ~(top | vx | vy)   # everything that is not one of the three planar faces is the spherical face
vol, cg = mass_props(L)
res["lune"] = dict(
    volume_mm3_CAD=vol, volume_mm3_calc=4 / 3 * math.pi * R ** 3 / 8, volume_cm3_calc=4 / 3 * math.pi * R ** 3 / 8 / 1e3,
    volume_ratio_CAD_over_calc=vol / (4 / 3 * math.pi * R ** 3 / 8),
    curved_face_area_mm2_CAD=float(area[curved].sum()), curved_face_area_mm2_calc=math.pi * R ** 2 / 2,
    top_quarter_disc_area_mm2_CAD=float(area[top].sum()), top_quarter_disc_area_mm2_calc=math.pi * R ** 2 / 4,
    each_meridian_face_area_mm2_CAD=[float(area[vx].sum()), float(area[vy].sum())], each_meridian_face_area_mm2_calc=math.pi * R ** 2 / 4,
    total_surface_mm2_CAD=float(area.sum()),
    centroid_mm_CAD=[float(x) for x in cg], centroid_mm_calc=[3 * R / 8, 3 * R / 8, -3 * R / 8],
    centroid_horizontal_from_axis_mm_calc=3 * R / 8 * math.sqrt(2),
    note="a lune of the lower hemisphere split in 4 is exactly an octant of the ball: centroid (3R/8, 3R/8, -3R/8)",
    solid_PETG_mass_g_assumed=vol / 1e3 * 1.27)

# ---- pole contact -----------------------------------------------------------------------------------------------------------------
# upright claw (pole down, spine vertical): the lune surface near the pole is the R=150 sphere, tangent to the floor at the pole.
sag = lambda r: R - math.sqrt(R * R - r * r)
contact = {"sag_of_curved_face_vs_distance_from_pole_mm_calc": {str(r): round(sag(r), 4) for r in (2, 5, 10, 15, 20, 30, 50)},
           "distance_from_pole_at_sag_mm_calc": {str(s): round(math.sqrt(2 * R * s - s * s), 2) for s in (0.1, 0.25, 0.5, 1.0, 2.0)}}
# Hertz sphere (R=150) on a flat floor for the foot load of W/4: a = (3 F R / (4 E*))^(1/3); E* assumed
def hertz(F, Rr, Estar):
    return (3 * F * Rr / (4 * Estar)) ** (1 / 3)
herz = {}
for W in (2.0, 5.0):
    F = W * 9.81 / 4
    for nm, Es in (("PETG on hard floor, E*=1.1 GPa [assumed from E_PETG~2.1 GPa recall]", 1.1e9), ("TPU/rubber tip pad, E*=30 MPa [assumed]", 3.0e7)):
        a_m = hertz(F, R / 1000, Es)
        herz[f"W={W}kg;{nm}"] = dict(F_N=F, patch_radius_mm=a_m * 1e3, patch_width_mm=2 * a_m * 1e3)
contact["hertz_patch_R150_sphere_on_floor"] = herz
# rounded corner at the pole: the corner where the two meridian faces and the spine meet; a printed tip of radius rho is a sphere of radius rho
# whose contact width at a settle depth delta is 2*sqrt(2*rho*delta-delta^2); for a rho=5 mm [assumed] tip and 0.5 mm of pad squash:
contact["round_tip_contact_width_mm_calc"] = {f"rho={rho};delta={dl}": round(2 * math.sqrt(2 * rho * dl - dl * dl), 2) for rho in (3, 5, 8) for dl in (0.3, 0.5, 1.0)}
# flat toe pad: cut the pole by a plane c mm above it: sector of radius sqrt(2Rc-c^2), 90 deg
pad = {}
for cc in (1.0, 2.0, 3.0):
    rr = math.sqrt(2 * R * cc - cc * cc); pad[f"c={cc}"] = dict(sector_radius_mm=rr, area_mm2=math.pi * rr * rr / 4, centroid_from_spine_mm=2 * rr * math.sin(math.pi / 4) / (3 * math.pi / 4), height_lost_mm=cc)
contact["flat_toe_pad_cut_calc"] = pad
# tilt scan on the CAD mesh: lowest point of an upright claw leaned by alpha about the pole (top moves outboard = +u, inboard = -u, sideways = +v)
Pole = np.array([0, 0, -R]); bis = np.array([1, 1, 0]) / math.sqrt(2); side = np.array([-1, 1, 0]) / math.sqrt(2)
Vv = V.copy()
def rot_about(axis, ang_deg, pts, pivot):
    ax = axis / np.linalg.norm(axis); th = math.radians(ang_deg)
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    Rm = np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K
    return (pts - pivot) @ Rm.T + pivot
scan = {}
for nm, axis in (("outboard", side), ("inboard", -side), ("sideways", bis)):
    rows = []
    for al in (0, 2, 5, 10, 20):
        # rotating about `side` by +al turns +z toward +bis ... pick sign so that outboard = top moves along +bis
        Q = rot_about(axis, al, Vv, Pole)
        i = int(np.argmin(Q[:, 2]))
        lowest = Q[i]; pr = Q[np.argmin(np.linalg.norm(Q - (Pole), axis=1))]
        # contact position relative to the pole (horizontal, along bisector), and height of the pole above the lowest point
        poleQ = Pole
        rows.append(dict(alpha_deg=al, lowest_point_offset_along_bisector_mm=float((lowest - poleQ) @ bis), lowest_point_offset_sideways_mm=float((lowest - poleQ) @ side),
                         pole_above_lowest_mm=float(poleQ[2] - lowest[2])))
    scan[nm] = rows
contact["tilt_scan_CAD_mesh (top moves toward the named side; mesh vertex spacing ~3.7 mm limits position accuracy)"] = scan
res["pole_contact"] = contact
res["pole_contact"]["reading"] = ("The pole is not a needle.  At 1 mm above the pole the lune is already a 90-deg sector of radius 17 mm.  The pole is where the R=150 outer face is tangent to the floor, "
                                  "at the corner of the lune.  Upright on a hard floor the contact is a point on a 150 mm sphere (Hertz patch ~2 mm wide for PETG at 12 N).  Lean the claw outboard and the contact "
                                  "rolls out along the curved face (a 150 mm rocker foot); lean it inboard or sideways and it rocks on the pole corner / meridian edges.")

# ---- hollow printed shell -----------------------------------------------------------------------------------------------------------
shell = {}
rho = 1.27 / 1e3  # g/mm3
for wall in (1.2, 1.6, 2.0, 3.0):
    outer = lune0(0.0); inner = lune0(wall)
    sh = outer - inner
    v = sh.volume()
    # open-top variant: the flat top face is left open (printed as a tray, closed by the dome base / leg block)
    open_top = outer - (sphere(R - wall) ^ box(wall, R, wall, R, -R, 0.5))
    vo = open_top.volume()
    shell[f"wall={wall}"] = dict(closed_shell_volume_mm3=v, closed_shell_mass_g=v * rho, open_top_shell_volume_mm3=vo, open_top_shell_mass_g=vo * rho,
                                 closed_shell_calc_area_x_wall_mass_g=res["lune"]["total_surface_mm2_CAD"] * wall * rho)
res["hollow_shell_PETG_1.27_g_cm3_assumed"] = shell
res["hollow_shell_note"] = "wall and density are [assumed]; solid walls 100 pct infill; no ribs, no leg-attach block, no tip insert, no pocket walls counted.  Four claws = 4 x the figure."
save("g1_wedge", res)
print(json.dumps({k: res[k] for k in ("lune",)}, indent=1))
print(json.dumps(res["hollow_shell_PETG_1.27_g_cm3_assumed"], indent=1))
print(json.dumps(contact["tilt_scan_CAD_mesh (top moves toward the named side; mesh vertex spacing ~3.7 mm limits position accuracy)"], indent=1))
print(contact["hertz_patch_R150_sphere_on_floor"]); print(contact["flat_toe_pad_cut_calc"])
