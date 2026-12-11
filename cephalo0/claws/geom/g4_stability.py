"""G4: standing stability of the claw tetrapod design point, point feet vs rounded feet, slope limit, one-leg-lift static check, comparison with the existing Cephalo-0 leg stance."""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/geom")
import leg_model as LM
from leg_model import *
from scipy.spatial import ConvexHull

g3 = json.load(open(RES + "/g3_design.json"))
LM.CLAW_CG_BELOW_TOP = g3["claw_shell_2mm_open_top"]["cg_below_top_mm"]; LM.M_CLAW = g3["claw_mass_used_kg"]
DP = g3["design_point"]; st = stance(DP["theta1"], DP["phi2"], DP["L1"], DP["L2"])
rho, H, drop, Ez = st["rho_f"], st["H"], st["drop"], st["E"][1]
res = {"tags": "[calc] closed form / script, [repo] existing stance numbers, [assumed] CG model and friction", "design_point": DP, "foot_radius_mm": rho, "dome_base_height_mm": H}

# ---- support polygon ------------------------------------------------------------------------------------------------------------------------------
az = np.radians([45, 135, 225, 315]); feet = np.stack([rho * np.cos(az), rho * np.sin(az)], 1)
def margin_of(poly):
    hull = ConvexHull(poly); m = 1e9
    for eq in hull.equations: m = min(m, -eq[2])        # distance from the origin to each hull edge (equations: n.x + c <= 0)
    return float(m), float(hull.volume)
m_pt, a_pt = margin_of(feet)
res["support_polygon_point_feet"] = dict(vertices_mm=feet.tolist(), shape="square, feet at the lune spines (pole points)", inscribed_margin_mm=m_pt, margin_calc_rho_cos45=rho / math.sqrt(2), area_mm2=a_pt,
                                         vertex_distance_mm=rho, feet_spacing_mm=rho * math.sqrt(2), claw_to_claw_gap_mm_calc=rho * math.sqrt(2))
# rounded feet: (a) flat toe pad cut c mm above the pole: sector of radius rp, 90 deg, extending OUTBOARD of the spine (toward +x,+y for lune 0)
pads = {}
for c in (1.0, 2.0, 3.0):
    rp = math.sqrt(2 * R * c - c * c); pts = []
    for k in range(4):
        sp = feet[k]; th0 = math.radians(90 * k); 
        for th in np.linspace(th0, th0 + math.pi / 2, 19):
            pts.append(sp + rp * np.array([math.cos(th), math.sin(th)]))
        pts.append(sp)
    m_p, a_p = margin_of(np.array(pts)); pads[f"c={c}"] = dict(pad_sector_radius_mm=rp, margin_mm=m_p, margin_gain_mm=m_p - m_pt, area_mm2=a_p, height_lost_mm=c)
res["support_polygon_flat_toe_pad_calc"] = pads
res["support_polygon_note"] = ("The lune extends OUTWARD from its spine (pole), so the polygon edge between two neighbouring feet is the line through the two spines; a toe pad or rocker adds support only outward of that edge: "
                               "the pad margin gain is the pad radius if the load can sit at the pad's outer rim, 0 if it sits at the pole.  Rounding the pole tip with a 5 mm sphere changes the margin by < 5 mm.")

# ---- CG model and tip angle -------------------------------------------------------------------------------------------------------------------------
rows = []
for M in (2.0, 3.0, 4.0, 5.0):
    for zd in (15.0, 45.0, 75.0):
        hcg, md = cg_height(M, H, drop, Ez, z_dome=zd)
        rows.append(dict(M_kg=M, z_dome_cg_mm=zd, cg_height_mm=float(hcg), cg_above_dome_base_mm=float(hcg - H), tip_angle_point_feet_deg=tip_angle_deg(rho, hcg),
                         tip_angle_toward_vertex_deg=math.degrees(math.atan2(rho, hcg)), tip_angle_pad2mm_best_case_deg=math.degrees(math.atan2(pads["c=2.0"]["margin_mm"], hcg - 2.0)), m_dome_kg=float(md)))
res["tip_angle_table"] = rows
hcg4, _ = cg_height(4.0, H, drop, Ez)
res["reference_cases_at_4kg"] = dict(
    cg_model=f"dome (incl. shoulder servos) at +45 mm above the dome base [assumed; solid hemisphere 3R/8 = 56], claws at their shell CG {LM.CLAW_CG_BELOW_TOP:.1f} mm below the claw top, links and elbow servos at the elbow",
    cg_height_mm=float(hcg4), tip_angle_deg=tip_angle_deg(rho, hcg4),
    tip_angle_if_CG_at_dome_base_plane_deg=tip_angle_deg(rho, H), note="the 'CG at the dome base plane' row is the same convention legs_up used (CG at the ball centre): height = dome base height")
# CG offset sensitivity: horizontal offset d toward the worst edge
res["cg_offset_sensitivity_4kg"] = {f"d={d}": dict(margin_mm=float(m_pt - d), tip_angle_deg=math.degrees(math.atan2(m_pt - d, hcg4))) for d in (0, 5, 10, 20, 40)}
# rocker upper bound: claw leans with the body, contact rolls outward on the R=150 face by R sin(alpha); tip when (margin) cos a + R sin a = h sin a
def rocker_tip(margin, h):
    if h <= R: return 90.0
    return math.degrees(math.atan2(margin, h - R))
res["rocker_foot_idealised_upper_bound_deg_4kg"] = dict(value=rocker_tip(m_pt, hcg4), note="[calc] idealised: claw leans with the body (bars are stiff), contact rolls out along the 150 mm face, legs rigid, no slip, dome never touches; treat as an upper bound, not a design value")

# ---- slopes ---------------------------------------------------------------------------------------------------------------------------------------
sl = {}
for mu in (0.3, 0.5, 0.8, 1.0):
    sl[f"mu={mu}"] = dict(slip_limit_deg=math.degrees(math.atan(mu)))
res["slope"] = dict(tip_limit_worst_direction_deg_4kg=tip_angle_deg(rho, hcg4), tip_limit_along_a_leg_deg_4kg=math.degrees(math.atan2(rho, hcg4)), friction_slip_limits=sl,
                    reading="slope limit = min(tip, slip); with mu below ~0.73 the feet slip before the robot tips.  mu values [assumed]: PETG tip on a smooth floor 0.3 to 0.5, rubber 0.8 to 1.0.  Static, rigid legs, no levelling.")

# ---- one leg lifted: is the CG inside the triangle of the other three? --------------------------------------------------------------------------------------
tri = np.array([feet[1], feet[2], feet[3]])          # leg 0 lifted
def inside_margin(p, tri):
    hull = ConvexHull(tri); return float(min(-(eq[0] * p[0] + eq[1] * p[1] + eq[2]) for eq in hull.equations))
res["one_leg_lifted"] = dict(cg_on_axis_margin_mm=inside_margin(np.array([0.0, 0.0]), tri),
                             verdict="CG on the axis lies exactly ON the hypotenuse (the line through the two neighbouring feet): margin 0.0 mm, not inside.",
                             max_margin_mm_calc=0.414 * rho, cg_shift_for_max_margin_mm=0.414 * rho)
ex = {}
for mt in (10.0, 20.0, 40.0):
    s = mt                                           # margin = min(s, 0.7071 (rho - s)); s = mt is enough while mt < 0.414 rho
    psi = math.degrees(math.asin(s / hcg4)); dz = rho * math.sin(math.radians(psi))
    ex[f"margin={mt}"] = dict(cg_shift_mm=s, dome_tilt_deg=psi, leg_i_plus_2_retraction_mm=dz, check_margin=float(min(s, 0.7071 * (rho - s))))
res["one_leg_lifted"]["shift_needed"] = ex
# leg i+2 retraction available at fixed foot radius: attach goes from z=-drop up to the reach limit and the claw top must stay <= 0 under the dome plane is not needed (u>150)
zmax = math.sqrt(max((DP["L1"] + DP["L2"]) ** 2 - (st["A"][0] - R) ** 2, 0.0))
res["one_leg_lifted"]["vertical_travel_of_attach_at_fixed_radius_mm"] = dict(down_to=float(-zmax), up_to=float(zmax), from_stance_z=float(st["A"][1]), note="chain reach |A-P0| <= L1+L2 = 140 mm; elbow/pin stops not applied")
res["one_leg_lifted"]["planar_legs_note"] = ("Each leg moves only in its radial plane (shoulder and elbow axes tangential).  The feet cannot be placed off their radial lines, so the body cannot be translated sideways over the "
                                             "triangle; the shift has to come from tilting the dome with leg lengths (above).  A third axis per leg (hip yaw about the vertical) would give real body translation: not designed.")
# the existing Cephalo-0
res["existing_cephalo0"] = dict(
    rev6_1_stance=dict(foot_radius_A_B_mean_mm=[261.6, 271.0, 266.3], belly_clearance_mm=60.1, ball_centre_height_mm=210.15, tip_angle_deg=41.4, reach_mm=317.4, tag="[repo] legs_up/cephalo0-legs-up.md section 2 (rev 6.1 CAD)"),
    rev5_stance=dict(foot_radius_mm=267.8, tip_angle_deg=42.0, tag="[repo] rev5/cephalo0-rev5.md"),
    stage0_stance=dict(foot_radius_A_B_mm=[213.4, 223.4], belly_clearance_mm=104.6, tip_angle_deg=31.2, tag="[repo] cephalo0_joints.json / cephalo0-joints.md"),
    note="The repo has no 42 deg limit: 42.0 (rev 5) and 41.4 (rev 6.1) are the achieved tip angles of those stances, with the CG taken at the ball centre.  The brief's '213/223 mm and 42 deg' mixes the Stage 0 radius with the rev 5 angle.",
    one_leg_lift="same geometry (four legs at 90 deg, A feet 261.6 / B feet 271.0): lifting any foot leaves the CG on the line through the two feet next to it: margin 0, same as the claw tetrapod [calc]")
res["comparison"] = dict(
    claw=dict(foot_radius_mm=rho, dome_base_or_ball_centre_height_mm=H, tip_angle_CG_at_ball_centre_convention_deg=tip_angle_deg(rho, H), tip_angle_with_CG_model_4kg_deg=tip_angle_deg(rho, hcg4), reach_to_claw_outer_edge_mm=rho + R),
    rev6_1=dict(foot_radius_mm=266.3, height_mm=210.15, tip_angle_deg=41.4, reach_mm=317.4))
save("g4_stability", res)
print(json.dumps({k: res[k] for k in ("support_polygon_point_feet", "support_polygon_flat_toe_pad_calc", "reference_cases_at_4kg", "slope", "one_leg_lifted", "rocker_foot_idealised_upper_bound_deg_4kg", "comparison")}, indent=1)[:6000])
for r in rows:
    if r["z_dome_cg_mm"] == 45.0: print({k: round(v, 2) for k, v in r.items()})
