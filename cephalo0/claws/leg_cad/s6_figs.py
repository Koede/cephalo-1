"""leg_cad s6: four figures (matplotlib only) from the CAD solids and the results JSON.  1 standing side view, 2 closed ball sections, 3 pop-out frames, 4 comparison table."""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad")
from s1_lib import *
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.path import Path
from matplotlib.patches import PathPatch, Circle

G_ = GEO_CH; OPT, VAR = "b", "chain"
claw0 = claw_world("bc", G_); dome_w = dome_world()
s2 = json.load(open(RES + "/s2_mechanisms.json")); s3 = json.load(open(RES + "/s3_fit_closed.json")); s4 = json.load(open(RES + "/s4_poses.json")); s5 = json.load(open(RES + "/s5_loads.json"))
COL = dict(S1_servo="#3b4a63", S2_servo="#3b4a63", S1_horn="#e6c229", S2_horn="#e6c229", link1="#1f9e89", link2="#46c2a8", pulley_S="#c0392b", pulley_E1="#c0392b", pulley_E2="#e8745f", pulley_W="#e8745f",
           belt1="#111111", belt2="#111111", elbow_stud="#888888", wrist_pin="#888888", lug_S="#888888")
LAB = dict(S1_servo="S1 shoulder servo\nSTS3215 box", S2_servo="S2 elbow servo", link1="link 1 (5 x 14 PETG)", link2="link 2 (3 x 12 PETG)", pulley_S="sprocket S (dome-fixed)", pulley_E1="E1/E2 sprocket cluster\non the elbow stud",
           pulley_W="sprocket W (claw-fixed)", belt1="chain stage 1", belt2="chain stage 2", wrist_pin="wrist pin 4 mm", elbow_stud="elbow stud", S1_horn="horns")


def loc(m): return rotz(m, -45.0).rotate([90, 0, 0])          # world -> (u, y'=-z, t)


def polys(cs): return [np.asarray(p) for p in cs.to_polygons()]


def patch(ax, pl, fc, ec="k", lw=0.5, alpha=1.0, z=2):
    if not pl: return
    verts, codes = [], []
    for p in pl:
        p = np.asarray(p).copy(); p[:, 1] *= -1               # y' = -z -> z
        verts += list(p) + [p[0]]; codes += [Path.MOVETO] + [Path.LINETO] * (len(p) - 1) + [Path.CLOSEPOLY]
    ax.add_patch(PathPatch(Path(verts, codes), fc=fc, ec=ec, lw=lw, alpha=alpha, zorder=z))


def section(ax, m_world, t0, fc, **kw):
    cs = loc(m_world).slice(t0); patch(ax, polys(cs), fc, **kw)


def silhouette(ax, m_world, fc, **kw):
    cs = loc(m_world).project(); patch(ax, polys(cs), fc, **kw)


def pose(t):
    k = kin(t, G_); sol = leg_solids(OPT, k, G_, variant=VAR); return k, sol


def draw_pose(ax, t, labels=False, sec_t=0.0, floor=True, with_neighbours=False):
    k, sol = pose(t); T = (k["du"], k["dz"])
    section(ax, dome_w, sec_t, "#d5d9df", ec="#555555", lw=0.6, z=1)
    section(ax, claw_pos(claw0, *T, 0), sec_t, "#f2a03d", ec="#b86a0c", lw=0.8, z=2)
    if with_neighbours:
        section(ax, claw_pos(claw0, *T, 3), sec_t, "#f7cf9b", ec="#b86a0c", lw=0.4, z=1.5)        # claw 3 and 1 share the seams of leg 0; shown faint
    order = ["pulley_S", "lug_S", "belt1", "belt2", "pulley_E1", "pulley_E2", "pulley_W", "link2", "link1", "S1_servo", "S2_servo", "S1_horn", "S2_horn", "elbow_stud", "wrist_pin"]
    for n in order:
        m, g = sol[n]; silhouette(ax, to_world(m, 0), COL[n], ec="k", lw=0.4, alpha=0.88, z=3 + order.index(n) * 0.01)
    ax.plot([-R * 1.2, R * 2.7], [0, 0], color="#999999", lw=0.5, zorder=0)
    if floor:
        zf = -G_["a_c"] * 0 - (R + G_["z_pin"]) + kin(1.0, G_)["A_s"][1]
        ax.axhline(zf, color="k", lw=1.2, ls="--", zorder=0)
    ax.set_aspect("equal"); ax.set_xticks([]); ax.set_yticks([])
    return k, sol


# ============================================================================ figure 1: standing, labelled
fig, ax = plt.subplots(figsize=(11.5, 8.2))
k, sol = draw_pose(ax, 1.0)
zf = kin(1.0, G_)["A_s"][1] - (R + G_["z_pin"])
P0, E, A = k["P0"], k["E"], k["A"]
def note(txt, xy, xyt, c="k"): ax.annotate(txt, xy, xytext=xyt, fontsize=8, color=c, arrowprops=dict(arrowstyle="-", lw=0.6, color=c), zorder=10, bbox=dict(fc="white", ec="none", pad=0.8, alpha=0.85))
note("fixed dome shell (hollow, 2 mm skin,\n2 mm base plate, servo pocket + slot)", (-60, 1.0), (-160, 118))
note("S1 shoulder servo (STS3215 45.2 x 24.7 x 35 [repo]),\nbody 7.5 to 42.5 mm off the plane, in the dome pocket", (P0[0] - 20, 8), (-20, 70))
note("link 1: 90 mm, 15 deg below horizontal", (P0[0] + 45, -12), (150, 118), "#0b6b5c")
note("S2 elbow servo on link 1", (E[0] - 8, E[1] + 20), (20, -70), "#3b4a63")
note("elbow stud + sprocket cluster E1/E2\n(chain stage 1 / stage 2)", (E[0], E[1]), (E[0] + 50, 45), "#c0392b")
note("link 2: 50 mm, 80 deg below horizontal", (E[0] + 4, E[1] - 25), (60, -125), "#2a9d8b")
note("wrist pin + sprocket W fixed in the claw lugs,\npin 11.5 mm below the claw top plane", (A[0], A[1]), (A[0] + 45, A[1] + 75), "#c0392b")
note("claw: open-top 2 mm PETG shell of one eighth\n(curved skin + 2 meridian walls), tip block, rubber-cap seat", (A[0] + 70, A[1] - 90), (A[0] + 15, A[1] - 150), "#b86a0c")
note("pole / rubber cap", (A[0] - 20, zf + 2), (A[0] - 120, zf - 22))
ax.annotate("", (A[0] - 20, 0), (A[0] - 20, zf), arrowprops=dict(arrowstyle="<->", lw=0.8)); ax.text(A[0] - 28, zf / 2, f"dome base {s2['stance_new']['chain_geo']['dome_base_height_mm']:.0f} mm above floor", rotation=90, va="center", ha="right", fontsize=8)
ax.annotate("", (0, zf + 14), (A[0] - 20, zf + 14), arrowprops=dict(arrowstyle="<->", lw=0.8)); ax.text((A[0] - 20) / 2, zf + 20, f"foot radius {s2['stance_new']['chain_geo']['foot_radius_mm']:.0f} mm (record 230.6)", ha="center", fontsize=8)
ax.set_xlim(-170, 420); ax.set_ylim(zf - 40, 150)
ax.set_title("Claw tetrapod, ONE LEG standing (radial plane): chosen orientation mechanism = two-stage 1:1 ANSI-25 chain drive\n[CAD manifold3d, mm; leg parts projected, dome and claw sectioned at the radial plane; dashed = floor]", fontsize=10)
fig.tight_layout(); fig.savefig(FIG + "/leg1_standing_side_view.png", dpi=140); plt.close(fig)

# ============================================================================ figure 2: closed ball
fig, axs = plt.subplots(1, 2, figsize=(14, 6.0))
for ax, sec_t, ttl in ((axs[0], 0.0, "section at the radial plane t = 0 (claw, dome) + all leg parts projected"), (axs[1], -25.0, "section at t = -25 mm: through the servo bodies")):
    k, sol = pose(0.0)
    section(ax, dome_w, sec_t, "#d5d9df", ec="#555555", lw=0.6, z=1); section(ax, claw0, sec_t, "#f2a03d", ec="#b86a0c", lw=0.8, z=2)
    for n, (m, g) in sol.items():
        if sec_t == 0.0: silhouette(ax, to_world(m, 0), COL[n], ec="k", lw=0.4, alpha=0.8, z=3)
        else: section(ax, to_world(m, 0), sec_t, COL[n], ec="k", lw=0.4, alpha=0.95, z=3)
    th = np.linspace(0, 2 * np.pi, 400)
    # sphere section at this plane: radius sqrt(R^2 - t^2) in the u direction
    rr = math.sqrt(R * R - sec_t ** 2); ax.plot(rr * np.cos(th), rr * np.sin(th), "k:", lw=0.8, zorder=5)
    ax.set_aspect("equal"); ax.set_xlim(-40, 175); ax.set_ylim(-110, 25); ax.axhline(0, color="#777777", lw=0.5)
    ax.set_title(ttl, fontsize=9)
cl = s4["poses"][0]
fig.text(0.02, 0.03, f"closed ball, collision volumes [CAD, mm3]: outside R150 = {s4['closed_ball_surface']['outside_R150_mm3']:.0f};  leg vs dome {cl['vs_dome']:.0f} (base-plate slot needed);  vs own claw {cl['vs_own_claw']:.0f};  vs neighbour claws {cl['vs_other_claws']:.0f};  vs other legs {cl['vs_other_legs']:.0f}.\n"
         "Right panel: the S2 body (35 mm thick) corner touches the meridian walls (161 mm3 own wall, 60 mm3 neighbour wall), cut as a local relief; S1 body sits in the dome pocket, half below the base plane.", fontsize=8.5)
fig.suptitle("Closed ball, chosen leg folded in its claw cavity (open-top shell). Dotted = R 150 sphere. [CAD, mm]", fontsize=11)
fig.tight_layout(rect=[0, 0.09, 1, 0.94]); fig.savefig(FIG + "/leg2_closed_ball_section.png", dpi=140); plt.close(fig)

# ============================================================================ figure 3: three pop-out frames
fig, axs = plt.subplots(1, 3, figsize=(17, 6.6))
for ax, t, lab in zip(axs, (0.22, 0.45, 0.85), ("t = 0.22 swinging down", "t = 0.45 elbow opening", "t = 0.85 almost standing")):
    k, sol = draw_pose(ax, t)
    ax.set_xlim(-170, 330); ax.set_ylim(zf - 25, 150)
    p = [q for q in s4["poses"] if abs(q["t"] - t) < 1e-6]
    ax.set_title(f"{lab}\nshoulder {k['h1']:.0f} deg, link 2 {k['h2']:.0f} deg, claw out {k['du']:.0f} / down {-k['dz']:.0f} mm", fontsize=9)
fig.suptitle("Pop-out with the chosen chain drive (polar path: the folded chain turns about the shoulder pin, the claw only translates and stays pole-down)", fontsize=11)
fig.tight_layout(); fig.savefig(FIG + "/leg3_popout_frames.png", dpi=130); plt.close(fig)

# ============================================================================ figure 4: comparison table
b = s2["b_belt_chain"]; cp = s2["c_parallelogram"]; a = s2["a_wrist_servo"]; m = s3["extra_mass_four_legs_g"]; scan = s3["a_c_scan"]; cf = s3["closed_ball_fit"]
def wr(lab, names): return sum(cf[lab]["rows"][n]["vs_own_claw"] for n in names if n in cf[lab]["rows"])
rows = [
    ("extra servos / total", "+4 / 12", "0 / 8", "0 / 8", "0 / 8"),
    ("orientation error, kinematic (whole sweep)", "0", "0", "0", "0"),
    ("orientation error, real (assumed play)", "0.5 deg backlash [repo]\n+ droop (unknown)", f"{b['orientation_error_deg']['gt2_stretch_total_deg']:.1f} deg stretch at full load", f"{b['orientation_error_deg']['chain_slack_est_deg']:.1f} deg roller slack", f"{cp['orientation_error_deg']['total_two_stages_deg']:.1f} deg pin play"),
    ("toggles / singularities", "none", "none, wrap 180 deg always", "none, wrap 180 deg always", f"single offset: best lever {cp['single_offset']['stage1_shoulder']['min_abs_sin']:.2f} s (fails);\ntwo sets 90 deg: lever >= 0.71 s, none"),
    ("critical member at 4 kg, mu 0.4", f"servo {a['torque_Nm']['at_4kg']:.2f} N m\n= {a['torque_Nm']['vs_continuous_0p98']:.2f} x continuous", f"belt {b['gt2_20T']['load_difference_N']['4kg_friction_0.4']:.0f} N\n= {b['gt2_20T']['ratio_to_rating']['4kg_friction_0.4']:.1f} x its 27 N rating", f"chain {b['chain_25_9T']['load_difference_N']['4kg_friction_0.4']:.0f} N\n= {b['chain_25_9T']['ratio_to_rating']['4kg_friction_0.4']:.2f} x its WLL 623 N", f"bar {cp['two_sets_90deg']['bar_force_max_N_4kg']['stage1']:.0f} N, buckling SF {cp['bar_buckling_safety']['stage1_4kg']:.1f}"),
    ("extra mass, 4 legs [calc]", f"{m['a_wrist_servo']:.0f} g", f"{m['b_gt2_belt_20T']:.0f} g", f"{m['b_chain25_9T']:.0f} g", f"{m['c_two_set_parallelogram']:.0f} g"),
    ("extra pieces per leg", "3 (+7 screws)", "9 (+10)", "9 (+10)", "15 (+8)"),
    ("holding power added", f"+{a['hold_power_W']['four_servos_copper_only']:.0f} to +{a['hold_power_W']['four_servos_linear_law']:.0f} W", "0", "0", "0"),
    ("wrist pin min a_c (CAD scan; record 15)", f"{scan['a_wrist_servo']['min_a_c_zero_collision_mm']} mm", f"{scan['b_gt2_belt_20T']['min_a_c_zero_collision_mm']} mm", f"{scan['b_chain25_9T']['min_a_c_zero_collision_mm']} mm", f"{scan['c_two_set_parallelogram']['min_a_c_zero_collision_mm']} mm"),
    ("closed ball, wrist parts vs claw (mm3)", f"{wr('a_wrist_servo', ('S3_servo','S3_horn','S3_claw_plate','wrist_pin')):.0f} at a_c 15", "0 at a_c 15", "2.9 at a_c 20\n(wrist 0.7 + chain 2.2)", "0 at a_c 15"),
    ("closed ball, two stages in one layer", "n/a", "no crossing", "no crossing", f"{cf['c_two_set_parallelogram']['self_collisions_mm3'].get('bar_A1 x bar_A2',0)+cf['c_two_set_parallelogram']['self_collisions_mm3'].get('bar_B1 x bar_B2',0):.0f} mm3 crossing:\nneeds 4 bar layers"),
    ("verdict", "works, heavy on power;\nbody does not fit the corner", "FAILS the load (4.7 x)", "CHOSEN", "strong and light, but packaging\nnot solved"),
]
colors = {"verdict": ["#f6d6a8", "#f4b3ae", "#a9dcb2", "#f6d6a8"]}
fig, ax = plt.subplots(figsize=(15, 8.2)); ax.axis("off")
cols = ["", "(a) active wrist servo", "(b) 1:1 GT2 belt 20T", "(b) 1:1 ANSI-25 chain 9T  [CHOSEN]", "(c) double parallelogram, two bar sets"]
tbl = ax.table(cellText=[list(r) for r in rows], colLabels=cols, cellLoc="center", loc="center", colWidths=[0.25, 0.18, 0.18, 0.19, 0.20])
tbl.auto_set_font_size(False); tbl.set_fontsize(8.2); tbl.scale(1, 2.35)
for (r, c), cell in tbl.get_celld().items():
    if r == 0: cell.set_facecolor("#dfe6ee"); cell.set_text_props(weight="bold")
    elif c == 0: cell.set_facecolor("#f1f1f1"); cell.set_text_props(ha="left")
    elif rows[r - 1][0] == "verdict": cell.set_facecolor(colors["verdict"][c - 1])
ax.set_title("Claw-orientation mechanisms evaluated on the CAD leg over the full pop-out and stance sweep (record: shoulder 153.7, elbow 32.9 deg; this CAD geometry: shoulder 131.8, elbow 17.4 deg; corrected by the independent check)\n[calc + CAD; belt 27 N / 516 N [web: Phidgets, minibearings]; chain WLL 623 N [web: Zoro RS25]; servo [repo]; friction 0.4 and all part sizes [assumed]]", fontsize=10)
fig.tight_layout(); fig.savefig(FIG + "/leg4_mechanism_comparison.png", dpi=140); plt.close(fig)
print("figures written")
