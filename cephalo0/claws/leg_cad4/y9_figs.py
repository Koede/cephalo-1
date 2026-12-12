"""leg_cad4 y9: figures.  fig1 wrist key drive (sections + top slice), fig2 elbow cage / locks (side view, sections), fig3 before/after numbers.  [CAD manifold3d]"""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad4")
from y0_lib import *
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.path import Path
from matplotlib.patches import PathPatch
J = lambda n: json.load(open(f"{RES4}/{n}.json"))
F = J("y3_r2_free"); Y10 = J("y10_loads"); Y2 = J("y2_checks")
geo = dict(GEO_NEW, a_c=29.0); ly = layers(8.61, 9.0)
def defl(C, ds): h = C / 2; return math.sqrt((h + ds / 2) ** 2 - h ** 2)
S_new = 0.45
TENS = dict(s1=(defl(L1_NEW, S_new / 2),) * 2, s2=(defl(L2_NEW, S_new / 2),) * 2)
ENV = Env3(DP_NEW, geo, ly, tens=TENS, lock=dict(which=("shoulder", "elbow")), label="y9")
COL = dict(S1_servo="#3b4a63", S2_servo="#3b4a63", S1_horn="#e6c229", S2_horn="#e6c229", link1="#1f9e89", link2="#46c2a8", chain1="#222222", chain2="#555555", spool_E="#e8745f", sprocket_W="#e8745f",
           sprocket_S="#c0392b", lug_S="#888888", wrist_pin="#999999", elbow_stud="#999999", tens1="#7b3fa0", tens2="#7b3fa0", bulge1="#666666", bulge2="#666666",
           cage_post_205="#2874a6", cage_post_245="#2874a6", cage_plate="#5dade2", lock_bracket_elbow="#d35400", lock_rib_shoulder="#d35400",
           lock_pin_shoulder="#d35400", lock_housing_shoulder="#e67e22", lock_servo_shoulder="#f5b041", lock_pin_elbow="#d35400", lock_housing_elbow="#e67e22", lock_servo_elbow="#f5b041")
ORDER = ["sprocket_S", "lug_S", "chain1", "chain2", "bulge1", "bulge2", "spool_E", "sprocket_W", "link2", "link1", "S1_servo", "S2_servo", "S1_horn", "S2_horn", "tens1", "tens2", "elbow_stud", "wrist_pin",
         "cage_plate", "cage_post_205", "cage_post_245", "lock_bracket_elbow", "lock_rib_shoulder", "lock_housing_shoulder", "lock_servo_shoulder", "lock_pin_shoulder", "lock_housing_elbow", "lock_servo_elbow", "lock_pin_elbow"]
def loc(m): return rotz(m, -45.0).rotate([90, 0, 0])
def polys(cs): return [np.asarray(p) for p in cs.to_polygons()]
def patch(ax, pl, fc, ec="k", lw=0.5, alpha=1.0, z=2, flip=True):
    if not pl: return
    verts, codes = [], []
    for p in pl:
        p = np.asarray(p).copy()
        if flip: p[:, 1] *= -1
        verts += list(p) + [p[0]]; codes += [Path.MOVETO] + [Path.LINETO] * (len(p) - 1) + [Path.CLOSEPOLY]
    ax.add_patch(PathPatch(Path(verts, codes), fc=fc, ec=ec, lw=lw, alpha=alpha, zorder=z))
def silhouette(ax, m, fc, **kw): patch(ax, polys(loc(m).project()), fc, **kw)
def note(ax, txt, xy, xyt, c="k", fs=7.5): ax.annotate(txt, xy, xytext=xyt, fontsize=fs, color=c, arrowprops=dict(arrowstyle="-", lw=0.6, color=c), zorder=10, bbox=dict(fc="white", ec="none", pad=0.8, alpha=0.88))
def tz_section(ax, local_solid, fc, u0, **kw):
    sl = local_solid ^ box(u0 - 0.05, u0 + 0.05, -200, 200, -400, 400)
    if sl.is_empty(): return
    pl = [np.asarray(p)[:, ::-1] for p in polys(sl.rotate([0, 90, 0]).project())]; patch(ax, pl, fc, flip=False, **kw)
def top_slice(ax, m_local, fc, z0, **kw):
    sl = m_local ^ box(-400, 400, -200, 200, z0 - 0.05, z0 + 0.05)
    if sl.is_empty(): return
    patch(ax, polys(sl.project()), fc, flip=False, **kw)
k, sol = ENV.sol(1.0); A, E, P0 = k["A"], k["E"], k["P0"]; T = (k["du"], k["dz"])
claw_loc = rotz(claw_pos(ENV.claw0, *T, 0), -45.0)
# ============================================================ FIGURE 1: wrist key drive
fig, axs = plt.subplots(1, 3, figsize=(19, 6.4), gridspec_kw=dict(width_ratios=[1.15, 1.1, 0.9]))
ax = axs[0]
tz_section(ax, claw_loc, "#f2a03d", A[0], ec="#b86a0c", lw=0.8, z=1)
for n in ("link2", "sprocket_W", "chain2", "chain1", "wrist_pin", "spool_E", "link1", "S2_horn", "lug_S"):
    m, g = sol[n]; tz_section(ax, m, COL[n], A[0], ec="k", lw=0.4, alpha=0.9, z=3 + ORDER.index(n) * 0.01)
ax.axvline(0, color="#888", lw=0.5); ax.set_aspect("equal"); ax.set_xlim(-12, 46); ax.set_ylim(A[1] - 22, A[1] + 28); ax.set_xlabel("t (mm, across the leg)"); ax.set_ylabel("z (mm)")
note(ax, "key bar 4 x 6 x 19.5 mm\n(aluminium, part of the flange)", (20, A[1] + 3), (24, A[1] + 20), "#c0392b")
note(ax, "keyway in the +t claw wall\n(open at the top, 0.1 mm per side)", (21, A[1] + 12), (26, A[1] - 16), "#b86a0c")
note(ax, "pin pushed in from the outer face\n(through bore, blind in the sprocket)", (-8, A[1] - 1.5), (-11, A[1] - 18), "#555")
ax.set_title("A  section through the wrist pin at stance: key bar sits in the keyway", fontsize=9)
ax = axs[1]
top_slice(ax, claw_loc, "#f2a03d", A[1] + 3.0, ec="#b86a0c", lw=0.8, z=1)
for n in ("link2", "sprocket_W", "chain2", "chain1", "wrist_pin", "spool_E"):
    m, g = sol[n]; top_slice(ax, m, COL[n], A[1] + 3.0, ec="k", lw=0.4, alpha=0.9, z=3 + ORDER.index(n) * 0.01)
uu = np.array([A[0] - 40, A[0] + 40]); ax.plot(uu, uu - T[0], "r--", lw=0.8); ax.plot(uu, -(uu - T[0]), "r--", lw=0.8)
ax.set_aspect("equal"); ax.set_xlim(A[0] - 30, A[0] + 30); ax.set_ylim(-14, 40); ax.set_xlabel("u (mm, radial)"); ax.set_ylabel("t (mm)")
ax.set_title("B  slice 3 mm above the pin axis (u,t): key bar in its keyway; red dashed = flat lune walls", fontsize=9)
ax = axs[2]; ax.axis("off"); kd = Y10["wrist_key"] if "wrist_key" in Y10 else Y10
ky = Y2["keyway"]
lines = ["Wrist drive, round 2b [CAD + calc]", f"  flange r {ky['flange_r_mm']} mm, gap to the lune wall {ky['wall_inner_t_at_flange_edge']-ky['flange_t_max']:.3f} mm",
         f"  key bar {ky['key_bar_mm'][0]:.0f} x {ky['key_bar_mm'][1]:.0f} x {ky['key_bar_mm'][2]:.1f} mm in one piece; keyway {ky['keyway_t_mm'][1]-ky['keyway_t_mm'][0]:.1f} mm deep",
         f"  wall under the keyway: {ky['ligament_t_at_minus_u_edge_mm']:.1f} mm in t ({ky['ligament_normal_mm']:.1f} mm normal)",
         f"  sprocket_W x claw {Y2['wrist_fit']['sprocket_W_x_claw']:.1f} mm3, pin x claw {Y2['wrist_fit']['pin_x_claw']:.1f} mm3", "",
         "Key bearing, claw-weight torque 0.91 / 1.18 N m:", "  peak 3.7-8.0 MPa if contact is 3-6 mm long;", "  9-11 MPa if the groove is stiff (about 2 mm)", "  PETG allowable 19 MPa -> SF about 1.8 to 5",
         "  (round 1 dowels: 35-69 MPa, FAILED)", "", "STILL FAILS: wrist pin journal in link 2 (3 mm long,", "lever 6-9 mm to the chain force): 50-145 MPa", "vs 19. Needs an 8-11 mm journal or a metal bush.", "",
         "Not designed: pin and key retention, 0.1 mm fits", "(below FDM tolerance), 40 deg tooth steps vs the", "key's two orientations (vernier needed)."]
ax.text(0.0, 1.0, "\n".join(lines), va="top", fontsize=9, family="monospace")
fig.suptitle("Cephalo-3 leg, round 2b: wrist key drive replaces the three dowels [CAD manifold3d, mm]", fontsize=11); fig.tight_layout(rect=[0, 0.02, 1, 0.94])
fig.savefig(f"{FIG4}/fig1_wrist_key.png", dpi=130); plt.close(fig); print("fig1")
# ============================================================ FIGURE 2: elbow cage and locks
def world_silh(ax, env, t):
    k_, sol_ = env.sol(t)
    for n in ORDER:
        if n not in sol_: continue
        m, g = sol_[n]; silhouette(ax, to_world(m, 0), COL[n], ec="k", lw=0.4, alpha=0.9, z=3 + ORDER.index(n) * 0.01)
    return k_, sol_
fig = plt.figure(figsize=(19, 7.0)); gs = fig.add_gridspec(1, 3, width_ratios=[1.3, 1.0, 1.0])
ax = fig.add_subplot(gs[0]); patch(ax, polys(loc(rotz(dome_world(), 0)).slice(0.0)), "#d5d9df", ec="#555555", lw=0.6, z=1)
k1, sol1 = world_silh(ax, ENV, 1.0); E1, P01 = k1["E"], k1["P0"]
ax.set_aspect("equal"); ax.set_xlim(E1[0] - 62, E1[0] + 55); ax.set_ylim(E1[1] - 55, E1[1] + 60); ax.set_xticks([]); ax.set_yticks([])
ax.set_title("A  elbow region seen from the side at stance (all parts projected)", fontsize=9)
note(ax, "cage plate + two steel posts\n(blue) carry the elbow stud", (E1[0] + 5, E1[1] - 8), (E1[0] + 18, E1[1] - 40), "#2874a6")
note(ax, "elbow lock housing at 290 deg + bracket\nfrom link 1 (orange)", (E1[0] - 14, E1[1] + 18), (E1[0] - 60, E1[1] + 48), "#d35400")
ax = fig.add_subplot(gs[1]); u0 = E[0] if False else None
# section along the leg: slice at the E height (u,t)
def loc_leg(m): return m
for n in ("link1", "link2", "S2_horn", "spool_E", "chain1", "chain2", "elbow_stud", "cage_plate", "cage_post_205", "cage_post_245", "lock_bracket_elbow", "lock_housing_elbow", "S2_servo", "tens1", "tens2"):
    if n in sol: top_slice(ax, sol[n][0], COL[n], E[1] if False else E[1], ec="k", lw=0.4, alpha=0.9, z=3 + ORDER.index(n) * 0.01)
ax.set_aspect("equal"); ax.set_xlim(E[0] - 40, E[0] + 40); ax.set_ylim(-40, 32); ax.set_xlabel("u (mm)"); ax.set_ylabel("t (mm)")
ax.set_title("B  slice at the elbow-axis height (u,t)", fontsize=9)
ax = fig.add_subplot(gs[2]); ax.axis("off"); y = Y10
lines = ["Elbow cage and lock mounting, round 2 [CAD + calc]", "  outer plate t = 22.5..26.2, 2 posts r 2 at 205 / 245 deg, 14.5 mm from E",
         "  elbow lock housing moved 270 -> 290 deg; bracket (link-1 layer) holds it",
         f"  shoulder lock rib to dome shell: overlap {Y2['t1.0']['rib_x_dome']:.0f} mm3, outside R150 {Y2['t1.0']['rib_outside_R150']:.0f}",
         f"  lug S x dome floor {Y2['t1.0']['lug_x_dome']:.0f} of {Y2['t1.0']['lug_volume']:.0f} mm3 (embedded in the 2 mm floor)", "",
         "Elbow stud loads (4 legs / 3 legs): spool resultant 148 / 180 N,", "  stud bending 136 / 165 MPa (steel 450 assumed), SF 3.3 / 2.7",
         "  horn root reaction 71 / 86 N on the servo output", "  (no datasheet limit found in the repo)", "",
         "Not designed: stud-to-servo-shaft hub (the stud has to", "replace the output screw), master link, assembly order."]
ax.text(0.0, 1.0, "\n".join(lines), va="top", fontsize=9, family="monospace")
fig.suptitle("Cephalo-3 leg, round 2: elbow cage and lock mounting [CAD manifold3d, mm]", fontsize=11); fig.tight_layout(rect=[0, 0.02, 1, 0.94])
fig.savefig(f"{FIG4}/fig2_elbow_cage.png", dpi=130); plt.close(fig); print("fig2")
