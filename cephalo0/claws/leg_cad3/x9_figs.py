"""leg_cad3 x9: figures (matplotlib), each written as soon as it exists.  fig1 side views, fig2 wrist-pin stack sections and top view, fig3 before/after numbers."""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad3")
from x0_lib import *
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.path import Path
from matplotlib.patches import PathPatch, Rectangle
J = lambda n: json.load(open(f"{RES3}/{n}.json"))
F = J("x3_f_free"); X4 = J("x4_stance_mass"); X5 = J("x5_tensioner"); X6 = J("x6_wrist"); X8 = J("x8_lock")
geo = dict(GEO_NEW, a_c=FINAL["a_c"]); ly = layers(FINAL["WC"], FINAL["tc"])
LOCKD = dict(which=("shoulder", "elbow"))
ENV = Env3(DP_NEW, geo, ly, tens=dict(s1=(3.2, 3.2), s2=(2.5, 2.5)), lock=LOCKD, label="final+lock")
COL = dict(S1_servo="#3b4a63", S2_servo="#3b4a63", S1_horn="#e6c229", S2_horn="#e6c229", link1="#1f9e89", link2="#46c2a8", chain1="#222222", chain2="#444444", spool_E="#e8745f", sprocket_W="#e8745f", sprocket_S="#c0392b",
           dowels="#888888", lug_S="#888888", wrist_pin="#888888", elbow_stud="#888888", tens1="#7b3fa0", tens2="#7b3fa0", bulge1="#555555", bulge2="#555555",
           lock_pin_shoulder="#d35400", lock_housing_shoulder="#e67e22", lock_servo_shoulder="#f5b041", lock_pin_elbow="#d35400", lock_housing_elbow="#e67e22", lock_servo_elbow="#f5b041")
ORDER = ["sprocket_S", "lug_S", "chain1", "chain2", "bulge1", "bulge2", "spool_E", "sprocket_W", "link2", "link1", "S1_servo", "S2_servo", "S1_horn", "S2_horn", "tens1", "tens2", "elbow_stud", "wrist_pin", "dowels",
         "lock_housing_shoulder", "lock_servo_shoulder", "lock_pin_shoulder", "lock_housing_elbow", "lock_servo_elbow", "lock_pin_elbow"]
def loc(m): return rotz(m, -45.0).rotate([90, 0, 0])
def polys(cs): return [np.asarray(p) for p in cs.to_polygons()]
def patch(ax, pl, fc, ec="k", lw=0.5, alpha=1.0, z=2, ls="-", flip=True):
    if not pl: return
    verts, codes = [], []
    for p in pl:
        p = np.asarray(p).copy()
        if flip: p[:, 1] *= -1
        verts += list(p) + [p[0]]; codes += [Path.MOVETO] + [Path.LINETO] * (len(p) - 1) + [Path.CLOSEPOLY]
    ax.add_patch(PathPatch(Path(verts, codes), fc=fc, ec=ec, lw=lw, alpha=alpha, zorder=z, ls=ls))
def section(ax, m, t0, fc, **kw): patch(ax, polys(loc(m).slice(t0)), fc, **kw)
def silhouette(ax, m, fc, **kw): patch(ax, polys(loc(m).project()), fc, **kw)
def note(ax, txt, xy, xyt, c="k", fs=7.5): ax.annotate(txt, xy, xytext=xyt, fontsize=fs, color=c, arrowprops=dict(arrowstyle="-", lw=0.6, color=c), zorder=10, bbox=dict(fc="white", ec="none", pad=0.8, alpha=0.88))
def draw_pose(ax, env, t, sec_t=0.0, secs_only=False, skip=()):
    k, sol = env.sol(t); T = (k["du"], k["dz"])
    section(ax, dome_world(), sec_t, "#d5d9df", ec="#555555", lw=0.6, z=1); section(ax, claw_pos(env.claw0, *T, 0), sec_t, "#f2a03d", ec="#b86a0c", lw=0.8, z=2)
    for n in ORDER:
        if n not in sol or n in skip: continue
        m, g = sol[n]
        (section if secs_only else silhouette)(ax, to_world(m, 0), sec_t, COL[n], ec="k", lw=0.4, alpha=0.9, z=3 + ORDER.index(n) * 0.01) if secs_only else silhouette(ax, to_world(m, 0), COL[n], ec="k", lw=0.4, alpha=0.9, z=3 + ORDER.index(n) * 0.01)
    ax.set_aspect("equal"); ax.set_xticks([]); ax.set_yticks([]); return k, sol
ST = F["stance"]; OLD = dict(foot=206.2, dome=215.4, tip=33.5)
# ============================================================ FIGURE 1
fig = plt.figure(figsize=(19, 7.2)); gs = fig.add_gridspec(1, 3, width_ratios=[1.45, 1.0, 1.0])
ax = fig.add_subplot(gs[0]); k, sol = draw_pose(ax, ENV, 1.0)
zf = kin(1.0, geo, DP_NEW)["A_s"][1] - (R + geo["z_pin"]); P0, E, A = k["P0"], k["E"], k["A"]
ax.axhline(zf, color="k", lw=1.2, ls="--", zorder=0)
note(ax, "dome shell (2 mm skin)", (-60, 1.0), (-160, 120)); note(ax, "S1 shoulder servo", (P0[0] - 20, 8), (-10, 75))
note(ax, "link 1: 92.0 mm (38 links)", (P0[0] + 45, -12), (150, 118), "#0b6b5c"); note(ax, "S2 elbow servo", (E[0] - 8, E[1] + 20), (20, -70), "#3b4a63")
note(ax, "link 2: 53.9 mm (26 links)", (E[0] + 4, E[1] - 25), (170, -120), "#2a9d8b")
note(ax, "orange: shoulder + elbow detent locks (housings,\ncam servo boxes; sizes assumed)", (P0[0] + 8, P0[1] + 22), (-165, 40), "#d35400")
note(ax, "wrist: aluminium flange + 3 dowels\ninto the claw wall", (A[0], A[1]), (A[0] + 40, A[1] + 70), "#c0392b")
ax.annotate("", (100, 0), (100, zf), arrowprops=dict(arrowstyle="<->", lw=0.8)); ax.text(92, zf / 2, f"dome base {ST['dome_base_height_mm']:.1f} mm", rotation=90, va="center", ha="right", fontsize=8)
ax.annotate("", (0, zf + 14), (A[0] - 20, zf + 14), arrowprops=dict(arrowstyle="<->", lw=0.8)); ax.text((A[0] - 20) / 2, zf + 20, f"foot radius {ST['foot_radius_mm']:.1f} mm (was {OLD['foot']})", ha="center", fontsize=8)
ax.set_xlim(-170, 420); ax.set_ylim(zf - 40, 150)
ax.set_title(f"A  standing, one leg (radial plane). Tip angle {X4['stance']['tip_angle_deg']:.1f} deg, shoulder travel {ST['shoulder_travel_deg']:.0f} deg, elbow {ST['elbow_travel_deg']:.0f} deg", fontsize=9)
cl = F["raw_named_mm3"][0]
for axx, sec_t, ttl in ((fig.add_subplot(gs[1]), 0.0, "B  closed ball, radial plane t = 0 (parts projected)"), (fig.add_subplot(gs[2]), -25.0, "C  closed ball, section at t = -25 mm (servo bodies)")):
    draw_pose(axx, ENV, 0.0, sec_t=sec_t, secs_only=(sec_t != 0.0)); th = np.linspace(0, 2 * np.pi, 400); rr = math.sqrt(R * R - sec_t ** 2); axx.plot(rr * np.cos(th), rr * np.sin(th), "k:", lw=0.8, zorder=5)
    axx.set_xlim(-40, 175); axx.set_ylim(-115, 25); axx.set_title(ttl, fontsize=9)
rl = F["relief_needed_mm3"]
fig.text(0.02, 0.02, f"CLOSED BALL, raw volumes before any relief [CAD, mm3]: outside R150 = {F['outside_R150_closed_mm3']:.0f}; leg vs dome {cl['vs_dome']:.0f}; vs own claw {cl['vs_own_claw']:.0f}; vs neighbour claws {cl['vs_other_claws']:.1f}; vs other legs {cl['vs_other_legs']:.0f}.   "
         f"Relief needed per leg: dome slot {rl['dome_slot']:.0f}, own groove {rl['own_claw_groove']:.0f}, neighbour windows {rl['neighbour_claw_windows_each']:.1f} each, dome skin notch {rl['dome_skin_notch']:.0f}; residual after relief at 53 poses = 0.\n"
         f"Chain drawn at the real 8.61 mm over pins [web, one vendor]; wrist pin {geo['a_c']:.0f} mm from the claw spine (was 20) so the wide stack clears the lune walls. Lock housings, cam servo boxes 23 x 12 x 25 mm and the dome mounting of the shoulder housing are ASSUMED, not designed.", fontsize=8.2)
fig.suptitle("Cephalo-3 leg with the REAL chain width: standing and closed [CAD manifold3d, mm]", fontsize=11); fig.tight_layout(rect=[0, 0.07, 1, 0.95])
fig.savefig(f"{FIG3}/fig1_leg_real_width.png", dpi=130); plt.close(fig); print("fig1")
# ============================================================ FIGURE 2: stack sections at the wrist pin (t,z) and a top view (u,t)
k, sol = ENV.sol(1.0); A = k["A"]; a_c = geo["a_c"]
def tz_section(ax, local_solid, fc, u0, **kw):
    """section of a LOCAL-frame solid at u = u0: plot t horizontal, z vertical"""
    sl = local_solid ^ box(u0 - 0.05, u0 + 0.05, -200, 200, -400, 400)
    if sl.is_empty(): return
    pr = sl.rotate([0, 90, 0]).project()            # (x,y,z) -> (z, y, -x): X = z, Y = t
    pl = [np.asarray(p)[:, ::-1] for p in polys(pr)]  # -> (t, z)
    patch(ax, pl, fc, flip=False, **kw)
T = (k["du"], k["dz"])
def local_of(m_world): return rotz(m_world, -45.0)
claw_loc = local_of(claw_pos(ENV.claw0, *T, 0))
fig, axs = plt.subplots(1, 3, figsize=(19, 6.6), gridspec_kw=dict(width_ratios=[1.2, 1.0, 1.0]))
ax = axs[0]; u0 = A[0]
tz_section(ax, claw_loc, "#f2a03d", u0, ec="#b86a0c", lw=0.8, z=1)
for n in ("link2", "sprocket_W", "chain2", "chain1", "dowels", "wrist_pin", "spool_E", "link1", "S2_servo", "S2_horn", "lug_S", "sprocket_S", "elbow_stud"):
    m, g = sol[n]; tz_section(ax, m, COL[n], u0, ec="k", lw=0.4, alpha=0.9, z=3 + ORDER.index(n) * 0.01)
for lab, rng, dy in (("link 2", ly["link2"], 20), ("chain 2", ly["stage2"], 27), ("flange", (ly["stage2"][1] + GAP, ly["stage2"][1] + GAP + W_FLANGE_T), 34)):
    ax.text(mid(rng) + (3 if lab == "link 2" else 0), A[1] + dy, lab, ha="center", fontsize=7)
ax.axvline(0, color="#888", lw=0.5); ax.set_aspect("equal"); ax.set_xlim(-45, 45); ax.set_ylim(A[1] - 35, A[1] + 38); ax.set_xlabel("t (mm, across the leg)"); ax.set_ylabel("z (mm)")
ax.set_title("A  section through the wrist pin, standing: claw (orange), slot, flange, dowel holes", fontsize=8.6)
# top view: z-slice at the wrist pin height, (u,t)
ax = axs[1]
def top_slice(ax, m_local, fc, z0, **kw):
    sl = m_local ^ box(-400, 400, -200, 200, z0 - 0.05, z0 + 0.05)
    if sl.is_empty(): return
    patch(ax, polys(sl.project()), fc, flip=False, **kw)
top_slice(ax, claw_loc, "#f2a03d", A[1], ec="#b86a0c", lw=0.8, z=1)
for n in ("link2", "sprocket_W", "chain2", "chain1", "dowels", "wrist_pin", "spool_E", "S2_servo", "link1", "lug_S"):
    m, g = sol[n]; top_slice(ax, m, COL[n], A[1], ec="k", lw=0.4, alpha=0.9, z=3 + ORDER.index(n) * 0.01)
uu = np.array([A[0] - 40, A[0] + 40]); ax.plot(uu, uu - T[0], "r--", lw=0.8); ax.plot(uu, -(uu - T[0]), "r--", lw=0.8)
ax.set_aspect("equal"); ax.set_xlim(A[0] - 38, A[0] + 38); ax.set_ylim(-48, 48); ax.set_xlabel("u (mm, radial)"); ax.set_ylabel("t (mm)")
ax.set_title("B  slice at the wrist-pin height (u,t); red dashed = flat lune walls", fontsize=8.6)
# layer chart
ax = axs[2]; ax.axis("off"); rows = [("servo body (STS3215)", ly["body"]), ("link 1", ly["link1"]), ("horn", ly["horn"]), ("link 2", ly["link2"]), ("chain 2 (stage 2)", ly["stage2"]), ("chain 1 (stage 1)", ly["stage1"]), ("lug", ly["lug"])]
ax2 = fig.add_axes([0.70, 0.15, 0.27, 0.62])
for i, (nm, rg) in enumerate(rows):
    ax2.barh(i, rg[1] - rg[0], left=rg[0], color=["#3b4a63", "#1f9e89", "#e6c229", "#46c2a8", "#444", "#222", "#888"][i], edgecolor="k"); ax2.text(rg[1] + 1, i, f"{rg[0]:.1f}..{rg[1]:.1f}", va="center", fontsize=7)
ax2.set_yticks(range(len(rows))); ax2.set_yticklabels([r[0] for r in rows], fontsize=8); ax2.invert_yaxis(); ax2.set_xlabel("t (mm)"); ax2.set_xlim(-45, 38)
ax2.set_title("C  layers along t (gap 0.3 mm)", fontsize=9)
b6 = X6["breakout_ring_solid_fraction_in_claw"]; wm = None
fig.text(0.02, 0.02, "Wrist joint [CAD + calc]: 10 mm aluminium flange (assumed) on the sprocket drives the claw through 3 x 2 mm steel dowels on a 7 mm circle at 270/30/150 deg; the pin carries only the chain pull (128 N at 4 kg, 4 legs).\n"
         f"Ring of claw material around each dowel hole (1.0 = fully surrounded): 270 deg {b6['dowel_270']['r1.05-4.05']:.2f}, 30 deg {b6['dowel_30']['r1.05-4.05']:.2f}, 150 deg {b6['dowel_150']['r1.05-4.05']:.2f}.  Chain-2 ring to the flat wall: 0.66 mm margin at a_c = 29 (negative below 28.3).  Dowel/flange fits are 0.1 mm, below FDM tolerance: untested.", fontsize=8.2)
fig.suptitle("Stack across the leg, standing pose [CAD manifold3d, mm]", fontsize=11); fig.tight_layout(rect=[0, 0.07, 0.69, 0.95])
fig.savefig(f"{FIG3}/fig2_wrist_stack.png", dpi=130); plt.close(fig); print("fig2")
# ============================================================ FIGURE 3: before/after
fig, axs = plt.subplots(1, 3, figsize=(17, 5.4))
ax = axs[0]; labs = ["design\npoint", "leg_cad\n(3.2 mm\nchain)", "leg_cad2", "leg_cad3\n(real\nchain)"]; vals = [231, 204, 206.2, ST["foot_radius_mm"]]
b = ax.bar(labs, vals, color=["#bbb", "#9bb", "#9bb", "#f2a03d"]); [ax.text(i, v + 2, f"{v:.0f}", ha="center", fontsize=9) for i, v in enumerate(vals)]; ax.set_ylim(150, 245); ax.set_title("A  foot radius at standing (mm)", fontsize=10)
ax = axs[1]; keys = ["dome slot", "own-claw\ngroove", "neighbour\nwindows (x1)", "dome skin\nnotch"]; old = [666, 225, 46, 71]; new = [rl["dome_slot"], rl["own_claw_groove"], rl["neighbour_claw_windows_each"], rl["dome_skin_notch"]]
x = np.arange(4); ax.bar(x - 0.2, old, 0.4, label="leg_cad2 (3.2 mm chain)", color="#9bb"); ax.bar(x + 0.2, new, 0.4, label="leg_cad3 (real chain)", color="#f2a03d"); [ax.text(i + 0.2, v + 12, f"{v:.0f}", ha="center", fontsize=8) for i, v in enumerate(new)]
ax.set_xticks(x); ax.set_xticklabels(keys, fontsize=8); ax.legend(fontsize=8); ax.set_title("B  relief cut needed per leg (mm3)", fontsize=10)
ax = axs[2]; ax.axis("off"); X10 = J("x10_corrections"); s = X10["statics_4kg_mu0p4"]; e = X10["endurance_4kg_63p9Wh"]["claw_weight_only"]; wl = X10["wrist_loads_a29_with_claw_weight"]["4legs"]
lines = [f"Shoulder torque, 4 kg, 4 legs: {s['4legs']['with_claw_weight']['shoulder_Nm']:.2f} N m = {s['4legs']['with_claw_weight']['shoulder_over_0p98']:.2f}x STS3215 repo continuous",
         f"  3 legs {s['3legs']['with_claw_weight']['shoulder_Nm']:.2f} N m = {s['3legs']['with_claw_weight']['shoulder_over_0p98']:.2f}x   (claw weight included)",
         f"Elbow {s['4legs']['with_claw_weight']['elbow_Nm']:.2f} N m, wrist {s['4legs']['with_claw_weight']['wrist_Nm']:.2f} N m (4 legs)",
         f"Tip angle {X4['stance']['tip_angle_deg']:.1f} deg (rest-of-robot CG 45 mm above dome base, assumed)",
         f"Chain-drive hardware {X4['chain_drive_system_per_leg_g']:.0f} g per leg; claw {X4['stance']['claw_mass_g']:.0f} g",
         f"PETG dowel peak bearing {wl['equal']['peak_bearing_mouth_MPa']:.0f}-{wl['two_carry']['peak_bearing_mouth_MPa']:.0f} MPa vs 19 allowable: FAILS as drawn",
         "Standing, 63.9 Wh usable (repo pack), 8.99 W electronics [calc]:",
         f"  no lock:            {e['A_repo_linear']['none']['minutes']:.0f} min (law A) / {e['B_copper_only']['none']['minutes']:.0f} min (law B)",
         f"  shoulder lock only: {e['A_repo_linear']['shoulder_lock_only']['minutes']:.0f} / {e['B_copper_only']['shoulder_lock_only']['minutes']:.0f} min",
         f"  both locks, servos off: {e['A_repo_linear']['both_locks_servos_off']['minutes']/60:.1f} h  (lock servos left idle: {e['A_repo_linear']['both_locks_servos_idle_0p6W_each']['minutes']/60:.1f} h)",
         "Locks are CAD boxes only; mounting and cam servo size assumed."]
ax.text(0.0, 1.0, "\n".join(lines), va="top", fontsize=9, family="monospace"); ax.set_title("C  loads and endurance", fontsize=10)
fig.suptitle("Cephalo-3 real-chain-width redo: what changed [CAD + calc, nothing built]", fontsize=11); fig.tight_layout(rect=[0, 0, 1, 0.94])
fig.savefig(f"{FIG3}/fig3_before_after.png", dpi=130); plt.close(fig); print("fig3")
