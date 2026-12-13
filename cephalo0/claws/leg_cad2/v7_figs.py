"""leg_cad2 v7: five figures (matplotlib only), each written as soon as it exists.
fig1 standing side view + closed-ball sections (new lengths, tensioners); fig2 tensioner detail both stages; fig3 wrist torque joint section; fig4 before/after table; fig5 shoulder servo options + lock sketch."""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/leg_cad2")
from v0_lib import *
import v3_wrist
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.path import Path
from matplotlib.patches import PathPatch, Circle, Rectangle, FancyArrowPatch

J = lambda n: json.load(open(f"{RES2}/{n}.json"))
v1, v2, v3, v4, v6 = J("v1_chain_length"), J("v2_tensioner"), J("v3_wrist"), J("v4_servo"), J("v6_loads_mass")
V5 = {n: J(f"v5_{n}") for n in ("old_model", "new_len_old_band", "final_no_tens", "final", "final_worn", "final_clear0p5", "old_clear0p5", "final_lock")}
dn, dw = v2["deflections_used_mm"]["new"], v2["deflections_used_mm"]["worn"]
ENVF = Env(DP_NEW, GEO_NEW, tb=PLATE_H, tens=dict(d1=dn[0], d2=dn[1]), label="final")
claw0 = ENVF.claw0; dome_w = dome_world()
COL = dict(S1_servo="#3b4a63", S2_servo="#3b4a63", S1_horn="#e6c229", S2_horn="#e6c229", link1="#1f9e89", link2="#46c2a8", pulley_S="#c0392b", pulley_E1="#c0392b", pulley_E2="#e8745f", pulley_W="#e8745f",
           belt1="#222222", belt2="#222222", elbow_stud="#888888", wrist_pin="#888888", lug_S="#888888", tens1="#7b3fa0", tens2="#7b3fa0", bulge1="#555555", bulge2="#555555", lock_tab="#d35400")

def loc(m): return rotz(m, -45.0).rotate([90, 0, 0])
def polys(cs): return [np.asarray(p) for p in cs.to_polygons()]
def patch(ax, pl, fc, ec="k", lw=0.5, alpha=1.0, z=2, ls="-"):
    if not pl: return
    verts, codes = [], []
    for p in pl:
        p = np.asarray(p).copy(); p[:, 1] *= -1
        verts += list(p) + [p[0]]; codes += [Path.MOVETO] + [Path.LINETO] * (len(p) - 1) + [Path.CLOSEPOLY]
    ax.add_patch(PathPatch(Path(verts, codes), fc=fc, ec=ec, lw=lw, alpha=alpha, zorder=z, ls=ls))
def section(ax, m, t0, fc, **kw): patch(ax, polys(loc(m).slice(t0)), fc, **kw)
def silhouette(ax, m, fc, **kw): patch(ax, polys(loc(m).project()), fc, **kw)
def note(ax, txt, xy, xyt, c="k", fs=7.5): ax.annotate(txt, xy, xytext=xyt, fontsize=fs, color=c, arrowprops=dict(arrowstyle="-", lw=0.6, color=c), zorder=10, bbox=dict(fc="white", ec="none", pad=0.8, alpha=0.88))
ORDER = ["pulley_S", "lug_S", "belt1", "belt2", "bulge1", "bulge2", "pulley_E1", "pulley_E2", "pulley_W", "link2", "link1", "S1_servo", "S2_servo", "S1_horn", "S2_horn", "tens1", "tens2", "elbow_stud", "wrist_pin", "lock_tab"]
def draw_pose(ax, env, t, sec_t=0.0, floor=True, secs_only=None):
    k, sol = env.sol(t); T = (k["du"], k["dz"])
    section(ax, dome_w, sec_t, "#d5d9df", ec="#555555", lw=0.6, z=1); section(ax, claw_pos(env.claw0, *T, 0), sec_t, "#f2a03d", ec="#b86a0c", lw=0.8, z=2)
    for n in ORDER:
        if n not in sol: continue
        m, g = sol[n]
        if secs_only: section(ax, to_world(m, 0), sec_t, COL[n], ec="k", lw=0.4, alpha=0.95, z=3 + ORDER.index(n) * 0.01)
        else: silhouette(ax, to_world(m, 0), COL[n], ec="k", lw=0.4, alpha=0.85, z=3 + ORDER.index(n) * 0.01)
    if floor:
        zf = kin(1.0, env.geo, env.dp)["A_s"][1] - (R + env.geo["z_pin"]); ax.axhline(zf, color="k", lw=1.2, ls="--", zorder=0)
    ax.set_aspect("equal"); ax.set_xticks([]); ax.set_yticks([]); return k, sol
F5 = V5["final"]; STf = F5["stance"]; STo = V5["old_model"]["stance"]
# ============================================================ FIGURE 1
fig = plt.figure(figsize=(19, 7.2)); gs = fig.add_gridspec(1, 3, width_ratios=[1.45, 1.0, 1.0])
ax = fig.add_subplot(gs[0]); k, sol = draw_pose(ax, ENVF, 1.0)
zf = kin(1.0, GEO_NEW, DP_NEW)["A_s"][1] - (R + GEO_NEW["z_pin"]); P0, E, A = k["P0"], k["E"], k["A"]
note(ax, "dome shell (2 mm skin, base plate,\nS1 pocket + slot)", (-60, 1.0), (-160, 120)); note(ax, "S1 shoulder servo\n(STS3215 box)", (P0[0] - 20, 8), (-10, 75))
note(ax, f"link 1: {DP_NEW['L1']:.1f} mm (C0 92.075, 38 links)", (P0[0] + 45, -12), (150, 118), "#0b6b5c"); note(ax, "S2 elbow servo", (E[0] - 8, E[1] + 20), (20, -70), "#3b4a63")
note(ax, f"link 2: {DP_NEW['L2']:.1f} mm (C0 53.975, 26 links)", (E[0] + 4, E[1] - 25), (170, -120), "#2a9d8b")
note(ax, "tensioner shoes (purple) inside both\nchain loops; bulged strands at the new state", (0.5 * (P0[0] + E[0]) + 5, 0.5 * (P0[1] + E[1]) + 3), (60, 40), "#7b3fa0")
note(ax, "wrist: sprocket W bolted to the claw wall\n(3 x M2), pin carries force only", (A[0], A[1]), (A[0] + 40, A[1] + 70), "#c0392b")
note(ax, "claw: open-top 2 mm PETG shell", (A[0] + 70, A[1] - 90), (A[0] + 15, A[1] - 150), "#b86a0c")
ax.annotate("", (100, 0), (100, zf), arrowprops=dict(arrowstyle="<->", lw=0.8)); ax.text(92, zf / 2, f"dome base {STf['dome_base_height_mm']:.1f} mm (was {STo['dome_base_height_mm']:.1f})", rotation=90, va="center", ha="right", fontsize=8)
ax.annotate("", (0, zf + 14), (A[0] - 20, zf + 14), arrowprops=dict(arrowstyle="<->", lw=0.8)); ax.text((A[0] - 20) / 2 - 30, zf + 20, f"foot radius {STf['foot_radius_mm']:.1f} mm (was {STo['foot_radius_mm']:.1f})", ha="center", fontsize=8)
ax.set_xlim(-170, 420); ax.set_ylim(zf - 40, 150); ax.set_title(f"A  standing, one leg (radial plane). Tip angle {STf['tip_angle_4kg_deg']:.1f} deg (was {STo['tip_angle_4kg_deg']:.1f}), shoulder {STf['shoulder_travel_deg']:.1f} deg, elbow {STf['elbow_travel_deg']:.1f} deg", fontsize=9)
cl = F5["raw_named_mm3"][0]
for ax, sec_t, ttl in ((fig.add_subplot(gs[1]), 0.0, "B  closed ball, radial plane t = 0 (parts projected)"), (fig.add_subplot(gs[2]), -25.0, "C  closed ball, section at t = -25 mm (servo bodies)")):
    draw_pose(ax, ENVF, 0.0, sec_t=sec_t, floor=False, secs_only=(sec_t != 0.0)); th = np.linspace(0, 2 * np.pi, 400); rr = math.sqrt(R * R - sec_t ** 2); ax.plot(rr * np.cos(th), rr * np.sin(th), "k:", lw=0.8, zorder=5)
    ax.set_xlim(-40, 175); ax.set_ylim(-115, 25); ax.axhline(0, color="#777", lw=0.5); ax.set_title(ttl, fontsize=9)
fig.text(0.02, 0.02, f"CLOSED BALL, raw volumes before any relief [CAD, mm3]: outside R150 = {F5['outside_R150_closed_mm3']:.0f}; leg vs dome {cl['vs_dome']:.0f}; vs own claw {cl['vs_own_claw']:.0f}; vs neighbour claws {cl['vs_other_claws']:.0f}; vs other legs {cl['vs_other_legs']:.0f}.   "
         f"Relief needed per leg: dome slot {F5['relief_needed_mm3']['dome_slot_and_pockets']:.0f}, own groove {F5['relief_needed_mm3']['own_claw_groove']:.0f}, neighbour windows {F5['relief_needed_mm3']['neighbour_claw_windows_each']:.0f} each, skin notch {F5['relief_needed_mm3']['dome_skin_notch']:.0f}.\n"
         "Chain drawn with the 5.84 mm plate height [web], sprockets 21.2 mm, layers 3.2 mm (the real chain is wider than the layer: not modelled).  Dotted = R150.", fontsize=8.5)
fig.suptitle("Cephalo-3 leg, new link lengths (chain-taut 92.0 / 53.9 mm), tensioners and wrist joint [CAD manifold3d, mm]", fontsize=11); fig.tight_layout(rect=[0, 0.06, 1, 0.95])
fig.text(0.5, 0.915, "CHECKED, CORRECTIONS: tip angle ~33.5 deg (not 34.0); chain drawn 3.2 mm wide, real ANSI-25 is 4.7-7.9 mm, so 'fits' is unproven.", ha="center", va="center", fontsize=7.5, color="#b00020", weight="bold"); fig.savefig(FIG2 + "/fig1_standing_and_closed_ball.png", dpi=130); plt.close(fig); print("fig1", flush=True)

# ============================================================ FIGURE 2 tensioner detail
def stage_panel(ax, C, d_new, d_wrn, link_w, sz, ttl):
    h = C / 2; th = np.linspace(0, 2 * np.pi, 120)
    ax.add_patch(Rectangle((-h - 2, -link_w / 2), C + 4, link_w, fc="#e3f1ee", ec="#1f9e89", lw=0.8, zorder=0))
    for x0 in (-h, h):
        ax.add_patch(Circle((x0, 0), R_OD, fc="#f0b0a5", ec="#c0392b", lw=1, zorder=2)); ax.add_patch(Circle((x0, 0), RP, fc="none", ec="#c0392b", lw=0.6, ls="--", zorder=3)); ax.add_patch(Circle((x0, 0), 2.0, fc="#888", ec="k", lw=0.5, zorder=4))
    for s in (1, -1):
        ax.fill_between([-h, h], [s * (RP - PLATE_H / 2)] * 2, [s * (RP + PLATE_H / 2)] * 2, color="#cfcfcf", alpha=0.6, zorder=1)                  # taut strand plate band
        ax.plot([-h, h], [s * RP] * 2, color="#555", lw=0.7, zorder=3)
        xs = np.array([-h, 0, h]); ax.plot(xs, s * (RP + np.array([0, d_new, 0])), color="k", lw=1.6, zorder=5); ax.plot(xs, s * (RP + np.array([0, d_wrn, 0])), color="#c0392b", lw=1.4, ls="--", zorder=5)
    for d, c_ in ((d_new, "#7b3fa0"),):
        for s in (1, -1):
            yo = RP - PLATE_H / 2 + d
            ax.add_patch(Rectangle((-3, s * (yo - 2.0) if s > 0 else -yo), 6, 2.0, fc=c_, ec="k", lw=0.5, zorder=6))       # pad
            ax.add_patch(Rectangle((-1.5, s * 3.0 if s > 0 else -(yo - 2.0)), 3, (yo - 2.0 - 3.0), fc="#b9a0cc", ec="k", lw=0.4, zorder=6))
        ax.add_patch(Rectangle((-4, -3.5), 8, 7, fc="#9b6fb8", ec="k", lw=0.5, zorder=6))
        yy = np.linspace(-3.0, 3.0, 17); ax.plot(0.9 * np.cos(np.linspace(0, 14 * np.pi, 17)), yy, color="k", lw=0.6, zorder=7)
    ax.set_aspect("equal"); ax.set_xlim(-h - R_OD - 3, h + R_OD + 3); ax.set_ylim(-RP - d_wrn - 8, RP + d_wrn + 8); ax.set_title(ttl, fontsize=9)
    ax.text(0, RP + d_wrn + 4.8, f"new {d_new:.2f} mm (solid)   worn {d_wrn:.2f} mm (red dashed)   per strand", ha="center", fontsize=8)
    ax.text(0, -RP - d_wrn - 6.2, "pad faces on the inner plate edges (y = +/-6.36 + delta); spring between two plungers", ha="center", fontsize=7.5)
fig = plt.figure(figsize=(17, 10.5)); gs = fig.add_gridspec(2, 2, height_ratios=[1.0, 0.85])
s1, s2 = v2["sizing"]["stage1"], v2["sizing"]["stage2"]
stage_panel(fig.add_subplot(gs[0, 0]), DP_NEW["L1"], dn[0], dw[0], 14.0, "1", f"stage 1 (shoulder - elbow), 38 links, C = {DP_NEW['L1']:.1f} mm, shoe fixed on link 1 by a 5 mm post")
stage_panel(fig.add_subplot(gs[0, 1]), DP_NEW["L2"], dn[1], dw[1], 12.0, "2", f"stage 2 (elbow - wrist), 26 links, C = {DP_NEW['L2']:.1f} mm, shoe fixed on link 2")
ax = fig.add_subplot(gs[1, 0]); sl = np.linspace(0, 1.6, 60)
for nm, s_, c_ in (("stage 1", s1, "#1f77b4"), ("stage 2", s2, "#d62728")):
    C = s_["chord_mm"]; Sn = s_["slack_new_mm"]; dn_ = s_["delta_new_each_mm"]; k_ = s_["spring"]["rate_N_per_mm"]; Fn = s_["spring"]["F_at_new_N"]; Ts_ = []
    for S in Sn + sl:
        d = strand_d = math.sqrt((C / 2 + S / 4) ** 2 - (C / 2) ** 2); F = Fn - 2 * k_ * (d - dn_); Ts_.append(max(F, 0) * math.hypot(C / 2, d) / (2 * d))
    ax.plot(Sn + sl - Sn, Ts_, c_, label=f"{nm}: k {k_:.2f} N/mm, {s_['spring']['active_coils']:.0f} coils"); ax.axvline(s_["slack_worn_mm"] - Sn, color=c_, ls=":", lw=0.8)
ax.axhline(20, color="k", lw=0.5, ls="--"); ax.set_xlabel("extra chain slack from stretch beyond the new state, mm of chain length (dotted = 0.2 percent of chain length)"); ax.set_ylabel("slack-side tension kept by the shoe, N")
ax.set_title("slack-side tension versus wear: 20 N new (assumed), falls as the pads extend", fontsize=9); ax.legend(fontsize=8); ax.grid(alpha=0.3)
ax = fig.add_subplot(gs[1, 1]); ax.axis("off")
add = v2["added_by_tensioner_vs_baseline_mm3"]["shoe_new"]; addw = v2["added_by_tensioner_vs_baseline_mm3"]["shoe_worn"]
rows = [["", "stage 1", "stage 2"],
        ["chain length / links", f"{s1['chain_length_mm']:.0f} mm / 38", f"{s2['chain_length_mm']:.0f} mm / 26"],
        ["slack to take up, new (0.3 play + 0.15 set) [assumed]", f"{s1['slack_new_mm']:.2f} mm", f"{s2['slack_new_mm']:.2f} mm"],
        ["stretch allowance 0.2 percent [assumed]", f"+{s1['slack_worn_mm']-s1['slack_new_mm']:.2f} mm", f"+{s2['slack_worn_mm']-s2['slack_new_mm']:.2f} mm"],
        ["pad stroke from retracted: new / worn", f"{dn[0]:.2f} / {dw[0]:.2f} mm", f"{dn[1]:.2f} / {dw[1]:.2f} mm"],
        ["pad force on strand: new / worn", f"{s1['spring']['F_at_new_N']:.2f} / {s1['spring']['F_at_worn_N']:.2f} N", f"{s2['spring']['F_at_new_N']:.2f} / {s2['spring']['F_at_worn_N']:.2f} N"],
        ["slack-side tension: new / worn", f"20 / {s1['spring']['tension_worn_N']:.0f} N", f"20 / {s2['spring']['tension_worn_N']:.0f} N"],
        ["spring 0.40 wire, D 3.2: rate / coils / free length", f"{s1['spring']['rate_N_per_mm']:.2f} N/mm / {s1['spring']['active_coils']:.0f} / {s1['spring']['free_length_estimate_mm']:.0f} mm", f"{s2['spring']['rate_N_per_mm']:.2f} N/mm / {s2['spring']['active_coils']:.0f} / {s2['spring']['free_length_estimate_mm']:.0f} mm"],
        ["spring shear at retracted stop (allow 900)", f"{s1['spring']['shear_stress_at_retracted_MPa']:.0f} MPa", f"{s2['spring']['shear_stress_at_retracted_MPa']:.0f} MPa (at the limit)"],
        ["orientation slop of the stage (shoe does not remove it)", f"{s1['load_reversal']['orientation_slop_deg']['new']:.1f} deg new, {s1['load_reversal']['orientation_slop_deg']['worn']:.1f} worn", f"{s2['load_reversal']['orientation_slop_deg']['new']:.1f} deg new, {s2['load_reversal']['orientation_slop_deg']['worn']:.1f} worn"]]
tb = ax.table(cellText=rows, cellLoc="left", loc="upper center", colWidths=[0.50, 0.25, 0.25]); tb.auto_set_font_size(False); tb.set_fontsize(7.8); tb.scale(1, 1.55)
for (r, c), cell in tb.get_celld().items():
    if r == 0: cell.set_facecolor("#dfe6ee")
mx = lambda L, q: max(x[q] for x in L)
ax.text(0.0, 0.02, "Collisions added by the shoes, raw [CAD, mm3, max over the 7 named poses]:\n" +
        f"  new state: dome +{mx(add,'vs_dome'):.0f}, own claw +{mx(add,'vs_own_claw'):.0f}, neighbours +{mx(add,'vs_other_claws'):.0f}, other legs +{mx(add,'vs_other_legs'):.0f};   worn state: dome +{mx(addw,'vs_dome'):.0f}, own claw +{mx(addw,'vs_own_claw'):.0f}.\n"
        "Shoe vs links, servos, sprockets, stud: 0 mm3 at all 7 poses.  Take-up: slotted S2 mount on link 1 and slotted horn screws of link 2, +0.5 mm each (not drawn).\n"
        "Rejected: eccentric/slotted sprockets (0.45 mm centre-distance swing over the sweep), leaf-spring slipper (stress), idler (same bulge law, more parts).", transform=ax.transAxes, fontsize=7.8, va="bottom")
fig.suptitle("Tensioners for both chain stages: double-acting inner slipper (PETG pads, one coil spring) on the link plate, inside the loop [CAD + calc]", fontsize=11); fig.tight_layout(rect=[0, 0, 1, 0.96])
fig.text(0.5, 0.004, 'CHECKED, CORRECTIONS: loaded pad stroke is 4.56/6.57 mm (stage 1) and 3.49/4.60 mm (stage 2) new/worn, 1.41x the values shown; 13.4 mm at foot is NEW only (worn 25.6 mm).', ha="center", va="bottom", fontsize=7.5, color="#b00020", weight="bold"); fig.savefig(FIG2 + "/fig2_tensioners_both_stages.png", dpi=130); plt.close(fig); print("fig2", flush=True)

# ============================================================ FIGURE 3 wrist torque joint
envw = Env(DP_NEW, GEO_NEW, tb=PLATE_H); sol, pts = v3_wrist.build_wrist(envw); k0 = kin(0.0, GEO_NEW, DP_NEW); A0 = k0["A"]; zA = float(A0[1])
fig, axs = plt.subplots(1, 2, figsize=(17, 7.2), gridspec_kw=dict(width_ratios=[1.35, 1.0]))
ax = axs[0]
def sl(m, fc, z=2, lw=0.6, a=1.0, ec="k"):
    cs = m.slice(zA); P = polys(cs)
    if not P: return
    verts, codes = [], []
    for p in P:
        q = np.c_[p[:, 1], p[:, 0] - A0[0]]; verts += list(q) + [q[0]]; codes += [Path.MOVETO] + [Path.LINETO] * (len(q) - 1) + [Path.CLOSEPOLY]
    ax.add_patch(PathPatch(Path(verts, codes), fc=fc, ec=ec, lw=lw, alpha=a, zorder=z))
sl(sol["claw_local"], "#f2a03d", 1); sl(sol["link2"], "#46c2a8", 2); sl(sol["bush_link2"], "#e6c229", 3); sl(sol["sprocket_W"], "#e8745f", 3); sl(sol["chain2"], "#222222", 2, a=0.5)
sl(sol["screws_M2x8"], "#34495e", 5); sl(sol["pin"], "#9aa0a6", 4); sl(sol["nut"], "#6c757d", 4)
ax.set_xlim(-16, 22); ax.set_ylim(-18, 18); ax.set_aspect("equal"); ax.axhline(0, color="#888", lw=0.4, ls="-."); ax.set_xlabel("t, mm (pin axis)"); ax.set_ylabel("u - u_pin, mm (section plane through the pin axis and the screw at 0 deg)")
note(ax, "claw: left wall (t < 0.9) and right wall 7.3 to 16", (-8, 10), (-15, 15), "#b86a0c"); note(ax, "link 2 (3 mm) on a bush 5.2 x 3 [assumed]", (2.5, -5), (-14, -14), "#2a9d8b"); note(ax, "sprocket W 3.2 mm, bore 4.05 on the pin;\nM2 tapped into it from the +t side", (5.6, 7.0), (8, 15), "#c0392b")
note(ax, "M2 x 8 screw, head in 4.2 counterbore\nin the claw wall: carries TORQUE only", (13.4, 5.2), (11.5, -13), "#34495e"); note(ax, "4 mm pin: force only, M3 end + nyloc nut", (14.5, 0), (15, 9), "#555")
ax.set_title("A  wrist stack section along the pin axis [CAD, closed pose]", fontsize=9)
ax = axs[1]; ax.set_aspect("equal"); ax.set_xlim(-16, 16); ax.set_ylim(-36, 14)
ax.add_patch(Circle((0, 0), R_OD, fc="#f0b0a5", ec="#c0392b")); ax.add_patch(Circle((0, 0), RP, fc="none", ec="#c0392b", ls="--", lw=0.7)); ax.add_patch(Circle((0, 0), 2.0, fc="#9aa0a6", ec="k")); ax.add_patch(Circle((0, 0), v3_wrist.RB, fc="none", ec="#34495e", ls=":", lw=0.8))
for a_ in (0, 120, 240):
    c = v3_wrist.RB * np.array([math.cos(math.radians(a_)), math.sin(math.radians(a_))]); ax.add_patch(Circle(c, 1.1, fc="#34495e", ec="k"))
    ax.add_patch(FancyArrowPatch(c, c + 5.5 * np.array([-math.sin(math.radians(a_)), math.cos(math.radians(a_))]), arrowstyle="-|>", mutation_scale=9, color="#2c3e50"))
ax.add_patch(FancyArrowPatch((RP * 0.0, -RP), (-6.8, -RP), arrowstyle="-|>", mutation_scale=10, color="k")); ax.text(-12, -RP - 2.6, f"chain tangential {v3['torque_path']['4kg']['tangential_chain_force_at_pitch_radius_N']:.0f} N at r {RP:.2f}", fontsize=8)
tq4 = v3["torque_path"]["4kg"]
ax.text(-15.5, 13.3, "B  sprocket face, +t side\n3 x M2 on r = 5.2 mm; the 4 mm pin is free of torque", fontsize=8.5, va="top")
txt = (f"torque 0.84 N m at 4 kg, mu 0.4 [calc]\n  (vertical only {tq4['wrist_moment_vertical_only_Nm']:.2f})\n"
       f"old: {tq4['old_design_tangential_at_4mm_pin_N']:.0f} N tangential at the 4 mm pin\n"
       f"new: {tq4['screw_force_equal_share_N']:.0f} N per screw (equal share),\n     {tq4['screw_force_two_carry_all_N']:.0f} N if two screws carry all\n"
       f"screw shear, thread area 2.07 mm2: {tq4['screw_shear_MPa_equal']:.0f} / {tq4['screw_shear_MPa_two']:.0f} MPa\n  allowable 261 (A2-70 [assumed]), safety {tq4['screw_shear_safety_two']:.1f}\n"
       f"bearing on PETG wall, 4 mm length: {tq4['bearing_on_PETG_wall_MPa']['equal_share_load_over_4mm']:.1f} / {tq4['bearing_on_PETG_wall_MPa']['two_carry_load_over_4mm']:.1f} MPa\n"
       f"  safety {tq4['bearing_safety_vs_19MPa']['two_carry']:.1f} to {tq4['bearing_safety_vs_19MPa']['equal_share']:.1f} on 19 MPa, {tq4['bearing_safety_vs_44MPa']['two_carry']:.1f} on 44 MPa\n"
       f"pin (axle 131 N, beam): bending {v3['pin_and_link2']['pin_bending_stress_MPa']:.0f} MPa, safety {v3['pin_and_link2']['pin_safety']:.0f}\n"
       f"link 2 on its bush: bearing {v3['pin_and_link2']['bearing_link2_on_bush_MPa']['with_bush_5p2']:.1f} MPa, safety {v3['pin_and_link2']['bearing_safety_vs_19']['with_bush']:.1f} (19 MPa)")
ax.text(-15.5, -14.5, txt, fontsize=7.6, va="top", family="monospace"); ax.set_xticks([]); ax.set_yticks([])
fig.suptitle("Wrist torque joint: sprocket bolted to the claw wall, pin free of torque [CAD section + calc; screws M2 and PETG allowables 19 to 44 MPa; hole clearances 0.1 mm are below FDM tolerance]", fontsize=10); fig.tight_layout(rect=[0, 0, 1, 0.95])
fig.text(0.5, 0.004, 'CHECKED, CORRECTIONS: one M2 screw breaks out of the top of the claw block (raise it to >=8 mm); PETG bearing safety 1.4 at 2 mm length (0.94 on two screws).', ha="center", va="bottom", fontsize=7.5, color="#b00020", weight="bold"); fig.savefig(FIG2 + "/fig3_wrist_joint_section.png", dpi=130); plt.close(fig); print("fig3", flush=True)

# ============================================================ FIGURE 4 before/after table
def row(lab, f): return [lab] + [f(V5[n]) for n in ("old_model", "new_len_old_band", "final", "final_clear0p5")]
c0_ = lambda d, q: d["raw_named_mm3"][0][q]
mxn = lambda d, q: max(r[q] for r in d["raw_named_mm3"][1:])
rel = lambda d, q: d["relief_needed_mm3"][q]
tot = lambda d: rel(d, "dome_slot_and_pockets") + rel(d, "own_claw_groove") + 2 * rel(d, "neighbour_claw_windows_each")
rowsT = [
 ["STANCE [CAD/calc]", "", "", "", ""],
 row("link lengths L1 / L2, mm", lambda d: f"{d['stance']['dp']['L1']:.1f} / {d['stance']['dp']['L2']:.1f}"),
 row("foot radius, mm", lambda d: f"{d['stance']['foot_radius_mm']:.1f}"), row("dome base above floor, mm", lambda d: f"{d['stance']['dome_base_height_mm']:.1f}"),
 row("tip angle at 4 kg (dome CG +45 assumed), deg", lambda d: f"{d['stance']['tip_angle_4kg_deg']:.2f}"), row("shoulder / elbow travel, deg", lambda d: f"{d['stance']['shoulder_travel_deg']:.1f} / {d['stance']['elbow_travel_deg']:.1f}"),
 row("overall width, mm", lambda d: f"{d['stance']['overall_width_mm']:.0f}"),
 ["CLOSED BALL, raw volumes, no relief [CAD, mm3]", "", "", "", ""],
 row("leg vs dome", lambda d: f"{c0_(d,'vs_dome'):.0f}"), row("leg vs own claw", lambda d: f"{c0_(d,'vs_own_claw'):.0f}"), row("leg vs neighbour claws", lambda d: f"{c0_(d,'vs_other_claws'):.0f}"),
 row("leg vs other legs / outside R150", lambda d: f"{c0_(d,'vs_other_legs'):.0f} / {d['outside_R150_closed_mm3']:.0f}"),
 ["POP-OUT, raw volumes, max over the 6 other named poses [CAD, mm3]", "", "", "", ""],
 row("vs dome", lambda d: f"{mxn(d,'vs_dome'):.0f}"), row("vs own claw", lambda d: f"{mxn(d,'vs_own_claw'):.0f}"), row("vs neighbours / other legs", lambda d: f"{mxn(d,'vs_other_claws'):.0f} / {mxn(d,'vs_other_legs'):.0f}"),
 ["RELIEF NEEDED per leg (union over 41 poses) [CAD, mm3]", "", "", "", ""],
 row("dome slot + pockets (S1 pocket 3493 extra)", lambda d: f"{rel(d,'dome_slot_and_pockets'):.0f}"), row("own-claw groove", lambda d: f"{rel(d,'own_claw_groove'):.0f}"), row("neighbour window, each of 2", lambda d: f"{rel(d,'neighbour_claw_windows_each'):.0f}"),
 row("dome skin notch (open to outside)", lambda d: f"{rel(d,'dome_skin_notch'):.0f}"), row("slot + groove + 2 windows", lambda d: f"{tot(d):.0f}"),
 ["AFTER the relief: residual at 12 held-out poses [CAD, mm3, max]", "", "", "", ""],
 row("max over 12 poses not in the relief set", lambda d: f"{d['held_out_max_mm3']:.3f}"),
]
fig, ax = plt.subplots(figsize=(15, 10.5)); ax.axis("off")
cols = ["", "BEFORE\nearlier CAD: 90 / 50 mm,\nroller-width chain band", "new lengths only\n(92.0 / 53.9), old band", "FINAL: new lengths, plate-height\nchain, tensioners (new state)", "FINAL with 0.5 mm clearance\non every leg part"]
tbl = ax.table(cellText=rowsT, colLabels=cols, cellLoc="center", loc="center", colWidths=[0.34, 0.17, 0.15, 0.18, 0.16]); tbl.auto_set_font_size(False); tbl.set_fontsize(8.3); tbl.scale(1, 1.78)
for (r, c), cell in tbl.get_celld().items():
    if r == 0: cell.set_facecolor("#dfe6ee"); cell.set_text_props(weight="bold")
    elif rowsT[r - 1][1] == "" and rowsT[r - 1][2] == "": cell.set_facecolor("#f3e9d2"); cell.set_text_props(weight="bold", ha="left")
    elif c == 0: cell.set_facecolor("#f1f1f1"); cell.set_text_props(ha="left")
    elif c == 3: cell.set_facecolor("#e3f2e1")
ax.set_title("Before and after: stance and collision numbers. Raw volumes are reported first; the relief is the volume that must be cut; the residual after the relief is small only because the relief is built from the sampled poses (12 poses not in the set are the real test).\n"
             "The 'after' columns use the plate-height chain envelope, which is larger than the earlier roller-width band and adds volume. [CAD manifold3d, 96-facet spheres, mm3]", fontsize=8.8)
fig.tight_layout(rect=(0, 0.03, 1, 1)); fig.text(0.5, 0.004, 'CHECKED, CORRECTIONS: tip-angle row is ~0.55 deg too high (claw CG sign error); chain drawn 3.2 mm wide, so the collision rows are lower bounds.', ha="center", va="bottom", fontsize=7.5, color="#b00020", weight="bold"); fig.savefig(FIG2 + "/fig4_before_after_table.png", dpi=130); plt.close(fig); print("fig4", flush=True)

# ============================================================ FIGURE 5 shoulder servo options + lock sketch
envl = Env(DP_NEW, GEO_NEW, tb=PLATE_H, tens=dict(d1=dn[0], d2=dn[1]), lock=v4["lock_choice_alpha_deg"])
fig = plt.figure(figsize=(19, 10.0)); gs = fig.add_gridspec(1, 2, width_ratios=[1.0, 1.6]); ax = fig.add_subplot(gs[0])
k, sol = envl.sol(1.0); section(ax, dome_w, 0.0, "#d5d9df", ec="#555", lw=0.6, z=1)
for n in ("S1_servo", "S1_horn", "link1", "pulley_S", "lug_S", "belt1", "tens1", "lock_tab", "S2_servo", "S2_horn"):
    m, g = sol[n]; silhouette(ax, to_world(m, 0), COL[n], ec="k", lw=0.4, alpha=0.85, z=3)
tab, c1 = None, None
h = math.radians(k["h1"] + v4["lock_choice_alpha_deg"]); c1 = k["P0"] + 22.0 * np.array([math.cos(h), math.sin(h)])
house = union([box(c1[0] - 6, c1[0] + 6, -12.0, -7.2, c1[1] - 6, c1[1] + 6), box(c1[0] - 6, c1[0] + 6, -1.8, 6.0, c1[1] - 6, c1[1] + 6)])
scs = box(c1[0] - 6 - 23.0, c1[0] - 6, -12.0, 13.0, c1[1] - 6, c1[1] + 6)                       # SCS0009 class body [assumed 23 x 25 x 12]
bolt = cyl_t(c1, -12.0, 6.0, 1.5)
for m, c_ in ((house, "#8e44ad"), (scs, "#16a085"), (bolt, "#111111")): silhouette(ax, to_world(m, 0), c_, ec="k", lw=0.4, alpha=0.9, z=6)
ax.add_patch(Circle((c1[0] * math.cos(math.radians(45)) * 0 + c1[0], c1[1]), 1.6, fc="white", ec="k", zorder=7))
note(ax, "lock tab on link 1 (5 mm thick, r 22 mm,\nhole 3.2 at the stance angle)", (c1[0] - 3, c1[1] - 4), (60, 60), "#d35400"); note(ax, "housing straddling the tab\n+ 3 mm bolt (black)", (c1[0] + 4, c1[1] + 4), (140, 62), "#8e44ad"); note(ax, "SCS0009-class lock servo + cam\n[box 23 x 12 x 25 ASSUMED, repo gives mass only]", (c1[0] - 20, c1[1] + 4), (60, 90), "#16a085")
note(ax, "S1 shoulder servo (STS3215 box)", (k["P0"][0] - 20, -6), (50, -45)); note(ax, "link 1", (k["P0"][0] + 40, -12), (160, -35), "#0b6b5c")
ax.set_xlim(40, 220); ax.set_ylim(-70, 100); ax.set_aspect("equal"); ax.axhline(0, color="#777", lw=0.5); ax.set_xticks([]); ax.set_yticks([]); ax.set_title("A  option (iii) sketch at the standing pose: cam-driven lock bolt holds the shoulder", fontsize=9)
ax = fig.add_subplot(gs[1]); ax.axis("off")
bA, bB = v4["battery_stand_4kg"]["A_linear_repo_law"], v4["battery_stand_4kg"]["B_copper_only"]; tq = v4["static_torques_new_geometry"]; o3 = v4["opt_iii_lock"]; fit = v4["opt_i_sts3250_fit"]
R_lock = V5["final_lock"]["relief_needed_mm3"]; R_fin = V5["final"]["relief_needed_mm3"]
rowsS = [
 ["", "baseline\nSTS3215", "(i) STS3250\nat the shoulder", "(ii) STS3215,\nlimit mass / duty", "(iii) STS3215 +\nlock bolt (recommended)"],
 ["shoulder torque 4 kg, mu 0.4 [calc]", f"{tq['4kg_4legs']['shoulder_mu0p4_Nm']:.2f} N m", f"{tq['4kg_4legs']['shoulder_mu0p4_Nm']:.2f} N m", f"{tq['4kg_4legs']['shoulder_mu0p4_Nm']:.2f} N m", "0 on the servo; bolt 58 N"],
 ["over repo continuous (stall/3)", f"{v4['opt_ii_limit_mass']['ratio_to_continuous']:.2f} x", f"{v4['opt_i_sts3250_torque']['shoulder_4kg_over_continuous']:.2f} x", f"{v4['opt_ii_limit_mass']['ratio_to_continuous']:.2f} x", "n/a while locked"],
 ["3-leg stance (one foot up), 4 kg", f"{tq['4kg_3legs']['shoulder_mu0p4_Nm']:.2f} N m = {tq['4kg_3legs']['shoulder_mu0p4_Nm']/0.98:.2f} x", f"{v4['opt_i_sts3250_torque']['shoulder_4kg_3legs_over_continuous']:.2f} x", "mass limit 3.1 kg (2.3 kg 3-leg)", "bolt 77 N; servo free"],
 ["stand-up peak, mu 0.5, 4 kg", f"{v4['standup_peak_shoulder_Nm']['4kg_mu0.5']:.2f} N m = {v4['opt_ii_limit_mass']['standup_peak_over_stall_mu0p5_4kg']:.2f} stall", f"{v4['opt_i_sts3250_torque']['standup_peak_over_stall_4kg_mu0p5']:.2f} stall", "same as baseline", "same as baseline (servo moves leg)"],
 ["mass change, four legs [repo / assumed]", "0", "+78 g [repo 74.5 - 55]", "0", f"+{o3['mass_four_legs_g']:.0f} g (SCS0009 14 g [repo] x4 + bolt, tab)"],
 ["pocket in the dome [CAD]", "box 45.2 x 24.7 x 35", f"STS3250 box [web] 45.22 x 24.72 x 35 = same; max pin u {fit['max_shoulder_pin_u_mm']['STS3250_web_box']:.1f} (used 128). Repo has NO dimensions", "same", "same + housing above the plate"],
 ["closed-ball / pop-out collisions [CAD]", "see fig 4", "identical to baseline (same box)", "identical", f"dome relief {R_fin['dome_slot_and_pockets']:.0f} -> {R_lock['dome_slot_and_pockets']:.0f}, skin notch {R_fin['dome_skin_notch']:.0f} -> {R_lock['dome_skin_notch']:.0f} mm3 per leg"],
 ["stand time, 4 kg, 80 percent of 79.92 Wh\nlaw A (repo linear) / law B (copper only)", f"{bA['STS3215_all_held']['minutes_at_80pct']:.0f} / {bB['STS3215_all_held']['minutes_at_80pct']:.0f} min", f"{bA['STS3250_shoulder_held']['minutes_at_80pct']:.0f} / {bB['STS3250_shoulder_held']['minutes_at_80pct']:.0f} min", "same as baseline",
  f"shoulder lock only: {bA['STS3215_shoulder_locked_elbow_held']['minutes_at_80pct']:.0f} / {bB['STS3215_shoulder_locked_elbow_held']['minutes_at_80pct']:.0f} min;\nshoulder + elbow locked: {bA['STS3215_both_locked']['hours']:.1f} h (8.99 W base)"],
 ["what it adds", "-", "nothing but mass; power stays about the same under law A (same current slope)", "a hot servo, no measured limit", "4 bus servos, a lock-sense, a tab sweep relief, one stance angle only, unload before release"],
 ["verdict", "1.29 x continuous: marginal", "drop-in, fallback", "mass limit 3.1 kg < planned 4.0: not viable", "RECOMMENDED"],
]
import textwrap
WW = [26, 17, 26, 20, 36]
rowsS = [[("\n".join(textwrap.fill(p, WW[c]) for p in str(cell).split("\n")) if r > 0 else cell) for c, cell in enumerate(rw)] for r, rw in enumerate(rowsS)]
tbl = ax.table(cellText=rowsS, cellLoc="center", loc="center", colWidths=[0.20, 0.14, 0.22, 0.17, 0.27]); tbl.auto_set_font_size(False); tbl.set_fontsize(7.2); tbl.scale(1, 3.6)
for (r, c), cell in tbl.get_celld().items():
    cell.get_text().set_wrap(True)
    if r == 0: cell.set_facecolor("#dfe6ee"); cell.set_text_props(weight="bold")
    elif c == 0: cell.set_facecolor("#f1f1f1")
    elif r == len(rowsS) - 1: cell.set_facecolor(["#f6d6a8", "#c9e7cf", "#f4b3ae", "#a9dcb2"][c - 1] if c >= 1 else "white")
sl_ = v4["shaft_loads_4kg"]
ax.set_title("B  shoulder servo options at 4 kg, friction 0.4 [assumed]; servo figures [repo]; stall/3 is a repo convention, not a datasheet value.\n"
             f"Radial shaft load, NO limit in the repo (reported, not a pass): shoulder shaft {sl_[0]['S1_radial_N_chain_through_link1']:.0f} N, bending about {sl_[0]['S1_bending_moment_Nm']:.2f} N m;\n"
             f"elbow shaft {sl_[2]['S2_radial_N']:.0f} to {sl_[0]['S2_radial_N']:.0f} N, bending about {sl_[2]['S2_bending_moment_Nm']:.1f} to {sl_[0]['S2_bending_moment_Nm']:.1f} N m (servo stall torque 2.94 N m).", fontsize=8)
fig.tight_layout(rect=(0, 0.03, 1, 1)); fig.text(0.5, 0.004, 'CHECKED, CORRECTIONS: the 7.1 h needs an elbow lock that was never designed (shoulder lock only: 118 or 371 min); lock parts are a sketch; STS3250 ratios 0.81 / 1.07.', ha="center", va="bottom", fontsize=7.5, color="#b00020", weight="bold"); fig.savefig(FIG2 + "/fig5_shoulder_servo_options.png", dpi=130); plt.close(fig); print("fig5", flush=True)
