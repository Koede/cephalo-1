"""Figures of the legs-up study, from the posed rev 6.1 CAD solids (section at y = 0) and from results/*.json.   python3 figs.py   (about 1 min)
Every pose is the CAD segments turned about their real pin axes (rev6_joints.poses_from).  These are cross-check drawings; the motion itself is only in the MuJoCo runs (s3).
"""
import os, sys, json, math
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import legs_lib as L

FIG = os.path.join(HERE, "figures"); os.makedirs(FIG, exist_ok=True)
RES = os.path.join(HERE, "results")
G = L.GRP; R = L.R; ZF = L.Z_FLOOR
CB = ["#0072B2", "#E69F00", "#009E73", "#D55E00", "#CC79A7", "#56B4E9", "#F0E442", "#000000"]     # Okabe-Ito
SEGC = plt.cm.viridis(np.linspace(0.05, 0.95, 10))
s1 = json.load(open(os.path.join(RES, "s1_geometry.json")))
pickA = s1["variant_R_pick"]["A"]["swing"]; pickB = s1["variant_R_pick"]["B"]["swing"]


def section(m, y0=0.0):
    cs = m.rotate([90, 0, 0]).project(); out = []      # silhouette on the x-z plane (the canted arm leaves y = 0, a plain section loses its end)
    for poly in cs.to_polygons():
        a = np.asarray(poly); out.append(np.column_stack([a[:, 0], -a[:, 1]]))
    return out


def draw_arm(ax, g, d, alpha=0.95):
    ms = L.posed(g, d)
    for i, m in enumerate(ms):
        for a in section(m): ax.fill(a[:, 0], a[:, 1], color=SEGC[i % 10], alpha=alpha, lw=0.3, ec="k")


def frame_axes(ax, xlim=(-40, 380), zlim=(-250, 190)):
    t = np.radians(np.linspace(0, 360, 300)); ax.plot(R * np.cos(t), R * np.sin(t), "-", color="0.35", lw=0.8)
    ax.axhline(-R, color="0.6", lw=0.8, ls=":"); ax.axhline(ZF, color="#D55E00", lw=1.0, ls="--")
    ax.set_aspect("equal"); ax.set_xlim(*xlim); ax.set_ylim(*zlim); ax.tick_params(labelsize=7)


def centre(g, d):
    pts, hd = L.centerline(g, d); return pts


# ---------------------------------------------------------------- Fig 1: sign and reach
def fig1():
    fig, axs = plt.subplots(2, 2, figsize=(13, 11.5))
    ax = axs[0, 0]; frame_axes(ax)
    for k, sw in enumerate([0, -20, -40, -54.2, -80, -100, -120, -134.5]):
        pts = centre("A", L.deltas("A", sw, 12.0)); ax.plot(pts[2:, 0], pts[2:, 2], "-o", ms=2.5, lw=1.6, color=CB[k % 7] if k < 7 else CB[7], label=f"swing {sw:g}")
    ax.set_title("A, native knuckles (curl turns toward the body, +12 deg per knuckle):\nleaving UP (swing 0 to -54) the arm ends in the air above the hinge;\nonly -134.5 reaches the floor line", fontsize=9)
    ax.legend(fontsize=7, loc="lower left", ncol=2)
    ax = axs[0, 1]; frame_axes(ax)
    for k, (sw, r) in enumerate([(pickA, -12.0), (-46.2, -15.0), (-39.04, -18.0)]):
        pts = centre("A", L.deltas("A", sw, r)); ax.plot(pts[2:, 0], pts[2:, 2], "-o", ms=2.5, lw=1.8, color=CB[k + 2], label=f"swing {sw:.1f}, relative heading {r:g} per knuckle")
    pts = centre("A", L.deltas("A", pickA, 12.0)); ax.plot(pts[2:, 0], pts[2:, 2], "-", lw=1.2, color="0.5", label=f"same swing {pickA:.1f}, native curl +12")
    ax.set_title("A, knuckles bent the OTHER way (arch): reaches the floor line leaving up 8 to 23 deg.\nNeeds 24 to 30 deg of knuckle travel from the stowed curl; the rev 6 stop allows 12.5", fontsize=9)
    ax.legend(fontsize=7, loc="lower left")
    for gi, (g, ax, rng) in enumerate((("A", axs[1, 0], (10, -180)), ("B", axs[1, 1], (10, -180)))):
        sw_rows = s1["sweep"][g]
        for k, r in enumerate(["12.0", "6.0", "0.0", "-6.0", "-12.0"]):
            rows = sw_rows[r]; x = [q["swing"] for q in rows]; z = [q["zmin"] for q in rows]
            ax.plot(x, z, "-", lw=1.8, color=CB[k], label=("relative heading %s per knuckle" % r) + (" (native, full curl)" if r == "12.0" else (" (straight)" if r == "0.0" else (" (reverse, not buildable)" if float(r) < -0.5 else ""))))
        ax.axhline(ZF, color="#D55E00", ls="--", lw=1.0); ax.axhline(-R, color="0.6", ls=":", lw=0.8)
        ax.text(-12, ZF + 4, "floor line of the rev 6.1 stance, z = -210.15", fontsize=7, color="#D55E00"); ax.text(-12, -R + 4, "ball bottom z = -150", fontsize=7, color="0.4")
        h = {"A": -63.233 + 63.233 * 0 + 0, "B": 0}
        ax.set_xlim(8, -180); ax.set_ylim(-260, 20); ax.set_xlabel("root swing (deg, negative = out)", fontsize=8); ax.set_ylabel("lowest point of the whole arm, z (mm)", fontsize=8)
        up_lim = {"A": -60.0, "B": -75.8 + 0}
        if g == "A": ax.axvspan(10, -60.0, color="0.9"); ax.text(5, 8, "arm leaves UP (first free segment above horizontal)", fontsize=7)
        else: ax.axvspan(10, -78.0, color="0.9"); ax.text(5, 8, "arm leaves UP", fontsize=7)
        ax.set_title(f"Group {g}: lowest point against root swing, per knuckle curl", fontsize=9); ax.legend(fontsize=7, loc="upper right", bbox_to_anchor=(1.0, 0.8)); ax.tick_params(labelsize=7)
    fig.suptitle("Cephalo-0 rev 6.1 CAD: can an arm leave the shell going up and arch over to the floor?  Not with knuckles that curl toward the body", fontsize=11)
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "fig1_sign_and_reach.png"), dpi=125); plt.close(fig)


# ---------------------------------------------------------------- Fig 2 / 3: frames
def frames(g, fname, title):
    A = g == "A"; end_t = -134.515 if A else -156.0; sw_r = pickA if A else pickB
    sw_u = sw_r if A else -60.0      # B: -60 leaves up (h0 +20 deg); -105.9 (variant R) already leaves down
    rows = [("Requested: leave up, native curl (knuckles curled, +12): swing 0 -> %.0f" % sw_u, [L.deltas(g, f * sw_u, 12.0) for f in (0.0, 0.33, 0.66, 1.0)] + [L.deltas(g, sw_u, 0.0)] + [L.deltas(g, sw_u, -0.5)],
             ["stowed", "swing %.0f" % (0.33 * sw_u), "swing %.0f" % (0.66 * sw_u), "swing %.0f, curled" % sw_u, "knuckles let go to straight", "back stop (-0.5): the end"]),
            ("Variant R (knuckles bent the other way, NOT buildable with rev 6 knuckles): swing %.0f, then knuckles 12 -> -12" % sw_r, [L.deltas(g, sw_r, r) for r in (12.0, 6.0, 0.0, -6.0, -9.0, -12.0)],
             ["swing %.0f, curled" % sw_r, "relative heading 6", "0 (straight)", "-6", "-9", "-12: foot on the floor line"]),
            ("Today: swing down to %.1f with the stowed curl" % end_t, [L.deltas(g, x, 12.0) for x in (0.0, end_t * 0.25, end_t * 0.5, end_t * 0.75, end_t * 0.9, end_t)] if A else
             [L.deltas(g, x, 12.0) for x in (0.0, end_t * 0.25, end_t * 0.5, end_t * 0.75, end_t * 0.9, end_t)],
             ["stowed", "swing %.0f" % (end_t * 0.25), "swing %.0f" % (end_t * 0.5), "swing %.0f" % (end_t * 0.75), "swing %.0f" % (end_t * 0.9), "swing %.1f: leg end" % end_t])]
    fig, axs = plt.subplots(3, 6, figsize=(21, 12.5))
    for r, (ttl, ds, labs) in enumerate(rows):
        for c in range(6):
            ax = axs[r, c]; frame_axes(ax, (-40, 380), (-250, 190))
            if c < len(ds):
                d = ds[c]; draw_arm(ax, g, d)
                V = np.concatenate([L.verts(m) for m in L.posed(g, d)]); ax.plot([V[:, 0][V[:, 2].argmin()]], [V[:, 2].min()], "v", color="#D55E00", ms=6)
                ax.set_title(f"{labs[c]}\nlowest z {V[:, 2].min():.0f}", fontsize=8)
            else: ax.axis("off")
            if c == 0: ax.text(0.0, 1.22, ttl, transform=ax.transAxes, fontsize=9, fontweight="bold", va="bottom")
    fig.suptitle(title, fontsize=11)
    fig.tight_layout(); fig.savefig(os.path.join(FIG, fname), dpi=100); plt.close(fig)


# ---------------------------------------------------------------- Fig 4: loads
def fig4():
    ld = json.load(open(os.path.join(RES, "s2_loads.json")))
    fig, axs = plt.subplots(1, 3, figsize=(16, 5))
    for ax, (g, kt, kr) in zip(axs[:2], (("A", "today_A", "R_A"), ("B", "today_B", "R_B"))):
        js = [j for j in ld[kt]["joints"]]; js_r = [j for j in ld[kr]["joints"]]
        x = np.arange(len(js)); w = 0.38
        ax.bar(x - w / 2, [ld[kt]["joints"][j]["torque_Nm"] for j in js], w, color="#0072B2", label="today (into the flexion stop, cord slack)")
        ax.bar(x + w / 2, [ld[kr]["joints"][j]["torque_Nm"] for j in js_r], w, color="#D55E00", label="variant R (closing: nothing stops it)")
        ax.set_xticks(x); ax.set_xticklabels(["j" + j + "\n" + ld[kt]["joints"][j]["kind"] for j in js], fontsize=7)
        ax.set_ylabel("torque about the joint axis from W/4 = %.1f N (N m)" % ld["W4_N"], fontsize=8); ax.set_title(f"Group {g}: static joint torques at the foot", fontsize=9); ax.legend(fontsize=7); ax.axhline(0, color="k", lw=0.5)
    ax = axs[2]; names = ["today_A", "R_A", "today_B", "R_B"]; v = [ld["hold"][n]["crank_torque_to_hold_Nm"] for n in names]
    ax.bar(range(4), v, color=["#0072B2", "#D55E00", "#0072B2", "#D55E00"]); ax.axhline(4.9, color="k", ls="--", lw=1); ax.text(3.4, 4.95, "STS3250 stall 4.9", ha="right", fontsize=7)
    ax.axhline(1.63, color="0.4", ls=":", lw=1); ax.text(3.4, 1.7, "stall/3 = 1.63 (assumed continuous)", ha="right", fontsize=7)
    ax.set_xticks(range(4)); ax.set_xticklabels(["A today\n(toggle)", "A variant R\n(mid linkage)", "B today\n(toggle)", "B variant R\n(mid linkage)"], fontsize=8); ax.set_ylabel("crank torque to hold the stance (N m)", fontsize=8)
    ax.set_title("Servo holding torque: the toggle is lost", fontsize=9)
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "fig4_loads.png"), dpi=125); plt.close(fig)


# ---------------------------------------------------------------- Fig 5: MuJoCo lift against swing, and root height
def fig5():
    import glob
    pts = {}
    for f in glob.glob(os.path.join(RES, "s3_swing_sweep_*.json")):
        for k, v in json.load(open(f)).items(): pts[float(k)] = v
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.6))
    ax = axs[0]
    fs = sorted(pts); ax.plot([100 * f for f in fs], [pts[f]["belly_height_mm"] for f in fs], "o-", color="#0072B2", lw=1.8)
    for f in fs: ax.annotate("A %.0f / B %.0f" % (pts[f]["target_A"], pts[f]["target_B"]), (100 * f, pts[f]["belly_height_mm"]), textcoords="offset points", xytext=(4, 6), fontsize=7)
    ax.axvspan(30, 70, color="0.9"); ax.text(32, 52, "up-bend request\n(A -54, B -62 .. -106)", fontsize=8)
    ax.set_xlabel("crank targets as % of today's leg swing (A -134.5, B -156)", fontsize=8); ax.set_ylabel("belly height after the stand-up (mm)", fontsize=8)
    ax.set_title("MuJoCo rev 6.1, servo goals only: the body rises only near the full swing", fontsize=9); ax.axhline(50, color="#D55E00", ls="--", lw=1); ax.text(30, 51, "S2 pass line 50 mm", fontsize=7, color="#D55E00")
    ax = axs[1]
    ex = json.load(open(os.path.join(RES, "s1b_extra.json")))["root_height_table"]
    for e, c, lab in ((4.5, "#0072B2", "pin 4.5 mm under the skin (exit hinge)"), (0.0, "#E69F00", "pin on the skin (B body hinge)")):
        rr = [t for t in ex if t["e"] == e]; ax.plot([t["phi"] for t in rr], [-t["swing"] for t in rr], "o-", color=c, label=lab)
    ax.plot([54], [134.5], "s", color="k"); ax.annotate("A today 134.5", (54, 134.5), textcoords="offset points", xytext=(6, -12), fontsize=8)
    ax.plot([66], [156.0], "s", color="k"); ax.annotate("B today 156.0", (66, 156.0), textcoords="offset points", xytext=(6, -12), fontsize=8)
    ax.set_xlabel("polar angle of the leg root hinge from the bottom pole (deg)", fontsize=8); ax.set_ylabel("root swing that puts a full-curl leg on z = -210.15 (deg)", fontsize=8)
    ax.set_title("What sets the swing: the height of the root hinge [calc, arc model]", fontsize=9); ax.legend(fontsize=7)
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "fig5_sim_lift_and_root_height.png"), dpi=125); plt.close(fig)


if __name__ == "__main__":
    which = sys.argv[1:] or ["1", "2", "3", "4", "5"]
    if "1" in which: fig1()
    if "2" in which: frames("A", "fig2_frames_A.png", "Group A (arms 0 and 2), CAD frames: the requested up-bend with native knuckles, the reverse-knuckle variant R, and today's down-swing (section y = 0; red marker: lowest point)")
    if "3" in which: frames("B", "fig3_frames_B.png", "Group B (arms 1 and 3), CAD frames: the requested up-bend with native knuckles, the reverse-knuckle variant R, and today's down-swing (section y = 0; red marker: lowest point)")
    if "4" in which: fig4()
    if "5" in which: fig5()
    print("figures written")
