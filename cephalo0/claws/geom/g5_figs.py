"""G5: figures.  (1) side view of the standing pose with dimensions, (2) top view with feet and support polygon (+ one leg lifted), (3) four frames of the pop-out path."""
import sys; sys.path.insert(0, "/home/user/cephalo-1/cephalo0/claws/geom")
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Wedge, Circle, Polygon, FancyArrowPatch, Rectangle
import leg_model as LM
from leg_model import *

g3 = json.load(open(RES + "/g3_design.json")); g4 = json.load(open(RES + "/g4_stability.json"))
DP = g3["design_point"]; L1, L2 = DP["L1"], DP["L2"]
st = stance(DP["theta1"], DP["phi2"], L1, L2); rho, H = st["rho_f"], st["H"]
ORANGE, ORANGE_D, GREY, BLUE = "#f2a03d", "#b86a0c", "#c9ced6", "#1f5fa8"


def quarter_disc(spine_uz, side=+1, z_top=0.0, **kw):
    """side silhouette of a lune in the radial plane: spine vertical at u = spine_u, flat top at z_top, curved face outboard (side=+1 -> +u)."""
    u0 = spine_uz; th = np.linspace(0, -math.pi / 2, 60)
    pts = [(u0, z_top)] + [(u0 + side * R * math.cos(t), z_top + R * math.sin(t)) for t in th] + [(u0, z_top - R)]
    return Polygon(pts, closed=True, **kw)


def dim(ax, p, q, text, off=(0, 0), fs=8, color="k"):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle="<->", mutation_scale=8, lw=0.8, color=color))
    ax.text((p[0] + q[0]) / 2 + off[0], (p[1] + q[1]) / 2 + off[1], text, fontsize=fs, ha="center", va="center", color=color, bbox=dict(fc="white", ec="none", pad=0.6, alpha=0.85))


# ---------------- figure 1: standing side view ---------------------------------------------------------------------------------------------------------
fig, ax = plt.subplots(figsize=(11, 7.6))
zf = -H
ax.axhline(zf, color="k", lw=1.5); ax.fill_between([-480, 480], zf - 25, zf, color="#e5e5e5", zorder=0)
ax.add_patch(Wedge((0, 0), R, 0, 180, fc=GREY, ec="k", lw=1.2)); ax.plot([-R, R], [0, 0], "k", lw=2)
for sgn in (+1, -1):
    ax.add_patch(quarter_disc(sgn * rho, sgn, z_top=st["A"][1], fc=ORANGE, ec=ORANGE_D, lw=1.5, alpha=0.9))
    P0s = np.array([sgn * R, 0.0]); E = np.array([sgn * st["E"][0], st["E"][1]]); A = np.array([sgn * st["A"][0], st["A"][1]])
    ax.plot([P0s[0], E[0], A[0]], [P0s[1], E[1], A[1]], "-", color=BLUE, lw=5, solid_capstyle="round")
    # parallelogram bars (dashed) offset 14 mm up
    off = np.array([0, 14.0]); ax.plot([P0s[0], E[0] - 0, ][:1] + [E[0]], [P0s[1] + 14, E[1] + 14], "--", color=BLUE, lw=1); ax.plot([E[0], A[0]], [E[1] + 14, A[1] + 14], "--", color=BLUE, lw=1)
    for p in (P0s, E, A): ax.add_patch(Circle(p, 6, fc="white", ec="k", lw=1.2, zorder=5))
    ax.plot([sgn * rho], [zf], "kv", ms=7)
ax.text(0, 105, "fixed dome (flat base)", ha="center", fontsize=10)
ax.text(rho + 85, -150, "claw = R150 lune\n(curved face outboard,\nspine inboard)", ha="center", fontsize=8.5, color="#5a3300")
ax.text(-rho - 75, -150, "claw", ha="center", fontsize=8.5, color=ORANGE_D)
ax.annotate("shoulder J1\n(servo in dome rim)", (R, 0), xytext=(R + 25, 105), fontsize=8, arrowprops=dict(arrowstyle="-", lw=0.6))
ax.annotate("elbow J2\n(servo on elbow plate)", (st["E"][0], st["E"][1]), xytext=(st["E"][0] + 40, 55), fontsize=8, arrowprops=dict(arrowstyle="-", lw=0.6))
ax.annotate("parallelogram bars keep\nthe claw upright", (st["E"][0] + 20, st["E"][1] + 10), xytext=(st["E"][0] + 80, 5), fontsize=8, color=BLUE, arrowprops=dict(arrowstyle="-", lw=0.6, color=BLUE))
dim(ax, (-R, 40), (R, 40), "dome  300 mm", off=(0, 0))
ax.add_patch(FancyArrowPatch((495, zf), (495, 0), arrowstyle="<->", mutation_scale=8, lw=0.8)); ax.text(505, zf / 2, f"dome base {H:.0f} mm above floor", rotation=90, va="center", fontsize=8)
dim(ax, (0, zf + 30), (rho, zf + 30), f"foot radius {rho:.0f} mm (pole tip)", off=(0, 12))
dim(ax, (-rho - 150, zf - 15), (rho + 150, zf - 15), f"overall width {2 * (rho + R):.0f} mm", off=(0, -14))
ax.text(R + 30, st["E"][1] - 50, f"L1 {L1:.0f}\n{DP['theta1']:.0f} deg below\nhorizontal", fontsize=8, color=BLUE)
ax.text(st["A"][0] + 22, (st["E"][1] + st["A"][1]) / 2 + 5, f"L2 {L2:.0f}\n{DP['phi2']:.0f} deg", fontsize=8, color=BLUE)
ax.add_patch(FancyArrowPatch((rho - 40, 0), (rho - 40, st["A"][1]), arrowstyle="<->", mutation_scale=8, lw=0.8)); ax.text(rho - 48, st["A"][1] / 2, f"{st['drop']:.0f}", ha="right", va="center", fontsize=8)
ax.set_aspect("equal"); ax.set_xlim(-480, 540); ax.set_ylim(zf - 40, 190); ax.axis("off")
ax.set_title("Claw tetrapod, standing: side view in the radial plane of two opposite legs (design point theta1 15, phi2 80, L1 90, L2 50)\n[CAD/calc, mm]  the sketch's arch: out and slightly down, elbow, nearly straight down to the claw", fontsize=10)
fig.tight_layout(); fig.savefig(FIG + "/fig1_standing_side_view.png", dpi=140); plt.close(fig)

# ---------------- figure 2: top view and support polygon --------------------------------------------------------------------------------------------------
fig, axs = plt.subplots(1, 2, figsize=(13, 6.6))
az = np.radians([45, 135, 225, 315]); feet = np.stack([rho * np.cos(az), rho * np.sin(az)], 1)
for ax, lift in zip(axs, (None, 0)):
    ax.add_patch(Circle((0, 0), R, fc=GREY, ec="k", lw=1.2))
    for k in range(4):
        sp = feet[k]; th = np.linspace(math.radians(90 * k), math.radians(90 * k + 90), 40)
        pts = [tuple(sp)] + [(sp[0] + R * math.cos(t), sp[1] + R * math.sin(t)) for t in th]
        ax.add_patch(Polygon(pts, closed=True, fc=ORANGE, ec=ORANGE_D, alpha=0.55 if k != lift else 0.25, lw=1.2))
        rim = R * np.array([math.cos(az[k]), math.sin(az[k])]); att = (st["A"][0]) * np.array([math.cos(az[k]), math.sin(az[k])])
        ax.plot([rim[0], att[0]], [rim[1], att[1]], "-", color=BLUE, lw=3)
        ax.plot(*sp, "kv" if k != lift else "wv", ms=9, mec="k")
        ax.text(sp[0] * 1.07, sp[1] * 1.07, f"foot {k}\n(lifted)" if k == lift else f"foot {k}", ha="center", fontsize=8)
    ax.plot(0, 0, "r+", ms=14, mew=2); ax.text(8, -18, "CG (on axis)", color="r", fontsize=8)
    ax.set_aspect("equal"); ax.set_xlim(-400, 400); ax.set_ylim(-400, 400); ax.grid(alpha=0.2)
    ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)")
ax = axs[0]
sq = np.vstack([feet, feet[:1]]); ax.plot(sq[:, 0], sq[:, 1], "k--", lw=1.5, label="support polygon, point feet")
m = g4["support_polygon_point_feet"]["inscribed_margin_mm"]; ax.add_patch(Circle((0, 0), m, fill=False, ec="r", ls=":", lw=1.2))
ax.text(-m * 0.7, -m * 0.78, f"inscribed margin {m:.0f} mm", color="r", fontsize=8)
pad = g4["support_polygon_flat_toe_pad_calc"]["c=2.0"]
ax.plot([-(m + pad["margin_gain_mm"]), (m + pad["margin_gain_mm"])], [m + pad["margin_gain_mm"]] * 2, color="g", lw=1, ls="-.", label=f"edge with a 2 mm toe pad (+{pad['margin_gain_mm']:.0f} mm, best case)")
ax.legend(loc="lower left", fontsize=8); ax.set_title(f"Top view, standing: four feet on a square of radius {rho:.0f} mm\nclaw footprints at the top plane are the 90 deg sectors (R150) pointing outward", fontsize=9)
ax = axs[1]
tri = feet[[1, 2, 3, 1]]; ax.plot(tri[:, 0], tri[:, 1], "k--", lw=1.5)
ax.plot(0, 0, "r+", ms=14, mew=2)
inc = -0.414 * rho * np.array([math.cos(az[0]), math.sin(az[0])])
ax.plot(*inc, "g*", ms=14); ax.annotate(f"incentre: CG shift {0.414 * rho:.0f} mm\n(max margin {0.414 * rho:.0f} mm)", inc, xytext=(-380, -250), fontsize=8, color="g", arrowprops=dict(arrowstyle="-", color="g"))
ax.annotate("CG on the axis lies ON the\nhypotenuse (margin 0.0 mm)", (0, 0), xytext=(40, 120), fontsize=8, color="r", arrowprops=dict(arrowstyle="-", color="r"))
ax.set_title("One leg lifted (foot 0): triangle of the other three feet\nthe symmetric stance has zero margin; the CG has to move toward foot 2", fontsize=9)
fig.tight_layout(); fig.savefig(FIG + "/fig2_top_view_support.png", dpi=130); plt.close(fig)

# ---------------- figure 3: four frames of the pop-out ------------------------------------------------------------------------------------------------------
ch = st["A"] - P0; hs = math.degrees(math.atan2(ch[1], ch[0])) % 360
frames = [(0.0, "1  closed ball"), (0.25, "2  slid out and starting down"), (0.6, "3  dropped, elbow opens"), (1.0, "4  standing")]
fig, axs = plt.subplots(1, 4, figsize=(17, 5.2), sharey=True)
for ax, (t, title) in zip(axs, frames):
    A = polar_path(t, st["reach"], hs); E = ik2(P0, A, L1, L2, True); s_, d_ = A[0] - A_C, -A[1]
    ax.add_patch(Wedge((0, 0), R, 0, 180, fc=GREY, ec="k", lw=1.0)); ax.plot([-R, R], [0, 0], "k", lw=1.2)
    for sgn in (+1, -1):
        ax.add_patch(quarter_disc(sgn * s_, sgn, z_top=-d_, fc=ORANGE, ec=ORANGE_D, lw=1.2, alpha=0.9))
        Q = lambda p: (sgn * p[0], p[1])
        ax.plot([Q(P0)[0], Q(E)[0], Q(A)[0]], [Q(P0)[1], Q(E)[1], Q(A)[1]], "-", color=BLUE, lw=4, solid_capstyle="round")
        for p in (P0, E, A): ax.add_patch(Circle(Q(p), 5, fc="w", ec="k", zorder=5))
    ax.axhline(-d_ - R, color="k", lw=1.2)
    ax.text(0, 60, f"slide out {s_:.0f} mm\ndrop {max(d_, 0):.0f} mm", ha="center", fontsize=8)
    ax.set_title(title, fontsize=9); ax.set_aspect("equal"); ax.set_xlim(-400, 400); ax.set_ylim(-250 - 40, 170); ax.axis("off")
fig.suptitle("Pop-out in the radial plane of two opposite legs (dome fixed, floor line drawn at the claw poles): the folded chain turns about the shoulder pin, the claw only translates", fontsize=10)
fig.tight_layout(); fig.savefig(FIG + "/fig3_popout_frames.png", dpi=120); plt.close(fig)
print("figures written")
