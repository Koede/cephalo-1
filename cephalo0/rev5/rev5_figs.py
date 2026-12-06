"""Rev 5 CAD figures: sections of the new A exit hinge, the leg cycle and the propeller cycle drawn from the solids (not from the sim).
python3 rev5_figs.py -> figures/rev5_fig_exit_hinge_sections.png, rev5_fig_leg_cycle.png, rev5_fig_propeller_cycle.png
Every pose is built by turning the CAD segments about their real pin axes (rev5_joints.poses_from); this is a cross-check drawing, the motion itself is in the MuJoCo runs."""
import os, sys, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import manifold3d as mf
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import rev5_joints as J0
import rev5_features as F
C = J0.C
OUT = os.path.join(HERE, "figures"); os.makedirs(OUT, exist_ok=True)
J0.install()
R = C.P["R"]
colr = plt.cm.tab20(np.linspace(0, 1, 20))


def section(m, y0):
    """polygons (x, z) of manifold m cut by the plane y = y0"""
    cs = m.rotate([90, 0, 0]).slice(y0)           # y -> z'
    out = []
    for poly in cs.to_polygons():
        a = np.asarray(poly)
        out.append(np.column_stack([a[:, 0], -a[:, 1]]))       # z' = y of the rotate; the slice's second coordinate is -z
    return out


def draw(ax, polys, color, alpha=0.9, lw=0.5):
    for a in polys:
        ax.fill(a[:, 0], a[:, 1], color=color, alpha=alpha, lw=lw, ec="k")


def pose_segments(g, deltas, ysec, hw=True, which=None):
    Pg = F.Pa_of(g); segs, hw_, info, H = J0.build_group(Pg)
    M = J0.poses_from(deltas, Pg)
    res = []
    for i, s in enumerate(segs):
        if which is not None and i not in which: continue
        res.append((i, section(s.transform(M[i][:3]), ysec)))
    hwp = []
    if hw:
        for h in hw_:
            hwp.append((h["name"], section(h["solid"].transform(M[h["owner"]][:3]), ysec)))
    return res, hwp


def sphere_arc(ax, lo=-5, hi=140):
    a = np.radians(np.linspace(lo, hi, 200)); ax.plot(R * np.sin(a), -R * np.cos(a), "k-", lw=0.8)


def fig_exit_hinge():
    g = "A"; Pg = F.Pa_of(g); n = Pg["n_seg"]; jl = F.DESIGN[g]["jl"]; lk = F.linkage_for(g)
    d_leg = list(J0.deltas("leg", Pg)); d_prop = list(J0.deltas("propeller", Pg)); d_ball = [0.0] * n
    planes = [(0.0, "y = 0: cord channel, palm side"), (F.COUP_Y[g], "y = %.1f: coupler slot, lever pin" % F.COUP_Y[g]), (37.0, "y = 37: lock bore, stop insert (A L2)")]
    poses = [("stowed (ball)", d_ball), ("propeller swing -60", d_prop), ("leg swing %.0f" % d_leg[jl], d_leg)]
    fig, axs = plt.subplots(3, 3, figsize=(13, 12))
    H = lk["H"]
    for r, (pn, dd) in enumerate(poses):
        for c, (ysec, ttl) in enumerate(planes):
            ax = axs[r, c]
            segs, hwp = pose_segments(g, dd, ysec, which=[1, 2, 3, 4])
            for i, polys in segs: draw(ax, polys, colr[(i * 2) % 20], 0.85)
            for nm, polys in hwp:
                if nm.startswith("pin_j%d" % jl) or nm.startswith("leverpin") or nm.startswith("stoppad"): draw(ax, polys, "#444444", 1.0)
            th = dd[jl]
            P = H + F.LK.rot(lk["v0"], th)
            i_ = int(np.argmin(np.abs(lk["ths"] - th))); Q = lk["Qs"][i_]
            if abs(ysec - F.COUP_Y[g]) < 0.5:
                ax.plot([P[0], Q[0]], [P[1], Q[1]], "-", color="#d62728", lw=3, solid_capstyle="round"); ax.plot(*Q, "o", color="#d62728")
                ax.plot(*lk["O"], "s", color="#d62728")
            ax.plot(*H, "k+", ms=10)
            sphere_arc(ax); ax.set_aspect("equal")
            c0 = H + np.array([-25.0, 5.0]) if r == 0 else H
            ax.set_xlim(H[0] - 75, H[0] + 40); ax.set_ylim(H[1] - 70, H[1] + 55)
            ax.set_title(f"{pn}\n{ttl}", fontsize=9)
    fig.suptitle("Rev 5 group A, single exit hinge (joint 2, e 4.5, rb 15, pin Ø4): sections of the CAD solids.  Hinge pin +, sphere R150 black, coupler red", fontsize=11)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "rev5_fig_exit_hinge_sections.png"), dpi=130); plt.close(fig)


def whole_arm(ax, g, dd, ysec=0.0, label=None, alpha=0.9):
    segs, hwp = pose_segments(g, dd, ysec, hw=False)
    for i, polys in segs: draw(ax, polys, colr[(i * 2) % 20], alpha, 0.3)


def fig_leg_cycle():
    fig, axs = plt.subplots(2, 5, figsize=(17, 7.6))
    for r, g in enumerate("AB"):
        Pg = F.Pa_of(g); n = Pg["n_seg"]; jl = F.DESIGN[g]["jl"]; d_end = float(J0.deltas("leg", Pg)[jl])
        steps = [0.0, 0.3, 0.6, 0.85, 1.0]
        for c, f in enumerate(steps):
            ax = axs[r, c]; dd = [0.0] * n; dd[jl] = f * d_end
            if f == 1.0: dd = list(J0.deltas("leg", Pg))
            whole_arm(ax, g, dd)
            sphere_arc(ax, -5, 360)
            ax.axhline(-150.0, color="#2ca02c", lw=1.0, ls="--")
            ax.set_aspect("equal"); ax.set_xlim(-60, 330); ax.set_ylim(-260, 90)
            ax.set_title(f"group {g}: swing {dd[jl]:.0f} deg" + (" (end, lock on the toggle)" if f == 1.0 else ""), fontsize=9)
    fig.suptitle("Rev 5 leg cycle from the CAD (green dashed: belly on the floor; the stand-up lifts the body by the lowest-point difference)", fontsize=11)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "rev5_fig_leg_cycle.png"), dpi=120); plt.close(fig)


def fig_prop_cycle():
    fig, axs = plt.subplots(2, 4, figsize=(15, 7.4))
    for r, g in enumerate("AB"):
        Pg = F.Pa_of(g); n = Pg["n_seg"]; jp = F.DESIGN[g]["jp"]; d_prop = list(J0.deltas("propeller", Pg)); sw = d_prop[jp]
        poses = []
        d0 = [0.0] * n; poses.append(("stowed", d0))
        d1 = [0.0] * n; d1[jp] = 0.5 * sw; poses.append((f"exit swing {0.5 * sw:.0f}", d1))
        d2 = [0.0] * n; d2[jp] = sw; poses.append((f"exit swing {sw:.0f}, stop + bolt", d2))
        poses.append(("knuckles open (propeller)", d_prop))
        for c, (ttl, dd) in enumerate(poses):
            ax = axs[r, c]; whole_arm(ax, g, dd); sphere_arc(ax, -5, 360)
            ax.set_aspect("equal"); ax.set_xlim(-60, 330); ax.set_ylim(-170, 80); ax.axhline(0, color="#aaaaaa", lw=0.5)
            ax.set_title(f"group {g}: {ttl}", fontsize=9)
    fig.suptitle("Rev 5 propeller cycle from the CAD (A: one exit hinge, crank driven; B: swing hinge, cord driven)", fontsize=11)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "rev5_fig_propeller_cycle.png"), dpi=120); plt.close(fig)


if __name__ == "__main__":
    fig_exit_hinge(); fig_leg_cycle(); fig_prop_cycle()
    print("rev5 CAD figures written to", OUT)
