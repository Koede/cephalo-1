"""Cephalo-0 body figures from the CAD solids.   python3 body_figs.py  -> figs/section_y0.png, figs/section_x_diag.png, figs/sections_z.png, figs/layout_labels.png
Sections are cut from the same manifold3d solids that make the STL files (nothing is redrawn by hand).
"""
import os, sys, math, json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.path import Path
from matplotlib.patches import PathPatch, Circle
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from body_params import *
import body_design as BD
import body_checks as BC

FIG = os.path.join(HERE, "figs"); os.makedirs(FIG, exist_ok=True)
COL = {"F": "#8a9099", "A": "#e07b39", "B": "#3f7fc1", "MX": "#4aa564", "MY": "#e3c32f", "CX": "#9b59b6", "CY": "#9b59b6"}
SHELLS = {"shell_cap", "shell_band", "shell_upper", "eye_lens"}

def polys_of(solid, plane):
    """plane: ('z', h) slices at z = h; ('y',) slices at y = 0 returning (x, z); ('d', az) slices the vertical plane at azimuth az returning (u, z)."""
    if plane[0] == "z":
        cs = solid.slice(plane[1]); pts = [np.asarray(p) for p in cs.to_polygons()]
        return pts
    if plane[0] == "y":
        s = solid.rotate([90, 0, 0])                    # (x, y, z) -> (x, -z, y): the plane y = 0 becomes z = 0
        return [np.column_stack([p[:, 0], -p[:, 1]]) for p in (np.asarray(q) for q in s.slice(0.0).to_polygons())]
    if plane[0] == "d":
        s = solid.rotate([0, 0, -plane[1]]).rotate([90, 0, 0])
        return [np.column_stack([p[:, 0], -p[:, 1]]) for p in (np.asarray(q) for q in s.slice(0.0).to_polygons())]

def patch(polys, **kw):
    verts, codes = [], []
    for p in polys:
        if len(p) < 3: continue
        verts += list(p) + [p[0]]; codes += [Path.MOVETO] + [Path.LINETO] * (len(p) - 1) + [Path.CLOSEPOLY]
    if not verts: return None
    return PathPatch(Path(verts, codes), **kw)

def draw_section(ax, parts, plane, pockets=None, label_parts=()):
    for p in parts:
        if p.solid is None: continue
        shell = p.name in SHELLS
        s = p.solid
        if p.name in BC.RETRACT: s = s    # engaged position
        pl = polys_of(s, plane)
        pa = patch(pl, facecolor=("#d9d9d9" if shell else COL.get(p.owner, "#999")), edgecolor="#333", lw=0.3, alpha=(0.55 if shell else 0.95), zorder=(1 if shell else 2))
        if pa: ax.add_patch(pa)
    if pockets is not None:
        for pk in pockets:
            for p in polys_of(pk, plane):
                ax.plot(np.r_[p[:, 0], p[0, 0]], np.r_[p[:, 1], p[0, 1]], color="#c0392b", lw=0.8, ls="--", zorder=5)

def lock_sections(parts):
    """Sections through the three lock bolt axes (plane x = bolt x in the arm frame, view across the arm: y horizontal, z up): housing, bush, cam, doubler, shell wall, the rev 5 bolt locked
    (grey) and retracted (dashed), the skin radii.  A L2 (arm 0), B L0 and B L1 (arm 1)."""
    import trimesh, manifold3d as mf
    cases = [("A  L2  (arm 0, rotor A, cap)", 0, "A", 109.22, -79.35, ["arm_A_bolt_L2"], 8.0),
             ("B  L0  (arm 1, rotor B, band)", 1, "B", 126.51, -39.44, ["arm_B_bolt_L0"], 9.0),
             ("B  L1  (arm 1, rotor B, band)", 1, "B", 136.26, -28.96, ["arm_B_bolt_L1"], 8.0)]
    fig, axs = plt.subplots(1, 3, figsize=(18, 6.4))
    for ax, (title, k, g, xc, zc, bolts, stroke) in zip(axs, cases):
        def sec(solid):
            T = BD.rotz(solid, -90.0 * k).rotate([0, -90, 0])
            return [np.column_stack([q[:, 1], -q[:, 0]]) for q in (np.asarray(c) for c in T.slice(xc).to_polygons())]
        for p_ in parts:
            if p_.solid is None: continue
            if p_.name in SHELLS: pa = patch(sec(p_.solid), facecolor="#d9d9d9", edgecolor="#333", lw=0.3, alpha=0.6, zorder=1)
            elif p_.name.startswith(f"arm{k}_"): pa = patch(sec(p_.solid), facecolor=COL.get(p_.owner, "#999"), edgecolor="#222", lw=0.4, alpha=0.95, zorder=3)
            elif p_.owner in ("A", "B", "F") and not p_.name.startswith("arm"): pa = patch(sec(p_.solid), facecolor=COL.get(p_.owner, "#999"), edgecolor="#555", lw=0.2, alpha=0.5, zorder=2)
            else: continue
            if pa: ax.add_patch(pa)
        for b in bolts:
            t = trimesh.load(os.path.join(ARMS_PARTS, b + ".stl")); man = mf.Manifold(mf.Mesh(vert_properties=np.asarray(t.vertices, np.float32), tri_verts=np.asarray(t.faces, np.uint32)))
            T0 = man.rotate([0, -90, 0]); pl = [np.column_stack([q[:, 1], -q[:, 0]]) for q in (np.asarray(c) for c in T0.slice(xc).to_polygons())]
            pa = patch(pl, facecolor="#444", edgecolor="k", lw=0.6, alpha=0.9, zorder=4)
            if pa: ax.add_patch(pa)
            for q in pl: ax.plot(np.r_[q[:, 0], q[0, 0]] + stroke, np.r_[q[:, 1], q[0, 1]], color="#c0392b", lw=0.9, ls="--", zorder=6)
        # skin radii at this x: z of the inner and outer sphere surface as a function of y
        yy = np.linspace(-70, 70, 200)
        for r_, ls in ((R, "-"), (R - WALL, ":")):
            zz = np.sqrt(np.maximum(r_ ** 2 - xc ** 2 - yy ** 2, 0)); ax.plot(yy, np.where(zz > 0, -zz, np.nan), color="k", lw=0.7, ls=ls); ax.plot(yy, np.where(zz > 0, zz, np.nan), color="k", lw=0.7, ls=ls)
        ax.set_xlim(-12, 72); ax.set_ylim(zc - 26, zc + 26); ax.set_aspect("equal"); ax.set_title(title + f"  plane x = {xc} mm", fontsize=9); ax.set_xlabel("y across the arm, mm")
        ax.axvline(0, color="#aaa", lw=0.3)
    axs[0].set_ylabel("z mm")
    fig.suptitle("Cephalo-0 body v2, lock sections through the bolt axes: housing, bush, cam sleeve, doubler (coloured), rev 5 bolt locked (dark) and retracted (red dashed); solid line outer skin R 150, dotted inner skin 148.8")
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "lock_sections.png"), dpi=130); plt.close(fig)

def avionics_layout(parts):
    """Plan view at three levels of the upper body: ESCs on the deck, pack/BMS, avionics stack (boards), mast bore."""
    fig, axs = plt.subplots(1, 3, figsize=(17, 6))
    for ax, (z, t) in zip(axs, ((16.0, "z = 16: ESC boxes on the deck (az 225, 315)"), (60.0, "z = 60: pack on the tray, carriage and rods"), (90.0, "z = 90: avionics boards"))):
        draw_section(ax, [p for p in parts if p.solid is not None], ("z", z), None)
        rr = math.sqrt(max(R * R - z * z, 0)); th = np.linspace(0, 2 * math.pi, 300); ax.plot(rr * np.cos(th), rr * np.sin(th), color="k", lw=0.6)
        ax.set_aspect("equal"); ax.set_xlim(-R * 1.05, R * 1.05); ax.set_ylim(-R * 1.05, R * 1.05); ax.set_title(t, fontsize=9); ax.set_xlabel("x mm")
    axs[0].set_ylabel("y mm"); fig.suptitle("Cephalo-0 body v2, upper body plan sections (ESC 51.5 x 44 x 12, BMS 62 x 30 x 8, three 50 x 50 x 8 boards)")
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "upper_body_plans.png"), dpi=120); plt.close(fig)

def main():
    parts, sh = BD.build()
    drawn = [p for p in parts if p.solid is not None]
    # ---- 1. section through the arm 0 / arm 2 plane (y = 0)
    fig, ax = plt.subplots(figsize=(10.5, 8.2))
    pk = [BC.pocket(0), BC.pocket(2)]
    draw_section(ax, drawn, ("y",), pk)
    th = np.linspace(0, 2 * math.pi, 400)
    ax.plot(R * np.cos(th), R * np.sin(th), color="k", lw=0.6); ax.plot((R - WALL) * np.cos(th), (R - WALL) * np.sin(th), color="k", lw=0.4)
    for phi in SEAM_PHI:
        a = math.radians(phi)
        ax.plot([0, 1.02 * R * math.sin(a)], [0, -1.02 * R * math.cos(a)], color="#555", lw=0.5, ls=":"); ax.plot([0, -1.02 * R * math.sin(a)], [0, -1.02 * R * math.cos(a)], color="#555", lw=0.5, ls=":")
        ax.text(1.03 * R * math.sin(a), -1.03 * R * math.cos(a), f"seam {phi} deg", fontsize=7)
    for z, t in ((Z_TIE_A, "tie plane A  z = -85.5"), (Z_TIE_B, "tie plane B  z = -30.25")):
        ax.axhline(z, color="#777", lw=0.4, ls="-."); ax.text(-R * 0.98, z + 1.5, t, fontsize=7)
    ax.axhline(0, color="#aaa", lw=0.3)
    lab = [("mast (hollow)", (0, -40)), ("deck", (100, 14)), ("pack (y\' slide)", (0, 54)), ("motor A", (46, -102)), ("motor B", (46, -47)), ("rotor board B", (-44, -22)), ("drum B + lock B", (-48, -2)), ("drum A + lock A", (35, -139)), ("avionics", (-45, 98)), ("arm pocket (dashed)", (95, -50))]
    for t, (x, z) in lab: ax.text(x, z, t, fontsize=7, ha="center", color="#111", bbox=dict(fc="white", ec="none", alpha=0.6, pad=0.5), zorder=9)
    ax.set_aspect("equal"); ax.set_xlim(-R * 1.12, R * 1.12); ax.set_ylim(-R * 1.08, R * 1.08); ax.set_xlabel("x mm (arm 0 right, arm 2 left)"); ax.set_ylabel("z mm")
    ax.set_title("Cephalo-0 body, section y = 0 through arms 0 and 2 (CAD slice). Grey fixed, orange rotor A, blue rotor B, red dashed arm pockets")
    from matplotlib.lines import Line2D
    ax.legend(handles=[Line2D([0], [0], color=COL[k], lw=6, label=l) for k, l in (("F", "fixed body"), ("A", "rotor A (cap)"), ("B", "rotor B (band)"), ("MX", "X' carriage"), ("MY", "Y' tray and pack"))], loc="lower left", fontsize=7)
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "section_y0.png"), dpi=140); plt.close(fig)
    # ---- 2. vertical section along the X' stage diagonal (azimuth 45 deg)
    fig, ax = plt.subplots(figsize=(10.5, 8.2))
    draw_section(ax, drawn, ("d", 45.0), None)
    ax.plot(R * np.cos(th), R * np.sin(th), color="k", lw=0.6)
    ax.set_aspect("equal"); ax.set_xlim(-R * 1.12, R * 1.12); ax.set_ylim(-R * 1.08, R * 1.08); ax.set_xlabel("distance along the 45 deg diagonal mm (X' axis, servo X' on the right)"); ax.set_ylabel("z mm")
    ax.set_title("Cephalo-0 body, vertical section through the X' diagonal (azimuth 45 deg): deck, carriage, tray and pack, ESC, balance weight")
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "section_x_diag.png"), dpi=140); plt.close(fig)
    # ---- 3. horizontal sections: tie planes and the stage level
    fig, axs = plt.subplots(1, 3, figsize=(17, 6.2))
    for ax, (z, t) in zip(axs, ((Z_TIE_A, "z = -85.5 (tie plane A: plate, bell, spokes)"), (Z_TIE_B, "z = -30.25 (tie plane B: bars, spokes, band ring)"), (17.5, "z = +17.5 (stage level: carriage plate, rods, bushings, balance weights, trim slugs)"))):
        draw_section(ax, drawn, ("z", z), [BC.pocket(k) for k in range(4)])
        rr = math.sqrt(R * R - z * z); ax.plot(rr * np.cos(th), rr * np.sin(th), color="k", lw=0.6)
        ax.set_aspect("equal"); ax.set_xlim(-R * 1.05, R * 1.05); ax.set_ylim(-R * 1.05, R * 1.05); ax.set_title(t, fontsize=9); ax.set_xlabel("x mm")
    axs[0].set_ylabel("y mm"); fig.suptitle("Cephalo-0 body, horizontal sections, red dashed: arm pockets")
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "sections_z.png"), dpi=130); plt.close(fig)
    # ---- 4. sweep zones: what each rotor's carried parts may occupy (the interface to the arm engineer)
    cf = os.path.join(HERE, "out", "checks.json")
    if os.path.exists(cf):
        fz = json.load(open(cf)).get("rotor_sweep_free_z_mm")
        if fz:
            fig, ax = plt.subplots(figsize=(7.5, 6.5))
            draw_section(ax, [p for p in drawn if p.name in SHELLS or p.owner in ("F", "A", "B")], ("y",), [BC.pocket(0)])
            ax.plot(R * np.cos(th), R * np.sin(th), color="k", lw=0.5)
            ax.axhspan(-R, fz["A_carried_below"], xmin=0.5, xmax=0.78, color="#e07b39", alpha=0.22); ax.axhspan(-R, fz["B_carried_below"], xmin=0.78, xmax=1.0, color="#3f7fc1", alpha=0.18)
            ax.text(92, -140, f"rotor A parts\nbelow z = {fz['A_carried_below']:.1f}", fontsize=7, color="#a04b10"); ax.text(128, -120, f"rotor B parts\nbelow z = {fz['B_carried_below']:.1f}", fontsize=7, color="#1f4f85")
            ax.set_aspect("equal"); ax.set_xlim(0, R * 1.08); ax.set_ylim(-R * 1.05, 40); ax.set_title("Sweep zones at r 86 to 125 mm (shaded) for parts carried by each rotor", fontsize=9)
            fig.tight_layout(); fig.savefig(os.path.join(FIG, "sweep_zones.png"), dpi=130); plt.close(fig)
    lock_sections(parts); avionics_layout(parts)
    print("figures written to", FIG)

if __name__ == "__main__":
    main()
