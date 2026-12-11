"""Plunger (feed) options for the R2 revolver tool hand, to scale.  (2026-12-11)
Forest: "like the linear extender ... in the centre of the cylinder magazine ... and pushes internally".
Options: L0 belt carriage outside (as built) / L1 central lead screw / L2 central belt loop / L3 bought micro actuator in the centre.
Sections (y = 0) and the z = 50 plan are sliced from the real R2 CAD meshes (variant_base.npz from toolhand_r2_variant_export.py); the central
parts are drawn from their dimensions below.  Clearance of a central column and of the arm path against the real parts is computed with booleans.
python3 toolhand_r2_plunger_study.py VARDIR  ->  toolhand_r2_plunger_study.png, toolhand_r2_plunger_study.json"""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE))
import numpy as np
import manifold3d as mf
import toolhand_r2_cad as C
from toolhand_revolver_cad import cyl, box, ring

VAR = sys.argv[1] if len(sys.argv) > 1 else "."
Z = np.load(os.path.join(VAR, "variant_base.npz"))
NAMES = [k[:-3] for k in Z.files if k.endswith("__v")]
E, CX, P = C.E, C.CX, C.P
LIFT = 3.1          # cylinder + wheel go up so the arm can park above the rear plate boss (z 5.2) and below the wheel
ARM_PARK = 5.3

# ---- central column dimensions (mm), all printed walls >= 0.9
SLEEVE = (4.8, 5.7)         # rotating hub sleeve (r), 5 slits 3.4 wide
COLUMN = (3.7, 4.6)         # stationary slotted tube (r), slot 3.4 wide on the station side
FREE_R = E - (P["ch_r"] + P["ch_wall"])       # 5.86 : free radius between the chamber walls
SLIT = 3.4
ARM_T = 3.0


def M(n, dz=0.0):
    m = mf.Manifold(mf.Mesh(vert_properties=Z[n + "__v"].astype(np.float32), tri_verts=Z[n + "__f"].astype(np.uint32)))
    return m.translate([0, 0, dz]) if dz else m


def polys(m, plane):
    """Polygons of a section: plane 'y0' -> (x, z); plane z -> (x, y).  Returns list of Nx2 arrays (outer loops and holes, even-odd)."""
    if m.is_empty(): return []
    if plane == "y0":
        r = m.rotate([90, 0, 0])                      # (x, y, z) -> (x, -z, y)
        cs = r.slice(0.0)
        return [np.column_stack([p[:, 0], -p[:, 1]]) for p in cs.to_polygons()]
    cs = m.slice(plane)
    return [np.asarray(p) for p in cs.to_polygons()]


# ------------------------------------------------------------------ clearance by boolean
SKIP = ("cylinder", "cart", "carriage", "belt", "pulley", "roller", "hw_axle_roller", "hw_rod", "hw_belt", "hw_motor_feed", "hw_brg_pulley")


def clearance():
    out = {}

    def hit(label, vol):
        rows = []
        for n in NAMES:
            if n.startswith(SKIP): continue
            i = M(n) ^ vol
            v = i.volume()
            if v > 0.05:
                bb = i.bounding_box(); rows.append((n, round(v, 1), round(bb[2], 1), round(bb[5], 1)))
        out[label] = rows
    hit("column r5.7 z0..95", cyl(5.7, 0.0, 95.0, (CX, 0), 64))
    hit("column r5.7 z95..140", cyl(5.7, 95.0, 140.0, (CX, 0), 64))
    hit("arm path z3..90", box(CX + 3.5, CX + 9.5, -1.7, 1.7, 3.0, 90.0))
    # 3 spin motors at 100/220/340 deg (R2-lite, balanced) against the column z 84..110: centre distance from the central axis
    for a in (100.0, 220.0, 340.0):
        x, y = C.motor_xy(a); d = math.hypot(x - CX, y)
        out["spin motor %d deg to column axis (mm, needs >= 11.7 + half motor width 6 = 11.7..12.5)" % a] = round(d, 1)
    for a in (150.0, 210.0):
        x, y = C.motor_xy(a); out["as-built spin motor %d deg to column axis" % a] = round(math.hypot(x - CX, y), 1)
    return out


# ------------------------------------------------------------------ section scene per option
def base_parts(shift):
    """Real R2 parts for the y=0 section; the cylinder and cartridges are lifted by `shift`."""
    parts = {}
    for n in NAMES:
        dz = shift if (n == "cylinder" or n.startswith("cart")) else 0.0
        parts[n] = (M(n, dz), dz)
    return parts


def column_parts():
    z0, z1 = ARM_PARK - 0.2, 88.5
    col = ring(COLUMN[0], COLUMN[1], z0, z1, (CX, 0), 64) - box(CX + 3.0, CX + 6.0, -SLIT / 2, SLIT / 2, z0 - 1, z1 + 1)
    return col


def sleeve_parts():
    zc0 = P["z_cyl0"] + LIFT
    sl = ring(SLEEVE[0], SLEEVE[1], zc0 - 10.0 + 0.0, C.Z_CYL1 + LIFT, (CX, 0), 64)
    sl -= box(CX + 3.0, CX + 7.0, -SLIT / 2, SLIT / 2, zc0 - 11.0, C.Z_CYL1 + LIFT + 1)
    return sl


def arm(z):
    """Fork arm from the column to the station neck (radial +x), thickness 3, with the cup around the neck."""
    a = box(CX + 3.4, CX + E - 1.0, -2.5, 2.5, z, z + ARM_T) - cyl(P["finger_tip_r"], z - 1, z + ARM_T + 1, (CX + E, 0), 48)
    return a


def scene(opt):
    sh = 0.0 if opt == "L0" else LIFT
    parts = base_parts(sh)
    S = []          # (manifold, colour, label)
    drop = set()
    if opt != "L0":
        drop |= {"carriage", "belt", "pulley", "roller", "hw_axle_roller", "hw_belt", "hw_rod_0", "hw_rod_1", "hw_motor_feed", "hw_brg_pulley", "rail", "hw_pin_cyl", "worm", "hw_brg_worm", "hw_motor_sel"}
    for n, (m, dz) in parts.items():
        if n in drop: continue
        if n == "cylinder" and opt != "L0":
            m = m - cyl(SLEEVE[0], 0, 100, (CX, 0), 64)                 # the solid hub goes, the sleeve replaces it
            m = m + ring(SLEEVE[0], SLEEVE[1], P["z_cyl0"] + LIFT - 6.0, C.Z_CYL1 + LIFT, (CX, 0), 64)
            m = m - box(CX + 3.0, CX + 7.0, -SLIT / 2, SLIT / 2, 5.0, C.Z_CYL1 + LIFT + 1)
        col = "#9aa3ad"
        if n == "cylinder": col = "#d9b36c"
        if n.startswith("cart"): col = "#f2c9a0"
        if n in ("carriage", "belt", "pulley", "roller", "hw_belt", "hw_rod_0", "hw_rod_1", "hw_axle_roller", "hw_motor_feed", "hw_brg_pulley") and opt == "L0": col = "#d64545"
        S.append((m, col, n))
    zc0 = P["z_cyl0"] + LIFT
    if opt == "L1":
        S.append((column_parts(), "#6b7a8f", "column"))
        scr = cyl(2.0, ARM_PARK - 2.0, 87.0, (CX, 0), 24)
        S.append((scr, "#2f6fd0", "screw"))
        nut = cyl(3.0, ARM_PARK, ARM_PARK + 9.0, (CX, 0), 32) - cyl(2.0, ARM_PARK - 1, ARM_PARK + 10, (CX, 0), 24)
        S.append((nut + arm(ARM_PARK + 6.0), "#d64545", "nut + arm"))
    if opt == "L2":
        S.append((column_parts(), "#6b7a8f", "column"))
        r = 6.37 / 2
        zl, zh = ARM_PARK + 1.0, 86.0
        pul = C.ycyl(r + 0.5, -2.0, 2.0, CX, zl, 32) + C.ycyl(r + 0.5, -2.0, 2.0, CX, zh, 32)
        S.append((pul, "#2f9a5b", "pulleys"))
        runs = box(CX - r - 0.7, CX - r + 0.7, -1.5, 1.5, zl, zh) + box(CX + r - 0.7, CX + r + 0.7, -1.5, 1.5, zl, zh)
        S.append((runs, "#2f9a5b", "belt"))
        S.append((arm(ARM_PARK + 2.0), "#d64545", "arm"))
    if opt == "L3":
        # PQ12-class bought actuator, 100 mm stroke version body (est. 15 x 12 x 130): far larger than the free circle
        body = box(CX - 7.5, CX + 7.5, -6.0, 6.0, ARM_PARK, ARM_PARK + 130.0)
        S.append((body, "#d64545", "bought actuator (est.)"))
    return S


def ghost_cart(shift, s):
    return M("cart0", shift + s)


def draw_section(ax, opt):
    from matplotlib.patches import Polygon
    sh = 0.0 if opt == "L0" else LIFT
    for m, col, n in scene(opt):
        P_ = polys(m, "y0")
        if not P_: continue
        # even-odd fill: draw outer loops then holes white (areas sign)
        for p in P_:
            a = 0.5 * np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1])
            ax.add_patch(Polygon(p, closed=True, fc=col if a < 0 else "white", ec="#333", lw=0.35, zorder=3 if a < 0 else 4))
    g = polys(ghost_cart(sh, 69.0), "y0")
    for p in g: ax.add_patch(Polygon(p, closed=True, fc="none", ec="#c05a00", lw=0.9, ls="--", zorder=6))
    ax.set_aspect("equal"); ax.set_xlim(-34, 32); ax.set_ylim(-3, 152)
    ax.set_xticks([]); ax.set_yticks([0, 25, 50, 75, 100, 125, 150]); ax.tick_params(labelsize=7)
    ax.axvline(CX, color="#999", lw=0.5, ls=":", zorder=1); ax.axvline(0, color="#999", lw=0.5, ls=":", zorder=1)
    ax.text(CX, 156, "cylinder\naxis", ha="center", fontsize=6.5, color="#666"); ax.text(0, 156, "barrel\naxis", ha="center", fontsize=6.5, color="#666")


def draw_plan(ax, opt):
    from matplotlib.patches import Polygon, Circle, Rectangle
    sh = 0.0
    cyl_m = M("cylinder"); cs = [M("cart%d" % k) for k in range(5)]
    if opt != "L0":
        cyl_m = cyl_m - cyl(SLEEVE[0], 0, 100, (CX, 0), 64) + ring(SLEEVE[0], SLEEVE[1], 0, 100, (CX, 0), 64)
        for k in range(5):
            cyl_m -= box(3.0, 7.0, -SLIT / 2, SLIT / 2, 0, 100).rotate([0, 0, C.ANG * k]).translate([CX, 0, 0])
    pol = polys(cyl_m, 50.0)
    for p in pol:
        a = 0.5 * np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1])
        ax.add_patch(Polygon(p, closed=True, fc="#d9b36c" if a > 0 else "white", ec="#333", lw=0.4, zorder=2 if a > 0 else 3))
    for m in cs:
        for p in polys(m, 30.0):
            a = 0.5 * np.sum(p[:, 0] * np.roll(p[:, 1], -1) - np.roll(p[:, 0], -1) * p[:, 1])
            ax.add_patch(Polygon(p, closed=True, fc="#f2c9a0" if a > 0 else "white", ec="#333", lw=0.35, zorder=4 if a > 0 else 5))
    ax.add_patch(Circle((CX, 0), FREE_R, fill=False, ec="#1a7f4b", lw=1.2, ls="--", zorder=8))
    ax.text(CX, -FREE_R - 2.2, "free circle r %.2f" % FREE_R, ha="center", fontsize=6.5, color="#1a7f4b")
    if opt == "L0":
        ax.add_patch(Rectangle((P["finger_x1"] - 7, -2.5), 7 + 3, 5, fc="#d64545", ec="#333", lw=0.4, zorder=6))
        ax.text(14, 6.5, "finger comes\nfrom outside", fontsize=6.5, color="#a00", ha="left")
    elif opt in ("L1", "L2"):
        ax.add_patch(Circle((CX, 0), COLUMN[1], fc="#6b7a8f", ec="#333", lw=0.4, zorder=7)); ax.add_patch(Circle((CX, 0), COLUMN[0], fc="white", ec="#333", lw=0.4, zorder=8))
        if opt == "L1":
            ax.add_patch(Circle((CX, 0), 2.0, fc="#2f6fd0", ec="#123", lw=0.4, zorder=9))
            ax.add_patch(Rectangle((CX + 2.0, -1.5), 2.8, 3.0, fc="#d64545", ec="#333", lw=0.4, zorder=9))
        else:
            r = 6.37 / 2
            for sgn in (-1, 1): ax.add_patch(Rectangle((CX + sgn * r - 0.7, -1.5), 1.4, 3.0, fc="#2f9a5b", ec="#123", lw=0.4, zorder=9))
        ax.add_patch(Rectangle((CX + 3.4, -2.5), E - 4.4, 5.0, fc="#d64545", ec="#333", lw=0.4, alpha=0.9, zorder=9))
        ax.text(CX + 5.5, 7.6, "arm through\nthe inner slit", fontsize=6.5, color="#a00", ha="left")
    else:
        ax.add_patch(Rectangle((CX - 7.5, -6.0), 15.0, 12.0, fc="#d64545", ec="#700", lw=0.8, alpha=0.55, zorder=9))
        ax.text(CX, 8.5, "15 x 12 body (est.)\nwider than the circle", fontsize=6.5, color="#a00", ha="center")
    ax.set_aspect("equal"); ax.set_xlim(CX - 10, 24); ax.set_ylim(-17, 17); ax.set_xticks([]); ax.set_yticks([])


def main():
    clr = clearance()
    print(json.dumps(clr, indent=1))
    # ---------------- numbers (est. where marked)
    n20 = dict(stall_A=0.75, T30=0.39 * 0.0980665, T100=1.3 * 0.0980665, rpm30=1100.0, rpm100=330.0)       # kg.cm -> N.m
    sw = (E - 5.5 + 1.0) - 0.0
    stroke_c = 69.0 + (P["z_cyl0"] + LIFT - P["neck_L"] + 0.5 - ARM_PARK)       # arm parks at z 5.3 instead of z 16.5
    # L1 screw: 2 mm lead, mean dia 4.5, printed pair mu 0.25
    lead = 2.0; dm = 4.5; lam = math.atan(lead / (math.pi * dm)); phi = math.atan(0.25); eta = math.tan(lam) / math.tan(lam + phi)
    F_stall1 = 2 * math.pi * eta * n20["T30"] / (lead / 1000.0)
    v1 = n20["rpm30"] / 60.0 * lead * 0.85
    # L2 belt: 10T GT2 PD 6.37
    pd = 6.37; F_stall2 = n20["T100"] / (pd / 2000.0); v2 = n20["rpm100"] / 60.0 * math.pi * pd * 0.85
    res = dict(stroke_central=round(stroke_c, 1), lift=LIFT,
               L1=dict(lead=lead, lam_deg=round(math.degrees(lam), 1), selflock_mu_min=round(math.tan(lam), 3), eta=round(eta, 2), F_stall=round(F_stall1, 1),
                       F_25=round(0.25 * F_stall1, 1), speed=round(v1, 1), t_stroke=round(stroke_c / v1, 1), hold_ratio_heat=0.0),
               L2=dict(pd=pd, F_stall=round(F_stall2, 1), F_hold8_pct=round(8.0 / F_stall2 * 100, 0), heat_vs_guideline=round((8.0 / F_stall2 / 0.25) ** 2, 2),
                       speed=round(v2, 0), t_stroke=round(stroke_c / v2, 2)),
               L0=dict(F_stall=25.0, hold_pct=32, heat=1.64, t=0.39, stroke=69.0), clearance=clr, free_r=round(FREE_R, 2))
    json.dump(res, open(os.path.join(HERE, "toolhand_r2_plunger_study.json"), "w"), indent=1, default=float)
    print(json.dumps(res, indent=1, default=float))
    figure(res)


def figure(r):
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt, textwrap
    fig = plt.figure(figsize=(21, 22), dpi=100)
    gs = fig.add_gridspec(3, 4, height_ratios=[2.2, 1.0, 1.5], hspace=0.16, wspace=0.05)
    titles = [("L0  Belt carriage outside (as built)", "#444"), ("L1  Central lead screw + nut arm (linear extender)", "#1a7f4b"),
              ("L2  Central belt loop + arm", "#b36b00"), ("L3  Bought micro actuator in the centre", "#a02020")]
    for i, o in enumerate(("L0", "L1", "L2", "L3")):
        ax = fig.add_subplot(gs[0, i]); draw_section(ax, o); ax.set_title(titles[i][0], fontsize=12.5, color=titles[i][1], fontweight="bold")
        ax2 = fig.add_subplot(gs[1, i]); draw_plan(ax2, o); ax2.set_title("section at z 50, looking down the tool axis", fontsize=8.5, color="#666")
    axt = fig.add_subplot(gs[2, :]); axt.axis("off")
    L1, L2 = r["L1"], r["L2"]
    cols = ["", "L0  belt outside", "L1  central screw", "L2  central belt", "L3  bought actuator"]
    rows = [
        ["Feed hardware mass (est.)", "~28 g (motor, belt, rods, carriage, roller, lobe)", "~15 g (-13 g): motor, screw, nut arm, tube, sleeve replaces solid hub", "~15 g (-13 g): motor, belt, 2 pulleys, arm, tube", "heavier, does not fit"],
        ["Stroke the finger travels", "69 mm", "%.0f mm (arm parks below the wheel, cylinder +%.1f mm)" % (r["stroke_central"], r["lift"]), "%.0f mm (same)" % r["stroke_central"], "20 to 100 mm versions"],
        ["Time for one stroke (est.)", "%.2f s no-load, ~0.6 s loaded" % r["L0"]["t"], "%.1f s (2 mm lead, 30:1 N20, %.0f mm/s)" % (L1["t_stroke"], L1["speed"]), "%.1f s (10T pulley, 100:1 N20, %.0f mm/s)" % (L2["t_stroke"], L2["speed"]), "28 mm/s at 18 N, 15 mm/s at 45 N (listing)"],
        ["Push available", "25 N at stall", "%.0f N at stall, %.1f N at the 25 %% guideline (needs 8 N seat + ~2 N)" % (L1["F_stall"], L1["F_25"]), "%.0f N at stall; 8 N hold = %.0f %% of stall" % (L2["F_stall"], L2["F_hold8_pct"]), "18 to 50 N"],
        ["Holding the 8 N seat push", "32 % of stall: 1.64x heat guideline, needs a latch", "self-locks (mu > %.2f, printed pair about 0.25): no hold current" % L1["selflock_mu_min"], "%.2fx heat guideline: ok, no latch, but no self-lock" % L2["heat_vs_guideline"], "self-locking leadscrew"],
        ["Fits the free circle (r %.2f)" % r["free_r"], "n/a, outside", "yes: sleeve 0.9, gap 0.2, column 0.9, screw dia 4 (walls 0.9 printed)", "yes, tighter: belt loop 7.8 wide in a 7.4 bore only with a split pulley; belt can't be tensioned inside", "no (est. 15 x 12 body)"],
        ["What else has to change (all central options)", "nothing", "worm off the station side (it blocks the arm path), 5 inner slits, drive motor to the rear, spin motors to 100/220/340 deg", "same as L1, plus belt install and tension solved inside a tube", "same, and no room"],
        ["Open items it closes", "-", "belt clamp, tensioner, pulley install, rods, roller axle, hold heat", "closes rods, roller axle; keeps belt clamp and tensioner", "-"],
        ["Risk", "known; feed hold heat", "medium: 0.9 mm printed walls, 5 slits, slow stroke", "high: belt inside a tube", "killed"],
    ]
    rows = [[textwrap.fill(c, w) for c, w in zip(rw, (24, 28, 40, 40, 22))] for rw in rows]
    t = axt.table(cellText=rows, colLabels=cols, loc="center", cellLoc="left", colWidths=[0.14, 0.17, 0.25, 0.25, 0.14], bbox=[0, 0, 1, 1])
    t.auto_set_font_size(False); t.set_fontsize(9.2); 
    for (i, j), c in t.get_celld().items():
        if j == 2 and i > 0: c.set_facecolor("#e3f4e8")
        if i == 0: c.set_facecolor("#e8e8ee"); c.set_text_props(fontweight="bold")
    fig.subplots_adjust(top=0.95, bottom=0.02, left=0.03, right=0.99)
    fig.suptitle("Rethinking the plunger: a linear extender in the centre of the cylinder (sections at y = 0 from the real R2 CAD, one scale; orange dashes = fed cartridge at full stroke)", fontsize=14.5, y=0.985)
    fig.savefig(os.path.join(HERE, "toolhand_r2_plunger_study.png"), bbox_inches="tight"); plt.close(fig)


if __name__ == "__main__":
    main()
