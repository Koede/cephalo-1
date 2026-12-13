"""Further-minimisation options for the R2 (all N20) revolver tool hand: shaded mockups at one scale and camera + numbers table.  (2026-12-11)
Variants are exported by toolhand_r2_variant_export.py (R2_OVERRIDE hook in toolhand_r2_cad.py), so A/B/C are real CAD from the same code.
D (cartridge spins in its own chamber) is a concept built from the wide-pitch variant plus primitives; E (magazine in the arm, through-feed) is a plan view
because the numbers kill it.  Mass lightening (-20 % of printed mass) is an estimate and is not modelled in the meshes.
python3 toolhand_r2_min_study.py VARDIR -> toolhand_r2_min_study.png (+ toolhand_r2_min_{A..D}.png)"""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE))
import numpy as np
from PIL import Image
import manifold3d as mf
import render as RD
import toolhand_r2_render as RN
import toolhand_r2_cad as C
from toolhand_revolver_cad import cyl, box, ring

VAR = sys.argv[1] if len(sys.argv) > 1 else "."
S, LIFT = RN.S, RN.LIFT


def load(name):
    z = np.load(os.path.join(VAR, "variant_%s.npz" % name)); meta = json.loads(str(z["meta"]))
    parts = {k[:-3]: (z[k], z[k[:-3] + "__f"]) for k in z.files if k.endswith("__v")}
    return parts, meta


def man_mesh(m):
    me = m.to_mesh(); return np.asarray(me.vert_properties)[:, :3].astype(np.float32), np.asarray(me.tri_verts).astype(np.int32)


def coupler():
    return {n: man_mesh(m) for n, m in RN.coupler_parts().items()}


def prims(parts, sel=-1, colour=None):
    out = []; pid = 20
    for n, (V0, F0) in parts.items():
        if len(F0) == 0: continue
        V = V0.astype(float).copy(); V[:, 2] += LIFT; V *= S
        pid += 1; col = (colour or RN.colour)(n, sel)
        out.append((V, F0.astype(np.int64), np.tile(np.asarray(col, float), (len(F0), 1)), pid))
    return out


def shot(parts, name, sel=-1, eye=(300, -300, 235), target=(-3, 0, 62), W=700, H=940, colour=None, fov=17.0, cut=None):
    e = np.asarray(eye, float); t = np.asarray(target, float); e[2] += LIFT; t[2] += LIFT
    cam = RD.Camera(e * S, t * S, fov)
    img = Image.fromarray(RD.render(prims(parts, sel, colour), cam, W, H, ss=2, fog=(30.0, 90.0)))
    img.save(os.path.join(HERE, "toolhand_r2_min_%s.png" % name)); return img


def tag(m, v):
    out = dict(m); out.update(v); return out


def build_D():
    P, meta = load("big")
    drop = ("housing", "housing_top", "cap", "spindle", "hw_brg_barrel_rear", "hw_brg_barrel_front", "pinion_", "hw_motor_spin_", "hw_brg_pinion_")
    keep = {n: v for n, v in P.items() if not n.startswith(drop)}
    E = meta["E"]; zc = C.P["z_cyl0"]; s = 50.0
    add = {}
    # gear on every cartridge, 4 mm band at local z 17..21 (OD 17.6 = z20 m0.8), fed one at s = 50, the rest in their chambers
    ang = 72.0
    for k in range(5):
        if k == 0: cx, cy, z0 = 0.0, 0.0, zc + s
        else:
            th = math.radians(ang * k); cx, cy, z0 = -E + E * math.cos(th), E * math.sin(th), zc
        add["gear_cart%d" % k] = man_mesh(ring(5.0, 8.8, z0 + 17.0, z0 + 21.0, (cx, cy), 48))
    zg0, zg1 = zc + s + 17.0, zc + s + 21.0                                           # fed gear band 87..91
    rp = (20 * 0.8 + 12 * 0.8) / 2                                                    # pinion centre radius 13.2
    for i, a in enumerate((100.0, 220.0, 340.0)):
        x, y = rp * math.cos(math.radians(a)), rp * math.sin(math.radians(a))
        add["pinion_%d" % i] = man_mesh(cyl(5.4, zg0, zg1, (x, y), 40))
        add["hw_motor_spin_%d" % i] = man_mesh(box(x - 6.0, x + 6.0, y - 5.0, y + 5.0, zg1 + 1.0, zg1 + 1.0 + 25.6))
        add["hw_brg_pinion_%d" % i] = man_mesh(cyl(3.5, zg0 - 2.0, zg0 - 0.0, (x, y), 24))
    cx = [(0, 0, 14.0)] + [(rp * math.cos(math.radians(a)), rp * math.sin(math.radians(a)), 8.0) for a in (100.0, 220.0, 340.0)]
    from toolhand_revolver_cad import hull_circles
    cage = hull_circles(cx, zg1 + 26.6, zg1 + 29.6) + hull_circles(cx, 84.0, 86.0)
    cage -= cyl(8.2, 80.0, 140.0)
    for a in (100.0, 220.0, 340.0):
        x, y = rp * math.cos(math.radians(a)), rp * math.sin(math.radians(a))
        cage += box(x - 7.0, x + 7.0, y - 6.0, y + 6.0, 85.5, zg1 + 27.0) - box(x - 6.1, x + 6.1, y - 5.1, y + 5.1, 85.0, zg1 + 28.0)
    add["housing_top"] = man_mesh(cage)
    keep.update(add); return keep, meta


def main():
    cp = coupler(); res = {}
    A, mA = load("base"); B, mB = load("lite"); Cc, mC = load("lite4"); D, mD = build_D()
    imgs = {}
    tops = {}
    for key, P in (("A", A), ("B", B), ("C", Cc), ("D", D)):
        parts = dict(P); parts.update(cp)
        imgs[key] = shot(parts, key)
        keep = {n: v for n, v in P.items() if not n.startswith(("cap", "housing_top", "hw_xiao", "hw_driver", "hw_rod", "hw_belt", "pulley"))}
        tops[key] = shot(keep, key + "_top", eye=(0.0, -25.0, 520.0), target=(-4, 0, 60), fov=9.5, W=700, H=700)
    pr = lambda m: m["printed"]
    mass = dict(A=mA["mass"], B=mB["mass"] - 0.20 * pr(mB), C=mC["mass"] - 0.20 * pr(mC))
    d_rm = sum(mD["byname"][k] for k in ("housing", "housing_top", "cap", "spindle", "hw_brg_barrel_rear", "hw_brg_barrel_front", "hw_motor_spin_0", "hw_motor_spin_1", "hw_motor_spin_2", "hw_motor_spin_3",
                                          "pinion_0", "pinion_1", "pinion_2", "pinion_3", "hw_brg_pinion_0", "hw_brg_pinion_1", "hw_brg_pinion_2", "hw_brg_pinion_3"))
    d_add = 6.0 + 5 * 1.0 + 3 * 0.7 + 3 * 9.5 + 3 * 0.5
    mass["D"] = mD["mass"] - d_rm + d_add - 3.0
    stall = lambda n, ratio: round(n * 0.1275 * ratio * 0.95, 2)
    res = dict(mass=mass, reachA=mA["rmax"], reachB=mB["rmax"], reachC=mC["rmax"], reachD=mD["rmax"], topA=mA["ztop"], topD=128.0,
               stallA=stall(4, 3.5), stallB=stall(3, 3.5), stallD=stall(3, 20 / 12))
    json.dump(res, open(os.path.join(HERE, "toolhand_r2_min_study.json"), "w"), indent=1, default=float)
    print(json.dumps(res, indent=1, default=float))
    figure(imgs, tops, res)


def figure(imgs, tops, r):
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle
    fig = plt.figure(figsize=(21, 17), dpi=100)
    gs = fig.add_gridspec(3, 5, height_ratios=[1.35, 1.0, 1.05], hspace=0.12, wspace=0.03)
    titles = [("A  R2 as built", "#444"), ("B  R2-lite: 3 spin motors, lighter parts", "#1a7f4b"), ("C  B + 4-chamber cylinder", "#b36b00"),
              ("D  Cartridge spins in its own chamber (concept)", "#7a3fa0"), ("E  Magazine in the arm, through the connector", "#a02020")]
    for i, k in enumerate("ABCD"):
        ax = fig.add_subplot(gs[0, i]); ax.imshow(imgs[k]); ax.axis("off"); ax.set_title(titles[i][0], fontsize=12.5, color=titles[i][1], fontweight="bold")
        ax = fig.add_subplot(gs[1, i]); ax.imshow(tops[k]); ax.axis("off"); ax.set_title("looking down the tool axis, top cage and cap removed", fontsize=9, color="#666")
    ax = fig.add_subplot(gs[0:2, 4]); ax.set_aspect("equal"); ax.set_xlim(-45, 45); ax.set_ylim(-45, 45)
    ax.add_patch(Circle((0, 0), 20, fill=False, ec="#222", lw=2)); ax.text(0, 21.5, "arm tip bay face, dia 40", ha="center", fontsize=9, color="#222")
    ax.add_patch(Circle((0, 0), 28.3, fill=False, ec="#888", ls="--")); ax.text(0, -33.5, "cuff / collar r 28.3", ha="center", fontsize=9, color="#666")
    for a in (90, 210, 330):
        ax.add_patch(Circle((15.4 * math.cos(math.radians(a)), 15.4 * math.sin(math.radians(a))), 2.5, color="#d9a400"))
    ax.text(30, 38, "3 motor bullets, r 15.4", ha="center", fontsize=8, color="#7a5a00")
    ax.add_patch(Circle((0, 0), 10.6, fill=False, ec="#2a6", ls=":")); ax.text(0, -1, "pin board\nr 10.5", ha="center", fontsize=8, color="#2a6")
    E3 = 17.0 / math.sqrt(3)
    ax.add_patch(Circle((-E3, 0), E3 + 8.6, fill=False, ec="#c00", lw=2))
    for a in (0, 120, 240):
        ax.add_patch(Circle((-E3 + E3 * math.cos(math.radians(a)), E3 * math.sin(math.radians(a))), 7.5, color="#e39a2c", alpha=0.8))
    ax.annotate("3-tool magazine reaches\n%.1f mm from the arm axis,\nthe bay allows 20" % (2 * E3 + 8.6), (-2 * E3 - 8.6, 0), (-44, 33), fontsize=9, color="#c00", arrowprops=dict(arrowstyle="->", color="#c00"))
    ax.set_title(titles[4][0], fontsize=13, color=titles[4][1], fontweight="bold"); ax.set_xticks([]); ax.set_yticks([]); ax.text(0, -42, "plan view, same scale as the renders", ha="center", fontsize=8)
    axt = fig.add_subplot(gs[2, :]); axt.axis("off")
    cols = ["", "A  as built", "B  R2-lite", "C  B + 4 chambers", "D  cartridge spins", "E  through-feed"]
    rows = [
        ["Mass (g), printed parts lightened 20 % (est.)", "%.0f (printed solid)" % r["mass"]["A"], "%.0f" % r["mass"]["B"], "%.0f" % r["mass"]["C"], "%.0f (est.)" % r["mass"]["D"], "n/a: does not fit"],
        ["Tools in the magazine", "5", "5", "4 (spare-bit slot dropped)", "5", "3 at most"],
        ["Widest reach from the tool axis (mm)", "%.1f" % r["reachA"], "%.1f (plate and selector set it)" % r["reachB"], "%.1f (plate still sets it)" % r["reachC"], "%.1f (wider chamber bores)" % r["reachD"], "28 vs 20 allowed"],
        ["Tool tip / body top above hand base (mm)", "147 / 122", "147 / 122", "147 / 122", "128 / ~120 (est.)", "hand ~50 mm shorter, arm ~85 mm longer"],
        ["Spin torque at the barrel, stall (N m)", "%.2f" % r["stallA"], "%.2f  (1.0 N m seat = 88 %% of stall, 8 W per motor, short moves only)" % r["stallB"], "%.2f" % r["stallB"], "%.2f  (screws 0.3 ok, seat no)" % r["stallD"], "-"],
        ["Collision-checked", "yes, all sweeps", "yes: static, turn, feed", "no: plate needs rework", "no (concept)", "no"],
        ["Main risk", "feed hold heat, 288 g", "seat move near motor stall (heat); side force on bearings stays 48 N (asymmetric layout)", "one tool fewer", "gear in a chamber on printed bushings; bigger cylinder", "magazine > bay; changes the shared coupler, hand3 too"],
    ]
    import textwrap
    rows = [[textwrap.fill(c, w) for c, w in zip(rw, (30, 16, 24, 24, 26, 26))] for rw in rows]
    t = axt.table(cellText=rows, colLabels=cols, loc="center", cellLoc="left", colWidths=[0.19, 0.12, 0.16, 0.16, 0.18, 0.18])
    t.auto_set_font_size(False); t.set_fontsize(10); t.scale(1, 3.0)
    for (i, j), c in t.get_celld().items():
        if j == 2 and i > 0: c.set_facecolor("#e3f4e8")
        if i == 0: c.set_facecolor("#e8e8ee"); c.set_text_props(fontweight="bold")
    fig.subplots_adjust(top=0.95, bottom=0.02, left=0.01, right=0.99)
    fig.suptitle("Further minimisation of the R2 revolver tool hand: mockups at one scale and camera (B is recommended)", fontsize=16, y=0.985)
    fig.savefig(os.path.join(HERE, "toolhand_r2_min_study.png"), bbox_inches="tight"); plt.close(fig)


if __name__ == "__main__":
    main()
