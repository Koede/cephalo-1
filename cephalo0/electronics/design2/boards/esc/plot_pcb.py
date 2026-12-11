"""Draws esc.kicad_pcb (pcbnew): top and bottom side footprint boxes, pads, zone outlines, Kelvin tracks, the phase-lead keep-out and the outline.
python3 plot_pcb.py -> ../../figures/pcb_esc_placement.png   (own estimate: a placement, not a routed layout)"""
import json
import os
import pcbnew
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon

HERE = os.path.dirname(os.path.abspath(__file__))
b = pcbnew.LoadBoard(os.path.join(HERE, "esc.kicad_pcb"))
d = json.load(open(os.path.join(HERE, "drc_report.json")))
W, H = d["outline_needed_mm"]
NOTCH = (0.0, 17.45, 8.0, 29.45)
GROUPS = [("Q", "tab:red", "FET"), ("RS", "tab:orange", "shunt"), ("C", "tab:blue", "capacitor"), ("U", "tab:green", "IC"), ("R", "tab:gray", "resistor"), ("J", "tab:purple", "connector, wire pad"), ("L", "tab:brown", "inductor"), ("D", "tab:olive", "diode"), ("T", "k", "test point")]


def colour(ref):
    for k, c, _ in GROUPS:
        if ref.startswith(k):
            return c
    return "tab:cyan"


fig, axs = plt.subplots(1, 2, figsize=(15, 6.8))
for ax, side, ttl in ((axs[0], 0, "top side (tall parts, logic)"), (axs[1], 1, "bottom side (towards the plate: power stage, parts up to %.1f mm)" % d["bottom_height_budget_mm"])):
    for fp in b.GetFootprints():
        f_side = 1 if fp.IsFlipped() else 0
        tht = any(p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH for p in fp.Pads())
        if f_side != side and not tht:
            continue
        for pad in fp.Pads():
            bb = pad.GetBoundingBox()
            x, y, w, h = [pcbnew.ToMM(v) for v in (bb.GetX(), bb.GetY(), bb.GetWidth(), bb.GetHeight())]
            ax.add_patch(Rectangle((x, y), w, h, fill=True, alpha=0.8 if f_side == side else 0.25, color=colour(fp.GetReference()), lw=0))
        bb = fp.GetBoundingBox(False, False)
        x, y, w, h = [pcbnew.ToMM(v) for v in (bb.GetX(), bb.GetY(), bb.GetWidth(), bb.GetHeight())]
        if fp.GetReference().startswith(("J1.", "J2.", "J7.", "J6.")):
            x, y, w, h = x + 0.5, y + 0.5, w - 1.0, h - 1.0
        if f_side == side:
            ax.add_patch(Rectangle((x, y), w, h, fill=False, ec=colour(fp.GetReference()), lw=0.5))
            if w > 3.2 and h > 2.2 or fp.GetReference().startswith(("C1", "C2", "C3", "C4", "L", "U", "Q", "J")):
                ax.text(x + w / 2, y + h / 2, fp.GetReference(), fontsize=4.5, ha="center", va="center")
    ax.add_patch(Rectangle((0, 0), W, H, fill=False, ec="k", lw=1.4))
    ax.add_patch(Rectangle((NOTCH[0], NOTCH[1]), NOTCH[2] - NOTCH[0], NOTCH[3] - NOTCH[1], fill=True, alpha=0.12, color="m", ec="m", lw=1.0, ls="--"))
    ax.text(0.5, NOTCH[1] - 0.6, "phase-lead keep-out 12 x 8 (mast side)", fontsize=5.5, color="m")
    for z in b.Zones():
        lay = z.GetLayerName()
        pts = [(pcbnew.ToMM(p.x), pcbnew.ToMM(p.y)) for p in z.Outline().Outline(0).CPoints()]
        if (side == 0 and lay in ("F.Cu", "In1.Cu", "In2.Cu")) or (side == 1 and lay in ("B.Cu", "In1.Cu", "In2.Cu")):
            if z.GetNetname() == "GND" and lay == "F.Cu":
                continue
            ax.add_patch(Polygon(pts, closed=True, fill=False, ec={"In1.Cu": "tab:orange", "In2.Cu": "tab:blue"}.get(lay, "k"), lw=1.0, ls=":"))
            ax.text(pts[0][0] + 0.3, pts[0][1] + 1.2, f"{z.GetNetname()} {lay}", fontsize=5, color={"In1.Cu": "tab:orange", "In2.Cu": "tab:blue"}.get(lay, "k"))
    if side == 1:
        for t in b.GetTracks():
            ax.plot([pcbnew.ToMM(t.GetStart().x), pcbnew.ToMM(t.GetEnd().x)], [pcbnew.ToMM(t.GetStart().y), pcbnew.ToMM(t.GetEnd().y)], color="lime", lw=1.4)
    ax.set_xlim(-1.5, W + 1.5)
    ax.set_ylim(H + 1.5, -1.5)
    ax.set_aspect("equal")
    ax.set_title(ttl, fontsize=9)
    ax.set_xlabel("mm (mast side at the left)")
handles = [Rectangle((0, 0), 1, 1, color=c) for _, c, _ in GROUPS]
axs[0].legend(handles, [n for _, _, n in GROUPS], fontsize=6, loc="lower right", ncol=3)
axs[1].plot([], [], color="lime", lw=1.4, label="Kelvin sense tracks (the only tracks drawn)")
axs[1].legend(fontsize=6, loc="lower right")
fig.suptitle(f"ESC v3 placement in the {W} x {H} mm housing inside; {d['n_items_placed']} pad or part items; own DRC {d['n_violations']} violations; NO signal routing, zones are outlines", fontsize=9)
fig.tight_layout()
fig.savefig(os.path.join(HERE, "..", "..", "figures", "pcb_esc_placement.png"), dpi=130)
print("ok")
