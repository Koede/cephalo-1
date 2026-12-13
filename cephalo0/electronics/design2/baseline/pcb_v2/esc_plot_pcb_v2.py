"""Draws the footprint boxes of esc.kicad_pcb (pcbnew) and the reserved outline of the body2 box.  python3 plot_pcb.py -> ../../figures/pcb_esc_placement.png"""
import json
import os
import pcbnew
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

HERE = os.path.dirname(os.path.abspath(__file__))
b = pcbnew.LoadBoard(os.path.join(HERE, "esc.kicad_pcb"))
d = json.load(open(os.path.join(HERE, "drc_report.json")))
fig, ax = plt.subplots(figsize=(8, 6.6))
for fp in b.GetFootprints():
    bb = fp.GetBoundingBox(False, False)
    x, y, w, h = [pcbnew.ToMM(v) for v in (bb.GetX(), bb.GetY(), bb.GetWidth(), bb.GetHeight())]
    back = fp.GetLayer() == pcbnew.B_Cu
    ax.add_patch(Rectangle((x, y), w, h, fill=True, alpha=0.35 if back else 0.55, color="tab:blue" if back else "tab:red", lw=0.2))
W, H = d["outline_needed_mm"]
W0, H0 = d["outline_reserved_mm"]
ax.add_patch(Rectangle((0, 0), W, H, fill=False, ec="k", lw=1.2, label=f"outline needed by the packer {W} x {H} mm"))
ax.add_patch(Rectangle((0, 0), W0, H0, fill=False, ec="g", lw=1.6, ls="--", label=f"reserved by body2 (box 51.5 x 44 minus 1.5 mm walls) {W0} x {H0} mm"))
ax.set_xlim(-2, W + 2); ax.set_ylim(H + 2, -2); ax.set_aspect("equal"); ax.legend(fontsize=7, loc="lower right")
ax.set_title("ESC v2 placement by the shelf packer (red = top side, blue = bottom side); no tracks; own estimate, not a layout")
fig.tight_layout(); fig.savefig(os.path.join(HERE, "..", "..", "figures", "pcb_esc_placement.png"), dpi=110)
print("ok")
