"""Common build steps for one board: layout, KiCad schematic, netlist export, own ERC, PNG, SPICE netlist, BOM, consistency report."""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from lib.circuit import Circuit
from lib import kicad_gen as K, erc, layout


class Sheet:
    """Thin wrapper: Circuit.add plus a record of which section each part belongs to (used by the layout)."""

    def __init__(self, circ: Circuit):
        self.c = circ
        self.sections = []
        self.cur = None

    def section(self, title):
        self.cur = (title, [])
        self.sections.append(self.cur)

    def add(self, key, ref, value="", pins=None, **kw):
        p = self.c.add(key, ref, value, pins, **kw)
        self.cur[1].append(ref)
        return p


def crop_to_content(path, margin=30):
    """Crop the PNG to the drawn area (the sheet is much bigger than the drawing)."""
    from PIL import Image, ImageChops
    im = Image.open(path).convert("RGB")
    w, h = im.size
    bg = im.getpixel((min(80, w // 2), min(80, h // 2)))
    diff = ImageChops.difference(im.crop((40, 40, w - 40, h - 40)), Image.new("RGB", (w - 80, h - 80), bg))
    box = diff.getbbox()
    if box:
        x0, y0, x1, y1 = box
        im.crop((max(0, x0 + 40 - margin), max(0, y0 + 40 - margin), min(w, x1 + 40 + margin), min(h, y1 + 40 + margin))).save(path)


def build_outputs(name, circ, sections, outdir, width=380.0, dpi=110, png=True, testbench=None, libs=()):
    os.makedirs(outdir, exist_ok=True)
    probs = circ.check()
    if probs:
        raise RuntimeError(f"{name}: circuit check problems: {probs[:10]}")
    paper = layout.layout(circ, sections, width=width)
    sch = os.path.join(outdir, f"{name}.kicad_sch")
    K.write_schematic(circ, sch, paper=paper, project=name)
    xml = K.export_netlist_xml(sch, os.path.join(outdir, f"{name}_netlist.xml"))
    summ = erc.run_erc(sch, xml)
    erc.write_report(summ, os.path.join(outdir, "erc_report.txt"),
                     note="lib/erc.py: own implementation (kicad-cli 7.0.11 has no ERC). Pin-conflict matrix is from memory, see electronics/README.md.")
    if png:
        K.export_png(sch, os.path.join(outdir, f"{name}.png"), dpi=dpi)
        crop_to_content(os.path.join(outdir, f"{name}.png"))
    board = circ.spice_netlist()
    with open(os.path.join(outdir, f"{name}_board_only.cir"), "w") as f:
        f.write(board)
    with open(os.path.join(outdir, "bom.csv"), "w") as f:
        f.write(circ.bom_csv())
    with open(os.path.join(outdir, f"{name}_circuit.json"), "w") as f:
        f.write(circ.to_json())
    cons = K.compare_connectivity(circ, xml, board)
    with open(os.path.join(outdir, "consistency_report.txt"), "w") as f:
        f.write(f"KiCad netlist (kicad-cli, read from {name}.kicad_sch) versus SPICE netlist (parsed back from {name}_board_only.cir)\n")
        f.write(f"overall: {'CONSISTENT' if cons['ok'] else 'MISMATCH'}\n")
        for k, v in cons.items():
            if k != "ok":
                f.write(f"{k}: {v if not isinstance(v, (list, dict)) or len(str(v)) < 4000 else str(v)[:4000]}\n")
        f.write(f"layout problems found by the generator (should be 0): {len(K.LAYOUT_PROBLEMS)}\n")
        for p in K.LAYOUT_PROBLEMS[:20]:
            f.write("  " + p + "\n")
    n_pins = sum(len(p.pdef.pins) for p in circ.parts.values())
    res = dict(board=name, parts=len(circ.parts), nets=len(circ.nets()), pins=n_pins, paper=paper, erc_errors=summ["errors"], erc_warnings=summ["warnings"],
               consistent=bool(cons["ok"]), pins_compared=cons["pins_compared"], nets_compared=cons["nets_compared"],
               layout_problems=len(K.LAYOUT_PROBLEMS), erc_violations=[f"[{v['severity']}] {v['type']}: {v['description']}" for v in summ["violations"]][:30])
    json.dump(res, open(os.path.join(outdir, "build_summary.json"), "w"), indent=1)
    return res
