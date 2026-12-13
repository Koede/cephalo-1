"""Numeric outline-fit check of each board against the volume the body engineer reserved (repo body/body_spec.json) or, where none is listed, against the need stated here.

python3 fitcheck.py   -> fit_report.json (all boards).  Method: load every KiCad footprint named in the circuit (pcbnew), take its bounding box, add a keep-out margin,
sum the areas, compare with the usable area of the outline (both sides populated, 12 percent lost to mounting holes, connectors and the board edge), and compare the tallest
part (+ 1.6 mm board) with the reserved height.  Heights are a table of typical values [recall, not from a datasheet]; footprints that KiCad does not have are counted with a stated fallback.
This is a necessary condition, not a layout: see the pcbnew placement for the ESC for a real attempt."""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)
import pcbnew
from lib.partdefs import PARTS
import importlib.util

FPDIR = "/usr/share/kicad/footprints"
KEEPOUT = 0.25     # mm added to every side of a footprint bounding box (0.5 mm gap between parts)
HEIGHTS = [        # footprint name substring -> typical height above the board in mm [recall]
    ("CP_Elec_8x10", 10.0), ("CP_Elec_6.3x5.8", 5.8), ("CP_Elec", 8.0), ("R_2512", 0.7), ("C_1210", 2.7), ("C_0805", 1.45), ("C_0603", 0.95), ("R_0603", 0.55), ("D_SMC", 2.5), ("D_SMA", 2.3), ("D_SOD", 1.35),
    ("SOIC-8", 1.75), ("LQFP", 1.6), ("DFN-8", 1.1), ("QFN", 1.0), ("TSSOP", 1.2), ("SOT-23", 1.2), ("Fuse_1812", 1.8), ("SRN8040", 4.0), ("L_", 4.0), ("TestPoint", 0.1),
    ("JST_XH", 7.0), ("PinHeader", 8.5), ("Pololu", 5.0), ("Banana", 12.0),
]
FALLBACK_MM = {"Inductor_SMD:L_Bourns-SRN8040": (8.0, 8.0)}


def load_fp(fpname):
    lib, name = fpname.split(":")
    path = os.path.join(FPDIR, lib + ".pretty")
    try:
        fp = pcbnew.FootprintLoad(path, name)
    except Exception:
        fp = None
    if fp is None:
        return None
    bb = fp.GetBoundingBox(False, False)
    return pcbnew.ToMM(bb.GetWidth()), pcbnew.ToMM(bb.GetHeight())


def height_of(fpname):
    for k, h in HEIGHTS:
        if k in fpname:
            return h
    return 2.0


def board_circ(name):
    path = os.path.join(HERE, name, "circuit.py")
    spec = importlib.util.spec_from_file_location(f"c_{name}", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod, mod.build()[0]


LIMITS = {   # name: (usable area mm2 for both sides, reserved height mm, outline description, source)  design2: sizes from the body2 spec (body_spec.json power / electronics_volumes)
    "esc": (2 * 55.5 * 46.9, 11.6, "body3 housing 58.5 x 49.9 x 14.6 mm minus 1.5 mm wall all round: board 55.5 x 46.9, 11.6 mm inside", "[repo body3 cephalo0-body3.md section 6]"),
    "power": (2 * 50.0 * 50.0, 8.0, "50 x 50 mm, 8 mm high", "[repo body2 body_spec.json power.power_board.box_mm]"),
    "rotor": (2 * math.pi * (35.6 ** 2 - 26.0 ** 2), 8.0, "ring OD 71.2 mm, ID 52 mm; slot 8 mm in body3 (6 mm in body2), needed 5.6 mm (board 1.6 mm + parts 4.0 mm)", "[repo body3 cephalo0-body3.md section 6: rotor board 5.6 mm in an 8 mm slot]"),
    "bms": (2 * 62.0 * 30.0, 8.0, "62 x 30 x 8 mm", "[repo body2 body_spec.json power.bms.box_mm]"),
}


def main():
    out = {}
    for name in ("esc", "power", "rotor", "bms"):
        mod, circ = board_circ(name)
        tot, tot_old, missing, tall, rows = 0.0, 0.0, [], (0.0, ""), []
        for ref, p in circ.parts.items():
            if p.dnp or not p.footprint:
                continue
            if p.footprint.startswith("Connector_"):
                # connectors are not the KiCad generic headers: power connectors are soldered wire pads (45 mm2 per pin, 1 mm high), signal connectors are 1.27 mm headers (5 mm tall)
                npin = len(p.pdef.pins)
                power = any(w in (p.spec or "") for w in ("AWG", "power", "pads", "22 AWG", "12 AWG"))
                thin = any(w in (p.spec or "") for w in ("28 AWG", "26 AWG", "24 AWG", "22 AWG"))      # design2 v3: thin pigtails and servo wires take 2.5 x 2.5 mm pads, not the 10 AWG 45 mm2 of the stage 6 rule
                a = npin * (12.0 if thin else 45.0) if power else (npin * 1.27 + 2.0 + 2 * KEEPOUT) * (4.0 + 2 * KEEPOUT)
                a_old = npin * 45.0 if power else a
                rows.append((ref, p.footprint.split(":")[1] + (" -> wire pads" if power else " -> 1.27 mm header"), 0, 0, 1.0 if power else 5.0, round(a, 1)))
                tot += a
                tot_old += a_old
                continue
            wh = load_fp(p.footprint)
            if wh is None:
                wh = FALLBACK_MM.get(p.footprint)
                missing.append(p.footprint)
                if wh is None:
                    wh = (6.0, 6.0)
            a = (wh[0] + 2 * KEEPOUT) * (wh[1] + 2 * KEEPOUT)
            h = height_of(p.footprint)
            tot += a
            tot_old += a
            if h > tall[0] and not p.footprint.startswith(("Connector_PinHeader", "Connector_JST")):
                tall = (h, ref)
            rows.append((ref, p.footprint, round(wh[0], 2), round(wh[1], 2), h, round(a, 1)))
        usable, hmax, desc, src = LIMITS[name]
        usable *= 0.88
        if name == "esc" and os.path.exists(os.path.join(HERE, "esc", "drc_report.json")):
            # design2 v3: per-side height from the pcbnew placement (top side tallest + bottom side tallest + board), not the tallest part alone (the stage 6 test ignored the bottom side)
            pcb = json.load(open(os.path.join(HERE, "esc", "drc_report.json")))
            top_h, bot_h = pcb["top_tallest_mm"], pcb["bottom_tallest_mm"]
            tall = (top_h + bot_h, f"top {top_h} + bottom {bot_h}")
        res = dict(parts=len(rows), area_needed_mm2_stage6_pad_rule=round(tot_old, 1), fill_fraction_stage6_pad_rule=round(tot_old / usable, 3), area_needed_mm2=round(tot, 1), area_usable_two_sides_mm2=round(usable, 1), fill_fraction=round(tot / usable, 3),
                   tallest_part_mm=tall[0], tallest_ref=tall[1], height_needed_mm=round(tall[0] + 1.6, 2), height_reserved_mm=hmax, fits_area=bool(tot <= usable), fits_height=bool(tall[0] + 1.6 <= hmax + 1e-9),
                   outline=desc, source=src, footprints_not_in_library=sorted(set(missing)), note="connectors are excluded from the height test (they would be replaced by wire pads or low-profile types)")
        res["biggest_parts"] = sorted(rows, key=lambda r: -r[5])[:8]
        if name == "esc":
            res["note_v3"] = ("height = board 1.6 + tallest top part + tallest bottom part from the pcbnew placement (boards/esc/make_pcb.py); stage 6 counted only the tallest part, which hides that a 10 mm can on top leaves 0 mm under the board in an 11.6 mm inside. "
                              "The area line counts every part on two sides with a 0.25 mm margin and 12 percent loss, as stage 6; the placement itself is in drc_report.json.")
        out[name] = res
    json.dump(out, open(os.path.join(HERE, "fit_report.json"), "w"), indent=1)
    for k, v in out.items():
        print(f"{k}: area {v['area_needed_mm2']} of {v['area_usable_two_sides_mm2']} mm2 (fill {v['fill_fraction']}), tallest {v['tallest_part_mm']} mm ({v['tallest_ref']}) + 1.6 vs {v['height_reserved_mm']} -> area {'OK' if v['fits_area'] else 'NO'}, height {'OK' if v['fits_height'] else 'NO'}")
    return out


if __name__ == "__main__":
    main()
