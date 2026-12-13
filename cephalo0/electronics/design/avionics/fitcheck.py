"""Numeric outline-fit check of the two avionics boards against the volume in repo body/body_spec.json (electronics_volumes), see LIMITS below.

python3 fitcheck.py   -> fit_report.json (all boards).  Method: load every KiCad footprint named in the circuit (pcbnew), take its bounding box, add a keep-out margin,
sum the areas, compare with the usable area of the outline (both sides populated, 12 percent lost to mounting holes, connectors and the board edge), and compare the tallest
part (+ 1.6 mm board) with the reserved height.  Heights are a table of typical values [recall, not from a datasheet]; footprints that KiCad does not have are counted with a stated fallback.
This is a necessary condition, not a layout: see the pcbnew placement for the ESC for a real attempt."""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import pcbnew
from lib.partdefs import PARTS
import importlib.util

FPDIR = "/usr/share/kicad/footprints"
KEEPOUT = 0.25     # mm added to every side of a footprint bounding box (0.5 mm gap between parts)
HEIGHTS = [        # footprint name substring -> typical height above the board in mm [recall]
    ("CP_EIA-7343-31", 2.8), ("CP_Elec_8x10", 10.0), ("CP_Elec_6.3x5.8", 5.8), ("CP_Elec", 8.0), ("R_2512", 0.7), ("C_1210", 2.7), ("C_0805", 1.45), ("C_0603", 0.95), ("R_0603", 0.55), ("D_SMC", 2.5), ("D_SMA", 2.3), ("D_SOD", 1.35),
    ("L_0402", 0.5), ("L_0603", 0.95), ("C_0402", 0.55), ("R_0402", 0.4), ("SOIC-8", 1.75), ("LQFP", 1.6), ("DFN-8", 1.1), ("QFN", 1.0), ("TSSOP", 1.2), ("SOT-23", 1.2), ("Fuse_1812", 1.8), ("SRN8040", 4.0), ("L_", 4.0), ("TestPoint", 0.1),
    ("JST_XH", 7.0), ("PinHeader", 8.5), ("Pololu", 5.0), ("Banana", 12.0),
]
HEIGHT_OVERRIDE = {   # (board, ref) -> height in mm of the real part class [recall, none read from a datasheet]
    ("sensor", "U5"): 4.4,   # optical flow module with lens (PMW3901MB class), the KiCad LGA-16 footprint is only the pad pattern
    ("sensor", "U4"): 1.0,   # time-of-flight module (VL53L1X class)
    ("sensor", "U3"): 0.95,  # IMU LGA (ICM-42688-P class 0.91 mm)
    ("flight", "U2"): 0.95,
}
BOARD_T = {"flight": 1.6, "sensor": 1.0}   # board thickness [assumed: 4-layer 1.0 mm for the small round board]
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
    path = os.path.join(HERE, "boards", name, "circuit.py")
    spec = importlib.util.spec_from_file_location(f"c_{name}", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod, mod.build()[0]


LIMITS = {   # name: (usable area mm2 for both sides, reserved height mm, outline description, source)
    "flight": (2 * 50.0 * 50.0, 8.0, "50 x 50 mm, 8 mm high, z 84 to 92", "[CAD body_spec.json electronics_volumes flight_controller: bbox x -25..25, y -25..25, z 84..92]"),
    "sensor": (2 * math.pi * 11.0 ** 2, 4.0, "round 22 mm diameter (fits the 24 mm bore, a 20 mm square does not: diagonal 28.3 mm), 4 mm high, z -143 to -139",
               "[CAD body_spec.json electronics_volumes flow_tof_board: bbox 20 x 20 x 4 at z -143..-139; mast ID 24 mm; the 22 mm round outline is [calc]]"),
}


def main():
    out = {}
    for name in ("flight", "sensor"):
        mod, circ = board_circ(name)
        tot, missing, tall, rows = 0.0, [], (0.0, ""), []
        for ref, p in circ.parts.items():
            if p.dnp or not p.footprint:
                continue
            if p.footprint.startswith("Connector_"):
                # every connector of these two boards is a row of wire pads or a 1.27 mm header (no 2.54 mm headers are fitted): (n x 1.27 + 2) x 4 mm plus keep-out [assumed]
                npin = len(p.pdef.pins)
                a = (npin * 1.27 + 2.0 + 2 * KEEPOUT) * (4.0 + 2 * KEEPOUT)
                rows.append((ref, p.footprint.split(":")[1] + " -> 1.27 mm pad row", 0, 0, 1.0, round(a, 1)))
                tot += a
                continue
            wh = load_fp(p.footprint)
            if wh is None:
                wh = FALLBACK_MM.get(p.footprint)
                missing.append(p.footprint)
                if wh is None:
                    wh = (6.0, 6.0)
            a = (wh[0] + 2 * KEEPOUT) * (wh[1] + 2 * KEEPOUT)
            h = HEIGHT_OVERRIDE.get((name, ref), height_of(p.footprint))
            tot += a
            if h > tall[0] and not p.footprint.startswith(("Connector_PinHeader", "Connector_JST")):
                tall = (h, ref)
            rows.append((ref, p.footprint, round(wh[0], 2), round(wh[1], 2), h, round(a, 1)))
        hs = sorted(((HEIGHT_OVERRIDE.get((name, r[0]), r[4]), r[0]) for r in rows if not r[1].endswith("pad row")), reverse=True)
        if name == "sensor":      # the flow and range modules look down: they are on the bottom face; everything else is on the top face
            bot_h = max(h for h, r in hs if r in ("U4", "U5"))
            top_h = max(h for h, r in hs if r not in ("U4", "U5"))
        else:                      # best case: the tallest part on one face, the second tallest on the other
            top_h, bot_h = hs[0][0], hs[1][0]
        usable, hmax, desc, src = LIMITS[name]
        usable *= 0.88
        res = dict(parts=len(rows), area_needed_mm2=round(tot, 1), area_usable_two_sides_mm2=round(usable, 1), fill_fraction=round(tot / usable, 3),
                   tallest_part_mm=tall[0], tallest_ref=tall[1], height_needed_mm=round(top_h + bot_h + BOARD_T[name], 2), height_reserved_mm=hmax, fits_area=bool(tot <= usable), fits_height=bool(top_h + bot_h + BOARD_T[name] <= hmax), top_face_tallest_mm=top_h, bottom_face_tallest_mm=bot_h, board_thickness_mm=BOARD_T[name],
                   outline=desc, source=src, footprints_not_in_library=sorted(set(missing)), note="connectors are excluded from the height test (they would be replaced by wire pads or low-profile types)")
        res["biggest_parts"] = sorted(rows, key=lambda r: -r[5])[:8]
        out[name] = res
    json.dump(out, open(os.path.join(HERE, "boards/fit_report.json"), "w"), indent=1)
    for k, v in out.items():
        print(f"{k}: area {v['area_needed_mm2']} of {v['area_usable_two_sides_mm2']} mm2 (fill {v['fill_fraction']}), stack {v['height_needed_mm']} mm (top {v['top_face_tallest_mm']}, bottom {v['bottom_face_tallest_mm']}, board {v['board_thickness_mm']}) vs {v['height_reserved_mm']} -> area {'OK' if v['fits_area'] else 'NO'}, height {'OK' if v['fits_height'] else 'NO'}")
    return out


if __name__ == "__main__":
    main()
