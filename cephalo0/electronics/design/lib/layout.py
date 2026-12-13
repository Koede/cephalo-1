"""Automatic placement of parts on a schematic sheet, section by section (rows of parts, wrapped at a page width).

Why: the stage 1 generator draws a short wire stub and a net label on every pin, so connectivity is by label.  Parts must not overlap and
labels (which stick out of the stub) must have room.  This module measures every symbol and every label and places parts so they do not
collide.  It does not route wires.  Positions are multiples of 2.54 mm.
"""
from __future__ import annotations

import math
from typing import Dict, List, Tuple

from .circuit import Circuit
from . import kicad_gen as K

G = 2.54
CHAR = 1.05            # mm per label character (font 1.27 mm)
PAPER = {"A4": (297, 210), "A3": (420, 297), "A2": (594, 420), "A1": (841, 594), "A0": (1189, 841)}


def _snap(v: float) -> float:
    return round(v / G) * G


def part_extent(circ: Circuit, ref: str) -> Tuple[float, float, float, float]:
    """(left, right, up, down) extents in mm from the part origin, including stub and label room."""
    p = circ.parts[ref]
    sym = K._load_symbol(p.pdef.symbol)
    x0, y0, x1, y1 = K._bbox(sym)
    pins = {pp.number: pp for pp in K._pins(sym)}
    left = -x0
    right = x1
    up = y1
    down = -y0
    for lname, num in p.pdef.pins.items():
        pp = pins[num]
        net = p.nets.get(lname, "")
        lab = (len(net) + 1) * CHAR + G
        ang = pp.position.angle or 0
        if ang == 0:                     # pin on the left side, label goes left
            left = max(left, -pp.position.X + lab)
        elif ang == 180:                 # pin on the right side
            right = max(right, pp.position.X + lab)
        elif ang == 270:                 # pin at the top (stub goes up, label vertical)
            up = max(up, pp.position.Y + lab)
        elif ang == 90:
            down = max(down, -pp.position.Y + lab)
    # reference and value text above / below, or to the right for two-pin vertical parts
    up += 4.0
    down += 4.0
    right += 2.0
    if len(p.pdef.pins) == 2 and abs(x1 - x0) < 6:
        right = max(right, x1 + 1.5 + CHAR * max(len(p.ref), len(p.value or p.pdef.key)) + 2.0)
    elif len(p.pdef.pins) == 2 and "GND" in p.nets.values():
        down += 4.0
    return left, right, up, down


def layout(circ: Circuit, sections: List[Tuple[str, List[str]]], width: float = 380.0, x0: float = 15.0, y0: float = 15.0, gap: float = 6.0,
           paper: str | None = None) -> str:
    """Place the parts of each section in rows.  Sets Part.pos and circ.sections.  Returns the paper size name used."""
    circ.sections.clear()
    y = y0
    maxx = 0.0
    placed = set()
    for title, refs in sections:
        refs = [r for r in refs if r in circ.parts]
        for r in refs:
            if circ.parts[r].pos is not None and r in placed:
                raise ValueError(f"{r} placed twice")
            placed.add(r)
        ext = {r: part_extent(circ, r) for r in refs}
        sec_x = x0
        cx = sec_x + 8.0
        cy = y + 12.0                      # room for the section title
        row_top = None
        rows: List[List[str]] = [[]]
        rw = 8.0
        for r in refs:
            l, rt, u, d = ext[r]
            need = l + rt + gap
            if rows[-1] and rw + need > width:
                rows.append([])
                rw = 8.0
            rows[-1].append(r)
            rw += need
        for row in rows:
            if not row:
                continue
            up = max(ext[r][2] for r in row)
            down = max(ext[r][3] for r in row)
            cy += up
            cxx = sec_x + 8.0
            for r in row:
                l, rt, u, d = ext[r]
                cxx += l
                circ.parts[r].pos = (_snap(cxx), _snap(cy))
                cxx += rt + gap
                maxx = max(maxx, cxx)
            cy += down + 4.0
        sec_h = cy - y + 2.0
        sec_w = max(maxx, sec_x + 100) - sec_x
        circ.sections.append((sec_x, y, sec_w, sec_h, title))
        y += sec_h + 8.0
    missing = [r for r in circ.parts if r not in placed]
    if missing:
        raise ValueError(f"parts not in any section: {missing}")
    # all sections get the same width
    circ.sections = [(sx, sy, maxx - sx, sh, t) for (sx, sy, sw, sh, t) in circ.sections]
    need_w, need_h = maxx + 20.0, y + 60.0
    for name in ("A4", "A3", "A2", "A1", "A0"):
        w, h = PAPER[name]
        if need_w <= w - 10 and need_h <= h - 10:
            return name if paper is None else paper
    return "A0"
