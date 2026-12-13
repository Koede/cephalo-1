"""ESC board in pcbnew: outline, KiCad footprints, nets on the pads, a two-sided shelf placement, and an OWN geometric DRC.

python3 make_pcb.py  -> esc.kicad_pcb, drc_report.json, placement.json

What this is and is not (stated plainly):
  * Footprints are the KiCad library footprints named in circuit.py.  Power connectors are replaced by wire pads (TestPoint pads, 4 mm) because the real parts are soldered 10 AWG leads.
  * Nets are assigned to pads by the schematic pin number.  For R, C, L, D and the MOSFET (G = 4, S = 1 to 3, D = 5 to 9, a typical 5x6 power package pinout [recall]) that is right.
    For the ICs the schematic block-symbol pin numbers are placeholders, NOT the pinout of the candidate part: they must be remapped when the part is chosen.
  * Placement: a shelf packer that puts parts on two sides inside the outline.  It is not an optimised or thermally or EMC-aware layout.  There are NO tracks and NO copper zones.
  * DRC: KiCad 7.0.11 command line has no `pcb drc` and the pcbnew Python module does not expose the DRC engine, so the KiCad DRC could not be run.  The check done here is my own:
    (1) every footprint bounding box inside the outline minus 0.3 mm, (2) no two footprint boxes (plus 0.25 mm keep-out) overlap on the same side,
    (3) pad to pad copper gap between pads of DIFFERENT nets >= 0.2 mm on the same side.  It says nothing about track clearance, creepage at 33.6 V, current capacity, thermals or manufacturability.
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
import pcbnew
from circuit import build, OUTLINE_MM

FPDIR = "/usr/share/kicad/footprints"
KEEP = 0.25
EDGE = 0.3
MIN_PAD_GAP = 0.2
mm = pcbnew.FromMM


def load(fpname):
    lib, name = fpname.split(":")
    return pcbnew.FootprintLoad(os.path.join(FPDIR, lib + ".pretty"), name)


def fp_for(p):
    f = p.footprint
    if f.startswith("Connector_"):
        n = len(p.pdef.pins)
        power = any(w in (p.spec or "") for w in ("AWG", "power", "pads"))
        return "TestPoint:TestPoint_Pad_D4.0mm" if power else f"Connector_PinHeader_1.27mm:PinHeader_1x{n:02d}_P1.27mm_Vertical"
    if f == "Inductor_SMD:L_Bourns-SRN8040":
        return "Inductor_SMD:L_10.4x10.4_H4.8"
    return f


def pad_nets(p, fp, circ):
    """pad number -> net name"""
    out = {}
    kind = p.pdef.key
    for pin, net in p.nets.items():
        num = p.pdef.pins[pin]
        if kind == "NMOS_PWR2":
            m = {"G": ["4"], "S": ["1", "2", "3"], "D": ["5", "6", "7", "8", "9"]}[pin]
            for n in m:
                out[n] = net
        else:
            out[num] = net
    return out


def try_pack(items, W, H, tht=()):
    """Shelf packing on two sides.  items: list of (ref, w, h, prefer_side).  Through-hole parts (tht) occupy BOTH sides: they are stacked in a column along the left edge
    and the rest of both sides starts to the right of that column."""
    placed, over = {}, []
    y = EDGE + 0.5
    colw = 0.0
    for ref, w, h, pref in [t for t in items if t[0] in tht]:
        if y + h > H - EDGE - 0.5:
            over.append(ref)
            continue
        placed[ref] = (EDGE + 0.5 + w / 2, y + h / 2, 0)
        y += h
        colw = max(colw, w)
    x0 = EDGE + 0.5 + (colw + 0.3 if colw else 0.0)
    sides = [dict(x=x0, y=EDGE + 0.5, rowh=0.0) for _ in range(2)]
    for ref, w, h, pref in [t for t in items if t[0] not in tht]:
        ok = False
        for s_ in ([pref, 1 - pref]):
            sd = sides[s_]
            if sd["x"] + w > W - EDGE - 0.5:
                sd["x"] = x0
                sd["y"] += sd["rowh"]
                sd["rowh"] = 0.0
            if sd["y"] + h <= H - EDGE - 0.5 and sd["x"] + w <= W - EDGE - 0.5:
                placed[ref] = (sd["x"] + w / 2, sd["y"] + h / 2, s_)
                sd["x"] += w
                sd["rowh"] = max(sd["rowh"], h)
                ok = True
                break
        if not ok:
            over.append(ref)
    return placed, over


def main():
    circ, _ = build()
    fps, items = {}, []
    for ref, p in circ.parts.items():
        fp = load(fp_for(p))
        if fp is None:
            raise RuntimeError(f"footprint not found for {ref}: {fp_for(p)}")
        bb = fp.GetBoundingBox(False, False)
        w, h = pcbnew.ToMM(bb.GetWidth()) + 2 * KEEP, pcbnew.ToMM(bb.GetHeight()) + 2 * KEEP
        pref = 0 if (p.pdef.key in ("NMOS_PWR2", "CP", "R_PWR", "CMLCC") or ref.startswith(("J", "D1", "TP"))) else 1
        fps[ref] = fp
        items.append((ref, w, h, pref))
    items.sort(key=lambda t: -t[1] * t[2])
    tht = {ref for ref, fp in fps.items() if any(pad.GetAttribute() == pcbnew.PAD_ATTRIB_PTH for pad in fp.Pads())}
    W0, H0 = OUTLINE_MM
    placed0, over0 = try_pack(items, W0, H0, tht)
    W, H = W0, H0
    while True:
        placed, over = try_pack(items, W, H, tht)
        if not over:
            break
        W += 1.0
        H = round(H0 * W / W0, 3)
    board = pcbnew.BOARD()
    # outline
    r = pcbnew.PCB_SHAPE(board)
    r.SetShape(pcbnew.SHAPE_T_RECT)
    r.SetStart(pcbnew.VECTOR2I(0, 0))
    r.SetEnd(pcbnew.VECTOR2I(mm(W), mm(H)))
    r.SetLayer(pcbnew.Edge_Cuts)
    r.SetWidth(mm(0.1))
    board.Add(r)
    nets = {}
    for ref, p in circ.parts.items():
        fp = fps[ref]
        fp.SetReference(ref)
        fp.SetValue(p.value or p.pdef.key)
        x, y, side = placed[ref]
        fp.SetPosition(pcbnew.VECTOR2I(mm(x), mm(y)))
        board.Add(fp)
        if side == 1:
            fp.Flip(fp.GetPosition(), False)
        bb = fp.GetBoundingBox(False, False)       # put the CENTRE of the bounding box (not the footprint origin) on the cell centre
        dx = mm(x) - (bb.GetX() + bb.GetWidth() // 2)
        dy = mm(y) - (bb.GetY() + bb.GetHeight() // 2)
        fp.Move(pcbnew.VECTOR2I(dx, dy))
        for pad in fp.Pads():
            n = pad_nets(p, fp, circ).get(pad.GetNumber())
            if n:
                if n not in nets:
                    ni = pcbnew.NETINFO_ITEM(board, n)
                    board.Add(ni)
                    nets[n] = ni
                pad.SetNet(nets[n])
    path = os.path.join(HERE, "esc.kicad_pcb")
    board.Save(path)
    drc = run_drc(board, W, H)
    drc.update(dict(outline_reserved_mm=[W0, H0], fits_reserved_outline=not over0, overflow_parts_at_reserved_outline=over0, outline_needed_mm=[W, round(H, 1)],
                    n_parts=len(circ.parts), n_nets=len(nets)))
    json.dump(drc, open(os.path.join(HERE, "drc_report.json"), "w"), indent=1)
    json.dump({k: list(v) for k, v in placed.items()}, open(os.path.join(HERE, "placement.json"), "w"), indent=1)
    print(json.dumps({k: v for k, v in drc.items() if k != "violations"}, indent=1))
    print("violations:", drc["violations"][:10])


def rect(bb):
    return (pcbnew.ToMM(bb.GetX()), pcbnew.ToMM(bb.GetY()), pcbnew.ToMM(bb.GetX() + bb.GetWidth()), pcbnew.ToMM(bb.GetY() + bb.GetHeight()))


def gap(a, b):
    dx = max(a[0] - b[2], b[0] - a[2], 0.0)
    dy = max(a[1] - b[3], b[1] - a[3], 0.0)
    return math.hypot(dx, dy)


def run_drc(board, W, H):
    viol = []
    fps = list(board.GetFootprints())
    info = []
    for fp in fps:
        bb = fp.GetBoundingBox(False, False)
        rc = rect(bb)
        side = 1 if fp.IsFlipped() else 0
        info.append((fp.GetReference(), side, rc, fp))
        if rc[0] < EDGE or rc[1] < EDGE or rc[2] > W - EDGE or rc[3] > H - EDGE:
            viol.append(f"{fp.GetReference()}: outside outline margin {EDGE} mm, box {tuple(round(v, 2) for v in rc)}")
    for i in range(len(info)):
        for j in range(i + 1, len(info)):
            a, b = info[i], info[j]
            if a[1] != b[1]:
                continue
            ra = (a[2][0] - KEEP, a[2][1] - KEEP, a[2][2] + KEEP, a[2][3] + KEEP)
            rb = (b[2][0] - KEEP, b[2][1] - KEEP, b[2][2] + KEEP, b[2][3] + KEEP)
            ox = min(ra[2], rb[2]) - max(ra[0], rb[0])
            oy = min(ra[3], rb[3]) - max(ra[1], rb[1])
            if ox > 0.01 and oy > 0.01:
                viol.append(f"{a[0]} and {b[0]}: footprint boxes overlap on side {a[1]} by {ox:.2f} x {oy:.2f} mm")
    pads = []
    for ref, side, rc, fp in info:
        for pad in fp.Pads():
            net = pad.GetNetname()
            pads.append((ref, pad.GetNumber(), net, side, rect(pad.GetBoundingBox()), pad.GetAttribute() == pcbnew.PAD_ATTRIB_PTH))
    mn = 9e9
    for i in range(len(pads)):
        for j in range(i + 1, len(pads)):
            a, b = pads[i], pads[j]
            if a[0] == b[0] or a[2] == b[2] or not a[2] or not b[2]:
                continue
            if a[3] != b[3] and not (a[5] or b[5]):
                continue
            g = gap(a[4], b[4])
            mn = min(mn, g)
            if g < MIN_PAD_GAP:
                viol.append(f"{a[0]}.{a[1]} ({a[2]}) and {b[0]}.{b[1]} ({b[2]}): pad gap {g:.3f} mm < {MIN_PAD_GAP}")
    # same-footprint pads of different nets (pad pitch inside a footprint is the library's business, reported not judged)
    return dict(violations=viol, n_violations=len(viol), min_pad_gap_between_different_nets_mm=round(mn, 3) if mn < 9e8 else None, rules=dict(edge_margin_mm=EDGE, keepout_mm=KEEP, min_pad_gap_mm=MIN_PAD_GAP),
                kicad_drc_engine_run=False, note="own geometric DRC; see the docstring of make_pcb.py for what it does not cover")


if __name__ == "__main__":
    main()
